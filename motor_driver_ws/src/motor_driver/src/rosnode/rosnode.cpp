#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <map>
#include <vector>
#include <thread>
#include <chrono>
#include <atomic>
#include "../motor/MotorHandler.h"
#include "motor_driver/msg/motor_control.hpp"
#include "motor_driver/msg/motor_state.hpp"
#include "../common/common.h"

// ================================================================
// 命令槽：订阅线程写入，通信线程每周期无锁读取
// 值按字段自然地持久化——不下发新命令时电机维持上一帧指令。
// 对齐的 float/int32 在 x86_64 上是天然的原子写入，
// 偶尔跨周期读到部分更新的值对电机控制无害（200Hz 更新率）。
// ================================================================
struct CommandSlot {
    float kp{0}, kd{0}, q{0}, dq{0}, tau{0};
    uint8_t mode{0};
    rclcpp::Time stamp;
};

// ================================================================
// 状态槽：通信线程写入 / 发布定时器读取（100Hz）
// ================================================================
struct StateSlot {
    uint8_t mode{0};
    float q{0}, dq{0}, tau{0};
    int16_t temp{0};
    uint16_t merror{0};
    uint8_t correct{0};
};

// ================================================================
// 一组串口上的电机集合（含批量通信缓冲）
// ================================================================
struct SerialGroup {
    std::string port_name;
    std::shared_ptr<SerialPort> serial;
    std::vector<std::shared_ptr<MotorHandler>> motors;
    std::thread thread;
    std::atomic<bool> running{true};

    SerialGroup(const std::string& port) : port_name(port) {
        serial = std::make_shared<SerialPort>(port_name);
    }

    ~SerialGroup() {
        running = false;
        if (thread.joinable())
            thread.join();
    }
};

class MultiMotorNode : public rclcpp::Node
{
public:
    MultiMotorNode() : Node("multi_motor_node")
    {
        // ---------- 1. 加载电机参数 ----------
        this->declare_parameter<std::vector<std::string>>("motor_list", std::vector<std::string>{});
        motor_list_ = this->get_parameter("motor_list").as_string_array();
        RCLCPP_INFO(this->get_logger(), "motor_list size: %zu", motor_list_.size());

        struct MotorConfig {
            std::string tty;
            int joint_id;
            std::string model;
        };
        std::map<std::string, MotorConfig> motor_configs;

        // 预分配命令/状态槽（固定索引，避免运行时 map 查找）
        cmd_slots_.resize(motor_list_.size());
        state_slots_.resize(motor_list_.size());
        for (size_t i = 0; i < motor_list_.size(); i++) {
            motor_name_to_idx_[motor_list_[i]] = i;
        }

        for (const auto &name : motor_list_) {
            this->declare_parameter<std::string>(name + ".ttyUSB", "/dev/ttyUSB");
            this->declare_parameter<int>(name + ".joint_id", 0);
            this->declare_parameter<std::string>(name + ".model", "UNKNOWN");

            std::string tty = this->get_parameter(name + ".ttyUSB").as_string();
            int joint_id = this->get_parameter(name + ".joint_id").as_int();
            std::string model = this->get_parameter(name + ".model").as_string();

            motor_configs[name] = {tty, joint_id, model};
            RCLCPP_INFO(this->get_logger(), "Motor %s -> tty: %s, id: %d, model: %s",
                        name.c_str(), tty.c_str(), joint_id, model.c_str());
        }

        // ---------- 2. 按串口分组 ----------
        std::map<std::string, std::vector<std::pair<std::string, int>>> group_map;
        for (const auto& [name, cfg] : motor_configs) {
            group_map[cfg.tty].emplace_back(name, cfg.joint_id);
        }

        for (const auto& [tty, motor_infos] : group_map) {
            auto group = std::make_shared<SerialGroup>(tty);
            for (const auto& [name, joint_id] : motor_infos) {
                auto motor = std::make_shared<MotorHandler>(name, group->serial, joint_id);
                group->motors.push_back(motor);
                motors_[name] = motor;
            }
            // 启动该串口的独立通信线程
            group->thread = std::thread(&MultiMotorNode::CommunicationThread, this, group);
            serial_groups_.push_back(group);
        }

        // ---------- 3. ROS2 订阅与发布 ----------
        motor_cmd_sub_ = this->create_subscription<motor_driver::msg::MotorControl>(
            "motor_cmd", 10,
            std::bind(&MultiMotorNode::MotorCmdCb, this, std::placeholders::_1));

        motor_state_pub_ = this->create_publisher<motor_driver::msg::MotorState>(
            "motor_state", 10);

        state_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&MultiMotorNode::PublishStateCb, this));
    }

    ~MultiMotorNode() = default;

private:
    // ---------- 订阅回调：更新命令槽，持久化 mode ----------
    // 模式持久化规则：ctrl.mode > 0 时更新槽内 mode，
    // ctrl.mode == 0 时保持槽内已有 mode 不变。
    // 避免因 ROS2 msg 未填字段默认 0 而误将电机切出 FOC。
    void MotorCmdCb(const motor_driver::msg::MotorControl::SharedPtr msg)
    {
        uint64_t seq = recv_count_.fetch_add(1) + 1;
        for (const auto &ctrl : msg->motor_control) {
            auto it = motor_name_to_idx_.find(ctrl.name);
            if (it == motor_name_to_idx_.end())
                continue;

            auto& slot = cmd_slots_[it->second];
            slot.kp  = ctrl.kp;
            slot.kd  = ctrl.kd;
            slot.q   = ctrl.q;
            slot.dq  = ctrl.dq;
            slot.tau = ctrl.tau;
            // 持久化 mode：仅非零时才更新，防止默认 0 覆盖 FOC
            if (ctrl.mode != 0) {
                slot.mode = ctrl.mode;
            }
            slot.stamp = this->now();
        }
        RCLCPP_DEBUG(this->get_logger(), "Recv seq=%lu", seq);
    }

    // ---------- 状态发布定时器（10ms = 100Hz） ----------
    void PublishStateCb()
    {
        motor_driver::msg::MotorState state_msg;
        for (size_t i = 0; i < motor_list_.size(); i++) {
            const auto& slot = state_slots_[i];
            motor_driver::msg::MotorStateObject obj;
            obj.name    = motor_list_[i];
            obj.mode    = slot.mode;
            obj.q       = slot.q;
            obj.dq      = slot.dq;
            obj.tau     = slot.tau;
            obj.temp    = slot.temp;
            obj.merror  = slot.merror;
            obj.correct = slot.correct;
            state_msg.motor_state.push_back(obj);
        }
        motor_state_pub_->publish(state_msg);
    }

    // ---------- 通信线程：每个串口独立运行（200Hz 固定基时序） ----------
    void CommunicationThread(std::shared_ptr<SerialGroup> group)
    {
        constexpr auto period = std::chrono::microseconds(5000);  // 5ms ≡ 200Hz
        auto base = std::chrono::steady_clock::now();
        uint64_t cycle = 0;

        while (rclcpp::ok() && group->running) {
            // 1. 从命令槽更新该组所有电机的控制参数（无锁，每周期执行）
            for (auto& motor : group->motors) {
                auto idx_it = motor_name_to_idx_.find(motor->name_);
                if (idx_it == motor_name_to_idx_.end())
                    continue;

                const auto& slot = cmd_slots_[idx_it->second];
                motor->updateCommand(slot.kp, slot.kd, slot.q, slot.dq, slot.tau, slot.mode);
            }

            // 2. 逐个电机收发（RS485 半双工，每个电机独立 sendRecv）
            for (auto& motor : group->motors) {
                bool ok = group->serial->sendRecv(&motor->cmd_, &motor->data_);

                auto idx_it = motor_name_to_idx_.find(motor->name_);
                if (idx_it == motor_name_to_idx_.end())
                    continue;

                // 仅在通信成功且数据校验通过时更新状态，否则保持上一帧有效值
                if (ok && motor->data_.correct) {
                    auto& state = state_slots_[idx_it->second];
                    state.mode    = motor->data_.mode;
                    state.q       = motor->data_.q;       // SDK 直接返回输出端弧度
                    state.dq      = motor->data_.dq;      // SDK 直接返回输出端 rad/s
                    state.tau     = motor->data_.tau;     // SDK 直接返回输出端 Nm
                    state.temp    = motor->data_.temp;
                    state.merror  = motor->data_.merror;
                    state.correct = motor->data_.correct;
                } else {
                    RCLCPP_DEBUG(this->get_logger(), "%s sendRecv fail (ok=%d correct=%d)",
                                 motor->name_.c_str(), ok, motor->data_.correct);
                }
            }

            // 5. 固定基时序：精确 5ms，不累积漂移
            cycle++;
            auto next = base + period * cycle;
            std::this_thread::sleep_until(next);
        }
    }

private:
    std::vector<std::string> motor_list_;
    std::map<std::string, std::shared_ptr<MotorHandler>> motors_;
    std::vector<std::shared_ptr<SerialGroup>> serial_groups_;

    // 无锁数据通道（固定索引，无原子变量，每周期全量读取）
    std::vector<CommandSlot> cmd_slots_;
    std::vector<StateSlot>   state_slots_;
    std::map<std::string, size_t> motor_name_to_idx_;

    // ROS2 通信
    rclcpp::Subscription<motor_driver::msg::MotorControl>::SharedPtr motor_cmd_sub_;
    rclcpp::Publisher<motor_driver::msg::MotorState>::SharedPtr motor_state_pub_;
    rclcpp::TimerBase::SharedPtr state_timer_;

    std::atomic<uint64_t> recv_count_{0};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MultiMotorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}


// ros2 topic pub -r 100 /motor_cmd motor_driver/msg/MotorControl "
// motor_control:
// - name: 'J_arm_r_01'
//   mode: 10
//   q: 0.0
//   dq: 0.0
//   tau: 0.1
//   kp: 0.0
//   kd: 0.0
// "