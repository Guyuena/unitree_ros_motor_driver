#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <map>
#include <vector>
#include <thread>
#include <chrono>
#include <atomic>
#include <condition_variable>
#include "../motor/MotorHandler.h"
#include "motor_driver/msg/motor_control.hpp"
#include "motor_driver/msg/motor_state.hpp"
#include "motor_driver/msg/joint_cmd.hpp"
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

    SerialGroup(const std::string& port, uint32_t baudrate = 4800000) : port_name(port) {
        serial = std::make_shared<SerialPort>(port_name, 16, baudrate);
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
        motor_cmd_sub_ = this->create_subscription<motor_driver::msg::JointCmd>(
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
    // ---------- 订阅回调：JointCmd → 命令槽（kp=kd=0 纯力控模式）----------
    // JointCmd 无 mode 字段，不修改槽内 mode，保持持久化值（默认 FOC）。
    // kp=0, kd=0 即纯力控模式：torques[i]→tau, positions[i]→q。
    void MotorCmdCb(const motor_driver::msg::JointCmd::SharedPtr msg)
    {
        uint64_t seq = recv_count_.fetch_add(1) + 1;
        size_t n = msg->joint_names.size();
        for (size_t i = 0; i < n; i++) {
            auto it = motor_name_to_idx_.find(msg->joint_names[i]);
            if (it == motor_name_to_idx_.end())
                continue;

            auto& slot = cmd_slots_[it->second];
            // kp=0, kd=0 进入纯力控模式
            slot.kp  = 0.0f;
            slot.kd  = 0.0f;
            slot.dq  = 0.0f;
            slot.tau = (i < msg->torques.size())   ? static_cast<float>(msg->torques[i])   : 0.0f;
            slot.q = 0;
            // slot.q   = (i < msg->positions.size()) ? static_cast<float>(msg->positions[i]) : 0.0f;
            // 不修改 slot.mode，保持持久化值
            slot.stamp = this->now();
        }
        // 唤醒所有通信线程：新命令到达，立即处理
        // mutex 保护 version 递增以关闭 wait_for 竞争窗口
        {
            std::lock_guard<std::mutex> lock(wake_mutex_);
            cmd_slot_version_.fetch_add(1, std::memory_order_release);
        }
        wake_cv_.notify_all();
        RCLCPP_DEBUG(this->get_logger(), "Recv JointCmd seq=%lu, joints=%zu", seq, n);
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

    // ---------- 通信线程：事件驱动 + 心跳保活（5ms）----------
    // 收到新命令 → cv 立即唤醒 → 微秒级响应
    // 无命令空闲 → wait_for 5ms 超时 → 心跳维持电机 FOC 模式
    void CommunicationThread(std::shared_ptr<SerialGroup> group)
    {
        constexpr auto heartbeat = std::chrono::microseconds(5000);  // 心跳周期 5ms
        uint64_t last_version = 0;

        while (rclcpp::ok() && group->running) {
            // 1. 从命令槽更新该组所有电机的控制参数（无锁）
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

            // 3. 事件驱动等待：有命令立即返回，无命令等 5ms 心跳
            std::unique_lock<std::mutex> lock(wake_mutex_);
            wake_cv_.wait_for(lock, heartbeat, [&]() {
                return cmd_slot_version_.load(std::memory_order_acquire) != last_version;
            });
            last_version = cmd_slot_version_.load(std::memory_order_acquire);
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
    rclcpp::Subscription<motor_driver::msg::JointCmd>::SharedPtr motor_cmd_sub_;
    rclcpp::Publisher<motor_driver::msg::MotorState>::SharedPtr motor_state_pub_;
    rclcpp::TimerBase::SharedPtr state_timer_;

    std::atomic<uint64_t> recv_count_{0};

    // 零延时唤醒：回调写入命令槽后通过 cv 立即唤醒通信线程
    std::mutex wake_mutex_;
    std::condition_variable wake_cv_;
    std::atomic<uint64_t> cmd_slot_version_{0};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MultiMotorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}


// ros2 topic pub -r 100 /motor_cmd motor_driver/msg/JointCmd "
// header:
//   stamp: {sec: 0, nanosec: 0}
//   frame_id: ''
// joint_names: ['J_arm_r_01']
// torques: [0.1]
// positions: [0.0]
// "
// 注意：kp=kd=0（纯力控模式），mode 保持持久化值（默认 FOC=10）
// positions 可选（缺则填0），torques 可选（缺则填0）