#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <map>
#include <vector>
#include <thread>
#include <chrono>
#include <atomic>
#include "../motor/MotorHandler.h"
#include "motor_driver/msg/joint_cmd.hpp"
#include "motor_driver/msg/motor_state.hpp"
#include <sensor_msgs/msg/joint_state.hpp>


// ================================================================
// 命令槽：订阅线程写入，通信线程每周期无锁读取
// ================================================================
struct CommandSlot {
    float kp{0}, kd{0}, q{0}, dq{0}, tau{0};
    uint8_t mode{10};   // FOC 模式（A1 电机 firmware code=10），避免 0=BRAKE 误刹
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
// 一组串口上的电机集合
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

        cmd_slots_.resize(motor_list_.size());
        state_slots_.resize(motor_list_.size());
        for (size_t i = 0; i < motor_list_.size(); i++) {
            motor_name_to_idx_[motor_list_[i]] = i;
        }

        for (const auto &name : motor_list_) {
            this->declare_parameter<std::string>(name + ".ttyUSB", "/dev/ttyUSB0");
            this->declare_parameter<int>(name + ".joint_id", 0);
            this->declare_parameter<std::string>(name + ".model", "A1");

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
            group->thread = std::thread(&MultiMotorNode::CommunicationThread, this, group);
            serial_groups_.push_back(group);
        }

        // ---------- 3. ROS2 订阅与发布 ----------
        motor_cmd_sub_ = this->create_subscription<motor_driver::msg::JointCmd>(
            "motor_cmd", 10,
            std::bind(&MultiMotorNode::MotorCmdCb, this, std::placeholders::_1));

        // 标准状态：给运控/状态估计/RViz
        joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "joint_states", 10);

        // 诊断状态：给调试/监控（含 mode/temp/merror/correct）
        motor_state_pub_ = this->create_publisher<motor_driver::msg::MotorState>(
            "motor_state", 10);

        state_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&MultiMotorNode::PublishStateCb, this));
    }

    ~MultiMotorNode() = default;

private:
    // ================================================================
    // 【核心修改】JointCmd → 命令槽
    // joint_names[i] 对应 torques[i] 和 positions[i]
    // 纯力控：kp=0, kd=0, dq=0, mode=0(保持FOC)
    // ================================================================
    void MotorCmdCb(const motor_driver::msg::JointCmd::SharedPtr msg)
    {
        uint64_t seq = recv_count_.fetch_add(1) + 1;
        size_t n  = msg->joint_names.size();
        size_t nt = msg->torques.size();
        size_t np = msg->positions.size();

        if (nt != n || np != n) {
            RCLCPP_WARN(this->get_logger(),
                        "JointCmd size mismatch: names=%zu, torques=%zu, positions=%zu",
                        n, nt, np);
        }

        for (size_t i = 0; i < n; i++) {
            const auto& name = msg->joint_names[i];
            float tau = (i < nt) ? static_cast<float>(msg->torques[i])   : 0.0f;
            float q   = (i < np) ? static_cast<float>(msg->positions[i]) : 0.0f;

            auto it = motor_name_to_idx_.find(name);
            if (it == motor_name_to_idx_.end()) {
                RCLCPP_WARN_ONCE(this->get_logger(),
                                 "JointCmd unknown motor: '%s'", name.c_str());
                continue;
            }

            auto& slot = cmd_slots_[it->second];
            slot.kp  = 0.0f;      // 纯力控
            slot.kd  = 0.0f;      // 纯力控
            slot.dq  = 0.0f;      // 无速度前馈
            slot.q   = q;         // positions → q（kp=0 时不影响输出）
            slot.tau = tau;       // torques → tau
            slot.mode = 0;        // 0 = 保持当前 FOC 模式（MotorHandler 里防覆盖）
            slot.stamp = this->now();

            RCLCPP_DEBUG(this->get_logger(), "Cmd -> %s tau=%.4f q=%.4f", name.c_str(), tau, q);
        }
        RCLCPP_DEBUG(this->get_logger(), "Recv JointCmd seq=%lu, joints=%zu", seq, n);
    }

    // ---------- 状态发布定时器（10ms = 100Hz）：同时发两个话题 ----------
    void PublishStateCb()
    {
        // 1. 标准 sensor_msgs/JointState
        sensor_msgs::msg::JointState js;
        js.header.stamp = this->now();
        js.header.frame_id = "";

        // 2. 诊断 motor_driver/MotorState
        motor_driver::msg::MotorState diag;

        for (size_t i = 0; i < motor_list_.size(); i++) {
            const auto& slot = state_slots_[i];

            // --- JointState ---
            js.name.push_back(motor_list_[i]);
            js.position.push_back(static_cast<double>(slot.q));
            js.velocity.push_back(static_cast<double>(slot.dq));
            js.effort.push_back(static_cast<double>(slot.tau));

            // --- MotorState（诊断）---
            motor_driver::msg::MotorStateObject obj;
            obj.name    = motor_list_[i];
            obj.mode    = slot.mode;
            obj.q       = slot.q;
            obj.dq      = slot.dq;
            obj.tau     = slot.tau;
            obj.temp    = slot.temp;
            obj.merror  = slot.merror;
            obj.correct = slot.correct;
            diag.motor_state.push_back(obj);
        }

        joint_state_pub_->publish(js);
        motor_state_pub_->publish(diag);
    }

    // ---------- 通信线程（200Hz 固定基时序） ----------
    void CommunicationThread(std::shared_ptr<SerialGroup> group)
    {
        constexpr auto period = std::chrono::microseconds(5000);  // 5ms ≡ 200Hz
        auto base = std::chrono::steady_clock::now();
        uint64_t cycle = 0;

        while (rclcpp::ok() && group->running) {
            // 1. 从命令槽更新电机控制参数
            for (auto& motor : group->motors) {
                auto idx_it = motor_name_to_idx_.find(motor->name_);
                if (idx_it == motor_name_to_idx_.end())
                    continue;

                const auto& slot = cmd_slots_[idx_it->second];
                motor->updateCommand(slot.kp, slot.kd, slot.q, slot.dq, slot.tau, slot.mode);
            }

            // 2. 逐个电机收发（捕获串口异常防止进程崩溃）
            try {
                for (auto& motor : group->motors) {
                    bool ok = group->serial->sendRecv(&motor->cmd_, &motor->data_);

                    auto idx_it = motor_name_to_idx_.find(motor->name_);
                    if (idx_it == motor_name_to_idx_.end())
                        continue;

                    if (ok && motor->data_.correct) {
                        // 使用 MotorHandler::getOutputState() 做反向换算
                        auto out = motor->getOutputState();
                        auto& state = state_slots_[idx_it->second];
                        state.mode    = out.mode;
                        state.q       = out.q;
                        state.dq      = out.dq;
                        state.tau     = out.tau;
                        state.temp    = out.temp;
                        state.merror  = out.merror;
                        state.correct = out.correct;
                    } else {
                        RCLCPP_DEBUG(this->get_logger(), "%s sendRecv fail (ok=%d correct=%d)",
                                     motor->name_.c_str(), ok, motor->data_.correct);
                    }
                }
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "%s serial exception: %s, pausing 100ms",
                             group->port_name.c_str(), e.what());
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }

            // 3. 固定基时序
            cycle++;
            auto next = base + period * cycle;
            std::this_thread::sleep_until(next);
        }
    }

private:
    std::vector<std::string> motor_list_;
    std::map<std::string, std::shared_ptr<MotorHandler>> motors_;
    std::vector<std::shared_ptr<SerialGroup>> serial_groups_;

    std::vector<CommandSlot> cmd_slots_;
    std::vector<StateSlot>   state_slots_;
    std::map<std::string, size_t> motor_name_to_idx_;

    rclcpp::Subscription<motor_driver::msg::JointCmd>::SharedPtr motor_cmd_sub_;
    // 诊断 MotorState（给调试/监控）
    rclcpp::Publisher<motor_driver::msg::MotorState>::SharedPtr motor_state_pub_;
    // 标准 JointState（给运控/状态估计）
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;   // <-- 补上这个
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

