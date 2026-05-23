#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <mutex>
#include <map>
#include <vector>
#include <thread>
#include <chrono>
#include <atomic>
#include "../motor/MotorHandler.h"
#include "motor_driver/msg/motor_control.hpp"
#include "motor_driver/msg/motor_state.hpp"
#include "../common/common.h"
#include "iostream"

// 一组串口上的电机集合
struct SerialGroup {
    std::string port_name;                          // 串口设备路径
    std::shared_ptr<SerialPort> serial;             // 共享串口对象
    std::vector<std::shared_ptr<MotorHandler>> motors; // 该串口上的电机列表
    std::thread thread;                             // 通信线程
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

        // 临时存储：电机名 -> (串口, ID, 模型)
        struct MotorConfig {
            std::string tty;
            int joint_id;
            std::string model;
        };
        std::map<std::string, MotorConfig> motor_configs;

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
        std::map<std::string, std::vector<std::pair<std::string, int>>> group_map; // tty -> [(name, joint_id)]
        for (const auto& [name, cfg] : motor_configs) {
            group_map[cfg.tty].emplace_back(name, cfg.joint_id);
        }

        // 为每个串口创建 SerialGroup
        for (const auto& [tty, motor_infos] : group_map) {
            auto group = std::make_shared<SerialGroup>(tty);
            for (const auto& [name, joint_id] : motor_infos) {
                // 创建 MotorHandler，传入共享的串口对象
                auto motor = std::make_shared<MotorHandler>(name, group->serial, joint_id);
                group->motors.push_back(motor);
                motors_[name] = motor;
                
                // 初始化共享命令/状态
                MotorCommand cmd;
                cmd.mode = 0; cmd.kp = cmd.kd = cmd.q = cmd.dq = cmd.tau = 0;
                cmd.stamp = this->now();
                shared_commands_[name] = cmd;
                
                MotorState state;
                state.mode = 0; state.q = state.dq = state.tau = 0;
                state.temp = 0; state.merror = 0; state.correct = 0;
                shared_states_[name] = state;
            }
            // 启动该串口的通信线程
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

    ~MultiMotorNode() {
        // serial_groups_ 析构时会停止线程
    }

private:
    struct MotorCommand {
        uint8_t mode;
        float kp, kd, q, dq, tau;
        rclcpp::Time stamp;
        uint64_t seq;       
    };
    
    struct MotorState {
        uint8_t mode;
        float q, dq, tau;
        int16_t temp;
        uint16_t merror;
        uint8_t correct;
    };

    // ---------- 订阅回调：只更新共享命令 ----------
    void MotorCmdCb(const motor_driver::msg::MotorControl::SharedPtr msg)
    {
        uint64_t seq = recv_count_.fetch_add(1) + 1;  // 自增序号
        {
            std::lock_guard<std::mutex> lock(cmd_mutex_);
            for (const auto &ctrl : msg->motor_control) {
                auto it = shared_commands_.find(ctrl.name);
                if (it != shared_commands_.end()) {
                    it->second.mode = ctrl.mode;
                    it->second.kp = ctrl.kp;
                    it->second.kd = ctrl.kd;
                    it->second.q = ctrl.q;
                    it->second.dq = ctrl.dq;
                    it->second.tau = ctrl.tau;
                    it->second.stamp = this->now();
                    it->second.seq = seq;   // 记录序号
                }
            }
        }
        RCLCPP_DEBUG(this->get_logger(), "Recv seq=%lu", seq);
    }

    // ---------- 状态发布定时器 ----------
    void PublishStateCb()
    {
        motor_driver::msg::MotorState state_msg;
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (const auto& [name, state] : shared_states_) {
            motor_driver::msg::MotorStateObject obj;
            obj.name = name;
            obj.mode = state.mode;
            obj.q = state.q;
            obj.dq = state.dq;
            obj.tau = state.tau;
            obj.temp = state.temp;
            obj.merror = state.merror;
            obj.correct = state.correct;
            state_msg.motor_state.push_back(obj);
        }
        motor_state_pub_->publish(state_msg);
    }

    // ---------- 通信线程：每个串口独立运行 ----------
    void CommunicationThread(std::shared_ptr<SerialGroup> group)
    {
        const std::chrono::microseconds period(5000); // 5ms = 200Hz
        auto next_time = std::chrono::steady_clock::now();
        
        while (rclcpp::ok() && group->running) {
            // 1. 拷贝该组所有电机的最新命令
            std::map<std::string, MotorCommand> local_cmds;
            {
                std::lock_guard<std::mutex> lock(cmd_mutex_);
                for (auto& motor : group->motors) {
                    auto it = shared_commands_.find(motor->name_);
                    if (it != shared_commands_.end()) {
                        local_cmds[motor->name_] = it->second;
                    }
                }
            }
            
            // 2. 逐个电机更新命令并执行 sendRecv
            // for (auto& motor : group->motors) {
            //     auto it = local_cmds.find(motor->name_);
            //     if (it != local_cmds.end()) {
            //         const auto& cmd = it->second;
            //         motor->updateCommand(cmd.kp, cmd.kd, cmd.q, cmd.dq, cmd.tau, cmd.mode);
            //     } 
            //     // else {
            //     //     // 无命令时发送零命令（安全模式）
            //     //     motor->updateCommand(0, 0, 0, 0, 0, 0);
            //     // }
            //     motor->sendRecv();  // 阻塞，但只影响当前串口组
            // }
            // 2. 逐个电机更新命令并执行 sendRecv
            for (auto& motor : group->motors) {
                auto it = local_cmds.find(motor->name_);
                if (it != local_cmds.end()) {
                    const auto& cmd = it->second;
                    motor->updateCommand(cmd.kp, cmd.kd, cmd.q, cmd.dq, cmd.tau, cmd.mode);
                    
                    // 计算耗时（仅当命令有效时）
                    rclcpp::Time now = this->now();
                    rclcpp::Duration delay = now - cmd.stamp;
                    RCLCPP_INFO(this->get_logger(),
                                "[%s] Command from stamp %.3f seq=%lu, to send delay: %.3f ms",
                                motor->name_.c_str(),
                                cmd.stamp.seconds(),
                                cmd.seq,
                                delay.seconds() * 1000.0);
                }
                motor->sendRecv();
            }
            // 3. 更新该组电机的状态到共享区
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                for (auto& motor : group->motors) {
                    auto& state = shared_states_[motor->name_];
                    state.mode = motor->data_.mode;
                    state.q = motor->data_.q / motor->gear_ratio_;
                    state.dq = motor->data_.dq / motor->gear_ratio_;
                    state.tau = motor->data_.tau;
                    state.temp = motor->data_.temp;
                    state.merror = motor->data_.merror;
                    state.correct = motor->data_.correct;
                }
            }
            
            // 4. 精确延时
            next_time += period;
            std::this_thread::sleep_until(next_time);
        }
    }

private:
    std::vector<std::string> motor_list_;
    std::map<std::string, std::shared_ptr<MotorHandler>> motors_;
    std::vector<std::shared_ptr<SerialGroup>> serial_groups_;
    
    // 共享数据
    std::map<std::string, MotorCommand> shared_commands_;
    std::map<std::string, MotorState> shared_states_;
    std::mutex cmd_mutex_;
    std::mutex state_mutex_;
    
    // ROS2 通信
    rclcpp::Subscription<motor_driver::msg::MotorControl>::SharedPtr motor_cmd_sub_;
    rclcpp::Publisher<motor_driver::msg::MotorState>::SharedPtr motor_state_pub_;
    rclcpp::TimerBase::SharedPtr state_timer_;

    std::atomic<uint64_t> recv_count_{0};   // 接收到的消息总数
    std::atomic<uint64_t> send_count_{0};   // 实际发送的消息总数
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