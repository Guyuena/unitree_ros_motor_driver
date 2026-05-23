
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <deque>
#include <mutex>
#include <map>
#include "../motor/MotorHandler.h"
#include "motor_driver/msg/motor_control.hpp"
#include "motor_driver/msg/motor_state.hpp"
#include "../common/common.h"
#include "iostream"

class MultiMotorNode : public rclcpp::Node
{
public:
    // : Node("multi_motor_node") 表示 调用基类 rclcpp::Node 构造函数，把节点名字设置为 "multi_motor_node"。
    MultiMotorNode() : Node("multi_motor_node")
    {
        // declare_parameter<type>("name", default_value)声明一个 ROS2 参数，并给它默认值。
        // 参数加载
        this->declare_parameter<std::vector<std::string>>("motor_list", std::vector<std::string>{});
        motor_list_ = this->get_parameter("motor_list").as_string_array();
        RCLCPP_INFO(this->get_logger(), "motor_list size: %zu", motor_list_.size());

        for (const auto &name : motor_list_) {
            // 声明每个字段
            this->declare_parameter<std::string>(name + ".ttyUSB", "/dev/ttyUSB");
            this->declare_parameter<int>(name + ".joint_id", 0);
            this->declare_parameter<std::string>(name + ".model", "UNKNOWN");

            // 获取字段
            std::string ttyUSB = this->get_parameter(name + ".ttyUSB").as_string();
            int joint_id = this->get_parameter(name + ".joint_id").as_int();
            std::string model = this->get_parameter(name + ".model").as_string();

            RCLCPP_INFO(this->get_logger(), "Motor %s -> ttyUSB: %s, joint_id: %d, model: %s",
                        name.c_str(), ttyUSB.c_str(), joint_id, model.c_str());
            
            std::cout << "use the port is: " << ttyUSB <<std::endl;
            motors_[name] = std::make_shared<MotorHandler>(name, ttyUSB, joint_id);
        }

        // 消息池初始化
        for(int i = 0; i < 1000; ++i){
            // mQueuePool_ 是消息池队列，用于回收重复使用
            Message msg;
            msg.capacity = 512; // 每条消息最大字节
            msg.value = new uint8_t[msg.capacity];
            msg.usedBytes = 0;
            msg.type = UnknownMsgType;
            mQueuePool_.push_back(msg);
        }

        //ROS2 订阅和发布
        motor_cmd_sub_ = this->create_subscription<motor_driver::msg::MotorControl>(
            "motor_cmd", 100,
            // 回调函数 MotorCmdCb 绑定到节点
            std::bind(&MultiMotorNode::MotorCmdCb, this, std::placeholders::_1));

        motor_state_pub_ = this->create_publisher<motor_driver::msg::MotorState>(
            "motor_state", 100);

        // 高频定时器发送
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5), // 5ms 高频定时器
            // 每到期调用 HighFreqTimerCb
            std::bind(&MultiMotorNode::HighFreqTimerCb, this));
    }

    ~MultiMotorNode()
    {
        for(auto &msg : mQueuePool_){
            delete [] msg.value;
        }
        while(!mMsgQueue_.empty()){
            delete [] mMsgQueue_.front().value;
            mMsgQueue_.pop_front();
        }
    }

private:

    void MotorCmdCb(const motor_driver::msg::MotorControl::SharedPtr msg)
    {
        Message newMsg;
        // 从消息池取空闲消息
        {
            std::lock_guard<std::mutex> lock(mMutex_);
            // 从池子中取出一个空闲 Message
            if(mQueuePool_.empty()){
                // 如果池子空了，就打印错误并返回
                RCLCPP_ERROR(this->get_logger(), "Message pool empty!");
                return;
            }
            newMsg = mQueuePool_.back();
            mQueuePool_.pop_back();
        }

        // 填充消息
        newMsg.type = MotorMoveControl;
        newMsg.usedBytes = 0; //表示消息缓冲区还没有使用
        // 清空之前可能残留的数据   
        newMsg.motors.clear();
        for(const auto &ctrl_obj : msg->motor_control){
            MotorCtrl ctrl;
            ctrl.name = ctrl_obj.name;
            ctrl.kp = ctrl_obj.kp;
            ctrl.kd = ctrl_obj.kd;
            ctrl.q = ctrl_obj.q;
            ctrl.dq = ctrl_obj.dq;
            ctrl.tau = ctrl_obj.tau;
            ctrl.mode = ctrl_obj.mode;
            newMsg.motors.push_back(ctrl);
        }


        newMsg.recv_time = this->now();

        // 打印接收时间（可选）
        RCLCPP_INFO(this->get_logger(), "[Recv] %s command received at stamp: %.3f",
                    msg->motor_control[0].name.c_str(),
                    newMsg.recv_time.seconds());

        {
            std::lock_guard<std::mutex> lock(mMutex_);
            // 放入 消息队列 (mMsgQueue_) 待发送
            mMsgQueue_.push_back(newMsg);
        }
    }

    void HighFreqTimerCb()
    {
        // 新建一个临时 Message 对象，用于从队列中取出待发送消息
        Message msg;
        {
            std::lock_guard<std::mutex> lock(mMutex_);
            if(!mMsgQueue_.empty()){
                // "消息队列" 不空，取出队首 msg
                msg = mMsgQueue_.front();
                mMsgQueue_.pop_front();

                if(msg.type == MotorMoveControl){
                        rclcpp::Time now = this->now();
                        rclcpp::Duration delay = now - msg.recv_time;
                        RCLCPP_INFO(this->get_logger(),
                                    "[Send] Command for motor(s) sent after %.3f ms (recv: %.3f, send: %.3f)",
                                    delay.seconds() * 1000.0,
                                    msg.recv_time.seconds(),
                                    now.seconds());
                }




            } else {
                // 队列空，发送同步帧
                // 如果队列空，则从 "消息池" 取一个空消息，作为 同步帧 (
                if(!mQueuePool_.empty()){
                    msg = mQueuePool_.back();
                    mQueuePool_.pop_back();
                    msg.type = MotorSyncFrame;
                    msg.usedBytes = 0;
                    msg.motors.clear();
                } else {
                    RCLCPP_ERROR(this->get_logger(), "Message pool empty in timer!");
                    return;
                }
            }
        }

        // 下发电机命令
        if(msg.type == MotorMoveControl){
            for(auto &ctrl : msg.motors){
                auto it = motors_.find(ctrl.name);
                if(it != motors_.end()){
                    it->second->updateCommand(ctrl.kp, ctrl.kd, ctrl.q, ctrl.dq, ctrl.tau, ctrl.mode);
                    // it->second->updateCommand(ctrl.kp, ctrl.kd, ctrl.q, ctrl.dq, ctrl.tau);
                }
            }
        }

        // 每个电机发送接收数据
        for(auto &[name, motor] : motors_){
            motor->sendRecv();
        }

        // 发布状态
        motor_driver::msg::MotorState state_msg;
        for(auto &[name, motor] : motors_){
            motor_driver::msg::MotorStateObject state_obj;
            state_obj.name = name;
            state_obj.mode = motor->data_.mode;
            state_obj.q = motor->data_.q / motor->gear_ratio_;
            state_obj.dq = motor->data_.dq / motor->gear_ratio_;
            state_obj.tau = motor->data_.tau;
            state_obj.temp = motor->data_.temp;
            state_obj.merror = motor->data_.merror;
            state_obj.correct = motor->data_.correct;
            // state_obj.foot_force = motor->data_.foot_force;
            // state_obj.lw = motor->data_.lw;
            // state_obj.acc = motor->data_.acc;
            state_msg.motor_state.push_back(state_obj);
        }
        motor_state_pub_->publish(state_msg);

        // 归还消息池
        {
            std::lock_guard<std::mutex> lock(mMutex_);
            msg.motors.clear();
            mQueuePool_.push_back(msg);
        }
    }

private:
    std::vector<std::string> motor_list_;
    std::map<std::string,std::shared_ptr<MotorHandler>> motors_;

    std::deque<Message> mQueuePool_;
    std::deque<Message> mMsgQueue_;
    std::mutex mMutex_;

    rclcpp::Subscription<motor_driver::msg::MotorControl>::SharedPtr motor_cmd_sub_;
    rclcpp::Publisher<motor_driver::msg::MotorState>::SharedPtr motor_state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MultiMotorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

// colcon build --packages-select motor_driver
// ros2 launch motor_driver a1_motor.launch.py
// ros2 interface show motor_driver/msg/MotorControl

// ros2 topic pub -1 /motor_cmd motor_driver/msg/MotorControl "
// motor_control:
// - name: 'J_arm_r_01'
//   mode: 1
//   q: 0.0
//   dq: 0.0
//   tau: 0.05
//   kp: 0.0
//   kd: 0.0
// "
//  ros2 topic pub -r 100 /motor_cmd motor_driver/msg/MotorControl "
// motor_control:
// - name: 'J_arm_r_01'
//   mode: 1
//   q: 0.0
//   dq: 0.0
//   tau: 0.07
//   kp: 0.0
//   kd: 0.0
// "  kp: 0.0
  

// ros2 interface show motor_driver/msg/MotorControl