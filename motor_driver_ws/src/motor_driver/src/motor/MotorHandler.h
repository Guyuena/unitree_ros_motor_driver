#pragma once
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include <string>
#include <cmath>
#include <memory>
#include <vector>

#define PI 3.1415926

class MotorHandler
{
public:
    MotorHandler(const std::string& name, const std::string& ttyUSB, int joint_id)
        : name_(name), serial_(ttyUSB)
    { 
        cmd_.motorType = MotorType::A1;
        data_.motorType = MotorType::A1;
        cmd_.id = joint_id;
        cmd_.mode = queryMotorMode(MotorType::A1, MotorMode::FOC);
        gear_ratio_ = queryGearRatio(MotorType::A1);

        cmd_.kp = 0.0; cmd_.kd = 0.0;
        cmd_.q = 0.0; cmd_.dq = 0.0; cmd_.tau = 0.0;
    }

    void updateCommand(float kp, float kd, float q, float dq, float tau,uint8_t mode)
    {
        cmd_.kp = kp / (gear_ratio_ * gear_ratio_) / 26.07;
        cmd_.kd = kd / (gear_ratio_ * gear_ratio_) * 100.0;
        cmd_.q = q * PI / 180.0 * gear_ratio_;
        cmd_.dq = dq;
        cmd_.tau = tau;
    }

    void sendRecv()
    {
        rclcpp::Time start = node->now();
        serial_.sendRecv(&cmd_, &data_);
        rclcpp::Time end = node->now();
        rclcpp::Duration duration = end - start;
        RCLCPP_INFO(node->get_logger(), 
                    "sendRecv cost: %.3f ms", duration.seconds() * 1000.0);
    }

    std::string name_;
    MotorCmd cmd_;
    MotorData data_;
    float gear_ratio_;

private:
    SerialPort serial_;
};