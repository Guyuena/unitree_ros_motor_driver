#pragma once
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include <string>
#include <cmath>
#include <memory>
#include <vector>
#include <chrono>

#define PI 3.1415926f

// SDK 的 MotorCmd 字段
//   tau: 输出端 Nm
//   dq:  输出端 rad/s
//   q:   输出端 rad
//   kp:  输出端刚度系数
//   kd:  输出端阻尼系数
// SDK 内部通过 get_motor_send_data() 调用 queryGearRatio()


class MotorHandler {
public:
    MotorHandler(const std::string& name, std::shared_ptr<SerialPort> serial, int joint_id)
        : name_(name), serial_(serial), joint_id_(joint_id)
    {
        cmd_.motorType = MotorType::A1;
        data_.motorType = MotorType::A1;
        cmd_.id = joint_id;
        cmd_.mode = queryMotorMode(MotorType::A1, MotorMode::FOC);
        gear_ratio_ = queryGearRatio(MotorType::A1);   // A1约9.1

        cmd_.kp = cmd_.kd = 0;
        cmd_.q = cmd_.dq = cmd_.tau = 0;
    }

    // 输入参数全部是"关节输出端"物理量：
    //   q  [rad]，dq [rad/s]，tau [Nm]，kp [Nm/rad]，kd [Nm/(rad/s)]
    void updateCommand(float kp, float kd, float q, float dq, float tau, uint8_t mode)
    {
        const float N = gear_ratio_;

        // A1/B1电机专属的"magic number"，叠加在gear_ratio²换算之上
        cmd_.kp  = (kp / (N * N)) / 26.07f;
        cmd_.kd  = (kd / (N * N)) * 100.0f;

        cmd_.q   = q  * N;     // output rad -> rotor rad（如果q本来就是弧度，不需要再乘PI/180）
        cmd_.dq  = dq * N;     // output rad/s -> rotor rad/s
        cmd_.tau = tau / N;    // output Nm -> rotor Nm

        cmd_.mode = mode;
    }

    // 读反馈时的反向换算，同样不能漏
    struct OutputState { float q, dq, tau; };
    OutputState getOutputState() const
    {
        return { data_.q / gear_ratio_, data_.dq / gear_ratio_, data_.tau * gear_ratio_ };
    }

    std::string name_;
    MotorCmd cmd_;
    MotorData data_;
    float gear_ratio_;

private:
    std::shared_ptr<SerialPort> serial_;
    int joint_id_;
};