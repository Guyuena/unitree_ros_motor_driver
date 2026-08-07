#pragma once
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include <string>
#include <cmath>
#include <memory>
#include <vector>
#include <chrono>

#define PI 3.1415926f

// ================================================================
// 扩展：包含完整反馈字段，rosnode 不再裸访 data_
// ================================================================
// struct OutputState {
//     uint8_t mode{0};
//     float q{0.0f}, dq{0.0f}, tau{0.0f};
//     int16_t temp{0};
//     uint16_t merror{0};
//     uint8_t correct{0};
// };
struct OutputState {
    uint8_t mode{0};
    float q{0.0f}, dq{0.0f}, tau{0.0f};
    int temp{0};        // <-- 改成 int，和 MotorData 一致
    int merror{0};      // <-- 改成 int
    uint8_t correct{0};
};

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

    // ================================================================
    // 修改：mode 默认 0，且 0 表示"保持当前模式"
    // JointCmd 没有 mode 字段，ROS 侧传 0 时不能覆盖 FOC
    // ================================================================
    void updateCommand(float kp, float kd, float q, float dq, float tau, uint8_t mode = 0)
    {
        const float N = gear_ratio_;

        cmd_.kp  = (kp / (N * N)) / 26.07f;
        cmd_.kd  = (kd / (N * N)) * 100.0f;

        cmd_.q   = q  * N;
        cmd_.dq  = dq * N;
        cmd_.tau = tau / N;

        if (mode != 0) {
            cmd_.mode = mode;
        }
    }

    // ================================================================
    // 修改：返回完整状态（含 temp/merror/correct）
    // ================================================================
    // OutputState getOutputState() const
    // {
    //     return {
    //         data_.mode,
    //         data_.q / gear_ratio_,
    //         data_.dq / gear_ratio_,
    //         data_.tau * gear_ratio_,
    //         data_.temp,
    //         data_.merror,
    //         data_.correct
    //     };
    // }
    OutputState getOutputState() const
    {
        return {
            data_.mode,
            data_.q / gear_ratio_,
            data_.dq / gear_ratio_,
            data_.tau * gear_ratio_,
            data_.temp,      // 现在类型匹配，不窄化
            data_.merror,
            data_.correct
        };
    }
    std::string name_;
    MotorCmd cmd_;
    MotorData data_;
    float gear_ratio_;

private:
    std::shared_ptr<SerialPort> serial_;
    int joint_id_;
};