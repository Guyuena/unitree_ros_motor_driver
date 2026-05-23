#pragma once
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"
#include <string>
#include <cmath>
#include <memory>
#include <vector>
#include <chrono>
#include <iostream>

#define PI 3.1415926

// MotorHandler.h
class MotorHandler {
public:
    // 构造函数：接收串口智能指针，而非独立创建
    MotorHandler(const std::string& name, std::shared_ptr<SerialPort> serial, int joint_id)
        : name_(name), serial_(serial), joint_id_(joint_id)
    {
        cmd_.motorType = MotorType::A1;
        data_.motorType = MotorType::A1;
        cmd_.id = joint_id;
        cmd_.mode = queryMotorMode(MotorType::A1, MotorMode::FOC);
        gear_ratio_ = queryGearRatio(MotorType::A1);
        cmd_.kp = cmd_.kd = 0;
        cmd_.q = cmd_.dq = cmd_.tau = 0;
    }

    void updateCommand(float kp, float kd, float q, float dq, float tau, uint8_t mode)
    {
        cmd_.kp = kp / (gear_ratio_ * gear_ratio_) / 26.07;
        cmd_.kd = kd / (gear_ratio_ * gear_ratio_) * 100.0;
        cmd_.q = q * M_PI / 180.0 * gear_ratio_;
        cmd_.dq = dq;
        cmd_.tau = tau;
        cmd_.mode = mode;
    }


void sendRecv() {


    auto start = std::chrono::steady_clock::now();
    // 
    serial_->sendRecv(&cmd_, &data_);
    // 
    auto end = std::chrono::steady_clock::now();
    auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();    
    std::cout << "sendRecv took " << elapsed_us << " us" << std::endl;

    // std::cout << "Motor: " << name_ 
    //           << " id=" << (int)cmd_.id
    //           << " mode=" << (int)cmd_.mode
    //           << " tau=" << cmd_.tau 
    //           << " q=" << cmd_.q 
    //           << " dq=" << cmd_.dq << std::endl;
    // serial_->sendRecv(&cmd_, &data_);
}
    

    std::string name_;
    MotorCmd cmd_;
    MotorData data_;
    float gear_ratio_;

private:
    std::shared_ptr<SerialPort> serial_;
    int joint_id_;
};