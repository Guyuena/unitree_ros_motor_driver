#pragma once
#include <string>
#include <vector>
#include <cstdint>

enum MsgType
{
    UnknownMsgType = 0,
    MotorMoveControl,
    MotorModeModify,
    MotorSyncFrame
};

// 单个电机控制数据
struct MotorCtrl
{
    std::string name;
    float kp;
    float kd;
    float q;
    float dq;
    float tau;
    uint8_t mode; // 新增
};

// 缓存消息
struct Message
{
    MsgType type;
    uint8_t* value;      // 数据缓冲
    size_t capacity;     // 缓冲大小
    size_t usedBytes;    // 已使用字节数
    std::vector<MotorCtrl> motors;
    rclcpp::Time recv_time;           // ✅ 新增：接收时间戳
};