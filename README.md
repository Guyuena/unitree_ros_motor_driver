# unitree_ros_motor_driver
宇树电机ROS2驱动

这里只使用一个A1电机测试，使用的是arm64平台，ros2，humble，使用宇树官方的RS485接收器
1、编译
source /opt/ros/humble/setup.bash
colcon build --packages-select motor_driver

2、测试,注意根据自己的串口设备符号进行配置
motor_driver_ws\src\motor_driver\config\motor_config.yaml
比如当前设备串口符合如下
![alt text](image.png)
电机使用ttyUSB0，节点ID0
![alt text](image-1.png)



(1) source install/setup.bash

(2)ros2 launch motor_driver a1_motor.launch.py

(3)新开个终端界面

(4)source install/setup.bash

(5)测试话题是否能控制电机

(6)

```bash
 ros2 topic pub -1 /motor_cmd motor_driver/msg/MotorControl "
motor_control:
- name: 'J_arm_r_01'
  mode: 10
  q: 0.0
  dq: 0.0
  tau: 0.08
  kp: 0.0
  kd: 0.0"
  
```





```bash
# 1. 确认消息类型
ros2 interface show motor_driver/msg/JointCmd
```







# 运行输出

```bash
[motor_driver_a1-1] [WARNING] SerialPort::recv, unblock version, wait time out
[motor_driver_a1-1] [WARNING] motor id=0 does not reply

```

程序会尝试发送广播命令。你可能会看到警告，这是正常的：

### 重要概念：转子端 vs 输出端

- `宇树A1电机使用手册.pdf` 和 `宇树A1电机数据手册.pdf` 明确指出，A1 电机的减速比约为 **9.1** (或 9)。
- 所有的控制指令（`Pos`, `W`, `K_P`, `K_W`）都是发送给**减速器前的电机转子**的，而不是最终的输出轴 4。
- 因此，要让**输出轴**转 1 圈 (6.28 弧度)，你需要命令**电机转子**转 `6.28 * 9.1` 弧度 5。

![image-20260712100248408](D:\unitree_dev\unitree_ros_motor_driver\images\image-20260712100248408.png)

![image-20260801135758231](D:\unitree_dev\unitree_ros_motor_driver\images\image-20260801135758231.png)

### 调参

**cmd.kp & cmd.kd调参**：
 **cmd.kp**从很小的值（0.001开始），如果刚开始扭矩太大导致电机响应太快，则减小cmd.kp，如果电机转速太慢，则增大cmd.kp
 **cmd.kd**大致为cmd.kp的10倍，如果最后到达目标圈数的时候存在震荡，则增大cmd.kd



