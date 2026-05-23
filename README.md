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
  
```

