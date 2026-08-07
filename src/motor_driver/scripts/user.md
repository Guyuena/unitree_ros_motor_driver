colcon build --packages-select motor_driver
source install/setup.bash

终端1：启动电机驱动节点

ros2 launch motor_driver a1_motor.launch.py

终端2：启动力控 UI

ros2 run motor_driver force_control_ui.py

![1786114272899](images/user/1786114272899.png)
