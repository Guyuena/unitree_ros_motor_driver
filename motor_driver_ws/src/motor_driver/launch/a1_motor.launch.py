import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    # 获取当前的 LD_LIBRARY_PATH（ROS 2 已设置好的）
    current_ld_path = os.environ.get('LD_LIBRARY_PATH', '')
    # 追加你的 SDK 库路径（确保你的库路径在最前面，优先使用）
    sdk_lib_path = '/home/sunrise/motor_driver_ws/src/motor_driver/lib'
    new_ld_path = f"{sdk_lib_path}:{current_ld_path}" if current_ld_path else sdk_lib_path

    return LaunchDescription([
        SetEnvironmentVariable('LD_LIBRARY_PATH', new_ld_path),
        
        Node(
            package='motor_driver',
            executable='motor_driver_a1',
            name='motor_driver_a1',
            output='screen',
            parameters=[
                '/home/sunrise/motor_driver_ws/src/motor_driver/config/motor_config.yaml'
            ]
        )
    ])