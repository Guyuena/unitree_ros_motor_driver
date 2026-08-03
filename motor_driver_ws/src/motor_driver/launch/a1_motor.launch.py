import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('motor_driver')
    # install/motor_driver/share/motor_driver → 回退 4 级到 workspace 根目录
    ws_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(pkg_share))))

    current_ld_path = os.environ.get('LD_LIBRARY_PATH', '')
    sdk_lib_path = os.path.join(ws_root, 'src', 'motor_driver', 'lib')
    config_path = os.path.join(ws_root, 'src', 'motor_driver', 'config', 'motor_config.yaml')
    new_ld_path = f"{sdk_lib_path}:{current_ld_path}" if current_ld_path else sdk_lib_path

    return LaunchDescription([
        SetEnvironmentVariable('LD_LIBRARY_PATH', new_ld_path),

        Node(
            package='motor_driver',
            executable='motor_driver_a1',
            name='motor_driver_a1',
            output='screen',
            parameters=[config_path]
        )
    ])