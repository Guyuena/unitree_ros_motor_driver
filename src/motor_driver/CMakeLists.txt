cmake_minimum_required(VERSION 3.8)
project(motor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(
  include
  src/rosnode/common
  src/rosnode/motor
  src/rosnode/rosnode
)

link_directories(lib)
if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "aarch64") 
    set(EXTRA_LIBS libUnitreeMotorSDK_Arm64.so)
else()
    set(EXTRA_LIBS libUnitreeMotorSDK_Linux64.so)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)          # 标准消息包
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointCmd.msg"
  "msg/MotorState.msg"
  "msg/MotorStateObject.msg"
  DEPENDENCIES std_msgs
)

add_executable(motor_driver_a1 src/rosnode/rosnode.cpp)

# ========== 关键修复 ==========
# 显式链接外部库和 ROS2 依赖，确保 include 路径正确传递
target_link_libraries(motor_driver_a1 
    ${EXTRA_LIBS}
)

target_include_directories(motor_driver_a1 PUBLIC
    ${rclcpp_INCLUDE_DIRS}
    ${std_msgs_INCLUDE_DIRS}
    ${sensor_msgs_INCLUDE_DIRS}            # <-- 显式添加 sensor_msgs 头文件路径
)

ament_target_dependencies(motor_driver_a1
    rclcpp
    std_msgs
    sensor_msgs
)

rosidl_target_interfaces(motor_driver_a1
    ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

install(TARGETS motor_driver_a1
    DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/force_control_ui.py
    DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()