cmake_minimum_required(VERSION 3.8)
project(motor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# include路径
include_directories(
  include
  src/rosnode/common
  src/rosnode/motor
  src/rosnode/rosnode

)
# 链接外部库（设置库目录）
link_directories(lib)
if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "aarch64") 
    set(EXTRA_LIBS libUnitreeMotorSDK_Arm64.so)
else()
    set(EXTRA_LIBS libUnitreeMotorSDK_Linux64.so)
endif()

# ROS2依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 消息接口
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorControl.msg"
  "msg/MotorControlObject.msg"
  "msg/MotorState.msg"
  "msg/MotorStateObject.msg"
  "msg/JointCmd.msg"
  DEPENDENCIES std_msgs
)

# 可执行文件
add_executable(motor_driver_a1 src/rosnode/rosnode.cpp)
target_link_libraries(motor_driver_a1 ${EXTRA_LIBS})
# 关联 ROS2 库,# 链接 ROS2 依赖
ament_target_dependencies(motor_driver_a1
  rclcpp
  std_msgs
)
# 安装可执行文件和 launch 文件
install(TARGETS motor_driver_a1
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# 生成消息头文件 ,使生成的消息类型在可执行文件中可用
rosidl_target_interfaces(motor_driver_a1
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# 导出依赖（供其他包使用消息接口）
ament_export_dependencies(rosidl_default_runtime)
ament_package()