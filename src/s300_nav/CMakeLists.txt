cmake_minimum_required(VERSION 3.8)
project(s300_nav)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_msgs REQUIRED)
add_library(s300_west_door_bt SHARED west_door_bt.cpp)
add_library(s300_escape_bt SHARED escape_bt.cpp)
target_compile_features(s300_west_door_bt PUBLIC cxx_std_17)
target_compile_definitions(s300_west_door_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(s300_west_door_bt behaviortree_cpp geometry_msgs nav_msgs nav2_msgs rclcpp tf2_ros)
target_compile_features(s300_escape_bt PUBLIC cxx_std_17)
target_compile_definitions(s300_escape_bt PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(s300_escape_bt behaviortree_cpp geometry_msgs nav2_msgs nav_msgs rclcpp rclcpp_action tf2_ros)
install(TARGETS s300_west_door_bt s300_escape_bt LIBRARY DESTINATION lib)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)

install(DIRECTORY maps/
  DESTINATION share/${PROJECT_NAME}/maps)

# 端到端验证工具（记录轨迹 + 安全性分析）
install(DIRECTORY tools/
  DESTINATION share/${PROJECT_NAME}/tools
  FILES_MATCHING PATTERN "*.py")

# DWB 单次导航基准测试（rclpy，输出 JSON 指标）
install(PROGRAMS tools/dwb_benchmark.py
  DESTINATION lib/${PROJECT_NAME})

# 按车体间隙限速（nav2.launch.py 的 speed_governor:=true 时启动）
install(PROGRAMS scripts/speed_governor.py
  DESTINATION lib/${PROJECT_NAME})

# 仿真堵转桥：Gazebo 接触传感器 -> /stall_event（真机由底盘驱动发布同名话题）
install(PROGRAMS scripts/sim_stall_bridge.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
