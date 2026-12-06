cmake_minimum_required(VERSION 3.8)
project(s300_sim)

find_package(ament_cmake REQUIRED)

# URDF / xacro
install(DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf)

# Gazebo 世界文件
install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds)

# launch
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)

# 场景生成工具（布局的唯一数据源 + 地图生成器）
install(DIRECTORY tools/
  DESTINATION share/${PROJECT_NAME}/tools
  FILES_MATCHING PATTERN "*.py")

# 仿真数据规范化节点
install(PROGRAMS scripts/gazebo_normalizer.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
