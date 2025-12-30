cmake_minimum_required(VERSION 3.8)
project(mpc_node)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(wall_state REQUIRED)

# Python モジュールのインストール
ament_python_install_package(${PROJECT_NAME})

# ノードスクリプトのインストール
install(
  PROGRAMS
    scripts/mpc_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
