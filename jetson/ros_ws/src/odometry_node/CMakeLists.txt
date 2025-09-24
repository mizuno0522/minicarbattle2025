cmake_minimum_required(VERSION 3.5)
project(odometry_node)

# 必要なROS2パッケージ
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/odometry_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# パッケージ登録
ament_package()
