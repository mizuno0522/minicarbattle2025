cmake_minimum_required(VERSION 3.5)
project(path_node)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)


# Pythonノードのインストール
install(
  PROGRAMS
    scripts/plane_node.py
    scripts/edge_node.py
    scripts/lane_node.py
    scripts/center_node.py
    scripts/mpc_node.py
    DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

