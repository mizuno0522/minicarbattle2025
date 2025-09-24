cmake_minimum_required(VERSION 3.5)
project(fuse_node)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)


# Pythonノードのインストール
install(
  PROGRAMS
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

