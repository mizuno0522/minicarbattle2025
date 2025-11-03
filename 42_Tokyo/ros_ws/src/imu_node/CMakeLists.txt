cmake_minimum_required(VERSION 3.5)
project(imu_node)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Pythonノードのインストール
install(PROGRAMS
  scripts/imu_node.py
  scripts/imu_filter.py
  scripts/madgwick_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# パッケージ登録
ament_package()
