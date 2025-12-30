cmake_minimum_required(VERSION 3.5)
project(ai_drive)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/ai_drive.py
    DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# モデルファイルのインストール
install(
  DIRECTORY model
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

