cmake_minimum_required(VERSION 3.8)
project(wall_state)

# メッセージ生成
find_package(rosidl_default_generators REQUIRED)

# Python ノード用
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# ---- ここで msg を登録 ----
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WallState.msg"
  "msg/WallFollowMode.msg"
)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/wall_state_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# msgファイルのインストール
install(
  DIRECTORY msg
  DESTINATION share/${PROJECT_NAME}
)

# 依存関係
ament_package()
