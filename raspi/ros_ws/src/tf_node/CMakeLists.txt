cmake_minimum_required(VERSION 3.5)
project(tf_node)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)


# Pythonノードのインストール
install(PROGRAMS
  scripts/tf_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# パッケージ登録
ament_package()
