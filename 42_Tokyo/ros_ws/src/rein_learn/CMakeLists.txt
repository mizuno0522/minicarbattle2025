cmake_minimum_required(VERSION 3.5)
project(rein_learn)

# 必要なパッケージ
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Pythonノードのインストール
install(
  PROGRAMS
    scripts/rl_env.py
    scripts/train_ppo.py
    scripts/eval_ppo.py
    scripts/ctrl_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# launchファイルのインストール
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
# modelファイルのインストール
install(
  DIRECTORY model
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
