#!/bin/bash

cd /ros_ws
rm -rf build install log
colcon build
source install/setup.bash

ros2 launch imu_node imu_node.launch.py&
ros2 launch tof_node tof_node.launch.py&
ros2 launch lidar_node lidar_node.launch.py&
