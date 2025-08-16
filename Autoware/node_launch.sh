#!/bin/bash

# 権限設定
sudo chmod 666 /dev/ttyUSB0
sudo chmod 666 /dev/i2c-1
sudo chmod 666 /dev/video0
sudo chmod +x ~/catkin_ws/src/imu_node/scripts/mpu6050_imu_node.py
sudo chmod +x ~/catkin_ws/src/imu_node/scripts/imu_filter_node.py

# 環境変数設定
source ~/catkin_ws/devel/setup.bash

# NODEを起動
roslaunch rplidar_ros rplidar.launch&
roslaunch imu_node imu_node.launch&
roslaunch usb_cam usb_cam.launch&
rosrun rqt_image_view rqt_image_view&

# NODEリスト表示
rosnode list
