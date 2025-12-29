#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Path Plannner node
        Node(
            package='path_node',
            executable='path_node.py',
            name='path_planner_node',
            output='screen',
        ),
        # USB node
        Node(
            package='usb_node',
            executable='usb_node.py',
            name='usb_node',
            output='screen',
            parameters=[
                {'steer_min_us': 1500},
                {'steer_max_us': 1980},
                {'throttle_min_us': 1100},
                {'throttle_max_us': 1900},
            ],
        ),
        # IMUノード（MPU6050）
        Node(
            package='imu_node',
            executable='mpu6050.py',
            name='mpu6050',
            output='screen'
        ),
        # IMU姿勢推定ノード（Madgwickフィルタ）
        Node(
            package='imu_node',
            executable='imu_node.py',
            name='imu_node',
            output='screen'
        ),
        # ToF node
        Node(
            package='tof_node',
            executable='tof_node.py',
            name='tof_node',
            output='screen'
        ),
    ])
