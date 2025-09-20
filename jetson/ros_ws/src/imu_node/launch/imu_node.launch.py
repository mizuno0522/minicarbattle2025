#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # IMUノード（MPU6050）
        Node(
            package='imu_node',
            executable='mpu6050_imu_node.py',
            name='mpu6050_imu_node',
            output='screen'
        ),

        # 姿勢推定ノード（Madgwickフィルタ）
        Node(
            package='imu_node',
            executable='imu_filter_node.py',
            name='imu_filter_node',
            output='screen'
        )
    ])
