#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # IMUノード（MPU6050）
        Node(
            package='imu_node',
            executable='imu_node.py',
            name='imu_node',
            output='screen'
        ),
        # 姿勢推定ノード（Madgwickフィルタ）
        Node(
            package='imu_node',
            executable='imu_filter.py',
            name='imu_filter',
            output='screen'
        ),
        # オドメトリノード
        Node(
            package='odometry_node',
            executable='odometry_node.py',
            name='odometry_node',
            output='screen'
        ),
        # センサフュージョン
        Node(
            package='fuse_node',
            executable='fuse_node.py',
            name='fuse_node',
            output='screen'
        ),
    ])
