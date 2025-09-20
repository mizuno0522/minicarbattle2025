#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='lidar_node',
            executable='lidar_node.py',
            name='lidar_node',
            output='screen'
        )
    ])
