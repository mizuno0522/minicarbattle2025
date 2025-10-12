#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Odometryノード
        Node(
            package='odometry_node',
            executable='odometry_node.py',
            name='odometry_node',
            output='screen'
        )
    ])
