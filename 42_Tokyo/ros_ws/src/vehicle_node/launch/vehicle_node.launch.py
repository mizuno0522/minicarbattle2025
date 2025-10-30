#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='vehicle_node',
            executable='vehicle_node.py',
            name='vehicle_node',
            output='screen'
        )
    ])
