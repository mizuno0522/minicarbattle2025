#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='track_node',
            executable='track_node.py',
            name='track_node',
            output='screen'
        )
    ])
