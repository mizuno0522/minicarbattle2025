#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fuse_node',
            executable='fuse_node.py',
            name='fuse_node',
            output='screen'
        )
    ])
