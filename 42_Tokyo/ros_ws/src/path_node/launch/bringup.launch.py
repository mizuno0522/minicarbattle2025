#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Sonar node
        Node(
            package='sonar_node',
            executable='sonar_node.py',
            name='sonar_node',
            output='screen',
        ),
        # Path Plannner node
        Node(
            package='path_node',
            executable='path_node.py',
            name='path_planner_node',
            output='screen',
        ),
    ])
