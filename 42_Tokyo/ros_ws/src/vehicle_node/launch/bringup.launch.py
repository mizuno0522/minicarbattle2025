#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # ToF Camera node
        Node(
            package='sonar_node',
            executable='sonar_node.py',
            name='sonar_node',
            output='screen'
        ),
        # Path Planner node
        Node(
            package='path_node',
            executable='path_node.py',
            name='path_planner_node',
            output='screen',
        ),
        # Vehicle node
        Node(
            package='vehicle_node',
            executable='vehicle_node.py',
            name='vehicle_node',
            output='screen'
        ),
    ])
