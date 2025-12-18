#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Track node
        Node(
            package='track_sim',
            executable='track_sim.py',
            name='track_sim',
            output='screen'
        ),      
        # Sonar sim
        Node(
            package='sonar_sim',
            executable='sonar_sim.py',
            name='sonar_sim',
            output='screen'
        ),
        # Path Planner node
        Node(
            package='path_node',
            executable='path_node.py',
            name='path_planner_node',
            output='screen',
        ),
        # Vehicle sim
        Node(
            package='vehicle_sim',
            executable='vehicle_sim.py',
            name='vehicle_sim',
            output='screen'
        ),
    ])
