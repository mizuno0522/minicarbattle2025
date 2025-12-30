#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Map server
        Node(
            package='map_srv',
            executable='map_srv.py',
            name='map_srv',
            output='screen'
        ),      
        # Sonar sim
        Node(
            package='sonar_sim',
            executable='sonar_sim.py',
            name='sonar_sim',
            output='screen'
        ),
        # AI based Autonomous Driving node
        #Node(
        #    package='ai_drive',
        #    executable='ai_drive.py',
        #    name='ai_drive',
        #    output='screen',
        #),
        # Path Planner node
        Node(
            package='path_node',
            executable='path_node.py',
            name='path_node',
            output='screen'
        ),
        # Vehicle sim
        Node(
            package='vehicle_sim',
            executable='vehicle_sim.py',
            name='vehicle_sim',
            output='screen'
        ),
    ])
