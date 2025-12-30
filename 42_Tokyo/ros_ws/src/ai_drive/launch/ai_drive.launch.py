#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # AI based Autonomous Driving node
        Node(
            package='ai_drive',
            executable='ai_drive.py',
            name='ai_drive',
            output='screen',
        ),
    ])
