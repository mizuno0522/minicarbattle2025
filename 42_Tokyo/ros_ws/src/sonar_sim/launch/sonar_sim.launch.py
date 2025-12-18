#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='sonar_sim',
            executable='sonar_sim.py',
            name='sonar_sim',
            output='screen'
        )
    ])
