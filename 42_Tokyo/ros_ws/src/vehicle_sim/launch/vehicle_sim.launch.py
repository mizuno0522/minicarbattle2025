#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='vehicle_sim',
            executable='vehicle_sim.py',
            name='vehicle_sim',
            output='screen'
        )
    ])
