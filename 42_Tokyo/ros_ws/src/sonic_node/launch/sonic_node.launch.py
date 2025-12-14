#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='sonic_node',
            executable='sonic_node.py',
            name='sonic_node',
            output='screen'
        )
    ])
