#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='usb_node',
            executable='usb_node.py',
            name='usb_node',
            output='screen'
        )
    ])
