#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    return LaunchDescription([
        # -----------------------------
        # SensorFusionNode
        # -----------------------------
        Node(
            package='your_package',
            executable='fuse_node.py',
            name='sensor_fusion_node',
            output='screen',
            parameters=[
                {'L_x': 0.10},
                {'d_ref': 0.30},
                {'range_max_valid': 3.0},
                {'alpha_dist': 0.5},
                {'alpha_yaw': 0.5},
                {'update_period': 0.05},
            ]
        ),
    ])
