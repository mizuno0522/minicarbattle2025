#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='mpc_node',
            executable='mpc_node.py',
            name='mpc_node',
            output='screen',
            parameters=[
                {'dt': 0.05},
                {'N': 15},
                {'q_y': 10.0},
                {'q_theta': 1.0},
                {'r_omega': 0.1},
                {'omega_max': 1.5},
                {'v_min': 0.0},
                {'v_max': 0.8},
            ]
        ),
    ])
