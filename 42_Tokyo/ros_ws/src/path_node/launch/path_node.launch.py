#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mapless_lane_mpc',
            executable='lane_estimator_node',
            name='lane_estimator',
            output='screen',
            parameters=[
                {'fx': 300.0},
                {'fy': 300.0},
                {'cx': 160.0},
                {'cy': 120.0},
                {'roi_ratio': 0.5},
            ]
        ),
        Node(
            package='mapless_lane_mpc',
            executable='mpc_controller_node',
            name='mpc_controller',
            output='screen',
            parameters=[
                {'horizon': 15},
                {'dt': 0.05},
                {'wheelbase': 0.26},
                {'w_e_y': 10.0},
                {'w_e_psi': 5.0},
                {'w_v_err': 3.0},
                {'w_r': 1.0},
                {'w_du': 0.5},
                {'steer_lim': 0.52},          # ~30 deg
                {'steer_rate_lim': 2.09},     # ~120 deg/s
                {'v_max': 2.0},
                {'v_min': 0.0},
                {'a_max': 1.5},
                {'kappa_speed_coeff': 3.0},
                {'obs_buffer': 0.6},
            ]
        ),
    ])
