#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # ToF Camera node
        Node(
            package='tof_node',
            executable='tof_node.py',
            name='tof_node',
            output='screen'
        ),
        # DepthLaneMask node
        Node(
            package='path_node',
            executable='lane_node.py',
            name='lane_mask_node',
            output='screen',
            parameters=[
                {'min_dist': 1.0},     # m, too close = obstacle
                {'max_dist': 2.0},     # m, too far = ignore
                {'morph_kernel': 3}    # px, noise removal
            ]
        ),
        # CenterlinePlanner node
        Node(
            package='path_node',
            executable='center_node.py',
            name='centerline_planner_node',
            output='screen',
            parameters=[
                {'grid_resolution': 0.05},     # m/px
                {'arc_resample_m': 0.2},       # resample step in meters
                {'skeleton_window': 7}         # smoothing window size
            ]
        ),
        # MPC node
        Node(
            package='path_node',
            executable='mpc_node.py',
            name='model_predictive_control',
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
        # Vehicle node
        Node(
            package='vehicle_node',
            executable='vehicle_node.py',
            name='vehicle_node',
            output='screen'
        ),
    ])
