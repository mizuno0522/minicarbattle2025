#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # ToF Cameraノード
        Node(
            package='tof_node',
            executable='tof_node.py',
            name='tof_node',
            output='screen'
        ),
        # Edge detector node
        Node(
            package='path_node',
            executable='edge_node.py',
            name='edge_detector_node',
            output='screen',
            parameters=[
                {'sobel_ksize': 3},
                {'grad_thresh': 50.0},
                {'blur_ksize': 3}
            ],
            remappings=[
                ('/camera/depth/image_raw', '/tof_camera/depth/image_raw')
            ]
        ),
        # Plane estimator node
        Node(
            package='path_node',
            executable='plane_node.py',
            name='plane_estimator_node',
            output='screen',
            parameters=[
                {'ransac_distance_threshold': 0.02},
                {'ransac_n': 3},
                {'num_iterations': 3000},
                {'up_axis': [0.0, 0.0, 1.0]},
                {'up_angle_max_deg': 20.0}
            ],
            remappings=[
                ('/camera/point_cloud', '/tof_camera/point_cloud')
            ]
        ),
        # Fusion Lane node
        Node(
            package='path_node',
            executable='lane_node.py',
            name='fusion_lane_node',
            output='screen',
            parameters=[
                {'grid_resolution': 0.05},
                {'grid_width': 200},
                {'grid_height': 200},
                {'robot_radius': 0.25},
                {'safety_margin': 0.10},
                {'dilate_kernel': 5},
                {'erode_kernel': 3}
            ]
        ),
        # Centerline planner node
        Node(
            package='path_node',
            executable='center_node.py',
            name='centerline_planner_node',
            output='screen',
            parameters=[
                {'skeleton_prune_minlen_px': 10},
                {'arc_resample_m': 0.2},
                {'grid_resolution': 0.05},
                {'forward_select_angle_deg': 60.0}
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
        # Vehicleノード
        Node(
            package='vehicle_node',
            executable='vehicle_node.py',
            name='vehicle_node',
            output='screen'
        ),
    ])
