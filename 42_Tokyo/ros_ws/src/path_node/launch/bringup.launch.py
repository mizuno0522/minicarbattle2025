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
                {'min_dist': 0.3},       # m, too close = obstacle
                {'max_dist': 5.0},       # m, too far = ignore
                {'morph_kernel': 3},     # px, noise removal
                {'lane_width': 1.5},     # m, course width
                {'fx': 200.0},           # px, focal length (要キャリブレーション)
                {'floor_delta': 0.10}    # m, deviation from floor to treat as wall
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
                {'smooth_window': 7},          # smoothing window size
                {'roi_top_ratio': 0.0},        # use full height
                {'roi_bottom_ratio': 1.0},
                {'min_row_pixels': 4},         # relaxed thresholds
                {'min_total_pixels': 100},
                {'bin_threshold': 200}         # white threshold for lane interior
            ]
        ),
        # Control node
        Node(
            package='path_node',
            executable='ctrl_node.py',
            name='control_node',
            output='screen',
        ),
    ])
