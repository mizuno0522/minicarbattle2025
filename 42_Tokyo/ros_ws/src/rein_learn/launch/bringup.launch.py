#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # -------------------------
        # Map server
        # -------------------------
        Node(
            package='map_srv',
            executable='map_srv.py',
            name='map_srv',
            output='screen'
        ),
        Node(
            package='map_srv',
            executable='track_visualizer.py',
            name='track_visualizer',
            output='screen',
            parameters=[
                {'frame_id': 'map'},
                {'max_markers': 1000},
                {'scale': 0.05},
                {'v_min': 0.1},
                {'v_max': 1.0},
            ]
        ),
        
        # -------------------------
        # Vehicle simulator
        # -------------------------
        Node(
            package='vehicle_sim',
            executable='vehicle_sim.py',
            name='vehicle_sim',
            output='screen'
        ),

        # -------------------------
        # IMU Simulator
        # -------------------------
        Node(
            package='imu_node',
            executable='imu_sim.py',
            name='imu_sim',
            output='screen'
        ),
        
        # -------------------------
        # Odometry（TF: odom→base_link）
        # -------------------------
        Node(
            package='odometry',
            executable='odometry.py',
            name='odometry',
            output='screen',
            parameters=[
                {'yaw_filter_alpha': 0.2},
                {'vel_time_constant': 0.15},
                {'sensor_delay': 0.02},
            ]
        ),
    ])
