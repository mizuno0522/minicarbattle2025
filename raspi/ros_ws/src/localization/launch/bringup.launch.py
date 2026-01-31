#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

# --- 静的なTF (base_link と センサーの位置関係) ---
static_tf_imu = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='static_tf_imu',
    arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'base_link', 'imu_link']
)

static_tf_lidar = Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='static_tf_lidar',
    arguments=['-0.1', '0.0', '0.2', '0.0', '0.0', '0.0', 'base_link', 'laser']
)

def generate_launch_description():
    pkg_path = get_package_share_directory('localization')
    ekf_config = os.path.join(pkg_path, 'config', 'ekf.yaml')
    slam_config = os.path.join(pkg_path, 'config', 'slam_toolbox.yaml')

    return LaunchDescription([
        
        # =========================================
        # 1. ハードウェア・センサードライバ (bringup)
        # =========================================

        # Remote Control mode
        Node(
            package='rc_mode',
            executable='rc_mode.py',
            name='rc_mode',
            output='screen'
        ),
        
        # USB node (Arduino/ESC通信)
        Node(
            package='usb_node',
            executable='usb_node.py',
            name='usb_node',
            output='screen',
            parameters=[
                {'steer_min_us': 1080},
                {'steer_max_us': 1880},
                {'throttle_min_us': 1100},
                {'throttle_max_us': 1900},
            ],
        ),
        
        # IMUノード（MPU6050）
        Node(
            package='imu_node',
            executable='mpu6050.py',
            name='mpu6050',
            output='screen'
        ),
        
        # Odometryノード
        # 【重要】このノードの内部でTF odom -> base_link を出力しないようにしてください。
        # (robot_localizationがTFを出すため、重複するとエラーになります)
        Node(
            package='odometry',
            executable='odometry.py',
            name='odometry',
            output='screen',
            parameters=[
                {'yaw_filter_alpha': 0.2},
                {'vel_time_constant': 0.15},
                {'yaw_rate_time_constant': 0.1},
            ]
        ),

        # ToF node
        Node(
            package='tof_node',
            executable='tof_node.py',
            name='tof_node',
            output='screen'
        ),

        # =========================================
        # 2. 静的TF
        # =========================================
        static_tf_imu,
        static_tf_lidar,

        # =========================================
        # 3. センサフュージョン & SLAM (ekf_slam)
        # =========================================
        
        # --- Robot Localization (EKF) ---
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
            remappings=[
                # 出力トピック名を /fuse_odom に変更
                ('/odometry/filtered', '/fuse_odom'),
            ]
        ),

        # --- SLAM Toolbox ---
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node', 
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config],
            remappings=[
                ('scan', '/scan'),
                # EKFが出力する /fuse_odom を、SLAMの入力 /odom に接続
                ('odom', '/fuse_odom') 
            ]
        )
    ])
