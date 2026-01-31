#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

# --- 静的なTF (base_link と センサーの位置関係) ---
# 実際の取り付け位置に合わせて x, y, z を調整してください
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
        static_tf_imu,
        static_tf_lidar,
        
        # --- SLAM Toolbox ---
        Node(
            package='slam_toolbox',
            # RPi等の非力なマシンでは async_node を推奨
            executable='async_slam_toolbox_node', 
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config],
            remappings=[
                ('scan', '/scan'),
                # 【修正】EKFが出力するオドメトリ /fuse_odom を、SLAMの入力 /odom に接続します
                ('odom', '/fuse_odom') 
            ]
        ),
        
        # --- Robot Localization (EKF) ---
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
            remappings=[
                # 出力トピック名を /fuse_odom に変更（これはSLAMへ渡すため）
                ('/odometry/filtered', '/fuse_odom'),
                
                # 【重要】入力トピックのリマップについて:
                # robot_localization は YAMLファイル内に直接トピック名を書くため、
                # ここでの remappings は基本的には不要です。
                # 代わりに ekf.yaml 側を以下のように合わせてください:
                # odom0: /wheel_odometry (Pythonノードの出力)
                # imu0: /imu/data_raw (IMUドライバの出力)
            ]
        )
    ])
