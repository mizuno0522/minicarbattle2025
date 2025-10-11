#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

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
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config],
            remappings=[
                ('scan', '/scan')
            ]
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
            remappings=[
                ('/odom_raw', '/odom_raw'),
                ('/imu_data_raw', '/imu/data_raw'),
                ('/slam_toolbox/pose', '/slam_toolbox/pose'),
                ('/odometry/filtered', '/fuse_odom')
            ]
        )
    ])

