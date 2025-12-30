#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # ----------------------------------------------------
        # ダミー IMU（/cmd_vel に連動 → /imu/orientation）
        # ----------------------------------------------------
        Node(
            package='imu_sim',
            executable='imu_sim.py',
            name='imu_sim',
            output='screen'
        ),

    ])
