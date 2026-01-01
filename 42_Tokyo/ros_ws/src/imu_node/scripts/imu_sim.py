#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Quaternion, Twist
import math
import random
from collections import deque


class ImuSim(Node):
    def __init__(self):
        super().__init__('sim_orientation_imu')

        # --- パラメータ宣言 ---
        self.declare_parameter("delay_sec", 0.05)          # IMU 遅延
        self.declare_parameter("noise_std", 0.003)         # ガウスノイズ標準偏差
        self.declare_parameter("noise_uniform", 0.002)     # 一様ノイズ幅
        self.declare_parameter("bias_walk", 0.0002)        # バイアスのランダムウォーク量

        # --- パラメータ取得 ---
        self.delay_sec = float(self.get_parameter("delay_sec").value)
        self.noise_std = float(self.get_parameter("noise_std").value)
        self.noise_uniform = float(self.get_parameter("noise_uniform").value)
        self.bias_walk = float(self.get_parameter("bias_walk").value)

        # --- 内部状態 ---
        self.yaw = 0.0
        self.bias = 0.0
        self.last_time = self.get_clock().now()

        # 遅延バッファ
        self.update_dt = 0.02
        self.buffer_len = max(1, int(self.delay_sec / self.update_dt))
        self.delay_buffer = deque([0.0] * self.buffer_len, maxlen=self.buffer_len)

        # cmd_vel
        self.current_cmd = Twist()

        # --- 通信 ---
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.pub = self.create_publisher(Quaternion, '/imu/orientation', 10)

        # 50Hz
        self.timer = self.create_timer(self.update_dt, self.update)

        self.get_logger().info(
            f"SimOrientationImu started with delay={self.delay_sec}s, "
            f"noise_std={self.noise_std}, uniform={self.noise_uniform}, bias_walk={self.bias_walk}"
        )

    def cmd_cb(self, msg):
        self.current_cmd = msg

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt <= 0:
            return

        # --- 1. yaw 積分 ---
        self.yaw += self.current_cmd.angular.z * dt

        # --- 2. バイアス（ランダムウォーク） ---
        self.bias += random.uniform(-self.bias_walk, self.bias_walk)

        # --- 3. ノイズ ---
        noise = random.gauss(0, self.noise_std) + random.uniform(-self.noise_uniform, self.noise_uniform)

        yaw_measured = self.yaw + self.bias + noise

        # --- 4. 遅延バッファ ---
        self.delay_buffer.append(yaw_measured)
        yaw_delayed = self.delay_buffer[0]

        # --- 5. Quaternion 変換 ---
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw_delayed / 2.0)
        q.w = math.cos(yaw_delayed / 2.0)

        self.pub.publish(q)


def main(args=None):
    rclpy.init(args=args)
    node = ImuSim()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
