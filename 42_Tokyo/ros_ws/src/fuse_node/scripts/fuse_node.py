#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

def quat_to_yaw(q):
    w, x, y, z = q.w, q.x, q.y, q.z
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)

class EkfFuseNode(Node):
    def __init__(self):
        super().__init__('ekf_fuse_node')

        # 状態 [x, y, θ, vx, vy, ω]
        self.x = np.zeros((6, 1))
        self.P = np.eye(6) * 1e-2

        # ノイズ設定（必要に応じて調整）
        self.Q = np.diag([0.01, 0.01, 0.005, 0.05, 0.05, 0.01])  # 予測ノイズ
        self.R_yaw = np.array([[0.02**2]])
        self.R_pos = np.diag([0.05**2, 0.05**2])

        # トピック設定
        self.sub_imu = self.create_subscription(Imu, '/imu/orientation', self.imu_cb, 10)
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.pub_fused = self.create_publisher(Odometry, '/fuse_odom', 10)

        self.last_time = None
        self.last_imu_yaw = None
        self.last_odom = None

        self.timer = self.create_timer(0.02, self.on_timer)  # 50Hz

    def imu_cb(self, msg):
        self.last_imu_yaw = quat_to_yaw(msg.orientation)

    def odom_cb(self, msg):
        self.last_odom = msg

    def on_timer(self):
        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
            return
        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.0 or dt > 1.0:
            self.last_time = now
            return

        # 予測ステップ
        if self.last_odom:
            vx = self.last_odom.twist.twist.linear.x
            vy = self.last_odom.twist.twist.linear.y
            omega = self.last_odom.twist.twist.angular.z
        else:
            vx = self.x[3, 0]
            vy = self.x[4, 0]
            omega = self.x[5, 0]

        self.predict(vx, vy, omega, dt)

        # 姿勢更新（IMU）
        if self.last_imu_yaw is not None:
            self.update_yaw(self.last_imu_yaw)

        # 位置更新（オドメトリ）
        if self.last_odom:
            px = self.last_odom.pose.pose.position.x
            py = self.last_odom.pose.pose.position.y
            self.update_position(px, py)

        self.publish_fused(now)
        self.last_time = now

    def predict(self, vx, vy, omega, dt):
        x, y, th = self.x[0, 0], self.x[1, 0], self.x[2, 0]
        c, s = math.cos(th), math.sin(th)
        dx = (c * vx - s * vy) * dt
        dy = (s * vx + c * vy) * dt
        dth = omega * dt

        self.x[0, 0] += dx
        self.x[1, 0] += dy
        self.x[2, 0] = self.normalize_angle(th + dth)
        self.x[3, 0] = vx
        self.x[4, 0] = vy
        self.x[5, 0] = omega

        F = np.eye(6)
        F[0, 2] = (-s * vx - c * vy) * dt
        F[0, 3] = c * dt
        F[0, 4] = -s * dt
        F[1, 2] = (c * vx - s * vy) * dt
        F[1, 3] = s * dt
        F[1, 4] = c * dt
        F[2, 5] = dt

        self.P = F @ self.P @ F.T + self.Q * dt

    def update_yaw(self, yaw_meas):
        H = np.zeros((1, 6))
        H[0, 2] = 1.0
        y = self.normalize_angle(yaw_meas - self.x[2, 0])
        S = H @ self.P @ H.T + self.R_yaw
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ np.array([[y]])
        self.P = (np.eye(6) - K @ H) @ self.P
        self.x[2, 0] = self.normalize_angle(self.x[2, 0])

    def update_position(self, px, py):
        H = np.zeros((2, 6))
        H[0, 0] = 1.0
        H[1, 1] = 1.0
        z = np.array([[px], [py]])
        y = z - self.x[0:2, :]
        S = H @ self.P @ H.T + self.R_pos
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x += K @ y
        self.P = (np.eye(6) - K @ H) @ self.P

    def publish_fused(self, now):
        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'

        x, y, th, vx, vy, omega = self.x.flatten()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.pose.orientation.w = math.cos(th / 2.0)
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = omega

        self.pub_fused.publish(msg)

    @staticmethod
    def normalize_angle(a):
        return (a + math.pi) % (2.0 * math.pi) - math.pi

def main():
    rclpy.init()
    node = EkfFuseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
