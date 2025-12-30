#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Quaternion, Twist
import math
import random


class SimOrientationImu(Node):
    def __init__(self):
        super().__init__('sim_orientation_imu')

        self.yaw = 0.0
        self.last_time = self.get_clock().now()

        self.current_cmd = Twist()

        # MPCNode が出す /cmd_vel を購読
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

        # wall_state が必要とする /imu/orientation を publish
        self.pub = self.create_publisher(Quaternion, '/imu/orientation', 10)

        # 50Hz
        self.timer = self.create_timer(0.02, self.update)

        self.get_logger().info("SimOrientationImu started (/imu/orientation)")

    def cmd_cb(self, msg):
        self.current_cmd = msg

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        # yaw を積分（角速度 z）
        self.yaw += self.current_cmd.angular.z * dt

        # ノイズ少し追加
        yaw_noisy = self.yaw + random.uniform(-0.005, 0.005)

        # クォータニオンに変換
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw_noisy / 2.0)
        q.w = math.cos(yaw_noisy / 2.0)

        self.pub.publish(q)


def main(args=None):
    rclpy.init(args=args)
    node = SimOrientationImu()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
