#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist
from VehicleControl import VehicleControl

class vehicle_node(Node):
    def __init__(self):
        super().__init__('vehicle_node')
        # 車両制御クラスの初期化
        self.car = VehicleControl()
        # サブスクライバの登録
        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_callback, 10)
        self.sub_steering = self.create_subscription(
            Float32, 'steering', self.cb_steering, 10)
        self.sub_throttle = self.create_subscription(
            Float32, 'throttle', self.cb_throttle, 10)
        self.get_logger().info('vehicle_node initialized.')

    def cmd_callback(self, msg):
        # ステアリング制御（angular.z: -1.0〜1.0）
        val = max(min(msg.angular.z, 1.0), -1.0)  # 安全な範囲にクリップ
        self.car.set_steering(val)
        self.get_logger().debug(f'Steering: {val:.2f}')
        # スロットル制御（linear.x: 0.0〜1.0）
        val = max(min(msg.linear.x, 1.0), -1.0)
        self.car.set_steering(val)
        self.get_logger().debug(f'Throttle: {val:.2f}')

    def cb_steering(self, msg):
        val = max(min(msg.data, 1.0), -1.0)  # 安全な範囲にクリップ
        self.car.set_steering(val)
        self.get_logger().debug(f'Steering: {val:.2f}')

    def cb_throttle(self, msg):
        val = max(min(msg.data, 1.0), -1.0)
        self.car.set_throttle(val)
        self.get_logger().debug(f'Throttle: {val:.2f}')

def main():
    import rclpy
    rclpy.init()
    node = vehicle_node()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

