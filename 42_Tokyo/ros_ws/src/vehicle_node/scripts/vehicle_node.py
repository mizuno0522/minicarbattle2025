#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool
from geometry_msgs.msg import Twist
from VehicleControl import VehicleControl

class VehicleNode(Node):
    def __init__(self):
        super().__init__('vehicle_node')
        # 車両制御クラスの初期化
        self.car = VehicleControl()

        # 走行開始トリガー
        self.start_enabled = False
        self.sub_trigger = self.create_subscription(
            Bool, '/start_trigger', self.cb_trigger, 10)

        # サブスクライバの登録
        self.sub_cmdvel = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_callback, 10)
        self.sub_steering = self.create_subscription(
            Float32, 'steering', self.cb_steering, 10)
        self.sub_throttle = self.create_subscription(
            Float32, 'throttle', self.cb_throttle, 10)

        self.get_logger().info('vehicle_node initialized.')

    def cb_trigger(self, msg: Bool):
        self.start_enabled = msg.data
        self.get_logger().info(f'Start trigger set to {self.start_enabled}')

    def cmd_callback(self, msg: Twist):
        if self.start_enabled:
            # ステアリング制御（angular.z: -1.0〜1.0）
            steer_val = max(min(msg.angular.z, 1.0), -1.0)
            self.car.set_steering(steer_val)
            self.get_logger().debug(f'Steering: {steer_val:.2f}')

            # スロットル制御（linear.x: 0.0〜1.0）
            throttle_val = max(min(msg.linear.x, 1.0), 0.0)  # 負値はゼロに
            self.car.set_throttle(throttle_val)
            self.get_logger().debug(f'Throttle: {throttle_val:.2f}')
        else:
            # トリガーがOFFなら停止
            self.car.set_throttle(0.0)
            self.get_logger().debug('Throttle forced to 0.0 (trigger OFF)')

    def cb_steering(self, msg: Float32):
        val = max(min(msg.data, 1.0), -1.0)
        self.car.set_steering(val)
        self.get_logger().debug(f'Steering: {val:.2f}')

    def cb_throttle(self, msg: Float32):
        val = max(min(msg.data, 1.0), 0.0)  # 負値はゼロに
        self.car.set_throttle(val)
        self.get_logger().debug(f'Throttle: {val:.2f}')

def main():
    rclpy.init()
    node = VehicleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
