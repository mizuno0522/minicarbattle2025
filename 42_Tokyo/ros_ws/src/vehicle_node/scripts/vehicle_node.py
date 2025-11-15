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

        # サブスクライバの登録
        self.sub_cmdvel = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_callback, 10)

        self.get_logger().info('vehicle_node initialized.')

    def cmd_callback(self, msg: Twist):
        # ステアリング制御（angular.z: -1.0〜1.0）
        steer_val = max(min(msg.angular.z, 1.0), -1.0)
        self.car.set_steering(steer_val)
        self.get_logger().info(f'Steering: {steer_val:.2f}')

        # スロットル制御（linear.x: 0.0〜1.0）
        throttle_val = max(min(msg.linear.x, 1.0), 0.0)  # 負値はゼロに
        self.car.set_throttle(throttle_val)
        self.get_logger().info(f'Throttle: {throttle_val:.2f}')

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
