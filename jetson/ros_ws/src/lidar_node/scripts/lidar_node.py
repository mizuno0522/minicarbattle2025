#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
import socket
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
import ast
import numpy as np

class UDPReceiver(Node):
    def __init__(self):
        super().__init__('udp_receiver')

        # UDP受信設定
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', 5005))  # 受信ポート

        # ROS2 Publisher
        self.publisher_ = self.create_publisher(LaserScan, '/scan', 10)

        # 定期受信タイマー（100Hz）
        self.timer = self.create_timer(0.01, self.receive_and_publish)

        # RPLiDAR A1M8-R6の仕様に基づく設定
        self.angle_min = 0.0
        self.angle_max = 2 * np.pi  # 360°
        self.scan_time = 0.1        # 約10Hz
        self.range_min = 0.15       # 最小検出距離
        self.range_max = 12.0       # 最大検出距離

    def receive_and_publish(self):
        try:
            data, _ = self.sock.recvfrom(65535)
            ranges = ast.literal_eval(data.decode('utf-8'))  # str → list[float]

            msg = LaserScan()
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'laser_frame'

            msg.angle_min = self.angle_min
            msg.angle_max = self.angle_max
            msg.scan_time = self.scan_time
            msg.range_min = self.range_min
            msg.range_max = self.range_max

            # 角度分解能と時間分解能の計算
            num_points = len(ranges)
            msg.angle_increment = (msg.angle_max - msg.angle_min) / num_points
            msg.time_increment = msg.scan_time / num_points

            msg.ranges = ranges
            msg.intensities = []  # 未使用

            self.publisher_.publish(msg)

        except Exception as e:
            self.get_logger().warn(f"UDP receive error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = UDPReceiver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
