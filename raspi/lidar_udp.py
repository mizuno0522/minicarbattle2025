#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
import socket
import numpy as np
from sensor_msgs.msg import LaserScan

# UDP設定
UDP_IP = "192.168.10.100"  # Jetson NanoのIP
UDP_PORT = 5010

class UDPSender(Node):
    def __init__(self):
        super().__init__('udp_sender')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.target_ip = UDP_IP  # 受信側のIP
        self.target_port = UDP_PORT
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback, 10)

    def callback(self, msg):
        # LaserScan.ranges → numpy配列 → バイト列
        arr = np.array(msg.ranges, dtype=np.float32)
        data = arr.tobytes()
        self.sock.sendto(data, (self.target_ip, self.target_port))

def main():
    rclpy.init()
    node = UDPSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
