#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
import socket
from sensor_msgs.msg import LaserScan

class UDPSender(Node):
    def __init__(self):
        super().__init__('udp_sender')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.target_ip = '192.168.10.100'  # Docker側のIP
        self.target_port = 5010
        self.sub = self.create_subscription(LaserScan, '/scan', self.callback, 10)

    def callback(self, msg):
        data = str(msg.ranges).encode('utf-8')  # シンプルな例
        self.sock.sendto(data, (self.target_ip, self.target_port))

rclpy.init()
node = UDPSender()
rclpy.spin(node)
