#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

class DepthLaneMaskNode(Node):
    def __init__(self):
        super().__init__('depth_lane_mask_node')
        self.bridge = CvBridge()

        # Parameters
        self.declare_parameter('input_topic', '/depth_image')
        self.declare_parameter('output_topic', '/lane_mask')
        self.declare_parameter('min_dist', 0.2)   # m, too close = obstacle
        self.declare_parameter('max_dist', 2.0)   # m, too far = ignore
        self.declare_parameter('morph_kernel', 3) # px, noise removal

        # I/O
        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        output_topic = self.get_parameter('output_topic').get_parameter_value().string_value
        self.sub = self.create_subscription(Image, input_topic, self.cb, 10)
        self.pub = self.create_publisher(Image, output_topic, 10)

        self.get_logger().info(f'DepthLaneMaskNode started. Subscribing {input_topic}, publishing {output_topic}')

    def cb(self, msg: Image):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if depth is None or depth.size == 0:
                return

            min_dist = self.get_parameter('min_dist').get_parameter_value().double_value
            max_dist = self.get_parameter('max_dist').get_parameter_value().double_value
            kernel_size = self.get_parameter('morph_kernel').get_parameter_value().integer_value

            # 有効距離範囲を白領域に
            mask = np.logical_and(depth > min_dist, depth < max_dist).astype(np.uint8) * 255

            # ノイズ除去（モルフォロジー開閉処理）
            kernel = np.ones((kernel_size, kernel_size), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            # Publish mono8 image
            mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
            mask_msg.header = msg.header
            self.pub.publish(mask_msg)

        except Exception as e:
            self.get_logger().warn(f'Depth processing failed: {e}')

def main():
    rclpy.init()
    node = DepthLaneMaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
