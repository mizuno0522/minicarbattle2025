#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

class EdgeDetectorNode(Node):
    def __init__(self):
        super().__init__('edge_detector_node')
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, '/camera/depth/image_raw', self.cb, 10)
        self.pub_edge = self.create_publisher(Image, '/edge_mask', 10)
        self.pub_debug = self.create_publisher(Image, '/edge_debug', 10)
        # Parameters
        self.declare_parameter('sobel_ksize', 3)
        self.declare_parameter('grad_thresh', 50.0)  # adjust by sensor noise
        self.declare_parameter('blur_ksize', 3)

    def cb(self, msg: Image):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            # Handle 16UC1 or 32FC1 depth
            if depth.dtype == np.uint16:
                depth_f = depth.astype(np.float32) / 1000.0
            else:
                depth_f = depth.astype(np.float32)

            blur_k = self.get_parameter('blur_ksize').get_parameter_value().integer_value
            if blur_k > 0:
                depth_f = cv2.medianBlur(depth_f, blur_k if blur_k % 2 == 1 else blur_k + 1)

            ksize = self.get_parameter('sobel_ksize').get_parameter_value().integer_value
            gx = cv2.Sobel(depth_f, cv2.CV_32F, 1, 0, ksize=ksize)
            gy = cv2.Sobel(depth_f, cv2.CV_32F, 0, 1, ksize=ksize)
            mag = cv2.magnitude(gx, gy)

            # Normalize and threshold
            m = np.nan_to_num(mag)
            m_norm = (m / (np.max(m) + 1e-6) * 255.0).astype(np.uint8)
            thresh = self.get_parameter('grad_thresh').get_parameter_value().double_value
            _, edge_bin = cv2.threshold(m_norm, thresh, 255, cv2.THRESH_BINARY)

            edge_msg = self.bridge.cv2_to_imgmsg(edge_bin, encoding='mono8')
            edge_msg.header = msg.header
            self.pub_edge.publish(edge_msg)

            # Debug overlay (pseudo color on depth)
            depth_vis = cv2.normalize(depth_f, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            depth_color = cv2.applyColorMap(depth_vis, cv2.COLORMAP_TURBO)
            overlay = depth_color.copy()
            overlay[edge_bin > 0] = (0, 0, 255)
            dbg_msg = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
            dbg_msg.header = msg.header
            self.pub_debug.publish(dbg_msg)
        except Exception as e:
            self.get_logger().warn(f'EdgeDetector error: {e}')

def main():
    rclpy.init()
    node = EdgeDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
