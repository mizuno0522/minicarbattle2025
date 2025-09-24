#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class ImageProcessingNode(Node):
    def __init__(self):
        super().__init__('image_processing_node')
        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            '/image_raw',
            self.image_callback,
            10)

        self.lane_pub = self.create_publisher(Image, '/lane_mask', 10)
        self.obstacle_pub = self.create_publisher(Image, '/obstacle_mask', 10)

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Lane detection (white lines)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower_white = np.array([0, 0, 200])
        upper_white = np.array([180, 30, 255])
        lane_mask = cv2.inRange(hsv, lower_white, upper_white)

        # Obstacle detection (dark blobs)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        _, obstacle_mask = cv2.threshold(gray, 50, 255, cv2.THRESH_BINARY_INV)

        # Publish lane mask
        lane_msg = self.bridge.cv2_to_imgmsg(lane_mask, encoding='mono8')
        lane_msg.header.stamp = msg.header.stamp
        lane_msg.header.frame_id = 'camera_link'
        self.lane_pub.publish(lane_msg)

        # Publish obstacle mask
        obstacle_msg = self.bridge.cv2_to_imgmsg(obstacle_mask, encoding='mono8')
        obstacle_msg.header.stamp = msg.header.stamp
        obstacle_msg.header.frame_id = 'camera_link'
        self.obstacle_pub.publish(obstacle_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ImageProcessingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
