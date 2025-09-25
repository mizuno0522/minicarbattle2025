#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os

class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.publisher_ = self.create_publisher(Image, 'camera/image_raw', 10)
        self.bridge = CvBridge()

        self.cap = self._init_camera()
        if not self.cap or not self.cap.isOpened():
            raise RuntimeError("Camera not accessible")

        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info("Camera node initialized")

    def _init_camera(self):
        jetson_cam = os.getenv("JETSON_CAM", "0") == "1"
        if jetson_cam:
            gst_str = (
                "nvarguscamerasrc ! "
                "nvvidconv flip-method=0 ! "
                "video/x-raw, width=640, height=480, format=BGRx ! "
                "videoconvert ! "
                "appsink"
            )
            self.get_logger().info("Using Jetson camera pipeline")
            return cv2.VideoCapture(gst_str, cv2.CAP_GSTREAMER)
        else:
            self.get_logger().info("Using V4L2 camera backend")
            return cv2.VideoCapture("/dev/video0", cv2.CAP_V4L2)

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn("Failed to capture frame")
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    try:
        node = CameraNode()
        rclpy.spin(node)
    except Exception as e:
        print(f"Camera node failed: {e}")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()

