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
        self.declare_parameter('min_dist', 0.3)     # m, too close = obstacle
        self.declare_parameter('max_dist', 5.0)     # m, too far = ignore
        self.declare_parameter('morph_kernel', 3)   # px, for denoise
        self.declare_parameter('lane_width', 0.5)   # m, measured course width
        self.declare_parameter('fx', 200.0)         # px, focal length (calibrate)
        self.declare_parameter('floor_delta', 0.10) # m, deviation from floor to treat as wall

        # I/O
        self.sub = self.create_subscription(Image, '/depth_image', self.cb, 10)
        self.pub = self.create_publisher(Image, '/lane_mask', 10)

        # Temporal memory (for completion)
        self.prev_left_wall = None
        self.prev_right_wall = None

        self.get_logger().info('DepthLaneMaskNode started.')

    def cb(self, msg: Image):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if depth is None or depth.size == 0:
                return

            # Params
            p = lambda n: self.get_parameter(n).get_parameter_value()
            min_dist = p('min_dist').double_value
            max_dist = p('max_dist').double_value
            kernel_size = p('morph_kernel').integer_value
            lane_width = p('lane_width').double_value
            fx = p('fx').double_value
            floor_delta = p('floor_delta').double_value

            # Depth in meters
            depth_m = depth.astype(np.float32) / 1000.0
            H, W = depth_m.shape

            # ROI: lower half for stability (floor + wall)
            y0 = H // 2
            roi = depth_m[y0:, :]

            # Estimate floor distance (median in ROI)
            floor_dist = float(np.median(roi))
            if not np.isfinite(floor_dist) or floor_dist <= 0.0:
                floor_dist = 1.0  # safe fallback

            # Wall extraction by floor difference + distance gating
            wall_mask = ((roi > min_dist) & (roi < max_dist) &
                         (np.abs(roi - floor_dist) > floor_delta)).astype(np.uint8) * 255

            # Vertical edge emphasis
            if kernel_size >= 3:
                sobel_y = cv2.Sobel(wall_mask, cv2.CV_8U, 0, 1, ksize=3)
                wall_mask = cv2.bitwise_and(wall_mask, sobel_y)

            # Morphology: open then dilate to thicken thin bands
            kernel = np.ones((max(1, kernel_size), max(1, kernel_size)), np.uint8)
            wall_mask = cv2.morphologyEx(wall_mask, cv2.MORPH_OPEN, kernel)
            wall_mask = cv2.dilate(wall_mask, kernel, iterations=2)

            # Find walls (contours) and assign left/right by column
            contours, _ = cv2.findContours(wall_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            left_wall_x, right_wall_x = None, None
            if contours:
                # Use largest contours first to mitigate noise
                contours = sorted(contours, key=cv2.contourArea, reverse=True)
                for c in contours:
                    x, y, w_box, h_box = cv2.boundingRect(c)
                    cx = x + w_box // 2
                    # Split by ROI center
                    if cx < W // 2 and left_wall_x is None:
                        left_wall_x = cx
                    elif cx >= W // 2 and right_wall_x is None:
                        right_wall_x = cx
                    if left_wall_x is not None and right_wall_x is not None:
                        break

            # Temporal completion
            if left_wall_x is None and self.prev_left_wall is not None:
                left_wall_x = self.prev_left_wall
            if right_wall_x is None and self.prev_right_wall is not None:
                right_wall_x = self.prev_right_wall

            # Pixel width estimate from lane_width and current distance
            lane_px = int(round((lane_width * fx) / max(floor_dist, 1e-6)))

            # Virtual completion when one or both walls are missing
            if left_wall_x is not None and right_wall_x is None:
                right_wall_x = left_wall_x + lane_px
            elif right_wall_x is not None and left_wall_x is None:
                left_wall_x = right_wall_x - lane_px
            elif left_wall_x is None and right_wall_x is None:
                # Centered virtual lane when neither wall is visible
                lane_center = W // 2
                left_wall_x = lane_center - lane_px // 2
                right_wall_x = lane_center + lane_px // 2

            # Clamp and order
            xL = int(np.clip(left_wall_x, 0, W - 1))
            xR = int(np.clip(right_wall_x, 0, W - 1))
            if xL > xR:
                xL, xR = xR, xL

            # Output mask: full image size, fill lane interior in ROI only
            out_mask = np.zeros((H, W), dtype=np.uint8)
            out_mask[y0:, xL:xR] = 255

            # Save for temporal completion
            self.prev_left_wall = xL
            self.prev_right_wall = xR

            # Publish mono8 image
            mask_msg = self.bridge.cv2_to_imgmsg(out_mask, encoding='mono8')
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
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
