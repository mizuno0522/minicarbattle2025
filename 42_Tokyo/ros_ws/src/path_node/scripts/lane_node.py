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
        self.declare_parameter('min_dist', 0.3)    # m, too close = obstacle
        self.declare_parameter('max_dist', 5.0)    # m, too far = ignore
        self.declare_parameter('morph_kernel', 3)  # px, noise removal
        self.declare_parameter('lane_width', 1.5)  # m, course width
        self.declare_parameter('fx', 200.0)        # px, focal length (要キャリブレーション)

        # I/O
        self.sub = self.create_subscription(Image, '/depth_image', self.cb, 10)
        self.pub = self.create_publisher(Image, '/lane_mask', 10)

        # 過去フレームの壁位置保持（時間的補完用）
        self.prev_left_wall = None
        self.prev_right_wall = None

        self.get_logger().info(f'DepthLaneMaskNode started.')

    def cb(self, msg: Image):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            if depth is None or depth.size == 0:
                return

            min_dist = self.get_parameter('min_dist').get_parameter_value().double_value
            max_dist = self.get_parameter('max_dist').get_parameter_value().double_value
            kernel_size = self.get_parameter('morph_kernel').get_parameter_value().integer_value
            lane_width = self.get_parameter('lane_width').get_parameter_value().double_value
            fx = self.get_parameter('fx').get_parameter_value().double_value

            # 深度[m]に変換
            depth_m = depth.astype(np.float32) / 1000.0

            # ROI: 下半分のみ
            h, w = depth_m.shape
            roi = depth_m[h//2:, :]

            # 床面推定（中央値）
            floor_dist = np.median(roi)

            # 床との差分で壁抽出
            mask = ((roi > min_dist) & (roi < max_dist) &
                    (np.abs(roi - floor_dist) > 0.1)).astype(np.uint8) * 255

            # 縦方向エッジ強調
            sobel_y = cv2.Sobel(mask, cv2.CV_8U, 0, 1, ksize=3)
            mask = cv2.bitwise_and(mask, sobel_y)

            # モルフォロジー膨張で帯を太らせる
            kernel = np.ones((kernel_size, kernel_size), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.dilate(mask, kernel, iterations=2)

            # 壁検出
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            left_wall_x, right_wall_x = None, None

            if contours:
                for c in contours:
                    x, y, w_box, h_box = cv2.boundingRect(c)
                    cx = x + w_box//2
                    if cx < w//2:
                        left_wall_x = cx
                    else:
                        right_wall_x = cx

            # 時間的補完
            if left_wall_x is None and self.prev_left_wall is not None:
                left_wall_x = self.prev_left_wall
            if right_wall_x is None and self.prev_right_wall is not None:
                right_wall_x = self.prev_right_wall

            # 仮想レーン生成（片側しか見えない場合）
            if left_wall_x is not None and right_wall_x is None:
                right_wall_x = int(left_wall_x + lane_width * fx / floor_dist)
            elif right_wall_x is not None and left_wall_x is None:
                left_wall_x = int(right_wall_x - lane_width * fx / floor_dist)
            elif left_wall_x is None and right_wall_x is None:
                # 両方見えない場合 → カメラ中心から仮想レーン
                lane_center_x = w // 2
                left_wall_x  = int(lane_center_x - lane_width * fx / floor_dist / 2)
                right_wall_x = int(lane_center_x + lane_width * fx / floor_dist / 2)

            # レーン中心線描画
            lane_center_x = (left_wall_x + right_wall_x) // 2
            cv2.line(mask, (lane_center_x, 0), (lane_center_x, mask.shape[0]), 128, 2)

            # 壁位置を保存（次フレーム補完用）
            self.prev_left_wall = left_wall_x
            self.prev_right_wall = right_wall_x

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
