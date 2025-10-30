#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import math

class PathPlannerNode(Node):
    def __init__(self):
        super().__init__('path_planner_node')
        self.bridge = CvBridge()

        # センサ購読
        self.create_subscription(Image, '/lane_mask', self.lane_callback, 10)
        self.create_subscription(Image, '/obstacle_mask', self.obstacle_callback, 10)
        self.create_subscription(Image, '/depth_image', self.depth_callback, 10)
        self.create_subscription(Odometry, '/fused_odom', self.odom_callback, 10)

        # 出力
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 状態変数
        self.latest_lane = None
        self.latest_obstacle = None
        self.latest_depth = None
        self.current_yaw = None

        # 重み
        self.camera_weight = 0.4
        self.tof_weight = 0.6

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    def lane_callback(self, msg):
        self.latest_lane = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        self.plan_motion()

    def obstacle_callback(self, msg):
        self.latest_obstacle = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        self.plan_motion()

    def depth_callback(self, msg):
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        self.plan_motion()

    def plan_motion(self):
        if None in (self.latest_lane, self.latest_obstacle, self.latest_depth, self.current_yaw):
            return

        height, width = self.latest_lane.shape
        roi_y = int(height * 0.6)
        roi = self.latest_lane[roi_y:roi_y+20, :]

        # レーン中心誤差
        moments = cv2.moments(roi)
        if moments['m00'] > 0:
            cx = int(moments['m10'] / moments['m00'])
            error_px = cx - width // 2
        else:
            error_px = 0

        # 障害物スコア
        obstacle_roi = self.latest_obstacle[roi_y:roi_y+20, :]
        camera_score = cv2.countNonZero(obstacle_roi) / (obstacle_roi.size + 1)

        depth_roi = self.latest_depth[roi_y:roi_y+20, :]
        depth_mask = cv2.inRange(depth_roi, 0.1, 0.5)
        tof_score = cv2.countNonZero(depth_mask) / (depth_mask.size + 1)

        obstacle_score = self.camera_weight * camera_score + self.tof_weight * tof_score
        obstacle_present = obstacle_score > 0.2

        # 進行方向補正（レーン中心 → 進行方向）
        target_angle = math.atan2(error_px, width // 2)
        yaw_error = self.normalize_angle(target_angle - self.current_yaw)

        # Twist生成
        twist = Twist()
        twist.linear.x = 0.2 if not obstacle_present else 0.0
        twist.angular.z = -yaw_error  # 姿勢補正
        self.cmd_pub.publish(twist)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    node = PathPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
