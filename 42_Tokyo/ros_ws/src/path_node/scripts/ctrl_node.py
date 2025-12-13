#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist, PoseArray
from std_msgs.msg import Float32MultiArray, Bool
from sensor_msgs.msg import Image

class ControllerNode(Node):
    def __init__(self):
        super().__init__('simple_controller_node')
        # Parameters
        self.dt = 0.05
        self.v_set = 0.5
        self.stop_buffer = 0.5
        self.wheelbase = 0.26
        self.steer_lim = np.deg2rad(30.0)
        # Gains for simple control
        self.k_y = 1.0      # lateral error gain
        self.k_psi = 1.5    # heading error gain
        # State
        self.e_y = 0.0
        self.e_psi = 0.0
        self.yaw_rate = 0.0
        self.obstacle_dist = np.inf
        self.running = False
        # ROS I/O
        self.bridge = CvBridge()
        self.sub_waypoints = self.create_subscription(PoseArray, '/waypoints', self.on_waypoints, 10)
        self.sub_lane_mask = self.create_subscription(Image, '/lane_mask', self.on_lane_mask, 10)
        self.sub_run  = self.create_subscription(Bool, '/run', self.on_run, 10)
        self.pub_cmd  = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_debug = self.create_publisher(Float32MultiArray, '/controller_debug', 10)
        self.timer = self.create_timer(self.dt, self.control_step)
        self.get_logger().info('SimpleControllerNode started, subscribed to /waypoints and /lane_mask.')

    # 経路追従誤差は /waypoints から計算
    def on_waypoints(self, msg: PoseArray):
        if len(msg.poses) == 0:
            return
        wp = msg.poses[0].position
        self.e_y = wp.y
        self.e_psi = np.arctan2(wp.y, wp.x)

    # 障害物距離は /lane_mask から計算
    def on_lane_mask(self, msg: Image):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            H, W = img.shape
            cx = W // 2
            cy = H // 2
            # 前方中央列の白ピクセル長さを障害物距離に換算
            forward_line = img[0:cy, cx]
            free_len = np.sum(forward_line > 0)
            self.obstacle_dist = free_len * 0.05  # grid_resolutionに合わせる
        except Exception as e:
            self.get_logger().warn(f'Lane mask processing failed: {e}')

    def on_run(self, msg: Bool):
        self.running = msg.data
        tw = Twist()
        if self.running:
            self.get_logger().info("Run = True → Control loop activated.")
            tw.linear.x  = 0.2
            tw.angular.z = 0.0
        else:
            self.get_logger().info("Run = False → Control loop halted.")
            tw.linear.x = 0.0
            tw.angular.z = 0.0
        self.pub_cmd.publish(tw)

    def control_step(self):
        if not self.running:
            return
        # Stop if obstacle too close
        if np.isfinite(self.obstacle_dist) and self.obstacle_dist <= self.stop_buffer:
            v_cmd = 0.0
            delta_cmd = 0.0
        else:
            # 簡易比例制御: 横方向誤差と進行方向誤差からステア角を計算
            delta_cmd = -(self.k_y * self.e_y + self.k_psi * self.e_psi)
            delta_cmd = np.clip(delta_cmd, -self.steer_lim, self.steer_lim)

            # --- 追加処理: ステア角に応じて速度を落とす ---
            # 直進時は v_set、最大舵角時は v_set * 0.5 まで落とす
            steer_ratio = abs(delta_cmd) / self.steer_lim   # 0.0～1.0
            speed_scale = 1.0 - 0.5 * steer_ratio           # 1.0 → 0.5
            v_cmd = self.v_set * speed_scale
            # ---------------------------------------------

        # Publish command
        tw = Twist()
        tw.linear.x = v_cmd
        tw.angular.z = (v_cmd/self.wheelbase)*delta_cmd
        self.pub_cmd.publish(tw)

        # Debug output
        dbg = Float32MultiArray()
        dbg.data = [
            float(self.e_y),          # lateral_error
            float(self.e_psi),        # heading_error
            float(self.obstacle_dist),# obstacle_dist
            float(delta_cmd),         # steering command
            float(v_cmd)              # velocity command
        ]
        self.pub_debug.publish(dbg)

def main():
    rclpy.init()
    node = ControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
