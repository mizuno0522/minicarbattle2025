#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from std_msgs.msg import Int32
from wall_state.msg import WallState, WallFollowMode
import time
import math


class ControllerNode(Node):
    def __init__(self):
        super().__init__('rule_based_controller')

        # パラメータ
        self.forward_s = 0.50
        self.forward_c = 0.25
        self.reverse = -0.5

        # 最大角速度
        self.left = 0.8
        self.right = -0.8

        # センサー値保持
        self.distances = {
            "front_center": float('inf'),
            "front_left":   float('inf'),
            "front_right":  float('inf'),
            "side_left":    float('inf'),
            "side_right":   float('inf'),
        }

        # 内部状態
        self.raw_cmd = Twist()
        self.follow_mode = WallFollowMode.NONE
        self.path_state = 0

        # WallState（センサフュージョン）
        self.wall_state = None

        # ステアリング平滑化
        self.angular_smoothed = 0.0

        # Subscriber
        for name in self.distances.keys():
            self.create_subscription(
                Range,
                f'/sonar/{name}',
                lambda msg, n=name: self.range_callback(msg, n),
                10
            )

        self.create_subscription(Twist, '/cmd_vel_raw', self.raw_cmd_callback, 10)
        self.create_subscription(WallFollowMode, '/wall_follow_mode', self.follow_mode_callback, 10)
        self.create_subscription(Int32, '/path_state', self.path_state_callback, 10)

        # ★ WallState を購読
        self.create_subscription(WallState, '/wall_state', self.wall_state_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Timer
        self.start_time = time.time()
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("ControllerNode (smooth + WallState correction) started.")

    # -----------------------------
    # Callbacks
    # -----------------------------
    def range_callback(self, msg, name):
        self.distances[name] = msg.range

    def raw_cmd_callback(self, msg):
        self.raw_cmd = msg

    def follow_mode_callback(self, msg):
        self.follow_mode = msg.mode

    def path_state_callback(self, msg: Int32):
        self.path_state = msg.data

    def wall_state_callback(self, msg: WallState):
        self.wall_state = msg

    # -----------------------------
    # Main control loop
    # -----------------------------
    def control_loop(self):
        if self.path_state == 0:
            return
        if self.raw_cmd.linear.x == 0.0:
            return

        FR = self.distances["front_center"]
        LH = self.distances["front_left"]
        RH = self.distances["front_right"]

        twist = Twist()
        linear = 0.0
        comment = ""

        # -----------------------------
        # NORMAL（RUNNING）
        # -----------------------------
        if self.path_state == 1:
            linear = self.forward_s
            comment = "NORMAL: 直進"

            # パラメータ
            self.short = 0.70    # 左右判定基準 (m)
            if LH <= self.short and RH >= self.short:
                linear = self.forward_c
                angular = self.right
                comment = "右旋回"
            elif LH > self.short and RH < self.short:
                linear = self.forward_c
                angular = self.left
                comment = "左旋回"
            elif LH < self.short and RH < self.short:
                if (LH - RH) > 0.10:
                    linear = self.forward_c
                    angular = self.left
                    comment = "左旋回"
                elif (RH - LH) > 0.10:
                    linear = self.forward_c
                    angular = self.right
                    comment = "右旋回"
                else:
                    linear = self.forward_s
                    angular = 0.0
                    comment = "直進中"
            else:
                linear = self.forward_s
                angular = 0.0
                comment = "直進中"

        # ステアリング角度に応じて速度を落とす処理
        # 角速度が大きいほど速度を減衰させる
        max_ang = max(abs(self.left), abs(self.right))
        scale = 1.0 - (abs(angular) / max_ang) * 0.5  # 最大旋回時は速度50%に低下
        linear *= scale

        twist.linear.x = linear
        twist.angular.z = angular

        self.cmd_pub.publish(twist)
        self.get_logger().info(f"cmd_vel: v={twist.linear.x:.2f}, w={twist.angular.z:.2f} ({comment}, scale={scale:.2f})")
'''
            # ルールベース角速度
            delta = LH - RH
            K = 0.5
            angular_rule = K * delta
            angular_rule = max(min(angular_rule, self.left), self.right)

            # -----------------------------
            # WallState 補正
            # -----------------------------
            angular_corr = 0.0
            if self.wall_state is not None:
                e_y = float(self.wall_state.e_y)
                e_theta = float(self.wall_state.e_theta)

                Ky = 0.15     # 横ずれ補正ゲイン
                Kt = 0.25     # 角度補正ゲイン

                angular_corr = Ky * e_y + Kt * e_theta
                comment += " + WallState補正"

            # 最終角速度
            angular_target = angular_rule + angular_corr

        else:
            # RECOVERY（STOPPED/BACK/AVOID）
            linear = self.reverse
            angular_target = 0.0
            comment = "RECOVERY: 後退"

        # -----------------------------
        # ステアリング平滑化
        # -----------------------------
        alpha = 0.35
        self.angular_smoothed = (
            alpha * angular_target + (1.0 - alpha) * self.angular_smoothed
        )

        # -----------------------------
        # 角速度に応じた速度減衰
        # -----------------------------
        max_ang = max(abs(self.left), abs(self.right))
        scale = 1.0 - (abs(self.angular_smoothed) / max_ang) * 0.5
        linear *= scale

        twist.linear.x = linear
        twist.angular.z = self.angular_smoothed

        self.cmd_pub.publish(twist)

        self.get_logger().info(
            f"cmd_vel: v={twist.linear.x:.2f}, w={twist.angular.z:.2f} "
            f"({comment}, path_state={self.path_state}, scale={scale:.2f})"
        )
'''

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
