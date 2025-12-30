#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu, Range
from your_package.msg import WallState, WallFollowMode
from tf_transformations import euler_from_quaternion


class SensorFusionNode(Node):
    """
    右壁／左壁追従を PathNode の指令で切り替え、
    IMU + 超音波から e_y, e_theta を推定して /wall_state を publish するノード。
    """

    def __init__(self):
        super().__init__('sensor_fusion_node')

        # -------------------------
        # パラメータ
        # -------------------------
        self.declare_parameter('L_x', 0.10)              # 前後センサ間距離
        self.declare_parameter('d_ref', 0.30)            # 壁からの目標距離
        self.declare_parameter('range_max_valid', 3.0)   # 超音波の有効上限
        self.declare_parameter('alpha_dist', 0.5)        # 距離LPF
        self.declare_parameter('alpha_yaw', 0.5)         # yaw LPF
        self.declare_parameter('update_period', 0.05)    # 制御周期

        self.L_x = self.get_parameter('L_x').value
        self.d_ref = self.get_parameter('d_ref').value
        self.range_max_valid = self.get_parameter('range_max_valid').value
        self.alpha_dist = self.get_parameter('alpha_dist').value
        self.alpha_yaw = self.get_parameter('alpha_yaw').value
        self.update_period = self.get_parameter('update_period').value

        # -------------------------
        # 壁追従モード（右 or 左）
        # -------------------------
        self.mode = WallFollowMode.RIGHT

        # -------------------------
        # センサ値保持
        # -------------------------
        self.d_side = math.inf
        self.d_front = math.inf
        self.yaw = 0.0

        self.side_valid = False
        self.front_valid = False
        self.yaw_valid = False

        # -------------------------
        # Subscriber
        # -------------------------
        # 右側
        self.create_subscription(Range, '/sonar/side_right', self.side_right_cb, 10)
        self.create_subscription(Range, '/sonar/front_right', self.front_right_cb, 10)

        # 左側
        self.create_subscription(Range, '/sonar/side_left', self.side_left_cb, 10)
        self.create_subscription(Range, '/sonar/front_left', self.front_left_cb, 10)

        # IMU
        self.create_subscription(Imu, '/imu', self.imu_cb, 10)

        # 壁追従モード
        self.create_subscription(WallFollowMode, '/wall_follow_mode', self.mode_cb, 10)

        # -------------------------
        # Publisher
        # -------------------------
        self.pub = self.create_publisher(WallState, '/wall_state', 10)

        # -------------------------
        # Timer
        # -------------------------
        self.timer = self.create_timer(self.update_period, self.update)

        self.get_logger().info("SensorFusionNode started (RIGHT/LEFT switching enabled).")

    # =========================================================
    # モード切り替え
    # =========================================================
    def mode_cb(self, msg: WallFollowMode):
        self.mode = msg.mode
        if self.mode == WallFollowMode.RIGHT:
            self.get_logger().info("Wall follow mode: RIGHT")
        else:
            self.get_logger().info("Wall follow mode: LEFT")

    # =========================================================
    # センサコールバック
    # =========================================================
    def side_right_cb(self, msg):
        if self.mode == WallFollowMode.RIGHT:
            self._update_side(msg.range)

    def front_right_cb(self, msg):
        if self.mode == WallFollowMode.RIGHT:
            self._update_front(msg.range)

    def side_left_cb(self, msg):
        if self.mode == WallFollowMode.LEFT:
            self._update_side(msg.range)

    def front_left_cb(self, msg):
        if self.mode == WallFollowMode.LEFT:
            self._update_front(msg.range)

    def imu_cb(self, msg: Imu):
        q = msg.orientation
        quat = [q.x, q.y, q.z, q.w]
        _, _, yaw = euler_from_quaternion(quat)

        if not self.yaw_valid:
            self.yaw = yaw
            self.yaw_valid = True
        else:
            self.yaw = self._lowpass_angle(self.yaw, yaw, self.alpha_yaw)

    # =========================================================
    # センサ更新（LPFつき）
    # =========================================================
    def _update_side(self, r):
        d = self._sanitize_range(r)
        if not self.side_valid:
            self.d_side = d
            self.side_valid = True
        else:
            self.d_side = self._lowpass(self.d_side, d, self.alpha_dist)

    def _update_front(self, r):
        d = self._sanitize_range(r)
        if not self.front_valid:
            self.d_front = d
            self.front_valid = True
        else:
            self.d_front = self._lowpass(self.d_front, d, self.alpha_dist)

    # =========================================================
    # メイン更新
    # =========================================================
    def update(self):
        if not (self.side_valid and self.front_valid and self.yaw_valid):
            return

        ws = WallState()
        ws.d_side = self.d_side
        ws.d_front = self.d_front
        ws.psi = self.yaw

        # -------------------------
        # e_y（距離誤差）
        # -------------------------
        ws.e_y = self.d_side - self.d_ref

        # -------------------------
        # e_theta（角度誤差）
        # -------------------------
        if math.isfinite(self.d_side) and math.isfinite(self.d_front):
            diff = self.d_side - self.d_front
            phi_wall = math.atan2(diff, self.L_x)
            ws.e_theta = self._angle_diff(self.yaw, phi_wall)
        else:
            ws.e_theta = 0.0

        self.pub.publish(ws)

    # =========================================================
    # Utility
    # =========================================================
    def _sanitize_range(self, r):
        if r <= 0.0 or r > self.range_max_valid:
            return math.inf
        return r

    @staticmethod
    def _lowpass(prev, new, alpha):
        if not math.isfinite(prev):
            return new
        return (1 - alpha) * prev + alpha * new

    @staticmethod
    def _angle_diff(a, b):
        d = a - b
        while d > math.pi:
            d -= 2 * math.pi
        while d < -math.pi:
            d += 2 * math.pi
        return d

    def _lowpass_angle(self, prev, new, alpha):
        d = self._angle_diff(new, prev)
        return prev + alpha * d


def main(args=None):
    rclpy.init(args=args)
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
