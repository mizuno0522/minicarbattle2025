#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range
from wall_state_pkg.msg import WallFollowMode


class PathNode(Node):
    """
    高レベルの壁追従モード切替と速度指令を行うノード。
    - /wall_follow_mode を publish（RIGHT / LEFT）
    - /cmd_vel_raw を publish（v のみ）
    - 前方障害物を見て速度調整
    """

    def __init__(self):
        super().__init__('path_node')

        # パラメータ
        self.declare_parameter('v_nominal', 0.5)      # 通常速度
        self.declare_parameter('v_slow', 0.2)         # 障害物接近時
        self.declare_parameter('stop_dist', 0.25)     # 完全停止距離
        self.declare_parameter('slow_dist', 0.50)     # 減速開始距離

        self.v_nominal = self.get_parameter('v_nominal').value
        self.v_slow = self.get_parameter('v_slow').value
        self.stop_dist = self.get_parameter('stop_dist').value
        self.slow_dist = self.get_parameter('slow_dist').value

        # 現在の壁追従モード
        self.mode = WallFollowMode.RIGHT

        # 前方距離
        self.front_dist = float('inf')

        # Subscriber
        self.create_subscription(Range, '/sonar/front_center', self.front_cb, 10)

        # Publisher
        self.pub_mode = self.create_publisher(WallFollowMode, '/wall_follow_mode', 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_raw', 10)

        # Timer
        self.timer = self.create_timer(0.05, self.update)

        self.get_logger().info("PathNode started.")

    # =========================================================
    # 前方距離コールバック
    # =========================================================
    def front_cb(self, msg: Range):
        self.front_dist = msg.range

    # =========================================================
    # 壁切替ロジック（例：単純な条件）
    # =========================================================
    def decide_wall_mode(self):
        """
        ここは自由に拡張できる。
        例:
        - コースの特定位置で右→左に切り替える
        - 前方障害物が右寄りなら左壁に切り替える
        - マップ情報を使って切り替える
        """
        # 今はデフォルトで右壁追従
        return WallFollowMode.RIGHT

    # =========================================================
    # メイン更新
    # =========================================================
    def update(self):
        # 壁モード決定
        new_mode = self.decide_wall_mode()
        if new_mode != self.mode:
            self.mode = new_mode
            msg = WallFollowMode()
            msg.mode = self.mode
            self.pub_mode.publish(msg)
            self.get_logger().info(f"Wall follow mode changed: {self.mode}")

        # 速度決定
        v = self.compute_speed()

        # publish
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = 0.0  # MPC が決めるのでここでは触らない
        self.pub_cmd.publish(cmd)

    # =========================================================
    # 速度決定ロジック
    # =========================================================
    def compute_speed(self):
        d = self.front_dist

        if d < self.stop_dist:
            return 0.0
        elif d < self.slow_dist:
            return self.v_slow
        else:
            return self.v_nominal


def main(args=None):
    rclpy.init(args=args)
    node = PathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
