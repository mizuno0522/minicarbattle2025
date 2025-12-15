#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import time

class PathNode(Node):
    def __init__(self):
        super().__init__('path_node')

        # パラメータ
        self.Cshort = 0.05   # 前壁との最小距離 (m)
        self.short = 0.70    # 左右判定基準 (m)
        self.forward_s = 0.25 # 前進速度 (直進時)
        self.forward_c = 0.25 # 前進速度 (旋回時ベース)
        self.reverse = -0.2   # 後退速度 (m/s)
        self.left = 0.8       # 左旋回角速度 (rad/s)
        self.right = -0.8     # 右旋回角速度 (rad/s)

        # センサー値保持
        self.distances = {
            "front_center": float('inf'),
            "front_left": float('inf'),
            "front_right": float('inf'),
            "side_left": float('inf'),
            "side_right": float('inf')
        }

        # 制御開始フラグ
        self.run_flag = False

        # Subscriber登録
        for name in self.distances.keys():
            self.create_subscription(Range, f'/sonar/{name}',
                                     lambda msg, n=name: self.range_callback(msg, n),
                                     10)

        # /run メッセージ購読
        self.create_subscription(Bool, '/run', self.run_callback, 10)

        # Publisher登録
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # タイマーで制御ループ
        self.start_time = time.time()
        self.timer = self.create_timer(0.1, self.control_loop)

    def range_callback(self, msg, name):
        self.distances[name] = msg.range

    def run_callback(self, msg: Bool):
        self.run_flag = msg.data
        if not self.run_flag:
            # 停止指令時は即座に停止を出力
            twist = Twist()
            self.cmd_pub.publish(twist)
            self.get_logger().info("Run=False → 停止中")

    def control_loop(self):
        if not self.run_flag:
            return  # 停止中は制御しない

        FR = self.distances["front_center"]
        LH = self.distances["front_left"]
        RH = self.distances["front_right"]

        twist = Twist()
        angular = 0.0
        linear = 0.0
        comment = ""

        if FR >= self.Cshort:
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
        elif time.time() - self.start_time < 1.0:
            # 起動直後は少し待つ
            return
        else:
            linear = self.reverse
            angular = 0.0
            comment = "後退"

        # 🔹ステアリング角度に応じて速度を落とす処理
        # 角速度が大きいほど速度を減衰させる
        max_ang = max(abs(self.left), abs(self.right))
        scale = 1.0 - (abs(angular) / max_ang) * 0.5  # 最大旋回時は速度50%に低下
        linear *= scale

        twist.linear.x = linear
        twist.angular.z = angular

        self.cmd_pub.publish(twist)
        self.get_logger().info(f"cmd_vel: v={twist.linear.x:.2f}, w={twist.angular.z:.2f} ({comment}, scale={scale:.2f})")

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
