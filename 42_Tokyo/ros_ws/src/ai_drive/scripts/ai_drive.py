#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory

import numpy as np
import pandas as pd
import pickle
import os


class AIDrive(Node):
    def __init__(self):
        super().__init__('ai_drive')

        # =========================
        # モデル読み込み
        # =========================
        pkg_share = get_package_share_directory('ai_drive')
        MODEL_FILE = os.path.join(pkg_share, "model", "mlp_steer_expert.pkl")
        SCALER_FILE = os.path.join(pkg_share, "model", "scaler_steer.pkl")

        if not os.path.exists(MODEL_FILE):
            raise FileNotFoundError(f"モデルが見つかりません: {MODEL_FILE}")
        if not os.path.exists(SCALER_FILE):
            raise FileNotFoundError(f"スケーラーが見つかりません: {SCALER_FILE}")

        with open(MODEL_FILE, "rb") as f:
            self.model = pickle.load(f)
        with open(SCALER_FILE, "rb") as f:
            self.scaler = pickle.load(f)

        self.get_logger().info("AIモデルとスケーラーを読み込みました。")

        # =========================
        # パラメータ（simulate.py と同じ）
        # =========================
        self.WHEEL_BASE = 0.26
        self.MAX_STEER = np.deg2rad(20)

        self.V_MAX = 0.25
        self.V_MIN = 0.05
        self.SPEED_SENSITIVITY = 0.5

        self.ACCEL_GAIN = 0.5
        self.BRAKE_GAIN = 0.25
        self.MAX_ACCEL_STEP = 0.01
        self.MAX_BRAKE_STEP = 0.02

        self.current_speed = 0.0

        # AI 入力用センサー値
        self.sonar = {
            "s_L90": float('inf'),
            "s_L45": float('inf'),
            "s_0": float('inf'),
            "s_R45": float('inf'),
            "s_R90": float('inf')
        }

        # /run フラグ
        self.run_flag = False

        # =========================
        # 正しいトピック名マッピング（左右逆転を修正）
        # =========================
        topic_map = {
            "/sonar/side_left":  "s_L90",   # ← simulate.py の右90°
            "/sonar/front_left": "s_L45",   # ← simulate.py の右45°
            "/sonar/front_center": "s_0",
            "/sonar/front_right": "s_R45",  # ← simulate.py の左45°
            "/sonar/side_right": "s_R90"    # ← simulate.py の左90°
        }

        # lambda を使わず安全なコールバック生成
        for topic, key in topic_map.items():
            self.create_subscription(
                Range,
                topic,
                self.make_callback(key),
                10
            )

        # /run
        self.create_subscription(Bool, '/run', self.run_callback, 10)

        # cmd_vel publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 制御ループ
        self.timer = self.create_timer(0.05, self.control_loop)

    # =========================
    # コールバック生成
    # =========================
    def make_callback(self, key):
        def callback(msg):
            self.sonar[key] = msg.range
        return callback

    def run_callback(self, msg: Bool):
        self.run_flag = msg.data
        if not self.run_flag:
            twist = Twist()
            self.cmd_pub.publish(twist)
            self.get_logger().info("Run=False → 停止")

    # =========================
    # メイン制御ループ
    # =========================
    def control_loop(self):
        if not self.run_flag:
            return

        sonar_values = np.array([
            self.sonar["s_L90"],
            self.sonar["s_L45"],
            self.sonar["s_0"],
            self.sonar["s_R45"],
            self.sonar["s_R90"]
        ])

        # inf がある場合は AI に渡さない（安全対策）
        if np.isinf(sonar_values).any():
            self.get_logger().info(
                f"Sonar contains inf → waiting. "
                f"L90={self.sonar['s_L90']:.2f}, "
                f"L45={self.sonar['s_L45']:.2f}, "
                f"0={self.sonar['s_0']:.2f}, "
                f"R45={self.sonar['s_R45']:.2f}, "
                f"R90={self.sonar['s_R90']:.2f}"
            )
            return

        # AI 入力
        input_df = pd.DataFrame([sonar_values],
                                columns=["s_L90", "s_L45", "s_0", "s_R45", "s_R90"])
        input_scaled = self.scaler.transform(input_df)

        # AI ステア角
        steer_pred = float(self.model.predict(input_scaled)[0])
        steer = np.clip(steer_pred, -self.MAX_STEER, self.MAX_STEER)

        # 速度制御
        target_speed = self.V_MAX - (self.V_MAX - self.V_MIN) * \
                       (abs(steer) / self.MAX_STEER) ** self.SPEED_SENSITIVITY

        speed_error = target_speed - self.current_speed

        if speed_error > 0:
            accel = np.clip(speed_error * self.ACCEL_GAIN, 0, self.MAX_ACCEL_STEP)
        else:
            accel = np.clip(speed_error * self.BRAKE_GAIN, -self.MAX_BRAKE_STEP, 0)

        self.current_speed += accel
        self.current_speed = max(0.01, self.current_speed)

        # Twist 出力
        twist = Twist()
        twist.linear.x = float(self.current_speed)
        twist.angular.z = float(-steer)

        self.cmd_pub.publish(twist)

        self.get_logger().info(
            f"AI cmd_vel: v={twist.linear.x:.3f}, w={twist.angular.z:.3f}, target={target_speed:.3f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = AIDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
