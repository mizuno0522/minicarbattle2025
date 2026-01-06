#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import gymnasium as gym
from gymnasium import spaces
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Bool
import numpy as np
import time
import math

class RLenv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self):
        super().__init__()

        # --- ROS2 初期化 ---
        rclpy.init(args=None)
        self.node = Node("gymnasium_reinforcement_learning_env")

        # --- Publisher ---
        self.cmd_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.reset_pub = self.node.create_publisher(Bool, "/reset", 10)

        # --- Subscribers ---
        self.odom_sub = self.node.create_subscription(
            Odometry, "/odom", self.odom_callback, 10
        )

        # 超音波 5 本
        self.sonar_topics = {
            "front_center": "/sonar/front_center",
            "front_left": "/sonar/front_left",
            "front_right": "/sonar/front_right",
            "side_left": "/sonar/side_left",
            "side_right": "/sonar/side_right",
        }
        self.latest_sonar = {k: None for k in self.sonar_topics.keys()}

        for key, topic in self.sonar_topics.items():
            self.node.create_subscription(
                Float32,
                topic,
                lambda msg, k=key: self.sonar_callback(msg, k),
                10
            )

        # --- 内部状態 ---
        self.latest_odom = None

        # --- 行動空間（スロットル, ステアリング） ---
        self.action_space = spaces.Box(
            low=np.array([-1.0, -1.0]),
            high=np.array([1.0, 1.0]),
            dtype=np.float32
        )

        # --- 観測空間（超音波5 + odom x,y,yaw = 8 次元） ---
        self.observation_space = spaces.Box(
            low=-np.inf,
            high=np.inf,
            shape=(8,),
            dtype=np.float32
        )

        self.step_count = 0
        self.max_steps = 500

    # ============================================================
    # ROS2 コールバック
    # ============================================================
    def odom_callback(self, msg):
        self.latest_odom = msg

    def sonar_callback(self, msg, key):
        self.latest_sonar[key] = msg.data

    # ============================================================
    # Gym API: reset()
    # ============================================================
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)

        self._reset_simulation()

        obs = self._wait_for_observation()

        self.step_count = 0
        return obs, {}

    # ============================================================
    # Gym API: step()
    # ============================================================
    def step(self, action):
        self.step_count += 1

        # --- 行動を ROS2 に送信 ---
        twist = Twist()
        twist.linear.x = float(action[0])      # throttle
        twist.angular.z = float(action[1])     # steering
        self.cmd_pub.publish(twist)

        # --- 観測 ---
        obs = self._wait_for_observation()

        # --- 報酬 ---
        reward = self._compute_reward(obs, action)

        # --- 終了判定 ---
        done = self._check_done(obs)
        truncated = self.step_count >= self.max_steps

        return obs, reward, done, truncated, {}

    # ============================================================
    # 観測生成
    # ============================================================
    def _sanitize_distance(self, d_raw, max_dist=2.0):
        if d_raw is None or np.isinf(d_raw):
            return 0
        return float(np.clip(d_raw, 0.0, max_dist))

    def _wait_for_observation(self):
        timeout = time.time() + 1.0

        while True:
            rclpy.spin_once(self.node, timeout_sec=0.01)

            if (
                self.latest_odom is not None and
                all(v is not None for v in self.latest_sonar.values())
            ):
                break

            if time.time() > timeout:
                print("Warning: observation timeout")
                break

        # --- 超音波（mm） ---
        fc = self._sanitize_distance(self.latest_sonar["front_center"])
        fl = self._sanitize_distance(self.latest_sonar["front_left"])
        fr = self._sanitize_distance(self.latest_sonar["front_right"])
        sl = self._sanitize_distance(self.latest_sonar["side_left"])
        sr = self._sanitize_distance(self.latest_sonar["side_right"])

        # --- Odom ---
        x = self.latest_odom.pose.pose.position.x
        y = self.latest_odom.pose.pose.position.y

        q = self.latest_odom.pose.pose.orientation
        yaw = self._quat_to_yaw(q)

        obs = np.array([fc, fl, fr, sl, sr, x, y, yaw], dtype=np.float32)
        return obs

    # ============================================================
    # 報酬関数（時計回り・左外壁追従）
    # ============================================================
    def _compute_reward(self, obs, action=None):
        fc, fl, fr, sl, sr = obs[:5]

        reward = 0.0

        # --- パラメータ（mm） ---
        target    = 0.25   # 左外壁からの理想距離
        too_close = 0.12   # 危険
        too_far   = 0.60   # 外周から離れすぎ

        # --- 1. 左外壁との距離をターゲットに近づける ---
        err = (sl - target) / 0.3
        reward -= abs(err)

        # --- 2. 左外壁に近すぎる ---
        if sl < too_close:
            reward -= 2

        # --- 3. 左外壁から離れすぎる（内側に寄りすぎ） ---
        if sl > too_far:
            reward -= 0.5

        # --- 4. 前方の安全性 ---
        d_front = min(fc, fl, fr)
        if d_front < 0.15:
            reward -= 2.0

        # --- 5. 内側（右側）に寄りすぎない ---
        if sr < 0.15:
            reward -= 1.0

        # --- 6. steering の滑らかさ ---
        if action is not None:
            reward -= 0.05 * abs(float(action[1]))

        # --- 7. 前進ボーナス ---
        reward += 0.1

        return reward

    # ============================================================
    # 終了判定
    # ============================================================
    def _check_done(self, obs):
        fc, fl, fr, sl, sr = obs[:5]

        # 衝突
        if min(fc, fl, fr, sl, sr) <= 0.05:
            print(f"[DONE] collision: {fc:.3f}, {fl:.3f}, {fr:.3f}, {sl:.3f}, {sr:.3f}")
            return True

        return False

    # ============================================================
    # シミュレーションリセット（/reset publish）
    # ============================================================
    def _reset_simulation(self):
        msg = Bool()
        msg.data = True
        self.reset_pub.publish(msg)

        rclpy.spin_once(self.node, timeout_sec=0.1) 
        # time.sleep(0.1)

        self.latest_odom = None
        for k in self.latest_sonar.keys():
            self.latest_sonar[k] = None

    # ============================================================
    # クォータニオン → yaw
    # ============================================================
    def _quat_to_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    # ============================================================
    # 終了処理
    # ============================================================
    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
