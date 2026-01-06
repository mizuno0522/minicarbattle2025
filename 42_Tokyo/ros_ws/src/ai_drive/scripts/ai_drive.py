#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory

import numpy as np
import torch
import torch.nn as nn
import pickle
import os

# =========================
# モデル定義（学習時と同一のもの）
# =========================
class SteeringNetDirect(nn.Module):
    def __init__(self, input_dim=6, hidden_dims=[128,128,64]):
        super().__init__()
        self.fc1 = nn.Linear(input_dim, hidden_dims[0])
        self.fc2 = nn.Linear(hidden_dims[0], hidden_dims[1])
        self.fc3 = nn.Linear(hidden_dims[1], hidden_dims[2])
        self.fc4 = nn.Linear(hidden_dims[2], 1)
        self.relu = nn.ReLU()

    def forward(self, x):
        x = self.relu(self.fc1(x))
        x = self.relu(self.fc2(x))
        x = self.relu(self.fc3(x))
        return self.fc4(x)

class AIDrive(Node):
    def __init__(self):
        super().__init__('ai_drive')

        # =========================
        # モデルとスケーラーの読み込み
        # =========================
        pkg_share = get_package_share_directory('ai_drive')
        MODEL_PATH = os.path.join(pkg_share, "model", "steer_model_4layer.pth")
        SCALER_X_PATH = os.path.join(pkg_share, "model", "input_scaler_X_6in.pkl")
        SCALER_Y_PATH = os.path.join(pkg_share, "model", "output_scaler_steer_4layer.pkl")

        # PyTorchモデルの初期化と重みのロード
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = SteeringNetDirect()
        self.model.load_state_dict(torch.load(MODEL_PATH, map_location=self.device))
        self.model.to(self.device)
        self.model.eval() # 推論モード

        # スケーラーのロード
        with open(SCALER_X_PATH, "rb") as f:
            self.scaler_X = pickle.load(f)
        with open(SCALER_Y_PATH, "rb") as f:
            self.scaler_y = pickle.load(f)

        self.get_logger().info("PyTorchモデルとスケーラーを読み込みました。")

        # =========================
        # パラメータ
        # =========================
        self.MAX_STEER = np.deg2rad(20)
        self.V_MAX = 0.25
        self.V_MIN = 0.05
        self.SPEED_SENSITIVITY = 0.5

        self.ACCEL_GAIN = 0.5
        self.BRAKE_GAIN = 0.25
        self.MAX_ACCEL_STEP = 0.01
        self.MAX_BRAKE_STEP = 0.02

        self.current_speed = 0.0
        self.run_flag = False

        # 入力センサー値（学習時の順番：sonar_front, l45, r45, l90, r90, speed）
        self.sonar = {
            "s_0": float('inf'),
            "s_L45": float('inf'),
            "s_R45": float('inf'),
            "s_L90": float('inf'),
            "s_R90": float('inf')
        }

        # トピック名マッピング（車両の取り付け位置に合わせて調整）
        topic_map = {
            "/sonar/front_center": "s_0",
            "/sonar/front_left":   "s_L45",
            "/sonar/front_right":  "s_R45",
            "/sonar/side_left":    "s_L90",
            "/sonar/side_right":   "s_R90"
        }

        for topic, key in topic_map.items():
            self.create_subscription(Range, topic, self.make_callback(key), 10)

        self.create_subscription(Bool, '/run', self.run_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.control_loop)

    def make_callback(self, key):
        def callback(msg):
            self.sonar[key] = msg.range
        return callback

    def run_callback(self, msg: Bool):
        self.run_flag = msg.data
        if not self.run_flag:
            self.cmd_pub.publish(Twist())
            self.get_logger().info("停止命令を受信")

    def control_loop(self):
        if not self.run_flag:
            return

        # 学習時の入力順序: ['sonar_front','sonar_l45','sonar_r45','sonar_l90','sonar_r90','speed']
        input_data = np.array([[
            self.sonar["s_0"],
            self.sonar["s_L45"],
            self.sonar["s_R45"],
            self.sonar["s_L90"],
            self.sonar["s_R90"],
            self.current_speed
        ]])

        # infが含まれる場合は一旦停止または待機
        if np.isinf(input_data).any():
            return

        # 1. 前処理（スケーリング）
        input_scaled = self.scaler_X.transform(input_data)
        input_tensor = torch.tensor(input_scaled, dtype=torch.float32).to(self.device)

        # 2. 推論
        with torch.no_grad():
            steer_scaled = self.model(input_tensor).cpu().numpy()

        # 3. 後処理（逆スケーリング）
        steer_pred = float(self.scaler_y.inverse_transform(steer_scaled)[0][0])
        
        # クリップ（ラジコンの最大切れ角制限）
        steer = np.clip(steer_pred, -self.MAX_STEER, self.MAX_STEER)

        # 4. 速度制御ロジック
        target_speed = self.V_MAX - (self.V_MAX - self.V_MIN) * \
                       (abs(steer) / self.MAX_STEER) ** self.SPEED_SENSITIVITY
        
        speed_error = target_speed - self.current_speed
        if speed_error > 0:
            accel = np.clip(speed_error * self.ACCEL_GAIN, 0, self.MAX_ACCEL_STEP)
        else:
            accel = np.clip(speed_error * self.BRAKE_GAIN, -self.MAX_BRAKE_STEP, 0)

        self.current_speed += accel
        self.current_speed = max(0.01, self.current_speed)

        # 5. 指令値送信
        twist = Twist()
        twist.linear.x = float(self.current_speed)
        twist.angular.z = float(-steer) # ステアリングの向きが逆ならマイナスを取る
        self.cmd_pub.publish(twist)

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
