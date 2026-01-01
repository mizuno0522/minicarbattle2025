#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point, Quaternion
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
import math
import transforms3d

class VehicleNode(Node):
    def __init__(self):
        super().__init__('vehicle_node')
        
        # --- 配信・購読設定 ---
        self.marker_pub = self.create_publisher(MarkerArray, 'vehicle_marker_array', 10)
        self.cmd_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_callback, 10)
        # ※odomの購読はステアリング角度計算などの補助にのみ使用
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.update_display)

        # 車両定数
        self.L = 0.60  # 全長
        self.W = 0.25  # 車幅
        self.H_body = 0.08 # ベースの高さ
        self.R = 0.07      # タイヤ半径
        
        self.steer_angle = 0.0

    def cmd_callback(self, msg: Twist):
        """制御入力からタイヤの切れ角を算出"""
        v = msg.linear.x
        yaw_rate = msg.angular.z
        if abs(v) > 0.01:
            self.steer_angle = math.atan2(yaw_rate * self.L, v)
            self.steer_angle = max(min(self.steer_angle, 0.6), -0.6)

    def odom_callback(self, msg: Odometry):
        """オドメトリ情報は必要に応じて使用（現在は主にTFで位置が決定されるため補助）"""
        pass

    def update_display(self):
        """車両パーツを base_link 座標系で配信"""
        now = self.get_clock().now().to_msg()
        ma = MarkerArray()
        
        # --- 1. 車体パーツ (基準: base_link) ---
        # VehicleNode.py の update_display 内
        # 荷台
        bed = self.create_piece(0, Marker.CUBE, [self.L*0.4, self.W, self.H_body], 
                               [self.L*0.3, 0, self.H_body/2 + self.R], [0,0,0,1], [0.0, 0.8, 0.0, 1.0])
        ma.markers.append(self.transform_marker(bed, now))

        # キャビン
        cabin = self.create_piece(1, Marker.CUBE, [self.L*0.45, self.W*0.95, self.H_body*1.8], 
                                 [-self.L*0.05, 0, self.H_body + self.R], [0,0,0,1], [1.0, 0.0, 0.0, 1.0])
        ma.markers.append(self.transform_marker(cabin, now))

        # ボンネット
        bonnet = self.create_piece(2, Marker.CUBE, [self.L*0.25, self.W*0.8, self.H_body], 
                                  [-self.L*0.35, 0, self.H_body/2 + self.R], [0,0,0,1], [1.0, 0.0, 0.0, 1.0])
        ma.markers.append(self.transform_marker(bonnet, now))

        # --- 2. タイヤの配置 ---
        tire_configs = [
            {"id": 3, "pos": [self.L*0.35,  self.W*0.55], "is_steer": True},  # 前左
            {"id": 4, "pos": [self.L*0.35, -self.W*0.55], "is_steer": True},  # 前右
            {"id": 5, "pos": [-self.L*0.35,  self.W*0.55], "is_steer": False}, # 後左
            {"id": 6, "pos": [-self.L*0.35, -self.W*0.55], "is_steer": False}, # 後右
        ]

        for config in tire_configs:
            q_base = transforms3d.euler.euler2quat(1.57, 0, 0)
            s_angle = self.steer_angle if config["is_steer"] else 0.0
            q_steer = transforms3d.euler.euler2quat(0, 0, s_angle)
            q_combined = transforms3d.quaternions.qmult(q_steer, q_base)
            
            tire = self.create_piece(config["id"], Marker.CYLINDER, [self.R*2, self.R*2, 0.06], 
                                    [config["pos"][0], config["pos"][1], self.R], 
                                    [q_combined[1], q_combined[2], q_combined[3], q_combined[0]], [0.1, 0.1, 0.1, 1.0])
            ma.markers.append(self.transform_marker(tire, now))

        self.marker_pub.publish(ma)

    def create_piece(self, id, type, scale, local_pos, local_orient, color):
        m = Marker()
        # 【最重要】基準座標系を base_link に変更
        m.header.frame_id = "base_link"
        m.ns, m.id, m.type, m.action = "truck", id, type, Marker.ADD
        m.scale.x, m.scale.y, m.scale.z = [float(s) for s in scale]
        m.pose.position = Point(x=float(local_pos[0]), y=float(local_pos[1]), z=float(local_pos[2]))
        m.pose.orientation = Quaternion(x=float(local_orient[0]), y=float(local_orient[1]), 
                                        z=float(local_orient[2]), w=float(local_orient[3]))
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    def transform_marker(self, marker, stamp):
        """タイムスタンプを更新するだけの最小限の処理"""
        marker.header.stamp = stamp
        # 自前での座標変換ロジックはすべて削除（TFが自動で行うため）
        return marker

def main():
    rclpy.init()
    node = VehicleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
