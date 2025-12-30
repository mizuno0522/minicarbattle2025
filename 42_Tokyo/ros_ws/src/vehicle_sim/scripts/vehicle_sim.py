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
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'vehicle_marker_array', 10)
        self.subscription = self.create_subscription(Twist, 'cmd_vel', self.cmd_callback, 10)
        
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.update)

        # 車両状態
        self.x, self.y, self.yaw = -2.5, 2.0, 0.0
        self.v, self.yaw_rate = 0.0, 0.0

        # 寸法設定 (ラジコンサイズベース)
        self.L = 0.60  # 全長
        self.W = 0.25  # 車幅
        self.H_body = 0.08 # ベースの高さ
        self.R = 0.07      # タイヤ半径
        
        # ステアリング角（切れ角のみ）
        self.steer_angle = 0.0

    def cmd_callback(self, msg: Twist):
        self.v = msg.linear.x
        self.yaw_rate = msg.angular.z
        
        # 進行方向（前側の荷台側）のタイヤの切れ角を計算
        if abs(self.v) > 0.01:
            self.steer_angle = math.atan2(self.yaw_rate * self.L, self.v)
            self.steer_angle = max(min(self.steer_angle, 0.6), -0.6)

    def update(self):
        # 位置・姿勢の更新
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw += self.yaw_rate * self.dt

        now = self.get_clock().now().to_msg()
        q_body = transforms3d.euler.euler2quat(0.0, 0.0, self.yaw)
        ros_q_body = Quaternion(x=q_body[1], y=q_body[2], z=q_body[3], w=q_body[0])

        # Odometry Publish
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = now, "map"
        odom.pose.pose.position = Point(x=float(self.x), y=float(self.y), z=self.R)
        odom.pose.pose.orientation = ros_q_body
        self.odom_pub.publish(odom)

        ma = MarkerArray()
        
        # --- 1. 車体パーツ構成 ---
        
        # 荷台 (最前部: 緑色)
        bed = self.create_piece(0, Marker.CUBE, [self.L*0.4, self.W, self.H_body], 
                               [self.L*0.3, 0, self.H_body/2], [0,0,0,1], [0.0, 0.8, 0.0, 1.0])
        ma.markers.append(self.transform_marker(bed, now))

        # キャビン (中央部: 赤色、広く高く)
        cabin = self.create_piece(1, Marker.CUBE, [self.L*0.45, self.W*0.95, self.H_body*1.8], 
                                 [-self.L*0.05, 0, self.H_body], [0,0,0,1], [1.0, 0.0, 0.0, 1.0])
        ma.markers.append(self.transform_marker(cabin, now))

        # ボンネット (最後部: 赤色、少し低め)
        bonnet = self.create_piece(2, Marker.CUBE, [self.L*0.25, self.W*0.8, self.H_body], 
                                  [-self.L*0.35, 0, self.H_body/2], [0,0,0,1], [1.0, 0.0, 0.0, 1.0])
        ma.markers.append(self.transform_marker(bonnet, now))

        # --- 2. タイヤの配置 (ステアリングのみ適用) ---
        tire_configs = [
            {"id": 3, "pos": [self.L*0.35,  self.W*0.55], "is_steer": True},  # 前左
            {"id": 4, "pos": [self.L*0.35, -self.W*0.55], "is_steer": True},  # 前右
            {"id": 5, "pos": [-self.L*0.35,  self.W*0.55], "is_steer": False}, # 後左
            {"id": 6, "pos": [-self.L*0.35, -self.W*0.55], "is_steer": False}, # 後右
        ]

        for config in tire_configs:
            # 1. 基本姿勢 (X軸90度回転してシリンダーを横にする)
            q_base = transforms3d.euler.euler2quat(1.57, 0, 0)
            
            # 2. ステアリング回転 (前輪のみ)
            s_angle = self.steer_angle if config["is_steer"] else 0.0
            q_steer = transforms3d.euler.euler2quat(0, 0, s_angle)
            
            # 合成: ステア * 基本姿勢
            q_combined = transforms3d.quaternions.qmult(q_steer, q_base)
            
            tire = self.create_piece(config["id"], Marker.CYLINDER, [self.R*2, self.R*2, 0.06], 
                                    [config["pos"][0], config["pos"][1], 0], 
                                    [q_combined[1], q_combined[2], q_combined[3], q_combined[0]], [0.1, 0.1, 0.1, 1.0])
            ma.markers.append(self.transform_marker(tire, now))

        self.marker_pub.publish(ma)

    def create_piece(self, id, type, scale, local_pos, local_orient, color):
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = "truck", id, type, Marker.ADD
        m.scale.x, m.scale.y, m.scale.z = [float(s) for s in scale]
        m.pose.position = Point(x=float(local_pos[0]), y=float(local_pos[1]), z=float(local_pos[2]))
        m.pose.orientation = Quaternion(x=float(local_orient[0]), y=float(local_orient[1]), 
                                        z=float(local_orient[2]), w=float(local_orient[3]))
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    def transform_marker(self, marker, stamp):
        marker.header.stamp = stamp
        lx, ly, lz = marker.pose.position.x, marker.pose.position.y, marker.pose.position.z
        s, c = math.sin(self.yaw), math.cos(self.yaw)
        marker.pose.position.x = self.x + (lx * c - ly * s)
        marker.pose.position.y = self.y + (lx * s + ly * c)
        marker.pose.position.z = self.R + lz
        
        q_body = transforms3d.euler.euler2quat(0, 0, self.yaw)
        q_local = [marker.pose.orientation.w, marker.pose.orientation.x, 
                   marker.pose.orientation.y, marker.pose.orientation.z]
        q_final = transforms3d.quaternions.qmult(q_body, q_local)
        marker.pose.orientation = Quaternion(x=q_final[1], y=q_final[2], z=q_final[3], w=q_final[0])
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
