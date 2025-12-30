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

        # ラジコンの寸法
        self.L = 0.45  # 長さ
        self.W = 0.25  # 幅
        self.H = 0.10  # 高さ
        self.R = 0.06  # タイヤ半径

    def cmd_callback(self, msg: Twist):
        self.v = msg.linear.x
        self.yaw_rate = msg.angular.z

    def update(self):
        # 位置更新
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw += self.yaw_rate * self.dt

        # クォータニオン (w,x,y,z) -> (x,y,z,w)
        q = transforms3d.euler.euler2quat(0.0, 0.0, self.yaw)
        ros_q = Quaternion(x=q[1], y=q[2], z=q[3], w=q[0])

        # Odom Publish
        now = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = now, "map"
        odom.pose.pose.position = Point(x=float(self.x), y=float(self.y), z=self.R)
        odom.pose.pose.orientation = ros_q
        self.odom_pub.publish(odom)

        # MarkerArrayの作成
        ma = MarkerArray()
        
        # 1. 車体 (CUBE)
        body = self.create_piece(0, Marker.CUBE, [self.L, self.W, self.H], [0,0,0], [0,0,0,1], [0.1, 0.5, 0.8, 1.0])
        body.header.stamp, body.pose = now, odom.pose.pose
        ma.markers.append(body)

        # 2. タイヤ4つ (CYLINDER)
        # タイヤの向き（Y軸を軸にするため90度回転）
        t_q = transforms3d.euler.euler2quat(1.57, 0, 0) 
        tire_rot = [t_q[1], t_q[2], t_q[3], t_q[0]]

        offsets = [
            (self.L*0.3,  self.W*0.6), (self.L*0.3, -self.W*0.6),
            (-self.L*0.3, self.W*0.6), (-self.L*0.3, -self.W*0.6)
        ]

        for i, (ox, oy) in enumerate(offsets):
            # 車体座標系から見たタイヤの位置を計算
            s, c = math.sin(self.yaw), math.cos(self.yaw)
            tx = self.x + (ox * c - oy * s)
            ty = self.y + (ox * s + oy * c)
            
            tire = self.create_piece(i+1, Marker.CYLINDER, [self.R*2, self.R*2, 0.05], [tx, ty, self.R], ros_q, [0.1, 0.1, 0.1, 1.0])
            # タイヤを横に向けるための追加回転
            q_orig = [tire.pose.orientation.w, tire.pose.orientation.x, tire.pose.orientation.y, tire.pose.orientation.z]
            q_new = transforms3d.quaternions.qmult(q_orig, t_q)
            tire.pose.orientation = Quaternion(x=q_new[1], y=q_new[2], z=q_new[3], w=q_new[0])
            tire.header.stamp = now
            ma.markers.append(tire)

        self.marker_pub.publish(ma)

    def create_piece(self, id, type, scale, pos, orient, color):
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = "rc_car", id, type, Marker.ADD
        m.scale.x, m.scale.y, m.scale.z = float(scale[0]), float(scale[1]), float(scale[2])
        m.pose.position = Point(x=float(pos[0]), y=float(pos[1]), z=float(pos[2]))
        if isinstance(orient, list):
            m.pose.orientation = Quaternion(x=orient[0], y=orient[1], z=orient[2], w=orient[3])
        else:
            m.pose.orientation = orient
        m.color.r, m.color.g, m.color.b, m.color.a = color[0], color[1], color[2], color[3]
        return m

def main():
    rclpy.init()
    node = VehicleNode()
    try: rclpy.spin(node)
    except: pass
    finally: rclpy.shutdown()

if __name__ == '__main__':
    main()
