#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point, Quaternion
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
import math
import tf_transformations

class VehicleNode(Node):
    def __init__(self):
        super().__init__('vehicle_node')
        self.subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_callback,
            10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.marker_pub = self.create_publisher(Marker, 'vehicle_marker', 10)
        self.timer = self.create_timer(0.05, self.update)  # 20Hz更新

        # 車両状態
        self.x = 2.0   # コース中央付近
        self.y = 1.0
        self.yaw = 1.57  # 90度向き
        self.v = 0.0
        self.steer_angle = 0.0

        # 車両パラメータ
        self.wheelbase = 0.26  # 260mm
        self.length = 0.45
        self.width = 0.18
        self.height = 0.12

    def cmd_callback(self, msg: Twist):
        self.v = msg.linear.x
        self.steer_angle = msg.angular.z

    def update(self):
        dt = 0.05
        if abs(self.steer_angle) > 1e-3:
            turning_radius = self.wheelbase / math.tan(self.steer_angle)
            angular_velocity = self.v / turning_radius
        else:
            angular_velocity = 0.0

        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += angular_velocity * dt

        # Odometry
        odom = Odometry()
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"
        odom.header.stamp = self.get_clock().now().to_msg()

        odom.pose.pose.position = Point(x=self.x, y=self.y, z=0.0)
        q = tf_transformations.quaternion_from_euler(0, 0, self.yaw)
        odom.pose.pose.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = angular_velocity
        self.odom_pub.publish(odom)

        # Marker (TT-02風の車体)
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "vehicle"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = odom.pose.pose
        marker.scale.x = self.length
        marker.scale.y = self.width
        marker.scale.z = self.height
        marker.color.r = 0.2
        marker.color.g = 0.6
        marker.color.b = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = VehicleNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
