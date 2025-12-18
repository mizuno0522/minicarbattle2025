#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Range
import math

class MultiSonarNode(Node):
    def __init__(self):
        super().__init__('multi_sonar_node')
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(OccupancyGrid, 'map', self.map_callback, 10)

        # 5つのセンサー用Publisher
        self.publishers = {
            "front_center": self.create_publisher(Range, 'ultrasonic/front_center', 10),
            "front_left": self.create_publisher(Range, 'ultrasonic/front_left', 10),
            "front_right": self.create_publisher(Range, 'ultrasonic/front_right', 10),
            "side_left": self.create_publisher(Range, 'ultrasonic/side_left', 10),
            "side_right": self.create_publisher(Range, 'ultrasonic/side_right', 10),
        }

        self.map = None
        self.pose = None

    def map_callback(self, msg: OccupancyGrid):
        self.map = msg

    def odom_callback(self, msg: Odometry):
        self.pose = msg.pose.pose
        if self.map:
            self.publish_all_ranges()

    def publish_all_ranges(self):
        px = self.pose.position.x
        py = self.pose.position.y
        q = self.pose.orientation
        yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y),
                         1.0 - 2.0*(q.y*q.y + q.z*q.z))

        # センサー方向の定義
        sensor_angles = {
            "front_center": yaw,
            "front_left": yaw + math.radians(30),
            "front_right": yaw - math.radians(30),
            "side_left": yaw + math.radians(90),
            "side_right": yaw - math.radians(90),
        }

        for name, angle in sensor_angles.items():
            dist = self.raycast(px, py, angle)
            self.publish_range(name, dist)

    def raycast(self, px, py, angle):
        res = self.map.info.resolution
        ox = self.map.info.origin.position.x
        oy = self.map.info.origin.position.y
        width = self.map.info.width
        height = self.map.info.height
        data = self.map.data

        max_range = 2.0
        step = res / 2.0
        dist = max_range
        for r in [i*step for i in range(int(max_range/step))]:
            tx = px + r * math.cos(angle)
            ty = py + r * math.sin(angle)
            gx = int((tx - ox) / res)
            gy = int((ty - oy) / res)
            if gx < 0 or gy < 0 or gx >= width or gy >= height:
                dist = r
                break
            idx = gy * width + gx
            if data[idx] > 50:  # 障害物セル
                dist = r
                break
        return dist

    def publish_range(self, name, dist):
        msg = Range()
        msg.header.frame_id = f"sensor_{name}"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(30.0)
        msg.min_range = 0.05
        msg.max_range = 2.0
        msg.range = dist
        self.publishers[name].publish(msg)
        self.get_logger().info(f"{name}: {dist:.2f} m")

def main(args=None):
    rclpy.init(args=args)
    node = MultiSonarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
