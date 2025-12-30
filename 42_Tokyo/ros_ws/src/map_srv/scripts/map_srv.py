#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, MapMetaData
from PIL import Image
from ament_index_python.packages import get_package_share_directory
import numpy as np
import time
import os

class SimpleMapServer(Node):
    def __init__(self):
        super().__init__('map_server')

        # パラメータ
        self.declare_parameter('resolution', 0.01)
        resolution = self.get_parameter('resolution').value

        # 画像読み込み
        pkg_share = get_package_share_directory('map_srv')
        image_path = os.path.join(pkg_share, "map", "course_map.png")
        img = Image.open(image_path).convert('L')  # グレースケール
        img = np.array(img)

        # OccupancyGrid 形式に変換
        # 白(255) → 0（自由空間）
        # 黒(0)   → 100（障害物）
        data = np.where(img < 128, 100, 0).astype(np.int8)
        data = data.flatten().tolist()

        # メタデータ
        self.map_msg = OccupancyGrid()
        self.map_msg.header.frame_id = 'map'

        self.map_msg.info = MapMetaData()
        self.map_msg.info.resolution = resolution
        self.map_msg.info.width = img.shape[1]
        self.map_msg.info.height = img.shape[0]
        
        # RViz2 の中央に配置するためのオフセット
        self.map_msg.info.origin.position.x = - (img.shape[1] * resolution) / 2.0
        self.map_msg.info.origin.position.y = - (img.shape[0] * resolution) / 2.0
        self.map_msg.info.origin.position.z = 0.0

        self.map_msg.data = data

        # publisher
        self.pub = self.create_publisher(OccupancyGrid, 'map', 10)
        self.timer = self.create_timer(0.5, self.publish_map)

        self.get_logger().info(f"Loaded map: {image_path}")

    def publish_map(self):
        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.map_msg)

def main():
    rclpy.init()
    node = SimpleMapServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
