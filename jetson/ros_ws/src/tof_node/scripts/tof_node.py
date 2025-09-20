#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
import socket
import zlib
import msgpack
import msgpack_numpy as m
import numpy as np

from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header
import struct

m.patch()

class UDPDepthReceiver(Node):
    def __init__(self):
        super().__init__('udp_depth_receiver')

        self.image_pub = self.create_publisher(Image, '/depth_image', 10)
        self.pc_pub = self.create_publisher(PointCloud2, '/point_cloud', 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', 5005))

        self.timer = self.create_timer(0.01, self.receive_and_publish)

    def receive_and_publish(self):
        try:
            data, _ = self.sock.recvfrom(65535)
            decompressed = zlib.decompress(data)
            unpacked = msgpack.unpackb(decompressed, raw=False)

            frame_id = unpacked['frame_id']
            points = unpacked['points'].astype(np.float32) / 1000.0  # mm → m

            # Depth Image生成（Z成分のみ）
            z = points[:, 2].reshape(-1, 1)
            depth_image = (z * 1000).astype(np.uint16)  # m → mm → uint16

            img_msg = Image()
            img_msg.header = Header()
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = frame_id
            img_msg.height = z.shape[0]
            img_msg.width = 1
            img_msg.encoding = '16UC1'
            img_msg.is_bigendian = False
            img_msg.step = 2
            img_msg.data = depth_image.tobytes()

            self.image_pub.publish(img_msg)

            # PointCloud2生成
            pc_msg = PointCloud2()
            pc_msg.header = img_msg.header
            pc_msg.height = 1
            pc_msg.width = points.shape[0]
            pc_msg.is_dense = False
            pc_msg.is_bigendian = False
            pc_msg.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            pc_msg.point_step = 12
            pc_msg.row_step = pc_msg.point_step * points.shape[0]
            pc_msg.data = b''.join([struct.pack('fff', *pt) for pt in points])

            self.pc_pub.publish(pc_msg)

        except Exception as e:
            self.get_logger().warn(f"Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = UDPDepthReceiver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
