#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion, TransformStamped
from tf2_ros import TransformBroadcaster
import socket
import threading
import time
import math

class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')

        # ROS2 Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom_raw', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # UDP設定
        self.UDP_IP = '0.0.0.0'
        self.UDP_PORT = 5015
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((self.UDP_IP, self.UDP_PORT))

        # オドメトリ状態
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = time.time()

        # 受信スレッド開始
        threading.Thread(target=self.receive_loop, daemon=True).start()

    def receive_loop(self):
        while True:
            data, _ = self.sock.recvfrom(1024)
            try:
                # Raspberry PiからのCSV: distance,roll,pitch,yaw
                parts = data.decode().strip().split(',')
                if len(parts) != 4:
                    continue
                distance = float(parts[0])
                roll = math.radians(float(parts[1]))
                pitch = math.radians(float(parts[2]))
                yaw = math.radians(float(parts[3]))
            except Exception:
                continue

            # 時間差
            current_time = time.time()
            dt = current_time - self.last_time
            self.last_time = current_time

            # オドメトリ更新（yaw方向に直進と仮定）
            dx = distance * math.cos(self.theta)
            dy = distance * math.sin(self.theta)
            self.x += dx
            self.y += dy
            self.theta = yaw  # IMUのyawを使用

            # クォータニオン変換
            q = self.euler_to_quaternion(roll, pitch, yaw)

            # Odometryメッセージ生成
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation = q
            odom.twist.twist.linear.x = distance / dt if dt > 0 else 0.0
            odom.twist.twist.angular.z = 0.0
            self.odom_pub.publish(odom)

            # IMUメッセージ生成
            imu_msg = Imu()
            imu_msg.header.stamp = odom.header.stamp
            imu_msg.header.frame_id = 'imu_link'
            imu_msg.orientation = q
            # 加速度・角速度は未使用ならゼロでOK
            self.imu_pub.publish(imu_msg)

            # TFブロードキャスト（odom → base_link）
            self.publish_tf(self.x, self.y, self.theta)

    def publish_tf(self, x, y, theta):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation = self.euler_to_quaternion(0.0, 0.0, theta)
        self.tf_broadcaster.sendTransform(t)

    def euler_to_quaternion(self, roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = Quaternion()
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        return q

def main():
    rclpy.init()
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
