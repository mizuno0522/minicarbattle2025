#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import smbus2
import math
import time

class MPU6050Node(Node):
    def __init__(self):
        super().__init__('imu_node')
        # I2C初期化
        self.bus = smbus2.SMBus(1)
        self.address = 0x68
        self.bus.write_byte_data(self.address, 0x6B, 0)  # Wake up MPU6050
        # Publisher作成
        self.publisher_ = self.create_publisher(Imu, '/imu/data_raw', 10)
        # 10Hzタイマー
        self.timer = self.create_timer(0.1, self.publish_imu_data)

    def read_word(self, reg, retries=3):
        for i in range(retries):
            try:
                high = self.bus.read_byte_data(self.address, reg)
                low = self.bus.read_byte_data(self.address, reg + 1)
                return (high << 8) + low
            except OSError as e:
                self.get_logger().warn(f"I2C read failed at reg {hex(reg)} (try {i+1}): {e}")
                time.sleep(0.01)
        return 0  # fallback value

    def publish_imu_data(self):
        imu_msg = Imu()

        # 加速度（m/s^2）
        accel_scale = 16384.0
        imu_msg.linear_acceleration.x = self.read_word(0x3B) / accel_scale * 9.80665
        imu_msg.linear_acceleration.y = self.read_word(0x3D) / accel_scale * 9.80665
        imu_msg.linear_acceleration.z = self.read_word(0x3F) / accel_scale * 9.80665

        # 角速度（rad/s）
        gyro_scale = 131.0
        deg2rad = math.pi / 180.0
        imu_msg.angular_velocity.x = self.read_word(0x43) / gyro_scale * deg2rad
        imu_msg.angular_velocity.y = self.read_word(0x45) / gyro_scale * deg2rad
        imu_msg.angular_velocity.z = self.read_word(0x47) / gyro_scale * deg2rad

        # ヘッダー
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'

        self.publisher_.publish(imu_msg)

def main():
    rclpy.init()
    node = MPU6050Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
