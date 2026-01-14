#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField, Temperature
import smbus2
import math
import time
import yaml
import numpy as np


class MPU9250Node(Node):
    def __init__(self):
        super().__init__('mpu9250')

        # ---- I2C ----
        self.bus = smbus2.SMBus(1)
        self.addr_mpu = 0x68
        self.addr_mag = 0x0C

        # ---- MPU6500 初期化 ----
        self.bus.write_byte_data(self.addr_mpu, 0x6B, 0x00)
        self.bus.write_byte_data(self.addr_mpu, 0x1B, 0x00)
        self.bus.write_byte_data(self.addr_mpu, 0x1C, 0x00)

        # ---- AK8963 初期化 ----
        self.init_ak8963()

        # ---- キャリブレーション読み込み ----
        calib_path = self.declare_parameter(
            'mag_calib_file', 'mag_calib.yaml'
        ).get_parameter_value().string_value

        self.mag_offset = np.zeros(3)
        self.mag_softiron = np.eye(3)

        try:
            with open(calib_path, 'r') as f:
                calib = yaml.safe_load(f)

            self.mag_offset = np.array(calib['magnetometer']['offset'])
            self.mag_softiron = np.array(calib['magnetometer']['softiron_matrix'])

            # shape チェック
            if self.mag_offset.shape != (3,):
                raise ValueError("offset must be length 3")
            if self.mag_softiron.shape != (3, 3):
                raise ValueError("softiron_matrix must be 3x3")

            self.get_logger().info(f'Loaded mag calibration from {calib_path}')

        except Exception as e:
            self.get_logger().warn(f'Failed to load mag calibration: {e}')
            self.get_logger().warn('Using zero offset and identity softiron matrix.')
            self.mag_offset = np.zeros(3)
            self.mag_softiron = np.eye(3)

        # ---- Publisher ----
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.pub_mag = self.create_publisher(MagneticField, '/imu/mag', 10)
        self.pub_mag_raw = self.create_publisher(MagneticField, '/imu/mag_raw', 10)
        self.pub_temp = self.create_publisher(Temperature, '/imu/temp', 10)

        # 50Hz
        self.timer = self.create_timer(0.02, self.publish_data)

    # ---- Utility ----
    def read_word(self, addr, reg):
        high = self.bus.read_byte_data(addr, reg)
        low = self.bus.read_byte_data(addr, reg + 1)
        val = (high << 8) | low
        return val - 65536 if val >= 0x8000 else val

    # ---- AK8963 初期化 ----
    def init_ak8963(self):
        self.bus.write_byte_data(self.addr_mag, 0x0A, 0x00)
        time.sleep(0.01)
        self.bus.write_byte_data(self.addr_mag, 0x0A, 0x0F)
        time.sleep(0.01)

        self.ASAX = self.bus.read_byte_data(self.addr_mag, 0x10)
        self.ASAY = self.bus.read_byte_data(self.addr_mag, 0x11)
        self.ASAZ = self.bus.read_byte_data(self.addr_mag, 0x12)

        self.bus.write_byte_data(self.addr_mag, 0x0A, 0x00)
        time.sleep(0.01)
        self.bus.write_byte_data(self.addr_mag, 0x0A, 0x06)
        time.sleep(0.01)

    # ---- Magnetometer ----
    def read_mag(self):
        if not (self.bus.read_byte_data(self.addr_mag, 0x02) & 0x01):
            return None

        data = self.bus.read_i2c_block_data(self.addr_mag, 0x03, 7)

        x = (data[1] << 8) | data[0]
        y = (data[3] << 8) | data[2]
        z = (data[5] << 8) | data[4]

        x = x - 65536 if x >= 0x8000 else x
        y = y - 65536 if y >= 0x8000 else y
        z = z - 65536 if z >= 0x8000 else z

        # Sensitivity adjustment
        x *= ((self.ASAX - 128) / 256 + 1)
        y *= ((self.ASAY - 128) / 256 + 1)
        z *= ((self.ASAZ - 128) / 256 + 1)

        # μT → T
        x *= 0.6e-6
        y *= 0.6e-6
        z *= 0.6e-6

        return np.array([x, y, z])

    # ---- Main Loop ----
    def publish_data(self):
        now = self.get_clock().now().to_msg()

        # ---- IMU ----
        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = "imu_link"

        accel_scale = 16384.0
        imu_msg.linear_acceleration.x = self.read_word(self.addr_mpu, 0x3B) / accel_scale * 9.80665
        imu_msg.linear_acceleration.y = self.read_word(self.addr_mpu, 0x3D) / accel_scale * 9.80665
        imu_msg.linear_acceleration.z = self.read_word(self.addr_mpu, 0x3F) / accel_scale * 9.80665

        gyro_scale = 131.0
        deg2rad = math.pi / 180.0
        imu_msg.angular_velocity.x = self.read_word(self.addr_mpu, 0x43) / gyro_scale * deg2rad
        imu_msg.angular_velocity.y = self.read_word(self.addr_mpu, 0x45) / gyro_scale * deg2rad
        imu_msg.angular_velocity.z = self.read_word(self.addr_mpu, 0x47) / gyro_scale * deg2rad

        self.pub_imu.publish(imu_msg)

        # ---- Temperature ----
        temp_raw = self.read_word(self.addr_mpu, 0x41)
        temp_c = (temp_raw / 333.87) + 21.0

        temp_msg = Temperature()
        temp_msg.header.stamp = now
        temp_msg.header.frame_id = "imu_link"
        temp_msg.temperature = temp_c
        self.pub_temp.publish(temp_msg)

        # ---- Magnetometer ----
        mag = self.read_mag()
        if mag is None:
            return

        # 生データ publish
        mag_raw_msg = MagneticField()
        mag_raw_msg.header.stamp = now
        mag_raw_msg.header.frame_id = "imu_link"
        mag_raw_msg.magnetic_field.x = mag[0]
        mag_raw_msg.magnetic_field.y = mag[1]
        mag_raw_msg.magnetic_field.z = mag[2]
        self.pub_mag_raw.publish(mag_raw_msg)

        # ---- ハード＋ソフトアイアン補正 ----
        mag_corr = self.mag_softiron.dot(mag - self.mag_offset)

        mag_msg = MagneticField()
        mag_msg.header.stamp = now
        mag_msg.header.frame_id = "imu_link"
        mag_msg.magnetic_field.x = mag_corr[0]
        mag_msg.magnetic_field.y = mag_corr[1]
        mag_msg.magnetic_field.z = mag_corr[2]
        self.pub_mag.publish(mag_msg)


def main():
    rclpy.init()
    node = MPU9250Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
