#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import Range

class SonarNode(Node):
    def __init__(self):
        super().__init__('sonar_node')

        # USBシリアルポート設定 (環境に応じて変更)
        self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)

        # センサー名マッピング
        self.channel_map = {
            1: "front_left",
            2: "front_center",
            3: "front_right",
            4: "side_left",
            5: "side_right"
        }

        # Publisherをセンサーごとに作成
        self.publishers = {
            name: self.create_publisher(Range, f'/sonar/{name}', 10)
            for name in self.channel_map.values()
        }

        # タイマーで受信処理を回す
        self.timer = self.create_timer(0.01, self.read_serial)

        # 受信バッファ
        self.buffer = bytearray()

    def read_serial(self):
        # 受信データをバッファに追加
        data = self.ser.read(self.ser.in_waiting or 1)
        if data:
            self.buffer.extend(data)

        # バッファ処理ループ
        while len(self.buffer) >= 6:
            # STXサーチ
            if self.buffer[0] != 0x02:
                self.buffer.pop(0)
                continue

            # フレーム長が足りなければ待つ
            if len(self.buffer) < 6:
                break

            # フレーム抽出
            frame = self.buffer[:6]
            self.buffer = self.buffer[6:]

            stx, channel, high, low, checksum, etx = frame
            if stx != 0x02 or etx != 0x03:
                continue

            calc_sum = (channel + high + low) & 0xFF
            if checksum != calc_sum:
                continue

            distance = (high << 8) | low
            self.publish_range(channel, distance)

    def publish_range(self, channel, distance_cm):
        if channel not in self.channel_map:
            return

        name = self.channel_map[channel]
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = name
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = 0.26  # HC-SR04の概算視野角
        msg.min_range = 0.02      # 2cm
        msg.max_range = 4.0       # 4m

        if distance_cm == 0xFFFF:
            msg.range = float('inf')  # 測定不能時
        else:
            msg.range = distance_cm / 100.0  # cm→m

        self.publishers[name].publish(msg)
        self.get_logger().info(f"{name}: {msg.range:.2f} m")

def main(args=None):
    rclpy.init(args=args)
    node = SonarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
