#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist

class USBNode(Node):
    # --- 車両制御プロトコル ---
    STX = 0x02
    ETX = 0x03
    CMD_STEER = 0x01
    CMD_THROTTLE = 0x02

    def __init__(self):
        super().__init__('usb_node')

        # USB シリアル
        self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.01)

        # ソナー用マッピング
        self.channel_map = {
            1: "front_left",
            2: "front_center",
            3: "front_right",
            4: "side_left",
            5: "side_right"
        }

        # Publisher（ソナー）
        self.pub_map = {
            name: self.create_publisher(Range, f'/sonar/{name}', 10)
            for name in self.channel_map.values()
        }

        # --- /cmd_vel を subscribe ---
        self.sub_cmdvel = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # USB 受信バッファ
        self.buffer = bytearray()

        # ソナー受信タイマー
        self.timer = self.create_timer(0.01, self.read_serial)

        self.get_logger().info("USBNode initialized (/cmd_vel + sonar).")

    # ---------------------------------------------------------
    # /cmd_vel → USB 車両制御コマンド送信
    # ---------------------------------------------------------
    def cmd_vel_callback(self, msg: Twist):
        # ステアリング（-1.0〜1.0）
        steer = max(min(msg.angular.z, 1.0), -1.0)
        steer_val = int(steer * 100)
        self.send_frame(self.CMD_STEER, steer_val)

        # スロットル（-1.0〜1.0）
        throttle = max(min(msg.linear.x, 1.0), -1.0)
        throttle_val = int(throttle * 100)
        self.send_frame(self.CMD_THROTTLE, throttle_val)

        self.get_logger().info(
            f"cmd_vel → steer={steer:.2f}, throttle={throttle:.2f}"
        )

    def send_frame(self, cmd: int, value: int):
        value = max(-100, min(100, value))
        value_byte = value & 0xFF
        checksum = self.STX ^ cmd ^ value_byte

        frame = bytes([
            self.STX,
            cmd,
            value_byte,
            checksum,
            self.ETX
        ])

        self.ser.write(frame)

    # ---------------------------------------------------------
    # ソナー受信処理（6バイトフレーム）
    # ---------------------------------------------------------
    def read_serial(self):
        data = self.ser.read(self.ser.in_waiting or 1)
        if data:
            self.buffer.extend(data)

        while len(self.buffer) >= 6:
            if self.buffer[0] != 0x02:
                self.buffer.pop(0)
                continue

            if len(self.buffer) < 6:
                break

            frame = self.buffer[:6]
            self.buffer = self.buffer[6:]

            stx, channel, high, low, checksum, etx = frame
            if stx != 0x02 or etx != 0x03:
                continue

            # --- XOR チェックサムに統一 ---
            calc_sum = stx ^ channel ^ high ^ low
            if checksum != calc_sum:
                continue

            distance_mm = (high << 8) | low
            self.publish_range(channel, distance_mm)

    def publish_range(self, channel, distance_mm):
        if channel not in self.channel_map:
            return

        name = self.channel_map[channel]
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = name
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = 0.26
        msg.min_range = 0.02
        msg.max_range = 4.0

        # --- 距離単位を m に統一 ---
        if distance_mm == 0xFFFF:
            msg.range = float('inf')
        else:
            msg.range = distance_mm / 1000.0

        self.pub_map[name].publish(msg)

# ---------------------------------------------------------
# main
# ---------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = USBNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
