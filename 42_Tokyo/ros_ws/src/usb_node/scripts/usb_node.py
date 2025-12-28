#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray

class USBNode(Node):
    STX = 0x02
    ETX = 0x03
    CMD_STEER = 0x01
    CMD_THROTTLE = 0x02

    def __init__(self):
        super().__init__('usb_node')

        # USB シリアル
        self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.01)

        # --- PWM limits (initial values from parameters) ---
        self.declare_parameter('steer_min_us', 1500)
        self.declare_parameter('steer_max_us', 1980)
        self.declare_parameter('throttle_min_us', 1100)
        self.declare_parameter('throttle_max_us', 1900)

        self.steer_min = self.get_parameter('steer_min_us').value
        self.steer_max = self.get_parameter('steer_max_us').value
        self.throttle_min = self.get_parameter('throttle_min_us').value
        self.throttle_max = self.get_parameter('throttle_max_us').value

        # --- マニュアル PWM 設定用サブスク ---
        self.sub_manual = self.create_subscription(
            Int32MultiArray,
            '/manual_pwm',
            self.manual_pwm_callback,
            10
        )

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

        # /cmd_vel
        self.sub_cmdvel = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.buffer = bytearray()
        self.timer = self.create_timer(0.01, self.read_serial)

        self.get_logger().info("USBNode initialized (/cmd_vel + sonar + manual_pwm).")

    # ---------------------------------------------------------
    # マニュアル PWM 設定
    # ---------------------------------------------------------
    def manual_pwm_callback(self, msg: Int32MultiArray):
        if len(msg.data) != 2:
            self.get_logger().warn("Invalid /manual_pwm message length")
            return

        steer_pwm, throttle_pwm = msg.data

        # Arduino にそのまま送信
        self.send_frame(self.CMD_STEER, steer_pwm)
        self.send_frame(self.CMD_THROTTLE, throttle_pwm)

        self.get_logger().info(
            f"Manual PWM → steer={steer_pwm}, throttle={throttle_pwm}"
        )

    # ---------------------------------------------------------
    # /cmd_vel → PWM μs
    # ---------------------------------------------------------
    def cmd_vel_callback(self, msg: Twist):
        steer = max(min(msg.angular.z, 1.0), -1.0)
        throttle = max(min(msg.linear.x, 1.0), -1.0)

        steer_pwm = int(
            (self.steer_max + self.steer_min) / 2 +
            steer * (self.steer_max - self.steer_min) / 2
        )

        throttle_pwm = int(
            (self.throttle_max + self.throttle_min) / 2 +
            throttle * (self.throttle_max - self.throttle_min) / 2
        )

        self.send_frame(self.CMD_STEER, steer_pwm)
        self.send_frame(self.CMD_THROTTLE, throttle_pwm)

    # ---------------------------------------------------------
    # PWM μs を 16bit で送信
    # ---------------------------------------------------------
    def send_frame(self, cmd: int, pwm: int):
        pwm = max(1000, min(2000, pwm))

        high = (pwm >> 8) & 0xFF
        low  = pwm & 0xFF
        checksum = self.STX ^ cmd ^ high ^ low

        frame = bytes([
            self.STX,
            cmd,
            high,
            low,
            checksum,
            self.ETX
        ])

        self.ser.write(frame)

    # ---------------------------------------------------------
    # ソナー受信処理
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

        if distance_mm == 0xFFFF:
            msg.range = float('inf')
        else:
            msg.range = distance_mm / 1000.0

        self.pub_map[name].publish(msg)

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
