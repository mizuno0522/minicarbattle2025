#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import serial
from sensor_msgs.msg import Range
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray, Float32


class USBNode(Node):
    STX = 0x02
    ETX = 0x03
    CMD_STEER = 0x01
    CMD_THROTTLE = 0x02
    CMD_STEPS = 0x10   # Arduino からのステップ通知

    def __init__(self):
        super().__init__('usb_node')

        # USB シリアル
        self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.01)

        # --- PWM limits ---
        self.declare_parameter('steer_min_us', 1500)
        self.declare_parameter('steer_max_us', 1980)
        self.declare_parameter('throttle_min_us', 1100)
        self.declare_parameter('throttle_max_us', 1900)

        self.steer_min = self.get_parameter('steer_min_us').value
        self.steer_max = self.get_parameter('steer_max_us').value
        self.throttle_min = self.get_parameter('throttle_min_us').value
        self.throttle_max = self.get_parameter('throttle_max_us').value

        # --- 物理パラメータ（TT-02） ---
        self.wheel_radius = 0.034  # m
        self.gear_ratio = 8.27
        self.steps_per_rev = 6

        # 1ステップあたりの距離（m）
        self.dist_per_step = (2.0 * 3.1415926 * self.wheel_radius) / \
                             (self.gear_ratio * self.steps_per_rev)

        # --- Publishers ---
        self.pub_distance = self.create_publisher(Float32, '/wheel_distance', 10)

        # ソナー
        self.channel_map = {
            1: "front_left",
            2: "front_center",
            3: "front_right",
            4: "side_left",
            5: "side_right"
        }
        self.pub_map = {
            name: self.create_publisher(Range, f'/sonar/{name}', 10)
            for name in self.channel_map.values()
        }

        # /cmd_vel
        self.sub_cmdvel = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )

        # manual PWM
        self.sub_manual = self.create_subscription(
            Int32MultiArray, '/manual_pwm', self.manual_pwm_callback, 10
        )

        self.buffer = bytearray()
        self.timer = self.create_timer(0.01, self.read_serial)

        self.get_logger().info("USBNode initialized (sonar + wheel_distance).")

    # ---------------------------------------------------------
    # PWM manual
    # ---------------------------------------------------------
    def manual_pwm_callback(self, msg):
        if len(msg.data) != 2:
            return
        steer_pwm, throttle_pwm = msg.data
        self.send_frame(self.CMD_STEER, steer_pwm)
        self.send_frame(self.CMD_THROTTLE, throttle_pwm)

    # ---------------------------------------------------------
    # /cmd_vel → PWM
    # ---------------------------------------------------------
    def cmd_vel_callback(self, msg):
        steer = max(min(msg.angular.z, 1.0), -1.0)
        throttle = max(min(msg.linear.x, 1.0), -1.0)

        steer_pwm = int((self.steer_max + self.steer_min) / 2 +
                        steer * (self.steer_max - self.steer_min) / 2)

        throttle_pwm = int((self.throttle_max + self.throttle_min) / 2 -
                           throttle * (self.throttle_max - self.throttle_min) / 2)

        self.send_frame(self.CMD_STEER, steer_pwm)
        self.send_frame(self.CMD_THROTTLE, throttle_pwm)

    # ---------------------------------------------------------
    # Send PWM frame
    # ---------------------------------------------------------
    def send_frame(self, cmd, pwm):
        pwm = max(1000, min(2000, pwm))
        high = (pwm >> 8) & 0xFF
        low = pwm & 0xFF
        checksum = self.STX ^ cmd ^ high ^ low
        frame = bytes([self.STX, cmd, high, low, checksum, self.ETX])
        self.ser.write(frame)

    # ---------------------------------------------------------
    # Serial receive (sonar + steps)
    # ---------------------------------------------------------
    def read_serial(self):
        data = self.ser.read(self.ser.in_waiting or 1)
        if data:
            self.buffer.extend(data)

        while len(self.buffer) >= 6:
            if self.buffer[0] != self.STX:
                self.buffer.pop(0)
                continue

            if len(self.buffer) < 6:
                break

            frame = self.buffer[:6]
            self.buffer = self.buffer[6:]

            stx, channel, high, low, checksum, etx = frame
            if stx != self.STX or etx != self.ETX:
                continue

            if checksum != (stx ^ channel ^ high ^ low):
                continue

            value = (high << 8) | low

            # ★ ステップ数
            if channel == self.CMD_STEPS:
                self.handle_steps(value)
                continue

            # ★ ソナー
            self.publish_range(channel, value)

    # ---------------------------------------------------------
    # ステップ数 → 距離[m]
    # ---------------------------------------------------------
    def handle_steps(self, steps_raw):
        # signed 16bit に変換
        if steps_raw & 0x8000:
            steps = steps_raw - 0x10000
        else:
            steps = steps_raw

        dist = steps * self.dist_per_step  # m

        msg = Float32()
        msg.data = dist
        self.pub_distance.publish(msg)

    # ---------------------------------------------------------
    # ソナー publish
    # ---------------------------------------------------------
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
