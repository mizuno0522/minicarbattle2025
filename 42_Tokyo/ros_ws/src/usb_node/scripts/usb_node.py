#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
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

    # RPM センサー用コマンドID
    CMD_RPM = 0x10

    def __init__(self):
        super().__init__('usb_node')

        # USB シリアル
        self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.01)

        # --- PWM limits ---
        self.declare_parameter('steer_min_us', 1000)
        self.declare_parameter('steer_max_us', 2000)
        self.declare_parameter('throttle_min_us', 1000)
        self.declare_parameter('throttle_max_us', 2000)

        self.steer_min = self.get_parameter('steer_min_us').value
        self.steer_max = self.get_parameter('steer_max_us').value
        self.throttle_min = self.get_parameter('throttle_min_us').value
        self.throttle_max = self.get_parameter('throttle_max_us').value

        # --- Publishers ---
        # ソナー
        self.channel_map = {
            1: "front_center",
            2: "front_left",
            3: "front_right",
            4: "side_left",
            5: "side_right"
        }
        self.pub_map = {
            name: self.create_publisher(Range, f'/sonar/{name}', 10)
            for name in self.channel_map.values()
        }

        # 距離（Odometry ノード向け）
        self.pub_distance = self.create_publisher(Float32, '/distance', 10)

        # --- TT-02 / RPM → 距離計算用パラメータ ---
        # タイヤ外径 [m]
        self.tire_diameter_m = 0.057  # 57mm
        self.tire_circumference_m = math.pi * self.tire_diameter_m

        # ギヤ比（モータ回転 / ホイール回転）
        self.gear_ratio = 70.0 / 22.0  # TT-02 標準

        # RPM センサーの 1回転あたりパルス数
        self.pulses_per_motor_rev = 6.0

        # 距離積算 [m]
        self.total_distance_m = 0.0

        # /cmd_vel
        self.sub_cmdvel = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )

        self.buffer = bytearray()
        self.timer = self.create_timer(0.01, self.read_serial)

        self.get_logger().info("USBNode initialized (sonar + distance).")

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
        high = (pwm >> 8) & 0xFF
        low = pwm & 0xFF
        checksum = self.STX ^ cmd ^ high ^ low
        frame = bytes([self.STX, cmd, high, low, checksum, self.ETX])
        self.ser.write(frame)

    # ---------------------------------------------------------
    # Serial receive (sonar + RPM)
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

            # ソナー
            if channel in self.channel_map:
                self.publish_range(channel, value)
            # RPM → 距離
            elif channel == self.CMD_RPM:
                self.process_rpm(value)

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
            msg.range = 4.0
        else:
            msg.range = distance_mm / 1000.0

        self.pub_map[name].publish(msg)

    # ---------------------------------------------------------
    # RPM パルス → 距離計算 & /distance publish
    # ---------------------------------------------------------
    def process_rpm(self, pulse_count):
        # 50ms 区間のパルス数がそのまま送られてくる想定
        p = float(pulse_count)

        # モータ回転数 [rev]
        motor_rev = p / self.pulses_per_motor_rev

        # ホイール回転数 [rev]
        wheel_rev = motor_rev / self.gear_ratio

        # 区間距離 [m]
        delta_d = wheel_rev * self.tire_circumference_m

        # 積算距離 [m]
        self.total_distance_m += delta_d

        msg = Float32()
        msg.data = float(self.total_distance_m)
        self.pub_distance.publish(msg)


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
