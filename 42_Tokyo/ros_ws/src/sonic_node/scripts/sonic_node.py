#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
import RPi.GPIO as GPIO
import time

# センサー定義テーブル
SENSORS = [
    {"name": "front_left",   "trig": 23, "echo": 24},
    {"name": "front_center", "trig": 25, "echo": 8},
    {"name": "front_right",  "trig": 7,  "echo": 1},
    {"name": "side_left",    "trig": 12, "echo": 16},
    {"name": "side_right",   "trig": 20, "echo": 21},
]

class MultiUltrasonicPublisher(Node):
    def __init__(self):
        super().__init__('multi_ultrasonic_publisher')
        self.publishers = {}
        GPIO.setmode(GPIO.BCM)

        # 各センサーのPublisherとGPIO初期化
        for s in SENSORS:
            pub = self.create_publisher(Range, f'ultrasonic/{s["name"]}', 10)
            self.publishers[s["name"]] = pub
            GPIO.setup(s["trig"], GPIO.OUT)
            GPIO.setup(s["echo"], GPIO.IN)

        # 200msごとに測定
        self.timer = self.create_timer(0.2, self.timer_callback)

    def measure_distance(self, trig, echo, timeout=0.02):
        """距離測定（タイムアウト付き）。失敗時はNoneを返す"""
        GPIO.output(trig, True)
        time.sleep(0.00001)
        GPIO.output(trig, False)

        start = time.time()
        while GPIO.input(echo) == 0:
            if time.time() - start > timeout:
                return None
            pulse_start = time.time()

        start = time.time()
        while GPIO.input(echo) == 1:
            if time.time() - start > timeout:
                return None
            pulse_end = time.time()

        return (pulse_end - pulse_start) * 343.0 / 2

    def timer_callback(self):
        for s in SENSORS:
            dist = self.measure_distance(s["trig"], s["echo"])
            msg = Range()
            msg.header.frame_id = s["name"]
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = 0.26  # 約15度
            msg.min_range = 0.02
            msg.max_range = 4.0
            # NaN返却設計
            msg.range = dist if dist is not None else math.nan
            self.publishers[s["name"]].publish(msg)

            if dist is None:
                self.get_logger().warn(f'{s["name"]}: timeout → NaN published')
            else:
                self.get_logger().info(f'{s["name"]}: {dist:.2f} m')

def main(args=None):
    rclpy.init(args=args)
    node = MultiUltrasonicPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        GPIO.cleanup()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
