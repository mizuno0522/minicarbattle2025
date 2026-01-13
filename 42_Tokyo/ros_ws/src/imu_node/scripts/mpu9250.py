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
        self.bus.write_byte_data(self.addr_m
