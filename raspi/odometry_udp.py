#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import smbus2
import RPi.GPIO as GPIO
import socket
import time
import math
import numpy as np
import threading
from madgwick_ahrs import MadgwickAHRS  # Hiroshiのクラスを別ファイルとして保存

# GPIO設定（3相センサ）
SENSOR_PINS = [17, 27, 22]
GPIO.setmode(GPIO.BCM)
for pin in SENSOR_PINS:
    GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)

pulse_count = 0
lock = threading.Lock()

# 車両パラメータ
GEAR_RATIO = 8.27
WHEEL_DIAMETER = 0.065
PULSES_PER_MOTOR_ROTATION = 3
PULSES_PER_WHEEL_ROTATION = PULSES_PER_MOTOR_ROTATION * GEAR_RATIO
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi

# IMU設定（SMBus2）
bus = smbus2.SMBus(1)
MPU_ADDR = 0x68
bus.write_byte_data(MPU_ADDR, 0x6B, 0)  # Wake up

def read_word(reg):
    high = bus.read_byte_data(MPU_ADDR, reg)
    low = bus.read_byte_data(MPU_ADDR, reg + 1)
    val = (high << 8) + low
    return val - 65536 if val >= 0x8000 else val

# Madgwickフィルタ
madgwick = MadgwickAHRS(sample_period=0.1, beta=0.1)

def quaternion_to_euler(q):
    q1, q2, q3, q4 = q
    roll = math.atan2(2*(q1*q2 + q3*q4), 1 - 2*(q2*q2 + q3*q3))
    pitch = math.asin(2*(q1*q3 - q4*q2))
    yaw = math.atan2(2*(q1*q4 + q2*q3), 1 - 2*(q3*q3 + q4*q4))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

# UDP設定
JETSON_IP = '192.168.0.10'
JETSON_PORT = 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

def sensor_callback(channel):
    global pulse_count
    with lock:
        pulse_count += 1

for pin in SENSOR_PINS:
    GPIO.add_event_detect(pin, GPIO.FALLING, callback=sensor_callback, bouncetime=2)

def odometry_loop():
    global pulse_count
    while True:
        time.sleep(0.1)
        with lock:
            count = pulse_count
            pulse_count = 0

        # IMUデータ取得
        ax = read_word(0x3B) / 16384.0
        ay = read_word(0x3D) / 16384.0
        az = read_word(0x3F) / 16384.0
        gx = read_word(0x43) / 131.0
        gy = read_word(0x45) / 131.0
        gz = read_word(0x47) / 131.0

        q = madgwick.update_imu(gx, gy, gz, ax, ay, az)
        roll, pitch, yaw = quaternion_to_euler(q)

        if count > 0:
            wheel_rot = count / PULSES_PER_WHEEL_ROTATION
            distance = wheel_rot * WHEEL_CIRCUMFERENCE
            message = f'{distance:.4f},{roll:.2f},{pitch:.2f},{yaw:.2f}'
            sock.sendto(message.encode(), (JETSON_IP, JETSON_PORT))

try:
    print("Unified Odometry node with SMBus2 + Madgwick running...")
    odometry_loop()
except KeyboardInterrupt:
    GPIO.cleanup()
    sock.close()
    print("Stopped.")
