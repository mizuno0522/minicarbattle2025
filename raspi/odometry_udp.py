#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import RPi.GPIO as GPIO
import socket
import time
import threading

# GPIO設定（3ピン）
SENSOR_PINS = [17, 27, 22]  # BCM番号
GPIO.setmode(GPIO.BCM)
for pin in SENSOR_PINS:
    GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)

# 回転カウント
pulse_count = 0
lock = threading.Lock()

# 車両パラメータ
GEAR_RATIO = 8.27  # TT-02標準ギア比
WHEEL_DIAMETER = 0.065  # タイヤ直径[m]
PULSES_PER_MOTOR_ROTATION = 3
PULSES_PER_WHEEL_ROTATION = PULSES_PER_MOTOR_ROTATION * GEAR_RATIO
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * 3.1416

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
        time.sleep(0.1)  # 100ms周期
        with lock:
            count = pulse_count
            pulse_count = 0

        if count > 0:
            wheel_rotations = count / PULSES_PER_WHEEL_ROTATION
            distance = wheel_rotations * WHEEL_CIRCUMFERENCE
            message = f'{distance:.4f}'
            sock.sendto(message.encode(), (JETSON_IP, JETSON_PORT))
        # 回転がなければ送信しない

try:
    print("Odometry node running with conditional transmission...")
    odometry_loop()
except KeyboardInterrupt:
    GPIO.cleanup()
    sock.close()
    print("Stopped.")
