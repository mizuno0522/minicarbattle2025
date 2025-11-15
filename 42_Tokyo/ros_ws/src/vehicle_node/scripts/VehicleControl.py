#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from smbus2 import SMBus

class VehicleControl:
    def __init__(self, i2c_bus=1, address=0x40, freq=50):
        self.bus = SMBus(i2c_bus)
        self.address = address
        self.freq = freq

        # パラメータを直接定義（tt02用）
        self.steering_cfg = {
            'min_us': 1200,
            'max_us': 1800,
            'neutral_us': 1500
        }
        self.throttle_cfg = {
            'min_us': 1100,
            'max_us': 1900,
            'neutral_us': 1500
        }
        self._init_driver()

    def _init_driver(self):
        try:
            self.bus.write_byte_data(self.address, 0xFE, 0x6A)  # PRE_SCALE = 0x6A → 約50Hz
            self.bus.write_byte_data(self.address, 0x08, 0x40)  # LED0_OFF_L = 0x40
            self.bus.write_byte_data(self.address, 0x09, 0x01)  # LED0_OFF_H = 0x01
            self.bus.write_byte_data(self.address, 0x0C, 0x62)  # LED1_OFF_L = 0x62
            self.bus.write_byte_data(self.address, 0x0D, 0x01)  # LED1_OFF_H = 0x01
            self.bus.write_byte_data(self.address, 0x00, 0x01)  # MODE1 = 0x01 → 通常動作
        except FileNotFoundError:
            print("I2C bus not found. Exiting.")
            exit()

    def set_pwm_us(self, channel, pulse_us):
        pulse_length = 1000000 / self.freq
        duty_cycle = int(pulse_us * 4096 / pulse_length)
        self.set_pwm(channel, 0, duty_cycle)

    def set_pwm(self, channel, on, off):
        reg_base = 0x06 + 4 * channel
        data = [on & 0xFF, on >> 8, off & 0xFF, off >> 8]
        self.bus.write_i2c_block_data(self.address, reg_base, data)

    def set_steering(self, norm_val):
        pulse = self._map(norm_val, self.steering_cfg)
        self.set_pwm_us(0, pulse)
        # print("set_steering")

    def set_throttle(self, norm_val):
        pulse = self._map(norm_val, self.throttle_cfg)
        self.set_pwm_us(1, pulse)
        # print("set_throttle")

    def _map(self, val, cfg):
        if val > 0:
            return cfg['neutral_us'] + val * (cfg['max_us'] - cfg['neutral_us'])
        else:
            return cfg['neutral_us'] + val * (cfg['neutral_us'] - cfg['min_us'])

