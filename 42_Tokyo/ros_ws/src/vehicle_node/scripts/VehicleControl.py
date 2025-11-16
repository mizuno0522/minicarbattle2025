#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from smbus2 import SMBus

class VehicleControl:
    def __init__(self, i2c_bus=1, address=0x40, freq=50):
        self.bus = SMBus(i2c_bus)
        self.address = address
        self.freq = freq

        # パラメータを直接定義（tt02用）
        self.throttle_cfg = {
            'min': 0x00,
            'max': 0x80,
            'neutral': 0x64
        }
        self.steering_cfg = {
            'min': 0x6C,
            'max': 0xD8,
            'neutral': 0xA0
        }
        self._init_driver()

    def _init_driver(self):
        try:
            self.bus.write_byte_data(self.address, 0xFE, 0x6A)  # PRE_SCALE = 0x6A 約50Hz
            self.bus.write_byte_data(self.address, 0x08, 0x64)  # LED0_OFF_L = 0x64
            self.bus.write_byte_data(self.address, 0x09, 0x01)  # LED0_OFF_H = 0x01
            self.bus.write_byte_data(self.address, 0x0C, 0xA0)  # LED1_OFF_L = 0xA0
            self.bus.write_byte_data(self.address, 0x0D, 0x01)  # LED1_OFF_H = 0x01
            self.bus.write_byte_data(self.address, 0x00, 0x01)  # MODE1 = 0x01 通常動作
        except FileNotFoundError:
            print("I2C bus not found. Exiting.")
            exit()

    def set_pwm(self, channel, reg_val: int):
        """指定チャネルにPWM値を書き込む"""
        reg_addr = 0x08 + 4 * channel
        # reg_val をリストに変換して渡す
        self.bus.write_i2c_block_data(self.address, reg_addr, [reg_val])

    def set_throttle(self, norm_val: float):
        reg_val = self._map(-norm_val, self.throttle_cfg)
        self.set_pwm(0, reg_val)

    def set_steering(self, norm_val: float):
        reg_val = self._map(norm_val, self.steering_cfg)
        self.set_pwm(1, reg_val)

    def _map(self, val: float, cfg: dict) -> int:
        """正規化値(-1.0〜1.0)をPWMレジスタ値に変換"""
        if val > 0:
            reg_val = round(cfg['neutral'] + val * (cfg['max'] - cfg['neutral']))
        else:
            reg_val = round(cfg['neutral'] + val * (cfg['neutral'] - cfg['min']))
        return reg_val
