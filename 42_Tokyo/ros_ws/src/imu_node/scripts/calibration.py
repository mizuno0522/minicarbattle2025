#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import MagneticField
import csv
import os
from datetime import datetime

class MagLogger(Node):
    def __init__(self):
        super().__init__('mag_logger')

        # 生の磁気センサトピックを subscribe（補正前のトピック名に合わせる）
        self.sub = self.create_subscription(
            MagneticField,
            '/imu/mag_raw',   # 生データ用に別トピックにしておくと安全
            self.callback,
            10
        )

        # ログファイル作成
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f'mag_raw_{ts}.csv'
        self.filepath = os.path.join(os.getcwd(), filename)
        self.file = open(self.filepath, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['mx', 'my', 'mz'])
        self.get_logger().info(f'Logging to {self.filepath}')

    def callback(self, msg: MagneticField):
        mx = msg.magnetic_field.x
        my = msg.magnetic_field.y
        mz = msg.magnetic_field.z
        self.writer.writerow([mx, my, mz])

    def destroy_node(self):
        self.file.close()
        super().destroy_node()

def main():
    rclpy.init()
    node = MagLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()