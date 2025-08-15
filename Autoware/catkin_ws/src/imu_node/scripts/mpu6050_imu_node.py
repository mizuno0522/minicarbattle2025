#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import smbus2
import time
import rospy
from sensor_msgs.msg import Imu

# I2C 初期化
bus = smbus2.SMBus(1)
address = 0x68
bus.write_byte_data(address, 0x6B, 0)

def read_word(reg):
    high = bus.read_byte_data(address, reg)
    low = bus.read_byte_data(address, reg+1)
    val = (high << 8) + low
    if val >= 0x8000:
        val = -((65535 - val) + 1)
    return val

def publish_imu():
    pub = rospy.Publisher('/imu/data_raw', Imu, queue_size=10)
    rospy.init_node('mpu6050_node')
    rate = rospy.Rate(50)  # 50Hz

    while not rospy.is_shutdown():
        imu_msg = Imu()
        imu_msg.linear_acceleration.x = read_word(0x3B) / 16384.0
        imu_msg.linear_acceleration.y = read_word(0x3D) / 16384.0
        imu_msg.linear_acceleration.z = read_word(0x3F) / 16384.0
        imu_msg.angular_velocity.x = read_word(0x43) / 131.0
        imu_msg.angular_velocity.y = read_word(0x45) / 131.0
        imu_msg.angular_velocity.z = read_word(0x47) / 131.0

        pub.publish(imu_msg)
        rate.sleep()

if __name__ == '__main__':
    try:
        publish_imu()
    except rospy.ROSInterruptException:
        pass
