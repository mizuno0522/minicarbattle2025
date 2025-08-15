#!/usr/bin/env python2
# -*- coding: utf-8 -*-

import rospy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion
from madgwick_filter import MadgwickAHRS

class ImuFilterNode:
    def __init__(self):
        rospy.init_node('madgwick_imu_filter')
        self.filter = MadgwickAHRS(sample_period=1.0/100.0, beta=0.1)
        rospy.Subscriber('/imu/data_raw', Imu, self.imu_callback)
        self.pub = rospy.Publisher('/imu/orientation', Quaternion, queue_size=10)

    def imu_callback(self, msg):
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z

        q = self.filter.update_imu(gx, gy, gz, ax, ay, az)
        quat_msg = Quaternion()
        quat_msg.w = q[0]
        quat_msg.x = q[1]
        quat_msg.y = q[2]
        quat_msg.z = q[3]
        self.pub.publish(quat_msg)

if __name__ == '__main__':
    try:
        ImuFilterNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass