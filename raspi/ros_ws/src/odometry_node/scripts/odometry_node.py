#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float64, Bool
from sensor_msgs.msg import Imu  # IMU生データ用


class OdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry_node')

        # パラメータ
        self.declare_parameter('vel_time_constant', 0.15)
        self.declare_parameter('yaw_rate_time_constant', 0.1)

        self.tau_v = self.get_parameter('vel_time_constant').value
        self.tau_w = self.get_parameter('yaw_rate_time_constant').value

        # 状態 (速度のみ保持)
        self.v = 0.0          # 並進速度
        self.w = 0.0          # 角速度

        # 距離 (積算用バッファ)
        self.distance_accumulator = 0.0
        self.total_distance = 0.0

        # IMUからの生データ
        self.yaw_rate_raw = 0.0

        self.last_time = self.get_clock().now()

        # 購読
        # Arduino等から送られてくる区間距離
        self.create_subscription(Float32, '/wheel_distance', self.dist_cb, 10)
        
        # 修正: /imu/data_raw (sensor_msgs/Imu) から角速度を取得
        self.create_subscription(Imu, '/imu/data_raw', self.imu_data_cb, 10)
        
        # リセット用
        self.create_subscription(Bool, '/reset', self.reset_cb, 10)

        # Publish
        self.pub_odom = self.create_publisher(Odometry, '/wheel_odometry', 10)
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)

        # 50Hzで計算・publish
        self.timer = self.create_timer(0.02, self.update)

        # 共分散行列の設定
        # Pose: 信頼しない (値を大きく)
        # Twist: 信頼する (値を小さく)
        
        self.pose_covariance = [0.0] * 36
        for i in [0, 7, 14, 21, 28, 35]:
            self.pose_covariance[i] = 99999.0

        self.twist_covariance = [0.0] * 36
        self.twist_covariance[0] = 0.01   # 線形速度X
        self.twist_covariance[35] = 0.01  # 角速度Z

        self.get_logger().info("WheelOdometryNode started. Subscribing /imu/data_raw")

    # ---------------------------------------------------------
    # 距離コールバック
    # ---------------------------------------------------------
    def dist_cb(self, msg: Float32):
        self.distance_accumulator += msg.data
        self.total_distance += abs(msg.data)

    # ---------------------------------------------------------
    # IMU データコールバック (修正)
    # ---------------------------------------------------------
    def imu_data_cb(self, msg: Imu):
        # sensor_msgs/Imuの angular_velocity.z を取得
        # ROS標準では Z軸回りがヨーレート (Yaw Rate) です
        self.yaw_rate_raw = msg.angular_velocity.z

    # ---------------------------------------------------------
    # リセットコールバック
    # ---------------------------------------------------------
    def reset_cb(self, msg: Bool):
        if not msg.data:
            return

        self.get_logger().info("Odometry reset.")
        self.v = 0.0
        self.w = 0.0
        self.distance_accumulator = 0.0
        self.total_distance = 0.0
        self.yaw_rate_raw = 0.0
        self.last_time = self.get_clock().now()

    # ---------------------------------------------------------
    # メイン更新
    # ---------------------------------------------------------
    def update(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        if dt <= 0.0:
            return

        # 速度の計算
        ds = self.distance_accumulator
        self.distance_accumulator = 0.0

        v_meas = ds / dt if dt > 0 else 0.0
        self.v += (v_meas - self.v) * dt / self.tau_v

        # 角速度のフィルタリング
        w_meas = self.yaw_rate_raw
        self.w += (w_meas - self.w) * dt / self.tau_w

        # Odometryメッセージ作成
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # Pose (位置はEKFに任せるため0とし、共分散で無視を指示)
        odom.pose.pose.position.x = 0.0
        odom.pose.pose.position.y = 0.0
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.w = 1.0 
        odom.pose.covariance = self.pose_covariance

        # Twist (速度情報をセット)
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w
        odom.twist.covariance = self.twist_covariance

        self.pub_odom.publish(odom)

        # 累積距離
        dmsg = Float64()
        dmsg.data = self.total_distance
        self.pub_dist.publish(dmsg)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
