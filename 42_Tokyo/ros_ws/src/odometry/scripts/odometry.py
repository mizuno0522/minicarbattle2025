#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Float64, Bool
from tf2_ros import TransformBroadcaster
import transforms3d


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')

        # パラメータ
        self.declare_parameter('yaw_filter_alpha', 0.2)      # yaw 角のLPF係数
        self.declare_parameter('vel_time_constant', 0.15)    # 並進速度の時定数[s]
        self.declare_parameter('yaw_rate_time_constant', 0.1)  # 角速度の時定数[s]

        self.alpha = self.get_parameter('yaw_filter_alpha').value
        self.tau_v = self.get_parameter('vel_time_constant').value
        self.tau_w = self.get_parameter('yaw_rate_time_constant').value

        # 状態変数
        self.x, self.y, self.yaw = -2.5, 2.2, 0.0
        self.yaw_raw = 0.0

        # 距離
        self.distance = 0.0       # 絶対値の総走行距離
        self.net_distance = 0.0   # 符号付きの累積距離

        # USBNode からの距離入力（この周期の ds）
        self.ds_from_usb = 0.0

        # 速度（推定）
        self.v = 0.0              # 並進速度 [m/s]
        self.w = 0.0              # 角速度 [rad/s]
        self.yaw_rate_raw = 0.0   # IMU からの生の yaw 角速度

        self.last_time = self.get_clock().now()

        # 通信設定
        # USBNode からの距離[m]（周期ごとの ds）
        self.create_subscription(Float32, '/wheel_distance', self.dist_cb, 10)

        # IMU: 姿勢（yaw 用）
        self.create_subscription(Quaternion, '/imu/orientation', self.imu_orientation_cb, 10)

        # IMU: yaw 角速度 [rad/s]
        self.create_subscription(Float32, '/imu/yaw_rate', self.imu_yaw_rate_cb, 10)

        # リセット
        self.create_subscription(Bool, '/reset', self.reset_cb, 10)

        # Publishers
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)         # 絶対距離
        self.pub_net_dist = self.create_publisher(Float64, '/net_distance', 10) # 符号付き距離

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # 50Hz 更新
        self.timer = self.create_timer(0.02, self.update)

        self.get_logger().info("OdometryNode: distance & IMU-based version started.")

    # ---------------------------------------------------------
    # USBNode からの距離[m]（この周期分の移動量）
    # ---------------------------------------------------------
    def dist_cb(self, msg: Float32):
        # 前進:正, 後退:負 の距離[m]
        self.ds_from_usb = msg.data

    # ---------------------------------------------------------
    # IMU orientation → yaw
    # ---------------------------------------------------------
    def imu_orientation_cb(self, msg: Quaternion):
        quat = [msg.w, msg.x, msg.y, msg.z]
        _, _, yaw = transforms3d.euler.quat2euler(quat)
        self.yaw_raw = yaw

    # ---------------------------------------------------------
    # IMU yaw rate [rad/s]
    # ---------------------------------------------------------
    def imu_yaw_rate_cb(self, msg: Float32):
        self.yaw_rate_raw = msg.data

    # ---------------------------------------------------------
    # Reset
    # ---------------------------------------------------------
    def reset_cb(self, msg: Bool):
        if not msg.data:
            return

        self.get_logger().info("OdometryNode: Reset received.")

        self.x, self.y, self.yaw = -2.5, 2.2, 0.0
        self.yaw_raw = 0.0
        self.distance = 0.0
        self.net_distance = 0.0

        self.ds_from_usb = 0.0
        self.v = 0.0
        self.w = 0.0
        self.yaw_rate_raw = 0.0

        self.last_time = self.get_clock().now()

    # ---------------------------------------------------------
    # メイン更新ループ
    # ---------------------------------------------------------
    def update(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        if dt <= 0.0:
            return

        # -----------------------------
        # yaw 角のフィルタ
        # -----------------------------
        self.yaw = self.alpha * self.yaw_raw + (1.0 - self.alpha) * self.yaw

        # -----------------------------
        # USBNode からの距離を使用
        # -----------------------------
        ds = self.ds_from_usb
        self.ds_from_usb = 0.0  # この周期分を使い切り

        # 並進速度の計測値
        v_meas = ds / dt

        # 一次遅れで速度推定 (LPF)
        if self.tau_v > 1e-6:
            self.v += (v_meas - self.v) * dt / self.tau_v
        else:
            self.v = v_meas

        # 角速度（yaw rate）の一次遅れフィルタ
        w_meas = self.yaw_rate_raw
        if self.tau_w > 1e-6:
            self.w += (w_meas - self.w) * dt / self.tau_w
        else:
            self.w = w_meas

        # 距離の更新
        self.distance += abs(ds)     # オドメーター的な総走行距離
        self.net_distance += ds      # 符号付きの累積距離

        # 位置更新（2D）
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

        # 時刻（TF は future-dated）
        stamp = current_time.to_msg()
        future_time = current_time + Duration(seconds=0.1)
        future_stamp = future_time.to_msg()

        # 姿勢
        q = transforms3d.euler.euler2quat(0, 0, self.yaw)

        # ---------------------------------------------------------
        # Odometry メッセージ
        # ---------------------------------------------------------
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.w = q[0]
        odom.pose.pose.orientation.x = q[1]
        odom.pose.pose.orientation.y = q[2]
        odom.pose.pose.orientation.z = q[3]

        odom.twist.twist.linear.x = self.v
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = self.w

        self.pub_odom.publish(odom)

        # ---------------------------------------------------------
        # TF: map -> odom  （ここでは恒等変換）
        # ---------------------------------------------------------
        t_map_odom = TransformStamped()
        t_map_odom.header.stamp = future_stamp
        t_map_odom.header.frame_id = "map"
        t_map_odom.child_frame_id = "odom"
        t_map_odom.transform.translation.x = 0.0
        t_map_odom.transform.translation.y = 0.0
        t_map_odom.transform.translation.z = 0.0
        t_map_odom.transform.rotation.w = 1.0
        t_map_odom.transform.rotation.x = 0.0
        t_map_odom.transform.rotation.y = 0.0
        t_map_odom.transform.rotation.z = 0.0
        self.tf_broadcaster.sendTransform(t_map_odom)

        # ---------------------------------------------------------
        # TF: odom -> base_link
        # ---------------------------------------------------------
        t_odom_base = TransformStamped()
        t_odom_base.header.stamp = future_stamp
        t_odom_base.header.frame_id = "odom"
        t_odom_base.child_frame_id = "base_link"
        t_odom_base.transform.translation.x = self.x
        t_odom_base.transform.translation.y = self.y
        t_odom_base.transform.translation.z = 0.0
        t_odom_base.transform.rotation.w = q[0]
        t_odom_base.transform.rotation.x = q[1]
        t_odom_base.transform.rotation.y = q[2]
        t_odom_base.transform.rotation.z = q[3]
        self.tf_broadcaster.sendTransform(t_odom_base)

        # 走行距離（絶対値）
        dmsg = Float64()
        dmsg.data = self.distance
        self.pub_dist.publish(dmsg)

        # 符号付き距離
        ndmsg = Float64()
        ndmsg.data = self.net_distance
        self.pub_net_dist.publish(ndmsg)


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
