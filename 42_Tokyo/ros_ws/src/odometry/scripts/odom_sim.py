#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64, Bool
from tf2_ros import TransformBroadcaster
import transforms3d


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry')

        # パラメータ
        self.declare_parameter('yaw_filter_alpha', 0.2)
        self.declare_parameter('vel_time_constant', 0.15)
        self.declare_parameter('tf_future_offset', 0.1)  # TF をどれだけ未来に飛ばすか（秒）

        self.alpha = self.get_parameter('yaw_filter_alpha').value
        self.tau = self.get_parameter('vel_time_constant').value
        self.tf_future_offset = self.get_parameter('tf_future_offset').value

        # 状態変数（位置・姿勢・距離）
        self.x = -2.5
        self.y = 2.2
        self.yaw = 0.0
        self.yaw_raw = 0.0
        self.distance = 0.0

        # 入力（cmd_vel）
        self.v_cmd = 0.0
        self.w_cmd = 0.0

        # 推定速度（一次遅れ）
        self.v = 0.0
        self.w = 0.0

        # 時刻
        self.last_time = self.get_clock().now()

        # 通信設定
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.create_subscription(Quaternion, '/imu/orientation', self.imu_cb, 10)
        self.create_subscription(Bool, '/reset', self.reset_cb, 10)

        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        # 50Hz 更新
        self.timer = self.create_timer(0.02, self.update)

        self.get_logger().info(
            "OdometryNode: Final version started with future-dated TF for stability."
        )

    # ---------------------------------------------------------
    # コールバック
    # ---------------------------------------------------------
    def cmd_vel_cb(self, msg: Twist):
        self.v_cmd = msg.linear.x
        self.w_cmd = msg.angular.z

    def imu_cb(self, msg: Quaternion):
        # transforms3d は (w, x, y, z) で与える
        quat = [msg.w, msg.x, msg.y, msg.z]
        _, _, yaw = transforms3d.euler.quat2euler(quat)
        self.yaw_raw = yaw

    def reset_cb(self, msg: Bool):
        self.get_logger().info("OdometryNode: Reset message received!!")

        # 状態変数リセット
        self.x = -2.5
        self.y = 2.2
        self.yaw = 0.0
        self.yaw_raw = 0.0
        self.distance = 0.0

        # 入力・推定速度リセット
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.v = 0.0
        self.w = 0.0

        # 時刻を現在にリセット
        now = self.get_clock().now()
        self.last_time = now

        # リセット後の状態を即座に publish
        self.publish_odometry_and_tf(now)

    # ---------------------------------------------------------
    # 共通: Odometry + TF + distance 出力
    # ---------------------------------------------------------
    def publish_odometry_and_tf(self, current_time):
        """
        現在の self.x, self.y, self.yaw, self.v, self.w, self.distance を
        用いて Odometry, TF, distance を publish する。
        """
        # センサ時刻（Odometry 用）
        stamp = current_time.to_msg()
        # TF は future-dated
        future_time = current_time + Duration(seconds=self.tf_future_offset)
        future_stamp = future_time.to_msg()

        # 姿勢（クォータニオン）
        q = transforms3d.euler.euler2quat(0, 0, self.yaw)

        # -----------------------------------------------------
        # Odometry メッセージ
        # -----------------------------------------------------
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # 位置
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.w = q[0]
        odom.pose.pose.orientation.x = q[1]
        odom.pose.pose.orientation.y = q[2]
        odom.pose.pose.orientation.z = q[3]

        # 速度
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = self.w

        self.pub_odom.publish(odom)

        # -----------------------------------------------------
        # TF: map -> odom
        # 今回は map と odom のずれはゼロ（固定）
        # -----------------------------------------------------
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

        # -----------------------------------------------------
        # TF: odom -> base_link
        # -----------------------------------------------------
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

        # -----------------------------------------------------
        # 走行距離
        # -----------------------------------------------------
        dmsg = Float64()
        dmsg.data = self.distance
        self.pub_dist.publish(dmsg)

    # ---------------------------------------------------------
    # メイン更新ループ
    # ---------------------------------------------------------
    def update(self):
        # dt 計算
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9

        # 時刻更新
        self.last_time = current_time

        # dt が異常なときはスキップ
        if dt <= 0.0:
            return

        # 方位フィルタ
        self.yaw = self.alpha * self.yaw_raw + (1.0 - self.alpha) * self.yaw

        # 一次遅れで速度推定
        self.v += (self.v_cmd - self.v) * dt / self.tau
        self.w += (self.w_cmd - self.w) * dt / self.tau

        # 位置更新
        ds = self.v * dt
        self.distance += abs(ds)
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

        # 共通 publish
        self.publish_odometry_and_tf(current_time)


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

