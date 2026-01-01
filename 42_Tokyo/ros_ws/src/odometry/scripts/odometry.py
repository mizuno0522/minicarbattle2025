#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster
import math
import transforms3d

class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')

        # パラメータの宣言と取得
        self.declare_parameter('yaw_filter_alpha', 0.2)
        self.declare_parameter('vel_time_constant', 0.15)
        
        self.alpha = self.get_parameter('yaw_filter_alpha').value
        self.tau = self.get_parameter('vel_time_constant').value

        # 状態変数の初期化
        self.x, self.y, self.yaw = -2.5, 2.2, 0.0
        self.yaw_raw = 0.0
        self.distance = 0.0
        self.v_cmd, self.w_cmd = 0.0, 0.0
        self.v, self.w = 0.0, 0.0

        self.last_time = self.get_clock().now()

        # --- 通信設定 ---
        # 制御入力
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        # IMU方位
        self.create_subscription(Quaternion, '/imu/orientation', self.imu_cb, 10)
        
        # 配信
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)
        
        # TF配信者
        self.tf_broadcaster = TransformBroadcaster(self)

        # 50Hz (0.02s) 周期で計算と更新
        self.timer = self.create_timer(0.02, self.update)
        
        self.get_logger().info("OdometryNode: Final version started with future-dated TF for stability.")

    def cmd_vel_cb(self, msg: Twist):
        self.v_cmd = msg.linear.x
        self.w_cmd = msg.angular.z

    def imu_cb(self, msg: Quaternion):
        """IMU方位を受け取り、yaw角を抽出"""
        quat = [msg.w, msg.x, msg.y, msg.z]
        _, _, yaw = transforms3d.euler.quat2euler(quat)
        self.yaw_raw = yaw

    def update(self):
        # 1. 時間の差分計算
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        if dt <= 0.0:
            return

        # 2. 方位のフィルタリング
        self.yaw = self.alpha * self.yaw_raw + (1 - self.alpha) * self.yaw

        # 3. 速度と角速度の推測 (一次遅れ系)
        self.v += (self.v_cmd - self.v) * dt / self.tau
        self.w += (self.w_cmd - self.w) * dt / self.tau
        
        # 4. 座標の積算 (オドメトリ計算)
        ds = self.v * dt
        self.distance += abs(ds)
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

        # 5. 時刻スタンプの作成
        # トピック用（現在時刻）
        stamp = current_time.to_msg()
        # TF用（点滅防止のため 0.1秒 先の時刻を設定し、有効期限に余裕を持たせる）
        future_stamp = (current_time + rclpy.duration.Duration(seconds=0.1)).to_msg()
        
        q = transforms3d.euler.euler2quat(0, 0, self.yaw)

        # 6. Odometry メッセージ配信
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.w, odom.pose.pose.orientation.x, \
        odom.pose.pose.orientation.y, odom.pose.pose.orientation.z = q
        self.pub_odom.publish(odom)

        # 7. TF配信: map -> odom (静的な位置関係を最新時刻で維持)
        t_map_odom = TransformStamped()
        t_map_odom.header.stamp = future_stamp
        t_map_odom.header.frame_id = "map"
        t_map_odom.child_frame_id = "odom"
        t_map_odom.transform.translation.x = 0.0
        t_map_odom.transform.translation.y = 0.0
        t_map_odom.transform.translation.z = 0.0
        t_map_odom.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t_map_odom)

        # 8. TF配信: odom -> base_link (動的な位置関係)
        t_odom_base = TransformStamped()
        t_odom_base.header.stamp = future_stamp
        t_odom_base.header.frame_id = "odom"
        t_odom_base.child_frame_id = "base_link"
        t_odom_base.transform.translation.x = self.x
        t_odom_base.transform.translation.y = self.y
        t_odom_base.transform.translation.z = 0.0
        t_odom_base.transform.rotation.w, t_odom_base.transform.rotation.x, \
        t_odom_base.transform.rotation.y, t_odom_base.transform.rotation.z = q
        self.tf_broadcaster.sendTransform(t_odom_base)

        # 9. 走行距離の配信
        dmsg = Float64()
        dmsg.data = self.distance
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
