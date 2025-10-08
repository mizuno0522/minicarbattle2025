#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy # QoSProfileをインポート
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from rosgraph_msgs.msg import Clock
import sys

class TimedSlamHelper(Node):
    def __init__(self, x_offset, y_offset):
        # ノード名を設定
        super().__init__('timed_slam_helper_node') 
        
        # オドメトリのオフセット（今回の移動量がないため固定値として使用）
        self.x_offset = float(x_offset)
        self.y_offset = float(y_offset)
        
        self.broadcaster = TransformBroadcaster(self)

        clock_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.clock_pub = self.create_publisher(Clock, '/clock', qos_profile=clock_qos)
        
        # /scan トピックの購読
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        
        # ログメッセージ
        self.get_logger().info('SLAM Helper Node started. Broadcasting /clock, odom -> base_link, and base_link -> laser.')


    def scan_callback(self, msg):
        stamp = msg.header.stamp

        # Publish /clock
        clock_msg = Clock()
        clock_msg.clock = stamp
        self.clock_pub.publish(clock_msg)

        # odom → base_link (オドメトリTF：移動情報。bagに無い場合はダミーの単位変換を使用)
        t_odom_base = TransformStamped()
        t_odom_base.header.stamp = stamp
        t_odom_base.header.frame_id = 'odom'
        t_odom_base.child_frame_id = 'base_link'      
        # 記録された/scanデータに実際の移動情報がない、TFは固定（0, 0, 0）。
        # /scanのみを購読しているため、ダミーとして固定値をブロードキャスト。
        t_odom_base.transform.translation.x = 0.0 # オドメトリがないため0.0
        t_odom_base.transform.translation.y = 0.0 # オドメトリがないため0.0
        t_odom_base.transform.translation.z = 0.0
        t_odom_base.transform.rotation.x = 0.0
        t_odom_base.transform.rotation.y = 0.0
        t_odom_base.transform.rotation.z = 0.0
        t_odom_base.transform.rotation.w = 1.0 # 単位クォータニオン
        self.broadcaster.sendTransform(t_odom_base)

        # base_link → laser (静的TF：センサー位置)
        t_base_laser = TransformStamped()
        t_base_laser.header.stamp = stamp
        t_base_laser.header.frame_id = 'base_link'
        t_base_laser.child_frame_id = 'laser'       
        # RPLiDAR A1M8-R6が base_link の中心にあると仮定
        t_base_laser.transform.translation.x = self.x_offset 
        t_base_laser.transform.translation.y = self.y_offset
        t_base_laser.transform.translation.z = 0.0
        t_base_laser.transform.rotation.x = 0.0
        t_base_laser.transform.rotation.y = 0.0
        t_base_laser.transform.rotation.z = 0.0
        t_base_laser.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(t_base_laser)

def main(args=None):
    rclpy.init(args=args)
    
    # ノードレベルでの use_sim_time 設定 (main関数内で行うのが一般的)
    # Foxyではlaunchファイルやパラメータファイルで設定するのが最も信頼性が高いです。
    context = rclpy.Context()
    context.init()
    
    # 引数チェック
    if len(sys.argv) < 3:
        print("使用方法: ros2 run <package_name> timed_slam_helper.py <LiDARのxオフセット> <LiDARのyオフセット>")
        # 例: ros2 run my_pkg timed_slam_helper.py 0.1 0.0
        sys.exit(1)
        
    x, y = sys.argv[1], sys.argv[2]
    
    # ノードを初期化し、use_sim_timeをTrueに設定
    node = TimedSlamHelper(x, y)
    
    # Foxyではパラメータを直接設定するこの方法がノードの use_sim_time を確実に True にします。
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
    
    # slam_toolboxにも use_sim_time:=true を忘れずに設定してください！
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
        
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
