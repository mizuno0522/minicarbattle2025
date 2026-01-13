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

<<<<<<< Updated upstream
        # „Éë„É©„É°„Éº„Çø
        self.declare_parameter('yaw_filter_alpha', 0.2)      # yaw Ëßí„ÅÆLPF‰øÇÊï∞
        self.declare_parameter('vel_time_constant', 0.15)    # ‰∏¶ÈÄ≤ÈÄüÂ∫¶„ÅÆÊôÇÂÆöÊï∞[s]
        self.declare_parameter('yaw_rate_time_constant', 0.1)  # ËßíÈÄüÂ∫¶„ÅÆÊôÇÂÆöÊï∞[s]
=======
        # ÉpÉâÉÅÅ[É^
        self.declare_parameter('yaw_filter_alpha', 0.2)      # yaw äpÇÃLPFåWêî
        self.declare_parameter('vel_time_constant', 0.15)    # ï¿êië¨ìxÇÃéûíËêî[s]
        self.declare_parameter('yaw_rate_time_constant', 0.1)  # äpë¨ìxÇÃéûíËêî[s]
>>>>>>> Stashed changes

        self.alpha = self.get_parameter('yaw_filter_alpha').value
        self.tau_v = self.get_parameter('vel_time_constant').value
        self.tau_w = self.get_parameter('yaw_rate_time_constant').value

        # èÛë‘ïœêî
        self.x, self.y, self.yaw = -2.5, 2.2, 0.0
        self.yaw_raw = 0.0

<<<<<<< Updated upstream
        # Ë∑ùÈõ¢
        self.distance = 0.0       # Áµ∂ÂØæÂÄ§„ÅÆÁ∑èËµ∞Ë°åË∑ùÈõ¢
        self.net_distance = 0.0   # Á¨¶Âè∑‰ªò„Åç„ÅÆÁ¥ØÁ©çË∑ùÈõ¢

        # USBNode „Åã„Çâ„ÅÆË∑ùÈõ¢ÂÖ•ÂäõÔºà„Åì„ÅÆÂë®Êúü„ÅÆ dsÔºâ
        self.ds_from_usb = 0.0

        # ÈÄüÂ∫¶ÔºàÊé®ÂÆöÔºâ
        self.v = 0.0              # ‰∏¶ÈÄ≤ÈÄüÂ∫¶ [m/s]
        self.w = 0.0              # ËßíÈÄüÂ∫¶ [rad/s]
        self.yaw_rate_raw = 0.0   # IMU „Åã„Çâ„ÅÆÁîü„ÅÆ yaw ËßíÈÄüÂ∫¶

        self.last_time = self.get_clock().now()

        # ÈÄö‰ø°Ë®≠ÂÆö
        # USBNode „Åã„Çâ„ÅÆË∑ùÈõ¢[m]ÔºàÂë®Êúü„Åî„Å®„ÅÆ dsÔºâ
        self.create_subscription(Float32, '/wheel_distance', self.dist_cb, 10)

        # IMU: ÂßøÂã¢Ôºàyaw Áî®Ôºâ
        self.create_subscription(Quaternion, '/imu/orientation', self.imu_orientation_cb, 10)

        # IMU: yaw ËßíÈÄüÂ∫¶ [rad/s]
        self.create_subscription(Float32, '/imu/yaw_rate', self.imu_yaw_rate_cb, 10)

        # „É™„Çª„ÉÉ„Éà
=======
        # ãóó£
        self.distance = 0.0       # ê‚ëŒílÇÃëçëñçsãóó£
        self.net_distance = 0.0   # ïÑçÜïtÇ´ÇÃó›êœãóó£

        # USBNode Ç©ÇÁÇÃãóó£ì¸óÕÅiÇ±ÇÃé¸ä˙ÇÃ dsÅj
        self.ds_from_usb = 0.0

        # ë¨ìxÅiêÑíËÅj
        self.v = 0.0              # ï¿êië¨ìx [m/s]
        self.w = 0.0              # äpë¨ìx [rad/s]
        self.yaw_rate_raw = 0.0   # IMU Ç©ÇÁÇÃê∂ÇÃ yaw äpë¨ìx

        self.last_time = self.get_clock().now()

        # í êMê›íË
        # USBNode Ç©ÇÁÇÃãóó£[m]Åié¸ä˙Ç≤Ç∆ÇÃ dsÅj
        self.create_subscription(Float32, '/wheel_distance', self.dist_cb, 10)

        # IMU: épê®Åiyaw ópÅj
        self.create_subscription(Quaternion, '/imu/orientation', self.imu_orientation_cb, 10)

        # IMU: yaw äpë¨ìx [rad/s]
        self.create_subscription(Float32, '/imu/yaw_rate', self.imu_yaw_rate_cb, 10)

        # ÉäÉZÉbÉg
>>>>>>> Stashed changes
        self.create_subscription(Bool, '/reset', self.reset_cb, 10)

        # Publishers
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
<<<<<<< Updated upstream
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)         # Áµ∂ÂØæË∑ùÈõ¢
        self.pub_net_dist = self.create_publisher(Float64, '/net_distance', 10) # Á¨¶Âè∑‰ªò„ÅçË∑ùÈõ¢
=======
        self.pub_dist = self.create_publisher(Float64, '/distance', 10)         # ê‚ëŒãóó£
        self.pub_net_dist = self.create_publisher(Float64, '/net_distance', 10) # ïÑçÜïtÇ´ãóó£
>>>>>>> Stashed changes

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # 50Hz çXêV
        self.timer = self.create_timer(0.02, self.update)

        self.get_logger().info("OdometryNode: distance & IMU-based version started.")

    # ---------------------------------------------------------
<<<<<<< Updated upstream
    # USBNode „Åã„Çâ„ÅÆË∑ùÈõ¢[m]Ôºà„Åì„ÅÆÂë®ÊúüÂàÜ„ÅÆÁßªÂãïÈáèÔºâ
    # ---------------------------------------------------------
    def dist_cb(self, msg: Float32):
        # ÂâçÈÄ≤:Ê≠£, ÂæåÈÄÄ:Ë≤† „ÅÆË∑ùÈõ¢[m]
        self.ds_from_usb = msg.data

    # ---------------------------------------------------------
    # IMU orientation ‚Üí yaw
=======
    # USBNode Ç©ÇÁÇÃãóó£[m]ÅiÇ±ÇÃé¸ä˙ï™ÇÃà⁄ìÆó Åj
    # ---------------------------------------------------------
    def dist_cb(self, msg: Float32):
        # ëOêi:ê≥, å„ëﬁ:ïâ ÇÃãóó£[m]
        self.ds_from_usb = msg.data

    # ---------------------------------------------------------
    # IMU orientation Å® yaw
>>>>>>> Stashed changes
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
<<<<<<< Updated upstream
    # „É°„Ç§„É≥Êõ¥Êñ∞„É´„Éº„Éó
=======
    # ÉÅÉCÉìçXêVÉãÅ[Év
>>>>>>> Stashed changes
    # ---------------------------------------------------------
    def update(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        if dt <= 0.0:
            return

        # -----------------------------
<<<<<<< Updated upstream
        # yaw Ëßí„ÅÆ„Éï„Ç£„É´„Çø
=======
        # yaw äpÇÃÉtÉBÉãÉ^
>>>>>>> Stashed changes
        # -----------------------------
        self.yaw = self.alpha * self.yaw_raw + (1.0 - self.alpha) * self.yaw

        # -----------------------------
<<<<<<< Updated upstream
        # USBNode „Åã„Çâ„ÅÆË∑ùÈõ¢„Çí‰ΩøÁî®
        # -----------------------------
        ds = self.ds_from_usb
        self.ds_from_usb = 0.0  # „Åì„ÅÆÂë®ÊúüÂàÜ„Çí‰Ωø„ÅÑÂàá„Çä

        # ‰∏¶ÈÄ≤ÈÄüÂ∫¶„ÅÆË®àÊ∏¨ÂÄ§
        v_meas = ds / dt

        # ‰∏ÄÊ¨°ÈÅÖ„Çå„ÅßÈÄüÂ∫¶Êé®ÂÆö (LPF)
=======
        # USBNode Ç©ÇÁÇÃãóó£Çégóp
        # -----------------------------
        ds = self.ds_from_usb
        self.ds_from_usb = 0.0  # Ç±ÇÃé¸ä˙ï™ÇégÇ¢êÿÇË

        # ï¿êië¨ìxÇÃåvë™íl
        v_meas = ds / dt

        # àÍéüíxÇÍÇ≈ë¨ìxêÑíË (LPF)
>>>>>>> Stashed changes
        if self.tau_v > 1e-6:
            self.v += (v_meas - self.v) * dt / self.tau_v
        else:
            self.v = v_meas

<<<<<<< Updated upstream
        # ËßíÈÄüÂ∫¶Ôºàyaw rateÔºâ„ÅÆ‰∏ÄÊ¨°ÈÅÖ„Çå„Éï„Ç£„É´„Çø
=======
        # äpë¨ìxÅiyaw rateÅjÇÃàÍéüíxÇÍÉtÉBÉãÉ^
>>>>>>> Stashed changes
        w_meas = self.yaw_rate_raw
        if self.tau_w > 1e-6:
            self.w += (w_meas - self.w) * dt / self.tau_w
        else:
            self.w = w_meas

<<<<<<< Updated upstream
        # Ë∑ùÈõ¢„ÅÆÊõ¥Êñ∞
        self.distance += abs(ds)     # „Ç™„Éâ„É°„Éº„Çø„ÉºÁöÑ„Å™Á∑èËµ∞Ë°åË∑ùÈõ¢
        self.net_distance += ds      # Á¨¶Âè∑‰ªò„Åç„ÅÆÁ¥ØÁ©çË∑ùÈõ¢

        # ‰ΩçÁΩÆÊõ¥Êñ∞Ôºà2DÔºâ
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

        # ÊôÇÂàªÔºàTF „ÅØ future-datedÔºâ
=======
        # ãóó£ÇÃçXêV
        self.distance += abs(ds)     # ÉIÉhÉÅÅ[É^Å[ìIÇ»ëçëñçsãóó£
        self.net_distance += ds      # ïÑçÜïtÇ´ÇÃó›êœãóó£

        # à íuçXêVÅi2DÅj
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

        # éûçèÅiTF ÇÕ future-datedÅj
>>>>>>> Stashed changes
        stamp = current_time.to_msg()
        future_time = current_time + Duration(seconds=0.1)
        future_stamp = future_time.to_msg()

<<<<<<< Updated upstream
        # ÂßøÂã¢
        q = transforms3d.euler.euler2quat(0, 0, self.yaw)

        # ---------------------------------------------------------
        # Odometry „É°„ÉÉ„Çª„Éº„Ç∏
=======
        # épê®
        q = transforms3d.euler.euler2quat(0, 0, self.yaw)

        # ---------------------------------------------------------
        # Odometry ÉÅÉbÉZÅ[ÉW
>>>>>>> Stashed changes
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
<<<<<<< Updated upstream
        # TF: map -> odom  Ôºà„Åì„Åì„Åß„ÅØÊÅíÁ≠âÂ§âÊèõÔºâ
=======
        # TF: map -> odom  ÅiÇ±Ç±Ç≈ÇÕçPìôïœä∑Åj
>>>>>>> Stashed changes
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

<<<<<<< Updated upstream
        # Ëµ∞Ë°åË∑ùÈõ¢ÔºàÁµ∂ÂØæÂÄ§Ôºâ
=======
        # ëñçsãóó£Åiê‚ëŒílÅj
>>>>>>> Stashed changes
        dmsg = Float64()
        dmsg.data = self.distance
        self.pub_dist.publish(dmsg)

<<<<<<< Updated upstream
        # Á¨¶Âè∑‰ªò„ÅçË∑ùÈõ¢
=======
        # ïÑçÜïtÇ´ãóó£
>>>>>>> Stashed changes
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