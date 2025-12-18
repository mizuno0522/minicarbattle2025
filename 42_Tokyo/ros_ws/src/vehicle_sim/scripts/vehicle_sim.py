import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion
import math
import tf_transformations

class VehicleNode(Node):
    def __init__(self):
        super().__init__('vehicle_node')
        self.subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_callback,
            10)
        self.publisher = self.create_publisher(Odometry, 'odom', 10)
        self.timer = self.create_timer(0.05, self.update)  # 20Hz更新

        # 車両状態
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.steer_angle = 0.0

        # 車両パラメータ
        self.wheelbase = 0.26  # TT-02のホイールベース(約260mm)

    def cmd_callback(self, msg: Twist):
        self.v = msg.linear.x
        self.steer_angle = msg.angular.z

    def update(self):
        dt = 0.05
        # Ackermannモデル
        if abs(self.steer_angle) > 1e-3:
            turning_radius = self.wheelbase / math.tan(self.steer_angle)
            angular_velocity = self.v / turning_radius
        else:
            angular_velocity = 0.0

        # 状態更新
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += angular_velocity * dt

        # Odometryメッセージ生成
        odom = Odometry()
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"
        odom.header.stamp = self.get_clock().now().to_msg()

        odom.pose.pose.position = Point(x=self.x, y=self.y, z=0.0)
        q = tf_transformations.quaternion_from_euler(0, 0, self.yaw)
        odom.pose.pose.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])

        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = angular_velocity

        self.publisher.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = VehicleNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
