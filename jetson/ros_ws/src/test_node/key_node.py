#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import sys
import select
import termios
import tty

class WSADControlNode(Node):
    def __init__(self):
        super().__init__('wsad_control_node')
        self.pub_steering = self.create_publisher(Float32, 'steering', 10)
        self.pub_throttle = self.create_publisher(Float32, 'throttle', 10)
        self.get_logger().info('WSAD control node started. Use W/S for throttle, A/D for steering.')

        # 端末を非カノニカルモードに変更
        self.old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

        self.timer = self.create_timer(0.1, self.poll_key)

    def poll_key(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)
            steer = 0.0
            throttle = 0.0

            if key == 'w':
                self.get_logger().info('w')
                throttle = 1.0
            elif key == 's':
                self.get_logger().info('s')
                throttle = -1.0
            elif key == 'a':
                self.get_logger().info('a')
                steer = -1.0
            elif key == 'd':
                self.get_logger().info('d')
                steer = 1.0
            elif key == 'q':
                self.get_logger().info('q')
                self.get_logger().info('Exiting WSAD control node.')
                rclpy.shutdown()
                return

            self.pub_steering.publish(Float32(data=steer))
            self.pub_throttle.publish(Float32(data=throttle))

    def destroy_node(self):
        # 端末設定を元に戻す
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = WSADControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
