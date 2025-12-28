#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import pygame
import time

class JoystickCmdVelNode(Node):
    def __init__(self):
        super().__init__('joystick_cmdvel_node')

        # /cmd_vel publisher
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # pygame 初期化
        pygame.init()
        pygame.joystick.init()

        try:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            self.get_logger().info(f"Connected to joystick: {self.joystick.get_name()}")
        except pygame.error:
            self.get_logger().error("Joystick not found")
            raise SystemExit

        # 20Hz タイマー
        self.timer = self.create_timer(0.05, self.update)

        self.x_flag = False
        self.y_flag = False

    def update(self):
        pygame.event.pump()

        msg = Twist()

        # --- 左スティック Y軸 → 前後速度（linear.x） ---
        y_axis = self.joystick.get_axis(1)
        speed = -y_axis  # -1.0〜1.0

        if abs(speed) < 0.1:
            msg.linear.x = 0.0
            if not self.x_flag:
                self.get_logger().info("Motor Speed: 0.00")
                self.x_flag = True
        else:
            msg.linear.x = float(speed)
            self.get_logger().info(f"Motor Speed: {speed:.2f}")
            self.x_flag = False

        # --- 右スティック X軸 → ステアリング（angular.z） ---
        x_axis = self.joystick.get_axis(2)
        steering = x_axis  # -1.0〜1.0

        if abs(steering) < 0.1:
            msg.angular.z = 0.0
            if not self.y_flag:
                self.get_logger().info("Steering: 0.00")
                self.y_flag = True
        else:
            msg.angular.z = float(steering)
            self.get_logger().info(f"Steering: {steering:.2f}")
            self.y_flag = False

        # --- publish ---
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = JoystickCmdVelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        pygame.quit()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
