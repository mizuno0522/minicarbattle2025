#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
from tf_transformations import quaternion_from_euler
import gpiod
import time
import math
import threading

# === GPIO設定（libgpiod） ===
HALL_PINS = [5, 6, 16]  # BCM番号
chip = gpiod.Chip('gpiochip0')
lines = chip.get_lines(HALL_PINS)
lines.request(consumer='odometry_node', type=gpiod.LINE_REQ_EV_BOTH_EDGES)

def read_hall_state():
    return tuple(lines.get_values())

# === 状態遷移定義（時計回り） ===
CW_SEQUENCE = [
    (1, 1, 0),
    (1, 0, 0),
    (1, 0, 1),
    (0, 0, 1),
    (0, 1, 1),
    (0, 1, 0)
]

class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry_node')
        self.publisher_ = self.create_publisher(Odometry, 'odom', 1)

        self.last_state = read_hall_state()
        self.last_time = time.time()
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.wheel_radius = 0.034  # [m]
        self.gear_ratio = 8.27
        self.steps_per_rev = 6

        self.step_count = 0

        # イベントスレッド起動
        self.running = True
        self.event_thread = threading.Thread(target=self.monitor_gpio)
        self.event_thread.start()

    def monitor_gpio(self):
        while self.running:
            try:
                event = lines.event_wait(timeout=1.0)
                if event:
                    lines.read_event()  # consume event
                    self.update_odometry()
            except Exception as e:
                self.get_logger().warn(f"GPIO event error: {e}")

    def update_odometry(self):
        current_state = read_hall_state()
        current_time = time.time()
        dt = current_time - self.last_time

        if current_state != self.last_state:
            try:
                last_index = CW_SEQUENCE.index(self.last_state)
                current_index = CW_SEQUENCE.index(current_state)
                direction = -1 if (current_index - last_index) % self.steps_per_rev == 1 else 1
            except ValueError:
                direction = 0

            self.step_count += direction
            self.last_state = current_state
            self.last_time = current_time

            motor_revs = self.step_count / self.steps_per_rev
            wheel_revs = motor_revs / self.gear_ratio
            distance = wheel_revs * (2 * math.pi * self.wheel_radius)
            velocity = distance / dt if dt > 0 else 0.0

            self.x += velocity * dt * math.cos(self.theta)
            self.y += velocity * dt * math.sin(self.theta)

            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            q = quaternion_from_euler(0, 0, self.theta)
            odom.pose.pose.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
            odom.twist.twist.linear.x = velocity
            self.publisher_.publish(odom)

            self.step_count = 0

    def destroy_node(self):
        self.running = False
        self.event_thread.join()
        lines.release()
        super().destroy_node()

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
