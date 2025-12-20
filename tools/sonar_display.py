#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range

class SonarMonitor(Node):
    def __init__(self):
        super().__init__("sonar_monitor")

        topics = [
            "/sonar/front_center",
            "/sonar/front_left",
            "/sonar/front_right",
            "/sonar/side_left",
            "/sonar/side_right",
        ]

        self.values = {t: None for t in topics}

        for t in topics:
            self.create_subscription(Range, t, self.make_callback(t), 10)

        self.timer = self.create_timer(0.2, self.print_values)

    def make_callback(self, topic_name):
        def callback(msg):
            self.values[topic_name] = msg.range
        return callback

    def print_values(self):
        out = []
        for topic, val in self.values.items():
            if val is None:
                out.append(f"{topic}: ---")
            else:
                out.append(f"{topic}: {val:.3f} m")
        self.get_logger().info(" | ".join(out))


def main():
    rclpy.init()
    node = SonarMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
