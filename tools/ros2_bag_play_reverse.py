#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message, serialize_message

import rosbag2_py
from rosidl_runtime_py.utilities import get_message
import time


class ReverseBagPublisher(Node):
    def __init__(self, bag_path, rate_hz=30.0):
        super().__init__("reverse_bag_publisher")

        self.bag_path = bag_path
        self.rate_hz = rate_hz

        self.get_logger().info(f"Loading bag: {bag_path}")
        self.messages = self.load_messages()

        # Create publishers for all topics
        self.topic_publishers = {}
        for _, topic, msg in self.messages:
            if topic not in self.topic_publishers:
                pub = self.create_publisher(type(msg), topic, 10)
                self.topic_publishers[topic] = pub

        self.get_logger().info("Ready to publish in reverse order")

    def load_messages(self):
        storage_options = rosbag2_py.StorageOptions(
            uri=self.bag_path,
            storage_id="mcap"
        )
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr"
        )

        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)

        topics = reader.get_all_topics_and_types()
        type_map = {t.name: get_message(t.type) for t in topics}

        messages = []

        while reader.has_next():
            topic, data, t = reader.read_next()
            msg_type = type_map[topic]
            msg = deserialize_message(data, msg_type)
            messages.append((t, topic, msg))

        # Sort by timestamp descending
        messages.sort(key=lambda x: x[0], reverse=True)
        return messages

    def publish_reverse(self):
        period = 1.0 / self.rate_hz

        for t, topic, msg in self.messages:
            self.topic_publishers[topic].publish(msg)
            self.get_logger().info(f"Published [{topic}] at t={t}")
            time.sleep(period)


def main():
    import sys
    if len(sys.argv) < 2:
        print("Usage: reverse_bag_publish.py <bag_path> [rate_hz]")
        return

    bag_path = sys.argv[1]
    rate_hz = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0

    rclpy.init()
    node = ReverseBagPublisher(bag_path, rate_hz)

    try:
        node.publish_reverse()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
