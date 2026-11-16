#!/usr/bin/env python3
"""Discover ROS 2 topics and append received messages to a CSV file."""

import csv
from datetime import datetime, timezone
import json
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


class TopicCsvLogger(Node):
    def __init__(self):
        super().__init__("topic_csv_logger")

        self.declare_parameter(
            "csv_file_path",
            "~/Study/Projects/Autonomous/ros2_ws/data/ros2_topic_data.csv",
        )
        self.declare_parameter("discovery_period_s", 1.0)
        self.declare_parameter("flush_period_s", 1.0)

        configured_path = str(self.get_parameter("csv_file_path").value)
        self.csv_file_path = os.path.abspath(os.path.expanduser(configured_path))
        os.makedirs(os.path.dirname(self.csv_file_path), exist_ok=True)

        file_exists = (
            os.path.exists(self.csv_file_path)
            and os.path.getsize(self.csv_file_path) > 0
        )
        self.csv_file = open(self.csv_file_path, "a", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        if not file_exists:
            self.csv_writer.writerow(
                ["received_at_utc", "topic", "message_type", "message_json"]
            )
            self.csv_file.flush()

        self.topic_subscriptions = {}
        period = max(0.1, float(self.get_parameter("discovery_period_s").value))
        self.discovery_timer = self.create_timer(period, self.discover_topics)
        flush_period = max(
            0.1, float(self.get_parameter("flush_period_s").value)
        )
        self.flush_timer = self.create_timer(flush_period, self.csv_file.flush)
        self.discover_topics()
        self.get_logger().info(f"Recording discovered topics to {self.csv_file_path}")

    def publisher_qos(self, topic_name):
        """Match the first publisher's offered QoS, including sensor best effort."""
        try:
            publishers = self.get_publishers_info_by_topic(topic_name)
            if publishers:
                return publishers[0].qos_profile
        except Exception as error:  # graph may change during discovery
            self.get_logger().debug(f"Could not inspect QoS for {topic_name}: {error}")
        return QoSProfile(depth=10)

    def discover_topics(self):
        for topic_name, message_types in self.get_topic_names_and_types():
            if topic_name in self.topic_subscriptions or not message_types:
                continue

            message_type_name = message_types[0]
            try:
                message_class = get_message(message_type_name)
                callback = lambda message, topic=topic_name, type_name=message_type_name: (
                    self.write_message(topic, type_name, message)
                )
                self.topic_subscriptions[topic_name] = self.create_subscription(
                    message_class,
                    topic_name,
                    callback,
                    self.publisher_qos(topic_name),
                )
                self.get_logger().info(
                    f"Subscribed to {topic_name} ({message_type_name})"
                )
            except Exception as error:
                self.get_logger().warning(
                    f"Could not subscribe to {topic_name} ({message_type_name}): "
                    f"{error}"
                )

    def write_message(self, topic_name, message_type_name, message):
        try:
            message_json = json.dumps(
                message_to_ordereddict(message),
                separators=(",", ":"),
                default=str,
            )
        except Exception as error:
            message_json = json.dumps({"serialization_error": str(error)})

        self.csv_writer.writerow(
            [
                datetime.now(timezone.utc).isoformat(),
                topic_name,
                message_type_name,
                message_json,
            ]
        )

    def destroy_node(self):
        self.csv_file.flush()
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TopicCsvLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
