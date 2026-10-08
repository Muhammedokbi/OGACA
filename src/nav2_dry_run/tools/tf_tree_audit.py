#!/usr/bin/env python3

import argparse
import time
from collections import defaultdict, deque

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from tf2_msgs.msg import TFMessage


class TfAudit(Node):
    def __init__(self, tf_topic, tf_static_topic, duration):
        super().__init__("tf_tree_audit")
        self.duration = duration
        self.edges = defaultdict(set)
        self.samples = {}

        dynamic_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
        )
        static_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
        )

        self.create_subscription(
            TFMessage,
            tf_topic,
            self.tf_callback,
            dynamic_qos,
        )
        self.create_subscription(
            TFMessage,
            tf_static_topic,
            self.tf_callback,
            static_qos,
        )

        self.timer = self.create_timer(duration, self.finish)

    def tf_callback(self, message):
        for transform in message.transforms:
            parent = transform.header.frame_id.lstrip("/")
            child = transform.child_frame_id.lstrip("/")
            self.edges[child].add(parent)
            self.samples[(parent, child)] = transform

    def path_exists(self, start, goal):
        graph = defaultdict(set)
        for child, parents in self.edges.items():
            for parent in parents:
                graph[parent].add(child)
                graph[child].add(parent)

        queue = deque([start])
        visited = {start}
        while queue:
            current = queue.popleft()
            if current == goal:
                return True
            for neighbor in graph[current]:
                if neighbor not in visited:
                    visited.add(neighbor)
                    queue.append(neighbor)
        return False

    def finish(self):
        print("\n=== TF EDGES ===")
        for child in sorted(self.edges):
            for parent in sorted(self.edges[child]):
                print(f"{parent} -> {child}")

        duplicates = {
            child: parents
            for child, parents in self.edges.items()
            if len(parents) > 1
        }

        print("\n=== DUPLICATE PARENTS ===")
        if not duplicates:
            print("NONE")
        else:
            for child, parents in sorted(duplicates.items()):
                print(
                    f"ERROR: {child} has parents: "
                    + ", ".join(sorted(parents))
                )

        checks = [
            ("map", "odom"),
            ("odom", "nav2_base_link"),
            ("nav2_base_link", "lidar_link"),
            ("map", "nav2_base_link"),
            ("map", "lidar_link"),
        ]

        print("\n=== REQUIRED CONNECTIVITY ===")
        for start, goal in checks:
            result = "OK" if self.path_exists(start, goal) else "MISSING"
            print(f"{start} <-> {goal}: {result}")

        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--tf-topic",
        default="/nav2_dry_run/tf",
    )
    parser.add_argument(
        "--tf-static-topic",
        default="/nav2_dry_run/tf_static",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=5.0,
    )
    args = parser.parse_args()

    rclpy.init()
    node = TfAudit(
        args.tf_topic,
        args.tf_static_topic,
        args.duration,
    )

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
