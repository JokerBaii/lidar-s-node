#!/usr/bin/env python3
"""Republish Livox CustomMsg packets as the PointCloud2 layout expected by FAST-LIVO.

FAST-LIVO's MID360 path subscribes to sensor_msgs/PointCloud2, while
livox_ros_driver2 publishes livox_ros_driver2/CustomMsg in this workspace.
"""

import argparse
import math

import rclpy
from livox_ros_driver2.msg import CustomMsg
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2


class LivoxCustomToFastLivoPcl(Node):
    def __init__(self, input_topic: str, output_topic: str, frame_id: str) -> None:
        super().__init__("livox_custom_to_fastlivo_pcl")
        self.frame_id = frame_id
        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.publisher = self.create_publisher(PointCloud2, output_topic, qos)
        self.subscription = self.create_subscription(CustomMsg, input_topic, self.callback, qos)
        self.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="tag", offset=20, datatype=PointField.UINT8, count=1),
            PointField(name="line", offset=21, datatype=PointField.UINT8, count=1),
            PointField(name="timestamp", offset=24, datatype=PointField.FLOAT64, count=1),
        ]
        self.get_logger().info(f"republishing {input_topic} CustomMsg to {output_topic} PointCloud2")

    def callback(self, msg: CustomMsg) -> None:
        base_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        points = []
        for point in msg.points:
            x = float(point.x)
            y = float(point.y)
            z = float(point.z)
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            points.append(
                (
                    x,
                    y,
                    z,
                    float(point.reflectivity),
                    int(point.tag) & 0xFF,
                    int(point.line) & 0xFF,
                    float(base_ns + int(point.offset_time)),
                )
            )

        header = msg.header
        header.frame_id = self.frame_id
        self.publisher.publish(point_cloud2.create_cloud(header, self.fields, points))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-topic", default="/livox/lidar")
    parser.add_argument("--output-topic", default="/livox/points_fastlivo")
    parser.add_argument("--frame-id", default="livox_frame")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = LivoxCustomToFastLivoPcl(args.input_topic, args.output_topic, args.frame_id)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
