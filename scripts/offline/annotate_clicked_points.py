#!/usr/bin/env python3
"""Record RViz2 /clicked_point feature annotations and publish markers."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
from typing import TypedDict

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


CLICK_RECORD_FIELDS = ("index", "label", "frame_id", "stamp_sec", "stamp_nanosec", "x", "y", "z")


class ClickRecord(TypedDict):
    index: str
    label: str
    frame_id: str
    stamp_sec: str
    stamp_nanosec: str
    x: str
    y: str
    z: str


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Save RViz2 Publish Point clicks and show numbered feature markers."
    )
    parser.add_argument("--topic", default="/clicked_point", help="Input PointStamped topic.")
    parser.add_argument("--output", default="data/annotations/feature_points.csv", help="Output CSV.")
    parser.add_argument("--marker-topic", default="/feature_markers", help="Output MarkerArray topic.")
    parser.add_argument("--labels", default="", help="Comma-separated labels for clicked points.")
    parser.add_argument("--max-points", type=int, default=0, help="Stop after N points. 0 means unlimited.")
    parser.add_argument("--append", action="store_true", help="Append to an existing CSV.")
    parser.add_argument("--radius", type=float, default=0.035, help="Sphere marker radius in meters.")
    return parser.parse_args()


class ClickRecorder(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("annotate_clicked_points")
        self.args = args
        self.labels = [label.strip() for label in args.labels.split(",") if label.strip()]
        self.output_path = Path(args.output)
        self.output_path.parent.mkdir(parents=True, exist_ok=True)

        # When appending, keep previous rows in memory so marker IDs and labels
        # continue from the existing CSV instead of starting again at 1.
        self.records: list[ClickRecord] = self.load_existing_records() if args.append else []
        self.csv_file = self.output_path.open("a" if args.append else "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(
            self.csv_file,
            fieldnames=CLICK_RECORD_FIELDS,
        )
        if not args.append or self.output_path.stat().st_size == 0:
            self.writer.writeheader()
            self.csv_file.flush()
        self.marker_pub = self.create_publisher(MarkerArray, args.marker_topic, 10)
        self.subscription = self.create_subscription(PointStamped, args.topic, self.handle_click, 10)
        self.get_logger().info(
            f"recording clicked points from {args.topic} to {self.output_path}; "
            f"markers on {args.marker_topic}"
        )

    def load_existing_records(self) -> list[ClickRecord]:
        if not self.output_path.exists() or self.output_path.stat().st_size == 0:
            return []
        records: list[ClickRecord] = []
        with self.output_path.open("r", newline="", encoding="utf-8") as csv_file:
            for row in csv.DictReader(csv_file):
                record: ClickRecord = {
                    "index": str(row.get("index", "")),
                    "label": str(row.get("label", "")),
                    "frame_id": str(row.get("frame_id", "")),
                    "stamp_sec": str(row.get("stamp_sec", "")),
                    "stamp_nanosec": str(row.get("stamp_nanosec", "")),
                    "x": str(row.get("x", "")),
                    "y": str(row.get("y", "")),
                    "z": str(row.get("z", "")),
                }
                records.append(record)
        return records

    def destroy_node(self) -> None:
        self.csv_file.close()
        return super().destroy_node()

    def next_label(self, index: int) -> str:
        if index <= len(self.labels):
            return self.labels[index - 1]
        return f"feature_{index:02d}"

    def handle_click(self, msg: PointStamped) -> None:
        index = len(self.records) + 1
        record: ClickRecord = {
            "index": str(index),
            "label": self.next_label(index),
            "frame_id": msg.header.frame_id,
            "stamp_sec": str(msg.header.stamp.sec),
            "stamp_nanosec": str(msg.header.stamp.nanosec),
            "x": f"{msg.point.x:.9g}",
            "y": f"{msg.point.y:.9g}",
            "z": f"{msg.point.z:.9g}",
        }
        self.records.append(record)
        self.writer.writerow(record)
        self.csv_file.flush()
        self.publish_markers()
        self.get_logger().info(
            f"saved #{record['index']} {record['label']}: "
            f"({record['x']}, {record['y']}, {record['z']}) in {record['frame_id']}"
        )
        if self.args.max_points > 0 and len(self.records) >= self.args.max_points:
            rclpy.shutdown()

    def publish_markers(self) -> None:
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()
        for record in self.records:
            index = int(record["index"])
            frame_id = str(record["frame_id"])
            x = float(record["x"])
            y = float(record["y"])
            z = float(record["z"])

            # Use stable paired IDs so repeated publishes update existing RViz
            # markers rather than creating duplicates.
            sphere = Marker()
            sphere.header.frame_id = frame_id
            sphere.header.stamp = now
            sphere.ns = "feature_points"
            sphere.id = index * 2
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = x
            sphere.pose.position.y = y
            sphere.pose.position.z = z
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = self.args.radius
            sphere.scale.y = self.args.radius
            sphere.scale.z = self.args.radius
            sphere.color.r = 1.0
            sphere.color.g = 0.1
            sphere.color.b = 0.05
            sphere.color.a = 1.0
            markers.markers.append(sphere)

            text = Marker()
            text.header.frame_id = frame_id
            text.header.stamp = now
            text.ns = "feature_labels"
            text.id = index * 2 + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = x
            text.pose.position.y = y
            text.pose.position.z = z + self.args.radius * 2.0
            text.pose.orientation.w = 1.0
            text.scale.z = self.args.radius * 3.0
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.color.a = 1.0
            text.text = f"{index}: {record['label']}"
            markers.markers.append(text)
        self.marker_pub.publish(markers)


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = ClickRecorder(args)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
