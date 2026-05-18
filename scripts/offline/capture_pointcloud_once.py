#!/usr/bin/env python3
"""Capture one ROS 2 point cloud message and save it as PCD."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Any, Iterable, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

LivoxCustomMsg = None
try:
    from livox_ros_driver2.msg import CustomMsg as LivoxCustomMsg
except ImportError:  # Allows PointCloud2 capture in workspaces without livox_ros_driver2.
    pass


Point = Tuple[float, float, float, float]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture one /livox/lidar or PointCloud2 message and write a PCD file."
    )
    parser.add_argument("--topic", default="/livox/lidar", help="Input point cloud topic.")
    parser.add_argument(
        "--type",
        choices=("livox", "pointcloud2"),
        default="livox",
        help="Topic message type.",
    )
    parser.add_argument(
        "--output",
        default="",
        help="Output PCD path. Empty uses --output-dir and --prefix with message stamp.",
    )
    parser.add_argument("--output-dir", default="data/pcd", help="Directory for generated PCD.")
    parser.add_argument(
        "--metadata-dir",
        default="data/fusion_frames",
        help="Directory for sidecar txt metadata. Empty disables metadata.",
    )
    parser.add_argument("--prefix", default="single_frame", help="Output filename prefix.")
    parser.add_argument("--timeout-sec", type=float, default=10.0, help="Wait timeout.")
    return parser.parse_args()


def stamp_text(sec: int, nanosec: int) -> str:
    return f"{sec}_{nanosec:09d}"


def output_path(args: argparse.Namespace, sec: int, nanosec: int) -> Path:
    if args.output:
        return Path(args.output)
    return Path(args.output_dir) / f"{args.prefix}_{stamp_text(sec, nanosec)}.pcd"


def write_ascii_pcd(path: Path, points: Iterable[Point]) -> int:
    point_list = list(points)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as out:
        out.write("# .PCD v0.7 - Point Cloud Data file format\n")
        out.write("VERSION 0.7\n")
        out.write("FIELDS x y z intensity\n")
        out.write("SIZE 4 4 4 4\n")
        out.write("TYPE F F F F\n")
        out.write("COUNT 1 1 1 1\n")
        out.write(f"WIDTH {len(point_list)}\n")
        out.write("HEIGHT 1\n")
        out.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        out.write(f"POINTS {len(point_list)}\n")
        out.write("DATA ascii\n")
        for x, y, z, intensity in point_list:
            out.write(f"{x:.9g} {y:.9g} {z:.9g} {intensity:.9g}\n")
    return len(point_list)


def write_metadata(
    args: argparse.Namespace,
    pcd_path: Path,
    source: str,
    frame_id: str,
    sec: int,
    nanosec: int,
    pcd_points: int,
    extra_lines: Iterable[str] = (),
) -> None:
    if not args.metadata_dir:
        return
    metadata_dir = Path(args.metadata_dir)
    metadata_dir.mkdir(parents=True, exist_ok=True)
    metadata_path = metadata_dir / f"{pcd_path.stem}.txt"
    with metadata_path.open("w", encoding="utf-8") as out:
        out.write(f"topic={args.topic}\n")
        out.write(f"source={source}\n")
        out.write(f"frame_id={frame_id}\n")
        out.write(f"stamp_sec={sec}\n")
        out.write(f"stamp_nanosec={nanosec}\n")
        for line in extra_lines:
            out.write(f"{line}\n")
        out.write(f"pcd_points={pcd_points}\n")
        out.write("fields=x y z intensity\n")


def livox_points(msg) -> Iterable[Point]:
    for point in msg.points:
        x = float(point.x)
        y = float(point.y)
        z = float(point.z)
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            yield x, y, z, float(point.reflectivity)


def pointcloud2_points(msg: PointCloud2) -> Iterable[Point]:
    field_names = {field.name for field in msg.fields}
    requested = ["x", "y", "z"]
    has_intensity = "intensity" in field_names
    if has_intensity:
        requested.append("intensity")
    rows: Any = point_cloud2.read_points(msg, field_names=requested, skip_nans=True)
    # ROS 2 distributions differ here: newer sensor_msgs_py returns a
    # structured numpy array, while older versions may return tuple-like rows.
    names = getattr(getattr(rows, "dtype", None), "names", None)
    for row_any in rows:
        row: Any = row_any
        if names:
            x = float(row["x"])
            y = float(row["y"])
            z = float(row["z"])
            intensity = float(row["intensity"]) if has_intensity else 0.0
        elif hasattr(row, "_fields"):
            x = float(row.x)
            y = float(row.y)
            z = float(row.z)
            intensity = float(row.intensity) if has_intensity else 0.0
        else:
            x = float(row[0])
            y = float(row[1])
            z = float(row[2])
            intensity = float(row[3]) if has_intensity and len(row) > 3 else 0.0
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            yield x, y, z, intensity


class CaptureNode(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("capture_pointcloud_once")
        self.args = args
        self.done = False
        self.error = ""
        if args.type == "livox":
            if LivoxCustomMsg is None:
                raise RuntimeError("livox_ros_driver2 is not available in this environment")
            self.subscription = self.create_subscription(
                LivoxCustomMsg,
                args.topic,
                self.handle_livox,
                10,
            )
        else:
            self.subscription = self.create_subscription(
                PointCloud2,
                args.topic,
                self.handle_pointcloud2,
                10,
            )

    def handle_livox(self, msg) -> None:
        sec = int(msg.header.stamp.sec)
        nanosec = int(msg.header.stamp.nanosec)
        path = output_path(self.args, sec, nanosec)
        count = write_ascii_pcd(path, livox_points(msg))
        write_metadata(
            self.args,
            path,
            "Livox CustomMsg raw single frame",
            msg.header.frame_id,
            sec,
            nanosec,
            count,
            extra_lines=[
                f"timebase={int(msg.timebase)}",
                f"point_num={int(msg.point_num)}",
            ],
        )
        self.get_logger().info(f"saved {count} points to {path}")
        self.done = True

    def handle_pointcloud2(self, msg: PointCloud2) -> None:
        sec = int(msg.header.stamp.sec)
        nanosec = int(msg.header.stamp.nanosec)
        path = output_path(self.args, sec, nanosec)
        count = write_ascii_pcd(path, pointcloud2_points(msg))
        write_metadata(
            self.args,
            path,
            "sensor_msgs PointCloud2 single frame",
            msg.header.frame_id,
            sec,
            nanosec,
            count,
            extra_lines=[
                f"width={int(msg.width)}",
                f"height={int(msg.height)}",
            ],
        )
        self.get_logger().info(f"saved {count} points to {path}")
        self.done = True


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = CaptureNode(args)
    start = node.get_clock().now()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            elapsed = (node.get_clock().now() - start).nanoseconds * 1.0e-9
            if elapsed > args.timeout_sec:
                node.get_logger().error(f"timeout waiting for one message on {args.topic}")
                return 1
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
