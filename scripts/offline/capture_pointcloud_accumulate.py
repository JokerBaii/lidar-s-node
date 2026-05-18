#!/usr/bin/env python3
"""Accumulate multiple ROS 2 point cloud messages and save one dense PCD."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Any, Iterable, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

try:
    from livox_ros_driver2.msg import CustomMsg as LivoxCustomMsg
except ImportError:
    # Keep PointCloud2 capture usable on machines that do not have Livox messages installed.
    LivoxCustomMsg = None


Point = Tuple[float, float, float, float]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Accumulate multiple Livox or PointCloud2 messages into one dense PCD."
    )
    parser.add_argument("--topic", default="/livox/lidar", help="Input point cloud topic.")
    parser.add_argument(
        "--type",
        choices=("livox", "pointcloud2"),
        default="livox",
        help="Topic message type.",
    )
    parser.add_argument("--target-points", type=int, default=500000, help="Points to save.")
    parser.add_argument("--max-frames", type=int, default=0, help="Stop after N frames. 0 disables.")
    parser.add_argument("--timeout-sec", type=float, default=45.0, help="Overall wait timeout.")
    parser.add_argument("--output", default="", help="Output PCD path.")
    parser.add_argument("--output-dir", default="data/pcd", help="Directory for generated PCD.")
    parser.add_argument("--metadata-dir", default="data/fusion_frames", help="Metadata directory.")
    parser.add_argument("--prefix", default="accumulated_cloud", help="Output filename prefix.")
    return parser.parse_args()


def stamp_text(sec: int, nanosec: int) -> str:
    return f"{sec}_{nanosec:09d}"


def output_path(args: argparse.Namespace, sec: int, nanosec: int) -> Path:
    if args.output:
        return Path(args.output)
    return Path(args.output_dir) / f"{args.prefix}_{stamp_text(sec, nanosec)}.pcd"


def write_ascii_pcd(path: Path, points: list[Point]) -> int:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as out:
        # ASCII PCD is slower than binary, but easy to inspect and works with
        # the lightweight offline tools in this repository.
        out.write("# .PCD v0.7 - Point Cloud Data file format\n")
        out.write("VERSION 0.7\n")
        out.write("FIELDS x y z intensity\n")
        out.write("SIZE 4 4 4 4\n")
        out.write("TYPE F F F F\n")
        out.write("COUNT 1 1 1 1\n")
        out.write(f"WIDTH {len(points)}\n")
        out.write("HEIGHT 1\n")
        out.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        out.write(f"POINTS {len(points)}\n")
        out.write("DATA ascii\n")
        for x, y, z, intensity in points:
            out.write(f"{x:.9g} {y:.9g} {z:.9g} {intensity:.9g}\n")
    return len(points)


def write_metadata(
    args: argparse.Namespace,
    pcd_path: Path,
    source: str,
    frame_id: str,
    first_stamp: tuple[int, int],
    last_stamp: tuple[int, int],
    frames: int,
    points: int,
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
        out.write(f"first_stamp_sec={first_stamp[0]}\n")
        out.write(f"first_stamp_nanosec={first_stamp[1]}\n")
        out.write(f"last_stamp_sec={last_stamp[0]}\n")
        out.write(f"last_stamp_nanosec={last_stamp[1]}\n")
        out.write(f"frames={frames}\n")
        out.write(f"target_points={args.target_points}\n")
        out.write(f"pcd_points={points}\n")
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


class AccumulateNode(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__("capture_pointcloud_accumulate")
        self.args = args
        self.points: list[Point] = []
        self.frames = 0
        self.done = False
        self.frame_id = ""
        self.first_stamp: tuple[int, int] | None = None
        self.last_stamp: tuple[int, int] | None = None
        if args.type == "livox":
            if LivoxCustomMsg is None:
                raise RuntimeError("livox_ros_driver2 is not available in this environment")
            self.subscription = self.create_subscription(LivoxCustomMsg, args.topic, self.handle_livox, 10)
        else:
            self.subscription = self.create_subscription(PointCloud2, args.topic, self.handle_pointcloud2, 10)

    def append_points(self, frame_id: str, sec: int, nanosec: int, points: Iterable[Point]) -> None:
        if self.done:
            return
        self.frames += 1
        self.frame_id = frame_id
        stamp = (sec, nanosec)
        if self.first_stamp is None:
            self.first_stamp = stamp
        self.last_stamp = stamp
        remaining = max(0, self.args.target_points - len(self.points))
        added = 0
        # Clip each incoming frame so memory use stays bounded by target_points.
        for point in points:
            if remaining <= 0:
                break
            self.points.append(point)
            remaining -= 1
            added += 1
        self.get_logger().info(
            f"frame {self.frames}: added {added} points, total {len(self.points)}/{self.args.target_points}"
        )
        if len(self.points) >= self.args.target_points:
            self.done = True
        if self.args.max_frames > 0 and self.frames >= self.args.max_frames:
            self.done = True

    def handle_livox(self, msg) -> None:
        self.append_points(
            msg.header.frame_id,
            int(msg.header.stamp.sec),
            int(msg.header.stamp.nanosec),
            livox_points(msg),
        )

    def handle_pointcloud2(self, msg: PointCloud2) -> None:
        self.append_points(
            msg.header.frame_id,
            int(msg.header.stamp.sec),
            int(msg.header.stamp.nanosec),
            pointcloud2_points(msg),
        )

    def save(self) -> Path:
        if self.first_stamp is None or self.last_stamp is None:
            raise RuntimeError("no points captured")
        path = output_path(self.args, self.first_stamp[0], self.first_stamp[1])
        count = write_ascii_pcd(path, self.points)
        source = (
            f"Accumulated {self.args.type} point cloud "
            f"({self.frames} frames, clipped to {self.args.target_points} target points)"
        )
        write_metadata(
            self.args,
            path,
            source,
            self.frame_id,
            self.first_stamp,
            self.last_stamp,
            self.frames,
            count,
        )
        self.get_logger().info(f"saved {count} points from {self.frames} frames to {path}")
        return path


def main() -> int:
    args = parse_args()
    if args.target_points <= 0:
        raise ValueError("--target-points must be positive")
    rclpy.init()
    node = AccumulateNode(args)
    start = node.get_clock().now()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            elapsed = (node.get_clock().now() - start).nanoseconds * 1.0e-9
            # A timeout prevents unattended captures from blocking forever when
            # the topic is missing or too sparse.
            if elapsed > args.timeout_sec:
                node.get_logger().error(
                    f"timeout after {elapsed:.1f}s with {len(node.points)}/{args.target_points} points"
                )
                return 1
        node.save()
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
