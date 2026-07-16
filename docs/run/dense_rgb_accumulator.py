#!/usr/bin/env python3
"""Accumulate registered RGB PointCloud2 frames into a dense voxel map.

This is a live reconstruction helper for the FAST-LIVO dense mode.  It bypasses
the heavier system_manager reconstruction path and publishes a single RGB cloud
for RViz and export.
"""

import argparse
import math
import struct
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def _field_map(msg):
    return {field.name: field for field in msg.fields}


def _read_float(msg, offset):
    fmt = ">f" if msg.is_bigendian else "<f"
    return struct.unpack_from(fmt, msg.data, offset)[0]


def _read_rgb(msg, field, offset):
    raw_offset = offset + field.offset
    if raw_offset + 4 > len(msg.data):
        return 180, 180, 180
    fmt_u32 = ">I" if msg.is_bigendian else "<I"
    packed = struct.unpack_from(fmt_u32, msg.data, raw_offset)[0]
    return (packed >> 16) & 0xFF, (packed >> 8) & 0xFF, packed & 0xFF


def _rgb_float(r, g, b):
    packed = (int(r) << 16) | (int(g) << 8) | int(b)
    return struct.unpack("<f", struct.pack("<I", packed))[0]


class DenseRgbAccumulator(Node):
    def __init__(self, input_topic, output_topic, voxel_size, max_voxels, publish_period):
        super().__init__("dense_rgb_accumulator")
        self.input_topic = input_topic
        self.output_topic = output_topic
        self.voxel_size = max(voxel_size, 1.0e-4)
        self.inv_voxel = 1.0 / self.voxel_size
        self.max_voxels = max(1, max_voxels)
        self.voxels = {}
        self.order = deque()
        self.frame_id = "camera_init"
        self.last_stamp = None
        self.processed_frames = 0
        self.processed_points = 0

        sub_qos = QoSProfile(depth=5)
        sub_qos.history = HistoryPolicy.KEEP_LAST
        sub_qos.reliability = ReliabilityPolicy.BEST_EFFORT
        sub_qos.durability = DurabilityPolicy.VOLATILE

        pub_qos = QoSProfile(depth=1)
        pub_qos.history = HistoryPolicy.KEEP_LAST
        pub_qos.reliability = ReliabilityPolicy.RELIABLE
        pub_qos.durability = DurabilityPolicy.VOLATILE

        self.publisher = self.create_publisher(PointCloud2, output_topic, pub_qos)
        self.subscription = self.create_subscription(PointCloud2, input_topic, self.cloud_callback, sub_qos)
        self.timer = self.create_timer(publish_period, self.publish_snapshot)
        self.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        self.get_logger().info(
            f"accumulating {input_topic} -> {output_topic}, voxel={self.voxel_size:.3f} m, "
            f"max_voxels={self.max_voxels}"
        )

    def cloud_callback(self, msg):
        fields = _field_map(msg)
        if not all(name in fields for name in ("x", "y", "z")) or msg.point_step == 0:
            return

        rgb_field = fields.get("rgb") or fields.get("rgba")
        point_count = msg.width * msg.height
        if point_count == 0:
            return

        self.frame_id = msg.header.frame_id or self.frame_id
        self.last_stamp = msg.header.stamp
        added = 0
        for index in range(point_count):
            offset = index * msg.point_step
            if offset + msg.point_step > len(msg.data):
                break
            x = _read_float(msg, offset + fields["x"].offset)
            y = _read_float(msg, offset + fields["y"].offset)
            z = _read_float(msg, offset + fields["z"].offset)
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue

            if rgb_field is not None:
                r, g, b = _read_rgb(msg, rgb_field, offset)
            else:
                r = g = b = 180

            key = (
                math.floor(x * self.inv_voxel),
                math.floor(y * self.inv_voxel),
                math.floor(z * self.inv_voxel),
            )
            value = self.voxels.get(key)
            if value is None:
                self.voxels[key] = [x, y, z, float(r), float(g), float(b), 1]
                self.order.append(key)
                added += 1
            else:
                value[0] += x
                value[1] += y
                value[2] += z
                value[3] += float(r)
                value[4] += float(g)
                value[5] += float(b)
                value[6] += 1

        while len(self.voxels) > self.max_voxels and self.order:
            old_key = self.order.popleft()
            self.voxels.pop(old_key, None)

        self.processed_frames += 1
        self.processed_points += point_count
        if self.processed_frames % 30 == 0:
            self.get_logger().info(
                f"frames={self.processed_frames} input_points={self.processed_points} "
                f"voxels={len(self.voxels)} last_added={added}"
            )

    def publish_snapshot(self):
        if not self.voxels:
            return
        points = []
        for value in self.voxels.values():
            count = max(1, value[6])
            inv = 1.0 / float(count)
            r = max(0, min(255, round(value[3] * inv)))
            g = max(0, min(255, round(value[4] * inv)))
            b = max(0, min(255, round(value[5] * inv)))
            points.append((value[0] * inv, value[1] * inv, value[2] * inv, _rgb_float(r, g, b)))

        stamp = rclpy.time.Time().to_msg()
        if self.last_stamp is not None:
            stamp = self.last_stamp
        header = Header()
        header.stamp = stamp
        header.frame_id = self.frame_id
        cloud = point_cloud2.create_cloud(
            header=header,
            fields=self.fields,
            points=points,
        )
        self.publisher.publish(cloud)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-topic", default="/fusion/cloud/fused")
    parser.add_argument("--output-topic", default="/model/cloud/accumulated_dense")
    parser.add_argument("--voxel-size", type=float, default=0.02)
    parser.add_argument("--max-voxels", type=int, default=1200000)
    parser.add_argument("--publish-period", type=float, default=1.0)
    args = parser.parse_args()

    rclpy.init()
    node = DenseRgbAccumulator(
        args.input_topic,
        args.output_topic,
        args.voxel_size,
        args.max_voxels,
        args.publish_period,
    )
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
