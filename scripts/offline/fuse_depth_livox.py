#!/usr/bin/env python3
"""Offline fuse an Astra depth NPY frame with a Livox PCD frame.

The defaults match the devices documented in this workspace:

* Orbbec Astra Pro Plus depth: 640x480, uint16 millimeters, valid range 0.6-8 m.
* Livox/MID360 PCD: x/y/z/intensity in a ROS-style lidar frame.

When a matching depth PLY is provided, the script fits the exact camera
intrinsics from the saved NPY/PLY pair. Otherwise it falls back to the documented
Astra Pro Plus FOV.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Iterable

import numpy as np


ASTRA_HFOV_DEG = 58.4
ASTRA_VFOV_DEG = 45.5

# Mainline defaults keep repeatable output names for comparing alignment changes.
MAINLINE_COORDINATE_PROFILE = "camera_optical_to_livox_y_right"
MAINLINE_VOXEL_SIZE = 0.08
DEFAULT_OUTPUT_PREFIX = "data/fused/depth_livox_fused_y_right"
NN_WITHIN_THRESHOLD_M = 0.10

PcdHeader = dict[str, list[str] | str | int]


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    source: str


@dataclass
class FusionStats:
    depth_input_pixels: int
    depth_nonzero_pixels: int
    camera_points_filtered: int
    lidar_points_raw: int
    lidar_points_filtered: int
    fused_points: int
    shared_voxels: int
    lidar_only_voxels: int
    camera_only_voxels: int


@dataclass
class FusionInputs:
    depth_path: Path
    ply_path: Path
    pcd_path: Path
    depth_raw: np.ndarray
    intrinsics: Intrinsics
    camera_optical: np.ndarray
    lidar_raw: np.ndarray
    lidar_filtered: np.ndarray
    pcd_header: PcdHeader


@dataclass
class VoxelAccumulator:
    lidar_sum: np.ndarray
    lidar_count: int
    camera_sum: np.ndarray
    camera_count: int


@dataclass
class FusionRunResult:
    report: dict[str, Any]
    output: str
    icp_enabled: bool
    median_nn_distance_m: float | None
    p90_nn_distance_m: float | None
    within_10cm_percent: float | None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fuse a uint16 depth NPY frame with a Livox PCD frame into a colored PLY."
    )
    parser.add_argument(
        "--depth-npy",
        default="data/pcd/depth_20260510_125751.npy",
        help="Input uint16 depth image saved by numpy.",
    )
    parser.add_argument(
        "--depth-ply",
        default="data/ply/depth_20260510_125751.ply",
        help="Optional matching depth PLY used to fit camera intrinsics.",
    )
    parser.add_argument(
        "--lidar-pcd",
        default="data/pcd/livox_raw_single_frame_20260512_124617.pcd",
        help="Input Livox PCD with x/y/z and optional intensity.",
    )
    parser.add_argument(
        "--output",
        default="data/fused/depth_livox_fused.ply",
        help="Output colored fused PLY.",
    )
    parser.add_argument(
        "--stats-output",
        default="data/fused/depth_livox_fused_stats.json",
        help="Output JSON with resolved parameters and point counts.",
    )
    parser.add_argument(
        "--output-prefix",
        default=DEFAULT_OUTPUT_PREFIX,
        help="Output prefix used by --mainline-batch.",
    )
    parser.add_argument(
        "--mainline-batch",
        action="store_true",
        help=(
            "Generate the fixed mainline outputs: y_right with voxel_size=0.08, "
            "once without ICP and once with local ROI ICP."
        ),
    )
    parser.add_argument("--depth-scale", type=float, default=0.001)
    parser.add_argument("--camera-min-range", type=float, default=0.6)
    parser.add_argument("--camera-max-range", type=float, default=8.0)
    parser.add_argument("--lidar-min-range", type=float, default=0.1)
    parser.add_argument("--lidar-max-range", type=float, default=120.0)
    parser.add_argument(
        "--voxel-size",
        type=float,
        default=0.08,
        help="Fusion voxel size in meters. 0.08 m is forgiving for first-pass offline alignment.",
    )
    parser.add_argument("--camera-voxel-min-points", type=int, default=4)
    parser.add_argument("--lidar-voxel-min-points", type=int, default=1)
    parser.add_argument("--camera-weight", type=float, default=0.20)
    parser.add_argument(
        "--auto-icp",
        action="store_true",
        help="Run a lightweight offline point-to-point ICP after the configured transform.",
    )
    parser.add_argument("--auto-icp-voxel-size", type=float, default=0.12)
    parser.add_argument("--auto-icp-max-correspondence", type=float, default=0.6)
    parser.add_argument("--auto-icp-iterations", type=int, default=40)
    parser.add_argument("--auto-icp-min-correspondences", type=int, default=50)
    parser.add_argument(
        "--icp-roi-margin-m",
        type=float,
        default=1.0,
        help="XYZ margin around the pre-ICP camera point AABB used to crop LiDAR for ICP and NN metrics.",
    )
    parser.add_argument(
        "--coordinate-profile",
        choices=("camera_optical_to_livox_ros", "camera_optical_to_livox_y_right", "identity"),
        default=MAINLINE_COORDINATE_PROFILE,
        help=(
            "camera_optical_to_livox_ros maps camera optical x-right/y-down/z-forward "
            "to lidar x-forward/y-left/z-up. camera_optical_to_livox_y_right maps to "
            "x-forward/y-right/z-up, which matches some raw Livox exports."
        ),
    )
    parser.add_argument("--tx", type=float, default=0.0, help="Extrinsic fine-tune translation x in meters.")
    parser.add_argument("--ty", type=float, default=0.0, help="Extrinsic fine-tune translation y in meters.")
    parser.add_argument("--tz", type=float, default=0.0, help="Extrinsic fine-tune translation z in meters.")
    parser.add_argument("--roll", type=float, default=0.0, help="Extrinsic fine-tune roll in radians.")
    parser.add_argument("--pitch", type=float, default=0.0, help="Extrinsic fine-tune pitch in radians.")
    parser.add_argument("--yaw", type=float, default=0.0, help="Extrinsic fine-tune yaw in radians.")
    parser.add_argument(
        "--hfov-deg",
        type=float,
        default=ASTRA_HFOV_DEG,
        help="Fallback horizontal FOV when no matching PLY is available.",
    )
    parser.add_argument(
        "--vfov-deg",
        type=float,
        default=ASTRA_VFOV_DEG,
        help="Fallback vertical FOV when no matching PLY is available.",
    )
    return parser.parse_args()


def load_ascii_ply_xyz(path: Path) -> np.ndarray:
    lines = path.read_text(encoding="utf-8").splitlines()
    try:
        header_end = lines.index("end_header")
    except ValueError as exc:
        raise ValueError(f"{path} is not an ASCII PLY with end_header") from exc

    vertex_count = None
    for line in lines[:header_end]:
        parts = line.split()
        if len(parts) == 3 and parts[:2] == ["element", "vertex"]:
            vertex_count = int(parts[2])

    xyz = np.loadtxt(lines[header_end + 1 :], dtype=np.float64, usecols=(0, 1, 2))
    xyz = np.atleast_2d(xyz)
    if vertex_count is not None and xyz.shape[0] != vertex_count:
        raise ValueError(f"{path} vertex count mismatch: header={vertex_count}, data={xyz.shape[0]}")
    return xyz


def fit_intrinsics_from_depth_ply(depth_m: np.ndarray, ply_path: Path) -> Intrinsics | None:
    if not ply_path.exists():
        return None

    ply_xyz = load_ascii_ply_xyz(ply_path)

    # The paired depth PLY is expected to store valid depth pixels in image
    # scan order. When that order matches, x/z and y/z give a direct least
    # squares fit for the pinhole intrinsics.
    valid_v, valid_u = np.nonzero(depth_m > 0.0)
    valid_z = depth_m[valid_v, valid_u]
    if ply_xyz.shape[0] != valid_z.shape[0]:
        return None

    z_error = np.max(np.abs(valid_z - ply_xyz[:, 2]))
    if not np.isfinite(z_error) or z_error > 1.0e-4:
        return None

    finite = np.isfinite(ply_xyz).all(axis=1) & (ply_xyz[:, 2] > 0.0)
    if finite.sum() < 100:
        return None

    u_design = np.column_stack([valid_u[finite], np.ones(finite.sum())])
    v_design = np.column_stack([valid_v[finite], np.ones(finite.sum())])
    sx = ply_xyz[finite, 0] / ply_xyz[finite, 2]
    sy = ply_xyz[finite, 1] / ply_xyz[finite, 2]

    ax, bx = np.linalg.lstsq(u_design, sx, rcond=None)[0]
    ay, by = np.linalg.lstsq(v_design, sy, rcond=None)[0]
    if abs(ax) < 1.0e-12 or abs(ay) < 1.0e-12:
        return None

    return Intrinsics(
        fx=float(1.0 / ax),
        fy=float(1.0 / ay),
        cx=float(-bx / ax),
        cy=float(-by / ay),
        source=f"fit_from_{ply_path}",
    )


def intrinsics_from_fov(width: int, height: int, hfov_deg: float, vfov_deg: float) -> Intrinsics:
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    fy = (height / 2.0) / math.tan(math.radians(vfov_deg) / 2.0)
    return Intrinsics(
        fx=fx,
        fy=fy,
        cx=(width - 1.0) / 2.0,
        cy=(height - 1.0) / 2.0,
        source=f"fov_h{hfov_deg:g}_v{vfov_deg:g}",
    )


def depth_to_camera_points(
    depth_m: np.ndarray,
    intrinsics: Intrinsics,
    min_range: float,
    max_range: float,
) -> np.ndarray:
    mask = np.isfinite(depth_m) & (depth_m >= min_range) & (depth_m <= max_range)
    v, u = np.nonzero(mask)
    z = depth_m[v, u]
    x = (u.astype(np.float64) - intrinsics.cx) * z / intrinsics.fx
    y = (v.astype(np.float64) - intrinsics.cy) * z / intrinsics.fy
    return np.column_stack([x, y, z])


def pcd_field_dtype(field_type: str, size: int) -> np.dtype:
    if field_type == "F" and size == 4:
        return np.dtype("<f4")
    if field_type == "F" and size == 8:
        return np.dtype("<f8")
    if field_type == "I" and size == 1:
        return np.dtype("<i1")
    if field_type == "I" and size == 2:
        return np.dtype("<i2")
    if field_type == "I" and size == 4:
        return np.dtype("<i4")
    if field_type == "U" and size == 1:
        return np.dtype("<u1")
    if field_type == "U" and size == 2:
        return np.dtype("<u2")
    if field_type == "U" and size == 4:
        return np.dtype("<u4")
    raise ValueError(f"Unsupported PCD field type/size: {field_type}{size}")


def parse_pcd_header(header_text: str) -> PcdHeader:
    header: PcdHeader = {}
    for line in header_text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        key = parts[0].upper()
        values = parts[1:]
        if key in {"WIDTH", "HEIGHT", "POINTS"}:
            header[key] = int(values[0])
        elif key == "DATA":
            header[key] = values[0].lower()
        else:
            header[key] = values
    return header


def pcd_header_list(header: PcdHeader, key: str) -> list[str]:
    value = header.get(key)
    if isinstance(value, list):
        return value
    if value is None:
        return []
    raise ValueError(f"PCD header {key} must be a list of values")


def pcd_header_int(header: PcdHeader, key: str, default: int = 0) -> int:
    value = header.get(key)
    if isinstance(value, int):
        return value
    if value is None:
        return default
    raise ValueError(f"PCD header {key} must be an integer")


def pcd_header_data_mode(header: PcdHeader) -> str:
    value = header.get("DATA")
    if isinstance(value, str):
        return value
    if value is None:
        return ""
    raise ValueError("PCD header DATA must be a string")


def load_pcd_xyz(path: Path) -> tuple[np.ndarray, np.ndarray | None, PcdHeader]:
    raw = path.read_bytes()
    data_index = raw.find(b"DATA ")
    if data_index < 0:
        raise ValueError(f"{path} has no DATA header")
    payload_index = raw.find(b"\n", data_index)
    if payload_index < 0:
        raise ValueError(f"{path} has no payload after DATA header")

    header_text = raw[: payload_index + 1].decode("ascii", errors="replace")
    header = parse_pcd_header(header_text)
    payload = raw[payload_index + 1 :]

    fields = pcd_header_list(header, "FIELDS")
    sizes = [int(v) for v in pcd_header_list(header, "SIZE")]
    types = pcd_header_list(header, "TYPE")
    count_values = pcd_header_list(header, "COUNT")
    counts = [int(v) for v in count_values] if count_values else [1] * len(fields)
    points = pcd_header_int(header, "POINTS", pcd_header_int(header, "WIDTH"))
    data = pcd_header_data_mode(header)

    if not {"x", "y", "z"}.issubset(fields):
        raise ValueError(f"{path} must contain x/y/z fields")
    if len(fields) != len(sizes) or len(fields) != len(types) or len(fields) != len(counts):
        raise ValueError(f"{path} has inconsistent FIELDS/SIZE/TYPE/COUNT headers")
    if any(count <= 0 for count in counts):
        raise ValueError(f"{path} has non-positive COUNT values")

    # Build a structured dtype from the PCD header so binary PCD files can be
    # loaded without assuming a fixed field order.
    dtype_fields = []
    for field, size, field_type, count in zip(fields, sizes, types, counts):
        dtype = pcd_field_dtype(field_type, size)
        if count == 1:
            dtype_fields.append((field, dtype))
        else:
            dtype_fields.append((field, dtype, (count,)))
    structured_dtype = np.dtype(dtype_fields)

    if data == "binary":
        structured = np.frombuffer(payload, dtype=structured_dtype, count=points)
    elif data == "ascii":
        text = payload.decode("ascii", errors="replace").strip()
        if not text:
            if points == 0:
                return np.empty((0, 3), dtype=np.float64), None, header
            raise ValueError(f"{path} DATA ascii has no point rows")
        table = np.loadtxt(text.splitlines(), dtype=np.float64)
        table = np.atleast_2d(table)
        expected_columns = sum(counts)
        if table.shape[1] != expected_columns:
            raise ValueError(
                f"{path} has {table.shape[1]} data columns, expected {expected_columns}"
            )
        if points and table.shape[0] != points:
            raise ValueError(f"{path} point count mismatch: header={points}, data={table.shape[0]}")
        columns = {}
        start = 0
        for field, count in zip(fields, counts):
            end = start + count
            columns[field] = table[:, start:end]
            start = end
        xyz = np.column_stack([columns["x"][:, 0], columns["y"][:, 0], columns["z"][:, 0]])
        intensity = columns["intensity"][:, 0] if "intensity" in columns else None
        return xyz.astype(np.float64), intensity, header
    else:
        raise ValueError(f"{path} DATA mode '{data}' is not supported")

    xyz = np.column_stack([structured["x"], structured["y"], structured["z"]]).astype(np.float64)
    intensity = structured["intensity"].astype(np.float64) if "intensity" in structured.dtype.names else None
    return xyz, intensity, header


def rotation_matrix_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def coordinate_profile_matrix(name: str) -> np.ndarray:
    if name == "identity":
        return np.eye(3)
    if name == "camera_optical_to_livox_ros":
        return np.array(
            [
                [0.0, 0.0, 1.0],
                [-1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
            ]
        )
    if name == "camera_optical_to_livox_y_right":
        return np.array(
            [
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
            ]
        )
    raise ValueError(f"Unknown coordinate profile: {name}")


def transform_camera_to_lidar(points: np.ndarray, args: argparse.Namespace) -> np.ndarray:
    profile_r = coordinate_profile_matrix(args.coordinate_profile)
    extrinsic_r = rotation_matrix_from_rpy(args.roll, args.pitch, args.yaw)
    translation = np.array([args.tx, args.ty, args.tz], dtype=np.float64)

    # Apply the coarse frame convention first, then the small user-tuned
    # extrinsic rotation/translation.
    rotated = points @ profile_r.T
    return rotated @ extrinsic_r.T + translation


def range_filter(points: np.ndarray, min_range: float, max_range: float) -> np.ndarray:
    distance = np.linalg.norm(points, axis=1)
    mask = np.isfinite(points).all(axis=1) & (distance >= min_range) & (distance <= max_range)
    return points[mask]


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    if points.size == 0:
        return points.reshape(0, 3)
    keys = np.floor(points / voxel_size).astype(np.int64)
    sums: dict[tuple[int, int, int], np.ndarray] = {}
    counts: dict[tuple[int, int, int], int] = {}
    for key_array, point in zip(keys, points):
        key = tuple(int(v) for v in key_array)
        if key in sums:
            sums[key] += point
            counts[key] += 1
        else:
            sums[key] = point.copy()
            counts[key] = 1
    return np.vstack([sums[key] / counts[key] for key in sums])


def estimate_rigid_transform(source: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    source_zero = source - source_center
    target_zero = target - target_center
    covariance = source_zero.T @ target_zero
    u_matrix, _, vt_matrix = np.linalg.svd(covariance)
    rotation = vt_matrix.T @ u_matrix.T
    if np.linalg.det(rotation) < 0.0:
        vt_matrix[-1, :] *= -1.0
        rotation = vt_matrix.T @ u_matrix.T
    translation = target_center - rotation @ source_center
    return rotation, translation


def run_icp(
    source_points: np.ndarray,
    target_points: np.ndarray,
    voxel_size: float,
    max_correspondence: float,
    max_iterations: int,
    min_correspondences: int,
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    if voxel_size <= 0.0:
        raise ValueError("--auto-icp-voxel-size must be positive")
    if max_correspondence <= 0.0:
        raise ValueError("--auto-icp-max-correspondence must be positive")
    if max_iterations <= 0:
        raise ValueError("--auto-icp-iterations must be positive")
    if min_correspondences <= 0:
        raise ValueError("--auto-icp-min-correspondences must be positive")

    try:
        from scipy.spatial import cKDTree
    except ImportError as exc:
        raise RuntimeError("--auto-icp requires scipy") from exc

    source = voxel_downsample(source_points, voxel_size)
    target = voxel_downsample(target_points, voxel_size)
    if source.shape[0] < min_correspondences or target.shape[0] < min_correspondences:
        raise RuntimeError(
            "not enough downsampled points for ICP: "
            f"source={source.shape[0]} target={target.shape[0]}"
        )

    tree = cKDTree(target)
    aligned = source.copy()
    total_rotation = np.eye(3)
    total_translation = np.zeros(3)
    previous_rmse = math.inf
    used_correspondences = 0
    rmse = math.inf

    for iteration in range(max_iterations):
        distances, indices = tree.query(aligned, k=1, workers=-1)
        keep = distances < max_correspondence
        used_correspondences = int(np.count_nonzero(keep))
        if used_correspondences < min_correspondences:
            raise RuntimeError(
                "ICP found too few correspondences: "
                f"{used_correspondences} < {min_correspondences}"
            )

        rotation, translation = estimate_rigid_transform(aligned[keep], target[indices[keep]])
        aligned = aligned @ rotation.T + translation
        total_rotation = rotation @ total_rotation
        total_translation = rotation @ total_translation + translation

        rmse = float(np.sqrt(np.mean(distances[keep] ** 2)))
        if abs(previous_rmse - rmse) < 1.0e-5:
            break
        previous_rmse = rmse

    report = {
        "enabled": True,
        "source_downsampled_points": int(source.shape[0]),
        "target_downsampled_points": int(target.shape[0]),
        "used_correspondences": used_correspondences,
        "rmse_m": rmse,
        "iterations": iteration + 1,
        "voxel_size": voxel_size,
        "max_correspondence": max_correspondence,
        "rotation_matrix": total_rotation.tolist(),
        "translation_xyz_m": total_translation.tolist(),
    }
    return total_rotation, total_translation, report


def voxel_fuse(
    lidar_points: np.ndarray,
    camera_points: np.ndarray,
    voxel_size: float,
    lidar_min_points: int,
    camera_min_points: int,
    camera_weight: float,
) -> tuple[np.ndarray, np.ndarray, FusionStats]:
    if voxel_size <= 0.0:
        raise ValueError("voxel_size must be positive")
    if camera_weight < 0.0:
        raise ValueError("camera_weight must be non-negative")

    voxels: dict[tuple[int, int, int], VoxelAccumulator] = {}

    def add_points(points: np.ndarray, source: str) -> None:
        keys = np.floor(points / voxel_size).astype(np.int64)
        for key_array, point in zip(keys, points):
            key = tuple(int(v) for v in key_array)
            if key not in voxels:
                # Per-voxel payload: lidar sum/count followed by camera sum/count.
                voxels[key] = VoxelAccumulator(
                    lidar_sum=np.zeros(3, dtype=np.float64),
                    lidar_count=0,
                    camera_sum=np.zeros(3, dtype=np.float64),
                    camera_count=0,
                )
            entry = voxels[key]
            if source == "lidar":
                entry.lidar_sum += point
                entry.lidar_count += 1
            else:
                entry.camera_sum += point
                entry.camera_count += 1

    add_points(lidar_points, "lidar")
    add_points(camera_points, "camera")

    fused_points = []
    colors = []
    shared = 0
    lidar_only = 0
    camera_only = 0

    for entry in voxels.values():
        has_lidar = entry.lidar_count >= lidar_min_points
        has_camera = entry.camera_count >= camera_min_points
        if not has_lidar and not has_camera:
            continue

        if has_lidar and has_camera:
            weight_sum = entry.lidar_count + camera_weight * entry.camera_count
            centroid = (entry.lidar_sum + camera_weight * entry.camera_sum) / weight_sum
            color = (60, 210, 110)
            shared += 1
        elif has_lidar:
            centroid = entry.lidar_sum / entry.lidar_count
            color = (245, 145, 45)
            lidar_only += 1
        else:
            centroid = entry.camera_sum / entry.camera_count
            color = (70, 135, 255)
            camera_only += 1

        fused_points.append(centroid)
        colors.append(color)

    if fused_points:
        fused_array = np.vstack(fused_points)
        color_array = np.asarray(colors, dtype=np.uint8)
    else:
        fused_array = np.empty((0, 3), dtype=np.float64)
        color_array = np.empty((0, 3), dtype=np.uint8)

    stats = FusionStats(
        depth_input_pixels=0,
        depth_nonzero_pixels=0,
        camera_points_filtered=camera_points.shape[0],
        lidar_points_raw=0,
        lidar_points_filtered=lidar_points.shape[0],
        fused_points=fused_array.shape[0],
        shared_voxels=shared,
        lidar_only_voxels=lidar_only,
        camera_only_voxels=camera_only,
    )
    return fused_array, color_array, stats


def write_ply(path: Path, points: np.ndarray, colors: np.ndarray, comments: Iterable[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as out:
        out.write("ply\n")
        out.write("format ascii 1.0\n")
        for comment in comments:
            out.write(f"comment {comment}\n")
        out.write(f"element vertex {points.shape[0]}\n")
        out.write("property float x\n")
        out.write("property float y\n")
        out.write("property float z\n")
        out.write("property uchar red\n")
        out.write("property uchar green\n")
        out.write("property uchar blue\n")
        out.write("end_header\n")
        for point, color in zip(points, colors):
            out.write(
                f"{point[0]:.6f} {point[1]:.6f} {point[2]:.6f} "
                f"{int(color[0])} {int(color[1])} {int(color[2])}\n"
            )


def bounds(points: np.ndarray) -> dict[str, list[float]]:
    if points.size == 0:
        return {"min": [], "max": []}
    return {
        "min": [float(v) for v in points.min(axis=0)],
        "max": [float(v) for v in points.max(axis=0)],
    }


def crop_lidar_to_camera_roi(
    lidar_points: np.ndarray,
    camera_points_pre_icp: np.ndarray,
    margin_m: float,
) -> tuple[np.ndarray, dict[str, Any]]:
    if margin_m < 0.0:
        raise ValueError("--icp-roi-margin-m must be non-negative")

    if camera_points_pre_icp.size == 0:
        report = {
            "source": "camera_pre_icp_aabb",
            "margin_m": margin_m,
            "camera_pre_icp_bounds": bounds(camera_points_pre_icp),
            "crop_bounds": {"min": [], "max": []},
            "lidar_points_before_crop": int(lidar_points.shape[0]),
            "lidar_roi_points": 0,
        }
        return lidar_points.reshape(0, 3), report

    crop_min = camera_points_pre_icp.min(axis=0) - margin_m
    crop_max = camera_points_pre_icp.max(axis=0) + margin_m
    finite = np.isfinite(lidar_points).all(axis=1)
    inside = np.all((lidar_points >= crop_min) & (lidar_points <= crop_max), axis=1)
    lidar_roi = lidar_points[finite & inside]
    report = {
        "source": "camera_pre_icp_aabb",
        "margin_m": margin_m,
        "camera_pre_icp_bounds": bounds(camera_points_pre_icp),
        "crop_bounds": {
            "min": [float(v) for v in crop_min],
            "max": [float(v) for v in crop_max],
        },
        "lidar_points_before_crop": int(lidar_points.shape[0]),
        "lidar_roi_points": int(lidar_roi.shape[0]),
    }
    return lidar_roi, report


def nearest_neighbor_metrics(
    source_points: np.ndarray,
    target_points: np.ndarray,
    threshold_m: float = NN_WITHIN_THRESHOLD_M,
) -> dict[str, Any]:
    report = {
        "median_nn_distance_m": None,
        "p90_nn_distance_m": None,
        "within_10cm_percent": None,
        "within_threshold_m": threshold_m,
        "source_points": int(source_points.shape[0]),
        "target_points": int(target_points.shape[0]),
        "target": "local_lidar_roi",
    }
    if source_points.size == 0 or target_points.size == 0:
        return report

    try:
        from scipy.spatial import cKDTree
    except ImportError as exc:
        raise RuntimeError("nearest-neighbor metrics require scipy") from exc

    tree = cKDTree(target_points)
    distances, _ = tree.query(source_points, k=1, workers=-1)
    within = np.count_nonzero(distances <= threshold_m)
    report.update(
        {
            "median_nn_distance_m": float(np.median(distances)),
            "p90_nn_distance_m": float(np.percentile(distances, 90.0)),
            "within_10cm_percent": float(100.0 * within / distances.shape[0]),
        }
    )
    return report


def load_fusion_inputs(args: argparse.Namespace) -> FusionInputs:
    depth_path = Path(args.depth_npy)
    ply_path = Path(args.depth_ply)
    pcd_path = Path(args.lidar_pcd)

    depth_raw = np.load(depth_path)
    if depth_raw.ndim != 2:
        raise ValueError(f"{depth_path} must be a 2D depth image; got shape {depth_raw.shape}")

    # Keep the original integer image for statistics, but do all geometry in meters.
    depth_m = depth_raw.astype(np.float64) * args.depth_scale

    intrinsics = fit_intrinsics_from_depth_ply(depth_m, ply_path)
    if intrinsics is None:
        height, width = depth_m.shape
        intrinsics = intrinsics_from_fov(width, height, args.hfov_deg, args.vfov_deg)

    camera_optical = depth_to_camera_points(
        depth_m,
        intrinsics,
        min_range=args.camera_min_range,
        max_range=args.camera_max_range,
    )

    lidar_raw, intensity, pcd_header = load_pcd_xyz(pcd_path)
    del intensity
    lidar_filtered = range_filter(lidar_raw, args.lidar_min_range, args.lidar_max_range)

    return FusionInputs(
        depth_path=depth_path,
        ply_path=ply_path,
        pcd_path=pcd_path,
        depth_raw=depth_raw,
        intrinsics=intrinsics,
        camera_optical=camera_optical,
        lidar_raw=lidar_raw,
        lidar_filtered=lidar_filtered,
        pcd_header=pcd_header,
    )


def run_fusion(args: argparse.Namespace, inputs: FusionInputs) -> FusionRunResult:
    output_path = Path(args.output)
    stats_path = Path(args.stats_output)
    camera_lidar_frame = transform_camera_to_lidar(inputs.camera_optical, args)

    # ICP and nearest-neighbor metrics are evaluated against the local LiDAR ROI
    # around the transformed camera cloud, not the entire long-range scan.
    lidar_roi, roi_report = crop_lidar_to_camera_roi(
        inputs.lidar_filtered,
        camera_lidar_frame,
        margin_m=args.icp_roi_margin_m,
    )

    icp_report: dict[str, Any] = {"enabled": False}
    if args.auto_icp:
        icp_rotation, icp_translation, icp_report = run_icp(
            camera_lidar_frame,
            lidar_roi,
            voxel_size=args.auto_icp_voxel_size,
            max_correspondence=args.auto_icp_max_correspondence,
            max_iterations=args.auto_icp_iterations,
            min_correspondences=args.auto_icp_min_correspondences,
        )
        camera_lidar_frame = camera_lidar_frame @ icp_rotation.T + icp_translation

    nn_report = nearest_neighbor_metrics(camera_lidar_frame, lidar_roi)

    fused, colors, fusion_stats = voxel_fuse(
        inputs.lidar_filtered,
        camera_lidar_frame,
        voxel_size=args.voxel_size,
        lidar_min_points=args.lidar_voxel_min_points,
        camera_min_points=args.camera_voxel_min_points,
        camera_weight=args.camera_weight,
    )
    fusion_stats.depth_input_pixels = int(inputs.depth_raw.size)
    fusion_stats.depth_nonzero_pixels = int(np.count_nonzero(inputs.depth_raw))
    fusion_stats.lidar_points_raw = int(inputs.lidar_raw.shape[0])

    comments = [
        "colors: orange=lidar_only, blue=camera_only, green=shared_voxel",
        f"depth_npy={inputs.depth_path}",
        f"lidar_pcd={inputs.pcd_path}",
        f"intrinsics={inputs.intrinsics.source}",
        f"coordinate_profile={args.coordinate_profile}",
        f"voxel_size_m={args.voxel_size}",
    ]
    write_ply(output_path, fused, colors, comments)

    report = {
        "inputs": {
            "depth_npy": str(inputs.depth_path),
            "depth_ply": str(inputs.ply_path) if inputs.ply_path.exists() else None,
            "lidar_pcd": str(inputs.pcd_path),
        },
        "outputs": {
            "fused_ply": str(output_path),
            "stats_json": str(stats_path),
        },
        "intrinsics": asdict(inputs.intrinsics),
        "filters": {
            "depth_scale": args.depth_scale,
            "camera_min_range": args.camera_min_range,
            "camera_max_range": args.camera_max_range,
            "lidar_min_range": args.lidar_min_range,
            "lidar_max_range": args.lidar_max_range,
        },
        "transform": {
            "coordinate_profile": args.coordinate_profile,
            "translation_xyz_m": [args.tx, args.ty, args.tz],
            "rpy_rad": [args.roll, args.pitch, args.yaw],
            "auto_icp": icp_report,
        },
        "icp_roi": roi_report,
        "nearest_neighbor": nn_report,
        "fusion": {
            "voxel_size": args.voxel_size,
            "camera_voxel_min_points": args.camera_voxel_min_points,
            "lidar_voxel_min_points": args.lidar_voxel_min_points,
            "camera_weight": args.camera_weight,
        },
        "pcd_header": inputs.pcd_header,
        "stats": asdict(fusion_stats),
        "bounds": {
            "camera_lidar_frame": bounds(camera_lidar_frame),
            "lidar_filtered": bounds(inputs.lidar_filtered),
            "lidar_roi": bounds(lidar_roi),
            "fused": bounds(fused),
        },
    }
    stats_path.parent.mkdir(parents=True, exist_ok=True)
    stats_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print(f"wrote {output_path} ({fused.shape[0]} fused voxels)")
    print(f"wrote {stats_path}")
    print(
        "voxels "
        f"shared={fusion_stats.shared_voxels} "
        f"lidar_only={fusion_stats.lidar_only_voxels} "
        f"camera_only={fusion_stats.camera_only_voxels}"
    )
    print(
        "intrinsics "
        f"fx={inputs.intrinsics.fx:.6f} fy={inputs.intrinsics.fy:.6f} "
        f"cx={inputs.intrinsics.cx:.6f} cy={inputs.intrinsics.cy:.6f} "
        f"source={inputs.intrinsics.source}"
    )
    print(
        "nn "
        f"median={nn_report['median_nn_distance_m']} "
        f"p90={nn_report['p90_nn_distance_m']} "
        f"within_10cm={nn_report['within_10cm_percent']} "
        f"target_roi_points={nn_report['target_points']}"
    )
    return FusionRunResult(
        report=report,
        output=str(output_path),
        icp_enabled=bool(icp_report["enabled"]),
        median_nn_distance_m=nn_report["median_nn_distance_m"],
        p90_nn_distance_m=nn_report["p90_nn_distance_m"],
        within_10cm_percent=nn_report["within_10cm_percent"],
    )


def batch_path(prefix: Path, suffix: str) -> Path:
    return prefix.parent / f"{prefix.name}{suffix}"


def mainline_batch_args(args: argparse.Namespace, auto_icp: bool) -> argparse.Namespace:
    run_args = argparse.Namespace(**vars(args))
    output_prefix = Path(args.output_prefix)
    run_args.coordinate_profile = MAINLINE_COORDINATE_PROFILE
    run_args.voxel_size = MAINLINE_VOXEL_SIZE
    run_args.auto_icp = auto_icp
    if auto_icp:
        run_args.output = str(batch_path(output_prefix, "_icp.ply"))
        run_args.stats_output = str(batch_path(output_prefix, "_icp_stats.json"))
    else:
        run_args.output = str(batch_path(output_prefix, ".ply"))
        run_args.stats_output = str(batch_path(output_prefix, "_stats.json"))
    return run_args


def run_mainline_batch(args: argparse.Namespace, inputs: FusionInputs) -> None:
    results: list[FusionRunResult] = []
    for auto_icp in (False, True):
        print(f"mainline batch ICP={auto_icp}")
        results.append(run_fusion(mainline_batch_args(args, auto_icp), inputs))

    print("mainline batch summary")
    for result in results:
        print(
            f"ICP={result.icp_enabled} output={result.output} "
            f"median_nn={result.median_nn_distance_m} "
            f"p90_nn={result.p90_nn_distance_m} "
            f"within_10cm={result.within_10cm_percent}"
        )


def main() -> None:
    args = parse_args()
    inputs = load_fusion_inputs(args)
    if args.mainline_batch:
        run_mainline_batch(args, inputs)
    else:
        run_fusion(args, inputs)


if __name__ == "__main__":
    main()
