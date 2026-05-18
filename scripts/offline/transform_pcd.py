#!/usr/bin/env python3
"""Apply a rigid transform to an ASCII PCD file."""

from __future__ import annotations

import argparse
import math
from pathlib import Path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Rotate/translate an ASCII PCD file.")
    parser.add_argument("--input", required=True, help="Input PCD path.")
    parser.add_argument("--output", default="", help="Output PCD path.")
    parser.add_argument("--roll", type=float, default=0.0, help="Roll in degrees.")
    parser.add_argument("--pitch", type=float, default=0.0, help="Pitch in degrees.")
    parser.add_argument("--yaw", type=float, default=0.0, help="Yaw in degrees.")
    parser.add_argument("--tx", type=float, default=0.0, help="X translation in meters.")
    parser.add_argument("--ty", type=float, default=0.0, help="Y translation in meters.")
    parser.add_argument("--tz", type=float, default=0.0, help="Z translation in meters.")
    return parser.parse_args()


def rotation_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[tuple[float, ...], ...]:
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    yaw = math.radians(yaw_deg)
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    return (
        (cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy),
        (cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy),
        (-sp, sr * cp, cr * cp),
    )


def transform_point(
    x: float,
    y: float,
    z: float,
    rotation: tuple[tuple[float, ...], ...],
    translation: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        rotation[0][0] * x + rotation[0][1] * y + rotation[0][2] * z + translation[0],
        rotation[1][0] * x + rotation[1][1] * y + rotation[1][2] * z + translation[1],
        rotation[2][0] * x + rotation[2][1] * y + rotation[2][2] * z + translation[2],
    )


def header_value(lines: list[str], key: str) -> list[str]:
    prefix = f"{key} "
    for line in lines:
        if line.startswith(prefix):
            return line[len(prefix) :].split()
    raise ValueError(f"PCD header missing {key}")


def field_column_indices(fields: list[str], counts: list[int]) -> dict[str, int]:
    indices: dict[str, int] = {}
    offset = 0
    for field, count in zip(fields, counts):
        # PCD COUNT values flatten multi-value fields into adjacent columns;
        # only scalar fields get direct column names here.
        if count == 1:
            indices[field] = offset
        offset += count
    return indices


def transform_pcd(args: argparse.Namespace) -> int:
    input_path = Path(args.input)
    output_path = Path(args.output) if args.output else input_path.with_name(f"{input_path.stem}_transformed.pcd")
    lines = input_path.read_text(encoding="utf-8").splitlines()
    data_index = next((i for i, line in enumerate(lines) if line.startswith("DATA ")), -1)
    if data_index < 0:
        raise ValueError("PCD header missing DATA")
    if lines[data_index].strip().lower() != "data ascii":
        raise ValueError("only ASCII PCD is supported")

    fields = header_value(lines[:data_index], "FIELDS")
    count_values = header_value(lines[:data_index], "COUNT") if any(
        line.startswith("COUNT ") for line in lines[:data_index]
    ) else ["1"] * len(fields)
    if len(count_values) != len(fields):
        raise ValueError("PCD COUNT length does not match FIELDS length")
    counts = [int(value) for value in count_values]
    if any(count <= 0 for count in counts):
        raise ValueError("PCD COUNT values must be positive")
    indices = field_column_indices(fields, counts)
    for field in ("x", "y", "z"):
        if field not in indices:
            raise ValueError(f"PCD field '{field}' is missing or has COUNT != 1")

    rotation = rotation_matrix(args.roll, args.pitch, args.yaw)
    translation = (args.tx, args.ty, args.tz)
    output_lines = list(lines[: data_index + 1])
    transformed_count = 0
    expected_columns = sum(counts)
    for line in lines[data_index + 1 :]:
        if not line.strip():
            output_lines.append(line)
            continue
        values = line.split()
        if len(values) != expected_columns:
            raise ValueError(
                f"PCD data row has {len(values)} columns, expected {expected_columns}: {line}"
            )
        x = float(values[indices["x"]])
        y = float(values[indices["y"]])
        z = float(values[indices["z"]])
        x2, y2, z2 = transform_point(x, y, z, rotation, translation)
        values[indices["x"]] = f"{x2:.9g}"
        values[indices["y"]] = f"{y2:.9g}"
        values[indices["z"]] = f"{z2:.9g}"
        output_lines.append(" ".join(values))
        transformed_count += 1

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(output_lines) + "\n", encoding="utf-8")
    return transformed_count


def main() -> int:
    args = parse_args()
    count = transform_pcd(args)
    output = args.output or str(Path(args.input).with_name(f"{Path(args.input).stem}_transformed.pcd"))
    print(
        f"saved {count} transformed points to {output} "
        f"(roll={args.roll}, pitch={args.pitch}, yaw={args.yaw}, "
        f"t=[{args.tx}, {args.ty}, {args.tz}])"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
