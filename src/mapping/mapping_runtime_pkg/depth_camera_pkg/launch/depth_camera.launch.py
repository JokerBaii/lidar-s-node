from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _safe_sequence(values, expected_size):
    if not isinstance(values, list) or len(values) != expected_size:
        return None
    return [str(item) for item in values]


def _calibration_nodes(context):
    calibration_file = LaunchConfiguration("calibration_file").perform(context).strip()
    if not calibration_file:
        return [
            LogInfo(
                msg=(
                    "depth_camera.launch.py: calibration_file is empty; "
                    "no static camera TF will be published."
                )
            )
        ]

    path = Path(calibration_file)
    if not path.is_file():
        return [
            LogInfo(
                msg=(
                    "depth_camera.launch.py: calibration file "
                    f"'{calibration_file}' not found; no static camera TF "
                    "will be published."
                )
            )
        ]

    try:
        payload = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError) as exc:
        return [
            LogInfo(
                msg=(
                    "depth_camera.launch.py: failed to read calibration file "
                    f"'{calibration_file}': {exc}"
                )
            )
        ]

    calibration = payload.get("calibration", {})
    actions = []
    published_any = False

    for key, node_name in (
        ("camera_mount", "camera_mount_static_tf"),
        ("depth_to_color", "depth_to_color_static_tf"),
    ):
        section = calibration.get(key, {})
        if not section.get("enabled", False):
            actions.append(
                LogInfo(
                    msg=(
                        "depth_camera.launch.py: calibration "
                        f"'{key}' is disabled; skipping static TF publisher."
                    )
                )
            )
            continue

        translation = _safe_sequence(section.get("translation_m"), 3)
        rotation = _safe_sequence(section.get("rotation_rpy_rad"), 3)
        parent_frame = section.get("parent_frame")
        child_frame = section.get("child_frame")
        if (
            translation is None
            or rotation is None
            or not isinstance(parent_frame, str)
            or not parent_frame
            or not isinstance(child_frame, str)
            or not child_frame
        ):
            actions.append(
                LogInfo(
                    msg=(
                        "depth_camera.launch.py: calibration "
                        f"'{key}' is malformed; skipping static TF publisher."
                    )
                )
            )
            continue

        published_any = True
        actions.append(
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name=node_name,
                output="screen",
                arguments=[
                    "--x",
                    translation[0],
                    "--y",
                    translation[1],
                    "--z",
                    translation[2],
                    "--roll",
                    rotation[0],
                    "--pitch",
                    rotation[1],
                    "--yaw",
                    rotation[2],
                    "--frame-id",
                    parent_frame,
                    "--child-frame-id",
                    child_frame,
                ],
            )
        )

    if not published_any:
        actions.append(
            LogInfo(
                msg=(
                    "depth_camera.launch.py: calibration file "
                    f"'{calibration_file}' did not enable any static TF "
                    "publishers."
                )
            )
        )
    return actions


def generate_launch_description():
    default_params_file = (
        Path(get_package_share_directory("depth_camera_pkg"))
        / "config"
        / "camera_params.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=str(default_params_file),
                description="Parameter file for the depth camera node.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "calibration_file",
                default_value="",
                description=(
                    "Optional runtime calibration template used to publish "
                    "camera static TFs."
                ),
            ),
            Node(
                package="depth_camera_pkg",
                executable="depth_camera_node",
                name="depth_camera",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
            OpaqueFunction(function=_calibration_nodes),
        ]
    )
