from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
            DeclareLaunchArgument("publish_static_tf", default_value="true"),
            DeclareLaunchArgument("camera_parent_frame", default_value="base_link"),
            DeclareLaunchArgument("camera_child_frame", default_value="camera_depth_frame"),
            DeclareLaunchArgument("camera_x", default_value="0.0"),
            DeclareLaunchArgument("camera_y", default_value="0.0"),
            DeclareLaunchArgument("camera_z", default_value="0.0"),
            DeclareLaunchArgument("camera_roll", default_value="0.0"),
            DeclareLaunchArgument("camera_pitch", default_value="0.0"),
            DeclareLaunchArgument("camera_yaw", default_value="0.0"),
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
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="camera_static_tf",
                output="screen",
                condition=IfCondition(LaunchConfiguration("publish_static_tf")),
                arguments=[
                    "--x",
                    LaunchConfiguration("camera_x"),
                    "--y",
                    LaunchConfiguration("camera_y"),
                    "--z",
                    LaunchConfiguration("camera_z"),
                    "--roll",
                    LaunchConfiguration("camera_roll"),
                    "--pitch",
                    LaunchConfiguration("camera_pitch"),
                    "--yaw",
                    LaunchConfiguration("camera_yaw"),
                    "--frame-id",
                    LaunchConfiguration("camera_parent_frame"),
                    "--child-frame-id",
                    LaunchConfiguration("camera_child_frame"),
                ],
            ),
        ]
    )
