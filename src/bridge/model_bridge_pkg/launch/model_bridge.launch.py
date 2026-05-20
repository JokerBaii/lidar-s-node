from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params_file = (
        Path(get_package_share_directory("model_bridge_pkg"))
        / "config"
        / "bridge_params.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=str(default_params_file),
                description="Parameter file for model_bridge_node.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(
                package="model_bridge_pkg",
                executable="model_bridge_node",
                name="model_bridge_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
        ]
    )
