from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params_file = (
        Path(get_package_share_directory("system_manager_pkg"))
        / "config"
        / "system_params.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=str(default_params_file),
                description="Parameter file for system_manager_node.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            Node(
                package="system_manager_pkg",
                executable="system_manager_node",
                name="system_manager_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")},
                ],
            ),
        ]
    )
