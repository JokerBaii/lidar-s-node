from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    default_params_file = (
        Path(get_package_share_directory("depth_camera_pkg"))
        / "config"
        / "camera_params.yaml"
    )
    default_calibration_file = (
        Path(get_package_share_directory("mapping_runtime_pkg"))
        / "config"
        / "calibration.yaml"
    )
    depth_camera_launch = (
        Path(get_package_share_directory("depth_camera_pkg"))
        / "launch"
        / "depth_camera.launch.py"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=str(default_params_file),
                description="Parameter file for depth_camera_pkg.",
            ),
            DeclareLaunchArgument(
                "calibration_file",
                default_value=str(default_calibration_file),
                description="Runtime calibration template for depth camera TFs.",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(depth_camera_launch)),
                launch_arguments={
                    "params_file": LaunchConfiguration("params_file"),
                    "calibration_file": LaunchConfiguration("calibration_file"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
