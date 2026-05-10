from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    cloud_processing_launch = (
        Path(get_package_share_directory("cloud_processing_pkg"))
        / "launch"
        / "cloud_processing.launch.py"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "livox_config_path",
                default_value="",
                description=(
                    "Directory containing MID360_config.json. "
                    "Empty uses livox_ros_driver2/share/config."
                ),
            ),
            DeclareLaunchArgument(
                "livox_config_file",
                default_value="MID360_config.json",
                description="Livox MID360 json config file name.",
            ),
            DeclareLaunchArgument(
                "fastlio_config_file",
                default_value="mid360.yaml",
                description="FAST-LIO2 MID360 yaml config file.",
            ),
            DeclareLaunchArgument(
                "fastlio_rviz",
                default_value="false",
                description="Start FAST-LIO2 RViz.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation time.",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(cloud_processing_launch)),
                launch_arguments={
                    "launch_livox": "true",
                    "launch_fastlio": "true",
                    "livox_config_path": LaunchConfiguration("livox_config_path"),
                    "livox_config_file": LaunchConfiguration("livox_config_file"),
                    "fastlio_config_file": LaunchConfiguration("fastlio_config_file"),
                    "fastlio_rviz": LaunchConfiguration("fastlio_rviz"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
