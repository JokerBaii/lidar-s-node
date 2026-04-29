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
    cloud_fusion_launch = (
        Path(get_package_share_directory("cloud_fusion_pkg"))
        / "launch"
        / "cloud_fusion.launch.py"
    )
    system_manager_launch = (
        Path(get_package_share_directory("system_manager_pkg"))
        / "launch"
        / "system_manager.launch.py"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_livox", default_value="false"),
            DeclareLaunchArgument("launch_fastlio", default_value="false"),
            DeclareLaunchArgument("livox_config_path", default_value=""),
            DeclareLaunchArgument("livox_config_file", default_value="MID360_config.json"),
            DeclareLaunchArgument("fastlio_config_file", default_value="mid360.yaml"),
            DeclareLaunchArgument("fastlio_rviz", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(cloud_processing_launch)),
                launch_arguments={
                    "launch_livox": LaunchConfiguration("launch_livox"),
                    "launch_fastlio": LaunchConfiguration("launch_fastlio"),
                    "livox_config_path": LaunchConfiguration("livox_config_path"),
                    "livox_config_file": LaunchConfiguration("livox_config_file"),
                    "fastlio_config_file": LaunchConfiguration("fastlio_config_file"),
                    "fastlio_rviz": LaunchConfiguration("fastlio_rviz"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(cloud_fusion_launch)),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(system_manager_launch)),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
