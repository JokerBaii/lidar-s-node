from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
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
    model_bridge_launch = (
        Path(get_package_share_directory("model_bridge_pkg"))
        / "launch"
        / "model_bridge.launch.py"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_livox", default_value="false"),
            DeclareLaunchArgument("launch_fastlivo", default_value="false"),
            DeclareLaunchArgument("launch_model_bridge", default_value="true"),
            DeclareLaunchArgument("livox_config_path", default_value=""),
            DeclareLaunchArgument("livox_config_file", default_value="MID360_config.json"),
            DeclareLaunchArgument("fastlivo_params_file", default_value=""),
            DeclareLaunchArgument("fastlivo_camera_params_file", default_value=""),
            DeclareLaunchArgument("fastlivo_use_rviz", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(cloud_processing_launch)),
                launch_arguments={
                    "launch_livox": LaunchConfiguration("launch_livox"),
                    "launch_fastlivo": LaunchConfiguration("launch_fastlivo"),
                    "livox_config_path": LaunchConfiguration("livox_config_path"),
                    "livox_config_file": LaunchConfiguration("livox_config_file"),
                    "fastlivo_params_file": LaunchConfiguration("fastlivo_params_file"),
                    "fastlivo_camera_params_file": LaunchConfiguration(
                        "fastlivo_camera_params_file"
                    ),
                    "fastlivo_use_rviz": LaunchConfiguration("fastlivo_use_rviz"),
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(model_bridge_launch)),
                condition=IfCondition(LaunchConfiguration("launch_model_bridge")),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
