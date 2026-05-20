from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    depth_camera_launch = (
        Path(get_package_share_directory("depth_camera_pkg"))
        / "launch"
        / "depth_camera.launch.py"
    )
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
            DeclareLaunchArgument("launch_depth_camera", default_value="true"),
            DeclareLaunchArgument("launch_livox", default_value="false"),
            DeclareLaunchArgument("launch_fastlivo", default_value="false"),
            DeclareLaunchArgument("fastlivo_params_file", default_value=""),
            DeclareLaunchArgument("fastlivo_camera_params_file", default_value=""),
            DeclareLaunchArgument("fastlivo_use_rviz", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("publish_camera_static_tf", default_value="true"),
            DeclareLaunchArgument("camera_parent_frame", default_value="base_link"),
            DeclareLaunchArgument("camera_child_frame", default_value="camera_depth_frame"),
            DeclareLaunchArgument("camera_x", default_value="0.0"),
            DeclareLaunchArgument("camera_y", default_value="0.0"),
            DeclareLaunchArgument("camera_z", default_value="0.0"),
            DeclareLaunchArgument("camera_roll", default_value="0.0"),
            DeclareLaunchArgument("camera_pitch", default_value="0.0"),
            DeclareLaunchArgument("camera_yaw", default_value="0.0"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(depth_camera_launch)),
                condition=IfCondition(LaunchConfiguration("launch_depth_camera")),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "publish_static_tf": LaunchConfiguration("publish_camera_static_tf"),
                    "camera_parent_frame": LaunchConfiguration("camera_parent_frame"),
                    "camera_child_frame": LaunchConfiguration("camera_child_frame"),
                    "camera_x": LaunchConfiguration("camera_x"),
                    "camera_y": LaunchConfiguration("camera_y"),
                    "camera_z": LaunchConfiguration("camera_z"),
                    "camera_roll": LaunchConfiguration("camera_roll"),
                    "camera_pitch": LaunchConfiguration("camera_pitch"),
                    "camera_yaw": LaunchConfiguration("camera_yaw"),
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(cloud_processing_launch)),
                launch_arguments={
                    "launch_livox": LaunchConfiguration("launch_livox"),
                    "launch_fastlivo": LaunchConfiguration("launch_fastlivo"),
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
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
