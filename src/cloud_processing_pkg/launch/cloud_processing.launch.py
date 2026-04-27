from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    params_file = LaunchConfiguration("params_file").perform(context)
    launch_livox = LaunchConfiguration("launch_livox").perform(context).lower()
    launch_fastlio = LaunchConfiguration("launch_fastlio").perform(context).lower()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)

    actions = []

    if launch_livox in ("true", "1", "yes"):
        livox_package = LaunchConfiguration("livox_package").perform(context)
        livox_launch_file = LaunchConfiguration("livox_launch_file").perform(context)

        livox_share = Path(get_package_share_directory(livox_package))
        livox_launch_path = livox_share / "launch" / livox_launch_file
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(livox_launch_path)),
            )
        )

    if launch_fastlio in ("true", "1", "yes"):
        fastlio_package = LaunchConfiguration("fastlio_package").perform(context)
        fastlio_launch_file = LaunchConfiguration("fastlio_launch_file").perform(context)
        fastlio_config_path = LaunchConfiguration("fastlio_config_path").perform(context)
        fastlio_config_file = LaunchConfiguration("fastlio_config_file").perform(context)
        fastlio_rviz = LaunchConfiguration("fastlio_rviz").perform(context)

        fastlio_share = Path(get_package_share_directory(fastlio_package))
        fastlio_launch_path = fastlio_share / "launch" / fastlio_launch_file
        launch_arguments = {
            "use_sim_time": use_sim_time,
            "rviz": fastlio_rviz,
        }
        if fastlio_config_path:
            launch_arguments["config_path"] = fastlio_config_path
        if fastlio_config_file:
            launch_arguments["config_file"] = fastlio_config_file

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(fastlio_launch_path)),
                launch_arguments=launch_arguments.items(),
            ),
        )

    actions.append(
        Node(
            package="cloud_processing_pkg",
            executable="fast_lio_bridge_node",
            name="fast_lio_bridge_node",
            output="screen",
            parameters=[
                params_file,
                {"use_sim_time": use_sim_time.lower() in ("true", "1", "yes")},
            ],
        )
    )

    return actions


def generate_launch_description():
    default_params_file = (
        Path(get_package_share_directory("cloud_processing_pkg"))
        / "config"
        / "fastlio_bridge_params.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=str(default_params_file),
                description="Parameter file for the FAST-LIO2 bridge node.",
            ),
            DeclareLaunchArgument(
                "launch_fastlio",
                default_value="false",
                description="When true, include FAST-LIO2 mapping.launch.py.",
            ),
            DeclareLaunchArgument(
                "launch_livox",
                default_value="false",
                description="When true, include Livox ROS Driver 2 launch file before FAST-LIO2.",
            ),
            DeclareLaunchArgument(
                "livox_package",
                default_value="livox_ros_driver2",
                description="Livox ROS Driver 2 package name.",
            ),
            DeclareLaunchArgument(
                "livox_launch_file",
                default_value="msg_MID360_launch.py",
                description="Launch file inside the Livox driver package launch directory.",
            ),
            DeclareLaunchArgument(
                "fastlio_package",
                default_value="fast_lio",
                description="FAST-LIO2 ROS 2 package name.",
            ),
            DeclareLaunchArgument(
                "fastlio_launch_file",
                default_value="mapping.launch.py",
                description="Launch file inside the external FAST-LIO2 package launch directory.",
            ),
            DeclareLaunchArgument(
                "fastlio_config_path",
                default_value="",
                description="Optional FAST-LIO2 config directory passed as config_path.",
            ),
            DeclareLaunchArgument(
                "fastlio_config_file",
                default_value="mid360.yaml",
                description="FAST-LIO2 yaml file name inside config_path.",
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
            OpaqueFunction(function=_launch_setup),
        ]
    )
