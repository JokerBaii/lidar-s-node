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
        livox_config_path = LaunchConfiguration("livox_config_path").perform(context)
        livox_config_file = LaunchConfiguration("livox_config_file").perform(context)
        if not livox_config_path:
            livox_config_path = str(
                Path(get_package_share_directory("livox_ros_driver2")) / "config"
            )
        livox_user_config_path = str(Path(livox_config_path) / livox_config_file)

        actions.append(
            Node(
                package="livox_ros_driver2",
                executable="livox_ros_driver2_node",
                name="livox_lidar_publisher",
                output="screen",
                parameters=[
                    {"xfer_format": 1},
                    {"multi_topic": 0},
                    {"data_src": 0},
                    {
                        "publish_freq": float(
                            LaunchConfiguration("livox_publish_freq").perform(context)
                        )
                    },
                    {"output_data_type": 0},
                    {"frame_id": LaunchConfiguration("livox_frame_id").perform(context)},
                    {"lvx_file_path": LaunchConfiguration("livox_lvx_file_path").perform(context)},
                    {"user_config_path": livox_user_config_path},
                    {
                        "cmdline_input_bd_code": LaunchConfiguration(
                            "livox_broadcast_code"
                        ).perform(context)
                    },
                    {"use_sim_time": use_sim_time.lower() in ("true", "1", "yes")},
                ],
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
                description="When true, start Livox ROS Driver 2 before FAST-LIO2.",
            ),
            DeclareLaunchArgument(
                "livox_config_path",
                default_value="",
                description="Directory containing the Livox MID360 json config.",
            ),
            DeclareLaunchArgument(
                "livox_config_file",
                default_value="MID360_config.json",
                description="Livox MID360 json config file name.",
            ),
            DeclareLaunchArgument(
                "livox_publish_freq",
                default_value="10.0",
                description="Livox point cloud publish frequency.",
            ),
            DeclareLaunchArgument(
                "livox_frame_id",
                default_value="livox_frame",
                description="Frame id used by Livox ROS Driver 2.",
            ),
            DeclareLaunchArgument(
                "livox_lvx_file_path",
                default_value="/home/livox/livox_test.lvx",
                description="LVX file path used only when the driver reads lvx files.",
            ),
            DeclareLaunchArgument(
                "livox_broadcast_code",
                default_value="livox0000000001",
                description="MID360 broadcast code used by Livox ROS Driver 2.",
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
