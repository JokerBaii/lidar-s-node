from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    launch_livox = LaunchConfiguration("launch_livox").perform(context).lower()
    launch_fastlivo = LaunchConfiguration("launch_fastlivo").perform(context).lower()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    use_sim_time_bool = use_sim_time.lower() in ("true", "1", "yes")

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
                    {
                        "lvx_file_path": LaunchConfiguration(
                            "livox_lvx_file_path"
                        ).perform(context)
                    },
                    {"user_config_path": livox_user_config_path},
                    {
                        "cmdline_input_bd_code": LaunchConfiguration(
                            "livox_broadcast_code"
                        ).perform(context)
                    },
                    {"use_sim_time": use_sim_time_bool},
                ],
            )
        )

    if launch_fastlivo in ("true", "1", "yes"):
        fastlivo_package = LaunchConfiguration("fastlivo_package").perform(context)
        fastlivo_launch_file = LaunchConfiguration("fastlivo_launch_file").perform(context)
        fastlivo_params_file = LaunchConfiguration("fastlivo_params_file").perform(context)
        fastlivo_camera_params_file = LaunchConfiguration(
            "fastlivo_camera_params_file"
        ).perform(context)
        fastlivo_use_rviz = LaunchConfiguration("fastlivo_use_rviz").perform(context)
        fastlivo_use_respawn = LaunchConfiguration("fastlivo_use_respawn").perform(
            context
        )

        fastlivo_share = Path(get_package_share_directory(fastlivo_package))
        fastlivo_launch_path = fastlivo_share / "launch" / fastlivo_launch_file
        launch_arguments = {
            "use_rviz": fastlivo_use_rviz,
            "use_respawn": fastlivo_use_respawn,
        }
        if fastlivo_params_file:
            launch_arguments["avia_params_file"] = fastlivo_params_file
        if fastlivo_camera_params_file:
            launch_arguments["camera_params_file"] = fastlivo_camera_params_file

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(fastlivo_launch_path)),
                launch_arguments=launch_arguments.items(),
            )
        )

    actions.extend(
        [
            Node(
                package="mapping_runtime_pkg",
                executable="fast_livo_bridge_node",
                name="fast_livo_bridge_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("bridge_params_file"),
                    {"use_sim_time": use_sim_time_bool},
                ],
            ),
            Node(
                package="mapping_runtime_pkg",
                executable="cloud_fusion_node",
                name="cloud_fusion_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("fusion_params_file"),
                    {"use_sim_time": use_sim_time_bool},
                ],
            ),
            Node(
                package="mapping_runtime_pkg",
                executable="system_manager_node",
                name="system_manager_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("system_params_file"),
                    {"use_sim_time": use_sim_time_bool},
                ],
            ),
        ]
    )

    return actions


def generate_launch_description():
    share_dir = Path(get_package_share_directory("mapping_runtime_pkg"))
    depth_camera_launch = (
        Path(get_package_share_directory("depth_camera_pkg"))
        / "launch"
        / "depth_camera.launch.py"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bridge_params_file",
                default_value=str(share_dir / "config" / "fastlivo_bridge_params.yaml"),
                description="Parameter file for fast_livo_bridge_node.",
            ),
            DeclareLaunchArgument(
                "fusion_params_file",
                default_value=str(share_dir / "config" / "fusion_params.yaml"),
                description="Parameter file for cloud_fusion_node.",
            ),
            DeclareLaunchArgument(
                "system_params_file",
                default_value=str(share_dir / "config" / "system_params.yaml"),
                description="Parameter file for system_manager_node.",
            ),
            DeclareLaunchArgument(
                "depth_camera_params_file",
                default_value=str(
                    Path(get_package_share_directory("depth_camera_pkg"))
                    / "config"
                    / "camera_params.yaml"
                ),
                description="Parameter file for depth_camera_pkg.",
            ),
            DeclareLaunchArgument(
                "calibration_file",
                default_value=str(share_dir / "config" / "calibration.yaml"),
                description="Runtime calibration template used by depth camera launch.",
            ),
            DeclareLaunchArgument("launch_livox", default_value="false"),
            DeclareLaunchArgument("launch_fastlivo", default_value="false"),
            DeclareLaunchArgument("launch_depth_camera", default_value="false"),
            DeclareLaunchArgument("livox_config_path", default_value=""),
            DeclareLaunchArgument("livox_config_file", default_value="MID360_config.json"),
            DeclareLaunchArgument("livox_publish_freq", default_value="10.0"),
            DeclareLaunchArgument("livox_frame_id", default_value="livox_frame"),
            DeclareLaunchArgument(
                "livox_lvx_file_path",
                default_value="/home/livox/livox_test.lvx",
            ),
            DeclareLaunchArgument(
                "livox_broadcast_code",
                default_value="livox0000000001",
            ),
            DeclareLaunchArgument("fastlivo_package", default_value="fast_livo"),
            DeclareLaunchArgument(
                "fastlivo_launch_file",
                default_value="mapping_aviz.launch.py",
            ),
            DeclareLaunchArgument("fastlivo_params_file", default_value=""),
            DeclareLaunchArgument("fastlivo_camera_params_file", default_value=""),
            DeclareLaunchArgument("fastlivo_use_rviz", default_value="false"),
            DeclareLaunchArgument("fastlivo_use_respawn", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=_launch_setup),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(depth_camera_launch)),
                condition=IfCondition(LaunchConfiguration("launch_depth_camera")),
                launch_arguments={
                    "params_file": LaunchConfiguration("depth_camera_params_file"),
                    "calibration_file": LaunchConfiguration("calibration_file"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
        ]
    )
