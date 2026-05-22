from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _record_setup(context, *args, **kwargs):
    output_dir = LaunchConfiguration("output_dir").perform(context)
    topics = LaunchConfiguration("topics").perform(context).split()

    return [
        ExecuteProcess(
            cmd=["ros2", "bag", "record", "-o", output_dir] + topics,
            output="screen",
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("output_dir", default_value="bags/mapping"),
            DeclareLaunchArgument(
                "topics",
                default_value=(
                    "/cloud_registered /fusion/cloud /fusion/cloud/fused /model/cloud "
                    "/model/cloud/accumulated /model/mesh_preview /system/state "
                    "/depth_camera/points"
                ),
                description="Space separated topic list recorded by ros2 bag.",
            ),
            OpaqueFunction(function=_record_setup),
        ]
    )
