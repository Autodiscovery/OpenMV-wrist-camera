"""Launch both wrist cameras plus, optionally, a rosbag recording.

    ros2 launch openmv_ae3_bridge dual_camera.launch.py
    ros2 launch openmv_ae3_bridge dual_camera.launch.py record:=true bag_prefix:=episode_014

Both cameras are found by UDP discovery, so no IP addresses are needed as long
as the recording PC is on the same network as the cameras.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("openmv_ae3_bridge")
    single = PathJoinSubstitution([pkg, "launch", "openmv_ae3.launch.py"])

    args = [
        DeclareLaunchArgument("left_host", default_value=""),
        DeclareLaunchArgument("right_host", default_value=""),
        DeclareLaunchArgument("publish_tags", default_value="false"),
        DeclareLaunchArgument("publish_audio", default_value="false"),
        DeclareLaunchArgument("image_encoding", default_value=""),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("bag_prefix", default_value="ae3_episode"),
        DeclareLaunchArgument(
            "bag_storage", default_value="mcap",
            description="rosbag2 storage plugin: mcap or sqlite3."),
    ]

    cameras = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(single),
            launch_arguments={
                "camera_id": side,
                "host": LaunchConfiguration(f"{side}_host"),
                "publish_tags": LaunchConfiguration("publish_tags"),
                "publish_audio": LaunchConfiguration("publish_audio"),
                "image_encoding": LaunchConfiguration("image_encoding"),
            }.items(),
        )
        for side in ("left", "right")
    ]

    # Record the whole namespace of both nodes. Uncompressed HD frames are
    # ~2 MB each -- check disk headroom before a long session.
    record = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("record")),
        cmd=[
            "ros2", "bag", "record",
            "--storage", LaunchConfiguration("bag_storage"),
            "-o", LaunchConfiguration("bag_prefix"),
            "--regex", "/openmv_ae3_(left|right)/.*",
        ],
        output="screen",
    )

    return LaunchDescription(args + cameras + [record])
