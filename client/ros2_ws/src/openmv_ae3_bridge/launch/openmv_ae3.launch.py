"""Launch a single OpenMV AE3 wrist camera bridge.

    ros2 launch openmv_ae3_bridge openmv_ae3.launch.py camera_id:=left
    ros2 launch openmv_ae3_bridge openmv_ae3.launch.py camera_id:=right host:=10.0.0.42
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_id = LaunchConfiguration("camera_id")
    params_file = LaunchConfiguration("params_file")

    args = [
        DeclareLaunchArgument("camera_id", default_value="left",
                             choices=["left", "right"]),
        DeclareLaunchArgument(
            "params_file", default_value=PathJoinSubstitution([
                FindPackageShare("openmv_ae3_bridge"), "config", "camera.yaml"]),
            description="Parameter file applied to the bridge node."),
        DeclareLaunchArgument(
            "host", default_value="",
            description="Camera IP. Empty uses UDP discovery."),
        DeclareLaunchArgument("publish_tags", default_value="false"),
        DeclareLaunchArgument("publish_audio", default_value="false"),
        DeclareLaunchArgument(
            "image_encoding", default_value="",
            description="'raw', 'jpeg', or empty to keep the camera's setting."),
        DeclareLaunchArgument(
            "publish_static_tf", default_value="true",
            description="Publish a placeholder wrist->camera transform."),
        DeclareLaunchArgument(
            "wrist_frame", default_value="link6",
            description="Parent frame for the placeholder transform."),
    ]

    bridge = Node(
        package="openmv_ae3_bridge",
        executable="bridge_node",
        name=["openmv_ae3_", camera_id],
        output="screen",
        parameters=[params_file, {
            "camera_id": camera_id,
            "host": LaunchConfiguration("host"),
            "publish_tags": LaunchConfiguration("publish_tags"),
            "publish_audio": LaunchConfiguration("publish_audio"),
            "image_encoding": LaunchConfiguration("image_encoding"),
        }],
    )

    # Placeholder extrinsics. Measure the real wrist-to-camera transform and
    # replace these numbers before using tag poses or the point cloud for
    # anything metric -- they are a stand-in so rviz has a tree, not a
    # calibration.
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=["ae3_tf_", camera_id],
        condition=IfCondition(LaunchConfiguration("publish_static_tf")),
        arguments=[
            "--x", "0.05", "--y", "0.0", "--z", "0.03",
            "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", LaunchConfiguration("wrist_frame"),
            "--child-frame-id", [camera_id, "_camera_optical_frame"],
        ],
    )

    return LaunchDescription(args + [bridge, static_tf])
