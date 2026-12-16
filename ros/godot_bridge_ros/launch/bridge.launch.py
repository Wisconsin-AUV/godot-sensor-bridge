"""Run bridge_node with config/bridge.yaml.

    ros2 launch godot_bridge_ros bridge.launch.py host:=host.docker.internal
    ros2 launch godot_bridge_ros bridge.launch.py params_file:=/path/to/mine.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    overrides = {}
    # Empty means "whatever the params file says", so the file stays the one place
    # the defaults live.
    host = LaunchConfiguration("host").perform(context)
    port = LaunchConfiguration("port").perform(context)
    if host:
        overrides["host"] = host
    if port:
        overrides["port"] = int(port)

    env = {}
    profile = LaunchConfiguration("fastdds_profile").perform(context)
    # Empty leaves it to bridge_node, which uses config/fastdds_large_data.xml unless
    # the environment already names a profile.
    if profile:
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = profile

    return [
        Node(
            package="godot_bridge_ros",
            executable="bridge_node",
            name="godot_bridge",
            output="screen",
            emulate_tty=True,
            parameters=[LaunchConfiguration("params_file").perform(context), overrides],
            additional_env=env,
        )
    ]


def generate_launch_description():
    share = get_package_share_directory("godot_bridge_ros")
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=os.path.join(share, "config", "bridge.yaml")),
            DeclareLaunchArgument("host", default_value="", description="overrides the params file"),
            DeclareLaunchArgument("port", default_value="", description="overrides the params file"),
            DeclareLaunchArgument(
                "fastdds_profile",
                default_value="",
                description="Fast DDS profile XML for bridge_node instead of the package's large-data one",
            ),
            OpaqueFunction(function=_node),
        ]
    )
