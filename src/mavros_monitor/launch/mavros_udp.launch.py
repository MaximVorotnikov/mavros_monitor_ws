#!/usr/bin/env python3
"""Launch MAVROS (ArduPilot plugin set) on a UDP MAVLink endpoint."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    fcu_url = LaunchConfiguration("fcu_url")
    namespace = LaunchConfiguration("namespace")
    tgt_system = LaunchConfiguration("tgt_system")

    mavros_share = FindPackageShare("mavros")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "fcu_url",
                default_value="udp://:14590@",
                description=(
                    "MAVLink URL. Agrolab sim on 127.0.0.1:14590 → udp://:14590@ (listen). "
                    "uav1 only: udp://:14591@127.0.0.1:14591"
                ),
            ),
            DeclareLaunchArgument("namespace", default_value="mavros"),
            DeclareLaunchArgument("tgt_system", default_value="1"),
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    PathJoinSubstitution([mavros_share, "launch", "apm.launch"]),
                ),
                launch_arguments={
                    "fcu_url": fcu_url,
                    "namespace": namespace,
                    "tgt_system": tgt_system,
                }.items(),
            ),
        ]
    )
