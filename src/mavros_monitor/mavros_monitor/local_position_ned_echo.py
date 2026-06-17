#!/usr/bin/env python3
"""Subscribe to MAVROS local_position (ENU) and print NED in the terminal."""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from mavros_monitor.enu_ned import (
    enu_position_to_ned,
    enu_quaternion_to_ned,
    enu_yaw_to_ned_rad,
    quaternion_to_yaw,
)


def _normalize_topic(topic: str) -> str:
    if not topic.startswith("/"):
        topic = "/" + topic
    return topic


class LocalPositionNedEcho(Node):
    def __init__(self, topic: str, show_enu: bool) -> None:
        super().__init__("local_position_ned_echo")
        self._topic = _normalize_topic(topic)
        self._show_enu = show_enu
        self._count = 0

        self.create_subscription(
            PoseStamped,
            self._topic,
            self._on_pose,
            qos_profile_sensor_data,
        )
        self.create_timer(5.0, self._warn_if_silent)
        self.get_logger().info(f"ENU from {self._topic} → NED, Ctrl+C to stop")

    def _warn_if_silent(self) -> None:
        if self._count > 0:
            return
        self.get_logger().warn(
            f"No messages on {self._topic}. Is MAVROS running? ROS_DOMAIN_ID match?")

    def _on_pose(self, msg: PoseStamped) -> None:
        self._count += 1
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        ex, ey, ez = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        eq = msg.pose.orientation
        nx, ny, nz = enu_position_to_ned(ex, ey, ez)
        nqx, nqy, nqz, nqw = enu_quaternion_to_ned(eq.x, eq.y, eq.z, eq.w)

        yaw_enu = quaternion_to_yaw(eq.x, eq.y, eq.z, eq.w)
        yaw_ned = enu_yaw_to_ned_rad(yaw_enu)

        lines = [
            f"[{self._count:6d}] t={t:12.3f}s  (origin: home/EKF, same as MAVROS local)",
            f"  NED  N={nx:+.4f}  E={ny:+.4f}  D={nz:+.4f} m  "
            f"yaw={math.degrees(yaw_ned):+.2f}°  "
            f"quat=({nqx:+.4f},{nqy:+.4f},{nqz:+.4f},{nqw:+.4f})",
        ]
        if self._show_enu:
            lines.append(
                f"  ENU  E={ex:+.4f}  N={ey:+.4f}  U={ez:+.4f} m  "
                f"yaw={math.degrees(yaw_enu):+.2f}°"
            )
        print("\n".join(lines), flush=True)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(
        description="MAVROS local_position (ENU) → NED, print to stdout.",
    )
    p.add_argument(
        "--topic",
        default="/mavros/local_position/pose",
        help="PoseStamped from MAVROS (default: /mavros/local_position/pose)",
    )
    p.add_argument(
        "--show-enu",
        action="store_true",
        help="Also print original ENU values for comparison",
    )
    args = p.parse_args(argv)

    rclpy.init()
    node = LocalPositionNedEcho(topic=args.topic, show_enu=args.show_enu)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
