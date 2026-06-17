#!/usr/bin/env python3
"""Print MAVROS local position to the terminal."""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def _normalize_topic(topic: str) -> str:
    if not topic.startswith("/"):
        topic = "/" + topic
    return topic


class LocalPositionEcho(Node):
    def __init__(self, topic: str, msg_type: str) -> None:
        super().__init__("local_position_echo")
        self._topic = _normalize_topic(topic)
        self._msg_type = msg_type
        self._count = 0

        if msg_type == "pose":
            self.create_subscription(
                PoseStamped,
                self._topic,
                self._on_pose,
                qos_profile_sensor_data,
            )
        elif msg_type == "odom":
            self.create_subscription(
                Odometry,
                self._topic,
                self._on_odom,
                qos_profile_sensor_data,
            )
        else:
            raise ValueError(f"unsupported msg_type: {msg_type}")

        self._last_msg_time = 0.0
        self.create_timer(5.0, self._warn_if_silent)
        self.get_logger().info(
            f"Listening on {self._topic} ({msg_type}), Ctrl+C to stop")
        self.get_logger().info(
            "Need MAVROS running in another terminal; ROS_DOMAIN_ID must match sim")

    def _warn_if_silent(self) -> None:
        if self._count > 0:
            return
        self.get_logger().warn(
            f"No messages on {self._topic} yet. Check: "
            "ros2 topic list | grep local_position; "
            "same ROS_DOMAIN_ID; sim running; try run_mavros_uav1.sh (port 14591)")

    def _print_pose(self, stamp, frame_id: str, x, y, z, qx, qy, qz, qw) -> None:
        self._last_msg_time = time.monotonic()
        self._count += 1
        t = stamp.sec + stamp.nanosec * 1e-9
        print(
            f"[{self._count:6d}] t={t:12.3f}s  frame={frame_id}  "
            f"pos=({x:+.4f}, {y:+.4f}, {z:+.4f})  "
            f"quat=({qx:+.4f}, {qy:+.4f}, {qz:+.4f}, {qw:+.4f})",
            flush=True,
        )

    def _on_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        o = msg.pose.orientation
        self._print_pose(
            msg.header.stamp,
            msg.header.frame_id,
            p.x,
            p.y,
            p.z,
            o.x,
            o.y,
            o.z,
            o.w,
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        self._print_pose(
            msg.header.stamp,
            msg.header.frame_id,
            p.x,
            p.y,
            p.z,
            o.x,
            o.y,
            o.z,
            o.w,
        )


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Subscribe to MAVROS local position and print to stdout.",
    )
    p.add_argument(
        "--topic",
        default="/mavros/local_position/pose",
        help="PoseStamped topic (default: /mavros/local_position/pose)",
    )
    p.add_argument(
        "--msg-type",
        choices=("pose", "odom"),
        default="pose",
        help="Message type: pose (PoseStamped) or odom (Odometry)",
    )
    p.add_argument(
        "--odom-topic",
        default="/mavros/local_position/odom",
        help="Used when --msg-type=odom (default: /mavros/local_position/odom)",
    )
    return p


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)

    topic = args.odom_topic if args.msg_type == "odom" else args.topic

    rclpy.init()
    node = LocalPositionEcho(topic=topic, msg_type=args.msg_type)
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
