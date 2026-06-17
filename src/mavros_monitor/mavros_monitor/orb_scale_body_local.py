#!/usr/bin/env python3
"""
ORB local pose → scaled (rel/depth) → body_local + NED (compass heading at init).

On first /uav1/orb_local_pose:
  - store ORB (x0, y0, z0)
  - alpha = /mavros/global_position/compass_hdg (deg → rad), fixed forever

Each ORB message:
  scale = rel_alt / depth_mean
  x = (orb_x - x0) * scale
  y = (orb_y - y0) * scale
  z_body = rel_alt

NED (alpha from first ORB only):
  x_ned = x * cos(alpha) + y * sin(alpha)
  y_ned = x * sin(alpha) - y * cos(alpha)
  z_ned = -rel_alt
"""

from __future__ import annotations

import argparse
import math
import sys
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32, Float64


class OrbScaleBodyLocal(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("orb_scale_body_local")
        self._args = args

        self._orb_ref: Optional[Tuple[float, float, float]] = None
        self._alpha_rad: Optional[float] = None
        self._scale: float = 1.0
        self._last_relative: Optional[float] = None
        self._last_depth: Optional[float] = None
        self._last_compass_deg: Optional[float] = None
        self._msg_count: int = 0

        if args.altitude_source == "rel_alt":
            self.create_subscription(
                Float64, args.altitude_topic, self._on_rel_alt, qos_profile_sensor_data,
            )
        elif args.altitude_source == "float32":
            self.create_subscription(
                Float32, args.altitude_topic, self._on_rel_alt_f32, qos_profile_sensor_data,
            )
        else:
            from mavros_msgs.msg import Altitude
            self.create_subscription(
                Altitude, args.altitude_topic, self._on_altitude_msg, qos_profile_sensor_data,
            )

        self.create_subscription(
            Float32, args.depth_topic, self._on_depth, qos_profile_sensor_data,
        )
        self.create_subscription(
            Float64, args.compass_topic, self._on_compass, qos_profile_sensor_data,
        )
        self.create_subscription(
            PoseStamped, args.orb_pose_topic, self._on_orb_pose, qos_profile_sensor_data,
        )

        self._body_pub = self.create_publisher(PoseStamped, args.output_body_topic, 10)
        self._ned_pub = self.create_publisher(PoseStamped, args.output_ned_topic, 10)
        self._scale_pub = None
        if args.publish_scale_topic:
            self._scale_pub = self.create_publisher(Float32, args.publish_scale_topic, 10)

        self.get_logger().info(
            f"scale=rel/depth  NED: compass_hdg once at init  "
            f"body→{args.output_body_topic}  ned→{args.output_ned_topic}"
        )

    def _on_rel_alt(self, msg: Float64) -> None:
        self._last_relative = float(msg.data)

    def _on_rel_alt_f32(self, msg: Float32) -> None:
        self._last_relative = float(msg.data)

    def _on_altitude_msg(self, msg) -> None:
        self._last_relative = float(msg.relative)

    def _on_depth(self, msg: Float32) -> None:
        self._last_depth = float(msg.data)

    def _on_compass(self, msg: Float64) -> None:
        self._last_compass_deg = float(msg.data)

    def _update_scale(self, rel: float, depth: float) -> float:
        if not math.isfinite(depth) or depth < self._args.min_depth_m:
            return self._scale
        new_scale = rel / depth
        if not math.isfinite(new_scale) or new_scale <= 0.0:
            return self._scale
        if (
            self._args.log_scale_changes
            and abs(new_scale - self._scale) > self._args.scale_log_delta
        ):
            self.get_logger().info(
                f"scale={new_scale:.4f} = rel({rel:.3f}) / depth({depth:.3f})"
            )
        self._scale = new_scale
        return self._scale

    @staticmethod
    def _scaled_xy_to_ned(x: float, y: float, alpha_rad: float) -> Tuple[float, float]:
        c = math.cos(alpha_rad)
        s = math.sin(alpha_rad)
        x_ned = x * c + y * s
        y_ned = x * s - y * c
        return x_ned, y_ned

    def _on_orb_pose(self, msg: PoseStamped) -> None:
        if self._last_relative is None:
            self.get_logger().warn("No rel_alt yet", throttle_duration_sec=5.0)
            return
        if self._last_depth is None or not math.isfinite(self._last_depth):
            self.get_logger().warn("No depth_mean yet", throttle_duration_sec=5.0)
            return

        ox, oy, oz = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
        rel = self._last_relative
        depth = self._last_depth

        if self._orb_ref is None:
            if self._last_compass_deg is None:
                self.get_logger().warn(
                    f"No {self._args.compass_topic} yet — wait for MAVROS compass",
                    throttle_duration_sec=5.0,
                )
                return
            self._orb_ref = (ox, oy, oz)
            self._alpha_rad = math.radians(self._last_compass_deg)
            self.get_logger().info(
                f"Init: orb_ref=({ox:.3f},{oy:.3f},{oz:.3f})  "
                f"alpha={self._last_compass_deg:.2f}°  rel={rel:.3f} m"
            )

        x0, y0, _z0 = self._orb_ref
        scale = self._update_scale(rel, depth)
        x = (ox - x0) * scale
        y = (oy - y0) * scale

        body = PoseStamped()
        body.header = msg.header
        body.header.frame_id = self._args.output_body_frame
        body.pose.position.x = x
        body.pose.position.y = y
        body.pose.position.z = rel
        body.pose.orientation = msg.pose.orientation
        self._body_pub.publish(body)

        assert self._alpha_rad is not None
        x_ned, y_ned = self._scaled_xy_to_ned(x, y, self._alpha_rad)
        z_ned = -rel

        ned = PoseStamped()
        ned.header = msg.header
        ned.header.frame_id = self._args.output_ned_frame
        ned.pose.position.x = x_ned
        ned.pose.position.y = y_ned
        ned.pose.position.z = z_ned
        ned.pose.orientation = msg.pose.orientation
        self._ned_pub.publish(ned)

        self._msg_count += 1
        if self._scale_pub is not None:
            sf = Float32()
            sf.data = float(scale)
            self._scale_pub.publish(sf)

        if self._args.log_every > 0 and self._msg_count % self._args.log_every == 0:
            self.get_logger().info(
                f"xy=({x:.2f},{y:.2f}) NED=({x_ned:.2f},{y_ned:.2f},{z_ned:.2f}) "
                f"scale={scale:.3f}"
            )


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="ORB scaled pose → body_local + NED (compass).")
    p.add_argument("--orb-pose-topic", default="/uav1/orb_local_pose")
    p.add_argument("--altitude-topic", default="/mavros/global_position/rel_alt")
    p.add_argument("--depth-topic", default="/uav1/visible_landmarks_center_depth_mean")
    p.add_argument(
        "--compass-topic",
        default="/mavros/global_position/compass_hdg",
        help="Heading deg, 0=North CW; read once at first orb_local_pose",
    )
    p.add_argument("--altitude-source", choices=("rel_alt", "float32", "altitude_msg"), default="rel_alt")
    p.add_argument("--output-body-topic", default="/uav1/position_body_local")
    p.add_argument("--output-ned-topic", default="/uav1/position_ned_local")
    p.add_argument("--output-body-frame", default="uav1/body_local")
    p.add_argument("--output-ned-frame", default="uav1/ned_local")
    p.add_argument("--publish-scale-topic", default="/uav1/orb_xy_scale")
    p.add_argument("--min-depth-m", type=float, default=0.05)
    p.add_argument("--log-every", type=int, default=0)
    p.add_argument("--log-scale-changes", action="store_true")
    p.add_argument("--scale-log-delta", type=float, default=0.01)
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    if not args.publish_scale_topic:
        args.publish_scale_topic = ""

    rclpy.init()
    node = OrbScaleBodyLocal(args)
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
