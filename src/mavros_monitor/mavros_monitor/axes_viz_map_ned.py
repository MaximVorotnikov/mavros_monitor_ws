#!/usr/bin/env python3
"""
Publish RViz arrow markers for uav1/map (+X/+Y/+Z) and NED (N/E/D) in map frame.

MAP: +X red, +Y green, +Z blue
NED: N orange, E purple, D yellow — fixed in uav1/map after first orb_local_pose
      (alpha = compass_hdg once at init, same as orb_scale_body_local.py)
"""

from __future__ import annotations

import argparse
import math
import sys
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import ColorRGBA, Float64
from visualization_msgs.msg import Marker, MarkerArray

# RViz keys markers by (namespace, id) — arrows and labels must not share ids.
_ID_ARROW = (0, 1, 2)
_ID_LABEL = (10, 11, 12)


def _color(r: float, g: float, b: float, a: float = 1.0) -> ColorRGBA:
    c = ColorRGBA()
    c.r, c.g, c.b, c.a = float(r), float(g), float(b), float(a)
    return c


def _p(x: float, y: float, z: float) -> Point:
    pt = Point()
    pt.x, pt.y, pt.z = float(x), float(y), float(z)
    return pt


class AxesViz(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("axes_viz_map_ned")
        self._args = args
        self._alpha_rad: Optional[float] = None
        self._last_compass_deg: Optional[float] = None

        self._pub = self.create_publisher(MarkerArray, args.output_topic, 1)
        self.create_subscription(
            Float64,
            args.compass_topic,
            self._on_compass,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PoseStamped,
            args.orb_pose_topic,
            self._on_orb_pose,
            qos_profile_sensor_data,
        )
        self.create_timer(1.0 / max(1.0, float(args.rate_hz)), self._on_timer)

        self.get_logger().info(
            f"Publishing axes to {args.output_topic} (frame {args.map_frame}); "
            f"NED locked at first {args.orb_pose_topic}"
        )

    def _on_compass(self, msg: Float64) -> None:
        self._last_compass_deg = float(msg.data)

    def _on_orb_pose(self, _msg: PoseStamped) -> None:
        if self._alpha_rad is not None:
            return
        if self._last_compass_deg is None:
            return
        self._alpha_rad = math.radians(self._last_compass_deg)
        self.get_logger().info(
            f"NED axes fixed: alpha={self._last_compass_deg:.2f}° (compass at ORB init)"
        )

    def _on_timer(self) -> None:

        L = float(self._args.axis_len_m)
        label_scale = float(self._args.label_scale)
        tip = 1.0 + float(self._args.label_tip_factor)
        o = (float(self._args.origin_x), float(self._args.origin_y), float(self._args.origin_z))
        stamp = self.get_clock().now().to_msg()
        frame = self._args.map_frame

        arr = MarkerArray()

        def tip_pos(vec: Tuple[float, float, float]) -> Tuple[float, float, float]:
            return (
                o[0] + L * vec[0] * tip,
                o[1] + L * vec[1] * tip,
                o[2] + L * vec[2] * tip,
            )

        def add_arrow(ns: str, mid: int, vec: Tuple[float, float, float], col: ColorRGBA) -> None:
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = stamp
            m.ns = ns
            m.id = mid
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.scale.x = 0.03
            m.scale.y = 0.06
            m.scale.z = 0.08
            m.color = col
            m.points = [
                _p(o[0], o[1], o[2]),
                _p(o[0] + L * vec[0], o[1] + L * vec[1], o[2] + L * vec[2]),
            ]
            arr.markers.append(m)

        def add_label(
            ns: str,
            mid: int,
            text: str,
            vec: Tuple[float, float, float],
            col: ColorRGBA,
        ) -> None:
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = stamp
            m.ns = ns
            m.id = mid
            m.type = Marker.TEXT_VIEW_FACING
            m.action = Marker.ADD
            m.pose.position = _p(*tip_pos(vec))
            m.scale.z = label_scale
            m.color = col
            m.text = text
            arr.markers.append(m)

        axes_map = (
            ((1.0, 0.0, 0.0), _color(1, 0, 0), "+X"),
            ((0.0, 1.0, 0.0), _color(0, 1, 0), "+Y"),
            ((0.0, 0.0, 1.0), _color(0, 0, 1), "+Z"),
        )

        for i, (vec, col, label) in enumerate(axes_map):
            add_arrow("map", _ID_ARROW[i], vec, col)
            add_label("map", _ID_LABEL[i], label, vec, col)

        if self._alpha_rad is not None:
            a = self._alpha_rad
            ca, sa = math.cos(a), math.sin(a)
            axes_ned = (
                ((ca, sa, 0.0), _color(1.0, 0.5, 0.0), "N"),
                ((sa, -ca, 0.0), _color(0.7, 0.0, 1.0), "E"),
                ((0.0, 0.0, -1.0), _color(0.9, 0.9, 0.0), "D"),
            )
            for i, (vec, col, label) in enumerate(axes_ned):
                add_arrow("ned", _ID_ARROW[i], vec, col)
                add_label("ned", _ID_LABEL[i], label, vec, col)
        else:
            self.get_logger().warn(
                f"MAP only: waiting for {self._args.orb_pose_topic} + compass to lock NED",
                throttle_duration_sec=5.0,
            )

        self._pub.publish(arr)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="RViz: 6 labeled axes (map + NED).")
    p.add_argument("--map-frame", default="uav1/map")
    p.add_argument("--orb-pose-topic", default="/uav1/orb_local_pose")
    p.add_argument("--compass-topic", default="/mavros/global_position/compass_hdg")
    p.add_argument("--output-topic", default="/uav1/frame_axes_markers")
    p.add_argument("--rate-hz", type=float, default=10.0)
    p.add_argument("--axis-len-m", type=float, default=1.0)
    p.add_argument("--origin-x", type=float, default=0.0)
    p.add_argument("--origin-y", type=float, default=0.0)
    p.add_argument("--origin-z", type=float, default=0.0)
    p.add_argument("--label-scale", type=float, default=0.18)
    p.add_argument("--label-tip-factor", type=float, default=0.12)
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    rclpy.init()
    node = AxesViz(args)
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
