"""ENU ↔ NED transforms (same convention as MAVROS frame_tf)."""

from __future__ import annotations

import math
from typing import Tuple

# MAVROS StaticTF::ENU_TO_NED: North<-Y_enu, East<-X_enu, Down<- -Z_enu
# t_ned = R @ t_enu,  R = [[0,1,0],[1,0,0],[0,0,-1]]


def enu_position_to_ned(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """
    MAVROS local ENU → LOCAL_POSITION_NED (ArduPilot / MAVROS frame_tf).

    ENU: x=East, y=North, z=Up  →  NED: x=N, y=E, z=Down
    """
    return y, x, -z


def mavros_pose_to_ned_position(pose) -> Tuple[float, float, float]:
    """geometry_msgs/Pose (ENU world) → N, E, D meters."""
    p = pose.position
    return enu_position_to_ned(p.x, p.y, p.z)


def map_delta_to_ned(
    dx_map: float,
    dy_map: float,
    yaw_map_to_ned_rad: float,
) -> Tuple[float, float]:
    """
    Displacement in ORB map (uav1/map) horizontal plane → ΔN, ΔE.

    yaw_map_to_ned: angle from ORB map +x to North (rad, CCW in horizontal plane).
    """
    c = math.cos(yaw_map_to_ned_rad)
    s = math.sin(yaw_map_to_ned_rad)
    d_north = c * dx_map - s * dy_map
    d_east = s * dx_map + c * dy_map
    return d_north, d_east


def body_delta_to_enu_2d(
    dx_body: float,
    dy_body: float,
    yaw_enu_rad: float,
) -> Tuple[float, float]:
    """
    Horizontal body delta → ENU (MAVROS: yaw 0 = East, CCW).

    base_link: x forward, y left.
    """
    east = math.cos(yaw_enu_rad) * dx_body - math.sin(yaw_enu_rad) * dy_body
    north = math.sin(yaw_enu_rad) * dx_body + math.cos(yaw_enu_rad) * dy_body
    return east, north


def body_delta_to_ned_2d(
    dx_body: float,
    dy_body: float,
    yaw_enu_rad: float,
) -> Tuple[float, float]:
    """Body horizontal delta → N, E (via ENU)."""
    east, north = body_delta_to_enu_2d(dx_body, dy_body, yaw_enu_rad)
    n, e, _d = enu_position_to_ned(east, north, 0.0)
    return n, e


def _quat_multiply(
    ax: float, ay: float, az: float, aw: float,
    bx: float, by: float, bz: float, bw: float,
) -> Tuple[float, float, float, float]:
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


# Quaternion for R_enu_to_ned (x,y,z,w); 180° about normalized (1,1,0).
_Q_ENU_TO_NED = (
    0.7071067811865476,
    0.7071067811865476,
    0.0,
    0.0,
)


def enu_quaternion_to_ned(
    qx: float, qy: float, qz: float, qw: float,
) -> Tuple[float, float, float, float]:
    """Orientation of base_link in ENU world → same pose expressed in NED world."""
    qx_n, qy_n, qz_n, qw_n = _quat_multiply(
        _Q_ENU_TO_NED[0], _Q_ENU_TO_NED[1], _Q_ENU_TO_NED[2], _Q_ENU_TO_NED[3],
        qx, qy, qz, qw,
    )
    return qx_n, qy_n, qz_n, qw_n


def enu_yaw_to_ned_rad(yaw_enu: float) -> float:
    """Yaw in ENU (0=East, +CCW) → yaw in NED (0=North, +CW), radians."""
    yaw_ned = math.pi / 2.0 - yaw_enu
    while yaw_ned > math.pi:
        yaw_ned -= 2.0 * math.pi
    while yaw_ned < -math.pi:
        yaw_ned += 2.0 * math.pi
    return yaw_ned


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Yaw from quaternion (ENU or NED world; rotation about world Z)."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_to_rot_matrix(
    qx: float, qy: float, qz: float, qw: float,
) -> Tuple[Tuple[float, float, float], ...]:
    """Quaternion (x,y,z,w) → 3x3 rotation matrix."""
    n = qx * qx + qy * qy + qz * qz + qw * qw
    if n < 1e-12:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    s = 2.0 / n
    xx, yy, zz = qx * qx * s, qy * qy * s, qz * qz * s
    xy, xz, yz = qx * qy * s, qx * qz * s, qy * qz * s
    wx, wy, wz = qw * qx * s, qw * qy * s, qw * qz * s
    return (
        (1.0 - (yy + zz), xy - wz, xz + wy),
        (xy + wz, 1.0 - (xx + zz), yz - wx),
        (xz - wy, yz + wx, 1.0 - (xx + yy)),
    )


def rotate_body_delta_to_enu(
    dx_body: float,
    dy_body: float,
    dz_body: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
) -> Tuple[float, float, float]:
    """Body-fixed delta → world ENU using MAVROS base orientation (ENU world)."""
    r = quat_to_rot_matrix(qx, qy, qz, qw)
    ex = r[0][0] * dx_body + r[0][1] * dy_body + r[0][2] * dz_body
    ey = r[1][0] * dx_body + r[1][1] * dy_body + r[1][2] * dz_body
    ez = r[2][0] * dx_body + r[2][1] * dy_body + r[2][2] * dz_body
    return ex, ey, ez


def body_delta_to_ned(
    dx_body: float,
    dy_body: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
) -> Tuple[float, float]:
    """
  Body delta (REP-103: x fwd, y left) → horizontal NED (N, E).

  Uses MAVROS local_position orientation (ENU), then ENU→NED like frame_tf.
  """
    ex, ey, _ez = rotate_body_delta_to_enu(dx_body, dy_body, 0.0, qx, qy, qz, qw)
    north, east, _down = enu_position_to_ned(ex, ey, 0.0)
    return north, east


def body_xy_to_ned(
    dx_body: float,
    dy_body: float,
    heading_rad: float,
) -> Tuple[float, float]:
    """
    Fallback: compass heading only (0=North, CW). REP-103 base_link (y left).

    N = cos(ψ)·dx + sin(ψ)·dy
    E = sin(ψ)·dx − cos(ψ)·dy
    """
    c = math.cos(heading_rad)
    s = math.sin(heading_rad)
    north = c * dx_body + s * dy_body
    east = s * dx_body - c * dy_body
    return north, east


def relative_alt_to_ned_down(relative_alt_m: float) -> float:
    """MAVROS relative altitude (up from home, m) → NED Down (positive down)."""
    return -relative_alt_m


def heading_rad_to_ned_quaternion(heading_rad: float) -> Tuple[float, float, float, float]:
    """Pure yaw about NED Down axis; returns quaternion (x, y, z, w)."""
    half = 0.5 * heading_rad
    return 0.0, 0.0, math.sin(half), math.cos(half)
