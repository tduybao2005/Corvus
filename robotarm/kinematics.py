"""Forward/inverse kinematics of the palletizing-style 3-DOF arm.

alpha, beta are absolute link angles from horizontal in the arm plane (r, z);
gamma = 180 - alpha + beta is the elbow angle between the links.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import ArmGeometry, Drive, JointLimits


@dataclass(frozen=True)
class Joints:
    yaw: float
    alpha: float
    beta: float


class Unreachable(ValueError):
    """Target outside reach or joint limits; message starts with the failing quantity."""


PARK_TCP = (0.0, 180.0, 260.0)   # in front of the board (near edge 190); alpha 119.4 keeps 5 deg margin


def gamma(j: Joints) -> float:
    return 180.0 - j.alpha + j.beta


def _u(deg: float) -> tuple[float, float]:
    a = math.radians(deg)
    return math.cos(a), math.sin(a)


def tcp_rz(j: Joints, geo: ArmGeometry = ArmGeometry()) -> tuple[float, float]:
    ua, ub = _u(j.alpha), _u(j.beta)
    r = geo.shoulder_fwd + geo.L2 * ua[0] + geo.L3 * ub[0] + geo.tool_fwd
    z = geo.shoulder_z + geo.L2 * ua[1] + geo.L3 * ub[1] - geo.tool_drop
    return r, z


def fk(j: Joints, geo: ArmGeometry = ArmGeometry()) -> tuple[float, float, float]:
    r, z = tcp_rz(j, geo)
    y = math.radians(j.yaw)
    return r * math.sin(y), r * math.cos(y), z


def _check(name: str, value: float, lim: tuple[float, float]) -> None:
    if not lim[0] <= value <= lim[1]:
        raise Unreachable(f"{name} {value:.1f} outside [{lim[0]:g}, {lim[1]:g}]")


def _acos(c: float) -> float:
    return math.acos(max(-1.0, min(1.0, c)))


def ik(x: float, y: float, z: float, geo: ArmGeometry = ArmGeometry(),
       limits: JointLimits = JointLimits()) -> Joints:
    """Elbow-up solution. Raises Unreachable naming reach/gamma/yaw/alpha/beta, checked in that order."""
    yaw = math.degrees(math.atan2(x, y))
    r = math.hypot(x, y)
    wr = r - geo.tool_fwd - geo.shoulder_fwd
    wz = z + geo.tool_drop - geo.shoulder_z
    d = math.hypot(wr, wz)
    L2, L3 = geo.L2, geo.L3
    if d > L2 + L3:
        raise Unreachable(f"reach {d:.1f} > {L2 + L3:g}")
    g = math.degrees(_acos((L2 * L2 + L3 * L3 - d * d) / (2 * L2 * L3)))
    _check("gamma", g, limits.gamma)
    _check("yaw", yaw, limits.yaw)
    alpha = math.degrees(math.atan2(wz, wr) + _acos((L2 * L2 + d * d - L3 * L3) / (2 * L2 * d)))
    _check("alpha", alpha, limits.alpha)
    beta = alpha - (180.0 - g)
    _check("beta", beta, limits.beta)
    return Joints(yaw, alpha, beta)


def park(geo: ArmGeometry = ArmGeometry(), limits: JointLimits = JointLimits()) -> Joints:
    return ik(*PARK_TCP, geo=geo, limits=limits)


def limit_margin(j: Joints, limits: JointLimits = JointLimits()) -> float:
    """Smallest distance (degrees) from any joint value to its limit; negative if outside."""
    pairs = ((j.yaw, limits.yaw), (j.alpha, limits.alpha), (j.beta, limits.beta), (gamma(j), limits.gamma))
    return min(min(v - lo, hi - v) for v, (lo, hi) in pairs)


def joints_to_steps(j: Joints, drive: Drive = Drive()) -> tuple[int, int, int]:
    per_rev = drive.full_steps_per_rev * drive.microsteps
    return tuple(round(angle / 360.0 * per_rev * drive.ratio(name))
                 for name, angle in (("yaw", j.yaw), ("alpha", j.alpha), ("beta", j.beta)))
