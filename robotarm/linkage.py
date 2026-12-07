"""Linkage pin positions in the arm plane and per-group placement matrices.

Each part group has its origin at its pivot, +Y along its link, X along the horizontal joint axis:
World = Rz(-yaw) · T(0, r_pivot, z_pivot) · Rx(theta).
"""
from __future__ import annotations

import math

from .kinematics import Joints, _u
from .params import ArmGeometry

GROUPS = ("base", "turret", "upper_arm", "forearm", "elbow_drive", "elbow_triangle", "wrist",
          "rod_elbow", "rod_level1", "rod_level2")

Point = tuple[float, float]
Matrix = tuple[tuple[float, ...], ...]


def _add(p: Point, length: float, deg: float) -> Point:
    u = _u(deg)
    return p[0] + length * u[0], p[1] + length * u[1]


def linkage_points(j: Joints, geo: ArmGeometry = ArmGeometry()) -> dict[str, Point]:
    S = (geo.shoulder_fwd, geo.shoulder_z)
    E = _add(S, geo.L2, j.alpha)
    W = _add(E, geo.L3, j.beta)
    TCP = (W[0] + geo.tool_fwd, W[1] - geo.tool_drop)
    crank_dir = j.beta + 180.0
    return {
        "S": S, "E": E, "W": W, "TCP": TCP,
        "C": _add(S, geo.crank, crank_dir), "R": _add(E, geo.crank, crank_dir),
        "P1": _add(S, geo.level_arm, geo.u1_deg), "Q1": _add(E, geo.level_arm, geo.u1_deg),
        "Q2": _add(E, geo.level_arm, geo.u2_deg), "W2": _add(W, geo.level_arm, geo.u2_deg),
    }


def _fold(delta_deg: float) -> float:
    """Acute angle (0..90) between two lines whose directions differ by delta."""
    d = delta_deg % 180.0
    return min(d, 180.0 - d)


def transmission_angles(j: Joints, geo: ArmGeometry = ArmGeometry()) -> dict[str, float]:
    return {
        "elbow_drive": _fold(j.alpha - (j.beta + 180.0)),
        "level1": _fold(j.alpha - geo.u1_deg),
        "level2": _fold(j.beta - geo.u2_deg),
    }


def _matmul(a: Matrix, b: Matrix) -> Matrix:
    return tuple(tuple(sum(a[i][k] * b[k][c] for k in range(4)) for c in range(4)) for i in range(4))


def _rz(deg: float) -> Matrix:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0.0, 0.0), (s, c, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _rx(deg: float) -> Matrix:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((1.0, 0.0, 0.0, 0.0), (0.0, c, -s, 0.0), (0.0, s, c, 0.0), (0.0, 0.0, 0.0, 1.0))


def _t(r: float, z: float) -> Matrix:
    return ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, r), (0.0, 0.0, 1.0, z), (0.0, 0.0, 0.0, 1.0))


IDENTITY: Matrix = tuple(tuple(1.0 if i == k else 0.0 for k in range(4)) for i in range(4))


def group_transforms(j: Joints, geo: ArmGeometry = ArmGeometry()) -> dict[str, Matrix]:
    p = linkage_points(j, geo)
    rz = _rz(-j.yaw)
    placement = {  # group: (pivot point name or None for the base axis, theta)
        "turret": (None, 0.0),
        "upper_arm": ("S", j.alpha), "forearm": ("E", j.beta), "elbow_drive": ("S", j.beta),
        "elbow_triangle": ("E", 0.0), "wrist": ("W", 0.0),
        "rod_elbow": ("C", j.alpha), "rod_level1": ("P1", j.alpha), "rod_level2": ("Q2", j.beta),
    }
    out: dict[str, Matrix] = {"base": IDENTITY}
    for group, (pivot, theta) in placement.items():
        r, z = p[pivot] if pivot else (0.0, 0.0)
        out[group] = _matmul(_matmul(rz, _t(r, z)), _rx(theta))
    return {g: out[g] for g in GROUPS}
