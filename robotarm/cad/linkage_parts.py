"""Parallelogram parts: rod ends (625 + glued Al tube), elbow triangle, wrist plate, rod gluing jig.

Rod pins: an M5 button-head screw (ISO 7380, low head: layout.LEVEL_RODS_GAP_MM) goes through the rod end's 625
from the rod-plane side into an M5 heat insert in the plate it is pinned to; a printed pin_spacer (assembly,
1.5 mm) sits between the inner race and the plate.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from build123d import Box, Cylinder, Pos, Rot

from ..layout import arm_planes
from ..params import ArmGeometry
from ..specs import B608, B625, Bearing
from .common import INSERT, circle_pts, hull2d, yz_hole, yz_plate

__all__ = ["RodEndParams", "rod_end", "tube_cut_length", "elbow_triangle", "wrist_plate", "rod_jig",
           "WRIST_MOUNT_XY"]

PIN_INSERT = "M5"
MOUNT_INSERT = "M3"
RELIEF_D_MM = 14.0
PLATE_HUB_R_MM = 16.0             # triangle / wrist cheek round the 608
PLATE_PIN_R_MM = 9.0              # round each M5 pin insert
SPACER_BOSS_R_MM = 14.0           # boss across the level_rods plane: spaces the plate from the forearm hub
ROD_EYE_R_MM = 11.0
ROD_EYE_T_MM = 6.0                # rod plane 7 minus 0.5 running clearance each side
ROD_LIP_D_MM = 12.0               # 625 seat lip (outer race only)
ROD_LIP_T_MM = 1.0
ROD_NECK_W_MM = 8.0
ROD_NECK_START_MM = 9.0           # neck from here to the spigot
SPIGOT_CLEAR_MM = 0.1             # spigot = tube ID - this (glue gap)
WRIST_LIP_T_MM = 1.0              # right cheek: 1 mm lip past its 608 seat
WRIST_BRIDGE_Y_MM = (0.0, 70.0)
WRIST_BRIDGE_Z_MM = (-36.0, -30.0)
WRIST_MOUNT_XY: tuple[tuple[float, float], ...] = ((-10.0, 25.0), (10.0, 25.0), (-10.0, 55.0), (10.0, 55.0))
JIG_BAR_MM = (20.0, 8.0)          # width, height
JIG_PAD_D_MM = 24.0
JIG_PAD_H_MM = 2.0


@dataclass(frozen=True)
class RodEndParams:
    bearing: Bearing = B625
    tube_od_mm: float = 8.0          # Al tube 8 x 1 (fits the 7 mm rod plane +/- the 1 mm gaps)
    tube_wall_mm: float = 1.0
    socket_depth_mm: float = 20.0    # spigot length inside the tube
    pin_to_socket_mm: float = 14.0   # pin centre -> tube end


def tube_cut_length(L: float, rp: RodEndParams = RodEndParams()) -> float:
    return L - 2 * rp.pin_to_socket_mm


def rod_end(rp: RodEndParams = RodEndParams()):
    """Own frame: eye on Z at the origin (z = 0..6, prints flat), rod along +Y. 625 seat from +z with a lip."""
    t = ROD_EYE_T_MM
    b = rp.bearing
    eye = Pos(0, 0, t / 2) * Cylinder(ROD_EYE_R_MM, t)
    y0, y1 = ROD_NECK_START_MM, rp.pin_to_socket_mm
    neck = Pos(0, (y0 + y1) / 2, t / 2) * Box(ROD_NECK_W_MM, y1 - y0, t)
    spig_d = rp.tube_od_mm - 2 * rp.tube_wall_mm - SPIGOT_CLEAR_MM
    spigot = Pos(0, y1 + rp.socket_depth_mm / 2, t / 2) * Rot(90, 0, 0) * Cylinder(spig_d / 2, rp.socket_depth_mm)
    out = eye + neck + spigot
    out -= Pos(0, 0, ROD_LIP_T_MM + (t - ROD_LIP_T_MM) / 2 + 0.5) * Cylinder(b.D / 2, t - ROD_LIP_T_MM + 1)
    out -= Pos(0, 0, t / 2) * Cylinder(ROD_LIP_D_MM / 2, t + 2)
    return out


def _x_cyl(x0: float, x1: float, r: float, y: float = 0.0, z: float = 0.0):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def _polar(deg: float, r: float) -> tuple[float, float]:
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


def _fixed_plate(pts: list[tuple[float, float]], pins: list[tuple[float, float]]):
    """Plate in the fixed plane with a through 608 seat at the origin, a spacer boss over the level_rods plane and
    M5 pin inserts."""
    p = arm_planes()
    x0, x1 = p["fixed"]
    xb = p["level_rods"][1]
    out = yz_plate(hull2d(pts), x0, x1) + _x_cyl(x1, xb, SPACER_BOSS_R_MM)
    out -= _x_cyl(x0 - 1, x1, B608.D / 2) + _x_cyl(x1 - 0.01, xb + 1, RELIEF_D_MM / 2)
    for y, z in pins:
        out -= yz_hole(y, z, INSERT[PIN_INSERT], x0 - 1, x1 + 1)
    return out


def elbow_triangle(geo: ArmGeometry = ArmGeometry()):
    """Elbow-triangle group (pivot E, never rotates): pins Q1 (level rod 1) and Q2 (level rod 2)."""
    q1, q2 = _polar(geo.u1_deg, geo.level_arm), _polar(geo.u2_deg, geo.level_arm)
    pts = circle_pts((0.0, 0.0), PLATE_HUB_R_MM) + circle_pts(q1, PLATE_PIN_R_MM) + circle_pts(q2, PLATE_PIN_R_MM)
    return _fixed_plate(pts, [q1, q2])


def wrist_plate(geo: ArmGeometry = ArmGeometry()):
    """Wrist group (pivot W, never rotates): left cheek in the fixed plane (pin W2), right cheek in the rod_elbow
    plane, bridge under the forearm with the gripper mount (4 x M3 inserts, centred over the TCP)."""
    p = arm_planes()
    xl0 = p["fixed"][0]
    xr0, xr1 = p["rod_elbow"][0], p["crank"][0]
    by0, by1 = WRIST_BRIDGE_Y_MM
    bz0, bz1 = WRIST_BRIDGE_Z_MM
    w2 = _polar(geo.u2_deg, geo.level_arm)
    rect = [(by0, bz0), (by1, bz0), (by1, bz1), (by0, bz1)]
    left = _fixed_plate(circle_pts((0.0, 0.0), PLATE_HUB_R_MM) + circle_pts(w2, PLATE_PIN_R_MM) + rect, [w2])
    right = yz_plate(hull2d(circle_pts((0.0, 0.0), PLATE_HUB_R_MM) + rect), xr0, xr1)
    right -= _x_cyl(xr0 - 1, xr1 - WRIST_LIP_T_MM, B608.D / 2) + _x_cyl(xr0, xr1 + 1, RELIEF_D_MM / 2)
    bridge = Pos((xl0 + xr1) / 2, (by0 + by1) / 2, (bz0 + bz1) / 2) * Box(xr1 - xl0, by1 - by0, bz1 - bz0)
    out = left + right + bridge
    for x, y in WRIST_MOUNT_XY:
        out -= Pos(x, y, (bz0 + bz1) / 2) * Cylinder(INSERT[MOUNT_INSERT] / 2, bz1 - bz0 + 2)
    return out


def rod_jig(geo: ArmGeometry = ArmGeometry(), rp: RodEndParams = RodEndParams()):
    """Bar with two raised pads exactly L apart; rod ends are screwed down on M5 inserts while the glue sets."""
    assert geo.L2 == geo.L3, "one jig serves all three rods only when L2 == L3"
    L = geo.L2
    w, h = JIG_BAR_MM
    m = JIG_PAD_D_MM / 2
    bar = Pos(0, L / 2, h / 2) * Box(w, L + 2 * m, h)
    out = bar
    for y in (0.0, L):
        out += Pos(0, y, h + JIG_PAD_H_MM / 2) * Cylinder(JIG_PAD_D_MM / 2, JIG_PAD_H_MM)
        out -= Pos(0, y, (h + JIG_PAD_H_MM) / 2) * Cylinder(INSERT[PIN_INSERT] / 2, h + JIG_PAD_H_MM + 2)
    return out
