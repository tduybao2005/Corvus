"""Arm links and their drive parts, each drawn in its group frame (robotarm.linkage.GROUPS): origin on the pivot,
+Y along the link, X along the joint axis (= turret x). Every part lives in its own x-plane (layout.arm_planes).

Bearings: every 608 seat opens outward with its shoulder inward; the Ø8 shafts carry spacers that push the inner
races inward, so each rotating body is held between its outermost bearings (stacks: assembly.shaft_stacks).
  S: shoulder_pulley + upper_arm (2 x 608 in the upper-arm hub); elbow_crank (608) + elbow_pulley (608).
  E: upper_arm (2 x 608); elbow_triangle (608); forearm (608) + elbow_lever (608).
  W: forearm (2 x 608); wrist_plate cheeks (608 each).
"""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Location, Plane, Pos, Rot

from ..layout import (ENDSTOP_FLAG_HALF_MM, ENDSTOP_FLAG_R_MM, arm_planes, driven_clamp_local_deg)
from ..params import ArmGeometry, Drive, StructureParams, gt2_pd
from ..specs import B608
from .common import (BELT_CLAMP_MM, CLEAR, GT2_GROOVE_R_MM, GT2_OD_REDUCTION_MM, INSERT, belt_clamp_locations,
                     belt_lock_cut, box_tube, circle_pts, drop_slivers, gt2_ring, hull2d, yz_hole, yz_plate)

__all__ = ["upper_arm", "shoulder_pulley", "forearm", "elbow_lever", "elbow_pulley", "elbow_crank", "belt_clamp",
           "pulley_clamp_locations", "HUB_R_MM", "PULLEY_SCREW_PCD_MM", "LEVER_SCREW_PCD_MM"]

HUB_R_MM = StructureParams().ua_depth_mm / 2   # link hubs (= half the upper-arm depth)
RELIEF_D_MM = 14.0                # between 608 seats: clears the inner race, shoulders the outer race
PULLEY_BORE_D_MM = 14.0
PULLEY_WINDOWS = 6
PULLEY_WINDOW_D_MM = 18.0
PULLEY_WINDOW_R_MM = 34.0
PULLEY_SCREWS = 4                 # M3, pulley -> upper-arm hub / crank
PULLEY_SCREW_PCD_MM = 34.0
PULLEY_SCREW_START_DEG = 45.0
LEVER_SCREWS = 3                  # M3, lever -> forearm hub
LEVER_SCREW_PCD_MM = 33.0
LEVER_SCREW_START_DEG = 90.0
SCREW = "M3"
LEVER_BOSS_WALL_MM = 2.0          # lever boss across the rod_elbow plane: wall outside the M3 clearance holes
LEVER_BOSS_R_MM = LEVER_SCREW_PCD_MM / 2 + CLEAR[SCREW] / 2 + LEVER_BOSS_WALL_MM   # slim: crank rod passes
INSERT_DEPTH_MM = 6.0
CBORE_D_MM = 6.0
CBORE_DEPTH_MM = 3.0
FLAG_ROOT_IN_MM = 1.0             # flag starts this far inside the tooth OD
CRANK_BOSS_R_MM = 14.0            # crank boss spanning the planes between the crank plate and its 608
CRANK_PIN_R_MM = 9.0              # plate end around the M5 pin insert
PIN_INSERT = "M5"
CLAMP_GROOVE_PITCH_MM = 2.0


def _x_cyl(x0: float, x1: float, r: float, y: float = 0.0, z: float = 0.0):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def _seat(x0: float, x1: float, y: float = 0.0):
    return _x_cyl(x0, x1, B608.D / 2, y)


def _polar(deg: float, r: float) -> tuple[float, float]:
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


def _screw_yz(n: int, pcd: float, start_deg: float) -> list[tuple[float, float]]:
    return [_polar(start_deg + k * 360.0 / n, pcd / 2) for k in range(n)]


def _hub(x0: float, x1: float, y: float = 0.0, both_seats: bool = True):
    """Hub on a joint axis with 608 seats at its ends (open outward) and the relief bore between."""
    hub = _x_cyl(x0, x1, HUB_R_MM, y)
    hub -= _x_cyl(x0 - 1, x1 + 1, RELIEF_D_MM / 2, y)
    hub -= _seat(x0 - 1, x0 + B608.B, y)
    if both_seats:
        hub -= _seat(x1 - B608.B, x1 + 1, y)
    return hub


def _inserts(face_x: float, into: float, yz: list[tuple[float, float]], d: float, depth: float):
    """Blind holes from a face at face_x going `into` (+1/-1) along x."""
    a, b = (face_x - 0.01, face_x + depth) if into > 0 else (face_x - depth, face_x + 0.01)
    out = None
    for y, z in yz:
        h = _x_cyl(a, b, d / 2, y, z)
        out = h if out is None else out + h
    return out


def _clear_holes(x0: float, x1: float, yz: list[tuple[float, float]], cbore_face: float):
    """M3 clearance holes through [x0, x1] with counterbores from the face at cbore_face (= x0 or x1)."""
    out = None
    for y, z in yz:
        h = _x_cyl(x0 - 1, x1 + 1, CLEAR[SCREW] / 2, y, z)
        c0, c1 = (cbore_face - CBORE_DEPTH_MM, cbore_face + 1) if cbore_face == x1 else (cbore_face - 1,
                                                                                         cbore_face + CBORE_DEPTH_MM)
        h += _x_cyl(c0, c1, CBORE_D_MM / 2, y, z)
        out = h if out is None else out + h
    return out


# ---------------------------------------------------------------- links

def upper_arm(geo: ArmGeometry = ArmGeometry(), sp: StructureParams = StructureParams()):
    """Box link S -> E. The S hub also fills the gap to the shoulder pulley and takes its 4 x M3 inserts."""
    p = arm_planes()
    x0, x1 = p["upper_arm"]
    xp = p["shoulder_pulley"][1]
    tube = Pos((x0 + x1) / 2, 0, 0) * box_tube(geo.L2, sp.ua_depth_mm, sp.ua_width_mm, sp.wall_mm)
    out = tube + _x_cyl(xp, x1, HUB_R_MM) + _x_cyl(x0, x1, HUB_R_MM, geo.L2)
    out -= _x_cyl(xp - 1, x1 + 1, RELIEF_D_MM / 2) + _seat(xp - 1, xp + B608.B) + _seat(x1 - B608.B, x1 + 1)
    out -= _x_cyl(x0 - 1, x1 + 1, RELIEF_D_MM / 2, geo.L2) + _seat(x0 - 1, x0 + B608.B, geo.L2) \
        + _seat(x1 - B608.B, x1 + 1, geo.L2)
    out -= _inserts(xp, 1, _screw_yz(PULLEY_SCREWS, PULLEY_SCREW_PCD_MM, PULLEY_SCREW_START_DEG), INSERT[SCREW],
                    INSERT_DEPTH_MM)
    return out


def forearm(geo: ArmGeometry = ArmGeometry(), sp: StructureParams = StructureParams()):
    """Box link E -> W. At E one 608 (open -x) plus 3 x M3 inserts on the +x face for the elbow lever, which carries
    the second E bearing; at W a 608 at each end."""
    x0, x1 = arm_planes()["forearm"]
    tube = Pos((x0 + x1) / 2, 0, 0) * box_tube(geo.L3, sp.fa_depth_mm, sp.fa_width_mm, sp.wall_mm)
    out = tube + _x_cyl(x0, x1, HUB_R_MM) + _x_cyl(x0, x1, HUB_R_MM, geo.L3)
    out -= _x_cyl(x0 - 1, x1 + 1, RELIEF_D_MM / 2) + _seat(x0 - 1, x0 + B608.B)
    out -= _x_cyl(x0 - 1, x1 + 1, RELIEF_D_MM / 2, geo.L3) + _seat(x0 - 1, x0 + B608.B, geo.L3) \
        + _seat(x1 - B608.B, x1 + 1, geo.L3)
    out -= _inserts(x1, -1, _screw_yz(LEVER_SCREWS, LEVER_SCREW_PCD_MM, LEVER_SCREW_START_DEG), INSERT[SCREW],
                    INSERT_DEPTH_MM)
    return out


def _crank_plate(x0: float, x1: float, geo: ArmGeometry):
    """Plate in the crank plane from the axis to the crank pin at (y, z) = (-crank, 0)."""
    pts = circle_pts((0.0, 0.0), HUB_R_MM) + circle_pts((-geo.crank, 0.0), CRANK_PIN_R_MM)
    plate = yz_plate(hull2d(pts), x0, x1)
    return plate - yz_hole(-geo.crank, 0.0, INSERT[PIN_INSERT], x0 - 1, x1 + 1)


def elbow_lever(geo: ArmGeometry = ArmGeometry()):
    """Forearm group: boss over the rod_elbow plane + plate in the crank plane carrying pin R and the outer E 608."""
    p = arm_planes()
    xf = p["forearm"][1]
    xc0, xc1 = p["crank"]
    out = _x_cyl(xf, xc0, LEVER_BOSS_R_MM) + _crank_plate(xc0, xc1, geo)
    out -= _x_cyl(xf - 1, xc1 + 1, RELIEF_D_MM / 2) + _seat(xc1 - B608.B, xc1 + 1)
    out -= _clear_holes(xf, xc1, _screw_yz(LEVER_SCREWS, LEVER_SCREW_PCD_MM, LEVER_SCREW_START_DEG), xc1)
    return out


def elbow_crank(geo: ArmGeometry = ArmGeometry()):
    """Elbow-drive group: 608 boss (level_rods plane) reaching over to the crank plate (pin C) that the elbow pulley
    bolts to."""
    p = arm_planes()
    xb = p["level_rods"][0]
    xc0, xc1 = p["crank"]
    out = _x_cyl(xb, xc0, CRANK_BOSS_R_MM) + _crank_plate(xc0, xc1, geo)
    out -= _x_cyl(xb - 1, xc1 + 1, RELIEF_D_MM / 2) + _seat(xb - 1, xb + B608.B)
    out -= _inserts(xc1, -1, _screw_yz(PULLEY_SCREWS, PULLEY_SCREW_PCD_MM, PULLEY_SCREW_START_DEG), INSERT[SCREW],
                    INSERT_DEPTH_MM)
    return out


# ---------------------------------------------------------------- driven arm pulleys (Drive.arm_pulley_teeth)

def _r_od(drive: Drive) -> float:
    return (gt2_pd(drive.arm_pulley_teeth) - GT2_OD_REDUCTION_MM) / 2


def _plane_of(joint: str) -> str:
    if joint not in ("alpha", "beta"):
        raise ValueError(f"unknown arm joint {joint!r}")
    return "shoulder_pulley" if joint == "alpha" else "elbow_pulley"


def _pulley(joint: str, drive: Drive):
    x0, x1 = arm_planes()[_plane_of(joint)]
    w = x1 - x0
    r_od = _r_od(drive)
    clamp = driven_clamp_local_deg(joint)
    out = Pos(x0, 0, 0) * Rot(0, 90, 0) * gt2_ring(drive.arm_pulley_teeth, w, PULLEY_BORE_D_MM)
    r0 = r_od - FLAG_ROOT_IN_MM
    flag = Rot(clamp, 0, 0) * Pos((x0 + x1) / 2, (r0 + ENDSTOP_FLAG_R_MM) / 2, 0) * Box(
        w, ENDSTOP_FLAG_R_MM - r0, 2 * ENDSTOP_FLAG_HALF_MM)
    out += flag
    for k in range(PULLEY_WINDOWS):
        y, z = _polar(k * 360.0 / PULLEY_WINDOWS, PULLEY_WINDOW_R_MM)
        out -= _x_cyl(x0 - 1, x1 + 1, PULLEY_WINDOW_D_MM / 2, y, z)
    out -= belt_lock_cut(Plane.YZ.offset(x0), r_od, clamp, w)
    outer = x0 if joint == "alpha" else x1
    out -= _clear_holes(x0, x1, _screw_yz(PULLEY_SCREWS, PULLEY_SCREW_PCD_MM, PULLEY_SCREW_START_DEG), outer)
    return drop_slivers(out)


def shoulder_pulley(drive: Drive = Drive()):
    """Upper-arm group: driven full ring bolted to the upper-arm hub; belt lock + endstop flag opposite the motor
    at mid travel."""
    return _pulley("alpha", drive)


def elbow_pulley(drive: Drive = Drive()):
    """Elbow-drive group: driven full ring bolted to the crank; carries the outer S 608 of the elbow drive."""
    x0, x1 = arm_planes()["elbow_pulley"]
    out = _pulley("beta", drive)
    return drop_slivers(out - _seat(x1 - B608.B, x1 + 1))


def pulley_clamp_locations(joint: str, drive: Drive = Drive()) -> list[Location]:
    """Seated belt-clamp blocks of a driven arm pulley, in its group frame."""
    x0, x1 = arm_planes()[_plane_of(joint)]
    return belt_clamp_locations(Plane.YZ.offset(x0), _r_od(drive), driven_clamp_local_deg(joint), x1 - x0)


def belt_clamp():
    """Belt-lock block (frame: X tangential, +Y radially out, Z axial); GT2 grooves across both belt faces."""
    w, h, L = BELT_CLAMP_MM
    out = Box(w, h, L)
    n = int(h // CLAMP_GROOVE_PITCH_MM)
    for k in range(n):
        y = (k - (n - 1) / 2) * CLAMP_GROOVE_PITCH_MM
        for sx in (-1, 1):
            out -= Pos(sx * w / 2, y, 0) * Cylinder(GT2_GROOVE_R_MM, L + 1)
    return out
