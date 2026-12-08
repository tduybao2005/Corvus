"""Turret: deck with integral 240T ring and hollow hub, hub preload plate, shoulder towers, level bracket,
arm endstop mount. Drawn in the turret frame (= world at yaw 0).

Shoulder axis S at (y, z) = (shoulder_fwd, shoulder_z), along x. Left tower carries the shoulder motor,
right tower the elbow motor; both motors sit outside the towers with their shafts pointing inward.
"""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Location, Plane, Pos, Rot

from ..layout import (COLLAR_D_MM, DRIVEN_EXTRA_W_MM, HOME_OVERTRAVEL_DEG, PLANE_GAP_MM, BaseParams, TurretParams,
                      arm_endstop_angle_deg, arm_endstop_yz, arm_motor_axes_yz, arm_planes, base_levels, belt_plane_x, endstop_lead_deg,
                      motor_face_x, motor_slot_dir_yz, p1_local, ring_od, shoulder_yz, switch_lever_r_range,
                      tower_inner_x)
from ..layout import arm_motor_center as _arm_motor_center
from ..params import ArmGeometry, Drive, JointLimits, StructureParams
from ..specs import MotorSpec, SwitchSpec, encoder_bridge_holes
from .base import ENDSTOP_SCREW_X_MM, SHELF_BOLTS, YAW_ENDSTOP_R_MM, YAW_SWITCH_DEG, _endstop_block
from .common import (CLEAR, INSERT, SELF_TAP, belt_clamp_locations, belt_lock_cut, circle_pts, gt2_ring, hull2d, yz_hole,
                     yz_plate)

__all__ = ["TurretParams", "turret_deck", "hub_preload_plate", "shoulder_tower", "level_bracket",
           "arm_endstop_mount", "arm_motor_center", "yaw_lug_local_deg", "tower_foot_holes", "bracket_foot_holes",
           "arm_endstop_screws_yz", "ARM_ENDSTOP_STANDOFF_MM", "DECK_ACCESS_D_MM", "RING_CLAMP_LOCAL_DEG",
           "ring_clamp_locations", "arm_switch_location", "deck_access_xy", "tower_plate_holes"]

RING_FLANGE_OVER_MM = 1.5
PRELOAD_SCREWS = 4
PRELOAD_PCD_MM = 43.0
PRELOAD_PILOT_DEPTH_MM = 15.0
LUG_MM = (8.0, 8.0)                 # radial x tangential
LUG_BOTTOM_Z_MM = 112.0             # lug spans this .. deck bottom
DECK_INSERT_DEPTH_MM = 8.0
DECK_ACCESS_D_MM = 12.0             # hex-key access through the deck to the base-motor shelf bolts
RING_CLAMP_LOCAL_DEG = 90.0         # belt lock on the 240T ring, deck-local angle (from +x)

FOOT_T_MM = 6.0
FOOT_W_MM = 12.0                    # tower foot flange, inward from the tower inner face
TOWER_FOOT_Y = (-108.0, 60.0)
TOWER_FOOT_HOLES_Y = (-100.0, -50.0, 0.0, 50.0)
MOTOR_PLATE_MARGIN_MM = 5.0
BRIDGE_HEAD_CLEAR_MM = 5.0
BOSS_R_MM = 16.0
BOSS_OUT_MM = 8.0                   # shaft boss beyond the tower's outer face
SET_SCREW = "M3"
PILOT_CLEAR_MM = 0.2                # same as the motor plate coupon
GUSSET_T_MM = 5.0
GUSSET_TOP_Z_OFFSET_MM = 28.0       # inner gussets reach this far above the deck top
TOWER_GUSSETS_Y = (-80.0, 30.0)
FRONT_FLANGE_Y = (-40.0, -35.0)     # outer stiffening flange between the boss and the motor
FRONT_FLANGE_D_MM = 14.0
FRONT_FLANGE_TOP_Z_MM = 228.0
ENDSTOP_PAD_R_MM = 22.0

BRACKET_HUB_R_MM = 14.0
BRACKET_PIN_R_MM = 10.0
BRACKET_FOOT_EXT_MM = 10.0          # foot beyond each face of the fixed plane
BRACKET_FOOT_Y = (-35.0, 25.0)
BRACKET_FOOT_HOLES_Y = (-25.0, 15.0)
PIN_INSERT = "M5"


def arm_motor_center(side: str, geo: ArmGeometry = ArmGeometry(), drive: Drive = Drive()
                     ) -> tuple[float, float, float]:
    return _arm_motor_center(side, geo, drive)


def yaw_lug_local_deg(limits: JointLimits = JointLimits()) -> float:
    """Deck-local angle (from +x) of the lug that hits the yaw switch just past +yaw_max.

    World angle of a deck point = local angle - yaw (positive yaw turns +y toward +x). The lug first touches the
    switch lever, which faces it, HOME_OVERTRAVEL_DEG past the limit."""
    r_contact = max(switch_lever_r_range(YAW_ENDSTOP_R_MM)[0], YAW_ENDSTOP_R_MM - LUG_MM[0] / 2)
    lead = endstop_lead_deg(r_contact, LUG_MM[1] / 2)
    return YAW_SWITCH_DEG + limits.yaw[1] + HOME_OVERTRAVEL_DEG + lead


def deck_access_xy() -> list[tuple[float, float]]:
    """Deck-local access holes on -y at the radii of the shelf bolts (turn the deck to line one up)."""
    radii = sorted({round(math.hypot(x, y), 6) for x, y in SHELF_BOLTS})
    return [(0.0, -r) for r in radii]


def _ring_lock_plane(bp: BaseParams = BaseParams()) -> tuple[Plane, float]:
    r0, r1 = base_levels(bp).ring_z
    return Plane.XY.offset(r0), r1 - r0


def ring_clamp_locations(bp: BaseParams = BaseParams(), drive: Drive = Drive()) -> list[Location]:
    """Seated belt-clamp blocks of the 240T ring (deck frame)."""
    plane, h = _ring_lock_plane(bp)
    return belt_clamp_locations(plane, ring_od(drive) / 2, RING_CLAMP_LOCAL_DEG, h)


def tower_foot_holes(tp: TurretParams = TurretParams()) -> list[tuple[float, float]]:
    x = tower_inner_x(tp) - FOOT_W_MM / 2
    return [(s * x, y) for s in (-1, 1) for y in TOWER_FOOT_HOLES_Y]


def bracket_foot_holes() -> list[tuple[float, float]]:
    x0, x1 = arm_planes()["fixed"]
    xs = (x0 - BRACKET_FOOT_EXT_MM / 2, x1 + BRACKET_FOOT_EXT_MM / 2)
    return [(x, y) for x in xs for y in BRACKET_FOOT_HOLES_Y]


def turret_deck(bp: BaseParams = BaseParams(), drive: Drive = Drive(), sp: StructureParams = StructureParams()):
    lv = base_levels(bp)
    zd0, zd1 = lv.deck_bottom_z, lv.deck_top_z
    deck = Pos(0, 0, (zd0 + zd1) / 2) * Cylinder(bp.deck_d_mm / 2, bp.deck_t_mm)
    r0, r1 = lv.ring_z
    ring = Pos(0, 0, r0) * gt2_ring(drive.ring_teeth, r1 - r0, 0.0)
    ring_r = ring.bounding_box().size.X / 2
    flange = Pos(0, 0, (r1 + zd0) / 2) * Cylinder(ring_r + RING_FLANGE_OVER_MM, zd0 - r1)
    collar = Pos(0, 0, (lv.motor_face_z + r0) / 2) * Cylinder(COLLAR_D_MM / 2, r0 - lv.motor_face_z)
    hub = Pos(0, 0, (lv.hub_bottom_z + lv.motor_face_z) / 2) * Cylinder(bp.hub_od_mm / 2,
                                                                       lv.motor_face_z - lv.hub_bottom_z)
    a = math.radians(yaw_lug_local_deg())
    lug = Pos(YAW_ENDSTOP_R_MM * math.cos(a), YAW_ENDSTOP_R_MM * math.sin(a), (LUG_BOTTOM_Z_MM + zd0) / 2) \
        * Rot(0, 0, math.degrees(a)) * Box(LUG_MM[0], LUG_MM[1], zd0 - LUG_BOTTOM_Z_MM + 0.5)
    out = deck + ring + flange + collar + hub + lug
    out -= Cylinder(bp.hub_id_mm / 2, 400)
    for k in range(PRELOAD_SCREWS):
        t = 2 * math.pi * (k + 0.5) / PRELOAD_SCREWS
        out -= Pos(PRELOAD_PCD_MM / 2 * math.cos(t), PRELOAD_PCD_MM / 2 * math.sin(t),
                   lv.hub_bottom_z + PRELOAD_PILOT_DEPTH_MM / 2) * Cylinder(SELF_TAP["M4"] / 2, PRELOAD_PILOT_DEPTH_MM)
    for x, y in tower_foot_holes() + bracket_foot_holes():
        out -= Pos(x, y, zd1 - DECK_INSERT_DEPTH_MM / 2) * Cylinder(INSERT["M4"] / 2, DECK_INSERT_DEPTH_MM + 0.01)
    for x, y in deck_access_xy():
        out -= Pos(x, y, (zd0 + zd1) / 2) * Cylinder(DECK_ACCESS_D_MM / 2, zd1 - zd0)
    plane, h = _ring_lock_plane(bp)
    out -= belt_lock_cut(plane, ring_od(drive) / 2, RING_CLAMP_LOCAL_DEG, h)
    return out



def hub_preload_plate(bp: BaseParams = BaseParams()):
    """Pulls the hub down onto the lower inner race; the collar bears on the upper inner race."""
    lv = base_levels(bp)
    z0, z1 = lv.preload_z
    plate = Pos(0, 0, (z0 + z1) / 2) * (Cylinder(COLLAR_D_MM / 2, z1 - z0) - Cylinder(bp.hub_id_mm / 2, z1 - z0 + 2))
    for k in range(PRELOAD_SCREWS):
        t = 2 * math.pi * (k + 0.5) / PRELOAD_SCREWS
        plate -= Pos(PRELOAD_PCD_MM / 2 * math.cos(t), PRELOAD_PCD_MM / 2 * math.sin(t), (z0 + z1) / 2) * Cylinder(
            CLEAR["M4"] / 2, z1 - z0 + 2)
    return plate


def _side(side: str) -> float:
    if side not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    return -1.0 if side == "left" else 1.0


def _x_span(s: float, a: float, b: float) -> tuple[float, float]:
    """x-range of [a, b] (given for the right side, |x|) mirrored to side s."""
    return (a, b) if s > 0 else (-b, -a)


def arm_endstop_screws_yz(side: str, geo: ArmGeometry = ArmGeometry()) -> list[tuple[float, float]]:
    """Mount screws on a radial line through the switch centre (long side radial from S)."""
    joint = "alpha" if side == "left" else "beta"
    ey, ez = arm_endstop_yz(joint, geo)
    sy, sz = shoulder_yz(geo)
    r = math.hypot(ey - sy, ez - sz)
    uy, uz = (ey - sy) / r, (ez - sz) / r
    return [(ey + k * ENDSTOP_SCREW_X_MM * uy, ez + k * ENDSTOP_SCREW_X_MM * uz) for k in (-1, 1)]


PlateHole = tuple[str, float, float, float, "tuple[float, float] | None", float]   # name, u, v, d, slot dir, slot half


def tower_plate_holes(side: str, geo: ArmGeometry = ArmGeometry(), motor: MotorSpec = MotorSpec(),
                      drive: Drive = Drive(), tp: TurretParams = TurretParams()) -> list[PlateHole]:
    """Every hole through a tower web, (y, z): shaft bore, motor pilot + 4 M5 + 2 encoder-bridge M4 (all slotted
    +/-motor_slot along the tension direction) and the 2 arm-endstop M3 screws."""
    _, my, mz = _arm_motor_center(side, geo, drive, tp)
    d, slot = motor_slot_dir_yz(), drive.motor_slot_mm
    (xy, xz), (yy, yz) = arm_motor_axes_yz(side)

    def at(u: float, v: float) -> tuple[float, float]:
        return my + u * xy + v * yy, mz + u * xz + v * yz

    sy, sz = shoulder_yz(geo)
    hp = motor.hole_pitch_mm / 2
    holes: list[PlateHole] = [("shaft", sy, sz, tp.shaft_d_mm + tp.shaft_clear_mm, None, 0.0),
                              ("pilot", my, mz, motor.pilot_d_mm + PILOT_CLEAR_MM, d, slot)]
    holes += [("screw", *at(a * hp, b * hp), CLEAR["M5"], d, slot) for a in (-1, 1) for b in (-1, 1)]
    holes += [("bridge", *at(u, v), CLEAR["M4"], d, slot) for u, v in encoder_bridge_holes(motor)]
    holes += [("endstop", py, pz, CLEAR["M3"], None, 0.0) for py, pz in arm_endstop_screws_yz(side, geo)]
    return holes


def shoulder_tower(side: str, geo: ArmGeometry = ArmGeometry(), motor: MotorSpec = MotorSpec(), drive: Drive = Drive(),
                   tp: TurretParams = TurretParams()):
    s = _side(side)
    lv = base_levels()
    zf = lv.deck_top_z
    xi, xo = tower_inner_x(tp), motor_face_x(tp)
    sy, sz = shoulder_yz(geo)
    _, my, mz = _arm_motor_center(side, geo, drive, tp)
    dy, dz = motor_slot_dir_yz()
    (xy, xz), (yy, yz) = arm_motor_axes_yz(side)
    f = motor.flange_mm / 2 + MOTOR_PLATE_MARGIN_MM
    motor_pts: list[tuple[float, float]] = []
    for t in (-drive.motor_slot_mm, drive.motor_slot_mm):     # flange + margin and bridge heads at both slot ends
        cy, cz = my + t * dy, mz + t * dz
        motor_pts += [(cy + a * f * xy + b * f * yy, cz + a * f * xz + b * f * yz) for a in (-1, 1) for b in (-1, 1)]
        for u, v in encoder_bridge_holes(motor):
            motor_pts += circle_pts((cy + u * xy + v * yy, cz + u * xz + v * yz), BRIDGE_HEAD_CLEAR_MM)
    joint = "alpha" if side == "left" else "beta"
    ey, ez = arm_endstop_yz(joint, geo)
    pts = [(TOWER_FOOT_Y[0], zf), (TOWER_FOOT_Y[1], zf), (TOWER_FOOT_Y[1], zf + FOOT_T_MM)]
    pts += [(y, max(zf, z)) for y, z in motor_pts]
    pts += circle_pts((sy, sz), BOSS_R_MM) + circle_pts((ey, ez), ENDSTOP_PAD_R_MM)
    web = yz_plate(hull2d(pts), *_x_span(s, xi, xo))
    fx0, fx1 = _x_span(s, xi - FOOT_W_MM, xi)
    web += Pos((fx0 + fx1) / 2, sum(TOWER_FOOT_Y) / 2, zf + FOOT_T_MM / 2) * Box(
        FOOT_W_MM, TOWER_FOOT_Y[1] - TOWER_FOOT_Y[0], FOOT_T_MM)
    gz1 = zf + GUSSET_TOP_Z_OFFSET_MM
    for gy in TOWER_GUSSETS_Y:
        web += Pos((fx0 + fx1) / 2, gy, (zf + gz1) / 2) * Box(FOOT_W_MM, GUSSET_T_MM, gz1 - zf)
    ox0, ox1 = _x_span(s, xo - 0.5, xo + FRONT_FLANGE_D_MM)
    web += Pos((ox0 + ox1) / 2, sum(FRONT_FLANGE_Y) / 2, (zf + FRONT_FLANGE_TOP_Z_MM) / 2) * Box(
        ox1 - ox0, FRONT_FLANGE_Y[1] - FRONT_FLANGE_Y[0], FRONT_FLANGE_TOP_Z_MM - zf)
    bx0, bx1 = _x_span(s, xo - 0.5, xo + BOSS_OUT_MM)
    web += Pos((bx0 + bx1) / 2, sy, sz) * Rot(0, 90, 0) * Cylinder(BOSS_R_MM * 0.7, bx1 - bx0)
    # holes
    web -= Pos(sum(_x_span(s, xo, xo + BOSS_OUT_MM)) / 2, sy, sz + BOSS_R_MM) * Cylinder(SELF_TAP[SET_SCREW] / 2,
                                                                                        2 * BOSS_R_MM * 0.7)
    for name, y, z, dia, sdir, half in tower_plate_holes(side, geo, motor, drive, tp):
        x0, x1 = _x_span(s, xi - FOOT_W_MM - 1, xo + BOSS_OUT_MM + 1) if name == "shaft" else _x_span(s, xi - 1, xo + 1)
        web -= yz_hole(y, z, dia, x0, x1, sdir, half)
    for x, y in tower_foot_holes(tp):
        if (x > 0) == (s > 0):
            web -= Pos(x, y, zf + FOOT_T_MM / 2) * Cylinder(CLEAR["M4"] / 2, FOOT_T_MM + 2)
    return web


def level_bracket(geo: ArmGeometry = ArmGeometry(), tp: TurretParams = TurretParams()):
    """Fixed plate in the 'fixed' plane: bore on the shoulder shaft, M5 insert for pin P1, foot bolted to the deck."""
    x0, x1 = arm_planes()["fixed"]
    zf = base_levels().deck_top_z
    sy, sz = shoulder_yz(geo)
    pr, pz = p1_local(geo)
    p1 = (sy + pr, sz + pz)
    pts = circle_pts((sy, sz), BRACKET_HUB_R_MM) + circle_pts(p1, BRACKET_PIN_R_MM)
    pts += [(BRACKET_FOOT_Y[0], zf), (BRACKET_FOOT_Y[1], zf)]
    plate = yz_plate(hull2d(pts), x0, x1)
    fx0, fx1 = x0 - BRACKET_FOOT_EXT_MM, x1 + BRACKET_FOOT_EXT_MM
    plate += Pos((fx0 + fx1) / 2, sum(BRACKET_FOOT_Y) / 2, zf + FOOT_T_MM / 2) * Box(
        fx1 - fx0, BRACKET_FOOT_Y[1] - BRACKET_FOOT_Y[0], FOOT_T_MM)
    plate -= yz_hole(sy, sz, tp.shaft_d_mm + tp.shaft_clear_mm, x0 - 1, x1 + 1)
    plate -= yz_hole(p1[0], p1[1], INSERT[PIN_INSERT], x0 - 1, x1 + 1)
    for x, y in bracket_foot_holes():
        plate -= Pos(x, y, zf + FOOT_T_MM / 2) * Cylinder(CLEAR["M4"] / 2, FOOT_T_MM + 2)
    return plate


ARM_ENDSTOP_STANDOFF_MM = TurretParams().tower_gap_mm / 2 - (belt_plane_x() + (StructureParams().belt_width_mm + DRIVEN_EXTRA_W_MM) / 2) \
    - PLANE_GAP_MM


def arm_switch_location(joint: str, geo: ArmGeometry = ArmGeometry(), tp: TurretParams = TurretParams(),
                        sw: SwitchSpec = SwitchSpec()) -> Location:
    """Placement of an arm KW11 (vendor.switch_solid frame) on its mount block on the tower's inner face: long side
    radial from S, lever on the side of increasing joint angle (the pulley flag comes down onto it)."""
    if joint not in ("alpha", "beta"):
        raise ValueError(f"unknown arm joint {joint!r}")
    xi = tower_inner_x(tp)
    x0 = -xi + ARM_ENDSTOP_STANDOFF_MM if joint == "alpha" else xi - ARM_ENDSTOP_STANDOFF_MM - sw.body_mm[2]
    ey, ez = arm_endstop_yz(joint, geo)
    a = math.radians(arm_endstop_angle_deg(joint))
    return Location(Plane(origin=(x0, ey, ez), x_dir=(0.0, math.cos(a), math.sin(a)), z_dir=(1.0, 0.0, 0.0)))


def arm_endstop_mount(sw: SwitchSpec = SwitchSpec()):
    """Spacer block on a tower's inner face; keeps the block itself clear of the driven-pulley plane."""
    return _endstop_block(ARM_ENDSTOP_STANDOFF_MM, sw)
