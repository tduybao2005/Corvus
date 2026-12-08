"""Shared layout (stdlib only): base z-levels, arm x-planes and fixed pin/motor positions.

CAD parts, the assembly and the camera model all read these numbers, so parts line up by construction.
Frames: base/turret frame = world at yaw 0 (z=0 on the playing surface, +y toward the board, +x right).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import ArmGeometry, BoardParams, Drive, JointLimits, StructureParams, gt2_pd
from .electronics import encoder_depth_mm
from .specs import B6010, Bearing, MotorSpec, SwitchSpec

# GT2 pulley body (matches robotarm.cad.vendor.gt2_pulley_solid)
PULLEY_HUB_MM = 7.0             # set-screw hub between the motor and the toothed part
PULLEY_FLANGE_T_MM = 1.0
DRIVEN_EXTRA_W_MM = 1.0         # driven ring/pulley tooth width = belt width + this
SHAFT_END_CLEAR_MM = 1.0        # motor shaft end -> part above it

ENCODER_CLEAR_MM = 2.0          # encoder allowance bottom -> base flange top
BEARING_SHOULDER_MM = 3.0       # radial shoulder between the two 6010 seats
CLAMP_RING_T_MM = 6.0
CLAMP_RING_ID_UNDER_D_MM = 8.0  # clamp ring ID = bearing OD - this (bears on the outer race only)
PRELOAD_T_MM = 4.0
PRELOAD_GAP_MM = 0.5            # hub bottom sits above the preload plate so the screws pull the races together
COLLAR_D_MM = 58.0              # turret collar on the upper inner race

PLANE_GAP_MM = 1.0              # running clearance between neighbouring arm planes
ROD_PLANE_T_MM = 7.0            # rod end / fixed plate thickness (625 width 5 + 2)
ROD_PIN_HEAD_D_MM = 9.5         # rod pins: ISO 7380 M5 button head, seated on the 625 inner race
ROD_PIN_HEAD_H_MM = 2.75
ROD_PIN_HEAD_SUNK_MM = 1.5      # head seat below its rod plane's edge: eye running clearance 0.5 + 625 lip 1.0
LEVEL_RODS_GAP_MM = max(PLANE_GAP_MM, ROD_PIN_HEAD_H_MM - ROD_PIN_HEAD_SUNK_MM + PLANE_GAP_MM)  # level-rod heads face
#                                 the forearm plane and sweep past it as beta turns
ARM_MOTOR_PHI_DEG = 30.0        # arm motors sit behind and this far below the shoulder axis
HOME_OVERTRAVEL_DEG = 2.0       # endstops trigger this far beyond the lower joint limit
ARM_RIM_R_MM = (gt2_pd(Drive().arm_pulley_teeth) - 0.508) / 2   # tooth OD radius of the driven arm pulleys
ARM_ENDSTOP_R_MM = ARM_RIM_R_MM + 13.6   # arm endstop switch centre radius from S (body clears the driven rim)
ENDSTOP_FLAG_R_MM = ARM_RIM_R_MM + 18.6  # outer radius of the flag on each driven pulley
ENDSTOP_FLAG_HALF_MM = 1.5      # flag half-thickness (tangential)


@dataclass(frozen=True)
class BaseParams:
    od_mm: float = 270.0
    wall_mm: float = 6.0
    ribs: int = 8
    flange_in_mm: float = 30.0
    flange_t_mm: float = 10.0
    bolt_n: int = 8
    bolt_pcd_mm: float = 240.0
    bolt_d_mm: float = 6.5
    bearing: Bearing = B6010
    bearing_spacing_mm: float = 50.0
    clamp_screws: int = 6
    hub_od_mm: float = 50.0
    hub_id_mm: float = 36.0
    deck_d_mm: float = 260.0
    deck_t_mm: float = 10.0
    encoder_clear_mm: float = 2.0  # base encoder bridge bottom above the floor flange
    height_mm: float = 115.0       # table top -> top plate top (= base motor mounting face); minimum, see base_height_mm
    top_plate_t_mm: float = 10.0
    shelf_t_mm: float = 6.0


@dataclass(frozen=True)
class TurretParams:
    tower_gap_mm: float = 138.0    # between the inner faces of the two towers (fits the 48x36 / 44x32 links)
    tower_wall_mm: float = 4.0
    shaft_d_mm: float = 8.0
    shaft_clear_mm: float = 0.1


@dataclass(frozen=True)
class BaseLevels:
    bottom_z: float
    flange_top_z: float
    clamp_ring_z: tuple[float, float]
    preload_z: tuple[float, float]
    hub_bottom_z: float
    bearing_z: tuple[float, float]           # centres, lower then upper
    top_plate_bottom_z: float
    motor_face_z: float                      # = top plate top
    shelf_top_z: float
    motor_shaft_top_z: float
    pulley_teeth_z: tuple[float, float]      # 30T on the base motor
    belt_z: float
    ring_z: tuple[float, float]              # 240T teeth
    deck_bottom_z: float
    deck_top_z: float


def base_height_mm(bp: BaseParams = BaseParams(), motor: MotorSpec = MotorSpec()) -> float:
    """Table top -> base motor mounting face: bp.height_mm, raised when the base motor (hanging under that face) plus
    its rear-shaft encoder would come within encoder_clear_mm of the floor flange (final review finding #4)."""
    return max(bp.height_mm, bp.flange_t_mm + bp.encoder_clear_mm + encoder_depth_mm(motor))


def base_levels(bp: BaseParams = BaseParams(), motor: MotorSpec = MotorSpec(), board: BoardParams = BoardParams(),
                sp: StructureParams = StructureParams()) -> BaseLevels:
    bottom = -board.board_thickness_mm
    top = bottom + base_height_mm(bp, motor)
    upper = top - bp.bearing.B / 2
    lower = upper - bp.bearing_spacing_mm
    lower_bottom = lower - bp.bearing.B / 2
    shaft_base = top + motor.pilot_h_mm
    teeth0 = shaft_base + PULLEY_HUB_MM + PULLEY_FLANGE_T_MM
    belt = teeth0 + sp.belt_width_mm / 2
    ring_w = sp.belt_width_mm + DRIVEN_EXTRA_W_MM
    shaft_top = shaft_base + motor.shaft_len_mm
    deck_bottom = shaft_top + SHAFT_END_CLEAR_MM
    return BaseLevels(
        bottom_z=bottom, flange_top_z=bottom + bp.flange_t_mm,
        clamp_ring_z=(lower_bottom - CLAMP_RING_T_MM, lower_bottom),
        preload_z=(lower_bottom - PRELOAD_T_MM, lower_bottom),
        hub_bottom_z=lower_bottom + PRELOAD_GAP_MM,
        bearing_z=(lower, upper), top_plate_bottom_z=top - bp.top_plate_t_mm, motor_face_z=top,
        shelf_top_z=top + bp.shelf_t_mm, motor_shaft_top_z=shaft_top,
        pulley_teeth_z=(teeth0, teeth0 + sp.belt_width_mm), belt_z=belt,
        ring_z=(belt - ring_w / 2, belt + ring_w / 2),
        deck_bottom_z=deck_bottom, deck_top_z=deck_bottom + bp.deck_t_mm,
    )


def arm_planes(tp: TurretParams = TurretParams(), motor: MotorSpec = MotorSpec(), sp: StructureParams = StructureParams()
               ) -> dict[str, tuple[float, float]]:
    """x-extent of every part plane along the shoulder axis (turret frame), left to right."""
    belt_x = belt_plane_x(tp, motor, sp)
    w = sp.belt_width_mm + DRIVEN_EXTRA_W_MM
    out: dict[str, tuple[float, float]] = {"shoulder_pulley": (-belt_x - w / 2, -belt_x + w / 2)}
    x = -belt_x + w / 2
    for name, t in (("upper_arm", sp.ua_width_mm), ("fixed", ROD_PLANE_T_MM), ("level_rods", ROD_PLANE_T_MM),
                    ("forearm", sp.fa_width_mm), ("rod_elbow", ROD_PLANE_T_MM)):
        x += LEVEL_RODS_GAP_MM if name == "forearm" else PLANE_GAP_MM
        out[name] = (x, x + t)
        x += t
    x += PLANE_GAP_MM
    out["crank"] = (x, belt_x - w / 2)
    out["elbow_pulley"] = (belt_x - w / 2, belt_x + w / 2)
    return out


def tower_inner_x(tp: TurretParams = TurretParams()) -> float:
    return tp.tower_gap_mm / 2


def motor_face_x(tp: TurretParams = TurretParams()) -> float:
    return tp.tower_gap_mm / 2 + tp.tower_wall_mm


def belt_plane_x(tp: TurretParams = TurretParams(), motor: MotorSpec = MotorSpec(),
                 sp: StructureParams = StructureParams()) -> float:
    """|x| of the arm belt centre plane: 20T pulley on the inward-pointing motor shaft."""
    return motor_face_x(tp) - motor.pilot_h_mm - PULLEY_HUB_MM - PULLEY_FLANGE_T_MM - sp.belt_width_mm / 2


def _side_sign(side: str) -> float:
    if side not in ("left", "right"):
        raise ValueError(f"side must be 'left' or 'right', got {side!r}")
    return -1.0 if side == "left" else 1.0


def shoulder_yz(geo: ArmGeometry = ArmGeometry()) -> tuple[float, float]:
    return geo.shoulder_fwd, geo.shoulder_z


def arm_motor_center(side: str, geo: ArmGeometry = ArmGeometry(), drive: Drive = Drive(),
                     tp: TurretParams = TurretParams()) -> tuple[float, float, float]:
    """Motor mounting-face centre: left tower drives the shoulder, right tower the elbow."""
    s = _side_sign(side)
    sy, sz = shoulder_yz(geo)
    phi = math.radians(ARM_MOTOR_PHI_DEG)
    return s * motor_face_x(tp), sy - drive.cd_arm_mm * math.cos(phi), sz - drive.cd_arm_mm * math.sin(phi)


def motor_slot_dir_yz() -> tuple[float, float]:
    """Unit (y, z) direction in which an arm motor moves to tension its belt (away from S)."""
    phi = math.radians(ARM_MOTOR_PHI_DEG)
    return -math.cos(phi), -math.sin(phi)


def arm_motor_axes_yz(side: str) -> tuple[tuple[float, float], tuple[float, float]]:
    """World (y, z) directions of an arm motor's own x and y axes (MotorSpec frame; shaft +z points inward).

    The motor's y axis lies along its tension slot, like the base motor's, so the slotted M5 holes sit at 45 deg to
    the slotted pilot (4.4 mm walls; a square aligned with y/z left ~0.06 mm at phi = 30 deg) and the two
    encoder-bridge holes on the motor x axis lie across the slot."""
    s = _side_sign(side)
    dy, dz = motor_slot_dir_yz()
    return (dz, -dy), (-s * dy, -s * dz)


P1_LOCAL: tuple[float, float] = (ArmGeometry().level_arm * math.cos(math.radians(ArmGeometry().u1_deg)),
                                 ArmGeometry().level_arm * math.sin(math.radians(ArmGeometry().u1_deg)))


def p1_local(geo: ArmGeometry = ArmGeometry()) -> tuple[float, float]:
    """Fixed level pin P1 relative to S, as (r, z)."""
    a = math.radians(geo.u1_deg)
    return geo.level_arm * math.cos(a), geo.level_arm * math.sin(a)


def driven_clamp_local_deg(joint: str, limits: JointLimits = JointLimits()) -> float:
    """Belt-clamp angle on a driven arm pulley, relative to its link direction: opposite the motor at mid-travel."""
    motor_dir = 180.0 + ARM_MOTOR_PHI_DEG
    lo, hi = limits.alpha if joint == "alpha" else limits.beta if joint == "beta" else (None, None)
    if lo is None:
        raise ValueError(f"unknown arm joint {joint!r}")
    return (motor_dir + 180.0 - (lo + hi) / 2) % 360.0


def endstop_lead_deg(r_contact: float, trigger_half: float, sw: SwitchSpec = SwitchSpec()) -> float:
    """Angle between a switch's radial centre line and a radial trigger's centre line when the trigger first
    touches the lever (lever on the side the trigger comes from). r_contact = innermost radius where both overlap."""
    lever_face = sw.body_mm[1] / 2 + sw.lever_offset_mm + sw.lever_t_mm / 2
    return math.degrees(math.asin(lever_face / r_contact) + math.asin(trigger_half / r_contact))


def switch_lever_r_range(r_centre: float, sw: SwitchSpec = SwitchSpec()) -> tuple[float, float]:
    """Radial extent of the lever of a switch mounted long side radial, its +x end outward."""
    return r_centre + sw.body_mm[0] / 2 - sw.lever_len_mm, r_centre + sw.body_mm[0] / 2


def arm_endstop_angle_deg(joint: str, limits: JointLimits = JointLimits(), drive: Drive = Drive()) -> float:
    """Arm-plane angle (from +y toward +z, about S) of the arm endstop switch's centre line.

    The flag rides on the pulley at the belt-clamp angle and reaches the switch from above (joint decreasing);
    it first touches the lever at lower limit - HOME_OVERTRAVEL_DEG."""
    lo = limits.alpha[0] if joint == "alpha" else limits.beta[0]
    r_flag_in = (gt2_pd(drive.arm_pulley_teeth) - 0.508) / 2 - 1.0
    r_contact = max(switch_lever_r_range(ARM_ENDSTOP_R_MM)[0], r_flag_in)
    lead = endstop_lead_deg(r_contact, ENDSTOP_FLAG_HALF_MM)
    return lo - HOME_OVERTRAVEL_DEG + driven_clamp_local_deg(joint, limits) - lead


def arm_endstop_yz(joint: str, geo: ArmGeometry = ArmGeometry(), limits: JointLimits = JointLimits()
                   ) -> tuple[float, float]:
    """(y, z) of the arm endstop switch centre, ARM_ENDSTOP_R_MM from S."""
    a = math.radians(arm_endstop_angle_deg(joint, limits))
    sy, sz = shoulder_yz(geo)
    return sy + ARM_ENDSTOP_R_MM * math.cos(a), sz + ARM_ENDSTOP_R_MM * math.sin(a)


def ring_od(drive: Drive = Drive()) -> float:
    return gt2_pd(drive.ring_teeth) - 0.508
