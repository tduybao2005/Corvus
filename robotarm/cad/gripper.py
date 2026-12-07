"""Rack-and-pinion gripper on the wrist plate (wrist group frame: origin W, X = grip axis, +Y forward, Z up).

An MG90S hangs upside down through the top plate (tabs resting on it, M2 thread-forming screws into bosses).
Its spline drives a module-1 pinion (clamped with the trimmed horn by an M2 screw from below) that moves two
identical racks in opposite directions; each rack is screwed onto a jaw carriage sliding on two D4 steel rods
held in the housing end walls. TPU V-groove pads sit in pockets at the finger tips; the TCP is between them.

Print orientation: housing top face down, jaws inner face down, racks top face down, pinion either way.
"""
from __future__ import annotations

import math

from build123d import (Box, Compound, Cylinder, Location, Plane, Polygon, Pos, Rot, SlotOverall, extrude)

from ..gripper import preopen_mm
from ..params import ArmGeometry, GripperParams
from ..specs import ServoSpec
from .common import CLEAR, SELF_TAP, yz_hole
from .linkage_parts import WRIST_BRIDGE_Y_MM, WRIST_BRIDGE_Z_MM, WRIST_MOUNT_XY
from .vendor import servo_solid

__all__ = ["TCP_LOCAL", "PINION_XY", "spur_gear", "rack", "gripper_rack", "pinion", "jaw", "gripper_housing",
           "finger_pad", "gripper_parts", "servo_travel_deg", "servo_location", "guide_rod_length_mm",
           "guide_rod_locations"]

PRESSURE_DEG = 20.0
ADDENDUM = 1.0                    # x module
DEDENDUM = 1.25                   # x module
FLANK_STEPS = 8                   # involute samples per flank
TIP_STEPS = 3                     # interior points on the tip arc (odd: one lands on the tooth centre line)
ROOT_STEPS = 3
RACK_BACKLASH_MM = 0.15           # rack teeth thinner than nominal at the pitch line
PINION_T_MM = 6.0                 # = rack thickness
RACK_T_MM = PINION_T_MM
RACK_LEN_MM = 44.0
RACK_H_MM = 5.0                   # pitch line to rack back
RACK_SHIFT_PITCHES = 3            # rack span [-3p, L-3p] round the tooth space at its origin
RACK_GAP_MM = 1.0                 # rack above its carriage (the other rack passes over the carriage)
RACK_EAR_W_MM = 8.0               # ear behind the rack back, over its own carriage
RACK_FOOT_H_MM = 2.0              # foot under the rack, keyed into a 1 mm carriage pocket
RACK_FOOT_INSET_MM = 1.0
RACK_SEAT_FIT_MM = 0.1
RACK_SCREW_HALF_PITCH_MM = 3.0    # 2x M2 along x, centred on the carriage
RACK_SCREW = "M2"
RACK_CBORE_MM = (4.4, 2.0)        # diameter, depth from the rack top
RACK_PILOT_DEPTH_MM = 6.0
SERVO_BRIDGE_GAP_MM = 0.9         # servo body ahead of the wrist bridge
SERVO_CUT_CLEAR_MM = 0.3          # plate cutout round the servo body, per side
SERVO_SCREW = "M2"
SERVO_BOSS_D_MM = 6.0
BOSS_GAP_MM = 1.0                 # boss bottom above the pinion top
HORN_HUB_D_MM = 7.4               # pocket for the trimmed double-arm horn, from the pinion top
HORN_SLOT_MM = (15.0, 5.8)        # trimmed length, width
HORN_DEPTH_MM = 2.0
PINION_SCREW = "M2"
PINION_CBORE_MM = (4.5, 2.0)      # from the pinion bottom
PLATE_T_MM = 3.0
PLATE_MOUNT_EDGE_MM = 7.0         # plate edge behind the wrist mount screws
PLATE_FRONT_MM = 10.0             # plate / walls past the front rod
WALL_T_MM = 4.0
WALL_GAP_MM = 1.0                 # fully open carriage to end wall
CARRIAGE_W_MM = 13.0              # along x (rod bearing length)
CARRIAGE_END_MM = 2.0             # carriage beyond the finger (rear) and the far rack seat (front)
CARRIAGE_MIN_WALL_MM = 2.0        # round the rod bores
ROD_SPAN_MM = 48.0                # rear rod under the finger, front rod this far ahead
ROD_BORE_CLEAR_MM = 0.3
PAD_T_MM = 3.0
PAD_W_MM = 14.0
PAD_V_MOUTH_MM = 8.0
PAD_FIT_MM = 0.1                  # finger pocket round the pad (y, z)


def _tcp(geo: ArmGeometry) -> tuple[float, float, float]:
    return (0.0, geo.tool_fwd, -geo.tool_drop)


TCP_LOCAL = _tcp(ArmGeometry())
PINION_XY = (0.0, WRIST_BRIDGE_Y_MM[1] + ServoSpec().body_mm[1] / 2 + SERVO_BRIDGE_GAP_MM)
PREOPEN_MM = preopen_mm()


def _inv(a: float) -> float:
    return math.tan(a) - a


def _polar(r: float, a: float) -> tuple[float, float]:
    return (r * math.cos(a), r * math.sin(a))


def spur_gear(module: float, teeth: int, thickness: float, bore: float):
    """Involute spur gear on Z (z = 0..thickness), one tooth centred on +X; radial flanks below the base circle."""
    alpha = math.radians(PRESSURE_DEG)
    rp = module * teeth / 2
    ra, rf, rb = rp + ADDENDUM * module, rp - DEDENDUM * module, rp * math.cos(alpha)
    half0 = math.pi / (2 * teeth) + _inv(alpha)

    def half(r: float) -> float:            # tooth half-angle at radius r
        return half0 - (_inv(math.acos(rb / r)) if r > rb else 0.0)

    r_inv0 = max(rb, rf)
    flank = ([rf] if rf < rb else []) + [r_inv0 + (ra - r_inv0) * i / FLANK_STEPS for i in range(FLANK_STEPS + 1)]
    pitch = 2 * math.pi / teeth
    pts: list[tuple[float, float]] = []
    for k in range(teeth):
        c = k * pitch
        pts += [_polar(r, c - half(r)) for r in flank]
        ha = half(ra)
        pts += [_polar(ra, c - ha + 2 * ha * i / (TIP_STEPS + 1)) for i in range(1, TIP_STEPS + 1)]
        pts += [_polar(r, c + half(r)) for r in reversed(flank)]
        a0, a1 = c + half(rf), c + pitch - half(rf)
        pts += [_polar(rf, a0 + (a1 - a0) * i / (ROOT_STEPS + 1)) for i in range(1, ROOT_STEPS + 1)]
    gear = extrude(Polygon(*pts, align=None), thickness)
    if bore > 0:
        gear -= Cylinder(bore / 2, 3 * thickness)
    return gear


def rack(module: float, length: float, thickness: float, height: float):
    """Straight rack along X (x in [-length/2, length/2]), z = 0..thickness: pitch line y = 0, teeth toward +y
    (tips at y = module), back at y = -height. Teeth at (k + 1/2) pi m, so a tooth space is centred on x = 0."""
    p = math.pi * module
    tan_a = math.tan(math.radians(PRESSURE_DEG))
    y_root, y_tip = -DEDENDUM * module, ADDENDUM * module

    def half(y: float) -> float:
        return (p / 2 - RACK_BACKLASH_MM) / 2 - y * tan_a

    n = math.ceil(length / 2 / p) + 1
    pts = [(-(n + 1) * p, -height), (-(n + 1) * p, y_root)]
    for k in range(-n - 1, n + 1):
        xc = (k + 0.5) * p
        pts += [(xc - half(y_root), y_root), (xc - half(y_tip), y_tip), (xc + half(y_tip), y_tip),
                (xc + half(y_root), y_root)]
    pts += [((n + 1) * p, y_root), ((n + 1) * p, -height)]
    long_rack = extrude(Polygon(*reversed(pts), align=None), thickness)     # counter-clockwise: extrudes to +z
    return long_rack & Pos(0, 0, thickness / 2) * Box(length, 4 * (height + module), 2 * thickness)


def servo_travel_deg(gp: GripperParams = GripperParams()) -> float:
    """Servo rotation for the full 0..open_max stroke (each rack moves half the opening)."""
    return math.degrees(gp.open_max_mm / 2 / (gp.module_mm * gp.pinion_teeth / 2))


def _levels(gp: GripperParams, geo: ArmGeometry, servo: ServoSpec) -> dict[str, float]:
    """Stack from the wrist bridge down (servo -> pinion/racks -> carriages) meets the finger from the TCP up."""
    L, W, H = servo.body_mm
    tcp = _tcp(geo)
    v: dict[str, float] = {}
    v["plate_top"] = WRIST_BRIDGE_Z_MM[0]
    v["plate_z0"] = v["plate_top"] - PLATE_T_MM
    v["servo_z"] = v["plate_top"] + servo.tab_z_mm + servo.tab_t_mm      # servo origin (body bottom), upside down
    v["pinion_top"] = v["servo_z"] - H - servo.shaft_h_mm                  # = spline tip
    v["pinion_z0"] = v["pinion_top"] - PINION_T_MM
    v["boss_z0"] = v["pinion_top"] + BOSS_GAP_MM
    v["carriage_top"] = v["pinion_z0"] - RACK_GAP_MM
    v["finger_z0"] = tcp[2] - gp.pad_h_mm / 2
    v["carriage_z0"] = v["finger_z0"] + gp.finger_len_mm
    v["rod_z"] = (v["carriage_z0"] + v["carriage_top"]) / 2
    if v["carriage_top"] - v["carriage_z0"] < gp.rod_d_mm + 2 * CARRIAGE_MIN_WALL_MM:
        raise ValueError("gripper: no room for the carriage between the racks and the finger root")
    rp = gp.module_mm * gp.pinion_teeth / 2
    v["rack_y_right"], v["rack_y_left"] = PINION_XY[1] - rp, PINION_XY[1] + rp
    v["finger_y0"] = tcp[1] - gp.finger_w_mm / 2
    v["rod_y0"], v["rod_y1"] = tcp[1], tcp[1] + ROD_SPAN_MM
    v["carriage_y0"] = v["finger_y0"] - CARRIAGE_END_MM
    v["carriage_y1"] = v["rack_y_left"] + RACK_H_MM + RACK_EAR_W_MM + CARRIAGE_END_MM
    v["plate_y0"] = min(y for _, y in WRIST_MOUNT_XY) - PLATE_MOUNT_EDGE_MM
    v["plate_y1"] = v["rod_y1"] + PLATE_FRONT_MM
    v["wall_x0"] = gp.open_max_mm / 2 + CARRIAGE_W_MM + WALL_GAP_MM
    v["wall_x1"] = v["wall_x0"] + WALL_T_MM
    return v


def _box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def _z_cyl(x: float, y: float, d: float, z0: float, z1: float):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, z1 - z0)


def _rack_screw_xy() -> list[tuple[float, float]]:
    y = -RACK_H_MM - RACK_EAR_W_MM / 2
    return [(CARRIAGE_W_MM / 2 - RACK_SCREW_HALF_PITCH_MM, y), (CARRIAGE_W_MM / 2 + RACK_SCREW_HALF_PITCH_MM, y)]


def _foot_box(grow: float = 0.0):
    return _box(RACK_FOOT_INSET_MM - grow, CARRIAGE_W_MM - RACK_FOOT_INSET_MM + grow,
                -RACK_H_MM - RACK_EAR_W_MM - grow, -DEDENDUM + grow, -RACK_FOOT_H_MM - grow, grow)


def gripper_rack(gp: GripperParams = GripperParams()):
    """One rack (both jaws use the same part). Local frame: pitch line y = 0, teeth +y, tooth space at x = 0,
    z = 0..thickness; the ear behind it (x >= 0) sits over the carriage and takes 2 M2 screws; the foot keys it."""
    m = gp.module_mm
    x_end = RACK_LEN_MM / 2 - RACK_SHIFT_PITCHES * math.pi * m
    body = Pos(-RACK_SHIFT_PITCHES * math.pi * m, 0, 0) * rack(m, RACK_LEN_MM, RACK_T_MM, RACK_H_MM)
    body += _box(0.0, x_end, -RACK_H_MM - RACK_EAR_W_MM, -RACK_H_MM, 0.0, RACK_T_MM)
    body += _foot_box()
    for x, y in _rack_screw_xy():
        body -= _z_cyl(x, y, CLEAR[RACK_SCREW], -RACK_FOOT_H_MM - 1, RACK_T_MM + 1)
        body -= _z_cyl(x, y, RACK_CBORE_MM[0], RACK_T_MM - RACK_CBORE_MM[1], RACK_T_MM + 1)
    return body


def _rack_location(side: str, gp: GripperParams, geo: ArmGeometry, opening_mm: float,
                   servo: ServoSpec = ServoSpec()) -> Location:
    v = _levels(gp, geo, servo)
    if side == "right":
        return Pos(opening_mm / 2, v["rack_y_right"], v["pinion_z0"])
    if side == "left":
        return Pos(-opening_mm / 2, v["rack_y_left"], v["pinion_z0"]) * Rot(0, 0, 180)
    raise ValueError(f"side must be 'left' or 'right', not {side!r}")


def _rack_seat():
    seat = _foot_box(RACK_SEAT_FIT_MM)
    for x, y in _rack_screw_xy():
        seat += _z_cyl(x, y, SELF_TAP[RACK_SCREW], -RACK_FOOT_H_MM - RACK_PILOT_DEPTH_MM, 0.0)
    return seat


def pinion(gp: GripperParams = GripperParams()):
    """Pinion in its own frame (z = 0..t, tooth on +x): horn pocket on top (servo side), M2 clamp screw from below."""
    t = PINION_T_MM
    g = spur_gear(gp.module_mm, gp.pinion_teeth, t, 0.0)
    g -= Pos(0, 0, t - HORN_DEPTH_MM) * extrude(SlotOverall(*HORN_SLOT_MM), HORN_DEPTH_MM + 1)
    g -= _z_cyl(0, 0, HORN_HUB_D_MM, t - HORN_DEPTH_MM, t + 1)
    g -= _z_cyl(0, 0, CLEAR[PINION_SCREW], -1, t + 1)
    g -= _z_cyl(0, 0, PINION_CBORE_MM[0], -1, PINION_CBORE_MM[1])
    return g


def _pinion_location(gp: GripperParams, geo: ArmGeometry, opening_mm: float, servo: ServoSpec) -> Location:
    v = _levels(gp, geo, servo)
    ang = math.degrees(opening_mm / 2 / (gp.module_mm * gp.pinion_teeth / 2))
    return Pos(PINION_XY[0], PINION_XY[1], v["pinion_z0"]) * Rot(0, 0, ang)


def _pad_v_depth(gp: GripperParams) -> float:
    return PAD_V_MOUTH_MM / 2 / math.tan(math.radians(gp.pad_v_deg / 2))


def finger_pad(gp: GripperParams = GripperParams()):
    """TPU pad, local frame: contact face on x = 0, body toward +x, V groove (apex along z) centred on the origin."""
    a = _pad_v_depth(gp)
    if a >= PAD_T_MM:
        raise ValueError("finger pad: V groove deeper than the pad")
    pad = _box(0.0, PAD_T_MM, -PAD_W_MM / 2, PAD_W_MM / 2, -gp.pad_h_mm / 2, gp.pad_h_mm / 2)
    over = 1.0
    y_over = PAD_V_MOUTH_MM / 2 * (1 + over / a)
    v = Polygon((a, 0.0), (-over, y_over), (-over, -y_over), align=None)
    pad -= Pos(0, 0, -gp.pad_h_mm) * extrude(v, 2 * gp.pad_h_mm)
    return pad


def jaw(side: str, gp: GripperParams = GripperParams(), geo: ArmGeometry = ArmGeometry(),
        opening_mm: float = PREOPEN_MM, servo: ServoSpec = ServoSpec()):
    """Carriage + finger, in the wrist frame at the given opening; the right jaw is on +x."""
    v = _levels(gp, geo, servo)
    tcp = _tcp(geo)
    body = _box(0.0, CARRIAGE_W_MM, v["carriage_y0"], v["carriage_y1"], v["carriage_z0"], v["carriage_top"])
    body += _box(0.0, gp.finger_t_mm, v["finger_y0"], v["finger_y0"] + gp.finger_w_mm, v["finger_z0"],
                 v["carriage_z0"])
    for y in (v["rod_y0"], v["rod_y1"]):
        body -= yz_hole(y, v["rod_z"], gp.rod_d_mm + ROD_BORE_CLEAR_MM, -1.0, CARRIAGE_W_MM + 1)
    body -= _box(-1.0, PAD_T_MM, tcp[1] - PAD_W_MM / 2 - PAD_FIT_MM, tcp[1] + PAD_W_MM / 2 + PAD_FIT_MM,
                 v["finger_z0"] - 1, tcp[2] + gp.pad_h_mm / 2 + PAD_FIT_MM)
    if side == "left":
        body = body.mirror(Plane.YZ)
    body -= _rack_location(side, gp, geo, 0.0, servo) * _rack_seat()
    s = 1 if side == "right" else -1
    return Pos(s * opening_mm / 2, 0, 0) * body


def gripper_housing(gp: GripperParams = GripperParams(), geo: ArmGeometry = ArmGeometry(),
                    servo: ServoSpec = ServoSpec()):
    """Top plate under the wrist bridge (4 M3 up into its inserts) with the servo cutout and tab bosses, and the
    two end walls holding the guide rods."""
    v = _levels(gp, geo, servo)
    L, W, H = servo.body_mm
    x1 = v["wall_x1"]
    h = _box(-x1, x1, v["plate_y0"], v["plate_y1"], v["plate_z0"], v["plate_top"])
    for s in (-1, 1):
        x0, x1w = sorted((s * v["wall_x0"], s * v["wall_x1"]))
        h += _box(x0, x1w, v["carriage_y0"], v["plate_y1"], v["carriage_z0"], v["plate_z0"])
    sx = PINION_XY[0] - servo.shaft_offset_mm                      # servo body centre
    tabs = [(sx + s * servo.tab_hole_pitch_mm / 2, PINION_XY[1]) for s in (-1, 1)]
    for x, y in tabs:
        h += _z_cyl(x, y, SERVO_BOSS_D_MM, v["boss_z0"], v["plate_top"])
    c = SERVO_CUT_CLEAR_MM
    h -= _box(sx - L / 2 - c, sx + L / 2 + c, PINION_XY[1] - W / 2 - c, PINION_XY[1] + W / 2 + c,
              v["boss_z0"] - 1, v["plate_top"] + 1)
    for x, y in tabs:
        h -= _z_cyl(x, y, SELF_TAP[SERVO_SCREW], v["boss_z0"] - 1, v["plate_top"] + 1)
    for x, y in WRIST_MOUNT_XY:
        h -= _z_cyl(x, y, CLEAR["M3"], v["plate_z0"] - 1, v["plate_top"] + 1)
    for y in (v["rod_y0"], v["rod_y1"]):
        h -= yz_hole(y, v["rod_z"], gp.rod_d_mm, -x1 - 1, x1 + 1)
    return h


def gripper_parts(gp: GripperParams = GripperParams(), geo: ArmGeometry = ArmGeometry(),
                  opening_mm: float = PREOPEN_MM, servo: ServoSpec = ServoSpec()) -> dict[str, object]:
    """Every gripper part placed in the wrist frame at the given jaw opening (mm between the pad faces)."""
    if not 0.0 <= opening_mm <= gp.open_max_mm:
        raise ValueError(f"opening {opening_mm} outside 0..{gp.open_max_mm} mm")
    tcp = _tcp(geo)
    o = opening_mm
    rk = gripper_rack(gp)
    pad = finger_pad(gp)
    rod = Rot(0, 90, 0) * Cylinder(gp.rod_d_mm / 2, guide_rod_length_mm(gp))
    rods = [loc * rod for loc in guide_rod_locations(gp, geo, servo)]
    return {
        "gripper_housing": gripper_housing(gp, geo, servo),
        "pinion": _pinion_location(gp, geo, o, servo) * pinion(gp),
        "jaw_left": jaw("left", gp, geo, o, servo),
        "jaw_right": jaw("right", gp, geo, o, servo),
        "gripper_rack": Compound([_rack_location(s, gp, geo, o, servo) * rk for s in ("right", "left")]),
        "finger_pad": Compound([Pos(o / 2, tcp[1], tcp[2]) * pad,
                                Pos(-o / 2, tcp[1], tcp[2]) * pad.mirror(Plane.YZ)]),
        "MG90S": servo_location(gp, geo, servo) * servo_solid(servo),
        "guide_rods": Compound(rods),
    }


def servo_location(gp: GripperParams = GripperParams(), geo: ArmGeometry = ArmGeometry(),
                   servo: ServoSpec = ServoSpec()) -> Location:
    """Placement of vendor.servo_solid in the wrist frame: upside down, spline on the pinion axis."""
    v = _levels(gp, geo, servo)
    return Pos(PINION_XY[0] - servo.shaft_offset_mm, PINION_XY[1], v["servo_z"]) * Rot(180, 0, 0)


def guide_rod_length_mm(gp: GripperParams = GripperParams(), geo: ArmGeometry = ArmGeometry(),
                        servo: ServoSpec = ServoSpec()) -> float:
    """D4 steel rod, end wall to end wall."""
    return 2 * _levels(gp, geo, servo)["wall_x1"]


def guide_rod_locations(gp: GripperParams = GripperParams(), geo: ArmGeometry = ArmGeometry(),
                        servo: ServoSpec = ServoSpec()) -> list[Location]:
    """Centre of each guide rod (axis along X) in the wrist frame."""
    v = _levels(gp, geo, servo)
    return [Pos(0, y, v["rod_z"]) for y in (v["rod_y0"], v["rod_y1"])]
