"""Fixed base: housing with two 6010 seats, bearing clamp ring, base-motor shelf, yaw endstop mount.

Drawn in the base frame (world): z=0 on the playing surface, table top at z=-board_thickness.
The base motor stands under the shelf with its shaft up; its rear shaft and AS5600 hang below it.
"""
from __future__ import annotations

import math

from build123d import Box, Cylinder, Location, Plane, Pos, RegularPolygon, Rot, extrude

from ..layout import BEARING_SHOULDER_MM, BaseLevels, BaseParams, TurretParams, base_levels
from ..params import Drive
from ..specs import ENCODER_BRIDGE_HOLE_OFFSET_MM, MotorSpec, SwitchSpec, encoder_bridge_holes
from .common import CLEAR, INSERT, SELF_TAP, xy_slot, yz_plate

__all__ = ["BaseParams", "TurretParams", "bearing_seat_z", "base_motor_xy", "base_motor_placement", "base_housing",
           "bearing_clamp_ring", "base_motor_shelf", "yaw_endstop_mount", "YAW_SWITCH_DEG", "YAW_ENDSTOP_R_MM",
           "SHELF_BOLTS", "BRIDGE_ARM_W_MM", "shelf_holes", "yaw_switch_location", "jack_screw_z", "SHELF_TAB_MM"]

RIB_DEPTH_MM = 14.0
RIB_T_MM = 6.0
GUSSET_T_MM = 6.0
GUSSET_KEEP_OUT_DEG = 30.0       # no top-plate gusset this close to the base-motor direction
MOTOR_SIDE_GUSSET_DEG = 35.0     # two extra gussets at the motor direction +/- this: clear of the motor opening
                                 # and of the bolt-access holes, they stiffen the motor side against tilt
TOP_INSERT_DEPTH_MM = 8.0        # blind heat-set holes in the top plate (same depth as the deck's): the floor
                                 # keeps them off the ribs and gussets underneath
TUBE_WALL_MM = 10.0              # bearing tube: bore radius .. bore radius + this
CLAMP_PILOT_DEPTH_MM = 12.0
BOLT_ACCESS_D_MM = 14.0          # hex-key access above each M6 base bolt
CABLE_HOLE_D_MM = 20.0
CABLE_HOLE_Z_MM = 10.0          # world z of the cable exit (behind the base motor)
MOTOR_OPENING_CLEAR_MM = 0.8
BRIDGE_ARM_W_MM = 8.0            # encoder bridge arm width (robotarm.cad.electronics)
SHELF_MARGIN_MM = 11.0           # shelf edge beyond the top-plate opening
SHELF_REAR_MARGIN_MM = 5.0
SHELF_EDGE_R_MM = 133.0
SHELF_BOLT_INSET_MM = 5.0
SHELF_BOLT_DY_MM = 22.0          # shelf bolts at the motor centre +/- this along y
PILOT_CLEAR_MM = 1.0
YAW_SWITCH_DEG = 67.5            # world angle (from +x) of the yaw endstop; between bolts and clear of the motor
YAW_ENDSTOP_R_MM = 115.0
YAW_SWITCH_LIFT_MM = 10.0        # mount height: puts the switch at the deck lug's height
ENDSTOP_BLOCK_MM = (34.0, 14.0)
ENDSTOP_SCREW_X_MM = 13.5
M2_NUT_AF_MM = 4.4
M2_NUT_POCKET_MM = 2.0

# Base belt tension: the motor is bolted rigidly to the shelf; the shelf slides +/-motor_slot along y on slotted
# bolts and an M4 jack screw through a lug outside the housing pulls it away from the axis.
JACK_SCREW = "M4"
SHELF_TAB_MM = (16.0, 8.0, 11.0)     # rear tab on the shelf: x, y, height above the motor face (stays under the
                                     # deck's yaw lug, which sweeps over it)
JACK_Z_ABOVE_FACE_MM = 5.5           # jack screw axis above the motor face
JACK_LUG_T_MM = 7.0
JACK_LUG_HALF_W_MM = 10.0
JACK_TRAVEL_CLEAR_MM = 1.0           # lug face -> shelf tab at the outermost shelf position
JACK_LEDGE_IN_MM = 2.0               # ledge root inside the housing OD (fuses with the wall)


def bearing_seat_z(bp: BaseParams = BaseParams()) -> tuple[float, float]:
    return base_levels(bp).bearing_z


def base_motor_xy(drive: Drive = Drive()) -> tuple[float, float]:
    return 0.0, -drive.cd_base_mm


def base_motor_placement(offset_mm: float = 0.0, bp: BaseParams = BaseParams(), drive: Drive = Drive(),
                         motor: MotorSpec = MotorSpec()) -> Location:
    """Base motor (MotorSpec frame) with its centre distance changed by offset_mm (+ = away from the axis)."""
    return Location((0.0, -(drive.cd_base_mm + offset_mm), base_levels(bp, motor).motor_face_z))


def _annulus(r_in: float, r_out: float, z0: float, z1: float):
    h = z1 - z0
    return Pos(0, 0, z0 + h / 2) * (Cylinder(r_out, h) - Cylinder(r_in, h + 2))


def _radial_box(ang_deg: float, r0: float, r1: float, t: float, z0: float, z1: float):
    box = Pos((r0 + r1) / 2, 0, (z0 + z1) / 2) * Box(r1 - r0, t, z1 - z0)
    return Rot(0, 0, ang_deg) * box


def _motor_opening(bp: BaseParams, motor: MotorSpec, drive: Drive, z0: float, z1: float):
    cd, slot = drive.cd_base_mm, drive.motor_slot_mm
    hw = motor.flange_mm / 2 + MOTOR_OPENING_CLEAR_MM
    y0, y1 = -(cd + slot) - hw, -(cd - slot) + hw
    body = Pos(0, (y0 + y1) / 2, (z0 + z1) / 2) * Box(2 * hw, y1 - y0, z1 - z0)
    bx = encoder_bridge_holes(motor)[1][0] + BRIDGE_ARM_W_MM / 2 + MOTOR_OPENING_CLEAR_MM
    by = slot + BRIDGE_ARM_W_MM / 2 + MOTOR_OPENING_CLEAR_MM
    arms = Pos(0, -cd, (z0 + z1) / 2) * Box(2 * bx, 2 * by, z1 - z0)
    return body + arms


def shelf_bolts(drive: Drive = Drive(), motor: MotorSpec = MotorSpec()) -> list[tuple[float, float]]:
    x = _shelf_half_w(motor) - SHELF_BOLT_INSET_MM
    return [(sx * x, -drive.cd_base_mm + dy) for sx in (-1, 1) for dy in (SHELF_BOLT_DY_MM, -SHELF_BOLT_DY_MM)]



def _shelf_half_w(motor: MotorSpec) -> float:
    return motor.flange_mm / 2 + ENCODER_BRIDGE_HOLE_OFFSET_MM + BRIDGE_ARM_W_MM / 2 + MOTOR_OPENING_CLEAR_MM \
        + SHELF_MARGIN_MM


SHELF_BOLTS = shelf_bolts()


def _shelf_y(motor: MotorSpec, drive: Drive) -> tuple[float, float]:
    """(outer, inner) y of the shelf at its nominal position."""
    cd, slot = drive.cd_base_mm, drive.motor_slot_mm
    edge = motor.flange_mm / 2 + MOTOR_OPENING_CLEAR_MM + SHELF_REAR_MARGIN_MM
    return -(cd + slot) - edge, -(cd - slot) + edge


def jack_screw_z(bp: BaseParams = BaseParams()) -> float:
    return base_levels(bp).motor_face_z + JACK_Z_ABOVE_FACE_MM


def _jack_lug_y(motor: MotorSpec, drive: Drive) -> tuple[float, float]:
    """(outer, inner) y of the jack lug on the housing."""
    inner = _shelf_y(motor, drive)[0] - drive.motor_slot_mm - JACK_TRAVEL_CLEAR_MM
    return inner - JACK_LUG_T_MM, inner


def _yaw_switch_xy() -> tuple[float, float]:
    a = math.radians(YAW_SWITCH_DEG)
    return YAW_ENDSTOP_R_MM * math.cos(a), YAW_ENDSTOP_R_MM * math.sin(a)


def yaw_switch_location(bp: BaseParams = BaseParams()) -> Location:
    """Placement of the yaw KW11 (vendor.switch_solid frame) on its mount: long side radial, lever on the side of
    increasing world angle, which is where the deck lug comes from as yaw runs up to +yaw_max."""
    cx, cy = _yaw_switch_xy()
    t = math.radians(YAW_SWITCH_DEG)
    z = base_levels(bp).motor_face_z + YAW_SWITCH_LIFT_MM
    return Location(Plane(origin=(cx, cy, z), x_dir=(math.cos(t), math.sin(t), 0.0), z_dir=(0.0, 0.0, 1.0)))


def _yaw_mount_screws() -> list[tuple[float, float]]:
    """World XY of the two M3 screws of the yaw endstop mount. Its long side is radial, so the switch lever
    (on the switch's long side) faces the deck lug as it comes round tangentially."""
    cx, cy = _yaw_switch_xy()
    t = math.radians(YAW_SWITCH_DEG)
    return [(cx + s * ENDSTOP_SCREW_X_MM * math.cos(t), cy + s * ENDSTOP_SCREW_X_MM * math.sin(t)) for s in (-1, 1)]


def base_housing(bp: BaseParams = BaseParams(), motor: MotorSpec = MotorSpec(), drive: Drive = Drive()):
    lv: BaseLevels = base_levels(bp, motor)
    R = bp.od_mm / 2
    r_in = R - bp.wall_mm
    bore_r = bp.bearing.D / 2
    out = _annulus(r_in, R, lv.bottom_z, lv.motor_face_z)
    out += _annulus(r_in - bp.flange_in_mm, R, lv.bottom_z, lv.flange_top_z)
    for k in range(bp.ribs):
        ang = 180.0 / bp.ribs + k * 360.0 / bp.ribs
        out += _radial_box(ang, r_in - RIB_DEPTH_MM, r_in + 0.5, RIB_T_MM, lv.flange_top_z - 0.5,
                           lv.top_plate_bottom_z + 0.5)
        off = (ang - 270.0 + 180.0) % 360.0 - 180.0
        if abs(off) > GUSSET_KEEP_OUT_DEG:   # full tube height: the gussets carry the lower bearing seat too
            out += _radial_box(ang, bore_r + TUBE_WALL_MM - 0.5, r_in + 0.5, GUSSET_T_MM,
                               lv.clamp_ring_z[1], lv.top_plate_bottom_z + 0.5)
    for ang in (270.0 - MOTOR_SIDE_GUSSET_DEG, 270.0 + MOTOR_SIDE_GUSSET_DEG):
        out += _radial_box(ang, bore_r + TUBE_WALL_MM - 0.5, r_in + 0.5, GUSSET_T_MM,
                           lv.clamp_ring_z[1], lv.top_plate_bottom_z + 0.5)
    out += Pos(0, 0, (lv.top_plate_bottom_z + lv.motor_face_z) / 2) * Cylinder(R, bp.top_plate_t_mm)
    lower_bottom = lv.clamp_ring_z[1]
    out += _annulus(bore_r - BEARING_SHOULDER_MM, bore_r + TUBE_WALL_MM, lower_bottom, lv.top_plate_bottom_z + 0.5)
    # cuts
    lower, upper = lv.bearing_z
    B = bp.bearing.B
    out -= Pos(0, 0, lower) * Cylinder(bore_r, B)
    out -= Pos(0, 0, upper) * Cylinder(bore_r, B)
    out -= Cylinder(bore_r - BEARING_SHOULDER_MM, 400)
    for k in range(bp.clamp_screws):
        a = 2 * math.pi * k / bp.clamp_screws
        pcd_r = bore_r + TUBE_WALL_MM / 2
        out -= Pos(pcd_r * math.cos(a), pcd_r * math.sin(a), lower_bottom + CLAMP_PILOT_DEPTH_MM / 2) * Cylinder(
            SELF_TAP["M4"] / 2, CLAMP_PILOT_DEPTH_MM)
    for k in range(bp.bolt_n):
        a = 2 * math.pi * k / bp.bolt_n
        x, y = bp.bolt_pcd_mm / 2 * math.cos(a), bp.bolt_pcd_mm / 2 * math.sin(a)
        out -= Pos(x, y, (lv.bottom_z + lv.flange_top_z) / 2) * Cylinder(bp.bolt_d_mm / 2, bp.flange_t_mm + 2)
        out -= Pos(x, y, (lv.top_plate_bottom_z + lv.motor_face_z) / 2) * Cylinder(BOLT_ACCESS_D_MM / 2,
                                                                                   bp.top_plate_t_mm + 2)
    out -= _motor_opening(bp, motor, drive, lv.clamp_ring_z[1] - 1, lv.motor_face_z + 1)
    for x, y in SHELF_BOLTS:
        out -= Pos(x, y, lv.motor_face_z - TOP_INSERT_DEPTH_MM / 2) * Cylinder(INSERT["M4"] / 2,
                                                                          TOP_INSERT_DEPTH_MM + 0.01)
    for x, y in _yaw_mount_screws():
        out -= Pos(x, y, lv.motor_face_z - TOP_INSERT_DEPTH_MM / 2) * Cylinder(INSERT["M3"] / 2,
                                                                          TOP_INSERT_DEPTH_MM + 0.01)
    out -= Pos(0, -R, CABLE_HOLE_Z_MM) * Rot(90, 0, 0) * Cylinder(CABLE_HOLE_D_MM / 2, 4 * bp.wall_mm)
    out += _jack_lug(bp, motor, drive)
    return out


def _jack_lug(bp: BaseParams, motor: MotorSpec, drive: Drive):
    """Ledge out of the top plate (45 deg gusset under it) carrying the jack-screw lug behind the shelf tab."""
    lv = base_levels(bp, motor)
    R = bp.od_mm / 2
    hw = JACK_LUG_HALF_W_MM
    y_out, y_in = _jack_lug_y(motor, drive)
    y_root = -R + JACK_LEDGE_IN_MM
    zb, zt = lv.top_plate_bottom_z, lv.motor_face_z
    ledge = Pos(0, (y_out + y_root) / 2, (zb + zt) / 2) * Box(2 * hw, y_root - y_out, zt - zb)
    drop = y_root - y_out
    gusset = yz_plate([(y_root, zb + 0.5), (y_out, zb + 0.5), (y_root, zb - drop)], -hw, hw)
    top = zt + SHELF_TAB_MM[2]
    lug = Pos(0, (y_out + y_in) / 2, (zt + top) / 2) * Box(2 * hw, y_in - y_out, top - zt)
    out = ledge + gusset + lug
    out -= Pos(0, (y_out + y_in) / 2, jack_screw_z(bp)) * Rot(90, 0, 0) * Cylinder(CLEAR[JACK_SCREW] / 2,
                                                                                  y_in - y_out + 2)
    return out



def bearing_clamp_ring(bp: BaseParams = BaseParams()):
    """Holds the lower 6010 outer race up against the housing shoulder; 6 x M4 into the bearing tube."""
    lv = base_levels(bp)
    bore_r = bp.bearing.D / 2
    z0, z1 = lv.clamp_ring_z
    ring = _annulus(bore_r - 4.0, bore_r + TUBE_WALL_MM, z0, z1)
    for k in range(bp.clamp_screws):
        a = 2 * math.pi * k / bp.clamp_screws
        r = bore_r + TUBE_WALL_MM / 2
        ring -= Pos(r * math.cos(a), r * math.sin(a), (z0 + z1) / 2) * Cylinder(CLEAR["M4"] / 2, z1 - z0 + 2)
    return ring


def shelf_holes(motor: MotorSpec = MotorSpec(), drive: Drive = Drive()
                ) -> list[tuple[str, float, float, float, tuple[float, float] | None, float]]:
    """Every hole through the base-motor shelf, (x, y): the motor bolts rigidly (round pilot, 4 M5, 2 encoder-bridge
    M4); the shelf's own 4 M4 bolts are slotted +/-motor_slot along y."""
    cd, hp = drive.cd_base_mm, motor.hole_pitch_mm / 2
    holes = [("pilot", 0.0, -cd, motor.pilot_d_mm + PILOT_CLEAR_MM, None, 0.0)]
    holes += [("screw", a * hp, -cd + b * hp, CLEAR["M5"], None, 0.0) for a in (-1, 1) for b in (-1, 1)]
    holes += [("bridge", hx, -cd + hy, CLEAR["M4"], None, 0.0) for hx, hy in encoder_bridge_holes(motor)]
    holes += [("shelf_bolt", x, y, CLEAR["M4"], (0.0, 1.0), drive.motor_slot_mm) for x, y in shelf_bolts(drive, motor)]
    return holes


def base_motor_shelf(bp: BaseParams = BaseParams(), motor: MotorSpec = MotorSpec(), drive: Drive = Drive()):
    """Plate on the top plate that carries the base motor (hanging below). The motor bolts rigidly to it; the plate
    slides +/-motor_slot along y on its four slotted bolts and is pulled outward by the jack screw in its rear tab."""
    lv = base_levels(bp, motor)
    z0, z1 = lv.motor_face_z, lv.shelf_top_z
    hw = _shelf_half_w(motor)
    y_out, y_in = _shelf_y(motor, drive)
    plate = Pos(0, (y_in + y_out) / 2, (z0 + z1) / 2) * Box(2 * hw, y_in - y_out, z1 - z0)
    plate &= Pos(0, 0, (z0 + z1) / 2) * Cylinder(SHELF_EDGE_R_MM, z1 - z0)
    tx, ty, th = SHELF_TAB_MM
    plate += Pos(0, y_out + ty / 2, z0 + th / 2) * Box(tx, ty, th)
    h = z1 - z0 + 2
    zc = (z0 + z1) / 2
    for _, x, y, dia, sdir, half in shelf_holes(motor, drive):
        if sdir is None:
            plate -= Pos(x, y, zc) * Cylinder(dia / 2, h)
        else:
            plate -= xy_slot(x, y, dia, z0 - 1, z1 + 1, sdir, half)
    plate -= Pos(0, y_out + (ty - 1) / 2, jack_screw_z(bp)) * Rot(90, 0, 0) * Cylinder(INSERT[JACK_SCREW] / 2, ty + 1)
    return plate


def _endstop_block(height: float, sw: SwitchSpec):
    """Block, own frame: bottom on z=0, switch screws (holes of the switch) and M2 nut pockets along Z,
    two M3 clearance holes at the ends for mounting."""
    L, W = ENDSTOP_BLOCK_MM
    blk = Pos(0, 0, height / 2) * Box(L, W, height)
    for x in (-sw.hole_pitch_mm / 2, sw.hole_pitch_mm / 2):
        blk -= Pos(x, 0, height / 2) * Cylinder(sw.hole_d_mm / 2, height + 2)
        blk -= Pos(x, 0, 0) * extrude(RegularPolygon(M2_NUT_AF_MM / math.sqrt(3), 6), M2_NUT_POCKET_MM)
    for x in (-ENDSTOP_SCREW_X_MM, ENDSTOP_SCREW_X_MM):
        blk -= Pos(x, 0, height / 2) * Cylinder(CLEAR["M3"] / 2, height + 2)
    return blk


def yaw_endstop_mount(sw: SwitchSpec = SwitchSpec()):
    return _endstop_block(YAW_SWITCH_LIFT_MM, sw)
