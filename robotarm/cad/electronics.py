"""Printable electronics enclosure (tray + lid) and the AS5600 rear-shaft encoder mounts.

Encoder parts are drawn in the MotorSpec frame (mounting face z = 0, body toward -z), so the assembly places them with
the motor's own Location. The magnet sits on the rear-shaft end inside magnet_holder; encoder_bridge is a U whose two
arms screw into the two extra M4 holes of the motor plate (specs.encoder_bridge_holes) and whose cross bar seats the
AS5600 board chip-up, encoder_seat_mm below the mounting face.

Enclosure parts are drawn in the tray frame (robotarm.electronics): outer box centred on x/y, bottom at z = 0.
"""
from __future__ import annotations

from build123d import Align, Box, Compound, Cylinder, Location, Pos, Rot

from ..electronics import (TRAY_Z_WORLD_MM, VENT_SLOT_MM, encoder_seat_mm, enclosure_outer_mm, enclosure_place_xy,
                           inner_mm, inner_to_tray, layout, panel_features, tray_height_mm)
from ..specs import AS5600Spec, EnclosureParams, MotorSpec, encoder_bridge_holes
from .base import BRIDGE_ARM_W_MM
from .common import CLEAR, INSERT, SELF_TAP

__all__ = ["encoder_bridge", "magnet_holder", "as5600_location", "magnet_location", "enclosure_tray",
           "enclosure_lid", "enclosure_compound"]

_BOTTOM = (Align.CENTER, Align.CENTER, Align.MIN)

# encoder bridge
POCKET_FLOOR_MM = 2.0          # cross-bar material under the board
POCKET_CLEAR_MM = 0.2          # board pocket, each side
POCKET_RIM_MM = 3.0
BAR_T_MM = 5.0                 # cross bar between the arms (outside the board pocket)
ARM_SCREW_DEPTH_MM = 12.0      # M4 thread-forming screw from the plate into each arm top
WIRE_NOTCH_W_MM = 18.0         # notch in the +y rim for the AS5600 header wires
# magnet holder
HOLDER_WALL_MM = 3.5           # takes the M3 set screw
HOLDER_BODY_CLEAR_MM = 1.5     # holder top below the motor's rear face
HOLDER_BORE_MAX_MM = 12.0
FIT_CLEAR_MM = 0.1             # bore on the rear shaft, magnet pocket
# enclosure
POST_MM = 7.0                  # corner posts for the lid screws (M3 heat-set)
POST_INSERT_DEPTH_MM = 10.0
LOC_T_MM, LOC_L_MM, LOC_H_MM, LOC_CLEAR_MM = 2.0, 10.0, 4.0, 0.5   # L-shaped corner locators round floor modules
COMB_W_MM, COMB_H_MM, COMB_INSET_MM, COMB_CLEAR_MM = 6.0, 12.0, 10.0, 0.25   # slotted rails holding the TB6600s
STANDOFF_D_MM = 7.0
STANDOFF_INSET_MM = 4.0        # MCU perfboard screws this far in from its corners
LID_VENT_MM = (60.0, 4.0)      # lid slots over the power supply: length x width
LID_VENT_PITCH_MM = 10.0
LID_VENTS = 6


# ---------------------------------------------------------------- AS5600 encoder

def as5600_location(m: MotorSpec = MotorSpec(), a: AS5600Spec = AS5600Spec()) -> Location:
    """vendor.as5600_solid (board on z = 0..t, chip below) turned chip-up and seated on the bridge pocket floor."""
    return Pos(0, 0, -encoder_seat_mm(m, a) + a.board_mm[2]) * Rot(180, 0, 0)


def magnet_location(m: MotorSpec = MotorSpec(), a: AS5600Spec = AS5600Spec()) -> Location:
    """vendor.magnet_solid (z = 0..t) against the rear-shaft end."""
    return Pos(0, 0, -(m.body_len_mm + m.rear_shaft_len_mm + a.magnet_t_mm))


def magnet_holder(m: MotorSpec = MotorSpec(), a: AS5600Spec = AS5600Spec()):
    """Cap on the rear shaft (M3 set screw), magnet pocket flush with its bottom face."""
    shaft_end = -(m.body_len_mm + m.rear_shaft_len_mm)
    bore = min(m.rear_shaft_len_mm - HOLDER_BODY_CLEAR_MM, HOLDER_BORE_MAX_MM)
    z0, z1 = shaft_end - a.magnet_t_mm, shaft_end + bore
    d_bore = m.rear_shaft_d_mm + FIT_CLEAR_MM
    od = d_bore + 2 * HOLDER_WALL_MM
    body = Pos(0, 0, z0) * Cylinder(od / 2, z1 - z0, align=_BOTTOM)
    body -= Pos(0, 0, shaft_end) * Cylinder(d_bore / 2, bore + 1, align=_BOTTOM)
    body -= Pos(0, 0, z0 - 1) * Cylinder((a.magnet_d_mm + FIT_CLEAR_MM) / 2, a.magnet_t_mm + 1, align=_BOTTOM)
    body -= Pos(od / 4, 0, shaft_end + bore / 2) * Rot(0, 90, 0) * Cylinder(SELF_TAP["M3"] / 2, od / 2 + 1)
    return body


def encoder_bridge(m: MotorSpec = MotorSpec(), a: AS5600Spec = AS5600Spec()):
    """U bracket: arms from the motor plate (z = 0) past the rear shaft, cross bar with the board pocket."""
    seat = encoder_seat_mm(m, a)
    bot = -(seat + POCKET_FLOOR_MM)
    aw = BRIDGE_ARM_W_MM
    holes = encoder_bridge_holes(m)
    out = None
    for hx, hy in holes:
        arm = Pos(hx, hy, bot) * Box(aw, aw, -bot, align=_BOTTOM)
        arm -= Pos(hx, hy, -ARM_SCREW_DEPTH_MM) * Cylinder(SELF_TAP["M4"] / 2, ARM_SCREW_DEPTH_MM + 1, align=_BOTTOM)
        out = arm if out is None else out + arm
    span = 2 * max(abs(hx) for hx, _ in holes) + aw
    out += Pos(0, 0, bot) * Box(span, aw, BAR_T_MM, align=_BOTTOM)
    bx, by, bt = a.board_mm
    px, py = bx + 2 * (POCKET_CLEAR_MM + POCKET_RIM_MM), by + 2 * (POCKET_CLEAR_MM + POCKET_RIM_MM)
    out += Pos(0, 0, bot) * Box(px, py, POCKET_FLOOR_MM + bt, align=_BOTTOM)
    out -= Pos(0, 0, -seat) * Box(bx + 2 * POCKET_CLEAR_MM, by + 2 * POCKET_CLEAR_MM, BAR_T_MM + bt, align=_BOTTOM)
    out -= Pos(0, py / 2, -seat) * Box(WIRE_NOTCH_W_MM, 2 * POCKET_RIM_MM + 2, BAR_T_MM + bt, align=_BOTTOM)
    return out


# ---------------------------------------------------------------- enclosure

def _inner_box(x: float, y: float, z: float, w: float, d: float, h: float, ep: EnclosureParams):
    x0, y0, z0 = inner_to_tray(x, y, z, ep)
    return Pos(x0 + w / 2, y0 + d / 2, z0) * Box(w, d, h, align=_BOTTOM)


def _locators(box, ep: EnclosureParams):
    """Four L-shaped corner stops round a floor module (x, y, z, w, d, h), LOC_CLEAR_MM off its faces."""
    x, y, _, w, d, _ = box
    c, t, L = LOC_CLEAR_MM, LOC_T_MM, LOC_L_MM
    out = None
    for sx in (-1, 1):
        ax0 = x - c - t if sx < 0 else x + w + c            # stop beside the x face
        lx0 = ax0 if sx < 0 else ax0 + t - (t + L)          # leg along x, running back along the y face
        for sy in (-1, 1):
            ay0 = y - c - t if sy < 0 else y + d + c
            ly0 = ay0 if sy < 0 else ay0 + t - (t + L)
            part = _inner_box(ax0, ly0, 0, t, t + L, LOC_H_MM, ep) + _inner_box(lx0, ay0, 0, t + L, t, LOC_H_MM, ep)
            out = part if out is None else out + part
    return out


def enclosure_tray(ep: EnclosureParams = EnclosureParams()):
    W, D, _ = enclosure_outer_mm(ep)
    H = tray_height_mm(ep)
    w, d, h = inner_mm(ep)
    t, f = ep.wall_mm, ep.floor_t_mm
    tray = Box(W, D, H, align=_BOTTOM) - Pos(0, 0, f) * Box(w, d, H, align=_BOTTOM)
    # corner posts with M3 inserts for the lid
    for sx in (-1, 1):
        for sy in (-1, 1):
            px, py = sx * (w / 2 - POST_MM / 2), sy * (d / 2 - POST_MM / 2)
            tray += Pos(px, py, f) * Box(POST_MM, POST_MM, h, align=_BOTTOM)
            tray -= Pos(px, py, H - POST_INSERT_DEPTH_MM) * Cylinder(INSERT["M3"] / 2, POST_INSERT_DEPTH_MM + 1,
                                                                     align=_BOTTOM)
    lay = layout(ep)
    # floor fixtures
    for name, box in lay.items():
        if name in ("psu_24v", "buck_5v", "buck_6v", "terminal_24v"):
            tray += _locators(box, ep)
    tbs = sorted(b for n, b in lay.items() if n.startswith("tb6600"))
    x0, x1 = tbs[0][0], tbs[0][0] + tbs[0][3]
    y0, y1 = min(b[1] for b in tbs), max(b[1] + b[4] for b in tbs)
    for cx in (x0 + COMB_INSET_MM, x1 - COMB_INSET_MM - COMB_W_MM):
        comb = _inner_box(cx, y0 - LOC_CLEAR_MM - LOC_T_MM, 0, COMB_W_MM, y1 - y0 + 2 * (LOC_CLEAR_MM + LOC_T_MM),
                          COMB_H_MM, ep)
        for b in tbs:
            comb -= _inner_box(cx - 1, b[1] - COMB_CLEAR_MM, 0, COMB_W_MM + 2, b[4] + 2 * COMB_CLEAR_MM,
                               COMB_H_MM + 1, ep)
        tray += comb
    mx, my, mz, mw, md, _ = lay["mcu_board"]
    for sx in (mx + STANDOFF_INSET_MM, mx + mw - STANDOFF_INSET_MM):
        for sy in (my + STANDOFF_INSET_MM, my + md - STANDOFF_INSET_MM):
            px, py, _ = inner_to_tray(sx, sy, 0, ep)
            tray += Pos(px, py, f) * Cylinder(STANDOFF_D_MM / 2, mz, align=_BOTTOM)
            tray -= Pos(px, py, f + 1) * Cylinder(SELF_TAP["M3"] / 2, mz, align=_BOTTOM)
    # panel cut-outs
    pf = panel_features(ep)
    for gx, gz in pf["glands"]:
        tray -= Pos(gx, D / 2 - t / 2, gz) * Rot(90, 0, 0) * Cylinder(ep.gland_d_mm / 2, 3 * t)
    ux, uz, uw, uh = pf["usb"]
    tray -= Pos(ux, D / 2 - t / 2, uz) * Box(uw, 3 * t, uh)
    ix, iz = pf["iec"]
    tray -= Pos(ix, -D / 2 + t / 2, iz) * Box(ep.iec_cutout_mm[0], 3 * t, ep.iec_cutout_mm[1])
    fy, fz = pf["fan"]
    tray -= Pos(-W / 2 + t / 2, fy, fz) * Rot(0, 90, 0) * Cylinder(pf["fan_cut_d"] / 2, 3 * t)
    s = pf["fan_screw_pitch"] / 2
    for dy in (-s, s):
        for dz in (-s, s):
            tray -= Pos(-W / 2 + t / 2, fy + dy, fz + dz) * Rot(0, 90, 0) * Cylinder(CLEAR["M3"] / 2, 3 * t)
    vw, vh = VENT_SLOT_MM
    for vy, vz in pf["vents"]:
        tray -= Pos(W / 2 - t / 2, vy, vz) * Box(3 * t, vw, vh)
    return tray


def enclosure_lid(ep: EnclosureParams = EnclosureParams()):
    """Flat lid, drawn at z = 0..lid_t: 4 M3 screws into the tray posts, e-stop hole, slots over the power supply."""
    W, D, _ = enclosure_outer_mm(ep)
    w, d, _ = inner_mm(ep)
    lt = ep.lid_t_mm
    lid = Box(W, D, lt, align=_BOTTOM)
    for sx in (-1, 1):
        for sy in (-1, 1):
            lid -= Pos(sx * (w / 2 - POST_MM / 2), sy * (d / 2 - POST_MM / 2), -1) * Cylinder(
                CLEAR["M3"] / 2, lt + 2, align=_BOTTOM)
    ex, ey = panel_features(ep)["estop"]
    lid -= Pos(ex, ey, -1) * Cylinder(ep.estop_d_mm / 2, lt + 2, align=_BOTTOM)
    px, py, _, pw, pd, _ = layout(ep)["psu_24v"]
    cx, cy, _ = inner_to_tray(px + pw / 2, py + pd / 2, 0, ep)
    L, vw = LID_VENT_MM
    for k in range(LID_VENTS):
        vy = cy + (k - (LID_VENTS - 1) / 2) * LID_VENT_PITCH_MM
        lid -= Pos(cx, vy, -1) * Box(L, vw, lt + 2, align=_BOTTOM)
    return lid


def enclosure_compound(ep: EnclosureParams = EnclosureParams()) -> Compound:
    """Tray + lid at their place on the table behind the robot (world frame), for the viewer."""
    cx, cy = enclosure_place_xy(ep)
    tray = Pos(cx, cy, TRAY_Z_WORLD_MM) * enclosure_tray(ep)
    tray.label = "enclosure_tray"
    lid = Pos(cx, cy, TRAY_Z_WORLD_MM + tray_height_mm(ep)) * enclosure_lid(ep)
    lid.label = "enclosure_lid"
    return Compound(children=[tray, lid], label="enclosure")
