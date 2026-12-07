"""Simplified solids of bought-in parts, for assembly, interference checks and renders."""
from __future__ import annotations

from build123d import Align, Box, Cylinder, Pos

from ..specs import AS5600Spec, Bearing, MotorSpec, ServoSpec, SwitchSpec
from ..layout import PULLEY_FLANGE_T_MM, PULLEY_HUB_MM
from .common import gt2_ring

PULLEY_HUB_EXTRA_MM = PULLEY_HUB_MM   # set-screw hub length beyond the toothed part
PULLEY_FLANGE_OVER_MM = 1.5    # flange radius beyond the tooth OD
SWITCH_LEVER_LEN_MM = 16.0
SWITCH_LEVER_T_MM = 0.6
AS5600_CHIP_MM = (5.0, 4.0, 1.5)

_BOTTOM = (Align.CENTER, Align.CENTER, Align.MIN)
_TOP = (Align.CENTER, Align.CENTER, Align.MAX)


def motor_solid(m: MotorSpec = MotorSpec()):
    """Mounting face at z=0; body below (-z); pilot and front shaft above; rear shaft at the bottom."""
    body = Box(m.flange_mm, m.flange_mm, m.body_len_mm, align=_TOP)
    pilot = Cylinder(m.pilot_d_mm / 2, m.pilot_h_mm, align=_BOTTOM)
    shaft = Pos(0, 0, m.pilot_h_mm) * Cylinder(m.shaft_d_mm / 2, m.shaft_len_mm, align=_BOTTOM)
    rear = Pos(0, 0, -m.body_len_mm) * Cylinder(m.rear_shaft_d_mm / 2, m.rear_shaft_len_mm, align=_TOP)
    hp = m.hole_pitch_mm / 2
    holes = [Pos(x, y, 0) * Cylinder(m.hole_d_mm / 2, m.body_len_mm, align=_TOP)
             for x in (-hp, hp) for y in (-hp, hp)]
    out = body + pilot + shaft + rear
    for h in holes:
        out -= h
    return out


def bearing_solid(b: Bearing):
    """Ring on Z, centred at the origin."""
    return Cylinder(b.D / 2, b.B) - Cylinder(b.d / 2, b.B + 1)


def gt2_pulley_solid(teeth: int, bore: float, width: float = 10.0):
    """Toothed part z = 0..width, flanges both sides, set-screw hub below (toward the motor)."""
    ring = gt2_ring(teeth, width, bore)
    r_fl = ring.bounding_box().size.X / 2 + PULLEY_FLANGE_OVER_MM
    fl = Cylinder(r_fl, PULLEY_FLANGE_T_MM, align=_BOTTOM)
    hub_r = max(bore / 2 + 3.0, ring.bounding_box().size.X / 2 - 1.0)
    hub = Pos(0, 0, -PULLEY_FLANGE_T_MM) * Cylinder(hub_r, PULLEY_HUB_EXTRA_MM, align=_TOP)
    out = ring + Pos(0, 0, -PULLEY_FLANGE_T_MM) * fl + Pos(0, 0, width) * fl + hub
    return out - Pos(0, 0, -PULLEY_FLANGE_T_MM - PULLEY_HUB_EXTRA_MM) * Cylinder(bore / 2, 100, align=_BOTTOM)


def servo_solid(s: ServoSpec = ServoSpec()):
    """Body bottom at z=0, centred on XY; output spline at (shaft_offset, 0) on top."""
    L, W, H = s.body_mm
    body = Box(L, W, H, align=_BOTTOM)
    tabs = Pos(0, 0, s.tab_z_mm) * Box(s.tab_span_mm, W, s.tab_t_mm, align=_BOTTOM)
    spline = Pos(s.shaft_offset_mm, 0, H) * Cylinder(2.4, s.shaft_h_mm, align=_BOTTOM)
    return body + tabs + spline


def switch_solid(sw: SwitchSpec = SwitchSpec()):
    """Body on the XY plane (x along its length), lever on top toward +x; mounting holes along x."""
    L, H, T = sw.body_mm
    body = Box(L, H, T, align=_BOTTOM)
    for dx in (-sw.hole_pitch_mm / 2, sw.hole_pitch_mm / 2):
        body -= Pos(dx, 0, 0) * Cylinder(sw.hole_d_mm / 2, T * 3)
    lever = Pos(L / 2 - SWITCH_LEVER_LEN_MM / 2, H / 2 + 1.0, 0) * Box(
        SWITCH_LEVER_LEN_MM, SWITCH_LEVER_T_MM, T, align=_BOTTOM)
    return body + lever


def as5600_solid(a: AS5600Spec = AS5600Spec()):
    """Board on XY (bottom at z=0), sensor chip centred on the -z side facing the magnet."""
    bx, by, bt = a.board_mm
    board = Box(bx, by, bt, align=_BOTTOM)
    chip = Box(*AS5600_CHIP_MM, align=_TOP)
    return board + chip


def magnet_solid(a: AS5600Spec = AS5600Spec()):
    return Cylinder(a.magnet_d_mm / 2, a.magnet_t_mm, align=_BOTTOM)
