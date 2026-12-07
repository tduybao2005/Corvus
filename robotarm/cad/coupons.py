"""Small fit-test prints: print these first, then correct specs.py before printing the real parts."""
from __future__ import annotations

from typing import Callable

from build123d import Align, Box, Cylinder, Pos

from ..params import Drive
from ..specs import B608, B625, B6010, Bearing, MotorSpec, ServoSpec
from .common import CLEAR, gt2_ring

PLATE_T_MM = 5.0
PLATE_MARGIN_MM = 5.0
SEAT_SPACING_MM = 10.0
MARKER_HOLE_D_MM = 2.0
MARKER_PITCH_MM = 4.0
SERVO_POCKET_CLEAR_MM = 0.3
BELT_SAMPLE_TEETH = 20
BELT_SAMPLE_DEPTH_MM = 12.0
CLAMP_T_MM = 4.0
CLAMP_SCREW = "M3"

_BOTTOM = (Align.CENTER, Align.CENTER, Align.MIN)


def motor_plate_coupon(spec: MotorSpec = MotorSpec()):
    side = spec.flange_mm + 2 * PLATE_MARGIN_MM
    plate = Box(side, side, PLATE_T_MM, align=_BOTTOM)
    plate -= Cylinder((spec.pilot_d_mm + 0.2) / 2, 3 * PLATE_T_MM)
    hp = spec.hole_pitch_mm / 2
    for x in (-hp, hp):
        for y in (-hp, hp):
            plate -= Pos(x, y, 0) * Cylinder(CLEAR["M5"] / 2, 3 * PLATE_T_MM)
    return plate


def bearing_seat_coupon(b: Bearing, offsets: tuple[float, ...] = (-0.1, 0.0, 0.1)):
    """One through-seat per offset; seat i is marked by i+1 small holes beside it."""
    pitch = b.D + SEAT_SPACING_MM
    t = b.B + 1.0
    length = len(offsets) * pitch
    plate = Box(length, b.D + 2 * SEAT_SPACING_MM, t, align=_BOTTOM)
    for i, o in enumerate(offsets):
        x = -length / 2 + pitch / 2 + i * pitch
        plate -= Pos(x, 0, 0) * Cylinder((b.D + o) / 2, 3 * t)
        for k in range(i + 1):
            plate -= Pos(x - (i * MARKER_PITCH_MM) / 2 + k * MARKER_PITCH_MM, -(b.D / 2 + SEAT_SPACING_MM / 2), 0) \
                * Cylinder(MARKER_HOLE_D_MM / 2, 3 * t)
    return plate


def servo_pocket_coupon(s: ServoSpec = ServoSpec()):
    L, W, H = s.body_mm
    plate = Box(s.tab_span_mm + 2 * PLATE_MARGIN_MM, W + 4 * PLATE_MARGIN_MM, PLATE_T_MM, align=_BOTTOM)
    plate -= Box(L + SERVO_POCKET_CLEAR_MM, W + SERVO_POCKET_CLEAR_MM, 3 * PLATE_T_MM)
    for x in (-s.tab_hole_pitch_mm / 2, s.tab_hole_pitch_mm / 2):
        plate -= Pos(x, 0, 0) * Cylinder(CLEAR["M2"] / 2 * 0.8, 3 * PLATE_T_MM)   # self-tapping M2
    return plate


def belt_clamp_coupon(drive: Drive = Drive()):
    """A 20-tooth strip of the 200T profile with a screw-down clamp plate area beside it."""
    teeth = drive.arm_pulley_teeth
    ring = gt2_ring(teeth, 10.0, 0.0)
    r = ring.bounding_box().size.X / 2
    chord = BELT_SAMPLE_TEETH * 2.0
    keep = Pos(r - BELT_SAMPLE_DEPTH_MM / 2, 0, 5.0) * Box(BELT_SAMPLE_DEPTH_MM, chord, 10.0)
    strip = ring & keep
    clamp_base = Pos(r - BELT_SAMPLE_DEPTH_MM - 10.0, 0, 0) * Box(20.0, chord, CLAMP_T_MM * 2, align=_BOTTOM)
    for y in (-chord / 4, chord / 4):
        clamp_base -= Pos(r - BELT_SAMPLE_DEPTH_MM - 10.0, y, 0) * Cylinder(CLEAR[CLAMP_SCREW] / 2 * 0.85, 30)
    return strip + clamp_base


COUPONS: dict[str, Callable[[], object]] = {
    "coupon_motor_plate": motor_plate_coupon,
    "coupon_608": lambda: bearing_seat_coupon(B608),
    "coupon_625": lambda: bearing_seat_coupon(B625),
    "coupon_6010": lambda: bearing_seat_coupon(B6010),
    "coupon_servo": servo_pocket_coupon,
    "coupon_belt": belt_clamp_coupon,
}
