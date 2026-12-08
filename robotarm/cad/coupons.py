"""Small fit-test prints: print these first, then correct specs.py before printing the real parts."""
from __future__ import annotations

from typing import Callable

from build123d import Align, Box, Cylinder, Location, Pos, Rot

from ..layout import ENDSTOP_FLAG_R_MM, arm_planes, driven_clamp_local_deg
from ..params import Drive, gt2_pd
from ..specs import B608, B625, B6010, Bearing, MotorSpec, ServoSpec
from .arm import pulley_clamp_locations, shoulder_pulley
from .common import CLEAR, GT2_OD_REDUCTION_MM

PLATE_T_MM = 5.0
PLATE_MARGIN_MM = 5.0
SEAT_SPACING_MM = 10.0
MARKER_HOLE_D_MM = 2.0
MARKER_PITCH_MM = 4.0
SERVO_POCKET_CLEAR_MM = 0.3
BELT_COUPON_IN_MM = 20.0        # sector reaches this far inside the pulley tip circle
BELT_COUPON_OUT_MM = 1.0        # ... and this far past the endstop flag
BELT_COUPON_HALF_T_MM = 16.0    # tangential half-width (belt-lock pocket is +/-10.5)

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


def _belt_coupon_frame(drive: Drive) -> Location:
    """Group frame of the shoulder pulley -> coupon frame: clamp radius along +Y, pulley axis along +Z, sector
    centred on the origin, bottom face on z = 0."""
    x0, x1 = arm_planes()["shoulder_pulley"]
    r_od = (gt2_pd(drive.arm_pulley_teeth) - GT2_OD_REDUCTION_MM) / 2
    r_mid = (r_od - BELT_COUPON_IN_MM + ENDSTOP_FLAG_R_MM + BELT_COUPON_OUT_MM) / 2
    return Pos(0, 0, (x1 - x0) / 2) * Rot(0, -90, 0) * Pos(-(x0 + x1) / 2, -r_mid, 0) \
        * Rot(-driven_clamp_local_deg("alpha"), 0, 0)


def belt_clamp_coupon(drive: Drive = Drive()):
    """A sector of the real shoulder pulley round its belt lock (pocket, slots, endstop flag), laid flat: prints in
    minutes and proves the clamp blocks, the belt and the tooth profile before the full driven pulley is printed."""
    x0, x1 = arm_planes()["shoulder_pulley"]
    r_od = (gt2_pd(drive.arm_pulley_teeth) - GT2_OD_REDUCTION_MM) / 2
    r_in, r_out = r_od - BELT_COUPON_IN_MM, ENDSTOP_FLAG_R_MM + BELT_COUPON_OUT_MM
    keep = Rot(driven_clamp_local_deg("alpha"), 0, 0) * Pos((x0 + x1) / 2, (r_in + r_out) / 2, 0) \
        * Box(x1 - x0 + 2, r_out - r_in, 2 * BELT_COUPON_HALF_T_MM)
    return _belt_coupon_frame(drive) * (shoulder_pulley(drive) & keep)


def belt_coupon_clamp_locations(drive: Drive = Drive()) -> list[Location]:
    """Seated belt-clamp blocks in the coupon frame."""
    f = _belt_coupon_frame(drive)
    return [f * loc for loc in pulley_clamp_locations("alpha", drive)]


COUPONS: dict[str, Callable[[], object]] = {
    "coupon_motor_plate": motor_plate_coupon,
    "coupon_608": lambda: bearing_seat_coupon(B608),
    "coupon_625": lambda: bearing_seat_coupon(B625),
    "coupon_6010": lambda: bearing_seat_coupon(B6010),
    "coupon_servo": servo_pocket_coupon,
    "coupon_belt": belt_clamp_coupon,
}
