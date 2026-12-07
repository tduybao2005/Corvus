import pytest
from build123d import Box, Compound, Cylinder, Pos
from pytest import approx

from robotarm.cad.common import box_tube, cyl_faces, drop_slivers, fits_bed, gt2_ring, hole_centers
from robotarm.cad.coupons import COUPONS, bearing_seat_coupon, motor_plate_coupon
from robotarm.cad.vendor import (as5600_solid, bearing_solid, gt2_pulley_solid, motor_solid, servo_solid,
                                 switch_solid)
from robotarm.params import gt2_pd
from robotarm.specs import B608, B6010, AS5600Spec, MotorSpec, encoder_bridge_holes


def test_motor_spec_defaults():
    s = MotorSpec()
    assert (s.hole_pitch_mm, s.hole_d_mm, s.pilot_d_mm) == (47.14, 5.2, 38.1)


def test_encoder_bridge_holes_outside_flange():
    m = MotorSpec()
    (x1, y1), (x2, y2) = encoder_bridge_holes(m)
    assert (x1, x2) == approx((-(m.flange_mm / 2 + 8), m.flange_mm / 2 + 8)) and y1 == y2 == 0


@pytest.mark.parametrize("pitch", [47.14, 50.0])
def test_coupon_follows_motor_spec(pitch):
    c = motor_plate_coupon(MotorSpec(hole_pitch_mm=pitch))
    hs = hole_centers(c, 5.5)
    assert len(hs) == 4
    assert all(abs(abs(x) - pitch / 2) < 0.01 and abs(abs(y) - pitch / 2) < 0.01 for x, y in hs)
    assert len(hole_centers(c, MotorSpec().pilot_d_mm + 0.2)) == 1


def test_bearing_seat_variants():
    c = bearing_seat_coupon(B608)
    assert all(len(hole_centers(c, 22.0 + o)) == 1 for o in (-0.1, 0.0, 0.1))


def test_gt2_ring_od():
    bb = gt2_ring(200, 10, 8).bounding_box()
    assert bb.size.X == approx(gt2_pd(200) - 0.508, abs=0.05)


def test_fits_bed():
    assert fits_bed(Box(400, 20, 10)) and not fits_bed(Box(430, 20, 10)) and not fits_bed(Cylinder(160, 5))
    assert not fits_bed(Box(20, 20, 310))


def test_cyl_faces_reports_axis():
    part = Box(40, 40, 10) - Cylinder(4, 20)
    (c, d), = cyl_faces(part, 8.0)
    assert c[:2] == approx((0.0, 0.0), abs=1e-6) and abs(d[2]) == approx(1.0)
    assert hole_centers(part, 8.0) == [approx((0.0, 0.0), abs=1e-6)]


def test_box_tube_along_y():
    t = box_tube(100, 44, 32, 2.25)
    bb = t.bounding_box()
    assert (bb.min.Y, bb.max.Y) == approx((0.0, 100.0)) and (bb.size.X, bb.size.Z) == approx((32.0, 44.0))
    assert t.volume == approx(100 * (32 * 44 - 27.5 * 39.5), rel=1e-6)


def test_vendor_solids_valid():
    m = MotorSpec()
    motor = motor_solid(m)
    bb = motor.bounding_box()
    assert bb.size.X == approx(m.flange_mm, abs=0.01)
    assert bb.size.Z == approx(m.body_len_mm + m.shaft_len_mm + m.rear_shaft_len_mm + m.pilot_h_mm, abs=0.01)
    for s in (motor, bearing_solid(B6010), gt2_pulley_solid(20, 6.35), servo_solid(), switch_solid(),
              as5600_solid(AS5600Spec())):
        assert s.is_valid and s.volume > 0


def test_coupons_valid_and_fit():
    for name, f in COUPONS.items():
        p = f()
        assert p.is_valid and len(p.solids()) == 1 and fits_bed(p), name


def test_belt_coupon_is_pulley_lock_sector():
    """The belt coupon is a printable slice of the real 200T pulley round its belt lock: both clamp blocks seat
    in it without overlap, it is as thick as the pulley and it stays small."""
    from robotarm.cad.arm import belt_clamp
    from robotarm.cad.coupons import belt_clamp_coupon, belt_coupon_clamp_locations
    from robotarm.layout import arm_planes

    c = belt_clamp_coupon()
    x0, x1 = arm_planes()["shoulder_pulley"]
    bb = c.bounding_box()
    assert bb.size.Z == approx(x1 - x0, abs=0.01)
    assert max(bb.size.X, bb.size.Y) < 60.0
    locs = belt_coupon_clamp_locations()
    assert len(locs) == 2
    for loc in locs:
        blk = belt_clamp().locate(loc)
        assert (blk & c).volume < 1.0
        p = blk.center()
        assert bb.min.X < p.X < bb.max.X and bb.min.Y < p.Y < bb.max.Y


def test_drop_slivers_removes_only_tiny_fragments():
    big, tiny, other = Box(10, 10, 10), Pos(20, 0, 0) * Box(0.1, 0.1, 0.1), Pos(40, 0, 0) * Box(5, 5, 5)
    assert len(drop_slivers(Compound([big, tiny])).solids()) == 1
    assert len(drop_slivers(Compound([big, tiny, other])).solids()) == 2     # a real second body is kept
