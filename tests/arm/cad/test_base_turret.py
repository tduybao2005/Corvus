import math

import pytest
from pytest import approx

from robotarm.cad.base import (BaseParams, base_housing, base_motor_placement, base_motor_shelf, bearing_clamp_ring,
                               bearing_seat_z, yaw_endstop_mount)
from robotarm.cad.common import cyl_faces, fits_bed, hole_centers
from robotarm.cad.turret import (arm_endstop_mount, arm_motor_center, hub_preload_plate, level_bracket,
                                 shoulder_tower, turret_deck)
from robotarm.cad.vendor import motor_solid
from robotarm.layout import P1_LOCAL, arm_planes, base_levels
from robotarm.params import Drive
from robotarm.specs import MotorSpec, SwitchSpec, encoder_bridge_holes


@pytest.fixture(scope="module")
def housing():
    return base_housing()


@pytest.fixture(scope="module")
def deck():
    return turret_deck()


def _parts():
    return [base_housing(), bearing_clamp_ring(), base_motor_shelf(), yaw_endstop_mount(), turret_deck(),
            hub_preload_plate(), shoulder_tower("left"), shoulder_tower("right"), level_bracket(),
            arm_endstop_mount()]


@pytest.mark.slow
def test_parts_valid_and_fit():
    for p in _parts():
        assert p.is_valid and fits_bed(p)


def test_base_bolts(housing):
    hs = hole_centers(housing, 6.5)
    assert len(hs) == 8 and all(abs(math.hypot(x, y) - 120.0) < 0.05 for x, y in hs)


def test_bearing_seats(housing):
    z = sorted({round(c[2], 2) for c, _ in cyl_faces(housing, 80.0)})
    assert len(z) == 2 and z[1] - z[0] == approx(50.0, abs=0.1)
    assert tuple(sorted(bearing_seat_z())) == approx(tuple(z), abs=0.1)


def test_base_motor_inside_wall(housing):
    bp, d, m = BaseParams(), Drive(), MotorSpec()
    assert d.cd_base_mm + d.motor_slot_mm + m.flange_mm / 2 <= bp.od_mm / 2 - bp.wall_mm - 3
    for dc in (-d.motor_slot_mm, d.motor_slot_mm):
        assert (base_motor_placement(dc) * motor_solid(m) & housing).volume < 1.0


def test_base_encoder_above_flange():
    bp = BaseParams()
    lv = base_levels(bp)
    assert lv.motor_face_z - MotorSpec().body_len_mm - bp.encoder_allowance_mm >= lv.flange_top_z + 2


def test_shelf_slots_follow_motor():
    shelf = base_motor_shelf()
    m, d = MotorSpec(), Drive()
    z = base_levels().motor_face_z + BaseParams().shelf_t_mm / 2
    hp = m.hole_pitch_mm / 2
    pts = []
    for dc in (-d.motor_slot_mm, 0.0, d.motor_slot_mm):
        cy = -d.cd_base_mm + dc
        pts += [(sx * hp, cy + sy * hp, z) for sx in (-1, 1) for sy in (-1, 1)]
        pts += [(hx, cy + hy, z) for hx, hy in encoder_bridge_holes(m)]
        pts.append((0.0, cy, z))   # shaft / pulley hub
    assert not any(shelf.is_inside(p) for p in pts)
    assert shelf.is_inside((m.hole_pitch_mm / 2, -d.cd_base_mm - m.hole_pitch_mm / 2 - 12.0, z))


def test_deck_hub(deck):
    assert deck.bounding_box().size.X == approx(260.0, abs=0.5)
    assert hole_centers(deck, 36.0) == [approx((0.0, 0.0), abs=0.01)]
    assert cyl_faces(deck, 50.0)


def test_deck_top_in_range():
    assert 100.0 <= base_levels().deck_top_z <= 135.0


@pytest.mark.parametrize("side", ["left", "right"])
def test_shoulder_axis(side):
    cs = cyl_faces(shoulder_tower(side), 8.1)
    assert cs and all(c[1] == approx(0.0, abs=0.01) and c[2] == approx(240.0, abs=0.01) for c, _ in cs)
    assert all(abs(d[0]) == approx(1.0) for _, d in cs)


def test_arm_motor_distance():
    for side in ("left", "right"):
        x, y, z = arm_motor_center(side)
        assert math.hypot(y - 0.0, z - 240.0) == approx(120.0, abs=0.01)
        assert (x < 0) == (side == "left")


def test_arm_motor_above_deck():
    m, d = MotorSpec(), Drive()
    for side in ("left", "right"):
        _, y, z = arm_motor_center(side)
        # furthest slot position moves the motor away from S
        k = (d.cd_arm_mm + d.motor_slot_mm) / d.cd_arm_mm
        z_out = 240.0 + (z - 240.0) * k
        lowest = min(z_out - m.flange_mm / 2, z_out - (m.flange_mm / 2 + 8.0) - 4.0)
        assert lowest >= base_levels().deck_top_z + 2.0


def test_arm_planes_ordered_and_clear():
    p = arm_planes()
    order = ["shoulder_pulley", "upper_arm", "fixed", "level_rods", "forearm", "rod_elbow", "crank",
             "elbow_pulley"]
    for a, b in zip(order, order[1:]):
        assert p[a][1] <= p[b][0], (a, b)
    assert p["crank"][1] - p["crank"][0] >= 6.0
    assert p["shoulder_pulley"][0] > -65.0 and p["elbow_pulley"][1] < 65.0
    assert p["fixed"][0] < 0.0 < p["rod_elbow"][1]   # gripper at x=0 can hang between the wrist cheeks


def test_level_bracket_pin():
    b = level_bracket()
    p = arm_planes()["fixed"]
    centers = [c for c, d in cyl_faces(b, 6.4) if abs(abs(d[0]) - 1.0) < 1e-6]
    assert any(c[1] == approx(P1_LOCAL[0], abs=0.01) and c[2] == approx(240.0 + P1_LOCAL[1], abs=0.01)
               for c in centers)
    assert b.bounding_box().min.X >= p[0] - 10.5 - 1e-6


def test_endstop_holes():
    hs = hole_centers(yaw_endstop_mount(), SwitchSpec().hole_d_mm)
    assert len(hs) == 2 and math.dist(*hs) == approx(9.5, abs=0.01)
    hs = hole_centers(arm_endstop_mount(), SwitchSpec().hole_d_mm)
    assert len(hs) == 2 and math.dist(*hs) == approx(9.5, abs=0.01)


def test_clamp_and_preload_holes():
    assert len(hole_centers(bearing_clamp_ring(), 4.5)) == 6
    assert len(hole_centers(hub_preload_plate(), 4.5)) == 4
