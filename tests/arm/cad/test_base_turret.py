import math

import pytest
from pytest import approx

from build123d import Box, Pos, Rot

from robotarm.cad.base import (SHELF_BOLTS, BaseParams, base_housing, base_motor_placement, base_motor_shelf,
                               bearing_clamp_ring, bearing_seat_z, yaw_endstop_mount, yaw_switch_location)
from robotarm.cad.common import (BELT_CLAMP_MM, BELT_LOCK_SLOT_T_MM, CLEAR, GT2_BELT_T_MM, INSERT, cyl_faces, fits_bed,
                                 hole_centers)
from robotarm.cad.turret import (DECK_ACCESS_D_MM, LUG_BOTTOM_Z_MM, arm_endstop_mount, arm_motor_center, hub_preload_plate,
                                 level_bracket, ring_clamp_locations, shoulder_tower, turret_deck)
from robotarm.cad.vendor import motor_solid, switch_solid
from robotarm.layout import HOME_OVERTRAVEL_DEG, P1_LOCAL, arm_planes, base_levels, ring_od
from robotarm.params import Drive, JointLimits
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
        assert p.is_valid and len(p.solids()) == 1 and fits_bed(p)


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


def test_shelf_slides():
    """Motor bolts rigidly to the shelf; the whole shelf slides +/-slot along y to tension the belt."""
    shelf = base_motor_shelf()
    m, d = MotorSpec(), Drive()
    z = base_levels().motor_face_z + BaseParams().shelf_t_mm / 2
    hp = m.hole_pitch_mm / 2
    cy = -d.cd_base_mm
    holes = [(sx * hp, cy + sy * hp) for sx in (-1, 1) for sy in (-1, 1)]
    holes += [(hx, cy + hy) for hx, hy in encoder_bridge_holes(m)]
    assert not any(shelf.is_inside((x, y, z)) for x, y in holes + [(0.0, cy)])
    assert all(shelf.is_inside((x, y + s * d.motor_slot_mm, z)) for x, y in holes for s in (-1, 1))
    for x, y in SHELF_BOLTS:
        assert not any(shelf.is_inside((x, y + dy, z)) for dy in (-d.motor_slot_mm, 0.0, d.motor_slot_mm))
    assert shelf.is_inside((hp, cy - hp - 12.0, z))


def test_jack_screw_aligned(housing):
    def along_y(part, dia):
        return [c for c, ax in cyl_faces(part, dia) if abs(abs(ax[1]) - 1) < 1e-6]

    shelf = base_motor_shelf()
    lug, ins = along_y(housing, CLEAR["M4"]), along_y(shelf, INSERT["M4"])
    assert len(lug) == 1 and len(ins) == 1
    assert (lug[0][0], lug[0][2]) == approx((ins[0][0], ins[0][2]), abs=0.01)
    assert lug[0][1] < ins[0][1]          # screw head outside: pulling moves the shelf away from the axis
    x, z = ins[0][0] + 4.0, ins[0][2]     # beside the screw hole (the axis itself is a hole in both parts)
    free = [not housing.is_inside((x, y, z)) and not shelf.is_inside((x, y, z))
            for y in (lug[0][1] + 0.1 * k for k in range(150))]
    start = free.index(True)
    assert free.index(False, start) - start >= 10 * Drive().motor_slot_mm   # room for the shelf to slide to the lug
    assert shelf.bounding_box().max.Z < LUG_BOTTOM_Z_MM     # the deck's yaw lug sweeps over the rear tab


def test_deck_access_holes(deck):
    radii = sorted({round(math.hypot(x, y), 2) for x, y in SHELF_BOLTS})
    hs = hole_centers(deck, DECK_ACCESS_D_MM)
    assert hs == [approx((0.0, -r), abs=0.01) for r in reversed(radii)]


def test_ring_belt_lock(deck):
    r_od = ring_od() / 2
    z = sum(base_levels().ring_z) / 2
    assert deck.is_inside((0.0, r_od - 9.5, z))                              # centre web
    for s in (-1, 1):
        assert not deck.is_inside((s * BELT_LOCK_SLOT_T_MM, r_od - 9.5, z))  # clamp pocket under each slot
        assert not deck.is_inside((s * BELT_LOCK_SLOT_T_MM, r_od - 2.0, z))
        assert deck.is_inside((s * (BELT_LOCK_SLOT_T_MM + 3.0), r_od - 3.0, z))
    w, h, L = BELT_CLAMP_MM
    env = Pos(0, -GT2_BELT_T_MM / 2, 0) * Box(w + 2 * GT2_BELT_T_MM, h + GT2_BELT_T_MM, L)
    locs = ring_clamp_locations()
    assert len(locs) == 2 and all((deck & (loc * env)).volume < 1e-3 for loc in locs)


@pytest.mark.slow
def test_yaw_lug_meets_switch_lever_only_past_limit(deck):
    lo, hi = JointLimits().yaw
    sw = yaw_switch_location() * switch_solid()
    for yaw in (lo, 0.0, hi - 1.0, hi):
        assert (Rot(0, 0, -yaw) * deck & sw).volume < 1e-3, yaw
    assert (Rot(0, 0, -(hi + HOME_OVERTRAVEL_DEG + 0.5)) * deck & sw).volume > 0.0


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
