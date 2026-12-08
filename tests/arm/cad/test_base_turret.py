import math

import pytest
from pytest import approx

from build123d import Box, Pos, Rot

from robotarm.cad.base import (SHELF_BOLTS, BaseParams, base_housing, base_motor_placement, base_motor_shelf,
                               bearing_clamp_ring, bearing_seat_z, shelf_holes, yaw_endstop_mount, yaw_switch_location)
from robotarm.cad.common import (BELT_CLAMP_MM, BELT_LOCK_SLOT_T_MM, CLEAR, GT2_BELT_T_MM, INSERT, cyl_faces, fits_bed,
                                 hole_centers)
from robotarm.cad.turret import (DECK_ACCESS_D_MM, LUG_BOTTOM_Z_MM, arm_endstop_mount, arm_motor_center, hub_preload_plate,
                                 level_bracket, ring_clamp_locations, shoulder_tower, tower_plate_holes, turret_deck)
from robotarm.cad.vendor import motor_solid, switch_solid
from robotarm.layout import (HOME_OVERTRAVEL_DEG, P1_LOCAL, arm_motor_axes_yz, arm_planes, base_levels, motor_face_x,
                             motor_slot_dir_yz, ring_od, tower_inner_x)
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


@pytest.mark.parametrize("body", [76.0, 81.0])
@pytest.mark.parametrize("rear", [15.0, 20.0])
def test_base_grows_with_motor_and_encoder(body, rear):
    """Final review finding #4: the base height follows MotorSpec, so the base motor's encoder bridge stays clear of
    the floor flange whatever body / rear-shaft length is measured (fixed 115 mm: rear 20 or body 81 hit it)."""
    from robotarm.cad.electronics import encoder_bridge
    m, bp = MotorSpec(body_len_mm=body, rear_shaft_len_mm=rear), BaseParams()
    lv = base_levels(bp, m)
    bridge = Pos(0, -Drive().cd_base_mm, lv.motor_face_z) * encoder_bridge(m)
    assert bridge.bounding_box().min.Z >= lv.flange_top_z + 2.0 - 1e-6
    assert (bridge & base_housing(bp, m)).volume < 1.0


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
    """Lowest flange corner and encoder-bridge screw head (motor at the slot end away from S) stay above the deck."""
    m, d = MotorSpec(), Drive()
    f = m.flange_mm / 2
    _, dz = motor_slot_dir_yz()
    for side in ("left", "right"):
        _, _, z = arm_motor_center(side)
        (_, ex), (_, ey) = arm_motor_axes_yz(side)
        cz = z + d.motor_slot_mm * dz
        corners = [cz + a * f * ex + b * f * ey for a in (-1, 1) for b in (-1, 1)]
        heads = [cz + hx * ex + hy * ey - 4.0 for hx, hy in encoder_bridge_holes(m)]
        assert min(corners + heads) >= base_levels().deck_top_z + 2.0


MIN_WEB_MM = 3.0     # thinnest printable wall between two holes of a motor plate


def _seg_dist(a0, a1, b0, b1) -> float:
    """Shortest distance between 2-D segments a0-a1 and b0-b1."""
    def pt_seg(p, q0, q1):
        vx, vy = q1[0] - q0[0], q1[1] - q0[1]
        ll = vx * vx + vy * vy
        t = 0.0 if ll == 0 else max(0.0, min(1.0, ((p[0] - q0[0]) * vx + (p[1] - q0[1]) * vy) / ll))
        return math.hypot(p[0] - q0[0] - t * vx, p[1] - q0[1] - t * vy)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    if cross(a0, a1, b0) * cross(a0, a1, b1) < 0 and cross(b0, b1, a0) * cross(b0, b1, a1) < 0:
        return 0.0
    return min(pt_seg(a0, b0, b1), pt_seg(a1, b0, b1), pt_seg(b0, a0, a1), pt_seg(b1, a0, a1))


def _stadium(hole):
    _, u, v, dia, sdir, half = hole
    if sdir is None:
        return (u, v), (u, v), dia / 2
    return (u - half * sdir[0], v - half * sdir[1]), (u + half * sdir[0], v + half * sdir[1]), dia / 2


def _min_web(holes):
    best = (math.inf, None)
    for i, a in enumerate(holes):
        for b in holes[i + 1:]:
            (a0, a1, ra), (b0, b1, rb) = _stadium(a), _stadium(b)
            best = min(best, (_seg_dist(a0, a1, b0, b1) - ra - rb, (a[0], b[0])), key=lambda t: t[0])
    return best


def test_seg_dist():
    assert _seg_dist((0, 0), (1, 0), (0, 2), (1, 2)) == approx(2.0)
    assert _seg_dist((0, 0), (1, 0), (3, 4), (3, 9)) == approx(math.hypot(2, 4))
    assert _seg_dist((0, -1), (0, 1), (-1, 0), (1, 0)) == 0.0


@pytest.mark.parametrize("side", ["left", "right"])
def test_tower_plate_webs(side):
    """Every pair of holes through a tower web (slots at both ends of travel) leaves a printable wall."""
    web, pair = _min_web(tower_plate_holes(side))
    assert web >= MIN_WEB_MM, (web, pair)


def test_shelf_webs():
    web, pair = _min_web(shelf_holes())
    assert web >= MIN_WEB_MM, (web, pair)


@pytest.mark.parametrize("side", ["left", "right"])
def test_tower_plate_holes_cut(side):
    """The tower really has every listed hole (centre and both slot ends open at mid-thickness)."""
    tower = shoulder_tower(side)
    x = (tower_inner_x() + motor_face_x()) / 2 * (-1 if side == "left" else 1)
    for name, y, z, _, sdir, half in tower_plate_holes(side):
        pts = [(y, z)] if sdir is None else [(y + k * half * sdir[0], z + k * half * sdir[1]) for k in (-1, 0, 1)]
        assert not any(tower.is_inside((x, py, pz)) for py, pz in pts), name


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
