import math

import pytest
from build123d import Box, Pos, Rot
from pytest import approx

from robotarm.cad.arm import (belt_clamp, elbow_crank, elbow_lever, elbow_pulley, forearm, pulley_clamp_locations,
                              shoulder_pulley, upper_arm)
from robotarm.cad.common import (BELT_CLAMP_MM, BELT_LOCK_SLOT_T_MM, BELT_LOCK_SLOT_W_MM, GT2_BELT_T_MM, cyl_faces,
                                 fits_bed, hole_centers)
from robotarm.cad.linkage_parts import (WRIST_MOUNT_XY, RodEndParams, elbow_triangle, rod_end, rod_jig,
                                        tube_cut_length, wrist_plate)
from robotarm.cad.turret import arm_switch_location
from robotarm.cad.vendor import switch_solid
from robotarm.layout import (ENDSTOP_FLAG_R_MM, HOME_OVERTRAVEL_DEG, PLANE_GAP_MM, ROD_PLANE_T_MM, arm_planes,
                             driven_clamp_local_deg, shoulder_yz)
from robotarm.params import ArmGeometry, Drive, JointLimits, StructureParams, gt2_pd

GEO = ArmGeometry()
R_OD = (gt2_pd(Drive().arm_pulley_teeth) - 0.508) / 2
PULLEYS = [(shoulder_pulley, "shoulder_pulley", "alpha"), (elbow_pulley, "elbow_pulley", "beta")]


def _yz_centers(part, d):
    """(y, z) of the axes of cylindrical faces of diameter d that run along x (the joint axes)."""
    return sorted({(round(c[1], 3), round(c[2], 3)) for c, ax in cyl_faces(part, d) if abs(abs(ax[0]) - 1) < 1e-6})


def _polar(deg, r):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


def test_link_pin_distances():
    assert _yz_centers(upper_arm(), 22.0) == [approx((0.0, 0.0), abs=0.01), approx((GEO.L2, 0.0), abs=0.01)]
    assert _yz_centers(forearm(), 22.0) == [approx((0.0, 0.0), abs=0.01), approx((GEO.L3, 0.0), abs=0.01)]


@pytest.mark.parametrize("make", [elbow_crank, elbow_lever])
def test_crank_pin_distance(make):
    p = make()
    assert _yz_centers(p, 22.0) == [approx((0.0, 0.0), abs=0.01)]
    assert _yz_centers(p, 6.4) == [approx((-GEO.crank, 0.0), abs=0.01)]


def test_level_pins():
    t = elbow_triangle()
    assert _yz_centers(t, 22.0) == [approx((0.0, 0.0), abs=0.01)]
    pins = _yz_centers(t, 6.4)
    assert len(pins) == 2
    for deg in (GEO.u1_deg, GEO.u2_deg):
        assert any(p == approx(_polar(deg, GEO.level_arm), abs=0.01) for p in pins), deg
    w = wrist_plate()
    assert _yz_centers(w, 22.0) == [approx((0.0, 0.0), abs=0.01)]
    assert _yz_centers(w, 6.4) == [approx(_polar(GEO.u2_deg, GEO.level_arm), abs=0.01)]


_SP = StructureParams()


@pytest.mark.parametrize("make,depth,width", [(upper_arm, _SP.ua_depth_mm, _SP.ua_width_mm),
                                              (forearm, _SP.fa_depth_mm, _SP.fa_width_mm)])
def test_sections_match_structure(make, depth, width):
    t = StructureParams().wall_mm
    sl = make() & Pos(0, GEO.L2 / 2, 0) * Box(200, 1.0, 200)
    assert sl.volume == approx(width * depth - (width - 2 * t) * (depth - 2 * t), rel=0.02)
    bb = sl.bounding_box()
    assert (bb.size.X, bb.size.Z) == approx((width, depth), abs=0.01)


@pytest.mark.parametrize("make,plane,joint", PULLEYS)
def test_pulleys_full_ring(make, plane, joint):
    p = make()
    x = sum(arm_planes()[plane]) / 2
    r = gt2_pd(Drive().arm_pulley_teeth) / 2 - 3
    for k in range(8):
        y, z = _polar(45 * k, r)
        assert p.is_inside((x, y, z)), k


@pytest.mark.parametrize("make,plane,joint", PULLEYS)
def test_belt_lock_pockets(make, plane, joint):
    p = make()
    x = sum(arm_planes()[plane]) / 2
    a = math.radians(driven_clamp_local_deg(joint))

    def pt(radial, tang):
        return (x, radial * math.cos(a) - tang * math.sin(a), radial * math.sin(a) + tang * math.cos(a))

    assert p.is_inside(pt(R_OD - 9.5, 0.0))                           # centre web between the two pockets
    for s in (-1, 1):
        assert not p.is_inside(pt(R_OD - 9.5, s * BELT_LOCK_SLOT_T_MM))  # clamp pocket under each slot
        assert not p.is_inside(pt(R_OD - 2.0, s * BELT_LOCK_SLOT_T_MM))   # belt slot open to the rim
        assert p.is_inside(pt(R_OD - 3.0, s * (BELT_LOCK_SLOT_T_MM + 3.0)))
    assert p.is_inside(pt(ENDSTOP_FLAG_R_MM - 2.0, 0.0))              # endstop flag


@pytest.mark.parametrize("make,plane,joint", PULLEYS)
def test_belt_lock_tongue_is_anchored(make, plane, joint):
    """The rim tongue between the two belt slots carries both clamp roofs: it must stay joined to the wheel body."""
    assert len(make().solids()) == 1


def _belt_envelope():
    """Clamp block wrapped by the belt end (sides and inner face); block frame: X tangential, Y radial out."""
    w, h, L = BELT_CLAMP_MM
    return Pos(0, -GT2_BELT_T_MM / 2, 0) * Box(w + 2 * GT2_BELT_T_MM, h + GT2_BELT_T_MM, L)


@pytest.mark.parametrize("make,plane,joint", PULLEYS)
def test_belt_clamp_fits_pocket(make, plane, joint):
    p = make()
    locs = pulley_clamp_locations(joint)
    assert len(locs) == 2
    for loc in locs:
        assert (p & (loc * _belt_envelope())).volume < 1e-3
    w, h, L = BELT_CLAMP_MM
    assert w + 2 * GT2_BELT_T_MM > BELT_LOCK_SLOT_W_MM + 2   # wrapped block cannot pull out through the slot
    assert belt_clamp().bounding_box().size.Z == approx(L, abs=0.01)


@pytest.mark.parametrize("make,plane,joint", PULLEYS)
def test_flag_meets_switch_lever_only_past_limit(make, plane, joint):
    lo, hi = getattr(JointLimits(), joint)
    sy, sz = shoulder_yz()
    p = make()
    sw = arm_switch_location(joint) * switch_solid()

    def at(q):
        return Pos(0, sy, sz) * Rot(q, 0, 0) * p

    for q in (lo, lo + 1.0, (lo + hi) / 2, hi):
        assert (at(q) & sw).volume < 1e-3, q
    assert (at(lo - HOME_OVERTRAVEL_DEG - 0.5) & sw).volume > 0.0


def test_rod_end_fits_plane():
    rp = RodEndParams()
    e = rod_end(rp)
    bb = e.bounding_box()
    assert bb.size.Z <= ROD_PLANE_T_MM - 1.0 + 1e-6
    assert (rp.tube_od_mm - ROD_PLANE_T_MM) / 2 < PLANE_GAP_MM        # glued tube stays inside the plane gaps
    seats = [c for c, ax in cyl_faces(e, rp.bearing.D) if abs(abs(ax[2]) - 1) < 1e-6]
    assert seats and all(c[0] == approx(0.0, abs=0.01) and c[1] == approx(0.0, abs=0.01) for c in seats)
    assert bb.max.Y == approx(rp.pin_to_socket_mm + rp.socket_depth_mm, abs=0.01)
    spigot = cyl_faces(e, rp.tube_od_mm - 2 * rp.tube_wall_mm - 0.1)
    assert spigot and all(abs(abs(ax[1]) - 1) < 1e-6 for _, ax in spigot)


def test_rod_lengths():
    rp = RodEndParams()
    assert GEO.L2 == GEO.L3     # one jig and one tube length for all three rods
    assert tube_cut_length(GEO.L2, rp) + 2 * rp.pin_to_socket_mm == approx(GEO.L2)
    hs = hole_centers(rod_jig(), 6.4)
    assert len(hs) == 2 and math.dist(*hs) == approx(GEO.L2, abs=0.01)


def test_wrist_mount_holes():
    hs = hole_centers(wrist_plate(), 4.2)
    assert len(hs) == 4 and len(WRIST_MOUNT_XY) == 4
    assert hs == [approx(p, abs=0.01) for p in sorted(WRIST_MOUNT_XY)]
    assert sum(x for x, _ in hs) / 4 == approx(0.0, abs=0.01)              # gripper centred on the TCP plane
    assert sum(y for _, y in hs) / 4 == approx(GEO.tool_fwd, abs=0.01)     # ... and over the TCP


def _plane_spans():
    p = arm_planes()
    return [
        (upper_arm, p["shoulder_pulley"][1], p["upper_arm"][1]),
        (shoulder_pulley, *p["shoulder_pulley"]),
        (forearm, *p["forearm"]),
        (elbow_lever, p["forearm"][1], p["crank"][1]),
        (elbow_crank, p["level_rods"][0], p["crank"][1]),
        (elbow_pulley, *p["elbow_pulley"]),
        (elbow_triangle, p["fixed"][0], p["level_rods"][1]),
        (wrist_plate, p["fixed"][0], p["crank"][0]),
    ]


@pytest.mark.parametrize("make,x0,x1", _plane_spans())
def test_parts_stay_in_planes(make, x0, x1):
    bb = make().bounding_box()
    assert bb.min.X >= x0 - 1e-6 and bb.max.X <= x1 + 1e-6


@pytest.mark.parametrize("a,b", [(upper_arm, shoulder_pulley), (forearm, elbow_lever), (elbow_crank, elbow_pulley)])
def test_bolted_pairs_touch_without_overlap(a, b):
    assert (a() & b()).volume < 1e-3


@pytest.mark.slow
def test_arm_parts_valid_fit():
    for make in (upper_arm, shoulder_pulley, forearm, elbow_lever, elbow_pulley, elbow_crank, belt_clamp, rod_end,
                 elbow_triangle, wrist_plate, rod_jig):
        p = make()
        assert p.is_valid and len(p.solids()) == 1 and fits_bed(p), make.__name__
