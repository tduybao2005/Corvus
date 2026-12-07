import math

import pytest
from pytest import approx

from robotarm.board import all_targets, square_xy
from robotarm.kinematics import Joints, fk, ik, park
from robotarm.linkage import GROUPS, group_transforms, linkage_points, transmission_angles
from robotarm.params import BoardParams


def _poses():
    b = BoardParams()
    extra = [ik(*square_xy(s), b.z_grasp_mm) for s in ("e4", "h8")]
    gx, gy = all_targets(b)["G00"]
    extra.append(ik(gx, gy, b.z_grasp_mm))
    return [Joints(0, 90, 0), Joints(30, 10, -23), Joints(-60, 105, -36), park()] + extra


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _apply(m, p):
    v = (p[0], p[1], p[2], 1.0)
    return tuple(sum(m[i][k] * v[k] for k in range(4)) for i in range(3))


def test_parallelograms_keep_lengths():
    for j in _poses():
        p = linkage_points(j)
        assert _dist(p["C"], p["R"]) == approx(320.0, abs=1e-9)
        assert _dist(p["P1"], p["Q1"]) == approx(320.0, abs=1e-9)
        assert _dist(p["Q2"], p["W2"]) == approx(320.0, abs=1e-9)
        assert _dist(p["S"], p["C"]) == approx(60.0, abs=1e-9)
        assert _dist(p["E"], p["R"]) == approx(60.0, abs=1e-9)
        for a, b in (("S", "P1"), ("E", "Q1"), ("E", "Q2"), ("W", "W2")):
            assert _dist(p[a], p[b]) == approx(45.0, abs=1e-9)
        assert p["TCP"] == approx((p["W"][0] + 40.0, p["W"][1] - 140.0), abs=1e-9)


def test_tcp_matches_fk():
    for j in _poses():
        x, y, z = fk(j)
        tcp = linkage_points(j)["TCP"]
        assert math.hypot(x, y) == approx(tcp[0], abs=1e-9)
        assert z == approx(tcp[1], abs=1e-9)


@pytest.mark.parametrize("S", [50.0, 57.0])
@pytest.mark.parametrize("side", ["w", "b"])
def test_transmission_angles_over_targets(S, side):
    b = BoardParams(square_mm=S, robot_side=side)
    for name, (x, y) in all_targets(b).items():
        for z in (b.z_grasp_mm, b.z_travel_mm):  # working heights; z_high is a reach-margin check only
            ta = transmission_angles(ik(x, y, z))
            assert min(ta.values()) >= 30.0, (name, z, ta)


@pytest.mark.parametrize("S", [50.0, 57.0])
def test_transmission_at_reach_check_height(S):
    # z_high is never used for moves; far corners there reach ~28.3 deg on the elbow drive (S=57).
    # Guard against the geometry drifting further toward the parallelogram dead point.
    b = BoardParams(square_mm=S)
    worst = min(min(transmission_angles(ik(x, y, b.z_high_mm)).values()) for x, y in all_targets(b).values())
    assert worst >= 28.0


def test_transmission_angle_values():
    ta = transmission_angles(Joints(0, 65, -30))
    # elbow drive: gamma = 85 -> 85; level1: |65 - 155| = 90; level2: |-30 - 47.5| = 77.5
    assert ta == approx({"elbow_drive": 85.0, "level1": 90.0, "level2": 77.5})


def test_group_transforms_place_tcp():
    for j in _poses():
        t = group_transforms(j)
        assert set(t) == set(GROUPS)
        assert _apply(t["wrist"], (0.0, 40.0, -140.0)) == approx(fk(j), abs=1e-9)


def test_group_transforms_base_and_turret():
    j = Joints(30, 10, -23)
    t = group_transforms(j)
    eye = tuple(tuple(1.0 if i == k else 0.0 for k in range(4)) for i in range(4))
    assert t["base"] == eye
    c, s = math.cos(math.radians(-30)), math.sin(math.radians(-30))
    rz = ((c, -s, 0.0, 0.0), (s, c, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    for row, exp in zip(t["turret"], rz):
        assert row == approx(exp, abs=1e-12)


def test_group_transforms_link_direction():
    # upper_arm local +Y (length L2) lands on the elbow E
    j = Joints(20, 70, -40)
    p = linkage_points(j)
    e = _apply(group_transforms(j)["upper_arm"], (0.0, 320.0, 0.0))
    yaw = math.radians(20)
    assert e == approx((p["E"][0] * math.sin(yaw), p["E"][0] * math.cos(yaw), p["E"][1]), abs=1e-9)
