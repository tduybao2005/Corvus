import pytest
from pytest import approx

from robotarm.board import all_targets
from robotarm.kinematics import PARK_TCP, Joints, Unreachable, fk, gamma, ik, joints_to_steps, limit_margin, park
from robotarm.params import ArmGeometry, GripperParams, BoardParams, Drive, JointLimits, clamp_travel_ok, gt2_pd, teeth_in_mesh


def test_fk_reference_poses():
    assert fk(Joints(0, 90, 0)) == approx((0.0, 360.0, 420.0))
    assert fk(Joints(90, 90, 0)) == approx((360.0, 0.0, 420.0))


@pytest.mark.parametrize("S", [50.0, 57.0])
@pytest.mark.parametrize("side", ["w", "b"])
def test_ik_round_trip_all_targets(S, side):
    b = BoardParams(square_mm=S, robot_side=side)
    for name, (x, y) in all_targets(b).items():
        for z in (b.z_grasp_mm, b.z_travel_mm, b.z_high_mm):
            j = ik(x, y, z)
            assert fk(j) == approx((x, y, z), abs=1e-6), name
            assert limit_margin(j) >= 5.0, (name, z)


def test_unreachable_gamma():
    with pytest.raises(Unreachable, match="gamma"):
        ik(0, 30, 30)


def test_unreachable_reach():
    with pytest.raises(Unreachable, match="reach"):
        ik(0, 800, 30)


def test_unreachable_yaw():
    with pytest.raises(Unreachable, match="yaw"):
        ik(0, -300, 100)


def test_unreachable_on_shoulder_axis():
    # wrist point exactly on the shoulder axis: D == 0, must not divide by zero
    with pytest.raises(Unreachable, match="gamma"):
        ik(0, 40, 100)


def test_gamma():
    assert gamma(Joints(0, 90, 0)) == 90.0


def test_steps():
    assert joints_to_steps(Joints(90, 0, 0)) == (12800, 0, 0)
    assert joints_to_steps(Joints(0, 9, -9)) == (0, 1840, -1840)   # 230T: ratio 11.5


def test_park():
    j = park()
    assert limit_margin(j) >= 5.0 and fk(j) == approx(PARK_TCP)


def test_park_in_front_of_board():
    b = BoardParams()
    assert PARK_TCP[1] < b.near_edge_mm and PARK_TCP[2] - GripperParams().pad_h_mm / 2 >= b.king_height_mm + 10


def test_level_arms_centred_on_joint_ranges():
    """u1/u2 sit 90 deg past the middle of the alpha/beta ranges: equal level-rod clearance at both range ends."""
    g, lim = ArmGeometry(), JointLimits()
    assert g.u1_deg == approx(sum(lim.alpha) / 2 + 90) and g.u2_deg == approx(sum(lim.beta) / 2 + 90)


def test_drive():
    d = Drive()
    assert (d.ratio("yaw"), d.ratio("alpha"), d.ratio("beta")) == (8.0, 11.5, 11.5)
    assert clamp_travel_ok(150, d.cd_arm_mm, d.arm_pulley_teeth, d.arm_motor_teeth) and \
        clamp_travel_ok(165, d.cd_arm_mm, d.arm_pulley_teeth, d.arm_motor_teeth)
    assert gt2_pd(20) == approx(12.732, abs=1e-3) and gt2_pd(30) == approx(19.099, abs=1e-3)
    assert gt2_pd(200) == approx(127.324, abs=1e-3) and gt2_pd(240) == approx(152.789, abs=1e-3)
    for dc in (-d.motor_slot_mm, 0.0, d.motor_slot_mm):
        assert teeth_in_mesh(d.cd_base_mm + dc, 240, 30) >= 6.0
        assert teeth_in_mesh(d.cd_arm_mm + dc, 200, 20) >= 6.0 and teeth_in_mesh(d.cd_arm_mm + dc, d.arm_pulley_teeth, 20) >= 6.0
    assert clamp_travel_ok(200, 90, 240, 30) and clamp_travel_ok(150, 120, 200, 20) and clamp_travel_ok(165, 120, 200, 20)
    assert not clamp_travel_ok(250, 120, 200, 20)


def test_drive_unknown_joint():
    with pytest.raises(ValueError):
        Drive().ratio("wrist")
