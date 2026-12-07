import pytest
from pytest import approx

from robotarm.gripper import (finger_bottom_z, grip_force_per_jaw_N, housing_bottom_z, neighbor_clearance_mm,
                              preopen_mm, required_grip_per_jaw_N)
from robotarm.params import BoardParams, GripperParams


def test_grip_force():
    assert grip_force_per_jaw_N() == approx(4.4, abs=0.01)
    assert required_grip_per_jaw_N() == approx(3.924, abs=1e-3)
    assert grip_force_per_jaw_N() >= required_grip_per_jaw_N()


@pytest.mark.parametrize("S", [50.0, 57.0])
def test_fingers_clear_neighbors(S):
    assert neighbor_clearance_mm(board=BoardParams(square_mm=S)) >= 1.0


def test_neighbor_clearance_reference():
    """Spec: with 50 mm squares the tightest spot is a finger corner, about 1.88 mm off a neighbouring body."""
    assert neighbor_clearance_mm(board=BoardParams(square_mm=50.0)) == approx(1.88, abs=0.01)


def test_neighbor_clearance_shrinks_with_wider_fingers():
    b = BoardParams(square_mm=50.0)
    assert neighbor_clearance_mm(GripperParams(finger_w_mm=24.0), b) < neighbor_clearance_mm(board=b)


def test_finger_bottom_above_flare():
    assert finger_bottom_z() >= BoardParams().base_flare_h_mm + 3


def test_housing_above_king():
    b = BoardParams()
    assert housing_bottom_z() >= b.king_height_mm + GripperParams().housing_clear_mm


def test_preopen_within_stroke():
    assert preopen_mm() == approx(44.0)
    assert preopen_mm() <= GripperParams().open_max_mm
