import pytest
from pytest import approx

from robotarm.board import all_targets, baseplate_size, graveyard_slots, square_xy
from robotarm.params import BoardParams


def test_square_xy_white_side():
    assert square_xy("a1") == approx((-199.5, 218.5))
    assert square_xy("h8") == approx((199.5, 617.5))


def test_square_xy_black_side():
    b = BoardParams(robot_side="b")
    assert square_xy("a8", b) == approx((199.5, 218.5))
    assert square_xy("h1", b) == approx((-199.5, 617.5))


@pytest.mark.parametrize("bad", ["i9", "a0", "a9", "", "e44", "E4"])
def test_bad_square_raises(bad):
    with pytest.raises(ValueError):
        square_xy(bad)


def test_graveyard_slots():
    s = graveyard_slots(BoardParams())
    assert len(s) == 30
    assert s[0][0] == "G00" and s[0][1:] == approx((-283.0, 215.0))
    assert s[29][0] == "G29" and s[29][1:] == approx((383.0, 415.0))
    assert all(abs(x) - 25.0 >= 4 * 57 + 30 - 1e-9 for _, x, _ in s)


def test_all_targets():
    t = all_targets()
    assert len(t) == 94 and "e4" in t and "G15" in t


def test_z_travel():
    assert BoardParams().z_travel_mm == 140.0


def test_baseplate_size():
    assert baseplate_size(BoardParams()) == approx((856.0, 936.0, -240.0))


def test_grave_gap_not_on_border():
    b = BoardParams()
    assert b.grave_gap_mm >= b.border_mm
