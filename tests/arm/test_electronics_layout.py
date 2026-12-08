"""Task 10: electronics enclosure layout (stdlib) and the AS5600 sensor offset."""
import itertools
import math

import pytest
from pytest import approx

from robotarm.electronics import (ESTOP_DEPTH_MM, encoder_sensor_offset_mm, enclosure_outer_mm, enclosure_place_xy,
                                  estop_xy, inner_mm, layout)
from robotarm.params import ArmGeometry
from robotarm.specs import ELECTRONICS, AS5600Spec, EnclosureParams, MotorSpec


def _gap(a, b) -> float:
    """Euclidean distance between two axis-aligned boxes (x, y, z, w, d, h)."""
    d = [max(a[k] - (b[k] + b[k + 3]), b[k] - (a[k] + a[k + 3]), 0.0) for k in range(3)]
    return math.hypot(*d)


def test_layout_lists_every_component():
    names = set(layout())
    for c in ELECTRONICS:
        if c.qty == 1:
            assert c.name in names
        else:
            assert {f"{c.name}.{k}" for k in range(1, c.qty + 1)} <= names


def test_layout_no_overlap():
    ep = EnclosureParams()
    lay = layout(ep)
    for (na, a), (nb, b) in itertools.combinations(lay.items(), 2):
        assert _gap(a, b) >= ep.gap_mm - 1e-9, (na, nb, _gap(a, b))
    w, d, h = inner_mm(ep)
    for n, (x, y, z, bw, bd, bh) in lay.items():
        assert x >= 0 and y >= 0 and z >= 0, n
        assert x + bw <= w + 1e-9 and y + bd <= d + 1e-9 and z + bh <= h + 1e-9, n


def test_tb6600_stand_on_their_37mm_edge():
    lay = layout()
    for n, (_, _, _, w, d, h) in lay.items():
        if n.startswith("tb6600"):
            assert sorted((w, d)) == [37.0, 96.0] and h == 71.0


def test_fan_next_to_drivers():
    ep = EnclosureParams()
    lay = layout(ep)
    fx, fy, fz, fw, fd, fh = lay["fan_6015"]
    assert fx == 0.0                                    # on the left wall, blowing along +x
    tbs = [b for n, b in lay.items() if n.startswith("tb6600")]
    near = min(b[0] for b in tbs)
    assert near - (fx + fw) == approx(ep.gap_mm)
    y0, y1 = min(b[1] for b in tbs), max(b[1] + b[4] for b in tbs)
    assert fy + fd / 2 == approx((y0 + y1) / 2)
    for n, b in lay.items():                            # nothing between the fan and the drivers
        if n != "fan_6015" and b[1] < fy + fd and b[1] + b[4] > fy:
            assert b[0] >= near, n
    assert fz >= 0 and fz + fh <= max(b[5] for b in tbs)


def test_enclosure_fits_bed():
    w, d, h = enclosure_outer_mm()
    assert w <= 290.0 and d <= 290.0 and h <= 290.0


def test_box_outside_reach():
    geo = ArmGeometry()
    cx, cy = enclosure_place_xy()
    w, d, _ = enclosure_outer_mm()
    dx = max(abs(cx) - w / 2, 0.0)
    dy = max(abs(cy) - d / 2, 0.0)
    assert math.hypot(dx, dy) >= geo.L2 + geo.L3 + geo.tool_fwd + 20.0


def test_estop_clears_what_is_below():
    ep = EnclosureParams()
    ex, ey = estop_xy(ep)
    _, _, h = inner_mm(ep)
    r = ep.estop_d_mm / 2
    for n, (x, y, z, w, d, bh) in layout(ep).items():
        if x - r < ex < x + w + r and y - r < ey < y + d + r:
            assert h - (z + bh) >= ESTOP_DEPTH_MM, n


@pytest.mark.parametrize("rear", [15.0, 30.0])
def test_encoder_sensor_offset(rear):
    m, a = MotorSpec(rear_shaft_len_mm=rear), AS5600Spec()
    assert encoder_sensor_offset_mm(m, a) == approx(m.body_len_mm + rear + a.magnet_t_mm + a.gap_mm)
