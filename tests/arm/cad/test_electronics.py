"""Task 10: printable electronics enclosure and AS5600 rear-shaft encoder mounts."""
import math

import pytest
from pytest import approx

from build123d import Box, Pos

from robotarm.electronics import (TRAY_Z_WORLD_MM, encoder_seat_mm, encoder_sensor_offset_mm, enclosure_outer_mm,
                                  enclosure_place_xy, inner_to_tray, layout, panel_features)
from robotarm.kinematics import Joints, park
from robotarm.layout import BaseParams
from robotarm.specs import AS5600Spec, EnclosureParams, MotorSpec, encoder_bridge_holes
from robotarm.cad.common import SELF_TAP, cyl_faces, fits_bed, hole_centers
from robotarm.cad.electronics import (as5600_location, encoder_bridge, enclosure_compound, enclosure_lid,
                                      enclosure_tray, magnet_holder, magnet_location)
from robotarm.cad.vendor import as5600_solid, magnet_solid, motor_solid

ENCODER_PARTS = ("encoder_bridge", "magnet_holder", "as5600", "magnet")


@pytest.mark.parametrize("rear", [15.0, 30.0])
def test_encoder_parts_follow_motor_spec(rear):
    m, a = MotorSpec(rear_shaft_len_mm=rear), AS5600Spec()
    b = encoder_bridge(m, a)
    seat = encoder_seat_mm(m, a)
    assert seat == approx(encoder_sensor_offset_mm(m, a) + a.chip_mm[2] + a.board_mm[2])
    assert b.is_inside((0.0, 0.0, -seat - 0.05)) and not b.is_inside((0.0, 0.0, -seat + 0.05))
    hs = sorted(hole_centers(b, SELF_TAP["M4"]))
    assert len(hs) == 2 and all(h == approx(e, abs=0.01) for h, e in zip(hs, sorted(encoder_bridge_holes(m))))
    h = magnet_holder(m, a)
    bores = cyl_faces(h, m.rear_shaft_d_mm + 0.1)
    assert bores and all(abs(ax[2]) == approx(1.0) and c[0] == approx(0, abs=0.01) and c[1] == approx(0, abs=0.01)
                         for c, ax in bores)
    assert cyl_faces(h, a.magnet_d_mm + 0.1)
    assert h.bounding_box().min.Z == approx(-(m.body_len_mm + rear + a.magnet_t_mm), abs=0.01)
    chip_top = (as5600_location(m, a) * as5600_solid(a)).bounding_box().max.Z
    assert chip_top == approx(-encoder_sensor_offset_mm(m, a), abs=0.01)
    mag = (magnet_location(m, a) * magnet_solid(a)).bounding_box()
    assert mag.max.Z == approx(-(m.body_len_mm + rear), abs=0.01)
    assert chip_top - mag.min.Z == approx(-a.gap_mm, abs=0.01)


@pytest.mark.parametrize("rear", [15.0, 30.0])
def test_bridge_clears_motor(rear):
    m, a = MotorSpec(rear_shaft_len_mm=rear), AS5600Spec()
    b = encoder_bridge(m, a)
    assert (b & motor_solid(m)).volume < 1.0
    assert (b & magnet_holder(m, a)).volume < 1.0
    assert (magnet_holder(m, a) & motor_solid(m)).volume < 1.0


def test_encoder_depth_matches_bridge():
    """layout.base_height_mm sizes the base from electronics.encoder_depth_mm: it must be the bridge's real depth."""
    from robotarm.electronics import encoder_depth_mm
    for m in (MotorSpec(), MotorSpec(body_len_mm=81.0, rear_shaft_len_mm=20.0)):
        assert -encoder_bridge(m).bounding_box().min.Z == approx(encoder_depth_mm(m), abs=0.01)


@pytest.mark.parametrize("j", [park(), Joints(90.0, 60.0, -30.0), Joints(-90.0, 60.0, -30.0)])
def test_base_encoder_fits(j):
    from robotarm.cad.assembly import interferences
    assert interferences(j, only=frozenset(ENCODER_PARTS)) == []


def test_interferences_only_filters_pairs():
    from robotarm.cad.assembly import interferences
    folded = Joints(0.0, 90.0, -60.0)
    assert interferences(folded, only=frozenset({"no_such_part"})) == []


def _off_axis(p, c, ax) -> float:
    v = (p.X - c[0], p.Y - c[1], p.Z - c[2])
    t = sum(v[k] * ax[k] for k in range(3))
    return math.dist(v, tuple(t * ax[k] for k in range(3)))


def test_encoders_on_every_motor():
    from robotarm.cad.assembly import instances
    inst = instances()
    m = MotorSpec()
    axes = []
    for i in inst:
        if i.part == "stepper_motor":
            (c, ax), = cyl_faces(i.shape, m.rear_shaft_d_mm)
            axes.append((i.group, c, ax))
    for part in ("as5600", "magnet", "magnet_holder", "encoder_bridge"):
        found = [i for i in inst if i.part == part]
        assert len(found) == 3, part
        if part == "encoder_bridge":
            continue
        for i in found:
            p = i.shape.bounding_box().center()
            assert any(g == i.group and _off_axis(p, c, ax) < 0.05 for g, c, ax in axes), (part, i.label)


def test_panel_cutouts():
    ep = EnclosureParams()
    pf = panel_features(ep)
    lid, tray = enclosure_lid(ep), enclosure_tray(ep)
    ex, ey = pf["estop"]
    assert hole_centers(lid, ep.estop_d_mm) == [approx((ex, ey), abs=0.01)]
    glands = {(round(c[0], 2), round(c[2], 2)) for c, ax in cyl_faces(tray, ep.gland_d_mm) if abs(ax[1]) > 0.99}
    assert glands == {(round(x, 2), round(z, 2)) for x, z in pf["glands"]}
    w, d, _ = enclosure_outer_mm(ep)
    ix, iz = pf["iec"]
    iw, ih = ep.iec_cutout_mm
    yw = -d / 2 + ep.wall_mm / 2                      # rear wall (-y) mid-plane
    assert not tray.is_inside((ix, yw, iz))
    assert all(tray.is_inside(p) for p in ((ix + iw / 2 + 1, yw, iz), (ix - iw / 2 - 1, yw, iz),
                                           (ix, yw, iz + ih / 2 + 1), (ix, yw, iz - ih / 2 - 1)))
    fy, fz = pf["fan"]
    fans = [c for c, ax in cyl_faces(tray, pf["fan_cut_d"]) if abs(ax[0]) > 0.99]
    assert fans and all(c[1] == approx(fy, abs=0.01) and c[2] == approx(fz, abs=0.01) for c in fans)
    ux, uz, uw, uh = pf["usb"]
    assert not tray.is_inside((ux, d / 2 - ep.wall_mm / 2, uz))   # front wall (+y), toward the robot
    vx = w / 2 - ep.wall_mm / 2                       # exhaust slots in the right wall
    assert any(not tray.is_inside((vx, y, z)) for y, z in pf["vents"])


def test_tray_holds_layout():
    ep = EnclosureParams()
    tray = enclosure_tray(ep)
    for n, (x, y, z, w, d, h) in layout(ep).items():
        x0, y0, z0 = inner_to_tray(x, y, z, ep)
        box = Pos(x0 + w / 2, y0 + d / 2, z0 + h / 2) * Box(w, d, h)
        assert (tray & box).volume < 1.0, n


def test_enclosure_parts_valid_fit():
    for p in (enclosure_tray(), enclosure_lid(), encoder_bridge(), magnet_holder()):
        assert p.is_valid and len(p.solids()) == 1 and fits_bed(p)


def test_enclosure_compound_in_world():
    bb = enclosure_compound().bounding_box()
    cx, cy = enclosure_place_xy()
    w, d, h = enclosure_outer_mm()
    assert (bb.center().X, bb.center().Y) == approx((cx, cy), abs=0.5)
    assert bb.min.Z == approx(TRAY_Z_WORLD_MM, abs=0.01)
    assert bb.size.X == approx(w, abs=0.5) and bb.size.Y == approx(d, abs=0.5)
