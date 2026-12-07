import itertools
import math

import pytest
from build123d import Box, GeomType, Pos
from pytest import approx

from robotarm.cad.common import CLEAR, SELF_TAP, cyl_faces, fits_bed, hole_centers
from robotarm.cad.gripper import (PINION_XY, TCP_LOCAL, finger_pad, gripper_housing, gripper_parts, gripper_rack, jaw,
                                  pinion, rack, spur_gear)
from robotarm.cad.linkage_parts import WRIST_MOUNT_XY
from robotarm.params import ArmGeometry, GripperParams
from robotarm.specs import ServoSpec


def _inclined_planes(shape):
    out = []
    for f in shape.faces():
        if f.geom_type != GeomType.PLANE:
            continue
        n = f.normal_at()
        if max(abs(n.X), abs(n.Y), abs(n.Z)) < 1 - 1e-6:
            out.append(f)
    return out


def test_tcp_offset():
    geo = ArmGeometry()
    assert TCP_LOCAL == approx((0.0, geo.tool_fwd, -geo.tool_drop))
    v = _inclined_planes(gripper_parts()["finger_pad"])
    assert len(v) == 4                                     # two V faces per pad
    c = [sum(getattr(f.center(), a) for f in v) / len(v) for a in "XYZ"]
    assert c == approx(TCP_LOCAL, abs=0.5)


def test_gear_and_rack():
    assert spur_gear(1.0, 20, 6.0, 0.0).bounding_box().size.X == approx(22.0, abs=0.05)
    r = rack(1.0, 44.0, 6.0, 5.0)
    tips = sorted(f.center().X for f in r.faces()
                  if f.geom_type == GeomType.PLANE and f.normal_at().Y > 1 - 1e-6 and abs(f.center().Y - 1.0) < 1e-6)
    pitch = [b - a for a, b in zip(tips, tips[1:])][1:-1]   # end teeth may be clipped
    assert len(pitch) >= 10 and all(p == approx(math.pi, abs=0.02) for p in pitch)
    assert not r.is_inside((0.0, 0.5, 3.0)) and r.is_inside((math.pi / 2, 0.5, 3.0))   # tooth space centred at x = 0


@pytest.mark.parametrize("o", [0.0, 20.0, 44.0, 50.0])
def test_rack_meshes_pinion(o):
    gp = GripperParams()
    p = gripper_parts(opening_mm=o)
    pin, racks = p["pinion"], p["gripper_rack"].solids()
    assert len(racks) == 2
    for rk in racks:
        assert (pin & rk).volume < 0.05
    r = gp.module_mm * gp.pinion_teeth / 2
    z = pin.bounding_box().center().Z
    for s in (-1, 1):                     # pinion teeth reach past each rack's pitch line, next to the line of centres
        y0 = PINION_XY[1] + s * (r - gp.module_mm / 2)
        band = Pos(PINION_XY[0], y0, z) * Box(2 * math.pi, gp.module_mm, 20)
        assert (pin & band).volume > 1.0


@pytest.mark.parametrize("o", [0.0, 50.0])
def test_jaw_stroke(o):
    p = gripper_parts(opening_mm=o)
    for (a, sa), (b, sb) in itertools.combinations(p.items(), 2):
        assert (sa & sb).volume < 1.0, (a, b)


def test_finger_dims():
    gp = GripperParams()
    z_top = TCP_LOCAL[2] + gp.finger_len_mm - gp.pad_h_mm / 2
    for side in ("left", "right"):
        bb = (gripper_parts()[f"jaw_{side}"] & Pos(0, 0, z_top - 200) * Box(400, 400, 400)).bounding_box()
        assert (bb.size.X, bb.size.Y, bb.size.Z) == approx((gp.finger_t_mm, gp.finger_w_mm, gp.finger_len_mm), abs=0.1)


def test_mount_and_servo_holes():
    s = ServoSpec()
    h = gripper_housing()
    assert hole_centers(h, CLEAR["M3"]) == [approx(c, abs=0.01) for c in sorted(WRIST_MOUNT_XY)]
    x0 = PINION_XY[0] - s.shaft_offset_mm
    assert hole_centers(h, SELF_TAP["M2"]) == [approx((x0 + d * s.tab_hole_pitch_mm / 2, PINION_XY[1]), abs=0.01)
                                               for d in (-1, 1)]
    p = gripper_parts()
    assert hole_centers(p["pinion"], CLEAR["M2"]) == [approx(PINION_XY, abs=0.01)]
    spline = [c for c, d in cyl_faces(p["MG90S"], 4.8) if abs(abs(d[2]) - 1) < 1e-6]
    assert spline and all((c[0], c[1]) == approx(PINION_XY, abs=0.01) for c in spline)


@pytest.mark.slow
def test_gripper_parts_valid_fit():
    parts = [gripper_housing(), pinion(), jaw("left"), jaw("right"), gripper_rack(), finger_pad()]
    for part in parts:
        assert part.is_valid and fits_bed(part) and len(part.solids()) == 1
