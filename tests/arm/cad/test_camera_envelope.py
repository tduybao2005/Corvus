"""The capsule envelope robotarm.camera uses for occlusion and clearance must contain the CAD of every moving part."""
import math

import pytest

from robotarm.cad.assembly import instances
from robotarm.camera import arm_capsules
from robotarm.gripper import preopen_mm
from robotarm.kinematics import Joints, park
from robotarm.linkage import group_transforms

pytestmark = pytest.mark.slow

MOVING = ("upper_arm", "forearm", "elbow_drive", "elbow_triangle", "wrist", "rod_elbow", "rod_level1", "rod_level2")
# Pulleys (with their endstop flags) turn about S in their own disc and the belt clamps ride on them: outside the
# arm planes the camera hardware never reaches, so they are not part of the moving envelope.
EXCLUDED = ("shoulder_pulley", "elbow_pulley", "belt_clamp")
POSES = (park(), Joints(0.0, 90.0, 0.0), Joints(30.0, 10.0, -23.0), Joints(-60.0, 105.0, -36.0))
TOL_MM = 0.5
EDGE_SAMPLES = 8


def _dist_point_seg(p, a, b) -> float:
    ab = [b[i] - a[i] for i in range(3)]
    ap = [p[i] - a[i] for i in range(3)]
    L2 = sum(c * c for c in ab)
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, sum(ab[i] * ap[i] for i in range(3)) / L2))
    return math.dist(p, [a[i] + t * ab[i] for i in range(3)])


def _points(shape):
    for e in shape.edges():
        for k in range(EDGE_SAMPLES + 1):
            v = e.position_at(k / EDGE_SAMPLES)
            yield (v.X, v.Y, v.Z)


def _apply(m, p):
    return tuple(m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3))


@pytest.mark.parametrize("j", POSES, ids=lambda j: f"{j.yaw:g}_{j.alpha:g}_{j.beta:g}")
def test_cad_inside_capsules(j):
    """Edge samples of every moving part, placed at pose j, lie inside the union of the world capsules at j."""
    caps = [c for _, c in arm_capsules(j)]
    tf = group_transforms(j)
    outside = {}
    for inst in instances(preopen_mm()):
        if inst.group not in MOVING or inst.part in EXCLUDED:
            continue
        worst = max(min(_dist_point_seg(_apply(tf[inst.group], p), a, b) - r for a, b, r in caps)
                    for p in _points(inst.shape))
        if worst > TOL_MM:
            outside[inst.label] = round(worst, 2)
    assert outside == {}
