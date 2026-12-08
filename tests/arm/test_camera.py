import json
import math

import pytest
from pytest import approx

from robotarm.camera import (arm_capsules, camera_options, camera_report, camera_world_pose, capture_joints, evaluate,
                             project, recommend, seg_seg_dist)
from robotarm.kinematics import Joints, limit_margin, park
from robotarm.params import ASA, PETG, BoardParams
from robotarm.specs import BOARD_CAM_1080P, WEBCAM_1080P
from robotarm.structure import analyze_all


def _opt(key, board=BoardParams()):
    return next(o for o in camera_options(board) if o.key == key)


def test_camera_specs():
    assert (WEBCAM_1080P.hfov_deg, WEBCAM_1080P.vfov_deg, WEBCAM_1080P.mass_kg) == (70.4, 43.3, 0.162)
    assert (BOARD_CAM_1080P.hfov_deg, BOARD_CAM_1080P.vfov_deg, BOARD_CAM_1080P.mass_kg) == (70.0, 43.0, 0.025)


def test_project_center():
    s = WEBCAM_1080P
    assert project((0, 0, 1000), (0, 0, -1), (0, 1, 0), s, (0, 0, 0)) == approx((960.0, 540.0), abs=1e-6)


def test_project_fov_edge():
    s = WEBCAM_1080P
    x = 1000 * math.tan(math.radians(s.hfov_deg / 2))
    assert project((0, 0, 1000), (0, 0, -1), (0, 1, 0), s, (x, 0, 0))[0] == approx(1920.0, abs=1.0)
    y = 1000 * math.tan(math.radians(s.vfov_deg / 2))
    assert project((0, 0, 1000), (0, 0, -1), (0, 1, 0), s, (0, y, 0))[1] == approx(0.0, abs=1.0)


def test_project_behind_camera():
    assert project((0, 0, 1000), (0, 0, -1), (0, 1, 0), WEBCAM_1080P, (0, 0, 2000)) is None


def test_seg_seg_dist():
    assert seg_seg_dist((0, 0, 0), (10, 0, 0), (5, 3, 4), (5, 3, 9)) == approx(5.0)
    assert seg_seg_dist((0, 0, 0), (10, 0, 0), (12, 0, 0), (20, 0, 0)) == approx(2.0)
    assert seg_seg_dist((0, 0, 0), (0, 0, 0), (3, 4, 0), (3, 4, 0)) == approx(5.0)


def test_arm_capsules_follow_pose():
    for j in (park(), Joints(30, 40, -30)):
        caps = dict(arm_capsules(j))
        assert {"upper_arm", "forearm", "rod_elbow", "rod_level1", "rod_level2", "finger_left", "finger_right"} <= set(caps)
        p0, p1, _ = caps["upper_arm"]
        assert math.dist(p0, p1) == approx(320.0, abs=1e-6)


def test_option_A_sees_everything():
    e = evaluate(_opt("A_stand"))
    assert e.coverage_pct == 100.0 and e.occluded == () and e.min_clearance_mm >= 30.0


@pytest.mark.parametrize("S", [50.0, 57.0])
def test_all_options_hardware_clear(S):
    b = BoardParams(square_mm=S)
    assert all(evaluate(o, b).min_clearance_mm >= 30.0 for o in camera_options(b))


def test_camera_structure_consistent():
    for o in camera_options():
        e = evaluate(o)
        ok = all(analyze_all(m, extra_tool_kg=e.added_arm_mass_kg).failures() == [] for m in (ASA, PETG))
        assert e.structure_pass == ok, o.key


def test_added_mass():
    d = {o.key: evaluate(o).added_arm_mass_kg for o in camera_options()}
    assert d["A_stand"] == 0.0 and d["B_turret"] == 0.0 and d["C_wrist"] == 0.025 and d["C_wrist_webcam"] == 0.162


def test_scan_pose():
    o = _opt("C_wrist")
    j = capture_joints(o)
    assert limit_margin(j) >= 5.0
    eye, fwd, _ = camera_world_pose(o, j)
    assert fwd == approx((0, 0, -1)) and eye[:2] == approx((0.0, 190 + 4 * 57), abs=1.0)


def test_scan_pose_is_highest():
    """5 mm higher than the scan pose breaks the 5 deg limit margin (or is out of reach)."""
    from robotarm.camera import scan_tcp
    from robotarm.kinematics import Unreachable, ik
    o = _opt("C_wrist")
    x, y, z = scan_tcp(o)
    with pytest.raises(Unreachable):
        j = ik(x, y, z + 5.0)
        if limit_margin(j) < 5.0:
            raise Unreachable("margin")


def test_eye_outside_arm_envelope():
    for o in camera_options():
        j = capture_joints(o)
        eye, _, _ = camera_world_pose(o, j)
        for name, (p0, p1, r) in arm_capsules(j):
            assert seg_seg_dist(eye, eye, p0, p1) > r, (o.key, name)


def test_calibration_and_oblique():
    e = {o.key: evaluate(o) for o in camera_options()}
    assert (e["A_stand"].calibration, e["B_turret"].calibration, e["C_wrist"].calibration) == \
        ("fixed", "per_yaw", "per_pose_fk")
    assert e["A_stand"].max_oblique_deg < e["B_turret"].max_oblique_deg
    assert e["A_stand"].king_shadow_ratio == approx(95 * math.tan(math.radians(e["A_stand"].max_oblique_deg)) / 57)


def test_recommend_rules():
    from robotarm.camera import CameraEval
    base = dict(coverage_pct=100.0, max_oblique_deg=20.0, king_shadow_ratio=0.5, occluded=(), min_clearance_mm=40.0,
                added_arm_mass_kg=0.0, structure_pass=True)
    a = CameraEval(key="a", min_px_per_square=80.0, calibration="per_yaw", **base)
    b = CameraEval(key="b", min_px_per_square=60.0, calibration="fixed", **base)
    c = CameraEval(key="c", min_px_per_square=90.0, calibration="fixed", **{**base, "occluded": ("e4",)})
    assert recommend([a, b, c]) == "b"
    assert recommend([a, c]) == "a"
    d = CameraEval(key="d", min_px_per_square=90.0, calibration="fixed", **{**base, "coverage_pct": 90.0,
                                                                            "structure_pass": False})
    assert recommend([c, d]) == "c"


def test_report_json():
    r = camera_report()
    json.dumps(r)
    assert r["recommended"] in {"A_stand", "B_turret", "C_wrist", "C_wrist_webcam"}
    assert set(r["by_square_mm"]) == {"50", "57"} and len(r["by_square_mm"]["57"]) == 4


def test_wrist_clear_fwd():
    from robotarm.camera import WRIST_CAM_MAX_FWD_MM, occluded_targets, wrist_clear_fwd, wrist_option
    f = wrist_clear_fwd(BOARD_CAM_1080P)
    assert f is not None and _opt("C_wrist").eye_local[1] <= f <= WRIST_CAM_MAX_FWD_MM
    assert occluded_targets(wrist_option("C_wrist", BOARD_CAM_1080P, f)) == ()
    assert occluded_targets(wrist_option("C_wrist", BOARD_CAM_1080P, f - 10.0)) != ()
    assert camera_report()["c_wrist_clear_fwd_mm"] == {"50": wrist_clear_fwd(BOARD_CAM_1080P, BoardParams(square_mm=50.0)),
                                                       "57": f}
