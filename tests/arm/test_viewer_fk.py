import json
import shutil
import subprocess

import pytest

from robotarm.kinematics import fk, park
from robotarm.viewer_data import write_viewer_json

NODE = shutil.which("node")


@pytest.fixture(scope="module")
def out(tmp_path_factory):
    d = tmp_path_factory.mktemp("viewer")
    write_viewer_json(d)
    return d


def test_bundle_contents(out):
    b = json.loads((out / "bundle.json").read_text())
    assert set(b["variants"]) == {"50w", "50b", "57w", "57b"}
    v = b["variants"]["57w"]
    assert len(v["squares"]) == 94 and v["squares"]["a1"] == pytest.approx([-199.5, 218.5])
    assert [c["key"] for c in b["cameras"]["57"]] == ["A_stand", "B_turret", "C_wrist", "C_wrist_webcam"]
    assert b["park"] == pytest.approx(list(park().__dict__.values()))
    kinds = {s.get("error") for s in b["samples"] if "target" in s}
    assert {None, "reach", "gamma", "yaw"} <= kinds
    assert b["budgets"] == {"max_sag_mm": 2.0, "min_freq_hz": 10.0, "min_freq_lat_hz": 5.0, "motor_limit_nm": 0.4,
                            "max_tilt_deg": 0.05}
    s = next(s for s in b["samples"] if "joints" in s and "groups" in s)
    assert s["tcp"] == pytest.approx(list(fk(type(park())(*s["joints"]))))


def test_write_viewer_json(out):
    for name in ("bundle.json", "report.json", "camera_report.json"):
        json.loads((out / name).read_text())
    rep = json.loads((out / "camera_report.json").read_text())
    assert rep["recommended"] == "A_stand"


@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_js_matches_python(out):
    r = subprocess.run([NODE, "viewer/fk_check.mjs", str(out / "bundle.json")], capture_output=True, text=True)
    assert r.returncode == 0 and r.stdout.startswith("OK"), r.stdout + r.stderr


@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_js_plan_move(out):
    r = subprocess.run([NODE, "viewer/fk_check.mjs", str(out / "bundle.json"), "--plan"], capture_output=True,
                       text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    out = json.loads(r.stdout.splitlines()[-1])
    # e2e4 on an empty e4: park, above e2, down, close, up, above e4, down, open, up, park, photo
    assert out["e2e4"] == ["move", "move", "move", "close", "move", "move", "move", "open", "move", "move", "photo"]
    # capture: the e7 piece goes to the first free graveyard slot first
    assert out["d1e7"][:9] == ["move", "move", "move", "close", "move", "move", "move", "open", "move"]
    assert out["d1e7_slot"] == "G00"
    assert out["e1g1"] == "unsupported" and out["e7e8q"] == "unsupported"
