"""Task 7: STL/STEP/BOM/mass/GLB export."""
import csv
import json

import pytest

from robotarm.linkage import GROUPS
from robotarm.params import MassModel
from robotarm.cad.assembly import PRINTED_PARTS
from robotarm.cad.export import main, write_enclosure


@pytest.mark.slow
def test_export_writes_all(tmp_path):
    assert main(["--hardware", str(tmp_path / "hw"), "--viewer", str(tmp_path / "v")]) == 0
    assert all((tmp_path / "hw/stl" / f"{p.name}.stl").exists() for p in PRINTED_PARTS)
    assert all((tmp_path / "v" / f"{g}.glb").exists() for g in GROUPS)
    assert (tmp_path / "v" / "enclosure.glb").exists()
    MassModel(**json.loads((tmp_path / "hw/mass.json").read_text()))
    assert (tmp_path / "hw/arm.step").stat().st_size > 0
    with open(tmp_path / "hw/bom.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    assert rows and set(rows[0]) == {"item", "qty", "spec", "note"}
    assert all((tmp_path / "render" / f"{n}.glb").exists() for n in ("home", "reach"))


def test_write_enclosure_glb(tmp_path):
    p = write_enclosure(tmp_path)
    assert p == tmp_path / "enclosure.glb" and p.read_bytes()[:4] == b"glTF"


def test_render_compound_adds_belts_in_their_group_frames():
    from robotarm.cad.export import render_compound
    from robotarm.kinematics import Joints
    from robotarm.layout import base_levels, belt_plane_x
    kids = {k.label: k for k in render_compound(Joints(90.0, 90.0, 0.0)).children}
    assert {"belt_base", "belt_shoulder", "belt_elbow", "upper_arm", "base_housing"} <= set(kids)
    sh = kids["belt_shoulder"].bounding_box()          # turret frame turned by yaw 90: local -x (left tower) -> world +y
    assert sh.center().Y == pytest.approx(belt_plane_x(), abs=0.01) and sh.size.Y == pytest.approx(10.0, abs=0.01)
    assert kids["belt_base"].bounding_box().center().Z == pytest.approx(base_levels().belt_z, abs=0.01)


def test_write_viewer_site_copies_page_and_data(tmp_path):
    from robotarm.cad.export import VIEWER_SRC, write_viewer_site
    paths = write_viewer_site(tmp_path, MassModel())
    names = {p.name for p in paths}
    assert {"bundle.json", "report.json", "camera_report.json"} <= names
    for f in ("index.html", "fk.js", "sim.js"):
        assert (tmp_path / f).read_bytes() == (VIEWER_SRC / f).read_bytes()
    assert not (tmp_path / "fk_check.mjs").exists()          # dev-only checker stays out of the published site


def test_write_viewer_site_packs_glb_as_json(tmp_path):
    # the artifact host serves .json but not .glb: every model also ships as base64 inside JSON
    import base64
    from robotarm.cad.export import write_viewer_site
    glb = b"glTF\x02\x00\x00\x00" + bytes(range(256)) * 3
    (tmp_path / "wrist.glb").write_bytes(glb)
    paths = write_viewer_site(tmp_path, MassModel())
    packed = tmp_path / "wrist.glb.json"
    assert packed in paths
    d = json.loads(packed.read_text())
    assert d["format"] == "glb-base64" and d["bytes"] == len(glb) and base64.b64decode(d["data"]) == glb


def test_export_refuses_when_preflight_fails(tmp_path, monkeypatch):
    """Final review finding #4: with a failing pre-export check (e.g. the base encoder hits the flange after a
    MotorSpec edit) export writes nothing and exits non-zero."""
    import robotarm.cad.export as ex
    monkeypatch.setattr(ex, "preflight", lambda: ["encoder_bridge.1 ∩ base_housing: 20.9 mm³"])
    assert ex.main(["--hardware", str(tmp_path / "hw"), "--viewer", str(tmp_path / "v")]) != 0
    assert not (tmp_path / "hw").exists() and not (tmp_path / "v").exists()


def test_preflight_passes_for_defaults():
    from robotarm.cad.export import preflight
    assert preflight() == []
