"""FreeCAD + Gmsh + CalculiX validation (slow; skipped without freecad.cmd)."""
import math
import shutil

import pytest
from pytest import approx

from robotarm.fea.cases import analytic_tip_mm, base_moment_nm, case
from robotarm.fea.run import run_case, tilt_deg
from robotarm.params import ASA, PETG, StructureParams

pytestmark = [pytest.mark.fea, pytest.mark.slow,
              pytest.mark.skipif(shutil.which("freecad.cmd") is None, reason="freecad.cmd not installed")]


def test_beam_check():
    r = run_case(case("beam_check", PETG), PETG)
    assert r["max_disp_mm"] == approx(analytic_tip_mm("beam_check", PETG), rel=0.10)


@pytest.mark.parametrize("mat", [ASA, PETG])
def test_links_within_analytic(mat):
    for name in ("upper_arm", "forearm"):
        r = run_case(case(name, mat), mat)
        assert r["max_von_mises_mpa"] <= mat.allow_xy_mpa, (name, r)
        assert r["max_disp_mm"] <= 1.3 * analytic_tip_mm(name, mat), (name, r)


@pytest.mark.parametrize("mat", [ASA, PETG])
def test_towers_turret(mat):
    r = run_case(case("towers_turret", mat), mat)
    assert r["max_von_mises_mpa"] <= mat.allow_z_mpa, r


@pytest.mark.parametrize("mat", [ASA, PETG])
def test_base_tilt(mat):
    r = run_case(case("base_housing", mat), mat)
    t = tilt_deg(r)
    sp = StructureParams()
    assert t <= sp.max_tilt_deg, r
    assert base_moment_nm(mat) / math.radians(t) >= sp.base_tilt_k_nm_rad, (t, r)
    assert r["max_von_mises_mpa"] <= mat.allow_z_mpa, r
