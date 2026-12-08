"""Fast checks of the FEA case definitions: no FreeCAD needed."""
import json
import math

import pytest
from pytest import approx

from robotarm.fea.cases import (CASE_NAMES, analytic_tip_mm, base_moment_nm, cad_mass_model, case, cases,
                                selector_faces)
from robotarm.fea.run import write_job
from robotarm.params import ASA, PETG, StructureParams
from robotarm.structure import G, masses


def test_case_names_and_print_directions():
    cs = cases(PETG)
    assert [c.name for c in cs] == list(CASE_NAMES) == ["beam_check", "upper_arm", "forearm", "towers_turret",
                                                        "base_housing"]
    assert {c.name: c.load_dir for c in cs} == {"beam_check": "xy", "upper_arm": "xy", "forearm": "xy",
                                                "towers_turret": "z", "base_housing": "z"}


def test_beam_check_analytic():
    assert analytic_tip_mm("beam_check", PETG) == approx(5.714, abs=1e-3)


@pytest.mark.parametrize("mat", [ASA, PETG])
def test_link_loads_are_doubled_weights(mat):
    m = masses(mat, cad_mass_model())
    dyn = StructureParams().dyn_stress
    for name, total in (("upper_arm", m.ua + m.fa + m.payload + m.rods), ("forearm", m.fa + m.payload)):
        fz = sum(ld.force_N[2] for ld in case(name, mat).loads)
        assert fz == approx(-dyn * G * total, rel=1e-9), name


def test_base_couple_matches_worst_tilt():
    c = case("base_housing", PETG)
    M = base_moment_nm(PETG)
    assert M > 0
    fy = sorted(ld.force_N[1] for ld in c.loads)
    assert fy == approx([-M * 1000 / 50.0, M * 1000 / 50.0])


@pytest.mark.parametrize("name", ["beam_check", "upper_arm", "forearm", "towers_turret", "base_housing"])
def test_every_selector_hits_a_face(name):
    c = case(name, PETG)
    part = c.build()
    for sel in c.fixed + tuple(ld.selector for ld in c.loads) + tuple(c.probes.values()):
        assert selector_faces(part, sel), (name, sel)


def test_base_probes_pick_one_seat_each():
    c = case("base_housing", PETG)
    part = c.build()
    lo, hi = selector_faces(part, c.probes["lower"]), selector_faces(part, c.probes["upper"])
    assert lo and hi and not set(lo) & set(hi)


def test_write_job(tmp_path):
    c = case("upper_arm", ASA)
    launcher = write_job(c, ASA, tmp_path)
    job = json.loads((tmp_path / "job.json").read_text())
    assert (tmp_path / "part.step").stat().st_size > 1000
    assert job["E_mpa"] == ASA.E_xy_mpa and job["poisson"] == 0.35 and job["mesh_mm"] == c.mesh_mm
    assert job["solver_threads"] == 1      # multithreaded SPOOLES gave silently wrong stresses (equilibrium intact)
    assert str((tmp_path / "job.json").resolve()) in launcher.read_text()
    assert len(job["loads"]) == len(c.loads) and math.isclose(
        sum(ld["force_N"][2] for ld in job["loads"]), sum(ld.force_N[2] for ld in c.loads))
    assert case("towers_turret", ASA).load_dir == "z" and write_job(
        case("towers_turret", ASA), ASA, tmp_path / "t") and json.loads(
        (tmp_path / "t" / "job.json").read_text())["E_mpa"] == ASA.E_z_mpa


INP_SNIPPET = """*STEP, INC=2000
** Force0
*CLOAD
** node loads on shape: Part:Face30


** Force1
*CLOAD
** node loads on shape: Part:Face7
12,3,-1.5
13,3,-2.5
14,2,0.25
** node loads on shape: Part:Face8
15,3,-1.0
***********************************************************
** Outputs --> frd file
*NODE FILE
U
"""


def test_cload_totals_per_force_block():
    from robotarm.fea.inpcheck import cload_totals
    assert cload_totals(INP_SNIPPET) == {"Force0": (0.0, 0.0, 0.0), "Force1": (0.0, 0.25, -5.0)}


def test_load_mismatch_reported():
    from robotarm.fea.inpcheck import load_mismatches
    loads = [{"force_N": [0.0, 0.0, -3.0]}, {"force_N": [0.0, 0.25, -5.0]}]
    bad = load_mismatches(INP_SNIPPET, loads)
    assert len(bad) == 1 and "Force0" in bad[0]


def test_zero_result_rejected():
    from robotarm.fea.run import validate_result
    with pytest.raises(RuntimeError, match="zero"):
        validate_result("towers_turret", {"max_disp_mm": 0.0, "max_von_mises_mpa": 0.0, "probes": {}})
    validate_result("beam_check", {"max_disp_mm": 5.7, "max_von_mises_mpa": 3.0, "probes": {}})


EQ_INP = """** Nodes
*Node, NSET=Nall
1, 0.0, 0.0, -5.0
2, 0.0, 100.0, 0.0
3, 0.0, 0.0, 5.0
4, 0.0, 10.0, 0.0
5, 0.0, -10.0, 0.0
** Volume elements
*Element, TYPE=C3D10, ELSET=Evolumes
** Force0
*CLOAD
** node loads on shape: Part:Face4
2,3,-5.0
*NODE PRINT, NSET=Fix, TOTALS=YES
RF
"""


def _dat(rows):
    body = "\n".join(f"{n:10d} {fx: .6E} {fy: .6E} {fz: .6E}" for n, fx, fy, fz in rows)
    tot = [sum(r[k] for r in rows) for k in (1, 2, 3)]
    return ("\n                        S T E P       1\n\n\n                                INCREMENT     1\n\n\n"
            f" forces (fx,fy,fz) for set FIX and time  0.1000000E+01\n\n{body}\n\n"
            f" total force (fx,fy,fz) for set FIX and time  0.1000000E+01\n\n"
            f"        {tot[0]: .6E} {tot[1]: .6E} {tot[2]: .6E}\n")


# tip load -5 N z at (0,100,0): reactions at (0,0,-+5) must give +5 N z and +500 N·mm about x
BALANCED = [(1, 0.0, 50.0, 2.5), (3, 0.0, -50.0, 2.5)]


def test_nodal_reactions_parsed():
    from robotarm.fea.inpcheck import node_coords, nodal_reactions
    assert nodal_reactions(_dat(BALANCED)) == {1: (0.0, 50.0, 2.5), 3: (0.0, -50.0, 2.5)}
    assert node_coords(EQ_INP)[2] == (0.0, 100.0, 0.0) and len(node_coords(EQ_INP)) == 5


def test_equilibrium_balanced():
    from robotarm.fea.inpcheck import equilibrium_errors
    assert equilibrium_errors(EQ_INP, _dat(BALANCED)) == []


def test_equilibrium_bad_solve_reported():
    """A corrupted solve (seen once: 3.4 N reaction for a 5 N load) breaks force balance."""
    from robotarm.fea.inpcheck import equilibrium_errors
    bad = equilibrium_errors(EQ_INP, _dat([(n, 0.7 * a, 0.7 * b, 0.7 * c) for n, a, b, c in BALANCED]))
    assert any("force" in e for e in bad)


def test_equilibrium_couple_needs_moment_check():
    """Net-zero load (base_housing couple): only the moment balance can catch a wrong reaction."""
    from robotarm.fea.inpcheck import equilibrium_errors
    inp = EQ_INP.replace("2,3,-5.0", "4,1,5.0\n5,1,-5.0")
    bad = equilibrium_errors(inp, _dat([(1, 0.0, 0.0, 0.0), (3, 0.0, 0.0, 0.0)]))
    assert bad and all("moment" in e for e in bad)
    ok = _dat([(4, -5.0, 0.0, 0.0), (5, 5.0, 0.0, 0.0)])     # the opposite couple, -100 N·mm about z
    assert equilibrium_errors(inp, ok) == []


def test_reaction_request_widened():
    from robotarm.fea.inpcheck import with_nodal_reactions
    out = with_nodal_reactions(EQ_INP.replace("TOTALS=YES", "TOTALS=ONLY"))
    assert "*NODE PRINT, NSET=Fix, TOTALS=YES" in out and "TOTALS=ONLY" not in out
