import json
import math

import pytest
from pytest import approx

from robotarm.kinematics import Joints, ik
from robotarm.board import square_xy
from robotarm.params import ASA, PETG, BoardParams, Drive, MassModel, StructureParams
from robotarm.report import main, to_markdown, worst_table
from robotarm.structure import (analyze_all, analyze_pose, box_I, cantilever_tip, k_belt, k_joint, k_motor,
                                masses)


def test_box_I():
    assert box_I(44, 32, 2.25) == approx(85922.2, abs=0.1)
    assert box_I(40, 28, 2.25) == approx(61719.7, abs=0.1)


def test_cantilever():
    assert cantilever_tip(10, 0, 100, 1000, 1000) == approx(10 / 3)
    assert cantilever_tip(0, 0.01, 100, 1000, 1000) == approx(0.125)


def test_joint_stiffness():
    assert k_belt(200, 120) == approx(1688.7, abs=0.1)
    assert k_motor(10) == approx(8000.0, abs=0.1)
    assert k_belt(230, 120) == approx(2233.3, abs=0.1) and k_motor(11.5) == approx(10580.0, abs=0.1)
    assert k_joint("alpha") == approx(1844.0, abs=0.1) and k_joint("beta") == approx(1844.0, abs=0.1)   # 230T default
    assert k_belt(240, 90) == approx(3242.3, abs=0.1)
    assert k_motor(8) == approx(5120.0, abs=0.1)
    assert k_joint("yaw") == approx(1985.2, abs=0.1)


def test_masses_petg():
    m = masses(PETG)
    assert (m.ua, m.fa, m.tool) == approx((0.22145, 0.191925, 0.09055), abs=1e-5)


def test_material_allowables():
    assert ASA.allow_xy_mpa == approx(7.5) and ASA.allow_z_mpa == approx(3.0)
    assert PETG.allow_xy_mpa == approx(6.8) and PETG.allow_z_mpa == approx(4.0)


@pytest.mark.parametrize("mat", [ASA, PETG])
@pytest.mark.parametrize("S", [50.0, 57.0])
@pytest.mark.parametrize("side", ["w", "b"])
def test_budgets_pass(mat, S, side):
    assert analyze_all(mat, BoardParams(square_mm=S, robot_side=side)).failures() == []


def test_h8_grasp_matches_hand_estimate():
    # plan's hand estimate for PETG, h8, grasp height — made for the original 44x32 / 40x28 sections and 200T pulleys
    sp0 = StructureParams(ua_depth_mm=44.0, ua_width_mm=32.0, fa_depth_mm=40.0, fa_width_mm=28.0)
    r = analyze_pose(ik(*square_xy("h8"), 30.0), PETG, sp=sp0, drive=Drive(arm_pulley_teeth=200))
    assert r.sag_mm == approx(1.41, abs=0.05)
    assert r.f_vert_hz == approx(14.1, abs=0.3)
    assert r.motor_alpha_nm == approx(0.275, abs=0.01)
    assert r.tilt_deg == approx(0.007, abs=0.001)


def test_petg_worse_than_asa():
    a, p = analyze_all(ASA), analyze_all(PETG)
    assert p.sag_mm > a.sag_mm and p.f_vert_hz < a.f_vert_hz


def test_heavier_piece_more_torque():
    assert analyze_all(PETG, BoardParams(max_piece_mass_kg=0.2)).motor_nm > analyze_all(PETG).motor_nm


def test_extra_tool_mass_lowers_frequency():
    assert analyze_all(PETG, extra_tool_kg=0.16).f_lat_hz < analyze_all(PETG).f_lat_hz


def test_failures_reported():
    assert any("sag" in f for f in analyze_all(PETG, sp=StructureParams(max_sag_mm=0.1)).failures())


def test_report_markdown(capsys):
    assert main(["--markdown"]) == 0
    out = capsys.readouterr().out
    assert "| ASA |" in out and "| PETG |" in out and "PASS" in out and "FAIL" not in out
    assert len([ln for ln in out.splitlines() if ln.startswith("| ASA |") or ln.startswith("| PETG |")]) == 4


def test_report_fails_with_tight_budget():
    rows = worst_table(mm=MassModel(ua_hardware_kg=3.0))
    assert "FAIL" in to_markdown(rows)


def test_report_json_and_mass_json(tmp_path):
    mass = tmp_path / "mass.json"
    mass.write_text(json.dumps({"ua_hardware_kg": 3.0}))
    out = tmp_path / "r.json"
    assert main(["--json", str(out), "--mass-json", str(mass)]) == 1
    data = json.loads(out.read_text())
    assert data["pass"] is False and len(data["rows"]) == 4


def test_lateral_includes_lever_arm_and_torsion():
    # alpha 90, beta 0: upper arm vertical from S (0, 240), forearm horizontal from E (0, 560), TCP at (360, 420).
    # A lateral unit force at the TCP bends each link with a lever that runs to the TCP and twists it by the TCP's
    # offset from the link axis (Bredt thin-walled torsion, G = E / 2(1 + nu)).
    sp, E = StructureParams(), PETG.E_xy_mpa
    Gm = E / (2 * (1 + PETG.poisson))
    I_u = box_I(sp.ua_width_mm, sp.ua_depth_mm, sp.wall_mm)
    I_f = box_I(sp.fa_width_mm, sp.fa_depth_mm, sp.wall_mm)

    def bredt(h, w, t):
        return 4 * ((h - t) * (w - t)) ** 2 * t / (2 * ((h - t) + (w - t)))

    c = (360 ** 2 / (k_joint("yaw") * 1000)
         + (180 ** 3 + 140 ** 3) / 3 / (E * I_u) + 360 ** 2 * 320 / (Gm * bredt(sp.ua_depth_mm, sp.ua_width_mm, sp.wall_mm))
         + (360 ** 3 - 40 ** 3) / 3 / (E * I_f) + 140 ** 2 * 320 / (Gm * bredt(sp.fa_depth_mm, sp.fa_width_mm, sp.wall_mm)))
    f = math.sqrt(1000 / (c * masses(PETG).m_eff())) / (2 * math.pi)
    assert analyze_pose(Joints(0, 90, 0), PETG).f_lat_hz == approx(f, rel=1e-9)


def test_lateral_budget_is_user_set():
    # user decision 2026-12-08: the full lateral model cannot reach 10 Hz with printed 320 mm links; budget is 5 Hz
    assert StructureParams().min_freq_lat_hz == 5.0 and StructureParams().min_freq_hz == 10.0
