"""Task 7: part registry, CAD-vs-kinematics TCP, interference, CAD masses, BOM, turret sweep."""
import pytest
from pytest import approx

from build123d import GeomType, Pos

from robotarm.board import graveyard_slots, square_xy
from robotarm.kinematics import Joints, fk, gamma, ik, park
from robotarm.layout import HOME_OVERTRAVEL_DEG
from robotarm.linkage import GROUPS, group_transforms
from robotarm.params import ASA, PETG, BoardParams, Drive, JointLimits, gt2_pd
from robotarm.structure import analyze_all
from robotarm.cad.assembly import (ALLOWED_CONTACT, PRINTED_PARTS, VENDOR_PARTS, bom_rows, build_assembly,
                                   instances, interferences, mass_model_from_cad, print_pose, tcp_from_cad,
                                   to_location, turret_sweep_radius)
from robotarm.cad.common import fits_bed


def POSES6():
    return [park(), Joints(0, 90, 0), ik(*square_xy("e4"), 140), ik(*square_xy("h8"), 30),
            ik(*square_xy("a8", BoardParams(robot_side="b")), 30), ik(-283, 215, 30)]


def _grave(name: str, board: BoardParams = BoardParams()) -> tuple[float, float]:
    return next((x, y) for n, x, y in graveyard_slots(board) if n == name)


def POSES12():
    b50, bb = BoardParams(square_mm=50.0), BoardParams(robot_side="b")
    return POSES6() + [ik(*_grave("G29"), 140), ik(*square_xy("d1", b50), 30), ik(*square_xy("a1"), 220),
                       ik(*square_xy("h1", bb), 30), ik(*square_xy("e8"), 30), ik(*_grave("G14"), 140)]


EXPECTED_PRINTED = {
    "base_housing": 1, "bearing_clamp_ring": 1, "base_motor_shelf": 1, "yaw_endstop_mount": 1, "turret_deck": 1,
    "hub_preload_plate": 1, "shoulder_tower_left": 1, "shoulder_tower_right": 1, "level_bracket": 1,
    "arm_endstop_mount": 2, "upper_arm": 1, "shoulder_pulley": 1, "forearm": 1, "elbow_lever": 1, "elbow_pulley": 1,
    "elbow_crank": 1, "belt_clamp": 6, "rod_end": 6, "elbow_triangle": 1, "wrist_plate": 1, "rod_jig": 1,
    "gripper_housing": 1, "pinion": 1, "jaw_left": 1, "jaw_right": 1, "gripper_rack": 2, "finger_pad": 2,
    "encoder_bridge": 3, "magnet_holder": 3, "enclosure_tray": 1, "enclosure_lid": 1,
    "shaft_spacer_16_10": 1, "shaft_spacer_1_00": 8, "shaft_spacer_5_10": 1, "shaft_spacer_10_25": 2, "pin_spacer": 6,
}
OFF_ARM = {"rod_jig", "enclosure_tray", "enclosure_lid"}     # printed, but not mounted on the arm
EXPECTED_VENDOR = {
    "stepper_motor": 3, "bearing_608": 13, "bearing_625": 6, "rod_pin_screw": 6, "bearing_6010": 2, "shaft_shoulder": 1,
    "shaft_elbow": 1, "shaft_wrist": 1, "rod_tube": 3, "pulley_20T": 2, "pulley_30T": 1, "servo": 1,
    "endstop_switch": 3, "guide_rod": 2, "as5600": 3, "magnet": 3, "shaft_collar": 4,
}


def test_printed_registry():
    assert {p.name: p.qty for p in PRINTED_PARTS} == EXPECTED_PRINTED
    assert len({p.name for p in PRINTED_PARTS}) == len(PRINTED_PARTS)
    assert all(p.load_dir in ("xy", "z") for p in PRINTED_PARTS)
    assert all(p.group in GROUPS for p in PRINTED_PARTS if p.name not in OFF_ARM)
    assert {p.name for p in PRINTED_PARTS if p.group is None} == OFF_ARM
    assert {p.name for p in PRINTED_PARTS if p.material == "TPU"} == {"finger_pad"}


def test_vendor_registry():
    assert {v.name: v.qty for v in VENDOR_PARTS} == EXPECTED_VENDOR
    assert all(v.spec for v in VENDOR_PARTS)


def test_instances_match_registry():
    inst = instances()
    labels = [i.label for i in inst]
    assert len(labels) == len(set(labels))
    assert all(i.group in GROUPS for i in inst)
    for p in PRINTED_PARTS:      # the rod jig and the electronics box are not part of the arm
        assert sum(i.part == p.name for i in inst) == (0 if p.name in OFF_ARM else p.qty), p.name
    for v in VENDOR_PARTS:
        assert sum(i.part == v.name for i in inst) == v.qty, v.name


def test_allowed_contacts_name_real_parts():
    names = {p.name for p in PRINTED_PARTS} | {v.name for v in VENDOR_PARTS}
    assert all(len(pair) == 2 and pair <= names for pair in ALLOWED_CONTACT)


def test_to_location_places_tcp():
    for j in POSES6():
        p = to_location(group_transforms(j)["wrist"]) * Pos(0, 40, -140)
        assert tuple(p.position) == approx(fk(j), abs=1e-6)


def test_cad_tcp_matches_fk():
    for j in POSES6():
        assert tcp_from_cad(j) == approx(fk(j), abs=0.5)


def test_assembly_labels():
    a = build_assembly(park())
    assert [c.label for c in a.children] == [i.label for i in instances()]
    assert [c.label for c in build_assembly(park(), include_vendor=False).children] == \
        [i.label for i in instances() if i.kind == "printed"]


@pytest.mark.slow
def test_no_interference():
    for j in POSES12():
        assert interferences(j) == [], j


def _joint_box_poses(limits: JointLimits = JointLimits()) -> list[Joints]:
    """Grid over alpha/beta from lower limit - homing overtravel to upper limit, plus poses on both gamma limits;
    only poses whose gamma is inside its limits."""
    (alo, ahi), (blo, bhi), (glo, ghi) = limits.alpha, limits.beta, limits.gamma
    ot = HOME_OVERTRAVEL_DEG
    poses = [Joints(0, a, b) for a in (alo - ot, alo, 20.0, 40.0, 60.0, 80.0, 100.0, ahi)
             for b in (blo - ot, blo, -85.0, -65.0, -45.0, -25.0, -5.0, bhi)]
    poses += [Joints(0, a, a - 180.0 + g) for a in (alo, 30.0, 60.0, 90.0, ahi) for g in (glo, ghi)]
    return [j for j in poses if glo - 1e-9 <= gamma(j) <= ghi + 1e-9 and blo - ot - 1e-9 <= j.beta <= bhi + 1e-9]


@pytest.mark.slow
def test_joint_box_clear():
    """Links, cranks and level rods never touch anywhere in the joint box (homing overtravel included); the arm also
    stays clear of the turret and base whenever the TCP is at or above grasp height (lower poses are a planner
    keep-out: the board and table are below them anyway)."""
    env = {i.label for i in instances() if i.group in ("base", "turret")}
    z_min = BoardParams().z_grasp_mm
    poses = _joint_box_poses()
    assert len(poses) >= 30
    for j in poses:
        hits = interferences(j)
        if fk(j)[2] < z_min:
            hits = [h for h in hits if h[0] not in env and h[1] not in env]
        assert hits == [], (j, hits)


@pytest.mark.slow
def test_interference_detects_folded_arm():
    """Forearm folded back so the gripper hangs into the turret: the check must report it."""
    gripper = {"gripper_housing", "jaw_left", "jaw_right", "finger_pad", "gripper_rack", "pinion", "servo"}
    hits = interferences(Joints(0, 90, -95))
    assert any(a.split(".")[0] in gripper or b.split(".")[0] in gripper for a, b, _ in hits), hits


@pytest.mark.parametrize("mat", [ASA, PETG])
@pytest.mark.parametrize("S", [50.0, 57.0])
def test_budgets_with_cad_masses(mat, S):
    assert analyze_all(mat, BoardParams(square_mm=S), mm=mass_model_from_cad()).failures() == []


def test_cad_masses_include_hardware():
    m = mass_model_from_cad()
    assert m.fa_hardware_kg >= 7 * 0.012           # 608s: forearm 4 + upper-arm E 2 + triangle 1
    assert m.tool_hardware_kg >= 0.0134             # MG90S
    assert m.rods_kg > 3 * 0.015                    # 3 aluminium tubes 8 x 1 x 292
    assert min(m.ua_printed_cm3, m.fa_printed_cm3, m.tool_printed_cm3) > 0


def test_cad_mass_attribution_by_centroid():
    """Parts centred on S carry no gravity moment about S (and sit on the yaw axis): left out. Parts centred on E
    load the shoulder at E like the forearm does: counted with the forearm."""
    m = mass_model_from_cad()
    v = {p.name: p.build().volume / 1000.0 for p in PRINTED_PARTS
         if p.name in ("upper_arm", "shoulder_pulley", "forearm", "elbow_lever", "elbow_triangle")}
    assert m.ua_printed_cm3 < v["upper_arm"] + 1.0                     # shoulder pulley not in ua
    assert m.fa_printed_cm3 >= v["forearm"] + v["elbow_lever"] + v["elbow_triangle"] - 0.01
    assert m.ua_hardware_kg < 0.012                                     # its four 608s sit on S or E


def test_bom_contains():
    rows = bom_rows()
    assert all(set(r) == {"item", "qty", "spec", "note"} for r in rows)
    text = " ".join(r["item"] + " " + r["spec"] for r in rows)
    for k in ("CO81H-9212P", "MG90S", "6010-2RS", "608ZZ", "625ZZ", "GT2", "20T", "30T", "KW11-3Z", "M6"):
        assert k in text
    printed = {r["item"]: r["qty"] for r in rows if r["item"] in EXPECTED_PRINTED}
    assert printed == {k: str(v) for k, v in EXPECTED_PRINTED.items()}


def test_bom_lists_electronics():
    rows = bom_rows()
    text = " ".join(r["item"] + " " + r["spec"] for r in rows)
    for k in ("S-150-24", "TB6600", "ESP32", "74HCT245", "LM2596", "XL4015", "6015", "IEC C14", "Ø22", "PG9",
              "AS5600", "nam châm"):
        assert k in text, k
    qty = {r["item"]: r["qty"] for r in rows}
    assert qty["driver TB6600"] == "3" and qty["ốc siết cáp PG9"] == "4"


def test_bom_names_actual_pulley_teeth():
    d = Drive()
    notes = " ".join(r["note"] for r in bom_rows())
    assert f"puly {d.arm_pulley_teeth}T" in notes and f"vành {d.ring_teeth}T" in notes
    stale = {f"{t}T" for t in (200, 220, 240) if t not in (d.arm_pulley_teeth, d.ring_teeth)}
    assert not any(f"puly {t}" in notes for t in stale), notes


def test_turret_sweep_within_rear_clear():
    r = turret_sweep_radius()
    assert r > 145.0                         # the arm motors stick out past the towers
    assert r + 20 <= BoardParams().rear_clear_mm


def test_print_pose_rests_on_a_face():
    for p in PRINTED_PARTS:
        s = print_pose(p)
        bb = s.bounding_box()
        assert bb.min.Z == approx(0.0, abs=1e-6), p.name
        bottom = sum(f.area for f in s.faces() if f.geom_type == GeomType.PLANE
                     and f.normal_at().Z < -1 + 1e-6 and abs(f.center().Z) < 1e-6)
        assert bottom >= 0.2 * bb.size.X * bb.size.Y, p.name


@pytest.mark.slow
def test_print_pose_fits_bed():
    assert [p.name for p in PRINTED_PARTS if not fits_bed(print_pose(p))] == []


def test_arm_motor_holes_match_towers():
    """The motor solids sit where the tower plates have their screw and encoder-bridge holes."""
    from robotarm.cad.turret import tower_plate_holes
    from robotarm.specs import MotorSpec, encoder_bridge_holes
    m = MotorSpec()
    hp = m.hole_pitch_mm / 2
    local = {"screw": [(a * hp, b * hp) for a in (-1, 1) for b in (-1, 1)], "bridge": list(encoder_bridge_holes(m))}
    motor = next(p for p in VENDOR_PARTS if p.name == "stepper_motor")
    for side, (_, loc) in zip(("left", "right"), motor.placement[1:]):
        holes = tower_plate_holes(side)
        for kind, pts in local.items():
            got = sorted((round((loc * Pos(u, v, 0)).position.Y, 3), round((loc * Pos(u, v, 0)).position.Z, 3))
                         for u, v in pts)
            want = sorted((round(y, 3), round(z, 3)) for name, y, z, *_ in holes if name.startswith(kind))
            assert len(got) == len(want) and all(g == approx(w, abs=0.01) for g, w in zip(got, want)), (side, kind)


def test_belt_solids_wrap_their_pulleys():
    """Render-only belt bands: hull of the two pulley ODs, BELT_T_MM thick, belt_width wide, in each belt plane."""
    from robotarm.cad.assembly import BELT_T_MM, belt_solids
    from robotarm.cad.common import GT2_OD_REDUCTION_MM
    from robotarm.layout import arm_motor_center, base_levels, belt_plane_x, shoulder_yz
    d = Drive()
    r_out = lambda teeth: (gt2_pd(teeth) - GT2_OD_REDUCTION_MM) / 2 + BELT_T_MM
    belts = {label: (g, s) for label, g, s in belt_solids()}
    assert set(belts) == {"belt_base", "belt_shoulder", "belt_elbow"}
    g, s = belts["belt_base"]
    bb, R, r = s.bounding_box(), r_out(d.ring_teeth), r_out(d.base_motor_teeth)
    assert g == "base" and s.is_valid
    assert (bb.min.X, bb.max.X, bb.max.Y, bb.min.Y) == approx((-R, R, R, -d.cd_base_mm - r), abs=0.05)
    assert bb.size.Z == approx(10.0, abs=0.01) and bb.center().Z == approx(base_levels().belt_z, abs=0.01)
    sy, sz = shoulder_yz()
    R, r = r_out(d.arm_pulley_teeth), r_out(d.arm_motor_teeth)
    for label, side, sign in (("belt_shoulder", "left", -1), ("belt_elbow", "right", 1)):
        g, s = belts[label]
        bb = s.bounding_box()
        _, my, mz = arm_motor_center(side)
        assert g == "turret" and s.is_valid
        assert bb.center().X == approx(sign * belt_plane_x(), abs=0.01) and bb.size.X == approx(10.0, abs=0.01)
        assert (bb.min.Y, bb.max.Y) == approx((min(sy - R, my - r), max(sy + R, my + r)), abs=0.05)
        assert (bb.min.Z, bb.max.Z) == approx((min(sz - R, mz - r), max(sz + R, mz + r)), abs=0.05)
        assert not s.is_inside(Pos(sign * belt_plane_x(), sy, sz).position)     # a band, not a filled hull


def test_rod_pin_heads_clear_at_beta_homing():
    """The six M5 rod-pin heads are modelled, and no head touches anything at either end of beta travel, homing
    overtravel included (final review finding #1: level-rod heads jammed the forearm at beta -97)."""
    heads = [i for i in instances() if i.part == "rod_pin_screw"]
    assert len(heads) == 6
    lim = JointLimits()
    for j in (Joints(0, 30, lim.beta[0] - HOME_OVERTRAVEL_DEG), Joints(0, 90, lim.beta[1])):
        assert [h for h in interferences(j) if "rod_pin_screw" in h[0] + h[1]] == [], j


def _world_bb(i, T):
    return (to_location(T[i.group]) * i.shape).bounding_box()


def test_shaft_stacks_are_closed():
    """Final review finding #5: on every Ø8 shaft the 608 inner races, shaft spacers and end stops form one closed
    chain (no gap > 0.05 mm, no overlap; two 608s of one body are spanned by that body), so no body can walk along
    its shaft. Stops: the tower faces and the fixed
    level bracket at S; a shaft collar at each end of E and W, which the shaft must reach."""
    from robotarm.layout import arm_planes, tower_inner_x
    T = group_transforms(Joints(0, 90, 0))           # yaw 0: every shaft lies along world x
    inst = instances()
    shafts = {i.part: _world_bb(i, T) for i in inst if i.part in ("shaft_shoulder", "shaft_elbow", "shaft_wrist")}
    assert set(shafts) == {"shaft_shoulder", "shaft_elbow", "shaft_wrist"}
    stack_parts = [i for i in inst if i.part in ("bearing_608", "shaft_collar") or i.part.startswith("shaft_spacer")]
    assert any(i.part == "shaft_collar" for i in stack_parts) and any(i.part.startswith("shaft_spacer")
                                                                      for i in stack_parts)
    used = 0
    for name, sb in shafts.items():
        yz = (sb.center().Y, sb.center().Z)
        items = []
        for i in stack_parts:
            b = _world_bb(i, T)
            if abs(b.center().Y - yz[0]) < 0.1 and abs(b.center().Z - yz[1]) < 0.1:
                items.append((b.min.X, b.max.X, i.part, i.group))
        used += len(items)
        if name == "shaft_shoulder":
            fx = arm_planes()["fixed"]
            items += [(-1e9, -tower_inner_x(), "tower", "turret"), (fx[0], fx[1], "level_bracket", "turret"),
                      (tower_inner_x(), 1e9, "tower", "turret")]
        else:
            ends = sorted(items)
            assert ends[0][2] == "shaft_collar" and ends[-1][2] == "shaft_collar", (name, ends[0], ends[-1])
            assert sb.min.X <= ends[0][0] + 0.01 and sb.max.X >= ends[-1][1] - 0.01, name
        items.sort()
        for a, b in zip(items, items[1:]):
            if a[2] == b[2] == "bearing_608" and a[3] == b[3]:
                continue                             # two seats of one body: the body spans the gap
            assert -0.01 <= b[0] - a[1] <= 0.05, (name, a, b)
    assert used == len(stack_parts)                  # every spacer / collar / 608 sits on one of the three shafts


def test_rod_pin_spacers_fill_the_gap():
    """Final review finding #5: each rod pin carries a spacer from its 625 inner race to the plate it is pinned to."""
    from robotarm.layout import arm_planes
    p = arm_planes()
    faces = (p["fixed"][1], p["crank"][0])
    inst = instances()
    sp = [i for i in inst if i.part == "pin_spacer"]
    assert len(sp) == 6
    T = group_transforms(Joints(0, 90, 0))
    b625 = [_world_bb(i, T) for i in inst if i.part == "bearing_625"]
    for i in sp:
        b = _world_bb(i, T)
        near = [c for c in b625 if abs(c.center().Y - b.center().Y) < 0.1 and abs(c.center().Z - b.center().Z) < 0.1]
        assert len(near) == 1, i.label
        c = near[0]
        inner, outer = (b.min.X, b.max.X) if b.min.X >= c.max.X - 0.01 else (b.max.X, b.min.X)
        assert min(abs(inner - c.max.X), abs(inner - c.min.X)) < 0.01, i.label
        assert min(abs(outer - f) for f in faces) < 0.01, (i.label, outer)


def test_bom_lists_shaft_retention():
    rows = {r["item"]: r for r in bom_rows()}
    assert rows["shaft_collar"]["qty"] == "4" and "Ø8" in rows["shaft_collar"]["spec"]
    assert rows["pin_spacer"]["qty"] == "6"
    assert sum(int(r["qty"]) for k, r in rows.items() if k.startswith("shaft_spacer_")) == 12
