"""FEA load cases: part builders, fixed faces, loads and probes, in each part's own CAD frame.

Every load is the static weight times StructureParams.dyn_stress (= 2). Masses come from the CAD mass model
(hardware/mass.json, written by robotarm.cad.export), so FEA and the budget report see the same arm.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

from build123d import Box, CenterOf, Cylinder, GeomType, Pos

from ..cad.arm import LEVER_SCREW_PCD_MM, LEVER_SCREW_START_DEG, LEVER_SCREWS, _screw_yz, forearm, upper_arm
from ..cad.base import base_housing, bearing_seat_z
from ..cad.common import INSERT
from ..cad.turret import shoulder_tower, turret_deck
from ..layout import BaseParams, TurretParams, arm_motor_center, base_levels, motor_face_x, motor_slot_dir_yz, \
    ring_od, shoulder_yz, tower_inner_x
from ..params import ArmGeometry, BoardParams, Drive, MassModel, Material, StructureParams
from ..specs import B608, MotorSpec
from ..structure import G, analyze_all, box_I, cantilever_tip, masses
from . import facesel

CASE_NAMES = ("beam_check", "upper_arm", "forearm", "towers_turret", "base_housing")
HARDWARE_MASS_JSON = Path(__file__).resolve().parents[2] / "hardware" / "mass.json"

BEAM_L_MM, BEAM_W_MM, BEAM_D_MM = 200.0, 20.0, 10.0   # beam_check: length (y) x width (x) x depth (z, load direction)
BEAM_F_N = 5.0
MESH_MM = {"beam_check": 2.5, "upper_arm": 3.0, "forearm": 3.0, "towers_turret": 4.0, "base_housing": 5.0}
TOWER_WINDOW_MM = 20.0          # picks one tower's faces by x
BEARING_WINDOW_MM = 1.0         # picks one 6010 seat by z (beyond half its width)
RING_TRIM_MM = 1.5              # radial band around the 240T tooth OD removed for meshing (> GT2 groove depth)

X, Y, Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


@dataclass(frozen=True)
class Selector:
    kind: str                                   # "cylinder" | "plane"
    center: tuple[float, float, float]
    axis: tuple[float, float, float]
    radius: float = 0.0
    window: float = 0.0                         # > 0: bound the face centre (along the axis / within the plane)


@dataclass(frozen=True)
class Load:
    selector: Selector
    force_N: tuple[float, float, float]         # total force, spread over the selected faces by FreeCAD


@dataclass(frozen=True)
class FeaCase:
    name: str
    build: Callable[[], object]
    load_dir: str                               # "xy" (printed flat: E_xy) | "z" (printed standing: E_z)
    fixed: tuple[Selector, ...]
    loads: tuple[Load, ...]
    probes: dict[str, Selector] = field(default_factory=dict)
    mesh_mm: float = 3.0


def cad_mass_model(path: Path = HARDWARE_MASS_JSON) -> MassModel:
    """The CAD-derived MassModel when hardware/mass.json exists, else the spec defaults."""
    return MassModel(**json.loads(path.read_text())) if path.exists() else MassModel()


def _mm(mm: MassModel | None) -> MassModel:
    return cad_mass_model() if mm is None else mm


def _dyn() -> float:
    return StructureParams().dyn_stress


def _shoulder_torques_nm(mat: Material, mm: MassModel) -> tuple[float, float]:
    """Static gravity torques at the shoulder (tau_s) and elbow drive (tau_e), links horizontal (upper bound)."""
    geo, m = ArmGeometry(), masses(mat, mm, piece_kg=BoardParams().max_piece_mass_kg)
    tau_s = G * (m.ua * geo.L2 / 2 + (m.fa + m.payload + m.rods) * geo.L2) / 1000.0
    tau_e = G * (m.fa * geo.L3 / 2 + m.payload * (geo.L3 + geo.tool_fwd)) / 1000.0
    return tau_s, tau_e


def base_moment_nm(mat: Material, mm: MassModel | None = None) -> float:
    """Applied overturning moment on the base bearings: dyn_stress x the worst analyze_all tilt moment (N·m)."""
    sp, mm = StructureParams(), _mm(mm)
    worst = max(analyze_all(mat, BoardParams(square_mm=s), mm=mm).tilt_deg for s in (50.0, 57.0))
    return sp.dyn_stress * math.radians(worst) * sp.base_tilt_k_nm_rad


# ---------------------------------------------------------------- cases

def _beam() -> FeaCase:
    tip = Selector("plane", (0.0, BEAM_L_MM, 0.0), Y)
    return FeaCase("beam_check", lambda: Pos(0, BEAM_L_MM / 2, 0) * Box(BEAM_W_MM, BEAM_L_MM, BEAM_D_MM), "xy",
                   fixed=(Selector("plane", (0.0, 0.0, 0.0), Y),),
                   loads=(Load(tip, (0.0, 0.0, -BEAM_F_N)),), probes={"tip": tip}, mesh_mm=MESH_MM["beam_check"])


def _link(name: str, mat: Material, mm: MassModel) -> FeaCase:
    """Cantilever from the proximal 608 seats; tip load on the distal seats, self weight on the top face."""
    geo, sp, dyn = ArmGeometry(), StructureParams(), _dyn()
    m = masses(mat, mm, sp, BoardParams().max_piece_mass_kg)
    r608 = B608.D / 2
    if name == "upper_arm":
        L, depth, build = geo.L2, sp.ua_depth_mm, upper_arm
        tip_N, own_N = dyn * G * (m.fa + m.payload + m.rods), dyn * G * m.ua
        fixed = (Selector("cylinder", (0.0, 0.0, 0.0), X, r608),)
    else:
        L, depth, build = geo.L3, sp.fa_depth_mm, forearm
        tip_N, own_N = dyn * G * m.payload, dyn * G * m.fa
        # one 608 at E in the forearm; the elbow lever (second E bearing) is screwed to its M3 inserts
        fixed = (Selector("cylinder", (0.0, 0.0, 0.0), X, r608),) + tuple(
            Selector("cylinder", (0.0, y, z), X, INSERT["M3"] / 2)
            for y, z in _screw_yz(LEVER_SCREWS, LEVER_SCREW_PCD_MM, LEVER_SCREW_START_DEG))
    tip = Selector("cylinder", (0.0, L, 0.0), X, r608)
    top = Selector("plane", (0.0, L / 2, depth / 2), Z)
    return FeaCase(name, build, "xy", fixed=fixed,
                   loads=(Load(tip, (0.0, 0.0, -tip_N)), Load(top, (0.0, 0.0, -own_N))),
                   probes={"tip": tip}, mesh_mm=MESH_MM[name])


def _deck_for_fea(drive: Drive = Drive()):
    """turret_deck with the 240T ring trimmed to below its tooth roots: tooth-scale faces drove the mesh to ~2 M
    nodes. Removing material only makes the deck softer, so the trimmed model is conservative."""
    r0, r1 = base_levels().ring_z
    R = ring_od(drive) / 2
    h = r1 - r0
    band = Pos(0, 0, (r0 + r1) / 2) * (Cylinder(R + RING_TRIM_MM, h + 0.02) - Cylinder(R - RING_TRIM_MM, h + 0.04))
    return turret_deck(drive=drive) - band


def _towers_turret_part():
    return _deck_for_fea() + shoulder_tower("left") + shoulder_tower("right")


def _towers(mat: Material, mm: MassModel) -> FeaCase:
    """Deck + both towers fused, held at the hub OD (6010 bores). At the shaft bores: the arm weight; per tower,
    its joint's gravity torque as a couple of forces normal to the shaft-motor line at the shaft bore and the
    motor pilot slot (the belt reaction)."""
    geo, dyn, tp, drive = ArmGeometry(), _dyn(), TurretParams(), Drive()
    m = masses(mat, mm, piece_kg=BoardParams().max_piece_mass_kg)
    sy, sz = shoulder_yz(geo)
    shaft_r = (tp.shaft_d_mm + tp.shaft_clear_mm) / 2
    pilot_r = (MotorSpec().pilot_d_mm + 0.2) / 2
    tau_s, tau_e = _shoulder_torques_nm(mat, mm)
    xm = (tower_inner_x(tp) + motor_face_x(tp)) / 2
    loads = [Load(Selector("cylinder", (0.0, sy, sz), X, shaft_r),
                  (0.0, 0.0, -dyn * G * (m.ua + m.fa + m.payload + m.rods)))]
    sdy, sdz = motor_slot_dir_yz()
    for side, tau in (("left", tau_s), ("right", tau_e)):
        x = -xm if side == "left" else xm
        _, my, mz = arm_motor_center(side, geo, drive, tp)
        dy, dz = sy - my, sz - mz
        d = math.hypot(dy, dz)
        ny, nz = -dz / d, dy / d                      # (S - M) rotated +90 deg: moment of F_S about M = +f·d
        f = dyn * tau * 1000.0 / d                    # arm moment on the turret is -tau about +x (reach toward +y)
        loads.append(Load(Selector("cylinder", (x, sy, sz), X, shaft_r, TOWER_WINDOW_MM), (0.0, -f * ny, -f * nz)))
        for k in (-1, 1):
            c = (x, my + k * sdy * drive.motor_slot_mm, mz + k * sdz * drive.motor_slot_mm)
            loads.append(Load(Selector("cylinder", c, X, pilot_r, TOWER_WINDOW_MM), (0.0, f * ny / 2, f * nz / 2)))
    hub = Selector("cylinder", (0.0, 0.0, 0.0), Z, BaseParams().hub_od_mm / 2)
    return FeaCase("towers_turret", _towers_turret_part, "z", fixed=(hub,), loads=tuple(loads),
                   probes={"shaft": Selector("cylinder", (0.0, sy, sz), X, shaft_r)}, mesh_mm=MESH_MM["towers_turret"])


def _base(mat: Material, mm: MassModel) -> FeaCase:
    """Flange bottom fixed; the overturning moment as radial forces +/-M/spacing on the two 6010 seats."""
    bp = BaseParams()
    lo, hi = bearing_seat_z(bp)
    r = bp.bearing.D / 2
    w = bp.bearing.B / 2 + BEARING_WINDOW_MM
    upper, lower = Selector("cylinder", (0.0, 0.0, hi), Z, r, w), Selector("cylinder", (0.0, 0.0, lo), Z, r, w)
    F = base_moment_nm(mat, mm) * 1000.0 / bp.bearing_spacing_mm
    return FeaCase("base_housing", base_housing, "z",
                   fixed=(Selector("plane", (0.0, 0.0, base_levels(bp).bottom_z), Z),),
                   loads=(Load(upper, (0.0, F, 0.0)), Load(lower, (0.0, -F, 0.0))),
                   probes={"upper": upper, "lower": lower}, mesh_mm=MESH_MM["base_housing"])


def cases(mat: Material, mm: MassModel | None = None) -> list[FeaCase]:
    mm = _mm(mm)
    return [_beam(), _link("upper_arm", mat, mm), _link("forearm", mat, mm), _towers(mat, mm), _base(mat, mm)]


def case(name: str, mat: Material, mm: MassModel | None = None) -> FeaCase:
    for c in cases(mat, mm):
        if c.name == name:
            return c
    raise ValueError(f"unknown FEA case {name!r}; expected one of {CASE_NAMES}")


def analytic_tip_mm(case_name: str, mat: Material, mm: MassModel | None = None) -> float:
    """Euler-Bernoulli tip deflection under the same (doubled) loads the FEA case applies."""
    if case_name == "beam_check":
        return cantilever_tip(BEAM_F_N, 0.0, BEAM_L_MM, mat.E_xy_mpa, BEAM_W_MM * BEAM_D_MM ** 3 / 12)
    geo, sp, dyn = ArmGeometry(), StructureParams(), _dyn()
    m = masses(mat, _mm(mm), sp, BoardParams().max_piece_mass_kg)
    if case_name == "upper_arm":
        return cantilever_tip(dyn * G * (m.fa + m.payload + m.rods), dyn * G * m.ua / geo.L2, geo.L2, mat.E_xy_mpa,
                              box_I(sp.ua_depth_mm, sp.ua_width_mm, sp.wall_mm))
    if case_name == "forearm":
        return cantilever_tip(dyn * G * m.payload, dyn * G * m.fa / geo.L3, geo.L3, mat.E_xy_mpa,
                              box_I(sp.fa_depth_mm, sp.fa_width_mm, sp.wall_mm))
    raise ValueError(f"no analytic tip deflection for {case_name!r}")


# ---------------------------------------------------------------- face selection (build123d side)

def _face_desc(f) -> dict:
    c = f.center(CenterOf.MASS)
    mid = (c.X, c.Y, c.Z)
    if f.geom_type == GeomType.CYLINDER:
        ax = f.axis_of_rotation
        return {"type": "cylinder", "radius": f.radius, "axis": tuple(ax.direction), "origin": tuple(ax.position),
                "mid": mid}
    if f.geom_type == GeomType.PLANE:
        return {"type": "plane", "axis": tuple(f.normal_at(c)), "mid": mid}
    return {"type": str(f.geom_type).lower(), "mid": mid}


def selector_dict(sel: Selector) -> dict:
    return {"kind": sel.kind, "center": list(sel.center), "axis": list(sel.axis), "radius": sel.radius,
            "window": sel.window}


def selector_faces(part, sel: Selector) -> list[int]:
    """Indices into part.faces() that the selector picks (same rule freecad_job applies to the STEP)."""
    d = selector_dict(sel)
    return [i for i, f in enumerate(part.faces()) if facesel.matches(d, _face_desc(f))]
