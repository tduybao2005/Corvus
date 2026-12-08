"""Write the printable and reference outputs of the arm.

    python -m robotarm.cad.export --hardware hardware --viewer build/arm/viewer [--render DIR]

hardware/stl/<part>.stl   every printed part once, in its print pose (print_rot, resting on z = 0)
hardware/arm.step         full assembly (printed + bought-in) at the park pose
hardware/bom.csv          item, qty, spec, note
hardware/mass.json        MassModel from CAD volumes (robotarm.report --mass-json)
<viewer>/<group>.glb      every linkage group in its own group frame (the viewer places it with groupTransforms)
<viewer>/enclosure.glb    electronics box (tray + lid) in world coordinates, on the table behind the robot
<viewer>/{index.html, fk.js, sim.js, bundle.json, report.json, camera_report.json}
                          the three.js simulation page (viewer/) and its data (robotarm.viewer_data)
<viewer>/<name>.glb.json  each GLB again as base64 in JSON: the page loads these (the artifact host has no .glb)
<render>/{home,reach}.glb whole arm in world coordinates at park and at h8 grasp (default <viewer>/../render),
                          with render-only belt bands

glTF is Y-up: build123d's export_gltf turns the Z-up model so +Z becomes +Y.
"""
from __future__ import annotations

import argparse
import base64
import csv
import json
import shutil
from dataclasses import asdict
from pathlib import Path

from build123d import Compound, Location, export_gltf, export_step, export_stl

from ..board import square_xy
from ..kinematics import Joints, ik, park
from ..linkage import GROUPS, group_transforms
from ..electronics import encoder_depth_mm
from ..layout import BaseParams, base_levels
from ..params import JointLimits, MassModel
from ..specs import MotorSpec
from ..viewer_data import write_viewer_json
from . import assembly as asm
from .electronics import enclosure_compound

STL_TOL_MM = 0.02
STL_ANG_TOL = 0.2
GLB_LINEAR_MM = 0.1
GLB_ANGULAR = 0.3
STEP_TIMESTAMP = "2026-12-07T00:00:00"     # fixed so a re-export only changes the file when the model changes
BOM_FIELDS = ("item", "qty", "spec", "note")
REACH_SQUARE = "h8"


def write_stl(out_dir: Path) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for p in asm.PRINTED_PARTS:
        path = out_dir / f"{p.name}.stl"
        export_stl(asm.print_pose(p), path, tolerance=STL_TOL_MM, angular_tolerance=STL_ANG_TOL)
        paths.append(path)
    return paths


def write_bom(path: Path) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=BOM_FIELDS)
        w.writeheader()
        w.writerows(asm.bom_rows())


def write_mass(path: Path) -> None:
    path.write_text(json.dumps(asdict(asm.mass_model_from_cad()), indent=2) + "\n", encoding="utf-8")


def group_compound(group: str) -> Compound:
    """All instances of one linkage group, in the group's own frame."""
    children = []
    for i in asm.instances():
        if i.group == group:
            s = Location() * i.shape          # new handle: the cached instance keeps its own label
            s.label = i.label
            children.append(s)
    if not children:
        raise ValueError(f"group {group!r} has no parts")
    return Compound(children=children, label=group)


def write_viewer(out_dir: Path) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for g in GROUPS:
        path = out_dir / f"{g}.glb"
        export_gltf(group_compound(g), str(path), binary=True, linear_deflection=GLB_LINEAR_MM,
                    angular_deflection=GLB_ANGULAR)
        paths.append(path)
    return paths


VIEWER_SRC = Path(__file__).resolve().parents[2] / "viewer"
VIEWER_PAGE_FILES = ("index.html", "fk.js", "sim.js")      # fk_check.mjs is a dev tool, not part of the site


def write_viewer_site(out_dir: Path, mm: MassModel) -> list[Path]:
    """The simulation page next to the group GLBs: page + JS modules copied from viewer/, data from viewer_data."""
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = write_viewer_json(out_dir, mm=mm)
    for name in VIEWER_PAGE_FILES:
        paths.append(Path(shutil.copyfile(VIEWER_SRC / name, out_dir / name)))
    paths += [pack_glb_json(g) for g in sorted(out_dir.glob("*.glb"))]
    return paths


def pack_glb_json(glb: Path) -> Path:
    """<name>.glb -> <name>.glb.json holding the same bytes as base64: the artifact host serves .json, not .glb;
    the page decodes it and hands the bytes to GLTFLoader.parse."""
    data = glb.read_bytes()
    out = glb.with_name(glb.name + ".json")
    out.write_text(json.dumps({"format": "glb-base64", "bytes": len(data), "data": base64.b64encode(data).decode("ascii")}))
    return out


def write_enclosure(out_dir: Path) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / "enclosure.glb"
    export_gltf(enclosure_compound(), str(path), binary=True, linear_deflection=GLB_LINEAR_MM,
                angular_deflection=GLB_ANGULAR)
    return path


def render_compound(j: Joints) -> Compound:
    """Whole arm at pose j plus the render-only belt bands (assembly.belt_solids), each placed by its group transform."""
    T = group_transforms(j)
    belts = []
    for label, group, solid in asm.belt_solids():
        s = asm.to_location(T[group]) * solid
        s.label = label
        belts.append(s)
    return Compound(children=[*asm.build_assembly(j).children, *belts], label="robot_arm")


def write_render(out_dir: Path) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    poses = {"home": park(), "reach": ik(*square_xy(REACH_SQUARE), 30.0)}
    paths = []
    for name, j in poses.items():
        path = out_dir / f"{name}.glb"
        export_gltf(render_compound(j), str(path), binary=True, linear_deflection=GLB_LINEAR_MM,
                    angular_deflection=GLB_ANGULAR)
        paths.append(path)
    return paths


ENCODER_PARTS = frozenset({"encoder_bridge", "magnet_holder", "as5600", "magnet"})


def preflight() -> list[str]:
    """Checks that must pass before anything is written (final review finding #4): after a MotorSpec edit the base
    motor's encoder bridge must stay above the floor flange, and no encoder part may touch anything at park or at
    either yaw limit. Returns one line per failure."""
    bp, m = BaseParams(), MotorSpec()
    lv = base_levels(bp, m)
    out = []
    gap = lv.motor_face_z - encoder_depth_mm(m) - lv.flange_top_z
    if gap < bp.encoder_clear_mm - 1e-6:
        out.append(f"base encoder bridge {gap:.2f} mm above the floor flange < {bp.encoder_clear_mm:g} mm")
    yaw = JointLimits().yaw
    for j in (park(), Joints(yaw[0], 60.0, -30.0), Joints(yaw[1], 60.0, -30.0)):
        out += [f"{j}: {a} ∩ {b} {v:.1f} mm³" for a, b, v in asm.interferences(j, only=ENCODER_PARTS)]
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robotarm.cad.export", description=__doc__.splitlines()[0])
    ap.add_argument("--hardware", type=Path, required=True, help="output dir for stl/, arm.step, bom.csv, mass.json")
    ap.add_argument("--viewer", type=Path, required=True, help="output dir for the group GLBs and the simulation page")
    ap.add_argument("--render", type=Path, default=None, help="output dir for home/reach GLB (default <viewer>/../render)")
    a = ap.parse_args(argv)
    problems = preflight()
    if problems:
        print("export refused, nothing written (fix robotarm/specs.py or layout, then run the tests):")
        print("\n".join(f"  - {x}" for x in problems))
        return 2
    hw = a.hardware
    hw.mkdir(parents=True, exist_ok=True)
    stl = write_stl(hw / "stl")
    export_step(asm.build_assembly(park()), hw / "arm.step", timestamp=STEP_TIMESTAMP)
    write_bom(hw / "bom.csv")
    write_mass(hw / "mass.json")
    glb = write_viewer(a.viewer) + [write_enclosure(a.viewer)]
    site = write_viewer_site(a.viewer, asm.mass_model_from_cad())
    render = write_render(a.render if a.render is not None else a.viewer.parent / "render")
    print(f"{len(stl)} STL, arm.step, bom.csv, mass.json -> {hw}; {len(glb)} GLB (groups + enclosure) -> {a.viewer}; "
          f"{len(site)} viewer page/data files; {len(render)} render GLB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
