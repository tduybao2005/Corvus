"""Write FEA jobs, run them through freecad.cmd and check the results.

    .venv/bin/python -m robotarm.fea.run --material all --case all

Job files live under build/fea/<case>_<material>/ (the FreeCAD snap reads only non-hidden folders in $HOME).
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

from build123d import export_step

from ..params import MATERIALS, Material, StructureParams
from ..layout import BaseParams
from .cases import CASE_NAMES, FeaCase, analytic_tip_mm, base_moment_nm, case, selector_dict

REPO = Path(__file__).resolve().parents[2]
FEA_DIR = Path(__file__).resolve().parent
FREECAD_CMD = "freecad.cmd"
LINK_DISP_FACTOR = 1.3          # FEA tip deflection may exceed Euler-Bernoulli (shear, hubs) by this much
BEAM_CHECK_REL = 0.10
SOLVER_THREADS = 1              # CalculiX threads per job: multithreaded SPOOLES (4 threads, 3 jobs) gave 837 MPa garbage
                                # at the free end of upper_arm with reactions still balanced; 1 thread re-solve: 1.05 MPa


def write_job(case: FeaCase, mat: Material, out_dir: Path) -> Path:
    """part.step + job.json + launcher.py in out_dir; returns the launcher path."""
    out_dir = Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    step = out_dir / "part.step"
    export_step(case.build(), str(step))
    job = {
        "name": case.name, "material": mat.name, "step": str(step),
        "E_mpa": mat.E_xy_mpa if case.load_dir == "xy" else mat.E_z_mpa,
        "poisson": mat.poisson, "density_kg_m3": mat.density_g_cm3 * 1000.0, "mesh_mm": case.mesh_mm,
        "solver_threads": SOLVER_THREADS,
        "fixed": [selector_dict(s) for s in case.fixed],
        "loads": [{"selector": selector_dict(ld.selector), "force_N": list(ld.force_N)} for ld in case.loads],
        "probes": {k: selector_dict(s) for k, s in case.probes.items()},
        "result": str(out_dir / "result.json"), "ccx_dir": str(out_dir / "ccx"),
    }
    job_path = out_dir / "job.json"
    job_path.write_text(json.dumps(job, indent=1))
    launcher = out_dir / "launcher.py"
    launcher.write_text("import sys\n"
                        f"sys.path.insert(0, {str(FEA_DIR)!r})\n"
                        "import freecad_job\n"
                        f"freecad_job.run({str(job_path)!r})\n")
    return launcher


def run_case(case: FeaCase, mat: Material, root: Path = Path("build/fea"), timeout_s: int = 900) -> dict:
    root = Path(root) if Path(root).is_absolute() else REPO / root
    out = root / f"{case.name}_{mat.name}"
    result = out / "result.json"
    result.unlink(missing_ok=True)
    launcher = write_job(case, mat, out)
    p = subprocess.run([FREECAD_CMD, str(launcher)], capture_output=True, text=True, timeout=timeout_s)
    (out / "freecad.log").write_text(p.stdout + p.stderr)
    if not result.exists():
        raise RuntimeError(f"{case.name}/{mat.name}: no result.json (see {out / 'freecad.log'})")
    r = json.loads(result.read_text())
    if "error" in r:
        raise RuntimeError(f"{case.name}/{mat.name}: {r['error']}")
    validate_result(f"{case.name}/{mat.name}", r)
    return r


def validate_result(name: str, r: dict) -> None:
    """A loaded case cannot give exactly zero displacement or stress: that means the loads never reached the mesh."""
    if not r["max_disp_mm"] > 0 or not r["max_von_mises_mpa"] > 0:
        raise RuntimeError(f"{name}: zero displacement/stress (max_disp {r['max_disp_mm']} mm, "
                           f"von Mises {r['max_von_mises_mpa']} MPa): loads did not reach the mesh")


def tilt_deg(result: dict, bp: BaseParams = BaseParams()) -> float:
    """Base tilt from the two bearing-seat probes: relative horizontal displacement over the seat spacing."""
    u, l = result["probes"]["upper"], result["probes"]["lower"]
    return math.degrees(math.hypot(u[0] - l[0], u[1] - l[1]) / bp.bearing_spacing_mm)


def check(name: str, mat: Material, r: dict) -> tuple[dict, list[str]]:
    """Extra figures for the table and the failures (same criteria as tests/arm/fea/test_fea.py)."""
    sp, fails, extra = StructureParams(), [], {}
    if name == "beam_check":
        a = analytic_tip_mm(name, mat)
        extra["analytic_mm"] = a
        if abs(r["max_disp_mm"] / a - 1) > BEAM_CHECK_REL:
            fails.append(f"beam {r['max_disp_mm']:.3f} vs analytic {a:.3f} mm")
    elif name in ("upper_arm", "forearm"):
        a = analytic_tip_mm(name, mat)
        extra["analytic_mm"], extra["allow_mpa"] = a, mat.allow_xy_mpa
        if r["max_disp_mm"] > LINK_DISP_FACTOR * a:
            fails.append(f"disp {r['max_disp_mm']:.3f} > {LINK_DISP_FACTOR} x {a:.3f} mm")
        if r["max_von_mises_mpa"] > mat.allow_xy_mpa:
            fails.append(f"stress {r['max_von_mises_mpa']:.2f} > {mat.allow_xy_mpa:.2f} MPa")
    elif name == "towers_turret":
        extra["allow_mpa"] = mat.allow_z_mpa
        if r["max_von_mises_mpa"] > mat.allow_z_mpa:
            fails.append(f"stress {r['max_von_mises_mpa']:.2f} > {mat.allow_z_mpa:.2f} MPa")
    elif name == "base_housing":
        t = tilt_deg(r)
        k = base_moment_nm(mat) / math.radians(t)
        extra.update(allow_mpa=mat.allow_z_mpa, tilt_deg=t, k_tilt_nm_rad=k)
        if t > sp.max_tilt_deg:
            fails.append(f"tilt {t:.4f} > {sp.max_tilt_deg} deg")
        if k < sp.base_tilt_k_nm_rad:
            fails.append(f"k_tilt {k:.0f} < {sp.base_tilt_k_nm_rad:.0f} N·m/rad")
        if r["max_von_mises_mpa"] > mat.allow_z_mpa:
            fails.append(f"stress {r['max_von_mises_mpa']:.2f} > {mat.allow_z_mpa:.2f} MPa")
    return extra, fails


def to_markdown(rows: list[dict]) -> str:
    head = ("| Trường hợp | Vật liệu | Nút lưới | Chuyển vị max (mm) | Giải tích (mm) | Von Mises max (MPa) "
            "| Cho phép (MPa) | Nghiêng đế (°) | k nghiêng (N·m/rad) | Kết quả |")
    lines = [head, "|" + "---|" * 10]

    def f(v, fmt):
        return "—" if v is None else format(v, fmt)
    for r in rows:
        lines.append(f"| {r['case']} | {r['material']} | {r['n_nodes']} | {r['max_disp_mm']:.3f} "
                     f"| {f(r.get('analytic_mm'), '.3f')} | {r['max_von_mises_mpa']:.2f} | {f(r.get('allow_mpa'), '.2f')} "
                     f"| {f(r.get('tilt_deg'), '.4f')} | {f(r.get('k_tilt_nm_rad'), '.0f')} "
                     f"| {'PASS' if not r['failures'] else 'FAIL'} |")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="FreeCAD/CalculiX validation of the printed structure")
    ap.add_argument("--material", default="all", help="ASA | PETG | all")
    ap.add_argument("--case", default="all", help=" | ".join(CASE_NAMES) + " | all")
    ap.add_argument("--root", default="build/fea")
    a = ap.parse_args(argv)
    mats = list(MATERIALS.values()) if a.material == "all" else [MATERIALS[a.material]]
    names = list(CASE_NAMES) if a.case == "all" else [a.case]
    rows = []
    for name in names:
        for mat in mats:
            if name == "beam_check" and a.material == "all" and mat.name != "PETG":
                continue
            r = run_case(case(name, mat), mat, Path(a.root))
            extra, fails = check(name, mat, r)
            rows.append({"case": name, "material": mat.name, **{k: r[k] for k in
                         ("n_nodes", "max_disp_mm", "max_von_mises_mpa", "probes")}, **extra, "failures": fails})
            print(f"{name}/{mat.name}: {'PASS' if not fails else 'FAIL ' + '; '.join(fails)}", file=sys.stderr)
    root = Path(a.root) if Path(a.root).is_absolute() else REPO / a.root
    (root / "summary.json").write_text(json.dumps(rows, indent=1))
    print(to_markdown(rows))
    return 1 if any(r["failures"] for r in rows) else 0


if __name__ == "__main__":
    raise SystemExit(main())
