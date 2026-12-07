"""Budget report: worst-case structural numbers for ASA/PETG on 50/57 mm boards.

    python -m robotarm.report --markdown [--mass-json hardware/mass.json] [--json out.json]
"""
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

from .params import ASA, PETG, BoardParams, MassModel
from .structure import Worst, analyze_all

SQUARES = (50.0, 57.0)
HEADER = ("| Vật liệu | Ô (mm) | Võng (mm) | f đứng (Hz) | f ngang (Hz) | Mô-men motor (N·m) "
          "| Ứng suất (MPa) | Cho phép (MPa) | Nghiêng đế (°) | Kết quả |")


def worst_table(mm: MassModel = MassModel(), extra_tool_kg: float = 0.0) -> list[Worst]:
    return [analyze_all(mat, BoardParams(square_mm=s, robot_side="w"), mm=mm, extra_tool_kg=extra_tool_kg)
            for mat in (ASA, PETG) for s in SQUARES]


def to_markdown(rows: list[Worst]) -> str:
    lines = [HEADER, "|" + "---|" * 10]
    for w in rows:
        verdict = "PASS" if not w.failures() else "FAIL"
        lines.append(f"| {w.material} | {w.square_mm:g} | {w.sag_mm:.2f} | {w.f_vert_hz:.2f} | {w.f_lat_hz:.2f} "
                     f"| {w.motor_nm:.2f} | {w.stress_mpa:.2f} | {w.allowable_mpa:.2f} | {w.tilt_deg:.3f} "
                     f"| {verdict} |")
    return "\n".join(lines) + "\n"


def to_json(rows: list[Worst]) -> dict:
    out = []
    for w in rows:
        d = asdict(w)
        d.pop("sp")
        d["failures"] = w.failures()
        out.append(d)
    return {"rows": out, "pass": all(not r["failures"] for r in out)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m robotarm.report", description=__doc__)
    ap.add_argument("--markdown", action="store_true", help="print the markdown table")
    ap.add_argument("--json", type=Path, help="write the JSON report to PATH")
    ap.add_argument("--mass-json", type=Path, help="MassModel fields as JSON (e.g. hardware/mass.json)")
    args = ap.parse_args(argv)
    mm = MassModel(**json.loads(args.mass_json.read_text())) if args.mass_json else MassModel()
    rows = worst_table(mm)
    if args.json:
        args.json.write_text(json.dumps(to_json(rows), indent=2, ensure_ascii=False))
    if args.markdown or not args.json:
        sys.stdout.write(to_markdown(rows))
    return 0 if all(not w.failures() for w in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
