"""Sum the *CLOAD node loads that FreeCAD wrote into a CalculiX input file, per force constraint.

Stdlib only: freecad_job imports it top-level inside freecad.cmd (like facesel), the tests import it from robotarm.

FreeCAD writes one block per ConstraintForce:

    ** Force1
    *CLOAD
    ** node loads on shape: Part:Face7
    12,3,-1.5            node, dof (1=x 2=y 3=z), value in N

A block whose faces the writer could not mesh-match stays empty, which silently drops the load.
"""
from __future__ import annotations

REL_TOL = 0.01     # meshed area of a small curved face is ~0.2 % short of the CAD area (r 4 mm bore, 4 mm mesh);
                   # a dropped block (100 %) or a dropped face (tens of %) is far outside this


def cload_totals(text: str) -> dict[str, tuple[float, float, float]]:
    """{"ForceK": (Fx, Fy, Fz)} summed over each *CLOAD block (empty block -> zeros)."""
    totals: dict[str, list[float]] = {}
    name, block = "", None
    for raw in text.splitlines():
        line = raw.strip()
        if not line:
            continue
        if line.startswith("**"):
            if line.startswith("** node loads"):
                continue
            block = None
            name = line[2:].strip()
        elif line.startswith("*"):
            block = totals.setdefault(name, [0.0, 0.0, 0.0]) if line.upper().startswith("*CLOAD") else None
        elif block is not None:
            node, dof, value = line.split(",")[:3]
            block[int(dof) - 1] += float(value)
    return {k: (v[0], v[1], v[2]) for k, v in totals.items()}


def load_mismatches(text: str, loads: list[dict], rel_tol: float = REL_TOL) -> list[str]:
    """Loads (job.json order, block "ForceK" for loads[K]) whose written total differs from force_N."""
    got = cload_totals(text)
    bad = []
    for k, ld in enumerate(loads):
        want = ld["force_N"]
        mag = sum(c * c for c in want) ** 0.5
        if mag == 0:
            continue
        have = got.get(f"Force{k}", (0.0, 0.0, 0.0))
        err = sum((h - w) ** 2 for h, w in zip(have, want)) ** 0.5
        if err > rel_tol * mag:
            bad.append(f"Force{k}: wrote {tuple(round(h, 4) for h in have)} N, wanted {tuple(want)} N")
    return bad


# --- equilibrium of the solved model -------------------------------------------------------------------------------
# A correct linear solve balances the written loads to ~1e-9; one solve with several parallel 12-thread CalculiX jobs
# returned 3.4 N of reaction for a 5 N load (a rerun of the same input was exact), so every result is checked.
EQ_REL_TOL = 1e-4


def _data_lines(text: str, header) -> list[list[str]]:
    """Comma-separated data lines under the first keyword line for which header(upper-cased, no spaces) is true."""
    out, on = [], False
    for raw in text.splitlines():
        line = raw.strip()
        if line.startswith("*"):
            if on and not line.startswith("**"):
                break
            on = on or header(line.upper().replace(" ", ""))
            continue
        if on and line:
            out.append([t for t in line.split(",") if t.strip()])
    return out


def node_coords(inp_text: str) -> dict[int, tuple[float, float, float]]:
    return {int(p[0]): (float(p[1]), float(p[2]), float(p[3]))
            for p in _data_lines(inp_text, lambda h: h.startswith("*NODE,"))}


def _cload_nodal(inp_text: str) -> list[tuple[int, int, float]]:
    out, on = [], False
    for raw in inp_text.splitlines():
        line = raw.strip()
        if line.startswith("**") or not line:
            continue
        if line.startswith("*"):
            on = line.upper().startswith("*CLOAD")
        elif on:
            node, dof, value = line.split(",")[:3]
            out.append((int(node), int(dof), float(value)))
    return out


def nodal_reactions(dat_text: str) -> dict[int, tuple[float, float, float]]:
    """Per-node reaction forces of the last ' forces (fx,fy,fz) for set ...' block (*NODE PRINT ... TOTALS=YES)."""
    out: dict[int, tuple[float, float, float]] = {}
    on = False
    for raw in dat_text.splitlines():
        if raw.lstrip().startswith("forces (fx,fy,fz) for set"):
            on, out = True, {}
            continue
        if not on:
            continue
        p = raw.split()
        if not p:
            continue
        if len(p) == 4 and p[0].isdigit():
            out[int(p[0])] = (float(p[1]), float(p[2]), float(p[3]))
        else:
            on = False
    return out


def with_nodal_reactions(inp_text: str) -> str:
    """Ask CalculiX for per-node reactions (FreeCAD writes totals only)."""
    return "\n".join(ln.replace("TOTALS=ONLY", "TOTALS=YES") if ln.upper().startswith("*NODE PRINT") else ln
                     for ln in inp_text.split("\n"))


def _cross(a, b):
    return a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]


def equilibrium_errors(inp_text: str, dat_text: str, rel_tol: float = EQ_REL_TOL) -> list[str]:
    """Force and moment balance of the written loads against the reactions; [] when the solve is in equilibrium.

    Force residual is compared with sum |nodal load|, moment residual with that times the model's bounding-box
    diagonal (moments about the box centre), so a pure couple (zero net load) is still checked."""
    xyz = node_coords(inp_text)
    react = nodal_reactions(dat_text)
    if not react:
        return ["no nodal reactions in the CalculiX .dat"]
    lo = [min(v[k] for v in xyz.values()) for k in range(3)]
    hi = [max(v[k] for v in xyz.values()) for k in range(3)]
    c = [(a + b) / 2 for a, b in zip(lo, hi)]
    diag = sum((b - a) ** 2 for a, b in zip(lo, hi)) ** 0.5
    loads: dict[int, list[float]] = {}
    for node, dof, value in _cload_nodal(inp_text):
        loads.setdefault(node, [0.0, 0.0, 0.0])[dof - 1] += value
    f_sum, m_sum, scale = [0.0] * 3, [0.0] * 3, 0.0
    for forces, is_load in ((loads, True), (react, False)):
        for node, f in forces.items():
            r = [xyz[node][k] - c[k] for k in range(3)]
            m = _cross(r, f)
            for k in range(3):
                f_sum[k] += f[k]
                m_sum[k] += m[k]
            if is_load:
                scale += sum(v * v for v in f) ** 0.5
    errs = []
    f_res, m_res = sum(v * v for v in f_sum) ** 0.5, sum(v * v for v in m_sum) ** 0.5
    if f_res > rel_tol * scale:
        errs.append(f"force residual {f_res:.4g} N > {rel_tol:g} x {scale:.4g} N")
    if m_res > rel_tol * scale * diag:
        errs.append(f"moment residual {m_res:.4g} N·mm > {rel_tol:g} x {scale * diag:.4g} N·mm")
    return errs
