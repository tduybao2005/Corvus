"""Static linear FEA of one job, run INSIDE freecad.cmd only (FreeCAD 26.3 snap: FEM + Gmsh + CalculiX).

launcher.py (written by robotarm.fea.run.write_job) puts this directory on sys.path and calls run(<job.json>).
Never import this module from the robotarm package: FreeCAD, Part and ObjectsFem exist only inside FreeCAD.

Spike that fixed the API (build/fea/spike, 100x10x10 PETG cantilever, 5 N: 1.4280 mm vs 1.4286 analytic):

    import FreeCAD as App, Part, ObjectsFem
    from femmesh.gmshtools import GmshTools
    from femtools import ccxtools
    doc = App.newDocument("spike")
    part = doc.addObject("Part::Feature", "Part"); part.Shape = Part.makeBox(100, 10, 10)
    line = doc.addObject("Part::Feature", "Dir"); line.Shape = Part.makeLine((0, 0, 0), (0, 0, -1))
    an = ObjectsFem.makeAnalysis(doc, "Analysis")
    solver = ObjectsFem.makeSolverCalculiXCcxTools(doc, "CCX")     # capital X in 26.x
    solver.AnalysisType = "static"; solver.GeometricalNonlinearity = False   # bool in 26.x
    mat = ObjectsFem.makeMaterialSolid(doc, "Mat"); m = dict(mat.Material)
    m.update({"YoungsModulus": "1400 MPa", "PoissonRatio": "0.35", "Density": "1270 kg/m^3"}); mat.Material = m
    fix = ObjectsFem.makeConstraintFixed(doc, "Fix"); fix.References = [(part, "Face1")]
    f = ObjectsFem.makeConstraintForce(doc, "Force"); f.References = [(part, "Face2")]
    f.Force = "5 N"                 # a bare float is mN (FreeCAD's internal force unit)
    f.Direction = (line, ["Edge1"]); f.Reversed = False             # force points from the edge start to its end
    mesh = ObjectsFem.makeMeshGmsh(doc, "Mesh"); mesh.Shape = part
    mesh.CharacteristicLengthMax = 3.0; mesh.ElementOrder = "2nd"
    mesh.HighOrderOptimize = "Optimization"   # untangles curved tet10 ("nonpositive jacobian" in ccx);
    # NOT SecondOrderLinear=True: midside nodes then sit off curved faces and every *CLOAD block on a cylinder is empty
    for o in (solver, mat, fix, f, mesh): an.addObject(o)
    doc.recompute(); GmshTools(mesh).create_mesh(); doc.recompute()
    fea = ccxtools.FemToolsCcx(an, solver); fea.update_objects()
    os.makedirs(wd, exist_ok=True); fea.setup_working_dir(wd)       # must exist, else a private /tmp dir is used
    fea.setup_ccx(); fea.check_prerequisites(); fea.write_inp_file()
    inpcheck.load_mismatches(open(fea.inp_file_name).read(), loads)  # [] or the dropped loads
    # rewrite the .inp with inpcheck.with_nodal_reactions (per-node RF in Mesh.dat); FreeCAD runs ccx with
    # OMP_NUM_THREADS = cpu count, CCX_NPROC_* in os.environ take precedence (run.SOLVER_THREADS = 1: multithreaded SPOOLES gave silently wrong stresses)
    ret = fea.ccx_run(); fea.load_results()                         # ret != 0: ccx failed, results are empty
    inpcheck.equilibrium_errors(inp_text, open("Mesh.dat").read())  # [] or the residuals of a corrupted solve
    res = [o for o in doc.Objects if o.TypeId == "Fem::FemResultObjectPython"][0]
    # res.DisplacementLengths (mm), res.vonMises (MPa), res.NodeNumbers, res.DisplacementVectors,
    # mesh.FemMesh.getNodesByFace(shape.Faces[i]) -> node ids on a face
"""
from __future__ import annotations

import json
import os
import time
import traceback

import facesel  # sibling modules, on sys.path via launcher.py
import inpcheck


def _face_desc(f) -> dict:
    s = f.Surface
    c = f.CenterOfMass
    mid = (c.x, c.y, c.z)
    kind = type(s).__name__
    if kind == "Cylinder":
        return {"type": "cylinder", "radius": s.Radius, "axis": tuple(s.Axis), "origin": tuple(s.Center), "mid": mid}
    if kind == "Plane":
        return {"type": "plane", "axis": tuple(s.Axis), "mid": mid}
    return {"type": kind.lower(), "mid": mid}


def _solve(job: dict) -> dict:
    import FreeCAD as App
    import ObjectsFem
    import Part
    from femmesh import meshtools
    from femmesh.gmshtools import GmshTools
    from femtools import ccxtools

    t0 = time.time()
    doc = App.newDocument("job")
    shape = Part.read(job["step"])
    part = doc.addObject("Part::Feature", "Part")
    part.Shape = shape
    descs = [_face_desc(f) for f in shape.Faces]

    def pick(sel: dict) -> list[int]:
        idx = [i for i, d in enumerate(descs) if facesel.matches(sel, d)]
        if not idx:
            raise RuntimeError(f"selector matched no face: {sel}")
        return idx

    def refs(idx: list[int]):
        return [(part, tuple(f"Face{i + 1}" for i in idx))]

    an = ObjectsFem.makeAnalysis(doc, "Analysis")
    solver = ObjectsFem.makeSolverCalculiXCcxTools(doc, "CCX")
    solver.AnalysisType = "static"
    solver.GeometricalNonlinearity = False
    an.addObject(solver)
    mat = ObjectsFem.makeMaterialSolid(doc, "Mat")
    m = dict(mat.Material)
    m.update({"Name": job["material"], "YoungsModulus": f"{job['E_mpa']} MPa", "PoissonRatio": str(job["poisson"]),
              "Density": f"{job['density_kg_m3']} kg/m^3"})
    mat.Material = m
    an.addObject(mat)

    matched = {"fixed": [], "loads": []}
    fixed_idx = sorted({i for sel in job["fixed"] for i in pick(sel)})
    matched["fixed"] = len(fixed_idx)
    fix = ObjectsFem.makeConstraintFixed(doc, "Fix")
    fix.References = refs(fixed_idx)
    an.addObject(fix)

    for k, ld in enumerate(job["loads"]):
        fx, fy, fz = ld["force_N"]
        mag = (fx * fx + fy * fy + fz * fz) ** 0.5
        if mag == 0:
            continue
        idx = pick(ld["selector"])
        matched["loads"].append(len(idx))
        line = doc.addObject("Part::Feature", f"Dir{k}")
        line.Shape = Part.makeLine((0, 0, 0), (fx / mag, fy / mag, fz / mag))
        force = ObjectsFem.makeConstraintForce(doc, f"Force{k}")
        force.References = refs(idx)
        force.Force = f"{mag} N"
        force.Direction = (line, ["Edge1"])
        force.Reversed = False
        an.addObject(force)

    mesh = ObjectsFem.makeMeshGmsh(doc, "Mesh")
    mesh.Shape = part
    mesh.CharacteristicLengthMax = float(job["mesh_mm"])
    mesh.ElementOrder = "2nd"
    mesh.HighOrderOptimize = job.get("high_order_optimize", "Optimization")
    an.addObject(mesh)
    doc.recompute()
    err = GmshTools(mesh).create_mesh()
    if err:
        raise RuntimeError(f"gmsh: {err}")
    doc.recompute()

    fea = ccxtools.FemToolsCcx(an, solver)
    fea.update_objects()
    os.makedirs(job["ccx_dir"], exist_ok=True)
    fea.setup_working_dir(job["ccx_dir"])
    fea.setup_ccx()
    msg = fea.check_prerequisites()
    if msg:
        raise RuntimeError(f"ccx prerequisites: {msg}")
    fea.write_inp_file()
    with open(fea.inp_file_name) as fh:
        inp_text = fh.read()
    bad = inpcheck.load_mismatches(inp_text, job["loads"])
    if bad:
        raise RuntimeError("loads not written to the CalculiX input: " + "; ".join(bad))
    inp_text = inpcheck.with_nodal_reactions(inp_text)
    with open(fea.inp_file_name, "w") as fh:
        fh.write(inp_text)
    for var in ("CCX_NPROC_EQUATION_SOLVER", "CCX_NPROC_STIFFNESS", "CCX_NPROC_RESULTS"):
        os.environ[var] = str(job["solver_threads"])
    ret = fea.ccx_run()
    if ret:
        raise RuntimeError(f"CalculiX exit {ret}; see {job['ccx_dir']}")
    with open(os.path.splitext(fea.inp_file_name)[0] + ".dat") as fh:
        bad = inpcheck.equilibrium_errors(inp_text, fh.read())
    if bad:
        raise RuntimeError("CalculiX result out of equilibrium (rerun the case): " + "; ".join(bad))
    fea.load_results()
    res = [o for o in doc.Objects if o.TypeId == "Fem::FemResultObjectPython"]
    if not res:
        raise RuntimeError("CalculiX produced no result object")
    r = res[0]

    fm = mesh.FemMesh
    row = {n: k for k, n in enumerate(r.NodeNumbers)}
    probes = {}
    for name, sel in job["probes"].items():
        # same node lookup the CalculiX writer uses for constraints (global placement of the referenced faces)
        nodes = set(meshtools.get_femnodes_by_refshape(fm, refs(pick(sel))[0]))
        vs = [r.DisplacementVectors[row[n]] for n in nodes if n in row]
        if not vs:
            raise RuntimeError(f"probe {name!r}: no mesh nodes on its faces (lookup {len(nodes)} nodes, "
                               f"result ids {min(row)}..{max(row)}, faces {pick(sel)})")
        probes[name] = [sum(v.x for v in vs) / len(vs), sum(v.y for v in vs) / len(vs), sum(v.z for v in vs) / len(vs)]
    k_vm = max(range(len(r.vonMises)), key=r.vonMises.__getitem__)
    at = fm.getNodeById(r.NodeNumbers[k_vm])
    return {"max_disp_mm": max(r.DisplacementLengths), "max_von_mises_mpa": max(r.vonMises),
            "max_von_mises_at": [at.x, at.y, at.z], "n_nodes": len(r.NodeNumbers), "probes": probes,
            "matched": matched, "elapsed_s": time.time() - t0}


def run(job_path: str) -> None:
    with open(job_path) as fh:
        job = json.load(fh)
    try:
        out = _solve(job)
    except Exception:
        out = {"error": traceback.format_exc()}
    with open(job["result"], "w") as fh:
        json.dump(out, fh, indent=1)
