"""Data for the three.js viewer (viewer/): geometry, limits, board variants, camera options and reference samples
that viewer/fk_check.mjs compares against the JS port of the kinematics (stdlib).

    write_viewer_json(out_dir) -> out_dir/{bundle.json, report.json, camera_report.json}
"""
from __future__ import annotations

import json
from dataclasses import asdict, replace
from pathlib import Path

from .board import all_targets, baseplate_size
from .camera import camera_options, camera_report, camera_world_pose, capture_joints
from .gripper import preopen_mm
from .kinematics import PARK_TCP, Joints, Unreachable, fk, ik, park
from .linkage import GROUPS, group_transforms
from .params import ArmGeometry, BoardParams, Drive, GripperParams, JointLimits, MassModel, StructureParams
from .report import to_json, worst_table

SQUARE_SIZES = (50.0, 57.0)
SIDES = ("w", "b")
FIXED_POSES = (Joints(0.0, 90.0, 0.0), Joints(90.0, 90.0, 0.0), Joints(30.0, 10.0, -23.0), Joints(-60.0, 105.0, -36.0))
IK_GRID_MM = ((-700.0, 700.0, 140.0), (-420.0, 840.0, 140.0), (-140.0, 560.0, 140.0))   # (lo, hi, step) x, y, z
IK_EXTRA = ((0.0, 30.0, 30.0), (0.0, 800.0, 30.0), (0.0, -300.0, 100.0))               # gamma, reach, yaw


def _flat(m) -> list[float]:
    return [v for row in m for v in row]


def _board(b: BoardParams) -> dict:
    return asdict(b) | {"z_travel_mm": b.z_travel_mm}


def _cameras(board: BoardParams, geo: ArmGeometry, limits: JointLimits) -> list[dict]:
    return [{"key": o.key, "label_vi": o.label_vi, "mount": o.mount, "spec": asdict(o.spec),
             "eye_local": list(o.eye_local), "look_local": list(o.look_local), "up_local": list(o.up_local),
             "hardware": [[list(p0), list(p1), r] for p0, p1, r in o.hardware],
             "capture_joints": list(asdict(capture_joints(o, board, geo, limits)).values())}
            for o in camera_options(board, geo, limits)]


def _pose_sample(j: Joints, geo: ArmGeometry, opts) -> dict:
    return {"joints": [j.yaw, j.alpha, j.beta], "tcp": list(fk(j, geo)),
            "groups": {g: _flat(m) for g, m in group_transforms(j, geo).items()},
            "cams": {o.key: [list(v) for v in camera_world_pose(o, j, geo)] for o in opts}}


def _ik_sample(p, geo: ArmGeometry, limits: JointLimits) -> dict:
    try:
        j = ik(*p, geo=geo, limits=limits)
    except Unreachable as e:
        return {"target": list(p), "error": str(e).split()[0]}
    return {"target": list(p), "joints": [j.yaw, j.alpha, j.beta]}


def _range(lo: float, hi: float, step: float) -> list[float]:
    return [lo + k * step for k in range(int(round((hi - lo) / step)) + 1)]


def viewer_bundle(board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
                  limits: JointLimits = JointLimits(), drive: Drive = Drive(), gp: GripperParams = GripperParams(),
                  sp: StructureParams = StructureParams()) -> dict:
    variants = {}
    for s in SQUARE_SIZES:
        for side in SIDES:
            b = replace(board, square_mm=s, robot_side=side)
            variants[f"{s:g}{side}"] = {"board": _board(b), "baseplate": list(baseplate_size(b)),
                                        "squares": {n: list(xy) for n, xy in all_targets(b).items()}}
    cam_boards = {f"{s:g}": replace(board, square_mm=s) for s in SQUARE_SIZES}
    cameras = {k: _cameras(b, geo, limits) for k, b in cam_boards.items()}
    opts = camera_options(cam_boards["57"], geo, limits)
    b57 = cam_boards["57"]
    poses = [park(geo, limits), *FIXED_POSES]
    for x, y in all_targets(b57).values():
        poses += [ik(x, y, z, geo, limits) for z in (b57.z_grasp_mm, b57.z_travel_mm, b57.z_high_mm)]
    samples = [_pose_sample(j, geo, opts) for j in poses]
    targets = [(x, y, z) for v in ("57w", "50b") for x, y in variants[v]["squares"].values()
               for z in (board.z_grasp_mm, board.z_travel_mm, board.z_high_mm)]
    targets += [(x, y, z) for x in _range(*IK_GRID_MM[0]) for y in _range(*IK_GRID_MM[1])
                for z in _range(*IK_GRID_MM[2])] + list(IK_EXTRA)
    samples += [_ik_sample(p, geo, limits) for p in targets]
    pk = park(geo, limits)
    return {
        "geo": asdict(geo), "limits": asdict(limits), "drive": asdict(drive),
        "gripper": asdict(gp) | {"preopen_mm": preopen_mm(gp, board)},
        "groups": list(GROUPS), "park": [pk.yaw, pk.alpha, pk.beta], "park_tcp": list(PARK_TCP),
        "default_variant": f"{board.square_mm:g}{board.robot_side}",
        "variants": variants, "cameras": cameras, "samples": samples,
        "budgets": {"max_sag_mm": sp.max_sag_mm, "min_freq_hz": sp.min_freq_hz, "min_freq_lat_hz": sp.min_freq_lat_hz,
                    "motor_limit_nm": sp.motor_limit_nm,
                    "max_tilt_deg": sp.max_tilt_deg},
    }


def write_viewer_json(out_dir: Path, mm: MassModel = MassModel()) -> list[Path]:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    files = {"bundle.json": viewer_bundle(), "report.json": to_json(worst_table(mm=mm)),
             "camera_report.json": camera_report(mm)}
    paths = []
    for name, data in files.items():
        p = out_dir / name
        p.write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":")))
        paths.append(p)
    return paths
