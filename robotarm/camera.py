"""Camera placement options for board recognition (stdlib).

Four options are compared: A_stand (free-standing stand over the board), B_turret (column on the turret deck,
turns with yaw), C_wrist / C_wrist_webcam (on the level wrist). For each: pinhole projection of every target,
coverage, pixels per square, obliqueness (king shadow), occlusion by the arm at the capture pose, the minimum
clearance between the camera hardware and the moving arm over a joint-space sweep, and the structural cost of
mass added to the tool.

Frames: "world" (base axis, z up, +y into the board); "turret" = group_transforms()["turret"] (turns with yaw);
"wrist" = group_transforms()["wrist"] (origin W, +Y forward along r, X the joint axis, always level).
The moving arm is enveloped by capsules (segment + radius); tests/arm/cad/test_camera_envelope.py checks that,
at several poses, every CAD part of the moving groups lies inside their union. Pulleys and their endstop flags turn about S and stay in
their own disc, so they are not part of the moving envelope.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from functools import lru_cache

from .board import FILES, all_targets, graveyard_slots, square_xy
from .gripper import preopen_mm
from .kinematics import Joints, Unreachable, gamma, ik, limit_margin, park
from .layout import arm_planes, base_levels
from .linkage import group_transforms
from .params import ASA, PETG, ArmGeometry, BoardParams, GripperParams, JointLimits, MassModel, StructureParams
from .specs import BOARD_CAM_1080P, WEBCAM_1080P, CameraSpec
from .structure import analyze_all

Vec = tuple[float, float, float]
Capsule = tuple[Vec, Vec, float]

MIN_CLEARANCE_MM = 30.0
SCAN_MARGIN_DEG = 5.0
SCAN_STEP_MM = 5.0
SWEEP_STEP_DEG = (20.0, 10.0, 10.0)      # yaw, alpha, beta
MOVE_STEP_MM = 10.0                       # a mount closer than MIN_CLEARANCE moves this much away, per try

# A: free-standing stand, column behind the far edge, boom over the play area
STAND_REACH_MARGIN_MM = 50.0              # column >= L2 + L3 + e + this
STAND_EDGE_MARGIN_MM = 40.0               # column >= far board edge + this
STAND_MAX_Y_MM = 1000.0
STAND_CAM_Z_MM = 850.0
COLUMN_R_MM = 15.0                        # 2020 profile, half diagonal 14.1
# B: column on the turret deck, camera on top aimed at the play-area centre (yaw 0)
TURRET_COL_XY_MM = (-110.0, 60.0)
TURRET_COL_MAX_ABS_X_MM = 250.0
TURRET_CAM_Z_MM = 650.0
# C: on the wrist, looking straight down
WRIST_CAM_LOCAL_MM = (0.0, 110.0, 20.0)
WRIST_CAM_MAX_FWD_MM = 160.0
WRIST_BRACKET_FROM_MM = (0.0, 98.0, -36.0)   # bracket foot: front-top edge of the gripper housing (wrist_boxes)
WRIST_BRACKET_R_MM = 6.0

# Moving-arm envelope
LINK_BOSS_R_MM = 24.0                     # 608 hub boss round the link ends
LINK_SIDE_PAD_MM = 1.0                    # bearing flange past the link plane
HUB_R_MM = 24.0                           # axle stacks: elbow (link bosses, lever hub), crank boss + 608s at S
PIN_ARM_R_MM = 16.0                       # triangle / wrist cheek: hull of the 608 hub (r 16) and a pin boss
ROD_END_R_MM = 11.0                       # rod end round the 625
WRIST_CAPSULE_R_MAX_MM = 12.0
# Wrist-group boxes (lo, hi) in the wrist frame, from the CAD at the pre-open width (44 mm). Cheek x-extents follow
# arm_planes() (left cheek in the fixed plane, right cheek from the rod_elbow plane to the crank plane, as
# wrist_plate builds them); y/z and the gripper boxes are CAD extents. test_camera_envelope pins these against the CAD.
def wrist_boxes(pl: dict[str, tuple[float, float]] | None = None) -> tuple[tuple[str, Vec, Vec], ...]:
    pl = pl or arm_planes()
    xl0, xl1 = pl["fixed"]
    xr0, xr1 = pl["rod_elbow"][0], pl["crank"][0]
    return (
        ("wrist_cheek_left", (xl0, -16.0, -36.0), (xl1, 70.0, 42.2)),
        ("wrist_cheek_right", (xr0, -16.0, -36.0), (xr1, 70.0, 16.0)),
        ("wrist_bridge", (xl0, 0.0, -36.0), (xr1, 70.0, -30.0)),
        ("gripper_housing", (-43.0, 18.0, -63.0), (43.0, 102.0, -36.0)),
        ("servo", (-21.8, 70.9, -36.0), (10.8, 83.1, -13.5)),
    )


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(a):
    n = math.sqrt(_dot(a, a))
    return (a[0] / n, a[1] / n, a[2] / n)


def _apply(m, p) -> Vec:
    return tuple(m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3))


def _apply_dir(m, v) -> Vec:
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))


def _clamp01(x: float) -> float:
    return 0.0 if x < 0.0 else 1.0 if x > 1.0 else x


def seg_seg_dist(p1: Vec, q1: Vec, p2: Vec, q2: Vec) -> float:
    """Shortest distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = _sub(q1, p1), _sub(q2, p2), _sub(p1, p2)
    a, e, f = _dot(d1, d1), _dot(d2, d2), _dot(d2, r)
    eps = 1e-12
    if a <= eps and e <= eps:
        return math.sqrt(_dot(r, r))
    if a <= eps:
        s, t = 0.0, _clamp01(f / e)
    else:
        c = _dot(d1, r)
        if e <= eps:
            s, t = _clamp01(-c / a), 0.0
        else:
            b = _dot(d1, d2)
            den = a * e - b * b
            s = _clamp01((b * f - c * e) / den) if den > eps else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                s, t = _clamp01(-c / a), 0.0
            elif t > 1.0:
                s, t = _clamp01((b - c) / a), 1.0
    c1, c2 = _add(p1, _scale(d1, s)), _add(p2, _scale(d2, t))
    d = _sub(c1, c2)
    return math.sqrt(_dot(d, d))


def box_capsules(name: str, lo: Vec, hi: Vec, r_max: float = WRIST_CAPSULE_R_MAX_MM) -> list[tuple[str, Capsule]]:
    """Capsules that enclose an axis-aligned box: each runs the full length of the longest side, and the cross
    section is split into a grid of cells whose half-diagonal (= capsule radius) is at most r_max."""
    size = [hi[i] - lo[i] for i in range(3)]
    ax = max(range(3), key=lambda i: size[i])
    c1, c2 = [i for i in range(3) if i != ax]
    n1 = n2 = 1
    while math.hypot(size[c1] / n1 / 2, size[c2] / n2 / 2) > r_max:
        if size[c1] / n1 >= size[c2] / n2:
            n1 += 1
        else:
            n2 += 1
    out = []
    for i in range(n1):
        for k in range(n2):
            p0, p1 = [0.0] * 3, [0.0] * 3
            p0[ax], p1[ax] = lo[ax], hi[ax]
            p0[c1] = p1[c1] = lo[c1] + (i + 0.5) * size[c1] / n1
            p0[c2] = p1[c2] = lo[c2] + (k + 0.5) * size[c2] / n2
            out.append((f"{name}.{i * n2 + k}" if n1 * n2 > 1 else name,
                        (tuple(p0), tuple(p1), math.hypot(size[c1] / n1 / 2, size[c2] / n2 / 2))))
    return out


def _polar(deg: float, length: float) -> tuple[float, float]:
    return length * math.cos(math.radians(deg)), length * math.sin(math.radians(deg))


@lru_cache(maxsize=None)
def local_capsules(geo: ArmGeometry = ArmGeometry(), gp: GripperParams = GripperParams(),
                   sp: StructureParams = StructureParams()) -> tuple[tuple[str, str, Capsule], ...]:
    """(group, name, capsule in the group frame) for every moving part."""
    pl = arm_planes(sp=sp)

    def xc(plane: str) -> float:
        return (pl[plane][0] + pl[plane][1]) / 2

    def half(plane: str) -> float:
        return (pl[plane][1] - pl[plane][0]) / 2

    r_ua = math.hypot(max(sp.ua_depth_mm / 2, LINK_BOSS_R_MM), sp.ua_width_mm / 2 + LINK_SIDE_PAD_MM)
    r_fa = math.hypot(max(sp.fa_depth_mm / 2, LINK_BOSS_R_MM), sp.fa_width_mm / 2 + LINK_SIDE_PAD_MM)
    r_rod = math.hypot(ROD_END_R_MM, half("rod_elbow") + LINK_SIDE_PAD_MM / 2)
    x_lever = (pl["forearm"][1] + pl["crank"][1]) / 2
    # lever / crank plate: hull of the R24 hub and the R/C pin boss, widest at the hub
    r_lever = math.hypot(HUB_R_MM, (pl["crank"][1] - pl["forearm"][1]) / 2)
    q1, q2 = _polar(geo.u1_deg, geo.level_arm), _polar(geo.u2_deg, geo.level_arm)
    x_fixed = xc("fixed")
    r_pin = math.hypot(PIN_ARM_R_MM, half("fixed"))
    x_lo, x_hi = pl["upper_arm"][0] - LINK_SIDE_PAD_MM, pl["crank"][1]
    caps: list[tuple[str, str, Capsule]] = [
        ("upper_arm", "upper_arm", ((xc("upper_arm"), 0.0, 0.0), (xc("upper_arm"), geo.L2, 0.0), r_ua)),
        ("forearm", "forearm", ((xc("forearm"), 0.0, 0.0), (xc("forearm"), geo.L3, 0.0), r_fa)),
        ("forearm", "elbow_lever", ((x_lever, -geo.crank, 0.0), (x_lever, 0.0, 0.0), r_lever)),
        ("elbow_drive", "crank", ((x_lever, -geo.crank, 0.0), (x_lever, 0.0, 0.0), r_lever)),
        ("elbow_drive", "crank_boss", ((pl["level_rods"][0], 0.0, 0.0), (pl["elbow_pulley"][1], 0.0, 0.0), HUB_R_MM)),
        ("elbow_triangle", "elbow_hub", ((x_lo, 0.0, 0.0), (x_hi, 0.0, 0.0), HUB_R_MM)),
        ("elbow_triangle", "triangle_q1", ((x_fixed, 0.0, 0.0), (x_fixed, *q1), r_pin)),
        ("elbow_triangle", "triangle_q2", ((x_fixed, 0.0, 0.0), (x_fixed, *q2), r_pin)),
        ("elbow_triangle", "triangle_web", ((x_fixed, *q1), (x_fixed, *q2), r_pin)),
        ("wrist", "wrist_hub", ((pl["fixed"][0], 0.0, 0.0), (pl["crank"][0], 0.0, 0.0), PIN_ARM_R_MM)),
        ("wrist", "wrist_w2", ((x_fixed, 0.0, 0.0), (x_fixed, *q2), r_pin)),
    ]
    for group, x in (("rod_elbow", xc("rod_elbow")), ("rod_level1", xc("level_rods")),
                     ("rod_level2", xc("level_rods"))):
        caps.append((group, group, ((x, 0.0, 0.0), (x, geo.L2 if group != "rod_level2" else geo.L3, 0.0), r_rod)))
    for name, lo, hi in wrist_boxes(pl):
        caps += [("wrist", n, c) for n, c in box_capsules(name, lo, hi)]
    # fingers + pads at the pre-open width, TCP = pad centre
    tcp_y, tcp_z = geo.tool_fwd, -geo.tool_drop
    x_in = preopen_mm(gp) / 2
    z0 = tcp_z - gp.pad_h_mm / 2
    for side, s in (("finger_left", -1.0), ("finger_right", 1.0)):
        lo = (min(s * x_in, s * (x_in + gp.finger_t_mm)), tcp_y - gp.finger_w_mm / 2, z0)
        hi = (max(s * x_in, s * (x_in + gp.finger_t_mm)), tcp_y + gp.finger_w_mm / 2, z0 + gp.finger_len_mm)
        caps += [("wrist", n, c) for n, c in box_capsules(side, lo, hi)]
    return tuple(caps)


@lru_cache(maxsize=None)
def _world_capsules(j: Joints, geo: ArmGeometry, gp: GripperParams) -> tuple[tuple[str, Capsule], ...]:
    tf = group_transforms(j, geo)
    return tuple((name, (_apply(tf[g], p0), _apply(tf[g], p1), r)) for g, name, (p0, p1, r) in local_capsules(geo, gp))


def arm_capsules(j: Joints, geo: ArmGeometry = ArmGeometry(), gp: GripperParams = GripperParams()
                 ) -> list[tuple[str, Capsule]]:
    """Moving-arm envelope in world coordinates at pose j (cached per pose: the sweeps share poses)."""
    return list(_world_capsules(j, geo, gp))


@dataclass(frozen=True)
class CameraOption:
    key: str
    label_vi: str
    spec: CameraSpec
    mount: str                                   # "world" | "turret" | "wrist"
    eye_local: Vec
    look_local: Vec                              # a point the camera looks at, mount frame
    up_local: Vec                                # image-up direction, mount frame
    hardware: tuple[Capsule, ...]                # column / boom / bracket / camera body, mount frame


def _cam_body(spec: CameraSpec, eye: Vec, fwd: Vec, up: Vec) -> Capsule:
    """Camera body behind the lens: along the image x axis, radius over depth x height."""
    w, d, h = spec.body_mm
    right = _unit(_cross(fwd, up))
    c = _sub(eye, _scale(fwd, d / 2))
    return (_sub(c, _scale(right, w / 2)), _add(c, _scale(right, w / 2)), math.hypot(d / 2, h / 2))


def play_centre_y(board: BoardParams = BoardParams()) -> float:
    return board.near_edge_mm + 4 * board.square_mm


def _stand(y_col: float, board: BoardParams) -> CameraOption:
    spec = WEBCAM_1080P
    yc = play_centre_y(board)
    eye, look, up = (0.0, yc, STAND_CAM_Z_MM), (0.0, yc, 0.0), (0.0, 1.0, 0.0)
    z_boom = STAND_CAM_Z_MM + spec.body_mm[1] + COLUMN_R_MM
    hw = ((( 0.0, y_col, -board.board_thickness_mm), (0.0, y_col, z_boom), COLUMN_R_MM),
          ((0.0, y_col, z_boom), (0.0, yc, z_boom), COLUMN_R_MM),
          _cam_body(spec, eye, (0.0, 0.0, -1.0), up))
    return CameraOption("A_stand", "Giá đứng rời trên bàn cờ", spec, "world", eye, look, up, hw)


def _turret(x_col: float, board: BoardParams) -> CameraOption:
    spec = WEBCAM_1080P
    y_col = TURRET_COL_XY_MM[1]
    eye, look, up = (x_col, y_col, TURRET_CAM_Z_MM), (0.0, play_centre_y(board), 0.0), (0.0, 0.0, 1.0)
    fwd = _unit(_sub(look, eye))
    up_img = _unit(_cross(_cross(fwd, up), fwd))
    hw = (((x_col, y_col, base_levels().deck_top_z), (x_col, y_col, TURRET_CAM_Z_MM), COLUMN_R_MM),
          _cam_body(spec, eye, fwd, up_img))
    return CameraOption("B_turret", "Cột trên mâm xoay", spec, "turret", eye, look, up, hw)


def wrist_option(key: str, spec: CameraSpec, fwd_mm: float) -> CameraOption:
    """Wrist camera fwd_mm ahead of W (wrist frame), looking straight down."""
    x, _, z = WRIST_CAM_LOCAL_MM
    eye, look, up = (x, fwd_mm, z), (x, fwd_mm, z - 1.0), (0.0, 1.0, 0.0)
    body = _cam_body(spec, eye, (0.0, 0.0, -1.0), up)
    bracket = (WRIST_BRACKET_FROM_MM, (x, fwd_mm, z + spec.body_mm[1] / 2), WRIST_BRACKET_R_MM)
    label = "Bo camera trên cổ tay" if spec is BOARD_CAM_1080P else "Webcam trên cổ tay"
    return CameraOption(key, label, spec, "wrist", eye, look, up, (bracket, body))


def _grid(lo: float, hi: float, step: float) -> list[float]:
    out, v = [], lo
    while v < hi - 1e-9:
        out.append(v)
        v += step
    return out + [hi]


@lru_cache(maxsize=None)
def sweep_poses(mount: str, limits: JointLimits = JointLimits()) -> tuple[Joints, ...]:
    """Joint grid (yaw only for a world-fixed mount: the others turn with the arm), valid gamma only."""
    sy, sa, sb = SWEEP_STEP_DEG
    yaws = _grid(*limits.yaw, sy) if mount == "world" else [0.0]
    return tuple(Joints(y, a, b) for y in yaws for a in _grid(*limits.alpha, sa) for b in _grid(*limits.beta, sb)
                 if limits.gamma[0] <= gamma(Joints(y, a, b)) <= limits.gamma[1])


def _mount_matrix(mount: str, j: Joints, geo: ArmGeometry):
    if mount == "world":
        return ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    return group_transforms(j, geo)[mount]


def hardware_clearance(opt: CameraOption, board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
                       limits: JointLimits = JointLimits()) -> float:
    return _hardware_clearance(opt, board, geo, limits)


@lru_cache(maxsize=None)
def _hardware_clearance(opt: CameraOption, board: BoardParams, geo: ArmGeometry, limits: JointLimits) -> float:
    """Minimum surface distance between the camera hardware and the moving arm over the sweep. A wrist camera is
    checked against everything but its own wrist group, and also against a king under the grasping gripper."""
    skip = {n for g, n, _ in local_capsules(geo) if g == "wrist"} if opt.mount == "wrist" else set()
    best = math.inf
    for j in sweep_poses(opt.mount, limits):
        m = _mount_matrix(opt.mount, j, geo)
        hw = [(_apply(m, p0), _apply(m, p1), r) for p0, p1, r in opt.hardware]
        for name, (a0, a1, ra) in _world_capsules(j, geo, GripperParams()):
            if name in skip:
                continue
            for h0, h1, rh in hw:
                best = min(best, seg_seg_dist(a0, a1, h0, h1) - ra - rh)
    if opt.mount == "wrist":
        w_z = board.z_grasp_mm + geo.tool_drop          # the wrist is level: same for every grasp target
        lowest = min(min(p0[2], p1[2]) - r for p0, p1, r in opt.hardware)
        best = min(best, w_z + lowest - board.king_height_mm)
    return best


def camera_options(board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
                   limits: JointLimits = JointLimits()) -> tuple[CameraOption, ...]:
    return _camera_options(board, geo, limits)


@lru_cache(maxsize=None)
def _camera_options(board: BoardParams, geo: ArmGeometry, limits: JointLimits) -> tuple[CameraOption, ...]:
    """The four options; a mount closer than MIN_CLEARANCE_MM to the swept arm moves away in MOVE_STEP_MM steps
    (A: column back along +y, B: column out along -x, C: camera forward), up to its limit."""
    def first_clear(make, values):
        opt = None
        for v in values:
            opt = make(v)
            if hardware_clearance(opt, board, geo, limits) >= MIN_CLEARANCE_MM:
                break
        return opt

    far_edge = board.near_edge_mm + 8 * board.square_mm + board.border_mm
    y0 = max(geo.L2 + geo.L3 + geo.tool_fwd + STAND_REACH_MARGIN_MM, far_edge + STAND_EDGE_MARGIN_MM)
    a = first_clear(lambda y: _stand(y, board), _grid(y0, STAND_MAX_Y_MM, MOVE_STEP_MM))
    x0 = TURRET_COL_XY_MM[0]
    b = first_clear(lambda x: _turret(-x, board), _grid(-x0, TURRET_COL_MAX_ABS_X_MM, MOVE_STEP_MM))
    y_c = WRIST_CAM_LOCAL_MM[1]
    c = first_clear(lambda y: wrist_option("C_wrist", BOARD_CAM_1080P, y), _grid(y_c, WRIST_CAM_MAX_FWD_MM, MOVE_STEP_MM))
    cw = first_clear(lambda y: wrist_option("C_wrist_webcam", WEBCAM_1080P, y),
                     _grid(y_c, WRIST_CAM_MAX_FWD_MM, MOVE_STEP_MM))
    return (a, b, c, cw)


def scan_tcp(opt: CameraOption, board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
             limits: JointLimits = JointLimits()) -> Vec:
    """Wrist camera: TCP that puts the optical axis over the play-area centre, as high as the joints allow with
    SCAN_MARGIN_DEG left to every limit (searched down from full reach in SCAN_STEP_MM steps)."""
    ex, ey, ez = opt.eye_local
    r_tcp = play_centre_y(board) - ey + geo.tool_fwd
    top = geo.shoulder_z + geo.L2 + geo.L3 + ez
    z_eye = math.floor(top / SCAN_STEP_MM) * SCAN_STEP_MM
    while z_eye > 0.0:
        z_tcp = z_eye - ez - geo.tool_drop
        try:
            if limit_margin(ik(ex, r_tcp, z_tcp, geo, limits), limits) >= SCAN_MARGIN_DEG:
                return (ex, r_tcp, z_tcp)
        except Unreachable:
            pass
        z_eye -= SCAN_STEP_MM
    raise Unreachable("scan: no pose over the play-area centre")


def capture_joints(opt: CameraOption, board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
                   limits: JointLimits = JointLimits()) -> Joints:
    """A, B shoot with the arm parked; C shoots from the scan pose."""
    if opt.mount != "wrist":
        return park(geo, limits)
    return ik(*scan_tcp(opt, board, geo, limits), geo=geo, limits=limits)


def camera_world_pose(opt: CameraOption, j: Joints, geo: ArmGeometry = ArmGeometry()) -> tuple[Vec, Vec, Vec]:
    """(eye, forward, up), forward and up unit length."""
    m = _mount_matrix(opt.mount, j, geo)
    eye = _apply(m, opt.eye_local)
    return eye, _unit(_sub(_apply(m, opt.look_local), eye)), _unit(_apply_dir(m, opt.up_local))


def project(eye: Vec, forward: Vec, up: Vec, spec: CameraSpec, p: Vec) -> tuple[float, float] | None:
    """Pinhole projection to pixels (u right, v down, origin top-left); None behind the camera."""
    f = _unit(forward)
    r = _unit(_cross(f, up))
    u = _cross(r, f)
    d = _sub(p, eye)
    zc = _dot(d, f)
    if zc <= 1e-9:
        return None
    fx = spec.width_px / 2 / math.tan(math.radians(spec.hfov_deg / 2))
    fy = spec.height_px / 2 / math.tan(math.radians(spec.vfov_deg / 2))
    return spec.width_px / 2 + fx * _dot(d, r) / zc, spec.height_px / 2 - fy * _dot(d, u) / zc


@dataclass(frozen=True)
class CameraEval:
    key: str
    coverage_pct: float
    min_px_per_square: float
    max_oblique_deg: float
    king_shadow_ratio: float
    occluded: tuple[str, ...]
    min_clearance_mm: float
    added_arm_mass_kg: float
    structure_pass: bool
    calibration: str


CALIBRATION = {"world": "fixed", "turret": "per_yaw", "wrist": "per_pose_fk"}


def _target_cells(board: BoardParams) -> dict[str, tuple[float, float, float]]:
    """name -> (x, y, half side) of every square and graveyard slot."""
    cells = {f"{f}{r}": (*square_xy(f"{f}{r}", board), board.square_mm / 2) for f in FILES for r in range(1, 9)}
    cells.update({n: (x, y, board.grave_pitch_mm / 2) for n, x, y in graveyard_slots(board)})
    return cells


def occluded_targets(opt: CameraOption, board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
                     limits: JointLimits = JointLimits()) -> tuple[str, ...]:
    """Targets whose sight line from the eye to (x, y, z_grasp) passes through the arm at the capture pose."""
    j = capture_joints(opt, board, geo, limits)
    eye = camera_world_pose(opt, j, geo)[0]
    caps = arm_capsules(j, geo)
    return tuple(n for n, (x, y) in all_targets(board).items()
                 if any(seg_seg_dist(eye, (x, y, board.z_grasp_mm), p0, p1) < r for _, (p0, p1, r) in caps))


def wrist_clear_fwd(spec: CameraSpec, board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
                    limits: JointLimits = JointLimits()) -> float | None:
    """Smallest wrist-camera offset (MOVE_STEP_MM grid up to WRIST_CAM_MAX_FWD_MM) at which the gripper hides no
    target; None if even the longest bracket leaves some hidden."""
    for f in _grid(WRIST_CAM_LOCAL_MM[1], WRIST_CAM_MAX_FWD_MM, MOVE_STEP_MM):
        if not occluded_targets(wrist_option("C_wrist", spec, f), board, geo, limits):
            return f
    return None


def evaluate(opt: CameraOption, board: BoardParams = BoardParams(), geo: ArmGeometry = ArmGeometry(),
             limits: JointLimits = JointLimits(), mm: MassModel = MassModel()) -> CameraEval:
    return _evaluate(opt, board, geo, limits, mm)


@lru_cache(maxsize=None)
def _evaluate(opt: CameraOption, board: BoardParams, geo: ArmGeometry, limits: JointLimits,
              mm: MassModel) -> CameraEval:
    j = capture_joints(opt, board, geo, limits)
    eye, fwd, up = camera_world_pose(opt, j, geo)
    spec = opt.spec

    def in_frame(p) -> bool:
        uv = project(eye, fwd, up, spec, p)
        return uv is not None and 0.0 <= uv[0] <= spec.width_px and 0.0 <= uv[1] <= spec.height_px

    cells = _target_cells(board)
    seen = [n for n, (x, y, h) in cells.items()
            if all(in_frame((x + sx * h, y + sy * h, 0.0)) for sx in (-1, 1) for sy in (-1, 1))]
    squares = {n: c for n, c in cells.items() if not n.startswith("G")}
    px = []
    for n, (x, y, h) in squares.items():
        if n not in seen:
            continue
        a, b = project(eye, fwd, up, spec, (x - h, y, 0.0)), project(eye, fwd, up, spec, (x + h, y, 0.0))
        c, d = project(eye, fwd, up, spec, (x, y - h, 0.0)), project(eye, fwd, up, spec, (x, y + h, 0.0))
        px.append(min(math.dist(a, b), math.dist(c, d)))
    oblique = max(math.degrees(math.acos(_dot(_unit(_sub((x, y, 0.0), eye)), (0.0, 0.0, -1.0))))
                  for x, y, _ in squares.values())
    occluded = occluded_targets(opt, board, geo, limits)
    added = spec.mass_kg if opt.mount == "wrist" else 0.0
    ok = all(analyze_all(m, board, geo=geo, mm=mm, extra_tool_kg=added).failures() == [] for m in (ASA, PETG))
    return CameraEval(
        key=opt.key, coverage_pct=round(100.0 * len(seen) / len(cells), 6),
        min_px_per_square=min(px) if px else 0.0, max_oblique_deg=oblique,
        king_shadow_ratio=board.king_height_mm * math.tan(math.radians(oblique)) / board.square_mm,
        occluded=occluded, min_clearance_mm=hardware_clearance(opt, board, geo, limits),
        added_arm_mass_kg=added, structure_pass=ok, calibration=CALIBRATION[opt.mount])


def recommend(evals: list[CameraEval]) -> str:
    """Candidates see every target unoccluded, clear the arm by MIN_CLEARANCE_MM and keep every structural budget;
    among them a fixed calibration wins, then the most pixels per square. No candidate: highest coverage."""
    ok = [e for e in evals if e.coverage_pct == 100.0 and not e.occluded and e.min_clearance_mm >= MIN_CLEARANCE_MM
          and e.structure_pass]
    if ok:
        return min(ok, key=lambda e: (e.calibration != "fixed", -e.min_px_per_square)).key
    return max(evals, key=lambda e: e.coverage_pct).key


def camera_report(mm: MassModel = MassModel()) -> dict:
    """{"by_square_mm": {"50": [CameraEval as dict, ...], "57": [...]}, "recommended": key (S = 57),
    "c_wrist_clear_fwd_mm": {"50": mm | None, "57": ...}, "options"}."""
    by = {}
    for s in (50.0, 57.0):
        b = BoardParams(square_mm=s)
        by[f"{s:g}"] = [evaluate(o, b, mm=mm) for o in camera_options(b)]
    opts = camera_options()
    return {
        "by_square_mm": {k: [asdict(e) | {"occluded": list(e.occluded)} for e in v] for k, v in by.items()},
        "recommended": recommend(by["57"]),
        "c_wrist_clear_fwd_mm": {f"{s:g}": wrist_clear_fwd(BOARD_CAM_1080P, BoardParams(square_mm=s)) for s in (50.0, 57.0)},
        "options": [{"key": o.key, "label_vi": o.label_vi, "camera": o.spec.name, "mount": o.mount,
                     "eye_local": list(o.eye_local)} for o in opts],
    }


OPTION_LETTERS = ("A", "B", "C", "C′")
CALIBRATION_VI = {"fixed": "một lần", "per_yaw": "theo góc yaw", "per_pose_fk": "theo tư thế (FK)"}


def camera_markdown(report: dict) -> str:
    """docs/ARM.md camera block: one row per option and square size (57 first), then the recommendation and the
    wrist-camera offset that clears the gripper from every target."""
    labels = {o["key"]: f"{OPTION_LETTERS[i]} · {o['label_vi']}" for i, o in enumerate(report["options"])}
    cams = {o["key"]: o["camera"] for o in report["options"]}
    lines = ["| Ô (mm) | Phương án | Camera | Thấy đủ (%) | px/ô nhỏ nhất | Xiên lớn nhất (°) | Bóng vua (ô) "
             "| Vị trí bị tay che | Khe hở với tay (mm) | Thêm lên tay (kg) | Kết cấu ASA + PETG | Hiệu chuẩn |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for s in ("57", "50"):
        for e in report["by_square_mm"][s]:
            lines.append(f"| {s} | {labels[e['key']]} | {cams[e['key']]} | {e['coverage_pct']:.1f} "
                         f"| {e['min_px_per_square']:.1f} | {e['max_oblique_deg']:.1f} | {e['king_shadow_ratio']:.2f} "
                         f"| {len(e['occluded']) or 'không'} | {e['min_clearance_mm']:.1f} | {e['added_arm_mass_kg']:.3f} "
                         f"| {'Đạt' if e['structure_pass'] else 'Trượt'} | {CALIBRATION_VI[e['calibration']]} |")
    fwd = report["c_wrist_clear_fwd_mm"]
    c_now = next(o["eye_local"][1] for o in report["options"] if o["key"] == "C_wrist")
    clear = ", ".join(f"ô {s}: {'không đạt tới ' + f'{WRIST_CAM_MAX_FWD_MM:g}' if v is None else f'{v:g}'} mm"
                      for s, v in fwd.items())
    lines += ["", f"**Khuyến nghị (ô 57): {labels[report['recommended']]}**", "",
              f"Camera cổ tay hết bị đầu gắp che khi đưa ra trước cổ tay ({clear}); hiện đặt ở {c_now:g} mm."]
    return "\n".join(lines)
