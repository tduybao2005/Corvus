"""Analytic stiffness / strength / vibration model of the arm (conservative, stdlib only).

Lengths in mm unless a name says otherwise; joint stiffness in N·m/rad (x1000 -> N·mm/rad).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .board import all_targets
from .kinematics import Joints, ik, tcp_rz
from .linkage import linkage_points
from .params import ArmGeometry, BoardParams, Drive, MassModel, Material, StructureParams, gt2_pd

G = 9.81


def box_I(depth_mm: float, width_mm: float, wall_mm: float) -> float:
    """Second moment of area of a hollow rectangle; depth is along the load direction (mm^4)."""
    d, w, t = depth_mm, width_mm, wall_mm
    return (w * d ** 3 - (w - 2 * t) * (d - 2 * t) ** 3) / 12.0


def box_J(depth_mm: float, width_mm: float, wall_mm: float) -> float:
    """Torsion constant of a thin-walled closed box (Bredt): 4 A_m^2 t / s_m on the wall mid-line (mm^4)."""
    h, w, t = depth_mm - wall_mm, width_mm - wall_mm, wall_mm
    return 4 * (h * w) ** 2 * t / (2 * (h + w))


def link_lateral_compliance(root: tuple[float, float], angle_deg: float, L_mm: float, tcp: tuple[float, float],
                            E_mpa: float, I_lat_mm4: float, G_mpa: float, J_mm4: float) -> float:
    """TCP deflection per newton (mm/N) of a lateral (out-of-plane) force, from one link running from root at
    angle_deg in the (r, z) arm plane: bending with the lever measured along the link to the TCP, plus torsion
    by the TCP's offset from the link axis (unit-load method, closed form)."""
    u = (math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg)))
    d = (tcp[0] - root[0], tcp[1] - root[1])
    a = d[0] * u[0] + d[1] * u[1]            # lever at the root, shrinking along the link
    off = -d[0] * u[1] + d[1] * u[0]         # constant offset of the TCP from the link axis
    return (a ** 3 - (a - L_mm) ** 3) / 3 / (E_mpa * I_lat_mm4) + off ** 2 * L_mm / (G_mpa * J_mm4)


def cantilever_tip(F_N: float, q_N_per_mm: float, L_mm: float, E_mpa: float, I_mm4: float) -> float:
    """Tip deflection (mm) of a cantilever with tip load F and uniform load q."""
    return F_N * L_mm ** 3 / (3 * E_mpa * I_mm4) + q_N_per_mm * L_mm ** 4 / (8 * E_mpa * I_mm4)


def k_belt(driven_teeth: int, span_mm: float, sp: StructureParams = StructureParams()) -> float:
    """Torsional stiffness at the driven pulley from both belt strands (N·m/rad)."""
    ea = sp.belt_EA_per_mm * sp.belt_width_mm
    r = gt2_pd(driven_teeth) / 2
    return 2 * ea / span_mm * r * r / 1000.0


def k_motor(ratio: float, sp: StructureParams = StructureParams(), drive: Drive = Drive()) -> float:
    """Holding stiffness of the stepper reflected to the joint (N·m/rad)."""
    step = 2 * math.pi / drive.full_steps_per_rev
    return sp.motor_hold_nm * (math.pi / 2) / step * ratio * ratio


_JOINT_DRIVE = {"yaw": ("ring_teeth", "cd_base_mm"), "alpha": ("arm_pulley_teeth", "cd_arm_mm"),
                "beta": ("arm_pulley_teeth", "cd_arm_mm")}


def k_joint(joint: str, sp: StructureParams = StructureParams(), drive: Drive = Drive()) -> float:
    teeth_attr, cd_attr = _JOINT_DRIVE[joint]
    kb = k_belt(getattr(drive, teeth_attr), getattr(drive, cd_attr), sp)
    km = k_motor(drive.ratio(joint), sp, drive)
    return 1.0 / (1.0 / kb + 1.0 / km)


@dataclass(frozen=True)
class Masses:
    ua: float
    fa: float
    tool: float
    rods: float
    piece: float
    extra: float

    @property
    def payload(self) -> float:
        """Everything carried at the wrist/TCP."""
        return self.tool + self.piece + self.extra

    def m_eff(self) -> float:
        return self.payload + (self.fa + self.rods) / 3 + self.ua / 3


def masses(mat: Material, mm: MassModel = MassModel(), sp: StructureParams = StructureParams(),
           piece_kg: float = 0.08, extra_tool_kg: float = 0.0) -> Masses:
    def printed(cm3: float) -> float:
        return mat.density_g_cm3 * cm3 * sp.fill / 1000.0

    return Masses(ua=printed(mm.ua_printed_cm3) + mm.ua_hardware_kg,
                  fa=printed(mm.fa_printed_cm3) + mm.fa_hardware_kg,
                  tool=printed(mm.tool_printed_cm3) + mm.tool_hardware_kg,
                  rods=mm.rods_kg, piece=piece_kg, extra=extra_tool_kg)


@dataclass(frozen=True)
class PoseResult:
    sag_mm: float
    f_vert_hz: float
    f_lat_hz: float
    motor_alpha_nm: float
    motor_beta_nm: float
    stress_ua_mpa: float
    stress_fa_mpa: float
    tilt_deg: float


def _freq(compliance_mm_per_N: float, m_kg: float) -> float:
    return math.sqrt(1000.0 / (compliance_mm_per_N * m_kg)) / (2 * math.pi)


def analyze_pose(j: Joints, mat: Material, *, board: BoardParams = BoardParams(),
                 geo: ArmGeometry = ArmGeometry(), sp: StructureParams = StructureParams(),
                 drive: Drive = Drive(), mm: MassModel = MassModel(), extra_tool_kg: float = 0.0) -> PoseResult:
    m = masses(mat, mm, sp, board.max_piece_mass_kg, extra_tool_kg)
    L2, L3, e = geo.L2, geo.L3, geo.tool_fwd
    ca, cb = abs(math.cos(math.radians(j.alpha))), abs(math.cos(math.radians(j.beta)))
    r_tcp = abs(tcp_rz(j, geo)[0])

    # gravity torques (N·m); the parallelogram decouples the two joints
    tau_e = G * (m.fa * L3 / 2 * cb + m.payload * (L3 * cb + e)) / 1000.0
    tau_s = G * (m.ua * L2 / 2 * ca + (m.fa + m.payload + m.rods) * L2 * ca) / 1000.0
    k_s, k_e, k_y = k_joint("alpha", sp, drive), k_joint("beta", sp, drive), k_joint("yaw", sp, drive)

    I_ua = box_I(sp.ua_depth_mm, sp.ua_width_mm, sp.wall_mm)
    I_fa = box_I(sp.fa_depth_mm, sp.fa_width_mm, sp.wall_mm)
    E = mat.E_xy_mpa
    d_ua = cantilever_tip(G * (m.fa + m.payload + m.rods), G * m.ua / L2, L2, E, I_ua)
    d_fa = cantilever_tip(G * m.payload, G * m.fa / L3, L3, E, I_fa)

    M_tilt = G * (m.ua * L2 / 2 * ca + (m.fa + m.rods) * (L2 * ca + L3 / 2 * cb) + m.payload * r_tcp) / 1000.0
    tilt = M_tilt / sp.base_tilt_k_nm_rad
    sag = tau_s / k_s * L2 * ca + tau_e / k_e * (L3 * cb + e) + d_ua + d_fa + tilt * r_tcp

    c_v = ((L2 * ca) ** 2 / (k_s * 1000) + (L3 * cb + e) ** 2 / (k_e * 1000)
           + L2 ** 3 / (3 * E * I_ua) + L3 ** 3 / (3 * E * I_fa) + r_tcp ** 2 / (sp.base_tilt_k_nm_rad * 1000))
    I_ua_lat = box_I(sp.ua_width_mm, sp.ua_depth_mm, sp.wall_mm)
    I_fa_lat = box_I(sp.fa_width_mm, sp.fa_depth_mm, sp.wall_mm)
    G_mod = E / (2 * (1 + mat.poisson))
    pts = linkage_points(j, geo)
    c_l = (r_tcp ** 2 / (k_y * 1000)
           + link_lateral_compliance(pts["S"], j.alpha, L2, pts["TCP"], E, I_ua_lat, G_mod,
                                     box_J(sp.ua_depth_mm, sp.ua_width_mm, sp.wall_mm))
           + link_lateral_compliance(pts["E"], j.beta, L3, pts["TCP"], E, I_fa_lat, G_mod,
                                     box_J(sp.fa_depth_mm, sp.fa_width_mm, sp.wall_mm)))

    ratio_a, ratio_b = drive.ratio("alpha"), drive.ratio("beta")
    return PoseResult(
        sag_mm=sag,
        f_vert_hz=_freq(c_v, m.m_eff()),
        f_lat_hz=_freq(c_l, m.m_eff()),
        motor_alpha_nm=tau_s * sp.dyn_torque / (ratio_a * sp.belt_eff),
        motor_beta_nm=tau_e * sp.dyn_torque / (ratio_b * sp.belt_eff),
        stress_ua_mpa=sp.dyn_stress * tau_s * 1000 * (sp.ua_depth_mm / 2) / I_ua,
        stress_fa_mpa=sp.dyn_stress * tau_e * 1000 * (sp.fa_depth_mm / 2) / I_fa,
        tilt_deg=math.degrees(tilt),
    )


@dataclass(frozen=True)
class Worst:
    material: str
    square_mm: float
    sag_mm: float
    f_vert_hz: float
    f_lat_hz: float
    motor_nm: float
    stress_mpa: float
    allowable_mpa: float
    tilt_deg: float
    sp: StructureParams = field(default_factory=StructureParams, compare=False)

    def failures(self) -> list[str]:
        sp, out = self.sp, []
        if self.sag_mm > sp.max_sag_mm:
            out.append(f"sag {self.sag_mm:.2f} > {sp.max_sag_mm:.2f} mm")
        if self.f_vert_hz < sp.min_freq_hz:
            out.append(f"f_vert {self.f_vert_hz:.2f} < {sp.min_freq_hz:.2f} Hz")
        if self.f_lat_hz < sp.min_freq_lat_hz:
            out.append(f"f_lat {self.f_lat_hz:.2f} < {sp.min_freq_lat_hz:.2f} Hz")
        if self.motor_nm > sp.motor_limit_nm:
            out.append(f"motor {self.motor_nm:.3f} > {sp.motor_limit_nm:.3f} N·m")
        if self.stress_mpa > self.allowable_mpa:
            out.append(f"stress {self.stress_mpa:.2f} > {self.allowable_mpa:.2f} MPa")
        if self.tilt_deg > sp.max_tilt_deg:
            out.append(f"tilt {self.tilt_deg:.3f} > {sp.max_tilt_deg:.3f} deg")
        return out


def analyze_all(mat: Material, board: BoardParams = BoardParams(), *, geo: ArmGeometry = ArmGeometry(),
                sp: StructureParams = StructureParams(), drive: Drive = Drive(), mm: MassModel = MassModel(),
                extra_tool_kg: float = 0.0) -> Worst:
    """Worst value of each quantity over every target at grasp, travel and high heights."""
    results = [analyze_pose(ik(x, y, z, geo), mat, board=board, geo=geo, sp=sp, drive=drive, mm=mm,
                            extra_tool_kg=extra_tool_kg)
               for x, y in all_targets(board).values()
               for z in (board.z_grasp_mm, board.z_travel_mm, board.z_high_mm)]
    return Worst(
        material=mat.name, square_mm=board.square_mm,
        sag_mm=max(r.sag_mm for r in results),
        f_vert_hz=min(r.f_vert_hz for r in results),
        f_lat_hz=min(r.f_lat_hz for r in results),
        motor_nm=max(max(r.motor_alpha_nm, r.motor_beta_nm) for r in results),
        stress_mpa=max(max(r.stress_ua_mpa, r.stress_fa_mpa) for r in results),
        allowable_mpa=mat.allow_xy_mpa,
        tilt_deg=max(r.tilt_deg for r in results),
        sp=sp,
    )
