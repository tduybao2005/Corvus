"""All design parameters as frozen dataclasses. Defaults are the locked spec values."""
from __future__ import annotations

import math
from dataclasses import dataclass


# ---------------------------------------------------------------- GT2 belt helpers

GT2_PITCH_MM = 2.0


def gt2_pd(teeth: int) -> float:
    """Pitch diameter of a GT2 pulley (mm)."""
    return teeth * GT2_PITCH_MM / math.pi


def open_belt_wrap_small_deg(cd_mm: float, teeth_big: int, teeth_small: int) -> float:
    """Wrap angle on the small pulley of an open belt drive (degrees)."""
    big_r, small_r = gt2_pd(teeth_big) / 2, gt2_pd(teeth_small) / 2
    return 180.0 - 2.0 * math.degrees(math.asin((big_r - small_r) / cd_mm))


def teeth_in_mesh(cd_mm: float, teeth_big: int, teeth_small: int) -> float:
    """Number of small-pulley teeth engaged with the belt."""
    return open_belt_wrap_small_deg(cd_mm, teeth_big, teeth_small) / 360.0 * teeth_small


def clamp_travel_ok(range_deg: float, cd_mm: float, teeth_big: int, teeth_small: int,
                    margin_deg: float = 10.0) -> bool:
    """Belt clamped on the driven pulley must never reach the free (unwrapped) arc."""
    return range_deg + 2 * margin_deg <= 360.0 - open_belt_wrap_small_deg(cd_mm, teeth_big, teeth_small)


# ---------------------------------------------------------------- board / arm / drive

@dataclass(frozen=True)
class BoardParams:
    square_mm: float = 57.0
    near_edge_mm: float = 190.0          # base axis -> near edge of the playing area
    robot_side: str = "w"                # "w": robot sits behind rank 1, "b": behind rank 8
    board_thickness_mm: float = 15.0
    border_mm: float = 30.0
    king_height_mm: float = 95.0
    piece_body_max_d_mm: float = 38.0
    piece_base_max_d_mm: float = 50.0
    base_flare_h_mm: float = 15.0
    max_piece_mass_kg: float = 0.080
    grave_cols: int = 3
    grave_rows: int = 5
    grave_pitch_mm: float = 50.0
    grave_gap_mm: float = 30.0           # playing area edge -> first graveyard slot edge
    z_grasp_mm: float = 30.0
    z_clear_mm: float = 15.0
    z_high_mm: float = 200.0
    rear_clear_mm: float = 240.0

    @property
    def z_travel_mm(self) -> float:
        return self.king_height_mm + self.z_clear_mm + self.z_grasp_mm


@dataclass(frozen=True)
class ArmGeometry:
    L2: float = 320.0
    L3: float = 320.0
    shoulder_z: float = 240.0
    shoulder_fwd: float = 0.0
    tool_fwd: float = 40.0
    tool_drop: float = 140.0
    crank: float = 60.0
    level_arm: float = 45.0
    u1_deg: float = 155.0
    u2_deg: float = 47.5


@dataclass(frozen=True)
class JointLimits:
    yaw: tuple[float, float] = (-100.0, 100.0)
    # alpha/beta: inside the level-rod clearance bands (CAD: alpha -1.6..131.6, beta -109.2..24.1) with the homing
    # overtravel below the lower limit; their midpoints keep u1/u2 = midpoint + 90. gamma >= 27: crank-rod band.
    alpha: tuple[float, float] = (3.0, 127.0)
    beta: tuple[float, float] = (-105.0, 20.0)
    gamma: tuple[float, float] = (27.0, 160.0)


@dataclass(frozen=True)
class Drive:
    base_motor_teeth: int = 30
    ring_teeth: int = 240
    arm_motor_teeth: int = 20
    arm_pulley_teeth: int = 230          # spec rule step 2 (shoulder motor torque with CAD masses)
    cd_base_mm: float = 90.0
    cd_arm_mm: float = 120.0
    motor_slot_mm: float = 6.0
    full_steps_per_rev: int = 400
    microsteps: int = 16

    def ratio(self, joint: str) -> float:
        if joint == "yaw":
            return self.ring_teeth / self.base_motor_teeth
        if joint in ("alpha", "beta"):
            return self.arm_pulley_teeth / self.arm_motor_teeth
        raise ValueError(f"unknown joint {joint!r}")


@dataclass(frozen=True)
class GripperParams:
    module_mm: float = 1.0
    pinion_teeth: int = 20
    open_max_mm: float = 50.0
    finger_len_mm: float = 85.0
    finger_t_mm: float = 6.0             # along the grip axis
    finger_w_mm: float = 16.0
    pad_h_mm: float = 16.0
    pad_v_deg: float = 120.0
    preopen_margin_mm: float = 6.0       # opening before descent = widest piece body + margin
    rod_d_mm: float = 4.0
    servo_usable: float = 0.5            # fraction of the servo stall torque used for gripping
    mu_pad: float = 0.3                  # TPU pad on a lacquered wooden piece
    grip_sf: float = 3.0
    housing_clear_mm: float = 10.0       # housing bottom above the king's crown while grasping
    neighbor_margin_mm: float = 1.0


# ---------------------------------------------------------------- materials / structure / mass

@dataclass(frozen=True)
class Material:
    name: str
    density_g_cm3: float
    E_xy_mpa: float          # in-plane (printed flat) modulus
    E_z_mpa: float           # across layers
    sigma_xy_mpa: float
    sigma_z_mpa: float
    creep_sf: float
    poisson: float = 0.35

    @property
    def allow_xy_mpa(self) -> float:
        return self.sigma_xy_mpa / self.creep_sf

    @property
    def allow_z_mpa(self) -> float:
        return self.sigma_z_mpa / self.creep_sf


ASA = Material("ASA", 1.07, 1600.0, 1100.0, 30.0, 12.0, 4.0)
PETG = Material("PETG", 1.27, 1400.0, 1100.0, 34.0, 20.0, 5.0)
MATERIALS: dict[str, Material] = {m.name: m for m in (ASA, PETG)}


@dataclass(frozen=True)
class StructureParams:
    wall_mm: float = 2.25                # 5 perimeters x 0.45
    fill: float = 0.75                   # printed mass / solid mass
    ua_depth_mm: float = 48.0            # upper arm box section (height in load direction); spec rule +4 (CAD masses)
    ua_width_mm: float = 36.0
    fa_depth_mm: float = 44.0
    fa_width_mm: float = 32.0
    belt_EA_per_mm: float = 2500.0       # N per mm of belt width
    belt_width_mm: float = 10.0
    motor_hold_nm: float = 0.8
    usable_fraction: float = 0.5
    belt_eff: float = 0.9
    dyn_torque: float = 1.5
    dyn_stress: float = 2.0
    base_tilt_k_nm_rad: float = 20000.0
    max_sag_mm: float = 2.0
    min_freq_hz: float = 10.0
    min_freq_lat_hz: float = 5.0         # user decision 2026-12-08: full bending+torsion model, printed links
    max_tilt_deg: float = 0.05

    @property
    def motor_limit_nm(self) -> float:
        return self.motor_hold_nm * self.usable_fraction


@dataclass(frozen=True)
class MassModel:
    ua_printed_cm3: float = 180.0
    ua_hardware_kg: float = 0.05
    fa_printed_cm3: float = 170.0
    fa_hardware_kg: float = 0.03
    tool_printed_cm3: float = 60.0
    tool_hardware_kg: float = 0.0334     # MG90S 13.4 g + guide rods/screws
    rods_kg: float = 0.06
