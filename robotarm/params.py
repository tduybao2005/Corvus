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
    z_high_mm: float = 220.0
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
    alpha: tuple[float, float] = (-10.0, 140.0)
    beta: tuple[float, float] = (-125.0, 40.0)
    gamma: tuple[float, float] = (25.0, 160.0)


@dataclass(frozen=True)
class Drive:
    base_motor_teeth: int = 30
    ring_teeth: int = 240
    arm_motor_teeth: int = 20
    arm_pulley_teeth: int = 200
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
