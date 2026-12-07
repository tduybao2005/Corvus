"""Bought-in part specs (stdlib only). Defaults come from datasheets/shop listings: MEASURE THE REAL PARTS
and override these before printing; every CAD part that touches them is generated from these values.
"""
from __future__ import annotations

from dataclasses import dataclass

ENCODER_BRIDGE_HOLE_OFFSET_MM = 8.0   # bridge screws sit this far outside the motor flange edge


@dataclass(frozen=True)
class MotorSpec:
    """Stepper in its own frame: mounting face at z=0, body toward -z, front shaft toward +z."""
    name: str = "CO81H-9212P"
    flange_mm: float = 56.4
    body_len_mm: float = 76.0
    hole_pitch_mm: float = 47.14
    hole_d_mm: float = 5.2
    pilot_d_mm: float = 38.1
    pilot_h_mm: float = 1.6
    shaft_d_mm: float = 6.35
    shaft_len_mm: float = 20.0
    rear_shaft_d_mm: float = 8.0
    rear_shaft_len_mm: float = 15.0
    mass_kg: float = 1.115
    step_deg: float = 0.9


def encoder_bridge_holes(m: MotorSpec) -> tuple[tuple[float, float], tuple[float, float]]:
    """Two extra M4 holes in every motor plate, outside the motor square, for the AS5600 bridge."""
    x = m.flange_mm / 2 + ENCODER_BRIDGE_HOLE_OFFSET_MM
    return (-x, 0.0), (x, 0.0)


@dataclass(frozen=True)
class Bearing:
    name: str
    d: float
    D: float
    B: float
    mass_kg: float = 0.0        # catalogue mass


B608 = Bearing("608ZZ", 8.0, 22.0, 7.0, 0.012)
B625 = Bearing("625ZZ", 5.0, 16.0, 5.0, 0.005)
B6010 = Bearing("6010-2RS", 50.0, 80.0, 16.0, 0.24)


@dataclass(frozen=True)
class ServoSpec:
    """Body (length along x, width along y, height along z); output shaft offset toward +x end."""
    name: str = "MG90S"
    body_mm: tuple[float, float, float] = (22.8, 12.2, 28.5)
    tab_span_mm: float = 32.5
    tab_hole_pitch_mm: float = 27.8
    tab_z_mm: float = 20.0           # tab underside above the body bottom
    tab_t_mm: float = 2.5
    shaft_offset_mm: float = 5.5     # output shaft from body centre along +x
    shaft_h_mm: float = 4.0          # spline above body top
    mass_kg: float = 0.0134
    torque_nm: float = 0.176


@dataclass(frozen=True)
class SwitchSpec:
    name: str = "KW11-3Z"
    body_mm: tuple[float, float, float] = (20.0, 10.0, 6.4)
    hole_d_mm: float = 2.3
    hole_pitch_mm: float = 9.5
    lever_len_mm: float = 16.0      # lever ends flush with the body end on the +x side
    lever_t_mm: float = 0.6
    lever_offset_mm: float = 1.0    # body side face -> lever centre plane
    mass_kg: float = 0.002


@dataclass(frozen=True)
class AS5600Spec:
    board_mm: tuple[float, float, float] = (23.0, 23.0, 1.6)
    magnet_d_mm: float = 6.0
    magnet_t_mm: float = 2.5
    gap_mm: float = 1.5
