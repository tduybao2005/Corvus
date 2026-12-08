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
    gap_mm: float = 1.5               # chip face to magnet face (0.5..3 works)
    chip_mm: tuple[float, float, float] = (5.0, 4.0, 1.5)   # SOIC-8 on the magnet side of the board


@dataclass(frozen=True)
class Component:
    """An electronics module in the enclosure; size_mm = (length, width, height) as it lies on its back."""
    name: str
    size_mm: tuple[float, float, float]
    qty: int
    note: str


ELECTRONICS: tuple[Component, ...] = (
    Component("psu_24v", (199.0, 98.0, 38.0), 1, "S-150-24, 24 V 6.5 A switching supply"),
    Component("tb6600", (96.0, 71.0, 37.0), 3, "stepper driver; stands on its 37 mm edge, fins in the fan stream"),
    Component("mcu_board", (90.0, 70.0, 25.0), 1, "ESP32 DevKitC + 74HCT245 (3.3 -> 5 V STEP/DIR/EN) on perfboard"),
    Component("buck_5v", (43.0, 21.0, 14.0), 1, "LM2596 24 -> 5 V 3 A: ESP32 (VIN) + 74HCT245; the AS5600s run on the ESP32 3V3 rail"),
    Component("buck_6v", (51.0, 26.0, 14.0), 1, "XL4015 24 -> 6 V 5 A: MG90S servo"),
    Component("terminal_24v", (60.0, 20.0, 20.0), 1, "24 V distribution terminal block"),
    Component("fan_6015", (60.0, 60.0, 15.0), 1, "24 V 60x60x15 fan on the side wall"),
)


@dataclass(frozen=True)
class EnclosureParams:
    wall_mm: float = 3.0
    floor_t_mm: float = 3.0
    lid_t_mm: float = 3.0
    gap_mm: float = 8.0               # between modules and to the walls
    cable_gap_mm: float = 20.0        # behind the front wall: glands, cable bends
    top_clear_mm: float = 12.0        # tallest module to the lid
    fan_mm: float = 60.0
    gland_d_mm: float = 15.5          # PG9
    estop_d_mm: float = 22.0
    iec_cutout_mm: tuple[float, float] = (48.0, 28.0)   # IEC C14 with switch + fuse


@dataclass(frozen=True)
class CameraSpec:
    """Pinhole camera. FOV / mass are catalogue values: measure the real camera (đo lại)."""
    name: str
    hfov_deg: float
    vfov_deg: float
    width_px: int
    height_px: int
    mass_kg: float
    body_mm: tuple[float, float, float]   # width (image x), depth (along the view), height (image y)


WEBCAM_1080P = CameraSpec("webcam 1080p (C920-class)", 70.4, 43.3, 1920, 1080, 0.162, (94.0, 24.0, 29.0))
BOARD_CAM_1080P = CameraSpec("USB board camera 1080p 38x38", 70.0, 43.0, 1920, 1080, 0.025, (38.0, 25.0, 38.0))
