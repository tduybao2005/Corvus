"""Arm assembly: registry of printed and bought-in parts, every instance placed in its group frame
(robotarm.linkage.GROUPS), pose-dependent assembly, interference check, CAD-derived masses and the BOM.

Belts, screws and inserts are not modelled as solids; they appear in the BOM only. The exception is the six M5 rod-pin
heads: they stand proud of their rod plane and sweep past the next moving part, so they are vendor solids.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Callable

from build123d import Circle, Compound, Cylinder, GeomType, Location, Plane, Polygon, Pos, Rot, extrude

from ..electronics import panel_features
from ..kinematics import Joints
from ..layout import (BaseParams, PULLEY_FLANGE_T_MM, PULLEY_HUB_MM, TurretParams, arm_endstop_angle_deg,
                      arm_endstop_yz, arm_motor_axes_yz, arm_motor_center, arm_planes, base_levels, belt_plane_x,
                      motor_face_x, shoulder_yz, tower_inner_x, ROD_PIN_HEAD_D_MM, ROD_PIN_HEAD_H_MM,
                      ROD_PIN_HEAD_SUNK_MM)
from ..linkage import group_transforms
from ..params import PETG, ArmGeometry, Drive, GripperParams, MassModel, StructureParams, gt2_pd
from ..specs import B608, B625, B6010, ELECTRONICS, AS5600Spec, EnclosureParams, MotorSpec, ServoSpec, SwitchSpec
from . import arm, base, electronics as elec, gripper as grip, linkage_parts as lp, turret
from .common import GT2_OD_REDUCTION_MM
from .vendor import as5600_solid, bearing_solid, gt2_pulley_solid, magnet_solid, motor_solid, servo_solid, switch_solid

__all__ = ["PrintedPart", "VendorPart", "Instance", "PRINTED_PARTS", "VENDOR_PARTS", "ALLOWED_CONTACT", "to_location",
           "instances", "build_assembly", "tcp_from_cad", "interferences", "mass_model_from_cad", "bom_rows",
           "turret_sweep_radius", "print_pose", "FASTENERS", "belt_length_mm", "belt_solids"]

PIVOT_CAPTURE_MM = 25.0         # centroid this close to S / E: the part acts at that pivot (mass model)
STEEL_G_CM3 = 7.85
NDFEB_G_CM3 = 7.5
AS5600_BOARD_KG = 0.002
ALU_G_CM3 = 2.7
ROD_RUN_CLEAR_MM = 0.5            # rod-end eye inside its 7 mm plane: 0.5 each side
BELT_TAIL_MM = 30.0               # belt length past each clamp, for tensioning
BELT_T_MM = 1.4                   # GT2 belt overall thickness (render-only belt bands)
SWEEP_TESS_MM = 0.5
SPACER_OD_MM = 12.0               # printed shaft spacer: bears on the 608 inner race only (seat reliefs, pulley bores Ø14)
SPACER_ID_MM = 8.2
SPACER_MIN_MM = 0.05              # smaller axial gaps between bodies are taken as touching
SHAFT_SHIM_MM = 1.0               # E/W: outermost 608 -> shaft collar
COLLAR_OD_MM = 16.0               # Ø8 aluminium shaft collar, M4 set screw (steel ones break the torque budget)
COLLAR_W_MM = 9.0
PIN_SPACER_OD_MM = 8.0            # rod pin spacer: bears on the 625 inner race only
PIN_SPACER_ID_MM = 5.3
GRIPPER_PRINTED = ("gripper_housing", "pinion", "jaw_left", "jaw_right", "gripper_rack", "finger_pad")
ROD_GROUPS = ("rod_elbow", "rod_level1", "rod_level2")
# arm-mass groups (structure.MassModel): elbow_drive is centred on S and is carried by the turret
UA_GROUPS = ("upper_arm", "elbow_triangle")
FA_GROUPS = ("forearm",)
TOOL_GROUPS = ("wrist",)

_GEO = ArmGeometry()
_MOTOR = MotorSpec()
_PULLEY_Z_MM = _MOTOR.pilot_h_mm + PULLEY_HUB_MM + PULLEY_FLANGE_T_MM   # toothed part starts here (motor frame)

Matrix = tuple[tuple[float, ...], ...]


# ---------------------------------------------------------------- registry types

@dataclass(frozen=True)
class PrintedPart:
    """One printed part. build() returns it in its own frame (= its group frame for parts drawn in place).
    group: group of its first instance; None for parts not mounted on the arm (rod_jig, the electronics box)."""
    name: str
    group: str | None
    build: Callable[[], object]
    qty: int
    print_rot: tuple[float, float, float]
    load_dir: str                 # "xy": loaded in the layer plane (printed flat) | "z": across layers
    material: str = "ASA"
    note: str = ""


@dataclass(frozen=True)
class VendorPart:
    """One bought-in part; build() returns a single unplaced solid, placement holds one (group, Location) per unit.
    Unit mass: unit_mass_kg if given, else density x CAD volume."""
    name: str
    build: Callable[[], object]
    spec: str
    placement: tuple[tuple[str, Location], ...]
    unit_mass_kg: float | None = None
    density_g_cm3: float | None = None
    note: str = ""

    @property
    def qty(self) -> int:
        return len(self.placement)

    @property
    def group(self) -> str:
        gs = {g for g, _ in self.placement}
        return gs.pop() if len(gs) == 1 else "mixed"

    @property
    def mass_kg(self) -> float:
        if self.unit_mass_kg is not None:
            return self.unit_mass_kg
        return _solid_volume(self.name) / 1000.0 * self.density_g_cm3 / 1000.0


@dataclass(frozen=True)
class Instance:
    label: str
    part: str
    group: str
    shape: object                 # in the group frame
    kind: str                     # "printed" | "vendor"


def _cached(f: Callable, *args, **kw) -> Callable[[], object]:
    return lru_cache(maxsize=None)(lambda: f(*args, **kw))


# ---------------------------------------------------------------- printed parts

_FLAT, _FLIP, _PX_DOWN, _NX_DOWN = (0.0, 0.0, 0.0), (180.0, 0.0, 0.0), (0.0, 90.0, 0.0), (0.0, -90.0, 0.0)

PRINTED_PARTS: list[PrintedPart] = [
    PrintedPart("base_housing", "base", _cached(base.base_housing), 1, _FLAT, "z"),
    PrintedPart("bearing_clamp_ring", "base", _cached(base.bearing_clamp_ring), 1, _FLAT, "z"),
    PrintedPart("base_motor_shelf", "base", _cached(base.base_motor_shelf), 1, _FLAT, "z"),
    PrintedPart("yaw_endstop_mount", "base", _cached(base.yaw_endstop_mount), 1, _FLAT, "z"),
    PrintedPart("turret_deck", "turret", _cached(turret.turret_deck), 1, _FLIP, "z"),
    PrintedPart("hub_preload_plate", "turret", _cached(turret.hub_preload_plate), 1, _FLAT, "z"),
    PrintedPart("shoulder_tower_left", "turret", _cached(turret.shoulder_tower, "left"), 1, _FLAT, "z"),
    PrintedPart("shoulder_tower_right", "turret", _cached(turret.shoulder_tower, "right"), 1, _FLAT, "z"),
    PrintedPart("level_bracket", "turret", _cached(turret.level_bracket), 1, _FLAT, "z"),
    PrintedPart("arm_endstop_mount", "turret", _cached(turret.arm_endstop_mount), 2, _FLAT, "z"),
    PrintedPart("upper_arm", "upper_arm", _cached(arm.upper_arm), 1, _PX_DOWN, "xy"),
    PrintedPart("shoulder_pulley", "upper_arm", _cached(arm.shoulder_pulley), 1, _PX_DOWN, "xy"),
    PrintedPart("forearm", "forearm", _cached(arm.forearm), 1, _PX_DOWN, "xy"),
    PrintedPart("elbow_lever", "forearm", _cached(arm.elbow_lever), 1, _PX_DOWN, "xy"),
    PrintedPart("elbow_pulley", "elbow_drive", _cached(arm.elbow_pulley), 1, _PX_DOWN, "xy"),
    PrintedPart("elbow_crank", "elbow_drive", _cached(arm.elbow_crank), 1, _PX_DOWN, "xy"),
    PrintedPart("belt_clamp", "turret", _cached(arm.belt_clamp), 6, _FLAT, "xy"),
    PrintedPart("rod_end", "rod_elbow", _cached(lp.rod_end), 6, _FLAT, "xy", "PETG"),
    PrintedPart("elbow_triangle", "elbow_triangle", _cached(lp.elbow_triangle), 1, _NX_DOWN, "xy"),
    PrintedPart("wrist_plate", "wrist", _cached(lp.wrist_plate), 1, _FLAT, "xy"),
    PrintedPart("rod_jig", None, _cached(lp.rod_jig), 1, _FLAT, "xy",
                note="đồ gá dán ống thanh nối, không lắp lên tay"),
    PrintedPart("gripper_housing", "wrist", _cached(grip.gripper_housing), 1, _FLIP, "xy"),
    PrintedPart("pinion", "wrist", _cached(grip.pinion), 1, _FLAT, "xy"),
    PrintedPart("jaw_left", "wrist", _cached(grip.jaw, "left"), 1, _PX_DOWN, "xy"),
    PrintedPart("jaw_right", "wrist", _cached(grip.jaw, "right"), 1, _NX_DOWN, "xy"),
    PrintedPart("gripper_rack", "wrist", _cached(grip.gripper_rack), 2, _FLIP, "xy"),
    PrintedPart("finger_pad", "wrist", _cached(grip.finger_pad), 2, _PX_DOWN, "xy", "TPU"),
    PrintedPart("encoder_bridge", "base", _cached(elec.encoder_bridge), 3, _FLAT, "z",
                note="giá AS5600 sau đuôi motor: đế, vai, khuỷu"),
    PrintedPart("magnet_holder", "base", _cached(elec.magnet_holder), 3, _FLAT, "xy",
                note="chụp nam châm lên trục sau motor, khóa vít trí M3"),
    PrintedPart("enclosure_tray", None, _cached(elec.enclosure_tray), 1, _FLAT, "z",
                note="khay hộp điện, đặt trên bàn sau robot"),
    PrintedPart("enclosure_lid", None, _cached(elec.enclosure_lid), 1, _FLAT, "xy",
                note="nắp hộp điện, có lỗ nút dừng khẩn"),
]
_PRINTED = {p.name: p for p in PRINTED_PARTS}


def _rod_lengths(geo: ArmGeometry = _GEO) -> dict[str, float]:
    return {"rod_elbow": geo.L2, "rod_level1": geo.L2, "rod_level2": geo.L3}


def _rod_side(group: str) -> tuple[float, float]:
    """(s, x of the eye's flat face): rod_elbow eyes open toward +x, level-rod eyes toward -x."""
    p = arm_planes()
    if group == "rod_elbow":
        return 1.0, p["rod_elbow"][0] + ROD_RUN_CLEAR_MM
    return -1.0, p["level_rods"][1] - ROD_RUN_CLEAR_MM


def _rod_end_locations(group: str, geo: ArmGeometry = _GEO) -> list[Location]:
    """Both rod ends of a rod group (pin end at the pivot, far end at y = L), rod_end frame -> group frame."""
    s, xo = _rod_side(group)
    L = _rod_lengths(geo)[group]
    z = (s, 0.0, 0.0)
    return [Location(Plane(origin=(xo, 0.0, 0.0), x_dir=(0.0, 0.0, -s), z_dir=z)),
            Location(Plane(origin=(xo, L, 0.0), x_dir=(0.0, 0.0, s), z_dir=z))]


def _arm_mount_location(joint: str) -> Location:
    """Arm endstop block on the tower's inner face, under its switch (turret.arm_switch_location)."""
    ey, ez = arm_endstop_yz(joint)
    a = math.radians(arm_endstop_angle_deg(joint))
    s = 1.0 if joint == "alpha" else -1.0
    return Location(Plane(origin=(-s * tower_inner_x(), ey, ez), x_dir=(0.0, math.cos(a), math.sin(a)),
                          z_dir=(s, 0.0, 0.0)))


def _printed_placement(name: str) -> list[tuple[str, Location]]:
    if name == "yaw_endstop_mount":
        return [("base", Pos(0, 0, -base.YAW_SWITCH_LIFT_MM) * base.yaw_switch_location())]
    if name == "arm_endstop_mount":
        return [("turret", _arm_mount_location(j)) for j in ("alpha", "beta")]
    if name == "belt_clamp":
        return ([("turret", loc) for loc in turret.ring_clamp_locations()]
                + [("upper_arm", loc) for loc in arm.pulley_clamp_locations("alpha")]
                + [("elbow_drive", loc) for loc in arm.pulley_clamp_locations("beta")])
    if name == "rod_end":
        return [(g, loc) for g in ROD_GROUPS for loc in _rod_end_locations(g)]
    if name == "pin_spacer":
        z = lp.ROD_LIP_T_MM + B625.B + _pin_spacer_t() / 2
        return [(g, loc * Pos(0, 0, z)) for g in ROD_GROUPS for loc in _rod_end_locations(g)]
    if name.startswith("shaft_spacer_"):
        return _spacer_placement()[name]
    if name in ("encoder_bridge", "magnet_holder"):      # drawn in the motor frame
        return list(_MOTOR_LOCS)
    return [(_PRINTED[name].group, Location())]


# ---------------------------------------------------------------- bought-in parts

def _x_axis(x0: float, x1: float, y: float = 0.0, z: float = 0.0) -> Location:
    """Z-axis solid of length x1 - x0, centred, turned onto the x axis over [x0, x1]."""
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0)


def _608_seats(geo: ArmGeometry = _GEO) -> tuple[tuple[str, str, float, float], ...]:
    """Every 608 seat of the arm (see robotarm.cad.arm docstring), as (joint, group, x0 of the bearing, y)."""
    p, B = arm_planes(), B608.B
    return (("S", "upper_arm", p["shoulder_pulley"][1], 0.0), ("S", "upper_arm", p["upper_arm"][1] - B, 0.0),
            ("E", "upper_arm", p["upper_arm"][0], geo.L2), ("E", "upper_arm", p["upper_arm"][1] - B, geo.L2),
            ("S", "elbow_drive", p["level_rods"][0], 0.0), ("S", "elbow_drive", p["elbow_pulley"][1] - B, 0.0),
            ("E", "elbow_triangle", p["fixed"][0], 0.0),
            ("E", "forearm", p["forearm"][0], 0.0), ("E", "forearm", p["crank"][1] - B, 0.0),
            ("W", "forearm", p["forearm"][0], geo.L3), ("W", "forearm", p["forearm"][1] - B, geo.L3),
            ("W", "wrist", p["fixed"][0], 0.0), ("W", "wrist", p["rod_elbow"][0], 0.0))


def _608_placement(geo: ArmGeometry = _GEO) -> tuple[tuple[str, Location], ...]:
    return tuple((g, _x_axis(x0, x0 + B608.B, y)) for _, g, x0, y in _608_seats(geo))


@lru_cache(maxsize=None)
def shaft_stacks(geo: ArmGeometry = _GEO) -> dict[str, dict[str, list[tuple[float, float]]]]:
    """Axial stack of each joint shaft: joint -> {"spacers": [(x0, x1)], "collars": [(x0, x1)]}.

    The 608 seats open outward, so each body is held by its outermost inner races; a spacer fills every gap between
    inner races of different bodies. S ends on the tower faces (shaft locked in the towers) and passes the fixed
    level bracket; E and W turn on free shafts, so each end gets a SHAFT_SHIM_MM spacer and a shaft collar."""
    B = B608.B
    out = {}
    for joint in ("S", "E", "W"):
        ivs = sorted((x0, x0 + B, g) for j, g, x0, _ in _608_seats(geo) if j == joint)
        collars = []
        if joint == "S":
            fx = arm_planes()["fixed"]
            ivs = sorted(ivs + [(-math.inf, -tower_inner_x(), "tower"), (fx[0], fx[1], "level_bracket"),
                                (tower_inner_x(), math.inf, "tower")])
        else:
            lo, hi = ivs[0][0] - SHAFT_SHIM_MM, ivs[-1][1] + SHAFT_SHIM_MM
            ivs = [(lo, ivs[0][0], "shim")] + ivs + [(ivs[-1][1], hi, "shim")]
            collars = [(lo - COLLAR_W_MM, lo), (hi, hi + COLLAR_W_MM)]
        spacers = [(a[0], a[1]) for a in ivs if a[2] == "shim"]
        for a, b in zip(ivs, ivs[1:]):
            gap = b[0] - a[1]
            if gap < -1e-9:
                raise AssertionError(f"{joint}: {a} overlaps {b}")
            if a[2] != b[2] and gap > SPACER_MIN_MM:
                spacers.append((a[1], b[0]))
        out[joint] = {"spacers": sorted(spacers), "collars": collars}
    return out


_JOINT_SHAFT = {"S": "shaft_shoulder", "E": "shaft_elbow", "W": "shaft_wrist"}


def _spacer_name(length_mm: float) -> str:
    return "shaft_spacer_" + f"{length_mm:.2f}".replace(".", "_")


def _spacer_solid(length_mm: float):
    return Cylinder(SPACER_OD_MM / 2, length_mm) - Cylinder(SPACER_ID_MM / 2, length_mm + 1)


def _spacer_placement() -> dict[str, list[tuple[str, Location]]]:
    out: dict[str, list[tuple[str, Location]]] = {}
    for joint, st in shaft_stacks().items():
        g, _, _, y, z = _shaft_spans()[_JOINT_SHAFT[joint]]
        for x0, x1 in st["spacers"]:
            out.setdefault(_spacer_name(x1 - x0), []).append((g, _x_axis(x0, x1, y, z)))
    return out


def _spacer_parts() -> list[PrintedPart]:
    where = {"S": "vai", "E": "khuỷu", "W": "cổ tay"}
    parts = []
    for name, placed in _spacer_placement().items():
        L = float(name.removeprefix("shaft_spacer_").replace("_", "."))
        joints = sorted({j for j, st in shaft_stacks().items() for a, b in st["spacers"]
                         if _spacer_name(b - a) == name}, key="SEW".index)
        parts.append(PrintedPart(name, placed[0][0], _cached(_spacer_solid, L), len(placed), _FLAT, "xy",
                                 note=f"vòng đệm trục Ø{SPACER_OD_MM:g}/Ø{SPACER_ID_MM:g} dài {L:g} mm, chỉ tì vòng "
                                      f"trong 608; trục {', '.join(where[j] for j in joints)}"))
    return parts


def _pin_spacer_t(geo: ArmGeometry = _GEO) -> float:
    """625 inner race -> face of the plate the rod pin screws into; the same for all six pins."""
    p = arm_planes()
    t = {}
    for g in ROD_GROUPS:
        s, xo = _rod_side(g)
        race = xo + s * (lp.ROD_LIP_T_MM + B625.B)
        plate = p["crank"][0] if s > 0 else p["fixed"][1]
        t[g] = round(abs(plate - race), 6)
    assert len(set(t.values())) == 1, t
    return t[ROD_GROUPS[0]]


def _pin_spacer_solid():
    t = _pin_spacer_t()
    return Cylinder(PIN_SPACER_OD_MM / 2, t) - Cylinder(PIN_SPACER_ID_MM / 2, t + 1)


def _arm_motor_location(side: str) -> Location:
    s = 1.0 if side == "left" else -1.0          # shaft points inward
    (xy, xz), _ = arm_motor_axes_yz(side)
    return Location(Plane(origin=turret.arm_motor_center(side), x_dir=(0.0, xy, xz), z_dir=(s, 0.0, 0.0)))


def _shaft_spans(geo: ArmGeometry = _GEO) -> dict[str, tuple[str, float, float, float, float]]:
    """name -> (group, x0, x1, y, z) of the Ø8 steel shafts; E and W run collar to collar."""
    p = arm_planes()
    xs = motor_face_x() + turret.BOSS_OUT_MM
    sy, sz = shoulder_yz(geo)
    st = shaft_stacks(geo)
    ce, cw = st["E"]["collars"], st["W"]["collars"]
    return {"shaft_shoulder": ("turret", -xs, xs, sy, sz),
            "shaft_elbow": ("upper_arm", ce[0][0], ce[-1][1], geo.L2, 0.0),
            "shaft_wrist": ("forearm", cw[0][0], cw[-1][1], geo.L3, 0.0)}


def _shaft(name: str) -> Callable[[], object]:
    _, x0, x1, _, _ = _shaft_spans()[name]
    return _cached(Cylinder, TurretParams().shaft_d_mm / 2, x1 - x0)


# E and W axles ride on the arm (shoulder torque budget): aluminium; the shoulder shaft sits in the turret: steel.
SHAFT_ALU = ("shaft_elbow", "shaft_wrist")


def _shaft_vendor(name: str) -> VendorPart:
    g, x0, x1, y, z = _shaft_spans()[name]
    d = TurretParams().shaft_d_mm
    if name in SHAFT_ALU:
        return VendorPart(name, _shaft(name), f"Nhôm 6061 Ø{d:g} (thanh kéo), dài {x1 - x0:.0f} mm",
                          ((g, _x_axis(x0, x1, y, z)),), density_g_cm3=ALU_G_CM3,
                          note="trục khớp, đứng yên với vòng trong 608; kẹp cụm bằng 2 vòng chặn")
    return VendorPart(name, _shaft(name), f"Thép Ø{d:g} h6, dài {x1 - x0:.0f} mm",
                      ((g, _x_axis(x0, x1, y, z)),), density_g_cm3=STEEL_G_CM3, note="trục khớp")


def _tube_solid(rp: lp.RodEndParams = lp.RodEndParams(), geo: ArmGeometry = _GEO):
    assert geo.L2 == geo.L3, "one rod_tube solid serves all three rods only when L2 == L3"
    L = lp.tube_cut_length(geo.L2, rp)
    return Cylinder(rp.tube_od_mm / 2, L) - Cylinder(rp.tube_od_mm / 2 - rp.tube_wall_mm, L + 1)


def _tube_placement(geo: ArmGeometry = _GEO) -> tuple[tuple[str, Location], ...]:
    out = []
    for g in ROD_GROUPS:
        s, xo = _rod_side(g)
        out.append((g, Pos(xo + s * lp.ROD_EYE_T_MM / 2, _rod_lengths(geo)[g] / 2, 0) * Rot(90, 0, 0)))
    return tuple(out)


def _pin_head_solid():
    return Cylinder(ROD_PIN_HEAD_D_MM / 2, ROD_PIN_HEAD_H_MM)


def _pin_head_placement() -> tuple[tuple[str, Location], ...]:
    """Head seated on the 625 inner race (lip side of the eye), standing out of the eye's flat face."""
    assert ROD_RUN_CLEAR_MM + lp.ROD_LIP_T_MM == ROD_PIN_HEAD_SUNK_MM, "layout.ROD_PIN_HEAD_SUNK_MM is out of date"
    return tuple((g, loc * Pos(0, 0, lp.ROD_LIP_T_MM - ROD_PIN_HEAD_H_MM / 2))
                 for g in ROD_GROUPS for loc in _rod_end_locations(g))


def _guide_rod_solid(gp: GripperParams = GripperParams()):
    return Cylinder(gp.rod_d_mm / 2, grip.guide_rod_length_mm(gp))


def _collar_solid():
    return Cylinder(COLLAR_OD_MM / 2, COLLAR_W_MM) - Cylinder(TurretParams().shaft_d_mm / 2, COLLAR_W_MM + 1)


def _collar_placement() -> tuple[tuple[str, Location], ...]:
    out = []
    for joint, st in shaft_stacks().items():
        g, _, _, y, z = _shaft_spans()[_JOINT_SHAFT[joint]]
        out += [(g, _x_axis(x0, x1, y, z)) for x0, x1 in st["collars"]]
    return tuple(out)


_i = next(k for k, p in enumerate(PRINTED_PARTS) if p.name == "rod_jig")
PRINTED_PARTS[_i:_i] = _spacer_parts() + [
    PrintedPart("pin_spacer", "rod_elbow", _cached(_pin_spacer_solid), 6, _FLAT, "xy",
                note=f"vòng đệm chốt thanh nối Ø{PIN_SPACER_OD_MM:g}/Ø{PIN_SPACER_ID_MM:g} dày {_pin_spacer_t():g} mm, "
                     "giữa vòng trong 625 và tấm được bắt chốt")]
_PRINTED = {p.name: p for p in PRINTED_PARTS}


_MOTOR_LOCS = (("base", base.base_motor_placement()), ("turret", _arm_motor_location("left")),
               ("turret", _arm_motor_location("right")))
_drive = Drive()

VENDOR_PARTS: list[VendorPart] = [
    VendorPart("stepper_motor", _cached(motor_solid), f"Vexta {_MOTOR.name}, {_MOTOR.step_deg}°/bước, "
               f"mặt bích {_MOTOR.flange_mm:g} mm", _MOTOR_LOCS, _MOTOR.mass_kg,
               note="đế, vai (tháp trái), khuỷu (tháp phải)"),
    VendorPart("bearing_608", _cached(bearing_solid, B608), f"{B608.name} {B608.d:g}×{B608.D:g}×{B608.B:g}",
               _608_placement(), B608.mass_kg),
    VendorPart("bearing_625", _cached(bearing_solid, B625), f"{B625.name} {B625.d:g}×{B625.D:g}×{B625.B:g}",
               tuple((g, loc * Pos(0, 0, lp.ROD_LIP_T_MM + B625.B / 2))
                     for g in ROD_GROUPS for loc in _rod_end_locations(g)), B625.mass_kg, note="trong đầu thanh nối"),
    VendorPart("rod_pin_screw", _cached(_pin_head_solid), f"Vít M5×12 ISO 7380 lục giác đầu dù (đầu cao "
               f"{ROD_PIN_HEAD_H_MM:g} mm, Ø{ROD_PIN_HEAD_D_MM:g})", _pin_head_placement(), 0.0035,
               note="chốt thanh nối C, R, P1, Q1, Q2, W2; không thay bằng vít đầu trụ (đầu cao 5 mm sẽ chạm khâu dưới)"),
    VendorPart("bearing_6010", _cached(bearing_solid, B6010), f"{B6010.name} {B6010.d:g}×{B6010.D:g}×{B6010.B:g}",
               tuple(("base", Pos(0, 0, z)) for z in base.bearing_seat_z()), B6010.mass_kg, note="ổ mâm xoay"),
    _shaft_vendor("shaft_shoulder"),
    _shaft_vendor("shaft_elbow"),
    _shaft_vendor("shaft_wrist"),
    VendorPart("shaft_collar", _cached(_collar_solid), f"Vòng chặn trục Ø{TurretParams().shaft_d_mm:g} bằng nhôm "
               f"(shaft collar) OD{COLLAR_OD_MM:g}×{COLLAR_W_MM:g}, vít trí M4", _collar_placement(),
               density_g_cm3=ALU_G_CM3,
               note="2 đầu trục khuỷu và trục cổ tay, sau vòng đệm 1 mm"),
    VendorPart("rod_tube", _cached(_tube_solid), f"Ống nhôm {lp.RodEndParams().tube_od_mm:g}×"
               f"{lp.RodEndParams().tube_wall_mm:g}, cắt {lp.tube_cut_length(_GEO.L2):.0f} mm",
               _tube_placement(), density_g_cm3=ALU_G_CM3, note="dán vào 2 đầu thanh bằng rod_jig"),
    VendorPart("pulley_20T", _cached(gt2_pulley_solid, _drive.arm_motor_teeth, _MOTOR.shaft_d_mm),
               f"Puly GT2 {_drive.arm_motor_teeth}T lỗ {_MOTOR.shaft_d_mm:g}, bản 10 mm",
               tuple((g, loc * Pos(0, 0, _PULLEY_Z_MM)) for g, loc in _MOTOR_LOCS[1:]), density_g_cm3=ALU_G_CM3),
    VendorPart("pulley_30T", _cached(gt2_pulley_solid, _drive.base_motor_teeth, _MOTOR.shaft_d_mm),
               f"Puly GT2 {_drive.base_motor_teeth}T lỗ {_MOTOR.shaft_d_mm:g}, bản 10 mm",
               tuple((g, loc * Pos(0, 0, _PULLEY_Z_MM)) for g, loc in _MOTOR_LOCS[:1]), density_g_cm3=ALU_G_CM3),
    VendorPart("servo", _cached(servo_solid), f"{ServoSpec().name}, bánh răng kim loại",
               (("wrist", grip.servo_location()),), ServoSpec().mass_kg, note="cắt ngắn càng servo ≤ 15 mm"),
    VendorPart("endstop_switch", _cached(switch_solid), f"Công tắc hành trình {SwitchSpec().name}",
               (("base", base.yaw_switch_location()), ("turret", turret.arm_switch_location("alpha")),
                ("turret", turret.arm_switch_location("beta"))), SwitchSpec().mass_kg),
    VendorPart("guide_rod", _cached(_guide_rod_solid), f"Thép Ø{GripperParams().rod_d_mm:g}, dài "
               f"{grip.guide_rod_length_mm():.0f} mm", tuple(("wrist", loc * Rot(0, 90, 0))
                                                            for loc in grip.guide_rod_locations()),
               density_g_cm3=STEEL_G_CM3, note="ray trượt hàm kẹp"),
    VendorPart("as5600", _cached(as5600_solid), "Module AS5600 23×23 mm (bán kèm nam châm)",
               tuple((g, loc * elec.as5600_location()) for g, loc in _MOTOR_LOCS), AS5600_BOARD_KG,
               note="trong giá encoder_bridge, chip quay về nam châm"),
    VendorPart("magnet", _cached(magnet_solid), f"Nam châm NdFeB Ø{AS5600Spec().magnet_d_mm:g}×"
               f"{AS5600Spec().magnet_t_mm:g} từ hóa theo đường kính",
               tuple((g, loc * elec.magnet_location()) for g, loc in _MOTOR_LOCS), density_g_cm3=NDFEB_G_CM3,
               note="trong magnet_holder, ở đầu trục sau"),
]
_VENDOR = {v.name: v for v in VENDOR_PARTS}


@lru_cache(maxsize=None)
def _solid_volume(name: str) -> float:
    return _VENDOR[name].build().volume


# Pairs (part names) allowed to share volume. Empty: every contact in the model is face-to-face.
ALLOWED_CONTACT: set[frozenset[str]] = set()


# ---------------------------------------------------------------- instances and frames

def _label(name: str, k: int, qty: int) -> str:
    return name if qty == 1 else f"{name}.{k}"


@lru_cache(maxsize=4)
def _gripper(opening_mm: float) -> dict[str, object]:
    return grip.gripper_parts(opening_mm=opening_mm)


@lru_cache(maxsize=4)
def _instances(opening_mm: float) -> tuple[Instance, ...]:
    out: list[Instance] = []
    for p in PRINTED_PARTS:
        if p.group is None:
            continue
        if p.name in GRIPPER_PRINTED:
            shp = _gripper(opening_mm)[p.name]
            placed = [("wrist", s) for s in (shp.solids() if p.qty > 1 else [shp])]
        else:
            placed = [(g, loc * p.build()) for g, loc in _printed_placement(p.name)]
        if len(placed) != p.qty:
            raise AssertionError(f"{p.name}: {len(placed)} instances, registry says {p.qty}")
        out += [Instance(_label(p.name, k, p.qty), p.name, g, s, "printed") for k, (g, s) in enumerate(placed, 1)]
    for v in VENDOR_PARTS:
        b = v.build()
        out += [Instance(_label(v.name, k, v.qty), v.name, g, loc * b, "vendor")
                for k, (g, loc) in enumerate(v.placement, 1)]
    return tuple(out)


def instances(opening_mm: float = grip.PREOPEN_MM) -> list[Instance]:
    """Every part of the arm, placed in its group frame, at the given jaw opening."""
    return list(_instances(float(opening_mm)))


def to_location(m: Matrix) -> Location:
    """Row-major 4x4 rigid transform (robotarm.linkage) -> build123d Location."""
    return Location(Plane(origin=(m[0][3], m[1][3], m[2][3]), x_dir=(m[0][0], m[1][0], m[2][0]),
                          z_dir=(m[0][2], m[1][2], m[2][2])))


def _mul(a: Matrix, b: Matrix) -> Matrix:
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)) for i in range(4))


def _rigid_inv(m: Matrix) -> Matrix:
    r = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(r[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return tuple(tuple(r[i]) + (t[i],) for i in range(3)) + ((0.0, 0.0, 0.0, 1.0),)


def _apply(m: Matrix, p: tuple[float, float, float]) -> tuple[float, float, float]:
    return tuple(m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3))


def build_assembly(j: Joints, *, opening_mm: float = grip.PREOPEN_MM, include_vendor: bool = True) -> Compound:
    """Whole arm at pose j, in world coordinates; one labelled child per instance."""
    T = group_transforms(j)
    kids = []
    for i in instances(opening_mm):
        if i.kind == "vendor" and not include_vendor:
            continue
        s = to_location(T[i.group]) * i.shape
        s.label = i.label
        kids.append(s)
    return Compound(children=kids, label="robot_arm")


def _is_inclined_plane(f) -> bool:
    if f.geom_type != GeomType.PLANE:
        return False
    n = f.normal_at()
    return max(abs(n.X), abs(n.Y), abs(n.Z)) < 1 - 1e-6


def tcp_from_cad(j: Joints) -> tuple[float, float, float]:
    """TCP from the CAD: centre of the V faces of both finger pads, through the wrist transform."""
    faces = [f for i in instances() if i.part == "finger_pad" for f in i.shape.faces() if _is_inclined_plane(f)]
    c = tuple(sum(getattr(f.center(), a) for f in faces) / len(faces) for a in "XYZ")
    return _apply(group_transforms(j)["wrist"], c)


# ---------------------------------------------------------------- interference

def _corners(lo, hi) -> list[tuple[float, float, float]]:
    return [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _separated(lo, hi, pts) -> bool:
    return any(all(p[k] < lo[k] for p in pts) or all(p[k] > hi[k] for p in pts) for k in range(3))


def _boxes_overlap(ba, bb, R: Matrix | None) -> bool:
    """Box ba (frame A) vs box bb (frame B), R maps B -> A (None: same frame). 6-axis separating test."""
    if R is None:
        return not _separated(*ba, _corners(*bb))
    if _separated(*ba, [_apply(R, p) for p in _corners(*bb)]):
        return False
    Ri = _rigid_inv(R)
    return not _separated(*bb, [_apply(Ri, p) for p in _corners(*ba)])


@lru_cache(maxsize=4)
def _bboxes(opening_mm: float) -> tuple:
    out = []
    for i in _instances(opening_mm):
        bb = i.shape.bounding_box(optimal=False)
        out.append(((bb.min.X, bb.min.Y, bb.min.Z), (bb.max.X, bb.max.Y, bb.max.Z)))
    return tuple(out)


def _common_volume(a, b) -> float:
    r = a.intersect(b)
    if r is None:
        return 0.0
    return sum(s.volume for s in (r if isinstance(r, list) else [r]))


_SAME_GROUP: dict[tuple[float, str, str], float] = {}


def interferences(j: Joints, min_mm3: float = 1.0, opening_mm: float = grip.PREOPEN_MM,
                  only: frozenset[str] | None = None) -> list[tuple[str, str, float]]:
    """Pairs of instances sharing at least min_mm3 of volume at pose j: (label_a, label_b, volume mm3).
    only: check just the pairs with at least one of these part names."""
    o = float(opening_mm)
    inst, boxes = _instances(o), _bboxes(o)
    T = group_transforms(j)
    Tinv = {g: _rigid_inv(m) for g, m in T.items()}
    out = []
    for ia in range(len(inst)):
        a = inst[ia]
        for ib in range(ia + 1, len(inst)):
            b = inst[ib]
            if only is not None and a.part not in only and b.part not in only:
                continue
            if frozenset((a.part, b.part)) in ALLOWED_CONTACT:
                continue
            if a.group == b.group:
                key = (o, a.label, b.label)
                if key not in _SAME_GROUP:
                    _SAME_GROUP[key] = (_common_volume(a.shape, b.shape)
                                        if _boxes_overlap(boxes[ia], boxes[ib], None) else 0.0)
                v = _SAME_GROUP[key]
            else:
                R = _mul(Tinv[a.group], T[b.group])
                v = _common_volume(a.shape, to_location(R) * b.shape) \
                    if _boxes_overlap(boxes[ia], boxes[ib], R) else 0.0
            if v >= min_mm3:
                out.append((a.label, b.label, round(v, 3)))
    return out


# ---------------------------------------------------------------- masses, sweep, print pose

def _mass_link(i: Instance) -> str | None:
    """Which MassModel term an instance's weight acts through, judged by its centroid (group frame).

    Upper-arm group parts centred on S have no lever arm about S and sit on the yaw axis: they are left out. Parts
    centred on E (and the elbow_triangle group) load the shoulder at E, exactly like the forearm: they count as fa
    (conservative for the elbow, where they act at L3/2 instead of on E). elbow_drive turns about S: left out."""
    if i.group in UA_GROUPS:
        if i.group == "elbow_triangle":
            return "fa"
        c = i.shape.center()
        if math.hypot(c.Y, c.Z) <= PIVOT_CAPTURE_MM:
            return None
        if math.hypot(c.Y - _GEO.L2, c.Z) <= PIVOT_CAPTURE_MM:
            return "fa"
        return "ua"
    if i.group in FA_GROUPS:
        return "fa"
    if i.group in TOOL_GROUPS:
        return "tool"
    if i.group in ROD_GROUPS:
        return "rods"
    return None


def mass_model_from_cad() -> MassModel:
    """Printed volumes and hardware masses grouped like structure.MassModel (see _mass_link). Rods: aluminium
    tubes + 625s + rod ends at PETG density, solid (material-independent, conservative)."""
    vol = {"ua": 0.0, "fa": 0.0, "tool": 0.0, "rods": 0.0}
    hw = dict(vol)
    for i in instances():
        k = _mass_link(i)
        if k is None:
            continue
        if i.kind == "printed":
            vol[k] += i.shape.volume / 1000.0
        else:
            hw[k] += _VENDOR[i.part].mass_kg
    rods = hw["rods"] + vol["rods"] * PETG.density_g_cm3 / 1000.0
    return MassModel(ua_printed_cm3=round(vol["ua"], 3), ua_hardware_kg=round(hw["ua"], 5),
                     fa_printed_cm3=round(vol["fa"], 3), fa_hardware_kg=round(hw["fa"], 5),
                     tool_printed_cm3=round(vol["tool"], 3), tool_hardware_kg=round(hw["tool"], 5),
                     rods_kg=round(rods, 5))


def turret_sweep_radius() -> float:
    """Largest distance from the yaw axis of anything that turns with the turret (tessellated)."""
    r = 0.0
    for i in instances():
        if i.group != "turret":
            continue
        verts, _ = i.shape.tessellate(SWEEP_TESS_MM)
        r = max(r, max(math.hypot(v.X, v.Y) for v in verts))
    return r


def print_pose(p: PrintedPart):
    """The part as it lies on the bed: turned by print_rot, centred on XY, resting on z = 0."""
    s = Rot(*p.print_rot) * p.build()
    bb = s.bounding_box()
    c = bb.center()
    return Pos(-c.X, -c.Y, -bb.min.Z) * s


# ---------------------------------------------------------------- BOM

def belt_length_mm(cd_mm: float, teeth_big: int, teeth_small: int, tail_mm: float = BELT_TAIL_MM) -> float:
    """Open belt clamped on the big pulley: closed-belt length + a tail past each clamp."""
    D, d = gt2_pd(teeth_big), gt2_pd(teeth_small)
    return 2 * cd_mm + math.pi * (D + d) / 2 + (D - d) ** 2 / (4 * cd_mm) + 2 * tail_mm


def _belt_band(plane: Plane, c1: tuple[float, float], r1: float, c2: tuple[float, float], r2: float,
               width: float):
    """Band of thickness BELT_T_MM round two pulley ODs (centres c1, c2 in plane coordinates), width centred on plane."""
    (u1, v1), (u2, v2) = c1, c2
    dist = math.hypot(u2 - u1, v2 - v1)
    e = ((u2 - u1) / dist, (v2 - v1) / dist)
    n = (-e[1], e[0])
    c = (r1 - r2) / dist                          # external tangents: normal m with m . e = (r1 - r2) / dist
    s = math.sqrt(1 - c * c)
    ms = [(e[0] * c + k * n[0] * s, e[1] * c + k * n[1] * s) for k in (1, -1)]

    def hull(t: float):
        a, b = r1 + t, r2 + t
        quad = Polygon((u1 + a * ms[0][0], v1 + a * ms[0][1]), (u2 + b * ms[0][0], v2 + b * ms[0][1]),
                       (u2 + b * ms[1][0], v2 + b * ms[1][1]), (u1 + a * ms[1][0], v1 + a * ms[1][1]), align=None)
        face = Pos(u1, v1) * Circle(a) + Pos(u2, v2) * Circle(b) + quad
        return extrude(plane.offset(-width / 2) * face, width, dir=plane.z_dir)   # quad winding may face -z

    return hull(BELT_T_MM) - hull(0.0)


def belt_solids(drive: Drive = Drive()) -> list[tuple[str, str, object]]:
    """Render-only belt bands (label, group, solid), drawn as closed loops round both pulleys.

    The real belts are open and clamped on the driven pulley (BOM). They stay out of build_assembly: the interference
    check would flag them against the clamps and pulley flanges they touch by design, and the BOM would count them twice.
    """
    w = StructureParams().belt_width_mm
    od = lambda teeth: (gt2_pd(teeth) - GT2_OD_REDUCTION_MM) / 2
    sy, sz = shoulder_yz()
    out = [("belt_base", "base", _belt_band(Plane.XY.offset(base_levels().belt_z), (0.0, 0.0), od(drive.ring_teeth),
                                            base.base_motor_xy(drive), od(drive.base_motor_teeth), w))]
    for label, side, sign in (("belt_shoulder", "left", -1), ("belt_elbow", "right", 1)):
        _, my, mz = arm_motor_center(side)
        out.append((label, "turret", _belt_band(Plane.YZ.offset(sign * belt_plane_x()), (sy, sz),
                                                od(drive.arm_pulley_teeth), (my, mz), od(drive.arm_motor_teeth), w)))
    return out


def _fasteners() -> list[dict[str, str]]:
    bp = BaseParams()
    n_shelf = len(base.SHELF_BOLTS)
    n_feet = len(turret.tower_foot_holes()) + len(turret.bracket_foot_holes())
    m4 = bp.clamp_screws + turret.PRELOAD_SCREWS + n_feet + n_shelf + 1
    m3 = 2 * arm.PULLEY_SCREWS + arm.LEVER_SCREWS + len(lp.WRIST_MOUNT_XY) + 2 * 3
    rows = [
        ("bulong M6", bp.bolt_n, "M6×30 lục giác chìm", "bắt mặt bích đế xuống ván ép"),
        ("tán cấy M6 cho gỗ", bp.bolt_n, "M6, loại vặn vào ván ép 18 mm", "trong ván ép"),
        ("vít M4", m4, "M4 lục giác chìm, dài 12–30 mm theo bề dày",
         f"vòng kẹp {bp.clamp_screws}, tấm ép hub {turret.PRELOAD_SCREWS}, chân tháp/giá {n_feet}, "
         f"kệ motor đế {n_shelf}, vít căng đai 1"),
        ("tán cấy nhiệt M4", n_feet + n_shelf + 1, "M4 heat-set, Ø5.6", "mâm xoay, nắp đế, kệ motor"),
        ("vít M5", 4 * len(_MOTOR_LOCS), "M5 lục giác chìm", "4 vít mỗi motor (chốt thanh nối: rod_pin_screw)"),
        ("tán cấy nhiệt M5", 6, "M5 heat-set, Ø6.4", "chốt C, R, P1, Q1, Q2, W2"),
        ("vít M3", m3, "M3 lục giác chìm, dài 8–20 mm",
         f"bắt puly {_drive.arm_pulley_teeth}T, cần khuỷu, gripper, giá công tắc hành trình"),
        ("tán cấy nhiệt M3", 2 * arm.PULLEY_SCREWS + arm.LEVER_SCREWS + len(lp.WRIST_MOUNT_XY) + 2,
         "M3 heat-set, Ø4.2", "hub khâu trên, tay quay, khâu dưới, cầu cổ tay, nắp đế"),
        ("vít trí M3", 2, "M3×4 set screw", "khóa trục vai ở 2 tháp"),
        ("vít M2", 2 + 4 + 1 + 2 * 3, "M2 tự ren / M2 + đai ốc",
         "servo 2, thanh răng 4, bánh răng 1, công tắc 6"),
        ("đai ốc M2", 2 * 3, "M2", "giá công tắc hành trình"),
    ]
    d = Drive()
    belts = [
        ("đai GT2 đế", 1, f"GT2 bản 10 mm, dài ≥ {belt_length_mm(d.cd_base_mm, d.ring_teeth, d.base_motor_teeth):.0f}"
         f" mm", f"đai hở, kẹp 2 đầu trên vành {d.ring_teeth}T"),
        ("đai GT2 vai/khuỷu", 2, f"GT2 bản 10 mm, dài ≥ "
         f"{belt_length_mm(d.cd_arm_mm, d.arm_pulley_teeth, d.arm_motor_teeth):.0f} mm",
         f"đai hở, kẹp 2 đầu trên puly {d.arm_pulley_teeth}T"),
    ]
    return [{"item": i, "qty": str(q), "spec": s, "note": n} for i, q, s, n in rows + belts]


FASTENERS = _fasteners()


def _electronics_rows(ep: EnclosureParams = EnclosureParams()) -> list[dict[str, str]]:
    """Electrical parts of the box (sizes from specs.ELECTRONICS) and the screws of the encoder mounts and the box."""
    c = {k.name: k for k in ELECTRONICS}
    size = lambda n: "×".join(f"{v:g}" for v in c[n].size_mm) + " mm"
    n_mot = len(_MOTOR_LOCS)
    n_gland = len(panel_features(ep)["glands"])
    rows = [
        ("nguồn tổ ong 24 V", c["psu_24v"].qty, f"S-150-24, 24 V 6,5 A, {size('psu_24v')}",
         "nối đất vỏ nguồn (cực FG)"),
        ("driver TB6600", c["tb6600"].qty, f"TB6600, {size('tb6600')}", "đặt đứng trên cạnh 37 mm, chỉnh dòng ≤ dòng motor"),
        ("ESP32 DevKitC", 1, "ESP32 DevKitC (ESP32-WROOM-32)", f"trên mạch đục lỗ {size('mcu_board')}"),
        ("IC đệm 74HCT245", 1, "74HCT245 DIP-20 + đế", "nâng STEP/DIR/EN 3,3 → 5 V cho TB6600"),
        ("mạch đục lỗ", 1, "mạch đục lỗ 90×70 mm + header", "bo MCU"),
        ("hạ áp 5 V", c["buck_5v"].qty, f"LM2596 24 → 5 V 3 A, {size('buck_5v')}", "cấp ESP32 (chân VIN) + 74HCT245; AS5600 lấy 3,3 V từ ESP32"),
        ("hạ áp 6 V", c["buck_6v"].qty, f"XL4015 24 → 6 V 5 A, {size('buck_6v')}", "cấp servo MG90S"),
        ("cầu đấu 24 V", c["terminal_24v"].qty, f"cầu đấu 6 cực, {size('terminal_24v')}", "chia 24 V cho driver"),
        ("quạt 24 V", c["fan_6015"].qty, "quạt 6015 24 V", "thổi qua tản nhiệt TB6600"),
        ("ổ cắm IEC", 1, f"IEC C14 có công tắc + cầu chì 2 A, lỗ {ep.iec_cutout_mm[0]:g}×{ep.iec_cutout_mm[1]:g}",
         "mặt sau hộp, dây 220 V chỉ đi từ đây tới nguồn"),
        ("nút dừng khẩn", 1, f"nút dừng khẩn Ø{ep.estop_d_mm:g} (tiếp điểm NC)", "trên nắp, ngắt 24 V cấp cho driver"),
        ("ốc siết cáp PG9", n_gland, f"PG9, lỗ Ø{ep.gland_d_mm:g}", "mặt trước hộp: motor, encoder, công tắc, servo"),
        ("cáp motor", n_mot, "cáp 4 lõi 0,5 mm², ~1,5 m", "TB6600 → motor"),
        ("cáp encoder", n_mot, "cáp 4 lõi chống nhiễu, ~1,5 m", "AS5600: 3,3 V, GND, OUT + 1 lõi dự phòng; vỏ chống nhiễu nối GND ở đầu hộp"),
        ("dây nguồn 220 V", 1, "dây nguồn có phích + đầu C13", "vào ổ IEC"),
        ("vít M4 tự ren", 2 * n_mot, "M4×16 tự ren cho nhựa", "bắt encoder_bridge vào tấm gá motor"),
        ("vít trí M3", n_mot, "M3×6 set screw", "khóa magnet_holder trên trục sau"),
        ("vít M3 hộp điện", 4 + 4 + 4, "M3×8 lục giác chìm + 4 đai ốc", "nắp 4, quạt 4 (đai ốc), bo MCU 4 (tự ren)"),
        ("tán cấy nhiệt M3 hộp điện", 4, "M3 heat-set, Ø4.2", "4 cột góc khay"),
    ]
    return [{"item": i, "qty": str(q), "spec": sp, "note": n} for i, q, sp, n in rows]


ELECTRONICS_ROWS = _electronics_rows()


def bom_rows() -> list[dict[str, str]]:
    rows = []
    for p in PRINTED_PARTS:
        load = "chịu lực dọc lớp in (z)" if p.load_dir == "z" else "chịu lực trong mặt lớp in (xy)"
        rows.append({"item": p.name, "qty": str(p.qty), "spec": f"in {p.material}, xoay {p.print_rot}, {load}",
                     "note": p.note or (f"nhóm {p.group}" if p.group else "")})
    for v in VENDOR_PARTS:
        rows.append({"item": v.name, "qty": str(v.qty), "spec": v.spec,
                     "note": "; ".join(x for x in (v.note, f"{v.mass_kg * 1000:.1f} g/cái") if x)})
    return rows + FASTENERS + ELECTRONICS_ROWS
