"""Electronics enclosure layout (stdlib): where each module sits in the printed tray, the panel cut-outs, where the box
stands behind the robot, and the AS5600 stack behind each motor's rear shaft.

Inner frame (layout): origin at the inner floor corner on the left (-x) and rear (-y) walls, z = 0 on the floor top.
Tray frame (CAD): outer box centred on x/y, bottom at z = 0. The box keeps the world orientation: the front wall (+y,
cable glands and USB) faces the robot, the rear wall (-y) carries the IEC inlet, the fan sits on the left wall (-x)
and blows across the TB6600 heat sinks toward the exhaust slots in the right wall (+x).
"""
from __future__ import annotations

from .params import ArmGeometry, BoardParams
from .specs import ELECTRONICS, AS5600Spec, Component, EnclosureParams, MotorSpec

Box6 = tuple[float, float, float, float, float, float]      # x, y, z, w, d, h

PLYWOOD_T_MM = 18.0               # the robot and the board share an 18 mm plywood sheet; the box stands on the table
TRAY_Z_WORLD_MM = -BoardParams().board_thickness_mm - PLYWOOD_T_MM
REACH_MARGIN_MM = 20.0            # box clear of the longest reach (L2 + L3 + e) by this ...
PLACE_MARGIN_MM = 10.0            # ... plus this
ESTOP_DEPTH_MM = 45.0             # 22 mm e-stop contact block below the lid (measure)
MCU_STANDOFF_MM = 6.0             # perfboard on printed standoffs
GLAND_X0_MM = 35.0                # first cable gland, inner x
GLAND_PITCH_MM = 30.0             # PG9 locknut ~24 mm across corners
USB_CUT_MM = (14.0, 10.0)         # w x h, front wall, in line with the ESP32 USB port
USB_Z_MM = 20.0                   # USB port centre above the floor (standoff + perfboard + DevKitC on headers)
IEC_TOP_MARGIN_MM = 10.0          # IEC cut-out top below the tray rim
FAN_CUT_UNDER_MM = 3.0            # fan opening = fan size - this
FAN_SCREW_PITCH_MM = 50.0         # 60 mm fan
VENT_SLOT_MM = (4.0, 40.0)        # exhaust slot w x h (right wall)
VENT_PITCH_MM = 10.0

ENCODER_POCKET_FLOOR_MM = 2.0     # encoder_bridge cross-bar material under the AS5600 board


def _component(name: str) -> Component:
    return next(c for c in ELECTRONICS if c.name == name)


def layout(ep: EnclosureParams = EnclosureParams()) -> dict[str, Box6]:
    """name -> (x, y, z, w, d, h) of every module in the inner frame; repeated modules are named "<name>.<k>".

    Rear row: power supply, then the two buck converters stacked beside it. Front row: the fan on the left wall, the
    three TB6600 standing on their 37 mm edge with gap-wide air channels between them, then the MCU board (front edge
    in line with the drivers', USB toward the front wall) with the 24 V terminal block behind it."""
    g = ep.gap_mm
    psu, b6, b5 = _component("psu_24v").size_mm, _component("buck_6v").size_mm, _component("buck_5v").size_mm
    tb, mcu, term = _component("tb6600").size_mm, _component("mcu_board").size_mm, _component("terminal_24v").size_mm
    fan = _component("fan_6015").size_mm
    out: dict[str, Box6] = {"psu_24v": (g, g, 0.0, *psu)}
    xb = g + psu[0] + g
    out["buck_6v"] = (xb, g, 0.0, *b6)
    out["buck_5v"] = (xb, g + b6[1] + g, 0.0, *b5)
    y_front = g + psu[1] + g
    tb_len, tb_w, tb_h = tb[0], tb[2], tb[1]                 # on edge: 96 long, 37 wide, 71 tall
    x_tb = fan[2] + g
    n_tb = _component("tb6600").qty
    for k in range(n_tb):
        out[f"tb6600.{k + 1}"] = (x_tb, y_front + k * (tb_w + g), 0.0, tb_len, tb_w, tb_h)
    y_tb1 = y_front + n_tb * tb_w + (n_tb - 1) * g
    out["fan_6015"] = (0.0, (y_front + y_tb1 - fan[0]) / 2, (tb_h - fan[1]) / 2, fan[2], fan[0], fan[1])
    x_mcu = x_tb + tb_len + g
    out["mcu_board"] = (x_mcu, y_tb1 - mcu[1], MCU_STANDOFF_MM, *mcu)
    out["terminal_24v"] = (x_mcu, y_tb1 - mcu[1] - g - term[1], 0.0, *term)
    return out


def inner_mm(ep: EnclosureParams = EnclosureParams()) -> tuple[float, float, float]:
    lay = layout(ep)
    w = max(x + bw for x, _, _, bw, _, _ in lay.values()) + ep.gap_mm
    d = max(y + bd for _, y, _, _, bd, _ in lay.values()) + ep.cable_gap_mm
    h = max(z + bh for _, _, z, _, _, bh in lay.values()) + ep.top_clear_mm
    return w, d, h


def enclosure_outer_mm(ep: EnclosureParams = EnclosureParams()) -> tuple[float, float, float]:
    """Outer size of the tray with the lid on: (x, y, z)."""
    w, d, h = inner_mm(ep)
    return w + 2 * ep.wall_mm, d + 2 * ep.wall_mm, h + ep.floor_t_mm + ep.lid_t_mm


def tray_height_mm(ep: EnclosureParams = EnclosureParams()) -> float:
    return inner_mm(ep)[2] + ep.floor_t_mm


def inner_to_tray(x: float, y: float, z: float, ep: EnclosureParams = EnclosureParams()) -> tuple[float, float, float]:
    w, d, _ = inner_mm(ep)
    return x - w / 2, y - d / 2, z + ep.floor_t_mm


def enclosure_place_xy(ep: EnclosureParams = EnclosureParams(), geo: ArmGeometry = ArmGeometry()) -> tuple[float, float]:
    """World (x, y) of the box centre: behind the robot, clear of the longest reach."""
    reach = geo.L2 + geo.L3 + geo.tool_fwd + REACH_MARGIN_MM
    return 0.0, -reach - enclosure_outer_mm(ep)[1] / 2 - PLACE_MARGIN_MM


def estop_xy(ep: EnclosureParams = EnclosureParams()) -> tuple[float, float]:
    """E-stop on the lid, inner frame: over the MCU board, the shortest module near the front."""
    x, y, _, w, d, _ = layout(ep)["mcu_board"]
    return x + w / 2, y + d / 2


def panel_features(ep: EnclosureParams = EnclosureParams()) -> dict[str, object]:
    """Cut-out positions in the tray frame.

    glands: [(x, z)] on the front wall; usb: (x, z, w, h) front wall; iec: (x, z) rear wall; fan: (y, z) left wall,
    fan_cut_d; vents: [(y, z)] slot centres in the right wall; estop: (x, y) on the lid."""
    lay = layout(ep)
    w, d, h = inner_mm(ep)
    f = ep.floor_t_mm
    tx = lambda x: x - w / 2
    ty = lambda y: y - d / 2
    n = 4
    glands = [(tx(GLAND_X0_MM + k * GLAND_PITCH_MM), f + h / 2) for k in range(n)]
    mx, _, _, mw, _, _ = lay["mcu_board"]
    usb = (tx(mx + mw / 2), f + USB_Z_MM, *USB_CUT_MM)
    bx, _, _, bw, _, _ = lay["buck_6v"]
    iec = (tx(bx + bw / 2), f + h - IEC_TOP_MARGIN_MM - ep.iec_cutout_mm[1] / 2)
    _, fy, fz, _, fd, fh = lay["fan_6015"]
    tbs = [b for k, b in lay.items() if k.startswith("tb6600")]
    y0, y1 = min(b[1] for b in tbs), max(b[1] + b[4] for b in tbs)
    vents = []
    y = y0 + VENT_SLOT_MM[0]
    while y <= y1 - VENT_SLOT_MM[0]:
        vents.append((ty(y), f + fz + fh / 2))
        y += VENT_PITCH_MM
    ex, ey = estop_xy(ep)
    return {"glands": glands, "usb": usb, "iec": iec, "fan": (ty(fy + fd / 2), f + fz + fh / 2),
            "fan_cut_d": ep.fan_mm - FAN_CUT_UNDER_MM, "fan_screw_pitch": FAN_SCREW_PITCH_MM, "vents": vents,
            "estop": (tx(ex), ty(ey))}


def encoder_sensor_offset_mm(m: MotorSpec = MotorSpec(), a: AS5600Spec = AS5600Spec()) -> float:
    """AS5600 chip face below the motor mounting face: body + rear shaft + magnet (on the shaft end) + air gap."""
    return m.body_len_mm + m.rear_shaft_len_mm + a.magnet_t_mm + a.gap_mm


def encoder_seat_mm(m: MotorSpec = MotorSpec(), a: AS5600Spec = AS5600Spec()) -> float:
    """Board back (the bridge's pocket floor) below the motor mounting face: the chip faces the magnet."""
    return encoder_sensor_offset_mm(m, a) + a.chip_mm[2] + a.board_mm[2]


def encoder_depth_mm(m: MotorSpec = MotorSpec(), a: AS5600Spec = AS5600Spec()) -> float:
    """Lowest point of the encoder bridge below the motor mounting face (pocket floor under the board)."""
    return encoder_seat_mm(m, a) + ENCODER_POCKET_FLOOR_MM
