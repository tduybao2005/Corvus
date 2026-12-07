"""Rack-and-pinion gripper checks: grip force and clearance against neighbouring pieces (stdlib only)."""
from __future__ import annotations

import math

from .params import BoardParams, GripperParams
from .specs import ServoSpec

G = 9.81


def preopen_mm(gp: GripperParams = GripperParams(), board: BoardParams = BoardParams()) -> float:
    """Jaw opening while descending onto a piece."""
    return board.piece_body_max_d_mm + gp.preopen_margin_mm


def grip_force_per_jaw_N(gp: GripperParams = GripperParams(), servo: ServoSpec = ServoSpec()) -> float:
    """The pinion drives both racks, so each jaw gets half the usable servo torque over the pitch radius."""
    r_pitch_m = gp.module_mm * gp.pinion_teeth / 2 / 1000
    return servo.torque_nm * gp.servo_usable / (2 * r_pitch_m)


def required_grip_per_jaw_N(gp: GripperParams = GripperParams(), board: BoardParams = BoardParams()) -> float:
    """Friction from two pads must carry the heaviest piece with a safety factor."""
    return board.max_piece_mass_kg * G * gp.grip_sf / (2 * gp.mu_pad)


def _dist_point_rect(px: float, py: float, x0: float, x1: float, y0: float, y1: float) -> float:
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def neighbor_clearance_mm(gp: GripperParams = GripperParams(), board: BoardParams = BoardParams(),
                          yaw_step_deg: float = 1.0) -> float:
    """Smallest gap between the pre-opened fingers and the body of a piece on any of the 8 neighbouring squares.

    The fingers (cross-section finger_t along the grip axis x finger_w) sit at +/- the half opening and are swept
    through every gripper orientation 0..90 deg (the neighbour grid repeats every 90 deg)."""
    o2 = preopen_mm(gp, board) / 2
    rects = [(o2, o2 + gp.finger_t_mm), (-o2 - gp.finger_t_mm, -o2)]
    hw = gp.finger_w_mm / 2
    S = board.square_mm
    r_body = board.piece_body_max_d_mm / 2
    neighbours = [(i * S, j * S) for i in (-1, 0, 1) for j in (-1, 0, 1) if (i, j) != (0, 0)]
    best = math.inf
    n = int(round(90.0 / yaw_step_deg))
    for k in range(n + 1):
        th = math.radians(k * yaw_step_deg)
        c, s = math.cos(th), math.sin(th)
        for nx, ny in neighbours:
            # neighbour centre in the finger frame (rotate by -th)
            px, py = c * nx + s * ny, -s * nx + c * ny
            for x0, x1 in rects:
                best = min(best, _dist_point_rect(px, py, x0, x1, -hw, hw) - r_body)
    return best


def finger_bottom_z(gp: GripperParams = GripperParams(), board: BoardParams = BoardParams()) -> float:
    """Finger tips while grasping (the TCP is the pad centre)."""
    return board.z_grasp_mm - gp.pad_h_mm / 2


def housing_bottom_z(gp: GripperParams = GripperParams(), board: BoardParams = BoardParams()) -> float:
    """Underside of the gripper housing while grasping."""
    return board.z_grasp_mm + gp.finger_len_mm - gp.pad_h_mm / 2
