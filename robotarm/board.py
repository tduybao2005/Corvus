"""Board layout: square and graveyard coordinates in the robot frame (mm).

Origin on the base yaw axis at the playing-surface height, +y into the board, +x to the robot's right.
"""
from __future__ import annotations

from .params import BoardParams

FILES = "abcdefgh"


def square_xy(square: str, board: BoardParams = BoardParams()) -> tuple[float, float]:
    if len(square) != 2 or square[0] not in FILES or square[1] not in "12345678":
        raise ValueError(f"bad square {square!r}")
    f, r = FILES.index(square[0]), int(square[1])
    s, d = board.square_mm, board.near_edge_mm
    if board.robot_side == "w":
        return (f - 3.5) * s, d + (r - 0.5) * s
    if board.robot_side == "b":
        return (3.5 - f) * s, d + (8.5 - r) * s
    raise ValueError(f"bad robot_side {board.robot_side!r}")


def graveyard_slots(board: BoardParams = BoardParams()) -> list[tuple[str, float, float]]:
    """Slots G00..G29: first half on the left (x < 0), then the right; row-major from the near edge."""
    per_side = board.grave_cols * board.grave_rows
    p = board.grave_pitch_mm
    inner = 4 * board.square_mm + board.grave_gap_mm + p / 2
    out = []
    for i in range(2 * per_side):
        side, k, c = i // per_side, (i % per_side) // board.grave_cols, i % board.grave_cols
        sign = -1.0 if side == 0 else 1.0
        out.append((f"G{i:02d}", sign * (inner + c * p), board.near_edge_mm + p / 2 + k * p))
    return out


def all_targets(board: BoardParams = BoardParams()) -> dict[str, tuple[float, float]]:
    t = {f"{f}{r}": square_xy(f"{f}{r}", board) for f in FILES for r in range(1, 9)}
    t.update({name: (x, y) for name, x, y in graveyard_slots(board)})
    return t


BASEPLATE_MARGIN_MM = 20.0


def baseplate_size(board: BoardParams = BoardParams()) -> tuple[float, float, float]:
    """Plywood baseplate (width along x, depth along y, y_min) holding robot, board and graveyards."""
    s, p = board.square_mm, board.grave_pitch_mm
    width = 2 * (4 * s + board.grave_gap_mm + board.grave_cols * p + BASEPLATE_MARGIN_MM)
    depth = board.near_edge_mm + 8 * s + board.border_mm + BASEPLATE_MARGIN_MM + board.rear_clear_mm
    return width, depth, -board.rear_clear_mm
