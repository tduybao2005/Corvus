"""Raw, immutable game data handed to agents. See docs/INPUTS.md."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class GameState:
    """Snapshot of a position.

    board[r][c]: r=0 is rank 8, c=0 is file a; "PNBRQK" white, "pnbrqk" black, "." empty.
    castling: (white king side, white queen side, black king side, black queen side).
    """
    board: tuple[tuple[str, ...], ...]
    turn: str                      # "w" | "b": side to move
    castling: tuple[bool, bool, bool, bool]
    en_passant: str | None         # target square, only when an en passant capture is legal
    halfmove_clock: int
    fullmove_number: int
    ply: int                       # moves played since the start position
    legal_moves: tuple[str, ...]   # sorted UCI; empty once the game is over
    in_check: bool
    last_move: str | None
    fen: str
    is_over: bool
    result: str                    # "1-0" | "0-1" | "1/2-1/2" | "*"
    termination: str | None        # "checkmate", "stalemate", ..., "max_plies"; None while running


@dataclass(frozen=True)
class StepResult:
    state: GameState
    reward: float                  # 1.0 if the move just played gave checkmate, else 0.0
    terminated: bool               # game ended by the rules
    truncated: bool                # game cut off by max_plies


@dataclass(frozen=True)
class Transition:
    state: GameState               # before the move
    move: str
    reward: float
    next_state: GameState          # after the move
    terminated: bool
    truncated: bool
