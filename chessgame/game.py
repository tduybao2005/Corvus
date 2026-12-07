"""ChessGame: python-chess wrapped in a gym-like reset/step API returning raw GameState."""
from __future__ import annotations

import chess

from .state import GameState, StepResult


class IllegalMoveError(ValueError):
    """The move is not a legal UCI move in the current position."""


class GameOverError(RuntimeError):
    """step() was called after the game ended."""


def _parse_fen(fen: object) -> chess.Board:
    if not isinstance(fen, str):
        raise ValueError(f"FEN must be a string, got {fen!r}")
    try:
        board = chess.Board(fen)
    except ValueError as e:
        raise ValueError(f"invalid FEN {fen!r}: {e}") from None
    if not board.is_valid():
        raise ValueError(f"invalid position {fen!r}: {board.status()!r}")
    return board


class ChessGame:
    def __init__(self, fen: str | None = None, max_plies: int | None = 400):
        if max_plies is not None and (not isinstance(max_plies, int) or max_plies < 1):
            raise ValueError(f"max_plies must be None or an int >= 1, got {max_plies!r}")
        self.max_plies = max_plies
        self._start_fen = chess.STARTING_FEN
        self.reset(fen)

    def reset(self, fen: str | None = None) -> GameState:
        """Back to the start position. A fen given here becomes the new start_fen."""
        if fen is not None:
            self._start_fen = _parse_fen(fen).fen()
        self._board = chess.Board(self._start_fen)
        self._state = self._compute_state()
        return self._state

    @property
    def state(self) -> GameState:
        return self._state

    @property
    def start_fen(self) -> str:
        return self._start_fen

    @property
    def board(self) -> chess.Board:
        """A copy of the python-chess board (with history). Changing it does not affect the game."""
        return self._board.copy()

    def step(self, move: str) -> StepResult:
        if self._state.is_over:
            raise GameOverError(f"game is over ({self._state.termination}); call reset()")
        if not isinstance(move, str):
            raise IllegalMoveError(f"illegal move {move!r} at {self._state.fen}")
        try:
            mv = chess.Move.from_uci(move)
        except ValueError:
            raise IllegalMoveError(f"illegal move {move!r} at {self._state.fen}") from None
        if not self._board.is_legal(mv):
            raise IllegalMoveError(f"illegal move {move!r} at {self._state.fen}")
        self._board.push(mv)
        self._state = s = self._compute_state()
        truncated = s.termination == "max_plies"
        terminated = s.is_over and not truncated
        reward = 1.0 if s.termination == "checkmate" else 0.0
        return StepResult(s, reward, terminated, truncated)

    def undo(self) -> str:
        """Pop the last move (also reopens a finished game). Returns its UCI. IndexError if none."""
        if not self._board.move_stack:
            raise IndexError("no move to undo")
        move = self._board.pop()
        self._state = self._compute_state()
        return move.uci()

    def copy(self) -> ChessGame:
        """Independent copy (same max_plies, start_fen and history), e.g. for tree search."""
        new = ChessGame.__new__(ChessGame)
        new.max_plies = self.max_plies
        new._start_fen = self._start_fen
        new._board = self._board.copy(stack=True)
        new._state = self._state
        return new

    @property
    def move_stack(self) -> list[str]:
        """UCI moves played since start_fen (a new list each call)."""
        return [m.uci() for m in self._board.move_stack]

    def _compute_state(self) -> GameState:
        b = self._board
        ply = len(b.move_stack)
        o = b.outcome()
        if o:
            term, result = o.termination.name.lower(), o.result()
        elif b.halfmove_clock >= 100:
            term, result = "fifty_moves", "1/2-1/2"
        elif b.is_repetition(3):
            term, result = "threefold_repetition", "1/2-1/2"
        elif self.max_plies is not None and ply >= self.max_plies:
            term, result = "max_plies", "*"
        else:
            term, result = None, "*"
        rows = tuple(
            tuple("".join("." * int(ch) if ch.isdigit() else ch for ch in rank))
            for rank in b.board_fen().split("/")
        )
        return GameState(
            board=rows,
            turn="w" if b.turn == chess.WHITE else "b",
            castling=(
                b.has_kingside_castling_rights(chess.WHITE),
                b.has_queenside_castling_rights(chess.WHITE),
                b.has_kingside_castling_rights(chess.BLACK),
                b.has_queenside_castling_rights(chess.BLACK),
            ),
            en_passant=chess.square_name(b.ep_square) if b.has_legal_en_passant() else None,
            halfmove_clock=b.halfmove_clock,
            fullmove_number=b.fullmove_number,
            ply=ply,
            legal_moves=() if term else tuple(sorted(m.uci() for m in b.legal_moves)),
            in_check=b.is_check(),
            last_move=b.move_stack[-1].uci() if b.move_stack else None,
            fen=b.fen(),
            is_over=term is not None,
            result=result,
            termination=term,
        )
