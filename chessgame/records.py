"""Saving finished games as JSON and stepping through them again (ReplayCursor)."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, fields
from datetime import datetime
from pathlib import Path

from .game import ChessGame, GameOverError, IllegalMoveError
from .state import GameState


@dataclass
class GameRecord:
    start_fen: str
    moves: list[str]               # UCI, in order
    result: str                    # "1-0" | "0-1" | "1/2-1/2" | "*"
    termination: str | None
    white: str                     # agent name
    black: str
    created_at: str                # ISO 8601, local time with offset

    @classmethod
    def from_game(cls, game: ChessGame, white: str, black: str) -> GameRecord:
        s = game.state
        return cls(
            start_fen=game.start_fen,
            moves=game.move_stack,
            result=s.result,
            termination=s.termination,
            white=white,
            black=black,
            created_at=datetime.now().astimezone().isoformat(timespec="seconds"),
        )


def save_record(record: GameRecord, directory: str | Path, index: int) -> Path:
    """Write directory/game_{index:06d}.json. Never overwrites: FileExistsError if it exists."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"game_{index:06d}.json"
    with open(path, "x", encoding="utf-8") as f:
        json.dump(asdict(record), f, indent=2)
        f.write("\n")
    return path


def load_record(path: str | Path) -> GameRecord:
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, UnicodeDecodeError) as e:
        raise ValueError(f"{path}: not a valid game file ({e})") from None
    if not isinstance(data, dict):
        raise ValueError(f"{path}: not a valid game file (expected a JSON object)")
    missing = [f.name for f in fields(GameRecord) if f.name not in data]
    if missing:
        raise ValueError(f"{path}: not a valid game file (missing {', '.join(missing)})")
    wrong = [name for name in ("start_fen", "result", "white", "black", "created_at")
             if not isinstance(data[name], str)]
    if not (data["termination"] is None or isinstance(data["termination"], str)):
        wrong.append("termination")
    if not (isinstance(data["moves"], list) and all(isinstance(m, str) for m in data["moves"])):
        wrong.append("moves")
    if wrong:
        raise ValueError(f"{path}: not a valid game file (wrong type for {', '.join(wrong)})")
    return GameRecord(**{f.name: data[f.name] for f in fields(GameRecord)})


class ReplayCursor:
    """Replays a record once up front, then moves back and forth between its positions."""

    def __init__(self, record: GameRecord):
        game = ChessGame(fen=record.start_fen, max_plies=None)
        self._states: list[GameState] = [game.state]
        for i, move in enumerate(record.moves):
            try:
                self._states.append(game.step(move).state)
            except (IllegalMoveError, GameOverError) as e:
                raise ValueError(f"record move {i + 1} ({move!r}) cannot be played: {e}") from None
        self._pos = 0

    @property
    def position(self) -> int:
        """Number of moves played at the current position (0 = start)."""
        return self._pos

    @property
    def length(self) -> int:
        return len(self._states) - 1

    @property
    def state(self) -> GameState:
        return self._states[self._pos]

    def forward(self) -> bool:
        if self._pos >= self.length:
            return False
        self._pos += 1
        return True

    def back(self) -> bool:
        if self._pos == 0:
            return False
        self._pos -= 1
        return True

    def to_start(self) -> None:
        self._pos = 0

    def to_end(self) -> None:
        self._pos = self.length
