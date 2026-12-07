"""run_episodes: the auto-reset loop that plays N games between two agents and calls their hooks."""
from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Protocol

from .agents import Agent
from .game import ChessGame, IllegalMoveError
from .records import GameRecord, save_record
from .state import GameState, Transition


class StopRun(Exception):
    """Raise from a view, an agent or a hook to end run_episodes early. The unfinished game is dropped."""


class Viewer(Protocol):
    def show(self, state: GameState, delay_ms: int) -> None:
        """Display state, then wait delay_ms. Raise StopRun when the user closes the window."""


@dataclass
class RunSummary:
    episodes: int = 0              # finished games (an interrupted game is not counted)
    white_wins: int = 0            # by colour, not by agent (matters with alternate_colors)
    black_wins: int = 0
    draws: int = 0
    truncated: int = 0             # cut off by max_plies (result "*")
    stopped_early: bool = False
    save_path: Path | None = None  # this run's folder, when save_dir was given


def _new_run_dir(save_dir: str | Path) -> Path:
    base = Path(save_dir)
    base.mkdir(parents=True, exist_ok=True)
    stamp = f"run_{datetime.now():%Y%m%d_%H%M%S_%f}"
    path, n = base / stamp, 1
    while True:
        try:
            path.mkdir()
            return path
        except FileExistsError:
            n += 1
            path = base / f"{stamp}_{n}"


def run_episodes(
    white: Agent,
    black: Agent,
    n_episodes: int,
    *,
    max_plies: int | None = 400,
    start_fen: str | None = None,
    alternate_colors: bool = False,
    save_dir: str | Path | None = None,
    view: Viewer | None = None,
    delay_ms: int = 0,
) -> RunSummary:
    if n_episodes < 0:
        raise ValueError(f"n_episodes must be >= 0, got {n_episodes}")
    game = ChessGame(fen=start_fen, max_plies=max_plies)
    summary = RunSummary()
    if save_dir is not None:
        summary.save_path = _new_run_dir(save_dir)
    try:
        for i in range(n_episodes):
            w, b = (black, white) if alternate_colors and i % 2 == 1 else (white, black)
            players = {"w": w, "b": b}
            stop = False
            state = game.reset()
            if view is not None:
                view.show(state, 0)
            while not state.is_over:
                color = state.turn
                agent = players[color]
                move = agent.select_move(state)
                try:
                    r = game.step(move)
                except IllegalMoveError:
                    raise IllegalMoveError(
                        f"{agent.name} ({color}) returned illegal move {move!r} at {state.fen}"
                    ) from None
                transition = Transition(state, move, r.reward, r.state, r.terminated, r.truncated)
                state = r.state
                try:
                    agent.on_step(transition)
                    if view is not None:
                        view.show(state, delay_ms)
                except StopRun:
                    if not state.is_over:
                        raise
                    stop = True        # the game is finished: keep it, stop afterwards
            record = GameRecord.from_game(game, white=w.name, black=b.name)
            if summary.save_path is not None:
                save_record(record, summary.save_path, i + 1)
            summary.episodes += 1
            if record.result == "1-0":
                summary.white_wins += 1
            elif record.result == "0-1":
                summary.black_wins += 1
            elif record.result == "1/2-1/2":
                summary.draws += 1
            else:
                summary.truncated += 1
            for agent, colors in [(w, ("w", "b"))] if w is b else [(w, ("w",)), (b, ("b",))]:
                try:
                    agent.on_episode_end(record, colors)
                except StopRun:
                    stop = True        # still let the other agent see the finished game
            if stop:
                raise StopRun
    except StopRun:
        summary.stopped_early = True
    return summary
