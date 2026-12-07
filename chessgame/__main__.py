"""Command line: python -m chessgame play | run | replay   (see docs/INPUTS.md)."""
from __future__ import annotations

import argparse
import sys

from .agents import Agent, AgentSpecError, load_agent
from .records import load_record
from .runner import RunSummary, run_episodes

class _UsageError(Exception):
    """Bad agent spec or game file: reported in one line, exit code 2."""


def _checked(fn, *args):
    try:
        return fn(*args)
    except (ValueError, OSError) as e:
        raise _UsageError(str(e)) from None


AGENT_HELP = "'random', 'module.path:ClassName' (your agent), or 'human' (play only)"


def _int_at_least(minimum: int):
    def parse(text: str) -> int:
        value = int(text)
        if value < minimum:
            raise argparse.ArgumentTypeError(f"must be >= {minimum}, got {value}")
        return value
    return parse


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python -m chessgame", description="Minimal chess environment for RL agents.")
    sub = p.add_subparsers(dest="command", required=True)

    play = sub.add_parser("play", help="games in a window: watch AI vs AI, or play with the mouse")
    run = sub.add_parser("run", help="headless games, no window (for training)")
    for cmd, episodes in ((play, 1), (run, 100)):
        cmd.add_argument("--white", required=True, help=AGENT_HELP)
        cmd.add_argument("--black", required=True, help=AGENT_HELP)
        cmd.add_argument("--episodes", type=_int_at_least(0), default=episodes)
        cmd.add_argument("--max-plies", type=_int_at_least(1), default=400, help="cut a game off after this many half-moves (plies); 400 = 200 full moves")
        cmd.add_argument("--save-dir", help="save each finished game as JSON under DIR/run_<timestamp>/")
    play.add_argument("--delay", type=_int_at_least(0), default=300, help="ms to wait after each move")
    play.add_argument("--end-pause", type=_int_at_least(0), default=2000,
                      help="ms to keep each finished game's last position on screen")
    run.add_argument("--alternate-colors", action="store_true", help="swap white/black every other game")

    replay = sub.add_parser("replay", help="step through a saved game (Left/Right/Home/End, Esc quits)")
    replay.add_argument("path")
    return p


def _load_agents(specs) -> dict[str, Agent]:
    """One agent per distinct spec: the same spec on both sides is one shared object (self-play)."""
    try:
        return {spec: load_agent(spec) for spec in dict.fromkeys(specs)}
    except AgentSpecError as e:          # errors from the agent's own __init__ keep their traceback
        raise _UsageError(str(e)) from None


def _print_summary(s: RunSummary) -> None:
    line = (f"episodes={s.episodes} white_wins={s.white_wins} black_wins={s.black_wins} "
            f"draws={s.draws} truncated={s.truncated} stopped_early={s.stopped_early}")
    if s.save_path is not None:
        line += f" saved={s.save_path}"
    print(line)


def _run(args: argparse.Namespace) -> int:
    if "human" in (args.white, args.black):
        raise _UsageError("'human' needs a window: use 'play' instead of 'run'")
    agents = _load_agents((args.white, args.black))
    summary = run_episodes(agents[args.white], agents[args.black], args.episodes, max_plies=args.max_plies,
                           alternate_colors=args.alternate_colors, save_dir=args.save_dir)
    _print_summary(summary)
    return 0


def _play(args: argparse.Namespace) -> int:
    from . import gui

    specs = (args.white, args.black)
    agents = _load_agents(s for s in specs if s != "human")   # bad spec fails before a window opens
    view = gui.BoardView(flipped=(args.black == "human" and args.white != "human"), end_pause_ms=args.end_pause)
    try:
        if "human" in specs:
            agents["human"] = gui.HumanAgent(view)
            print("Click a piece, then its destination square. Close the window to stop.")
        summary = run_episodes(agents[args.white], agents[args.black], args.episodes, max_plies=args.max_plies,
                               save_dir=args.save_dir, view=view, delay_ms=args.delay)
        _print_summary(summary)
        if not summary.stopped_early:
            print("Close the window (or press Esc) to exit.")
            view.wait_closed()
    finally:
        view.close()
    return 0


def _replay(args: argparse.Namespace) -> int:
    from . import gui

    record = _checked(load_record, args.path)
    _checked(gui.ReplayCursor, record)       # reject an unplayable file before opening a window
    print("Right/Left: one move, Home/End: start/end, Esc or close the window: quit.")
    view = gui.BoardView()
    try:
        gui.run_replay(record, view)
    finally:
        view.close()
    return 0


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    command = {"run": _run, "play": _play, "replay": _replay}[args.command]
    try:
        return command(args)
    except _UsageError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
