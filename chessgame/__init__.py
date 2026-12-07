"""Minimal chess environment for reinforcement learning. Model inputs: docs/INPUTS.md."""
from .agents import Agent, AgentSpecError, RandomAgent, load_agent
from .game import ChessGame, GameOverError, IllegalMoveError
from .records import GameRecord, ReplayCursor, load_record, save_record
from .runner import RunSummary, StopRun, Viewer, run_episodes
from .state import GameState, StepResult, Transition

__all__ = [
    "Agent", "AgentSpecError", "RandomAgent", "load_agent",
    "ChessGame", "GameOverError", "IllegalMoveError",
    "GameRecord", "ReplayCursor", "load_record", "save_record",
    "RunSummary", "StopRun", "Viewer", "run_episodes",
    "GameState", "StepResult", "Transition",
]
