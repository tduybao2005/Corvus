"""Agent base class (subclass it for your model), RandomAgent, and load_agent for the CLI."""
from __future__ import annotations

import importlib
import random
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .records import GameRecord
    from .state import GameState, Transition


class AgentSpecError(ValueError):
    """The agent spec cannot be resolved (unknown name, import failure, missing class)."""


class Agent:
    """Subclass and override select_move; on_step / on_episode_end are optional learning hooks."""

    @property
    def name(self) -> str:
        return getattr(self, "_name", None) or type(self).__name__

    @name.setter
    def name(self, value: str) -> None:
        self._name = value

    def select_move(self, state: GameState) -> str:
        """Return one of state.legal_moves (UCI)."""
        raise NotImplementedError(f"{type(self).__name__}.select_move")

    def on_step(self, transition: Transition) -> None:
        """Called after each move this agent played."""

    def on_episode_end(self, record: GameRecord, colors: tuple[str, ...]) -> None:
        """Called once per finished game; colors are the sides this agent played ("w", "b" or both)."""


class RandomAgent(Agent):
    def __init__(self, seed: int | None = None):
        self._rng = random.Random(seed)

    def select_move(self, state: GameState) -> str:
        return self._rng.choice(state.legal_moves)


def load_agent(spec: str) -> Agent:
    """"random" or "module.path:ClassName" (class is created with no arguments).

    Spec problems raise AgentSpecError; errors raised by the class's own __init__ propagate unchanged.
    """
    if spec == "random":
        return RandomAgent()
    module_name, sep, attr = spec.partition(":")
    if not sep or not module_name or not attr:
        raise AgentSpecError(f"unknown agent {spec!r}: use 'random' or 'module.path:ClassName'")
    try:
        module = importlib.import_module(module_name)
    except ImportError as e:
        raise AgentSpecError(f"cannot import {module_name!r} for agent {spec!r}: {e}") from e
    cls = getattr(module, attr, None)
    if cls is None:
        raise AgentSpecError(f"module {module_name!r} has no {attr!r}")
    if not callable(cls):
        raise AgentSpecError(f"{spec!r} is not a class")
    agent = cls()
    if not callable(getattr(agent, "select_move", None)):
        raise AgentSpecError(f"{spec!r} has no select_move(state) method")
    return agent
