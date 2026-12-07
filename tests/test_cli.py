import pygame, pytest
from chessgame.__main__ import main
from chessgame.gui import BoardView, run_replay
from chessgame.runner import StopRun
from tests.helpers import fools_record

def test_run_headless(capsys, tmp_path):
    assert main(["run", "--white", "random", "--black", "random", "--episodes", "3", "--max-plies", "20", "--save-dir", str(tmp_path)]) == 0
    assert "episodes=3" in capsys.readouterr().out
    assert len(list(tmp_path.glob("run_*/game_*.json"))) == 3

@pytest.mark.parametrize("spec", ["human", "nope"])
def test_run_rejects_bad_agent(capsys, spec):
    assert main(["run", "--white", spec, "--black", "random"]) == 2
    assert capsys.readouterr().err

def test_replay_bad_path(tmp_path):
    assert main(["replay", str(tmp_path / "missing.json")]) == 2

def test_play_ai_vs_ai_window():
    assert main(["play", "--white", "random", "--black", "random", "--max-plies", "6", "--delay", "0"]) == 0

def test_play_window_closed_exits_zero(capsys, monkeypatch):
    def closed(self, state): raise StopRun   # QUIT → StopRun đã test ở Task 6
    monkeypatch.setattr(BoardView, "wait_for_move", closed)
    assert main(["play", "--white", "human", "--black", "random"]) == 0
    assert "stopped_early=True" in capsys.readouterr().out

def test_run_replay_keys():
    v = BoardView(); pygame.event.clear()
    for k in [pygame.K_RIGHT]*3 + [pygame.K_LEFT, pygame.K_ESCAPE]:
        pygame.event.post(pygame.event.Event(pygame.KEYDOWN, key=k))
    assert run_replay(fools_record(), v) == 2; v.close()

from chessgame.agents import RandomAgent

class Probe(RandomAgent):
    instances = []
    def __init__(self):
        super().__init__(0); self.colors = []; Probe.instances.append(self)
    def on_episode_end(self, rec, colors): self.colors.append(colors)

def test_same_spec_is_one_self_play_agent():
    Probe.instances.clear()
    assert main(["run", "--white", "tests.test_cli:Probe", "--black", "tests.test_cli:Probe", "--episodes", "2", "--max-plies", "4"]) == 0
    assert len(Probe.instances) == 1 and Probe.instances[0].colors == [("w", "b")] * 2

def test_human_game_holds_final_position_until_closed(capsys, monkeypatch):
    moves = iter(["f2f3", "e7e5", "g2g4", "d8h4"])
    monkeypatch.setattr(BoardView, "wait_for_move", lambda self, state: next(moves))
    monkeypatch.setattr(BoardView, "show", lambda self, state, delay_ms=0: None)
    seen, real_close = {}, BoardView.close
    def close(self): seen["quit_pending"] = pygame.event.peek(pygame.QUIT); real_close(self)
    monkeypatch.setattr(BoardView, "close", close)
    pygame.display.init(); pygame.event.clear(); pygame.event.post(pygame.event.Event(pygame.QUIT))
    assert main(["play", "--white", "human", "--black", "human"]) == 0
    out = capsys.readouterr().out
    assert "black_wins=1" in out and "stopped_early=False" in out
    assert seen["quit_pending"] is False      # the window stayed open until the user closed it

class Crashing(RandomAgent):
    def select_move(self, s): raise ValueError("bug inside the user's model")

def test_errors_from_agent_code_keep_their_traceback():
    with pytest.raises(ValueError, match="user's model"):
        main(["run", "--white", "tests.test_cli:Crashing", "--black", "random", "--episodes", "1"])

class BrokenInit(RandomAgent):
    def __init__(self): raise ValueError("bad layer size 0")

def test_error_in_agent_constructor_keeps_traceback():
    with pytest.raises(ValueError, match="bad layer size"):
        main(["run", "--white", "tests.test_cli:BrokenInit", "--black", "random", "--episodes", "1"])

def test_max_plies_help_says_half_moves(capsys):
    with pytest.raises(SystemExit): main(["run", "--help"])
    assert "half-moves" in capsys.readouterr().out
