import pytest
from chessgame.agents import Agent, RandomAgent
from chessgame.game import IllegalMoveError
from chessgame.runner import run_episodes, StopRun

class Counting(RandomAgent):
    def __init__(self, seed=0):
        super().__init__(seed); self.steps = 0; self.ends = []; self.first_plies = []
    def select_move(self, s):
        if s.ply in (0, 1): self.first_plies.append(s.ply)
        return super().select_move(s)
    def on_step(self, t): self.steps += 1
    def on_episode_end(self, rec, colors): self.ends.append((len(rec.moves), colors))

class Scripted(Agent):
    def __init__(self, moves): self.moves = iter(moves); self.last = None
    def select_move(self, s): return next(self.moves)
    def on_step(self, t): self.last = t

class Bad(Agent):
    def select_move(self, s): return "e2e5"

class FakeView:
    def __init__(self, stop_at=None): self.n = 0; self.stop_at = stop_at
    def show(self, state, delay_ms):
        self.n += 1
        if self.n == self.stop_at: raise StopRun

def test_runs_n_episodes_and_counts():
    s = run_episodes(RandomAgent(1), RandomAgent(2), 5, max_plies=40)
    assert s.episodes == 5 and s.white_wins + s.black_wins + s.draws + s.truncated == 5 and not s.stopped_early

def test_self_play_hooks():
    a = Counting(); run_episodes(a, a, 3, max_plies=10)
    assert [c for _, c in a.ends] == [("w", "b")] * 3
    assert a.steps == sum(n for n, _ in a.ends)

def test_separate_agents_hooks_and_auto_reset():
    w, b = Counting(1), Counting(2); run_episodes(w, b, 3, max_plies=11)
    assert [c for _, c in w.ends] == [("w",)] * 3 and [c for _, c in b.ends] == [("b",)] * 3
    assert w.first_plies == [0] * 3 and b.first_plies == [1] * 3
    assert w.steps == sum((n + 1) // 2 for n, _ in w.ends)

def test_alternate_colors(tmp_path):
    from chessgame.records import load_record
    class A(RandomAgent): pass
    class B(RandomAgent): pass
    s = run_episodes(A(), B(), 2, max_plies=4, alternate_colors=True, save_dir=tmp_path)
    recs = [load_record(p) for p in sorted(s.save_path.glob("*.json"))]
    assert [(r.white, r.black) for r in recs] == [("A", "B"), ("B", "A")]

def test_transition_and_win_count():
    b = Scripted(["e7e5", "d8h4"])
    s = run_episodes(Scripted(["f2f3", "g2g4"]), b, 1)
    t = b.last
    assert (t.move, t.reward, t.terminated, t.next_state.termination, t.state.ply) == ("d8h4", 1.0, True, "checkmate", 3)
    assert s.black_wins == 1

def test_illegal_agent_move_names_agent():
    with pytest.raises(IllegalMoveError, match="Bad.*e2e5"): run_episodes(Bad(), RandomAgent(), 1)

def test_each_run_gets_own_folder(tmp_path):
    s1 = run_episodes(RandomAgent(1), RandomAgent(2), 2, max_plies=6, save_dir=tmp_path)
    s2 = run_episodes(RandomAgent(1), RandomAgent(2), 2, max_plies=6, save_dir=tmp_path)
    assert s1.save_path != s2.save_path
    assert len(list(tmp_path.glob("run_*/game_*.json"))) == 4

def test_view_shown_after_reset_and_every_move():
    v = FakeView(); a = Counting(); run_episodes(a, a, 2, max_plies=6, view=v)
    assert v.n == sum(1 + n for n, _ in a.ends)

def test_stop_run_from_view(tmp_path):
    v = FakeView(stop_at=10)    # ván 1: 1+6 lần show; dừng giữa ván 2
    s = run_episodes(RandomAgent(1), RandomAgent(2), 5, max_plies=6, view=v, save_dir=tmp_path)
    assert (s.episodes, s.stopped_early) == (1, True)
    assert len(list(tmp_path.glob("run_*/game_*.json"))) == 1

def test_same_timestamp_still_gets_new_folder(tmp_path, monkeypatch):
    import datetime as dt, chessgame.runner as runner
    class Frozen(dt.datetime):
        @classmethod
        def now(cls, tz=None): return cls(2026, 1, 1, 12, 0, 0, 0)
    monkeypatch.setattr(runner, "datetime", Frozen)
    paths = {run_episodes(RandomAgent(), RandomAgent(), 1, max_plies=2, save_dir=tmp_path).save_path for _ in range(3)}
    assert len(paths) == 3 and len(list(tmp_path.glob("run_*/game_*.json"))) == 3

class EndView:
    def __init__(self): self.n = 0
    def show(self, state, delay_ms):
        self.n += 1
        if state.is_over: raise StopRun

def test_closing_on_final_position_keeps_the_game(tmp_path):
    w, b = Counting(1), Counting(2)
    s = run_episodes(w, b, 3, max_plies=2, view=EndView(), save_dir=tmp_path)
    assert (s.episodes, s.truncated, s.stopped_early) == (1, 1, True)
    assert len(list(tmp_path.glob("run_*/game_*.json"))) == 1
    assert len(w.ends) == len(b.ends) == 1

def test_stop_in_end_hooks_still_runs_both_and_keeps_game():
    class StopOnEnd(Counting):
        def on_episode_end(self, rec, colors): super().on_episode_end(rec, colors); raise StopRun
    w, b = StopOnEnd(1), Counting(2)
    s = run_episodes(w, b, 3, max_plies=2)
    assert (s.episodes, s.stopped_early, len(w.ends), len(b.ends)) == (1, True, 1, 1)
