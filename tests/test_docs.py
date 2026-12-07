from dataclasses import fields
from pathlib import Path
from chessgame.state import GameState, StepResult, Transition
from chessgame.records import GameRecord
from chessgame.runner import RunSummary

DOC = (Path(__file__).parent.parent / "docs" / "INPUTS.md").read_text(encoding="utf-8")

def test_inputs_doc_mentions_every_field():
    missing = [f"{c.__name__}.{f.name}" for c in (GameState, StepResult, Transition, GameRecord, RunSummary)
               for f in fields(c) if f"`{f.name}`" not in DOC]
    assert missing == []

def test_inputs_doc_mentions_api():
    for name in ["select_move", "on_step", "on_episode_end", "reset", "step", "undo", "copy", "run_episodes", "ReplayCursor"]:
        assert f"`{name}" in DOC, name

def test_python_snippets_compile():
    import re
    for i, block in enumerate(re.findall(r"```python\n(.*?)```", DOC, re.S)):
        compile(block, f"INPUTS.md python block {i}", "exec")

def test_max_plies_documented_as_half_moves():
    line = next(l for l in DOC.splitlines() if "`--max-plies N`" in l)
    assert "nửa nước" in line
