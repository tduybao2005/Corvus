import pytest
from chessgame.records import save_record, load_record, ReplayCursor
from tests.helpers import FOOLS_MATE, fools_record

def test_from_game_and_roundtrip(tmp_path):
    rec = fools_record()
    assert (rec.moves, rec.result, rec.termination, rec.white, rec.black) == (FOOLS_MATE, "0-1", "checkmate", "A", "B")
    p = save_record(rec, tmp_path / "new_dir", 3)
    assert p.name == "game_000003.json" and load_record(p) == rec

def test_save_never_overwrites(tmp_path):
    save_record(fools_record(), tmp_path, 1)
    with pytest.raises(FileExistsError): save_record(fools_record(), tmp_path, 1)

@pytest.mark.parametrize("content", ["{}", "not json"])
def test_load_bad_file(tmp_path, content):
    p = tmp_path / "bad.json"; p.write_text(content)
    with pytest.raises(ValueError, match="bad.json"): load_record(p)

def test_replay_cursor_navigation():
    c = ReplayCursor(fools_record())
    assert (c.position, c.length, c.state.ply) == (0, 4, 0)
    assert all(c.forward() for _ in range(4)) and c.forward() is False
    assert c.state.termination == "checkmate"
    assert c.back() and c.position == 3
    c.to_start(); assert c.position == 0 and c.back() is False
    c.to_end(); assert c.position == 4

def test_replay_cursor_rejects_illegal_record():
    rec = fools_record(); rec.moves = ["e2e5"]
    with pytest.raises(ValueError): ReplayCursor(rec)

import json
from dataclasses import asdict

@pytest.mark.parametrize("field,value", [("moves", None), ("moves", "e2e4"), ("moves", [1]),
                                         ("start_fen", 5), ("termination", 3), ("white", None)])
def test_load_rejects_wrong_field_types(tmp_path, field, value):
    data = asdict(fools_record()); data[field] = value
    p = tmp_path / "bad.json"; p.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="bad.json"): load_record(p)
