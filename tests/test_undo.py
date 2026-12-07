import pytest
from chessgame.game import ChessGame
FOOLS_MATE = ["f2f3", "e7e5", "g2g4", "d8h4"]

def test_undo_restores_previous_state():
    g = ChessGame(); s1 = g.step("e2e4").state; g.step("e7e5")
    assert g.undo() == "e7e5" and g.state == s1

def test_undo_reopens_finished_game():
    g = ChessGame()
    for m in FOOLS_MATE: g.step(m)
    g.undo()
    assert (g.state.is_over, g.state.result) == (False, "*") and "d8h4" in g.state.legal_moves

def test_undo_after_truncation():
    g = ChessGame(max_plies=1); g.step("e2e4"); g.undo()
    assert g.state.is_over is False

def test_undo_empty_raises_and_respects_start_fen():
    with pytest.raises(IndexError): ChessGame().undo()
    with pytest.raises(IndexError): ChessGame(fen="8/8/8/4k3/8/8/8/R3K3 w - - 0 1").undo()

def test_copy_is_independent():
    g = ChessGame(max_plies=7); c = g.copy(); c.step("e2e4")
    assert g.state.ply == 0 and c.state.ply == 1 and c.max_plies == 7

def test_move_stack():
    g = ChessGame(); g.step("e2e4"); g.step("e7e5")
    ms = g.move_stack; ms.append("x")
    assert g.move_stack == ["e2e4", "e7e5"]
