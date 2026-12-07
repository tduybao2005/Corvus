import subprocess, sys, pygame, pytest
from chessgame.game import ChessGame
from chessgame.runner import StopRun
from chessgame.gui import square_at, MoveSelector, BoardView, HumanAgent, SQUARE_PX as S

def center(sq): return ("abcdefgh".index(sq[0]) * S + S // 2, (8 - int(sq[1])) * S + S // 2)
def click(sq): pygame.event.post(pygame.event.Event(pygame.MOUSEBUTTONDOWN, pos=center(sq), button=1))

def test_square_at():
    assert square_at(0, 0) == "a8" and square_at(639, 639) == "h1" and square_at(4*S+1, 6*S+1) == "e2"
    assert square_at(0, 0, flipped=True) == "h1"
    assert square_at(700, 10) is None and square_at(10, 650) is None

def test_move_selector():
    st, m = ChessGame().state, MoveSelector()
    assert m.click("e4", st) is None and m.selected is None
    assert m.click("e2", st) is None and m.selected == "e2"
    assert m.click("d2", st) is None and m.selected == "d2"
    assert m.click("d5", st) is None and m.selected is None
    m.click("e2", st); assert m.click("e4", st) == "e2e4" and m.selected is None

def test_promotion_click_auto_queen():
    st, m = ChessGame(fen="8/4P3/8/8/8/8/k7/4K3 w - - 0 1").state, MoveSelector()
    m.click("e7", st); assert m.click("e8", st) == "e7e8q"

def test_human_agent_reads_mouse():
    v = BoardView(); pygame.event.clear(); click("e2"); click("e4")
    assert HumanAgent(v).select_move(ChessGame().state) == "e2e4"; v.close()

@pytest.mark.parametrize("call", ["show", "wait_for_move"])
def test_show_raises_stoprun_on_quit(call):
    v = BoardView(); pygame.event.clear(); pygame.event.post(pygame.event.Event(pygame.QUIT))
    with pytest.raises(StopRun): getattr(v, call)(ChessGame().state)
    v.close()

def test_headless_modules_do_not_import_pygame():
    out = subprocess.run([sys.executable, "-c",
        "import sys, chessgame, chessgame.runner, chessgame.records, chessgame.agents; print('pygame' in sys.modules)"],
        capture_output=True, text=True, check=True).stdout.strip()
    assert out == "False"
