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

import os
from pathlib import Path
from chessgame import gui

DEJAVU = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")

def test_font_check_rejects_fonts_without_chess_glyphs():
    pygame.font.init()
    default = os.path.join(os.path.dirname(pygame.__file__), pygame.font.get_default_font())
    assert gui.font_has_chess_glyphs(default) is False
    assert gui.font_has_chess_glyphs("/no/such/font.ttf") is False

def test_find_piece_font_unknown_names_gives_none():
    assert gui.find_piece_font(["no_such_font_xyz"], use_fc_match=False) is None

def test_piece_images_load_at_requested_size():
    imgs = gui.load_piece_images(72)
    assert set(imgs) == set("KQRBNPkqrbnp")
    assert {img.get_size() for img in imgs.values()} == {(72, 72)}

def test_piece_images_missing_dir_gives_none(tmp_path):
    assert gui.load_piece_images(72, directory=tmp_path) is None

def test_board_view_uses_piece_images():
    v = BoardView()
    assert v.piece_style == "images"
    v.draw(ChessGame().state); v.close()

@pytest.mark.skipif(not DEJAVU.exists(), reason="needs DejaVu Sans")
def test_board_view_falls_back_to_font_glyphs(monkeypatch):
    monkeypatch.setattr(gui, "load_piece_images", lambda *a, **k: None)
    v = BoardView()
    assert v.piece_style == "glyphs" and gui.font_has_chess_glyphs(v.piece_font_path)
    v.draw(ChessGame().state); v.close()

def test_board_view_falls_back_to_letters(monkeypatch):
    monkeypatch.setattr(gui, "load_piece_images", lambda *a, **k: None)
    monkeypatch.setattr(gui, "find_piece_font", lambda *a, **k: None)
    v = BoardView()
    assert v.piece_style == "letters"
    v.draw(ChessGame(fen="4k3/8/8/8/8/8/8/R3K2q w Q - 0 1").state); v.close()   # white in check

import threading, time

def test_clicks_during_delay_are_kept_older_clicks_dropped():
    v = BoardView(); pygame.event.clear(); st = ChessGame().state
    click("e2"); click("e4")                                  # made before this position was shown
    later = threading.Timer(0.05, lambda: (click("d2"), click("d4")))
    guard = threading.Timer(2.0, lambda: pygame.event.post(pygame.event.Event(pygame.QUIT)))
    later.start(); guard.start()
    try:
        v.show(st, 300); later.join()
        assert HumanAgent(v).select_move(st) == "d2d4"
    finally:
        guard.cancel(); v.close()

def test_end_pause_holds_finished_position_only():
    v = BoardView(end_pause_ms=200)
    over = ChessGame(fen="7k/5Q2/6K1/8/8/8/8/8 b - - 0 1").state       # stalemate
    t = time.monotonic(); v.show(over, 0); assert time.monotonic() - t >= 0.2
    t = time.monotonic(); v.show(ChessGame().state, 0); assert time.monotonic() - t < 0.15
    v.close()
