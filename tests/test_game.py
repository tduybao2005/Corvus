import chess, pytest
from chessgame.game import ChessGame, IllegalMoveError, GameOverError

FOOLS_MATE = ["f2f3", "e7e5", "g2g4", "d8h4"]

def play(g, moves):
    r = None
    for m in moves: r = g.step(m)
    return r

def test_initial_state():
    s = ChessGame().state
    assert s.board[0] == ("r","n","b","q","k","b","n","r")
    assert s.board[6] == ("P",)*8 and s.board[7][4] == "K" and s.board[4] == (".",)*8
    assert (s.turn, s.castling, s.en_passant) == ("w", (True,)*4, None)
    assert (s.halfmove_clock, s.fullmove_number, s.ply) == (0, 1, 0)
    assert len(s.legal_moves) == 20 and "e2e4" in s.legal_moves
    assert (s.in_check, s.last_move, s.is_over, s.result, s.termination) == (False, None, False, "*", None)
    assert s.fen == chess.STARTING_FEN

def test_step_updates_state():
    r = ChessGame().step("e2e4")
    assert r.state.board[4][4] == "P" and r.state.board[6][4] == "."
    assert (r.state.turn, r.state.ply, r.state.last_move, r.state.en_passant) == ("b", 1, "e2e4", None)
    assert (r.reward, r.terminated, r.truncated) == (0.0, False, False)

def test_en_passant_only_when_capturable():
    g = ChessGame(fen="rnbqkbnr/ppp1pppp/8/8/3p4/8/PPPPPPPP/RNBQKBNR w KQkq - 0 3")
    s = g.step("e2e4").state
    assert s.en_passant == "e3" and "d4e3" in s.legal_moves

def test_fools_mate_terminates():
    r = play(ChessGame(), FOOLS_MATE)
    assert (r.reward, r.terminated, r.truncated) == (1.0, True, False)
    s = r.state
    assert (s.is_over, s.result, s.termination, s.legal_moves, s.in_check) == (True, "0-1", "checkmate", (), True)

def test_step_after_game_over_raises():
    g = ChessGame(); play(g, FOOLS_MATE)
    with pytest.raises(GameOverError): g.step("a2a3")

@pytest.mark.parametrize("bad", ["e2e5", "zz", "", None, "e7e8q"])
def test_illegal_move_raises(bad):
    g = ChessGame()
    with pytest.raises(IllegalMoveError): g.step(bad)
    assert g.state.ply == 0

@pytest.mark.parametrize("fen,term,result", [
    ("7k/5Q2/6K1/8/8/8/8/8 b - - 0 1", "stalemate", "1/2-1/2"),
    ("8/8/8/4k3/8/8/8/4K3 w - - 0 1", "insufficient_material", "1/2-1/2"),
])
def test_terminal_start_position(fen, term, result):
    s = ChessGame(fen=fen).state
    assert (s.is_over, s.termination, s.result, s.legal_moves) == (True, term, result, ())

def test_fifty_move_rule():
    s = ChessGame(fen="8/8/8/4k3/8/8/8/R3K3 w - - 99 80").step("a1a2").state
    assert (s.termination, s.result) == ("fifty_moves", "1/2-1/2")

def test_threefold_repetition_on_third_occurrence_only():
    g = ChessGame(); cycle = ["g1f3", "g8f6", "f3g1", "f6g8"]
    play(g, cycle + cycle[:3])
    assert g.state.is_over is False
    r = g.step(cycle[3])
    assert (r.terminated, r.state.termination, r.state.result) == (True, "threefold_repetition", "1/2-1/2")

def test_max_plies_truncates():
    g = ChessGame(max_plies=2); g.step("e2e4"); r = g.step("e7e5")
    assert (r.terminated, r.truncated, r.reward) == (False, True, 0.0)
    assert (r.state.is_over, r.state.result, r.state.termination, r.state.legal_moves) == (True, "*", "max_plies", ())

def test_reset():
    g = ChessGame(); g.step("e2e4")
    assert g.reset().ply == 0 and g.state.fen == chess.STARTING_FEN
    fen = "8/8/8/4k3/8/8/8/R3K3 w - - 0 1"
    g.reset(fen); g.step("a1a2")
    assert g.reset().fen == fen and g.start_fen == fen

def test_invalid_args():
    with pytest.raises(ValueError): ChessGame(fen="not a fen")
    with pytest.raises(ValueError): ChessGame(max_plies=0)

@pytest.mark.parametrize("bad", ["e1h1", "e1a1", "E1G1"])
def test_only_listed_legal_moves_are_accepted(bad):
    g = ChessGame(fen="r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1")
    with pytest.raises(IllegalMoveError): g.step(bad)
    assert g.step("e1g1").state.last_move == "e1g1"
