from chessgame.game import ChessGame
from chessgame.records import GameRecord
FOOLS_MATE = ["f2f3", "e7e5", "g2g4", "d8h4"]

def fools_record():
    g = ChessGame()
    for m in FOOLS_MATE: g.step(m)
    return GameRecord.from_game(g, white="A", black="B")
