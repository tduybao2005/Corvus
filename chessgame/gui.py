"""pygame board: watching games, human input by mouse, and replaying saved games.

Only this module and __main__ import pygame; headless training never loads it.
"""
from __future__ import annotations

import io
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402

from .agents import Agent  # noqa: E402
from .records import GameRecord, ReplayCursor  # noqa: E402
from .runner import StopRun  # noqa: E402
from .state import GameState  # noqa: E402

SQUARE_PX = 80
BOARD_PX = 8 * SQUARE_PX
STATUS_PX = 40

_FILES = "abcdefgh"
_LIGHT, _DARK = (238, 238, 210), (118, 150, 86)
_LAST_LIGHT, _LAST_DARK = (246, 246, 130), (186, 202, 68)
_SELECTED = (100, 160, 230)
_CHECK = (220, 40, 40)
_DOT = (60, 60, 60)
_STATUS_BG, _STATUS_FG = (40, 40, 40), (230, 230, 230)
_WHITE_PIECE, _BLACK_PIECE = (245, 245, 245), (25, 25, 25)

# Unicode chess symbols: a white piece is the filled shape in white with the outline shape on top.
_FILLED = dict(zip("kqrbnp", "\u265a\u265b\u265c\u265d\u265e\u265f"))   # ♚♛♜♝♞♟
_OUTLINE = dict(zip("kqrbnp", "\u2654\u2655\u2656\u2657\u2658\u2659"))  # ♔♕♖♗♘♙
_ALL_GLYPHS = "".join(_FILLED.values()) + "".join(_OUTLINE.values())
PIECES_DIR = Path(__file__).parent / "assets" / "pieces" / "cburnett"
PIECE_FONT_NAMES = ("dejavusans", "freeserif", "symbola", "notosanssymbols2", "segoeuisymbol", "applesymbols")


def load_piece_images(size: int, directory: str | Path = PIECES_DIR) -> dict[str, pygame.Surface] | None:
    """The 12 piece SVGs (wK.svg ... bP.svg) drawn at size x size px, keyed by board letter ("K", "p", ...).

    None if a file is missing or this pygame cannot read SVG.
    """
    images = {}
    for letter in "KQRBNPkqrbnp":
        path = Path(directory) / f"{'w' if letter.isupper() else 'b'}{letter.upper()}.svg"
        try:
            svg = path.read_text(encoding="utf-8")
        except OSError:
            return None
        root = re.search(r"<svg\b[^>]*>", svg)
        if root is None:
            return None
        sized = re.sub(r'\s(width|height)="[^"]*"', "", root.group(0))
        sized = sized.replace("<svg", f'<svg width="{size}" height="{size}"', 1)
        try:
            images[letter] = pygame.image.load(io.BytesIO(svg.replace(root.group(0), sized, 1).encode()), "piece.svg")
        except pygame.error:
            return None
    return images


def font_has_chess_glyphs(path: str) -> bool:
    """True if the font file draws all 12 chess symbols (missing glyphs all render as the same box)."""
    pygame.font.init()
    try:
        font = pygame.font.Font(path, 40)
    except (OSError, pygame.error):
        return False
    renders = {pygame.image.tobytes(font.render(g, True, (0, 0, 0)), "RGBA") for g in _ALL_GLYPHS}
    return len(renders) == len(_ALL_GLYPHS)


def find_piece_font(names: tuple[str, ...] | list[str] = PIECE_FONT_NAMES, use_fc_match: bool = True) -> str | None:
    """Path of an installed font with chess symbols, or None (the board then draws letters in circles)."""
    pygame.font.init()
    candidates: list[str | None] = []
    if use_fc_match and shutil.which("fc-match"):
        charset = " ".join(f"{ord(g):x}" for g in _ALL_GLYPHS)
        try:
            out = subprocess.run(["fc-match", "-f", "%{file}", f":charset={charset}"],
                                 capture_output=True, text=True, timeout=5).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            out = ""
        candidates.append(out or None)
    candidates += [pygame.font.match_font(name) for name in names]
    for path in candidates:
        if path and font_has_chess_glyphs(path):
            return path
    return None


def square_at(x: int, y: int, flipped: bool = False) -> str | None:
    """Board square under pixel (x, y), or None outside the board (status bar included)."""
    if not (0 <= x < BOARD_PX and 0 <= y < BOARD_PX):
        return None
    c, r = x // SQUARE_PX, y // SQUARE_PX
    if flipped:
        c, r = 7 - c, 7 - r
    return f"{_FILES[c]}{8 - r}"


def _square_rect(square: str, flipped: bool) -> pygame.Rect:
    c, r = _FILES.index(square[0]), 8 - int(square[1])
    if flipped:
        c, r = 7 - c, 7 - r
    return pygame.Rect(c * SQUARE_PX, r * SQUARE_PX, SQUARE_PX, SQUARE_PX)


def status_text(state: GameState) -> str:
    if state.is_over:
        return f"{state.result} ({state.termination})"
    side = "White" if state.turn == "w" else "Black"
    check = " (check)" if state.in_check else ""
    return f"{side} to move{check} | ply {state.ply}"


class MoveSelector:
    """Two-click move input. A pawn reaching the last rank always becomes a queen."""

    def __init__(self) -> None:
        self.selected: str | None = None

    def click(self, square: str, state: GameState) -> str | None:
        if self.selected is not None:
            for move in (self.selected + square, self.selected + square + "q"):
                if move in state.legal_moves:
                    self.selected = None
                    return move
        self.selected = square if any(m[:2] == square for m in state.legal_moves) else None
        return None


class BoardView:
    """A 640x680 window: board on top, one status line below. Satisfies runner.Viewer.

    Pieces are the cburnett SVG images in assets/pieces; if this pygame cannot read SVG, the chess
    symbols of an installed font (e.g. DejaVu Sans); failing both, letters in circles.
    """

    def __init__(self, flipped: bool = False, end_pause_ms: int = 0):
        pygame.display.init()
        pygame.font.init()
        self.flipped = flipped
        self.end_pause_ms = end_pause_ms     # extra time on a finished game's last position
        self._clicks: list[tuple[int, int]] = []
        self.screen = pygame.display.set_mode((BOARD_PX, BOARD_PX + STATUS_PX))
        pygame.display.set_caption("chessgame")
        self._piece_font = pygame.font.Font(None, 46)
        # Piece drawing, best first: SVG images ("images"), font chess symbols ("glyphs"), letters in circles.
        self.piece_font_path: str | None = None
        self._piece_images: dict[str, list[pygame.Surface]] | None = None
        images = load_piece_images(int(SQUARE_PX * 0.9))
        if images is not None:
            self.piece_style = "images"
            self._piece_images = {p: [img.convert_alpha()] for p, img in images.items()}
        elif (font_path := find_piece_font()) is not None:
            self.piece_style = "glyphs"
            self.piece_font_path = font_path
            font = pygame.font.Font(font_path, int(SQUARE_PX * 0.78))
            self._piece_images = {}
            for k in "kqrbnp":
                self._piece_images[k.upper()] = [font.render(_FILLED[k], True, _WHITE_PIECE),
                                                 font.render(_OUTLINE[k], True, _BLACK_PIECE)]
                self._piece_images[k] = [font.render(_FILLED[k], True, _BLACK_PIECE)]
        else:
            self.piece_style = "letters"
        self._label_font = pygame.font.Font(None, 18)
        self._status_font = pygame.font.Font(None, 28)
        self._selector = MoveSelector()

    def show(self, state: GameState, delay_ms: int = 0) -> None:
        """Draw state, then keep the window responsive for delay_ms (at least end_pause_ms once the game
        is over). Clicks made while this position is on screen are kept for the next wait_for_move;
        older ones are dropped. Closing the window raises StopRun."""
        self._pump(None)                     # input from before this position appeared: only QUIT counts
        self._clicks.clear()
        self.draw(state)
        wait_ms = max(delay_ms, self.end_pause_ms) if state.is_over else delay_ms
        deadline = time.monotonic() + max(0, wait_ms) / 1000
        while True:
            self._pump(self._clicks)
            if time.monotonic() >= deadline:
                return
            time.sleep(0.01)

    def wait_for_move(self, state: GameState) -> str:
        """Block until the user clicks a legal move. Closing the window raises StopRun."""
        self._selector.selected = None
        pending, self._clicks = self._clicks, []
        for pos in pending:                  # clicks already made while show() was waiting
            move = self._click(pos, state)
            if move is not None:
                return move
        self.draw(state)
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    raise StopRun
                if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    move = self._click(event.pos, state)
                    if move is not None:
                        return move
                    self.draw(state)
            time.sleep(0.01)

    def _click(self, pos: tuple[int, int], state: GameState) -> str | None:
        square = square_at(*pos, flipped=self.flipped)
        return None if square is None else self._selector.click(square, state)

    def _pump(self, clicks: list[tuple[int, int]] | None) -> None:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                raise StopRun
            if clicks is not None and event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                clicks.append(event.pos)
                del clicks[:-16]             # nobody reads them when no human plays: keep it bounded

    def draw(self, state: GameState, status: str | None = None) -> None:
        scr = self.screen
        selected = self._selector.selected
        last = {state.last_move[:2], state.last_move[2:4]} if state.last_move else set()
        king = "K" if state.turn == "w" else "k"
        for r in range(8):
            for c in range(8):
                square = f"{_FILES[c]}{8 - r}"
                rect = _square_rect(square, self.flipped)
                light = (r + c) % 2 == 0
                color = (_LAST_LIGHT if light else _LAST_DARK) if square in last else (_LIGHT if light else _DARK)
                if square == selected:
                    color = _SELECTED
                pygame.draw.rect(scr, color, rect)
                piece = state.board[r][c]
                if piece != "." and self._piece_images is not None:
                    if state.in_check and piece == king:
                        pygame.draw.circle(scr, _CHECK, rect.center, int(SQUARE_PX * 0.42))
                    for image in self._piece_images[piece]:
                        scr.blit(image, image.get_rect(center=rect.center))
                elif piece != ".":
                    white = piece.isupper()
                    radius = int(SQUARE_PX * 0.38)
                    pygame.draw.circle(scr, _WHITE_PIECE if white else _BLACK_PIECE, rect.center, radius)
                    ring = _CHECK if state.in_check and piece == king else (_BLACK_PIECE if white else _WHITE_PIECE)
                    pygame.draw.circle(scr, ring, rect.center, radius, width=4 if ring == _CHECK else 2)
                    text = self._piece_font.render(piece.upper(), True, _BLACK_PIECE if white else _WHITE_PIECE)
                    scr.blit(text, text.get_rect(center=rect.center))
                if rect.left == 0:
                    scr.blit(self._label_font.render(square[1], True, _DOT), (rect.left + 3, rect.top + 3))
                if rect.bottom == BOARD_PX:
                    label = self._label_font.render(square[0], True, _DOT)
                    scr.blit(label, label.get_rect(bottomright=(rect.right - 3, rect.bottom - 2)))
        if selected:
            for move in state.legal_moves:
                if move[:2] == selected:
                    pygame.draw.circle(scr, _DOT, _square_rect(move[2:4], self.flipped).center, SQUARE_PX // 9)
        pygame.draw.rect(scr, _STATUS_BG, (0, BOARD_PX, BOARD_PX, STATUS_PX))
        text = self._status_font.render(status or status_text(state), True, _STATUS_FG)
        scr.blit(text, text.get_rect(midleft=(12, BOARD_PX + STATUS_PX // 2)))
        pygame.display.flip()

    def wait_closed(self) -> None:
        """Keep the last drawn position on screen until the window is closed or Esc is pressed."""
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE):
                    return
            time.sleep(0.01)

    def close(self) -> None:
        pygame.display.quit()


class HumanAgent(Agent):
    """Moves come from mouse clicks on a BoardView."""

    def __init__(self, view: BoardView):
        self.view = view
        self.name = "Human"

    def select_move(self, state: GameState) -> str:
        return self.view.wait_for_move(state)


def run_replay(record: GameRecord, view: BoardView) -> int:
    """Step through a saved game: Right/Left one move, Home/End jump. Esc or closing returns the position."""
    cursor = ReplayCursor(record)
    pygame.display.set_caption(f"{record.white} (white) vs {record.black} (black)")
    result = f"{record.result} ({record.termination})" if record.termination else record.result
    keys = {pygame.K_RIGHT: cursor.forward, pygame.K_LEFT: cursor.back,
            pygame.K_HOME: cursor.to_start, pygame.K_END: cursor.to_end}
    dirty = True
    while True:
        if dirty:
            view.draw(cursor.state, status=f"ply {cursor.position}/{cursor.length} | {result}")
            dirty = False
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return cursor.position
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    return cursor.position
                if event.key in keys:
                    keys[event.key]()
                    dirty = True
        time.sleep(0.01)
