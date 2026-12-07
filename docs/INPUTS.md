# INPUTS — biến nào ở đâu để làm input cho model

Tài liệu này liệt kê mọi dữ liệu game đưa ra cho model RL: tên biến, kiểu, ý nghĩa, ví dụ, và **def/class nào sinh ra nó**.
Game chỉ đưa **state thô** (chuỗi, tuple, bool, int), không encode tensor. Encode thế nào là việc của model.

Mục lục:
1. [Cài & chạy](#1-cài--chạy)
2. [Luồng dữ liệu](#2-luồng-dữ-liệu)
3. [Bảng từng class](#3-bảng-từng-class)
4. [Quy ước](#4-quy-ước)
5. [Chỗ cắm code của m](#5-chỗ-cắm-code-của-m)
6. [Dùng cho tìm kiếm cây](#6-dùng-cho-tìm-kiếm-cây)
7. [Vòng lặp train tự viết](#7-vòng-lặp-train-tự-viết)

---

## 1. Cài & chạy

```bash
cd /home/ncd/learnspaces/chess
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt      # chess (python-chess), pygame, pytest
.venv/bin/python -m pytest                      # chạy toàn bộ test
```

Mọi lệnh dưới đây chạy từ thư mục gốc project, dùng `.venv/bin/python` (hoặc `source .venv/bin/activate` rồi gõ `python`).

| Muốn làm gì | Lệnh |
|---|---|
| Người (trắng) đánh với AI random | `python -m chessgame play --white human --black random` |
| Người cầm đen (bàn tự lật) | `python -m chessgame play --white random --black human` |
| Xem AI vs AI trong cửa sổ, 5 ván liền | `python -m chessgame play --white random --black random --episodes 5 --delay 100` |
| Người vs người (cùng 1 máy) | `python -m chessgame play --white human --black human` |
| Chạy headless (không cửa sổ) 1000 ván, lưu file | `python -m chessgame run --white random --black random --episodes 1000 --save-dir games` |
| Xem lại 1 ván đã lưu | `python -m chessgame replay games/run_20261207_150000_123456/game_000001.json` |
| Cắm agent của m | `python -m chessgame run --white my_agent:MyAgent --black random --episodes 1000` |
| Self-play (1 object chơi cả 2 bên) | `python -m chessgame run --white my_agent:MyAgent --black my_agent:MyAgent` |

Tham số:
- `--white` / `--black`: `random`, `human` (chỉ với `play`), hoặc `module.path:ClassName`. `my_agent:MyAgent` nghĩa là class `MyAgent` trong file `my_agent.py` đặt ở thư mục gốc project. Class được tạo **không tham số** (`MyAgent()`), nên load weight trong `__init__`.
- Cùng 1 spec cho cả 2 bên thì chỉ tạo **1 object** (self-play). Muốn 2 model độc lập thì dùng Python API và truyền 2 object khác nhau vào `run_episodes`.
- `--episodes N`: số ván (mặc định `play` 1, `run` 100). `--max-plies N`: cắt ván sau N nửa nước (ply; mặc định 400 = 200 nước đầy đủ). `--save-dir DIR`: lưu từng ván vào `DIR/run_<thời gian>/game_000001.json`, …; mỗi lần chạy tạo thư mục mới, không bao giờ ghi đè.
- `run --alternate-colors`: đổi màu 2 agent sau mỗi ván.
- `play --delay MS`: dừng MS mili giây sau mỗi nước để kịp nhìn (mặc định 300). Click trong lúc dừng vẫn được tính.
- `play --end-pause MS`: giữ thế cờ cuối của mỗi ván MS mili giây trước khi sang ván mới (mặc định 2000).
- Trong cửa sổ `play`: click quân, rồi click ô đích. Tốt lên hàng cuối tự phong **hậu**. Đóng cửa sổ thì dừng: các ván đã xong vẫn được lưu và đếm, ván đang dở bị bỏ. Hết ván cuối, cửa sổ giữ nguyên thế cờ cuối tới khi đóng hoặc bấm `Esc`.
- Trong `replay`: `→`/`←` tiến/lùi 1 nước, `Home`/`End` về đầu/cuối, `Esc` hoặc đóng cửa sổ để thoát.

Cuối mỗi lần `play`/`run`, terminal in 1 dòng: `episodes=1000 white_wins=.. black_wins=.. draws=.. truncated=.. stopped_early=False saved=games/run_...` (chính là `RunSummary`).

---

## 2. Luồng dữ liệu

```
                   ┌───────────────────────── run_episodes (runner.py) lặp N ván ─────────────────────────┐
                   │                                                                                       │
ChessGame.reset() ─┴─> GameState ──> Agent.select_move(state) ──> "e2e4" ──> ChessGame.step("e2e4")
                          ▲                (agent tới lượt)                          │
                          │                                                          ▼
                          │                                          StepResult(state, reward, terminated, truncated)
                          │                                                          │
                          │              Agent.on_step(Transition) <── chỉ agent vừa đi ┤
                          └──────────────────── state mới, chưa hết ván ─────────────┘
                                                                                     │ hết ván (state.is_over)
                                                                                     ▼
                                         GameRecord.from_game(...) ──> save_record(...) nếu có --save-dir
                                                                                     │
                                         Agent.on_episode_end(record, colors) <──────┘   rồi reset() ván mới
```

Thứ tự gọi trong 1 ván, với `run_episodes(white, black, n)` (file `chessgame/runner.py`):
1. `state = game.reset()`: về thế cờ đầu.
2. Lặp tới khi `state.is_over`:
   - Agent của bên `state.turn` gọi `select_move(state)` và trả về 1 chuỗi UCI có trong `state.legal_moves`.
   - `game.step(move)` trả về `StepResult`.
   - Gọi `on_step(Transition(...))` **chỉ trên agent vừa đi**.
3. Hết ván: tạo `GameRecord` (lưu file nếu có `save_dir`), cộng vào `RunSummary`.
4. Gọi `on_episode_end(record, colors)` **1 lần cho mỗi object agent**. Hai object khác nhau thì trắng nhận `("w",)`, đen nhận `("b",)`. Cùng 1 object (self-play) thì gọi 1 lần với `("w", "b")`.

> Lưu ý: bên **bị** chiếu hết không nhận `on_step` cho nước chiếu hết của đối thủ. Thua/thắng/hòa phải đọc từ `record.result` trong `on_episode_end`.

---

## 3. Bảng từng class

### 3.1 `GameState` (`chessgame/state.py`): trạng thái thế cờ, input chính của model

Dataclass `frozen=True`: bất biến, so sánh được bằng `==`, hash được.

Lấy ở đâu:
- `Agent.select_move(state)`: đối số `state`.
- `ChessGame.state`, giá trị trả về của `ChessGame.reset()`, `StepResult.state`.
- `Transition.state` / `Transition.next_state`.
- `ReplayCursor.state` (ván đã lưu).

Mọi field đều được tính trong `chessgame/game.py: ChessGame._compute_state()` từ `chess.Board` của python-chess. Cột cuối ghi rõ nguồn.

| Biến | Kiểu | Ý nghĩa | Ví dụ | Tính ở (def / nguồn) |
|---|---|---|---|---|
| `board` | `tuple[tuple[str, ...], ...]` (8×8) | Bàn cờ. `board[r][c]`: `r=0` là hàng 8, `c=0` là cột a. Trắng chữ hoa `PNBRQK`, đen chữ thường `pnbrqk`, ô trống `"."` | `board[0] == ("r","n","b","q","k","b","n","r")`, `board[7][4] == "K"` | `_compute_state` ← `chess.Board.board_fen()` |
| `turn` | `str` | Bên tới lượt đi: `"w"` hoặc `"b"` | `"w"` | `_compute_state` ← `chess.Board.turn` |
| `castling` | `tuple[bool, bool, bool, bool]` | Quyền nhập thành: (trắng cánh vua, trắng cánh hậu, đen cánh vua, đen cánh hậu) | `(True, True, True, True)` | `_compute_state` ← `Board.has_kingside/queenside_castling_rights` |
| `en_passant` | `str \| None` | Ô bắt tốt qua đường, **chỉ khi có nước bắt hợp lệ**, ngược lại `None` | `"e3"` | `_compute_state` ← `Board.ep_square` + `Board.has_legal_en_passant()` |
| `halfmove_clock` | `int` | Số nửa nước kể từ lần ăn quân / đi tốt gần nhất (luật 50 nước: tới 100 là hòa) | `0` | `_compute_state` ← `Board.halfmove_clock` |
| `fullmove_number` | `int` | Số nước đầy đủ theo FEN, bắt đầu 1, tăng sau mỗi nước của đen | `1` | `_compute_state` ← `Board.fullmove_number` |
| `ply` | `int` | Số nửa nước đã đi kể từ thế bắt đầu (`start_fen`) | `0` | `_compute_state` ← `len(Board.move_stack)` |
| `legal_moves` | `tuple[str, ...]` | Mọi nước hợp lệ, dạng UCI, **đã sort**. Rỗng `()` khi ván kết thúc (kể cả bị cắt bởi `max_plies`) | `("a2a3", "a2a4", ..., "h2h4")` (20 nước ở thế đầu) | `_compute_state` ← `Board.legal_moves` |
| `in_check` | `bool` | Bên tới lượt đang bị chiếu | `False` | `_compute_state` ← `Board.is_check()` |
| `last_move` | `str \| None` | Nước vừa đi (UCI), `None` nếu chưa đi nước nào | `"e2e4"` | `_compute_state` ← `Board.move_stack[-1]` |
| `fen` | `str` | FEN đầy đủ của thế cờ. Hợp làm key cho dict/cache | `"rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"` | `_compute_state` ← `Board.fen()` |
| `is_over` | `bool` | Ván đã kết thúc (theo luật hoặc bị cắt `max_plies`) | `False` | `_compute_state` (xem 4.6) |
| `result` | `str` | `"1-0"` trắng thắng, `"0-1"` đen thắng, `"1/2-1/2"` hòa, `"*"` chưa xong hoặc bị cắt | `"*"` | `_compute_state`: `Board.outcome().result()`; tự đặt `"1/2-1/2"` cho 50 nước / lặp 3 lần, `"*"` cho `max_plies` |
| `termination` | `str \| None` | Lý do kết thúc (danh sách ở 4.6). `None` khi ván còn đang chơi | `"checkmate"` | `_compute_state`: `Board.outcome().termination`, rồi `Board.halfmove_clock >= 100` → `"fifty_moves"`, `Board.is_repetition(3)` → `"threefold_repetition"`, `ply >= max_plies` → `"max_plies"` |

### 3.2 `StepResult` (`chessgame/state.py`): kết quả 1 nước đi

Lấy ở đâu: giá trị trả về của `ChessGame.step(move)` (`chessgame/game.py`).

| Biến | Kiểu | Ý nghĩa | Ví dụ | Tính ở |
|---|---|---|---|---|
| `state` | `GameState` | Thế cờ **sau** nước đi | (xem 3.1) | `ChessGame.step` → `_compute_state` |
| `reward` | `float` | `1.0` nếu nước này chiếu hết, ngược lại `0.0` (góc nhìn bên vừa đi) | `1.0` | `ChessGame.step` |
| `terminated` | `bool` | Ván kết thúc theo luật (chiếu hết, hòa, …) | `True` | `ChessGame.step` |
| `truncated` | `bool` | Ván bị cắt vì đạt `max_plies` (không phải kết thúc theo luật) | `False` | `ChessGame.step` |

### 3.3 `Transition` (`chessgame/state.py`): 1 bước kinh nghiệm cho agent

Lấy ở đâu: `run_episodes` (`chessgame/runner.py`) tạo ra rồi đưa vào `Agent.on_step(transition)`, **chỉ cho agent vừa đi**.

| Biến | Kiểu | Ý nghĩa | Ví dụ | Tính ở |
|---|---|---|---|---|
| `state` | `GameState` | Thế cờ **trước** nước đi (cũng là cái agent đã thấy trong `select_move`) | `state.turn == "b"` | `run_episodes` |
| `move` | `str` | Nước agent đã chọn (UCI) | `"d8h4"` | `run_episodes` ← `Agent.select_move` |
| `reward` | `float` | Copy từ `StepResult.reward` | `1.0` | `run_episodes` ← `ChessGame.step` |
| `next_state` | `GameState` | Thế cờ **sau** nước đi (đối thủ tới lượt) | `next_state.termination == "checkmate"` | `run_episodes` ← `ChessGame.step` |
| `terminated` | `bool` | Copy từ `StepResult.terminated` | `True` | `run_episodes` ← `ChessGame.step` |
| `truncated` | `bool` | Copy từ `StepResult.truncated` | `False` | `run_episodes` ← `ChessGame.step` |

Self-play: `transition.state.turn` cho biết nước này là của bên nào.

### 3.4 `GameRecord` (`chessgame/records.py`): 1 ván đã xong

Lấy ở đâu:
- `Agent.on_episode_end(record, colors)`.
- `GameRecord.from_game(game, white, black)`.
- `load_record(path)` khi đọc file JSON.

Được lưu ra file bằng `save_record(record, directory, index)`.

| Biến | Kiểu | Ý nghĩa | Ví dụ | Tính ở |
|---|---|---|---|---|
| `start_fen` | `str` | FEN thế bắt đầu ván | `"rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"` | `GameRecord.from_game` ← `ChessGame.start_fen` |
| `moves` | `list[str]` | Toàn bộ nước đi theo thứ tự (UCI) | `["f2f3", "e7e5", "g2g4", "d8h4"]` | `GameRecord.from_game` ← `ChessGame.move_stack` |
| `result` | `str` | Kết quả ván (`"1-0"`, `"0-1"`, `"1/2-1/2"`, `"*"`) | `"0-1"` | `GameRecord.from_game` ← `GameState.result` |
| `termination` | `str \| None` | Lý do kết thúc | `"checkmate"` | `GameRecord.from_game` ← `GameState.termination` |
| `white` | `str` | Tên agent cầm trắng (`Agent.name`) | `"RandomAgent"` | `run_episodes` ← `Agent.name` |
| `black` | `str` | Tên agent cầm đen | `"MyAgent"` | `run_episodes` ← `Agent.name` |
| `created_at` | `str` | Thời điểm tạo, ISO 8601 có múi giờ | `"2026-12-07T15:00:00+07:00"` | `GameRecord.from_game` |

File JSON trên đĩa có đúng 7 key này (ví dụ `games/run_.../game_000001.json`).

### 3.5 `RunSummary` (`chessgame/runner.py`): tổng kết 1 lần `run_episodes`

Lấy ở đâu: giá trị trả về của `run_episodes(...)`. CLI in nó ra ở dòng cuối.

| Biến | Kiểu | Ý nghĩa | Ví dụ | Tính ở |
|---|---|---|---|---|
| `episodes` | `int` | Số ván **đã xong** (ván dở khi dừng sớm không tính) | `1000` | `run_episodes` |
| `white_wins` | `int` | Số ván bên **trắng** thắng (theo màu, không theo agent) | `12` | `run_episodes` |
| `black_wins` | `int` | Số ván bên **đen** thắng | `9` | `run_episodes` |
| `draws` | `int` | Số ván hòa | `130` | `run_episodes` |
| `truncated` | `int` | Số ván bị cắt bởi `max_plies` (kết quả `"*"`) | `849` | `run_episodes` |
| `stopped_early` | `bool` | Bị dừng giữa chừng bởi `StopRun` (đóng cửa sổ, hoặc code của m `raise StopRun`) | `False` | `run_episodes` |
| `save_path` | `Path \| None` | Thư mục `run_...` của lần chạy này, `None` nếu không lưu | `Path("games/run_20261207_150000_123456")` | `run_episodes` |

---

## 4. Quy ước

### 4.1 Tọa độ `board[r][c]` ↔ ô cờ

`board[r][c]` là ô `"abcdefgh"[c] + str(8 - r)`. Ngược lại, ô `"e2"` là `r = 8 - 2 = 6`, `c = "abcdefgh".index("e") = 4`.

| r \ c | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| **0** | a8 | b8 | c8 | d8 | e8 | f8 | g8 | h8 |
| **1** | a7 | b7 | c7 | d7 | e7 | f7 | g7 | h7 |
| **…** | … | … | … | … | … | … | … | … |
| **6** | a2 | b2 | c2 | d2 | e2 | f2 | g2 | h2 |
| **7** | a1 | b1 | c1 | d1 | e1 | f1 | g1 | h1 |

Bàn luôn nhìn từ phía trắng, kể cả khi đen tới lượt. Muốn "lật theo bên tới lượt" thì model tự làm.

### 4.2 Ký hiệu quân

| Quân | Trắng | Đen |
|---|---|---|
| Tốt | `P` | `p` |
| Mã | `N` | `n` |
| Tượng | `B` | `b` |
| Xe | `R` | `r` |
| Hậu | `Q` | `q` |
| Vua | `K` | `k` |
| Ô trống | `.` | `.` |

### 4.3 Màu

Luôn là `"w"` (trắng) hoặc `"b"` (đen): `GameState.turn`, `colors` trong `on_episode_end`.

### 4.4 Nước đi (UCI)

- Nước đi là chuỗi `ô_đi + ô_đến`, ví dụ `"e2e4"` hoặc `"g1f3"`.
- Nhập thành là nước của vua: `"e1g1"` (cánh vua), `"e1c1"` (cánh hậu).
- Phong cấp thêm hậu tố `q`/`r`/`b`/`n`, ví dụ `"e7e8q"`. **Bắt buộc** có hậu tố: `"e7e8"` là nước sai.
- Nước model trả về phải là đúng 1 chuỗi trong `state.legal_moves` (ví dụ nhập thành phải là `"e1g1"`; `"e1h1"` bị từ chối). Nếu không, `ChessGame.step` raise `IllegalMoveError`, và `run_episodes` raise lại kèm tên agent, nước đi và FEN. Game không tự bỏ qua nước sai.

### 4.5 Reward, `terminated`, `truncated`

- `reward` có sẵn rất đơn giản: `1.0` khi nước vừa đi chiếu hết, còn lại `0.0`. Bên thua **không** tự nhận `-1`.
- Reward thật thì m tự thiết kế từ `result` / `termination` (trong `on_episode_end` hoặc khi `next_state.is_over`). Ví dụ: thắng +1, thua −1, hòa 0, bị cắt 0.
- `terminated=True`: ván kết thúc theo luật, nên giá trị thế cuối là thật.
- `truncated=True`: ván bị cắt vì `max_plies`. Thế cờ cuối **chưa** kết thúc thật, nên nếu dùng bootstrapping thì vẫn ước lượng giá trị của `next_state`.
- Hai cờ không bao giờ cùng `True`.

### 4.6 Giá trị `termination`

| `termination` | `result` | Khi nào |
|---|---|---|
| `None` | `"*"` | Ván đang chơi |
| `"checkmate"` | `"1-0"` / `"0-1"` | Chiếu hết |
| `"stalemate"` | `"1/2-1/2"` | Hết nước đi mà không bị chiếu |
| `"insufficient_material"` | `"1/2-1/2"` | Không đủ quân để chiếu hết |
| `"fifty_moves"` | `"1/2-1/2"` | `halfmove_clock` đạt 100 |
| `"threefold_repetition"` | `"1/2-1/2"` | Thế cờ lặp lại lần thứ 3 |
| `"seventyfive_moves"` | `"1/2-1/2"` | Chỉ gặp khi FEN bắt đầu đã có `halfmove_clock ≥ 150` |
| `"fivefold_repetition"` | `"1/2-1/2"` | Thực tế không gặp, vì lặp 3 lần đã kết thúc trước |
| `"max_plies"` | `"*"` | `ply` đạt `max_plies`, tức `truncated=True` |

Khi `is_over` là `True` thì `legal_moves == ()`.

---

## 5. Chỗ cắm code của m

Tạo file `my_agent.py` ở thư mục gốc project:

```python
from chessgame import Agent, GameState, Transition, GameRecord


class MyAgent(Agent):
    def __init__(self):
        # model của m ở đây (tạo / load weight). Class được tạo không tham số.
        pass

    def select_move(self, state: GameState) -> str:
        # model của m ở đây: đọc state.board, state.turn, state.legal_moves, ...
        # và trả về 1 chuỗi nằm trong state.legal_moves
        pass

    def on_step(self, transition: Transition) -> None:
        # model của m ở đây: lưu (state, move, reward, next_state, terminated, truncated)
        pass

    def on_episode_end(self, record: GameRecord, colors: tuple[str, ...]) -> None:
        # model của m ở đây: record.result + colors cho biết thắng/thua/hòa; học / lưu weight
        pass
```

Chạy thử: `python -m chessgame run --white my_agent:MyAgent --black random --episodes 1000 --save-dir games`.

- `name`: mặc định là tên class (`"MyAgent"`), được ghi vào `GameRecord.white` / `black`. Đổi bằng `self.name = "..."` trong `__init__`.
- Muốn dừng sớm (ví dụ model đã đủ tốt) thì `raise StopRun` (`from chessgame import StopRun`) trong bất kỳ hook nào. `run_episodes` trả về `RunSummary` với `stopped_early=True`. Nếu ván đã kết thúc (raise trong `on_step` của nước cuối hoặc trong `on_episode_end`), ván đó vẫn được lưu và đếm, và agent còn lại vẫn nhận `on_episode_end`.
- Dùng Python API thay CLI, ví dụ chạy nhiều epoch, mỗi epoch 100 ván:

```python
from chessgame import run_episodes, RandomAgent
from my_agent import MyAgent

agent = MyAgent()
for epoch in range(50):
    summary = run_episodes(agent, agent, 100, max_plies=400, save_dir="games")   # self-play
    print(epoch, summary)
    # lưu weight / log ở đây
```

Tham số của `run_episodes(white, black, n_episodes, *, max_plies=400, start_fen=None, alternate_colors=False, save_dir=None, view=None, delay_ms=0)`:
- `start_fen`: bắt đầu mọi ván từ 1 thế cờ cho trước.
- `view`: truyền `chessgame.gui.BoardView()` để xem trong cửa sổ (`delay_ms` để chậm lại).

**Đọc lại ván đã lưu** (để làm replay buffer offline, không cần chạy lại game):

```python
from pathlib import Path
from chessgame import load_record, ReplayCursor

for path in sorted(Path("games").glob("run_*/game_*.json")):
    record = load_record(path)          # GameRecord
    cursor = ReplayCursor(record)       # replay toàn bộ ván ngay khi tạo
    while True:
        state = cursor.state            # GameState sau cursor.position nước
        # nước đi tiếp theo từ state là record.moves[cursor.position] (nếu chưa hết ván)
        if not cursor.forward():
            break
```

`ReplayCursor`: `position` (0 … `length`), `length` (= số nước), `state`, `forward()` / `back()` (trả `False` khi hết đường), `to_start()`, `to_end()`.

---

## 6. Dùng cho tìm kiếm cây

`ChessGame` (`chessgame/game.py`) có đủ thao tác để tự viết MCTS / minimax:

| Thao tác | Ý nghĩa |
|---|---|
| `ChessGame(fen=None, max_plies=400)` | Tạo game. `max_plies` tính bằng nửa nước (ply), `None` thì không giới hạn. FEN sai thì `ValueError` |
| `reset(fen=None)` | Về thế bắt đầu. Truyền `fen` để đổi luôn thế bắt đầu (`start_fen`) |
| `step(move)` | Đi 1 nước và trả `StepResult`. Nước sai thì `IllegalMoveError` (state không đổi). Đi tiếp khi ván đã xong thì `GameOverError` |
| `undo()` | Pop nước cuối (stack), trả về UCI của nước đó. Mở lại được ván đã kết thúc. Stack rỗng thì `IndexError` (không lùi quá `start_fen`) |
| `copy()` | Bản sao độc lập (giữ `max_plies`, `start_fen`, lịch sử) để thử nước mà không đụng game thật |
| `move_stack` | `list[str]` các nước đã đi kể từ `start_fen` (bản copy) |
| `state`, `start_fen`, `max_plies` | Thế hiện tại / FEN bắt đầu / giới hạn nước |
| `board` | Bản **copy** `chess.Board` của python-chess, để dùng các hàm nâng cao như `is_attacked_by`, `attackers`, `piece_map`, `gives_check`. Sửa nó không ảnh hưởng game. Mỗi lần gọi là copy cả lịch sử, nên đừng gọi trong vòng lặp nóng |

Mẫu DFS dùng `step`/`undo` (không có model):

```python
def search(game, depth):
    if depth == 0 or game.state.is_over:
        return ...                      # hàm đánh giá của m
    for move in game.state.legal_moves:
        game.step(move)
        value = search(game, depth - 1)   # m tự gộp value (minimax / negamax)
        game.undo()
```

---

## 7. Vòng lặp train tự viết

Không dùng `run_episodes`, tự điều khiển toàn bộ (không có model):

```python
from chessgame import ChessGame

game = ChessGame(max_plies=400)
for epoch in range(N_EPOCHS):
    state = game.reset()
    while not state.is_over:
        move = ...                      # model của m chọn 1 nước trong state.legal_moves
        r = game.step(move)             # StepResult
        # (state, move, r.reward, r.state, r.terminated, r.truncated) là 1 transition
        state = r.state
    # state.result, state.termination: kết quả ván; game.move_stack: cả ván
```
