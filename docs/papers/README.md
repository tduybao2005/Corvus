# Bài báo về model đánh cờ vua

Danh mục bài báo và tài liệu kỹ thuật về engine/model cờ vua, từ máy tìm kiếm cổ điển tới transformer và LLM.

File PDF **không nằm trong git** vì phần lớn thuộc bản quyền của tác giả hoặc nhà xuất bản. Tải về máy bằng:

```bash
bash docs/papers/download.sh     # lưu vào docs/papers/pdf/, chạy lại thì bỏ qua file đã có
```

Cột **File** là tên file trong `docs/papers/pdf/`.

## 1. Nền tảng: máy tìm kiếm cổ điển

| Năm | Bài | Ghi chú | File |
|---|---|---|---|
| 1950 | Shannon, *Programming a Computer for Playing Chess*, Philosophical Magazine 41(314) | Bài khởi đầu: hàm lượng giá và tìm kiếm minimax | `1950_shannon_programming-a-computer-for-playing-chess.pdf` |
| 1975 | Knuth & Moore, *An Analysis of Alpha-Beta Pruning*, Artificial Intelligence 6(4), [doi:10.1016/0004-3702(75)90019-3](https://doi.org/10.1016/0004-3702(75)90019-3) | Phân tích cắt tỉa alpha-beta. ScienceDirect chặn tải tự động nên script không tải; mở link DOI bằng trình duyệt để tải (open archive, miễn phí) | không có |
| 2002 | Campbell, Hoane & Hsu, *Deep Blue*, Artificial Intelligence 134 | Kiến trúc cỗ máy thắng Kasparov năm 1997 | `2002_campbell_deep-blue.pdf` |

## 2. Mạng nơ-ron và học tăng cường

| Năm | Bài | Ghi chú | File |
|---|---|---|---|
| 2015 | Lai, *Giraffe: Using Deep Reinforcement Learning to Play Chess*, [arXiv:1509.01549](https://arxiv.org/abs/1509.01549) | Học hàm lượng giá bằng TD-learning | `2015_lai_giraffe.pdf` |
| 2016 | David, Netanyahu & Wolf, *DeepChess*, ICANN 2016, [arXiv:1711.09667](https://arxiv.org/abs/1711.09667) | So sánh cặp thế cờ end-to-end | `2016_david_deepchess.pdf` |
| 2017 | Silver et al., *Mastering Chess and Shogi by Self-Play with a General RL Algorithm*, [arXiv:1712.01815](https://arxiv.org/abs/1712.01815) | **AlphaZero** (bản đầy đủ đăng trên Science 2018) | `2017_silver_alphazero.pdf` |
| 2018 | Nasu, *Efficiently Updatable Neural-Network-based Evaluation Functions for Computer Shogi* | Bài gốc của **NNUE**, nay là hàm lượng giá của Stockfish. Bản tiếng Nhật gốc và bản dịch tiếng Anh không chính thức ([asdfjkl/nnue](https://github.com/asdfjkl/nnue)) | `2018_nasu_nnue_ja.pdf`, `2018_nasu_nnue_en-unofficial.pdf` |
| 2019 | Schrittwieser et al., *Mastering Atari, Go, Chess and Shogi by Planning with a Learned Model*, [arXiv:1911.08265](https://arxiv.org/abs/1911.08265) | **MuZero** (Nature 2020) | `2019_schrittwieser_muzero.pdf` |

## 3. Transformer và chơi cờ không cần tìm kiếm

| Năm | Bài | Ghi chú | File |
|---|---|---|---|
| 2024 | Ruoss et al., *Amortized Planning with Large-Scale Transformers: A Case Study on Chess* (tên cũ *Grandmaster-Level Chess Without Search*), NeurIPS 2024, [arXiv:2402.04494](https://arxiv.org/abs/2402.04494) | Transformer học giá trị nước đi do Stockfish gán nhãn | `2024_ruoss_grandmaster-chess-without-search.pdf` |
| 2024 | Monroe et al., *Mastering Chess with a Transformer Model*, [arXiv:2409.12272](https://arxiv.org/abs/2409.12272) | Kiến trúc transformer của Leela Chess Zero | `2024_monroe_leela-transformer.pdf` |
| 2024 | Zhang et al., *Transcendence: Generative Models Can Outperform The Experts That Train Them*, NeurIPS 2024, [arXiv:2406.11741](https://arxiv.org/abs/2406.11741) | Học từ người chơi yếu nhưng chơi mạnh hơn họ | `2024_zhang_transcendence.pdf` |

## 4. Mô phỏng cách người chơi

| Năm | Bài | Ghi chú | File |
|---|---|---|---|
| 2020 | McIlroy-Young et al., *Aligning Superhuman AI with Human Behavior: Chess as a Model System*, KDD 2020, [arXiv:2006.01855](https://arxiv.org/abs/2006.01855) | **Maia**: đoán nước đi của người theo mức Elo | `2020_mcilroy-young_maia.pdf` |
| 2024 | Tang et al., *Maia-2: A Unified Model for Human-AI Alignment in Chess*, NeurIPS 2024, [arXiv:2409.20553](https://arxiv.org/abs/2409.20553) | Một model cho mọi mức Elo | `2024_tang_maia-2.pdf` |

## 5. Giải thích mô hình (interpretability)

| Năm | Bài | Ghi chú | File |
|---|---|---|---|
| 2021 | McGrath et al., *Acquisition of Chess Knowledge in AlphaZero*, PNAS 2022, [arXiv:2111.09259](https://arxiv.org/abs/2111.09259) | Khái niệm cờ vua của người xuất hiện trong mạng ra sao | `2021_mcgrath_acquisition-of-chess-knowledge.pdf` |
| 2023 | Schut et al., *Bridging the Human-AI Knowledge Gap: Concept Discovery and Transfer in AlphaZero*, [arXiv:2310.16410](https://arxiv.org/abs/2310.16410) | Rút khái niệm mới từ AlphaZero và dạy lại cho đại kiện tướng | `2023_schut_concept-discovery-alphazero.pdf` |
| 2024 | Jenner et al., *Evidence of Learned Look-Ahead in a Chess-Playing Neural Network*, NeurIPS 2024, [arXiv:2406.00877](https://arxiv.org/abs/2406.00877) | Mạng của Leela có "nhìn trước" nước đi bên trong | `2024_jenner_learned-look-ahead.pdf` |

## 6. Mô hình ngôn ngữ lớn (LLM) và cờ vua

| Năm | Bài | Ghi chú | File |
|---|---|---|---|
| 2021 | Toshniwal et al., *Chess as a Testbed for Language Model State Tracking*, AAAI 2022, [arXiv:2102.13249](https://arxiv.org/abs/2102.13249) | | `2021_toshniwal_chess-lm-state-tracking.pdf` |
| 2023 | Feng et al., *ChessGPT: Bridging Policy Learning and Language Modeling*, NeurIPS 2023, [arXiv:2306.09200](https://arxiv.org/abs/2306.09200) | | `2023_feng_chessgpt.pdf` |
| 2024 | Karvonen, *Emergent World Models and Latent Variable Estimation in Chess-Playing Language Models*, COLM 2024, [arXiv:2403.15498](https://arxiv.org/abs/2403.15498) | | `2024_karvonen_emergent-world-models.pdf` |
| 2024 | Schultz et al., *Mastering Board Games by External and Internal Planning with Language Models*, [arXiv:2412.12119](https://arxiv.org/abs/2412.12119) | | `2024_schultz_external-internal-planning.pdf` |

## 7. Stockfish

Stockfish là dự án mã nguồn mở do cộng đồng phát triển. Đội phát triển gần như không đăng bài trên hội nghị hay tạp chí: tài liệu kỹ thuật nằm trong docs, wiki, lịch sử commit và [kết quả Fishtest](https://tests.stockfishchess.org/).

| Nguồn | Ghi chú | File |
|---|---|---|
| [nnue-pytorch `docs/nnue.md`](https://github.com/official-stockfish/nnue-pytorch/blob/master/docs/nnue.md) | Tài liệu chi tiết nhất về NNUE của Stockfish: kiến trúc, cập nhật tăng dần, lượng tử hoá, SIMD, huấn luyện | `stockfish_nnue-pytorch_nnue.md` |
| [nnue-pytorch `docs/nnue_architecture_history.md`](https://github.com/official-stockfish/nnue-pytorch/blob/master/docs/nnue_architecture_history.md) | Các kiến trúc mạng qua từng phiên bản | `stockfish_nnue-pytorch_architecture_history.md` |
| [Fishtest Mathematics](https://official-stockfish.github.io/docs/fishtest-wiki/Fishtest-Mathematics.html) | Nền thống kê của Fishtest: GSPRT, mô hình pentanomial | `stockfish_fishtest-mathematics.html` |
| Michel Van den Bergh, *A Practical Introduction to the GSPRT* | Ghi chú toán học của người phát triển Fishtest | `stockfish_fishtest_GSPRT_approximation.pdf` |
| Michel Van den Bergh, *Comments on Normalized Elo* | | `stockfish_fishtest_normalized_elo_practical.pdf` |
| Michel Van den Bergh, *The SPRT for a Brownian Motion* | | `stockfish_fishtest_sprta.pdf` |
| Michel Van den Bergh, *Notes on Continuous Random Walks* | | `stockfish_fishtest_brownian_approximation.pdf` |
| Michel Van den Bergh, *The Accounting Identity* | | `stockfish_fishtest_accounting_identity.pdf` |
| Maharaj, Polson & Turk, *Chess AI: Competing Paradigms for Machine Intelligence*, Entropy 2022, [arXiv:2109.11602](https://arxiv.org/abs/2109.11602) | Bài của nhà nghiên cứu bên ngoài, so sánh Stockfish và Leela Chess Zero qua thế cờ Plaskett's Puzzle | `2021_maharaj_chess-ai-competing-paradigms.pdf` |

Các ghi chú của Van den Bergh tải từ bản lưu trên [archive.org](https://archive.org/details/fishtest_mathematics) mà trang Fishtest Mathematics trỏ tới.

## Tìm thêm

- [arXiv](https://arxiv.org/) (cs.AI, cs.LG) và Google Scholar.
- ICGA Journal: tạp chí chuyên về AI chơi game.
- [chessprogramming.org](https://www.chessprogramming.org/): wiki về kỹ thuật làm engine, có danh sách bài báo.
