#!/usr/bin/env bash
# Tải các bài báo liệt kê trong README.md vào docs/papers/pdf/ (các PDF đã được commit sẵn trong repo).
# Chạy lại an toàn: file đã có thì bỏ qua. Dùng: bash docs/papers/download.sh
set -u
cd "$(dirname "$0")"
mkdir -p pdf
UA="paper-fetch/1.0"
ok=0; fail=0

fetch() {  # fetch <tên file> <url>
  local out="pdf/$1" url="$2"
  if [[ -s "$out" ]]; then echo "  có rồi  $1"; ok=$((ok+1)); return; fi
  if curl -sfL -A "$UA" -m 120 -o "$out.part" "$url"; then
    case "$1" in
      *.pdf) if [[ "$(head -c4 "$out.part")" != "%PDF" ]]; then
               echo "  LỖI     $1 (không phải PDF)"; rm -f "$out.part"; fail=$((fail+1)); return; fi ;;
    esac
    mv "$out.part" "$out"; echo "  tải     $1"; ok=$((ok+1))
  else
    echo "  LỖI     $1 <- $url"; rm -f "$out.part"; fail=$((fail+1))
  fi
}

arxiv() {  # arxiv <tên file> <arXiv id>; nghỉ 3 giây giữa các lần tải theo yêu cầu của arXiv
  [[ -s "pdf/$1" ]] || sleep 3
  fetch "$1" "https://arxiv.org/pdf/$2"
}

echo "== Nền tảng"
fetch 1950_shannon_programming-a-computer-for-playing-chess.pdf \
  "https://vision.unipv.it/IA1/ProgrammingaComputerforPlayingChess.pdf"
fetch 2002_campbell_deep-blue.pdf \
  "https://www.cs.oswego.edu/~mgrzenda/CSC466/Paper%20Sources/Deep%20Blue.pdf"

echo "== Mạng nơ-ron và học tăng cường"
arxiv 2015_lai_giraffe.pdf                                1509.01549
arxiv 2016_david_deepchess.pdf                            1711.09667
arxiv 2017_silver_alphazero.pdf                           1712.01815
arxiv 2019_schrittwieser_muzero.pdf                       1911.08265
fetch 2018_nasu_nnue_ja.pdf \
  "https://www.apply.computer-shogi.org/wcsc28/appeal/the_end_of_genesis_T.N.K.evolution_turbo_type_D/nnue.pdf"
fetch 2018_nasu_nnue_en-unofficial.pdf \
  "https://raw.githubusercontent.com/asdfjkl/nnue/main/nnue_en.pdf"

echo "== Transformer, không tìm kiếm"
arxiv 2024_ruoss_grandmaster-chess-without-search.pdf     2402.04494
arxiv 2024_monroe_leela-transformer.pdf                   2409.12272
arxiv 2024_zhang_transcendence.pdf                        2406.11741

echo "== Mô phỏng người chơi"
arxiv 2020_mcilroy-young_maia.pdf                         2006.01855
arxiv 2024_tang_maia-2.pdf                                2409.20553

echo "== Giải thích mô hình"
arxiv 2021_mcgrath_acquisition-of-chess-knowledge.pdf     2111.09259
arxiv 2023_schut_concept-discovery-alphazero.pdf          2310.16410
arxiv 2024_jenner_learned-look-ahead.pdf                  2406.00877

echo "== LLM và cờ vua"
arxiv 2021_toshniwal_chess-lm-state-tracking.pdf          2102.13249
arxiv 2023_feng_chessgpt.pdf                              2306.09200
arxiv 2024_karvonen_emergent-world-models.pdf             2403.15498
arxiv 2024_schultz_external-internal-planning.pdf         2412.12119

echo "== Phân tích Stockfish"
arxiv 2021_maharaj_chess-ai-competing-paradigms.pdf       2109.11602

echo "== Tài liệu của đội Stockfish"
FT="https://archive.org/download/fishtest_mathematics"
fetch stockfish_fishtest_GSPRT_approximation.pdf          "$FT/GSPRT_approximation.pdf"
fetch stockfish_fishtest_normalized_elo_practical.pdf     "$FT/normalized_elo_practical.pdf"
fetch stockfish_fishtest_sprta.pdf                        "$FT/sprta.pdf"
fetch stockfish_fishtest_brownian_approximation.pdf       "$FT/brownian_approximation.pdf"
fetch stockfish_fishtest_accounting_identity.pdf          "$FT/accounting_identity.pdf"
NP="https://raw.githubusercontent.com/official-stockfish/nnue-pytorch/master/docs"
fetch stockfish_nnue-pytorch_nnue.md                      "$NP/nnue.md"
fetch stockfish_nnue-pytorch_architecture_history.md      "$NP/nnue_architecture_history.md"
fetch stockfish_fishtest-mathematics.html \
  "https://official-stockfish.github.io/docs/fishtest-wiki/Fishtest-Mathematics.html"

echo "Xong: $ok được, $fail lỗi."
[[ $fail -eq 0 ]]
