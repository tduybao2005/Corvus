// Move planner for the viewer: a UCI move becomes a list of steps the arm plays back.
import { ik, squareXY, graveyardSlots } from "./fk.js";

export const UNSUPPORTED_VI = "Nước đi đặc biệt (nhập thành, bắt tốt qua đường, phong cấp) chưa hỗ trợ trong mô phỏng";

export function startPosition() {
  const back = "RNBQKBNR";
  const p = {};
  for (let f = 0; f < 8; f++) {
    const file = "abcdefgh"[f];
    p[`${file}1`] = back[f];
    p[`${file}2`] = "P";
    p[`${file}7`] = "p";
    p[`${file}8`] = back[f].toLowerCase();
  }
  return p;
}

const parkStep = (park) => ({ kind: "move", tcp: null, joints: { yaw: park[0], alpha: park[1], beta: park[2] }, linear: false, label: "park" });

function moveTo([x, y], z, geo, limits, linear, label) {
  return { kind: "move", tcp: [x, y, z], joints: ik(x, y, z, geo, limits), linear, label };
}

// pieces: {square or Gnn: letter}. Returns {steps, slot} or {unsupported: true, message}.
export function planMove(uci, pieces, board, geo, limits, park) {
  const m = /^([a-h][1-8])([a-h][1-8])([qrbn]?)$/.exec(uci);
  if (!m) throw new Error(`nước đi không hợp lệ: ${uci}`);
  const [, from, to, promo] = m;
  const piece = pieces[from];
  if (!piece) throw new Error(`không có quân ở ${from}`);
  const df = Math.abs(from.charCodeAt(0) - to.charCodeAt(0));
  const castle = piece.toLowerCase() === "k" && df === 2;
  const enPassant = piece.toLowerCase() === "p" && df === 1 && !pieces[to];
  if (promo || castle || enPassant) return { unsupported: true, message: UNSUPPORTED_VI };

  const slots = Object.fromEntries(graveyardSlots(board).map(([n, x, y]) => [n, [x, y]]));
  const xy = (sq) => (sq.startsWith("G") ? slots[sq] : squareXY(sq, board));
  const zt = board.z_travel_mm, zg = board.z_grasp_mm;
  const pick = (sq) => [moveTo(xy(sq), zt, geo, limits, false, `trên ${sq}`), moveTo(xy(sq), zg, geo, limits, true, `hạ xuống ${sq}`),
    { kind: "close", square: sq }, moveTo(xy(sq), zt, geo, limits, true, `nhấc ${sq}`)];
  const place = (sq) => [moveTo(xy(sq), zt, geo, limits, false, `trên ${sq}`), moveTo(xy(sq), zg, geo, limits, true, `đặt ${sq}`),
    { kind: "open", square: sq }, moveTo(xy(sq), zt, geo, limits, true, `nhấc khỏi ${sq}`)];

  const steps = [parkStep(park)];
  let slot = null;
  if (pieces[to]) {
    slot = Object.keys(slots).find((n) => !pieces[n]);
    if (!slot) throw new Error("hết chỗ để quân bị ăn");
    steps.push(...pick(to), ...place(slot));
  }
  steps.push(...pick(from), ...place(to), parkStep(park), { kind: "photo" });
  return { steps, slot };
}
