// JS port of robotarm.kinematics / linkage / board / camera.camera_world_pose (mm, degrees, z up).
// viewer/fk_check.mjs compares every function here with the Python reference samples in bundle.json.

const rad = (d) => (d * Math.PI) / 180;
const deg = (r) => (r * 180) / Math.PI;
const u = (d) => [Math.cos(rad(d)), Math.sin(rad(d))];
const fmtG = (v) => String(Number(v)); // Python {:g} for the integral limits used here

export const FILES = "abcdefgh";

export class Unreachable extends Error {
  constructor(kind, detail) {
    super(`Unreachable: ${kind} ${detail}`);
    this.kind = kind;
  }
}

export const gamma = (j) => 180 - j.alpha + j.beta;

export function limitMargin(j, limits) {
  const pairs = [[j.yaw, limits.yaw], [j.alpha, limits.alpha], [j.beta, limits.beta], [gamma(j), limits.gamma]];
  return Math.min(...pairs.map(([v, [lo, hi]]) => Math.min(v - lo, hi - v)));
}

const add = (p, len, d) => {
  const [c, s] = u(d);
  return [p[0] + len * c, p[1] + len * s];
};

export function linkagePoints(j, geo) {
  const S = [geo.shoulder_fwd, geo.shoulder_z];
  const E = add(S, geo.L2, j.alpha);
  const W = add(E, geo.L3, j.beta);
  const crank = j.beta + 180;
  return {
    S, E, W, TCP: [W[0] + geo.tool_fwd, W[1] - geo.tool_drop],
    C: add(S, geo.crank, crank), R: add(E, geo.crank, crank),
    P1: add(S, geo.level_arm, geo.u1_deg), Q1: add(E, geo.level_arm, geo.u1_deg),
    Q2: add(E, geo.level_arm, geo.u2_deg), W2: add(W, geo.level_arm, geo.u2_deg),
  };
}

export function fk(j, geo) {
  const [ca, sa] = u(j.alpha);
  const [cb, sb] = u(j.beta);
  const r = geo.shoulder_fwd + geo.L2 * ca + geo.L3 * cb + geo.tool_fwd;
  const z = geo.shoulder_z + geo.L2 * sa + geo.L3 * sb - geo.tool_drop;
  return [r * Math.sin(rad(j.yaw)), r * Math.cos(rad(j.yaw)), z];
}

const acos = (c) => Math.acos(Math.max(-1, Math.min(1, c)));

function check(name, v, [lo, hi]) {
  if (!(lo <= v && v <= hi)) throw new Unreachable(name, `${v.toFixed(1)} outside [${fmtG(lo)}, ${fmtG(hi)}]`);
}

// Elbow-up solution; throws Unreachable naming reach / gamma / yaw / alpha / beta, checked in that order.
export function ik(x, y, z, geo, limits) {
  const yaw = deg(Math.atan2(x, y));
  const r = Math.hypot(x, y);
  const wr = r - geo.tool_fwd - geo.shoulder_fwd;
  const wz = z + geo.tool_drop - geo.shoulder_z;
  const d = Math.hypot(wr, wz);
  const { L2, L3 } = geo;
  if (d > L2 + L3) throw new Unreachable("reach", `${d.toFixed(1)} > ${fmtG(L2 + L3)}`);
  const g = deg(acos((L2 * L2 + L3 * L3 - d * d) / (2 * L2 * L3)));
  check("gamma", g, limits.gamma);
  check("yaw", yaw, limits.yaw);
  const alpha = deg(Math.atan2(wz, wr) + acos((L2 * L2 + d * d - L3 * L3) / (2 * L2 * d)));
  check("alpha", alpha, limits.alpha);
  const beta = alpha - (180 - g);
  check("beta", beta, limits.beta);
  return { yaw, alpha, beta };
}

// 4x4 row-major matrices as flat arrays of 16.
const mul = (a, b) => {
  const o = new Array(16).fill(0);
  for (let i = 0; i < 4; i++) for (let c = 0; c < 4; c++) for (let k = 0; k < 4; k++) o[i * 4 + c] += a[i * 4 + k] * b[k * 4 + c];
  return o;
};
const rz = (d) => {
  const c = Math.cos(rad(d)), s = Math.sin(rad(d));
  return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
};
const rx = (d) => {
  const c = Math.cos(rad(d)), s = Math.sin(rad(d));
  return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1];
};
const tr = (r, z) => [1, 0, 0, 0, 0, 1, 0, r, 0, 0, 1, z, 0, 0, 0, 1];
export const IDENTITY = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];

// World = Rz(-yaw) . T(0, r_pivot, z_pivot) . Rx(theta), per part group.
export function groupTransforms(j, geo) {
  const p = linkagePoints(j, geo);
  const place = {
    turret: [null, 0], upper_arm: ["S", j.alpha], forearm: ["E", j.beta], elbow_drive: ["S", j.beta],
    elbow_triangle: ["E", 0], wrist: ["W", 0], rod_elbow: ["C", j.alpha], rod_level1: ["P1", j.alpha],
    rod_level2: ["Q2", j.beta],
  };
  const out = { base: IDENTITY };
  const z = rz(-j.yaw);
  for (const [g, [pivot, theta]] of Object.entries(place)) {
    const [r, h] = pivot ? p[pivot] : [0, 0];
    out[g] = mul(mul(z, tr(r, h)), rx(theta));
  }
  return out;
}

export const apply = (m, p) => [0, 1, 2].map((i) => m[i * 4] * p[0] + m[i * 4 + 1] * p[1] + m[i * 4 + 2] * p[2] + m[i * 4 + 3]);
const applyDir = (m, v) => [0, 1, 2].map((i) => m[i * 4] * v[0] + m[i * 4 + 1] * v[1] + m[i * 4 + 2] * v[2]);
const unit = (v) => {
  const n = Math.hypot(...v);
  return v.map((c) => c / n);
};

export function squareXY(sq, board) {
  if (sq.length !== 2 || !FILES.includes(sq[0]) || !"12345678".includes(sq[1])) throw new Error(`bad square ${sq}`);
  const f = FILES.indexOf(sq[0]), r = Number(sq[1]);
  const s = board.square_mm, d = board.near_edge_mm;
  if (board.robot_side === "w") return [(f - 3.5) * s, d + (r - 0.5) * s];
  if (board.robot_side === "b") return [(3.5 - f) * s, d + (8.5 - r) * s];
  throw new Error(`bad robot_side ${board.robot_side}`);
}

// [[name, x, y], ...] G00..G29: left half first (x < 0), row-major from the near edge.
export function graveyardSlots(board) {
  const per = board.grave_cols * board.grave_rows, p = board.grave_pitch_mm;
  const inner = 4 * board.square_mm + board.grave_gap_mm + p / 2;
  const out = [];
  for (let i = 0; i < 2 * per; i++) {
    const side = Math.floor(i / per), k = Math.floor((i % per) / board.grave_cols), c = i % board.grave_cols;
    out.push([`G${String(i).padStart(2, "0")}`, (side === 0 ? -1 : 1) * (inner + c * p), board.near_edge_mm + p / 2 + k * p]);
  }
  return out;
}

export function allTargets(board) {
  const t = {};
  for (const f of FILES) for (let r = 1; r <= 8; r++) t[`${f}${r}`] = squareXY(`${f}${r}`, board);
  for (const [n, x, y] of graveyardSlots(board)) t[n] = [x, y];
  return t;
}

export function mountMatrix(mount, j, geo) {
  return mount === "world" ? IDENTITY : groupTransforms(j, geo)[mount];
}

// [eye, forward, up] in world coordinates, forward and up unit length.
export function cameraWorldPose(cam, j, geo) {
  const m = mountMatrix(cam.mount, j, geo);
  const eye = apply(m, cam.eye_local);
  const look = apply(m, cam.look_local);
  return [eye, unit(look.map((v, i) => v - eye[i])), unit(applyDir(m, cam.up_local))];
}
