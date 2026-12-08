// node viewer/fk_check.mjs <bundle.json> [--plan]
// Compares the JS kinematics with the Python reference samples (|diff| <= 1e-6, same Unreachable kind).
// --plan prints the step kinds planMove gives for a few moves (JSON on the last line).
import { readFileSync } from "node:fs";
import { allTargets, cameraWorldPose, fk, groupTransforms, ik } from "./fk.js";
import { planMove, startPosition } from "./sim.js";

const TOL = 1e-6;
const [path, flag] = process.argv.slice(2);
const b = JSON.parse(readFileSync(path, "utf8"));
const J = ([yaw, alpha, beta]) => ({ yaw, alpha, beta });

if (flag === "--plan") {
  const v = b.variants["57w"];
  const run = (uci, pieces) => planMove(uci, pieces, v.board, b.geo, b.limits, b.park);
  const kinds = (r) => (r.unsupported ? "unsupported" : r.steps.map((s) => s.kind));
  const start = startPosition();
  const cap = run("d1e7", start);
  console.log(JSON.stringify({
    e2e4: kinds(run("e2e4", start)), d1e7: kinds(cap), d1e7_slot: cap.slot,
    e1g1: kinds(run("e1g1", { ...start, f1: undefined, g1: undefined })), e7e8q: kinds(run("e7e8q", start)),
  }));
  process.exit(0);
}

const bad = [];
let n = 0;
const near = (a, c) => a.length === c.length && a.every((x, i) => Math.abs(x - c[i]) <= TOL);
const cams = Object.fromEntries(b.cameras["57"].map((c) => [c.key, c]));

for (const s of b.samples) {
  n++;
  if (s.groups) {
    const j = J(s.joints);
    if (!near(fk(j, b.geo), s.tcp)) bad.push(["fk", s.joints]);
    const g = groupTransforms(j, b.geo);
    for (const [name, m] of Object.entries(s.groups)) if (!near(g[name], m)) bad.push(["group " + name, s.joints]);
    for (const [key, pose] of Object.entries(s.cams)) {
      if (!near(cameraWorldPose(cams[key], j, b.geo).flat(), pose.flat())) bad.push(["cam " + key, s.joints]);
    }
    continue;
  }
  let got;
  try {
    const r = ik(...s.target, b.geo, b.limits);
    got = { joints: [r.yaw, r.alpha, r.beta] };
  } catch (e) {
    if (!e.kind) throw e;
    got = { error: e.kind };
  }
  if (s.error ? got.error !== s.error : !(got.joints && near(got.joints, s.joints))) bad.push(["ik", s.target, s.error ?? s.joints, got]);
}
for (const [key, v] of Object.entries(b.variants)) {
  const t = allTargets(v.board);
  for (const [name, xy] of Object.entries(v.squares)) {
    n++;
    if (!t[name] || !near(t[name], xy)) bad.push(["square " + key, name]);
  }
}
if (bad.length) {
  console.log(`FAIL ${bad.length}/${n}`);
  for (const x of bad.slice(0, 20)) console.log(JSON.stringify(x));
  process.exit(1);
}
console.log(`OK ${n} samples`);
