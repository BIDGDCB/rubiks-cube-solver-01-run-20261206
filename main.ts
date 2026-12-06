// Rubik's Cube solver: Kociemba-style two-phase search written from scratch.
//
// Phase 1 drives the cube into the subgroup G1 = <U, D, R2, F2, L2, B2>
// (corner/edge orientation zero, slice edges in the slice), phase 2 solves
// inside G1.  Coordinates and pruning tables are generated at startup:
//   phase 1: twist (2187), flip (2048), slice (495)
//            pruning: twist x slice, flip x slice, twist x flip
//   phase 2: corner perm (40320), UD-edge perm (40320), slice perm (24)
//            pruning: corner x slice-perm, UD-edge x slice-perm
// Improvement search enumerates phase-1 solutions of increasing length and,
// for each G1 state that could beat the incumbent, searches phase 2 with a
// cap of (best - 1 - phase1 length).  This runs for six variants of each
// cube: three subgroup axes (UD, RL, FB, via whole-cube rotation
// conjugation) times direct/inverse.
// Work is bounded by a deterministic node budget (same bytes every run),
// with a wall-clock guard only as an emergency stop well inside 60 s.
//
// Input:  /input/<id>/cube.txt   (54 facelets, Kociemba order U R F D L B)
// Output: /output/<id>/solution.txt (moves, half-turn metric)
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const WALL_START = Date.now();
const FACES = 'URFDLB';
// Corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six clockwise quarter turns as cubie permutations / orientation deltas.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Cubie state {cp, co, ep, eo}; multiply(a, b) = apply a, then b.
function identity() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function multiply(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) & 1; }
  return { cp, co, ep, eo };
}
// The 18 moves: index = face * 3 + power (0 = quarter, 1 = half, 2 = counter-quarter).
const MOVE = [];
for (let f = 0; f < 6; f++) {
  let cur = identity();
  for (let p = 0; p < 3; p++) { cur = multiply(cur, BASIC[f]); MOVE.push(cur); }
}
const FACE_OF = Array.from({ length: 18 }, (_, m) => (m / 3) | 0);
// Canonical move lists by previous face (index prev+1; prev=-1 means start):
// never the same face twice, opposite faces only in U<D, R<L, F<B order.
const MOVES_AFTER = [];
for (let prev = -1; prev < 6; prev++) {
  const list = [];
  for (let m = 0; m < 18; m++) { const f = FACE_OF[m]; if (f !== prev && f !== prev - 3) list.push(m); }
  MOVES_AFTER.push(list);
}
const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2

function fromFacelets(s) {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  const c = identity();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[CORNER_FACELET[i][ori]], b = s[CORNER_FACELET[i][(ori + 1) % 3]], d = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === a && cc[1] === b && cc[2] === d);
    if (j < 0) return null;
    c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    if (j >= 0) { c.ep[i] = j; c.eo[i] = 0; continue; }
    j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
    if (j < 0) return null;
    c.ep[i] = j; c.eo[i] = 1;
  }
  return c;
}
function inverseCube(c) {
  const inv = identity();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}
function applyMoves(c, moves) {
  let cur = c;
  for (const m of moves) cur = multiply(cur, MOVE[m]);
  return cur;
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---- coordinates -----------------------------------------------------------
const Cnk = [];
for (let n = 0; n < 13; n++) { Cnk.push(new Array(13).fill(0)); Cnk[n][0] = 1; for (let k = 1; k <= n; k++) Cnk[n][k] = Cnk[n - 1][k - 1] + (Cnk[n - 1][k] || 0); }
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function twistOf(c) { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + c.co[i]; return t; }
function flipOf(c) { let t = 0; for (let i = 0; i < 11; i++) t = t * 2 + c.eo[i]; return t; }
function sliceOf(c) {
  let rank = 0, k = 0;
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) { k++; rank += Cnk[i][k]; }
  return rank;
}
const SLICE_GOAL = 494; // positions {8,9,10,11}
const POPCOUNT = new Uint8Array(256);
for (let i = 1; i < 256; i++) POPCOUNT[i] = POPCOUNT[i >> 1] + (i & 1);
function permRank(p, n = p.length, offset = 0, sub = 0) {
  let rank = 0, used = 0;
  for (let i = 0; i < n; i++) {
    const v = p[offset + i] - sub;
    rank += POPCOUNT[(~used) & ((1 << v) - 1) & 255] * FACT[n - 1 - i];
    used |= 1 << v;
  }
  return rank;
}
function permUnrank(rank, n) {
  const avail = []; for (let i = 0; i < n; i++) avail.push(i);
  const p = [];
  for (let i = n - 1; i >= 0; i--) { const idx = Math.floor(rank / FACT[i]); rank %= FACT[i]; p.push(avail.splice(idx, 1)[0]); }
  return p;
}

// ---- move tables -----------------------------------------------------------
function buildMoveTables() {
  const twistMove = new Uint16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const co = new Array(8); let x = t, sum = 0;
    for (let i = 6; i >= 0; i--) { co[i] = x % 3; x = Math.floor(x / 3); sum += co[i]; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const mv = MOVE[m]; let nt = 0;
      for (let i = 0; i < 7; i++) nt = nt * 3 + ((co[mv.cp[i]] + mv.co[i]) % 3);
      twistMove[t * 18 + m] = nt;
    }
  }
  const flipMove = new Uint16Array(2048 * 18);
  for (let t = 0; t < 2048; t++) {
    const eo = new Array(12); let sum = 0;
    for (let i = 0; i < 11; i++) { eo[i] = (t >> (10 - i)) & 1; sum += eo[i]; }
    eo[11] = sum & 1;
    for (let m = 0; m < 18; m++) {
      const mv = MOVE[m]; let nt = 0;
      for (let i = 0; i < 11; i++) nt = nt * 2 + ((eo[mv.ep[i]] + mv.eo[i]) & 1);
      flipMove[t * 18 + m] = nt;
    }
  }
  const sliceMove = new Uint16Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    // decode combination: positions p0<p1<p2<p3 with rank = sum C(p_i, i+1)
    const pos = []; let r = s;
    for (let k = 4; k >= 1; k--) { let p = k - 1; while (Cnk[p + 1][k] <= r) p++; pos[k - 1] = p; r -= Cnk[p][k]; }
    const ep = new Array(12); let sliceEdge = 8, udEdge = 0;
    for (let i = 0; i < 12; i++) ep[i] = pos.includes(i) ? sliceEdge++ : udEdge++;
    for (let m = 0; m < 18; m++) {
      const mv = MOVE[m]; let rank = 0, k = 0;
      for (let i = 0; i < 12; i++) if (ep[mv.ep[i]] >= 8) { k++; rank += Cnk[i][k]; }
      sliceMove[s * 18 + m] = rank;
    }
  }
  const cornerMove = new Uint16Array(40320 * 10);
  const udEdgeMove = new Uint16Array(40320 * 10);
  for (let r = 0; r < 40320; r++) {
    const cp = permUnrank(r, 8);
    const ep = permUnrank(r, 8);
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVE[PHASE2_MOVES[mi]];
      const ncp = new Array(8), nep = new Array(8);
      for (let i = 0; i < 8; i++) { ncp[i] = cp[mv.cp[i]]; nep[i] = ep[mv.ep[i]]; }
      cornerMove[r * 10 + mi] = permRank(ncp);
      udEdgeMove[r * 10 + mi] = permRank(nep);
    }
  }
  const slicePermMove = new Uint8Array(24 * 10);
  for (let r = 0; r < 24; r++) {
    const sp = permUnrank(r, 4).map((v) => v + 8);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, sp[0], sp[1], sp[2], sp[3]];
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVE[PHASE2_MOVES[mi]];
      const nsp = [];
      for (let i = 8; i < 12; i++) nsp.push(ep[mv.ep[i]] - 8);
      slicePermMove[r * 10 + mi] = permRank(nsp);
    }
  }
  return { twistMove, flipMove, sliceMove, cornerMove, udEdgeMove, slicePermMove };
}

// ---- pruning tables (BFS from goal) ----------------------------------------
function bfsPrune(sizeA, sizeB, goalA, goalB, moveA, moveB, nMoves, strideA, strideB) {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0, tail = 0;
  const start = goalA * sizeB + goalB;
  dist[start] = 0; queue[tail++] = start;
  while (head < tail) {
    const cur = queue[head++];
    const a = Math.floor(cur / sizeB), b = cur % sizeB, d = dist[cur] + 1;
    const aBase = a * strideA, bBase = b * strideB;
    for (let m = 0; m < nMoves; m++) {
      const idx = moveA[aBase + m] * sizeB + moveB[bBase + m];
      if (dist[idx] === 255) { dist[idx] = d; queue[tail++] = idx; }
    }
  }
  return dist;
}

const T = buildMoveTables();
const pruneTwistSlice = bfsPrune(2187, 495, 0, SLICE_GOAL, T.twistMove, T.sliceMove, 18, 18, 18);
const pruneFlipSlice = bfsPrune(2048, 495, 0, SLICE_GOAL, T.flipMove, T.sliceMove, 18, 18, 18);
const pruneTwistFlip = (() => {
  const dist = new Uint8Array(2187 * 2048).fill(255);
  const queue = new Int32Array(2187 * 2048);
  let head = 0, tail = 0;
  dist[0] = 0; queue[tail++] = 0;
  const tm = T.twistMove, fm = T.flipMove;
  while (head < tail) {
    const cur = queue[head++];
    const a = cur >> 11, b = cur & 2047, d = dist[cur] + 1;
    const aBase = a * 18, bBase = b * 18;
    for (let m = 0; m < 18; m++) {
      const idx = (tm[aBase + m] << 11) + fm[bBase + m];
      if (dist[idx] === 255) { dist[idx] = d; queue[tail++] = idx; }
    }
  }
  return dist;
})();
const pruneCornerSlice = bfsPrune(40320, 24, 0, 0, T.cornerMove, T.slicePermMove, 10, 10, 10);
const pruneUdSlice = bfsPrune(40320, 24, 0, 0, T.udEdgeMove, T.slicePermMove, 10, 10, 10);

const prune1 = (twist, flip, slice) => {
  const a = pruneTwistSlice[twist * 495 + slice];
  const b = pruneFlipSlice[flip * 495 + slice];
  const c = pruneTwistFlip[twist * 2048 + flip];
  const m = a > b ? a : b;
  return m > c ? m : c;
};
const prune2 = (corner, ud, slicePerm) => {
  const a = pruneCornerSlice[corner * 24 + slicePerm];
  const b = pruneUdSlice[ud * 24 + slicePerm];
  return a > b ? a : b;
};

// ---- search -----------------------------------------------------------------
const ABORT = Symbol('abort');
let nodeCount = 0;
let nodeBudget = Infinity;
const WALL_LIMIT_MS = 52000;

function tick() {
  nodeCount++;
  if (nodeCount > nodeBudget) throw ABORT;
  if ((nodeCount & 0x3ffff) === 0 && Date.now() - WALL_START > WALL_LIMIT_MS) throw ABORT;
}

// Candidate-move scratch stacks (one row per search depth) to avoid
// allocating arrays at every node.
const CAND = [], CAND2 = [];
for (let d = 0; d < 24; d++) {
  CAND.push({ p: new Int32Array(18), m: new Int32Array(18), a: new Int32Array(18), b: new Int32Array(18), c: new Int32Array(18), n: 0 });
  CAND2.push({ p: new Int32Array(18), m: new Int32Array(18), a: new Int32Array(18), b: new Int32Array(18), c: new Int32Array(18), n: 0 });
}
function candInsert(row, p, m, a, b, c) {
  let i = row.n++;
  while (i > 0 && row.p[i - 1] > p) {
    row.p[i] = row.p[i - 1]; row.m[i] = row.m[i - 1]; row.a[i] = row.a[i - 1]; row.b[i] = row.b[i - 1]; row.c[i] = row.c[i - 1];
    i--;
  }
  row.p[i] = p; row.m[i] = m; row.a[i] = a; row.b[i] = b; row.c[i] = c;
}

// Phase 2: IDA* over exact depth limits from the pruning lower bound up to
// cap.  On success appends the moves to `out` and returns their count;
// returns -1 if no solution of length <= cap exists (within node budget).
function searchPhase2(corner, ud, slicePerm, cap, prevFace, out) {
  const lb = prune2(corner, ud, slicePerm);
  if (lb > cap) return -1;
  const path = [];
  let found = -1;
  function dfs(c, u, s, depth, prev, limit) {
    tick();
    if (c === 0 && u === 0 && s === 0) { found = depth; return true; }
    const rem = limit - depth;
    if (rem === 0 || prune2(c, u, s) > rem) return false;
    const row = CAND2[depth]; row.n = 0;
    for (let mi = 0; mi < 10; mi++) {
      const m = PHASE2_MOVES[mi], face = (m / 3) | 0;
      if (face === prev || face === prev - 3) continue;
      const nc = T.cornerMove[c * 10 + mi], nu = T.udEdgeMove[u * 10 + mi], ns = T.slicePermMove[s * 10 + mi];
      const p = prune2(nc, nu, ns);
      if (p > rem - 1) continue;
      candInsert(row, p, m, nc, nu, ns);
    }
    const n = row.n;
    for (let i = 0; i < n; i++) {
      const m = row.m[i], nc = row.a[i], nu = row.b[i], ns = row.c[i];
      path.push(m);
      if (dfs(nc, nu, ns, depth + 1, (m / 3) | 0, limit)) return true;
      path.pop();
    }
    return false;
  }
  for (let limit = lb; limit <= cap; limit++) {
    path.length = 0; found = -1;
    if (dfs(corner, ud, slicePerm, 0, prevFace, limit)) {
      for (const m of path) out.push(m);
      return found;
    }
  }
  return -1;
}

// Coordinates of a G1 cube for phase 2.
function phase2Coords(c) {
  return [permRank(c.cp, 8), permRank(c.ep, 8), permRank(c.ep, 4, 8, 8)];
}
// Phase-2 coordinates of cube after applying path, reusing scratch arrays.
const _cp = new Array(8), _co = new Array(8), _ep = new Array(12), _eo = new Array(12);
const _tcp = new Array(8), _tco = new Array(8), _tep = new Array(12), _teo = new Array(12);
function phase2CoordsAfter(cube, path) {
  for (let i = 0; i < 8; i++) { _cp[i] = cube.cp[i]; _co[i] = cube.co[i]; }
  for (let i = 0; i < 12; i++) { _ep[i] = cube.ep[i]; _eo[i] = cube.eo[i]; }
  for (const m of path) {
    const mv = MOVE[m];
    for (let i = 0; i < 8; i++) { _tcp[i] = _cp[mv.cp[i]]; _tco[i] = (_co[mv.cp[i]] + mv.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { _tep[i] = _ep[mv.ep[i]]; _teo[i] = (_eo[mv.ep[i]] + mv.eo[i]) & 1; }
    for (let i = 0; i < 8; i++) { _cp[i] = _tcp[i]; _co[i] = _tco[i]; }
    for (let i = 0; i < 12; i++) { _ep[i] = _tep[i]; _eo[i] = _teo[i]; }
  }
  return [permRank(_cp, 8), permRank(_ep, 8), permRank(_ep, 4, 8, 8)];
}

// Quick solve: shortest phase-1 length (first found), then optimal phase 2.
function quickSolve(cube) {
  const twist = twistOf(cube), flip = flipOf(cube), slice = sliceOf(cube);
  const lb = prune1(twist, flip, slice);
  for (let d1 = lb; d1 <= 14; d1++) {
    const path = [];
    let result = null;
    (function dfs(tw, fl, sl, depth, prev) {
      tick();
      if (result) return;
      if (depth === d1) {
        if (tw === 0 && fl === 0 && sl === SLICE_GOAL) result = path.slice();
        return;
      }
      if (prune1(tw, fl, sl) > d1 - depth) return;
      if (tw === 0 && fl === 0 && sl === SLICE_GOAL) return; // in G1 early: shorter d1 covers it
      for (let m = 0; m < 18; m++) {
        const face = (m / 3) | 0;
        if (face === prev || face === prev - 3) continue;
        path.push(m);
        dfs(T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m], depth + 1, face);
        path.pop();
        if (result) return;
      }
    })(twist, flip, slice, 0, -1);
    if (result) {
      const [c, u, s] = phase2CoordsAfter(cube, result);
      const out = result.slice();
      const prevFace = result.length ? (result[result.length - 1] / 3) | 0 : -1;
      const len2 = searchPhase2(c, u, s, 20, prevFace, out);
      if (len2 >= 0) return out;
    }
  }
  return null;
}

// Improvement: enumerate phase-1 solutions of increasing length; for each G1
// state whose phase-2 lower bound could beat `best`, search phase 2 capped at
// best - 1 - d1 (and at most lb2 + 5, beyond which a node is rarely the one
// that improves).  Updates holder.best / holder.moves.  Throws ABORT when the
// node budget is spent.
function improve(cube, holder, d1From = 0, d1To = 12) {
  const twist = twistOf(cube), flip = flipOf(cube), slice = sliceOf(cube);
  const lb = Math.max(prune1(twist, flip, slice), d1From);
  const path = [];
  for (let d1 = lb; d1 <= d1To && d1 + 2 < holder.best; d1++) {
    (function dfs(tw, fl, sl, depth, prev) {
      if (++nodeCount > nodeBudget) throw ABORT;
      if ((nodeCount & 0x3ffff) === 0 && Date.now() - WALL_START > WALL_LIMIT_MS) throw ABORT;
      if (depth === d1) {
        if (tw !== 0 || fl !== 0 || sl !== SLICE_GOAL) return;
        const [c, u, s] = phase2CoordsAfter(cube, path);
        const lb2 = prune2(c, u, s);
        if (d1 + lb2 >= holder.best) return;
        const cap = Math.min(holder.best - 1 - d1, lb2 + 5);
        const out = path.slice();
        const prevFace = path.length ? (path[path.length - 1] / 3) | 0 : -1;
        const len2 = searchPhase2(c, u, s, cap, prevFace, out);
        if (len2 >= 0 && out.length < holder.best) {
          holder.best = out.length;
          holder.moves = out;
        }
        return;
      }
      const rem = d1 - depth;
      if (tw === 0 && fl === 0 && sl === SLICE_GOAL) return;
      const twBase = tw * 18, flBase = fl * 18, slBase = sl * 18;
      for (const m of MOVES_AFTER[prev + 1]) {
        const face = FACE_OF[m];
        const nt = T.twistMove[twBase + m], nf = T.flipMove[flBase + m], ns = T.sliceMove[slBase + m];
        const qa = pruneTwistSlice[nt * 495 + ns], qb = pruneFlipSlice[nf * 495 + ns];
        if ((qa > qb ? qa : qb) > rem - 1 || pruneTwistFlip[nt * 2048 + nf] > rem - 1) continue;
        path.push(m);
        dfs(nt, nf, ns, depth + 1, face);
        path.pop();
      }
    })(twist, flip, slice, 0, -1);
    if (holder.best <= 14) return;
  }
}


// ---- axis conjugation -------------------------------------------------------
// Rotating the whole cube and relabelling colours conjugates the cube state:
// the UD-axis two-phase search on the conjugated cube is a two-phase search
// for a different axis (RL or FB) on the original.  Facelet geometry: each
// facelet has a cubie position (x=R, y=U, z=F) and an outward normal.
function faceletGeom(i) {
  const face = (i / 9) | 0, r = ((i % 9) / 3) | 0, c = i % 3;
  switch (face) {
    case 0: return [[c - 1, 1, r - 1], [0, 1, 0]];        // U: F at bottom
    case 1: return [[1, 1 - r, 1 - c], [1, 0, 0]];        // R
    case 2: return [[c - 1, 1 - r, 1], [0, 0, 1]];        // F
    case 3: return [[c - 1, -1, 1 - r], [0, -1, 0]];      // D: F at top
    case 4: return [[-1, 1 - r, c - 1], [-1, 0, 0]];      // L
    default: return [[1 - c, 1 - r, -1], [0, 0, -1]];     // B
  }
}
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function makeRotation(fn) {
  // dest[i]: where sticker i lands; rho[f]: face that face f's normal maps to.
  const key = (p, n) => p.join(',') + '|' + n.join(',');
  const indexOf = new Map();
  for (let i = 0; i < 54; i++) { const [p, n] = faceletGeom(i); indexOf.set(key(p, n), i); }
  const dest = new Array(54);
  for (let i = 0; i < 54; i++) {
    const [p, n] = faceletGeom(i);
    dest[i] = indexOf.get(key(fn(p), fn(n)));
  }
  const rho = FACE_NORMAL.map((n) => {
    const m = fn(n);
    return FACE_NORMAL.findIndex((v) => v[0] === m[0] && v[1] === m[1] && v[2] === m[2]);
  });
  const rhoInv = new Array(6);
  rho.forEach((f, i) => { rhoInv[f] = i; });
  return { dest, rho, rhoInv };
}
const ROTATIONS = [
  makeRotation(([x, y, z]) => [x, y, z]),   // UD axis
  makeRotation(([x, y, z]) => [y, -x, z]),  // UD axis -> RL axis
  makeRotation(([x, y, z]) => [x, z, -y]),  // UD axis -> FB axis
];
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
function conjugate(cube, rot) {
  const s = toFacelets(cube);
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.dest[i]] = FACES[rot.rho[FACES.indexOf(s[i])]];
  return fromFacelets(out.join(''));
}
// A solution in the conjugated frame maps back by renaming faces via rhoInv.
function unconjugateMoves(moves, rot) {
  return moves.map((m) => rot.rhoInv[(m / 3) | 0] * 3 + (m % 3));
}

// Merge adjacent same-face moves; also combine A B A (B opposite A) since
// opposite faces commute.  Returns a no-longer equivalent sequence.
function simplify(moves) {
  let seq = moves.map((m) => [(m / 3) | 0, (m % 3) + 1]); // face, quarter turns
  let changed = true;
  while (changed) {
    changed = false;
    const out = [];
    for (const [f, q] of seq) {
      if (out.length && out[out.length - 1][0] === f) {
        out[out.length - 1][1] = (out[out.length - 1][1] + q) % 4;
        if (out[out.length - 1][1] === 0) out.pop();
        changed = true;
      } else out.push([f, q]);
    }
    seq = out;
    for (let i = 0; i + 2 < seq.length; i++) {
      const [f1, q1] = seq[i], [f2] = seq[i + 1], [f3, q3] = seq[i + 2];
      const opp = f1 < 3 ? f1 + 3 : f1 - 3;
      if (f3 === f1 && f2 === opp) {
        const q = (q1 + q3) % 4;
        seq.splice(i, 3, ...(q ? [[f2, seq[i + 1][1]], [f1, q]] : [[f2, seq[i + 1][1]]]));
        changed = true;
        break;
      }
    }
  }
  return seq.map(([f, q]) => f * 3 + (q - 1));
}

function invertMoves(moves) {
  return moves.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (2 - (m % 3)));
}

// ---- main -------------------------------------------------------------------
const NODE_BUDGET_PER_CUBE = 6500000; // calibrated: ~3.3 s/cube worst case

function main() {
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const ids = readdirSync(I).filter((x) => /^i\d+$/.test(x)).sort();
  const jobs = [];
  for (const id of ids) {
    const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(text);
    jobs.push({ id, cube, holder: { best: Infinity, moves: null } });
  }
  // Pass 1: a valid solution for every cube, both directions.
  nodeBudget = Infinity;
  for (const job of jobs) {
    if (!job.cube) { job.holder = { best: 0, moves: [] }; continue; }
    if (isSolved(job.cube)) { job.holder = { best: 0, moves: [] }; continue; }
    const direct = quickSolve(job.cube);
    if (direct) job.holder = { best: direct.length, moves: direct };
    const inv = quickSolve(inverseCube(job.cube));
    if (inv) {
      const moves = invertMoves(inv);
      if (moves.length < job.holder.best) job.holder = { best: moves.length, moves };
    }
  }
  // Pass 2: improvement over 6 variants (3 axes x direct/inverse) under a
  // shared deterministic node pool; unused budget rolls forward.
  let pool = NODE_BUDGET_PER_CUBE * jobs.length;
  for (let i = 0; i < jobs.length; i++) {
    const job = jobs[i];
    if (!job.cube || job.holder.best <= 14) continue;
    const share = Math.floor(pool / (jobs.length - i));
    const startNodes = nodeCount;
    const variants = [];
    for (const rot of ROTATIONS) {
      const conj = conjugate(job.cube, rot);
      variants.push({ cube: conj, rot, inv: false });
      variants.push({ cube: inverseCube(conj), rot, inv: true });
    }
    // Rounds of tasks: shallow phase-1 and d1=12 for every variant first
    // (essential), then deeper levels with whatever budget remains.
    const rounds = [
      variants.map((v) => [v, 0, 11]).concat(variants.map((v) => [v, 12, 12])),
      variants.map((v) => [v, 13, 13]),
      variants.map((v) => [v, 14, 14]),
    ];
    for (const tasks of rounds) {
      let left = tasks.length;
      for (const [v, d1From, d1To] of tasks) {
        if (job.holder.best <= 14) break;
        const remaining = share - (nodeCount - startNodes);
        if (remaining <= 0) break;
        const slice = Math.max(1, Math.floor(remaining / left));
        left--;
        nodeBudget = nodeCount + slice;
        const holder = { best: job.holder.best, moves: null };
        try { improve(v.cube, holder, d1From, d1To); } catch (e) { if (e !== ABORT) throw e; }
        if (holder.moves && holder.best < job.holder.best) {
          let moves = v.inv ? invertMoves(holder.moves) : holder.moves;
          moves = unconjugateMoves(moves, v.rot);
          job.holder = { best: holder.best, moves };
        }
        if (Date.now() - WALL_START > WALL_LIMIT_MS) break;
      }
      if (Date.now() - WALL_START > WALL_LIMIT_MS) break;
    }
    pool -= Math.min(share, nodeCount - startNodes);
    if (Date.now() - WALL_START > WALL_LIMIT_MS) break;
  }
  for (const job of jobs) {
    let moves = job.holder.moves ? simplify(job.holder.moves) : [];
    if (job.cube && !isSolved(applyMoves(job.cube, moves))) {
      // Should never happen; fall back to the unsimplified solution.
      moves = job.holder.moves ?? [];
    }
    mkdirSync(join(O, job.id), { recursive: true });
    const text = moves.map((m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3]).join(' ');
    writeFileSync(join(O, job.id, 'solution.txt'), text + '\n');
  }
}

main();
