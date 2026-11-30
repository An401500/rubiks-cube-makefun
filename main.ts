// Rubik's Cube solver, two-phase IDA* (Kociemba), written from scratch for
// make.fun rubiks-cube-solver-01-run-20261129.
//
// One run solves a whole set of 10 cubes from /input/<id>/cube.txt and writes
// /output/<id>/solution.txt for each. Deterministic: every search is cut off by
// a fixed node budget, never by the wall clock; no Date, no randomness.
//
// Coordinates (all move tables and pruning tables are built at startup by BFS):
//   phase 1: corner twist (3^7 = 2187), edge flip (2^11 = 2048),
//            UD-slice edge placement (C(12,4)*4! = 11880)
//            pruning: twist*flip combined (2187*2048, max depth 9) and slice
//   phase 2: corner permutation (8! = 40320), UD-edge permutation (8! = 40320),
//            slice-edge permutation (4! = 24), pruned by the marginal tables
//            and the joint corner/slice and edge/slice tables (40320*24 each)
//   moves: 18 in phase 1, 10 in phase 2 (U,D quarter/half, R2,L2,F2,B2)
//
// Search: for phase-1 depth d1 from its lower bound upward, enumerate up to 60
// diverse phase-1 solutions (one per shared prefix, so the sample is not 60
// copies of one state), rank them by their phase-2 lower bound, run phase-2
// IDA* for the shortest completion of each, and keep the shortest total.
// Node budgets keep the run inside the 60 s wall.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cube model
// Move definitions follow the kit's subject cube (generator/subject/cube.mjs):
// faces U,R,F,D,L,B; corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB; edges
// UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR. A move number is face*3+power
// (power 0 = quarter turn, 1 = half turn, 2 = counter-quarter).
const FACES = 'URFDLB';
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

const fIdx = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [fIdx('U', 9), fIdx('R', 1), fIdx('F', 3)], [fIdx('U', 7), fIdx('F', 1), fIdx('L', 3)],
  [fIdx('U', 1), fIdx('L', 1), fIdx('B', 3)], [fIdx('U', 3), fIdx('B', 1), fIdx('R', 3)],
  [fIdx('D', 3), fIdx('F', 9), fIdx('R', 7)], [fIdx('D', 1), fIdx('L', 9), fIdx('F', 7)],
  [fIdx('D', 7), fIdx('B', 9), fIdx('L', 7)], [fIdx('D', 9), fIdx('R', 9), fIdx('B', 7)],
];
const EDGE_FACELET = [
  [fIdx('U', 6), fIdx('R', 2)], [fIdx('U', 8), fIdx('F', 2)], [fIdx('U', 4), fIdx('L', 2)], [fIdx('U', 2), fIdx('B', 2)],
  [fIdx('D', 6), fIdx('R', 8)], [fIdx('D', 2), fIdx('F', 8)], [fIdx('D', 4), fIdx('L', 8)], [fIdx('D', 8), fIdx('B', 8)],
  [fIdx('F', 6), fIdx('R', 4)], [fIdx('F', 4), fIdx('L', 6)], [fIdx('B', 6), fIdx('L', 4)], [fIdx('B', 4), fIdx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

class Cube {
  constructor(o) {
    this.cp = o ? o.cp.slice() : [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = o ? o.co.slice() : [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = o ? o.ep.slice() : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = o ? o.eo.slice() : [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  clone() { return new Cube(this); }
  turn(m) {
    const face = BASIC[(m / 3) | 0];
    for (let k = 0; k <= m % 3; k++) {
      const cp = new Array(8); const co = new Array(8);
      for (let to = 0; to < 8; to++) { const from = face.cp[to]; cp[to] = this.cp[from]; co[to] = (this.co[from] + face.co[to]) % 3; }
      this.cp = cp; this.co = co;
      const ep = new Array(12); const eo = new Array(12);
      for (let to = 0; to < 12; to++) { const from = face.ep[to]; ep[to] = this.ep[from]; eo[to] = (this.eo[from] + face.eo[to]) % 2; }
      this.ep = ep; this.eo = eo;
    }
    return this;
  }
  apply(moves) { for (const m of moves) this.turn(m); return this; }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
    const seenC = new Set();
    for (let i = 0; i < 8; i++) {
      let ori = 0;
      while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
      const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
      const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j);
      c.cp[i] = j; c.co[i] = ori;
    }
    const seenE = new Set();
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_FACELET[i][0]]; const b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j);
      c.ep[i] = j; c.eo[i] = o;
    }
    return c;
  }
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates
// twist: base-3 of co[0..6]; flip: base-2 of eo[0..10]
// slice: C(12,4) combination rank * 24 + Lehmer permutation of the 4 slice edges
// perm8: Lehmer code of 8 items; perm4: Lehmer code of 4 items
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function binom(n, k) {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
function encTwist(co) { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + co[i]; return t; }
function decTwist(t, co) {
  let s = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; s += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (s % 3)) % 3;
}
function encFlip(eo) { let f = 0; for (let i = 0; i < 11; i++) f = f * 2 + eo[i]; return f; }
function decFlip(f, eo) {
  let s = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = f % 2; s += eo[i]; f = (f / 2) | 0; }
  eo[11] = s % 2;
}
function encPerm(a, n) {
  let code = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    code += c * FACT[n - 1 - i];
  }
  return code;
}
function decPermClean(code, n, a) {
  const vals = [];
  for (let v = 0; v < n; v++) vals.push(v);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const c = (code / f) | 0;
    code %= f;
    a[i] = vals.splice(c, 1)[0];
  }
}
// slice: C(12,4) combination rank * 24 + Lehmer permutation of the 4 slice
// edges. The rank is flipped (494 - rank) so the solved state, slice edges in
// slots 8..11, has coordinate 0 like every other coordinate here.
function encSlice(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  let rank = 0;
  for (let i = 0; i < 4; i++) rank += binom(pos[i], i + 1);
  const perm = [ep[pos[0]] - 8, ep[pos[1]] - 8, ep[pos[2]] - 8, ep[pos[3]] - 8];
  return (494 - rank) * 24 + encPerm(perm, 4);
}
function decSlice(s, ep) {
  const rank = 494 - ((s / 24) | 0);
  const perm = new Array(4);
  decPermClean(s % 24, 4, perm);
  let r = rank;
  const pos = new Array(4);
  for (let i = 3; i >= 0; i--) {
    // largest q with C(q, i+1) <= r
    let q = i;
    while (binom(q + 1, i + 1) <= r) q++;
    pos[i] = q;
    r -= binom(q, i + 1);
  }
  for (let i = 0; i < 12; i++) ep[i] = -1;
  let u = 0;
  for (let i = 0; i < 12; i++) {
    if (pos.includes(i)) continue;
    ep[i] = u++;
  }
  for (let i = 0; i < 4; i++) ep[pos[i]] = perm[i] + 8;
}

// Apply one BASIC face turn (once) to orientation-only arrays, in place via temp.
function twistOnce(co, face) {
  const old = co.slice();
  for (let to = 0; to < 8; to++) co[to] = (old[face.cp[to]] + face.co[to]) % 3;
}
function flipOnce(eo, face) {
  const old = eo.slice();
  for (let to = 0; to < 12; to++) eo[to] = (old[face.ep[to]] + face.eo[to]) % 2;
}
function permOnce(p, face, n, isEdge) {
  const old = p.slice();
  const tab = isEdge ? face.ep : face.cp;
  for (let to = 0; to < n; to++) p[to] = old[tab[to]];
}

// ---------------------------------------------------------------- move tables
const twistMove = new Uint16Array(2187 * 18);
const flipMove = new Uint16Array(2048 * 18);
const sliceMove = new Uint16Array(11880 * 18);
const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2
const cpMove = new Uint16Array(40320 * 10);
const epMove = new Uint16Array(40320 * 10);
const spMove = new Uint8Array(24 * 10);

function buildMoveTables() {
  const co = new Array(8); const eo = new Array(12); const ep = new Array(12);
  const cp = new Array(8); const e8 = new Array(8); const sp = new Array(4);
  for (let t = 0; t < 2187; t++) {
    decTwist(t, co);
    for (let m = 0; m < 18; m++) {
      const face = BASIC[(m / 3) | 0];
      const n = (m % 3) + 1;
      const c2 = co.slice();
      for (let k = 0; k < n; k++) twistOnce(c2, face);
      twistMove[t * 18 + m] = encTwist(c2);
    }
  }
  for (let fl = 0; fl < 2048; fl++) {
    decFlip(fl, eo);
    for (let m = 0; m < 18; m++) {
      const face = BASIC[(m / 3) | 0];
      const n = (m % 3) + 1;
      const e2 = eo.slice();
      for (let k = 0; k < n; k++) flipOnce(e2, face);
      flipMove[fl * 18 + m] = encFlip(e2);
    }
  }
  for (let s = 0; s < 11880; s++) {
    decSlice(s, ep);
    for (let m = 0; m < 18; m++) {
      const face = BASIC[(m / 3) | 0];
      const n = (m % 3) + 1;
      const e2 = ep.slice();
      for (let k = 0; k < n; k++) permOnce(e2, face, 12, true);
      sliceMove[s * 18 + m] = encSlice(e2);
    }
  }
  for (let c = 0; c < 40320; c++) {
    decPermClean(c, 8, cp);
    for (let mi = 0; mi < 10; mi++) {
      const face = BASIC[(P2MOVES[mi] / 3) | 0];
      const n = (P2MOVES[mi] % 3) + 1;
      const c2 = cp.slice();
      for (let k = 0; k < n; k++) permOnce(c2, face, 8, false);
      cpMove[c * 10 + mi] = encPerm(c2, 8);
    }
  }
  for (let e = 0; e < 40320; e++) {
    decPermClean(e, 8, e8);
    for (let i = 0; i < 8; i++) ep[i] = e8[i];
    for (let i = 8; i < 12; i++) ep[i] = i;
    for (let mi = 0; mi < 10; mi++) {
      const face = BASIC[(P2MOVES[mi] / 3) | 0];
      const n = (P2MOVES[mi] % 3) + 1;
      const e2 = ep.slice();
      for (let k = 0; k < n; k++) permOnce(e2, face, 12, true);
      epMove[e * 10 + mi] = encPerm(e2.slice(0, 8), 8);
    }
  }
  for (let s = 0; s < 24; s++) {
    decPermClean(s, 4, sp);
    for (let i = 0; i < 8; i++) ep[i] = i;
    for (let i = 0; i < 4; i++) ep[8 + i] = sp[i] + 8;
    for (let mi = 0; mi < 10; mi++) {
      const face = BASIC[(P2MOVES[mi] / 3) | 0];
      const n = (P2MOVES[mi] % 3) + 1;
      const e2 = ep.slice();
      for (let k = 0; k < n; k++) permOnce(e2, face, 12, true);
      const s2 = [e2[8] - 8, e2[9] - 8, e2[10] - 8, e2[11] - 8];
      spMove[s * 10 + mi] = encPerm(s2, 4);
    }
  }
}

// ---------------------------------------------------------------- pruning tables (BFS, exact distances)
function bfsPrune(size, moves, nextFn) {
  const prun = new Int8Array(size).fill(-1);
  const queue = new Int32Array(size);
  prun[0] = 0;
  queue[0] = 0;
  let qh = 0; let qt = 1;
  while (qh < qt) {
    const cur = queue[qh++];
    const d = prun[cur];
    for (let mi = 0; mi < moves; mi++) {
      const ni = nextFn(cur, mi);
      if (prun[ni] === -1) { prun[ni] = d + 1; queue[qt++] = ni; }
    }
  }
  return prun;
}

let tfPrun, slicePrun, cpPrun, epPrun, spPrun, cpSpPrun, epSpPrun;
function buildPruneTables() {
  tfPrun = bfsPrune(2187 * 2048, 18, (cur, m) => {
    const t = (cur / 2048) | 0; const f = cur % 2048;
    return twistMove[t * 18 + m] * 2048 + flipMove[f * 18 + m];
  });
  slicePrun = bfsPrune(11880, 18, (cur, m) => sliceMove[cur * 18 + m]);
  cpPrun = bfsPrune(40320, 10, (cur, mi) => cpMove[cur * 10 + mi]);
  epPrun = bfsPrune(40320, 10, (cur, mi) => epMove[cur * 10 + mi]);
  spPrun = bfsPrune(24, 10, (cur, mi) => spMove[cur * 10 + mi]);
  // Joint phase-2 tables: corner-perm x slice-perm and edge-perm x slice-perm.
  // Each dominates its marginals, so the phase-2 lower bound gets tighter and
  // the phase-2 search prunes harder. (967,680 states each; BFS is cheap.)
  cpSpPrun = bfsPrune(40320 * 24, 10, (cur, mi) => {
    const cp = (cur / 24) | 0; const sp = cur % 24;
    return cpMove[cp * 10 + mi] * 24 + spMove[sp * 10 + mi];
  });
  epSpPrun = bfsPrune(40320 * 24, 10, (cur, mi) => {
    const ep = (cur / 24) | 0; const sp = cur % 24;
    return epMove[ep * 10 + mi] * 24 + spMove[sp * 10 + mi];
  });
}
// Phase-2 lower bound for a (corner perm, edge perm, slice perm) state.
function p2lb(cp, ep, sp) {
  return Math.max(cpPrun[cp], epPrun[ep], spPrun[sp], cpSpPrun[cp * 24 + sp], epSpPrun[ep * 24 + sp]);
}

// ---------------------------------------------------------------- search
// Search budgets (node counts, deterministic — never the wall clock).
// A global cap bounds the whole run's work; each cube gets a fair share of
// what is left, so no cube can starve the ones after it.
const GLOBAL_NODE_CAP = 400000000;
const PER_CUBE_CAP = 40000000;
const P1_SOLUTIONS_PER_DEPTH = 60;
const P1_MAX_DEPTH = 13;
const P2_MAX_DEPTH = 13;

let nodes = 0;
let nodeLimit = 0;
let aborted = false;
const p1Path = new Array(24);
const p2Path = new Array(24);
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face: U<->D, R<->L, F<->B
const seenP1Prefixes = new Set();

function p1Search(t, f, s, depth, prevFace, pathLen, sols) {
  nodes++;
  if (nodes > nodeLimit) { aborted = true; return; }
  if (Math.max(tfPrun[t * 2048 + f], slicePrun[s]) > depth) return;
  if (depth === 0) {
    if (t === 0 && f === 0 && s === 0) {
      // Diversity: solutions sharing their first (len-2) moves are near-copies
      // (same cube up to one move), so keep only one per such prefix.
      let key = 0;
      for (let i = 0; i < pathLen - 2; i++) key = key * 18 + p1Path[i] + 1;
      if (!seenP1Prefixes.has(key)) { seenP1Prefixes.add(key); sols.push(p1Path.slice(0, pathLen)); }
    }
    return;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    // Canonical order for opposite faces (they commute): after D/L/B, the
    // opposite face U/R/F must not follow; every sequence has an equally
    // short canonical representative, so nothing optimal is lost.
    if (prevFace >= 3 && face === OPP[prevFace]) continue;
    p1Path[pathLen] = m;
    p1Search(twistMove[t * 18 + m], flipMove[f * 18 + m], sliceMove[s * 18 + m], depth - 1, face, pathLen + 1, sols);
    if (aborted || sols.length >= P1_SOLUTIONS_PER_DEPTH) return;
  }
}

function p2Search(cp, ep, sp, depth, prevFace, pathLen) {
  nodes++;
  if (nodes > nodeLimit) { aborted = true; return false; }
  if (p2lb(cp, ep, sp) > depth) return false;
  if (depth === 0) return cp === 0 && ep === 0 && sp === 0;
  for (let mi = 0; mi < 10; mi++) {
    const m = P2MOVES[mi];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if (prevFace >= 3 && face === OPP[prevFace]) continue;
    p2Path[pathLen] = m;
    if (p2Search(cpMove[cp * 10 + mi], epMove[ep * 10 + mi], spMove[sp * 10 + mi], depth - 1, face, pathLen + 1)) return true;
    if (aborted) return false;
  }
  return false;
}

function solveCube(cube) {
  const t0 = encTwist(cube.co);
  const f0 = encFlip(cube.eo);
  const s0 = encSlice(cube.ep);
  let bestLen = Infinity;
  let bestSeq = null;
  const lb = Math.max(tfPrun[t0 * 2048 + f0], slicePrun[s0]);
  const p2coords = (seq1) => {
    const c2 = cube.clone().apply(seq1);
    return [encPerm(c2.cp, 8), encPerm(c2.ep.slice(0, 8), 8),
      encPerm([c2.ep[8] - 8, c2.ep[9] - 8, c2.ep[10] - 8, c2.ep[11] - 8], 4)];
  };
  for (let d1 = lb; d1 <= P1_MAX_DEPTH && d1 < bestLen; d1++) {
    const sols = [];
    aborted = false;
    seenP1Prefixes.clear();
    p1Search(t0, f0, s0, d1, -1, 0, sols);
    const p1Aborted = aborted;
    // Try the most promising phase-1 states first (smallest phase-2 lower
    // bound): a good best early tightens the limit for the rest, so failed
    // phase-2 attempts end sooner and the budget reaches further.
    const ranked = sols.map((seq1) => {
      const [cp, ep, sp] = p2coords(seq1);
      return { seq1, cp, ep, sp, lb2: p2lb(cp, ep, sp) };
    }).sort((a, b) => a.lb2 - b.lb2);
    // Use whatever solutions the search found, even if it ran out of budget.
    for (const { seq1, cp, ep, sp, lb2 } of ranked) {
      if (d1 >= bestLen) break;
      const limit = bestLen === Infinity ? P2_MAX_DEPTH : Math.min(P2_MAX_DEPTH, bestLen - 1 - d1);
      if (lb2 > limit) continue;
      for (let d2 = lb2; d2 <= limit; d2++) {
        aborted = false;
        if (p2Search(cp, ep, sp, d2, -1, 0)) {
          bestLen = d1 + d2;
          bestSeq = seq1.concat(p2Path.slice(0, d2));
          break;
        }
        if (aborted) break;
      }
      if (aborted) break;
    }
    if (p1Aborted || aborted) break;
  }
  if (bestSeq === null) {
    // Desperate fallback: wider limits, first solution found, within the
    // budget this cube still has.
    for (let d1 = lb; d1 <= 14 && bestSeq === null; d1++) {
      const sols = [];
      aborted = false;
      seenP1Prefixes.clear();
      p1Search(t0, f0, s0, d1, -1, 0, sols);
      const p1Aborted = aborted;
      for (const seq1 of sols) {
        const [cp, ep, sp] = p2coords(seq1);
        for (let d2 = p2lb(cp, ep, sp); d2 <= 18; d2++) {
          aborted = false;
          if (p2Search(cp, ep, sp, d2, -1, 0)) {
            bestSeq = seq1.concat(p2Path.slice(0, d2));
            break;
          }
          if (aborted) break;
        }
        if (bestSeq !== null || aborted) break;
      }
      if (p1Aborted || aborted) break;
    }
  }
  return bestSeq;
}

// ---------------------------------------------------------------- main
buildMoveTables();
buildPruneTables();

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(I).sort();
ids.forEach((id, idx) => {
  const cubesLeft = ids.length - idx;
  const remaining = GLOBAL_NODE_CAP - nodes;
  let cubeBudget = Math.floor(remaining / cubesLeft);
  if (cubeBudget > PER_CUBE_CAP) cubeBudget = PER_CUBE_CAP;
  if (cubeBudget < 0) cubeBudget = 0;
  nodeLimit = nodes + cubeBudget;
  const cube = Cube.fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  // A cube string this build cannot parse must not take the whole set down
  // with it: that one instance is answered empty (it scores 0) and the rest
  // are still solved, instead of a throw losing every instance in the set.
  const seq = cube === null ? null : solveCube(cube);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (seq ?? []).map(moveName).join(' ') + '\n');
});
