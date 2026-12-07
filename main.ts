// Two-phase Rubik's Cube solver with extended phase-1 enumeration across
// symmetry views (rotations/reflections of the cube, plus the inverse cube).
// Deterministic: the search is budgeted by visited nodes, never by the clock.
//
// Method (Kociemba two-phase, implemented from scratch):
//   Phase 1 coordinates: corner twist (3^7), edge flip (2^11), UD-slice
//   combination (C(12,4)); pruning tables twist x slice, flip x slice and
//   twist x flip, built by BFS at startup. The twist x flip table prunes
//   the phase-1 enumeration hard enough that a smaller node budget beats
//   the earlier two-table search.
//   Phase 2 coordinates: corner permutation (8!), UD-edge permutation (8!),
//   slice-edge permutation (4!); pruning tables corner x slice-perm and
//   edge x slice-perm.
//   Phase-1 solutions are enumerated at increasing length (not just the
//   first one found) and phase 2 is solved optimally (IDA*) under a cap
//   that only accepts totals strictly shorter than the best solution so
//   far. A fixed node pool is shared across the whole set: first every
//   core view (three axes x cube/inverse) up to phase-1 depth 11, then
//   depth-12 rounds for the hardest cubes first, then the remaining
//   rotation/reflection views. Move tables are derived from the 3D
//   geometry of the cube (facelet positions/normals), so the notation
//   needs no transcribed permutation tables.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const NODE_BUDGET_PER_CUBE = 44000000;
const D1_BEST_OFFSET = 7; // phase-1 depth cap = best - offset (99 = no cap beyond 13)
const PASSA_CHUNK = 2200000;
const SLICE_CHUNK = 16000000;
const ROT_CHUNK = 300000;
const REFL_CHUNK = 300000;

// ---------- cube geometry: facelet positions and normals ----------
// Faces U R F D L B, nine facelets each, row by row as seen from outside
// (U up for R/F/L/B, F at the bottom of U's picture, F at the top of D's).
const FP = []; // position [x,y,z], x=R, y=U, z=F
const FN = []; // outward normal
for (let face = 0; face < 6; face++) {
  for (let row = 0; row < 3; row++) {
    for (let col = 0; col < 3; col++) {
      let p, n;
      if (face === 0) { p = [col - 1, 1, row - 1]; n = [0, 1, 0]; }        // U
      else if (face === 1) { p = [1, 1 - row, 1 - col]; n = [1, 0, 0]; }   // R
      else if (face === 2) { p = [col - 1, 1 - row, 1]; n = [0, 0, 1]; }   // F
      else if (face === 3) { p = [col - 1, -1, 1 - row]; n = [0, -1, 0]; } // D
      else if (face === 4) { p = [-1, 1 - row, col - 1]; n = [-1, 0, 0]; } // L
      else { p = [1 - col, 1 - row, -1]; n = [0, 0, -1]; }                 // B
      FP.push(p); FN.push(n);
    }
  }
}
const faceletIndex = new Map();
for (let i = 0; i < 54; i++) faceletIndex.set(FP[i].join(',') + '|' + FN[i].join(','), i);
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];

// Corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR.
const CORNER_POS = [[1,1,1],[-1,1,1],[-1,1,-1],[1,1,-1],[1,-1,1],[-1,-1,1],[-1,-1,-1],[1,-1,-1]];
const CORNER_FACES = [['U','R','F'],['U','F','L'],['U','L','B'],['U','B','R'],
                      ['D','F','R'],['D','L','F'],['D','B','L'],['D','R','B']];
const EDGE_POS = [[1,1,0],[0,1,1],[-1,1,0],[0,1,-1],[1,-1,0],[0,-1,1],[-1,-1,0],[0,-1,-1],
                  [1,0,1],[-1,0,1],[-1,0,-1],[1,0,-1]];
const EDGE_FACES = [['U','R'],['U','F'],['U','L'],['U','B'],['D','R'],['D','F'],['D','L'],['D','B'],
                    ['F','R'],['F','L'],['B','L'],['B','R']];
const CORNER_FACELET = CORNER_POS.map((p, i) =>
  CORNER_FACES[i].map((f) => faceletIndex.get(p.join(',') + '|' + FACE_NORMAL[FACES.indexOf(f)].join(','))));
const EDGE_FACELET = EDGE_POS.map((p, i) =>
  EDGE_FACES[i].map((f) => faceletIndex.get(p.join(',') + '|' + FACE_NORMAL[FACES.indexOf(f)].join(','))));

function parseFacelets(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    const a = s[CORNER_FACELET[i][ori]];
    const b = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const c = s[CORNER_FACELET[i][(ori + 2) % 3]];
    let j = -1;
    for (let k = 0; k < 8; k++) {
      const cf = CORNER_FACES[k];
      if (cf[0] === a && cf[1] === b && cf[2] === c) { j = k; break; }
    }
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = -1, o = 0;
    for (let k = 0; k < 12; k++) {
      const ef = EDGE_FACES[k];
      if (ef[0] === a && ef[1] === b) { j = k; o = 0; break; }
      if (ef[0] === b && ef[1] === a) { j = k; o = 1; break; }
    }
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

function toFacelets(cube) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++)
    for (let n = 0; n < 3; n++)
      out[CORNER_FACELET[i][(n + cube.co[i]) % 3]] = CORNER_FACES[cube.cp[i]][n];
  for (let i = 0; i < 12; i++)
    for (let n = 0; n < 2; n++)
      out[EDGE_FACELET[i][(n + cube.eo[i]) % 2]] = EDGE_FACES[cube.ep[i]][n];
  return out.join('');
}

// Compose state with a move cubie: result = state then move.
function compose(state, m) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { const f = m.cp[i]; cp[i] = state.cp[f]; co[i] = (state.co[f] + m.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const f = m.ep[i]; ep[i] = state.ep[f]; eo[i] = (state.eo[f] + m.eo[i]) & 1; }
  return { cp, co, ep, eo };
}
const IDENTITY = { cp: [0,1,2,3,4,5,6,7], co: [0,0,0,0,0,0,0,0],
                   ep: [0,1,2,3,4,5,6,7,8,9,10,11], eo: [0,0,0,0,0,0,0,0,0,0,0,0] };

// Derive the 18 moves from geometry: a clockwise quarter turn of a face is a
// -90 degree rotation of its layer about the face normal.
function quarterTurnPerm(face) {
  const axis = FACE_NORMAL[face];
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const p = FP[i], n = FN[i];
    const layer = p[0] * axis[0] + p[1] * axis[1] + p[2] * axis[2];
    if (layer !== 1) { perm[i] = i; continue; }
    const rot = (v) => {
      const par = v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2];
      const cx = axis[1] * v[2] - axis[2] * v[1];
      const cy = axis[2] * v[0] - axis[0] * v[2];
      const cz = axis[0] * v[1] - axis[1] * v[0];
      return [par * axis[0] - cx, par * axis[1] - cy, par * axis[2] - cz];
    };
    perm[i] = faceletIndex.get(rot(p).join(',') + '|' + rot(n).join(','));
  }
  return perm;
}
const SOLVED_FACELETS = toFacelets(IDENTITY);
const MOVES = []; // 18 move cubies, index = face*3 + power (0 quarter, 1 half, 2 prime)
for (let face = 0; face < 6; face++) {
  const perm = quarterTurnPerm(face);
  const arr = new Array(54);
  for (let i = 0; i < 54; i++) arr[perm[i]] = SOLVED_FACELETS[i];
  const quarter = parseFacelets(arr.join(''));
  const half = compose(quarter, quarter);
  const prime = compose(half, quarter);
  MOVES.push(quarter, half, prime);
}

// ---------- coordinates ----------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POPCOUNT = new Uint8Array(256);
for (let i = 1; i < 256; i++) POPCOUNT[i] = POPCOUNT[i >> 1] + (i & 1);
function permRank(p, n) {
  let rank = 0, mask = 0;
  for (let i = 0; i < n; i++) {
    const v = p[i];
    const smallerUnused = v - POPCOUNT[mask & ((1 << v) - 1)];
    rank += smallerUnused * FACT[n - 1 - i];
    mask |= 1 << v;
  }
  return rank;
}
function permUnrank(rank, n, out) {
  const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    let k = (rank / FACT[n - 1 - i]) | 0;
    rank -= k * FACT[n - 1 - i];
    let v = -1;
    while (k >= 0) { v++; if (!used[v]) k--; }
    used[v] = true; out[i] = v;
  }
  return out;
}
const CHOOSE = [];
for (let n = 0; n <= 12; n++) {
  CHOOSE.push(new Array(13).fill(0));
  CHOOSE[n][0] = 1;
  for (let k = 1; k <= n; k++) CHOOSE[n][k] = (CHOOSE[n - 1][k - 1] || 0) + (CHOOSE[n - 1][k] || 0);
}
function sliceRank(ep) {
  let rank = 0, seen = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { seen++; rank += CHOOSE[i][seen]; }
  return rank;
}
const SLICE_SOLVED = 494; // positions 8,9,10,11
function twistCoord(co) { let t = 0; for (let i = 6; i >= 0; i--) t = t * 3 + co[i]; return t; }
function flipCoord(eo) { let t = 0; for (let i = 10; i >= 0; i--) t = t * 2 + eo[i]; return t; }

// ---------- move tables ----------
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2
const twistMove = new Uint16Array(2187 * 18);
const flipMove = new Uint16Array(2048 * 18);
const sliceMove = new Uint16Array(495 * 18);
const cornerMove = new Uint16Array(40320 * 10);
const udEdgeMove = new Uint16Array(40320 * 10);
const slicePermMove = new Uint16Array(24 * 10);

for (let t = 0; t < 2187; t++) {
  const co = new Array(8); let x = t, sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = x % 3; sum += co[i]; x = (x / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
  for (let m = 0; m < 18; m++) {
    const mv = MOVES[m], nco = new Array(8);
    for (let i = 0; i < 8; i++) nco[i] = (co[mv.cp[i]] + mv.co[i]) % 3;
    twistMove[t * 18 + m] = twistCoord(nco);
  }
}
for (let t = 0; t < 2048; t++) {
  const eo = new Array(12); let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = (t >> i) & 1; sum += eo[i]; }
  eo[11] = sum & 1;
  for (let m = 0; m < 18; m++) {
    const mv = MOVES[m], neo = new Array(12);
    for (let i = 0; i < 12; i++) neo[i] = (eo[mv.ep[i]] + mv.eo[i]) & 1;
    flipMove[t * 18 + m] = flipCoord(neo);
  }
}
for (let s = 0; s < 495; s++) {
  // unrank slice positions (colex)
  const pos = []; let r = s;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (CHOOSE[p + 1][k] <= r) p++;
    pos.unshift(p); r -= CHOOSE[p][k];
  }
  const ep = new Array(12).fill(-1);
  pos.forEach((p, i) => { ep[p] = 8 + i; });
  let nxt = 0;
  for (let i = 0; i < 12; i++) if (ep[i] < 0) ep[i] = nxt++;
  for (let m = 0; m < 18; m++) {
    const mv = MOVES[m], nep = new Array(12);
    for (let i = 0; i < 12; i++) nep[i] = ep[mv.ep[i]];
    sliceMove[s * 18 + m] = sliceRank(nep);
  }
}
{
  const perm = new Array(8), np = new Array(8);
  for (let c = 0; c < 40320; c++) {
    permUnrank(c, 8, perm);
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVES[P2_MOVES[mi]];
      for (let i = 0; i < 8; i++) np[i] = perm[mv.cp[i]];
      cornerMove[c * 10 + mi] = permRank(np, 8);
      for (let i = 0; i < 8; i++) np[i] = perm[mv.ep[i]];
      udEdgeMove[c * 10 + mi] = permRank(np, 8);
    }
  }
  const perm4 = new Array(4), np4 = new Array(4);
  for (let c = 0; c < 24; c++) {
    permUnrank(c, 4, perm4);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8 + perm4[0], 8 + perm4[1], 8 + perm4[2], 8 + perm4[3]];
    for (let mi = 0; mi < 10; mi++) {
      const mv = MOVES[P2_MOVES[mi]];
      for (let i = 0; i < 4; i++) np4[i] = ep[mv.ep[8 + i]] - 8;
      slicePermMove[c * 10 + mi] = permRank(np4, 4);
    }
  }
}

// ---------- pruning tables (BFS) ----------
function bfsPrune(aSize, bSize, aMove, bMove, nMoves, start) {
  const dist = new Uint8Array(aSize * bSize).fill(255);
  const queue = new Int32Array(aSize * bSize);
  let head = 0, tail = 0;
  dist[start] = 0; queue[tail++] = start;
  while (head < tail) {
    const idx = queue[head++];
    const a = (idx / bSize) | 0, b = idx - a * bSize;
    const d = dist[idx] + 1;
    const aBase = a * nMoves, bBase = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const nidx = aMove[aBase + m] * bSize + bMove[bBase + m];
      if (dist[nidx] === 255) { dist[nidx] = d; queue[tail++] = nidx; }
    }
  }
  return dist;
}
const pruneTwistSlice = bfsPrune(2187, 495, twistMove, sliceMove, 18, SLICE_SOLVED);
const pruneFlipSlice = bfsPrune(2048, 495, flipMove, sliceMove, 18, SLICE_SOLVED);
const pruneTwistFlip = bfsPrune(2187, 2048, twistMove, flipMove, 18, 0);
const pruneCornerSlice = bfsPrune(40320, 24, cornerMove, slicePermMove, 10, 0);
const pruneEdgeSlice = bfsPrune(40320, 24, udEdgeMove, slicePermMove, 10, 0);

// ---------- symmetries (48 orthogonal transforms) ----------
// Matrix rows: out[i] = sign[i] * v[perm[i]].
const SYMS = [];
{
  const perms = [[0,1,2],[0,2,1],[1,0,2],[1,2,0],[2,0,1],[2,1,0]];
  const permSign = [1,-1,-1,1,1,-1];
  for (let pi = 0; pi < 6; pi++) {
    for (let sMask = 0; sMask < 8; sMask++) {
      const sign = [0, 1, 2].map((i) => (sMask & (1 << i)) ? -1 : 1);
      const det = permSign[pi] * sign[0] * sign[1] * sign[2];
      SYMS.push({ perm: perms[pi], sign, det });
    }
  }
}
function symApply(sym, v) {
  return [sym.sign[0] * v[sym.perm[0]], sym.sign[1] * v[sym.perm[1]], sym.sign[2] * v[sym.perm[2]]];
}
function symInverse(sym) {
  // transpose
  const perm = [0, 0, 0], sign = [0, 0, 0];
  for (let i = 0; i < 3; i++) { perm[sym.perm[i]] = i; sign[sym.perm[i]] = sym.sign[i]; }
  return { perm, sign, det: sym.det };
}
// Precompute per-symmetry facelet permutation + colour rename + move map-back.
for (const sym of SYMS) {
  const inv = symInverse(sym);
  sym.faceletPerm = new Array(54);
  for (let i = 0; i < 54; i++) {
    sym.faceletPerm[i] = faceletIndex.get(symApply(sym, FP[i]).join(',') + '|' + symApply(sym, FN[i]).join(','));
  }
  sym.rename = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n = symApply(sym, FACE_NORMAL[f]);
    sym.rename[f] = FACE_NORMAL.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]);
  }
  // A solution move (face f, power p) in the transformed cube maps back to
  // face f0 with sym(normal[f0]) = normal[f]; reflections flip the power.
  sym.moveBack = new Array(18);
  for (let f = 0; f < 6; f++) {
    const n0 = symApply(inv, FACE_NORMAL[f]);
    const f0 = FACE_NORMAL.findIndex((m) => m[0] === n0[0] && m[1] === n0[1] && m[2] === n0[2]);
    for (let p = 0; p < 3; p++) {
      const p0 = sym.det > 0 ? p : (p === 1 ? 1 : 2 - p);
      sym.moveBack[f * 3 + p] = f0 * 3 + p0;
    }
  }
  // Which original axis becomes the phase-1 (y) axis in this view:
  const yAxis = symApply(inv, [0, 1, 0]);
  sym.axis = yAxis.findIndex((v) => v !== 0);
}
function transformCube(cube, sym) {
  const s = toFacelets(cube);
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[sym.faceletPerm[i]] = FACES[sym.rename[FACES.indexOf(s[i])]];
  return parseFacelets(out.join(''));
}
function inverseCube(cube) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[cube.cp[i]] = i; co[cube.cp[i]] = (3 - cube.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[cube.ep[i]] = i; eo[cube.ep[i]] = cube.eo[i]; }
  return { cp, co, ep, eo };
}

// ---------- search ----------
const OPPOSITE = [3, 4, 5, 0, 1, 2]; // U<->D, R<->L, F<->B
// Allowed next moves given previous face (-1 = none): no same face, and
// opposite-face pairs only in canonical order (U before D, R before L,
// F before B) since opposite turns commute.
function allowedMoves(moveList, faceOrder, powerOrder) {
  const table = [];
  for (let prev = -1; prev < 6; prev++) {
    const list = [];
    for (const face of faceOrder) {
      if (face === prev) continue;
      if (prev >= 0 && OPPOSITE[face] === prev && face < prev) continue;
      for (const power of powerOrder) {
        const m = face * 3 + power;
        if (moveList.includes(m)) list.push(m);
      }
    }
    table.push(list);
  }
  return table;
}
const ALL_MOVES = Array.from({ length: 18 }, (_, i) => i);
const FACE_ORDERS = [
  [0, 3, 1, 4, 2, 5],
  [1, 4, 2, 5, 0, 3],
  [2, 5, 0, 3, 1, 4],
  [5, 2, 4, 1, 3, 0],
  [4, 1, 5, 2, 3, 0],
  [3, 0, 5, 2, 4, 1],
];
const POWER_ORDERS = [[0, 1, 2], [1, 0, 2], [2, 1, 0], [0, 2, 1]];
const ALLOWED1 = FACE_ORDERS.map((fo, i) =>
  allowedMoves(ALL_MOVES, fo, POWER_ORDERS[i % POWER_ORDERS.length]));
const ALLOWED2 = FACE_ORDERS.map((fo, i) =>
  allowedMoves(P2_MOVES, fo, POWER_ORDERS[i % POWER_ORDERS.length])
    .map((list) => list.map((m) => P2_MOVES.indexOf(m))));

let curSolver = null;
let nodesLeft = 0;
let aborted = false;
const path1 = new Int8Array(32);
const path2 = new Int8Array(32);
let curView = null; // {cube, sym, inverse, order}

function recordSolution(d1, d2) {
  // Combine phase-1 and phase-2 moves, merging a same-face boundary pair.
  const seq = [];
  for (let i = 0; i < d1; i++) seq.push(path1[i]);
  for (let i = 0; i < d2; i++) seq.push(P2_MOVES[path2[i]]);
  const merged = [];
  for (const m of seq) {
    const last = merged[merged.length - 1];
    if (last !== undefined && ((last / 3) | 0) === ((m / 3) | 0)) {
      const power = ((last % 3) + 1 + (m % 3) + 1) % 4;
      merged.pop();
      if (power !== 0) merged.push(((m / 3) | 0) * 3 + (power - 1));
    } else merged.push(m);
  }
  if (merged.length >= curSolver.best) return false;
  // Map back: undo inverse first, then undo the symmetry.
  let seq2 = merged;
  if (curView.inverse) {
    seq2 = merged.slice().reverse().map((m) => {
      const p = m % 3;
      return ((m / 3) | 0) * 3 + (p === 1 ? 1 : 2 - p);
    });
  }
  curSolver.bestMoves = seq2.map((m) => curView.sym.moveBack[m]);
  curSolver.best = merged.length;
  return true;
}

function dfs2(rem, cPerm, ePerm, sPerm, prevFace, depth, d1) {
  if (--nodesLeft < 0) { aborted = true; return false; }
  if (rem === 0) {
    if (cPerm === 0 && ePerm === 0 && sPerm === 0) return recordSolution(d1, depth);
    return false;
  }
  const h1 = pruneCornerSlice[cPerm * 24 + sPerm];
  const h2 = pruneEdgeSlice[ePerm * 24 + sPerm];
  const h = h1 > h2 ? h1 : h2;
  if (h > rem || h === 0) return false;
  const list = ALLOWED2[curView.order][prevFace + 1];
  for (let i = 0; i < list.length; i++) {
    const mi = list[i];
    path2[depth] = mi;
    if (dfs2(rem - 1, cornerMove[cPerm * 10 + mi], udEdgeMove[ePerm * 10 + mi],
             slicePermMove[sPerm * 10 + mi], (P2_MOVES[mi] / 3) | 0, depth + 1, d1)) return true;
    if (aborted) return false;
  }
  return false;
}

function phase2Entry(d1) {
  // Apply the phase-1 path to the view cube and rank phase-2 coordinates.
  let cp = curView.cube.cp, ep = curView.cube.ep;
  for (let i = 0; i < d1; i++) {
    const mv = MOVES[path1[i]];
    const ncp = new Array(8), nep = new Array(12);
    for (let j = 0; j < 8; j++) ncp[j] = cp[mv.cp[j]];
    for (let j = 0; j < 12; j++) nep[j] = ep[mv.ep[j]];
    cp = ncp; ep = nep;
  }
  const cPerm = permRank(cp, 8);
  const ePerm = permRank(ep.slice(0, 8), 8);
  const sPerm = permRank(ep.slice(8).map((v) => v - 8), 4);
  const h1 = pruneCornerSlice[cPerm * 24 + sPerm];
  const h2 = pruneEdgeSlice[ePerm * 24 + sPerm];
  const lb2 = h1 > h2 ? h1 : h2;
  const cap = curSolver.best - 1 - d1;
  if (lb2 > cap) return;
  for (let d2 = lb2; d2 <= cap; d2++) {
    if (dfs2(d2, cPerm, ePerm, sPerm, -1, 0, d1)) return;
    if (aborted) return;
  }
}

function dfs1(rem, twist, flip, slice, prevFace, depth) {
  if (--nodesLeft < 0) { aborted = true; return; }
  if (rem === 0) {
    if (twist === 0 && flip === 0 && slice === SLICE_SOLVED) phase2Entry(depth);
    return;
  }
  const h1 = pruneTwistSlice[twist * 495 + slice];
  const h2 = pruneFlipSlice[flip * 495 + slice];
  const h3 = pruneTwistFlip[twist * 2048 + flip];
  const h = Math.max(h1, h2, h3);
  if (h > rem || h === 0) return;
  const list = ALLOWED1[curView.order][prevFace + 1];
  for (let i = 0; i < list.length; i++) {
    const m = list[i];
    path1[depth] = m;
    dfs1(rem - 1, twistMove[twist * 18 + m], flipMove[flip * 18 + m],
         sliceMove[slice * 18 + m], (m / 3) | 0, depth + 1);
    if (aborted) return;
  }
}

// One view of a cube: symmetry + optional inverse, with its own phase-1
// depth cursor so repeated chunks continue deeper instead of restarting.
function makeView(cube, sym, inverse, order) {
  let vc = transformCube(cube, sym);
  if (inverse) vc = inverseCube(vc);
  const twist = twistCoord(vc.co), flip = flipCoord(vc.eo), slice = sliceRank(vc.ep);
  const lb = Math.max(pruneTwistSlice[twist * 495 + slice], pruneFlipSlice[flip * 495 + slice]);
  return { cube: vc, sym, inverse, order, twist, flip, slice, nextD1: lb };
}

function searchView(solver, view, nodeChunk, maxD1) {
  curSolver = solver;
  curView = view;
  nodesLeft = nodeChunk;
  aborted = false;
  while (nodesLeft > 0 && view.nextD1 < solver.best && view.nextD1 <= Math.min(maxD1, solver.best - D1_BEST_OFFSET)) {
    const d1 = view.nextD1;
    dfs1(d1, view.twist, view.flip, view.slice, -1, 0);
    if (aborted) break; // resume this depth next chunk, different move order
    view.nextD1 = d1 + 1;
  }
  const used = nodeChunk - Math.max(nodesLeft, 0);
  view.order = (view.order + 1) % FACE_ORDERS.length;
  return used;
}

function makeSolver(cube) {
  const coreSyms = [];
  for (let axis = 0; axis < 3; axis++) {
    coreSyms.push(SYMS.find((x) => x.det > 0 && x.axis === axis));
  }
  const mkViews = (syms, orderBase) => {
    const views = [];
    syms.forEach((sym, i) => {
      views.push(makeView(cube, sym, false, (orderBase + i) % FACE_ORDERS.length));
      views.push(makeView(cube, sym, true, (orderBase + i + 3) % FACE_ORDERS.length));
    });
    return views;
  };
  return {
    cube, best: 99, bestMoves: null, spent: 0,
    core: mkViews(coreSyms, 0),
    rots: null, refls: null, mkViews,
    rotSyms: SYMS.filter((x) => x.det > 0 && !coreSyms.includes(x)),
    reflSyms: SYMS.filter((x) => x.det < 0),
  };
}

function solveAll(cubes) {
  const solvers = cubes.map(makeSolver);
  let pool = NODE_BUDGET_PER_CUBE * cubes.length;
  const run = (solver, view, chunk, maxD1) => {
    if (pool <= 0 || solver.best <= 14) return;
    const used = searchView(solver, view, Math.min(chunk, pool), maxD1);
    solver.spent += used;
    pool -= used;
  };
  // Pass A: every core view of every cube, phase-1 depth at most 11.
  for (const solver of solvers)
    for (const v of solver.core) run(solver, v, PASSA_CHUNK, 11);
  // Pass B: phase-1 depth 12 in slices, hardest cubes first, rotating the
  // starting view each round. Restarting an aborted depth-12 round under a
  // new move order explores a different part of the tree first.
  for (let round = 0; pool > 0 && round < 40; round++) {
    const ordered = solvers.slice().sort((a, b) => b.best - a.best);
    let progressed = false;
    for (const solver of ordered) {
      if (solver.best <= 17) continue;
      for (let k = 0; k < solver.core.length; k++) {
        const v = solver.core[(k + round) % solver.core.length];
        const before = pool;
        run(solver, v, SLICE_CHUNK, 12);
        if (pool < before) progressed = true;
        if (pool <= 0) break;
      }
      if (pool <= 0) break;
    }
    if (!progressed) break;
  }
  // Pass C: remaining rotations/reflections at depth 11, then depth 13.
  for (const solver of solvers) {
    if (!solver.rots) solver.rots = solver.mkViews(solver.rotSyms, 1);
    for (const v of solver.rots) run(solver, v, ROT_CHUNK, 11);
  }
  for (const solver of solvers) {
    if (!solver.refls) solver.refls = solver.mkViews(solver.reflSyms, 2);
    for (const v of solver.refls) run(solver, v, REFL_CHUNK, 11);
  }
  for (let round = 0; pool > 0 && round < 40; round++) {
    let progressed = false;
    for (const solver of solvers) {
      for (const v of solver.core) {
        const before = pool;
        run(solver, v, SLICE_CHUNK, 13);
        if (pool < before) progressed = true;
      }
    }
    if (!progressed) break;
  }
  return solvers.map((s) => s.bestMoves);
}

// ---------- main ----------
const inputDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(inputDir).sort();
const cubes = ids.map((id) =>
  parseFacelets(readFileSync(join(inputDir, id, 'cube.txt'), 'utf8').trim()));
const solutions = solveAll(cubes);
ids.forEach((id, idx) => {
  const moves = solutions[idx];
  const names = moves.map((m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3]);
  mkdirSync(join(outputDir, id), { recursive: true });
  writeFileSync(join(outputDir, id, 'solution.txt'), names.join(' ') + '\n');
});
