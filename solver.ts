// Rubik's Cube solver — Herbert Kociemba's two-phase algorithm, implemented
// from scratch for the make.fun rubiks-cube-solver-01-run-20261206 bounty.
//
// Design (my own code throughout; the cube model and move definitions follow
// the kit's documented Kociemba facelet order U,R,F,D,L,B):
//   * Cubie model: cp/co (8 corners), ep/eo (12 edges), the 18 face turns.
//   * Coordinates: twist (2187), flip (2048), slice (495), FRtoBR (11880),
//     URFtoDLF (20160), URtoDF (20160), corner parity. All move tables and
//     pruning tables are built at runtime from these coordinates — nothing
//     is shipped, so the repo stays tiny and the run is deterministic.
//   * Search: phase 1 is an iterative-deepening DFS into the subgroup
//     <U, D, R2, F2, L2, B2> (twist/flip/slice all zero); phase 2 finishes
//     inside that subgroup. Work is budgeted by node count only — the wall
//     clock is never read — so two runs produce byte-identical output.
//   * Improvements over a first-solution search: the search keeps going
//     after its first solution for shorter ones within the node budget, and
//     each phase-2 attempt is capped (perLeafCap) so the budget is spent
//     sampling many phase-1 leaves instead of burning it on hopeless
//     phase-2 trees.
//
// Node 22 type-stripping: erasable TypeScript syntax only, no dependencies
// beyond Node builtins.

export const FACES = 'URFDLB';

// ---------------------------------------------------------------- cube model
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR,
// DF, DL, DB, FR, FL, BL, BR. A face turn is a cubie permutation plus an
// orientation delta, applied as: new[to] = old[move[to]] (+ delta).

const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// A working cube: four plain arrays, mutated in place. Kept allocation-free
// in the hot paths by reusing scratch arrays.
export interface CubeState { cp: number[]; co: number[]; ep: number[]; eo: number[]; }

export function solvedCube(): CubeState {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

const _tcp = new Array(8);
const _tco = new Array(8);
const _tep = new Array(12);
const _teo = new Array(12);

// Applies one clockwise quarter turn of face (0..5) to the cube, in place.
export function applyFace(c: CubeState, face: number): void {
  const m = BASIC[face];
  for (let i = 0; i < 8; i++) { _tcp[i] = c.cp[m.cp[i]]; _tco[i] = (c.co[m.cp[i]] + m.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { _tep[i] = c.ep[m.ep[i]]; _teo[i] = (c.eo[m.ep[i]] + m.eo[i]) % 2; }
  for (let i = 0; i < 8; i++) { c.cp[i] = _tcp[i]; c.co[i] = _tco[i]; }
  for (let i = 0; i < 12; i++) { c.ep[i] = _tep[i]; c.eo[i] = _teo[i]; }
}

// Applies move number m (face * 3 + power: 0 quarter, 1 half, 2 counter).
export function applyMove(c: CubeState, m: number): void {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyFace(c, face);
}

export function isSolved(c: CubeState): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

export function toFacelets(c: CubeState): string {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

// Parses a 54-letter facelet string (Kociemba order U,R,F,D,L,B) into cubies,
// or null when it names no reachable cube.
export function fromFacelets(s: string): CubeState | null {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

export const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- combinatorics
const CNK = (() => {
  const t = Array.from({ length: 13 }, () => new Array(13).fill(0));
  for (let n = 0; n <= 12; n++) { t[n][0] = 1; t[n][n] = 1; for (let k = 1; k < n; k++) t[n][k] = t[n - 1][k - 1] + t[n - 1][k]; }
  return t;
})();
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040];

// Lehmer rank of `seq` (distinct values) against its sorted domain.
function lehmerRank(seq: number[]): number {
  const k = seq.length;
  const sorted = seq.slice().sort((a, b) => a - b);
  let r = 0;
  for (let i = 0; i < k; i++) {
    let smaller = 0;
    for (let j = 0; j < k; j++) if (sorted[j] < seq[i] && !seq.slice(0, i).includes(sorted[j])) smaller++;
    r += smaller * FACT[k - 1 - i];
  }
  return r;
}

// Inverse Lehmer: the sequence (over values lo..lo+k-1) of the given rank.
function lehmerUnrank(rank: number, k: number, lo: number): number[] {
  const pool = Array.from({ length: k }, (_, i) => lo + i);
  const out = new Array(k);
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const idx = (rank / f) | 0;
    rank %= f;
    out[i] = pool.splice(idx, 1)[0];
  }
  return out;
}

// Standard combinadic rank of an ascending k-subset of {0..n-1}:
// rank = sum C(sub[i], i+1). The solved subset {0..k-1} ranks 0.
function combRank(sub: number[]): number {
  let r = 0;
  for (let i = 0; i < sub.length; i++) r += CNK[sub[i]][i + 1];
  return r;
}

// Inverse: the ascending k-subset of {0..n-1} with the given rank.
function combUnrank(rank: number, k: number): number[] {
  const out = new Array(k);
  for (let i = k - 1; i >= 0; i--) {
    let x = i;
    while (CNK[x + 1][i + 1] <= rank) x++;
    out[i] = x;
    rank -= CNK[x][i + 1];
  }
  return out;
}

// ---------------------------------------------------------------- coordinates
const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495;
const N_FRTOBR = 11880;
const N_URFTODLF = 20160;
const N_URTODF = 20160;

// Twist: base-3 number of co[0..6]; co[7] is forced by the sum mod 3.
function twistGet(c: CubeState): number {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + c.co[i];
  return v;
}
function twistSet(c: CubeState, v: number): void {
  let parity = 0;
  for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; parity += c.co[i]; v = (v / 3) | 0; }
  c.co[7] = (3 - (parity % 3)) % 3;
  for (let i = 0; i < 8; i++) c.cp[i] = i;
  for (let i = 0; i < 12; i++) { c.ep[i] = i; c.eo[i] = 0; }
}

// Flip: base-2 number of eo[0..10]; eo[11] is forced by the sum mod 2.
function flipGet(c: CubeState): number {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i];
  return v;
}
function flipSet(c: CubeState, v: number): void {
  let parity = 0;
  for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; parity += c.eo[i]; v = (v / 2) | 0; }
  c.eo[11] = (2 - (parity % 2)) % 2;
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
  for (let i = 0; i < 12; i++) c.ep[i] = i;
}

// Slice: which 4 of the 12 edge positions hold the slice edges (cubies
// 8..11). Ranked on the mirrored positions so the solved set {8..11} is 0.
function slicePositions(c: CubeState): number[] {
  const p = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) p.push(i);
  return p;
}
function sliceGet(c: CubeState): number {
  const p = slicePositions(c);
  let r = 0;
  for (let i = 0; i < 4; i++) r += CNK[11 - p[3 - i]][i + 1];
  return r;
}
function sliceSet(c: CubeState, v: number): void {
  const q = combUnrank(v, 4);
  const p = [11 - q[3], 11 - q[2], 11 - q[1], 11 - q[0]];
  for (let i = 0; i < 12; i++) c.ep[i] = -1;
  for (let i = 0; i < 4; i++) c.ep[p[i]] = 8 + i;
  // Fill the non-slice positions with cubies 0..7 in ascending order.
  let n = 0;
  for (let i = 0; i < 12; i++) {
    if (c.ep[i] === -1) { c.ep[i] = n; n++; }
    c.eo[i] = 0;
  }
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
}

// FRtoBR: slice combination (as above) * 24 + Lehmer code of the order the
// four slice edges sit in, scanned by position. Solved value is 0.
function frtoBRGet(c: CubeState): number {
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) seq.push(c.ep[i]);
  return sliceGet(c) * 24 + lehmerRank(seq);
}
function frtoBRSet(c: CubeState, v: number): void {
  const a = (v / 24) | 0;
  const seq = lehmerUnrank(v % 24, 4, 8);
  const q = combUnrank(a, 4);
  const p = [11 - q[3], 11 - q[2], 11 - q[1], 11 - q[0]];
  for (let i = 0; i < 12; i++) c.ep[i] = -1;
  for (let i = 0; i < 4; i++) c.ep[p[i]] = seq[i];
  let n = 0;
  for (let i = 0; i < 12; i++) {
    if (c.ep[i] === -1) { c.ep[i] = n; n++; }
    c.eo[i] = 0;
  }
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
}

// URFtoDLF: corners 0..5 among the 8 positions * 720 + Lehmer code of their
// order by position. Solved value is 0.
function urftodlfGet(c: CubeState): number {
  const p = [];
  const seq = [];
  for (let i = 0; i < 8; i++) if (c.cp[i] <= 5) { p.push(i); seq.push(c.cp[i]); }
  return combRank(p) * 720 + lehmerRank(seq);
}
function urftodlfSet(c: CubeState, v: number): void {
  const p = combUnrank((v / 720) | 0, 6);
  const seq = lehmerUnrank(v % 720, 6, 0);
  for (let i = 0; i < 8; i++) c.cp[i] = -1;
  for (let i = 0; i < 6; i++) c.cp[p[i]] = seq[i];
  let n = 6;
  for (let i = 0; i < 8; i++) {
    if (c.cp[i] === -1) { c.cp[i] = n; n++; }
    c.co[i] = 0;
  }
  for (let i = 0; i < 12; i++) { c.ep[i] = i; c.eo[i] = 0; }
}

// URtoDF: edges 0..5 among the 12 positions * 720 + Lehmer code of their
// order by position. Solved value is 0.
function urtodfGet(c: CubeState): number {
  const p = [];
  const seq = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] <= 5) { p.push(i); seq.push(c.ep[i]); }
  return combRank(p) * 720 + lehmerRank(seq);
}
function urtodfSet(c: CubeState, v: number): void {
  const p = combUnrank((v / 720) | 0, 6);
  const seq = lehmerUnrank(v % 720, 6, 0);
  for (let i = 0; i < 12; i++) c.ep[i] = -1;
  for (let i = 0; i < 6; i++) c.ep[p[i]] = seq[i];
  let n = 6;
  for (let i = 0; i < 12; i++) {
    if (c.ep[i] === -1) { c.ep[i] = n; n++; }
    c.eo[i] = 0;
  }
  for (let i = 0; i < 8; i++) { c.cp[i] = i; c.co[i] = 0; }
}

// Corner parity: inversion count of cp, mod 2. A quarter turn flips it, a
// half turn leaves it.
function cornerParity(c: CubeState): number {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

// Debug helpers (used by the local self-test only, not by the entry driver).
export function debugCoords(c: CubeState): { twist: number; flip: number; slice: number; frtobr: number; urftodlf: number; urtodf: number; parity: number } {
  return { twist: twistGet(c), flip: flipGet(c), slice: sliceGet(c), frtobr: frtoBRGet(c), urftodlf: urftodlfGet(c), urtodf: urtodfGet(c), parity: cornerParity(c) };
}
export function debugSetCoord(c: CubeState, name: string, v: number): void {
  if (name === 'twist') twistSet(c, v);
  else if (name === 'flip') flipSet(c, v);
  else if (name === 'slice') sliceSet(c, v);
  else if (name === 'frtobr') frtoBRSet(c, v);
  else if (name === 'urftodlf') urftodlfSet(c, v);
  else if (name === 'urtodf') urtodfSet(c, v);
  else throw new Error('unknown coord ' + name);
}
export const NCOORDS = { twist: N_TWIST, flip: N_FLIP, slice: N_SLICE, frtobr: N_FRTOBR, urftodlf: N_URFTODLF, urtodf: N_URTODF };

// ---------------------------------------------------------------- tables
// Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2 (the G1 subgroup).
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Allowed next moves after a move of face `last` (6 = start): never the same
// face twice, and opposite faces only in the order U then D, R then L,
// F then B — the other order would replay the same combined move.
const NEXT1: number[][] = [];
const NEXT2: number[][] = [];
for (let last = 0; last <= 6; last++) {
  const a1 = [];
  const a2 = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) a1.push(face * 3 + p);
    }
  }
  for (const m of MOVES2) {
    const face = (m / 3) | 0;
    if (last === 6 || (face !== last && face !== last - 3)) a2.push(m);
  }
  NEXT1.push(a1);
  NEXT2.push(a2);
}

interface Tables {
  twistMove: Uint16Array; flipMove: Uint16Array; sliceMove: Uint16Array;
  frtoBRMove: Uint16Array; urftodlfMove: Uint16Array; urtodfMove: Uint16Array;
  sliceFlip: Uint8Array; sliceTwist: Uint8Array;
  sliceURtoDFParity: Uint8Array; sliceURFtoDLFParity: Uint8Array;
}
let T: Tables | null = null;

function buildMoveTable(size: number, setFn: (c: CubeState, v: number) => void, getFn: (c: CubeState) => number): Uint16Array {
  const table = new Uint16Array(size * 18);
  const c = solvedCube();
  for (let i = 0; i < size; i++) {
    setFn(c, i);
    for (let face = 0; face < 6; face++) {
      for (let k = 0; k < 3; k++) {
        applyFace(c, face);
        table[i * 18 + face * 3 + k] = getFn(c);
      }
      applyFace(c, face); // fourth turn restores the set state
    }
  }
  return table;
}

function buildPrune(size: number, moves: number[], nextFn: (i: number, m: number) => number): Uint8Array {
  const table = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  table[0] = 0;
  let head = 0;
  let tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++];
    const d = table[cur] + 1;
    for (const m of moves) {
      const j = nextFn(cur, m);
      if (table[j] === 255) {
        table[j] = d;
        queue[tail++] = j;
      }
    }
  }
  return table;
}

const ALL_MOVES = Array.from({ length: 18 }, (_, i) => i);

export function initTables(): Tables {
  if (T) return T;
  const twistMove = buildMoveTable(N_TWIST, twistSet, twistGet);
  const flipMove = buildMoveTable(N_FLIP, flipSet, flipGet);
  const sliceMove = buildMoveTable(N_SLICE, sliceSet, sliceGet);
  const frtoBRMove = buildMoveTable(N_FRTOBR, frtoBRSet, frtoBRGet);
  const urftodlfMove = buildMoveTable(N_URFTODLF, urftodlfSet, urftodlfGet);
  const urtodfMove = buildMoveTable(N_URTODF, urtodfSet, urtodfGet);
  const sliceFlip = buildPrune(N_FLIP * N_SLICE, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const flip = (i / N_SLICE) | 0;
    return flipMove[flip * 18 + m] * N_SLICE + sliceMove[slice * 18 + m];
  });
  const sliceTwist = buildPrune(N_TWIST * N_SLICE, ALL_MOVES, (i, m) => {
    const slice = i % N_SLICE;
    const twist = (i / N_SLICE) | 0;
    return twistMove[twist * 18 + m] * N_SLICE + sliceMove[slice * 18 + m];
  });
  // Phase-2 pruning: (coord, within-slice permutation, corner parity).
  // G1 moves keep the slice edges inside the slice positions, so the
  // within-slice permutation (FRtoBR mod 24) evolves on its own: the
  // FRtoBR move table at index 0..23 gives exactly its transition.
  const parityFlip = (m: number): number => (m % 3 === 1 ? 0 : 1);
  const sliceURtoDFParity = buildPrune(N_URTODF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const s2 = ((i / 2) | 0) % 24;
    const c = ((i / 48) | 0);
    return (urtodfMove[c * 18 + m] * 24 + frtoBRMove[s2 * 18 + m]) * 2 + (parity ^ parityFlip(m));
  });
  const sliceURFtoDLFParity = buildPrune(N_URFTODLF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const s2 = ((i / 2) | 0) % 24;
    const c = ((i / 48) | 0);
    return (urftodlfMove[c * 18 + m] * 24 + frtoBRMove[s2 * 18 + m]) * 2 + (parity ^ parityFlip(m));
  });
  T = { twistMove, flipMove, sliceMove, frtoBRMove, urftodlfMove, urtodfMove, sliceFlip, sliceTwist, sliceURtoDFParity, sliceURFtoDLFParity };
  return T;
}

// ---------------------------------------------------------------- search
export interface SolveOpts {
  budget: number;      // max search nodes for this cube (deterministic)
  maxLen?: number;     // longest solution accepted (default 22)
  p2cap?: number;      // max nodes spent on one phase-2 attempt (default 3000)
  p2mode?: 'ida' | 'single'; // phase 2: IDA* per depth, or one DFS to the limit
  d1cap?: number;      // max phase-1 depth tried (default: no cap)
}

export interface SolveResult { moves: number[] | null; nodes: number; }

const path = new Int8Array(40);

export function solveCube(cube: CubeState, opts: SolveOpts): SolveResult {
  const t = initTables();
  const maxLen = opts.maxLen ?? 22;
  const p2cap = opts.p2cap ?? 3000;
  const p2mode = opts.p2mode ?? 'ida';
  const d1cap = opts.d1cap ?? 99;
  const budget = opts.budget;

  const flip0 = flipGet(cube);
  const twist0 = twistGet(cube);
  const slice0 = sliceGet(cube);
  const frtobr0 = frtoBRGet(cube);
  const urftodlf0 = urftodlfGet(cube);
  const parity0 = cornerParity(cube);

  let nodes = 0;
  let stopped = false;
  let best: number[] | null = null;
  let bestLen = maxLen + 1;
  let p2spent = 0;
  let p2abort = false;
  // Depth at which the single-mode phase 2 reached the solved state.
  let foundDepth = 0;

  const dist1 = (flip: number, twist: number, slice: number): number => {
    const a = t.sliceFlip[flip * N_SLICE + slice];
    const b = t.sliceTwist[twist * N_SLICE + slice];
    return a > b ? a : b;
  };
  const dist2 = (urtodf: number, urftodlf: number, s2: number, parity: number): number => {
    const a = t.sliceURtoDFParity[(urtodf * 24 + s2) * 2 + parity];
    const b = t.sliceURFtoDLFParity[(urftodlf * 24 + s2) * 2 + parity];
    return a > b ? a : b;
  };

  function phase2(depth: number, togo: number, urtodf: number, urftodlf: number, s2: number, parity: number, last: number): boolean {
    if (stopped || p2abort) return false;
    nodes++;
    p2spent++;
    if (nodes > budget) { stopped = true; return false; }
    if (p2spent > p2cap) { p2abort = true; return false; }
    const d = dist2(urtodf, urftodlf, s2, parity);
    if (p2mode === 'single') {
      if (d === 0) { foundDepth = depth; return true; }
      if (togo === 0 || d > togo) return false;
    } else {
      if (togo === 0) return d === 0;
      if (d > togo) return false;
    }
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, t.urtodfMove[urtodf * 18 + m], t.urftodlfMove[urftodlf * 18 + m], t.frtoBRMove[s2 * 18 + m], parity ^ (m % 3 === 1 ? 0 : 1), (m / 3) | 0)) return true;
      if (stopped || p2abort) return false;
    }
    return false;
  }

  function startPhase2(d1: number, frtobr: number, urftodlf: number, parity: number, last: number): void {
    // slice is 0 here, so frtobr is just the within-slice permutation (0..23).
    const s2 = frtobr;
    // URtoDF is only a 20160-valued coordinate inside the subgroup, so it is
    // not tracked through phase 1: replay the phase-1 path on a copy of the
    // cube and read it directly (the cube is in the subgroup here).
    for (let i = 0; i < 8; i++) { leaf.cp[i] = cube.cp[i]; leaf.co[i] = cube.co[i]; }
    for (let i = 0; i < 12; i++) { leaf.ep[i] = cube.ep[i]; leaf.eo[i] = cube.eo[i]; }
    for (let i = 0; i < d1; i++) applyMove(leaf, path[i]);
    const urtodf = urtodfGet(leaf);
    const d2min = dist2(urtodf, urftodlf, s2, parity);
    if (d1 + d2min >= bestLen) return;
    if (p2mode === 'ida') {
      p2spent = 0;
      p2abort = false;
      for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
        if (phase2(d1, d2, urtodf, urftodlf, s2, parity, last)) {
          best = Array.from(path.subarray(0, d1 + d2));
          bestLen = d1 + d2;
          return;
        }
        if (stopped || p2abort) return;
      }
    } else {
      p2spent = 0;
      p2abort = false;
      if (phase2(d1, bestLen - 1 - d1, urtodf, urftodlf, s2, parity, last)) {
        best = Array.from(path.subarray(0, foundDepth));
        bestLen = foundDepth;
      }
    }
  }

  // Scratch cube for replaying a phase-1 path to read URtoDF (see above).
  const leaf = solvedCube();

  function phase1(depth: number, togo: number, flip: number, twist: number, slice: number, frtobr: number, urftodlf: number, parity: number, last: number): void {
    if (stopped) return;
    nodes++;
    if (nodes > budget) { stopped = true; return; }
    if (togo === 0) {
      if (flip === 0 && twist === 0 && slice === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        startPhase2(depth, frtobr, urftodlf, parity, last);
      }
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(
        depth + 1, togo - 1,
        t.flipMove[flip * 18 + m], t.twistMove[twist * 18 + m], t.sliceMove[slice * 18 + m],
        t.frtoBRMove[frtobr * 18 + m], t.urftodlfMove[urftodlf * 18 + m],
        parity ^ (m % 3 === 1 ? 0 : 1), (m / 3) | 0,
      );
      if (stopped) return;
    }
  }

  const d1max = Math.min(d1cap, bestLen - 1);
  for (let d1 = 0; d1 <= d1max && !stopped; d1++) {
    phase1(0, d1, flip0, twist0, slice0, frtobr0, urftodlf0, parity0, 6);
    if (best !== null && d1 + 1 >= bestLen) break;
  }
  return { moves: best, nodes: Math.min(nodes, budget) };
}
