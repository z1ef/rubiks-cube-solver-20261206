// Rubik's Cube solver — Kociemba two-phase, written from scratch.
// Node 22, standard library only. Reads /input/<id>/cube.txt (54-letter
// Kociemba facelet string) and writes /output/<id>/solution.txt (moves
// separated by spaces, half-turn metric). Deterministic: fixed node budgets,
// no clock, no randomness. Solves 10 cubes in one run, 60s wall total.
//
// Approach: phase 1 drives the cube into the subgroup G1 (all corners and
// edges oriented, middle-layer edges in the middle layer) with an IDA* search
// over (twist, flip, slice) coordinates; phase 2 solves inside G1 with an
// IDA* search over (URFtoDLF, URtoDF, URtoUL, UBtoDF) coordinates. Both
// searches use BFS pruning tables built at startup.

import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { pathToFileURL } from 'node:url';

const FACES = 'URFDLB';

// ---------------------------------------------------------------- cube model
// Corner positions: URF UFL ULB UBR DFR DLF DBL DRB (0..7).
// Edge positions:   UR UF UL UB DR DF DL DB FR FL BL BR (0..11).
// The six face turns as cubie permutations (the cube's definition, as the
// kit's checker uses it): cp/co for corners, ep/eo for edges. Applying a
// move means: newCp[to] = cp[m.cp[to]], newCo[to] = (co[m.cp[to]] + m.co[to]) % 3
// (and the same shape for edges, mod 2).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Facelet indices (0-based) of each corner / edge cubie, Kociemba order.
// Corner facelets: [U9,R1,F3] [U7,F1,L3] [U1,L1,B3] [U3,B1,R3]
//                  [D3,F9,R7] [D1,L9,F7] [D7,B9,L7] [D9,R9,B7]
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
// Edge facelets: [U6,R2] [U8,F2] [U4,L2] [U2,B2] [D6,R8] [D2,F8] [D4,L8] [D8,B8]
//                [F6,R4] [F4,L6] [B6,L4] [B4,R6]
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

interface Cubie { cp: number[]; co: number[]; ep: number[]; eo: number[]; }

function identityCubie(): Cubie {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

function cloneCubie(c: Cubie): Cubie {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

// this * m : apply the cubie move m after the current state.
function multiply(c: Cubie, m: { cp: number[]; co: number[]; ep: number[]; eo: number[] }): Cubie {
  const cp = new Array(8);
  const co = new Array(8);
  for (let to = 0; to < 8; to++) {
    const from = m.cp[to];
    cp[to] = c.cp[from];
    co[to] = (c.co[from] + m.co[to]) % 3;
  }
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 12; to++) {
    const from = m.ep[to];
    ep[to] = c.ep[from];
    eo[to] = (c.eo[from] + m.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}

// The 18 moves (face*3 + power: 0 quarter, 1 half, 2 counter-quarter),
// each as a single cubie permutation, built once from BASIC.
const MOVE_CUBIE: { cp: number[]; co: number[]; ep: number[]; eo: number[] }[] = [];
for (let face = 0; face < 6; face++) {
  let cur = identityCubie();
  for (let p = 0; p < 3; p++) {
    cur = multiply(cur, BASIC[face]);
    MOVE_CUBIE.push({ cp: cur.cp.slice(), co: cur.co.slice(), ep: cur.ep.slice(), eo: cur.eo.slice() });
  }
}

function applyMove(c: Cubie, m: number): Cubie {
  return multiply(c, MOVE_CUBIE[m]);
}

// Apply a move in place (for the phase-2 DFS, to avoid allocation).
function applyMoveInPlace(c: Cubie, m: number): void {
  const mv = MOVE_CUBIE[m];
  const cp = new Array(8);
  const co = new Array(8);
  for (let to = 0; to < 8; to++) {
    const from = mv.cp[to];
    cp[to] = c.cp[from];
    co[to] = (c.co[from] + mv.co[to]) % 3;
  }
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 12; to++) {
    const from = mv.ep[to];
    ep[to] = c.ep[from];
    eo[to] = (c.eo[from] + mv.eo[to]) % 2;
  }
  c.cp = cp;
  c.co = co;
  c.ep = ep;
  c.eo = eo;
}

// Inverse of a move: same face, complementary power.
function inverseMove(m: number): number {
  return ((m / 3) | 0) * 3 + [2, 1, 0][m % 3];
}

function isSolved(c: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// Parse a 54-letter facelet string (Kociemba order U,R,F,D,L,B) into cubies.
function fromFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = identityCubie();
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
  return c;
}

// Facelet string of a cubie (for self-checks).
function toFacelets(c: Cubie): string {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}

const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates
// twist: corner orientation of the first 7 corners, base 3. 0..2186.
// flip:  edge orientation of the first 11 edges, base 2.   0..2047.
// slice: which 4 of the 12 edge slots hold the middle-layer edges
//        (FR FL BL BR), ranked in colex order.              0..494.
// URFtoDLF: positions of corners URF UFL ULB UBR DFR DLF among the 8
//        corner slots, mixed-radix.                         0..20159.
// URtoDF: positions of edges UR UF UL UB DR DF among the 8 U/D edge
//        slots, mixed-radix.                               0..20159.
// URtoUL: positions of edges UR UF UL among the 8 U/D edge slots. 0..335.
// UBtoDF: positions of edges UB DR DF among the 8 U/D edge slots. 0..335.

function twistOf(c: Cubie): number {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + c.co[i];
  return t;
}

function flipOf(c: Cubie): number {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + c.eo[i];
  return f;
}

// Binomial coefficient C(n,k), small n.
function binom(n: number, k: number): number {
  if (k < 0 || k > n) return 0;
  if (k === 0 || k === n) return 1;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return Math.round(r);
}

// Slots (0..11) holding the middle-layer edges, sorted ascending.
function midEdgeSlots(c: Cubie): number[] {
  const slots: number[] = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) slots.push(i);
  return slots;
}

function sliceOf(c: Cubie): number {
  const s = midEdgeSlots(c);
  // Colex rank: C(s0,1) + C(s1,2) + C(s2,3) + C(s3,4).
  return binom(s[0], 1) + binom(s[1], 2) + binom(s[2], 3) + binom(s[3], 4);
}

// Position of a corner cubie (0..7) in the cube: the slot holding it.
function cornerPos(c: Cubie, cubie: number): number {
  for (let i = 0; i < 8; i++) if (c.cp[i] === cubie) return i;
  return -1;
}

// Position of an edge cubie (0..11).
function edgePos(c: Cubie, cubie: number): number {
  for (let i = 0; i < 12; i++) if (c.ep[i] === cubie) return i;
  return -1;
}

// Mixed-radix index of the positions of `items` among `nSlots` slots:
// idx = ((j0*(n-1) + j1)*(n-2) + j2) ... where j_i is the rank of the
// i-th item's slot among the slots still free.
function permIndex(positions: number[], nSlots: number): number {
  const free: number[] = [];
  for (let i = 0; i < nSlots; i++) free.push(i);
  let idx = 0;
  for (let i = 0; i < positions.length; i++) {
    const j = free.indexOf(positions[i]);
    idx = idx * (nSlots - i) + j;
    free.splice(j, 1);
  }
  return idx;
}

function urfToDlfOf(c: Cubie): number {
  const pos = [0, 1, 2, 3, 4, 5].map((cubie) => cornerPos(c, cubie));
  return permIndex(pos, 8);
}

function urToDfOf(c: Cubie): number {
  const pos = [0, 1, 2, 3, 4, 5].map((cubie) => edgePos(c, cubie));
  return permIndex(pos, 8);
}

function urToUlOf(c: Cubie): number {
  const pos = [0, 1, 2].map((cubie) => edgePos(c, cubie));
  return permIndex(pos, 8);
}

function ubToDfOf(c: Cubie): number {
  const pos = [3, 4, 5].map((cubie) => edgePos(c, cubie));
  return permIndex(pos, 8);
}

// ---- inverse: build a cubie carrying a given coordinate value ----
// (everything else solved; the remaining pieces fill the free slots in order)

function setTwist(c: Cubie, t: number): void {
  let sum = 0;
  for (let i = 0; i < 7; i++) {
    c.co[i] = t % 3;
    sum += c.co[i];
    t = (t / 3) | 0;
  }
  c.co[7] = (3 - (sum % 3)) % 3;
}

function setFlip(c: Cubie, f: number): void {
  let sum = 0;
  for (let i = 0; i < 11; i++) {
    c.eo[i] = f & 1;
    sum += c.eo[i];
    f >>= 1;
  }
  c.eo[11] = sum % 2;
}

// Unrank a 4-subset of {0..11} from its colex rank.
function unrankSlice(s: number): number[] {
  const slots: number[] = [];
  let rem = s;
  for (let k = 4; k >= 1; k--) {
    let x = k - 1;
    while (binom(x + 1, k) <= rem) x++;
    slots.push(x);
    rem -= binom(x, k);
  }
  return slots.sort((a, b) => a - b);
}

function setSlice(c: Cubie, s: number): void {
  const slots = unrankSlice(s);
  const mid = [8, 9, 10, 11]; // FR FL BL BR
  const rest = [0, 1, 2, 3, 4, 5, 6, 7];
  const inMid = new Set(slots);
  let mi = 0;
  let ri = 0;
  for (let i = 0; i < 12; i++) {
    c.ep[i] = inMid.has(i) ? mid[mi++] : rest[ri++];
    c.eo[i] = 0;
  }
}

// Decode a mixed-radix permutation index into the positions of `items`
// among `nSlots` slots; place the remaining pieces (given in order) in the
// free slots. `items` are cubie numbers; `rest` are the cubie numbers that
// fill the leftover slots, in order. `isCorner` selects cp/co vs ep/eo.
function setPerm(c: Cubie, v: number, items: number[], rest: number[], nSlots: number, isCorner: boolean): void {
  const radices: number[] = [];
  for (let i = 0; i < items.length; i++) radices.push(nSlots - i);
  // Decode from the last digit: v = ((j0*r1 + j1)*r2 + j2) ...
  const js: number[] = new Array(items.length);
  let x = v;
  for (let i = items.length - 1; i >= 0; i--) {
    js[i] = x % radices[i];
    x = (x / radices[i]) | 0;
  }
  const free: number[] = [];
  for (let i = 0; i < nSlots; i++) free.push(i);
  const pos: number[] = [];
  for (let i = 0; i < items.length; i++) pos.push(free.splice(js[i], 1)[0]);
  if (isCorner) {
    const cp = new Array(8).fill(-1);
    for (let i = 0; i < items.length; i++) cp[pos[i]] = items[i];
    let ri = 0;
    for (let i = 0; i < 8; i++) if (cp[i] === -1) cp[i] = rest[ri++];
    c.cp = cp;
    c.co = [0, 0, 0, 0, 0, 0, 0, 0];
  } else {
    const ep = new Array(12).fill(-1);
    for (let i = 0; i < items.length; i++) ep[pos[i]] = items[i];
    let ri = 0;
    for (let i = 0; i < 12; i++) if (ep[i] === -1) ep[i] = rest[ri++];
    c.ep = ep;
    c.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
}

function setUrfToDlf(c: Cubie, v: number): void {
  setPerm(c, v, [0, 1, 2, 3, 4, 5], [6, 7], 8, true);
}

function setUrToDf(c: Cubie, v: number): void {
  setPerm(c, v, [0, 1, 2, 3, 4, 5], [6, 7, 8, 9, 10, 11], 8, false);
}

function setUrToUl(c: Cubie, v: number): void {
  setPerm(c, v, [0, 1, 2], [3, 4, 5, 6, 7, 8, 9, 10, 11], 8, false);
}

function setUbToDf(c: Cubie, v: number): void {
  setPerm(c, v, [3, 4, 5], [0, 1, 2, 6, 7, 8, 9, 10, 11], 8, false);
}

// ---------------------------------------------------------------- move tables
// Phase-2 moves (the only moves that keep a cube inside G1): U U2 U' D D2 D'
// R2 L2 F2 B2, as move numbers.
const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

let twistMove: Int32Array; // [2187][18]
let flipMove: Int32Array; // [2048][18]
let sliceMove: Int32Array; // [495][18]
let urfToDlfMove: Int32Array; // [20160][10] phase-2 moves
let urToDfMove: Int32Array; // [20160][10]
let urToUlMove: Int32Array; // [336][10]
let ubToDfMove: Int32Array; // [336][10]

function buildMoveTables(): void {
  twistMove = new Int32Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    const c = identityCubie();
    setTwist(c, t);
    for (let m = 0; m < 18; m++) twistMove[t * 18 + m] = twistOf(applyMove(c, m));
  }
  flipMove = new Int32Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    const c = identityCubie();
    setFlip(c, f);
    for (let m = 0; m < 18; m++) flipMove[f * 18 + m] = flipOf(applyMove(c, m));
  }
  sliceMove = new Int32Array(495 * 18);
  for (let s = 0; s < 495; s++) {
    const c = identityCubie();
    setSlice(c, s);
    for (let m = 0; m < 18; m++) sliceMove[s * 18 + m] = sliceOf(applyMove(c, m));
  }
  urfToDlfMove = new Int32Array(20160 * 10);
  for (let v = 0; v < 20160; v++) {
    const c = identityCubie();
    setUrfToDlf(c, v);
    for (let p = 0; p < 10; p++) urfToDlfMove[v * 10 + p] = urfToDlfOf(applyMove(c, PHASE2_MOVES[p]));
  }
  urToDfMove = new Int32Array(20160 * 10);
  for (let v = 0; v < 20160; v++) {
    const c = identityCubie();
    setUrToDf(c, v);
    for (let p = 0; p < 10; p++) urToDfMove[v * 10 + p] = urToDfOf(applyMove(c, PHASE2_MOVES[p]));
  }
  urToUlMove = new Int32Array(336 * 10);
  for (let v = 0; v < 336; v++) {
    const c = identityCubie();
    setUrToUl(c, v);
    for (let p = 0; p < 10; p++) urToUlMove[v * 10 + p] = urToUlOf(applyMove(c, PHASE2_MOVES[p]));
  }
  ubToDfMove = new Int32Array(336 * 10);
  for (let v = 0; v < 336; v++) {
    const c = identityCubie();
    setUbToDf(c, v);
    for (let p = 0; p < 10; p++) ubToDfMove[v * 10 + p] = ubToDfOf(applyMove(c, PHASE2_MOVES[p]));
  }
}

// ---------------------------------------------------------------- pruning tables
// BFS distances (255 = unvisited) over coordinate pairs. Each table is an
// admissible heuristic: the exact distance in the relaxed coordinate problem.
let twistFlipPrun: Uint8Array; // [2187][2048]
let sliceFlipPrun: Uint8Array; // [495][2048]
let sliceTwistPrun: Uint8Array; // [495][2187]
let cpUlPrun: Uint8Array; // [20160][336] (URFtoDLF, URtoUL)
let cpDfPrun: Uint8Array; // [20160][336] (URFtoDLF, UBtoDF)

function bfsPrune(
  size: number,
  nMoves: number,
  start: number,
  next: (state: number, move: number) => number,
): Uint8Array {
  const prun = new Uint8Array(size).fill(255);
  const queue = new Uint32Array(size);
  let head = 0;
  let tail = 0;
  prun[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const s = queue[head++];
    const d = prun[s];
    for (let m = 0; m < nMoves; m++) {
      const ns = next(s, m);
      if (prun[ns] === 255) {
        prun[ns] = d + 1;
        queue[tail++] = ns;
      }
    }
  }
  return prun;
}

// The solved cube's coordinate values (not all are 0: the colex slice rank
// of the solved mid-edge set {8,9,10,11} is 494, and the solved UBtoDF is
// 147). Phase-1 and phase-2 goals and pruning BFS starts use these.
const SOLVED_SLICE = 494;
const SOLVED_UBTODF = 147;

function buildPruningTables(): void {
  twistFlipPrun = bfsPrune(2187 * 2048, 18, 0, (s, m) => {
    const tw = (s / 2048) | 0;
    const fl = s % 2048;
    return twistMove[tw * 18 + m] * 2048 + flipMove[fl * 18 + m];
  });
  // BFS starts at the solved pair (slice = 494, flip = 0).
  sliceFlipPrun = bfsPrune(495 * 2048, 18, SOLVED_SLICE * 2048, (s, m) => {
    const sl = (s / 2048) | 0;
    const fl = s % 2048;
    return sliceMove[sl * 18 + m] * 2048 + flipMove[fl * 18 + m];
  });
  sliceTwistPrun = bfsPrune(495 * 2187, 18, SOLVED_SLICE * 2187, (s, m) => {
    const sl = (s / 2187) | 0;
    const tw = s % 2187;
    return sliceMove[sl * 18 + m] * 2187 + twistMove[tw * 18 + m];
  });
  // Phase 2: both tables pair the corner coordinate with an edge coordinate
  // (independent pieces). The solved cube has UBtoDF = 153, not 0, so the
  // second table's BFS starts from the solved pair (0, 153). (URtoDF x
  // UBtoDF would be degenerate: UBtoDF is a function of URtoDF.)
  cpUlPrun = bfsPrune(20160 * 336, 10, 0, (s, m) => {
    const cp = (s / 336) | 0;
    const ul = s % 336;
    return urfToDlfMove[cp * 10 + m] * 336 + urToUlMove[ul * 10 + m];
  });
  const solvedDf = ubToDfOf(identityCubie());
  cpDfPrun = bfsPrune(20160 * 336, 10, solvedDf, (s, m) => {
    const cp = (s / 336) | 0;
    const df = s % 336;
    return urfToDlfMove[cp * 10 + m] * 336 + ubToDfMove[df * 10 + m];
  });
}

// Phase-1 heuristic: max of the three tables (each a lower bound).
function h1(twist: number, flip: number, slice: number): number {
  const a = twistFlipPrun[twist * 2048 + flip];
  const b = sliceFlipPrun[slice * 2048 + flip];
  const c = sliceTwistPrun[slice * 2187 + twist];
  return Math.max(a, b, c);
}

// Phase-2 heuristic: max of the two tables. (255 = unreachable pair, which
// cannot happen for a cube inside G1; clamp it so the search stays safe.)
function h2(cp: number, ep: number, ul: number, df: number): number {
  void ep;
  let a = cpUlPrun[cp * 336 + ul];
  let b = cpDfPrun[cp * 336 + df];
  if (a === 255) a = 0;
  if (b === 255) b = 0;
  return Math.max(a, b);
}

// ---------------------------------------------------------------- search
// Deterministic node budgets (fixed counts, never the wall clock) so two
// executions write identical bytes.

interface Counter { nodes: number; budget: number; }

const P1_MAX_DEPTH = 13;
const P2_MAX_DEPTH = 18;
const P1_SOLUTIONS = 30; // phase-1 candidates tried per cube
const P1_EXTRA_DEPTHS = 1; // how many depths past the minimal phase-1 depth to collect
const P1_NODE_BUDGET = 5000000; // per cube
const P2_PER_CANDIDATE_BUDGET = 3000000; // phase-2 nodes per candidate
const P2_NODE_BUDGET = 40000000; // per cube, total cap across candidates

// Depth-first search for phase 1. Collects up to maxSolutions solutions at
// exactly `limit` depth (IDA* calls it with increasing limits, so the first
// limit that yields any is the minimal depth). Returns true when enough
// solutions were collected to stop early.
function dfs1(
  tw: number, fl: number, sl: number, depthLeft: number, prevFace: number,
  path: number[], solutions: number[][], maxSolutions: number, counter: Counter,
): boolean {
  counter.nodes++;
  if (counter.nodes > counter.budget) return false;
  if (h1(tw, fl, sl) > depthLeft) return false;
  if (depthLeft === 0) {
    // G1: all corners and edges oriented, middle-layer edges in the middle
    // layer (slice = the solved value 494, not 0).
    if (tw === 0 && fl === 0 && sl === SOLVED_SLICE) {
      solutions.push(path.slice());
      return solutions.length >= maxSolutions;
    }
    return false;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    const ntw = twistMove[tw * 18 + m];
    const nfl = flipMove[fl * 18 + m];
    const nsl = sliceMove[sl * 18 + m];
    path.push(m);
    if (dfs1(ntw, nfl, nsl, depthLeft - 1, face, path, solutions, maxSolutions, counter)) return true;
    path.pop();
    if (counter.nodes > counter.budget) return false;
  }
  return false;
}

// Collect phase-1 solutions at the minimal depth and up to `extraDepths`
// deeper, up to maxSolutions total, within the node budget. Each solution
// is returned with its depth. (A longer phase 1 often yields a much shorter
// phase 2, so the best total is rarely the minimal phase 1.)
function phase1Search(
  tw: number, fl: number, sl: number, maxSolutions: number, extraDepths: number, counter: Counter,
): { moves: number[]; depth: number }[] {
  const solutions: { moves: number[]; depth: number }[] = [];
  const startH = h1(tw, fl, sl);
  let firstDepth = -1;
  for (let limit = startH; limit <= P1_MAX_DEPTH; limit++) {
    const before = solutions.length;
    const found: number[][] = [];
    dfs1(tw, fl, sl, limit, -1, [], found, maxSolutions - solutions.length, counter);
    for (const f of found) solutions.push({ moves: f, depth: limit });
    if (solutions.length > 0 && firstDepth < 0) firstDepth = limit;
    if (solutions.length >= maxSolutions) break;
    if (firstDepth >= 0 && limit >= firstDepth + extraDepths) break;
    if (counter.nodes > counter.budget) break;
    void before;
  }
  return solutions;
}

// Depth-first search for phase 2 (10 moves). The coordinates drive the
// heuristic; the cubie itself is the exact goal test, because the four
// coordinates do not determine the full G1 state (the last two corners /
// edges and the middle-layer permutation are untracked). The cubie is
// mutated in place and undone on backtrack.
function dfs2(
  cubie: Cubie, cp: number, ep: number, ul: number, df: number,
  depthLeft: number, prevFace: number, path: number[], counter: Counter,
): boolean {
  counter.nodes++;
  if (counter.nodes > counter.budget) return false;
  if (h2(cp, ep, ul, df) > depthLeft) return false;
  if (depthLeft === 0) return isSolved(cubie);
  for (let p = 0; p < 10; p++) {
    const m = PHASE2_MOVES[p];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    const ncp = urfToDlfMove[cp * 10 + p];
    const nep = urToDfMove[ep * 10 + p];
    const nul = urToUlMove[ul * 10 + p];
    const ndf = ubToDfMove[df * 10 + p];
    applyMoveInPlace(cubie, m);
    path.push(m);
    if (dfs2(cubie, ncp, nep, nul, ndf, depthLeft - 1, face, path, counter)) return true;
    path.pop();
    applyMoveInPlace(cubie, inverseMove(m));
    if (counter.nodes > counter.budget) return false;
  }
  return false;
}

function phase2Search(cubie: Cubie, counter: Counter): number[] | null {
  const cp = urfToDlfOf(cubie);
  const ep = urToDfOf(cubie);
  const ul = urToUlOf(cubie);
  const df = ubToDfOf(cubie);
  const startH = h2(cp, ep, ul, df);
  const work = cloneCubie(cubie);
  for (let limit = startH; limit <= P2_MAX_DEPTH; limit++) {
    const path: number[] = [];
    if (dfs2(work, cp, ep, ul, df, limit, -1, path, counter)) return path;
    if (counter.nodes > counter.budget) return null;
  }
  return null;
}

// Solve one cube: collect phase-1 candidates (minimal depth and one
// deeper), rank them by phase-1 length + phase-2 lower bound, run phase 2
// on the most promising ones, keep the shortest total.
function solve(cubie: Cubie): number[] | null {
  const tw = twistOf(cubie);
  const fl = flipOf(cubie);
  const sl = sliceOf(cubie);
  const c1: Counter = { nodes: 0, budget: P1_NODE_BUDGET };
  const p1sols = phase1Search(tw, fl, sl, P1_SOLUTIONS, P1_EXTRA_DEPTHS, c1);
  if (p1sols.length === 0) return null;
  // Rank candidates by (phase-1 length + phase-2 lower bound) so the most
  // promising G1 states get a full phase-2 search first.
  const ranked = p1sols.map((p1) => {
    let c = cubie;
    for (const m of p1.moves) c = applyMove(c, m);
    const h = h2(urfToDlfOf(c), urToDfOf(c), urToUlOf(c), ubToDfOf(c));
    return { p1: p1.moves, depth: p1.depth, c, bound: p1.depth + h };
  });
  ranked.sort((a, b) => a.bound - b.bound);
  let totalNodes = 0;
  let best: number[] | null = null;
  for (const cand of ranked) {
    // Skip candidates whose lower bound cannot beat the best total found.
    if (best !== null && cand.bound >= best.length) continue;
    // Per-candidate budget so one hard G1 state cannot starve the rest.
    const c2: Counter = { nodes: 0, budget: P2_PER_CANDIDATE_BUDGET };
    const p2 = phase2Search(cand.c, c2);
    totalNodes += c2.nodes;
    if (p2 !== null) {
      const total = cand.p1.concat(p2);
      if (best === null || total.length < best.length) best = total;
    }
    if (totalNodes > P2_NODE_BUDGET) break;
  }
  return best;
}

// ---------------------------------------------------------------- main
function main(): void {
  buildMoveTables();
  buildPruningTables();
  const inDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const outDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (let i = 1; i <= 10; i++) {
    const id = 'i' + String(i).padStart(3, '0');
    const text = readFileSync(join(inDir, id, 'cube.txt'), 'utf8').trim();
    const cubie = fromFacelets(text);
    if (cubie === null) throw new Error('bad cube.txt for ' + id);
    const moves = solve(cubie);
    if (moves === null) throw new Error('no solution found for ' + id);
    // Self-check: replaying the moves must solve the cube.
    let check = cubie;
    for (const m of moves) check = applyMove(check, m);
    if (!isSolved(check)) throw new Error('solution does not solve ' + id);
    mkdirSync(join(outDir, id), { recursive: true });
    writeFileSync(join(outDir, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
    process.stderr.write(id + ': ' + moves.length + ' moves\n');
  }
}

// Only run main() when executed directly (not when imported for tests).
const isMain = process.argv[1] !== undefined && import.meta.url === pathToFileURL(process.argv[1]).href;
if (isMain) main();

export {
  identityCubie, cloneCubie, applyMove, isSolved, fromFacelets, toFacelets,
  twistOf, flipOf, sliceOf, urfToDlfOf, urToDfOf, urToUlOf, ubToDfOf,
  setTwist, setFlip, setSlice, setUrfToDlf, setUrToDf, setUrToUl, setUbToDf,
  unrankSlice, buildMoveTables, buildPruningTables, h1, h2, solve, moveName,
  MOVE_CUBIE, PHASE2_MOVES, phase1Search, phase2Search,
};
export function _tables() {
  return { twistMove, flipMove, sliceMove, urfToDlfMove, urToDfMove, urToUlMove, ubToDfMove, twistFlipPrun, sliceFlipPrun, sliceTwistPrun, cpUlPrun, cpDfPrun };
}
