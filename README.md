[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![make.fun · rubiks-cube-solver-01-run-20261206 rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/z1ef/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![make.fun · rubiks-cube-solver-01-run-20261206 reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/z1ef/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

Entry for https://make.fun/bounty/rubiks-cube-solver-01-run-20261206

# Rubik's Cube Solver — make.fun entry

A from-scratch Kociemba-style two-phase solver in TypeScript (Node 22,
standard library only, no network, deterministic).

## How it works

- Cubie model (corner/edge permutation + orientation) with the kit's exact
  move semantics. Coordinates: twist, flip, slice, URFtoDLF, URtoDF,
  URtoUL, UBtoDF.
- Move tables and five BFS pruning tables are built once at startup
  (twist/flip, slice/flip, slice/twist, URFtoDLF×URtoUL, URFtoDLF×UBtoDF).
- Phase 1: IDA* to the G1 subgroup (all oriented, middle-layer edges in
  place). Collects up to 30 candidates at the minimal depth and one deeper,
  ranks them by phase-1 length + phase-2 lower bound.
- Phase 2: IDA* over the 10 G1 moves, tracking the real cubie and testing
  `isSolved` (coordinates alone do not determine the cube). Keeps the
  shortest total solution. Fixed node budgets only — no wall clock, no
  randomness, so repeated runs produce byte-identical output.
- Every solution is self-checked by replaying the moves on the scramble
  before writing it out.

## Running

```sh
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=<output-dir> node main.ts
```

Reads `<input-dir>/i001..i010/cube.txt` (54-letter facelet strings) and
writes `<output-dir>/i001..i010/solution.txt` (space-separated moves).

## Practice result (kit practice set)

- 10/10 solutions valid (all replay to a solved cube).
- Solution lengths: 21, 22, 22, 22, 19, 22, 23, 19, 20, 23 moves.
- Kit scorer: **605,154 / 1,000,000** (house two-phase 1.0.0 baseline on
  the same set: 585,405).
- Full 10-cube run: ~33 s (limit 60 s), byte-identical across repeated runs.
