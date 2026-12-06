[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/ferdizi/rubiks-cube-solver-01-run-20261206-entry/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/ferdizi/rubiks-cube-solver-01-run-20261206-entry/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

# Rubik's Cube solver — make.fun entry

A from-scratch implementation of Herbert Kociemba's two-phase algorithm in
TypeScript (Node 22, no dependencies), written for the make.fun bounty
"Build the best Rubik's Cube solver, 6 December 2026".

## How it works

- **Cube model:** cubie representation (corner/edge permutation +
  orientation) over the 18 face turns, parsed from the 54-letter Kociemba
  facelet string.
- **Coordinates:** twist (2187), flip (2048), slice (495), FRtoBR (11880),
  URFtoDLF (20160), URtoDF (20160) and corner parity. Every move table and
  pruning table is built at runtime from these coordinates, so the
  repository stays small and no tables are shipped.
- **Search:** phase 1 is an iterative-deepening DFS into the subgroup
  `<U, D, R2, F2, L2, B2>` (twist, flip and slice all zero), phase 2
  finishes inside that subgroup. The search does not stop at its first
  solution: it keeps looking for shorter ones within a fixed node budget
  (10,000,000 nodes per cube), with each phase-2 attempt capped so the
  budget is spent sampling many phase-1 leaves instead of burning on
  hopeless phase-2 trees.
- **Deterministic:** work is budgeted by node count only. The wall clock
  is never read, so two runs produce byte-identical output.

## Practice result

| | score / 1,000,000 | mean moves | runtime |
|---|---|---|---|
| House baseline (two-phase 1.0.0) | 585,405 | ~21 | 2.5 s |
| This entry (10M nodes/cube) | **649,939** | ~20.1 | ~16 s |

All 10 practice cubes answered, all solutions verified to solve their cubes.

## Layout

- `main.ts` — the entry point: reads `/input/<id>/cube.txt`, writes
  `/output/<id>/solution.txt` for every instance.
- `solver.ts` — the cube model, coordinates, tables and search.
- `LICENSE` — MIT (the kit starter's licence file).

## Run it locally

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```
