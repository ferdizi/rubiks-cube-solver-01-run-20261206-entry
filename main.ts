// Rubik's Cube solver entry for make.fun rubiks-cube-solver-01-run-20261206.
// Reads /input/<id>/cube.txt for every instance, solves each cube with the
// two-phase solver in solver.ts, and writes /output/<id>/solution.txt.
// Deterministic: the solver budgets work by node count and never reads the
// wall clock. No network, no files outside /bot, /input, /output, /tmp.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { fromFacelets, moveName, solveCube } from './solver.ts';

// Search budget per cube, in nodes. Tuned on the practice set: 10M nodes
// scores 649,939 (baseline 585,405) in ~16 s total here, well inside the
// 60 s wall; the budget is node-counted, never clock-based, so a harder
// scored set can only worsen solutions, never the runtime.
const NODES_PER_CUBE = 10_000_000;

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
process.umask(0o022);

for (const id of readdirSync(I).sort()) {
  const cube = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  let result = solveCube(cube, { budget: NODES_PER_CUBE, p2cap: 10000, p2mode: 'ida' });
  if (result.moves === null) {
    // Safety net: a longer search for a first solution of up to 26 moves.
    result = solveCube(cube, { budget: NODES_PER_CUBE * 2, maxLen: 26, p2cap: 10000, p2mode: 'ida' });
  }
  const text = (result.moves ?? []).map(moveName).join(' ');
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), text + '\n');
}
