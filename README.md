# Two-phase Rubik's Cube solver with extended phase-1 search

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Tkebun47/rubiks-cube-solver-01-run-20261206-entry/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Tkebun47/rubiks-cube-solver-01-run-20261206-entry/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Kociemba-style two-phase solver for the 3×3×3 cube, written from scratch in
one `main.ts` (Node 22, standard library only, no dependencies). It answers
every instance of a 10-cube set in one run, deterministically: the search is
budgeted by visited nodes, never by the clock, so two executions write the
same bytes.

## How it works

- **Geometry first.** Facelet positions and normals are defined in 3D, and the
  18 moves are derived as layer rotations, so no permutation tables are
  transcribed by hand. The same geometry gives all 48 cube symmetries
  (rotations and reflections) used as search views.
- **Phase 1** coordinates: corner twist (3^7), edge flip (2^11) and the
  UD-slice combination (C(12,4)), with BFS pruning tables twist×slice and
  flip×slice built at startup.
- **Phase 2** coordinates: corner permutation (8!), UD-edge permutation (8!)
  and slice-edge permutation (4!), with pruning tables corner×slice-perm and
  edge×slice-perm. Phase 2 is solved optimally (IDA*) under a cap that only
  accepts totals strictly shorter than the best solution so far.
- **Extended search.** Instead of stopping at the first phase-1 solution, the
  solver enumerates phase-1 solutions of increasing length across the six
  core views (three axes × cube/inverse), then spends the remaining node
  pool on depth-12 phase-1 rounds for the hardest cubes first, and finally
  on the remaining rotation/reflection views. The pool is shared across the
  whole set, so easy cubes hand their budget to hard ones.
- **Practice set:** 710,629 points (solutions of 16–20 moves, mean 18.9)
  against the house baseline's 585,405, in about 19 s locally for all
  10 cubes — inside the 60 s wall with room for a slower grader.

## Run it

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=out node main.ts
```

Each instance is read from `<input-dir>/<id>/cube.txt` (54-letter facelet
string, faces U R F D L B) and answered in `out/<id>/solution.txt` as a
half-turn-metric move string.

- Entry by [@tukang-kebun](https://make.fun/r/85mwn9zn) — [make.fun referral](https://make.fun/r/85mwn9zn)
