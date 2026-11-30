[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/An401500/rubiks-cube-makefun/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/An401500/rubiks-cube-makefun/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

# Rubik's Cube solver — two-phase IDA*

A solver for make.fun's `rubiks-cube-solver-01-run-20261129`: one program answers
a whole set of 10 scrambled 3x3x3 cubes in a single run, as short as it can in
the half-turn metric.

## Run

```
node main.ts
```

Reads `/input/<id>/cube.txt` for `i001`–`i010` and writes
`/output/<id>/solution.txt` for each (one move string, whitespace separated).
`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` override the paths for local runs.

## Method

Kociemba's two-phase algorithm, written from scratch (no copied solver code):

- **Phase 1** reaches the subgroup `<U, D, R2, L2, F2, B2>` (all corners and
  edges oriented, UD-slice edges in the slice). Coordinates: corner twist
  (2187), edge flip (2048), slice placement (11880). Pruned by the combined
  twist×flip table (4,478,976 entries, max depth 9) and the slice table.
- **Phase 2** solves inside the subgroup with 10 moves. Coordinates: corner
  permutation, UD-edge permutation (40320 each), slice permutation (24).
  Pruned by the marginal tables and the joint corner×slice / edge×slice
  tables (967,680 entries each).
- All move tables and pruning tables are built at startup by BFS — nothing
  is shipped as data, so the repository stays small.
- For each phase-1 depth, up to 60 diverse phase-1 solutions are enumerated
  (one per shared prefix, so the sample is not 60 copies of one state),
  ranked by their phase-2 lower bound, and each is completed by phase-2
  IDA*; the shortest total wins.

## Determinism and budget

The search is cut off by **fixed node budgets, never by the wall clock**: a
global cap of 400,000,000 nodes for the whole run, at most 40,000,000 per
cube, shared fairly so no cube can starve the ones after it. No `Date`,
no randomness, no environment reads. Two executions on the same set write
byte-identical outputs (verified on the practice set).

## Practice-set score

| | score (of 1,000,000) | moves |
|---|---|---|
| House baseline (two-phase 1.0.0) | 564,967 | 21, 22, 22, 22, 22, 22, 22, 22, 22, 21 |
| This solver | **591,066** | 16, 24, 22, 21, 22, 21, 22, 21, 23, 21 |

Local run: ~11 s on this machine (limit 60 s). On 20 fresh random 16–18-move
scrambles it averaged 20.5 moves (equivalent score ≈ 620,890), all solved.
Honest context: the live practice board is far more competitive than the
baseline — its 50th place stood at 843,270 on 2026-11-30, so this entry
qualifies (it beats the house baseline) but is not expected to place.
