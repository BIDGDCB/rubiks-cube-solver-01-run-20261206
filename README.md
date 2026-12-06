# Rubik's Cube solver — rubiks-cube-solver-01-run-20261206

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/BIDGDCB/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/BIDGDCB/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A two-phase (Kociemba-style) solver for the make.fun competition
`rubiks-cube-solver-01-run-20261206`, written from scratch in a single
`main.ts` (Node 22, no dependencies).

## How it works

- Phase 1 drives the cube into the subgroup G1 = ⟨U, D, R2, F2, L2, B2⟩
  using twist (2187), flip (2048) and slice (495) coordinates, with BFS
  pruning tables for twist×slice, flip×slice and twist×flip.
- Phase 2 solves inside G1 using corner-permutation (40320), UD-edge
  permutation (40320) and slice-permutation (24) coordinates, with
  corner×slice and UD-edge×slice pruning tables, searched IDA*-style.
- Improvement search enumerates phase-1 solutions of increasing length
  (exhaustively to length 12, then into 13/14 as budget allows); every G1
  state whose phase-2 lower bound could beat the incumbent gets a capped
  phase-2 search.
- The search runs for six variants of each cube: three subgroup axes
  (UD, RL, FB — obtained by whole-cube rotation conjugation) times
  direct/inverse.
- Work is bounded by a deterministic node budget shared across the set
  (unused budget rolls forward), so two executions write the same bytes.
  A valid solution for every cube is found first, before improvement.

All move/pruning tables are generated at startup (~1.3 s); nothing is
downloaded and no data files are shipped.

## Run

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=out node main.ts
```

Input: `<input-dir>/i001/cube.txt` … `i010/cube.txt`, each a 54-letter
facelet string (Kociemba order U, R, F, D, L, B). Output:
`out/i001/solution.txt` … with moves in half-turn metric. Without the
environment variables it reads `/input` and writes `/output`.

## Test results

Verified by replaying every solution on the scrambled cube:

- Kit practice set (10 cubes): all solved, lengths
  19 20 19 19 19 19 20 18 19 16 (avg 18.8, max 20).
- 20 self-generated cubes (16–18 move scrambles, generator rules):
  all solved, avg 17.75 moves, max 20; mean checker points 745 and 800
  per 10-cube set against par = scramble length − 2.
- Runtime ≈ 35 s CPU for a set of 10 cubes (limit 60 s), including
  table generation.
