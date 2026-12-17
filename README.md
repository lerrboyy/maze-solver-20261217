# Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/lerrboyy/maze-solver-20261217/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/lerrboyy/maze-solver-20261217/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

A fast Python 3.13 (stdlib only) entry for the make.fun bounty
"Fastest Python 3.13 Maze Shortest-Path Solver". It reads the mazes in
the single input file and writes, for each maze in order, the shortest
path length in moves from `S` to `E` (4-directional, `#` is a wall),
or `-1` when `E` is unreachable.

## How it works

No single BFS variant wins on every maze topology, so the solver picks
per maze from its size, free-cell density, and Manhattan distance —
a choice driven by benchmarks on generated open, perfect-maze,
random-wall, snake-corridor, and unreachable cases up to 400k cells:

- **Dense mazes** use bit-parallel BFS: free cells are bits of one
  Python int and each BFS level is a few C-speed big-int shifts/ands.
  A short queue-BFS probe from `E` runs first so an enclosed `E`
  pocket is proven unreachable in milliseconds, and if the bitset
  frontier stays tiny for many levels (corridor topology) the search
  aborts to the queue solver.
- **Other large mazes** use bidirectional queue BFS expanding the
  smaller frontier, switching to unidirectional BFS when both
  frontiers stay tiny. The meeting distance needs no distance arrays:
  a cell first touched from the other side always sits in that side's
  current frontier.
- **Small mazes** use unidirectional BFS; 1-row/1-column mazes are a
  single scan.

The queue searches run on flat indices into a sentinel-padded byte
grid (each row's newline is a wall cell, plus one wall row top and
bottom), so neighbour checks are single byte comparisons with no
bounds checks, modulo, tuple coordinates, or visited set.

On generated 632x632 cases this runs in roughly 55–85 ms where a plain
`collections.deque` BFS takes 280–680 ms (local Python 3.12 timings).

## Run

```sh
python3 -P -s main.py
```

Reads the only `<id>.in` file in `/input` and writes answers to
`/output/<id>.out`, one per line. The directories can be overridden
with the `MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR` environment
variables. Input mazes are separated by exactly one empty line; each
maze is rows of `#`, `.`, `S`, `E` characters.

## License

MIT — see [LICENSE](LICENSE).
