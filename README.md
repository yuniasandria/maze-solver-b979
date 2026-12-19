# Maze Shortest-Path Solver

Python 3.13 standard-library program that reads grid mazes from `/input/<id>.in`
and writes the shortest-path length from `S` to `E` (or `-1`) for each maze to
`/output/<id>.out`, one answer per line.

Approach: per-maze engine selection by wall density and wall-run structure.
Open and looped mazes use bidirectional bucket A* with a Manhattan heuristic
and a detour abort; dense, perfect, and serpentine mazes use bidirectional
level BFS over a padded byte grid with merged visited marks. Both engines are
exact and deterministic.

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/yuniasandria/maze-solver-b979/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/yuniasandria/maze-solver-b979/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Bounty: https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447
