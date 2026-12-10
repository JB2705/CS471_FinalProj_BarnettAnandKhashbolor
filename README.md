# A* Tactical Route Planning — CS471 Final Project

**Team:** Barnett · Anand · Khashbolor

An AI agent that plans the **lowest-risk, lowest-cost route** for a ground unit
across a terrain map. The map is a 2D grid: every cell is road, open ground,
forest, mud, an area under enemy observation (*threat*), or impassable. The
agent uses **A\* search** with an admissible Manhattan heuristic and is
compared against **Greedy Best-First Search**, **breadth-first search
(fewest steps)**, **Dijkstra's algorithm** (optimal reference) and **Weighted
A\***. A dynamic mode lets intelligence reports change the map mid-mission
and the agent **replans** from where it is.

| Terrain | Symbol | Cost to enter |
|---|---|---|
| Road | `=` | 1 |
| Open ground | `.` | 2 |
| Forest | `f` | 4 |
| Mud / swamp | `m` | 6 |
| Threat (enemy observation) | `t` | 15 |
| Impassable (building, river, minefield) | `#` | — |

## Quick start

Requires **Python 3.9+**. The algorithm, tests, experiments and demo use only
the standard library; matplotlib is needed only to redraw the figures.

```bash
git clone https://github.com/JB2705/CS471_FinalProj_BarnettAnandKhashbolor.git
cd CS471_FinalProj_BarnettAnandKhashbolor

python3 -m unittest discover -s tests -v   # 33 unit tests (~2 s)
python3 experiments.py                     # all experiments -> results/ (~30 s)
python3 demo/server.py                     # live demo -> http://localhost:8471
```

To regenerate the figures:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python plot_results.py           # -> results/figures/*.png
```

## Live demo

```bash
python3 demo/server.py        # opens http://localhost:8471 (Ctrl+C to stop)
```

**Main page: step-by-step comparison.** A\*, Greedy Best-First and Dijkstra
run side by side on small maps (*Threat zone*, *Mud or road*, *Dead end*).
Press **Next step**, or use the → key, and every algorithm makes exactly one
decision:

- The squares on its **frontier** are outlined, each showing the score the
  algorithm uses: **A\* uses g + h**, **Greedy uses h only**, and **Dijkstra
  uses g only**. Here g is the cost already paid and h is the estimated cost
  left.
- The square it **picks** is filled in, and a panel underneath explains why
  (for example *g + h = 5 + 9 = 14, the lowest of 8 options*). A table lists
  the top choices with g, h and the score; columns the algorithm ignores are
  greyed out.
- At the end, each panel shows its route and a final table compares steps,
  route cost and threat squares crossed.

Controls: **◀ Back**, **Next step ▶**, **Play** (or space), **Skip to end**,
**Restart**.

**Backup with no server or network:** open `demo/backup_demo.html` directly
in a browser. It behaves the same, with the results pre-computed by the
Python code. To rebuild it, run `python3 demo/server.py --export`. The
larger scenarios and the convoy replanning mission are shown as figures in
`results/figures/`.

## Repository layout

```
pathfinding/            the AI agent (standard library only)
  grid.py               terrain grid, costs, 4/8-connected moves
  heuristics.py         Manhattan, octile, Euclidean, zero; admissibility notes
  search.py             A*, Dijkstra, Greedy Best-First, BFS; shared metrics
  replanning.py         dynamic hazards + replanning mission simulator
  mapgen.py             seeded random terrain generator (the experiment dataset)
  scenarios.py          hand-built tactical scenarios
tests/test_pathfinding.py   unit tests (correctness, admissibility, baselines, replanning)
experiments.py          experiments E1–E4 -> results/*.csv, results/summary.md
plot_results.py         figures -> results/figures/
demo/                   step-by-step demo: server, page, offline backup
docs/REPORT.md          final technical report (source of the PDF)
docs/PRESENTATION.md    slide outline, demo script, technical-defense prep
astar_tests.py          phase-1 prototype: A* on a hand-made weighted graph
astar_visual.py         phase-1 prototype extended: more tests, grid mazes, plots, step viewer
astar_compare.html      offline page: Dijkstra vs A* side by side on a maze, step by step
astar_results.png       figure from astar_visual.py: graph tests 1–4
astar_grid.png          figure from astar_visual.py: grid mazes, A* vs Dijkstra
astar_test2.gif         figure from astar_visual.py: test 2 animated
```

## Phase-1 prototype and visualizations

`astar_visual.py` extends the original `astar_tests.py` prototype (which is
left unchanged) with more tests and pictures that show *how* A\* searches.
Its `astar()` has the same logic, and also returns the order in which nodes
were expanded and can record a snapshot of the queue after every expansion.

```bash
pip3 install matplotlib networkx
python3 astar_visual.py          # prints 7 tests, saves 3 figures, opens 3 windows
```

| Test | What it checks | Result |
|---|---|---|
| 1 | Basic weighted graph, h = 0 (behaves like Dijkstra) | A→D→E→G, cost 6 |
| 2 | Competing routes: the cheapest route has more edges | A→D→C→E→G, cost 6 |
| 3A | Missing edge forces an alternative route | A→D→E→G, cost 5 |
| 3B | Goal unreachable | no path, cost ∞ |
| 4 | Admissible but inconsistent h forces A\* to **reopen** a node | S→B→A→G, cost 6 (a version that never reopens returns 8) |
| 5A | Grid maze, single wall: A\* (Manhattan) vs Dijkstra | same cost 17; 87 vs 208 cells expanded (58 % fewer) |
| 5B | Grid maze, U-shaped trap facing the start | same cost 23; 142 vs 188 cells expanded (24 % fewer) |

Three windows open:

- **Summary figure** (`astar_results.png`): tests 1–4 with the final path,
  explored and never-explored nodes, the expansion order (`#n`), edge costs and
  each node's h.
- **Grid comparison** (`astar_grid.png`): each maze searched by A\* and by
  Dijkstra side by side.
- **Step viewer** for test 2: **Restart**, **◀ Prev**, **Play**, **Next ▶**
  (or ← → and space). It shows the queue sorted by f with g, h and f at every
  step. An auto-playing copy is saved as `astar_test2.gif`.

Lessons from the grid tests: A\* only beats Dijkstra when h separates the
cells. When the start and goal are in opposite corners of an open grid,
almost every cell ties on f and A\* expands nearly as much as Dijkstra. A wall
facing the start (test 5B) also cuts the advantage, because h cannot see walls.

**Dijkstra vs A\* stepper.** Open `astar_compare.html` in any browser (no
server, no network). Both algorithms run on the same maze and each **Next
step** expands one cell on each board; Back, Play, Finish and a slider move
through the search. **Show g, h, f** prints the values in every reached cell.
Presets: *Wall*, *U-trap*, *Corners* (the tie case: A\* gains nothing) and
*Empty*. Click or drag to draw walls, or move the start and goal. Its search
uses the same queue order and tie-breaking as `astar()` and gives identical
expansion counts on all presets.

## Experiments

All maps are produced by `generate_map(size, obstacle_density, seed)`, so
the dataset is fully determined by the parameters in `experiments.py`.

| ID | Question | Setup |
|---|---|---|
| E1 | Does A\* find better routes than the baselines, and at what computational cost? | 450 maps: 20/40/80 cells × 10/20/30 % obstacles × 50 seeds; 5 algorithms |
| E2 | How does the choice of heuristic affect optimality and effort? | 100 maps (40×40), 4- and 8-connected movement, 4 heuristics |
| E3 | Does replanning keep missions on track when the map changes? | 200 missions (40×40), two hazard reports on each route |
| E4 | Why is A\*'s speed-up over Dijkstra modest on E1 maps? | 100 maps, with roads vs. roads removed |

Metrics: path cost, cost ÷ optimal, % optimal, nodes expanded, peak frontier
size, runtime, threat cells entered, mission success rate, and regret (cost
paid ÷ the best cost possible with hindsight). Everything is reported as
mean ± 95 % confidence interval. The headline numbers are in
[`results/summary.md`](results/summary.md).

## Submitted version

The graded version is the git tag **`final`**:

```bash
git checkout final
```
