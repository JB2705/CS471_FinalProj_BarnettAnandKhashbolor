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

python3 -m unittest discover -s tests -v   # 31 unit tests (~2 s)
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

`python3 demo/server.py` opens a browser page driven by the Python code:

- **Compare algorithms:** pick a scenario, press **Run**, and watch A\*,
  Dijkstra and Greedy search side by side. Shaded cells are the nodes each
  algorithm expanded, and the black line is the route it chose. Use the
  **Paint** buttons to draw threat zones, walls or terrain, or to move the
  start and goal, then run it again.
- **Dynamic hazards:** a convoy follows its route while intelligence reports
  arrive. With replanning it reroutes and reaches the goal. Without
  replanning it hits the IED block and the mission fails.

**Backup demo (no server, no network):** open `demo/backup_demo.html` directly
in any browser. It contains the same scenarios with results pre-computed by
the Python code. To rebuild it, run `python3 demo/server.py --export`. Static
figures are in `results/figures/`.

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
demo/                   live demo server + page, offline backup page
docs/REPORT.md          final technical report (source of the PDF)
docs/PRESENTATION.md    slide outline, demo script, technical-defense prep
astar_tests.py          phase-1 prototype: A* on a hand-made weighted graph
```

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
