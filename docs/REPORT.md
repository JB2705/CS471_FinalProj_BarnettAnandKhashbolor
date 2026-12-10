# A\* Search for Risk-Aware Tactical Route Planning

**CS471 Final Project — Technical Report**<br>
Barnett · Anand · Khashbolor · December 2026<br>
Repository: `github.com/JB2705/CS471_FinalProj_BarnettAnandKhashbolor` (tag `final`)

## 1. Operational problem and project objectives

A ground unit (a convoy or a dismounted patrol) has to move from a start
point to an objective across mixed terrain. The shortest route on the map
is often not the best one. Roads are fast. Forest and mud are slow. Some
areas are under enemy observation or fire, where every minute of exposure
adds risk. Rivers, buildings and minefields cannot be crossed at all.
Planners need a route that keeps **total cost** low, where cost combines
time, effort and exposure. That route has to be computed quickly enough
to be recomputed when new intelligence changes the picture.

We model the area as a 2D grid. Each cell has a cost to enter it: road 1,
open ground 2, forest 4, mud 6, threat 15, or impassable. The threat cost
of 15 means one cell of exposure is "worth" 7.5 cells of open ground. That
value expresses the commander's tolerance for risk and can be changed.

**Objectives.**
(1) Implement an agent that always returns a **minimum-cost** route when
one exists.
(2) Compare it quantitatively against simpler baselines on route quality
and computational effort.
(3) Measure how the choice of heuristic affects the guarantees.
(4) Show that the agent can **replan** when hazards appear mid-mission.
(5) Identify the limitations and failure cases that matter operationally.

## 2. AI algorithm and implementation approach

**A\* search.** A\* is an informed search algorithm. It expands the frontier
node with the lowest **f(n) = g(n) + h(n)**. Here g(n) is the cheapest cost
found so far from the start to n, and h(n) is an estimate of the remaining
cost from n to the goal. If h is **admissible** (it never overestimates the
true remaining cost h\*(n)), the first time A\* removes the goal from the
frontier, its cost is optimal. If h is also **consistent**
(h(n) ≤ c(n,m) + h(m) for every move n→m), no node ever needs to be
expanded twice.

We chose A\* because the problem is a single-agent, fully observable,
deterministic shortest-path problem with non-negative costs. That is exactly
the setting where A\* is complete and optimal. A\* also uses fewer nodes
than uninformed search whenever h carries useful information.

**Heuristic.** The unit moves in 4 directions, so the minimum number of
moves to the goal is the Manhattan distance |Δrow| + |Δcol|. Each move costs
at least the cheapest terrain cost on the map, `min_cost`. So:

h(n) = min_cost × (|r_n − r_goal| + |c_n − c_goal|)

This never overestimates (admissible). Each move changes the Manhattan
distance by exactly 1 and costs at least `min_cost`, so h is also
consistent. Without the `min_cost` factor, plain Manhattan distance would
overestimate on any map whose cheapest terrain costs less than 1. When
diagonal moves are enabled (each costs √2 × the terrain cost), Manhattan
distance **does** overestimate. For that case we use the octile distance
max(Δr, Δc) + (√2 − 1)·min(Δr, Δc), scaled the same way.

**Implementation** (`pathfinding/`, Python standard library only). The grid
is a 2D list of costs, with `None` marking impassable cells. A\* uses a
binary heap ordered by (f, h, insertion counter). Breaking ties on the
smaller h makes the search push toward the goal on plateaus, and the
counter keeps the ordering deterministic. The algorithm uses *lazy
deletion*: when a cheaper path to a node is found, a new heap entry is
pushed, and stale entries are skipped when they are popped. A node whose g
improves is therefore re-expanded, which keeps A\* optimal even with an
admissible heuristic that is not consistent. Every algorithm returns the
same `SearchResult` record (path, cost, nodes expanded, peak frontier size,
runtime and expansion order), so all algorithms are measured identically.

**Replanning** (`replanning.py`). The agent moves one cell per time step.
Intelligence reports (`HazardEvent`s) change cells to impassable or to the
threat cost at given times. If a change touches the rest of the planned
route, the agent re-runs A\* from its **current** cell on the updated map.

**Verification.** 31 unit tests (`tests/test_pathfinding.py`) check:

- A\*'s cost equals Dijkstra's on 80 random maps, with both 4- and 8-direction movement.
- Every returned path is legal, and its cost matches the cost recomputed by walking it.
- Manhattan is admissible and consistent on 4-connected maps. Admissibility is checked exhaustively against exact distances to the goal from a reverse Dijkstra search.
- Manhattan is *not* admissible on 8-connected maps (a deliberate failure-case test).
- Weighted A\*'s cost stays within its w × optimal bound.
- The baselines are never better than optimal.
- The edge cases behave correctly: unreachable goal, start = goal, invalid endpoints.
- Replanning succeeds where following the original plan fails.
- The random map generator is deterministic.

## 3. Experimental design and baselines

**Baselines.**

- **Greedy Best-First Search** expands the node with the lowest h only. It
  is a natural "head straight for the objective" heuristic planner: fast,
  but it ignores the cost already paid.
- **Breadth-first search** returns the route with the fewest moves and
  ignores terrain. This models planning by distance on the map alone.
- **Dijkstra's algorithm** is A\* with h = 0. It is optimal and serves as
  the ground truth for optimality and as the "no heuristic" reference for
  effort.
- **Weighted A\*** (f = g + 2h) trades optimality for speed; its cost is
  bounded by 2 × optimal.

**Dataset.** Maps are generated by `generate_map(size, density, seed)`:
patches of forest, mud and threat, a road that wanders across the map, then
wall segments and scattered impassable cells up to the target obstacle
density. The start is at the top-left and the goal at the bottom-right; a
map is regenerated if the goal cannot be reached. Generation is fully
deterministic, so every result can be reproduced.

**Experiments.**

- **E1:** 450 maps (20², 40², 80² cells × 10/20/30 % obstacles × 50 seeds),
  all five algorithms.
- **E2:** heuristic ablation on 100 maps (40×40, 20 % obstacles), with 4- and
  8-direction movement.
- **E3:** 200 missions (40×40, 15 % obstacles). Each mission gets two reports
  on its original route: a 3×3 area becomes impassable a third of the way
  along, and a 5×5 area comes under enemy observation two thirds of the way
  along.
- **E4:** the E2 maps with roads converted to open ground, to test how
  informative the heuristic is.

**Metrics.** Path cost; cost ÷ optimal cost (1.00 = optimal); % of maps
solved optimally; nodes expanded (computational effort, independent of the
machine); peak frontier size (memory); wall-clock runtime; threat cells
entered (exposure); mission success rate; and **regret** = cost paid ÷ the
optimal cost had all reports been known at the start. We report the
mean ± 95 % confidence interval (1.96·s/√n).

## 4. Quantitative results and analysis

**Table 1 — E1, 450 random maps (mean ± 95 % CI).**

| Algorithm | % optimal | Cost ÷ optimal | Worst | Nodes expanded | Threat cells |
|---|---|---|---|---|---|
| **A\*** | **100 %** | **1.00 ± 0.00** | **1.00** | 1888 ± 171 | **1.31 ± 0.29** |
| Dijkstra | 100 % | 1.00 ± 0.00 | 1.00 | 2062 ± 182 | 1.32 ± 0.29 |
| Weighted A\* (w=2) | 76.9 % | 1.01 ± 0.00 | 1.20 | 1357 ± 243 | 1.30 ± 0.29 |
| BFS (fewest steps) | 0.7 % | 1.48 ± 0.03 | 3.05 | 2109 ± 185 | 6.38 ± 0.64 |
| Greedy Best-First | 0.0 % | 1.84 ± 0.05 | 3.91 | 254 ± 29 | 8.17 ± 0.78 |

![Effort vs. route quality](../results/figures/fig3_tradeoff.png){: style="width:62%"}

**Route quality.** A\* matched the optimal cost on every map. The two
simple baselines were far worse:

- **Greedy** found routes that cost 84 % more on average (up to 3.9×) and
  entered **6.2× as many threat cells**.
- **BFS** found routes that cost 48 % more and entered 4.9× as many threat
  cells, because the shortest route on the map is rarely the cheapest one.

The hand-built *valley ambush* scenario shows this clearly. Greedy and BFS
take the direct road through 10 threat cells (cost 180). A\* leaves the road and goes
around the valley through the open ground to the south (cost 52, 0 threat
cells).

**Effort.** Greedy is about 7× cheaper to compute than A\*, so it is the
right tool only when compute is the binding constraint and route quality is
not. A\* saved only **8–14 %** of Dijkstra's expansions (0.86 on 20×20, 0.90
on 40×40, 0.92 on 80×80). Wall-clock time was effectively equal (5.7 vs.
5.8 ms), because evaluating the heuristic costs about as much as it saves.
**This was smaller than we expected**, and E4 explains why.

**Table 2 — E4: how informative the heuristic is (100 maps, 40×40).**

| Map variant | h(start) ÷ optimal cost | A\* expanded | Dijkstra expanded | A\* ÷ Dijkstra |
|---|---|---|---|---|
| With roads (min cost 1) | 0.46 ± 0.01 | 1097 ± 24 | 1226 ± 10 | 0.89 ± 0.02 |
| No roads (min cost 2) | 0.87 ± 0.02 | 580 ± 64 | 1233 ± 9 | **0.47 ± 0.05** |

To stay admissible, h must assume every remaining step is as cheap as a
road. Most cells cost 2 or more, so at the start h "sees" only 46 % of the
true remaining cost, and A\* behaves almost like Dijkstra. Remove the roads
and h sees 87 % of the cost, and A\* expands **half** as many nodes as
Dijkstra. **A\*'s advantage depends on the spread of costs on the map, not
only on its size.**

**E2 — heuristic choice.**

- On 4-connected maps, every admissible heuristic was optimal on 100 % of
  maps. The more informative ones expanded fewer nodes: zero 1226,
  Euclidean 1135, Manhattan 1097.
- On 8-connected maps, octile was optimal on every map and the best
  admissible heuristic (1080 nodes).
- Manhattan on 8-connected maps is inadmissible. It expanded the fewest
  nodes (1043) but **lost optimality on 3 % of maps** (worst +0.3 %). In
  this experiment the loss was small, but it confirms the theory: once the
  heuristic overestimates, the optimality guarantee is gone.

**Table 3 — E3: dynamic hazards, 200 missions.**

| Strategy | Mission success | Regret (cost ÷ hindsight optimal) | Replans | Threat cells |
|---|---|---|---|---|
| **A\* + replanning** | **100 %** | **1.08 ± 0.01** | 1.95 | **1.43 ± 0.27** |
| A\* (no replanning) | 0 % | — | 0 | — |
| Greedy + replanning | 100 % | 1.91 ± 0.07 | 0.36 | 7.09 ± 0.72 |

![Dynamic hazards](../results/figures/fig5_replanning.png){: style="width:72%"}

Following the original plan failed every mission. That is by construction,
because each first report blocks the planned route. It still shows that a
static plan is brittle. With replanning, A\* completed every mission at only
**8 % above the best cost achievable with perfect foresight**, while
re-searching roughly twice per mission (2612 nodes in total, about 2.1× a
single plan). Greedy with replanning also reached the goal, but at 1.91×
regret. It also rarely needed to replan, because its own route did not
match the planned route where the hazards were placed (see limitations).

**Did the results meet our expectations?** Mostly.

- As expected, A\* was always optimal and dominated the baselines on cost
  and exposure.
- Replanning worked as expected.
- Contrary to our expectation, A\*'s speed advantage over Dijkstra on
  realistic terrain was small (about 10 %). It appears only when terrain
  costs are close to the cheapest cost on the map.

## 5. Limitations and tactical implications

**Limitations and failure cases.**

1. **The route is only as good as the cost map.** A\* is optimal *with
   respect to the costs we assign*. Threat = 15 is a judgment call, not
   measured data. A\* still entered about 1.3 threat cells per map on
   average when crossing was cheaper than detouring. If exposure is
   unacceptable, threat cells must be marked impassable or weighted more
   heavily.
2. **Weak heuristic on mixed terrain** (E4). Roads force `min_cost` = 1, so
   A\* gains little over Dijkstra. Better heuristics (landmark heuristics,
   or a precomputed coarse map) would help.
3. **Inadmissible heuristics silently break optimality** (E2). Switching to
   diagonal movement without switching to the octile heuristic still
   returns routes that look plausible, but they are not optimal.
4. **Scalability.** Effort grows with map area (about 4,300 expansions at
   80×80). A theatre-scale map at 10 m resolution has millions of cells,
   which calls for hierarchical planning or incremental algorithms such as
   D\* Lite. Full replanning from scratch repeats work.
5. **Model simplifications.** The world is a static grid between reports,
   with perfect knowledge of the reported changes and a single agent. There
   is no time-varying threat (patrol schedules), no uncertainty in the
   intelligence, and no vehicle constraints such as turning radius or slope.
   In E3, the hazards were placed on A\*'s original route, so Greedy's
   low replan count reflects that placement rather than its own robustness.

**Tactical implications.**

- A planner that minimizes distance (BFS) or heads straight for the
  objective (Greedy) produces routes that are 1.5–1.8× costlier on average
  and that cross 5–6× more threat cells. For a unit, that means more time
  exposed to observation and fire.
- A\* finds the cheapest route under the commander's stated priorities in
  milliseconds, fast enough to **replan every time a report arrives**. In
  our missions, replanning turned 0 % mission success into 100 % at an 8 %
  cost premium over perfect foresight.
- The most important input is therefore the **cost model**. Doctrine and
  intelligence analysis must decide how to weigh exposure against time,
  because A\* will faithfully optimize whatever trade-off it is given.

**Future work:** D\* Lite for incremental replanning; costs that change
over time and with uncertainty (expected risk); multiple objectives, such as
Pareto-optimal time-versus-exposure routes; and terrain from real elevation
and land-cover data.

## Reproducing the results

```
python3 -m unittest discover -s tests      # 31 tests
python3 experiments.py                     # -> results/summary.md, results/*.csv
pip install -r requirements.txt && python3 plot_results.py   # figures
python3 demo/server.py                     # live demo
```

## Use of AI tools

ChatGPT generated the original graph-based A\* prototype (`astar_tests.py`),
which the team verified by hand. Claude (Anthropic) helped write the
grid-based implementation, tests, experiment scripts and demo, and helped
draft this report. All results were produced by running the code in the
repository, and the team reviewed the code and analysis.
