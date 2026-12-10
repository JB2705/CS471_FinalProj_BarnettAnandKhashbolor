# Presentation plan, demo script and technical-defense prep

Target: **8 minutes** of talk and demo, plus 3–5 minutes of questions. Each of
the three members presents about a third of the material and **owns one part
of the code** so they can answer questions on it in depth. Assign the parts
by who will actually defend them; the split below is only a suggestion.

| Speaker | Slides | Owns in the code (defends in Q&A) |
|---|---|---|
| Speaker 1 | 1–3: problem, A\*, heuristic | `grid.py`, `heuristics.py`, admissibility and consistency |
| Speaker 2 | 4–5: live demo, experiment design | `search.py`, baselines, `demo/` |
| Speaker 3 | 6–9: results, limitations, implications | `experiments.py`, `replanning.py`, statistics |

---

## Slide outline (rubric criterion in brackets)

**1. Title.** A\* Search for Risk-Aware Tactical Route Planning; team names.

**2. Operational problem** *(Problem & algorithm, 4 pts)*
- A unit has to move from point A to an objective. The shortest route is not the safest or the cheapest.
- Grid model: road 1, open 2, forest 4, mud 6, threat 15, impassable.
- Goal: the route with the minimum total cost, fast enough to recompute whenever new intelligence arrives.
- Visual: `results/figures/map_valley_ambush.png`.

**3. Why A\*, and how it works** *(Problem & algorithm)*
- f(n) = g(n) + h(n): the cost paid so far plus an estimate of the cost remaining.
- Always expand the frontier node with the lowest f. Stop when the goal is popped from the frontier.
- h = min_cost × Manhattan distance. It is admissible, which guarantees an optimal route, and consistent, so no node is re-expanded.
- Why A\*: the problem is deterministic, fully observable, and has non-negative costs. A\* is complete and optimal in that setting, and it searches less than uninformed search does.
- Visual: `results/figures/expansion_valley_ambush.png` (A\*, Dijkstra and Greedy explored regions).

**4. LIVE DEMO** *(Live demonstration, 4 pts)*. See the demo script below.

**5. Experimental design** *(Quantitative results)*
- Baselines: Greedy Best-First (heads for the goal), BFS (fewest moves), Dijkstra (optimal reference), Weighted A\*.
- Maps: 450 random seeded maps, 3 sizes × 3 obstacle densities × 50 seeds. Plus a heuristic ablation, 200 dynamic missions, and the cost-spread test.
- Metrics: cost ÷ optimal, nodes expanded, threat cells entered, mission success, regret. All with 95 % confidence intervals.

**6. Results: route quality vs. effort** *(Quantitative results, 4 pts)*
- Visual: `fig3_tradeoff.png` and Table 1.
- A\* was optimal on 100 % of maps. Greedy cost 1.84× optimal and BFS 1.48×.
- Greedy and BFS entered 6.2× and 4.9× as many threat cells as A\*.
- Greedy checks about 7× fewer squares, so it's fast but bad.

**7. Surprise: A\* only about 10 % faster than Dijkstra** *(interpretation)*
- Visual: `fig6_cost_spread.png`.
- Roads force min_cost = 1, so at the start h sees only 46 % of the true cost.
- With the roads removed, h sees 87 % and A\* expands **half** the nodes Dijkstra does.
- Lesson: how much a heuristic helps depends on the spread of costs on the map.

**8. Dynamic hazards and the heuristic ablation**
- Visual: `fig5_replanning.png` and `fig4_heuristics.png`.
- Replanning: 100 % mission success, only 8 % above perfect-hindsight cost. A static plan failed every time.
- Manhattan on diagonal moves overestimates and was non-optimal on 3 % of maps. Octile is the correct heuristic there.

**9. Tactical implications and limitations** *(3 pts)*
- A\* returns the best route *for the costs we assign*, so the cost model is a command decision. A\* still crossed about 1.3 threat cells per map when that was cheaper. To forbid crossing, mark threat cells impassable.
- Limitations: a weak heuristic on mixed terrain; effort grows with map area (D\* Lite and hierarchical A\* would help); a static, fully known grid with no time-varying threats or uncertainty.
- Fast enough (milliseconds) to replan whenever a report comes in.

**10. Questions.**

---

## Demo script (about 2½ minutes)

**Before class:** run `python3 demo/server.py` and leave the tab open. Keep
`demo/backup_demo.html` open in a second tab, and the figures folder in a
third window. Use the → key to step through, so you can face the audience.

1. **Threat zone, Step 0.** "Three algorithms, same map, same rule: each
   step, pick the lowest-scoring square from the frontier. The only
   difference is the score. A\* uses g + h, Greedy uses only h, Dijkstra
   uses only g."
2. **Press → about 5 times.** Point at each panel's "Picks …" box.
   - "Greedy's numbers are only h, the distance to G, so it heads straight
     for the threat zone."
   - "Dijkstra's numbers are only g, so it spreads out evenly in every
     direction, like a ripple."
   - "A\* adds the two. Here it picks D3 because 5 + 9 = 14 is the lowest
     option in its table."
3. **Press Play** and let it run, or **Skip to end**. Read the final
   comparison: "Greedy found G first, after 12 steps, but its route costs
   2.5× more and crosses 4 threat squares. Dijkstra and A\* both find the
   cheapest route, cost 30, but A\* needed 23 steps to Dijkstra's 53. That
   is the heuristic doing its job."
4. **Mud or road** (optional, 30 seconds): Greedy wades through the mud
   because the mud looks closer. A\* takes the road.
5. **Replanning** (30 seconds, on the slide): show
   `results/figures/mission_convoy_replanning.png`. "At t = 6 an IED report
   closes the road. Without replanning the convoy is blocked. With
   replanning it reroutes and reaches the goal."

**If anything fails:** switch to the `backup_demo.html` tab, which works
offline and behaves identically. If the laptop itself fails, show the PNGs
in `results/figures/`.

---

## Technical-defense prep (10 pts, individual)

Every member should be able to answer **all** of these. The owner of each
area should be able to go deeper and point to the code.

### A\* fundamentals
**Q: What are g, h and f?**
g(n) is the cheapest known cost from the start to n. h(n) is the estimated
cost from n to the goal. f = g + h is the estimated total cost of the
cheapest route through n. A\* always expands the node with the lowest f.

**Q: What does admissible mean, and why does it matter?**
h never overestimates the true remaining cost: h(n) ≤ h\*(n). That
guarantees optimality. Suppose A\* popped the goal with a non-optimal cost.
Some node on the optimal path would still be on the frontier, with
f ≤ C\* < the goal's f. A\* would have expanded that node first, which is a
contradiction.

**Q: What does consistent mean? Is your heuristic consistent?**
h(n) ≤ c(n, m) + h(m) for every move n→m (a triangle inequality).
Consistency implies admissibility and means f never decreases along a path,
so no node needs to be expanded twice. Ours is consistent: one move changes
the Manhattan distance by exactly 1 and costs at least min_cost. A unit
test checks this on every edge of 5 random maps.

**Q: Why multiply Manhattan by min_cost?**
The heuristic has to be in the same units as the cost. Each move costs at
least min_cost, so min_cost × the minimum number of moves is a lower bound.
If some terrain cost 0.5, plain Manhattan distance would overestimate.

**Q: Why is Manhattan wrong with diagonal moves?**
A diagonal move covers 2 units of Manhattan distance at a cost of only
√2 × min_cost. So Manhattan can overestimate and lose admissibility. E2
shows it was non-optimal on 3 % of maps. Octile distance,
max(dx, dy) + (√2 − 1)·min(dx, dy), is exact on open terrain.

**Q: How is A\* related to Dijkstra and Greedy?**
Dijkstra is A\* with h = 0 (f = g). Greedy uses f = h only. A\* balances
the two. Weighted A\* (f = g + w·h) moves toward Greedy: faster, with cost
at most w × optimal.

**Q: Time and space complexity?**
In the worst case A\* expands every reachable cell: O(V log V) with a binary
heap, where V is the number of cells. With a perfect heuristic it expands
only the nodes on the optimal path. A\*'s main weakness is memory, because
it keeps the whole frontier and all g-scores. We measured the peak frontier
size.

**Q: When does A\* stop? Why not stop when the goal is first *generated*?**
It stops when the goal is *popped* from the frontier. When the goal is
first generated, a cheaper route to it may still be found. Once it is
popped, no frontier node has a lower f.

### Our implementation (`search.py`, `grid.py`)
**Q: What is "lazy deletion"?**
Python's `heapq` cannot lower a key that is already in the heap. When we
find a cheaper g for a node, we push a new entry and skip any popped entry
whose g no longer matches `g_score`. That also lets a node be reopened if a
cheaper path to it is found later.

**Q: How do you break ties?**
The heap ordering is (f, h, counter, ...). On equal f we prefer the smaller
h, meaning the node closer to the goal. That cuts down plateau exploration.
The counter keeps the order deterministic and stops Python from comparing
tuples of cells.

**Q: How do you know your A\* is correct?**
The unit tests check that A\*'s cost equals Dijkstra's (computed
independently) on 80 random maps, with 4- and 8-direction movement. They
check that every path is legal and that its cost matches the cost
recomputed by walking it. They check admissibility exhaustively against
exact distances from a reverse Dijkstra search, along with the edge cases.

**Q: What does it cost to move?**
Entering a cell costs that cell's terrain cost, multiplied by √2 for a
diagonal move. Diagonal moves may not cut the corner of a wall.

### Experiments (`experiments.py`)
**Q: Why these baselines?**
Greedy is the obvious "head for the objective" approach. BFS models
planning by map distance alone. Dijkstra is the optimal ground truth and
the no-heuristic reference for effort. Weighted A\* shows the speed versus
optimality trade-off.

**Q: Why nodes expanded instead of runtime?**
Runtime depends on the machine and on Python overhead. Nodes expanded is
deterministic and reflects how much of the map the algorithm had to search.
We report both.

**Q: Are your results statistically meaningful?**
There are 450 maps in E1, and we report means with 95 % confidence
intervals (1.96·s/√n). The differences between A\* and the baselines are
many times larger than the intervals. All maps come from fixed seeds and
can be reproduced exactly.

**Q: Why did A\* beat Dijkstra by only about 10 %?**
See E4. Roads cost 1, so the heuristic has to assume every remaining step
costs 1, while typical terrain costs 2 or more. h covers only 46 % of the
true cost. Without roads it covers 87 %, and A\* expands half as many nodes
as Dijkstra.

**Q: No replanning had 0 % success. Isn't that rigged?**
Partly, and on purpose: the first report always blocks the planned route.
The point is that a static plan cannot adapt. The more informative number
is the regret: 1.08× for A\* with replanning versus 1.91× for Greedy with
replanning.

**Q: Why did Greedy with replanning rarely replan?**
The hazards were placed on A\*'s original route, which Greedy often wasn't
using. That is a limitation of the experiment design, and the report says
so.

### Tactical interpretation
**Q: Why did A\* still go through threat cells?**
Because crossing was cheaper than the detour at threat = 15. A\* is optimal
for the costs it is given. If exposure is unacceptable, raise the cost or
make threat cells impassable. That decision belongs to the commander, not
the algorithm.

**Q: How would this scale to a real map?**
A theatre-scale map has millions of cells. You would use hierarchical A\*
(plan on a coarse map, then refine), D\* Lite (incremental replanning that
reuses earlier work), and better heuristics such as landmarks.

**Q: What would you do next?**
D\* Lite, threats that change over time and with uncertainty (expected
risk), multi-objective routes (time versus exposure), and real elevation
and land-cover data.
