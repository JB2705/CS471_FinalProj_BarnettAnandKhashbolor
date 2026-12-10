"""
Reproduce every quantitative result in the report.

    python3 experiments.py           # full run (about a minute)
    python3 experiments.py --quick   # small smoke-test run

Writes to results/:
    e1_static.csv        A* vs baselines on random terrain maps
    e2_heuristics.csv    heuristic ablation (4- and 8-connected movement)
    e3_replanning.csv    dynamic hazards: replanning vs. following the original plan
    e4_cost_spread.csv   why heuristic strength depends on the cheapest terrain
    scenarios.csv        the hand-built tactical scenarios
    summary.md           all tables used in the report (mean +/- 95% CI)

Then `python plot_results.py` (needs matplotlib) draws the figures.

Every map comes from pathfinding.generate_map(size, density, seed), so the
dataset is fully determined by the parameters below.
"""

import argparse
import csv
import os
import statistics
from math import inf, isclose, sqrt

from pathfinding import (HazardEvent, astar, bfs_fewest_steps, dijkstra, generate_map,
                         greedy_best_first, run_mission, threat_exposure)
from pathfinding.scenarios import SCENARIOS, load_scenario, mission_events

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")

STATIC_ALGORITHMS = {
    "A*": lambda g, s, t: astar(g, s, t, record=False),
    "Dijkstra": lambda g, s, t: dijkstra(g, s, t, record=False),
    "Greedy Best-First": lambda g, s, t: greedy_best_first(g, s, t, record=False),
    "BFS (fewest steps)": lambda g, s, t: bfs_fewest_steps(g, s, t, record=False),
    "Weighted A* (w=2)": lambda g, s, t: astar(g, s, t, weight=2.0, record=False),
}


# ----------------------------------------------------------------- helpers
def mean_ci(values):
    """Mean and 95% confidence half-width (normal approximation)."""
    values = list(values)
    if not values:
        return float("nan"), float("nan")
    m = statistics.fmean(values)
    if len(values) < 2:
        return m, 0.0
    return m, 1.96 * statistics.stdev(values) / sqrt(len(values))


def fmt(values, digits=2):
    m, ci = mean_ci(values)
    return f"{m:.{digits}f} ± {ci:.{digits}f}"


def write_csv(name, rows):
    path = os.path.join(OUT, name)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"  wrote {path} ({len(rows)} rows)")


def md_table(headers, rows):
    lines = ["| " + " | ".join(headers) + " |",
             "|" + "|".join("---" for _ in headers) + "|"]
    lines += ["| " + " | ".join(str(x) for x in r) + " |" for r in rows]
    return "\n".join(lines)


# ------------------------------------------------------ E1: static compare
def experiment_static(sizes, densities, seeds):
    rows = []
    for size in sizes:
        for density in densities:
            for seed in seeds:
                grid, s, g = generate_map(size, density, seed)
                results = {name: fn(grid, s, g) for name, fn in STATIC_ALGORITHMS.items()}
                optimal = results["Dijkstra"].cost
                for name, r in results.items():
                    rows.append({
                        "size": size, "density": density, "seed": seed, "algorithm": name,
                        "found": r.found, "cost": round(r.cost, 4),
                        "optimal_cost": round(optimal, 4),
                        "cost_ratio": round(r.cost / optimal, 6),
                        "optimal": isclose(r.cost, optimal),
                        "steps": r.steps, "nodes_expanded": r.nodes_expanded,
                        "max_frontier": r.max_frontier, "runtime_ms": round(r.runtime_ms, 4),
                        "threat_cells": threat_exposure(grid, r.path),
                    })
    return rows


def summarize_static(rows, sizes):
    out = ["## E1 — A* vs. baselines on random terrain\n"]
    n_maps = len({(r["size"], r["density"], r["seed"]) for r in rows})
    out.append(f"{n_maps} maps ({len(sizes)} sizes × densities × seeds). "
               "Cost ratio = path cost / optimal cost (1.00 = optimal). "
               "Values are mean ± 95% CI.\n")
    headers = ["Algorithm", "% optimal", "Cost ratio", "Worst ratio", "Nodes expanded",
               "Max frontier", "Runtime (ms)", "Threat cells on path"]
    table = []
    for name in STATIC_ALGORITHMS:
        sub = [r for r in rows if r["algorithm"] == name]
        table.append([
            name,
            f"{100 * sum(r['optimal'] for r in sub) / len(sub):.1f}%",
            fmt(r["cost_ratio"] for r in sub),
            f"{max(r['cost_ratio'] for r in sub):.2f}",
            fmt((r["nodes_expanded"] for r in sub), 0),
            fmt((r["max_frontier"] for r in sub), 0),
            fmt((r["runtime_ms"] for r in sub), 2),
            fmt(r["threat_cells"] for r in sub),
        ])
    out.append(md_table(headers, table))

    out.append("\n### Nodes expanded by map size (mean)\n")
    headers = ["Algorithm"] + [f"{s}×{s}" for s in sizes]
    table = []
    for name in STATIC_ALGORITHMS:
        table.append([name] + [
            f"{statistics.fmean(r['nodes_expanded'] for r in rows if r['algorithm'] == name and r['size'] == s):.0f}"
            for s in sizes])
    out.append(md_table(headers, table))

    out.append("\n### A* nodes expanded as a fraction of Dijkstra's (same map)\n")
    headers = ["Size", "A* / Dijkstra", "Weighted A* / Dijkstra"]
    table = []
    for s in sizes:
        def ratio(alg):
            vals = []
            keys = {(r["density"], r["seed"]) for r in rows if r["size"] == s}
            for key in keys:
                pair = {r["algorithm"]: r for r in rows
                        if r["size"] == s and (r["density"], r["seed"]) == key}
                vals.append(pair[alg]["nodes_expanded"] / pair["Dijkstra"]["nodes_expanded"])
            return fmt(vals)
        table.append([f"{s}×{s}", ratio("A*"), ratio("Weighted A* (w=2)")])
    out.append(md_table(headers, table))
    return "\n".join(out)


# --------------------------------------------------- E2: heuristic ablation
def experiment_heuristics(size, density, seeds):
    rows = []
    configs = [(False, h) for h in ("zero", "euclidean", "manhattan")] + \
              [(True, h) for h in ("zero", "euclidean", "octile", "manhattan")]
    for seed in seeds:
        maps = {d: generate_map(size, density, seed, diagonal=d) for d in (False, True)}
        optimal = {d: dijkstra(*maps[d], record=False).cost for d in maps}
        for diagonal, h in configs:
            grid, s, g = maps[diagonal]
            r = astar(grid, s, g, heuristic=h, record=False)
            rows.append({
                "movement": "8-connected" if diagonal else "4-connected",
                "heuristic": h, "seed": seed, "cost": round(r.cost, 4),
                "optimal_cost": round(optimal[diagonal], 4),
                "cost_ratio": round(r.cost / optimal[diagonal], 6),
                "optimal": isclose(r.cost, optimal[diagonal]),
                "nodes_expanded": r.nodes_expanded, "runtime_ms": round(r.runtime_ms, 4),
            })
    return rows


def summarize_heuristics(rows, size):
    out = [f"## E2 — Heuristic ablation ({size}×{size} maps)\n",
           "Admissible = never overestimates the true remaining cost "
           "(checked exhaustively in tests/test_pathfinding.py).\n"]
    admissible = {("4-connected", "zero"): "yes", ("4-connected", "euclidean"): "yes",
                  ("4-connected", "manhattan"): "yes", ("8-connected", "zero"): "yes",
                  ("8-connected", "euclidean"): "yes", ("8-connected", "octile"): "yes",
                  ("8-connected", "manhattan"): "**no**"}
    headers = ["Movement", "Heuristic", "Admissible", "% optimal", "Cost ratio",
               "Worst ratio", "Nodes expanded"]
    table = []
    for (mv, h), adm in admissible.items():
        sub = [r for r in rows if r["movement"] == mv and r["heuristic"] == h]
        table.append([mv, h, adm, f"{100 * sum(r['optimal'] for r in sub) / len(sub):.1f}%",
                      fmt((r["cost_ratio"] for r in sub), 3),
                      f"{max(r['cost_ratio'] for r in sub):.3f}",
                      fmt((r["nodes_expanded"] for r in sub), 0)])
    out.append(md_table(headers, table))
    return "\n".join(out)


# ------------------------------------------------- E3: dynamic replanning
def hazard_events(grid, path):
    """Two intelligence reports placed on the unit's original route:
    1/3 of the way along, a 3x3 area becomes impassable (IED / destroyed bridge);
    2/3 of the way along, a 5x5 area comes under enemy observation (threat)."""
    n = len(path)
    goal = path[-1]
    events = []
    for frac, radius, cost, label in ((1 / 3, 1, None, "blocked"), (2 / 3, 2, 15, "threat")):
        t = int(n * frac)
        centre_index = min(n - 2, t + 3)
        if centre_index <= t:
            continue
        cr, cc = path[centre_index]
        cells = [(r, c) for r in range(cr - radius, cr + radius + 1)
                 for c in range(cc - radius, cc + radius + 1)
                 if grid.in_bounds((r, c)) and (r, c) != goal]
        events.append(HazardEvent(t, cells, cost, label))
    return events


def experiment_replanning(size, density, seeds):
    rows = []
    for seed in seeds:
        grid, s, g = generate_map(size, density, seed)
        initial = astar(grid, s, g, record=False)
        events = hazard_events(grid, initial.path)

        # Hindsight benchmark: the best route if all reports were known at t=0.
        final_map = grid.copy()
        for e in events:
            for cell in e.cells:
                if cell != s:
                    final_map.set_cost(cell, e.cost)
        hindsight = astar(final_map, s, g, record=False)

        for label, replan, planner in (
                ("A* + replanning", True, astar),
                ("A* (no replanning)", False, astar),
                ("Greedy + replanning", True, greedy_best_first)):
            m = run_mission(grid, s, g, events, replan=replan, planner=planner)
            rows.append({
                "seed": seed, "strategy": label, "success": m.success,
                "cost": round(m.cost, 4) if m.success else "",
                "hindsight_cost": round(hindsight.cost, 4) if hindsight.found else "",
                "regret_ratio": round(m.cost / hindsight.cost, 6)
                if (m.success and hindsight.found) else "",
                "replans": m.replans, "nodes_expanded": m.nodes_expanded,
                "threat_cells": sum(1 for c in m.traveled[1:] if final_map.cost(c) == 15),
                "failure_reason": m.failure_reason,
            })
    return rows


def summarize_replanning(rows, size):
    out = [f"## E3 — Dynamic hazards ({size}×{size} maps, "
           f"{len({r['seed'] for r in rows})} missions)\n",
           "Each mission gets two reports on its original route: a blocked 3×3 area at 1/3 "
           "of the way, and a 5×5 threat area at 2/3. Regret ratio = cost paid / best cost "
           "possible had both reports been known at the start (successful missions only).\n"]
    headers = ["Strategy", "Mission success", "Regret ratio", "Replans",
               "Total nodes expanded", "Threat cells entered"]
    table = []
    for strat in dict.fromkeys(r["strategy"] for r in rows):
        sub = [r for r in rows if r["strategy"] == strat]
        ok = [r for r in sub if r["success"] and r["regret_ratio"] != ""]
        table.append([strat, f"{100 * sum(r['success'] for r in sub) / len(sub):.1f}%",
                      fmt(r["regret_ratio"] for r in ok) if ok else "—",
                      fmt(r["replans"] for r in sub),
                      fmt((r["nodes_expanded"] for r in sub), 0),
                      fmt(r["threat_cells"] for r in ok) if ok else "—"])
    out.append(md_table(headers, table))
    return "\n".join(out)


# ------------------------------------- E4: heuristic informedness vs. roads
def experiment_cost_spread(size, density, seeds):
    """Why A* only beats Dijkstra modestly on E1 maps: the heuristic must be
    scaled by the CHEAPEST terrain (road = 1) to stay admissible, but most
    cells cost 2+, so h badly underestimates. Removing roads raises min_cost
    to 2 and makes h twice as informative."""
    rows = []
    for seed in seeds:
        grid, s, g = generate_map(size, density, seed)
        no_road = grid.copy()
        for r in range(no_road.height):
            for c in range(no_road.width):
                if no_road.costs[r][c] == 1:
                    no_road.costs[r][c] = 2
        for variant, m in (("with roads (min cost 1)", grid), ("no roads (min cost 2)", no_road)):
            a = astar(m, s, g, record=False)
            d = dijkstra(m, s, g, record=False)
            rows.append({"variant": variant, "seed": seed,
                         "astar_expanded": a.nodes_expanded, "dijkstra_expanded": d.nodes_expanded,
                         "ratio": round(a.nodes_expanded / d.nodes_expanded, 6),
                         "h_start_over_optimal": round(
                             m.min_cost * (abs(s[0] - g[0]) + abs(s[1] - g[1])) / d.cost, 6)})
    return rows


def summarize_cost_spread(rows, size):
    out = [f"## E4 — Heuristic informedness vs. terrain-cost spread ({size}×{size})\n",
           "Same maps, with roads converted to open ground. h(start)/C* is how much of the "
           "true cost the heuristic 'sees' at the start (1.0 = perfect).\n"]
    table = []
    for v in dict.fromkeys(r["variant"] for r in rows):
        sub = [r for r in rows if r["variant"] == v]
        table.append([v, fmt(r["h_start_over_optimal"] for r in sub),
                      fmt((r["astar_expanded"] for r in sub), 0),
                      fmt((r["dijkstra_expanded"] for r in sub), 0),
                      fmt(r["ratio"] for r in sub)])
    out.append(md_table(["Map variant", "h(start) / C*", "A* expanded", "Dijkstra expanded",
                         "A* / Dijkstra"], table))
    return "\n".join(out)


# --------------------------------------------------- hand-built scenarios
def experiment_scenarios():
    rows = []
    for name in SCENARIOS:
        grid, s, g = load_scenario(name)
        for alg, fn in STATIC_ALGORITHMS.items():
            r = fn(grid, s, g)
            rows.append({"scenario": name, "algorithm": alg, "cost": r.cost, "steps": r.steps,
                         "nodes_expanded": r.nodes_expanded,
                         "threat_cells": threat_exposure(grid, r.path)})
    grid, s, g = load_scenario("convoy_replanning")
    for replan in (True, False):
        m = run_mission(grid, s, g, mission_events(), replan=replan)
        rows.append({"scenario": "convoy_replanning",
                     "algorithm": "A* + replanning" if replan else "A* (no replanning)",
                     "cost": m.cost if m.success else f"FAILED ({m.failure_reason})",
                     "steps": len(m.traveled) - 1, "nodes_expanded": m.nodes_expanded,
                     "threat_cells": ""})
    return rows


def summarize_scenarios(rows):
    out = ["## Hand-built tactical scenarios\n"]
    out.append(md_table(["Scenario", "Algorithm", "Path cost", "Steps", "Nodes expanded",
                         "Threat cells"],
                        [[r["scenario"], r["algorithm"],
                          r["cost"] if isinstance(r["cost"], str) else f"{r['cost']:.0f}",
                          r["steps"], r["nodes_expanded"], r["threat_cells"]] for r in rows]))
    return "\n".join(out)


# --------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true", help="small run for a smoke test")
    args = ap.parse_args()

    if args.quick:
        sizes, densities, seeds, abl_seeds, dyn_seeds = [20, 40], [0.2], range(5), range(5), range(10)
    else:
        sizes, densities, seeds = [20, 40, 80], [0.1, 0.2, 0.3], range(50)
        abl_seeds, dyn_seeds = range(100), range(200)
    os.makedirs(OUT, exist_ok=True)

    print("E1: static comparison ...")
    e1 = experiment_static(sizes, densities, seeds)
    write_csv("e1_static.csv", e1)
    print("E2: heuristic ablation ...")
    e2 = experiment_heuristics(40, 0.2, abl_seeds)
    write_csv("e2_heuristics.csv", e2)
    print("E3: dynamic replanning ...")
    e3 = experiment_replanning(40, 0.15, dyn_seeds)
    write_csv("e3_replanning.csv", e3)
    print("E4: cost spread ...")
    e4 = experiment_cost_spread(40, 0.2, abl_seeds)
    write_csv("e4_cost_spread.csv", e4)
    print("Scenarios ...")
    sc = experiment_scenarios()
    write_csv("scenarios.csv", sc)

    summary = "\n\n".join([
        "# Experiment results\n\nGenerated by `python3 experiments.py`"
        + (" --quick" if args.quick else "") + ". Do not edit by hand.\n"
        "Runtimes depend on the machine; every other number is deterministic.",
        summarize_static(e1, sizes),
        summarize_heuristics(e2, 40),
        summarize_replanning(e3, 40),
        summarize_cost_spread(e4, 40),
        summarize_scenarios(sc),
    ])
    path = os.path.join(OUT, "summary.md")
    with open(path, "w") as f:
        f.write(summary + "\n")
    print(f"  wrote {path}\n")
    print(summary)


if __name__ == "__main__":
    main()
