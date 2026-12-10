"""
Draw the report / slide figures from results/*.csv.

    python3 experiments.py          # produce the CSVs first
    python3 plot_results.py         # needs matplotlib (pip install -r requirements.txt)

Writes PNGs to results/figures/.
"""

import csv
import os
import statistics
from math import sqrt

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

from pathfinding import astar, bfs_fewest_steps, dijkstra, greedy_best_first, run_mission  # noqa: E402
from pathfinding.scenarios import SCENARIOS, load_scenario, mission_events  # noqa: E402

ROOT = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(ROOT, "results")
FIG = os.path.join(RES, "figures")

# Fixed categorical order: an algorithm keeps its colour in every figure.
COLORS = {
    "A*": "#257de0",
    "Dijkstra": "#f47230",
    "Greedy Best-First": "#00b894",
    "BFS (fewest steps)": "#f2a600",
    "Weighted A* (w=2)": "#ee7fac",
}
TEXT, MUTED, GRID = "#191919", "#666666", "#e6e6e6"

# Terrain colours (semantic, muted so paths stand out). Order = cost codes below.
TERRAIN_COLORS = ["#3a3a3a", "#c8c8c8", "#f4f1e8", "#bcd9a9", "#cdb393", "#f2b8b5"]
TERRAIN_LABELS = ["impassable", "road (1)", "open (2)", "forest (4)", "mud (6)", "threat (15)"]
COST_CODE = {None: 0, 1: 1, 2: 2, 4: 3, 6: 4, 15: 5}

plt.rcParams.update({
    "font.size": 10, "axes.edgecolor": MUTED, "axes.labelcolor": TEXT,
    "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False,
    "axes.spines.right": False, "axes.titleweight": "bold", "axes.titlesize": 11,
    "figure.dpi": 150, "savefig.bbox": "tight",
})


def read(name):
    with open(os.path.join(RES, name)) as f:
        return list(csv.DictReader(f))


def mean_ci(vals):
    vals = [float(v) for v in vals]
    m = statistics.fmean(vals)
    return m, (1.96 * statistics.stdev(vals) / sqrt(len(vals)) if len(vals) > 1 else 0)


def save(fig, name):
    path = os.path.join(FIG, name)
    fig.savefig(path)
    plt.close(fig)
    print("  wrote", path)


def style(ax):
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


# ------------------------------------------------------------------ E1
def fig_cost_ratio(e1):
    algs = list(COLORS)
    stats = [mean_ci(r["cost_ratio"] for r in e1 if r["algorithm"] == a) for a in algs]
    fig, ax = plt.subplots(figsize=(6.5, 3.2))
    y = range(len(algs))
    ax.barh(y, [m for m, _ in stats], xerr=[c for _, c in stats], height=0.6,
            color=[COLORS[a] for a in algs], error_kw={"ecolor": TEXT, "capsize": 3, "lw": 1})
    for i, (m, _) in enumerate(stats):
        ax.text(m + 0.03, i, f"{m:.2f}×", va="center", color=TEXT)
    ax.set_yticks(list(y), algs)
    ax.invert_yaxis()
    ax.axvline(1, color=MUTED, lw=1, ls="--")
    ax.set_xlim(0.9, max(m for m, _ in stats) + 0.3)
    ax.set_xlabel("Path cost ÷ optimal cost (lower is better, 1.0 = optimal)")
    ax.set_title(f"Route quality on {len(e1) // len(algs)} random terrain maps")
    ax.grid(axis="x", color=GRID)
    ax.set_axisbelow(True)
    save(fig, "fig1_cost_ratio.png")


def fig_nodes_vs_size(e1):
    sizes = sorted({int(r["size"]) for r in e1})
    fig, ax = plt.subplots(figsize=(6.5, 3.6))
    for a, col in COLORS.items():
        ys = [statistics.fmean(int(r["nodes_expanded"]) for r in e1
                               if r["algorithm"] == a and int(r["size"]) == s) for s in sizes]
        ax.plot(sizes, ys, color=col, lw=2, marker="o", ms=6, label=a)
        ax.annotate(a, (sizes[-1], ys[-1]), xytext=(6, 0), textcoords="offset points",
                    va="center", color=TEXT, fontsize=8)
    ax.set_xticks(sizes, [f"{s}×{s}" for s in sizes])
    ax.set_xlim(sizes[0] - 5, sizes[-1] * 1.45)
    ax.set_xlabel("Map size (cells)")
    ax.set_ylabel("Nodes expanded (mean)")
    ax.set_title("Search effort grows with map area")
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    style(ax)
    save(fig, "fig2_nodes_vs_size.png")


def fig_tradeoff(e1):
    fig, ax = plt.subplots(figsize=(6.5, 4))
    offsets = {"A*": (0, -16), "Dijkstra": (8, 6), "BFS (fewest steps)": (8, 0),
               "Greedy Best-First": (8, 0), "Weighted A* (w=2)": (-10, 12)}
    for a, col in COLORS.items():
        sub = [r for r in e1 if r["algorithm"] == a]
        x, _ = mean_ci(r["nodes_expanded"] for r in sub)
        y, _ = mean_ci(r["cost_ratio"] for r in sub)
        ax.scatter([x], [y], s=110, color=col, edgecolor="white", linewidth=2, zorder=3)
        ax.annotate(a, (x, y), xytext=offsets[a], textcoords="offset points",
                    va="center", ha={"A*": "center", "Weighted A* (w=2)": "right"}.get(a, "left"), color=TEXT, fontsize=9)
    ax.set_xlabel("Nodes expanded (mean) — computational effort")
    ax.set_ylabel("Path cost ÷ optimal (mean)")
    ax.set_title("Effort vs. route quality: bottom-left is best")
    ax.set_xlim(0, 2600)
    ax.set_ylim(0.9, 1.95)
    style(ax)
    ax.grid(axis="x", color=GRID)
    save(fig, "fig3_tradeoff.png")


# ------------------------------------------------------------------ E2
def fig_heuristics(e2):
    configs = [("4-connected", "zero"), ("4-connected", "euclidean"), ("4-connected", "manhattan"),
               ("8-connected", "zero"), ("8-connected", "euclidean"), ("8-connected", "octile"),
               ("8-connected", "manhattan")]
    labels = [f"{h}\n({mv[0]}-conn)" for mv, h in configs]
    stats = [mean_ci(r["nodes_expanded"] for r in e2 if (r["movement"], r["heuristic"]) == c)
             for c in configs]
    opt = [100 * sum(r["optimal"] == "True" for r in e2 if (r["movement"], r["heuristic"]) == c)
           / sum(1 for r in e2 if (r["movement"], r["heuristic"]) == c) for c in configs]
    fig, ax = plt.subplots(figsize=(7.5, 3.4))
    cols = ["#257de0" if c != ("8-connected", "manhattan") else "#ec4647" for c in configs]
    ax.bar(range(len(configs)), [m for m, _ in stats], yerr=[c for _, c in stats], width=0.6,
           color=cols, error_kw={"ecolor": TEXT, "capsize": 3, "lw": 1})
    for i, ((m, _), o) in enumerate(zip(stats, opt)):
        ax.text(i, m + 40, f"{o:.0f}% opt.", ha="center", fontsize=8, color=TEXT)
    ax.set_xticks(range(len(configs)), labels, fontsize=8)
    ax.set_ylabel("Nodes expanded (mean)")
    ax.set_ylim(0, max(m for m, _ in stats) * 1.18)
    ax.set_title("Stronger admissible heuristic → fewer expansions; "
                 "inadmissible one loses optimality")
    ax.legend(handles=[Patch(color="#257de0", label="admissible"),
                       Patch(color="#ec4647", label="NOT admissible (overestimates)")],
              frameon=False, fontsize=8, loc="upper right")
    style(ax)
    save(fig, "fig4_heuristics.png")


# ------------------------------------------------------------------ E3
def fig_replanning(e3):
    strategies = list(dict.fromkeys(r["strategy"] for r in e3))
    fig, axes = plt.subplots(1, 2, figsize=(8, 3.2))
    succ = [100 * sum(r["success"] == "True" for r in e3 if r["strategy"] == s)
            / sum(1 for r in e3 if r["strategy"] == s) for s in strategies]
    cols = ["#257de0", "#666666", "#00b894"]
    axes[0].bar(range(len(strategies)), succ, color=cols, width=0.6)
    for i, v in enumerate(succ):
        axes[0].text(i, v + 2, f"{v:.0f}%", ha="center", color=TEXT)
    axes[0].set_ylim(0, 115)
    axes[0].set_ylabel("Missions reaching the goal (%)")
    axes[0].set_title("Mission success")
    regrets = []
    for s in strategies:
        vals = [r["regret_ratio"] for r in e3 if r["strategy"] == s and r["regret_ratio"]]
        regrets.append(mean_ci(vals) if vals else (0, 0))
    axes[1].bar(range(len(strategies)), [m for m, _ in regrets], yerr=[c for _, c in regrets],
                color=cols, width=0.6, error_kw={"ecolor": TEXT, "capsize": 3, "lw": 1})
    for i, (m, _) in enumerate(regrets):
        axes[1].text(i, m + 0.06 if m else 0.05, f"{m:.2f}×" if m else "n/a (failed)",
                     ha="center", color=TEXT, fontsize=9)
    axes[1].axhline(1, color=MUTED, lw=1, ls="--")
    axes[1].set_ylabel("Cost ÷ hindsight-optimal")
    axes[1].set_title("Cost of completed missions")
    for ax in axes:
        ax.set_xticks(range(len(strategies)), [s.replace(" (", "\n(").replace(" +", "\n+")
                                               for s in strategies], fontsize=8)
        style(ax)
    fig.suptitle(f"Dynamic hazards: {len(e3) // len(strategies)} missions on 40×40 maps",
                 fontweight="bold", y=1.04)
    save(fig, "fig5_replanning.png")


# ------------------------------------------------------------------ E4
def fig_cost_spread(e4):
    variants = list(dict.fromkeys(r["variant"] for r in e4))
    fig, ax = plt.subplots(figsize=(6.5, 3.2))
    w = 0.36
    for j, (key, a) in enumerate((("astar_expanded", "A*"), ("dijkstra_expanded", "Dijkstra"))):
        stats = [mean_ci(r[key] for r in e4 if r["variant"] == v) for v in variants]
        xs = [i + (j - 0.5) * (w + 0.02) for i in range(len(variants))]
        ax.bar(xs, [m for m, _ in stats], yerr=[c for _, c in stats], width=w,
               color=COLORS[a], label=a, error_kw={"ecolor": TEXT, "capsize": 3, "lw": 1})
        for x, (m, _) in zip(xs, stats):
            ax.text(x, m + 40, f"{m:.0f}", ha="center", fontsize=8, color=TEXT)
    ax.set_xticks(range(len(variants)), variants)
    ax.set_ylabel("Nodes expanded (mean)")
    ax.set_title("A*'s advantage depends on how informative h is")
    ax.legend(frameon=False)
    style(ax)
    save(fig, "fig6_cost_spread.png")


# ------------------------------------------------------------- map figures
def draw_terrain(ax, grid, start, goal):
    data = [[COST_CODE.get(c, 2) for c in row] for row in grid.costs]
    ax.imshow(data, cmap=ListedColormap(TERRAIN_COLORS), vmin=0, vmax=5, interpolation="nearest")
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.text(start[1], start[0], "S", ha="center", va="center", fontweight="bold", color=TEXT)
    ax.text(goal[1], goal[0], "G", ha="center", va="center", fontweight="bold", color=TEXT)


def draw_path(ax, path, color, ls="-", lw=2.5, offset=0.0, label=None):
    if path:
        ax.plot([c + offset for _, c in path], [r + offset for r, _ in path],
                color=color, lw=lw, ls=ls, label=label, solid_capstyle="round")


def terrain_legend(fig):
    fig.legend(handles=[Patch(facecolor=c, edgecolor="#999999", label=l)
                        for c, l in zip(TERRAIN_COLORS, TERRAIN_LABELS)],
               loc="lower center", ncol=6, frameon=False, fontsize=8, bbox_to_anchor=(0.5, -0.04))


def fig_scenarios():
    for name, spec in SCENARIOS.items():
        grid, s, t = load_scenario(name)
        results = [(astar(grid, s, t), "A*", "-", -0.12),
                   (greedy_best_first(grid, s, t), "Greedy Best-First", "--", 0.0),
                   (bfs_fewest_steps(grid, s, t), "BFS (fewest steps)", ":", 0.12)]
        fig, ax = plt.subplots(figsize=(8, 8 * grid.height / grid.width + 0.8))
        draw_terrain(ax, grid, s, t)
        for r, label, ls, off in results:
            draw_path(ax, r.path, COLORS[label], ls, offset=off,
                      label=f"{label}: cost {r.cost:.0f}, {r.steps} steps")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.02), ncol=3, frameon=False,
                  fontsize=8)
        ax.set_title(spec["title"] + " — " + spec["description"], fontsize=9)
        save(fig, f"map_{name}.png")


def fig_expansion():
    grid, s, t = load_scenario("valley_ambush")
    runs = [astar(grid, s, t), dijkstra(grid, s, t), greedy_best_first(grid, s, t)]
    labels = ["A*", "Dijkstra", "Greedy Best-First"]
    fig, axes = plt.subplots(3, 1, figsize=(7.5, 7.2))
    for ax, r, label in zip(axes, runs, labels):
        draw_terrain(ax, grid, s, t)
        er = [c[0] for c in r.expansion_order]
        ec = [c[1] for c in r.expansion_order]
        ax.scatter(ec, er, s=22, marker="s", color=COLORS[label], alpha=0.35, linewidths=0)
        draw_path(ax, r.path, TEXT, lw=2)
        ax.set_title(f"{label}: expanded {r.nodes_expanded} cells, path cost {r.cost:.0f}",
                     fontsize=10)
    terrain_legend(fig)
    fig.suptitle("Valley ambush — cells explored (shaded) and route chosen (black)",
                 fontweight="bold")
    save(fig, "expansion_valley_ambush.png")


def fig_mission():
    grid, s, t = load_scenario("convoy_replanning")
    m = run_mission(grid, s, t, mission_events(), replan=True)
    final = grid.copy()
    for e in mission_events():
        for cell in e.cells:
            final.set_cost(cell, e.cost)
    fig, ax = plt.subplots(figsize=(8, 3.4))
    draw_terrain(ax, final, s, t)
    draw_path(ax, m.traveled, "#257de0", lw=5, label=f"route driven: cost {m.cost:.0f}")
    plan_colors = ["#666666", "#f47230", "#6a4ce2"]
    for i, (time, cell, path) in enumerate(m.plans):
        draw_path(ax, path, plan_colors[i % 3], ls="--", lw=1.6,
                  label=f"plan at t={time}" + (" (initial)" if i == 0 else " (replan)"))
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.02), ncol=4, frameon=False, fontsize=8)
    ax.set_title("Convoy replanning — IED report at t=6, observation post at t=14", fontsize=10)
    save(fig, "mission_convoy_replanning.png")


def main():
    os.makedirs(FIG, exist_ok=True)
    e1, e2, e3, e4 = (read(f) for f in ("e1_static.csv", "e2_heuristics.csv",
                                         "e3_replanning.csv", "e4_cost_spread.csv"))
    fig_cost_ratio(e1)
    fig_nodes_vs_size(e1)
    fig_tradeoff(e1)
    fig_heuristics(e2)
    fig_replanning(e3)
    fig_cost_spread(e4)
    fig_scenarios()
    fig_expansion()
    fig_mission()


if __name__ == "__main__":
    main()
