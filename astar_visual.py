"""
A* Pathfinding - Weighted Graph Proof of Concept (with visualization)
--------------------------------------------------------------------
Based on astar_tests.py from the team repo.

Run:
    python astar_visual.py

The program includes:
    1. A* implementation using a priority queue.
    2. Three weighted-graph test cases.
    3. A test for an unreachable goal.
    4. A test that forces A* to reopen a node (inconsistent heuristic).
    5. Grid mazes comparing A* (Manhattan heuristic) with Dijkstra.
    6. Expected-result checks.

Graph representation:
    graph = {
        "A": {"B": 2, "D": 4},
        "B": {"C": 1},
        ...
    }

Each edge weight is the cost of moving from one node to another.
This implementation supports directed graphs. For an undirected graph,
add the reverse edge explicitly.
"""

import heapq
from itertools import count
from math import inf

import matplotlib.pyplot as plt
import networkx as nx
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.widgets import Button
from matplotlib.colors import ListedColormap


def _snapshot(current, updated, open_set, g_score, came_from, explored,
              path=None, done=False):
    """
    Copy A*'s state at one moment, so the animation can replay it later.
    Copies matter: the real dictionaries keep changing as the search runs.
    """
    # Only queue entries that still match the best known g are "live";
    # older, more expensive entries will be skipped when popped.
    frontier = sorted(
        (f, g, node) for f, _, g, node in open_set if g == g_score.get(node)
    )
    return {
        "current": current,
        "updated": list(updated),
        "frontier": frontier,
        "g_score": dict(g_score),
        "came_from": dict(came_from),
        "explored": list(explored),
        "path": path,
        "done": done,
    }


def astar(graph, start, goal, heuristic, trace=None):
    """
    Find a minimum-cost path from start to goal using A*.

    Args:
        graph: Adjacency dictionary. Each node maps to {neighbor: edge_cost}.
        start: Starting node.
        goal: Destination node.
        heuristic: Dictionary mapping nodes to estimated remaining costs.
        trace: Optional list. If given, one snapshot of the search state
               is appended after every expansion (used for animation).

    Returns:
        (path, total_cost, explored)
        explored is the list of nodes in the order A* expanded them.
        If no path exists, returns (None, inf, explored).

    Optimality:
        With nonnegative edge costs and an admissible heuristic
        (which estimates remaining cost without overestimating), this
        implementation returns an optimal path. It reopens nodes when
        a cheaper route is found, so the heuristic need not be consistent.
    """

    # Tie-breaker prevents Python from comparing node objects when
    # two entries have the same priority.
    counter = count()

    # Priority queue entries: (f_score, tie_breaker, g_score, node)
    open_set = [
        (heuristic.get(start, 0), next(counter), 0, start)
    ]

    # Cheapest known cost from start to each node.
    g_score = {start: 0}

    # Previous node on the cheapest known route.
    came_from = {}

    # NEW: order in which nodes were expanded (for visualization).
    explored = []

    while open_set:
        _, _, queued_g, current = heapq.heappop(open_set)

        # Skip queue entries that are no longer the best known route.
        if queued_g != g_score.get(current):
            continue

        # NEW: record that A* is expanding this node now.
        explored.append(current)

        # Reconstruct the path once the goal is reached.
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)

            path.reverse()

            if trace is not None:
                trace.append(_snapshot(goal, [], open_set, g_score,
                                       came_from, explored, path, done=True))
            return path, queued_g, explored

        # NEW: neighbors whose best known route improved this step.
        updated = []

        # Explore each neighbor.
        for neighbor, edge_cost in graph.get(current, {}).items():
            if edge_cost < 0:
                raise ValueError("A* requires nonnegative edge costs.")

            tentative_g = queued_g + edge_cost

            if tentative_g < g_score.get(neighbor, inf):
                g_score[neighbor] = tentative_g
                came_from[neighbor] = current

                f_score = tentative_g + heuristic.get(neighbor, 0)

                heapq.heappush(
                    open_set,
                    (f_score, next(counter), tentative_g, neighbor)
                )
                updated.append(neighbor)

        if trace is not None:
            trace.append(_snapshot(current, updated, open_set, g_score,
                                   came_from, explored))

    # The goal cannot be reached from the start.
    if trace is not None:
        trace.append(_snapshot(None, [], open_set, g_score,
                               came_from, explored, None, done=True))
    return None, inf, explored


def layered_positions(graph, start):
    """
    Place nodes in columns by how many hops they are from start.
    Start is in the leftmost column; unreachable nodes go in a final column.
    """
    depth = {start: 0}
    queue = [start]
    for node in queue:                       # simple breadth-first search
        for neighbor in graph.get(node, {}):
            if neighbor not in depth:
                depth[neighbor] = depth[node] + 1
                queue.append(neighbor)

    last = max(depth.values()) + 1
    columns = {}
    for node in graph:
        columns.setdefault(depth.get(node, last), []).append(node)

    pos = {}
    for col, nodes in columns.items():
        for row, node in enumerate(nodes):
            # Center each column vertically.
            pos[node] = (col, (len(nodes) - 1) / 2 - row)
    return pos


def build_digraph(graph):
    """Turn the adjacency dictionary into a networkx directed graph."""
    G = nx.DiGraph()
    G.add_nodes_from(graph)
    for node, neighbors in graph.items():
        for neighbor, edge_cost in neighbors.items():
            G.add_edge(node, neighbor, weight=edge_cost)
    return G


def draw_result(ax, title, graph, heuristic, start, goal, path, cost, explored):
    """
    Draw one test graph on the given matplotlib axes.

    Colors:
        orange  - nodes on the final path
        blue    - nodes A* explored but did not use in the path
        gray    - nodes A* never explored
        orange arrows - edges on the final path
    """
    G = build_digraph(graph)
    pos = layered_positions(graph, start)

    path_nodes = set(path or [])
    path_edges = set(zip(path, path[1:])) if path else set()

    node_colors = []
    for node in G.nodes:
        if node in path_nodes:
            node_colors.append("#f4a259")    # orange: on the path
        elif node in explored:
            node_colors.append("#7fb7e8")    # blue: explored only
        else:
            node_colors.append("#d9d9d9")    # gray: never explored

    edge_colors = ["#e07a1f" if e in path_edges else "#999999" for e in G.edges]
    edge_widths = [3.0 if e in path_edges else 1.2 for e in G.edges]

    nx.draw_networkx_nodes(G, pos, ax=ax, node_color=node_colors,
                           node_size=900, edgecolors="black")
    nx.draw_networkx_edges(G, pos, ax=ax, edge_color=edge_colors,
                           width=edge_widths, arrows=True, arrowsize=18,
                           node_size=900, connectionstyle="arc3,rad=0.08")

    # Node label: name, plus the heuristic guess h underneath.
    labels = {n: f"{n}\nh={heuristic.get(n, 0)}" for n in G.nodes}
    nx.draw_networkx_labels(G, pos, labels=labels, ax=ax, font_size=9)

    # Edge labels: the cost of each road.
    edge_labels = {(u, v): d["weight"] for u, v, d in G.edges(data=True)}
    nx.draw_networkx_edge_labels(G, pos, edge_labels=edge_labels, ax=ax,
                                 font_size=9, label_pos=0.5)

    # Small number above each explored node: the order A* expanded it in.
    # Offset is in screen points, so it sits just above the circle
    # no matter how the panel is scaled.
    # A reopened node is expanded more than once, so gather all of its
    # step numbers into one label (e.g. "#2,#4") instead of overlapping.
    steps_by_node = {}
    for step, node in enumerate(explored, start=1):
        steps_by_node.setdefault(node, []).append(f"#{step}")
    for node, steps in steps_by_node.items():
        ax.annotate(",".join(steps), xy=pos[node], xytext=(0, 22),
                    textcoords="offset points", ha="center", fontsize=9,
                    color="#1f4e79", fontweight="bold")

    if path:
        subtitle = f"path {' → '.join(path)}, cost {cost}"
    else:
        subtitle = "no path (goal unreachable)"
    ax.set_title(f"{title}\n{subtitle}", fontsize=10)
    ax.margins(0.2)
    ax.axis("off")


def animate_search(name, graph, heuristic, start, goal,
                   filename=None, seconds_per_step=1.5):
    """
    Replay A* one expansion at a time.

    Left panel - the graph:
        red     - node being expanded this step
        blue    - already expanded (closed)
        yellow  - waiting in the priority queue (frontier)
        gray    - not discovered yet
        orange  - final path (last frame only)
        dark blue arrows - best known route to each discovered node
        g=...   - cheapest known cost from start (shown under the node)

    Right panel - the priority queue, sorted so the next node to be
    expanded is on top.

    The window opens paused on step 1. Use the buttons (Restart, Prev,
    Play/Pause, Next) or the keys (left, right, space) to move through it.
    If filename is given, an auto-playing GIF is also saved.
    """
    trace = []
    astar(graph, start, goal, heuristic, trace=trace)

    G = build_digraph(graph)
    pos = layered_positions(graph, start)
    edge_labels = {(u, v): d["weight"] for u, v, d in G.edges(data=True)}
    node_labels = {n: f"{n}\nh={heuristic.get(n, 0)}" for n in G.nodes}

    def draw_frame(i, ax_graph, ax_text):
        """Draw saved step i onto the given pair of axes."""
        snap = trace[i]
        ax_graph.clear()
        ax_text.clear()

        frontier_nodes = {node for _, _, node in snap["frontier"]}
        path = snap["path"] or []
        path_nodes = set(path)
        path_edges = set(zip(path, path[1:]))
        # came_from stores child -> parent; arrows go parent -> child.
        tree_edges = {(parent, child)
                      for child, parent in snap["came_from"].items()}

        node_colors = []
        for n in G.nodes:
            if n in path_nodes:
                node_colors.append("#f4a259")    # orange: final path
            elif n == snap["current"]:
                node_colors.append("#e15759")    # red: expanding now
            elif n in snap["explored"]:
                node_colors.append("#7fb7e8")    # blue: closed
            elif n in frontier_nodes:
                node_colors.append("#f6d55c")    # yellow: in the queue
            else:
                node_colors.append("#d9d9d9")    # gray: undiscovered

        edge_colors, edge_widths = [], []
        for e in G.edges:
            if e in path_edges:
                edge_colors.append("#e07a1f")
                edge_widths.append(3.5)
            elif e in tree_edges:
                edge_colors.append("#1f4e79")
                edge_widths.append(2.2)
            else:
                edge_colors.append("#bbbbbb")
                edge_widths.append(1.0)

        nx.draw_networkx_nodes(G, pos, ax=ax_graph, node_color=node_colors,
                               node_size=1100, edgecolors="black")
        nx.draw_networkx_edges(G, pos, ax=ax_graph, edge_color=edge_colors,
                               width=edge_widths, arrows=True, arrowsize=18,
                               node_size=1100,
                               connectionstyle="arc3,rad=0.08")
        nx.draw_networkx_labels(G, pos, labels=node_labels, ax=ax_graph,
                                font_size=9)
        nx.draw_networkx_edge_labels(G, pos, edge_labels=edge_labels,
                                     ax=ax_graph, font_size=9)

        # g value under every node A* has found a route to.
        for node, g in snap["g_score"].items():
            ax_graph.annotate(f"g={g}", xy=pos[node], xytext=(0, -28),
                              textcoords="offset points", ha="center",
                              fontsize=9, color="#1f4e79",
                              fontweight="bold",
                              bbox=dict(boxstyle="round,pad=0.15",
                                        fc="white", ec="none"))

        steps = len(trace)
        if snap["done"] and path:
            headline = (f"Goal reached: {' → '.join(path)}, "
                        f"cost {snap['g_score'][goal]}")
        elif snap["done"]:
            headline = "Queue is empty: goal unreachable"
        else:
            headline = f"Step {i + 1}/{steps}: expanding {snap['current']}"
        ax_graph.set_title(f"{name}\n{headline}", fontsize=11)
        ax_graph.margins(0.2)
        ax_graph.axis("off")

        # Right panel: the priority queue and a short log.
        lines = ["Priority queue (next on top)",
                 "",
                 " node    g    h    f",
                 " " + "-" * 19]
        for f, g, node in snap["frontier"]:
            h = heuristic.get(node, 0)
            lines.append(f" {node:>4} {g:>4} {h:>4} {f:>4}")
        if not snap["frontier"]:
            lines.append("   (empty)")
        lines += ["",
                  "f = g + h",
                  "",
                  "Improved this step:",
                  "  " + (", ".join(snap["updated"]) or "none"),
                  "",
                  "Expanded so far:",
                  "  " + " → ".join(snap["explored"])]
        ax_text.text(0.0, 1.0, "\n".join(lines), transform=ax_text.transAxes,
                     va="top", ha="left", family="monospace", fontsize=11)
        ax_text.axis("off")

    def new_figure():
        return plt.subplots(
            1, 2, figsize=(13, 6.5), gridspec_kw={"width_ratios": [2, 1]}
        )

    # ---------- 1. Save a GIF (its own figure, closed afterwards) ----------
    if filename:
        gif_fig, (gif_graph, gif_text) = new_figure()
        # Hold the last frame a bit longer so the answer is readable.
        frames = list(range(len(trace))) + [len(trace) - 1] * 2
        gif = FuncAnimation(gif_fig,
                            lambda i: draw_frame(i, gif_graph, gif_text),
                            frames=frames, interval=seconds_per_step * 1000)
        gif.save(filename, writer=PillowWriter(fps=1 / seconds_per_step))
        plt.close(gif_fig)

    # ---------- 2. Interactive window with step buttons ----------
    fig, (ax_graph, ax_text) = new_figure()
    fig.subplots_adjust(bottom=0.16)          # room for the buttons

    state = {"i": 0, "playing": False}        # current step, play mode

    def show(i):
        state["i"] = max(0, min(i, len(trace) - 1))   # stay in range
        draw_frame(state["i"], ax_graph, ax_text)
        fig.canvas.draw_idle()

    def set_playing(playing):
        state["playing"] = playing
        btn_play.label.set_text("|| Pause" if playing else "▶ Play")
        if playing:
            timer.start()
        else:
            timer.stop()
        fig.canvas.draw_idle()

    def on_prev(_event=None):
        set_playing(False)
        show(state["i"] - 1)

    def on_next(_event=None):
        set_playing(False)
        show(state["i"] + 1)

    def on_play(_event=None):
        # Pressing Play on the last step starts over from the beginning.
        if not state["playing"] and state["i"] == len(trace) - 1:
            show(0)
        set_playing(not state["playing"])

    def on_restart(_event=None):
        set_playing(False)
        show(0)

    def on_tick():
        # Called by the timer while playing; stops at the last step.
        if state["i"] >= len(trace) - 1:
            set_playing(False)
        else:
            show(state["i"] + 1)

    def on_key(event):
        if event.key == "right":
            on_next()
        elif event.key == "left":
            on_prev()
        elif event.key == " ":
            on_play()

    # Button positions: [left, bottom, width, height] as figure fractions.
    btn_restart = Button(fig.add_axes([0.20, 0.03, 0.12, 0.07]), "↺ Restart")
    btn_prev = Button(fig.add_axes([0.34, 0.03, 0.12, 0.07]), "◀ Prev")
    btn_play = Button(fig.add_axes([0.48, 0.03, 0.12, 0.07]), "▶ Play")
    btn_next = Button(fig.add_axes([0.62, 0.03, 0.12, 0.07]), "Next ▶")

    btn_restart.on_clicked(on_restart)
    btn_prev.on_clicked(on_prev)
    btn_play.on_clicked(on_play)
    btn_next.on_clicked(on_next)
    fig.canvas.mpl_connect("key_press_event", on_key)

    fig.text(0.5, 0.005, "Keys:  ← previous   → next   space play/pause",
             ha="center", fontsize=9, color="#555555")

    timer = fig.canvas.new_timer(interval=int(seconds_per_step * 1000))
    timer.add_callback(on_tick)

    show(0)   # start paused on step 1

    # The caller must keep this object, or Python deletes the buttons
    # and they stop responding.
    return {"figure": fig, "buttons": [btn_restart, btn_prev, btn_play,
                                       btn_next],
            "timer": timer, "show": show, "state": state}


# ======================================================================
# GRID MAZE: A* vs. Dijkstra
# ======================================================================

def grid_to_graph(grid):
    """
    Turn a maze drawn as strings into the same adjacency dictionary
    that astar() already uses.

        "#" = wall, "." = open cell, "S" = start, "G" = goal

    Each open cell becomes a node named (row, col). It connects to its
    open neighbors up, down, left and right, and each move costs 1.
    """
    rows, cols = len(grid), len(grid[0])
    graph, start, goal = {}, None, None

    for r in range(rows):
        for c in range(cols):
            cell = grid[r][c]
            if cell == "#":
                continue
            if cell == "S":
                start = (r, c)
            elif cell == "G":
                goal = (r, c)

            neighbors = {}
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nr, nc = r + dr, c + dc
                if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != "#":
                    neighbors[(nr, nc)] = 1
            graph[(r, c)] = neighbors

    return graph, start, goal


def manhattan_heuristic(graph, goal):
    """
    h(cell) = rows apart + columns apart from the goal.

    Admissible: each move covers at most one row or one column, so you
    can never reach the goal in fewer moves than this. Walls only make
    the real path longer. It is also consistent: one move (cost 1)
    changes h by at most 1.
    """
    return {node: abs(node[0] - goal[0]) + abs(node[1] - goal[1])
            for node in graph}


def draw_grid_search(ax, grid, path, explored, title):
    """
    Draw a maze search result.

        dark gray - wall          blue   - expanded cell
        white     - never touched orange - final path
        green     - start (S) and goal (G)
    """
    rows, cols = len(grid), len(grid[0])

    # Color code per cell: 0 open, 1 wall, 2 expanded, 3 path, 4 S/G.
    image = [[1 if grid[r][c] == "#" else 0 for c in range(cols)]
             for r in range(rows)]
    for r, c in explored:
        image[r][c] = 2
    for r, c in path or []:
        image[r][c] = 3
    for r in range(rows):
        for c in range(cols):
            if grid[r][c] in "SG":
                image[r][c] = 4
                ax.text(c, r, grid[r][c], ha="center", va="center",
                        fontsize=11, fontweight="bold", color="white")

    cmap = ListedColormap(["white", "#3a3a3a", "#7fb7e8",
                           "#f4a259", "#3b8c3b"])
    ax.imshow(image, cmap=cmap, vmin=0, vmax=4)

    # Thin lines between cells, no axis numbers.
    ax.set_xticks([x - 0.5 for x in range(cols + 1)], minor=True)
    ax.set_yticks([y - 0.5 for y in range(rows + 1)], minor=True)
    ax.grid(which="minor", color="#cccccc", linewidth=0.5)
    ax.tick_params(which="both", length=0,
                   labelbottom=False, labelleft=False)
    ax.set_title(title, fontsize=11)


def run_grid_test(name, grid, ax_astar=None, ax_dijkstra=None):
    """
    Search the same maze twice:
        A*       with the Manhattan heuristic
        Dijkstra = A* with h = 0 everywhere
    Pass if both find the same (optimal) cost and A* expands fewer cells.
    """
    graph, start, goal = grid_to_graph(grid)
    manhattan = manhattan_heuristic(graph, goal)
    zero = {node: 0 for node in graph}

    a_path, a_cost, a_explored = astar(graph, start, goal, manhattan)
    d_path, d_cost, d_explored = astar(graph, start, goal, zero)

    a_count, d_count = len(a_explored), len(d_explored)
    passed = (a_cost == d_cost and a_count < d_count)
    status = "PASS" if passed else "FAIL"
    saved = 100 * (d_count - a_count) / d_count

    print(f"--- {name}: {status} ---")
    print(f"Open cells:          {len(graph)}")
    print(f"A* cost:             {a_cost}   (cells expanded: {a_count})")
    print(f"Dijkstra cost:       {d_cost}   (cells expanded: {d_count})")
    print(f"Same optimal cost:   {a_cost == d_cost}")
    print(f"A* expanded {saved:.0f}% fewer cells than Dijkstra")
    print()

    if ax_astar is not None:
        draw_grid_search(ax_astar, grid, a_path, a_explored,
                         f"A* (Manhattan heuristic)\n"
                         f"cost {a_cost}, {a_count} cells expanded")
    if ax_dijkstra is not None:
        draw_grid_search(ax_dijkstra, grid, d_path, d_explored,
                         f"Dijkstra (h = 0)\n"
                         f"cost {d_cost}, {d_count} cells expanded")

    return passed


def run_test(name, graph, heuristic, start, goal,
             expected_path, expected_cost, ax=None):
    """Run one test, compare with the expected answer, and draw it on ax."""

    path, cost, explored = astar(graph, start, goal, heuristic)

    if ax is not None:
        draw_result(ax, name, graph, heuristic, start, goal,
                    path, cost, explored)

    passed = (path == expected_path and cost == expected_cost)
    status = "PASS" if passed else "FAIL"

    print(f"--- {name}: {status} ---")
    print(f"Start:          {start}")
    print(f"Goal:           {goal}")
    print(f"Optimal path:   {path}")
    print(f"Total cost:     {cost}")
    print(f"Expected path:  {expected_path}")
    print(f"Expected cost:  {expected_cost}")
    print(f"Explored order: {explored}")

    # A node expanded more than once was "reopened": A* found a cheaper
    # route to it after it had already been expanded.
    reopened = sorted({n for n in explored if explored.count(n) > 1})
    print(f"Reopened nodes: {reopened or 'none'}")
    print()

    return passed


def main():

    # ==============================================================
    # TEST CASE 1: Basic weighted graph
    # Several routes exist. The cheapest route costs 6.
    # ==============================================================

    graph1 = {
        "A": {"B": 2, "D": 4},
        "B": {"C": 1, "D": 3},
        "C": {"G": 8},
        "D": {"E": 1},
        "E": {"G": 1},
        "G": {}
    }

    # Zero heuristic makes this test equivalent to Dijkstra's algorithm.
    heuristic1 = {
        "A": 0,
        "B": 0,
        "C": 0,
        "D": 0,
        "E": 0,
        "G": 0
    }

    # ==============================================================
    # TEST CASE 2: Multiple competing routes
    # Tests whether the algorithm selects the lowest total cost,
    # even when that route has more edges.
    # ==============================================================

    graph2 = {
        "A": {"B": 2, "C": 5, "D": 1},
        "B": {"E": 7},
        "C": {"E": 2},
        "D": {"C": 1, "F": 4},
        "E": {"G": 2},
        "F": {"G": 2},
        "G": {}
    }

    # These estimates do not overestimate the actual remaining costs.
    heuristic2 = {
        "A": 4,
        "B": 3,
        "C": 2,
        "D": 3,
        "E": 1,
        "F": 2,
        "G": 0
    }

    # ==============================================================
    # TEST CASE 3A: Blocked connection / alternative route
    # There is no A-to-B connection, so the algorithm must use D.
    # ==============================================================

    graph3a = {
        "A": {"D": 1},
        "B": {"C": 3},
        "C": {"G": 2},
        "D": {"E": 2},
        "E": {"G": 2},
        "G": {}
    }

    heuristic3a = {
        "A": 4,
        "B": 3,
        "C": 2,
        "D": 3,
        "E": 2,
        "G": 0
    }

    # ==============================================================
    # TEST CASE 3B: Unreachable goal
    # No sequence of edges connects A to G.
    # ==============================================================

    graph3b = {
        "A": {"B": 2},
        "B": {"C": 3},
        "C": {},
        "G": {}
    }

    heuristic3b = {
        "A": 0,
        "B": 0,
        "C": 0,
        "G": 0
    }

    # ==============================================================
    # TEST CASE 4: Reopening a node (admissible but inconsistent h)
    # h(B)=4 is admissible (true cost B->A->G is 5) but inconsistent:
    # h(B)=4 > cost(B,A) + h(A) = 1 + 0. This tricks A* into expanding
    # A early through the expensive S->A road (g=4). Later B finds a
    # cheaper route to A (g=2), so A must be expanded AGAIN.
    # A version that never reopens nodes would wrongly return cost 8.
    # ==============================================================

    graph4 = {
        "S": {"A": 4, "B": 1},
        "B": {"A": 1},
        "A": {"G": 4},
        "G": {}
    }

    heuristic4 = {
        "S": 0,
        "A": 0,
        "B": 4,
        "G": 0
    }

    # ==============================================================
    # TEST CASE 5A: Grid maze - single wall
    # S and G are on the same row with a wall between them. Manhattan
    # distance points A* toward G, so it should expand far fewer cells
    # than Dijkstra while finding the same optimal cost.
    #
    # Note: avoid putting S and G in opposite corners. Then the whole
    # grid lies inside the S-G rectangle, nearly every cell ties at the
    # same f, and A* expands almost as much as Dijkstra.
    # ==============================================================

    maze5a = [
        "...............",
        "...............",
        "...............",
        "...............",
        "...............",
        "........#......",
        "........#......",
        "..S.....#....G.",
        "........#......",
        "........#......",
        "...............",
        "...............",
        "...............",
        "...............",
        "...............",
    ]

    # ==============================================================
    # TEST CASE 5B: Grid maze - U-shaped trap
    # The U opens toward S and closes toward G. The heuristic pulls A*
    # straight into the U, where it hits a dead end and has to back out.
    # A* still wins, but by less: it is only as good as its heuristic.
    # ==============================================================

    maze5b = [
        "...............",
        "...............",
        "....#######....",
        "..........#....",
        "..........#....",
        "...####...#....",
        "......#...#....",
        "..S...#...#..G.",
        "......#...#....",
        "...####...#....",
        "..........#....",
        "..........#....",
        "....#######....",
        "...............",
        "...............",
    ]

    # One figure with a 2x3 grid: one panel per test (last one unused).
    fig, axes = plt.subplots(2, 3, figsize=(20, 10))
    axes[1][2].axis("off")

    # Run all tests.
    results = [
        run_test(
            "TEST CASE 1 - Basic weighted graph",
            graph1, heuristic1, "A", "G",
            ["A", "D", "E", "G"], 6, ax=axes[0][0]
        ),
        run_test(
            "TEST CASE 2 - Competing routes",
            graph2, heuristic2, "A", "G",
            ["A", "D", "C", "E", "G"], 6, ax=axes[0][1]
        ),
        run_test(
            "TEST CASE 3A - Alternative route around blocked connection",
            graph3a, heuristic3a, "A", "G",
            ["A", "D", "E", "G"], 5, ax=axes[0][2]
        ),
        run_test(
            "TEST CASE 3B - Unreachable goal",
            graph3b, heuristic3b, "A", "G",
            None, inf, ax=axes[1][0]
        ),
        run_test(
            "TEST CASE 4 - Reopening a node",
            graph4, heuristic4, "S", "G",
            ["S", "B", "A", "G"], 6, ax=axes[1][1]
        )
    ]

    # Grid mazes get their own figure: A* on the left, Dijkstra on the
    # right, one row per maze.
    grid_fig, grid_axes = plt.subplots(2, 2, figsize=(11, 11))
    results += [
        run_grid_test("TEST CASE 5A - Grid maze, single wall", maze5a,
                      grid_axes[0][0], grid_axes[0][1]),
        run_grid_test("TEST CASE 5B - Grid maze, U-shaped trap", maze5b,
                      grid_axes[1][0], grid_axes[1][1]),
    ]
    grid_fig.suptitle("Same maze, same optimal cost - A* expands fewer "
                      "cells\n(blue = expanded, orange = path, "
                      "dark = wall)", fontsize=12)
    grid_fig.tight_layout()
    grid_fig.savefig("astar_grid.png", dpi=120)
    print("Saved grid comparison to astar_grid.png")

    print("=" * 55)
    print(f"TEST SUMMARY: {sum(results)}/{len(results)} tests passed")
    print("=" * 55)

    fig.suptitle("A* search results  (orange = path, blue = explored, "
                 "gray = never explored, #n = expansion order)", fontsize=12)
    fig.tight_layout()
    fig.savefig("astar_results.png", dpi=120)
    print("Saved picture to astar_results.png")

    # Step-by-step animation of Test 2 (the most interesting search).
    # Swap in graph1/heuristic1 etc. to animate a different test.
    viewer = animate_search(   # keep 'viewer' so the buttons keep working
        "TEST CASE 2 - Competing routes",
        graph2, heuristic2, "A", "G",
        filename="astar_test2.gif"
    )
    print("Saved animation to astar_test2.gif")

    plt.show()   # opens all windows; close them to end the program


if __name__ == "__main__":
    main()
