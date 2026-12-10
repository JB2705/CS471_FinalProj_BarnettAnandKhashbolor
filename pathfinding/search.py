"""
Search algorithms on a Grid.

    astar              f(n) = g(n) + w * h(n)     the AI algorithm (w = 1)
    dijkstra           f(n) = g(n)                optimal reference (A* with h = 0)
    greedy_best_first  f(n) = h(n)                fast, not optimal   (baseline)
    bfs_fewest_steps   fewest moves, ignores terrain cost           (baseline)

g(n) = cheapest known cost from the start to n
h(n) = heuristic estimate of the cost from n to the goal

Every function returns a SearchResult so the algorithms can be compared on the
same metrics (path cost, nodes expanded, frontier size, runtime).
"""

import heapq
import time
from collections import deque
from dataclasses import dataclass, field
from itertools import count
from math import inf

from .grid import THREAT_COST
from .heuristics import default_heuristic, make_heuristic


@dataclass
class SearchResult:
    algorithm: str
    path: list            # list of (row, col) cells from start to goal, or None
    cost: float           # total terrain cost of the path (inf if no path)
    nodes_expanded: int   # nodes removed from the frontier and expanded
    max_frontier: int     # largest size of the priority queue (memory proxy)
    runtime_ms: float
    expansion_order: list = field(default_factory=list, repr=False)

    @property
    def found(self):
        return self.path is not None

    @property
    def steps(self):
        return len(self.path) - 1 if self.path else None


def _check_endpoints(grid, start, goal):
    for name, cell in (("start", start), ("goal", goal)):
        if cell is None or not grid.in_bounds(cell):
            raise ValueError(f"{name} {cell} is outside the grid.")
        if not grid.passable(cell):
            raise ValueError(f"{name} {cell} is on an impassable cell.")


def _reconstruct(came_from, node):
    path = [node]
    while node in came_from:
        node = came_from[node]
        path.append(node)
    path.reverse()
    return path


def path_cost(grid, path):
    """Total cost of following `path` on `grid` (inf if it crosses a wall)."""
    if not path:
        return inf
    total = 0
    for a, b in zip(path, path[1:]):
        if not grid.passable(b):
            return inf
        total += grid.step_cost(a, b)
    return total


def threat_exposure(grid, path, threat_cost=THREAT_COST):
    """Number of path cells (after the start) that are threat cells."""
    if not path:
        return 0
    return sum(1 for cell in path[1:] if grid.cost(cell) == threat_cost)


def _trace_step(chosen, parent, candidates):
    """One decision of a best-first search.

    candidates: [(cell, g, h, priority)] in the order the priority queue ranks
    them; candidates[0] is the cell that was chosen.
    """
    return {
        "chosen": chosen,
        "parent": parent,
        "frontier": [{"cell": c, "g": round(g, 3), "h": round(hv, 3), "score": round(p, 3)}
                     for c, g, hv, p in candidates],
    }


# ---------------------------------------------------------------------- A*
def astar(grid, start, goal, heuristic=None, weight=1.0, name=None, record=True, trace=None):
    """A* search.

    With weight = 1 and an admissible heuristic, the returned path is optimal
    (minimum total cost). Nodes are re-opened if a cheaper route to them is
    found later, so the heuristic does not have to be consistent.

    weight > 1 gives Weighted A*: usually faster, cost at most `weight` times
    the optimal cost.

    If `trace` is a list, one entry per expansion is appended describing the
    decision: the frontier the node was chosen from and each candidate's
    g, h and priority (used by the step-by-step demo).
    """
    _check_endpoints(grid, start, goal)
    heuristic = heuristic or default_heuristic(grid)
    h = make_heuristic(heuristic, grid)
    if name is None:
        name = f"A* ({heuristic})" if weight == 1 else f"Weighted A* (w={weight})"

    t0 = time.perf_counter()
    tie = count()
    # Frontier entries: (f, h, tie_breaker, g, cell). Ties on f are broken in
    # favour of the smaller h (the node closer to the goal).
    h0 = h(start, goal)
    open_set = [(weight * h0, h0, next(tie), 0, start)]
    g_score = {start: 0}
    came_from = {}
    expanded = 0
    max_frontier = 1
    order = []

    while open_set:
        entry = heapq.heappop(open_set)
        _, _, _, g, current = entry

        # Lazy deletion: skip stale entries for which a cheaper g was found.
        if g != g_score[current]:
            continue

        if trace is not None:
            candidates = sorted([entry] + [e for e in open_set if e[3] == g_score[e[4]]])
            trace.append(_trace_step(current, came_from.get(current),
                                     [(e[4], e[3], e[1], e[0]) for e in candidates]))

        expanded += 1
        if record:
            order.append(current)

        if current == goal:
            return SearchResult(name, _reconstruct(came_from, current), g,
                                expanded, max_frontier,
                                (time.perf_counter() - t0) * 1000, order)

        for nbr, step in grid.neighbors(current):
            tentative = g + step
            if tentative < g_score.get(nbr, inf):
                g_score[nbr] = tentative
                came_from[nbr] = current
                hn = h(nbr, goal)
                heapq.heappush(open_set, (tentative + weight * hn, hn, next(tie), tentative, nbr))
        max_frontier = max(max_frontier, len(open_set))

    return SearchResult(name, None, inf, expanded, max_frontier,
                        (time.perf_counter() - t0) * 1000, order)


def dijkstra(grid, start, goal, record=True, trace=None):
    """Uniform-cost search: A* with h = 0. Always optimal, explores the most."""
    return astar(grid, start, goal, heuristic="zero", name="Dijkstra", record=record, trace=trace)


# ------------------------------------------------------------- baselines
def greedy_best_first(grid, start, goal, heuristic=None, record=True, trace=None):
    """Greedy Best-First Search: always expands the node that LOOKS closest
    to the goal (lowest h), ignoring the cost already paid (g).

    Fast and explores few nodes, but the path is not guaranteed to be optimal:
    it will happily drive straight through expensive terrain.
    """
    _check_endpoints(grid, start, goal)
    heuristic = heuristic or default_heuristic(grid)
    h = make_heuristic(heuristic, grid)

    t0 = time.perf_counter()
    tie = count()
    open_set = [(h(start, goal), next(tie), start)]
    came_from = {}
    g_score = {start: 0}          # only tracked for reporting; Greedy ignores it
    discovered = {start}
    expanded = 0
    max_frontier = 1
    order = []

    while open_set:
        entry = heapq.heappop(open_set)
        current = entry[2]
        if trace is not None:
            candidates = sorted([entry] + open_set)
            trace.append(_trace_step(current, came_from.get(current),
                                     [(e[2], g_score[e[2]], e[0], e[0]) for e in candidates]))
        expanded += 1
        if record:
            order.append(current)

        if current == goal:
            path = _reconstruct(came_from, current)
            return SearchResult("Greedy Best-First", path, path_cost(grid, path),
                                expanded, max_frontier,
                                (time.perf_counter() - t0) * 1000, order)

        for nbr, step in grid.neighbors(current):
            if nbr not in discovered:
                discovered.add(nbr)
                came_from[nbr] = current
                g_score[nbr] = g_score[current] + step
                heapq.heappush(open_set, (h(nbr, goal), next(tie), nbr))
        max_frontier = max(max_frontier, len(open_set))

    return SearchResult("Greedy Best-First", None, inf, expanded, max_frontier,
                        (time.perf_counter() - t0) * 1000, order)


def bfs_fewest_steps(grid, start, goal, record=True):
    """Breadth-first search: finds the route with the FEWEST MOVES, ignoring
    terrain cost entirely (a "shortest distance on the map" planner).
    The reported cost is what that route actually costs on the terrain.
    """
    _check_endpoints(grid, start, goal)
    t0 = time.perf_counter()
    queue = deque([start])
    came_from = {}
    discovered = {start}
    expanded = 0
    max_frontier = 1
    order = []

    while queue:
        current = queue.popleft()
        expanded += 1
        if record:
            order.append(current)
        if current == goal:
            path = _reconstruct(came_from, current)
            return SearchResult("BFS (fewest steps)", path, path_cost(grid, path),
                                expanded, max_frontier,
                                (time.perf_counter() - t0) * 1000, order)
        for nbr, _ in grid.neighbors(current):
            if nbr not in discovered:
                discovered.add(nbr)
                came_from[nbr] = current
                queue.append(nbr)
        max_frontier = max(max_frontier, len(queue))

    return SearchResult("BFS (fewest steps)", None, inf, expanded, max_frontier,
                        (time.perf_counter() - t0) * 1000, order)


# Registry used by the experiments and the demo.
ALGORITHMS = {
    "astar": lambda g, s, t, record=True: astar(g, s, t, record=record),
    "dijkstra": lambda g, s, t, record=True: dijkstra(g, s, t, record=record),
    "greedy": lambda g, s, t, record=True: greedy_best_first(g, s, t, record=record),
    "bfs": lambda g, s, t, record=True: bfs_fewest_steps(g, s, t, record=record),
    "weighted_astar": lambda g, s, t, record=True: astar(g, s, t, weight=2.0, record=record),
}
