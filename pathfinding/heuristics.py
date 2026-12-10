"""
Heuristics h(n) = estimated remaining cost from cell n to the goal.

All distance heuristics are multiplied by the grid's cheapest terrain cost
(min_cost). Without that scaling, a "distance" heuristic could overestimate
on maps where cells are cheaper than 1, and A* would lose its optimality
guarantee.

Admissibility (never overestimates the true remaining cost):

    heuristic   4-connected grid    8-connected grid
    ---------   ----------------    ----------------
    zero        admissible          admissible     (A* becomes Dijkstra)
    manhattan   admissible + exact  NOT admissible (ignores diagonal shortcuts)
                 on open terrain
    euclidean   admissible          admissible     (but weaker than octile)
    octile      admissible          admissible + exact on open terrain

On a 4-connected grid, Manhattan is the tightest of these that is still
admissible, which means A* expands the fewest nodes with it.
"""

from math import sqrt

SQRT2 = sqrt(2)


def zero(a, b):
    return 0


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def euclidean(a, b):
    return sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2)


def octile(a, b):
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dr, dc) + (SQRT2 - 1) * min(dr, dc)


HEURISTICS = {
    "zero": zero,
    "manhattan": manhattan,
    "euclidean": euclidean,
    "octile": octile,
}


def make_heuristic(name, grid):
    """Return h(cell, goal) for the named heuristic, scaled by grid.min_cost."""
    if callable(name):
        return name
    if name not in HEURISTICS:
        raise ValueError(f"Unknown heuristic {name!r}; choose from {list(HEURISTICS)}")
    base = HEURISTICS[name]
    scale = grid.min_cost
    return lambda cell, goal: scale * base(cell, goal)


def default_heuristic(grid):
    """The best admissible heuristic for this grid's movement model."""
    return "octile" if grid.diagonal else "manhattan"
