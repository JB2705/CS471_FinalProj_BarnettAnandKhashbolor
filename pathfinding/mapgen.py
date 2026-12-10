"""
Reproducible random terrain generator (the experiment "dataset").

Every map is fully determined by (size, obstacle_density, seed), so anyone can
regenerate exactly the maps used in the report.

Generation:
  1. Fill with open ground.
  2. Paint random circular patches of forest, mud and threat exposure.
  3. Lay a road as a random walk from the left edge to the right edge.
  4. Place impassable cells: short wall segments (buildings / rivers) plus
     scattered single cells, until `obstacle_density` of the map is blocked.
  5. Start = a passable cell near the top-left, goal = near the bottom-right.
     If the goal is unreachable, the map is regenerated with the next
     internal attempt (still deterministic for the given seed).
"""

import random

from .grid import Grid, TERRAIN
from .search import bfs_fewest_steps

ROAD, OPEN, FOREST, MUD, THREAT = (TERRAIN[s][1] for s in "=.fmt")


def _blob(costs, rng, value, radius):
    h, w = len(costs), len(costs[0])
    cr, cc = rng.randrange(h), rng.randrange(w)
    for r in range(max(0, cr - radius), min(h, cr + radius + 1)):
        for c in range(max(0, cc - radius), min(w, cc + radius + 1)):
            if (r - cr) ** 2 + (c - cc) ** 2 <= radius ** 2 and rng.random() < 0.85:
                costs[r][c] = value


def _nearest_passable(grid, cell, step):
    r, c = cell
    while not grid.passable((r, c)):
        r, c = r + step, c + step
    return (r, c)


def generate_map(size, obstacle_density=0.2, seed=0, diagonal=False, max_attempts=50):
    """Return (grid, start, goal) for a size x size map."""
    for attempt in range(max_attempts):
        rng = random.Random(f"{size}-{obstacle_density}-{seed}-{attempt}")
        costs = [[OPEN] * size for _ in range(size)]
        area = size * size

        for value, share, rad in ((FOREST, 0.18, 0.10), (MUD, 0.07, 0.07), (THREAT, 0.08, 0.08)):
            radius = max(1, int(size * rad))
            n_blobs = max(1, int(share * area / (3.14 * radius * radius * 0.85)))
            for _ in range(n_blobs):
                _blob(costs, rng, value, radius)

        # Road: random walk across the map.
        r = rng.randrange(size)
        for c in range(size):
            costs[r][c] = ROAD
            if rng.random() < 0.35:
                r2 = min(size - 1, max(0, r + rng.choice((-1, 1))))
                costs[r2][c] = ROAD
                r = r2

        # Obstacles: wall segments, then scattered cells.
        target = int(obstacle_density * area)
        blocked = 0
        while blocked < target * 0.6:
            length = rng.randint(3, max(3, size // 4))
            r, c = rng.randrange(size), rng.randrange(size)
            dr, dc = rng.choice(((0, 1), (1, 0)))
            for i in range(length):
                rr, cc = r + dr * i, c + dc * i
                if rr < size and cc < size and costs[rr][cc] is not None:
                    costs[rr][cc] = None
                    blocked += 1
        while blocked < target:
            r, c = rng.randrange(size), rng.randrange(size)
            if costs[r][c] is not None:
                costs[r][c] = None
                blocked += 1

        grid = Grid(costs, diagonal=diagonal)
        start = _nearest_passable(grid, (0, 0), 1)
        goal = _nearest_passable(grid, (size - 1, size - 1), -1)
        if start != goal and bfs_fewest_steps(grid, start, goal, record=False).found:
            return grid, start, goal

    raise RuntimeError(f"Could not generate a solvable map (size={size}, seed={seed})")
