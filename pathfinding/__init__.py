"""A* tactical route planning on a 2D terrain grid (CS471 final project)."""

from .grid import Grid, TERRAIN, THREAT_COST
from .heuristics import HEURISTICS, make_heuristic, default_heuristic
from .search import (SearchResult, astar, dijkstra, greedy_best_first,
                     bfs_fewest_steps, path_cost, threat_exposure, ALGORITHMS)
from .replanning import HazardEvent, MissionResult, run_mission
from .mapgen import generate_map

__all__ = [
    "Grid", "TERRAIN", "THREAT_COST",
    "HEURISTICS", "make_heuristic", "default_heuristic",
    "SearchResult", "astar", "dijkstra", "greedy_best_first", "bfs_fewest_steps",
    "path_cost", "threat_exposure", "ALGORITHMS",
    "HazardEvent", "MissionResult", "run_mission",
    "generate_map",
]
