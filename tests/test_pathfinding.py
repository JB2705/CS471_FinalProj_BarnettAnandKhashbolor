"""
Unit tests for the grid A* route planner.

Run from the repository root:
    python3 -m unittest discover -s tests -v
"""

import heapq
import os
import sys
import unittest
from math import inf, isclose

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from pathfinding import (Grid, HazardEvent, astar, bfs_fewest_steps, dijkstra,  # noqa: E402
                         generate_map, greedy_best_first, make_heuristic,
                         path_cost, run_mission, threat_exposure)
from pathfinding.scenarios import SCENARIOS, load_scenario, mission_events  # noqa: E402


def true_cost_to_goal(grid, goal):
    """Exact remaining cost h*(n) from every cell to the goal (reverse Dijkstra).
    Used to check that heuristics never overestimate."""
    dist = {goal: 0}
    pq = [(0, goal)]
    while pq:
        d, cell = heapq.heappop(pq)
        if d > dist[cell]:
            continue
        # Moving prev -> cell costs step_cost(prev, cell); prev is any neighbour.
        for prev, _ in grid.neighbors(cell):
            nd = d + grid.step_cost(prev, cell)
            if nd < dist.get(prev, inf):
                dist[prev] = nd
                heapq.heappush(pq, (nd, prev))
    return dist


def assert_valid_path(tc, grid, path, start, goal):
    tc.assertEqual(path[0], start)
    tc.assertEqual(path[-1], goal)
    for a, b in zip(path, path[1:]):
        tc.assertTrue(grid.passable(b), f"path enters wall {b}")
        dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
        if grid.diagonal:
            tc.assertTrue(max(dr, dc) == 1, f"illegal move {a}->{b}")
        else:
            tc.assertEqual(dr + dc, 1, f"illegal move {a}->{b}")


class TestGrid(unittest.TestCase):
    def test_parse_map(self):
        grid, start, goal = Grid.from_strings(["S=f", "#mG", ".t."])
        self.assertEqual((start, goal), ((0, 0), (1, 2)))
        self.assertEqual(grid.cost((0, 1)), 1)
        self.assertEqual(grid.cost((0, 2)), 4)
        self.assertFalse(grid.passable((1, 0)))
        self.assertEqual(grid.cost((2, 1)), 15)
        self.assertEqual(grid.min_cost, 1)

    def test_round_trip(self):
        rows = SCENARIOS["valley_ambush"]["rows"]
        grid, s, g = Grid.from_strings(rows)
        self.assertEqual(grid.to_strings(s, g), rows)

    def test_rejects_bad_input(self):
        with self.assertRaises(ValueError):
            Grid.from_strings(["S.X"])
        with self.assertRaises(ValueError):
            Grid([[1, 2], [1]])
        with self.assertRaises(ValueError):
            Grid([[1, 0]])

    def test_neighbors_4_and_8(self):
        grid, _, _ = Grid.from_strings(["...", "...", "..."])
        self.assertEqual(len(list(grid.neighbors((1, 1)))), 4)
        grid.diagonal = True
        self.assertEqual(len(list(grid.neighbors((1, 1)))), 8)

    def test_no_corner_cutting(self):
        grid, _, _ = Grid.from_strings([".#", ".."], diagonal=True)
        self.assertNotIn((1, 1), [n for n, _ in grid.neighbors((0, 0))])


class TestAStarCorrectness(unittest.TestCase):
    def test_simple_open_grid(self):
        grid, s, g = Grid.from_strings(["S....", ".....", "....G"])
        r = astar(grid, s, g)
        self.assertEqual(r.steps, 6)            # Manhattan distance
        self.assertEqual(r.cost, 12)            # 6 open cells * 2

    def test_prefers_cheap_road_over_short_mud(self):
        grid, s, g = Grid.from_strings([
            "S.mmm.G",
            ".=====.",
        ])
        r = astar(grid, s, g)
        # Through mud: 2+6+6+6+2+2 = 24.  Via road: 2+1*5+2+2 = 11.
        self.assertEqual(r.cost, 11)
        self.assertTrue(all(grid.cost(c) != 6 for c in r.path))

    def test_avoids_threat_when_detour_is_cheaper(self):
        grid, s, g = load_scenario("valley_ambush")
        r = astar(grid, s, g)
        self.assertEqual(threat_exposure(grid, r.path), 0)

    def test_goes_around_walls(self):
        grid, s, g = Grid.from_strings([
            "S.#..",
            "..#..",
            "....G",
        ])
        r = astar(grid, s, g)
        assert_valid_path(self, grid, r.path, s, g)
        self.assertEqual(r.cost, path_cost(grid, r.path))

    def test_unreachable_goal(self):
        grid, s, g = Grid.from_strings(["S.#.G"])
        r = astar(grid, s, g)
        self.assertIsNone(r.path)
        self.assertEqual(r.cost, inf)
        self.assertFalse(r.found)

    def test_start_equals_goal(self):
        grid, _, _ = Grid.from_strings(["..."])
        r = astar(grid, (0, 1), (0, 1))
        self.assertEqual(r.path, [(0, 1)])
        self.assertEqual(r.cost, 0)

    def test_invalid_endpoints(self):
        grid, _, _ = Grid.from_strings([".#."])
        with self.assertRaises(ValueError):
            astar(grid, (0, 1), (0, 2))     # start on a wall
        with self.assertRaises(ValueError):
            astar(grid, (0, 0), (5, 5))     # goal out of bounds

    def test_matches_dijkstra_on_random_maps(self):
        """A* with an admissible heuristic must return the optimal cost,
        which Dijkstra computes independently."""
        for diagonal in (False, True):
            for seed in range(40):
                grid, s, g = generate_map(25, 0.2, seed, diagonal=diagonal)
                a = astar(grid, s, g)
                d = dijkstra(grid, s, g)
                self.assertTrue(isclose(a.cost, d.cost), (diagonal, seed, a.cost, d.cost))
                assert_valid_path(self, grid, a.path, s, g)
                self.assertTrue(isclose(a.cost, path_cost(grid, a.path)))

    def test_expands_no_more_than_dijkstra(self):
        for seed in range(20):
            grid, s, g = generate_map(30, 0.2, seed)
            self.assertLessEqual(astar(grid, s, g).nodes_expanded,
                                 dijkstra(grid, s, g).nodes_expanded)

    def test_weighted_astar_bound(self):
        """Weighted A* cost is at most w times optimal."""
        for seed in range(20):
            grid, s, g = generate_map(30, 0.2, seed)
            opt = dijkstra(grid, s, g).cost
            w = astar(grid, s, g, weight=2.0).cost
            self.assertGreaterEqual(w + 1e-9, opt)
            self.assertLessEqual(w, 2.0 * opt + 1e-9)


class TestHeuristics(unittest.TestCase):
    def check_admissible(self, name, diagonal, seeds=range(10)):
        violations = 0
        for seed in seeds:
            grid, s, g = generate_map(20, 0.2, seed, diagonal=diagonal)
            h = make_heuristic(name, grid)
            exact = true_cost_to_goal(grid, g)
            violations += sum(1 for cell, hstar in exact.items() if h(cell, g) > hstar + 1e-9)
        return violations

    def test_manhattan_admissible_on_4_connected(self):
        self.assertEqual(self.check_admissible("manhattan", False), 0)

    def test_octile_and_euclidean_admissible_on_8_connected(self):
        self.assertEqual(self.check_admissible("octile", True), 0)
        self.assertEqual(self.check_admissible("euclidean", True), 0)

    def test_manhattan_not_admissible_on_8_connected(self):
        """Known failure case: with diagonal moves Manhattan overestimates."""
        self.assertGreater(self.check_admissible("manhattan", True), 0)

    def test_manhattan_consistent_on_4_connected(self):
        """h(n) <= step(n, m) + h(m) for every move n -> m."""
        for seed in range(5):
            grid, s, g = generate_map(20, 0.2, seed)
            h = make_heuristic("manhattan", grid)
            for r in range(grid.height):
                for c in range(grid.width):
                    n = (r, c)
                    if grid.passable(n):
                        for m, step in grid.neighbors(n):
                            self.assertLessEqual(h(n, g), step + h(m, g) + 1e-9)

    def test_heuristic_scaled_by_min_cost(self):
        grid, s, g = Grid.from_strings(["S...G"])    # all open ground, cost 2
        self.assertEqual(make_heuristic("manhattan", grid)(s, g), 8)


class TestBaselines(unittest.TestCase):
    def test_greedy_can_be_suboptimal(self):
        grid, s, g = load_scenario("valley_ambush")
        self.assertGreater(greedy_best_first(grid, s, g).cost, astar(grid, s, g).cost)

    def test_bfs_minimizes_steps_not_cost(self):
        grid, s, g = load_scenario("river_crossing")
        bfs, a = bfs_fewest_steps(grid, s, g), astar(grid, s, g)
        self.assertLess(bfs.steps, a.steps)
        self.assertGreater(bfs.cost, a.cost)

    def test_baselines_never_beat_optimal(self):
        for seed in range(20):
            grid, s, g = generate_map(30, 0.2, seed)
            opt = dijkstra(grid, s, g).cost
            for fn in (greedy_best_first, bfs_fewest_steps):
                r = fn(grid, s, g)
                assert_valid_path(self, grid, r.path, s, g)
                self.assertGreaterEqual(r.cost + 1e-9, opt)

    def test_all_scenarios_solvable(self):
        for name in SCENARIOS:
            grid, s, g = load_scenario(name)
            for fn in (astar, dijkstra, greedy_best_first, bfs_fewest_steps):
                self.assertTrue(fn(grid, s, g).found, (name, fn.__name__))


class TestReplanning(unittest.TestCase):
    def test_replanning_completes_mission(self):
        grid, s, g = load_scenario("convoy_replanning")
        m = run_mission(grid, s, g, mission_events(), replan=True)
        self.assertTrue(m.success)
        self.assertEqual(m.traveled[-1], g)
        self.assertGreaterEqual(m.replans, 1)

    def test_no_replanning_gets_blocked(self):
        grid, s, g = load_scenario("convoy_replanning")
        m = run_mission(grid, s, g, mission_events(), replan=False)
        self.assertFalse(m.success)
        self.assertIn("blocked", m.failure_reason)

    def test_replanned_route_avoids_new_hazard(self):
        grid, s, g = Grid.from_strings(["S.....G", "......."])
        block = HazardEvent(time=1, cells=[(0, 3)], cost=None)
        m = run_mission(grid, s, g, [block], replan=True)
        self.assertTrue(m.success)
        self.assertNotIn((0, 3), m.traveled)

    def test_no_events_matches_static_plan(self):
        grid, s, g = load_scenario("valley_ambush")
        m = run_mission(grid, s, g, [], replan=True)
        self.assertEqual(m.cost, astar(grid, s, g).cost)
        self.assertEqual(m.replans, 0)

    def test_original_map_not_modified(self):
        grid, s, g = load_scenario("convoy_replanning")
        before = grid.to_strings()
        run_mission(grid, s, g, mission_events(), replan=True)
        self.assertEqual(grid.to_strings(), before)


class TestDecisionTrace(unittest.TestCase):
    """The step-by-step demo shows these traces, so they must match the search."""

    def test_trace_matches_search(self):
        from pathfinding.scenarios import STEP_SCENARIOS
        for name in STEP_SCENARIOS:
            grid, s, g = load_scenario(name)
            for fn in (astar, greedy_best_first, dijkstra):
                trace = []
                r = fn(grid, s, g, trace=trace)
                self.assertEqual(len(trace), r.nodes_expanded)
                self.assertEqual([t["chosen"] for t in trace], r.expansion_order)
                for t in trace:
                    scores = [c["score"] for c in t["frontier"]]
                    self.assertEqual(t["frontier"][0]["cell"], t["chosen"])
                    self.assertEqual(scores[0], min(scores))      # picked the lowest score
                    cells = [c["cell"] for c in t["frontier"]]
                    self.assertEqual(len(cells), len(set(cells)))  # no duplicates

    def test_trace_scores_follow_each_rule(self):
        grid, s, g = load_scenario("step_threat")
        for fn, rule in ((astar, lambda c: c["g"] + c["h"]),
                         (greedy_best_first, lambda c: c["h"]),
                         (dijkstra, lambda c: c["g"])):
            trace = []
            fn(grid, s, g, trace=trace)
            for t in trace:
                for c in t["frontier"]:
                    self.assertAlmostEqual(c["score"], rule(c), places=2)


class TestReproducibility(unittest.TestCase):
    def test_map_generation_is_deterministic(self):
        a = generate_map(40, 0.25, 7)
        b = generate_map(40, 0.25, 7)
        self.assertEqual(a[0].costs, b[0].costs)
        self.assertEqual(a[1:], b[1:])

    def test_obstacle_density(self):
        grid, _, _ = generate_map(50, 0.3, 1)
        blocked = sum(c is None for row in grid.costs for c in row)
        self.assertAlmostEqual(blocked / 2500, 0.3, delta=0.02)


if __name__ == "__main__":
    unittest.main()
