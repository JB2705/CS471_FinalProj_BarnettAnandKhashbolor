"""
Dynamic hazards and replanning.

A mission is an agent walking its planned route one cell per time step. During
the mission, intelligence reports change the map (a hazard appears, a bridge
is destroyed, an area comes under enemy observation). Each report is a
HazardEvent.

With replan=True, the agent re-runs the planner from its CURRENT position on
its updated map whenever a reported change touches the rest of its route.
With replan=False, the agent keeps following its original plan: it pays the
new hazard costs, and the mission fails if its route becomes blocked.
"""

from dataclasses import dataclass, field
from math import inf

from .search import astar


@dataclass
class HazardEvent:
    time: int                  # time step at which the report arrives
    cells: list                # cells affected
    cost: float = None         # new terrain cost (None = impassable)
    label: str = "hazard"


@dataclass
class MissionResult:
    success: bool
    traveled: list             # cells actually visited, in order
    cost: float                # total cost actually paid
    replans: int
    nodes_expanded: int        # total over every planning call
    plans: list = field(default_factory=list)   # [(time, cell, path)]
    events: list = field(default_factory=list)  # events that fired
    failure_reason: str = ""


def run_mission(grid, start, goal, events, replan=True, planner=astar, max_steps=10_000):
    world = grid.copy()
    pending = sorted(events, key=lambda e: e.time)

    plan = planner(world, start, goal, record=False)
    nodes = plan.nodes_expanded
    if not plan.found:
        return MissionResult(False, [start], inf, 0, nodes,
                             failure_reason="no initial route")

    route = plan.path
    plans = [(0, start, list(route))]
    position_index = 0           # index of current cell in `route`
    current = start
    traveled = [start]
    cost = 0
    replans = 0
    fired = []

    for t in range(max_steps):
        # 1. Apply any reports that arrive at this time step.
        changed = set()
        while pending and pending[0].time <= t:
            event = pending.pop(0)
            for cell in event.cells:
                if cell != current:      # the agent's own cell is never overwritten
                    world.set_cost(cell, event.cost)
                    changed.add(cell)
            fired.append(event)

        # 2. Replan if a change touches the remaining route.
        remaining = route[position_index + 1:]
        if replan and changed and changed.intersection(remaining):
            result = planner(world, current, goal, record=False)
            nodes += result.nodes_expanded
            replans += 1
            if not result.found:
                return MissionResult(False, traveled, cost, replans, nodes, plans, fired,
                                     "no route left to goal")
            route, position_index = result.path, 0
            plans.append((t, current, list(route)))

        if current == goal:
            return MissionResult(True, traveled, cost, replans, nodes, plans, fired)

        # 3. Take one step along the route.
        nxt = route[position_index + 1]
        if not world.passable(nxt):
            return MissionResult(False, traveled, cost, replans, nodes, plans, fired,
                                 f"route blocked at {nxt}")
        cost += world.step_cost(current, nxt)
        current = nxt
        position_index += 1
        traveled.append(current)

    return MissionResult(False, traveled, cost, replans, nodes, plans, fired, "step limit")
