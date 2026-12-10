"""
Hand-built tactical scenarios used in the demo and in the report figures.

Legend:  = road(1)  . open(2)  f forest(4)  m mud(6)  t threat(15)  # impassable
         S start    G goal
"""

from .grid import Grid
from .replanning import HazardEvent

SCENARIOS = {
    # The direct road runs through a valley overwatched by the enemy (t).
    # A* should leave the road and move through the forest; Greedy and BFS
    # should drive straight through the kill zone.
    "valley_ambush": {
        "title": "Valley ambush",
        "description": "Direct road passes through an enemy-observed valley. "
                       "Is the detour through forest worth it?",
        "rows": [
            "..........ffffffffff..........",
            "....fff...ffffffffff....ff....",
            "...fffff...ffffffff....ffff...",
            "...........##########.........",
            "S=====.....tttttttttt.....===G",
            "......=====tttttttttt=====....",
            "...........##########.........",
            "..mmm......................mm.",
            ".mmmmm....fffffffffff.....mmm.",
            "..mmm.....fffffffffff.........",
        ],
    },
    # A river (#). The ford right in front of the unit is covered by enemy
    # fire (t); the bridge (road) is a long detour to the east. Tests the
    # trade-off between distance and exposure.
    "river_crossing": {
        "title": "River crossing",
        "description": "Cross a river: wade the enemy-covered ford, or take the long detour to the bridge?",
        "rows": [
            "ffff..........................",
            "ffff....S.....................",
            "........==================....",
            "#######ttt###############=####",
            "#######ttt###############=####",
            "#######ttt###############=####",
            "........==================....",
            "ffff....G.....................",
            "ffff..........................",
        ],
    },
    # Dense urban block: narrow alleys, buildings (#), one main street that
    # is covered by an enemy position.
    "urban_block": {
        "title": "Urban block",
        "description": "Narrow alleys vs. a main street covered by an enemy position.",
        "rows": [
            "S.....#...#.....#.....#.......",
            "####..#.#.#.###.#.###.#.####..",
            "...#....#...#.....#.....#.....",
            ".#.######.###.#######.#####.#.",
            ".#.......=====tttttt=====...#.",
            ".#.###.#.###.#######.####.#.#.",
            ".#...#.#.....#.....#......#...",
            ".###.#.#####.#.###.######.###.",
            ".....#.......#...#..........#G",
        ],
    },
}

# Small maps for the step-by-step demo: few enough cells that every score
# fits on screen, and each one shows a different way the algorithms differ.
STEP_SCENARIOS = {
    "step_threat": {
        "title": "Threat zone",
        "description": "The straight line to G crosses an enemy-observed area (cost 15 per square). "
                       "Going around is longer but much cheaper.",
        "rows": [
            "............",
            "....tttt....",
            "S...tttt...G",
            "....tttt....",
            "............",
        ],
    },
    "step_road": {
        "title": "Mud or road",
        "description": "The direct route is through mud (cost 6). A road (cost 1) runs just below it.",
        "rows": [
            "............",
            "S..mmmmmm..G",
            ".==========.",
            "............",
        ],
    },
    "step_deadend": {
        "title": "Dead end",
        "description": "A wall pocket faces the start. Heading straight for G leads into it.",
        "rows": [
            "...........",
            "....####...",
            ".......#...",
            "S......#..G",
            ".......#...",
            "....####...",
            "...........",
        ],
    },
}

# Dynamic scenario: convoy on the road; an IED report closes the road ahead,
# then an area comes under enemy observation.
MISSION = {
    "title": "Convoy replanning",
    "description": "Convoy follows the road. At t=6 an IED report closes the road; "
                   "at t=14 an enemy observation post covers the road further east.",
    "rows": [
        "..........fffff...............",
        "..........fffff.......ffff....",
        "..............................",
        "S============================G",
        "..............................",
        "......mmmm..........fffff.....",
        "......mmmm..........fffff.....",
        "..............................",
    ],
    "events": [
        {"time": 6, "cells": [(r, 14) for r in range(2, 8)], "cost": None,
         "label": "IED report: road and southern ground closed at column 14"},
        {"time": 14, "cells": [(r, c) for r in range(2, 5) for c in range(20, 26)],
         "cost": 15, "label": "Enemy observation post now covers the road east of column 20"},
    ],
}


def load_scenario(name, diagonal=False):
    """Return (grid, start, goal) for a named scenario."""
    if name == "convoy_replanning":
        return Grid.from_strings(MISSION["rows"], diagonal=diagonal)
    if name in STEP_SCENARIOS:
        return Grid.from_strings(STEP_SCENARIOS[name]["rows"], diagonal=diagonal)
    return Grid.from_strings(SCENARIOS[name]["rows"], diagonal=diagonal)


def mission_events():
    return [HazardEvent(e["time"], e["cells"], e["cost"], e["label"]) for e in MISSION["events"]]
