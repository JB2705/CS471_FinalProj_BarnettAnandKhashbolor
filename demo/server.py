"""
Live demo server. Standard library only, so nothing to install.

    python3 demo/server.py                 # opens http://localhost:8471
                                           #   /          step-by-step comparison (main demo)
                                           #   /advanced  full demo: paint maps, big scenarios,
                                           #              dynamic hazards
    python3 demo/server.py --port 9000
    python3 demo/server.py --export        # write demo/backup_demo.html and
                                           # demo/backup_advanced.html (work offline)

The browser page draws the grid and animates the search; every path, cost and
expansion order comes from the Python code in pathfinding/ via this server.
"""

import argparse
import json
import os
import sys
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from math import inf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from pathfinding import (Grid, HazardEvent, astar, bfs_fewest_steps, dijkstra,  # noqa: E402
                         greedy_best_first, run_mission, threat_exposure)
from pathfinding.scenarios import MISSION, SCENARIOS, STEP_SCENARIOS  # noqa: E402

ALGS = {
    "astar": ("A*", lambda g, s, t: astar(g, s, t)),
    "dijkstra": ("Dijkstra", lambda g, s, t: dijkstra(g, s, t)),
    "greedy": ("Greedy Best-First", lambda g, s, t: greedy_best_first(g, s, t)),
    "bfs": ("BFS (fewest steps)", lambda g, s, t: bfs_fewest_steps(g, s, t)),
    "wastar": ("Weighted A* (w=2)", lambda g, s, t: astar(g, s, t, weight=2.0)),
}


def _num(x):
    return None if x == inf else round(x, 3)


def solve(rows, algorithms, diagonal=False):
    grid, start, goal = Grid.from_strings(rows, diagonal=diagonal)
    if start is None or goal is None:
        raise ValueError("Map needs a start (S) and a goal (G).")
    out = []
    for key in algorithms:
        label, fn = ALGS[key]
        r = fn(grid, start, goal)
        out.append({
            "key": key, "name": label, "found": r.found, "path": r.path,
            "cost": _num(r.cost), "steps": r.steps, "nodes_expanded": r.nodes_expanded,
            "max_frontier": r.max_frontier, "runtime_ms": round(r.runtime_ms, 3),
            "threat_cells": threat_exposure(grid, r.path), "expansion_order": r.expansion_order,
        })
    best = min((x["cost"] for x in out if x["found"]), default=None)
    for x in out:
        x["cost_ratio"] = round(x["cost"] / best, 3) if (x["found"] and best) else None
    return {"start": start, "goal": goal, "results": out}


def mission(rows, events, diagonal=False):
    grid, start, goal = Grid.from_strings(rows, diagonal=diagonal)
    evs = [HazardEvent(e["time"], [tuple(c) for c in e["cells"]], e["cost"], e["label"])
           for e in events]
    out = {"start": start, "goal": goal, "events": events, "runs": []}
    for replan in (True, False):
        m = run_mission(grid, start, goal, evs, replan=replan)
        out["runs"].append({
            "name": "A* with replanning" if replan else "A* without replanning",
            "success": m.success, "traveled": m.traveled, "cost": _num(m.cost),
            "replans": m.replans, "nodes_expanded": m.nodes_expanded,
            "failure_reason": m.failure_reason,
            "plans": [{"time": t, "cell": c, "path": p} for t, c, p in m.plans],
        })
    return out


def step_data():
    """Decision-by-decision traces of A*, Greedy and Dijkstra on the small maps."""
    out = {}
    for name, sc in STEP_SCENARIOS.items():
        grid, start, goal = Grid.from_strings(sc["rows"])
        runs = []
        for key, label, fn in (("astar", "A*", astar), ("greedy", "Greedy Best-First", greedy_best_first),
                               ("dijkstra", "Dijkstra", dijkstra)):
            trace = []
            r = fn(grid, start, goal, record=False, trace=trace)
            runs.append({"key": key, "name": label, "trace": trace, "path": r.path,
                         "cost": _num(r.cost), "steps": r.nodes_expanded,
                         "threat_cells": threat_exposure(grid, r.path)})
        out[name] = {"title": sc["title"], "description": sc["description"], "rows": sc["rows"],
                     "start": start, "goal": goal, "min_cost": grid.min_cost, "runs": runs}
    return out


def scenario_list():
    data = {k: {"title": v["title"], "description": v["description"], "rows": v["rows"]}
            for k, v in SCENARIOS.items()}
    data["convoy_replanning"] = {
        "title": MISSION["title"], "description": MISSION["description"],
        "rows": MISSION["rows"], "events": MISSION["events"], "mission": True}
    return data


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        pages = {"/": "index.html", "/index.html": "index.html",
                 "/advanced": "advanced.html", "/advanced.html": "advanced.html"}
        if self.path in pages:
            with open(os.path.join(HERE, pages[self.path]), "rb") as f:
                self._send(200, f.read(), "text/html; charset=utf-8")
        elif self.path == "/api/steps":
            self._send(200, step_data())
        elif self.path == "/api/scenarios":
            self._send(200, scenario_list())
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", 0))
            if length > 2_000_000:
                raise ValueError("request too large")
            req = json.loads(self.rfile.read(length) or b"{}")
            if self.path == "/api/solve":
                self._send(200, solve(req["rows"], req.get("algorithms", list(ALGS)),
                                      bool(req.get("diagonal"))))
            elif self.path == "/api/mission":
                self._send(200, mission(req["rows"], req["events"], bool(req.get("diagonal"))))
            else:
                self._send(404, {"error": "not found"})
        except (ValueError, KeyError, TypeError) as e:
            self._send(400, {"error": str(e)})

    def log_message(self, fmt, *args):
        sys.stderr.write("  " + (fmt % args) + "\n")


def export_backup(path):
    """Pre-compute every scenario and embed it in standalone HTML files:
    `path` (step-by-step demo) and backup_advanced.html (full demo)."""
    with open(os.path.join(HERE, "index.html")) as f:
        html = f.read()
    html = html.replace("<!--EMBED-->",
                        "<script>window.STEP_DATA = " + json.dumps(step_data()) + ";</script>")
    with open(path, "w") as f:
        f.write(html)
    print(f"wrote {path} ({os.path.getsize(path) // 1024} KB) — open it directly in a browser")
    _export_advanced(os.path.join(os.path.dirname(path), "backup_advanced.html"))


def _export_advanced(path):
    data = {"scenarios": scenario_list(), "solved": {}, "missions": {}}
    for name, sc in data["scenarios"].items():
        for diagonal in (False, True):
            key = f"{name}|{int(diagonal)}"
            data["solved"][key] = solve(sc["rows"], list(ALGS), diagonal)
            if sc.get("mission"):
                data["missions"][key] = mission(sc["rows"], sc["events"], diagonal)
    with open(os.path.join(HERE, "advanced.html")) as f:
        html = f.read()
    html = html.replace("<!--EMBED-->",
                        "<script>window.DEMO_DATA = " + json.dumps(data) + ";</script>")
    with open(path, "w") as f:
        f.write(html)
    print(f"wrote {path} ({os.path.getsize(path) // 1024} KB) — open it directly in a browser")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8471)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--export", nargs="?", const=os.path.join(HERE, "backup_demo.html"),
                    help="write a standalone offline HTML file and exit")
    args = ap.parse_args()
    if args.export:
        export_backup(args.export)
        return
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    url = f"http://localhost:{args.port}"
    print(f"A* demo running at {url}   (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nstopped")


if __name__ == "__main__":
    main()
