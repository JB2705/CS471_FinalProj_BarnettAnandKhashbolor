"""
Step-by-step demo server. Standard library only, so nothing to install.

    python3 demo/server.py                 # opens http://localhost:8471 (Ctrl+C to stop)
    python3 demo/server.py --port 9000
    python3 demo/server.py --export        # write demo/backup_demo.html (works offline)

The page steps A*, Greedy Best-First and Dijkstra through the small maps in
pathfinding/scenarios.py one decision at a time. Every frontier, score and
choice it shows comes from the Python search code (the `trace` option).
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

from pathfinding import Grid, astar, dijkstra, greedy_best_first, threat_exposure  # noqa: E402
from pathfinding.scenarios import STEP_SCENARIOS  # noqa: E402


def _num(x):
    return None if x == inf else round(x, 3)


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
        if self.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                self._send(200, f.read(), "text/html; charset=utf-8")
        elif self.path == "/api/steps":
            self._send(200, step_data())
        else:
            self._send(404, {"error": "not found"})

    def log_message(self, fmt, *args):
        sys.stderr.write("  " + (fmt % args) + "\n")


def export_backup(path):
    """Pre-compute the traces and embed them in a standalone HTML file."""
    with open(os.path.join(HERE, "index.html")) as f:
        html = f.read()
    html = html.replace("<!--EMBED-->",
                        "<script>window.STEP_DATA = " + json.dumps(step_data()) + ";</script>")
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
    print(f"A* step-by-step demo running at {url}   (Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nstopped")


if __name__ == "__main__":
    main()
