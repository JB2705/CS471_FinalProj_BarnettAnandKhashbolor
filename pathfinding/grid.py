"""
2D grid world for tactical route planning.

Each cell holds a movement cost (a positive number) or None if the cell is
impassable. Moving INTO a cell costs that cell's terrain cost; a diagonal move
(when enabled) costs terrain cost * sqrt(2).

Map files / strings use one character per cell:

    =   road                cost 1
    .   open ground         cost 2
    f   forest              cost 4
    m   mud / swamp         cost 6
    t   threat exposure     cost 15  (e.g. under enemy observation / fire)
    #   impassable          (building, river, minefield)
    S   start  (open ground underneath)
    G   goal   (open ground underneath)
"""

from math import sqrt

SQRT2 = sqrt(2)

# symbol -> (name, cost). cost None = impassable.
TERRAIN = {
    "=": ("road", 1),
    ".": ("open", 2),
    "f": ("forest", 4),
    "m": ("mud", 6),
    "t": ("threat", 15),
    "#": ("impassable", None),
}

COST_TO_SYMBOL = {cost: sym for sym, (_, cost) in TERRAIN.items()}
THREAT_COST = TERRAIN["t"][1]


class Grid:
    """A rectangular grid of terrain costs. Cells are (row, col) tuples."""

    def __init__(self, costs, diagonal=False):
        if not costs or not costs[0]:
            raise ValueError("Grid must have at least one cell.")
        width = len(costs[0])
        if any(len(row) != width for row in costs):
            raise ValueError("All grid rows must be the same length.")
        for row in costs:
            for c in row:
                if c is not None and c <= 0:
                    raise ValueError("Terrain costs must be positive (or None).")
        self.costs = [list(row) for row in costs]
        self.height = len(costs)
        self.width = width
        self.diagonal = diagonal

    # ------------------------------------------------------------------ build
    @classmethod
    def from_strings(cls, rows, diagonal=False):
        """Parse a list of map strings. Returns (grid, start, goal).

        start/goal are None if the map has no S/G markers.
        """
        costs, start, goal = [], None, None
        for r, line in enumerate(rows):
            row = []
            for c, ch in enumerate(line):
                if ch == "S":
                    start = (r, c)
                    ch = "."
                elif ch == "G":
                    goal = (r, c)
                    ch = "."
                if ch not in TERRAIN:
                    raise ValueError(f"Unknown map symbol {ch!r} at {(r, c)}")
                row.append(TERRAIN[ch][1])
            costs.append(row)
        return cls(costs, diagonal=diagonal), start, goal

    def to_strings(self, start=None, goal=None):
        rows = []
        for r in range(self.height):
            line = []
            for c in range(self.width):
                if (r, c) == start:
                    line.append("S")
                elif (r, c) == goal:
                    line.append("G")
                else:
                    line.append(COST_TO_SYMBOL.get(self.costs[r][c], "?"))
            rows.append("".join(line))
        return rows

    def copy(self):
        return Grid(self.costs, diagonal=self.diagonal)

    # ---------------------------------------------------------------- queries
    def in_bounds(self, cell):
        r, c = cell
        return 0 <= r < self.height and 0 <= c < self.width

    def passable(self, cell):
        return self.in_bounds(cell) and self.costs[cell[0]][cell[1]] is not None

    def cost(self, cell):
        return self.costs[cell[0]][cell[1]]

    def set_cost(self, cell, cost):
        """Change a cell's terrain (used for dynamic hazards)."""
        if cost is not None and cost <= 0:
            raise ValueError("Terrain costs must be positive (or None).")
        self.costs[cell[0]][cell[1]] = cost

    @property
    def min_cost(self):
        """Cheapest terrain cost on the map: scales the heuristic so it stays
        admissible (a step can never cost less than this)."""
        passable = [c for row in self.costs for c in row if c is not None]
        return min(passable) if passable else 1

    def neighbors(self, cell):
        """Yield (neighbor, step_cost) for every legal move out of `cell`.

        4-connected by default. With diagonal=True, diagonal moves are allowed
        but may not cut the corner of an impassable cell.
        """
        r, c = cell
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nbr = (r + dr, c + dc)
            if self.passable(nbr):
                yield nbr, self.cost(nbr)
        if self.diagonal:
            for dr, dc in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
                nbr = (r + dr, c + dc)
                if (self.passable(nbr)
                        and self.passable((r + dr, c))
                        and self.passable((r, c + dc))):
                    yield nbr, self.cost(nbr) * SQRT2

    def step_cost(self, a, b):
        """Cost of moving from a to adjacent cell b."""
        diag = a[0] != b[0] and a[1] != b[1]
        return self.cost(b) * (SQRT2 if diag else 1)
