"""
CS311 Phase 2 - Grid path planning algorithms.

This project implements:
1) A* as a reference baseline.
2) Relaxed A* (RA*) following the paper's main relaxation:
   - 8-connected grid movement.
   - Euclidean heuristic.
   - tie-break factor: 1 + 1 / (rows + cols).
   - each cell is assigned a score and inserted only the first time it is discovered.
   - no repeated decrease-key/update of an already discovered cell.

For reliable reconstruction and clear testing, this educational implementation
stores a parent for each discovered cell. The paper describes reconstructing
the route from the g-score map instead; this is a documented implementation
choice, not a claim of byte-for-byte reproduction of the authors' C++ code.
"""

from __future__ import annotations

from heapq import heappop, heappush
from math import hypot, sqrt
from typing import Dict, Iterable, List, Optional, Tuple

Cell = Tuple[int, int]
Grid = List[List[int]]

# Eight directions: four straight and four diagonal.
DIRECTIONS = (
    (-1, 0), (1, 0), (0, -1), (0, 1),
    (-1, -1), (-1, 1), (1, -1), (1, 1),
)


def validate_grid(grid: Grid, start: Cell, goal: Cell) -> None:
    """Check that the grid and the start/goal cells are valid."""
    if not grid or not grid[0]:
        raise ValueError("Grid must not be empty.")

    width = len(grid[0])
    if any(len(row) != width for row in grid):
        raise ValueError("Grid must be rectangular.")

    if any(value not in (0, 1) for row in grid for value in row):
        raise ValueError("Grid cells must be 0 (free) or 1 (obstacle).")

    rows = len(grid)

    for name, cell in (("start", start), ("goal", goal)):
        if (
            not isinstance(cell, tuple)
            or len(cell) != 2
            or not all(isinstance(v, int) for v in cell)
        ):
            raise ValueError(f"{name} must be a pair of integer coordinates.")
        r, c = cell
        if not (0 <= r < rows and 0 <= c < width):
            raise ValueError(f"{name} is outside the grid.")
        if grid[r][c] == 1:
            raise ValueError(f"{name} cannot be on an obstacle.")


def euclidean(a: Cell, b: Cell) -> float:
    """Euclidean distance used by the paper's A* description."""
    return hypot(a[0] - b[0], a[1] - b[1])


def get_neighbors(grid: Grid, cell: Cell) -> Iterable[Tuple[Cell, float]]:
    """
    Yield free 8-connected neighbors and movement costs.
    Diagonal corner-cutting is blocked: both adjacent side cells must be free.
    """
    rows, cols = len(grid), len(grid[0])
    r, c = cell

    for dr, dc in DIRECTIONS:
        nr, nc = r + dr, c + dc
        if not (0 <= nr < rows and 0 <= nc < cols):
            continue
        if grid[nr][nc] == 1:
            continue

        # Do not pass diagonally between two blocked side cells.
        if dr != 0 and dc != 0:
            if grid[r + dr][c] == 1 or grid[r][c + dc] == 1:
                continue
            step_cost = sqrt(2)
        else:
            step_cost = 1.0

        yield (nr, nc), step_cost


def reconstruct_path(parent: Dict[Cell, Optional[Cell]], goal: Cell) -> List[Cell]:
    """Build the path by following parent links from goal to start."""
    if goal not in parent:
        return []

    path: List[Cell] = []
    current: Optional[Cell] = goal
    while current is not None:
        path.append(current)
        current = parent[current]
    path.reverse()
    return path


def astar(grid: Grid, start: Cell, goal: Cell) -> dict:
    """
    Standard A* baseline.
    Returns path, cost, expanded_cells, and found.
    """
    validate_grid(grid, start, goal)
    if start == goal:
        return {"path": [start], "cost": 0.0, "expanded_cells": 0, "found": True}

    rows, cols = len(grid), len(grid[0])
    open_heap = []
    counter = 0
    g_score = {start: 0.0}
    parent: Dict[Cell, Optional[Cell]] = {start: None}
    closed = set()

    heappush(open_heap, (euclidean(start, goal), counter, start))
    expanded = 0

    while open_heap:
        _, _, current = heappop(open_heap)
        if current in closed:
            continue

        if current == goal:
            path = reconstruct_path(parent, goal)
            return {
                "path": path,
                "cost": g_score[goal],
                "expanded_cells": expanded,
                "found": True,
            }

        closed.add(current)
        expanded += 1

        for neighbor, step_cost in get_neighbors(grid, current):
            if neighbor in closed:
                continue
            new_cost = g_score[current] + step_cost
            if new_cost < g_score.get(neighbor, float("inf")):
                g_score[neighbor] = new_cost
                parent[neighbor] = current
                counter += 1
                tie_break = 1.0 + 1.0 / (rows + cols)
                f_score = new_cost + tie_break * euclidean(neighbor, goal)
                heappush(open_heap, (f_score, counter, neighbor))

    return {"path": [], "cost": None, "expanded_cells": expanded, "found": False}


def relaxed_astar(grid: Grid, start: Cell, goal: Cell) -> dict:
    """
    Educational implementation of Relaxed A* (RA*).

    Main relaxation from the paper:
    a cell is assigned its g-score only on first discovery. Later routes do
    not update that cell. This reduces repeated work but removes the standard
    A* optimality guarantee.

    A parent map is retained for safe path reconstruction. The paper describes
    reconstructing from g-scores, so this is a documented implementation
    simplification.
    """
    validate_grid(grid, start, goal)
    if start == goal:
        return {"path": [start], "cost": 0.0, "expanded_cells": 0, "found": True}

    rows, cols = len(grid), len(grid[0])
    tie_break = 1.0 + 1.0 / (rows + cols)

    open_heap = []
    counter = 0
    g_score: Dict[Cell, float] = {start: 0.0}
    parent: Dict[Cell, Optional[Cell]] = {start: None}
    heappush(open_heap, (tie_break * euclidean(start, goal), counter, start))

    expanded = 0

    while open_heap:
        _, _, current = heappop(open_heap)

        if current == goal:
            return {
                "path": reconstruct_path(parent, goal),
                "cost": g_score[goal],
                "expanded_cells": expanded,
                "found": True,
            }

        expanded += 1

        for neighbor, step_cost in get_neighbors(grid, current):
            # RA*: only first discovery is accepted; no later score update.
            if neighbor not in g_score:
                g_score[neighbor] = g_score[current] + step_cost
                parent[neighbor] = current
                counter += 1
                f_score = g_score[neighbor] + tie_break * euclidean(neighbor, goal)
                heappush(open_heap, (f_score, counter, neighbor))

    return {"path": [], "cost": None, "expanded_cells": expanded, "found": False}


def draw_map(grid: Grid, start: Cell, goal: Cell, path: List[Cell]) -> str:
    """Return a readable ASCII map."""
    path_set = set(path)
    lines = []
    for r, row in enumerate(grid):
        chars = []
        for c, value in enumerate(row):
            cell = (r, c)
            if cell == start:
                chars.append("S")
            elif cell == goal:
                chars.append("G")
            elif value == 1:
                chars.append("#")
            elif cell in path_set:
                chars.append("*")
            else:
                chars.append(".")
        lines.append(" ".join(chars))
    return "\n".join(lines)
