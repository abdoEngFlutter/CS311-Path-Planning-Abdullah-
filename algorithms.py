"""Simple grid path finding with Dijkstra and A*.

The grid uses 0 for an open cell and 1 for a wall.
We can move up, down, left, and right. Each move costs 1.
This is a teaching implementation, not a ROS robot simulation.
"""

import heapq


def neighbors(grid, cell):
    """Return open cells next to the given cell."""
    row, col = cell
    rows, cols = len(grid), len(grid[0])
    for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        nr, nc = row + dr, col + dc
        if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0:
            yield (nr, nc)


def make_path(parent, goal):
    """Build a path from start to goal using saved parent cells."""
    path = [goal]
    while path[-1] in parent:
        path.append(parent[path[-1]])
    path.reverse()
    return path


def check_input(grid, start, goal):
    """Check that the map, start, and goal can be used."""
    if not grid or not grid[0] or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError('Grid must be a non-empty rectangle.')
    if any(value not in (0, 1) for row in grid for value in row):
        raise ValueError('Grid cells must be 0 or 1.')
    for name, (row, col) in [('start', start), ('goal', goal)]:
        if not (0 <= row < len(grid) and 0 <= col < len(grid[0])):
            raise ValueError(name + ' is outside the grid.')
        if grid[row][col] == 1:
            raise ValueError(name + ' is inside a wall.')


def dijkstra(grid, start, goal):
    """Find a shortest route, with no guess about the goal."""
    check_input(grid, start, goal)
    queue = [(0, start)]
    cost = {start: 0}
    parent = {}
    visited = set()

    while queue:
        current_cost, cell = heapq.heappop(queue)
        if cell in visited:
            continue
        visited.add(cell)
        if cell == goal:
            return make_path(parent, goal), current_cost, len(visited)
        for next_cell in neighbors(grid, cell):
            new_cost = current_cost + 1
            if new_cost < cost.get(next_cell, float('inf')):
                cost[next_cell] = new_cost
                parent[next_cell] = cell
                heapq.heappush(queue, (new_cost, next_cell))

    return [], None, len(visited)


def manhattan(cell, goal):
    """Count the row and column steps between two cells."""
    return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])


def astar(grid, start, goal):
    """Find a shortest route using the Manhattan distance guess."""
    check_input(grid, start, goal)
    queue = [(manhattan(start, goal), 0, start)]
    cost = {start: 0}
    parent = {}
    visited = set()

    while queue:
        score, current_cost, cell = heapq.heappop(queue)
        if cell in visited:
            continue
        visited.add(cell)
        if cell == goal:
            return make_path(parent, goal), current_cost, len(visited)
        for next_cell in neighbors(grid, cell):
            new_cost = current_cost + 1
            if new_cost < cost.get(next_cell, float('inf')):
                cost[next_cell] = new_cost
                parent[next_cell] = cell
                new_score = new_cost + manhattan(next_cell, goal)
                heapq.heappush(queue, (new_score, new_cost, next_cell))

    return [], None, len(visited)
