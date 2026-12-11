"""Run Dijkstra and A* on three small maps.

Run: python main.py
"""

from algorithms import astar, dijkstra


CASES = [
    (
        'Clear map',
        [
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
        ],
        (0, 0), (3, 4),
    ),
    (
        'Map with walls',
        [
            [0, 0, 0, 0, 0],
            [0, 1, 1, 1, 0],
            [0, 0, 0, 1, 0],
            [1, 1, 0, 0, 0],
            [0, 0, 0, 1, 0],
        ],
        (0, 0), (4, 4),
    ),
    (
        'No path',
        [
            [0, 1, 0],
            [1, 1, 0],
            [0, 0, 0],
        ],
        (0, 0), (2, 2),
    ),
]


def show_map(grid, start, goal, path):
    """Show a map in the terminal using letters and symbols."""
    route = set(path)
    for row in range(len(grid)):
        line = []
        for col in range(len(grid[0])):
            cell = (row, col)
            if cell == start:
                line.append('S')
            elif cell == goal:
                line.append('G')
            elif grid[row][col] == 1:
                line.append('#')
            elif cell in route:
                line.append('*')
            else:
                line.append('.')
        print(' '.join(line))


def main():
    for name, grid, start, goal in CASES:
        print('\n=== ' + name + ' ===')
        for algorithm_name, algorithm in [('Dijkstra', dijkstra), ('A*', astar)]:
            path, cost, checked = algorithm(grid, start, goal)
            print('\n' + algorithm_name)
            print('Cost:', cost if cost is not None else 'No path')
            print('Cells checked:', checked)
            print('Path:', path if path else 'No path')
            show_map(grid, start, goal, path)


if __name__ == '__main__':
    main()
