"""Run A* and Relaxed A* on the sample grid maps."""

from algorithms import astar, relaxed_astar, draw_map

MAPS = [
    (
        "Open map",
        [
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
            [0, 0, 0, 0, 0],
        ],
        (0, 0),
        (4, 4),
    ),
    (
        "Map with obstacles",
        [
            [0, 0, 0, 0, 0, 0],
            [0, 1, 1, 1, 0, 0],
            [0, 0, 0, 1, 0, 0],
            [1, 1, 0, 0, 0, 0],
            [0, 0, 0, 1, 0, 0],
            [0, 0, 0, 0, 0, 0],
        ],
        (0, 0),
        (5, 5),
    ),
    (
        "No path",
        [
            [0, 1, 0],
            [1, 1, 0],
            [0, 0, 0],
        ],
        (0, 0),
        (2, 2),
    ),
]


def show_result(name, algorithm_name, result, grid, start, goal):
    print(f"\n{algorithm_name}")
    if result["found"]:
        print(f"Path cost: {result['cost']:.3f}")
        print(f"Expanded cells: {result['expanded_cells']}")
        print(f"Path: {result['path']}")
        print(draw_map(grid, start, goal, result["path"]))
    else:
        print("Path: No path")
        print(f"Expanded cells: {result['expanded_cells']}")
        print(draw_map(grid, start, goal, []))


def main():
    for name, grid, start, goal in MAPS:
        print(f"\n=== {name} ===")
        show_result(name, "A*", astar(grid, start, goal), grid, start, goal)
        show_result(name, "Relaxed A*", relaxed_astar(grid, start, goal), grid, start, goal)


if __name__ == "__main__":
    main()
