"""Unit tests for A* and Relaxed A*."""

import unittest
from algorithms import astar, relaxed_astar

ALGORITHMS = (astar, relaxed_astar)


class PathPlanningTests(unittest.TestCase):
    def test_open_map_finds_path(self):
        grid = [[0] * 5 for _ in range(5)]
        for algorithm in ALGORITHMS:
            result = algorithm(grid, (0, 0), (4, 4))
            self.assertTrue(result["found"])
            self.assertEqual(result["path"][0], (0, 0))
            self.assertEqual(result["path"][-1], (4, 4))

    def test_obstacle_map_finds_valid_path(self):
        grid = [
            [0, 0, 0, 0, 0],
            [0, 1, 1, 1, 0],
            [0, 0, 0, 1, 0],
            [1, 1, 0, 0, 0],
            [0, 0, 0, 1, 0],
        ]
        for algorithm in ALGORITHMS:
            result = algorithm(grid, (0, 0), (4, 4))
            self.assertTrue(result["found"])
            self.assertEqual(result["path"][0], (0, 0))
            self.assertEqual(result["path"][-1], (4, 4))
            for r, c in result["path"]:
                self.assertEqual(grid[r][c], 0)

    def test_no_path(self):
        grid = [
            [0, 1, 0],
            [1, 1, 0],
            [0, 0, 0],
        ]
        for algorithm in ALGORITHMS:
            result = algorithm(grid, (0, 0), (2, 2))
            self.assertFalse(result["found"])
            self.assertEqual(result["path"], [])

    def test_start_equals_goal(self):
        grid = [[0, 0], [0, 0]]
        for algorithm in ALGORITHMS:
            result = algorithm(grid, (1, 1), (1, 1))
            self.assertTrue(result["found"])
            self.assertEqual(result["path"], [(1, 1)])
            self.assertEqual(result["cost"], 0.0)

    def test_invalid_start_on_obstacle(self):
        grid = [[0, 1], [0, 0]]
        for algorithm in ALGORITHMS:
            with self.assertRaises(ValueError):
                algorithm(grid, (0, 1), (1, 1))

    def test_invalid_non_rectangular_grid(self):
        grid = [[0, 0], [0]]
        for algorithm in ALGORITHMS:
            with self.assertRaises(ValueError):
                algorithm(grid, (0, 0), (1, 0))


if __name__ == "__main__":
    unittest.main()
