"""Simple automated tests. Run: python -m unittest -v"""

import unittest
from algorithms import astar, dijkstra


class PathTests(unittest.TestCase):
    def run_both(self, grid, start, goal, expected_cost):
        for function in (dijkstra, astar):
            with self.subTest(function=function.__name__):
                path, cost, checked = function(grid, start, goal)
                self.assertEqual(cost, expected_cost)
                self.assertGreaterEqual(checked, 1)
                if expected_cost is None:
                    self.assertEqual(path, [])
                else:
                    self.assertEqual(path[0], start)
                    self.assertEqual(path[-1], goal)
                    self.assertEqual(len(path) - 1, expected_cost)
                    for r, c in path:
                        self.assertEqual(grid[r][c], 0)
                    for a, b in zip(path, path[1:]):
                        self.assertEqual(abs(a[0]-b[0]) + abs(a[1]-b[1]), 1)

    def test_clear_map(self):
        self.run_both([[0, 0, 0], [0, 0, 0], [0, 0, 0]], (0, 0), (2, 2), 4)

    def test_walls(self):
        self.run_both([[0, 1, 0], [0, 1, 0], [0, 0, 0]], (0, 0), (2, 2), 4)

    def test_no_path(self):
        self.run_both([[0, 1, 0], [1, 1, 0], [0, 0, 0]], (0, 0), (2, 2), None)

    def test_same_start_and_goal(self):
        self.run_both([[0, 0], [0, 0]], (0, 0), (0, 0), 0)

    def test_bad_map(self):
        for function in (dijkstra, astar):
            with self.assertRaises(ValueError):
                function([[0, 1], [0]], (0, 0), (1, 0))

    def test_start_is_wall(self):
        for function in (dijkstra, astar):
            with self.assertRaises(ValueError):
                function([[1, 0]], (0, 0), (0, 1))


if __name__ == '__main__':
    unittest.main()
