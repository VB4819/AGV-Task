import unittest

from AGVtask12 import CBS
from pathfinding import Grid, a_star_search


class PathfindingTests(unittest.TestCase):
    def test_a_star_returns_shortest_four_direction_path(self):
        grid = Grid(3, 3, obstacles={(1, 1)})

        path = a_star_search(grid, (0, 0), (2, 2))

        self.assertIsNotNone(path)
        self.assertEqual(len(path) - 1, 4)
        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (2, 2))
        for first, second in zip(path, path[1:]):
            self.assertEqual(
                abs(first[0] - second[0]) + abs(first[1] - second[1]),
                1,
            )

    def test_a_star_reports_unreachable_destination(self):
        grid = Grid(3, 3, obstacles={(1, 0), (1, 1), (1, 2)})

        self.assertIsNone(a_star_search(grid, (0, 0), (2, 0)))

    def test_cbs_resolves_vertex_conflicts(self):
        grid = Grid(3, 3)
        agents = [
            (1, (1, 0), (1, 2)),
            (2, (0, 1), (2, 1)),
        ]

        paths = CBS(grid, agents).find_path()

        self.assertIsNotNone(paths)
        self.assert_conflict_free(paths)
        self.assertEqual(paths[1][0], agents[0][1])
        self.assertEqual(paths[1][-1], agents[0][2])
        self.assertEqual(paths[2][0], agents[1][1])
        self.assertEqual(paths[2][-1], agents[1][2])
        self.assertEqual(sum(len(path) - 1 for path in paths.values()), 5)

    def test_cbs_resolves_edge_swaps(self):
        grid = Grid(2, 3)
        agents = [
            (1, (0, 0), (0, 1)),
            (2, (0, 1), (0, 0)),
        ]

        paths = CBS(grid, agents).find_path()

        self.assertIsNotNone(paths)
        self.assert_conflict_free(paths)
        self.assertEqual(sum(len(path) - 1 for path in paths.values()), 4)

    def assert_conflict_free(self, paths):
        last_time = max(len(path) - 1 for path in paths.values())
        for time in range(last_time + 1):
            positions = [
                path[min(time, len(path) - 1)]
                for path in paths.values()
            ]
            self.assertEqual(len(positions), len(set(positions)))

        for time in range(last_time):
            for first_path, second_path in (
                (paths[first_id], paths[second_id])
                for first_id in paths
                for second_id in paths
                if first_id < second_id
            ):
                first_start = first_path[min(time, len(first_path) - 1)]
                first_end = first_path[min(time + 1, len(first_path) - 1)]
                second_start = second_path[min(time, len(second_path) - 1)]
                second_end = second_path[min(time + 1, len(second_path) - 1)]
                self.assertFalse(
                    first_start != first_end
                    and first_start == second_end
                    and first_end == second_start
                )


if __name__ == "__main__":
    unittest.main()
