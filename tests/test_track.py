import random
import unittest
from track_geometry import fit_boundary, centerline
from path_planner import PathPlanner


class TrackTests(unittest.TestCase):
    def test_one_sided_recovery(self):
        for side in (-1, 1):
            edge = [(1, 1.5 * side), (2, 1.5 * side), (3, 1.5 * side)]
            left, right = (edge, []) if side == 1 else ([], edge)
            self.assertEqual(centerline(left, right), [[1, 0], [2, 0], [3, 0]])

    def test_empty_and_duplicate_points(self):
        self.assertEqual(fit_boundary([(1, 2)] * 3), [])
        self.assertEqual(centerline([], []), [])

    def test_outlier(self):
        line = [(1, 1), (2, 1), (3, 1), (4, 1)]
        self.assertEqual(fit_boundary(line + [(2, 2)], rng=random.Random(3)), line)

    def test_unreachable_goal_terminates(self):
        self.assertEqual(PathPlanner([0, 0], [], 1, 2, [4, 0]).a_star(), ([], None))

    def test_detour(self):
        planner = PathPlanner([0, 0], [[1, 0]], 0.6, 4, [2, 0])
        path, _ = planner.a_star()
        self.assertTrue(path)
        self.assertTrue(all(planner.is_safe(p) for p in path))
