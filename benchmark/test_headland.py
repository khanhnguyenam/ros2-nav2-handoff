"""Offline geometric checks. Run after sourcing benchmark/env.sh."""
import ast
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'src/legged_robot_urdf'
sys.path.insert(0, str(PACKAGE / 'scripts'))
from headland_planner import Clearance, turn, remaining_index

CONFIG = yaml.safe_load((PACKAGE / 'config/nav2.yaml').read_text())
MAP = CONFIG['global_costmap']['global_costmap']['ros__parameters']
RADIUS = CONFIG['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']


def plan(spacing, end=6., blocked=False, mirror=1):
    # Two parallel lanes separated by a bed, with an unknown strip beyond the headland.
    y, x = np.mgrid[-3:8:.05, -2:13:.05]
    grid = np.zeros(x.shape, dtype=np.int8)
    grid[(x < end) & (abs(y-spacing/2) < .25)] = 100
    grid[x > (end if blocked else 12.)] = -1
    if mirror < 0:
        grid = grid[::-1]
    field = Clearance(grid, .05, (-2, -3 if mirror > 0 else -8),
                      np.array(ast.literal_eval(MAP['footprint'])), MAP['footprint_padding'])
    path = turn(np.array([0., 0., 0.]), np.array([1., mirror*spacing, np.pi]), RADIUS, field)
    return path, field


class HeadlandTest(unittest.TestCase):
    def test_spacing_and_direction(self):
        for spacing in (2.4, 2.75, 3.5, 4.5):
            for sign in (-1, 1):
                with self.subTest(spacing=spacing, sign=sign):
                    path, field = plan(spacing, mirror=sign)
                    self.assertIsNotNone(path)
                    self.assertGreaterEqual(field(path), 0.)
                    np.testing.assert_allclose(path[-1, :2], [1., sign*spacing])
                    ds = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1)
                    curvature = np.diff(np.unwrap(path[:, 2])) / ds
                    self.assertLessEqual(abs(curvature).max(), 1/RADIUS + 1e-5)

    def test_longer_bed_moves_turn(self):
        # Hold the manoeuvre type fixed. At 2.75 m an offset approach can
        # switch to a forward turn if the longer bed provides enough lead.
        short, _ = plan(2.4, end=4.)
        long, _ = plan(2.4, end=7.)
        self.assertGreater(long[:, 0].max() - short[:, 0].max(), 2.)

    def test_direction_changes(self):
        for spacing, expected in [(2.4, [1, -1, 1]), (3.5, [1])]:
            for side in (-1, 1):
                p, _ = plan(spacing, mirror=side)
                motion = np.diff(p[:, :2], axis=0)
                heading = np.c_[np.cos(p[:-1, 2]), np.sin(p[:-1, 2])]
                sign = np.sign(np.sum(motion * heading, axis=1))
                changes = np.r_[True, np.diff(sign) != 0]
                np.testing.assert_array_equal(sign[changes], expected)
                if -1 in expected:
                    ds = np.linalg.norm(motion[sign < 0], axis=1)
                    self.assertGreaterEqual(ds.sum(), .74)
                    yaw = np.diff(np.unwrap(p[:, 2]))[sign < 0]
                    np.testing.assert_allclose(yaw / (-ds), -side/RADIUS, atol=1e-5)
                    last = np.flatnonzero(abs(np.diff(p[:, 2])) > 1e-6)[-1]+1
                    self.assertGreater(p[last, 0], 6.5)
                    np.testing.assert_allclose(p[last:, 1], side*spacing, atol=.001)

    def test_progress_through_reversals(self):
        p, _ = plan(2.4)
        cursor = 0
        for i in range(0, len(p), 3):
            cursor = remaining_index(p, p[i], cursor)
            self.assertEqual(cursor, i)
        self.assertIsNone(remaining_index(p, p[0], cursor))

    def test_outer_aisle(self):
        from PIL import Image
        with Image.open(PACKAGE / 'maps/gh02_ground_truth.pgm') as image:
            pixels = np.asarray(image)[::-1]
        meta = yaml.safe_load((PACKAGE / 'maps/gh02_ground_truth.yaml').read_text())
        grid = np.where(pixels > 255*(1-meta['free_thresh']), 0, 100)
        field = Clearance(grid, meta['resolution'], meta['origin'][:2],
                          np.array(ast.literal_eval(MAP['footprint'])), MAP['footprint_padding'])
        goal = np.array([16.78, 8.01, np.pi])
        for start in ([2., 0., 0.], [19.5, 0., 0.], [19.5, .06, -.015]):
            with self.subTest(start=start):
                p = turn(np.array(start), goal, RADIUS, field)
                self.assertIsNotNone(p)
                self.assertGreaterEqual(field(p), 0.)
                np.testing.assert_allclose(p[-1], goal)
                d = np.diff(p[:, :2], axis=0)
                ds = np.linalg.norm(d, axis=1)
                self.assertTrue(np.all(ds > 0.))
                self.assertTrue(np.all((d*np.c_[np.cos(p[:-1, 2]), np.sin(p[:-1, 2])]).sum(1) > 0))
                self.assertLessEqual(np.max(abs(np.diff(p[:, 2])/ds)), 1/RADIUS + 1e-5)
                self.assertGreater(p[np.where(abs(np.diff(p[:, 2])) > 1e-6)[0][-1], 0], 21.)

    def test_infeasible_turn(self):
        self.assertIsNone(plan(1.8)[0])
        self.assertIsNone(plan(2.75, blocked=True)[0])


if __name__ == '__main__':
    unittest.main()
