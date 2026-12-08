"""Offline tests of the initial-pose cup rim search; synthetic depth, no ROS graph or robot commands."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_wrist_cup_check import box_depth, look_at
from wrist_cup_geometry import expected_cup_depth, pixel_rays, table_cup_rim

K = (240.0, 240.0, 240.0, 135.0)
SHAPE = (270, 480)
TABLE_Z = 0.725
CUP_HEIGHT = 0.135
NEAR, FAR = 0.15, 0.6
WORKSPACE = [0.25, 0.9, -0.1, 0.6]
RIM = np.array([0.45, 0.20, TABLE_Z + CUP_HEIGHT])
# Left wrist at the initial pose: above and behind the cup, about 0.37 m from the rim.
ORIGIN = np.array([0.20, 0.25, TABLE_Z + 0.40])
ROTATION = look_at(ORIGIN, RIM)
# Cup-height object whose front is at ~0.56 m and back past the 0.6 m depth limit.
CLIPPED_BOX = (np.array([0.79, 0.26, TABLE_Z]), np.array([0.87, 0.36, TABLE_Z + 0.17]))
# Cup-sized object fully inside the depth range: a real second candidate.
FULL_BOX = (np.array([0.55, 0.40, TABLE_Z]), np.array([0.63, 0.48, TABLE_Z + 0.15]))


def render(boxes, noise=0.0015, seed=5):
    """Full-resolution depth: table, the cup at RIM, and the given boxes."""
    rays = pixel_rays(SHAPE, K, ROTATION, step=1)
    with np.errstate(divide="ignore", invalid="ignore"):
        table = (TABLE_Z - ORIGIN[2]) / rays[:, 2]
    depth = np.where(table > 0, table, np.nan)
    cup, _ = expected_cup_depth(ORIGIN, rays, RIM)
    depth = np.fmin(depth, cup)
    for low, high in boxes:
        depth = np.fmin(depth, box_depth(ORIGIN, rays, low, high))
    depth += np.random.default_rng(seed).normal(0, noise, len(depth))
    return depth.reshape(SHAPE)


def locate(boxes, far=FAR):
    meters = render(boxes)
    with np.errstate(invalid="ignore"):
        keep = np.isfinite(meters) & (meters >= NEAR) & (meters <= FAR)
    return table_cup_rim(meters, keep, K, ROTATION, ORIGIN, TABLE_Z, CUP_HEIGHT, WORKSPACE,
                         0.045, 0.005, far=far)


class TableCupRimTest(unittest.TestCase):
    def test_single_cup(self):
        fit, detail, regions = locate([])
        self.assertIsNotNone(fit, detail)
        self.assertEqual(len(regions), 1)
        np.testing.assert_allclose(fit["center"][:2], RIM[:2], atol=0.006)

    def test_depth_clipped_object_is_ignored(self):
        # Without the far-limit rule the clipped slice is a second candidate.
        _, detail, _ = locate([CLIPPED_BOX], far=None)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)
        fit, detail, regions = locate([CLIPPED_BOX])
        self.assertIsNotNone(fit, detail)
        self.assertEqual(len(regions), 1)
        np.testing.assert_allclose(fit["center"][:2], RIM[:2], atol=0.006)

    def test_full_second_object_stays_ambiguous(self):
        fit, detail, _ = locate([FULL_BOX])
        self.assertIsNone(fit)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)

    def test_clipped_count_in_detail(self):
        fit, detail, _ = locate([CLIPPED_BOX, FULL_BOX])
        self.assertIsNone(fit)
        self.assertTrue(detail.startswith("AMBIGUOUS: 2"), detail)
        self.assertIn("1 depth-clipped ignored", detail)


if __name__ == "__main__":
    unittest.main()
