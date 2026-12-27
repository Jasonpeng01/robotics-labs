import unittest

import numpy as np

from analysis import icp, voxel


class GeometryTests(unittest.TestCase):
    def test_voxel_preserves_mean_and_negative_cells(self):
        points = np.array([[.1, 0, 0, 1], [.3, 0, 0, 5], [-.1, 0, 0, 2]])
        np.testing.assert_allclose(voxel(points, 1), [[-.1, 0, 0, 2], [.2, 0, 0, 3]])

    def test_rigid_registration(self):
        source = np.array([[0,0,0], [3,0,0], [0,4,0], [0,0,5], [2,3,1]], dtype=float)
        target = source + [.03, -.04, .01]
        rotation, shift, losses = icp(source, target)
        self.assertLess(losses[-1], losses[0])
        self.assertAlmostEqual(np.linalg.det(rotation), 1)
        np.testing.assert_allclose(source @ rotation.T + shift, target, atol=1e-9)
