"""Tests use generated geometry or temporary files only."""
import base64
import json
from pathlib import Path
import struct
import tempfile
import unittest

import numpy as np
from scipy.spatial import cKDTree

from analysis import inlier_mask, pcd, register, voxel, write_pcd
from cluster import cluster, group_obstacles, split_ground
from lab import WEB, demo, pack, pair


class PCDTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.dir = Path(temp.name)
        self.file = self.dir / "scan.pcd"

    def test_ascii_round_trip_keeps_single_row_and_intensity(self):
        for data in ([[1, -1, .25]], [[1, 2, 3, .5], [-1, 2, 3, 1]]):
            write_pcd(self.file, data)
            np.testing.assert_allclose(pcd(self.file), data)

    def test_nonstandard_binary_order_counts_and_types(self):
        header = (b"# example\r\nFIELDS normal z intensity y x\r\nSIZE 4 4 2 4 8\r\n"
                  b"TYPE F F U I F\r\nCOUNT 3 1 1 1 1\r\nWIDTH 1\r\nHEIGHT 1\r\nDATA binary\r\n")
        self.file.write_bytes(header + struct.pack("<4fHid", 1, 0, 0, 8.5, 25, -4, .125))
        np.testing.assert_equal(pcd(self.file), [[.125, -4, 8.5, 25]])

    def test_malformed_data_is_rejected(self):
        header = b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\n"
        for body in (b"DATA binary\n123", b"DATA binary_compressed\n",
                     b"DATA ascii\n1 2\n", b"DATA ascii\nnan 1 2\n",
                     b"DATA ascii\n1 2 3\n4 5 6\n"):
            self.file.write_bytes(header + body)
            with self.subTest(body=body), self.assertRaises(ValueError):
                pcd(self.file)

    def test_pair_report_does_not_overwrite_or_lose_intensity(self):
        data = np.array([[0,0,0,4], [1,0,0,3], [0,1,0,2], [0,0,1,1], [1,1,1,0.]])
        target, folder = self.dir / "target.pcd", self.dir / "view"
        write_pcd(self.file, data)
        write_pcd(target, data[:, :3] + .025)
        pair(self.file, target, folder)
        self.assertTrue((folder / "index.html").is_file())
        self.assertNotIn(str(self.dir), (folder / "scene.js").read_text(encoding="utf8"))
        for name in ("standard", "trimmed"):
            aligned = pcd(folder / (name + ".pcd"))
            np.testing.assert_allclose(aligned[:, :3], data[:, :3]+.025, atol=1e-9)
            np.testing.assert_equal(aligned[:, 3], data[:, 3])
        with self.assertRaises(FileExistsError):
            pair(self.file, target, folder)


class AlgorithmTests(unittest.TestCase):
    def test_float32_bin_edges_match_kitti_pipeline(self):
        # 0.12f is slightly smaller than 0.12 in float64.
        a = np.array([[.119, 0, 0], [.12, 0, 0]], dtype=np.float32)
        self.assertEqual(len(voxel(a, .12)), 2)

    def test_bad_parameters(self):
        a = np.eye(3)
        for x in (np.inf, np.nan, 0, -.1):
            with self.subTest(x=x), self.assertRaises(ValueError):
                voxel(a, x)
        for params in ({"keep": .3}, {"keep": 2}, {"max_steps": 0}, {"tolerance": -1}):
            with self.subTest(params=params), self.assertRaises(ValueError):
                register(a, a, **params)

    def test_small_cloud_and_isolated_return(self):
        self.assertTrue(inlier_mask([[0, 0, 1]])[0])
        a = np.vstack([np.zeros((8, 3)), [0, 0, 9]])
        self.assertEqual(inlier_mask(a).tolist(), [True]*8 + [False])

    def test_missing_ground_and_degenerate_registration(self):
        a = np.column_stack((np.arange(12), np.zeros((12, 2))))
        with self.assertRaisesRegex(ValueError, "Degenerate"):
            register(a, a)
        with self.assertRaisesRegex(ValueError, "ground"):
            split_ground(a)
        with self.assertRaisesRegex(ValueError, "stable"):
            split_ground(a, ground_z=0)
        with self.assertRaises(ValueError):
            cluster(np.empty((0, 4)))

    def test_clean_plane_and_different_connection_radii(self):
        a = np.array([[x, y, .01*x] for x in range(6) for y in range(6)])
        ground, obs, plane = split_ground(a, ground_z=0)
        self.assertEqual(len(ground), len(a))
        np.testing.assert_allclose(plane, [.01, 0, 0], atol=1e-10)
        self.assertEqual(group_obstacles(obs, .3), [])
        b = np.array([[0,0,1], [.1,0,1], [.5,0,1], [.6,0,1]])
        self.assertEqual(len(group_obstacles(b, .2, min_points=2)), 2)
        self.assertEqual(len(group_obstacles(b, .5, min_points=2)), 1)

    def test_last_error_matches_last_pose_at_iteration_limit(self):
        a = np.random.default_rng(1).normal(size=(50, 3))
        b = a[5:] + [.12, 0, .2]
        steps, stop = register(a, b, max_steps=1)
        self.assertEqual(stop, "limit")
        self.assertEqual(len(steps), 2)
        distances = cKDTree(b).query(steps[-1].apply(a))[0]
        self.assertAlmostEqual(steps[-1].mse, np.mean(distances**2))

    def test_trimmed_fit_recovers_transform_with_clutter(self):
        rng = np.random.default_rng(4)
        a = rng.normal(size=(400, 3))
        angle = .08
        c, s = np.cos(angle), np.sin(angle)
        rotation = np.array([[c,-s,0], [s,c,0], [0,0,1]])
        target = a @ rotation.T + [.05, -.08, .04]
        noisy = np.vstack([a, rng.uniform(5, 10, size=(100,3))])
        steps, reason = register(noisy, rng.permutation(target), keep=.8)
        self.assertEqual(reason, "tolerance")
        self.assertLessEqual(np.max(np.diff([x.fit_mse for x in steps])), 1e-12)
        self.assertAlmostEqual(np.linalg.det(steps[-1].rotation), 1)
        np.testing.assert_allclose(steps[-1].apply(a), target, atol=1e-10)


class DemoTests(unittest.TestCase):
    def test_quantization(self):
        a = np.random.default_rng(1).normal(size=(47, 3))
        p = pack(a)
        q = np.frombuffer(base64.b64decode(p["data"]), "<u2").reshape(-1, 3)
        restored = q*p["scale"] + p["origin"]
        np.testing.assert_allclose(restored, a, atol=p["scale"]*.51, rtol=0)

    def test_public_scene_matches_python_experiment(self):
        cached = json.loads((WEB / "scene.js").read_text(encoding="utf8")
                            .removeprefix("window.LAB = ").rstrip(";\n"))
        data = demo()
        self.assertTrue(cached["synthetic"])
        self.assertEqual(cached["counts"], data["counts"])
        self.assertEqual(cached["target"]["data"], data["target"]["data"])
        self.assertEqual(cached["source"]["data"], data["source"]["data"])
        for group in ("filters", "clusters"):
            self.assertEqual(len(cached[group]), len(data[group]))
        for saved, run in zip(cached["runs"], data["runs"]):
            self.assertEqual(saved["keep"], run["keep"])
            for key in ("paired", "fit", "nn"):
                self.assertAlmostEqual(saved["steps"][-1][key], run["steps"][-1][key], places=5)
        plain, trimmed = (x["steps"][-1]["paired"] for x in data["runs"])
        self.assertLess(trimmed, .05)
        self.assertLess(trimmed, plain/5)
        self.assertEqual([len(x["boxes"]) for x in data["clusters"]], [8, 8, 6, 5, 3])
        for f in data["filters"]:
            mask = base64.b64decode(f["kept"])
            self.assertEqual(len(mask)*6, len(base64.b64decode(f["cloud"]["data"])))
            self.assertTrue(0 < sum(mask) < len(mask))
