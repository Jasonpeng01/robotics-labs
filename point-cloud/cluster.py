"""Seeded ground-plane estimation and radius-connected obstacle clusters."""
import argparse

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from analysis import points, voxel


def split_ground(xyz, *, ground_z=-1.775, seed=123):
    """Estimate z = ax + by + c from a narrow band around sensor ground height."""
    xyz = points(xyz, 3)[:, :3]
    candidates = xyz[np.abs(xyz[:, 2] - ground_z) < .425]
    if len(candidates) < 3:
        raise ValueError("Too few ground candidates. Check ground_z and the sensor frame.")
    rng = np.random.RandomState(seed)
    best = 0
    for _ in range(180):
        p, q, r = candidates[rng.choice(len(candidates), 3, replace=False)]
        normal = np.cross(q - p, r - p)
        if abs(normal[2]) < 1e-8:
            continue
        normal /= np.linalg.norm(normal)
        if abs(normal[2]) < .97:
            continue
        mask = np.abs((xyz - p) @ normal) < .15
        count = int(mask.sum())
        if count > best:
            best, ground = count, xyz[mask]
    if best < 3:
        raise ValueError("No stable ground plane. Check ground_z and the sensor frame.")
    design = np.c_[ground[:, :2], np.ones(len(ground))]
    plane, _, rank, _ = np.linalg.lstsq(design, ground[:, 2], rcond=None)
    if rank < 3:
        raise ValueError("Ground samples are collinear")
    heights = xyz[:, 2] - xyz[:, :2] @ plane[:2] - plane[2]
    return xyz[heights <= .18], xyz[heights > .18], plane


def component_indices(obs, eps, *, min_points=15, max_points=3000):
    """Group by Euclidean connectivity. Sizes apply after voxel sampling."""
    if not np.isfinite(eps) or eps <= 0 or not 1 <= min_points <= max_points:
        raise ValueError("Invalid clustering parameters")
    if len(obs) < min_points:
        return []
    pairs = cKDTree(obs).query_pairs(eps, output_type="ndarray")
    edges = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                       shape=(len(obs), len(obs)))
    _, labels = connected_components(edges, directed=False)
    groups = [np.flatnonzero(labels == i) for i, size in enumerate(np.bincount(labels))
              if min_points <= size <= max_points]
    return sorted(groups, key=lambda ix: np.linalg.norm(obs[ix].mean(axis=0)))


def group_obstacles(obs, eps, **kwargs):
    return [obs[ix] for ix in component_indices(obs, eps, **kwargs)]


def cluster(raw, eps=.48):
    """Original KITTI region, return signature and thresholds used by view_lab.py."""
    raw = points(raw, 3)
    roi = raw[(raw[:, 0] < 40) & (raw[:, 0] > 1) & (abs(raw[:, 1]) < 12)
              & (raw[:, 2] < 2.5) & (raw[:, 2] > -3)]
    if len(roi) < 3:
        raise ValueError("Too few points in the KITTI region of interest")
    a = voxel(roi, .12)[:, :3]
    floor, obs, plane = split_ground(a)
    groups = group_obstacles(obs, eps)
    return floor, obs, groups, (len(raw), len(roi), len(a), len(obs), len(groups)), plane


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Group a KITTI frame (little-endian XYZI)")
    parser.add_argument("frame", nargs="?", default="000008.bin")
    args = parser.parse_args()
    data = np.fromfile(args.frame, "<f4").reshape(-1, 4)
    for radius in (.35, .48, .65):
        _, _, objects, counts, coefficients = cluster(data, radius)
        print(radius, counts, coefficients)
        if radius == .48:
            for i, g in enumerate(objects, 1):
                print(i, len(g), g.mean(0).round(2), np.ptp(g, axis=0).round(2),
                      round(np.linalg.norm(g.mean(0)), 2))
