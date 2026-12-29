"""Point cloud I/O, filtering and point-to-point ICP. Coordinates are in metres."""
import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def points(a, minimum=1):
    # Preserve float32 voxel boundaries in native KITTI frames.
    a = np.asarray(a)
    if a.dtype != np.float32:
        a = a.astype(float, copy=False)
    if a.ndim != 2 or a.shape[0] < minimum or a.shape[1] < 3:
        raise ValueError(f"Expected at least {minimum} rows of XYZ points")
    if not np.isfinite(a).all():
        raise ValueError("Point cloud contains NaN or infinity")
    return a


def pcd(f):
    """Read PCD 0.7 (ASCII or uncompressed little-endian binary), returning XYZ[I]."""
    header = {}
    with Path(f).open("rb") as stream:
        for line in stream:
            fields = line.decode("ascii").split("#", 1)[0].split()
            if fields:
                key = fields[0].upper()
                header[key] = fields[1:]
                if key == "DATA":
                    break
        try:
            names = [s.lower() for s in header["FIELDS"]]
            sizes = list(map(int, header["SIZE"]))
            types = header["TYPE"]
            counts = list(map(int, header.get("COUNT", [1] * len(names))))
            mode = header["DATA"][0].lower()
            n = int(header["POINTS"][0]) if "POINTS" in header else (
                int(header["WIDTH"][0]) * int(header.get("HEIGHT", [1])[0]))
        except (KeyError, IndexError, ValueError) as exc:
            raise ValueError("Missing or invalid PCD header") from exc
        if (len(set(names)) != len(names) or not all(k in names for k in "xyz")
                or not len(names) == len(sizes) == len(types) == len(counts)
                or min(counts) < 1 or n < 1):
            raise ValueError("Invalid PCD field layout or point count")
        wanted = ["x", "y", "z"] + (["intensity"] if "intensity" in names else [])
        if any(counts[names.index(k)] != 1 for k in wanted):
            raise ValueError("XYZ and intensity must be scalar fields")
        if mode == "ascii":
            data = np.loadtxt(stream, ndmin=2)
            if data.shape != (n, sum(counts)):
                raise ValueError("ASCII PCD shape does not match header")
            offsets = np.cumsum([0] + counts[:-1])
            return points(data[:, [offsets[names.index(k)] for k in wanted]])
        if mode != "binary":
            raise ValueError(f"Unsupported PCD encoding: {mode}")
        layout = []
        for key, kind, size, count in zip(names, types, sizes, counts):
            if kind not in ("F", "I", "U") or size not in ((4, 8) if kind == "F" else (1, 2, 4, 8)):
                raise ValueError("Unsupported PCD binary type or size")
            layout.append((key, f"<{kind.lower()}{size}", (count,)))
        raw = stream.read()
        dtype = np.dtype(layout)
        if len(raw) != dtype.itemsize * n:
            raise ValueError("Binary PCD length does not match header")
        data = np.frombuffer(raw, dtype=dtype)
        return points(np.column_stack([data[k] for k in wanted]).astype(float))


def write_pcd(path, cloud):
    a = points(cloud)
    if a.shape[1] not in (3, 4):
        raise ValueError("Expected XYZ or XYZI")
    fields = "x y z" + (" intensity" if a.shape[1] == 4 else "")
    header = "\n".join(["VERSION 0.7", f"FIELDS {fields}", "SIZE" + " 4" * a.shape[1],
                        "TYPE" + " F" * a.shape[1], "COUNT" + " 1" * a.shape[1],
                        f"WIDTH {len(a)}", "HEIGHT 1", "VIEWPOINT 0 0 0 1 0 0 0",
                        f"POINTS {len(a)}", "DATA ascii"])
    np.savetxt(path, a, fmt="%.10g", header=header, comments="")


def voxel(a, h):
    """Compute a centroid per occupied voxel, averaging extra features as well."""
    a = points(a)
    if not np.isfinite(h) or h <= 0:
        raise ValueError("Voxel size must be finite and positive")
    key = np.floor(a[:, :3] / h)
    if not np.isfinite(key).all():
        raise ValueError("Voxel size too small for these coordinates")
    _, ix, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(ix.ravel(), weights=x) / cnt for x in a.T])


def inlier_mask(a, neighbors=20, sigma=1.0):
    """Exclude isolated points using mean neighbour distances."""
    xyz = points(a)[:, :3]
    if not isinstance(neighbors, int) or neighbors < 1 or not np.isfinite(sigma) or sigma < 0:
        raise ValueError("Invalid neighbour count or sigma")
    if len(xyz) == 1:
        return np.ones(1, dtype=bool)
    distances = cKDTree(xyz).query(xyz, k=min(neighbors + 1, len(xyz)))[0]
    means = distances[:, 1:].mean(axis=1)
    return means <= means.mean() + sigma * means.std()


@dataclass(frozen=True)
class Step:
    rotation: np.ndarray
    translation: np.ndarray
    mse: float           # all nearest-neighbour distances, comparable across runs
    fit_mse: float       # objective on the retained fraction only

    def apply(self, cloud):
        return np.asarray(cloud)[:, :3] @ self.rotation.T + self.translation


def register(source, target, *, keep=1.0, max_steps=250, tolerance=1e-18):
    """Return the initial pose and each evaluated ICP update, plus its stopping reason."""
    a = points(source, 3)[:, :3].astype(float, copy=False)
    b = points(target, 3)[:, :3].astype(float, copy=False)
    if not 0 < keep <= 1 or not isinstance(max_steps, int) or max_steps < 1:
        raise ValueError("Expected 0 < keep <= 1 and a positive iteration limit")
    if not np.isfinite(tolerance) or tolerance < 0:
        raise ValueError("Invalid tolerance")
    count = int(np.ceil(len(a) * keep))
    if count < 3:
        raise ValueError("Keep at least three source points")
    tree = cKDTree(b)
    rotation, translation = np.eye(3), np.zeros(3)
    history = []
    for iteration in range(max_steps + 1):
        aligned = a @ rotation.T + translation
        dist, idx = tree.query(aligned)
        selected = (slice(None) if count == len(a)
                    else np.argpartition(dist, count - 1)[:count])
        step = Step(rotation, translation, float(np.mean(dist**2)),
                    float(np.mean(dist[selected]**2)))
        history.append(step)
        if iteration and abs(history[-2].fit_mse - step.fit_mse) <= tolerance:
            return history, "tolerance"
        if iteration == max_steps:
            return history, "limit"
        x, y = aligned[selected], b[idx[selected]]
        cx, cy = x.mean(axis=0), y.mean(axis=0)
        u, singular, vt = np.linalg.svd((x - cx).T @ (y - cy))
        if singular[1] <= np.finfo(float).eps * 3 * singular[0]:
            raise ValueError("Degenerate correspondences. Check overlap and initial pose.")
        # Enforce a proper rotation even when measurements are coplanar.
        if np.linalg.det(vt.T @ u.T) < 0:
            vt[-1] *= -1
        delta = vt.T @ u.T
        rotation = delta @ rotation
        translation = delta @ (translation - cx) + cy


def icp(a, b):
    """Original ROS lab interface. The last MSE matches the returned transform."""
    steps, _ = register(a, b)
    return steps[-1].rotation, steps[-1].translation, np.array([s.mse for s in steps])


def analyze(base):
    base = Path(base)
    m = pcd(base / "autoware-230531.pcd")
    for h in (.2, .5, 1.):
        v = voxel(m, h)
        z = v[inlier_mask(v)]
        print(f"voxel={h:g} m   sampled={len(v)}   clean={len(z)}   kept={len(z)/len(m):.2%}")
        if h == .5:
            np.savez("map.npz", raw=m, sampled=v, clean=z)
            write_pcd("map_filtered.pcd", z)
    a, b = (pcd(base / name)[:, :3] for name in ("source (1).pcd", "target (1).pcd"))
    R, t, hist = icp(a, b)
    print("R", R, "t", t, "steps", len(hist) - 1, "rmse", np.sqrt(hist[[0, -1]]),
          "det", np.linalg.det(R))
    np.savez("icp.npz", a=a, b=b, R=R, t=t, hist=hist)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Reproduce the original ROS lab outputs")
    parser.add_argument("inputs", type=Path, help="Directory with the three PCD files")
    analyze(parser.parse_args().inputs)
