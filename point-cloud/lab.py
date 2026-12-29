"""Build the public synthetic scene, or a private offline replay of a PCD pair."""
import argparse
import base64
import json
from pathlib import Path
import shutil

import numpy as np

from analysis import inlier_mask, pcd, register, voxel, write_pcd
from cluster import component_indices, split_ground
from yard import make_yard

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "docs"
DISPLAY_LIMIT = 40000


def encode(values):
    return base64.b64encode(values.tobytes()).decode("ascii")


def pack(xyz):
    """16-bit quantization for rendering only. Error <= half a grid step per axis."""
    xyz = xyz[:, :3]
    origin = xyz.min(0)
    scale = max(float(np.ptp(xyz, axis=0).max()) / 65535, 1e-12)
    return {"origin": origin.tolist(), "scale": scale,
            "data": encode(np.rint((xyz - origin) / scale).clip(0, 65535).astype("<u2"))}


def comparison(source, target, *, synthetic=False, max_steps=100, keep=.8):
    result = []
    for fraction in (1., keep):
        steps, reason = register(source, target, keep=fraction, max_steps=max_steps,
                                 tolerance=1e-12)
        trace = []
        for step in steps:
            frame = {"R": step.rotation.ravel().tolist(), "t": step.translation.tolist(),
                     "nn": step.mse**.5, "fit": step.fit_mse**.5}
            if synthetic:
                # Only this synthetic pair has known correspondences. Ignore the extra wall
                # when scoring the pose, never when finding matches for ordinary ICP.
                errors = step.apply(source[:len(target)]) - target
                frame["paired"] = float(np.sqrt(np.mean(np.sum(errors**2, axis=1))))
            trace.append(frame)
        result.append({"keep": fraction, "stop": reason, "steps": trace})

    def preview(a):
        if len(a) > DISPLAY_LIMIT:
            a = a[np.random.default_rng(42).choice(len(a), DISPLAY_LIMIT, replace=False)]
        return pack(a)

    return {"synthetic": synthetic, "runs": result,
            "source": preview(source), "target": preview(target),
            "counts": [len(source), len(target)]}


def demo():
    source, target, raw = make_yard()
    scene = comparison(source, target, synthetic=True)
    scene["raw"] = pack(raw)
    scene["filters"] = []
    for h in (.12, .24, .4, .65):
        sampled = voxel(raw, h)
        accepted = inlier_mask(sampled)
        scene["filters"].append({"size": h, "cloud": pack(sampled),
                                 "kept": encode(accepted.astype("u1"))})
    floor, objects, plane = split_ground(voxel(target, .14), ground_z=0)
    scene.update(ground=pack(floor), objects=pack(objects), plane=plane.tolist())
    scene["clusters"] = []
    for eps in (.22, .35, .5, .7, .95):
        groups = component_indices(objects, eps, min_points=40, max_points=len(objects))
        labels = np.zeros(len(objects), dtype="<u2")
        boxes = []
        for i, ix in enumerate(groups, start=1):
            labels[ix] = i
            g = objects[ix]
            boxes.append({"lo": g.min(0).tolist(), "hi": g.max(0).tolist(),
                          "center": g.mean(0).tolist(), "count": len(g)})
        scene["clusters"].append({"eps": eps, "labels": encode(labels), "boxes": boxes})
    return scene


def write_scene(folder, data):
    text = json.dumps(data, allow_nan=False, separators=(",", ":"))
    (folder / "scene.js").write_bytes(("window.LAB = " + text + ";\n").encode("utf-8"))


def pair(source, target, folder, keep=.8, max_steps=100):
    """Write both registrations and the viewer into a fresh local directory."""
    if not 0 < keep < 1:
        raise ValueError("Trimmed fraction must be between 0 and 1, exclusive")
    if folder.exists():
        raise FileExistsError(f"Choose a new report folder: {folder}")
    a, b = pcd(source), pcd(target)
    scene = comparison(a, b, keep=keep, max_steps=max_steps)
    folder.mkdir(parents=True, exist_ok=False)
    for asset in ("index.html", "viewer.js", "style.css"):
        shutil.copyfile(WEB / asset, folder / asset)
    write_scene(folder, scene)
    for label, run in zip(("standard", "trimmed"), scene["runs"]):
        final = run["steps"][-1]
        aligned = a.copy()
        aligned[:, :3] = a[:, :3] @ np.reshape(final["R"], (3, 3)).T + final["t"]
        write_pcd(folder / f"{label}.pcd", aligned)
    (folder / "transforms.json").write_text(
        json.dumps(scene["runs"], indent=2, allow_nan=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("demo", help="Rebuild docs/scene.js from synthetic geometry only")
    local = sub.add_parser("pair", help="Create an offline registration report under reports/")
    local.add_argument("source", type=Path)
    local.add_argument("target", type=Path)
    local.add_argument("--name", required=True, help="New folder name, e.g. run-01")
    local.add_argument("--keep", type=float, default=.8)
    local.add_argument("--max-steps", type=int, default=100)
    args = parser.parse_args()
    try:
        if args.command == "demo":
            folder = WEB
            write_scene(folder, demo())
        else:
            reports = ROOT / "reports"
            folder = reports / args.name
            if (not args.name or Path(args.name).name != args.name or
                    folder.resolve().parent != reports or ":" in args.name):
                raise ValueError("Use a single folder name under reports/")
            pair(args.source, args.target, folder, args.keep, args.max_steps)
        print(folder / "index.html")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
