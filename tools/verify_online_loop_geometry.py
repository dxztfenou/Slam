"""Cross-check admitted online and batch edges against raw RGB matches and XYZ.

No proposal, odometry or optimized pose participates in choosing RGB matches.
Nearby captures within each endpoint window can rescue low-texture anchor views.
They must be registered back to the anchors using their own RGB matches. An edge
without consistent independent evidence remains inconclusive.
"""

import argparse
import csv
from functools import lru_cache
import json
import os
from pathlib import Path
import re

os.environ.setdefault("OPENCV_IO_ENABLE_OPENEXR", "1")
import cv2
import numpy as np

EDGE = re.compile(r"TRACKING_V3_(ONLINE_EDGE|BATCH_END_LOOP_EDGE) [^\r\n]*?"
                  r"anchorFrame=(\d+) currentFrame=(\d+)[^\r\n]*?anchorFromCurrent=([\d.eE,+-]+)")


@lru_cache(maxsize=96)
def features(folder):
    xyz = cv2.imread(str(folder / "0.exr"), cv2.IMREAD_UNCHANGED)
    gray = cv2.imread(str(folder / "2.png"), cv2.IMREAD_GRAYSCALE)
    if xyz is None or gray is None or xyz.shape != (*gray.shape, 3):
        raise ValueError(f"Cannot read XYZ and RGB in {folder}")
    valid = (np.isfinite(xyz).all(axis=2) & (xyz[:, :, 2] > 0)).astype(np.uint8) * 255
    mask = cv2.erode(valid, np.ones((7, 7), np.uint8))
    enhanced = cv2.createCLAHE(2.0, (8, 8)).apply(gray)
    keys, desc = cv2.SIFT_create(1200, 3, 0.008).detectAndCompute(enhanced, mask)
    xy = np.rint([key.pt for key in keys]).astype(int).reshape(-1, 2)
    return xyz[xy[:, 1], xy[:, 0]].astype(float), desc


def ratio_matches(a, b):
    if a is None or b is None or len(a) < 2 or len(b) < 2:
        return {}
    return {m.queryIdx: m.trainIdx for m, n in cv2.BFMatcher().knnMatch(a, b, k=2)
            if m.distance < 0.77 * n.distance}


def rigid(p, q):
    """Row-vector transform from p to q."""
    a, b = p.mean(axis=0), q.mean(axis=0)
    u, _, vt = np.linalg.svd((p - a).T @ (q - b))
    u[:, -1] *= np.linalg.det(u @ vt)
    r = u @ vt
    return r, b - a @ r


def rgb_pairs(root, anchor, current):
    a_xyz, a = features(root / str(anchor))
    c_xyz, c = features(root / str(current))
    reverse = ratio_matches(c, a)
    pairs = [(u, v) for u, v in ratio_matches(a, c).items() if reverse.get(v) == u]
    ij = np.asarray(pairs, dtype=int).reshape(-1, 2)
    return c_xyz[ij[:, 1]], a_xyz[ij[:, 0]]


def inliers(p, q):
    if len(p) < 12:
        return np.zeros(len(p), dtype=bool)
    rng = np.random.default_rng(51409)
    best = np.zeros(len(p), dtype=bool)
    best_score = (0, 0.0)
    for _ in range(700):
        sample = rng.choice(len(p), 3, replace=False)
        r, t = rigid(p[sample], q[sample])
        d = np.linalg.norm(p @ r + t - q, axis=1)
        mask = d < 0.25
        if not mask.any():
            continue
        score = mask.sum(), -np.median(d[mask])
        if score > best_score:
            best, best_score = mask, score
    if best.sum() >= 12:
        r, t = rigid(p[best], q[best])
        best = np.linalg.norm(p @ r + t - q, axis=1) < 0.25
    return best


def matrix(parameters):
    t = np.array(parameters[:3])
    x, y, z, w = np.asarray(parameters[3:]) / np.linalg.norm(parameters[3:])
    r = np.array([[1 - 2*(y*y + z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1 - 2*(x*x + z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1 - 2*(x*x + y*y)]])
    return r.T, t


@lru_cache(maxsize=512)
def independent_pairs(root, anchor, current):
    if not all((root / str(i) / "0.exr").is_file() and (root / str(i) / "2.png").is_file()
               for i in (anchor, current)):
        return {"textureMatches": 0, "independentInliers": 0}, None
    p, q = rgb_pairs(root, anchor, current)
    valid = inliers(p, q)
    n = int(valid.sum())
    result = {"textureMatches": len(p), "independentInliers": n}
    if n < 12 or n / len(valid) < 0.45:
        return result, None
    p, q = p[valid], q[valid]
    for points in (p, q):
        centered = points - points.mean(axis=0)
        basis = np.linalg.svd(centered, full_matrices=False)[2]
        spans = np.ptp(centered @ basis.T, axis=0)
        if spans[0] < 3.0 or spans[1] < 1.5:
            return result, None
    result["pcaSpansMm"] = spans.tolist()
    return result, (p, q)


@lru_cache(maxsize=128)
def window_to_anchor(root, anchor, window):
    poses = {anchor: (np.eye(3), np.zeros(3))}
    for view in range(anchor + 1, anchor + window):
        _, points = independent_pairs(root, anchor, view)
        if points is not None:
            poses[view] = rigid(*points)
    return poses


def measure(points, parameters, optimized, anchor, current):
    p, q = points
    r, t = matrix(parameters)
    d = np.linalg.norm(p @ r + t - q, axis=1)
    s = float(np.quantile(d, 0.95))
    result = {"p95Mm": s, "medianMm": float(np.median(d)),
              "status": "supported" if s <= 0.35 else "contradicted" if s > 1.0 else "inconclusive"}
    if anchor in optimized and current in optimized:
        ra, ta = optimized[anchor]
        rc, tc = optimized[current]
        result["finalPosePairP95Mm"] = float(np.quantile(np.linalg.norm(p @ rc + tc - (q @ ra + ta), axis=1), 0.95))
    return result


def verify(root, anchor, current, parameters, optimized, window):
    evidence, direct = independent_pairs(root, anchor, current)
    result = {"anchor": anchor, "current": current, **evidence, "status": "inconclusive"}
    if direct is not None:
        result.update(measure(direct, parameters, optimized, anchor, current))
        if result["status"] != "inconclusive":
            return result
    if window <= 1:
        return result

    checks = []
    for a, (ra, ta) in window_to_anchor(root, anchor, window).items():
        for c, (rc, tc) in window_to_anchor(root, current, window).items():
            if (a, c) == (anchor, current):
                continue
            evidence, points = independent_pairs(root, a, c)
            if points is None:
                continue
            p, q = points
            measured = measure((p @ rc + tc, q @ ra + ta), parameters, optimized, anchor, current)
            checks.append({"anchorView": a, "currentView": c, **evidence, **measured})
    if checks:
        result["windowChecks"] = checks
    # Require agreement from distinct views on both sides. A disagreement
    # remains inconclusive instead of selecting only the favorable pair.
    for outcome, opposite in (("supported", "contradicted"), ("contradicted", "supported")):
        agreeing = [row for row in checks if row["status"] == outcome]
        if any(row["status"] == opposite for row in checks):
            continue
        if len({row["anchorView"] for row in agreeing}) >= 2 and len({row["currentView"] for row in agreeing}) >= 2:
            result.update(status=outcome, method="independent_window_rgb_xyz",
                          windowWorstAgreeingP95Mm=max(row["p95Mm"] for row in agreeing))
            break
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path)
    parser.add_argument("log", type=Path, nargs="+")
    parser.add_argument("--frame-offset", type=int, default=0,
                        help="Add this for logs whose IDs are relative to the replay range.")
    parser.add_argument("--poses", type=Path,
                        help="Versioned poses CSV for a single Viewer run, to cross-check the final pose too.")
    parser.add_argument("--window", type=int, default=8,
                        help="Neighboring captures per anchor. Use 1 for direct pairs only.")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.window <= 8:
        parser.error("--window must be in [1, 8]")
    cv2.setNumThreads(1)
    optimized = {}
    if args.poses:
        if len(args.log) != 1:
            parser.error("--poses requires exactly one log")
        with args.poses.open(newline="") as f:
            for row in csv.DictReader(f):
                optimized[int(row["frame"]) + args.frame_offset] = matrix(
                    [float(row[key]) for key in ("tx","ty","tz","qx","qy","qz","qw")])
    runs = {}
    for log in args.log:
        rows = []
        lines = log.read_text(encoding="utf-8-sig", errors="replace")
        for kind, anchor, current, parameters in EDGE.findall(lines):
            row = verify(args.data, int(anchor) + args.frame_offset, int(current) + args.frame_offset,
                         [float(v) for v in parameters.split(",")], optimized, args.window)
            row["stage"] = "online" if kind == "ONLINE_EDGE" else "batch"
            rows.append(row)
        runs[str(log)] = {"edges": len(rows), "supported": sum(r["status"] == "supported" for r in rows),
                          "contradicted": sum(r["status"] == "contradicted" for r in rows),
                          "inconclusive": sum(r["status"] == "inconclusive" for r in rows), "checks": rows}
    args.output.write_text(json.dumps(runs, indent=2) + "\n", encoding="utf-8")
    for name, run in runs.items():
        print(name, {k: v for k, v in run.items() if k != "checks"})


if __name__ == "__main__":
    main()
