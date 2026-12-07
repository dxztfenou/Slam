"""Recheck fixed online and batch loop poses with raw 3D holdout frames.

Uses the logged odd-window membership and local poses, but none of the
registration points, correspondences, normals or RGB. Does not fit a pose.
Reports overlap and uncensored distances as well as the near-surface P95.
"""

import argparse
from functools import lru_cache
import json
import os
from pathlib import Path
import re

os.environ.setdefault("OPENCV_IO_ENABLE_OPENEXR", "1")
import cv2
import numpy as np

WINDOW = re.compile(r"TRACKING_V3_LOOP_HOLDOUT_WINDOW route=(\w+) anchorFrame=(\d+) frames=(\S+)")
POSES = re.compile(r"TRACKING_V3_LOOP_HOLDOUT_POSES route=(\w+) cursor=(\d+) anchorFrame=(\d+) "
                   r"currentFrame=(\d+) measured=(\S+) before=(\S+) after=(\S+)")
ADMITTED = re.compile(r"TRACKING_V3_ONLINE_EDGE anchorFrame=(\d+) currentFrame=(\d+)"
                      r"[^\r\n]+?anchorFromCurrent=(\S+)")
PUBLISHED = re.compile(r"TRACKING_V3_ONLINE_LOOP status=published kind=(\w+)[^\r\n]+?cursor=(\d+)")
VOXEL_MM = 0.45
SUPPORT_MM = 0.50


def pose(value):
    tx, ty, tz, x, y, z, w = map(float, value.split(","))
    x, y, z, w = np.array([x, y, z, w]) / np.linalg.norm([x, y, z, w])
    rotation = np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ], dtype=np.float32)
    return rotation, np.array([tx, ty, tz], dtype=np.float32)


def voxel_centroids(points):
    keys = np.floor(points / VOXEL_MM).astype(np.int32)
    _, group, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(group, weights=points[:, i]) / counts
                            for i in range(3)]).astype(np.float32)


@lru_cache(maxsize=100)
def window(root, members):
    clouds = []
    for member in members.split(";"):
        frame, transform = member.split(":")
        folder = root / frame
        xyz = cv2.imread(str(folder / "0.exr"), cv2.IMREAD_UNCHANGED)
        if xyz is None or xyz.ndim != 3 or xyz.shape[2] != 3:
            raise ValueError(f"Missing XYZ for holdout frame {frame}")
        valid = np.isfinite(xyz).all(axis=2) & (xyz[:, :, 2] > 0)
        rotation, translation = pose(transform)
        clouds.append(xyz[valid] @ rotation.T + translation)
    points = voxel_centroids(np.concatenate(clouds))
    if len(points) < 2:
        raise ValueError(f"Empty geometry: {members}")
    # A single KD-tree with unlimited search checks gives exact nearest neighbors.
    return points, cv2.flann_Index(points, {"algorithm": 1, "trees": 1})


def direction(source, target, rotation, translation):
    query = np.ascontiguousarray(source @ rotation.T + translation, dtype=np.float32)
    _, squared = target.knnSearch(query, 1, params={"checks": -1})
    distance = np.sqrt(np.maximum(0, squared[:, 0]))
    matched = distance[distance <= SUPPORT_MM]
    return {
        "samples": int(len(distance)),
        "matches": int(len(matched)),
        "coverage": float(len(matched) / len(distance)),
        "matchedP95Mm": float(np.quantile(matched, 0.95)) if len(matched) else None,
        "allP95Mm": float(np.quantile(distance, 0.95)),
    }


def compare(anchor, current, transform):
    a, a_index = anchor
    c, c_index = current
    r, t = pose(transform)
    return {"forward": direction(c, a_index, r, t),
            "reverse": direction(a, c_index, r.T, -r.T @ t)}


def fixed_overlap(anchor, current, measured):
    """Freeze reciprocal holdout pairs once so before/after score the same sites."""
    a, a_index = anchor
    c, c_index = current
    r, t = pose(measured)
    cn = np.ascontiguousarray(c @ r.T + t)
    an = np.ascontiguousarray((a - t) @ r)
    nearest_a, squared = a_index.knnSearch(cn, 1, params={"checks": -1})
    nearest_c, _ = c_index.knnSearch(an, 1, params={"checks": -1})
    ai = nearest_a[:, 0]
    kept = (nearest_c[ai, 0] == np.arange(len(c))) & (squared[:, 0] <= SUPPORT_MM**2)
    return c[kept], a[ai[kept]]


def overlap_stats(pairs, transform):
    current, anchor = pairs
    if not len(current):
        return {"pairs": 0, "p95Mm": None}
    r, t = pose(transform)
    errors = np.linalg.norm(current @ r.T + t - anchor, axis=1)
    return {"pairs": int(len(errors)), "p95Mm": float(np.quantile(errors, 0.95))}


def audit(root, log):
    windows, admitted, solves, published = {}, {}, {}, set()
    for line in log.splitlines():
        if match := WINDOW.search(line):
            route, anchor, members = match.groups()
            windows[route, anchor] = members
        if match := ADMITTED.search(line):
            anchor, current, measured = match.groups()
            admitted["online", anchor, current] = measured
        if match := POSES.search(line):
            route, cursor, anchor, current, measured, before, after = match.groups()
            key = (route, anchor, current)
            admitted[key] = measured
            solves.setdefault(key, []).append((cursor, before, after))
        if match := PUBLISHED.search(line):
            reason, cursor = match.groups()
            published.add(("batch" if reason == "BatchEnd" else "online", cursor))

    edges = []
    for (route, anchor, current), measured in admitted.items():
        edge = {"route": route, "anchorFrame": int(anchor), "currentFrame": int(current)}
        try:
            left, right = windows[route, anchor], windows[route, current]
            a, c = window(root, left), window(root, right)
        except (KeyError, ValueError, cv2.error) as error:
            edge["error"] = str(error)
            edges.append(edge)
            continue
        pairs = fixed_overlap(a, c, measured)
        edge.update(anchorHoldout=[int(f.split(":")[0]) for f in left.split(";")],
                    currentHoldout=[int(f.split(":")[0]) for f in right.split(";")],
                    measured=compare(a, c, measured), measuredOverlap=overlap_stats(pairs, measured))
        edge["solves"] = [{"cursor": int(cursor), "published": (route, cursor) in published,
                           "before": compare(a, c, before), "after": compare(a, c, after),
                           "beforeOverlap": overlap_stats(pairs, before), "afterOverlap": overlap_stats(pairs, after)}
                          for cursor, before, after in solves.get((route, anchor, current), ())]
        edges.append(edge)
    return {"voxelMm": VOXEL_MM, "supportMm": SUPPORT_MM, "edges": edges}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.scan, args.log.read_text(encoding="utf-8", errors="replace"))
    args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    edges = report["edges"]
    print(f"{len(edges)} admitted edges; {sum('error' in e for e in edges)} without readable holdout geometry")


if __name__ == "__main__":
    main()
