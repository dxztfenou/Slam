#!/usr/bin/env python3
"""Validate and re-estimate loop measurements on frozen dense XYZ surfaces."""

import argparse
from functools import lru_cache
import hashlib
import json
from pathlib import Path

from compare_go_mesh_pair import distance, np, refine, scene, stats, transform
from scipy.spatial.transform import Rotation


TRAIN_OFFSET, HOLDOUT_OFFSET, STRIDE = 0, 2, 4
MIN_SUPPORTED_POINTS = 200
MIN_SUPPORT_FRACTION = 0.20
MAX_TRIANGLE_EDGE_MM = 0.50
HOLDOUT_SUPPORT_MM = 0.50
TRAIN_SUPPORT_MM = 0.60
MIN_P50_GAIN_MM, MIN_P95_GAIN_MM, MAX_COVERAGE_LOSS_PP = 0.002, 0.005, 1.0
MIN_LONG_GAP, CLUSTER_RADIUS = 20, 8


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def sha256(path):
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def read_tensor(binary, frame, attribute, dtype):
    tensor = next(row for row in frame["tensors"] if row["attribute"] == attribute)
    return np.memmap(binary, mode="r", dtype=dtype, offset=tensor["byteOffset"], shape=tuple(tensor["shape"]))


def surface(binary, frame, offset):
    # The two stride phases share no pixels. Faces spanning a depth hole are discarded.
    view = (slice(offset, None, STRIDE), slice(offset, None, STRIDE))
    points = read_tensor(binary, frame, "Positions", "<f4")[view].astype(np.float64)
    valid = read_tensor(binary, frame, "Validity", "uint8")[view][..., 0] != 0
    valid &= np.isfinite(points).all(axis=2) & (points[..., 2] > 0)
    grid = np.arange(valid.size).reshape(valid.shape)
    tl, tr, bl, br = (part.ravel() for part in (grid[:-1, :-1], grid[:-1, 1:], grid[1:, :-1], grid[1:, 1:]))
    faces = np.concatenate([np.column_stack((tl, tr, bl)), np.column_stack((tr, br, bl))])
    points, valid = points.reshape(-1, 3), valid.ravel()
    faces = faces[valid[faces].all(axis=1)]
    tri = points[faces]
    regular = (np.linalg.norm(tri - np.roll(tri, -1, axis=1), axis=2) <= MAX_TRIANGLE_EDGE_MM).all(axis=1)
    index_map = np.cumsum(valid) - 1
    points, faces = points[valid], index_map[faces[regular]]
    if not len(faces):
        raise ValueError(f"No usable triangles for frame {frame['frameId']}, phase {offset}")
    return points, scene(points, faces)


def passes(base, candidate):
    return (candidate["median_mm"] <= base["median_mm"] - MIN_P50_GAIN_MM and
            candidate["p95_mm"] <= base["p95_mm"] - MIN_P95_GAIN_MM and
            candidate["within_0p50_pct"] >= base["within_0p50_pct"] - MAX_COVERAGE_LOSS_PP)


def select_representatives(edges, by_strength=False):
    selected = []
    def order(edge):
        strength = edge["dense"]["minDirectionalP95ImprovementMm"] if by_strength else 0.0
        return -strength, -edge["gap"], edge["sourceFrom"], edge["sourceTo"]
    for edge in sorted(edges, key=order):
        correlated = any(abs(other["sourceFrom"] - edge["sourceFrom"]) <= CLUSTER_RADIUS and
                         abs(other["sourceTo"] - edge["sourceTo"]) <= CLUSTER_RADIUS for other in selected)
        if not correlated:
            selected.append(edge)
    return [{"id": edge["id"], "sourceFrom": edge["sourceFrom"], "sourceTo": edge["sourceTo"],
             "Zij": edge["dense"]["Zij"],
             "minDirectionalP95ImprovementMm": edge["dense"]["minDirectionalP95ImprovementMm"]} for edge in selected]


def audit(manifest_path):
    manifest = read_json(manifest_path)
    if (manifest.get("schemaVersion") != 1 or manifest.get("kind") != "tracking-v3-go-freeze" or
            manifest["fusion"]["observationFormat"] != "contiguous-surface-tensors-le-v1"):
        raise ValueError("Unsupported frozen observations or manifest")
    paths = {key: manifest_path.parent / manifest[key] for key in ("observations", "graph")}
    identities = {key: sha256(path) for key, path in paths.items()}
    for key, value in identities.items():
        if value != manifest["files"][manifest[key]]["sha256"]:
            raise ValueError(f"Frozen {key} hash differs")
    graph = read_json(paths["graph"])
    frames = {row["frameId"]: row for row in manifest["fusion"]["frames"]}
    source = {row["frameId"]: row["sourceIndex"] for row in manifest["frames"] if row["accepted"]}

    @lru_cache(maxsize=96)
    def frame_surface(frame_id, offset):
        return surface(paths["observations"], frames[frame_id], offset)

    rows = []
    for edge in graph["edges"]:
        if edge["kind"] != "SurfaceRevisit" or not edge["automaticUsed"]:
            continue
        current, anchor = (edge[key]["frameId"] for key in ("from", "to"))
        ap, cp = (np.asarray(frames[k]["originalPose"]).reshape(4, 4) for k in (anchor, current))
        base = np.linalg.inv(cp) @ ap
        ah, ahs = frame_surface(anchor, HOLDOUT_OFFSET)
        ch, chs = frame_surface(current, HOLDOUT_OFFSET)
        d0f = distance(chs, transform(ah, base))
        d0r = distance(ahs, transform(ch, np.linalg.inv(base)))
        mf, mr = d0f <= HOLDOUT_SUPPORT_MM, d0r <= HOLDOUT_SUPPORT_MM
        entry = {"id": edge["id"], "sourceFrom": source[current], "sourceTo": source[anchor],
                 "frameFrom": current, "frameTo": anchor, "gap": current - anchor,
                 "supportFraction": [float(mf.mean()), float(mr.mean())]}
        rows.append(entry)
        if min(mf.sum(), mr.sum()) < MIN_SUPPORTED_POINTS or min(mf.mean(), mr.mean()) < MIN_SUPPORT_FRACTION:
            entry["reason"] = "insufficient fixed bidirectional overlap"
            continue
        sf0, sr0 = stats(d0f[mf]), stats(d0r[mr])
        entry["base"] = [sf0, sr0]
        at, _ = frame_surface(anchor, TRAIN_OFFSET)
        _, cts = frame_surface(current, TRAIN_OFFSET)
        train = at[distance(cts, transform(at, base)) <= TRAIN_SUPPORT_MM]
        candidates = [("historical", np.asarray(edge["Zij"]).reshape(4, 4))]
        if len(train) >= MIN_SUPPORTED_POINTS:
            _, fit = refine(train, cts, base)
            candidates.append(("dense", fit))
        else:
            entry["denseReason"] = "insufficient training support"

        for name, z in candidates:
            f = stats(distance(chs, transform(ah[mf], z)))
            r = stats(distance(ahs, transform(ch[mr], np.linalg.inv(z))))
            delta = z @ np.linalg.inv(base)
            center = transform(ah[mf], base).mean(axis=0)
            entry[name] = {"passed": passes(sf0, f) and passes(sr0, r), "Zij": z.ravel().tolist(),
                           "stats": [f, r],
                           "minDirectionalP95ImprovementMm": min(sf0["p95_mm"] - f["p95_mm"], sr0["p95_mm"] - r["p95_mm"]),
                           "rotationDeltaDeg": float(np.degrees(Rotation.from_matrix(delta[:3, :3]).magnitude())),
                           "surfaceCentroidDeltaMm": float(np.linalg.norm(transform(center, delta) - center))}

    dense_edges = [edge for edge in rows if edge.get("dense", {}).get("passed")]
    long_edges = [edge for edge in dense_edges if edge["gap"] >= MIN_LONG_GAP]
    return {"schema": "tracking-v3-frozen-loop-surface-audit/1",
            "manifestSha256": sha256(manifest_path), "graphSha256": identities["graph"],
            "observationsSha256": identities["observations"],
            "directions": ["earlier to later", "later to earlier"],
            "thresholds": {"trainingOffset": TRAIN_OFFSET, "holdoutOffset": HOLDOUT_OFFSET, "stride": STRIDE,
                           "minimumSupportedPoints": MIN_SUPPORTED_POINTS, "minimumSupportFraction": MIN_SUPPORT_FRACTION,
                           "maximumTriangleEdgeMm": MAX_TRIANGLE_EDGE_MM, "holdoutSupportMm": HOLDOUT_SUPPORT_MM,
                           "trainingSupportMm": TRAIN_SUPPORT_MM, "minimumP50GainMm": MIN_P50_GAIN_MM,
                           "minimumP95GainMm": MIN_P95_GAIN_MM, "maximumCoverageLossPp": MAX_COVERAGE_LOSS_PP,
                           "minimumLongGap": MIN_LONG_GAP, "clusterRadius": CLUSTER_RADIUS},
            "historicalAcceptedIds": [edge["id"] for edge in rows if edge.get("historical", {}).get("passed")],
            "denseAcceptedIds": [edge["id"] for edge in dense_edges],
            "longDenseSelected": select_representatives(long_edges),
            "longDenseStrongest": select_representatives(long_edges, by_strength=True),
            "allDenseStrongest": select_representatives(dense_edges, by_strength=True), "edges": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        parser.error("Use a fresh output file.")
    result = audit(args.manifest)
    with args.out.open("x", encoding="utf-8") as handle:
        json.dump(result, handle, indent=2, allow_nan=False)
        handle.write("\n")
    print(f"{len(result['edges'])} auto loops: {len(result['historicalAcceptedIds'])} historical and "
          f"{len(result['denseAcceptedIds'])} dense measurements pass both held-out directions.")


if __name__ == "__main__":
    main()
