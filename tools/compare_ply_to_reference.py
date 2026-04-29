#!/usr/bin/env python3
"""Compare SLAM PLY output against one or more higher-precision reference PLYs.

The tool reads vertex positions, aligns source -> reference with rigid ICP, and
reports nearest-neighbor distance statistics in millimeters.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

import numpy as np
from scipy.spatial import cKDTree


PLY_DTYPE = {
    "char": "i1",
    "uchar": "u1",
    "int8": "i1",
    "uint8": "u1",
    "short": "i2",
    "ushort": "u2",
    "int16": "i2",
    "uint16": "u2",
    "int": "i4",
    "uint": "u4",
    "int32": "i4",
    "uint32": "u4",
    "float": "f4",
    "float32": "f4",
    "double": "f8",
    "float64": "f8",
}


@dataclass
class Metrics:
    source: str
    reference: str
    source_points: int
    reference_points: int
    eval_source_points: int
    eval_reference_points: int
    icp_rmse: float
    icp_iterations: int
    source_to_ref_mean: float
    source_to_ref_median: float
    source_to_ref_rmse: float
    source_to_ref_p95: float
    source_to_ref_p99: float
    source_to_ref_max: float
    ref_to_source_mean: float
    ref_to_source_median: float
    ref_to_source_rmse: float
    ref_to_source_p95: float
    ref_to_source_p99: float
    ref_to_source_max: float


def parse_ply_vertices(path: Path) -> np.ndarray:
    with path.open("rb") as fh:
        first = fh.readline().decode("ascii", errors="replace").strip()
        if first != "ply":
            raise ValueError(f"{path} is not a PLY file")

        fmt = None
        vertex_count = None
        in_vertex = False
        vertex_props: list[tuple[str, str]] = []

        while True:
            raw = fh.readline()
            if not raw:
                raise ValueError(f"{path} has no end_header")
            line = raw.decode("ascii", errors="replace").strip()
            if line == "end_header":
                break
            parts = line.split()
            if not parts:
                continue
            if parts[0] == "format":
                fmt = parts[1]
            elif parts[0] == "element":
                in_vertex = parts[1] == "vertex"
                if in_vertex:
                    vertex_count = int(parts[2])
            elif parts[0] == "property" and in_vertex:
                if parts[1] == "list":
                    raise ValueError(f"{path} has list property in vertex element, unsupported")
                vertex_props.append((parts[2], parts[1]))

        if fmt is None or vertex_count is None:
            raise ValueError(f"{path} missing PLY format or vertex count")

        names = [name for name, _ in vertex_props]
        for axis in ("x", "y", "z"):
            if axis not in names:
                raise ValueError(f"{path} missing vertex property {axis}")

        if fmt == "ascii":
            points = np.empty((vertex_count, 3), dtype=np.float64)
            x_idx, y_idx, z_idx = names.index("x"), names.index("y"), names.index("z")
            for i in range(vertex_count):
                values = fh.readline().decode("ascii", errors="replace").split()
                points[i] = [float(values[x_idx]), float(values[y_idx]), float(values[z_idx])]
            return points

        if fmt not in ("binary_little_endian", "binary_big_endian"):
            raise ValueError(f"{path} uses unsupported PLY format {fmt}")

        endian = "<" if fmt == "binary_little_endian" else ">"
        dtype = np.dtype([(name, endian + PLY_DTYPE[prop_type]) for name, prop_type in vertex_props])
        data = np.fromfile(fh, dtype=dtype, count=vertex_count)
        return np.column_stack([data["x"], data["y"], data["z"]]).astype(np.float64, copy=False)


def stable_sample(points: np.ndarray, max_points: int) -> np.ndarray:
    if max_points <= 0 or len(points) <= max_points:
        return points
    idx = np.linspace(0, len(points) - 1, max_points, dtype=np.int64)
    return points[idx]


def voxel_downsample(points: np.ndarray, voxel: float) -> np.ndarray:
    if voxel <= 0.0 or len(points) == 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    _, unique_idx = np.unique(keys, axis=0, return_index=True)
    unique_idx.sort()
    return points[unique_idx]


def rigid_transform(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    src_centroid = src.mean(axis=0)
    dst_centroid = dst.mean(axis=0)
    src_centered = src - src_centroid
    dst_centered = dst - dst_centroid
    h = src_centered.T @ dst_centered
    u, _, vt = np.linalg.svd(h)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1, :] *= -1
        r = vt.T @ u.T
    t = dst_centroid - r @ src_centroid
    return r, t


def pca_initial_rotations(src: np.ndarray, ref: np.ndarray) -> Iterable[np.ndarray]:
    def axes(points: np.ndarray) -> np.ndarray:
        centered = points - points.mean(axis=0)
        _, _, vt = np.linalg.svd(centered, full_matrices=False)
        return vt.T

    src_axes = axes(src)
    ref_axes = axes(ref)
    perms = (
        (0, 1, 2),
        (0, 2, 1),
        (1, 0, 2),
        (1, 2, 0),
        (2, 0, 1),
        (2, 1, 0),
    )
    signs = (
        (1, 1, 1),
        (1, -1, -1),
        (-1, 1, -1),
        (-1, -1, 1),
    )
    yield np.eye(3)
    for perm in perms:
        permuted = src_axes[:, perm]
        for sign in signs:
            candidate_src_axes = permuted @ np.diag(sign)
            yield ref_axes @ candidate_src_axes.T


def run_icp(
    src_points: np.ndarray,
    ref_points: np.ndarray,
    max_iterations: int,
    trim_fraction: float,
    tolerance: float,
) -> tuple[np.ndarray, np.ndarray, float, int]:
    src_centroid = src_points.mean(axis=0)
    ref_centroid = ref_points.mean(axis=0)
    tree = cKDTree(ref_points)

    best_r = np.eye(3)
    best_t = ref_centroid - src_centroid
    best_rmse = math.inf
    best_iters = 0

    for init_r in pca_initial_rotations(src_points, ref_points):
        r_total = init_r
        t_total = ref_centroid - init_r @ src_centroid
        previous_rmse = math.inf

        for iteration in range(1, max_iterations + 1):
            transformed = src_points @ r_total.T + t_total
            distances, indices = tree.query(transformed, k=1)
            if 0.0 < trim_fraction < 1.0:
                cutoff = np.quantile(distances, trim_fraction)
                mask = distances <= cutoff
            else:
                mask = np.ones(len(distances), dtype=bool)
            if mask.sum() < 6:
                break
            delta_r, delta_t = rigid_transform(transformed[mask], ref_points[indices[mask]])
            r_total = delta_r @ r_total
            t_total = delta_r @ t_total + delta_t
            rmse = float(np.sqrt(np.mean(distances[mask] ** 2)))
            if abs(previous_rmse - rmse) < tolerance:
                break
            previous_rmse = rmse

        if previous_rmse < best_rmse:
            best_r = r_total
            best_t = t_total
            best_rmse = previous_rmse
            best_iters = iteration

    return best_r, best_t, best_rmse, best_iters


def distance_stats(distances: np.ndarray) -> tuple[float, float, float, float, float, float]:
    return (
        float(np.mean(distances)),
        float(np.median(distances)),
        float(np.sqrt(np.mean(distances ** 2))),
        float(np.percentile(distances, 95)),
        float(np.percentile(distances, 99)),
        float(np.max(distances)),
    )


def compare_one(
    source_path: Path,
    reference_path: Path,
    sample_points: int,
    eval_points: int,
    voxel: float,
    max_iterations: int,
    trim_fraction: float,
    tolerance: float,
) -> Metrics:
    source = parse_ply_vertices(source_path)
    reference = parse_ply_vertices(reference_path)
    source_fit = stable_sample(voxel_downsample(source, voxel), sample_points)
    reference_fit = stable_sample(voxel_downsample(reference, voxel), sample_points)
    r, t, icp_rmse, icp_iters = run_icp(
        source_fit,
        reference_fit,
        max_iterations=max_iterations,
        trim_fraction=trim_fraction,
        tolerance=tolerance,
    )

    source_eval = stable_sample(source, eval_points)
    reference_eval = stable_sample(reference, eval_points)
    source_aligned = source_eval @ r.T + t
    source_tree = cKDTree(source_aligned)
    reference_tree = cKDTree(reference_eval)
    source_to_ref = reference_tree.query(source_aligned, k=1)[0]
    ref_to_source = source_tree.query(reference_eval, k=1)[0]
    s_stats = distance_stats(source_to_ref)
    r_stats = distance_stats(ref_to_source)

    return Metrics(
        source=str(source_path),
        reference=str(reference_path),
        source_points=len(source),
        reference_points=len(reference),
        eval_source_points=len(source_eval),
        eval_reference_points=len(reference_eval),
        icp_rmse=icp_rmse,
        icp_iterations=icp_iters,
        source_to_ref_mean=s_stats[0],
        source_to_ref_median=s_stats[1],
        source_to_ref_rmse=s_stats[2],
        source_to_ref_p95=s_stats[3],
        source_to_ref_p99=s_stats[4],
        source_to_ref_max=s_stats[5],
        ref_to_source_mean=r_stats[0],
        ref_to_source_median=r_stats[1],
        ref_to_source_rmse=r_stats[2],
        ref_to_source_p95=r_stats[3],
        ref_to_source_p99=r_stats[4],
        ref_to_source_max=r_stats[5],
    )


def print_markdown(rows: list[Metrics]) -> None:
    headers = [
        "source",
        "reference",
        "s2r_mean",
        "s2r_rmse",
        "s2r_p95",
        "s2r_p99",
        "r2s_mean",
        "r2s_rmse",
        "r2s_p95",
        "icp_rmse",
    ]
    print("| " + " | ".join(headers) + " |")
    print("|" + "|".join(["---"] * len(headers)) + "|")
    for row in rows:
        values = [
            Path(row.source).name,
            Path(row.reference).name,
            f"{row.source_to_ref_mean:.6f}",
            f"{row.source_to_ref_rmse:.6f}",
            f"{row.source_to_ref_p95:.6f}",
            f"{row.source_to_ref_p99:.6f}",
            f"{row.ref_to_source_mean:.6f}",
            f"{row.ref_to_source_rmse:.6f}",
            f"{row.ref_to_source_p95:.6f}",
            f"{row.icp_rmse:.6f}",
        ]
        print("| " + " | ".join(values) + " |")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--reference", required=True, nargs="+", type=Path)
    parser.add_argument("--format", choices=("markdown", "csv", "json"), default="markdown")
    parser.add_argument("--sample-points", type=int, default=50000)
    parser.add_argument("--eval-points", type=int, default=100000)
    parser.add_argument("--voxel", type=float, default=0.15)
    parser.add_argument("--max-iterations", type=int, default=60)
    parser.add_argument("--trim-fraction", type=float, default=0.9)
    parser.add_argument("--tolerance", type=float, default=1e-5)
    args = parser.parse_args()

    rows = [
        compare_one(
            args.source,
            reference,
            sample_points=args.sample_points,
            eval_points=args.eval_points,
            voxel=args.voxel,
            max_iterations=args.max_iterations,
            trim_fraction=args.trim_fraction,
            tolerance=args.tolerance,
        )
        for reference in args.reference
    ]

    if args.format == "json":
        print(json.dumps([asdict(row) for row in rows], ensure_ascii=False, indent=2))
    elif args.format == "csv":
        import sys

        writer = csv.DictWriter(sys.stdout, fieldnames=list(asdict(rows[0]).keys()) if rows else [])
        writer.writeheader()
        for row in rows:
            writer.writerow(asdict(row))
    else:
        print_markdown(rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
