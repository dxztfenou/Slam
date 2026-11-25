#!/usr/bin/env python3
"""Compare SLAM PLY output against one or more high-precision reference PLYs.

The source and reference point clouds do not need to share the same coordinate
system.  The tool aligns source -> reference with PCA-seeded trimmed ICP, then
reports nearest-neighbor distance statistics in the source-to-reference and
reference-to-source directions.

Distances are reported in the input coordinate unit.  For the current dental
SLAM data this is expected to be millimeters.
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Iterable

import numpy as np
from scipy.spatial import KDTree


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
class Transform:
    scale: float
    rotation: np.ndarray
    translation: np.ndarray

    def apply(self, points: np.ndarray) -> np.ndarray:
        return self.scale * (points @ self.rotation.T) + self.translation

    def to_json(self) -> dict[str, object]:
        return {
            "scale": float(self.scale),
            "rotation_row_major": self.rotation.reshape(-1).astype(float).tolist(),
            "translation": self.translation.astype(float).tolist(),
        }


@dataclass
class Metrics:
    source: str
    reference: str
    source_points: int
    reference_points: int
    fit_source_points: int
    fit_reference_points: int
    eval_source_points: int
    eval_reference_points: int
    align_mode: str
    icp_rmse: float
    icp_iterations: int
    icp_inlier_fraction: float
    transform_scale: float
    transform_det: float
    sigma_threshold: float
    sigma_iterations: int
    source_to_ref_raw_mean: float
    source_to_ref_raw_rmse: float
    source_to_ref_sigma_cutoff: float
    source_to_ref_sigma_kept_points: int
    source_to_ref_sigma_kept_fraction: float
    source_to_ref_mean: float
    source_to_ref_median: float
    source_to_ref_rmse: float
    source_to_ref_p95: float
    source_to_ref_p99: float
    source_to_ref_max: float
    source_to_ref_within_0_10: float
    source_to_ref_within_0_20: float
    source_to_ref_within_0_50: float
    source_to_ref_within_1_00: float
    ref_to_source_raw_mean: float
    ref_to_source_raw_rmse: float
    ref_to_source_sigma_cutoff: float
    ref_to_source_sigma_kept_points: int
    ref_to_source_sigma_kept_fraction: float
    ref_to_source_mean: float
    ref_to_source_median: float
    ref_to_source_rmse: float
    ref_to_source_p95: float
    ref_to_source_p99: float
    ref_to_source_max: float
    ref_to_source_within_0_10: float
    ref_to_source_within_0_20: float
    ref_to_source_within_0_50: float
    ref_to_source_within_1_00: float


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
        elif fmt in ("binary_little_endian", "binary_big_endian"):
            endian = "<" if fmt == "binary_little_endian" else ">"
            dtype = np.dtype([(name, endian + PLY_DTYPE[prop_type]) for name, prop_type in vertex_props])
            data = np.fromfile(fh, dtype=dtype, count=vertex_count)
            points = np.column_stack([data["x"], data["y"], data["z"]]).astype(np.float64, copy=False)
        else:
            raise ValueError(f"{path} uses unsupported PLY format {fmt}")

    finite = np.isfinite(points).all(axis=1)
    if not finite.all():
        points = points[finite]
    if len(points) < 6:
        raise ValueError(f"{path} has too few finite points: {len(points)}")
    return points


def deterministic_sample(points: np.ndarray, max_points: int, seed: int) -> np.ndarray:
    if max_points <= 0 or len(points) <= max_points:
        return points
    rng = np.random.default_rng(seed)
    indices = rng.choice(len(points), size=max_points, replace=False)
    indices.sort()
    return points[indices]


def voxel_downsample(points: np.ndarray, voxel: float) -> np.ndarray:
    if voxel <= 0.0 or len(points) == 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    _, unique_idx = np.unique(keys, axis=0, return_index=True)
    unique_idx.sort()
    return points[unique_idx]


def cloud_radius(points: np.ndarray) -> float:
    centered = points - points.mean(axis=0)
    return float(np.sqrt(np.mean(np.sum(centered * centered, axis=1))))


def fit_similarity(
    src: np.ndarray,
    dst: np.ndarray,
    allow_scale: bool,
    allow_reflection: bool,
) -> Transform:
    src_centroid = src.mean(axis=0)
    dst_centroid = dst.mean(axis=0)
    src_centered = src - src_centroid
    dst_centered = dst - dst_centroid
    h = src_centered.T @ dst_centered
    u, singular_values, vt = np.linalg.svd(h)

    d = np.ones(3)
    if np.linalg.det(vt.T @ u.T) < 0.0 and not allow_reflection:
        d[-1] = -1.0

    rotation = vt.T @ np.diag(d) @ u.T
    variance = float(np.sum(src_centered * src_centered))
    if allow_scale and variance > 0.0:
        scale = float(np.sum(singular_values * d) / variance)
    else:
        scale = 1.0
    translation = dst_centroid - scale * (src_centroid @ rotation.T)
    return Transform(scale=scale, rotation=rotation, translation=translation)


def pca_initial_rotations(
    src: np.ndarray,
    ref: np.ndarray,
    allow_reflection: bool,
) -> Iterable[np.ndarray]:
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
        (1, 1, -1),
        (1, -1, 1),
        (1, -1, -1),
        (-1, 1, 1),
        (-1, 1, -1),
        (-1, -1, 1),
        (-1, -1, -1),
    )

    yield np.eye(3)
    emitted: set[tuple[float, ...]] = set()
    for perm in perms:
        permuted = src_axes[:, perm]
        for sign in signs:
            candidate_src_axes = permuted @ np.diag(sign)
            rotation = ref_axes @ candidate_src_axes.T
            if not allow_reflection and np.linalg.det(rotation) < 0.0:
                continue
            key = tuple(np.round(rotation.reshape(-1), 8))
            if key in emitted:
                continue
            emitted.add(key)
            yield rotation


def initial_transforms(
    src: np.ndarray,
    ref: np.ndarray,
    allow_scale: bool,
    allow_reflection: bool,
) -> Iterable[Transform]:
    src_centroid = src.mean(axis=0)
    ref_centroid = ref.mean(axis=0)
    scales = [1.0]
    if allow_scale:
        src_radius = cloud_radius(src)
        ref_radius = cloud_radius(ref)
        if src_radius > 0.0 and ref_radius > 0.0:
            scales.append(ref_radius / src_radius)

    for rotation in pca_initial_rotations(src, ref, allow_reflection=allow_reflection):
        for scale in scales:
            translation = ref_centroid - scale * (src_centroid @ rotation.T)
            yield Transform(scale=scale, rotation=rotation, translation=translation)


def run_icp(
    src_points: np.ndarray,
    ref_points: np.ndarray,
    max_iterations: int,
    trim_fraction: float,
    tolerance: float,
    allow_scale: bool,
    allow_reflection: bool,
    max_correspondence: float,
) -> tuple[Transform, float, int, float]:
    tree = KDTree(ref_points)
    best_transform: Transform | None = None
    best_rmse = math.inf
    best_iters = 0
    best_inlier_fraction = 0.0

    for initial in initial_transforms(
        src_points,
        ref_points,
        allow_scale=allow_scale,
        allow_reflection=allow_reflection,
    ):
        transform = initial
        previous_rmse = math.inf
        last_inlier_fraction = 0.0
        iteration = 0

        for iteration in range(1, max_iterations + 1):
            transformed = transform.apply(src_points)
            distances, indices = tree.query(transformed, k=1)
            indices = np.asarray(indices, dtype=np.int64)
            mask = np.ones(len(distances), dtype=bool)
            if 0.0 < trim_fraction < 1.0:
                cutoff = np.quantile(distances, trim_fraction)
                mask &= distances <= cutoff
            if max_correspondence > 0.0:
                mask &= distances <= max_correspondence
            if mask.sum() < 6:
                break

            candidate = fit_similarity(
                src_points[mask],
                ref_points[indices[mask]],
                allow_scale=allow_scale,
                allow_reflection=allow_reflection,
            )
            aligned = candidate.apply(src_points[mask])
            residual = aligned - ref_points[indices[mask]]
            rmse = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
            last_inlier_fraction = float(mask.mean())
            transform = candidate

            if abs(previous_rmse - rmse) < tolerance:
                break
            previous_rmse = rmse

        transformed = transform.apply(src_points)
        distances, _ = tree.query(transformed, k=1)
        mask = np.ones(len(distances), dtype=bool)
        if 0.0 < trim_fraction < 1.0:
            mask &= distances <= np.quantile(distances, trim_fraction)
        if max_correspondence > 0.0:
            mask &= distances <= max_correspondence
        if mask.sum() >= 6:
            rmse = float(np.sqrt(np.mean(distances[mask] ** 2)))
            inlier_fraction = float(mask.mean())
        else:
            rmse = math.inf
            inlier_fraction = last_inlier_fraction

        if rmse < best_rmse:
            best_transform = transform
            best_rmse = rmse
            best_iters = iteration
            best_inlier_fraction = inlier_fraction

    if best_transform is None:
        raise RuntimeError("ICP failed: no initial transform produced enough correspondences")

    return best_transform, best_rmse, best_iters, best_inlier_fraction


def distance_stats(distances: np.ndarray) -> tuple[float, float, float, float, float, float]:
    return (
        float(np.mean(distances)),
        float(np.median(distances)),
        float(np.sqrt(np.mean(distances**2))),
        float(np.percentile(distances, 95)),
        float(np.percentile(distances, 99)),
        float(np.max(distances)),
    )


def sigma_clip_distances(
    distances: np.ndarray,
    sigma: float,
    iterations: int,
    min_points: int,
) -> tuple[np.ndarray, float]:
    if sigma <= 0.0 or iterations <= 0:
        if len(distances) < min_points:
            raise ValueError(
                f"Distance sample has {len(distances)} points, below min sigma points {min_points}"
            )
        return distances, math.inf

    mask = np.ones(len(distances), dtype=bool)
    cutoff = math.inf
    for _ in range(iterations):
        current = distances[mask]
        if len(current) < min_points:
            raise ValueError(
                f"Sigma clipping left {len(current)} points, below min sigma points {min_points}"
            )
        mean = float(np.mean(current))
        std = float(np.std(current))
        cutoff = mean + sigma * std
        next_mask = mask & (distances <= cutoff)
        if int(next_mask.sum()) == int(mask.sum()):
            mask = next_mask
            break
        mask = next_mask

    clipped = distances[mask]
    if len(clipped) < min_points:
        raise ValueError(
            f"Sigma clipping left {len(clipped)} points, below min sigma points {min_points}"
        )
    return clipped, cutoff


def within_fraction(distances: np.ndarray, threshold: float) -> float:
    return float(np.mean(distances <= threshold))


def require_min_points(label: str, count: int, minimum: int) -> None:
    if count < minimum:
        raise ValueError(f"{label} has {count} points, below required minimum {minimum}")


def write_ascii_ply(path: Path, points: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as fh:
        fh.write("ply\n")
        fh.write("format ascii 1.0\n")
        fh.write(f"element vertex {len(points)}\n")
        fh.write("property float x\n")
        fh.write("property float y\n")
        fh.write("property float z\n")
        fh.write("end_header\n")
        for x, y, z in points:
            fh.write(f"{x:.9g} {y:.9g} {z:.9g}\n")


def compare_one(
    source_path: Path,
    reference_path: Path,
    sample_points: int,
    eval_points: int,
    voxel: float,
    max_iterations: int,
    trim_fraction: float,
    tolerance: float,
    allow_scale: bool,
    allow_reflection: bool,
    max_correspondence: float,
    seed: int,
    aligned_output_dir: Path | None,
    sigma: float,
    sigma_iterations: int,
    min_source_points: int,
    min_reference_points: int,
    min_fit_points: int,
    min_eval_points: int,
    min_sigma_points: int,
) -> tuple[Metrics, Transform]:
    source = parse_ply_vertices(source_path)
    reference = parse_ply_vertices(reference_path)
    require_min_points("Source cloud", len(source), min_source_points)
    require_min_points("Reference cloud", len(reference), min_reference_points)

    source_fit = deterministic_sample(voxel_downsample(source, voxel), sample_points, seed)
    reference_fit = deterministic_sample(voxel_downsample(reference, voxel), sample_points, seed + 1)
    require_min_points("Fit source cloud", len(source_fit), min_fit_points)
    require_min_points("Fit reference cloud", len(reference_fit), min_fit_points)
    transform, icp_rmse, icp_iters, inlier_fraction = run_icp(
        source_fit,
        reference_fit,
        max_iterations=max_iterations,
        trim_fraction=trim_fraction,
        tolerance=tolerance,
        allow_scale=allow_scale,
        allow_reflection=allow_reflection,
        max_correspondence=max_correspondence,
    )

    source_eval = deterministic_sample(source, eval_points, seed + 2)
    reference_eval = deterministic_sample(reference, eval_points, seed + 3)
    require_min_points("Eval source cloud", len(source_eval), min_eval_points)
    require_min_points("Eval reference cloud", len(reference_eval), min_eval_points)
    source_aligned = transform.apply(source_eval)
    source_tree = KDTree(source_aligned)
    reference_tree = KDTree(reference_eval)
    source_to_ref = reference_tree.query(source_aligned, k=1)[0]
    ref_to_source = source_tree.query(reference_eval, k=1)[0]
    s_raw_stats = distance_stats(source_to_ref)
    r_raw_stats = distance_stats(ref_to_source)
    source_to_ref_clipped, s_cutoff = sigma_clip_distances(
        source_to_ref,
        sigma=sigma,
        iterations=sigma_iterations,
        min_points=min_sigma_points,
    )
    ref_to_source_clipped, r_cutoff = sigma_clip_distances(
        ref_to_source,
        sigma=sigma,
        iterations=sigma_iterations,
        min_points=min_sigma_points,
    )
    s_stats = distance_stats(source_to_ref_clipped)
    r_stats = distance_stats(ref_to_source_clipped)

    if aligned_output_dir is not None:
        aligned_path = aligned_output_dir / f"{source_path.stem}_aligned_to_{reference_path.stem}.ply"
        write_ascii_ply(aligned_path, transform.apply(source))

    align_mode = "similarity" if allow_scale else "rigid"
    if allow_reflection:
        align_mode += "+reflection"

    metrics = Metrics(
        source=str(source_path),
        reference=str(reference_path),
        source_points=len(source),
        reference_points=len(reference),
        fit_source_points=len(source_fit),
        fit_reference_points=len(reference_fit),
        eval_source_points=len(source_eval),
        eval_reference_points=len(reference_eval),
        align_mode=align_mode,
        icp_rmse=icp_rmse,
        icp_iterations=icp_iters,
        icp_inlier_fraction=inlier_fraction,
        transform_scale=float(transform.scale),
        transform_det=float(np.linalg.det(transform.rotation)),
        sigma_threshold=sigma,
        sigma_iterations=sigma_iterations,
        source_to_ref_raw_mean=s_raw_stats[0],
        source_to_ref_raw_rmse=s_raw_stats[2],
        source_to_ref_sigma_cutoff=s_cutoff,
        source_to_ref_sigma_kept_points=len(source_to_ref_clipped),
        source_to_ref_sigma_kept_fraction=float(len(source_to_ref_clipped) / len(source_to_ref)),
        source_to_ref_mean=s_stats[0],
        source_to_ref_median=s_stats[1],
        source_to_ref_rmse=s_stats[2],
        source_to_ref_p95=s_stats[3],
        source_to_ref_p99=s_stats[4],
        source_to_ref_max=s_stats[5],
        source_to_ref_within_0_10=within_fraction(source_to_ref_clipped, 0.10),
        source_to_ref_within_0_20=within_fraction(source_to_ref_clipped, 0.20),
        source_to_ref_within_0_50=within_fraction(source_to_ref_clipped, 0.50),
        source_to_ref_within_1_00=within_fraction(source_to_ref_clipped, 1.00),
        ref_to_source_raw_mean=r_raw_stats[0],
        ref_to_source_raw_rmse=r_raw_stats[2],
        ref_to_source_sigma_cutoff=r_cutoff,
        ref_to_source_sigma_kept_points=len(ref_to_source_clipped),
        ref_to_source_sigma_kept_fraction=float(len(ref_to_source_clipped) / len(ref_to_source)),
        ref_to_source_mean=r_stats[0],
        ref_to_source_median=r_stats[1],
        ref_to_source_rmse=r_stats[2],
        ref_to_source_p95=r_stats[3],
        ref_to_source_p99=r_stats[4],
        ref_to_source_max=r_stats[5],
        ref_to_source_within_0_10=within_fraction(ref_to_source_clipped, 0.10),
        ref_to_source_within_0_20=within_fraction(ref_to_source_clipped, 0.20),
        ref_to_source_within_0_50=within_fraction(ref_to_source_clipped, 0.50),
        ref_to_source_within_1_00=within_fraction(ref_to_source_clipped, 1.00),
    )
    return metrics, transform


def print_markdown(rows: list[Metrics]) -> None:
    headers = [
        "source",
        "reference",
        "mode",
        "scale",
        "sigma",
        "icp_rmse",
        "s2r_keep",
        "s2r_raw_rmse",
        "s2r_mean",
        "s2r_rmse",
        "s2r_p95",
        "s2r_p99",
        "r2s_keep",
        "r2s_raw_rmse",
        "r2s_mean",
        "r2s_rmse",
        "r2s_p95",
    ]
    print("| " + " | ".join(headers) + " |")
    print("|" + "|".join(["---"] * len(headers)) + "|")
    for row in rows:
        values = [
            Path(row.source).name,
            Path(row.reference).name,
            row.align_mode,
            f"{row.transform_scale:.8f}",
            f"{row.sigma_threshold:.2f}",
            f"{row.icp_rmse:.6f}",
            f"{row.source_to_ref_sigma_kept_fraction:.4f}",
            f"{row.source_to_ref_raw_rmse:.6f}",
            f"{row.source_to_ref_mean:.6f}",
            f"{row.source_to_ref_rmse:.6f}",
            f"{row.source_to_ref_p95:.6f}",
            f"{row.source_to_ref_p99:.6f}",
            f"{row.ref_to_source_sigma_kept_fraction:.4f}",
            f"{row.ref_to_source_raw_rmse:.6f}",
            f"{row.ref_to_source_mean:.6f}",
            f"{row.ref_to_source_rmse:.6f}",
            f"{row.ref_to_source_p95:.6f}",
        ]
        print("| " + " | ".join(values) + " |")


def render_output(rows: list[Metrics], output_format: str) -> str:
    if output_format == "json":
        return json.dumps([asdict(row) for row in rows], ensure_ascii=False, indent=2) + "\n"
    if output_format == "csv":
        buffer = io.StringIO(newline="")
        writer = csv.DictWriter(buffer, fieldnames=list(asdict(rows[0]).keys()) if rows else [])
        writer.writeheader()
        for row in rows:
            writer.writerow(asdict(row))
        return buffer.getvalue()

    buffer = io.StringIO()
    old_stdout = sys.stdout
    try:
        sys.stdout = buffer
        print_markdown(rows)
    finally:
        sys.stdout = old_stdout
    return buffer.getvalue()


def collect_reference_paths(reference: list[Path] | None, reference_dir: Path | None) -> list[Path]:
    paths: list[Path] = []
    if reference:
        paths.extend(reference)
    if reference_dir is not None:
        if not reference_dir.is_dir():
            raise ValueError(f"--reference-dir is not a directory: {reference_dir}")
        paths.extend(sorted(reference_dir.glob("*.ply")))
    unique: list[Path] = []
    seen: set[str] = set()
    for path in paths:
        resolved = str(path.resolve())
        if resolved in seen:
            continue
        seen.add(resolved)
        unique.append(path)
    if not unique:
        raise ValueError("Provide at least one --reference PLY or a --reference-dir containing *.ply files")
    return unique


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--reference", nargs="+", type=Path)
    parser.add_argument("--reference-dir", type=Path, help="Directory containing reference *.ply files")
    parser.add_argument("--format", choices=("markdown", "csv", "json"), default="markdown")
    parser.add_argument("--sample-points", type=int, default=50000)
    parser.add_argument("--eval-points", type=int, default=100000)
    parser.add_argument("--voxel", type=float, default=0.15)
    parser.add_argument("--max-iterations", type=int, default=80)
    parser.add_argument("--trim-fraction", type=float, default=0.85)
    parser.add_argument("--tolerance", type=float, default=1e-5)
    parser.add_argument("--max-correspondence", type=float, default=0.0)
    parser.add_argument("--allow-scale", action="store_true")
    parser.add_argument("--allow-reflection", action="store_true")
    parser.add_argument("--sigma", type=float, default=2.0, help="n-sigma clipping threshold for final distance statistics; <=0 disables clipping")
    parser.add_argument("--sigma-iterations", type=int, default=2)
    parser.add_argument("--min-source-points", type=int, default=10000)
    parser.add_argument("--min-reference-points", type=int, default=10000)
    parser.add_argument("--min-fit-points", type=int, default=1000)
    parser.add_argument("--min-eval-points", type=int, default=5000)
    parser.add_argument("--min-sigma-points", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=12345)
    parser.add_argument("--aligned-output-dir", type=Path)
    parser.add_argument("--transform-json", type=Path)
    parser.add_argument("--output", type=Path, help="Write the selected format to a UTF-8 file instead of stdout")
    args = parser.parse_args()
    reference_paths = collect_reference_paths(args.reference, args.reference_dir)

    rows: list[Metrics] = []
    transforms: list[dict[str, object]] = []
    for reference in reference_paths:
        metrics, transform = compare_one(
            args.source,
            reference,
            sample_points=args.sample_points,
            eval_points=args.eval_points,
            voxel=args.voxel,
            max_iterations=args.max_iterations,
            trim_fraction=args.trim_fraction,
            tolerance=args.tolerance,
            allow_scale=args.allow_scale,
            allow_reflection=args.allow_reflection,
            max_correspondence=args.max_correspondence,
            seed=args.seed,
            aligned_output_dir=args.aligned_output_dir,
            sigma=args.sigma,
            sigma_iterations=args.sigma_iterations,
            min_source_points=args.min_source_points,
            min_reference_points=args.min_reference_points,
            min_fit_points=args.min_fit_points,
            min_eval_points=args.min_eval_points,
            min_sigma_points=args.min_sigma_points,
        )
        rows.append(metrics)
        item = transform.to_json()
        item["source"] = str(args.source)
        item["reference"] = str(reference)
        item["icp_rmse"] = metrics.icp_rmse
        item["source_to_ref_rmse"] = metrics.source_to_ref_rmse
        item["ref_to_source_rmse"] = metrics.ref_to_source_rmse
        transforms.append(item)

    if args.transform_json is not None:
        args.transform_json.parent.mkdir(parents=True, exist_ok=True)
        args.transform_json.write_text(json.dumps(transforms, ensure_ascii=False, indent=2), encoding="utf-8")

    output_text = render_output(rows, args.format)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(output_text, encoding="utf-8", newline="")
    else:
        sys.stdout.write(output_text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
