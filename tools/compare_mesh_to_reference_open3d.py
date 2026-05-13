#!/usr/bin/env python3
"""Mesh-to-mesh reference comparison using Open3D surface distances.

This tool is intended to match professional dental inspection software more
closely than the older point-to-point PLY comparison:

- PLY faces are used.
- A coarse PCA/ICP alignment from compare_ply_to_reference.py is refined with
  Open3D point-to-plane ICP.
- Distances are measured against triangle surfaces through RaycastingScene.
- Final statistics use 2.0-sigma clipping by default.
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import dataclass, asdict
from pathlib import Path

import numpy as np
import open3d as o3d

from compare_ply_to_reference import (
    parse_ply_vertices,
    run_icp,
    sigma_clip_distances,
    distance_stats,
)


@dataclass
class MeshMetrics:
    source: str
    reference: str
    source_vertices: int
    source_faces: int
    reference_vertices: int
    reference_faces: int
    coarse_icp_rmse: float
    coarse_icp_iterations: int
    fine_icp_fitness: float
    fine_icp_rmse: float
    sigma_threshold: float
    sigma_iterations: int
    ref_to_source_raw_rmse: float
    ref_to_source_sigma_kept_fraction: float
    ref_to_source_signed_min: float
    ref_to_source_signed_max: float
    ref_to_source_signed_median: float
    ref_to_source_signed_avg: float
    ref_to_source_signed_abs_avg: float
    ref_to_source_signed_rms: float
    ref_to_source_signed_std: float
    ref_to_source_signed_var: float
    ref_to_source_signed_avg_pos: float
    ref_to_source_signed_avg_neg: float
    ref_to_source_signed_p10: float
    ref_to_source_signed_p90: float
    ref_to_source_signed_p90_p10_half: float
    ref_to_source_central_interval_percent: float
    ref_to_source_central_interval_rms: float
    ref_to_source_central_interval_abs_avg: float
    ref_to_source_central_interval_p10: float
    ref_to_source_central_interval_p90: float
    ref_to_source_central_interval_p90_p10_half: float
    ref_to_source_central50_rms: float
    ref_to_source_central50_abs_avg: float
    ref_to_source_central50_p25: float
    ref_to_source_central50_p75: float
    ref_to_source_central50_p75_p25_half: float
    ref_to_source_mean: float
    ref_to_source_median: float
    ref_to_source_rmse: float
    ref_to_source_p10: float
    ref_to_source_p95: float
    ref_to_source_p99: float
    ref_to_source_max: float
    source_to_ref_raw_rmse: float
    source_to_ref_sigma_kept_fraction: float
    source_to_ref_signed_min: float
    source_to_ref_signed_max: float
    source_to_ref_signed_median: float
    source_to_ref_signed_avg: float
    source_to_ref_signed_abs_avg: float
    source_to_ref_signed_rms: float
    source_to_ref_signed_std: float
    source_to_ref_signed_var: float
    source_to_ref_signed_avg_pos: float
    source_to_ref_signed_avg_neg: float
    source_to_ref_signed_p10: float
    source_to_ref_signed_p90: float
    source_to_ref_signed_p90_p10_half: float
    source_to_ref_central_interval_percent: float
    source_to_ref_central_interval_rms: float
    source_to_ref_central_interval_abs_avg: float
    source_to_ref_central_interval_p10: float
    source_to_ref_central_interval_p90: float
    source_to_ref_central_interval_p90_p10_half: float
    source_to_ref_central50_rms: float
    source_to_ref_central50_abs_avg: float
    source_to_ref_central50_p25: float
    source_to_ref_central50_p75: float
    source_to_ref_central50_p75_p25_half: float
    source_to_ref_mean: float
    source_to_ref_median: float
    source_to_ref_rmse: float
    source_to_ref_p10: float
    source_to_ref_p95: float
    source_to_ref_p99: float
    source_to_ref_max: float


def load_mesh(path: Path) -> o3d.geometry.TriangleMesh:
    mesh = o3d.io.read_triangle_mesh(str(path), enable_post_processing=False)
    if len(mesh.vertices) < 6:
        raise ValueError(f"{path} has too few vertices: {len(mesh.vertices)}")
    if len(mesh.triangles) < 1:
        raise ValueError(f"{path} has no faces; surface-distance comparison requires mesh faces")
    return mesh


def apply_similarity(mesh: o3d.geometry.TriangleMesh, rotation: np.ndarray, translation: np.ndarray, scale: float) -> None:
    vertices = np.asarray(mesh.vertices)
    mesh.vertices = o3d.utility.Vector3dVector(scale * (vertices @ rotation.T) + translation)


def transform_points(points: np.ndarray, matrix: np.ndarray) -> np.ndarray:
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def sample_mesh(mesh: o3d.geometry.TriangleMesh, points: int, normal_radius: float) -> o3d.geometry.PointCloud:
    mesh.compute_vertex_normals()
    pcd = mesh.sample_points_uniformly(number_of_points=points, use_triangle_normal=True)
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius, max_nn=30))
    return pcd


def mesh_surface_distances(mesh: o3d.geometry.TriangleMesh, query_points: np.ndarray) -> np.ndarray:
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    query = o3d.core.Tensor(query_points.astype(np.float32), dtype=o3d.core.Dtype.Float32)
    return scene.compute_distance(query).numpy()


def mesh_surface_signed_distances(mesh: o3d.geometry.TriangleMesh, query_points: np.ndarray) -> np.ndarray:
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    query = o3d.core.Tensor(query_points.astype(np.float32), dtype=o3d.core.Dtype.Float32)
    closest = scene.compute_closest_points(query)
    closest_points = closest["points"].numpy()
    primitive_ids = closest["primitive_ids"].numpy().astype(np.int64)
    triangles = np.asarray(mesh.triangles)
    vertices = np.asarray(mesh.vertices)
    tri_vertices = vertices[triangles[primitive_ids]]
    normals = np.cross(tri_vertices[:, 1] - tri_vertices[:, 0], tri_vertices[:, 2] - tri_vertices[:, 0])
    normal_lengths = np.linalg.norm(normals, axis=1)
    valid = normal_lengths > 1e-12
    normals[valid] /= normal_lengths[valid, None]
    unsigned = np.linalg.norm(query_points - closest_points, axis=1)
    signs = np.sign(np.einsum("ij,ij->i", query_points - closest_points, normals))
    signs[signs == 0.0] = 1.0
    return unsigned * signs


def clipped_arrays(
    distances: np.ndarray,
    signed_distances: np.ndarray,
    sigma: float,
    sigma_iterations: int,
    min_points: int,
) -> tuple[np.ndarray, np.ndarray, float, float]:
    raw_stats = distance_stats(distances)
    mask = np.ones(len(distances), dtype=bool)
    if sigma > 0.0 and sigma_iterations > 0:
        for _ in range(sigma_iterations):
            current = distances[mask]
            if len(current) < min_points:
                raise ValueError(f"Sigma clipping left {len(current)} points, below {min_points}")
            cutoff = float(np.mean(current) + sigma * np.std(current))
            next_mask = mask & (distances <= cutoff)
            if int(next_mask.sum()) == int(mask.sum()):
                mask = next_mask
                break
            mask = next_mask
    clipped = distances[mask]
    if len(clipped) < min_points:
        raise ValueError(f"Sigma clipping left {len(clipped)} points, below {min_points}")
    return clipped, signed_distances[mask], raw_stats[2], float(len(clipped) / len(distances))


def signed_stats(distances: np.ndarray) -> tuple[float, ...]:
    positives = distances[distances > 0.0]
    negatives = distances[distances < 0.0]
    p10 = float(np.percentile(distances, 10))
    p90 = float(np.percentile(distances, 90))
    return (
        float(np.min(distances)),
        float(np.max(distances)),
        float(np.median(distances)),
        float(np.mean(distances)),
        float(np.mean(np.abs(distances))),
        float(np.sqrt(np.mean(distances * distances))),
        float(np.std(distances)),
        float(np.var(distances)),
        float(np.mean(positives)) if len(positives) else 0.0,
        float(np.mean(negatives)) if len(negatives) else 0.0,
        p10,
        p90,
        (p90 - p10) / 2.0,
    )


def central_interval_stats(distances: np.ndarray, interval_percent: float) -> tuple[float, ...]:
    if interval_percent <= 0.0 or interval_percent > 100.0:
        raise ValueError("--central-interval-percent must be in (0, 100]")
    lo = (100.0 - interval_percent) / 2.0
    hi = 100.0 - lo
    low_value = np.percentile(distances, lo)
    high_value = np.percentile(distances, hi)
    central = distances[(distances >= low_value) & (distances <= high_value)]
    p10 = float(np.percentile(central, 10))
    p90 = float(np.percentile(central, 90))
    return (
        float(np.sqrt(np.mean(central * central))),
        float(np.mean(np.abs(central))),
        p10,
        p90,
        (p90 - p10) / 2.0,
    )


def central50_stats(distances: np.ndarray) -> tuple[float, ...]:
    low_value = np.percentile(distances, 25)
    high_value = np.percentile(distances, 75)
    central = distances[(distances >= low_value) & (distances <= high_value)]
    p25 = float(np.percentile(central, 25))
    p75 = float(np.percentile(central, 75))
    return (
        float(np.sqrt(np.mean(central * central))),
        float(np.mean(np.abs(central))),
        p25,
        p75,
        (p75 - p25) / 2.0,
    )


def compare_one(
    source_path: Path,
    reference_path: Path,
    coarse_sample_points: int,
    coarse_voxel: float,
    coarse_trim_fraction: float,
    fine_source_samples: int,
    fine_reference_samples: int,
    fine_max_correspondence: float,
    fine_normal_radius: float,
    fine_method: str,
    sigma: float,
    sigma_iterations: int,
    min_sigma_points: int,
    central_interval_percent: float,
) -> MeshMetrics:
    source_vertices = parse_ply_vertices(source_path)
    reference_vertices = parse_ply_vertices(reference_path)
    source_fit = source_vertices
    reference_fit = reference_vertices
    if len(source_fit) > coarse_sample_points:
        idx = np.linspace(0, len(source_fit) - 1, coarse_sample_points, dtype=np.int64)
        source_fit = source_fit[idx]
    if len(reference_fit) > coarse_sample_points:
        idx = np.linspace(0, len(reference_fit) - 1, coarse_sample_points, dtype=np.int64)
        reference_fit = reference_fit[idx]

    coarse_transform, coarse_rmse, coarse_iters, _ = run_icp(
        source_fit,
        reference_fit,
        max_iterations=80,
        trim_fraction=coarse_trim_fraction,
        tolerance=1e-5,
        allow_scale=False,
        allow_reflection=False,
        max_correspondence=0.0,
    )

    source_mesh = load_mesh(source_path)
    reference_mesh = load_mesh(reference_path)
    apply_similarity(source_mesh, coarse_transform.rotation, coarse_transform.translation, coarse_transform.scale)

    source_pcd = sample_mesh(source_mesh, fine_source_samples, fine_normal_radius)
    reference_pcd = sample_mesh(reference_mesh, fine_reference_samples, fine_normal_radius)
    if fine_method == "point":
        fine_estimation = o3d.pipelines.registration.TransformationEstimationPointToPoint()
    elif fine_method == "plane":
        fine_estimation = o3d.pipelines.registration.TransformationEstimationPointToPlane()
    else:
        raise ValueError("--fine-method must be point or plane")

    fine = o3d.pipelines.registration.registration_icp(
        reference_pcd,
        source_pcd,
        fine_max_correspondence,
        np.eye(4),
        fine_estimation,
        o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=80),
    )

    reference_query = transform_points(np.asarray(reference_mesh.vertices), fine.transformation)
    r2s_dist = mesh_surface_distances(source_mesh, reference_query)
    r2s_signed = mesh_surface_signed_distances(source_mesh, reference_query)

    reference_mesh_fine = o3d.geometry.TriangleMesh(reference_mesh)
    reference_mesh_fine.vertices = o3d.utility.Vector3dVector(reference_query)
    s2r_dist = mesh_surface_distances(reference_mesh_fine, np.asarray(source_mesh.vertices))
    s2r_signed = mesh_surface_signed_distances(reference_mesh_fine, np.asarray(source_mesh.vertices))

    r2s_clipped, r2s_signed_clipped, r2s_raw_rmse, r2s_keep = clipped_arrays(
        r2s_dist, r2s_signed, sigma, sigma_iterations, min_sigma_points
    )
    s2r_clipped, s2r_signed_clipped, s2r_raw_rmse, s2r_keep = clipped_arrays(
        s2r_dist, s2r_signed, sigma, sigma_iterations, min_sigma_points
    )
    r2s_stats = distance_stats(r2s_clipped)
    s2r_stats = distance_stats(s2r_clipped)
    r2s_signed_stats = signed_stats(r2s_signed_clipped)
    s2r_signed_stats = signed_stats(s2r_signed_clipped)
    r2s_central_stats = central_interval_stats(r2s_signed_clipped, central_interval_percent)
    s2r_central_stats = central_interval_stats(s2r_signed_clipped, central_interval_percent)
    r2s_central50_stats = central50_stats(r2s_signed_clipped)
    s2r_central50_stats = central50_stats(s2r_signed_clipped)

    return MeshMetrics(
        source=str(source_path),
        reference=str(reference_path),
        source_vertices=len(source_mesh.vertices),
        source_faces=len(source_mesh.triangles),
        reference_vertices=len(reference_mesh.vertices),
        reference_faces=len(reference_mesh.triangles),
        coarse_icp_rmse=coarse_rmse,
        coarse_icp_iterations=coarse_iters,
        fine_icp_fitness=float(fine.fitness),
        fine_icp_rmse=float(fine.inlier_rmse),
        sigma_threshold=sigma,
        sigma_iterations=sigma_iterations,
        ref_to_source_raw_rmse=r2s_raw_rmse,
        ref_to_source_sigma_kept_fraction=r2s_keep,
        ref_to_source_signed_min=r2s_signed_stats[0],
        ref_to_source_signed_max=r2s_signed_stats[1],
        ref_to_source_signed_median=r2s_signed_stats[2],
        ref_to_source_signed_avg=r2s_signed_stats[3],
        ref_to_source_signed_abs_avg=r2s_signed_stats[4],
        ref_to_source_signed_rms=r2s_signed_stats[5],
        ref_to_source_signed_std=r2s_signed_stats[6],
        ref_to_source_signed_var=r2s_signed_stats[7],
        ref_to_source_signed_avg_pos=r2s_signed_stats[8],
        ref_to_source_signed_avg_neg=r2s_signed_stats[9],
        ref_to_source_signed_p10=r2s_signed_stats[10],
        ref_to_source_signed_p90=r2s_signed_stats[11],
        ref_to_source_signed_p90_p10_half=r2s_signed_stats[12],
        ref_to_source_central_interval_percent=central_interval_percent,
        ref_to_source_central_interval_rms=r2s_central_stats[0],
        ref_to_source_central_interval_abs_avg=r2s_central_stats[1],
        ref_to_source_central_interval_p10=r2s_central_stats[2],
        ref_to_source_central_interval_p90=r2s_central_stats[3],
        ref_to_source_central_interval_p90_p10_half=r2s_central_stats[4],
        ref_to_source_central50_rms=r2s_central50_stats[0],
        ref_to_source_central50_abs_avg=r2s_central50_stats[1],
        ref_to_source_central50_p25=r2s_central50_stats[2],
        ref_to_source_central50_p75=r2s_central50_stats[3],
        ref_to_source_central50_p75_p25_half=r2s_central50_stats[4],
        ref_to_source_mean=r2s_stats[0],
        ref_to_source_median=r2s_stats[1],
        ref_to_source_rmse=r2s_stats[2],
        ref_to_source_p10=float(np.percentile(r2s_clipped, 10)),
        ref_to_source_p95=r2s_stats[3],
        ref_to_source_p99=r2s_stats[4],
        ref_to_source_max=r2s_stats[5],
        source_to_ref_raw_rmse=s2r_raw_rmse,
        source_to_ref_sigma_kept_fraction=s2r_keep,
        source_to_ref_signed_min=s2r_signed_stats[0],
        source_to_ref_signed_max=s2r_signed_stats[1],
        source_to_ref_signed_median=s2r_signed_stats[2],
        source_to_ref_signed_avg=s2r_signed_stats[3],
        source_to_ref_signed_abs_avg=s2r_signed_stats[4],
        source_to_ref_signed_rms=s2r_signed_stats[5],
        source_to_ref_signed_std=s2r_signed_stats[6],
        source_to_ref_signed_var=s2r_signed_stats[7],
        source_to_ref_signed_avg_pos=s2r_signed_stats[8],
        source_to_ref_signed_avg_neg=s2r_signed_stats[9],
        source_to_ref_signed_p10=s2r_signed_stats[10],
        source_to_ref_signed_p90=s2r_signed_stats[11],
        source_to_ref_signed_p90_p10_half=s2r_signed_stats[12],
        source_to_ref_central_interval_percent=central_interval_percent,
        source_to_ref_central_interval_rms=s2r_central_stats[0],
        source_to_ref_central_interval_abs_avg=s2r_central_stats[1],
        source_to_ref_central_interval_p10=s2r_central_stats[2],
        source_to_ref_central_interval_p90=s2r_central_stats[3],
        source_to_ref_central_interval_p90_p10_half=s2r_central_stats[4],
        source_to_ref_central50_rms=s2r_central50_stats[0],
        source_to_ref_central50_abs_avg=s2r_central50_stats[1],
        source_to_ref_central50_p25=s2r_central50_stats[2],
        source_to_ref_central50_p75=s2r_central50_stats[3],
        source_to_ref_central50_p75_p25_half=s2r_central50_stats[4],
        source_to_ref_mean=s2r_stats[0],
        source_to_ref_median=s2r_stats[1],
        source_to_ref_rmse=s2r_stats[2],
        source_to_ref_p10=float(np.percentile(s2r_clipped, 10)),
        source_to_ref_p95=s2r_stats[3],
        source_to_ref_p99=s2r_stats[4],
        source_to_ref_max=s2r_stats[5],
    )


def collect_references(paths: list[Path], directory: Path | None) -> list[Path]:
    refs = list(paths)
    if directory:
        refs.extend(sorted(directory.glob("*.ply")))
    refs = [p for p in refs if p.name.endswith(".ply") and "-all" not in p.stem]
    if not refs:
        raise ValueError("No reference PLY files found")
    return refs


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--reference", nargs="*", type=Path, default=[])
    parser.add_argument("--reference-dir", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--format", choices=("csv", "json"), default="csv")
    parser.add_argument("--coarse-sample-points", type=int, default=8000)
    parser.add_argument("--coarse-voxel", type=float, default=0.2)
    parser.add_argument("--coarse-trim-fraction", type=float, default=0.6)
    parser.add_argument("--fine-source-samples", type=int, default=120000)
    parser.add_argument("--fine-reference-samples", type=int, default=60000)
    parser.add_argument("--fine-max-correspondence", type=float, default=2.0)
    parser.add_argument("--fine-normal-radius", type=float, default=1.0)
    parser.add_argument("--fine-method", choices=("point", "plane"), default="point")
    parser.add_argument("--sigma", type=float, default=2.0)
    parser.add_argument("--sigma-iterations", type=int, default=2)
    parser.add_argument("--min-sigma-points", type=int, default=1000)
    parser.add_argument("--central-interval-percent", type=float, default=80.0)
    args = parser.parse_args()

    rows = [
        compare_one(
            args.source,
            ref,
            coarse_sample_points=args.coarse_sample_points,
            coarse_voxel=args.coarse_voxel,
            coarse_trim_fraction=args.coarse_trim_fraction,
            fine_source_samples=args.fine_source_samples,
            fine_reference_samples=args.fine_reference_samples,
            fine_max_correspondence=args.fine_max_correspondence,
            fine_normal_radius=args.fine_normal_radius,
            fine_method=args.fine_method,
            sigma=args.sigma,
            sigma_iterations=args.sigma_iterations,
            min_sigma_points=args.min_sigma_points,
            central_interval_percent=args.central_interval_percent,
        )
        for ref in collect_references(args.reference, args.reference_dir)
    ]

    if args.format == "json":
        text = json.dumps([asdict(row) for row in rows], ensure_ascii=False, indent=2) + "\n"
    else:
        import io

        buffer = io.StringIO(newline="")
        writer = csv.DictWriter(buffer, fieldnames=list(asdict(rows[0]).keys()) if rows else [])
        writer.writeheader()
        for row in rows:
            writer.writerow(asdict(row))
        text = buffer.getvalue()

    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8", newline="")
    else:
        print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
