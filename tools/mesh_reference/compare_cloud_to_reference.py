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
from scipy.spatial import KDTree

from compare_ply_to_reference import (
    parse_ply_vertices,
    run_icp,
    sigma_clip_distances,
    distance_stats,
)


@dataclass
class FineIcpResult:
    transformation: np.ndarray
    fitness: float
    inlier_rmse: float
    iterations: int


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
    halfRange90_10Mm: float
    rmseMm: float
    meanAbsErrorMm: float
    maxAbsErrorMm: float
    within50umPercent: float
    within50umPercentSource: str
    inTolTrendPercent: float
    inTolTrendPercentSource: str
    inTolTrendWithin100umPercent: float
    inTolTrendWithin120umPercent: float
    inTolTrendWithin150umPercent: float
    inTolTrendStable60Within50umPercent: float
    inTolTrendStable60PointCount: int
    inTolTrendStable70Within50umPercent: float
    inTolTrendStable70PointCount: int
    inTolTrendStable80Within50umPercent: float
    inTolTrendStable80PointCount: int
    inTolTrendMutualCoverageWithin50umPercent: float
    inTolTrendMutualCoveragePointCount: int
    inTolTrendMutualCoveragePointRatio: float
    inTolTrendTargetNormalWithin50umPercent: float
    inTolTrendTargetNormalPointCount: int
    inTolTrendNormalAgree70Within50umPercent: float
    inTolTrendNormalAgree70PointCount: int
    inTolTrendNormalAgree85Within50umPercent: float
    inTolTrendNormalAgree85PointCount: int
    inTolTrendMutualNormal70Within50umPercent: float
    inTolTrendMutualNormal70PointCount: int
    inTolTrendMutualNormal85Within50umPercent: float
    inTolTrendMutualNormal85PointCount: int
    inTolTrendBoundary05Within50umPercent: float
    inTolTrendBoundary05PointCount: int
    inTolTrendBoundary10Within50umPercent: float
    inTolTrendBoundary10PointCount: int
    meditLikeInTolPercent: float
    meditLikeInTolPercentSource: str
    pointCount: int
    icpFitness: float
    icpInlierRmseMm: float
    validPointRatio: float
    meditLikeDistanceMethod: str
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
    ref_to_source_within_0_05: float
    ref_to_source_normal_projection_sigma_kept_fraction: float
    ref_to_source_normal_projection_central_interval_rms: float
    ref_to_source_normal_projection_central_interval_abs_avg: float
    ref_to_source_normal_projection_central_interval_p10: float
    ref_to_source_normal_projection_central_interval_p90: float
    ref_to_source_normal_projection_central_interval_p90_p10_half: float
    ref_to_source_normal_projection_rmse: float
    ref_to_source_normal_projection_mean_abs_error: float
    ref_to_source_normal_projection_max_abs_error: float
    ref_to_source_normal_projection_within_0_05: float
    ref_to_source_normal_projection_central_interval_within_0_05: float
    ref_to_source_normal_projection_median_centered_within_0_05: float
    ref_to_source_normal_projection_central_interval_median_centered_within_0_05: float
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
    source_to_ref_within_0_05: float
    source_to_ref_normal_projection_sigma_kept_fraction: float
    source_to_ref_normal_projection_central_interval_rms: float
    source_to_ref_normal_projection_central_interval_abs_avg: float
    source_to_ref_normal_projection_central_interval_p10: float
    source_to_ref_normal_projection_central_interval_p90: float
    source_to_ref_normal_projection_central_interval_p90_p10_half: float
    source_to_ref_normal_projection_rmse: float
    source_to_ref_normal_projection_mean_abs_error: float
    source_to_ref_normal_projection_max_abs_error: float
    source_to_ref_normal_projection_within_0_05: float
    source_to_ref_normal_projection_central_interval_within_0_05: float
    source_to_ref_normal_projection_median_centered_within_0_05: float
    source_to_ref_normal_projection_central_interval_median_centered_within_0_05: float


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


def transform_normals(normals: np.ndarray, matrix: np.ndarray) -> np.ndarray:
    transformed = normals @ matrix[:3, :3].T
    lengths = np.linalg.norm(transformed, axis=1)
    valid = lengths > 1e-12
    transformed[valid] /= lengths[valid, None]
    transformed[~valid] = 0.0
    return transformed


def fit_rigid_transform(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    src_centroid = src.mean(axis=0)
    dst_centroid = dst.mean(axis=0)
    src_centered = src - src_centroid
    dst_centered = dst - dst_centroid
    u, _, vt = np.linalg.svd(src_centered.T @ dst_centered)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0.0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    translation = dst_centroid - src_centroid @ rotation.T

    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def trimmed_correspondence_mask(
    distances: np.ndarray,
    trim_fraction: float,
    max_correspondence: float,
    min_pairs: int,
) -> np.ndarray:
    if len(distances) == 0:
        return np.zeros(0, dtype=bool)

    mask = np.isfinite(distances)
    if max_correspondence > 0.0:
        mask &= distances <= max_correspondence
    valid_indices = np.flatnonzero(mask)
    if len(valid_indices) == 0:
        return mask

    if 0.0 < trim_fraction < 1.0:
        keep_count = max(min_pairs, int(np.floor(len(valid_indices) * trim_fraction)))
        keep_count = min(keep_count, len(valid_indices))
        closest_local = np.argsort(distances[valid_indices])[:keep_count]
        trimmed = np.zeros(len(distances), dtype=bool)
        trimmed[valid_indices[closest_local]] = True
        return trimmed
    return mask


def run_trimmed_fine_icp(
    source_points: np.ndarray,
    target_points: np.ndarray,
    trim_fraction: float,
    max_correspondence: float,
    max_iterations: int,
    tolerance: float,
    min_pairs: int = 6,
) -> FineIcpResult:
    if len(source_points) < min_pairs or len(target_points) < min_pairs:
        raise ValueError("trimmed ICP needs enough source and target points")

    tree = KDTree(source_points)
    transform = np.eye(4)
    previous_rmse = np.inf
    last_mask = np.zeros(len(target_points), dtype=bool)
    last_distances = np.empty(0, dtype=np.float64)
    iteration = 0

    for iteration in range(1, max_iterations + 1):
        transformed = transform_points(target_points, transform)
        distances, indices = tree.query(transformed, k=1)
        distances = np.asarray(distances, dtype=np.float64)
        indices = np.asarray(indices, dtype=np.int64)
        mask = trimmed_correspondence_mask(
            distances,
            trim_fraction=trim_fraction,
            max_correspondence=max_correspondence,
            min_pairs=min_pairs,
        )
        if mask.sum() < min_pairs:
            break

        candidate = fit_rigid_transform(target_points[mask], source_points[indices[mask]])
        aligned = transform_points(target_points[mask], candidate)
        residual = aligned - source_points[indices[mask]]
        rmse = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
        transform = candidate
        last_mask = mask
        last_distances = distances[mask]

        if abs(previous_rmse - rmse) < tolerance:
            break
        previous_rmse = rmse

    if last_mask.sum() < min_pairs:
        transformed = transform_points(target_points, transform)
        distances, _ = tree.query(transformed, k=1)
        distances = np.asarray(distances, dtype=np.float64)
        last_mask = trimmed_correspondence_mask(
            distances,
            trim_fraction=trim_fraction,
            max_correspondence=max_correspondence,
            min_pairs=min_pairs,
        )
        last_distances = distances[last_mask]

    if last_mask.sum() < min_pairs:
        raise RuntimeError("trimmed fine ICP failed: not enough correspondences")

    return FineIcpResult(
        transformation=transform,
        fitness=float(last_mask.mean()),
        inlier_rmse=float(np.sqrt(np.mean(last_distances * last_distances))),
        iterations=iteration,
    )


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


def mesh_surface_normal_projection_distances(
    mesh: o3d.geometry.TriangleMesh, query_points: np.ndarray
) -> np.ndarray:
    """Signed distance projected onto the closest triangle normal.

    Medit Link's deviation setting can use a "perpendicular to data surface"
    method. This is the closest deterministic local approximation available
    from the mesh: find the closest triangle and project the residual onto that
    triangle's normal, instead of using the nearest-point Euclidean norm.
    """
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
    normals[~valid] = 0.0
    return np.einsum("ij,ij->i", query_points - closest_points, normals)


def mesh_closest_points(mesh: o3d.geometry.TriangleMesh, query_points: np.ndarray) -> np.ndarray:
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    query = o3d.core.Tensor(query_points.astype(np.float32), dtype=o3d.core.Dtype.Float32)
    return scene.compute_closest_points(query)["points"].numpy()


def mesh_closest_triangle_normals(mesh: o3d.geometry.TriangleMesh, query_points: np.ndarray) -> np.ndarray:
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    query = o3d.core.Tensor(query_points.astype(np.float32), dtype=o3d.core.Dtype.Float32)
    primitive_ids = scene.compute_closest_points(query)["primitive_ids"].numpy().astype(np.int64)
    triangles = np.asarray(mesh.triangles)
    vertices = np.asarray(mesh.vertices)
    tri_vertices = vertices[triangles[primitive_ids]]
    normals = np.cross(tri_vertices[:, 1] - tri_vertices[:, 0], tri_vertices[:, 2] - tri_vertices[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-12
    normals[valid] /= lengths[valid, None]
    normals[~valid] = 0.0
    return normals


def mesh_boundary_vertices(mesh: o3d.geometry.TriangleMesh) -> np.ndarray:
    triangles = np.asarray(mesh.triangles)
    edge_counts: dict[tuple[int, int], int] = {}
    for tri in triangles:
        a, b, c = (int(tri[0]), int(tri[1]), int(tri[2]))
        for u, v in ((a, b), (b, c), (c, a)):
            edge = (u, v) if u < v else (v, u)
            edge_counts[edge] = edge_counts.get(edge, 0) + 1
    boundary = set()
    for (u, v), count in edge_counts.items():
        if count == 1:
            boundary.add(u)
            boundary.add(v)
    return np.array(sorted(boundary), dtype=np.int64)


def boundary_distance_mask(distances_to_boundary: np.ndarray, min_boundary_distance: float) -> np.ndarray:
    if min_boundary_distance < 0.0:
        raise ValueError("min_boundary_distance must be non-negative")
    return distances_to_boundary >= min_boundary_distance


def distances_to_vertices(query_points: np.ndarray, vertices: np.ndarray) -> np.ndarray:
    if len(vertices) == 0:
        return np.full(len(query_points), np.inf, dtype=np.float64)
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(vertices)
    tree = o3d.geometry.KDTreeFlann(pcd)
    distances = np.empty(len(query_points), dtype=np.float64)
    for idx, point in enumerate(query_points):
        _, _, squared = tree.search_knn_vector_3d(point, 1)
        distances[idx] = float(np.sqrt(squared[0])) if squared else np.inf
    return distances


def project_residuals_onto_normals(
    query_points: np.ndarray, closest_points: np.ndarray, query_normals: np.ndarray
) -> np.ndarray:
    if len(query_points) != len(closest_points) or len(query_points) != len(query_normals):
        raise ValueError("query_points, closest_points, and query_normals must have the same length")
    normals = np.array(query_normals, dtype=np.float64, copy=True)
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-12
    normals[valid] /= lengths[valid, None]
    normals[~valid] = 0.0
    return np.einsum("ij,ij->i", query_points - closest_points, normals)


def heatmap_colors(distances: np.ndarray, max_distance: float) -> np.ndarray:
    if max_distance <= 0.0:
        raise ValueError("--heatmap-max-mm must be positive")
    t = np.clip(distances / max_distance, 0.0, 1.0)
    anchors = np.array(
        [
            [0, 64, 255],
            [0, 220, 255],
            [0, 220, 64],
            [255, 220, 0],
            [255, 0, 0],
        ],
        dtype=np.float64,
    )
    scaled = t * (len(anchors) - 1)
    left = np.floor(scaled).astype(np.int64)
    right = np.clip(left + 1, 0, len(anchors) - 1)
    alpha = (scaled - left)[:, None]
    return np.round((1.0 - alpha) * anchors[left] + alpha * anchors[right]).astype(np.uint8)


def medit_like_signed_colors(
    values: np.ndarray,
    tolerance: float,
    max_abs_distance: float,
    gray_out_abs_distance: float | None = None,
) -> np.ndarray:
    if tolerance <= 0.0:
        raise ValueError("tolerance must be positive")
    if max_abs_distance <= tolerance:
        raise ValueError("max_abs_distance must be greater than tolerance")
    if gray_out_abs_distance is not None and gray_out_abs_distance <= tolerance:
        raise ValueError("gray_out_abs_distance must be greater than tolerance")
    colors = np.empty((len(values), 3), dtype=np.uint8)
    green = np.array([0, 220, 64], dtype=np.float64)
    negative = np.array([0, 180, 230], dtype=np.float64)
    negative_far = np.array([0, 0, 255], dtype=np.float64)
    positive = np.array([255, 220, 0], dtype=np.float64)
    positive_far = np.array([255, 0, 0], dtype=np.float64)
    inside = np.abs(values) <= tolerance
    colors[inside] = green.astype(np.uint8)
    pos = values > tolerance
    neg = values < -tolerance
    if np.any(pos):
        t = np.clip((values[pos] - tolerance) / (max_abs_distance - tolerance), 0.0, 1.0)
        colors[pos] = np.round((1.0 - t[:, None]) * positive + t[:, None] * positive_far)
    if np.any(neg):
        t = np.clip((-values[neg] - tolerance) / (max_abs_distance - tolerance), 0.0, 1.0)
        colors[neg] = np.round((1.0 - t[:, None]) * negative + t[:, None] * negative_far)
    if gray_out_abs_distance is not None:
        colors[np.abs(values) > gray_out_abs_distance] = np.array([150, 150, 150], dtype=np.uint8)
    return colors.astype(np.uint8)


def write_colored_mesh_ply(
    path: Path,
    mesh: o3d.geometry.TriangleMesh,
    distances: np.ndarray,
    max_distance: float,
) -> None:
    vertices = np.asarray(mesh.vertices)
    triangles = np.asarray(mesh.triangles)
    if len(vertices) != len(distances):
        raise ValueError(
            f"Heatmap distance count {len(distances)} does not match vertex count {len(vertices)}"
        )
    colors = heatmap_colors(distances, max_distance)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as handle:
        handle.write("ply\n")
        handle.write("format ascii 1.0\n")
        handle.write(f"element vertex {len(vertices)}\n")
        handle.write("property float x\n")
        handle.write("property float y\n")
        handle.write("property float z\n")
        handle.write("property uchar red\n")
        handle.write("property uchar green\n")
        handle.write("property uchar blue\n")
        handle.write(f"element face {len(triangles)}\n")
        handle.write("property list uchar int vertex_indices\n")
        handle.write("end_header\n")
        for (x, y, z), (r, g, b) in zip(vertices, colors):
            handle.write(f"{x:.9g} {y:.9g} {z:.9g} {int(r)} {int(g)} {int(b)}\n")
        for a, b, c in triangles:
            handle.write(f"3 {int(a)} {int(b)} {int(c)}\n")


def write_signed_heatmap_mesh_ply(
    path: Path,
    mesh: o3d.geometry.TriangleMesh,
    signed_values: np.ndarray,
    tolerance: float,
    max_abs_distance: float,
    gray_out_abs_distance: float | None,
) -> None:
    vertices = np.asarray(mesh.vertices)
    triangles = np.asarray(mesh.triangles)
    if len(vertices) != len(signed_values):
        raise ValueError(
            f"Signed heatmap value count {len(signed_values)} does not match vertex count {len(vertices)}"
        )
    colors = medit_like_signed_colors(
        signed_values, tolerance, max_abs_distance, gray_out_abs_distance
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as handle:
        handle.write("ply\n")
        handle.write("format ascii 1.0\n")
        handle.write(f"element vertex {len(vertices)}\n")
        handle.write("property float x\n")
        handle.write("property float y\n")
        handle.write("property float z\n")
        handle.write("property uchar red\n")
        handle.write("property uchar green\n")
        handle.write("property uchar blue\n")
        handle.write(f"element face {len(triangles)}\n")
        handle.write("property list uchar int vertex_indices\n")
        handle.write("end_header\n")
        for (x, y, z), (r, g, b) in zip(vertices, colors):
            handle.write(f"{x:.9g} {y:.9g} {z:.9g} {int(r)} {int(g)} {int(b)}\n")
        for a, b, c in triangles:
            handle.write(f"3 {int(a)} {int(b)} {int(c)}\n")


def write_signed_visual_faces_mesh_ply(
    path: Path,
    mesh: o3d.geometry.TriangleMesh,
    signed_values: np.ndarray,
    tolerance: float,
    max_abs_distance: float,
    gray_out_abs_distance: float | None,
    max_visual_edge_length: float | None,
) -> None:
    vertices = np.asarray(mesh.vertices)
    triangles = np.asarray(mesh.triangles)
    if len(vertices) != len(signed_values):
        raise ValueError(
            f"Signed heatmap value count {len(signed_values)} does not match vertex count {len(vertices)}"
        )
    colors = medit_like_signed_colors(
        signed_values, tolerance, max_abs_distance, gray_out_abs_distance
    )
    gray_vertices = np.all(colors == np.array([150, 150, 150], dtype=np.uint8), axis=1)
    triangles = filter_triangles_for_visualization(
        triangles,
        gray_vertices,
        vertices=vertices,
        max_edge_length=max_visual_edge_length,
    )
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as handle:
        handle.write("ply\n")
        handle.write("format ascii 1.0\n")
        handle.write(f"element vertex {len(vertices)}\n")
        handle.write("property float x\n")
        handle.write("property float y\n")
        handle.write("property float z\n")
        handle.write("property uchar red\n")
        handle.write("property uchar green\n")
        handle.write("property uchar blue\n")
        handle.write(f"element face {len(triangles)}\n")
        handle.write("property list uchar int vertex_indices\n")
        handle.write("end_header\n")
        for (x, y, z), (r, g, b) in zip(vertices, colors):
            handle.write(f"{x:.9g} {y:.9g} {z:.9g} {int(r)} {int(g)} {int(b)}\n")
        for a, b, c in triangles:
            handle.write(f"3 {int(a)} {int(b)} {int(c)}\n")


def filter_triangles_for_visualization(
    triangles: np.ndarray,
    gray_vertices: np.ndarray,
    vertices: np.ndarray | None = None,
    max_edge_length: float | None = None,
) -> np.ndarray:
    if len(gray_vertices) == 0:
        return triangles
    keep = ~np.any(gray_vertices[triangles], axis=1)
    if max_edge_length is not None:
        if max_edge_length <= 0.0:
            raise ValueError("max_edge_length must be positive")
        if vertices is None:
            raise ValueError("vertices are required when max_edge_length is set")
        tri_vertices = vertices[triangles]
        edge_lengths = np.stack(
            [
                np.linalg.norm(tri_vertices[:, 0] - tri_vertices[:, 1], axis=1),
                np.linalg.norm(tri_vertices[:, 1] - tri_vertices[:, 2], axis=1),
                np.linalg.norm(tri_vertices[:, 2] - tri_vertices[:, 0], axis=1),
            ],
            axis=1,
        )
        keep &= np.max(edge_lengths, axis=1) <= max_edge_length
    return triangles[keep]


def write_mask_mesh_ply(
    path: Path,
    mesh: o3d.geometry.TriangleMesh,
    denominator_mask: np.ndarray,
    values: np.ndarray,
    tolerance: float,
) -> None:
    vertices = np.asarray(mesh.vertices)
    triangles = np.asarray(mesh.triangles)
    if len(vertices) != len(denominator_mask) or len(vertices) != len(values):
        raise ValueError("Mask and value counts must match mesh vertex count")
    colors = np.full((len(vertices), 3), [150, 150, 150], dtype=np.uint8)
    in_tolerance = denominator_mask & (np.abs(values) <= tolerance)
    out_tolerance = denominator_mask & ~in_tolerance
    colors[in_tolerance] = [0, 190, 80]
    colors[out_tolerance] = [235, 130, 0]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as handle:
        handle.write("ply\n")
        handle.write("format ascii 1.0\n")
        handle.write(f"element vertex {len(vertices)}\n")
        handle.write("property float x\n")
        handle.write("property float y\n")
        handle.write("property float z\n")
        handle.write("property uchar red\n")
        handle.write("property uchar green\n")
        handle.write("property uchar blue\n")
        handle.write(f"element face {len(triangles)}\n")
        handle.write("property list uchar int vertex_indices\n")
        handle.write("end_header\n")
        for (x, y, z), (r, g, b) in zip(vertices, colors):
            handle.write(f"{x:.9g} {y:.9g} {z:.9g} {int(r)} {int(g)} {int(b)}\n")
        for a, b, c in triangles:
            handle.write(f"3 {int(a)} {int(b)} {int(c)}\n")


def show_heatmap_meshes(paths: list[Path]) -> None:
    geometries = []
    for path in paths:
        mesh = o3d.io.read_triangle_mesh(str(path), enable_post_processing=False)
        if len(mesh.vertices) == 0:
            raise ValueError(f"Heatmap mesh has no vertices: {path}")
        geometries.append(mesh)
    if geometries:
        o3d.visualization.draw_geometries(
            geometries,
            window_name="Plan A Mesh Precision Heatmap",
            width=1280,
            height=900,
        )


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


def sigma_clip_mask(
    distances: np.ndarray,
    sigma: float,
    sigma_iterations: int,
    min_points: int,
) -> np.ndarray:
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
    if int(mask.sum()) < min_points:
        raise ValueError(f"Sigma clipping left {int(mask.sum())} points, below {min_points}")
    return mask


def within_tolerance_fraction(distances: np.ndarray, tolerance: float) -> float:
    if tolerance < 0.0:
        raise ValueError("tolerance must be non-negative")
    if len(distances) == 0:
        return 0.0
    return float(np.mean(np.abs(distances) <= tolerance))


def keep_by_absolute_distance(distances: np.ndarray, max_abs_distance: float) -> np.ndarray:
    if max_abs_distance <= 0.0:
        raise ValueError("max_abs_distance must be positive")
    return np.abs(distances) <= max_abs_distance


def expand_local_mask(parent_mask: np.ndarray, local_mask: np.ndarray) -> np.ndarray:
    parent = np.asarray(parent_mask, dtype=bool)
    local = np.asarray(local_mask, dtype=bool)
    if int(parent.sum()) != len(local):
        raise ValueError("local_mask length must match the number of true values in parent_mask")
    expanded = np.zeros(len(parent), dtype=bool)
    expanded[np.flatnonzero(parent)] = local
    return expanded


def centered_within_tolerance(distances: np.ndarray, tolerance: float) -> tuple[float, int]:
    if len(distances) == 0:
        return 0.0, 0
    centered = distances - np.median(distances)
    return within_tolerance_fraction(centered, tolerance), len(centered)


def tolerance_fractions(distances: np.ndarray, tolerances: list[float]) -> dict[str, float]:
    result = {}
    for tolerance in tolerances:
        label = f"within_{tolerance:.2f}".replace(".", "_")
        result[label] = within_tolerance_fraction(distances, tolerance)
    return result


def centered_tolerance_for_stable_fraction(
    distances: np.ndarray, stable_percent: float, tolerance: float
) -> tuple[float, int]:
    stable = central_interval_values(distances, stable_percent)
    return centered_within_tolerance(stable, tolerance)


def mutual_coverage_mask(
    forward_distances: np.ndarray, backward_distances_at_match: np.ndarray, max_distance: float
) -> np.ndarray:
    if len(forward_distances) != len(backward_distances_at_match):
        raise ValueError("forward and backward distance arrays must have the same length")
    if max_distance <= 0.0:
        raise ValueError("max_distance must be positive")
    return (np.abs(forward_distances) <= max_distance) & (
        np.abs(backward_distances_at_match) <= max_distance
    )


def normal_agreement_mask(
    target_normals: np.ndarray, reference_normals: np.ndarray, min_abs_cosine: float
) -> np.ndarray:
    if len(target_normals) != len(reference_normals):
        raise ValueError("normal arrays must have the same length")
    if min_abs_cosine < 0.0 or min_abs_cosine > 1.0:
        raise ValueError("min_abs_cosine must be in [0, 1]")
    target = np.array(target_normals, dtype=np.float64, copy=True)
    reference = np.array(reference_normals, dtype=np.float64, copy=True)
    target_lengths = np.linalg.norm(target, axis=1)
    reference_lengths = np.linalg.norm(reference, axis=1)
    valid = (target_lengths > 1e-12) & (reference_lengths > 1e-12)
    target[valid] /= target_lengths[valid, None]
    reference[valid] /= reference_lengths[valid, None]
    cosine = np.zeros(len(target), dtype=np.float64)
    cosine[valid] = np.abs(np.einsum("ij,ij->i", target[valid], reference[valid]))
    return cosine >= min_abs_cosine


def combine_masks(masks: list[np.ndarray]) -> np.ndarray:
    if not masks:
        raise ValueError("at least one mask is required")
    combined = np.array(masks[0], dtype=bool, copy=True)
    for mask in masks[1:]:
        if len(mask) != len(combined):
            raise ValueError("all masks must have the same length")
        combined &= mask
    return combined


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


def central_interval_values(distances: np.ndarray, interval_percent: float) -> np.ndarray:
    if interval_percent <= 0.0 or interval_percent > 100.0:
        raise ValueError("--central-interval-percent must be in (0, 100]")
    lo = (100.0 - interval_percent) / 2.0
    hi = 100.0 - lo
    low_value = np.percentile(distances, lo)
    high_value = np.percentile(distances, hi)
    return distances[(distances >= low_value) & (distances <= high_value)]


def central_interval_mask(distances: np.ndarray, interval_percent: float) -> np.ndarray:
    if interval_percent <= 0.0 or interval_percent > 100.0:
        raise ValueError("--central-interval-percent must be in (0, 100]")
    lo = (100.0 - interval_percent) / 2.0
    hi = 100.0 - lo
    low_value = np.percentile(distances, lo)
    high_value = np.percentile(distances, hi)
    return (distances >= low_value) & (distances <= high_value)


def central_interval_stats(distances: np.ndarray, interval_percent: float) -> tuple[float, ...]:
    central = central_interval_values(distances, interval_percent)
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
    fine_trim_fraction: float,
    fine_max_iterations: int,
    sigma: float,
    sigma_iterations: int,
    min_sigma_points: int,
    central_interval_percent: float,
    heatmap_output_dir: Path | None,
    heatmap_max_mm: float,
    heatmap_gray_out_mm: float | None,
    heatmap_max_visual_edge_mm: float | None,
    show_heatmap: bool,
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
    elif fine_method == "trimmed-point":
        fine_estimation = None
    else:
        raise ValueError("--fine-method must be point, plane, or trimmed-point")

    if fine_method == "trimmed-point":
        fine = run_trimmed_fine_icp(
            source_points=np.asarray(source_pcd.points),
            target_points=np.asarray(reference_pcd.points),
            trim_fraction=fine_trim_fraction,
            max_correspondence=fine_max_correspondence,
            max_iterations=fine_max_iterations,
            tolerance=1e-7,
        )
    else:
        fine = o3d.pipelines.registration.registration_icp(
            reference_pcd,
            source_pcd,
            fine_max_correspondence,
            np.eye(4),
            fine_estimation,
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=fine_max_iterations),
        )

    reference_query = transform_points(np.asarray(reference_mesh.vertices), fine.transformation)
    reference_mesh.compute_vertex_normals()
    reference_normals_query = transform_normals(np.asarray(reference_mesh.vertex_normals), fine.transformation)
    reference_boundary_indices = mesh_boundary_vertices(reference_mesh)
    reference_boundary_vertices = np.asarray(reference_mesh.vertices)[reference_boundary_indices]
    reference_boundary_query = transform_points(reference_boundary_vertices, fine.transformation)
    r2s_boundary_distances = distances_to_vertices(reference_query, reference_boundary_query)
    r2s_dist = mesh_surface_distances(source_mesh, reference_query)
    r2s_signed = mesh_surface_signed_distances(source_mesh, reference_query)
    r2s_normal_projection = mesh_surface_normal_projection_distances(source_mesh, reference_query)
    r2s_closest_on_source = mesh_closest_points(source_mesh, reference_query)
    r2s_source_normals_at_match = mesh_closest_triangle_normals(source_mesh, reference_query)
    r2s_target_normal_projection = project_residuals_onto_normals(
        reference_query, r2s_closest_on_source, reference_normals_query
    )

    reference_mesh_fine = o3d.geometry.TriangleMesh(reference_mesh)
    reference_mesh_fine.vertices = o3d.utility.Vector3dVector(reference_query)
    r2s_backward_at_match = mesh_surface_distances(reference_mesh_fine, r2s_closest_on_source)
    s2r_dist = mesh_surface_distances(reference_mesh_fine, np.asarray(source_mesh.vertices))
    s2r_signed = mesh_surface_signed_distances(reference_mesh_fine, np.asarray(source_mesh.vertices))
    s2r_normal_projection = mesh_surface_normal_projection_distances(
        reference_mesh_fine, np.asarray(source_mesh.vertices)
    )

    r2s_clipped, r2s_signed_clipped, r2s_raw_rmse, r2s_keep = clipped_arrays(
        r2s_dist, r2s_signed, sigma, sigma_iterations, min_sigma_points
    )
    s2r_clipped, s2r_signed_clipped, s2r_raw_rmse, s2r_keep = clipped_arrays(
        s2r_dist, s2r_signed, sigma, sigma_iterations, min_sigma_points
    )
    r2s_projection_clipped, r2s_projection_signed_clipped, _, r2s_projection_keep = clipped_arrays(
        np.abs(r2s_normal_projection), r2s_normal_projection, sigma, sigma_iterations, min_sigma_points
    )
    (
        r2s_target_normal_clipped,
        r2s_target_normal_signed_clipped,
        _,
        r2s_target_normal_keep,
    ) = clipped_arrays(
        np.abs(r2s_target_normal_projection),
        r2s_target_normal_projection,
        sigma,
        sigma_iterations,
        min_sigma_points,
    )
    s2r_projection_clipped, s2r_projection_signed_clipped, _, s2r_projection_keep = clipped_arrays(
        np.abs(s2r_normal_projection), s2r_normal_projection, sigma, sigma_iterations, min_sigma_points
    )
    r2s_projection_sigma_mask = sigma_clip_mask(
        np.abs(r2s_normal_projection), sigma, sigma_iterations, min_sigma_points
    )
    r2s_projection_central_mask = expand_local_mask(
        r2s_projection_sigma_mask,
        central_interval_mask(r2s_normal_projection[r2s_projection_sigma_mask], central_interval_percent),
    )
    r2s_projection_centered_for_mask = np.zeros(len(r2s_normal_projection), dtype=np.float64)
    r2s_projection_centered_for_mask[r2s_projection_central_mask] = (
        r2s_normal_projection[r2s_projection_central_mask]
        - np.median(r2s_normal_projection[r2s_projection_central_mask])
    )
    r2s_stats = distance_stats(r2s_clipped)
    s2r_stats = distance_stats(s2r_clipped)
    r2s_signed_stats = signed_stats(r2s_signed_clipped)
    s2r_signed_stats = signed_stats(s2r_signed_clipped)
    r2s_central_stats = central_interval_stats(r2s_signed_clipped, central_interval_percent)
    s2r_central_stats = central_interval_stats(s2r_signed_clipped, central_interval_percent)
    r2s_central50_stats = central50_stats(r2s_signed_clipped)
    s2r_central50_stats = central50_stats(s2r_signed_clipped)
    r2s_projection_stats = distance_stats(r2s_projection_clipped)
    s2r_projection_stats = distance_stats(s2r_projection_clipped)
    r2s_projection_central_values = central_interval_values(
        r2s_projection_signed_clipped, central_interval_percent
    )
    r2s_target_normal_central_values = central_interval_values(
        r2s_target_normal_signed_clipped, central_interval_percent
    )
    s2r_projection_central_values = central_interval_values(
        s2r_projection_signed_clipped, central_interval_percent
    )
    r2s_projection_central_stats = central_interval_stats(
        r2s_projection_signed_clipped, central_interval_percent
    )
    s2r_projection_central_stats = central_interval_stats(
        s2r_projection_signed_clipped, central_interval_percent
    )
    r2s_projection_median_centered = (
        r2s_projection_signed_clipped - np.median(r2s_projection_signed_clipped)
    )
    s2r_projection_median_centered = (
        s2r_projection_signed_clipped - np.median(s2r_projection_signed_clipped)
    )
    r2s_projection_central_median_centered = (
        r2s_projection_central_values - np.median(r2s_projection_central_values)
    )
    r2s_target_normal_central_median_centered = (
        r2s_target_normal_central_values - np.median(r2s_target_normal_central_values)
    )
    s2r_projection_central_median_centered = (
        s2r_projection_central_values - np.median(s2r_projection_central_values)
    )
    r2s_projection_within = within_tolerance_fraction(r2s_projection_signed_clipped, 0.05)
    s2r_projection_within = within_tolerance_fraction(s2r_projection_signed_clipped, 0.05)
    r2s_projection_central_within = within_tolerance_fraction(r2s_projection_central_values, 0.05)
    s2r_projection_central_within = within_tolerance_fraction(s2r_projection_central_values, 0.05)
    r2s_projection_median_centered_within = within_tolerance_fraction(
        r2s_projection_median_centered, 0.05
    )
    s2r_projection_median_centered_within = within_tolerance_fraction(
        s2r_projection_median_centered, 0.05
    )
    r2s_projection_central_median_centered_within = within_tolerance_fraction(
        r2s_projection_central_median_centered, 0.05
    )
    r2s_target_normal_central_median_centered_within = within_tolerance_fraction(
        r2s_target_normal_central_median_centered, 0.05
    )
    s2r_projection_central_median_centered_within = within_tolerance_fraction(
        s2r_projection_central_median_centered, 0.05
    )
    r2s_stable60_within, r2s_stable60_count = centered_tolerance_for_stable_fraction(
        r2s_projection_signed_clipped, 60.0, 0.05
    )
    r2s_stable70_within, r2s_stable70_count = centered_tolerance_for_stable_fraction(
        r2s_projection_signed_clipped, 70.0, 0.05
    )
    r2s_stable80_within, r2s_stable80_count = centered_tolerance_for_stable_fraction(
        r2s_projection_signed_clipped, 80.0, 0.05
    )
    r2s_mutual_mask = mutual_coverage_mask(r2s_dist, r2s_backward_at_match, 0.5)
    r2s_mutual_projection = r2s_normal_projection[r2s_mutual_mask]
    r2s_mutual_final_mask = np.zeros(len(r2s_normal_projection), dtype=bool)
    r2s_mutual_centered_for_mask = np.zeros(len(r2s_normal_projection), dtype=np.float64)
    if len(r2s_mutual_projection) >= min_sigma_points:
        r2s_mutual_clipped, r2s_mutual_signed_clipped, _, _ = clipped_arrays(
            np.abs(r2s_mutual_projection),
            r2s_mutual_projection,
            sigma,
            sigma_iterations,
            min_sigma_points,
        )
        r2s_mutual_central = central_interval_values(
            r2s_mutual_signed_clipped, central_interval_percent
        )
        r2s_mutual_centered = r2s_mutual_central - np.median(r2s_mutual_central)
        r2s_mutual_sigma_mask = sigma_clip_mask(
            np.abs(r2s_mutual_projection), sigma, sigma_iterations, min_sigma_points
        )
        r2s_mutual_central_local_mask = expand_local_mask(
            r2s_mutual_sigma_mask,
            central_interval_mask(
            r2s_mutual_projection[r2s_mutual_sigma_mask], central_interval_percent
            ),
        )
        r2s_mutual_final_mask = expand_local_mask(r2s_mutual_mask, r2s_mutual_central_local_mask)
        r2s_mutual_centered_for_mask[r2s_mutual_final_mask] = (
            r2s_normal_projection[r2s_mutual_final_mask] - np.median(r2s_mutual_central)
        )
        r2s_mutual_within = within_tolerance_fraction(r2s_mutual_centered, 0.05)
        r2s_mutual_count = len(r2s_mutual_centered)
        r2s_mutual_ratio = float(r2s_mutual_count / len(r2s_normal_projection))
    else:
        r2s_mutual_within = 0.0
        r2s_mutual_count = 0
        r2s_mutual_ratio = 0.0
    r2s_normal_agree70_mask = normal_agreement_mask(
        reference_normals_query, r2s_source_normals_at_match, 0.70
    )
    r2s_normal_agree85_mask = normal_agreement_mask(
        reference_normals_query, r2s_source_normals_at_match, 0.85
    )

    def normal_agreement_candidate(mask: np.ndarray) -> tuple[float, int]:
        projection = r2s_normal_projection[mask]
        if len(projection) < min_sigma_points:
            return 0.0, 0
        _, signed_clipped, _, _ = clipped_arrays(
            np.abs(projection), projection, sigma, sigma_iterations, min_sigma_points
        )
        central = central_interval_values(signed_clipped, central_interval_percent)
        centered = central - np.median(central)
        return within_tolerance_fraction(centered, 0.05), len(centered)

    r2s_normal_agree70_within, r2s_normal_agree70_count = normal_agreement_candidate(
        r2s_normal_agree70_mask
    )
    r2s_normal_agree85_within, r2s_normal_agree85_count = normal_agreement_candidate(
        r2s_normal_agree85_mask
    )
    r2s_mutual_normal70_within, r2s_mutual_normal70_count = normal_agreement_candidate(
        combine_masks([r2s_mutual_mask, r2s_normal_agree70_mask])
    )
    r2s_mutual_normal85_within, r2s_mutual_normal85_count = normal_agreement_candidate(
        combine_masks([r2s_mutual_mask, r2s_normal_agree85_mask])
    )

    def boundary_candidate(min_boundary_distance: float) -> tuple[float, int]:
        mask = boundary_distance_mask(r2s_boundary_distances, min_boundary_distance)
        projection = r2s_normal_projection[mask]
        if len(projection) < min_sigma_points:
            return 0.0, 0
        _, signed_clipped, _, _ = clipped_arrays(
            np.abs(projection), projection, sigma, sigma_iterations, min_sigma_points
        )
        central = central_interval_values(signed_clipped, central_interval_percent)
        centered = central - np.median(central)
        return within_tolerance_fraction(centered, 0.05), len(centered)

    r2s_boundary05_within, r2s_boundary05_count = boundary_candidate(0.5)
    r2s_boundary10_within, r2s_boundary10_count = boundary_candidate(1.0)

    if heatmap_output_dir is not None:
        stem = f"{source_path.stem}_vs_{reference_path.stem}"
        source_heatmap = heatmap_output_dir / f"{stem}_source_to_reference_heatmap.ply"
        reference_heatmap = heatmap_output_dir / f"{stem}_reference_to_source_heatmap.ply"
        reference_signed_heatmap = (
            heatmap_output_dir / f"{stem}_reference_signed_50um_green_heatmap.ply"
        )
        reference_signed_visual_faces = (
            heatmap_output_dir / f"{stem}_reference_signed_50um_green_visual_faces.ply"
        )
        intol_denominator = heatmap_output_dir / f"{stem}_reference_intol_denominator_mask.ply"
        mutual_denominator = heatmap_output_dir / f"{stem}_reference_mutual_coverage_mask.ply"
        write_colored_mesh_ply(
            source_heatmap,
            source_mesh,
            s2r_dist,
            heatmap_max_mm,
        )
        write_colored_mesh_ply(
            reference_heatmap,
            reference_mesh_fine,
            r2s_dist,
            heatmap_max_mm,
        )
        write_signed_heatmap_mesh_ply(
            reference_signed_heatmap,
            reference_mesh_fine,
            r2s_normal_projection,
            0.05,
            heatmap_max_mm,
            heatmap_gray_out_mm,
        )
        show_paths = [source_heatmap, reference_heatmap, reference_signed_heatmap]
        if heatmap_gray_out_mm is not None or heatmap_max_visual_edge_mm is not None:
            write_signed_visual_faces_mesh_ply(
                reference_signed_visual_faces,
                reference_mesh_fine,
                r2s_normal_projection,
                0.05,
                heatmap_max_mm,
                heatmap_gray_out_mm,
                heatmap_max_visual_edge_mm,
            )
            show_paths.append(reference_signed_visual_faces)
        write_mask_mesh_ply(
            intol_denominator,
            reference_mesh_fine,
            r2s_projection_central_mask,
            r2s_projection_centered_for_mask,
            0.05,
        )
        write_mask_mesh_ply(
            mutual_denominator,
            reference_mesh_fine,
            r2s_mutual_final_mask,
            r2s_mutual_centered_for_mask,
            0.05,
        )
        if show_heatmap:
            show_heatmap_meshes(show_paths + [intol_denominator, mutual_denominator])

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
        halfRange90_10Mm=r2s_projection_central_stats[4],
        rmseMm=r2s_projection_central_stats[0],
        meanAbsErrorMm=r2s_projection_central_stats[1],
        maxAbsErrorMm=r2s_projection_stats[5],
        within50umPercent=r2s_projection_within * 100.0,
        within50umPercentSource="target_to_reference_normal_projection_sigma2_abs_le_0_05",
        inTolTrendPercent=r2s_projection_central_median_centered_within * 100.0,
        inTolTrendPercentSource=(
            "trend_candidate_target_to_reference_normal_projection_sigma2_central80_"
            "median_centered_abs_le_0_05"
        ),
        inTolTrendWithin100umPercent=within_tolerance_fraction(
            r2s_projection_central_median_centered, 0.10
        )
        * 100.0,
        inTolTrendWithin120umPercent=within_tolerance_fraction(
            r2s_projection_central_median_centered, 0.12
        )
        * 100.0,
        inTolTrendWithin150umPercent=within_tolerance_fraction(
            r2s_projection_central_median_centered, 0.15
        )
        * 100.0,
        inTolTrendStable60Within50umPercent=r2s_stable60_within * 100.0,
        inTolTrendStable60PointCount=r2s_stable60_count,
        inTolTrendStable70Within50umPercent=r2s_stable70_within * 100.0,
        inTolTrendStable70PointCount=r2s_stable70_count,
        inTolTrendStable80Within50umPercent=r2s_stable80_within * 100.0,
        inTolTrendStable80PointCount=r2s_stable80_count,
        inTolTrendMutualCoverageWithin50umPercent=r2s_mutual_within * 100.0,
        inTolTrendMutualCoveragePointCount=r2s_mutual_count,
        inTolTrendMutualCoveragePointRatio=r2s_mutual_ratio,
        inTolTrendTargetNormalWithin50umPercent=(
            r2s_target_normal_central_median_centered_within * 100.0
        ),
        inTolTrendTargetNormalPointCount=len(r2s_target_normal_signed_clipped),
        inTolTrendNormalAgree70Within50umPercent=r2s_normal_agree70_within * 100.0,
        inTolTrendNormalAgree70PointCount=r2s_normal_agree70_count,
        inTolTrendNormalAgree85Within50umPercent=r2s_normal_agree85_within * 100.0,
        inTolTrendNormalAgree85PointCount=r2s_normal_agree85_count,
        inTolTrendMutualNormal70Within50umPercent=r2s_mutual_normal70_within * 100.0,
        inTolTrendMutualNormal70PointCount=r2s_mutual_normal70_count,
        inTolTrendMutualNormal85Within50umPercent=r2s_mutual_normal85_within * 100.0,
        inTolTrendMutualNormal85PointCount=r2s_mutual_normal85_count,
        inTolTrendBoundary05Within50umPercent=r2s_boundary05_within * 100.0,
        inTolTrendBoundary05PointCount=r2s_boundary05_count,
        inTolTrendBoundary10Within50umPercent=r2s_boundary10_within * 100.0,
        inTolTrendBoundary10PointCount=r2s_boundary10_count,
        meditLikeInTolPercent=r2s_projection_central_median_centered_within * 100.0,
        meditLikeInTolPercentSource=(
            "deprecated_alias_for_inTolTrendPercent_not_absolute_medit_value"
        ),
        pointCount=len(r2s_projection_signed_clipped),
        icpFitness=float(fine.fitness),
        icpInlierRmseMm=float(fine.inlier_rmse),
        validPointRatio=r2s_projection_keep,
        meditLikeDistanceMethod="target_to_reference_normal_projection_sigma2_central80",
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
        ref_to_source_within_0_05=within_tolerance_fraction(r2s_clipped, 0.05),
        ref_to_source_normal_projection_sigma_kept_fraction=r2s_projection_keep,
        ref_to_source_normal_projection_central_interval_rms=r2s_projection_central_stats[0],
        ref_to_source_normal_projection_central_interval_abs_avg=r2s_projection_central_stats[1],
        ref_to_source_normal_projection_central_interval_p10=r2s_projection_central_stats[2],
        ref_to_source_normal_projection_central_interval_p90=r2s_projection_central_stats[3],
        ref_to_source_normal_projection_central_interval_p90_p10_half=r2s_projection_central_stats[4],
        ref_to_source_normal_projection_rmse=r2s_projection_stats[2],
        ref_to_source_normal_projection_mean_abs_error=r2s_projection_stats[0],
        ref_to_source_normal_projection_max_abs_error=r2s_projection_stats[5],
        ref_to_source_normal_projection_within_0_05=r2s_projection_within,
        ref_to_source_normal_projection_central_interval_within_0_05=r2s_projection_central_within,
        ref_to_source_normal_projection_median_centered_within_0_05=(
            r2s_projection_median_centered_within
        ),
        ref_to_source_normal_projection_central_interval_median_centered_within_0_05=(
            r2s_projection_central_median_centered_within
        ),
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
        source_to_ref_within_0_05=within_tolerance_fraction(s2r_clipped, 0.05),
        source_to_ref_normal_projection_sigma_kept_fraction=s2r_projection_keep,
        source_to_ref_normal_projection_central_interval_rms=s2r_projection_central_stats[0],
        source_to_ref_normal_projection_central_interval_abs_avg=s2r_projection_central_stats[1],
        source_to_ref_normal_projection_central_interval_p10=s2r_projection_central_stats[2],
        source_to_ref_normal_projection_central_interval_p90=s2r_projection_central_stats[3],
        source_to_ref_normal_projection_central_interval_p90_p10_half=s2r_projection_central_stats[4],
        source_to_ref_normal_projection_rmse=s2r_projection_stats[2],
        source_to_ref_normal_projection_mean_abs_error=s2r_projection_stats[0],
        source_to_ref_normal_projection_max_abs_error=s2r_projection_stats[5],
        source_to_ref_normal_projection_within_0_05=s2r_projection_within,
        source_to_ref_normal_projection_central_interval_within_0_05=s2r_projection_central_within,
        source_to_ref_normal_projection_median_centered_within_0_05=(
            s2r_projection_median_centered_within
        ),
        source_to_ref_normal_projection_central_interval_median_centered_within_0_05=(
            s2r_projection_central_median_centered_within
        ),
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
    parser.add_argument("--fine-method", choices=("point", "plane", "trimmed-point"), default="point")
    parser.add_argument("--fine-trim-fraction", type=float, default=0.7)
    parser.add_argument("--fine-max-iterations", type=int, default=80)
    parser.add_argument("--sigma", type=float, default=2.0)
    parser.add_argument("--sigma-iterations", type=int, default=2)
    parser.add_argument("--min-sigma-points", type=int, default=1000)
    parser.add_argument("--central-interval-percent", type=float, default=80.0)
    parser.add_argument("--write-heatmap", action="store_true")
    parser.add_argument("--show-heatmap", action="store_true")
    parser.add_argument("--heatmap-output-dir", type=Path)
    parser.add_argument("--heatmap-max-mm", type=float, default=0.5)
    parser.add_argument("--heatmap-gray-out-mm", type=float)
    parser.add_argument("--heatmap-max-visual-edge-mm", type=float)
    args = parser.parse_args()
    heatmap_output_dir = args.heatmap_output_dir
    if args.show_heatmap:
        args.write_heatmap = True
    if args.write_heatmap and heatmap_output_dir is None:
        if args.output is None:
            raise ValueError("--write-heatmap requires --heatmap-output-dir when --output is not set")
        heatmap_output_dir = args.output.parent / "heatmaps"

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
            fine_trim_fraction=args.fine_trim_fraction,
            fine_max_iterations=args.fine_max_iterations,
            sigma=args.sigma,
            sigma_iterations=args.sigma_iterations,
            min_sigma_points=args.min_sigma_points,
            central_interval_percent=args.central_interval_percent,
            heatmap_output_dir=heatmap_output_dir if args.write_heatmap else None,
            heatmap_max_mm=args.heatmap_max_mm,
            heatmap_gray_out_mm=args.heatmap_gray_out_mm,
            heatmap_max_visual_edge_mm=args.heatmap_max_visual_edge_mm,
            show_heatmap=args.show_heatmap,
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
