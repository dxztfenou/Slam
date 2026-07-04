#!/usr/bin/env python3
"""Compare Tracking V3 and legacy world RT diagnostics and plot errors.

The input CSVs are produced by SlamSample:
  - TrackingV3WorldPoseDiagnostics.csv
  - LegacyWorldPoseDiagnostics.csv

The comparison matches rows by frameId after filtering hasWorldPose == 1.
Direct errors compare absolute world poses. Relative errors compare the
incremental motion between consecutive common frameIds and are usually the
better signal for locating the frame where tracking started to diverge.
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ModuleNotFoundError:
    plt = None


@dataclass
class PoseRecord:
    frame_id: int
    source_index: Optional[int]
    source_folder: str
    pose_source: str
    matrix: np.ndarray
    step_translation_mm: Optional[float]
    cumulative_translation_mm: Optional[float]


@dataclass
class CsvStatus:
    total_rows: int
    valid_frame_ids: List[int]
    missing_frame_ids: List[int]
    missing_source_indices: List[int]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot Tracking V3 vs legacy per-frame world RT comparison."
    )
    parser.add_argument("--v3-csv", required=True, type=Path)
    parser.add_argument("--legacy-csv", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    parser.add_argument("--label", default="world_pose_rt_compare")
    parser.add_argument("--top-n", type=int, default=20)
    parser.add_argument("--direct-translation-threshold-mm", type=float, default=5.0)
    parser.add_argument("--direct-rotation-threshold-deg", type=float, default=5.0)
    parser.add_argument("--relative-translation-threshold-mm", type=float, default=2.0)
    parser.add_argument("--relative-rotation-threshold-deg", type=float, default=2.0)
    return parser.parse_args()


def parse_bool(value: str) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes", "y"}


def parse_int(value: str) -> Optional[int]:
    value = str(value).strip()
    if not value:
        return None
    try:
        return int(float(value))
    except ValueError:
        return None


def parse_float(value: str) -> Optional[float]:
    value = str(value).strip()
    if not value:
        return None
    try:
        return float(value)
    except ValueError:
        return None


def require_float(row: Dict[str, str], key: str) -> float:
    value = parse_float(row.get(key, ""))
    if value is None:
        raise ValueError(f"missing numeric column {key}")
    return value


def matrix_from_row(row: Dict[str, str]) -> np.ndarray:
    matrix_keys = [
        "m00",
        "m01",
        "m02",
        "m03",
        "m10",
        "m11",
        "m12",
        "m13",
        "m20",
        "m21",
        "m22",
        "m23",
        "m30",
        "m31",
        "m32",
        "m33",
    ]
    if all(key in row and str(row[key]).strip() for key in matrix_keys):
        values = [require_float(row, key) for key in matrix_keys]
        return np.array(values, dtype=np.float64).reshape((4, 4))

    rotation_keys = ["r00", "r01", "r02", "r10", "r11", "r12", "r20", "r21", "r22"]
    if not all(key in row and str(row[key]).strip() for key in rotation_keys):
        raise ValueError("CSV row has neither m00..m33 nor r00..r22 columns")
    matrix = np.eye(4, dtype=np.float64)
    rotation = [require_float(row, key) for key in rotation_keys]
    matrix[:3, :3] = np.array(rotation, dtype=np.float64).reshape((3, 3))
    matrix[:3, 3] = [
        require_float(row, "tx"),
        require_float(row, "ty"),
        require_float(row, "tz"),
    ]
    return matrix


def read_pose_csv(path: Path) -> Tuple[Dict[int, PoseRecord], CsvStatus]:
    poses: Dict[int, PoseRecord] = {}
    valid_frame_ids: List[int] = []
    missing_frame_ids: List[int] = []
    missing_source_indices: List[int] = []
    total_rows = 0

    with path.open("r", newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            total_rows += 1
            frame_id = parse_int(row.get("frameId", ""))
            if frame_id is None:
                continue
            source_index = parse_int(row.get("sourceIndex", ""))
            has_world_pose = parse_bool(row.get("hasWorldPose", "0"))
            if not has_world_pose:
                missing_frame_ids.append(frame_id)
                if source_index is not None:
                    missing_source_indices.append(source_index)
                continue
            poses[frame_id] = PoseRecord(
                frame_id=frame_id,
                source_index=source_index,
                source_folder=row.get("sourceFolder", ""),
                pose_source=row.get("poseSource", ""),
                matrix=matrix_from_row(row),
                step_translation_mm=parse_float(row.get("stepTranslationMm", "")),
                cumulative_translation_mm=parse_float(
                    row.get("cumulativeTranslationMm", "")
                ),
            )
            valid_frame_ids.append(frame_id)

    return poses, CsvStatus(
        total_rows=total_rows,
        valid_frame_ids=sorted(valid_frame_ids),
        missing_frame_ids=sorted(missing_frame_ids),
        missing_source_indices=sorted(missing_source_indices),
    )


def rotation_angle_deg(rotation_delta: np.ndarray) -> float:
    value = (float(np.trace(rotation_delta)) - 1.0) * 0.5
    value = max(-1.0, min(1.0, value))
    return math.degrees(math.acos(value))


def pose_translation(matrix: np.ndarray) -> np.ndarray:
    return matrix[:3, 3].astype(np.float64)


def pose_rotation(matrix: np.ndarray) -> np.ndarray:
    return matrix[:3, :3].astype(np.float64)


def safe_inverse_transform(matrix: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    rotation = pose_rotation(matrix)
    translation = pose_translation(matrix)
    result[:3, :3] = rotation.T
    result[:3, 3] = -rotation.T @ translation
    return result


def percentile(values: Sequence[float], q: float) -> float:
    if not values:
        return float("nan")
    return float(np.percentile(np.asarray(values, dtype=np.float64), q))


def stats(values: Sequence[float]) -> Dict[str, float]:
    if not values:
        return {
            "count": 0,
            "mean": float("nan"),
            "median": float("nan"),
            "p95": float("nan"),
            "max": float("nan"),
        }
    array = np.asarray(values, dtype=np.float64)
    return {
        "count": int(array.size),
        "mean": float(np.mean(array)),
        "median": float(np.median(array)),
        "p95": float(np.percentile(array, 95)),
        "max": float(np.max(array)),
    }


def compact_ranges(values: Iterable[int]) -> str:
    sorted_values = sorted(set(int(v) for v in values))
    if not sorted_values:
        return "-"
    ranges: List[str] = []
    start = prev = sorted_values[0]
    for value in sorted_values[1:]:
        if value == prev + 1:
            prev = value
            continue
        ranges.append(f"{start}" if start == prev else f"{start}..{prev}")
        start = prev = value
    ranges.append(f"{start}" if start == prev else f"{start}..{prev}")
    return ",".join(ranges)


def write_csv(path: Path, rows: List[Dict[str, object]], fieldnames: List[str]) -> None:
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def plot_direct(
    path: Path,
    frame_ids: Sequence[int],
    direct_trans: Sequence[float],
    direct_rot: Sequence[float],
    direct_translation_threshold_mm: float,
    direct_rotation_threshold_deg: float,
) -> None:
    if plt is None:
        return
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    axes[0].plot(frame_ids, direct_trans, color="#1f77b4", linewidth=1.3)
    axes[0].axhline(direct_translation_threshold_mm, color="#555555", linestyle="--")
    axes[0].set_ylabel("translation diff (mm)")
    axes[0].grid(True, alpha=0.3)
    axes[0].set_title("Direct same-frame world RT error")

    axes[1].plot(frame_ids, direct_rot, color="#d62728", linewidth=1.3)
    axes[1].axhline(direct_rotation_threshold_deg, color="#555555", linestyle="--")
    axes[1].set_xlabel("frameId")
    axes[1].set_ylabel("rotation diff (deg)")
    axes[1].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def plot_relative(
    path: Path,
    pair_to: Sequence[int],
    relative_trans: Sequence[float],
    relative_rot: Sequence[float],
    relative_translation_threshold_mm: float,
    relative_rotation_threshold_deg: float,
) -> None:
    if plt is None:
        return
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    axes[0].plot(pair_to, relative_trans, color="#2ca02c", linewidth=1.3)
    axes[0].axhline(relative_translation_threshold_mm, color="#555555", linestyle="--")
    axes[0].set_ylabel("relative translation diff (mm)")
    axes[0].grid(True, alpha=0.3)
    axes[0].set_title("Consecutive-frame relative RT error")

    axes[1].plot(pair_to, relative_rot, color="#ff7f0e", linewidth=1.3)
    axes[1].axhline(relative_rotation_threshold_deg, color="#555555", linestyle="--")
    axes[1].set_xlabel("implicated frameId")
    axes[1].set_ylabel("relative rotation diff (deg)")
    axes[1].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def plot_trajectory(path: Path, legacy_xyz: np.ndarray, v3_xyz: np.ndarray) -> None:
    if plt is None:
        return
    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(
        legacy_xyz[:, 0],
        legacy_xyz[:, 1],
        legacy_xyz[:, 2],
        color="#1f77b4",
        linewidth=1.2,
        label="legacy",
    )
    ax.plot(
        v3_xyz[:, 0],
        v3_xyz[:, 1],
        v3_xyz[:, 2],
        color="#d62728",
        linewidth=1.2,
        label="tracking v3",
    )
    ax.scatter(legacy_xyz[0, 0], legacy_xyz[0, 1], legacy_xyz[0, 2], color="#1f77b4")
    ax.scatter(v3_xyz[0, 0], v3_xyz[0, 1], v3_xyz[0, 2], color="#d62728")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_zlabel("Z (mm)")
    ax.set_title("World trajectory")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def render_stats_line(name: str, values: Sequence[float], unit: str) -> str:
    s = stats(values)
    return (
        f"- {name}: count={s['count']} mean={s['mean']:.6f} {unit}, "
        f"median={s['median']:.6f} {unit}, p95={s['p95']:.6f} {unit}, "
        f"max={s['max']:.6f} {unit}"
    )


def main() -> int:
    args = parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    v3_poses, v3_status = read_pose_csv(args.v3_csv)
    legacy_poses, legacy_status = read_pose_csv(args.legacy_csv)
    common_frame_ids = sorted(set(v3_poses).intersection(legacy_poses))
    if not common_frame_ids:
        raise RuntimeError("no common valid frameIds between V3 and legacy")

    direct_rows: List[Dict[str, object]] = []
    frame_ids: List[int] = []
    source_indices: List[Optional[int]] = []
    direct_trans: List[float] = []
    direct_rot: List[float] = []
    legacy_xyz: List[np.ndarray] = []
    v3_xyz: List[np.ndarray] = []

    for frame_id in common_frame_ids:
        legacy = legacy_poses[frame_id]
        v3 = v3_poses[frame_id]
        legacy_matrix = legacy.matrix
        v3_matrix = v3.matrix
        source_index = legacy.source_index if legacy.source_index is not None else v3.source_index
        translation_error = float(
            np.linalg.norm(pose_translation(v3_matrix) - pose_translation(legacy_matrix))
        )
        rotation_error = rotation_angle_deg(
            pose_rotation(legacy_matrix).T @ pose_rotation(v3_matrix)
        )
        frame_ids.append(frame_id)
        source_indices.append(source_index)
        direct_trans.append(translation_error)
        direct_rot.append(rotation_error)
        legacy_xyz.append(pose_translation(legacy_matrix))
        v3_xyz.append(pose_translation(v3_matrix))
        direct_rows.append(
            {
                "frameId": frame_id,
                "sourceIndex": source_index if source_index is not None else "",
                "legacyPoseSource": legacy.pose_source,
                "v3PoseSource": v3.pose_source,
                "legacyTx": pose_translation(legacy_matrix)[0],
                "legacyTy": pose_translation(legacy_matrix)[1],
                "legacyTz": pose_translation(legacy_matrix)[2],
                "v3Tx": pose_translation(v3_matrix)[0],
                "v3Ty": pose_translation(v3_matrix)[1],
                "v3Tz": pose_translation(v3_matrix)[2],
                "directTranslationMm": translation_error,
                "directRotationDeg": rotation_error,
                "legacyStepTranslationMm": legacy.step_translation_mm
                if legacy.step_translation_mm is not None
                else "",
                "v3StepTranslationMm": v3.step_translation_mm
                if v3.step_translation_mm is not None
                else "",
            }
        )

    relative_rows: List[Dict[str, object]] = []
    pair_to: List[int] = []
    relative_trans: List[float] = []
    relative_rot: List[float] = []
    legacy_step: List[float] = []
    v3_step: List[float] = []
    for index in range(1, len(common_frame_ids)):
        from_id = common_frame_ids[index - 1]
        to_id = common_frame_ids[index]
        from_source_index = source_indices[index - 1]
        to_source_index = source_indices[index]
        frame_id_gap = to_id - from_id
        source_index_gap = (
            to_source_index - from_source_index
            if from_source_index is not None and to_source_index is not None
            else None
        )
        legacy_prev = legacy_poses[from_id].matrix
        legacy_curr = legacy_poses[to_id].matrix
        v3_prev = v3_poses[from_id].matrix
        v3_curr = v3_poses[to_id].matrix
        legacy_delta = safe_inverse_transform(legacy_prev) @ legacy_curr
        v3_delta = safe_inverse_transform(v3_prev) @ v3_curr
        translation_error = float(
            np.linalg.norm(pose_translation(v3_delta) - pose_translation(legacy_delta))
        )
        rotation_error = rotation_angle_deg(
            pose_rotation(legacy_delta).T @ pose_rotation(v3_delta)
        )
        legacy_step_mm = float(np.linalg.norm(pose_translation(legacy_delta)))
        v3_step_mm = float(np.linalg.norm(pose_translation(v3_delta)))
        source_index = source_indices[index]
        pair_to.append(to_id)
        relative_trans.append(translation_error)
        relative_rot.append(rotation_error)
        legacy_step.append(legacy_step_mm)
        v3_step.append(v3_step_mm)
        relative_rows.append(
            {
                "fromFrameId": from_id,
                "toFrameId": to_id,
                "fromSourceIndex": from_source_index
                if from_source_index is not None
                else "",
                "toSourceIndex": to_source_index if to_source_index is not None else "",
                "sourceIndex": source_index if source_index is not None else "",
                "frameIdGap": frame_id_gap,
                "sourceIndexGap": source_index_gap
                if source_index_gap is not None
                else "",
                "relativeTranslationMm": translation_error,
                "relativeRotationDeg": rotation_error,
                "legacyDeltaStepMm": legacy_step_mm,
                "v3DeltaStepMm": v3_step_mm,
                "deltaStepDiffMm": v3_step_mm - legacy_step_mm,
            }
        )

    direct_fieldnames = [
        "frameId",
        "sourceIndex",
        "legacyPoseSource",
        "v3PoseSource",
        "legacyTx",
        "legacyTy",
        "legacyTz",
        "v3Tx",
        "v3Ty",
        "v3Tz",
        "directTranslationMm",
        "directRotationDeg",
        "legacyStepTranslationMm",
        "v3StepTranslationMm",
    ]
    relative_fieldnames = [
        "fromFrameId",
        "toFrameId",
        "fromSourceIndex",
        "toSourceIndex",
        "sourceIndex",
        "frameIdGap",
        "sourceIndexGap",
        "relativeTranslationMm",
        "relativeRotationDeg",
        "legacyDeltaStepMm",
        "v3DeltaStepMm",
        "deltaStepDiffMm",
    ]

    comparison_csv = args.out_dir / f"{args.label}_direct.csv"
    relative_csv = args.out_dir / f"{args.label}_relative.csv"
    write_csv(comparison_csv, direct_rows, direct_fieldnames)
    write_csv(relative_csv, relative_rows, relative_fieldnames)

    direct_outliers = [
        row
        for row in direct_rows
        if float(row["directTranslationMm"]) > args.direct_translation_threshold_mm
        or float(row["directRotationDeg"]) > args.direct_rotation_threshold_deg
    ]
    relative_outliers = [
        row
        for row in relative_rows
        if float(row["relativeTranslationMm"]) > args.relative_translation_threshold_mm
        or float(row["relativeRotationDeg"]) > args.relative_rotation_threshold_deg
    ]
    outlier_csv = args.out_dir / f"{args.label}_outliers.csv"
    with outlier_csv.open("w", newline="", encoding="utf-8") as handle:
        fieldnames = [
            "kind",
            "frameId",
            "fromFrameId",
            "toFrameId",
            "sourceIndex",
            "frameIdGap",
            "sourceIndexGap",
            "translationMm",
            "rotationDeg",
            "legacyStepMm",
            "v3StepMm",
        ]
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in direct_outliers:
            writer.writerow(
                {
                    "kind": "direct",
                    "frameId": row["frameId"],
                    "fromFrameId": "",
                    "toFrameId": "",
                    "sourceIndex": row["sourceIndex"],
                    "frameIdGap": "",
                    "sourceIndexGap": "",
                    "translationMm": row["directTranslationMm"],
                    "rotationDeg": row["directRotationDeg"],
                    "legacyStepMm": row["legacyStepTranslationMm"],
                    "v3StepMm": row["v3StepTranslationMm"],
                }
            )
        for row in relative_outliers:
            writer.writerow(
                {
                    "kind": "relative",
                    "frameId": row["toFrameId"],
                    "fromFrameId": row["fromFrameId"],
                    "toFrameId": row["toFrameId"],
                    "sourceIndex": row["sourceIndex"],
                    "frameIdGap": row["frameIdGap"],
                    "sourceIndexGap": row["sourceIndexGap"],
                    "translationMm": row["relativeTranslationMm"],
                    "rotationDeg": row["relativeRotationDeg"],
                    "legacyStepMm": row["legacyDeltaStepMm"],
                    "v3StepMm": row["v3DeltaStepMm"],
                }
            )

    direct_png = args.out_dir / f"{args.label}_direct_error.png"
    relative_png = args.out_dir / f"{args.label}_relative_error.png"
    trajectory_png = args.out_dir / f"{args.label}_trajectory3d.png"
    plot_direct(
        direct_png,
        frame_ids,
        direct_trans,
        direct_rot,
        args.direct_translation_threshold_mm,
        args.direct_rotation_threshold_deg,
    )
    plot_relative(
        relative_png,
        pair_to,
        relative_trans,
        relative_rot,
        args.relative_translation_threshold_mm,
        args.relative_rotation_threshold_deg,
    )
    plot_trajectory(trajectory_png, np.vstack(legacy_xyz), np.vstack(v3_xyz))

    top_direct = sorted(
        direct_rows,
        key=lambda row: (
            float(row["directTranslationMm"]),
            float(row["directRotationDeg"]),
        ),
        reverse=True,
    )[: max(0, args.top_n)]
    top_relative = sorted(
        relative_rows,
        key=lambda row: (
            float(row["relativeTranslationMm"]),
            float(row["relativeRotationDeg"]),
        ),
        reverse=True,
    )[: max(0, args.top_n)]

    first_direct = next(iter(direct_outliers), None)
    first_relative = next(iter(relative_outliers), None)
    adjacent_relative_rows = [
        row
        for row in relative_rows
        if row["frameIdGap"] == 1 and row["sourceIndexGap"] == 1
    ]
    adjacent_relative_trans = [
        float(row["relativeTranslationMm"]) for row in adjacent_relative_rows
    ]
    adjacent_relative_rot = [
        float(row["relativeRotationDeg"]) for row in adjacent_relative_rows
    ]
    adjacent_relative_outliers = [
        row
        for row in adjacent_relative_rows
        if float(row["relativeTranslationMm"]) > args.relative_translation_threshold_mm
        or float(row["relativeRotationDeg"]) > args.relative_rotation_threshold_deg
    ]
    first_adjacent_relative = next(iter(adjacent_relative_outliers), None)
    v3_only = sorted(set(v3_status.valid_frame_ids) - set(legacy_status.valid_frame_ids))
    legacy_only = sorted(set(legacy_status.valid_frame_ids) - set(v3_status.valid_frame_ids))

    summary_path = args.out_dir / f"{args.label}_summary.md"
    with summary_path.open("w", encoding="utf-8") as handle:
        handle.write(f"# {args.label}\n\n")
        handle.write("## Inputs\n\n")
        handle.write(f"- V3 CSV: `{args.v3_csv}`\n")
        handle.write(f"- Legacy CSV: `{args.legacy_csv}`\n")
        handle.write(f"- Common valid frameIds: {len(common_frame_ids)}\n")
        handle.write(
            f"- FrameId range: {common_frame_ids[0]}..{common_frame_ids[-1]}\n"
        )
        handle.write(
            f"- SourceIndex range: {min(x for x in source_indices if x is not None)}.."
            f"{max(x for x in source_indices if x is not None)}\n\n"
        )

        handle.write("## Valid / Missing\n\n")
        handle.write(
            f"- V3: rows={v3_status.total_rows}, valid={len(v3_status.valid_frame_ids)}, "
            f"missing={len(v3_status.missing_frame_ids)}\n"
        )
        handle.write(
            f"- Legacy: rows={legacy_status.total_rows}, "
            f"valid={len(legacy_status.valid_frame_ids)}, "
            f"missing={len(legacy_status.missing_frame_ids)}\n"
        )
        handle.write(f"- V3 missing frameIds: {compact_ranges(v3_status.missing_frame_ids)}\n")
        handle.write(
            f"- Legacy missing frameIds: {compact_ranges(legacy_status.missing_frame_ids)}\n"
        )
        handle.write(f"- V3-only valid frameIds: {compact_ranges(v3_only)}\n")
        handle.write(f"- Legacy-only valid frameIds: {compact_ranges(legacy_only)}\n\n")

        handle.write("## Direct Same-Frame World RT\n\n")
        handle.write(render_stats_line("Translation", direct_trans, "mm") + "\n")
        handle.write(render_stats_line("Rotation", direct_rot, "deg") + "\n")
        if first_direct:
            handle.write(
                "- First direct threshold hit: "
                f"frameId={first_direct['frameId']} "
                f"sourceIndex={first_direct['sourceIndex']} "
                f"translation={float(first_direct['directTranslationMm']):.6f} mm "
                f"rotation={float(first_direct['directRotationDeg']):.6f} deg\n"
            )
        else:
            handle.write(
                f"- No direct threshold hit at {args.direct_translation_threshold_mm:.3f} mm / "
                f"{args.direct_rotation_threshold_deg:.3f} deg\n"
            )
        handle.write("\n")

        handle.write("## Relative Consecutive-Frame RT\n\n")
        handle.write(render_stats_line("Translation", relative_trans, "mm") + "\n")
        handle.write(render_stats_line("Rotation", relative_rot, "deg") + "\n")
        if first_relative:
            handle.write(
                "- First relative threshold hit: "
                f"pair={first_relative['fromFrameId']}->{first_relative['toFrameId']} "
                f"sourceIndex={first_relative['sourceIndex']} "
                f"gap={first_relative['sourceIndexGap']} "
                f"translation={float(first_relative['relativeTranslationMm']):.6f} mm "
                f"rotation={float(first_relative['relativeRotationDeg']):.6f} deg "
                f"legacyStep={float(first_relative['legacyDeltaStepMm']):.6f} mm "
                f"v3Step={float(first_relative['v3DeltaStepMm']):.6f} mm\n"
            )
        else:
            handle.write(
                f"- No relative threshold hit at {args.relative_translation_threshold_mm:.3f} mm / "
                f"{args.relative_rotation_threshold_deg:.3f} deg\n"
            )
        handle.write("\n")

        handle.write("## Adjacent SourceIndex Relative RT\n\n")
        handle.write(
            render_stats_line("Translation", adjacent_relative_trans, "mm") + "\n"
        )
        handle.write(render_stats_line("Rotation", adjacent_relative_rot, "deg") + "\n")
        if first_adjacent_relative:
            handle.write(
                "- First adjacent relative threshold hit: "
                f"pair={first_adjacent_relative['fromFrameId']}->{first_adjacent_relative['toFrameId']} "
                f"sourceIndex={first_adjacent_relative['sourceIndex']} "
                f"translation={float(first_adjacent_relative['relativeTranslationMm']):.6f} mm "
                f"rotation={float(first_adjacent_relative['relativeRotationDeg']):.6f} deg "
                f"legacyStep={float(first_adjacent_relative['legacyDeltaStepMm']):.6f} mm "
                f"v3Step={float(first_adjacent_relative['v3DeltaStepMm']):.6f} mm\n"
            )
        else:
            handle.write(
                f"- No adjacent relative threshold hit at {args.relative_translation_threshold_mm:.3f} mm / "
                f"{args.relative_rotation_threshold_deg:.3f} deg\n"
            )
        handle.write(
            "- Note: non-adjacent relative rows cross at least one missing frame and "
            "should not be read as a single-frame ICP divergence.\n\n"
        )

        handle.write(f"## Top {len(top_direct)} Direct Translation Differences\n\n")
        handle.write("| frameId | sourceIndex | trans mm | rot deg |\n")
        handle.write("|---:|---:|---:|---:|\n")
        for row in top_direct:
            handle.write(
                f"| {row['frameId']} | {row['sourceIndex']} | "
                f"{float(row['directTranslationMm']):.6f} | "
                f"{float(row['directRotationDeg']):.6f} |\n"
            )
        handle.write("\n")

        handle.write(f"## Top {len(top_relative)} Relative Translation Differences\n\n")
        handle.write(
            "| pair | sourceIndex | gap | rel trans mm | rel rot deg | legacy step mm | v3 step mm |\n"
        )
        handle.write("|---:|---:|---:|---:|---:|---:|---:|\n")
        for row in top_relative:
            handle.write(
                f"| {row['fromFrameId']}->{row['toFrameId']} | "
                f"{row['sourceIndex']} | "
                f"{row['sourceIndexGap']} | "
                f"{float(row['relativeTranslationMm']):.6f} | "
                f"{float(row['relativeRotationDeg']):.6f} | "
                f"{float(row['legacyDeltaStepMm']):.6f} | "
                f"{float(row['v3DeltaStepMm']):.6f} |\n"
            )
        handle.write("\n")

        handle.write("## Artifacts\n\n")
        handle.write(f"- Direct CSV: `{comparison_csv}`\n")
        handle.write(f"- Relative CSV: `{relative_csv}`\n")
        handle.write(f"- Outlier CSV: `{outlier_csv}`\n")
        handle.write(f"- Direct error plot: `{direct_png}`\n")
        handle.write(f"- Relative error plot: `{relative_png}`\n")
        handle.write(f"- Trajectory plot: `{trajectory_png}`\n")

    print(f"common_frames={len(common_frame_ids)}")
    print(render_stats_line("direct_translation", direct_trans, "mm"))
    print(render_stats_line("direct_rotation", direct_rot, "deg"))
    print(render_stats_line("relative_translation", relative_trans, "mm"))
    print(render_stats_line("relative_rotation", relative_rot, "deg"))
    print(f"summary={summary_path}")
    print(f"direct_plot={direct_png}")
    print(f"relative_plot={relative_png}")
    print(f"trajectory_plot={trajectory_png}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
