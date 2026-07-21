#!/usr/bin/env python3
"""Run SlamSample V3/legacy comparison matrix on local datasets.

Default matrix:
  - output260128_CastModel_bareEquip_01 Upper
  - output260128_CastModel_bareEquip_02 Lower
  - output260128_CastModel_bareEquip_03 Upper
  - output260128_CastModel_bareEquip_04 Upper
  - ranges: 0..300, 201..500, 301..600
  - modes: Tracking V3 smoke and legacy finish

The script keeps each run in an isolated output directory, enforces a per-run
timeout, runs the existing RT plot helper when both CSVs exist, and writes a
matrix summary table for later comparison.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_EXE = REPO_ROOT / "dist" / "bin" / "Release" / "SlamSample.exe"
DEFAULT_CONFIG = REPO_ROOT / "SlamSample" / "algPara.json"
DEFAULT_OUTPUT_ROOT = (
    REPO_ROOT / "dist" / "slamsample-dataset-matrix" / "latest"
)
DEFAULT_PLOT_SCRIPT = REPO_ROOT / "tools" / "plot_world_pose_rt_comparison.py"


@dataclass(frozen=True)
class DatasetCase:
    name: str
    path: Path


@dataclass(frozen=True)
class RangeCase:
    label: str
    start: int
    end: int


@dataclass(frozen=True)
class RunCase:
    dataset: DatasetCase
    range_case: RangeCase
    mode: str
    repetition: int = 1

    @property
    def label(self) -> str:
        suffix = f"_run{self.repetition}" if self.repetition > 1 else ""
        return f"{self.dataset.name}_{self.range_case.label}_{self.mode}{suffix}"


DEFAULT_DATASETS = [
    DatasetCase(
        "bareEquip01_upper",
        Path(r"D:\Data\output260128_CastModel_bareEquip_01\Upper"),
    ),
    DatasetCase(
        "bareEquip02_lower",
        Path(r"D:\Data\output260128_CastModel_bareEquip_02\Lower"),
    ),
    DatasetCase(
        "bareEquip03_upper",
        Path(r"D:\Data\output260128_CastModel_bareEquip_03\Upper"),
    ),
    DatasetCase(
        "bareEquip04_upper",
        Path(r"D:\Data\output260128_CastModel_bareEquip_04\Upper"),
    ),
]

DEFAULT_RANGES = [
    RangeCase("000_300", 0, 300),
    RangeCase("201_500", 201, 500),
    RangeCase("301_600", 301, 600),
]


RANGE_LABEL_RE = re.compile(r"^(\d+)_(\d+)$")


def parse_range_label(label: str) -> Optional[RangeCase]:
    match = RANGE_LABEL_RE.match(label)
    if not match:
        return None
    start = int(match.group(1))
    end = int(match.group(2))
    if end < start:
        return None
    normalized = f"{start:03d}_{end:03d}"
    return RangeCase(normalized, start, end)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run SlamSample V3/legacy matrix and summarize results."
    )
    parser.add_argument("--exe", type=Path, default=DEFAULT_EXE)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument(
        "--v3-config",
        type=Path,
        default=None,
        help=(
            "Optional config used only for V3 runs. Defaults to --config. "
            "Use this with --legacy-config when V3 and legacy require different "
            "runtime JSONs."
        ),
    )
    parser.add_argument(
        "--legacy-config",
        type=Path,
        default=None,
        help=(
            "Optional config used only for legacy runs. Defaults to --config. "
            "Use this to avoid accidentally running legacy with a TrackingV3 "
            "interface config."
        ),
    )
    parser.add_argument("--output-root", type=Path, default=DEFAULT_OUTPUT_ROOT)
    parser.add_argument("--plot-script", type=Path, default=DEFAULT_PLOT_SCRIPT)
    parser.add_argument("--timeout-sec", type=int, default=600)
    parser.add_argument("--finish-timeout-ms", type=int, default=600000)
    parser.add_argument(
        "--repetitions",
        type=int,
        choices=(1, 2),
        default=1,
        help=(
            "Run each V3/legacy row once or twice. With 2, execution order is "
            "V3-1, legacy-1, V3-2, legacy-2."
        ),
    )
    parser.add_argument(
        "--legacy-feed-sleep-ms",
        type=int,
        default=None,
        help=(
            "Optional harness-only override passed as SlamSample's final "
            "argument for legacy runs. Use 0 to run legacy without simulated "
            "input-frame pacing; omit to keep SlamSample's default nFPS pacing."
        ),
    )
    parser.add_argument(
        "--no-clean",
        action="store_true",
        help="Preserve the output root before running.",
    )
    parser.add_argument(
        "--skip-existing",
        action="store_true",
        help=(
            "Reuse completed run_summary.json files instead of rerunning. "
            "This also preserves the output root so existing summaries are not "
            "deleted before they can be reused."
        ),
    )
    parser.add_argument(
        "--mode-set",
        choices=("both", "v3", "legacy"),
        default="both",
        help="Run both modes, V3 only, or legacy only.",
    )
    parser.add_argument(
        "--datasets",
        nargs="+",
        default=None,
        help=(
            "Optional dataset names to run, for example "
            "bareEquip01_upper bareEquip02_lower."
        ),
    )
    parser.add_argument(
        "--ranges",
        nargs="+",
        default=None,
        help="Optional range labels to run, for example 201_500.",
    )
    parser.add_argument(
        "--legacy-baseline-root",
        type=Path,
        default=None,
        help=(
            "Use legacy CSVs from this previous matrix root when plotting "
            "V3-only reruns."
        ),
    )
    parser.add_argument(
        "--no-plot",
        action="store_true",
        help="Do not call plot_world_pose_rt_comparison.py after run pairs.",
    )
    parser.add_argument(
        "--prune-extra-ply",
        action="store_true",
        help=(
            "After collecting stats, delete generated PLY files except "
            "TrackingV3OctreeTsdfFusionMesh.ply."
        ),
    )
    parser.add_argument(
        "--skip-v3-tsdf-mesh",
        action="store_true",
        help=(
            "Disable Tracking V3 final TSDF mesh extraction/export for pure "
            "tracking-efficiency benchmarks. Leave off when visual PLY review "
            "is required."
        ),
    )
    return parser.parse_args()


def win_path(path: Path) -> str:
    return str(path)


def repo_absolute(path: Path) -> Path:
    if path.is_absolute():
        return path.resolve()
    return (REPO_ROOT / path).resolve()


def normalize_args(args: argparse.Namespace) -> argparse.Namespace:
    args.exe = repo_absolute(args.exe)
    args.config = repo_absolute(args.config)
    args.v3_config = repo_absolute(args.v3_config) if args.v3_config else args.config
    args.legacy_config = (
        repo_absolute(args.legacy_config) if args.legacy_config else args.config
    )
    args.output_root = repo_absolute(args.output_root)
    args.plot_script = repo_absolute(args.plot_script)
    if args.legacy_baseline_root:
        args.legacy_baseline_root = repo_absolute(args.legacy_baseline_root)
    return args


def config_for_mode(args: argparse.Namespace, mode: str) -> Path:
    if mode == "v3":
        return args.v3_config
    if mode == "legacy":
        return args.legacy_config
    return args.config


def ensure_clean_output(root: Path, clean: bool) -> None:
    if clean and root.exists():
        shutil.rmtree(root)
    root.mkdir(parents=True, exist_ok=True)


def parse_bool(value: str) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes", "y"}


def parse_int(value: str) -> Optional[int]:
    text = str(value).strip()
    if not text:
        return None
    try:
        return int(float(text))
    except ValueError:
        return None


def parse_float(value: str) -> Optional[float]:
    text = str(value).strip()
    if not text:
        return None
    try:
        return float(text)
    except ValueError:
        return None


TIMING_VALUE_RE = re.compile(r"([A-Za-z][A-Za-z0-9]*)=([-+]?\d+(?:\.\d+)?)")


def parse_slam_sample_timing(run_dir: Path, mode: str) -> Dict[str, object]:
    marker = "TRACKING_V3_SMOKE_TIMING" if mode == "v3" else "SLAM_SAMPLE_LEGACY_TIMING"
    empty: Dict[str, object] = {
        "harnessTimingSource": "",
        "harnessTotalSec": "",
        "harnessTotalNoFeedSleepSec": "",
        "harnessRuntimeRunSec": "",
        "harnessRuntimeRunSourceNeutralSec": "",
        "harnessRuntimeRunNoFeedSleepSec": "",
        "harnessInputProducerLoadSec": "",
        "harnessInputConsumerWaitSec": "",
        "harnessFedFrames": "",
        "harnessFeedSleepMs": "",
        "harnessFeedSleepCount": "",
        "harnessFeedSleepExpectedSec": "",
        "harnessFeedSleepSec": "",
        "harnessFinishSec": "",
        "harnessMeshExtractSec": "",
        "harnessMeshServiceExtractSec": "",
        "harnessMeshPcaSummarySec": "",
        "harnessMeshExportSec": "",
        "harnessDiagnosticsSec": "",
    }
    timing_candidates = [
        path for path in run_dir.glob("log_*") if path.is_file()
    ]
    for standard_name in ("stdout.txt", "stderr.txt"):
        standard_path = run_dir / standard_name
        if standard_path.is_file():
            timing_candidates.append(standard_path)
    for log_path in sorted(timing_candidates):
        try:
            lines = log_path.read_text(encoding="utf-8", errors="replace").splitlines()
        except OSError:
            continue
        for line in reversed(lines):
            if marker not in line:
                continue
            values = {key: value for key, value in TIMING_VALUE_RE.findall(line)}
            row = dict(empty)
            row["harnessTimingSource"] = str(log_path)
            mapping = {
                "totalSec": "harnessTotalSec",
                "totalNoFeedSleepSec": "harnessTotalNoFeedSleepSec",
                "runtimeRunSec": "harnessRuntimeRunSec",
                "runtimeRunSourceNeutralSec": "harnessRuntimeRunSourceNeutralSec",
                "runtimeRunNoFeedSleepSec": "harnessRuntimeRunNoFeedSleepSec",
                "inputProducerLoadSec": "harnessInputProducerLoadSec",
                "inputConsumerWaitSec": "harnessInputConsumerWaitSec",
                "fedFrames": "harnessFedFrames",
                "feedSleepMs": "harnessFeedSleepMs",
                "feedSleepCount": "harnessFeedSleepCount",
                "feedSleepExpectedSec": "harnessFeedSleepExpectedSec",
                "feedSleepSec": "harnessFeedSleepSec",
                "finishSec": "harnessFinishSec",
                "meshExtractSec": "harnessMeshExtractSec",
                "meshServiceExtractSec": "harnessMeshServiceExtractSec",
                "meshPcaSummarySec": "harnessMeshPcaSummarySec",
                "meshExportSec": "harnessMeshExportSec",
                "diagnosticsSec": "harnessDiagnosticsSec",
            }
            for source_key, row_key in mapping.items():
                parsed = parse_float(values.get(source_key, ""))
                if parsed is not None:
                    row[row_key] = f"{parsed:.3f}"
            return row
    return empty


def pose_csv_stats(path: Path) -> Dict[str, object]:
    stats: Dict[str, object] = {
        "exists": path.exists(),
        "rows": 0,
        "valid": 0,
        "missing": 0,
        "firstSourceIndex": "",
        "lastSourceIndex": "",
        "cumulativeTranslationMm": "",
        "maxStepTranslationMm": "",
    }
    if not path.exists():
        return stats

    source_indices: List[int] = []
    cumulative = ""
    max_step = 0.0
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            stats["rows"] = int(stats["rows"]) + 1
            if parse_bool(row.get("hasWorldPose", "")):
                stats["valid"] = int(stats["valid"]) + 1
                src = parse_int(row.get("sourceIndex", ""))
                if src is not None:
                    source_indices.append(src)
                step = parse_float(row.get("stepTranslationMm", ""))
                if step is not None:
                    max_step = max(max_step, step)
                cum = parse_float(row.get("cumulativeTranslationMm", ""))
                if cum is not None:
                    cumulative = f"{cum:.6f}"
            else:
                stats["missing"] = int(stats["missing"]) + 1
    if source_indices:
        stats["firstSourceIndex"] = min(source_indices)
        stats["lastSourceIndex"] = max(source_indices)
    if cumulative != "":
        stats["cumulativeTranslationMm"] = cumulative
    if max_step > 0.0:
        stats["maxStepTranslationMm"] = f"{max_step:.6f}"
    return stats


def read_numeric_csv(path: Path, key: str) -> List[float]:
    values: List[float] = []
    if not path.exists():
        return values
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            value = parse_float(row.get(key, ""))
            if value is not None and math.isfinite(value):
                values.append(value)
    return values


def percentile(values: Sequence[float], pct: float) -> str:
    if not values:
        return ""
    ordered = sorted(values)
    if len(ordered) == 1:
        return f"{ordered[0]:.6f}"
    pos = (len(ordered) - 1) * pct / 100.0
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return f"{ordered[lo]:.6f}"
    frac = pos - lo
    return f"{ordered[lo] * (1.0 - frac) + ordered[hi] * frac:.6f}"


def numeric_summary(values: Sequence[float]) -> Dict[str, str]:
    if not values:
        return {"mean": "", "p95": "", "max": ""}
    return {
        "mean": f"{sum(values) / len(values):.6f}",
        "p95": percentile(values, 95),
        "max": f"{max(values):.6f}",
    }


def count_outliers(path: Path) -> Tuple[int, int]:
    direct = 0
    relative = 0
    if not path.exists():
        return direct, relative
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            kind = str(row.get("kind", "")).strip().lower()
            if kind == "direct":
                direct += 1
            elif kind == "relative":
                relative += 1
    return direct, relative


def first_adjacent_relative_hit(relative_csv: Path) -> Dict[str, object]:
    empty = {
        "firstAdjacentHitPair": "",
        "firstAdjacentHitSourceIndex": "",
        "firstAdjacentHitTranslationMm": "",
        "firstAdjacentHitRotationDeg": "",
    }
    if not relative_csv.exists():
        return empty
    with relative_csv.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            source_gap = parse_int(row.get("sourceIndexGap", ""))
            if source_gap != 1:
                continue
            trans = parse_float(row.get("relativeTranslationMm", ""))
            rot = parse_float(row.get("relativeRotationDeg", ""))
            if trans is None or rot is None:
                continue
            if trans > 2.0 or rot > 2.0:
                return {
                    "firstAdjacentHitPair": (
                        f"{row.get('fromFrameId', '')}->{row.get('toFrameId', '')}"
                    ),
                    "firstAdjacentHitSourceIndex": row.get("sourceIndex", ""),
                    "firstAdjacentHitTranslationMm": f"{trans:.6f}",
                    "firstAdjacentHitRotationDeg": f"{rot:.6f}",
                }
    return empty


def ply_stats(path: Path) -> Dict[str, object]:
    stats: Dict[str, object] = {
        "exists": path.exists(),
        "vertices": "",
        "faces": "",
        "bytes": path.stat().st_size if path.exists() else "",
    }
    if not path.exists():
        return stats
    try:
        with path.open("r", encoding="utf-8", errors="ignore") as handle:
            for _ in range(80):
                line = handle.readline()
                if not line:
                    break
                parts = line.strip().split()
                if len(parts) == 3 and parts[0] == "element" and parts[1] == "vertex":
                    stats["vertices"] = parts[2]
                elif len(parts) == 3 and parts[0] == "element" and parts[1] == "face":
                    stats["faces"] = parts[2]
                elif line.strip() == "end_header":
                    break
    except OSError:
        pass
    return stats


def selected_cases(
    args: argparse.Namespace,
) -> Tuple[List[DatasetCase], List[RangeCase]]:
    datasets = DEFAULT_DATASETS
    ranges = DEFAULT_RANGES
    if args.datasets:
        selected = set(args.datasets)
        known = {dataset.name for dataset in DEFAULT_DATASETS}
        unknown = sorted(selected - known)
        if unknown:
            raise ValueError(f"unknown dataset name(s): {', '.join(unknown)}")
        datasets = [
            dataset for dataset in DEFAULT_DATASETS if dataset.name in selected
        ]
    if args.ranges:
        known = {range_case.label: range_case for range_case in DEFAULT_RANGES}
        ranges = []
        unknown = []
        for label in args.ranges:
            if label in known:
                ranges.append(known[label])
                continue
            parsed = parse_range_label(label)
            if parsed is None:
                unknown.append(label)
                continue
            ranges.append(parsed)
        if unknown:
            raise ValueError(f"unknown range label(s): {', '.join(sorted(unknown))}")
    return datasets, ranges


def prune_extra_ply(run_dir: Path) -> None:
    keep = {"trackingv3octreetsdffusionmesh.ply"}
    for path in run_dir.glob("*.ply"):
        if path.name.lower() in keep:
            continue
        try:
            path.unlink()
        except OSError as exc:
            print(f"warning: failed to delete {path}: {exc}", file=sys.stderr)


def run_dir_for_case(
    output_root: Path, case: RunCase, repetitions: int
) -> Path:
    base = output_root / case.dataset.name / case.range_case.label / case.mode
    return base if repetitions == 1 else base / f"run_{case.repetition}"


def run_process(
    cmd: Sequence[str], cwd: Path, timeout_sec: int, env: Dict[str, str]
) -> Dict[str, object]:
    started = time.monotonic()
    stdout_path = cwd / "stdout.txt"
    stderr_path = cwd / "stderr.txt"
    timed_out = False
    return_code: Optional[int] = None
    with stdout_path.open("w", encoding="utf-8", errors="replace") as stdout, (
        stderr_path.open("w", encoding="utf-8", errors="replace")
    ) as stderr:
        try:
            proc = subprocess.run(
                list(cmd),
                cwd=win_path(cwd),
                env=env,
                stdout=stdout,
                stderr=stderr,
                timeout=timeout_sec,
                check=False,
            )
            return_code = proc.returncode
        except subprocess.TimeoutExpired:
            timed_out = True
            return_code = None
    elapsed = time.monotonic() - started
    return {
        "returnCode": return_code if return_code is not None else "",
        "timedOut": timed_out,
        "elapsedSec": elapsed,
        "stdout": str(stdout_path),
        "stderr": str(stderr_path),
    }


def run_case(
    case: RunCase,
    args: argparse.Namespace,
    run_dir: Path,
) -> Dict[str, object]:
    summary_path = run_dir / "run_summary.json"
    if args.skip_existing and summary_path.exists():
        return json.loads(summary_path.read_text(encoding="utf-8"))

    run_dir.mkdir(parents=True, exist_ok=True)
    mode_arg = "v3-smoke" if case.mode == "v3" else "finish"
    log_tag = f"matrix_{case.label}"
    config_path = config_for_mode(args, case.mode)
    cmd = [
        win_path(args.exe),
        win_path(case.dataset.path),
        str(case.range_case.start),
        str(case.range_case.end),
        win_path(config_path),
        mode_arg,
        log_tag,
        str(args.finish_timeout_ms),
    ]
    if case.mode == "legacy" and args.legacy_feed_sleep_ms is not None:
        cmd.append(str(args.legacy_feed_sleep_ms))
    env = os.environ.copy()
    env["SLAM_SAMPLE_ENABLE_VTK"] = "0"
    env["SLAM_SAMPLE_PRINT_PARAMS"] = "0"
    env["SLAM_SAMPLE_EXPORT_MESH"] = "1"
    if case.mode == "v3":
        env["SLAM_SAMPLE_EXPORT_TRACKING_V3_TSDF_MESH"] = (
            "0" if args.skip_v3_tsdf_mesh else "1"
        )

    print(f"[RUN] {case.label}")
    process = run_process(cmd, run_dir, args.timeout_sec, env)
    elapsed_sec = float(process["elapsedSec"])
    requested_frames = case.range_case.end - case.range_case.start + 1
    pose_csv = (
        run_dir / "TrackingV3WorldPoseDiagnostics.csv"
        if case.mode == "v3"
        else run_dir / "LegacyWorldPoseDiagnostics.csv"
    )
    pose_stats = pose_csv_stats(pose_csv)
    timing_stats = parse_slam_sample_timing(run_dir, case.mode)
    if case.mode == "v3":
        mesh = ply_stats(run_dir / "TrackingV3OctreeTsdfFusionMesh.ply")
        point_map = ply_stats(run_dir / "TrackingV3PointCloudSurfaceMap.ply")
    else:
        mesh = ply_stats(run_dir / "FinalFusionFront.ply")
        point_map = {"exists": False, "vertices": "", "faces": "", "bytes": ""}

    row: Dict[str, object] = {
        "dataset": case.dataset.name,
        "dataPath": win_path(case.dataset.path),
        "range": case.range_case.label,
        "start": case.range_case.start,
        "end": case.range_case.end,
        "requestedFrames": requested_frames,
        "mode": case.mode,
        "repetition": case.repetition,
        "runDir": win_path(run_dir),
        "config": win_path(config_path),
        "command": " ".join(cmd),
        "returnCode": process["returnCode"],
        "timedOut": process["timedOut"],
        "elapsedSec": f"{elapsed_sec:.3f}",
        "secPerRequestedFrame": f"{elapsed_sec / requested_frames:.6f}",
        "elapsedTimingSource": "process",
        **timing_stats,
        "validWorldPoses": pose_stats["valid"],
        "missingWorldPoses": pose_stats["missing"],
        "poseRows": pose_stats["rows"],
        "firstSourceIndex": pose_stats["firstSourceIndex"],
        "lastSourceIndex": pose_stats["lastSourceIndex"],
        "cumulativeTranslationMm": pose_stats["cumulativeTranslationMm"],
        "maxStepTranslationMm": pose_stats["maxStepTranslationMm"],
        "meshExists": mesh["exists"],
        "meshVertices": mesh["vertices"],
        "meshFaces": mesh["faces"],
        "meshBytes": mesh["bytes"],
        "pointMapExists": point_map["exists"],
        "pointMapVertices": point_map["vertices"],
        "pointMapBytes": point_map["bytes"],
        "stdout": process["stdout"],
        "stderr": process["stderr"],
    }
    summary_path.write_text(
        json.dumps(row, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    if args.prune_extra_ply:
        prune_extra_ply(run_dir)
    return row


def run_plot_for_pair(
    dataset: DatasetCase,
    range_case: RangeCase,
    args: argparse.Namespace,
    output_root: Path,
    repetition: int = 1,
) -> Dict[str, object]:
    v3_dir = run_dir_for_case(
        output_root, RunCase(dataset, range_case, "v3", repetition), args.repetitions
    )
    legacy_root = args.legacy_baseline_root if args.legacy_baseline_root else output_root
    legacy_dir = run_dir_for_case(
        legacy_root,
        RunCase(dataset, range_case, "legacy", repetition),
        args.repetitions,
    )
    analysis_dir = output_root / dataset.name / range_case.label / "analysis"
    if args.repetitions > 1:
        analysis_dir /= f"run_{repetition}"
    analysis_dir.mkdir(parents=True, exist_ok=True)
    label = f"{dataset.name}_{range_case.label}"
    if args.repetitions > 1:
        label += f"_run{repetition}"
    v3_csv = v3_dir / "TrackingV3WorldPoseDiagnostics.csv"
    legacy_csv = legacy_dir / "LegacyWorldPoseDiagnostics.csv"
    row: Dict[str, object] = {
        "dataset": dataset.name,
        "range": range_case.label,
        "repetition": repetition,
        "analysisDir": win_path(analysis_dir),
        "plotReturnCode": "",
        "directMeanMm": "",
        "directP95Mm": "",
        "directMaxMm": "",
        "directMeanDeg": "",
        "directP95Deg": "",
        "directMaxDeg": "",
        "relativeMeanMm": "",
        "relativeP95Mm": "",
        "relativeMaxMm": "",
        "relativeMeanDeg": "",
        "relativeP95Deg": "",
        "relativeMaxDeg": "",
        "adjacentRelativeMeanMm": "",
        "adjacentRelativeP95Mm": "",
        "adjacentRelativeMaxMm": "",
        "adjacentRelativeMeanDeg": "",
        "adjacentRelativeP95Deg": "",
        "adjacentRelativeMaxDeg": "",
        "directOutliers": "",
        "relativeOutliers": "",
        "firstAdjacentHitPair": "",
        "firstAdjacentHitSourceIndex": "",
        "firstAdjacentHitTranslationMm": "",
        "firstAdjacentHitRotationDeg": "",
        "directPlot": "",
        "relativePlot": "",
    }
    if not v3_csv.exists() or not legacy_csv.exists() or args.no_plot:
        return row

    cmd = [
        sys.executable,
        win_path(args.plot_script),
        "--v3-csv",
        win_path(v3_csv),
        "--legacy-csv",
        win_path(legacy_csv),
        "--out-dir",
        win_path(analysis_dir),
        "--label",
        label,
        "--top-n",
        "30",
    ]
    env = os.environ.copy()
    print(f"[PLOT] {label}")
    proc = subprocess.run(cmd, cwd=win_path(REPO_ROOT), env=env, check=False)
    row["plotReturnCode"] = proc.returncode

    direct_csv = analysis_dir / f"{label}_direct.csv"
    relative_csv = analysis_dir / f"{label}_relative.csv"
    outlier_csv = analysis_dir / f"{label}_outliers.csv"
    direct_t = read_numeric_csv(direct_csv, "directTranslationMm")
    direct_r = read_numeric_csv(direct_csv, "directRotationDeg")
    rel_t = read_numeric_csv(relative_csv, "relativeTranslationMm")
    rel_r = read_numeric_csv(relative_csv, "relativeRotationDeg")

    adjacent_t: List[float] = []
    adjacent_r: List[float] = []
    if relative_csv.exists():
        with relative_csv.open(newline="", encoding="utf-8") as handle:
            reader = csv.DictReader(handle)
            for rel_row in reader:
                if parse_int(rel_row.get("sourceIndexGap", "")) != 1:
                    continue
                t = parse_float(rel_row.get("relativeTranslationMm", ""))
                r = parse_float(rel_row.get("relativeRotationDeg", ""))
                if t is not None:
                    adjacent_t.append(t)
                if r is not None:
                    adjacent_r.append(r)

    direct_ts = numeric_summary(direct_t)
    direct_rs = numeric_summary(direct_r)
    rel_ts = numeric_summary(rel_t)
    rel_rs = numeric_summary(rel_r)
    adj_ts = numeric_summary(adjacent_t)
    adj_rs = numeric_summary(adjacent_r)
    row.update(
        {
            "directMeanMm": direct_ts["mean"],
            "directP95Mm": direct_ts["p95"],
            "directMaxMm": direct_ts["max"],
            "directMeanDeg": direct_rs["mean"],
            "directP95Deg": direct_rs["p95"],
            "directMaxDeg": direct_rs["max"],
            "relativeMeanMm": rel_ts["mean"],
            "relativeP95Mm": rel_ts["p95"],
            "relativeMaxMm": rel_ts["max"],
            "relativeMeanDeg": rel_rs["mean"],
            "relativeP95Deg": rel_rs["p95"],
            "relativeMaxDeg": rel_rs["max"],
            "adjacentRelativeMeanMm": adj_ts["mean"],
            "adjacentRelativeP95Mm": adj_ts["p95"],
            "adjacentRelativeMaxMm": adj_ts["max"],
            "adjacentRelativeMeanDeg": adj_rs["mean"],
            "adjacentRelativeP95Deg": adj_rs["p95"],
            "adjacentRelativeMaxDeg": adj_rs["max"],
        }
    )
    direct_outliers, relative_outliers = count_outliers(outlier_csv)
    row["directOutliers"] = direct_outliers
    row["relativeOutliers"] = relative_outliers
    row.update(first_adjacent_relative_hit(relative_csv))
    direct_plot = analysis_dir / f"{label}_direct_error.png"
    relative_plot = analysis_dir / f"{label}_relative_error.png"
    row["directPlot"] = win_path(direct_plot) if direct_plot.exists() else ""
    row["relativePlot"] = win_path(relative_plot) if relative_plot.exists() else ""
    return row


def write_csv_rows(path: Path, rows: List[Dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames: List[str] = []
    for row in rows:
        for key in row.keys():
            if key not in fieldnames:
                fieldnames.append(key)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def get_row(
    rows: List[Dict[str, object]],
    dataset: str,
    range_label: str,
    mode: str,
    repetition: int = 1,
):
    for row in rows:
        row_repetition = int(row.get("repetition", 1))
        if (
            row["dataset"] == dataset
            and row["range"] == range_label
            and row["mode"] == mode
            and row_repetition == repetition
        ):
            return row
    return None


def make_paired_rows(
    run_rows: List[Dict[str, object]],
    datasets: Sequence[DatasetCase],
    ranges: Sequence[RangeCase],
    repetitions: int,
) -> List[Dict[str, object]]:
    paired: List[Dict[str, object]] = []
    for dataset in datasets:
        for range_case in ranges:
            row: Dict[str, object] = {
                "dataset": dataset.name,
                "range": range_case.label,
                "repetitions": repetitions,
                "comparable": False,
                "v3SourceNeutralRun1": "",
                "legacyNoFeedRun1": "",
                "ratioRun1": "",
                "v3SourceNeutralRun2": "",
                "legacyNoFeedRun2": "",
                "ratioRun2": "",
                "ratioMean": "",
                "ratioSpread": "",
            }
            ratios: List[float] = []
            v3_values: List[float] = []
            legacy_values: List[float] = []
            for repetition in range(1, repetitions + 1):
                v3 = get_row(run_rows, dataset.name, range_case.label, "v3", repetition)
                legacy = get_row(
                    run_rows, dataset.name, range_case.label, "legacy", repetition
                )
                v3_value = (
                    parse_float(str(v3.get("harnessRuntimeRunSourceNeutralSec", "")))
                    if v3
                    else None
                )
                legacy_value = (
                    parse_float(str(legacy.get("harnessRuntimeRunNoFeedSleepSec", "")))
                    if legacy
                    else None
                )
                v3_ok = v3 is not None and str(v3.get("returnCode", "")) == "0"
                legacy_ok = (
                    legacy is not None and str(legacy.get("returnCode", "")) == "0"
                )
                ratio = (
                    v3_value / legacy_value
                    if v3_ok
                    and legacy_ok
                    and v3_value is not None
                    and legacy_value is not None
                    and legacy_value > 0.0
                    else None
                )
                row[f"v3SourceNeutralRun{repetition}"] = (
                    f"{v3_value:.6f}" if v3_value is not None else ""
                )
                row[f"legacyNoFeedRun{repetition}"] = (
                    f"{legacy_value:.6f}" if legacy_value is not None else ""
                )
                row[f"ratioRun{repetition}"] = (
                    f"{ratio:.6f}x" if ratio is not None else ""
                )
                if ratio is not None:
                    ratios.append(ratio)
                    v3_values.append(v3_value)
                    legacy_values.append(legacy_value)
            if len(ratios) == repetitions:
                row["comparable"] = True
                row["ratioMean"] = f"{sum(ratios) / len(ratios):.6f}x"
                row["ratioSpread"] = f"{max(ratios) - min(ratios):.6f}x"
            paired.append(row)
    return paired


def paired_efficiency_summary(
    paired_rows: List[Dict[str, object]],
) -> Dict[str, object]:
    ratios: List[float] = []
    v3_values: List[float] = []
    legacy_values: List[float] = []
    for row in paired_rows:
        ratio = parse_float(str(row.get("ratioMean", "").rstrip("x")))
        if ratio is None:
            continue
        ratios.append(ratio)
        repetitions = int(row.get("repetitions", 1))
        for repetition in range(1, repetitions + 1):
            v3 = parse_float(
                str(row.get(f"v3SourceNeutralRun{repetition}", ""))
            )
            legacy = parse_float(
                str(row.get(f"legacyNoFeedRun{repetition}", ""))
            )
            if v3 is not None and legacy is not None and legacy > 0.0:
                v3_values.append(v3)
                legacy_values.append(legacy)
    return {
        "comparable": len(ratios),
        "mean": sum(ratios) / len(ratios) if ratios else None,
        "aggregate": sum(v3_values) / sum(legacy_values)
        if legacy_values and sum(legacy_values) > 0.0
        else None,
        "max": max(ratios) if ratios else None,
        "under08": sum(1 for ratio in ratios if ratio <= 0.8),
    }


def write_markdown(
    path: Path,
    run_rows: List[Dict[str, object]],
    compare_rows: List[Dict[str, object]],
    paired_rows: List[Dict[str, object]],
    datasets: Sequence[DatasetCase],
    ranges: Sequence[RangeCase],
) -> None:
    compare_lookup = {
        (row["dataset"], row["range"], int(row.get("repetition", 1))): row
        for row in compare_rows
    }
    lines: List[str] = []
    lines.append("# SlamSample Dataset Matrix Summary")
    lines.append("")
    lines.append("## Run Efficiency")
    lines.append("")
    lines.append(
        "| Dataset | Range | V3 status | V3 elapsed | V3 harness | V3 runtime | V3 source-neutral runtime | V3 input wait | V3 mesh extract | V3 mesh service | V3 mesh PCA | V3 mesh export | V3 valid | Legacy status | Legacy elapsed | Legacy harness | Legacy runtime | Legacy feed sleep | Legacy no-feed runtime | Legacy mesh extract | Legacy mesh export | Legacy valid | Harness ratio | Runtime no-feed ratio | Source-neutral runtime ratio |"
    )
    lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for dataset in datasets:
        for range_case in ranges:
            v3 = get_row(run_rows, dataset.name, range_case.label, "v3") or {}
            legacy = get_row(run_rows, dataset.name, range_case.label, "legacy") or {}
            v3_status = "timeout" if v3.get("timedOut") else v3.get("returnCode", "")
            legacy_status = (
                "timeout" if legacy.get("timedOut") else legacy.get("returnCode", "")
            )
            v3_harness = v3.get("harnessTotalSec", "")
            v3_runtime = v3.get("harnessRuntimeRunSec", "")
            v3_source_neutral_runtime = v3.get(
                "harnessRuntimeRunSourceNeutralSec", ""
            )
            v3_consumer_wait = v3.get("harnessInputConsumerWaitSec", "")
            v3_mesh_extract = v3.get("harnessMeshExtractSec", "")
            v3_mesh_service = v3.get("harnessMeshServiceExtractSec", "")
            v3_mesh_pca = v3.get("harnessMeshPcaSummarySec", "")
            v3_mesh_export = v3.get("harnessMeshExportSec", "")
            legacy_harness = legacy.get("harnessTotalSec", "")
            legacy_runtime = legacy.get("harnessRuntimeRunSec", "")
            legacy_feed_sleep = legacy.get("harnessFeedSleepSec", "")
            legacy_runtime_no_feed_sleep = legacy.get(
                "harnessRuntimeRunNoFeedSleepSec", ""
            )
            legacy_mesh_extract = legacy.get("harnessMeshExtractSec", "")
            legacy_mesh_export = legacy.get("harnessMeshExportSec", "")
            harness_ratio = ""
            runtime_no_feed_ratio = ""
            source_neutral_runtime_ratio = ""
            v3_harness_value = parse_float(str(v3_harness))
            legacy_harness_value = parse_float(str(legacy_harness))
            if (
                v3_harness_value is not None
                and legacy_harness_value is not None
                and legacy_harness_value > 0.0
            ):
                harness_ratio = f"{v3_harness_value / legacy_harness_value:.3f}x"
            v3_runtime_value = parse_float(str(v3_runtime))
            legacy_runtime_no_feed_sleep_value = parse_float(
                str(legacy_runtime_no_feed_sleep)
            )
            if (
                v3_runtime_value is not None
                and legacy_runtime_no_feed_sleep_value is not None
                and legacy_runtime_no_feed_sleep_value > 0.0
            ):
                runtime_no_feed_ratio = (
                    f"{v3_runtime_value / legacy_runtime_no_feed_sleep_value:.3f}x"
                )
            v3_source_neutral_runtime_value = parse_float(
                str(v3_source_neutral_runtime)
            )
            if (
                v3_source_neutral_runtime_value is not None
                and legacy_runtime_no_feed_sleep_value is not None
                and legacy_runtime_no_feed_sleep_value > 0.0
            ):
                source_neutral_runtime_ratio = (
                    f"{v3_source_neutral_runtime_value / legacy_runtime_no_feed_sleep_value:.3f}x"
                )
            lines.append(
                "| {dataset} | {range} | {v3_status} | {v3_sec} | {v3_harness} | {v3_runtime} | {v3_source_neutral_runtime} | {v3_consumer_wait} | {v3_mesh_extract} | {v3_mesh_service} | {v3_mesh_pca} | {v3_mesh_export} | {v3_valid} | {legacy_status} | {legacy_sec} | {legacy_harness} | {legacy_runtime} | {legacy_feed_sleep} | {legacy_runtime_no_feed_sleep} | {legacy_mesh_extract} | {legacy_mesh_export} | {legacy_valid} | {harness_ratio} | {runtime_no_feed_ratio} | {source_neutral_runtime_ratio} |".format(
                    dataset=dataset.name,
                    range=range_case.label,
                    v3_status=v3_status,
                    v3_sec=v3.get("elapsedSec", ""),
                    v3_harness=v3_harness,
                    v3_runtime=v3_runtime,
                    v3_source_neutral_runtime=v3_source_neutral_runtime,
                    v3_consumer_wait=v3_consumer_wait,
                    v3_mesh_extract=v3_mesh_extract,
                    v3_mesh_service=v3_mesh_service,
                    v3_mesh_pca=v3_mesh_pca,
                    v3_mesh_export=v3_mesh_export,
                    v3_valid=v3.get("validWorldPoses", ""),
                    legacy_status=legacy_status,
                    legacy_sec=legacy.get("elapsedSec", ""),
                    legacy_harness=legacy_harness,
                    legacy_runtime=legacy_runtime,
                    legacy_feed_sleep=legacy_feed_sleep,
                    legacy_runtime_no_feed_sleep=legacy_runtime_no_feed_sleep,
                    legacy_mesh_extract=legacy_mesh_extract,
                    legacy_mesh_export=legacy_mesh_export,
                    legacy_valid=legacy.get("validWorldPoses", ""),
                    harness_ratio=harness_ratio,
                    runtime_no_feed_ratio=runtime_no_feed_ratio,
                    source_neutral_runtime_ratio=source_neutral_runtime_ratio,
                )
            )
    lines.append("")
    lines.append("## Paired Source-Neutral Efficiency")
    lines.append("")
    lines.append(
        "| Dataset | Range | Comparable | Ratio run 1 | Ratio run 2 | Ratio mean | Ratio spread |"
    )
    lines.append("|---|---:|---:|---:|---:|---:|---:|")
    for row in paired_rows:
        lines.append(
            "| {dataset} | {range} | {comparable} | {run1} | {run2} | {mean} | {spread} |".format(
                dataset=row.get("dataset", ""),
                range=row.get("range", ""),
                comparable=row.get("comparable", False),
                run1=row.get("ratioRun1", ""),
                run2=row.get("ratioRun2", ""),
                mean=row.get("ratioMean", ""),
                spread=row.get("ratioSpread", ""),
            )
        )
    paired_summary = paired_efficiency_summary(paired_rows)
    lines.append("")
    lines.append(
        "- Comparable rows: {comparable}; mean ratio: {mean}; aggregate ratio: {aggregate}; max ratio: {max_ratio}; <=0.8x: {under08}/{comparable}".format(
            comparable=paired_summary["comparable"],
            mean=(
                f"{paired_summary['mean']:.3f}x"
                if paired_summary["mean"] is not None
                else ""
            ),
            aggregate=(
                f"{paired_summary['aggregate']:.3f}x"
                if paired_summary["aggregate"] is not None
                else ""
            ),
            max_ratio=(
                f"{paired_summary['max']:.3f}x"
                if paired_summary["max"] is not None
                else ""
            ),
            under08=paired_summary["under08"],
        )
    )
    lines.append("")
    lines.append("## RT Comparison")
    lines.append("")
    lines.append(
        "| Dataset | Range | Direct mean mm/deg | Direct p95 mm/deg | Adjacent relative mean mm/deg | Adjacent relative p95 mm/deg | Adjacent relative max mm/deg | First adjacent hit |"
    )
    lines.append("|---|---:|---:|---:|---:|---:|---:|---|")
    for dataset in datasets:
        for range_case in ranges:
            row = compare_lookup.get((dataset.name, range_case.label, 1), {})
            first_hit = row.get("firstAdjacentHitPair", "")
            if first_hit:
                first_hit = (
                    f"{first_hit} @src {row.get('firstAdjacentHitSourceIndex', '')} "
                    f"{row.get('firstAdjacentHitTranslationMm', '')}mm/"
                    f"{row.get('firstAdjacentHitRotationDeg', '')}deg"
                )
            lines.append(
                "| {dataset} | {range} | {dm}/{dr} | {dp}/{dpr} | {am}/{ar} | {ap}/{apr} | {ax}/{axr} | {hit} |".format(
                    dataset=dataset.name,
                    range=range_case.label,
                    dm=row.get("directMeanMm", ""),
                    dr=row.get("directMeanDeg", ""),
                    dp=row.get("directP95Mm", ""),
                    dpr=row.get("directP95Deg", ""),
                    am=row.get("adjacentRelativeMeanMm", ""),
                    ar=row.get("adjacentRelativeMeanDeg", ""),
                    ap=row.get("adjacentRelativeP95Mm", ""),
                    apr=row.get("adjacentRelativeP95Deg", ""),
                    ax=row.get("adjacentRelativeMaxMm", ""),
                    axr=row.get("adjacentRelativeMaxDeg", ""),
                    hit=first_hit,
                )
            )
    lines.append("")
    lines.append("## Output")
    lines.append("")
    lines.append(f"- Run CSV: `{path.parent / 'run_results.csv'}`")
    lines.append(f"- Compare CSV: `{path.parent / 'comparison_results.csv'}`")
    lines.append(f"- Paired CSV: `{path.parent / 'paired_results.csv'}`")
    lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    args = normalize_args(parse_args())
    if not args.exe.exists():
        print(f"missing SlamSample executable: {args.exe}", file=sys.stderr)
        return 2
    configs_to_check = {"default": args.config}
    if args.mode_set in {"both", "v3"}:
        configs_to_check["v3"] = args.v3_config
    if args.mode_set in {"both", "legacy"}:
        configs_to_check["legacy"] = args.legacy_config
    for label, config_path in configs_to_check.items():
        if not config_path.exists():
            print(f"missing {label} config: {config_path}", file=sys.stderr)
            return 2
    if not args.no_plot and not args.plot_script.exists():
        print(f"missing plot script: {args.plot_script}", file=sys.stderr)
        return 2
    if args.mode_set == "both" and args.v3_config == args.legacy_config:
        print(
            "warning: V3 and legacy runs share the same config; use "
            "--v3-config and --legacy-config when backend JSONs differ.",
            file=sys.stderr,
        )
    try:
        datasets, ranges = selected_cases(args)
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    for dataset in datasets:
        if not dataset.path.exists():
            print(f"missing dataset path: {dataset.path}", file=sys.stderr)
            return 2

    preserve_existing_output = args.no_clean or args.skip_existing
    if args.skip_existing and args.output_root.exists() and not args.no_clean:
        print(
            "[INFO] --skip-existing preserves the existing output root; "
            "omit --skip-existing to force a clean rerun.",
            flush=True,
        )
    ensure_clean_output(args.output_root, not preserve_existing_output)

    cases = [
        RunCase(dataset, range_case, mode, repetition)
        for dataset in datasets
        for range_case in ranges
        for repetition in range(1, args.repetitions + 1)
        for mode in ("v3", "legacy")
        if args.mode_set == "both" or args.mode_set == mode
    ]
    run_rows: List[Dict[str, object]] = []
    started = time.monotonic()
    for index, case in enumerate(cases, start=1):
        run_dir = run_dir_for_case(args.output_root, case, args.repetitions)
        print(f"[{index:02d}/{len(cases)}] {case.label}", flush=True)
        row = run_case(case, args, run_dir)
        run_rows.append(row)
        write_csv_rows(args.output_root / "run_results.partial.csv", run_rows)

    compare_rows: List[Dict[str, object]] = []
    for dataset in datasets:
        for range_case in ranges:
            for repetition in range(1, args.repetitions + 1):
                compare_rows.append(
                    run_plot_for_pair(
                        dataset,
                        range_case,
                        args,
                        args.output_root,
                        repetition,
                    )
                )

    paired_rows = make_paired_rows(
        run_rows, datasets, ranges, args.repetitions
    )

    write_csv_rows(args.output_root / "run_results.csv", run_rows)
    write_csv_rows(args.output_root / "comparison_results.csv", compare_rows)
    write_csv_rows(args.output_root / "paired_results.csv", paired_rows)
    write_markdown(
        args.output_root / "summary.md",
        run_rows,
        compare_rows,
        paired_rows,
        datasets,
        ranges,
    )
    elapsed = time.monotonic() - started
    manifest = {
        "elapsedSec": elapsed,
        "timeoutSec": args.timeout_sec,
        "finishTimeoutMs": args.finish_timeout_ms,
        "exe": win_path(args.exe),
        "config": win_path(args.config),
        "v3Config": win_path(args.v3_config),
        "legacyConfig": win_path(args.legacy_config),
        "skipV3TsdfMesh": args.skip_v3_tsdf_mesh,
        "repetitions": args.repetitions,
        "outputRoot": win_path(args.output_root),
        "cases": len(cases),
        "datasets": [dataset.name for dataset in datasets],
        "ranges": [range_case.label for range_case in ranges],
    }
    (args.output_root / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    print(f"[DONE] output={args.output_root}")
    print(f"[DONE] elapsedSec={elapsed:.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
