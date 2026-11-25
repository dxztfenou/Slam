#!/usr/bin/env python3
"""Audit source identity and positions-only tracking in a SlamSample replay report."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def rotation_error_deg(a, b):
    relative = [[dot(axis, col) for col in zip(*b)] for axis in zip(*a)]
    cosine = (sum(relative[i][i] for i in range(3)) - 1.0) / 2.0
    sine = math.hypot(relative[2][1] - relative[1][2], relative[0][2] - relative[2][0],
                      relative[1][0] - relative[0][1]) / 2.0
    return math.degrees(math.atan2(sine, cosine))


def rigid_pose(value):
    if not isinstance(value, list) or len(value) != 4 or any(
        not isinstance(row, list) or len(row) != 4 or not all(map(number, row)) for row in value
    ):
        return None
    r = [row[:3] for row in value[:3]]
    det = dot(r[0], [r[1][1] * r[2][2] - r[1][2] * r[2][1],
                     r[1][2] * r[2][0] - r[1][0] * r[2][2],
                     r[1][0] * r[2][1] - r[1][1] * r[2][0]])
    # This is float pose validity tolerance, not a tracking accuracy threshold.
    if (max(abs(x - y) for x, y in zip(value[-1], (0, 0, 0, 1))) > 1e-5 or
            abs(det - 1.0) > 1e-3 or
            any(abs(dot(u, v) - (i == j)) > 1e-3 for i, u in enumerate(r) for j, v in enumerate(r))):
        return None
    return r, [row[3] for row in value[:3]]


def relative_pose(anchor, pose):
    ref_r, ref_t = anchor
    r, t = pose
    shift = [a - b for a, b in zip(t, ref_t)]
    return [[dot(axis, col) for col in zip(*r)] for axis in zip(*ref_r)], [
        dot(axis, shift) for axis in zip(*ref_r)]


def summarize(values):
    if not values:
        return None
    values = sorted(values)

    def quantile(q):
        p = (len(values) - 1) * q
        i = int(p)
        return values[i] + (p - i) * (values[min(i + 1, len(values) - 1)] - values[i])

    return {"count": len(values), "p50": quantile(0.5), "p95": quantile(0.95), "max": values[-1]}


def ranges(ids):
    result = []
    for source in sorted(ids):
        if result and result[-1][1] == source - 1:
            result[-1][1] = source
        else:
            result.append([source, source])
    return result


def audit(report_path, first, last, graph_path):
    report = load(report_path)
    frames = report["frames"]
    expected = list(range(first, last + 1))
    checks = []

    def require(condition, message):
        if not condition:
            checks.append(message)

    require(report.get("schemaVersion") == 1, "Unexpected report schema")
    require(report.get("inputKind") in ("recorded_xyz_sequence", "captured_sequence"),
            "Replay is not tagged as a real recorded sequence")
    require(report.get("runtimeStatus") == "Ok", "Replay runtime did not finish successfully")
    require([f.get("sourceId") for f in frames] == expected,
            "Report source IDs differ from the requested consecutive range")
    for key in ("manifestFrames", "readFrames", "submittedFrames", "inputFramesCheckedForNormals"):
        require(report.get(key) == len(expected), f"{key} does not match the expected frame count")
    require(report.get("inputNormals") is False and report.get("inputFramesWithNormals") == 0,
            "Report does not verify that the submitted inputs have no Normals tensor")
    calibration = report.get("calibration")
    calibration_path = Path(calibration) if isinstance(calibration, str) and calibration else None
    require(calibration_path is not None and calibration_path.is_file(), "Case calibration file is missing")

    accepted = []
    rejected = []
    poses = {}
    rejected_reasons = Counter()
    bootstrap = []
    ordinals = []
    retained_points = []
    correspondences = []
    residuals = []
    for frame in frames:
        source = frame.get("sourceId")
        if type(source) is not int:
            require(False, f"Invalid source ID: {source!r}")
            continue
        label = f"Source {source}"
        require(frame.get("inputStatus") == "read" and frame.get("submitted") is True,
                f"{label} was not read and submitted")
        points = frame.get("retainedPoints")
        require(type(points) is int and points > 0, f"{label} has no retained input points")
        if type(points) is int:
            retained_points.append(points)
        require(frame.get("inputHasNormals") is False, f"{label} has no verified normal-free input")
        if frame.get("accepted") is not True:
            require(frame.get("accepted") is False and frame.get("worldFromFrame") is None and
                    frame.get("commitOrdinal") is None, f"{label} has inconsistent rejection fields")
            rejected.append(source)
            rejected_reasons[f"{frame.get('trackingStatus')}:{frame.get('decisionReason')}"] += 1
            continue
        accepted.append(source)
        pose = rigid_pose(frame.get("worldFromFrame"))
        require(pose is not None, f"{label} has no finite rigid world pose")
        if pose is not None:
            poses[source] = pose
        ordinal = frame.get("commitOrdinal")
        require(type(ordinal) is int and ordinal > 0, f"{label} has no valid commit ordinal")
        if type(ordinal) is int:
            ordinals.append(ordinal)
        fingerprint = frame.get("packedGeometryFnv1a64")
        require(frame.get("retainedObservationMatches") is True and isinstance(fingerprint, str) and
                fingerprint.isdecimal() and fingerprint == frame.get("committedPackedGeometryFnv1a64") and
                frame.get("retainedHasNormals") is False,
                f"{label} lacks a matching XYZ/UV/ID readback without normals")
        if frame.get("bootstrapPose") is True:
            bootstrap.append(source)
        else:
            require(frame.get("bootstrapPose") is False, f"{label} has no explicit bootstrap classification")
            count = frame.get("alignmentCorrespondenceCount")
            require(type(count) is int and count > 0, f"{label} has no alignment correspondences")
            if type(count) is int:
                correspondences.append(count)
            residual = frame.get("alignmentResidualMm")
            require(number(residual) and residual >= 0, f"{label} has no finite alignment residual")
            if number(residual):
                residuals.append(residual)

    require(bootstrap == [first], "Expected exactly one bootstrap, at the first source")
    require(ordinals == sorted(set(ordinals)), "Commit ordinals are out of order or duplicated")
    require(len(poses) > len(bootstrap), "There are no valid non-bootstrap world poses")
    for key in ("acceptedFrames", "committedFrames", "worldPoses"):
        require(report.get(key) == len(accepted), f"{key} disagrees with accepted frame rows")
    for key in ("nonBootstrapWorldPoses", "nonBootstrapReadbackPoses"):
        require(report.get(key) == len(poses) - len(bootstrap), f"{key} disagrees with non-bootstrap pose rows")

    steps = [(source - 1, source) for source in sorted(poses) if source - 1 in poses]
    consecutive = [relative_pose(poses[a], poses[b]) for a, b in steps]
    ident = [(1, 0, 0), (0, 1, 0), (0, 0, 1)]
    result = {
        "evidenceChecksPassed": not checks, "errors": checks,
        "scope": "Replay evidence checks only; no tracking accuracy or product release threshold",
        "report": str(report_path), "reportSha256": sha256(report_path),
        "calibration": calibration,
        "calibrationSha256": sha256(calibration_path) if calibration_path and calibration_path.is_file() else None,
        "expectedSourceInterval": [first, last], "acceptedSourceRanges": ranges(accepted),
        "rejectedSourceRanges": ranges(rejected), "rejectedReasonCounts": dict(rejected_reasons),
        "acceptedCount": len(accepted), "bootstrapSources": bootstrap,
        "nonBootstrapPoseCount": len(poses) - len(bootstrap), "pointMapIntegratedFrames": report.get("pointMapIntegratedFrames"),
        "retainedPointsPerFrame": summarize(retained_points), "alignmentCorrespondences": summarize(correspondences),
        "alignmentResidualMm": summarize(residuals),
        "consecutiveTranslationMm": summarize([math.hypot(*t) for _, t in consecutive]),
        "consecutiveRotationDeg": summarize([rotation_error_deg(ident, r) for r, _ in consecutive]),
    }
    if graph_path:
        old = {}
        for row in load(graph_path)["nodes"]:
            p = row.get("trackingPose")
            source = row.get("sourceIndex")
            if row.get("poseValid") is True and type(source) is int and isinstance(p, list) and len(p) == 16:
                pose = rigid_pose([p[i:i + 4] for i in range(0, 16, 4)])
                if pose is not None:
                    old[source] = pose
        common = sorted(poses.keys() & old.keys())

        def compare(pairs):
            translation, rotation = [], []
            for a, b in pairs:
                new_r, new_t = relative_pose(poses[a], poses[b])
                old_r, old_t = relative_pose(old[a], old[b])
                translation.append(math.dist(new_t, old_t))
                rotation.append(rotation_error_deg(new_r, old_r))
            return {"translationDifferenceMm": summarize(translation), "rotationDifferenceDeg": summarize(rotation)}

        result["withNormalsComparison"] = {
            "scope": "Historical same-source comparison, not ground truth and not input to tracking",
            "graphSha256": sha256(graph_path), "commonSources": len(common),
            "anchorSource": common[0] if common else None,
            "anchored": compare((common[0], src) for src in common[1:]),
            "consecutive": compare((a, b) for a, b in steps if a in old and b in old),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("--first", type=int, required=True, help="First expected source ID, inclusive")
    parser.add_argument("--last", type=int, required=True, help="Last expected source ID, inclusive")
    parser.add_argument("--with-normals-graph", type=Path, help="Optional previous frozen graph.json from the same recording")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.first < 0 or args.last <= args.first:
        parser.error("the source interval must contain at least two nonnegative source IDs")
    try:
        result = audit(args.report, args.first, args.last, args.with_normals_graph)
        formatted = json.dumps(result, indent=2, allow_nan=False) + "\n"
        if args.out:
            args.out.write_text(formatted, encoding="utf-8")
        else:
            print(formatted, end="")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    return 0 if result["evidenceChecksPassed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
