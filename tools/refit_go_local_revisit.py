"""Propose translation-only pose changes for a labelled dense revisit.

Match raw texture and XYZ across two visits, fit from one set of later views,
then require independent later views to corroborate each frame's correction.
This does not read a desktop scan, retrack frames, or solve the pose graph.
The output remains diagnostic until the full sequence is re-fused and measured.
"""

import argparse
import hashlib
import itertools
import json
import os
from pathlib import Path

os.environ.setdefault("OPENCV_IO_ENABLE_OPENEXR", "1")
import cv2
import numpy as np


def sha256(path):
    with path.open("rb") as source:
        return hashlib.file_digest(source, "sha256").hexdigest()


def write_json(path, contents):
    path.write_text(json.dumps(contents, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def read_view(root, source_id):
    path = root / str(source_id)
    xyz = cv2.imread(str(path / "0.exr"), cv2.IMREAD_UNCHANGED)
    texture = cv2.imread(str(path / "2.png"), cv2.IMREAD_GRAYSCALE)
    if (xyz is None or texture is None or xyz.ndim != 3 or xyz.shape[2] != 3
            or xyz.shape[:2] != texture.shape):
        raise ValueError(f"Invalid XYZ or texture: {path}")
    valid = ((xyz[:, :, 2] > 0) & np.isfinite(xyz).all(axis=2)).astype(np.uint8) * 255
    mask = cv2.erode(valid, np.ones((7, 7), np.uint8))
    texture = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(texture)
    keypoints, descriptors = cv2.SIFT_create(nfeatures=1200, contrastThreshold=.008).detectAndCompute(texture, mask)
    pixels = np.rint([key.pt for key in keypoints]).astype(int).reshape(-1, 2)
    return xyz[pixels[:, 1], pixels[:, 0]].astype(float), descriptors, pixels


def corresponding_xyz(earlier, later):
    p, d1, _ = earlier
    q, d2, uv = later
    if d1 is None or d2 is None or min(len(d1), len(d2)) < 2:
        return p[:0], q[:0], uv[:0]
    matcher = cv2.BFMatcher(cv2.NORM_L2)

    def ratio_matches(one, other):
        return {a.queryIdx: a.trainIdx for a, b in matcher.knnMatch(one, other, k=2)
                if a.distance < .77 * b.distance}

    reverse = ratio_matches(d2, d1)
    mutual = [(i, j) for i, j in ratio_matches(d1, d2).items() if reverse.get(j) == i]
    i, j = np.asarray(mutual, dtype=int).reshape(-1, 2).T
    return p[i], q[j], uv[j]


def fit_rigid(p, q):
    """Only used to screen same-surface matches in the local camera frames."""
    p_center, q_center = p.mean(axis=0), q.mean(axis=0)
    left, _, right = np.linalg.svd((p - p_center).T @ (q - q_center))
    r = right.T @ left.T
    if np.linalg.det(r) < 0:
        right[-1] *= -1
        r = right.T @ left.T
    pose = np.eye(4)
    pose[:3, :3] = r
    pose[:3, 3] = q_center - r @ p_center
    return pose


def apply(points, pose):
    return points @ pose[:3, :3].T + pose[:3, 3]


def verify_matches(p, q):
    if len(p) < 8:
        return np.zeros(len(p), dtype=bool)
    seed = np.random.default_rng(260715)
    samples = (itertools.combinations(range(len(p)), 3) if len(p) < 35 else
               (seed.choice(len(p), 3, replace=False) for _ in range(1200)))
    best_rank = (0, -np.inf)
    best_inliers = None
    for sample in samples:
        sample = list(sample)
        transform = fit_rigid(p[sample], q[sample])
        distances = np.linalg.norm(apply(p, transform) - q, axis=1)
        inliers = distances < .25
        count = int(inliers.sum())
        if count >= 3:
            rank = (count, -np.median(distances[inliers]))
            if rank > best_rank:
                best_rank = rank
                best_inliers = inliers
    if best_inliers is None:
        return np.zeros(len(p), dtype=bool)
    transform = fit_rigid(p[best_inliers], q[best_inliers])
    return np.linalg.norm(apply(p, transform) - q, axis=1) < .25


def gather(source, targets, views, normals, poses):
    retained = []
    for target in targets:
        p, q, uv = corresponding_xyz(views[source], views[target])
        inliers = verify_matches(p, q)
        if inliers.sum() < 8:
            continue
        xv, yv = uv[inliers].T
        n = normals[target][yv, xv].astype(float)
        length = np.linalg.norm(n, axis=1)
        valid = np.isfinite(n).all(axis=1) & (length > .5)
        n[valid] /= length[valid, None]
        n[~valid] = 0.
        retained.append((target, apply(p[inliers], poses[source]), apply(q[inliers], poses[target]),
                         n @ poses[target][:3, :3].T))
    if not retained:
        return [], np.empty((0, 3)), np.empty((0, 3)), np.empty((0, 3))
    return [row[0] for row in retained], *(np.concatenate([row[i] for row in retained]) for i in (1, 2, 3))


def distances(source, target, normal, shift):
    if not len(source):
        return None
    delta = source + shift - target
    length = np.linalg.norm(delta, axis=1)
    valid = np.linalg.norm(normal, axis=1) > .5
    result = {"correspondences": len(source), "p50Mm": float(np.quantile(length, .5)),
              "p95Mm": float(np.quantile(length, .95)), "within0p5Fraction": float(np.mean(length <= .5)),
              "normalCount": int(valid.sum())}
    if valid.any():
        plane = np.einsum("ij,ij->i", delta[valid], normal[valid])
        result.update(signedNormalP50Mm=float(np.quantile(plane, .5)),
                      absoluteNormalP50Mm=float(np.quantile(np.abs(plane), .5)),
                      absoluteNormalP95Mm=float(np.quantile(np.abs(plane), .95)))
    return result


PARAMETERS = {"minTrainingTargetFrames": 2, "minTrainingMatches": 24, "minPerViewRigidInliers": 8,
              "trainingBaselineMinMedianMm": .3, "minTrainingImprovementMm": .15,
              "maxTrainingFitMedianMm": .22, "minHoldoutTargetFrames": 2, "minHoldoutMatches": 10,
              "minHoldoutEuclideanP95ImprovementMm": .10, "minHoldoutNormalP95ImprovementMm": .04,
              "maxCameraTranslationMm": 5.0, "rotationPolicy": "unchanged"}


def evaluate(index, source, training, heldout):
    parameters = PARAMETERS
    train_ids, p, q, n = training
    hold_ids, u, v, m = heldout
    report = {"sourceIndex": source, "frameId": index[source]["frameId"],
              "trainingTargetSourceIndices": train_ids, "heldoutTargetSourceIndices": hold_ids,
              "trainingFrameIds": [index[i]["frameId"] for i in train_ids],
              "holdoutFrameIds": [index[i]["frameId"] for i in hold_ids],
              "passed": False, "originalTraining": distances(p, q, n, 0),
              "originalHeldout": distances(u, v, m, 0)}
    if len(train_ids) < parameters["minTrainingTargetFrames"] or len(p) < parameters["minTrainingMatches"]:
        return report | {"reason": "TooFewTrainingMatches"}, None
    diff = q - p
    shift = np.median(diff, axis=0)
    for _ in range(4):
        error = np.linalg.norm(p + shift - q, axis=1)
        shift = np.median(diff[error < max(.20, np.quantile(error, .82))], axis=0)
    training_before = report["originalTraining"]
    test_before = report["originalHeldout"]
    training_after = distances(p, q, n, shift)
    test_after = distances(u, v, m, shift)
    camera_shift = float(np.linalg.norm(shift))
    report.update(fittedTraining=training_after, fittedHeldout=test_after, cameraShiftMm=camera_shift)
    if training_before["p50Mm"] < parameters["trainingBaselineMinMedianMm"]:
        reason = "TrainingAlreadyAligned"
    elif (training_after["p50Mm"] > parameters["maxTrainingFitMedianMm"] or
          training_before["p50Mm"] - training_after["p50Mm"] < parameters["minTrainingImprovementMm"]):
        reason = "IndependentTrainingImprovementInsufficient"
    elif camera_shift > parameters["maxCameraTranslationMm"]:
        reason = "ExcessivePoseDelta"
    elif len(hold_ids) < parameters["minHoldoutTargetFrames"] or len(u) < parameters["minHoldoutMatches"]:
        reason = "TooFewHeldoutMatches"
    elif (test_before["p95Mm"] - test_after["p95Mm"] < parameters["minHoldoutEuclideanP95ImprovementMm"] or
          test_before.get("absoluteNormalP95Mm", 0) - test_after.get("absoluteNormalP95Mm", 0) <
          parameters["minHoldoutNormalP95ImprovementMm"]):
        reason = "IndependentHoldoutImprovementInsufficient"
    else:
        report.update(passed=True, translationMm=shift.tolist())
        return report | {"reason": "TrainingAndHoldoutSupported"}, shift
    return report | {"reason": reason}, None


def run(args):
    cv2.setNumThreads(1)
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    if manifest["schemaVersion"] != 1 or manifest["kind"] != "tracking-v3-go-freeze":
        raise ValueError("Expected a G0 frozen manifest")
    indexed = {row["sourceIndex"]: row for row in manifest["frames"] if row["accepted"]}
    poses = {i: np.asarray(row["originalPose"]).reshape(4, 4) for i, row in indexed.items()}
    source = list(range(args.source[0], args.source[1] + 1))
    train, hold = args.fit_targets, args.holdout_targets
    frames = source + train + hold
    if not source or len(set(frames)) != len(frames) or min(train + hold) <= source[-1]:
        raise ValueError("Source and the two later view lists must be nonempty and disjoint")
    if min(indexed) in source or set(frames).difference(indexed):
        raise ValueError("Every input must be accepted, and the fixed first anchor cannot be corrected")
    raw = Path(manifest["caseDirectory"])
    output = args.output.resolve()
    if output.is_relative_to(args.manifest.resolve().parent) or output.is_relative_to(raw.resolve()):
        raise ValueError("Write the diagnostic outside both the frozen package and source case")
    manifest_sha = sha256(args.manifest)
    views = {i: read_view(raw, i) for i in frames}
    normals = {i: cv2.imread(str(raw / str(i) / "1.exr"), cv2.IMREAD_UNCHANGED) for i in train + hold}
    if any(n is None for n in normals.values()):
        raise ValueError("Missing original later-view normals for confirmation")
    raw_inputs = [{"sourceIndex": i, "file": name, "sha256": sha256(raw / str(i) / name)}
                  for i in frames for name in (["0.exr", "2.png"] if i in source else ["0.exr", "1.exr", "2.png"])]
    reports = []
    overrides = {}
    hold_src, hold_dst, hold_norm, hold_post = [], [], [], []
    for i in source:
        training = gather(i, train, views, normals, poses)
        withheld = gather(i, hold, views, normals, poses)
        report, shift = evaluate(indexed, i, training, withheld)
        reports.append(report)
        if shift is not None:
            override = poses[i].copy()
            override[:3, 3] += shift
            overrides[i] = override
            _, p, q, n = withheld
            hold_src.append(p)
            hold_dst.append(q)
            hold_norm.append(n)
            hold_post.append(p + shift)
    aggregate = None
    args.output.mkdir(parents=True)
    if overrides:
        fixed_target = np.concatenate(hold_dst)
        target_normals = np.concatenate(hold_norm)
        aggregate = {"original": distances(np.concatenate(hold_src), fixed_target, target_normals, 0),
                     "refit": distances(np.concatenate(hold_post), fixed_target, target_normals, 0)}
        write_json(args.output / "heldout-target-roi.json", {"frozenManifestSha256": manifest_sha,
                   "frame": "frozen V3 world", "fixedTarget": fixed_target.tolist(), "radiusMm": .75,
                   "fromApprovedSourceFrames": list(overrides), "heldoutTargetSourceIndices": hold,
                   "rule": "Fixed desktop samples within radius of accepted disjoint later raw target landmarks"})
    support = args.output / "support.json"
    write_json(support, {"frozenManifestSha256": manifest_sha, "method": "MultiviewTextureXYZTranslation",
                         "caseDirectory": str(raw), "trainingTargetSourceIndices": train,
                         "heldoutTargetSourceIndices": hold, "sourceRangeInclusive": args.source,
                         "support": reports, "parameters": PARAMETERS, "rawInputs": raw_inputs,
                         "correctedSourceFrames": list(overrides), "heldoutOnCorrectedFrames": aggregate,
                         "limits": "Landmarks may repeat across views; counts are not statistical replicates. "
                                   "Held-out views confirm admission, not translation fitting. This evidence does not "
                                   "measure the fused surface and does not generalize to textureless or sparse scans."})
    if overrides:
        write_json(args.output / "poses.json", {"schemaVersion": 1, "poses": [
            {"commitOrdinal": row["commitOrdinal"], "frameId": row["frameId"],
             "globalPose": overrides.get(i, poses[i]).ravel().tolist()}
            for i, row in indexed.items()]})
        write_json(args.output / "index.json", {"schemaVersion": 1, "frozenManifestSha256": manifest_sha,
                   "solutions": [{"id": "texture-xyz-local-translation", "backend": "MultiviewTextureXYZTranslation",
                                  "policy": "local-refit", "poses": "poses.json", "supportFile": support.name,
                                  "supportSha256": sha256(support)}]})
    print(json.dumps({"chosenSourceFrames": list(overrides), "heldout": aggregate}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--source", type=int, nargs=2, required=True, metavar=("FIRST", "LAST"))
    parser.add_argument("--fit-targets", type=int, nargs="+", required=True, metavar="SOURCE_ID")
    parser.add_argument("--holdout-targets", type=int, nargs="+", required=True, metavar="SOURCE_ID")
    parser.add_argument("--output", type=Path, required=True, help="Fresh diagnostic output directory")
    run(parser.parse_args())


if __name__ == "__main__":
    main()
