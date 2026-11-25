#!/usr/bin/env python3
"""Freeze a desktop-reference measurement once, then score refusions in that gauge."""

import argparse
import json
from pathlib import Path

from compare_go_mesh_pair import (crown_slab, distance, load, np, plot_section, rigid,
                                  sample, scene, sha, stats, tensor, transform)
from scipy.spatial import cKDTree


SAMPLE_COUNT = 160_000
SAMPLE_SEED = 72
RAY_HALF_SPAN_MM = 1.25
DISTINCT_CROSSING_MM = 0.10
SIGNED_HALF_SPAN_MM = 0.90
SIGNED_MIN_COSINE = 0.50
MIN_SHEET_GAP_MM = 0.30


def read_json(p):
    return json.loads(p.read_text(encoding="utf-8-sig"))


def write_json(p, data):
    with p.open("x", encoding="utf-8") as f:
        json.dump(data, f, indent=2, allow_nan=False)
        f.write("\n")


def check_hash(path, expected):
    if sha(path) != expected:
        raise ValueError(f"SHA256 mismatch: {path}")


def create_settings(args):
    manifest = read_json(args.manifest)
    if manifest.get("kind") != "tracking-v3-go-freeze" or manifest.get("schemaVersion") != 1:
        raise ValueError("Unsupported G0 frozen manifest.")
    before, anchor = (args.manifest.parent / manifest[name] for name in ("beforeMesh", "anchorMesh"))
    registration = read_json(args.anchor_report)
    for path, expected in ((before, manifest["files"][manifest["beforeMesh"]]["sha256"]),
                           (anchor, manifest["files"][manifest["anchorMesh"]]["sha256"]),
                           (before, registration["before_sha256"]),
                           (anchor, registration["anchor_sha256"]),
                           (args.reference, registration["reference_sha256"])):
        check_hash(path, expected)
    if registration["reference_roi"]["box_mm"] is not None:
        raise ValueError("Anchor report must use the full crown half-space.")
    t = rigid(registration["T_source_to_reference"])
    rv, rf = load(args.reference)
    center, basis, rf = crown_slab(rv, rf)
    tri = rv[rf]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    areas = np.linalg.norm(cross, axis=1)
    rng = np.random.default_rng(SAMPLE_SEED)
    ids = rng.choice(len(rf), SAMPLE_COUNT, p=areas / areas.sum())
    uv = rng.random((SAMPLE_COUNT, 2))
    flip = uv.sum(axis=1) > 1
    uv[flip] = 1 - uv[flip]
    a = tri[ids]
    points = a[:, 0] + uv[:, :1] * (a[:, 1] - a[:, 0]) + uv[:, 1:] * (a[:, 2] - a[:, 0])
    normals = cross[ids] / areas[ids, None]
    bv, bf = load(before)
    av, af = load(anchor)
    d_before = distance(scene(transform(bv, t), bf), points)
    d_anchor = distance(scene(transform(av, t), af), points)
    protect = d_anchor <= 0.75
    holdout = ~protect & (d_before <= 2.0)
    core = holdout & (d_before <= 0.50)
    if min(protect.sum(), holdout.sum(), core.sum()) < 200:
        raise ValueError("Too few stable reference samples in at least one frozen measurement region.")

    args.output.mkdir(parents=True, exist_ok=False)
    sample_path = args.output / "reference-samples.npz"
    np.savez_compressed(sample_path, points=points, normals=normals, d_before=d_before,
                        protection=protect, holdout=holdout, holdout_core=core)
    y = ((points[holdout] - center) @ basis)[:, 1]
    settings = {"schema": "tracking-v3-frozen-geometry/1", "manifest": str(args.manifest.resolve()),
                "manifestSha256": sha(args.manifest), "reference": str(args.reference.resolve()),
                "referenceSha256": sha(args.reference), "before": str(before.resolve()),
                "beforeSha256": sha(before), "anchor": str(anchor.resolve()), "anchorSha256": sha(anchor),
                "anchorFitReportSha256": sha(args.anchor_report),
                "anchorFitTrimmedRmseMm": registration["anchor_fit_trimmed_rmse_mm"],
                "T_source_to_reference": t.tolist(), "referenceCenter": center.tolist(),
                "referenceBasis": basis.tolist(), "crownZMaxMm": 0.0,
                "referenceSampleCount": len(points), "referenceSampleSeed": SAMPLE_SEED,
                "referenceSamplesFile": sample_path.name, "referenceSamplesSha256": sha(sample_path),
                "protectionMaxAnchorDistanceMm": 0.75, "holdoutMaxBeforeDistanceMm": 2.0,
                "coreMaxBeforeDistanceMm": 0.50, "normalRayHalfSpanMm": RAY_HALF_SPAN_MM,
                "distinctCrossingMm": DISTINCT_CROSSING_MM,
                "sectionYmm": np.quantile(y, [0.25, 0.50, 0.75]).tolist()}
    write_json(args.output / "settings.json", settings)


def create_target_settings(args):
    setting = read_json(args.settings)
    if setting.get("schema") != "tracking-v3-frozen-geometry/1" or "localTarget" in setting:
        raise ValueError("Target settings must be derived from one global frozen evaluation.")
    evidence = read_json(args.evidence)
    landmarks = evidence
    for key in args.field.split("."):
        landmarks = landmarks[key]
    landmarks = np.asarray(landmarks, dtype=np.float64)
    if landmarks.ndim != 2 or landmarks.shape[1] != 3 or len(landmarks) < 6 or not np.isfinite(landmarks).all():
        raise ValueError("Expected a finite list of independent landmarks in frozen world coordinates.")
    if evidence["frozenManifestSha256"] != setting["manifestSha256"]:
        raise ValueError("Target landmarks do not belong to the frozen dataset.")
    base_path = args.settings.parent / setting["referenceSamplesFile"]
    check_hash(base_path, setting["referenceSamplesSha256"])
    with np.load(base_path, allow_pickle=False) as q:
        samples = dict(q)
    t = rigid(setting["T_source_to_reference"])
    landmarks = transform(landmarks, t)
    distance_mm = cKDTree(landmarks).query(samples["points"])[0]
    target_radius = 0.75
    target = distance_mm <= target_radius
    off_target = ~target & (samples["protection"] | samples["holdout"])
    if min(target.sum(), off_target.sum()) < 200:
        raise ValueError("Too few fixed desktop samples for the target or protected complement.")
    samples.update(target=target, off_target_protection=off_target, target_landmarks=landmarks)
    center, basis = np.asarray(setting["referenceCenter"]), np.asarray(setting["referenceBasis"])
    y = ((samples["points"][target] - center) @ basis)[:, 1]
    args.output.mkdir(parents=True, exist_ok=False)
    sample_path = args.output / "reference-samples.npz"
    np.savez_compressed(sample_path, **samples)
    setting.update(globalSettingsSha256=sha(args.settings), referenceSamplesFile=sample_path.name,
                   referenceSamplesSha256=sha(sample_path), sectionYmm=np.quantile(y, [0.25, .50, .75]).tolist(),
                   localTarget={"evidenceSha256": sha(args.evidence), "landmarkField": args.field,
                                "radiusMm": target_radius, "landmarkCount": len(landmarks),
                                "targetDesktopSampleCount": int(target.sum()),
                                "offTargetDesktopSampleCount": int(off_target.sum())})
    write_json(args.output / "settings.json", setting)


def crossings(mesh_scene, points, normals, span, min_gap):
    # This detects multiple nearby crossings along desktop normals. It is a
    # geometric diagnostic, not an anatomical double-layer annotation.
    rays = np.column_stack((points - span * normals, normals))
    hits = mesh_scene.list_intersections(tensor(rays), nthreads=4)
    ray_id, t_hit = (hits[k].numpy() for k in ("ray_ids", "t_hit"))
    within = np.isfinite(t_hit) & (t_hit <= 2 * span)
    lo, hi = np.full(len(points), np.inf), np.full(len(points), -np.inf)
    np.minimum.at(lo, ray_id[within], t_hit[within])
    np.maximum.at(hi, ray_id[within], t_hit[within])
    found = np.isfinite(lo)
    separated = found & (hi - lo >= min_gap)
    return {"rayCount": len(points), "withCrossingPct": float(100 * found.mean()),
            "separatedCrossingPct": float(100 * separated.mean()),
            "separationAmongMultiCrossingP50Mm": float(np.median((hi - lo)[separated])) if separated.any() else None}


def oriented_crossings(mesh_scene, vertices, faces, points, normals, same_facing):
    """Return the span of nearby, consistently oriented intersections per normal ray."""
    span = SIGNED_HALF_SPAN_MM
    rays = np.column_stack((points - span * normals, normals))
    hits = mesh_scene.list_intersections(tensor(rays), nthreads=4)
    ray, t, face = (hits[k].numpy() for k in ("ray_ids", "t_hit", "primitive_ids"))
    near = np.isfinite(t) & (t <= 2 * span)
    ray, t, face = ray[near], t[near], face[near]
    tri = vertices[faces[face]]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    length = np.linalg.norm(normal, axis=1)
    cosine = np.einsum("ij,ij->i", normal, normals[ray]) / np.maximum(length, 1e-15)
    usable = (cosine if same_facing else np.abs(cosine)) >= SIGNED_MIN_COSINE
    lo, hi = np.full(len(points), np.inf), np.full(len(points), -np.inf)
    np.minimum.at(lo, ray[usable], t[usable])
    np.maximum.at(hi, ray[usable], t[usable])
    return np.isfinite(lo), hi - lo


def same_facing_summary(mask, desktop_single, hit, gap):
    eligible = mask & desktop_single
    count = int(eligible.sum())
    distinct = eligible & hit & (gap >= MIN_SHEET_GAP_MM)
    return {"singleReferenceRayCount": count,
            "withCrossingPct": float(100 * (eligible & hit).sum() / count) if count else None,
            "separatedRayCount": int(distinct.sum()),
            "separatedCrossingPct": float(100 * distinct.sum() / count) if count else None,
            "separationP50Mm": float(np.median(gap[distinct])) if distinct.any() else None}


def score(args):
    setting = read_json(args.settings)
    if setting.get("schema") != "tracking-v3-frozen-geometry/1":
        raise ValueError("Unsupported geometry settings.")
    ref, before, anchor = (Path(setting[k]) for k in ("reference", "before", "anchor"))
    sample_file = args.settings.parent / setting["referenceSamplesFile"]
    for path, key in ((Path(setting["manifest"]), "manifest"), (ref, "reference"),
                      (before, "before"), (anchor, "anchor"),
                      (sample_file, "referenceSamples")):
        check_hash(path, setting[key + "Sha256"])
    t = rigid(setting["T_source_to_reference"])
    with np.load(sample_file, allow_pickle=False) as q:
        points, normals = q["points"], q["normals"]
        masks = {name: q[name] for name in ("protection", "holdout", "holdout_core")}
        if "localTarget" in setting:
            masks.update(target=q["target"], off_target_protection=q["off_target_protection"])
            target_tree = cKDTree(q["target_landmarks"])
        else:
            target_tree = None
        d0 = q["d_before"]
    center, basis = np.asarray(setting["referenceCenter"]), np.asarray(setting["referenceBasis"])
    rv, rf = load(ref)
    rv_pca = (rv - center) @ basis
    rf = rf[np.all(rv_pca[rf, 2] <= setting["crownZMaxMm"], axis=1)]
    ref_scene = scene(rv, rf)
    av, af = load(anchor)
    anchor_scene = scene(transform(av, t), af)
    result = {"schema": "tracking-v3-frozen-geometry-score/1", "settingsSha256": sha(args.settings),
              "T_source_to_reference": t.tolist(), "meshes": {}}
    if args.signed_crossings:
        ref_hit, ref_gap = oriented_crossings(ref_scene, rv, rf, points, normals, same_facing=False)
        desktop_single = ref_hit & (ref_gap <= DISTINCT_CROSSING_MM)
        result["sameFacingCrossingParameters"] = {
            "halfSpanMm": SIGNED_HALF_SPAN_MM, "minimumNormalCosine": SIGNED_MIN_COSINE,
            "maxReferenceGapMm": DISTINCT_CROSSING_MM, "minimumSheetGapMm": MIN_SHEET_GAP_MM}
    if args.section_dir:
        args.section_dir.mkdir(parents=True, exist_ok=False)
        before_v, before_f = load(before)
        before_pca = (transform(before_v, t) - center) @ basis
        watched = (points[masks["target" if target_tree else "holdout"]] - center) @ basis
    for name, path in [("before", before), *args.mesh]:
        if name in result["meshes"]:
            raise ValueError(f"Duplicate mesh name: {name}")
        v, f = load(path)
        v = transform(v, t)
        candidate = scene(v, f)
        d = distance(candidate, points)
        if args.signed_crossings:
            facing_hit, facing_gap = oriented_crossings(candidate, v, f, points, normals, same_facing=True)
        if name == "before" and not np.array_equal(d, d0):
            raise ValueError("Reference-sample A/A invariant failed for the original mesh.")
        scan = sample(v, f, SAMPLE_COUNT, 71)
        scan = scan[((scan - center) @ basis)[:, 2] <= setting["crownZMaxMm"]]
        scan_protect = distance(anchor_scene, scan) <= setting["protectionMaxAnchorDistanceMm"]
        sdist = distance(ref_scene, scan)
        row = {"mesh": str(path.resolve()), "sha256": sha(path), "vertexCount": len(v),
               "faceCount": len(f), "scanToReference": {"whole": stats(sdist),
                                                         "protection": stats(sdist[scan_protect]),
                                                         "holdout": stats(sdist[~scan_protect])},
               "referenceToScan": {}}
        if target_tree:
            target_scan = target_tree.query(scan)[0] <= setting["localTarget"]["radiusMm"]
            row["scanToReference"].update(target=stats(sdist[target_scan]), off_target=stats(sdist[~target_scan]))
        for region, mask in masks.items():
            b = d0[mask]
            a = d[mask]
            row["referenceToScan"][region] = {
                **stats(a),
                "pairedMedianBeforeMinusAfterMm": float(np.median(b - a)),
                "pairedP95BeforeMinusAfterMm": float(np.quantile(b, .95) - np.quantile(a, .95)),
                "coverageChangePp": float(100 * (np.mean(a <= .50) - np.mean(b <= .50))),
                "normalCrossings": crossings(candidate, points[mask], normals[mask], setting["normalRayHalfSpanMm"],
                                             setting["distinctCrossingMm"]),
            }
            if args.signed_crossings:
                row["referenceToScan"][region]["sameFacingNormalCrossings"] = same_facing_summary(
                    mask, desktop_single, facing_hit, facing_gap)
        result["meshes"][name] = row
        if args.section_dir and name != "before":
            view = (v - center) @ basis
            for index, y in enumerate(setting["sectionYmm"], 1):
                plot_section(rv_pca, rf, before_pca, before_f, view, f, watched, y,
                             args.section_dir / f"{name}-section-{index}.png")
    write_json(args.output, result)


def mesh_argument(text):
    name, separator, path = text.partition("=")
    if not separator or not name or not path or not all(c.isalnum() or c in "-_" for c in name):
        raise argparse.ArgumentTypeError("Expected NAME=PATH (letters, numbers, '-' or '_' in NAME)")
    return name, Path(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    freeze = commands.add_parser("freeze-settings")
    freeze.add_argument("--manifest", type=Path, required=True)
    freeze.add_argument("--reference", type=Path, required=True)
    freeze.add_argument("--anchor-report", type=Path, required=True, help="Existing anchor-only rigid fit to freeze.")
    freeze.add_argument("--output", type=Path, required=True)
    target = commands.add_parser("freeze-target")
    target.add_argument("--settings", type=Path, required=True)
    target.add_argument("--evidence", type=Path, required=True)
    target.add_argument("--field", required=True, help="Dot-separated field containing landmark XYZ rows.")
    target.add_argument("--output", type=Path, required=True)
    evaluate = commands.add_parser("score")
    evaluate.add_argument("--settings", type=Path, required=True)
    evaluate.add_argument("--mesh", type=mesh_argument, action="append", default=[])
    evaluate.add_argument("--output", type=Path, required=True)
    evaluate.add_argument("--section-dir", type=Path, help="Write overlays for the three fixed section planes.")
    evaluate.add_argument("--signed-crossings", action="store_true",
                          help="Separate same-facing sheets from opposite tooth walls on fixed normal rays.")
    args = parser.parse_args()
    actions = {"freeze-settings": create_settings, "freeze-target": create_target_settings, "score": score}
    actions[args.action](args)


if __name__ == "__main__":
    main()
