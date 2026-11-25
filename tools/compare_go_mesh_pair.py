#!/usr/bin/env python3
"""Score paired SlamSample refusions in one desktop-reference coordinate frame."""
import argparse
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "4")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def load(path):
    mesh = o3d.io.read_triangle_mesh(str(path))
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
    if not len(v) or not len(f) or not np.isfinite(v).all():
        raise ValueError(f"Invalid triangle mesh: {path}")
    return v.copy(), f.copy()


def axes(v):
    _, r = np.linalg.eigh(np.cov(v.T))
    basis = r[:, ::-1].copy()
    if np.linalg.det(basis) < 0:
        basis[:, 0] *= -1
    return basis


def transform(p, t):
    return p @ t[:3, :3].T + t[:3, 3]


def sample(v, f, n, seed):
    tri = v[f]
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
    gen = np.random.default_rng(seed)
    a = tri[gen.choice(len(f), n, p=area / area.sum())]
    st = gen.random((n, 2))
    st[st.sum(axis=1) > 1] = 1 - st[st.sum(axis=1) > 1]
    return a[:, 0] + st[:, 0, None] * (a[:, 1] - a[:, 0]) + st[:, 1, None] * (a[:, 2] - a[:, 0])


def trim(d, fraction):
    k = max(6, int(len(d) * fraction))
    return np.argpartition(d, k - 1)[:k]


def fit(a, b):
    ac, bc = a.mean(axis=0), b.mean(axis=0)
    u, _, vh = np.linalg.svd((a - ac).T @ (b - bc))
    r = vh.T @ u.T
    if np.linalg.det(r) < 0:
        vh[-1] *= -1
        r = vh.T @ u.T
    t = np.eye(4)
    t[:3, :3] = r
    t[:3, 3] = bc - r @ ac
    return t


def search(s, r, sb, rb):
    tree = cKDTree(r)
    sm, rm = s.mean(axis=0), r.mean(axis=0)
    options = []
    for flip in (1, -1):
        for angle in range(0, 360, 15):
            roll = Rotation.from_euler("z", angle, degrees=True).as_matrix()
            rot = rb @ roll @ np.diag([1, flip, flip]) @ sb.T
            t = np.eye(4)
            t[:3, :3], t[:3, 3] = rot, rm - rot @ sm
            before = float("inf")
            for _ in range(45):
                d, i = tree.query(transform(s, t))
                k = trim(d, 0.72)
                after = np.mean(d[k] ** 2)
                if abs(before - after) < 1e-6:
                    break
                t = fit(s[k], r[i[k]])
                before = after
            options.append((float(after), flip, angle, t))
    return sorted(options, key=lambda entry: entry[0])


def mesh(v, f):
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v),
                                     o3d.utility.Vector3iVector(f))


def scene(v, f):
    s = o3d.t.geometry.RaycastingScene(nthreads=4)
    s.add_triangles(o3d.core.Tensor(v.astype(np.float32)),
                    o3d.core.Tensor(f.astype(np.uint32)))
    return s


def tensor(p):
    return o3d.core.Tensor(p.astype(np.float32))


def distance(s, p):
    return s.compute_distance(tensor(p), nthreads=4).numpy()


def refine(s, target, initial):
    t = initial.copy()
    for _ in range(50):
        position = transform(s, t)
        hits = target.compute_closest_points(tensor(position), nthreads=4)
        q, n = hits["points"].numpy(), hits["primitive_normals"].numpy()
        k = trim(np.linalg.norm(position - q, axis=1), 0.74)
        p, q, n = position[k], q[k], n[k]
        c = p.mean(axis=0)
        jac = np.column_stack((np.cross(p - c, n), n))
        delta = np.linalg.lstsq(jac, np.sum((q - p) * n, axis=1), rcond=None)[0]
        if np.linalg.norm(delta) < 1e-6:
            break
        r = Rotation.from_rotvec(delta[:3]).as_matrix()
        step = np.eye(4)
        step[:3, :3], step[:3, 3] = r, c - r @ c + delta[3:]
        t = step @ t
    d = distance(target, transform(s, t))
    return float(np.sqrt(np.mean(d[trim(d, 0.74)] ** 2))), t


def stats(d):
    if not len(d):
        return None
    return dict(count=len(d), median_mm=float(np.median(d)),
                p95_mm=float(np.quantile(d, 0.95)),
                rmse_mm=float(np.sqrt(np.mean(d ** 2))),
                within_0p05_pct=float(100 * np.mean(d <= 0.05)),
                within_0p10_pct=float(100 * np.mean(d <= 0.10)),
                within_0p20_pct=float(100 * np.mean(d <= 0.20)),
                within_0p50_pct=float(100 * np.mean(d <= 0.50)))

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_pair(path):
    manifest = json.loads(path.read_text(encoding="utf-8-sig"))
    if manifest.get("schemaVersion") != 1:
        raise ValueError("Unsupported pair manifest schema.")
    if manifest.get("status") != "ready" or manifest.get("refusionGate") != "Ready":
        raise ValueError(f"Pair unavailable: {manifest.get('reason')} / {manifest.get('refusionGate')}")
    n = manifest["integratedFramesPerMesh"]
    frames = manifest["frames"]
    if (n < 1 or not 0 < manifest["anchorFrames"] <= n or
            len(frames) != n or manifest["committedFrames"] != n or
            manifest["loadedFrames"] != manifest["requestedFrames"] or
            sorted({row["ordinal"] for row in frames}) != [row["ordinal"] for row in frames] or
            len({row["frameId"] for row in frames}) != n):
        raise ValueError("Pair does not establish one completely integrated frame sequence.")
    names = [Path(manifest[k]) for k in ("before", "after", "anchor")]
    if any(name.name != str(name) for name in names):
        raise ValueError("Pair mesh paths must be file names in the manifest directory.")
    return manifest, [path.parent / name for name in names]


def crown_slab(rv, rf):
    # Work in the fixed desktop mesh PCA frame; choose the narrower end as
    # the crown side. This desk-scan crop is a half-space, not segmentation.
    rc, rb = rv.mean(axis=0), axes(rv)
    z = ((rv - rc) @ rb)[:, 2]
    lo, hi = np.quantile(z, [0.25, 0.75])
    xy = (rv - rc) @ rb[:, :2]
    if np.prod(np.ptp(xy[z < lo], axis=0)) > np.prod(np.ptp(xy[z > hi], axis=0)):
        rb[:, (0, 2)] *= -1
        z = -z
    return rc, rb, rf[np.all(z[rf] <= 0.0, axis=1)]


def rigid(matrix):
    t = np.asarray(matrix, dtype=np.float64)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or
        not np.allclose(t[3], [0, 0, 0, 1]) or
        not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6) or
        not np.isclose(np.linalg.det(t[:3, :3]), 1, atol=1e-6)):
        raise ValueError("Initial transform must be a proper rigid SE(3) transform.")
    return t


def side_by_side(uv, d0, d1, dst):
    fig, axes_plot = plt.subplots(1, 2, figsize=(11.4, 5.4), layout="constrained")
    fig.suptitle("Same desktop points and anchor transform | distance to refusions")
    for axis, d, title in zip(axes_plot, (d0, d1), ("Before optimization", "After optimization")):
        im = axis.scatter(*uv[::3, :2].T, c=d[::3], cmap="turbo", s=2.0, vmin=0, vmax=1)
        axis.set_aspect("equal")
        axis.set_xlabel("Reference PCA X (mm)")
        axis.set_ylabel("Reference PCA Y (mm)")
        axis.set_title(title)
    fig.colorbar(im, ax=axes_plot, extend="max", label="Point–surface distance (mm)")
    fig.savefig(dst, dpi=150)
    plt.close(fig)


def section_lines(v, f, y):
    tris = v[f]
    tris = tris[(tris[:, :, 1].min(axis=1) < y) & (tris[:, :, 1].max(axis=1) > y)]
    lines = []
    for tri in tris:
        hits = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            a, b = tri[i], tri[j]
            if (a[1] <= y < b[1]) or (b[1] <= y < a[1]):
                hits.append((a + ((y - a[1]) / (b[1] - a[1])) * (b - a))[[0, 2]])
        if len(hits) == 2:
            lines.append(hits)
    return lines


def plot_section(rv, rf, bv, bf, av, af, watched, y, dst):
    fig, ax = plt.subplots(figsize=(9.2, 4.6), layout="constrained")
    for v, f, color, label in ((rv, rf, "#777777", "Desktop reference"),
                               (bv, bf, "#0081a7", "Before"),
                               (av, af, "#bf561d", "After")):
        ax.add_collection(LineCollection(section_lines(v, f, y), colors=color,
                                         linewidths=1.2, label=label))
    ax.autoscale_view()
    ax.set_xlim(watched[:, 0].min() - 2, watched[:, 0].max() + 2)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("Reference PCA X (mm)")
    ax.set_ylabel("Reference PCA Z (mm)")
    ax.set_title(f"Same triangle section at reference PCA Y = {y:.2f} mm")
    ax.legend()
    fig.savefig(dst, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pair", required=True, type=Path, help="SlamSample TrackingV3GoPair.json")
    parser.add_argument("--reference", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--initial-transform", type=Path,
                        help="Optional coarse JSON seed (re-fit on anchor only).")
    parser.add_argument("--roi-box", type=float, nargs=6,
                        metavar=("XMIN", "XMAX", "YMIN", "YMAX", "ZMIN", "ZMAX"),
                        help="Optional frozen box in desktop PCA mm, applied to both directions.")
    parser.add_argument("--anchor-margin-mm", type=float, default=0.75)
    parser.add_argument("--baseline-support-mm", type=float, default=2.0,
                        help="Pre-only distance cutoff for the additional local-overlap diagnostic.")
    parser.add_argument("--section-y-mm", type=float, help="Fixed section in desktop PCA coordinates.")
    args = parser.parse_args()
    if (args.anchor_margin_mm < 0 or args.baseline_support_mm <= 0 or
            not np.isfinite([args.anchor_margin_mm, args.baseline_support_mm]).all()):
        parser.error("Distances must be finite. Anchor margin is nonnegative; support is positive.")
    if args.roi_box and (not np.isfinite(args.roi_box).all() or
                         np.any(np.asarray(args.roi_box)[::2] >= np.asarray(args.roi_box)[1::2])):
        parser.error("Each ROI box minimum must be finite and smaller than its maximum.")
    if (args.output / "metrics.json").exists():
        parser.error("Use a fresh output directory instead of overwriting metrics.json.")
    try:
        manifest, (before, after, anchor) = read_pair(args.pair)
        rv, rf = load(args.reference)
        before_v, bf = load(before)
        after_v, af = load(after)
        anchor_v, tf = load(anchor)
        rc, rb, rf = crown_slab(rv, rf)
        rs = scene(rv, rf)
        ref_hash = sha(args.reference)
        if args.initial_transform:
            seed = json.loads(args.initial_transform.read_text(encoding="utf-8-sig"))
            if seed["reference_sha256"] != ref_hash:
                raise ValueError("Seed belongs to a different reference file.")
            initial = rigid(seed["T_source_to_reference"])
        else:
            s = sample(before_v, bf, 3000, 162)
            r = sample(rv, rf, 8000, 173)
            initial = search(s, r, axes(before_v), rb)[0][3]

        anchor_points = sample(anchor_v, tf, 18000, 181)
        score, t = refine(anchor_points, rs, initial)
        bv, av, tv = (transform(v, t) for v in (before_v, after_v, anchor_v))
        to_pca = lambda p: (p - rc) @ rb
        anchor_scene = scene(tv, tf)

        def roi_mask(points):
            v = to_pca(points)
            keep = v[:, 2] <= 0.0
            if args.roi_box:
                limits = np.reshape(args.roi_box, (3, 2))
                keep &= ((v >= limits[:, 0]) & (v <= limits[:, 1])).all(axis=1)
            return keep

        ref_points = sample(rv, rf, 160000, 72)
        ref_points = ref_points[roi_mask(ref_points)]
        if not len(ref_points):
            raise ValueError("No reference samples in the chosen ROI.")
        ref_view = to_pca(ref_points)
        anchor_zone = distance(anchor_scene, ref_points) <= args.anchor_margin_mm
        d0, d1 = (distance(scene(v, f), ref_points) for v, f in ((bv, bf), (av, af)))
        holdout = ~anchor_zone
        local = holdout & (d0 <= args.baseline_support_mm)
        results = {
            "schemaVersion": 1, "pair": str(args.pair.resolve()),
            "reference": str(args.reference.resolve()), "reference_sha256": ref_hash,
            "pair_sha256": sha(args.pair), "before_sha256": sha(before),
            "after_sha256": sha(after), "anchor_sha256": sha(anchor),
            "integrated_frames_per_mesh": manifest["integratedFramesPerMesh"],
            "T_source_to_reference": t.tolist(),
            "reference_roi": {"basis": rb.tolist(), "center": rc.tolist(),
                              "crown_z_limit_mm": 0.0, "box_mm": args.roi_box},
            "anchor_fit_trimmed_rmse_mm": score,
            "anchor_to_reference": stats(distance(rs, transform(anchor_points, t))),
            "anchor_margin_mm": args.anchor_margin_mm,
            "baseline_support_mm": args.baseline_support_mm,
            "reference_to_scan": {},
            "scan_to_reference": {},
        }
        for name, mask in (("all", np.ones(len(d0), dtype=bool)),
                           ("anchor", anchor_zone), ("holdout", holdout),
                           ("holdout_baseline_supported", local),
                           ("holdout_x_negative", local & (ref_view[:, 0] < 0)),
                           ("holdout_x_nonnegative", local & (ref_view[:, 0] >= 0))):
            results["reference_to_scan"][name] = {"before": stats(d0[mask]), "after": stats(d1[mask])}
        for name, v, f in (("before", bv, bf), ("after", av, af)):
            q = sample(v, f, 160000, 71)
            q = q[roi_mask(q)]
            d = distance(rs, q) if len(q) else np.empty(0)
            holdout_q = distance(anchor_scene, q) > args.anchor_margin_mm if len(q) else np.zeros(0, dtype=bool)
            results["scan_to_reference"][name] = {"all": stats(d), "holdout": stats(d[holdout_q])}
        args.output.mkdir(exist_ok=True, parents=True)
        if local.any():
            y = args.section_y_mm if args.section_y_mm is not None else float(np.median(ref_view[local, 1]))
            side_by_side(ref_view[local], d0[local], d1[local], args.output / "holdout-deviation.png")
            plot_section(to_pca(rv), rf, to_pca(bv), bf, to_pca(av), af, ref_view[local], y,
                         args.output / "section.png")
            results["section_y_mm"] = y
        (args.output / "metrics.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
        print(f"Compared {manifest['integratedFramesPerMesh']} frames per mesh. Metrics: {args.output / 'metrics.json'}")
    except (ValueError, OSError, KeyError) as error:
        parser.exit(2, f"Comparison failed: {error}\n")


if __name__ == "__main__":
    main()
