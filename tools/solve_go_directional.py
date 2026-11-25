#!/usr/bin/env python3
"""Offline hypothesis: use the verifier's supported directions without changing Zij.

Compares isotropic and directional factors in the same tooth-centered mm
coordinates, with the exact same poses, scalar graph weights and factors.
The solver reads no desktop reference or geometry evaluation output.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def skew(vec):
    x, y, z = vec
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def pose(flat):
    matrix = np.array(flat, dtype=np.float64).reshape(4, 4)
    matrix[:3, :3] = Rotation.from_matrix(matrix[:3, :3]).as_matrix()
    matrix[3] = [0, 0, 0, 1]
    return matrix


def adjoint(matrix):
    rotation = matrix[:3, :3]
    return np.block([[rotation, np.zeros((3, 3))],
                     [skew(matrix[:3, 3]) @ rotation, rotation]])


def centers(manifest, observations):
    for frame in manifest["fusion"]["frames"]:
        tensors = {row["attribute"]: row for row in frame["tensors"]}
        def read(name, dtype):
            row = tensors[name]
            return np.memmap(observations, mode="r", dtype=dtype,
                             offset=row["byteOffset"], shape=tuple(row["shape"]))
        xyz_map = read("Positions", "<f4").reshape(-1, 3)
        valid = np.asarray(read("Validity", "u1")).reshape(-1).astype(bool)
        valid &= np.isfinite(xyz_map).all(axis=1) & (xyz_map[:, 2] > 0)
        points = np.asarray(xyz_map[valid], dtype=np.float64)
        if len(points) < 10:
            raise ValueError(f"Not enough points for frame {frame['frameId']}")
        points = points[::max(1, len(points) // 2048)]
        center = np.median(points, axis=0)
        radius = np.median(np.linalg.norm(points - center, axis=1))
        if not np.isfinite(radius) or radius <= 0:
            raise ValueError(f"Degenerate tooth support for frame {frame['frameId']}")
        yield center, radius


def log_pose(rot, translation):
    omega = Rotation.from_matrix(rot).as_rotvec()
    theta = np.linalg.norm(omega, axis=1)
    coefficient = np.full(len(theta), 1 / 12)
    large = theta > 1.0e-5
    half = theta[large] / 2
    coefficient[large] = (1 - half / np.tan(half)) / theta[large]**2
    cross = np.cross(omega, translation)
    velocity = translation - 0.5 * cross + coefficient[:, None] * np.cross(omega, cross)
    return np.column_stack((omega, velocity))


def factors(graph, initial, center, radius, policy, directional, replacements=None, replace=True):
    mask = set(graph["policies"][policy])
    if replacements is not None:
        if not set(replacements) <= mask:
            raise ValueError("Validated loop is not in frozen automatic policy")
        mask = set(replacements) | {key for key in mask if key.startswith("sequential:")}
    key = {node["frameId"]: i for i, node in enumerate(graph["nodes"])}
    endpoints, measures, whitener, used, spectra = [], [], [], [], {}
    for edge in graph["edges"]:
        identifier = edge["id"]
        if identifier not in mask:
            continue
        i, j = (key[edge[side]["frameId"]] for side in ("from", "to"))
        if replacements is not None and identifier in replacements:
            row = replacements[identifier]
            if row["sourceFrom"] != graph["nodes"][i]["sourceIndex"] or row["sourceTo"] != graph["nodes"][j]["sourceIndex"]:
                raise ValueError(f"Re-measured loop endpoints differ for {identifier}")
            z = pose(row["Zij"] if replace else edge["Zij"])
        else:
            z = pose(edge["Zij"])
        # Move the translational coordinate to the target's observed surface;
        # express the rotation as mm of displacement across its support radius.
        moving_center = np.block([[radius[j] * np.eye(3), np.zeros((3, 3))],
                                  [-skew(center[j]), np.eye(3)]])
        support = np.eye(6)
        hessian = edge["informationMatrix"]
        if hessian is not None and directional and edge["kind"] == "SurfaceRevisit":
            # r=Log(Z^-1 Xi^-1 Xj), δworld=-Ad(Xj)r at consistency when Xj
            # is fixed and Xi is perturbed on its left. The sign cancels in H.
            world_per_mm = adjoint(initial[j]) @ np.linalg.inv(moving_center)
            h = world_per_mm.T @ np.asarray(hessian).reshape(6, 6) @ world_per_mm
            eig, vec = np.linalg.eigh((h + h.T) / 2)
            if eig[-1] <= 0 or eig[0] < -eig[-1] * 1.0e-7:
                raise ValueError(f"Invalid verifier Hessian for {identifier}")
            eig = np.maximum(eig, 0)
            eig *= 6 / eig.sum()  # retain the scalar weight at equal trace
            support = np.sqrt(eig)[:, None] * vec.T
            spectra[identifier] = eig.tolist()
        wr, wt = edge["rotationWeight"], edge["translationWeight"]
        if abs(wr - wt) > 1.0e-12 or wt <= 0:
            raise ValueError(f"Expected identical positive scalar weights: {identifier}")
        whitener.append(np.sqrt(wt) * support @ moving_center)
        endpoints.append((i, j))
        measures.append(z)
        used.append(identifier)
    return np.asarray(endpoints), np.asarray(measures), np.asarray(whitener), used, spectra


def solve(initial, center, radius, endpoints, z, whitener):
    i, j = endpoints.T
    fixed_rot = initial[:, :3, :3]
    fixed_pos = initial[:, :3, 3]
    rt_z = z[:, :3, :3].transpose(0, 2, 1)
    pivot = np.einsum("nij,nj->ni", fixed_rot, center) + fixed_pos

    def decode(parameters):
        update = np.vstack((np.zeros((1, 6)), parameters.reshape(-1, 6)))
        rotation_update = Rotation.from_rotvec(update[:, :3] / radius[:, None]).as_matrix()
        rotation = rotation_update @ fixed_rot
        translation = pivot + np.einsum("nij,nj->ni", rotation_update, fixed_pos - pivot) + update[:, 3:]
        return rotation, translation

    def residual(parameters):
        rotation, translation = decode(parameters)
        ri_transposed = rotation[i].transpose(0, 2, 1)
        delta_rot = rt_z @ ri_transposed @ rotation[j]
        delta_pos = np.einsum("nij,nj->ni", ri_transposed, translation[j] - translation[i]) - z[:, :3, 3]
        delta_pos = np.einsum("nij,nj->ni", rt_z, delta_pos)
        return np.einsum("nij,nj->ni", whitener, log_pose(delta_rot, delta_pos)).ravel()

    mask = lil_matrix((6 * len(i), 6 * (len(initial) - 1)), dtype=bool)
    for slot, edge in enumerate(endpoints):
        for point in edge:
            if point > 0:
                mask[6 * slot:6 * slot + 6, 6 * (point - 1):6 * point] = True
    zero = np.zeros(mask.shape[1])
    baseline = residual(zero)
    fit = least_squares(residual, zero, jac_sparsity=mask.tocsr(), max_nfev=150,
                        ftol=1.0e-9, xtol=1.0e-9, gtol=1.0e-8,
                        tr_options={"atol": 1.0e-9, "btol": 1.0e-9, "maxiter": 1000})
    rotation, translation = decode(fit.x)
    out = np.repeat(np.eye(4)[None, :, :], len(initial), axis=0)
    out[:, :3, :3], out[:, :3, 3] = rotation, translation
    return out, {"termination": str(fit.message), "converged": bool(fit.success),
                 "objectiveBefore": float(0.5 * baseline.dot(baseline)), "objectiveAfter": float(fit.cost),
                 "functionEvaluations": int(fit.nfev), "optimality": float(fit.optimality)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--validated-loops", type=Path, help="Independent loop audit JSON")
    parser.add_argument("--selector", action="append", help="Audit selection to compare; repeatable")
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    root = args.manifest.parent.resolve()
    if args.output.resolve().is_relative_to(root):
        raise ValueError("Output must be outside frozen package")
    graph_path, observations = (root / manifest[key] for key in ("graph", "observations"))
    for path in (graph_path, observations):
        if sha(path) != manifest["files"][path.name]["sha256"]:
            raise ValueError(f"Changed frozen input: {path}")
    graph = json.loads(graph_path.read_text())
    frames = manifest["fusion"]["frames"]
    if [row["frameId"] for row in frames] != [row["frameId"] for row in graph["nodes"]]:
        raise ValueError("Graph and fusion frame sequence differ")
    initial = np.asarray([pose(row["trackingPose"]) for row in graph["nodes"]])
    center, radius = zip(*centers(manifest, observations))
    center, radius = np.asarray(center), np.asarray(radius)
    args.output.mkdir(exist_ok=False)
    index = {"schemaVersion": 1, "frozenManifestSha256": sha(args.manifest), "solutions": []}
    def run(identifier, policy, model, replacements=None, replace=False):
        endpoints, z, whitening, used, spectra = factors(
            graph, initial, center, radius, policy, model == "directional", replacements, replace)
        result, details = solve(initial, center, radius, endpoints, z, whitening)
        rows = [{"frameId": node["frameId"], "commitOrdinal": node["commitOrdinal"],
                 "globalPose": matrix.ravel().tolist() if i else node["trackingPose"]}
                for i, (node, matrix) in enumerate(zip(graph["nodes"], result))]
        filename = identifier + ".poses.json"
        (args.output / filename).write_text(json.dumps({"poses": rows, "diagnostics": details,
                                                        "normalizedInformationSpectra": spectra}, indent=2))
        summary = {"id": identifier, "backend": "SciPy-SE3-TRF", "policy": policy,
                   "poses": filename, "factorIds": used, "diagnostics": details}
        if replacements is not None:
            summary["factorSelection"] = "subset"
            summary["measurementAuditSha256"] = sha(args.validated_loops)
            summary["measurementOverrides"] = list(replacements.values()) if replace else []
        if not details["converged"]:
            summary.update(status="rejected", reason="IterationLimitOrConvergenceFailure")
        index["solutions"].append(summary)
        print(identifier, details, flush=True)

    if args.validated_loops:
        audit = json.loads(args.validated_loops.read_text())
        if audit["manifestSha256"] != index["frozenManifestSha256"] or audit["graphSha256"] != sha(graph_path):
            raise ValueError("Loop audit does not describe this frozen graph")
        for name in args.selector or ["longDenseSelected"]:
            selected = {row["id"]: row for row in audit[name]}
            if not selected:
                raise ValueError(f"Audit selected no loop factors: {name}")
            for replace in (False, True):
                run(f"{name.lower()}-{'dense' if replace else 'original'}", "automatic", "scalar", selected, replace)
    else:
        for policy in ("reviewed", "automatic"):
            for model in ("scalar", "directional"):
                run(f"{policy}-centered-{model}", policy, model)
    (args.output / "index.json").write_text(json.dumps(index, indent=2))


if __name__ == "__main__":
    main()
