# Tracking V3 CUDA Next Iteration Plan

Date: 2026-07-06

## Decision From Current Evidence

The current CUDA conversion work has not met the requested speed target.

Acceptance targets:

```text
Preferred target: V3 <= 0.8x legacy
Minimum target:   V3 <= 1.5x legacy
Quality gate:     no large V3-only missing-pose block, no adjacent RT regression at 2mm / 2deg
```

Current focused evidence on repo-local `SlamSample`, dataset `bareEquip04_upper`, range `201_500`:

| Attempt | V3 total | Legacy total | Ratio | Valid / missing | Decision |
| --- | ---: | ---: | ---: | ---: | --- |
| CUDA TSDF contribution aggregate on | `48.560s` | `23.605s` | `2.057x` | `299 / 1` | speed not met |
| CUDA tracking-reference surface on | `160.356s` | `23.903s` | `6.709x` | `19 / 281` | speed and quality failed |
| CUDA tracking-reference surface off control | `40.722s` | `23.903s` | `1.703x` | `299 / 1` | still not <=1.5x |

Therefore no code commit should be made from this result set. The CUDA switches remain experimental and default-off.

## Why The Attempts Failed

### Contribution aggregate path

The CUDA kernel was not the bottleneck:

```text
tracking-reference kernel: 0.029s
final-fusion kernel:       0.013s
combined kernel:           0.042s
```

The regression came from moving data across the CPU/GPU boundary while still returning to the CPU pointer-heavy octree for grouping and leaf mutation:

```text
tracking-reference transfer: 0.968s
final-fusion transfer:       0.516s
combined transfer:           1.484s
mapUpdateSec:                20.333s -> 22.645s
integrateFusionMapSec:       17.124s -> 19.437s
```

Conclusion: shallow CUDA conversion of per-point contribution math cannot win while mutable TSDF state remains CPU-owned.

### Tracking-reference surface path

This path reduced the target buckets in isolation:

```text
referenceSec: 10.201s -> 3.934s
mapUpdateSec: 17.173s -> 0.705s
```

But it broke tracking-reference semantics:

```text
V3 CUDA reference on: 19 valid / 281 missing
Legacy:               264 valid / 36 missing
CUDA off control:     299 valid / 1 missing
lastTsdfRaycastOverlap: 0.106 on vs 1.000 off
```

The same-index/latest-frame device surface is not equivalent to legacy TSDF raycast. It does not preserve map-to-frame guided raycast geometry, guide/history projection, or accepted-frame map continuity. Once overlap collapses, runtime moves into recovery:

```text
CUDA on fineSec=58.766 relocSec=67.016 motionPriorSec=20.410
CUDA off fineSec=2.661 relocSec=0.372 motionPriorSec=0.587
```

Conclusion: reducing reference/map buckets is not sufficient if it causes fine alignment and ReLOC explosion.

## Next Iteration Objective

Build a device-resident tracking-reference TSDF backend that preserves legacy raycast semantics instead of returning same-index latest-frame references.

The next iteration must target the current dominant CPU buckets without changing quality gates:

```text
refTsdfRaycastSec ~= 10s..12s
integrateTrackingReferenceMapSec ~= 7s..11s
integrateFinalFusionMapSec ~= 7s..8s
```

The first objective is not final mesh CUDA. It is low-latency tracking-reference residency.

## Required Architecture

Add a new default-off V3-only CUDA backend, separate from the failed surface prototype:

```text
CudaTsdfSurfaceState
CudaTsdfTrackingReferenceBackend
CudaTsdfGuidedRaycastReference
```

Required properties:

1. Persistent device-resident TSDF state across accepted frames.
2. GPU integration mutates voxel/block TSDF state in place.
3. Guided raycast reads from the same device TSDF state.
4. Only the ordered reference needed by current CPU aligners is read back.
5. Final CPU legacy octree mesh export remains untouched in the first phase.
6. CPU fallback remains the default path.
7. Runtime switch stays JSON-based and default-off.
8. No `PointImage` / `RangeImage` is introduced into V3 core.

## Phase 1: Device TSDF State Skeleton

Implement a compact tracking-reference-only TSDF state:

- bounded local block table or dense local grid chosen from observed working volume,
- voxel TSDF value,
- voxel weight,
- optional normal/color accumulation only if reference quality requires it,
- frame counter and reset/clear support,
- summary counters for allocated voxels, updated voxels, saturated voxels, and dropped points.

Acceptance for this phase:

- build passes,
- backend can be enabled/disabled by JSON,
- no behavior change when disabled,
- no per-frame readback of voxel state.

## Phase 2: Device Integration

Move accepted tracking-reference integration into device state:

- upload only current accepted frame points/normals/colors needed for tracking reference,
- transform points by accepted pose on GPU or upload already transformed compact arrays,
- update TSDF voxels in device memory,
- avoid returning per-point contributions to CPU,
- log upload/kernel timing separately.

Acceptance for this phase:

```text
integrateTrackingReferenceMapSec decreases without increasing fineSec / relocSec.
V3 valid count remains close to CUDA-off control.
```

Do not accept an isolated CUDA kernel win if total runtime regresses.

## Phase 3: Guided Raycast From Device TSDF

Implement device raycast with semantics matching the current CPU TSDF reference:

- ray seeds come from current guide/history projection, not same-index latest frame,
- output remains ordered by guide/reference slots expected by V3 aligners,
- overlap, correspondence count, and valid reference counts are logged,
- CPU readback is limited to ordered reference arrays.

Acceptance for this phase:

```text
lastTsdfRaycastOverlap stays near CUDA-off control, not near 0.106.
No V3-only long missing block appears.
referenceSec decreases without fine/reloc explosion.
```

## Phase 4: Final Fusion Decoupling

Only after tracking-reference quality is preserved:

- keep tracking-reference TSDF on GPU for every accepted frame,
- defer CPU final-fusion octree updates or batch them outside the hot state-commit path,
- keep `TrackingV3OctreeTsdfFusionMesh.ply` output compatible,
- log deferred/batched final-fusion counts.

Acceptance for this phase:

```text
mapUpdateSec drops materially while final mesh path remains available.
```

## Benchmark Gate

Use the same focused row before any broad matrix:

```powershell
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config <cuda-state-on-config> --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-efficiency-1p5-cuda-state-bench --datasets bareEquip04_upper --ranges 201_500 --mode-set both --timeout-sec 600 --finish-timeout-ms 600000 --no-plot --prune-extra-ply
python tools\plot_world_pose_rt_comparison.py --v3-csv dist\tracking-v3-efficiency-1p5-cuda-state-bench\bareEquip04_upper\201_500\v3\TrackingV3WorldPoseDiagnostics.csv --legacy-csv dist\tracking-v3-efficiency-1p5-cuda-state-bench\bareEquip04_upper\201_500\legacy\LegacyWorldPoseDiagnostics.csv --out-dir dist\tracking-v3-efficiency-1p5-cuda-state-bench\bareEquip04_upper\201_500\analysis --label cuda_state_vs_legacy --top-n 30
```

Report must include:

```text
V3 valid/missing
legacy valid/missing
common valid frame count
direct RT mean/p95/max
relative RT mean/p95/max
adjacent relative RT mean/p95/max
first 2mm / 2deg threshold hit, if any
harnessTotalSec and runtimeRunSec ratio vs legacy
pipeline bucket movement: referenceSec, mapUpdateSec, fineSec, relocSec, motionPriorSec
```

## Stop / Switch Criteria

Stop this CUDA path and switch away if any of the following happens:

1. V3 valid coverage collapses relative to CPU control.
2. `fineSec + relocSec + motionPriorSec` increases enough to erase map/reference savings.
3. RT adjacent threshold hit appears on common valid frames.
4. Device upload/readback dominates kernel time again.
5. The implementation requires `PointImage` / `RangeImage` in V3 core.

## Expected Outcome

A successful implementation should first beat the current V3 CPU control, then meet the minimum target:

```text
Current CPU-ish control: 40.722s vs 23.903s = 1.703x legacy
Minimum target:          <= 35.855s total on the same legacy baseline
Preferred target:        <= 19.122s total on the same legacy baseline
```

The preferred `<=0.8x legacy` target likely requires both:

1. device-resident tracking-reference TSDF integration and raycast, and
2. deferred/asynchronous final-fusion work outside the tracking hot path.

The next iteration should therefore measure total runtime first, not isolated CUDA kernel time.
