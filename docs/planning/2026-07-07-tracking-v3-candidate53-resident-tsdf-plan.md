# Tracking V3 Candidate 53: Resident TSDF Evidence Gate

Date: 2026-07-07

## Current evidence

The latest current rerun for `bareEquip04_upper 201_500` shows the remaining stable hot path is still tracking-reference TSDF work:

```text
runtimeRunSec=21.135, legacyRuntimeRunSec=22.504, ratio=0.939x
referenceSec=5.493
mapUpdateSec=8.122
refTsdfRaycastSec=5.516
integrateTrackingReferenceMapSec=4.079
tracking-reference integrateFusionSec=1.778
tracking-reference raycastCallSec=1.343
tracking-reference raycastReferenceMapSec=1.203
tracking-reference raycastSnapshotSec=0.697
tracking-reference integrateGuideUpdateSec=1.152
```

Candidate 50/51/52 closed the guide projection and guide ownership route. Candidate 47/48 closed point-map quality bookkeeping. Candidate 42 closed removing `raycastReferenceMapSec` semantics. Shallow CUDA prepass and guide projection offloads were already slower or unstable because they bounced through CPU `PointImage`/octree boundaries.

## Candidate 53 objective

Do not switch default tracking reference to CUDA yet. The current `CudaTsdfSurfaceState` is only a resident integration skeleton:

- it integrates accepted frame points into a dense device TSDF-like counter state,
- it does not raycast ordered tracking references,
- it does not export a CPU ordered reference equivalent to legacy TSDF raycast,
- it therefore cannot replace `LegacyOctreeTsdfBackend::buildReference()` safely.

Candidate 53 should add an evidence gate for resident state readiness before any default speed path uses it.

## Implementation plan

1. Keep `cudaTsdfSurfaceState.useCudaTsdfSurfaceState=false` in default `algPara.json`.
2. Add explicit stats for resident-state candidate usefulness:
   - integration attempts/success/fallback,
   - resident upload bytes/points,
   - updated voxel count,
   - upload/kernel/readback timings already present,
   - a new boolean-style readiness summary in logs: resident state is not used for reference unless it has a raycast-equivalent output.
3. Add a default-off JSON option under `trackingV3.cudaTsdfSurfaceState` for an experimental evidence-only run if needed:
   - no change to reference source, fine aligner, validator, cadence, or thresholds,
   - CPU legacy octree remains authoritative for tracking reference and mesh.
4. Run focused `bareEquip04_upper 201_500` only if the candidate changes runtime behavior; otherwise build/contract plus documentation is enough.

## Acceptance gate

Candidate 53 is not accepted as a speed win unless it produces a CUDA ordered reference that can be compared against the CPU legacy TSDF raycast and then pass:

```text
focused runtime <= current useful floor
four controls no adjacent > 2mm / 2deg
no V3-only missing block
```

Until then, resident TSDF code must remain default-off evidence infrastructure, not a replacement path.

## Why this is the next direction

The measured CPU buckets that can still move the ratio toward `<=0.8x legacy` are not micro-copy paths. They are real repeated map/reference operations. The only credible structural route is to make tracking-reference TSDF state resident and raycast from it. A partial CUDA integration skeleton without raycast output cannot improve default runtime because it only adds work.

## Implementation Result

Implemented a default-off resident TSDF capability gate rather than promoting CUDA into the active reference path:

- Added explicit `CudaTsdfSurfaceStateStats` capability fields:
  - `referenceOutputSupported=false`
  - `orderedReferenceOutputSupported=false`
  - `raycastReferenceOutputSupported=false`
  - `usedForTrackingReference=false`
- Extended `TRACKING_V3_CUDA_TSDF_STATE_SUMMARY` and `TRACKING_V3_CUDA_TSDF_STATE_FINAL_SUMMARY` logs with those fields.
- Kept `SlamSample/algPara.json` default `trackingV3.cudaTsdfSurfaceState.useCudaTsdfSurfaceState=false`.
- No reference source, fine aligner, validator, cadence, threshold, or default runtime path changed.

Verification:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Decision: Candidate 53 is useful infrastructure but not a speed win. It makes the current CUDA resident state boundary explicit: it can collect integration evidence, but it is not yet a tracking-reference replacement because it has no ordered/raycast reference output. The next actual speed candidate must reduce CPU tracking-reference TSDF work or implement the missing CUDA raycast-equivalent output.
