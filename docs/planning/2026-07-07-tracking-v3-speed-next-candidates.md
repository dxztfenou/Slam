# Tracking V3 Speed Next Candidates

Date: 2026-07-07

## Context

This note continues `2026-07-07-tracking-v3-speed-candidates-23-27.md` from the current Candidate 24 default:

```json
"deferFinalFusionVolumeAfterTrackingReferenceReady": true,
"useTrackingReferenceMapForDeferredFinalMesh": true,
"asyncFusionMapIntegration": false,
"useTrackingReferenceMapForFinalMesh": false,
"suppressFinalFusionGuideRefreshWhenTrackingReferenceReady": false
```

Acceptance targets remain:

```text
Preferred target: V3 <= 0.8x legacy
Minimum target:   V3 <= 1.5x legacy
Quality gate:     no large V3-only missing-pose block, no adjacent RT regression at 2mm / 2deg
```

Do not repeat already rejected directions: ordered-quality replacement for raycast map-quality, guide suppression/starvation, routine tracking-reference skip counters, point-map starvation, shallow CUDA host round-trip prepass, parallel `PointImage` construction, or legacy fusion inner-loop removals that failed controls.

## Candidate 28: Directly Discard Deferred Final-Fusion Frames For Tracking-Reference Mesh

Implementation attempted and reverted:

- In `TrackingFusionSurfaceMap::deferFinalFusionVolumeIntegration()`, when `useTrackingReferenceMapForDeferredFinalMesh=true`, discard the final-fusion volume work immediately instead of retaining a `PendingFusionMapIntegration` that will later be cleared by `extractMesh()`.
- Update the contract test so this mode expects `deferredFinalFusionVolumePendingCount=0` after integrate and increments `deferredFinalFusionVolumeDiscardedForTrackingReferenceMeshCount` immediately.
- Scope was deliberately narrow: no reference-source change, no guide cadence change, no TSDF raycast quality change, no point-map maintenance change, and no `PointImage` / `RangeImage` promotion into V3 core.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` result:

| V3 total | V3 runtimeRunSec | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `23.387s` | `23.226s` | `23.835s` | `0.981x` | `299/300` | `266/300` | PASS: max `1.035971mm / 0.811600deg` |

Timing and lifecycle evidence:

```text
refTsdfRaycastSec=7.162
integrateTrackingReferenceMapSec=4.411
integrateFinalFusionMapSec=0.188
meshExtractSec=0.094
deferredQueued=0
deferredFlushed=0
deferredDiscardedForTrackingReferenceMesh=156
```

Decision: rejected and reverted as a speed candidate. The RT result is clean, but runtime is slower than the promoted Candidate 24 focused default verification (`22.458s` total, `22.258s` runtimeRunSec). The change only removes retained-frame queue/memory work after the model has already stopped paying final-fusion volume integration; it does not touch the dominant buckets (`refTsdfRaycastSec` and `integrateTrackingReferenceMapSec`).

## Next Candidate Filter

The next candidate must attack one of these measured remaining buckets without changing cadence or quality source:

```text
refTsdfRaycastSec ~= 6.6s..8.5s
integrateTrackingReferenceMapSec ~= 4.0s..4.7s
```

Rejected shortcuts should stay off the table. A credible next implementation should either:

1. reduce internal CPU cost while preserving TSDF raycast map-quality and guide-history semantics, or
2. move toward a real device-resident tracking-reference TSDF/raycast backend, not another CPU-octree host round-trip.

## Candidate 29: Bulk `PointImage` Construction For Legacy TSDF Adapter

Implementation attempted and reverted:

- Changed `buildPointImage()` to fill local position, normal, color, weight, and flag vectors, then move them into `PointImage` in bulk.
- Goal was to reduce setter/bounds-check overhead in the measured tracking-reference bucket without changing reference selection, guide cadence, TSDF raycast quality, point-map maintenance, or runtime configuration.

Verification before controls:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500`:

| V3 total | V3 runtimeRunSec | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `22.625s` | `22.425s` | `23.539s` | `0.961x` | `299/300` | `266/300` | PASS in focused plot output; relative max below `2mm / 2deg` |

Focused timing moved only slightly:

```text
refTsdfRaycastSec=6.836
integrateTrackingReferenceMapSec=4.219
tracking-reference integratePointImageBuildSec=0.773
tracking-reference raycastTemplateBuildSec=0.711
```

Four-row controls rejected the candidate:

| Dataset | Ratio | V3 valid | Adjacent RT result |
| --- | ---: | ---: | --- |
| `bareEquip01_upper` | `1.126x` | `298/300` | FAIL: `2.595348mm / 3.419562deg` at `6->7 sourceIndex=207` |
| `bareEquip02_lower` | `0.975x` | `300/300` | PASS |
| `bareEquip03_upper` | `0.998x` | `298/300` | PASS |
| `bareEquip04_upper` | `0.939x` | `299/300` | FAIL: `2.286204mm / 1.274972deg` at `197->198 sourceIndex=398` |

Decision: rejected and reverted. The small runtime movement is not worth the adjacent RT breaches. Even a seemingly equivalent bulk `PointImage` construction path can perturb the legacy adapter's safety envelope, so do not repeat this direction without a dedicated byte-for-byte / field-for-field equivalence test.

Updated conclusion:

- The current code should continue from the Candidate 24 baseline plus previously accepted diagnostics, not from bulk `PointImage` construction.
- Remaining credible paths still need to reduce `refTsdfRaycastSec` or `integrateTrackingReferenceMapSec` under the existing reference quality and guide-history semantics.
- Micro-edits inside `PointImage` construction are now low priority unless they can prove exact object-state equivalence before matrix runs.

## Candidate 30: Point-Map Search Voxel Offset Cache

Implementation attempted and reverted:

- Added a radius-keyed cache of `PointCloudSurfaceMap` search voxel offsets.
- Wired it into `hasNeighborWithin()` and `findNearest()` to avoid rebuilding the same integer offset cube for every reference-quality nearest-neighbor query.
- Scope intentionally preserved the same spatial index, distance threshold, query point transform, reference source, guide cadence, and TSDF raycast adoption logic.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` result:

| V3 total | V3 runtimeRunSec | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `22.372s` | `22.198s` | `23.508s` | `0.952x` | `299/300` | `258/300` | FAIL: `2.198186mm / 1.420845deg` at `286->287 sourceIndex=487` |

Timing evidence:

```text
refTsdfRaycastSec=6.806
integrateTrackingReferenceMapSec=4.098
raycastReferenceMapSec=1.214
tracking-reference integratePointImageBuildSec=0.715
```

Decision: rejected and reverted without running controls. Runtime moved slightly, but focused adjacent RT breached the strict `2mm / 2deg` gate. Although the intended neighbor set was unchanged, the altered traversal order can change early-hit behavior in `hasNeighborWithin()` and therefore raycast-reference quality/adoption boundaries. Do not repeat point-map search order changes unless `hasNeighborWithin()` is made order-independent or a field-equivalence test proves identical matched-count decisions.

Updated conclusion:

- Search-order micro-optimizations are unsafe while `hasNeighborWithin()` returns on first hit.
- `raycastReferenceMapSec` remains expensive, but reducing it via query-order changes can perturb quality gates.
- The next credible path should target algorithmic residency or exact-equivalence computation, not query-order shortcuts.

## Candidate 31: `interpolate_trilineary_teeth()` fixed arrays and single local coordinate

Implementation kept for now:

- Replaced the 8-point temporary `std::vector<float>` buffers inside `FusionAttach::interpolate_trilineary_teeth()` with fixed `std::array<float, 8>` buffers.
- Reused the single floating local coordinate calculation to derive the integer `volumeId`, preserving the existing negative-coordinate floor correction.
- Preserved the exact 8-neighbor query order, zero/NaN behavior, average-weight semantics, and `isLock` OR semantics.
- Did not change reference source, guide cadence, point-map adoption, TSDF raycast quality gates, or V3 core data types.

Verification:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500`:

| V3 total | V3 runtimeRunSec | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `22.407s` | `22.214s` | `23.462s` | `0.955x` | `299/300` | `266/300` | PASS: max `1.222148mm / 0.689688deg` |

Focused timing evidence:

```text
refTsdfRaycastSec=6.436
integrateTrackingReferenceMapSec=4.128
tracking-reference integratePointImageBuildSec=0.709
tracking-reference raycastReferenceMapSec=1.215
```

Four-row controls:

| Dataset | V3 total | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `25.303s` | `23.823s` | `1.062x` | `298/300` | `287/300` | PASS: max `0.918847mm / 0.950261deg` |
| `bareEquip02_lower` | `22.994s` | `23.464s` | `0.980x` | `299/300` | `275/300` | PASS: max `1.319127mm / 1.082171deg` |
| `bareEquip03_upper` | `23.213s` | `23.332s` | `0.995x` | `298/300` | `278/300` | PASS: max `1.651986mm / 1.056971deg` |
| `bareEquip04_upper` | `21.416s` | `23.355s` | `0.917x` | `299/300` | `260/300` | PASS: max `1.289114mm / 0.883775deg` |

Decision: provisionally keep. The change is semantics-local and all focused/control adjacent RT gates pass. It does not reach the expected `<=0.8x` target; it only trims internal raycast/interpolation overhead and leaves the two dominant measured buckets largely intact.

Remaining bottleneck after Candidate 31:

```text
refTsdfRaycastSec ~= 6.27s..7.23s
integrateTrackingReferenceMapSec ~= 3.98s..4.65s
```

Next candidate filter:

- Continue only with changes that reduce these buckets without changing TSDF raycast cadence, reference-source selection, or early-hit quality semantics.
- Avoid traversal-order changes in point-map search and avoid `PointImage`/`RangeImage` reintroduction into V3 core.

## Candidate 32: Replace raycast `par_unseq` index vector with direct TBB integer range

Implementation attempted and reverted:

- Replaced per-raycast `std::vector<int> indices` + `std::for_each(std::execution::par_unseq, ...)` in `FusionAttach::raycast_teeth()` with direct `tbb::parallel_for(0, guildFrameNum, ...)`.
- Intended to remove per-call index-vector allocation and simplify raycast scheduling while keeping each pixel's `raycast_exactPoint_teeth_foreach()` body unchanged.

Verification before rejection:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500`:

| V3 total | V3 runtimeRunSec | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `21.856s` | `21.686s` | `23.507s` | `0.930x` | `299/300` | `271/300` | FAIL: `296->297 sourceIndex=497`, `3.904764mm / 3.464642deg` |

Timing evidence:

```text
refTsdfRaycastSec=6.187
integrateTrackingReferenceMapSec=4.205
tracking-reference raycastCallSec=1.057
tracking-reference raycastReferenceMapSec=1.215
```

Decision: rejected and reverted. The speed moved in the expected direction, but changing the raycast scheduler perturbed the strict adjacent RT gate near the end of the segment. Do not repeat scheduler/order changes unless a deterministic equivalence test proves identical raycast output before running matrix timing.

## Candidate 33: Reuse `raycast_teeth()` index buffer with unchanged `par_unseq`

Implementation attempted and reverted:

- Replaced the per-call `std::vector<int> indices(guildFrameNum)` allocation in `FusionAttach::raycast_teeth()` with a `thread_local` vector reused across calls.
- Kept `std::for_each(std::execution::par_unseq, indices.begin(), indices.end(), ...)`, the same pixel index values, and the same `raycast_exactPoint_teeth_foreach()` body.
- Intended scope was allocation-only; no reference-source, guide cadence, point-map query, TSDF sampling, or scheduler replacement was intended.

Verification before controls:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500`:

| V3 total | V3 runtimeRunSec | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `22.045s` | `21.871s` | `23.334s` | `0.945x` | `299/300` | `268/300` | PASS: max `0.950251mm / 0.808981deg` |

Four-row controls rejected the candidate:

| Dataset | V3 total | Legacy total | Ratio | V3 valid | Adjacent RT result |
| --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `28.300s` | `23.694s` | `1.194x` | `298/300` | FAIL: `2.508785mm / 3.469139deg` at `6->7 sourceIndex=207` |
| `bareEquip02_lower` | `23.278s` | `23.486s` | `0.991x` | `299/300` | FAIL: `2.164934mm / 1.665390deg` at `131->132 sourceIndex=332` |
| `bareEquip03_upper` | `23.036s` | `23.451s` | `0.982x` | `298/300` | FAIL: `2.598963mm / 1.642238deg` at `66->67 sourceIndex=267` |
| `bareEquip04_upper` | `22.173s` | `23.445s` | `0.946x` | `299/300` | FAIL: `0.619726mm / 2.613446deg` at `296->297 sourceIndex=497` |

Decision: rejected and reverted. Even allocation-only reuse around `std::execution::par_unseq` is not neutral enough for the strict RT gate on this path. Do not repeat raycast index-buffer lifetime changes unless a deterministic raycast-output equivalence harness proves identical `PointImage` fields and downstream reference decisions before matrix timing.

## Candidate 34: Pass `rayStart` by const reference in raycast inner helper

Implementation attempted and reverted:

- Changed `FusionAttach::raycast_exactPoint_teeth_foreach()` declaration and definition so `rayStart` was passed as `const Eigen::Vector3f&` instead of by value.
- Scope was intentionally limited to a function-signature copy reduction: no scheduler change, no TSDF sampling order change, no reference-source change, no point-map query change, and no guide cadence change.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` result:

| V3 total | V3 runtimeRunSec | Legacy total | Ratio | V3 valid | Legacy valid | Adjacent RT |
| ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `21.634s` | `21.466s` | `23.455s` | `0.922x` | `299/300` | `263/300` | FAIL: `6.336357mm / 5.076177deg` at `261->262 sourceIndex=462` |

Decision: rejected and reverted without controls. The focused run showed a speed improvement, but it introduced a clear adjacent RT breach. This confirms the raycast inner helper is sensitive even to apparently neutral ABI/lifetime changes. Future candidates should not rely on signature/lifetime micro-edits in the raycast loop unless a deterministic raycast-output equivalence harness exists.

## Candidate 35: Raycast Snapshot Reserve Cleanup

Implementation attempted and reverted:

- In `LegacyOctreeTsdfBackend::snapshotFromRaycastFrame()`, reserve snapshot vectors from `PointImage::get_vn()` instead of first calling `count_vaildNum()`.
- Intended scope was behavior-neutral: only remove one pre-snapshot full-frame count scan, without changing raycast points, reference quality, reference cadence, guide source, or TSDF integration.

Base checks after the compile fix:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid | Legacy valid | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `22.255s` | `22.543s` | `0.987x` | `299/300` | `268/300` | PASS: max `0.986748mm / 0.516337deg` |

Timing movement versus the current Candidate 31 safe rerun was not promotable:

```text
Candidate 31 rerun: runtimeRunSec=21.579 refTsdfRaycastSec=6.386 raycastSnapshotSec=0.724
Candidate 35:       runtimeRunSec=22.255 refTsdfRaycastSec=6.347 raycastSnapshotSec=0.672
```

Decision: rejected and reverted. The cleanup reduced the reported snapshot sub-bucket by only about `0.05s` on the focused row, while total runtime was slower than the safe Candidate 31 rerun. It does not move the project toward `0.8x legacy`, so do not keep it as an active speed candidate.

Next direction:

- Stop spending iterations on single full-frame scan removals in raycast snapshot bookkeeping.
- Remaining credible speed work must reduce the large buckets themselves: `integrateTrackingReferenceMapSec` and `refTsdfRaycastSec`.
- Since cadence skips and bounded freshness heuristics failed controls, the next candidate should either reduce per-frame TSDF integration cost under identical cadence or implement a real device-resident guided raycast path with CPU parity gates.

## Candidate 36: Reuse `FusionTsdf` Valid-Point Scratch Buffers

Implementation attempted and reverted:

- Added reusable per-`FusionTsdf` scratch buffers for the valid-point id list, CUDA contribution list, and optional boundary flags.
- Kept valid point order, TSDF integration cadence, reference source selection, guide source, and raycast/reference logic unchanged.
- Intended scope was allocation-only inside `fusion_one_frame_speckle_parallel_teeth()`, targeting the repeated tracking-reference TSDF integration calls.

Base checks:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid | Legacy valid | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.811s` | `22.531s` | `0.968x` | `299/300` | `263/300` | PASS: max `1.191015mm / 1.742562deg` |

Timing movement versus Candidate 31 safe rerun:

```text
Candidate 31 rerun: runtimeRunSec=21.579 integrateTrackingReferenceMapSec=4.070 integrateFusionCollectSec=0.198 integrateFusionParallelSec=1.558
Candidate 36:       runtimeRunSec=21.811 integrateTrackingReferenceMapSec=4.061 integrateFusionCollectSec=0.193 integrateFusionParallelSec=1.551
```

Decision: rejected and reverted. The sub-bucket movement is only a few milliseconds and total runtime is slower than Candidate 31. This confirms repeated vector allocation is not a meaningful remaining bottleneck under the current tracking-reference TSDF path.

Next direction:

- Do not spend more cycles on local allocation reuse in `FusionTsdf` integration unless paired with a larger structural change.
- The remaining CPU path is dominated by actual TSDF/raycast work, not scratch-vector allocation.
- A credible next implementation should reduce the number of heavy TSDF/raycast operations without using stale-reference heuristics, or move the heavy operation to a device-resident path with parity gates.

## Candidate 37: Guide Projection 3x3+Translation Transform

Implementation attempted and reverted:

- In `projectGuideFrameFromSource()`, replaced per-point homogeneous `Eigen::Vector4f` construction plus `4x4 * vector` with pre-extracted `3x3` rotation and translation.
- Kept `CameraInParam::point_to_image()`, source/target frame semantics, guide refresh cadence, target conflict order, final `guideFrame.count_vaildNum()`, TSDF raycast quality, and reference-source selection unchanged.

Base checks:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid | Legacy valid | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.559s` | `22.556s` | `0.956x` | `299/300` | `267/300` | PASS: max `1.076701mm / 0.710157deg` |

Timing movement versus Candidate 31 safe rerun:

```text
Candidate 31 rerun: runtimeRunSec=21.579 refTsdfRaycastSec=6.386 integrateTrackingReferenceMapSec=4.070 integrateGuideProjectionSec=1.157
Candidate 37:       runtimeRunSec=21.559 refTsdfRaycastSec=6.385 integrateTrackingReferenceMapSec=4.086 integrateGuideProjectionSec=1.179
```

Decision: rejected and reverted. RT stayed clean, but total runtime improvement was only about `0.02s` and guide projection did not actually move down in the measured tracking-reference bucket. This is noise-level, not structural progress toward the expected `<=0.8x legacy` target.

Next direction:

- Stop spending iterations on per-point guide projection math micro-edits unless paired with an equivalence harness and a larger algorithmic change.
- Remaining dominant costs are still actual tracking-reference TSDF integration and raycast/reference work, not small Eigen temporary construction.

## Candidate 38: Preserve-Order Point-Map Search Offset Cache

Implementation attempted and reverted:

- Added a cached voxel-offset list for `PointCloudSurfaceMap::hasNeighborWithin()` while preserving the original `dz/dy/dx` scan order and first-hit behavior.
- The intent was to reduce `raycastReferenceMapSec` without changing point-map quality source, guide cadence, TSDF raycast output, or reference thresholds.

Base checks:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid | Legacy valid | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.748s` | `22.511s` | `0.966x` | `299/300` | `266/300` | FAIL: `5.571495mm / 4.544212deg` at `290->291 sourceIndex=491` |

Timing movement versus Candidate 31 safe rerun:

```text
Candidate 31 rerun: runtimeRunSec=21.579 refTsdfRaycastSec=6.386 raycastReferenceMapSec=1.229
Candidate 38:       runtimeRunSec=21.748 refTsdfRaycastSec=6.373 raycastReferenceMapSec=1.203
```

Decision: rejected and reverted. The change did not improve end-to-end runtime, and the same-run strict adjacent RT gate failed clearly. Even preserving nominal scan order is not worth keeping because the measured `raycastReferenceMapSec` movement was only about `0.03s` and total runtime regressed.

Next direction:

- Stop spending iterations on point-map search bookkeeping unless a deterministic parity harness is added first.
- The remaining viable path to `<=0.8x legacy` is not CPU-side search micro-caching; it requires reducing actual tracking-reference TSDF integration/raycast work or implementing a real device-resident TSDF/raycast backend.

## Candidate 39: Default-Off CUDA Guide Projection

Implementation attempted and reverted:

- Added a default-off `enableCudaGuideProjection` path for `projectGuideFrameFromSource()`.
- The CUDA kernel selected the lowest source index per target pixel to preserve the CPU first-hit conflict rule, then CPU-side code applied the selected points/normals into the existing private `PointImage` guide frame.
- Scope intentionally did not change reference cadence, guide refresh policy, TSDF raycast selection, point-map quality, thresholds, or V3 core data types.

Base checks:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` with a temporary config enabling the path:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid | Legacy valid | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.743s` | `22.620s` | `0.961x` | `299/300` | `267/300` | PASS: relative max `1.388845mm / 0.801203deg` |

Timing evidence:

```text
Candidate 31 rerun: runtimeRunSec=21.579 refTsdfRaycastSec=6.386 integrateTrackingReferenceMapSec=4.070 integrateGuideProjectionSec=1.157
Candidate 39:       runtimeRunSec=21.743 refTsdfRaycastSec=6.278 integrateTrackingReferenceMapSec=4.565 integrateGuideProjectionSec=1.685
Candidate 39 CUDA:  cudaGuideProjectionTransferSec=0.697 cudaGuideProjectionKernelSec=0.098 attempts=298 success=298 fallback=0 applied=4108673
```

Decision: rejected and reverted. RT was clean, but the host/device transfer and CPU apply phase made guide projection slower than the safe CPU baseline. This confirms the prior CUDA conclusion again: shallow offload around a CPU-owned `PointImage` boundary is not a viable speed path.

Next direction:

- Do not continue CUDA conversions that upload/download per-frame guide or contribution buffers while preserving CPU-owned `PointImage` / CPU octree ownership.
- The only credible CUDA path remains device-resident tracking-reference TSDF plus guided raycast output with parity gates, so that integration, reference generation, and guide projection do not bounce through host memory each frame.

## Candidate 41: Native ordered-reference access for TSDF raycast

Implementation status: accepted for focused control, needs four-row control validation.

Change summary:

- `LegacyOctreeTsdfBackend::buildReference()` now publishes TSDF raycast references as native `LegacyPointImage` views without rebuilding `OwnedOrderedSurfaceFrame` tensors for the default raycast path.
- `PriorPoseFineAligner` can consume native `LegacyPointImage` through the ordered-reference ICP/projective access adapter, keeping `PointImage` inside the adapter boundary instead of moving it into V3 core types.
- `LegacyIcpReferenceAligner` and `BasicTrackingPipeline::hasOrderedReference()` were updated so native-only TSDF raycast references still participate in the existing ordered/legacy ICP paths.

Rejected intermediate attempts:

- Candidate 41a removed `raycastOrderedFrameBuildSec` but failed to trigger ordered ICP; fine alignment fell back to expensive competing GICP/internal path. Focused `bareEquip04_upper 201_500`: V3 `runtimeRunSec=77.249s`, legacy `22.917s`; rejected.
- Candidate 41b restored ordered ICP availability but legacy ICP still required `orderedReferenceFrame`, causing an early `InvalidInput` runtime failure before diagnostics export; rejected.

Focused validation, Candidate 41c:

```text
root=dist\tracking-v3-efficiency-1p5-candidate41c-native-ordered-reference-bare04
dataset=bareEquip04_upper range=201_500
V3 runtimeRunSec=21.427s
Legacy runtimeRunSec=22.463s
ratio=0.954x legacy
V3 valid/missing=299/1
Legacy valid/missing=264/36
Adjacent sourceIndex relative RT max=1.961mm / 1.391deg
RT gate: PASS at 2mm / 2deg
```

Timing impact vs Candidate 40 focused instrumentation:

```text
raycastOrderedFrameBuildSec: 0.874s -> 0.000s
refTsdfRaycastSec:          6.640s -> 5.541s
fineSec:                    remains controlled at 3.106s after native ordered ICP path fix
runtimeRunSec:              22.746s -> 21.427s
```

Decision:

- Keep Candidate 41c as a valid structural optimization because it removes a measured CPU copy/conversion bucket without adding tuning thresholds and without reintroducing `PointImage`/`RangeImage` as V3 core data types.
- It does not reach the desired `<=0.8x legacy` target by itself; it remains a focused-row improvement around `0.95x legacy`.
- Next required step is four-row control validation on `bareEquip01_upper`, `bareEquip02_lower`, `bareEquip03_upper`, `bareEquip04_upper` for `201_500` before treating it as broadly safe.

### Candidate 41c four-row control validation

Control root:

```text
dist\tracking-v3-efficiency-1p5-candidate41c-controls
```

Runtime and pose summary:

| Dataset | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT gate |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| bareEquip01_upper | 26.979s | 22.653s | 1.191x | 296/4 | 289/11 | PASS: max 0.992mm / 1.083deg |
| bareEquip02_lower | 22.434s | 22.620s | 0.992x | 299/1 | 274/26 | PASS: max 1.379mm / 1.291deg |
| bareEquip03_upper | 22.693s | 22.625s | 1.003x | 298/2 | 276/24 | BORDERLINE FAIL: pair 73->74, sourceIndex 274, 2.010mm / 1.388deg |
| bareEquip04_upper | 21.059s | 22.512s | 0.935x | 299/1 | 266/34 | PASS: max 1.731mm / 1.165deg |

Decision after controls:

- Candidate 41c is useful but not sufficient. It removes `raycastOrderedFrameBuildSec` and keeps the focused row faster than legacy, but it does not reach the desired `<=0.8x legacy` target.
- It should not be promoted as final-safe yet because `bareEquip03_upper 201_500` has a borderline adjacent RT breach at `2.009922mm`, just over the `2mm` gate. This is not a large instability, but it blocks a clean accept decision.
- Keep the code as an experimental candidate while pursuing the next structural speed candidate; if the next candidate does not absorb or improve the `bareEquip03_upper` edge case, revisit whether native ordered-reference access should be guarded behind a JSON switch.

Next hotspot after Candidate 41c:

```text
bareEquip04_upper focused row:
mapUpdateSec=8.147
referenceSec=5.517
fineSec=3.106
coarseSec=2.185

Tracking-reference TSDF detail:
integrateGuideUpdateSec=1.183
integrateFusionSec=1.772
integratePointImageBuildSec=0.731
refTsdfRaycastSec=5.541
raycastCallSec=1.332
raycastReferenceMapSec=1.203
raycastSnapshotSec=0.729
raycastTemplateBuildSec=0.693
raycastGuideBuildSec=0.485
raycastOrderedFrameBuildSec=0.000
```

Candidate 42 direction:

- Do not continue shallow CUDA host round-trips.
- Next structural target should be one of the remaining CPU-side reference costs, preferably `raycastReferenceMapSec` / `raycastSnapshotSec` / `raycastTemplateBuildSec`, because Candidate 41 already removed the ordered tensor copy and guide projection CUDA was rejected.
- Before implementing, use focused logs to determine whether `raycastReferenceMapSec` is required by downstream fine alignment or only by map-quality scoring. If it is only feeding quality/adoption checks and the native raycast reference already provides valid/source counts plus overlap, replace or lazily gate the map build. If fine alignment consumes it, do not skip it blindly.

### Candidate 42 focused result: tracking-reference-only ordered quality

Implementation attempted and reverted:

- Scoped the existing ordered-quality shortcut to the dedicated tracking-reference TSDF only.
- Kept the final-fusion TSDF `enableRaycastReferenceMapQuality=true`.
- Added a separate `TRACKING_V3_TRACKING_REFERENCE_OCTREE_OPTIONS` log line so future runs can distinguish final-fusion octree options from tracking-reference octree options.
- Did not tune thresholds, change cadence, or move `PointImage` / `RangeImage` into V3 core.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate42-tracking-reference-ordered-quality-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `115.356s` | `22.524s` | `5.121x` | `189/111` | `270/30` | PASS on common adjacent rows, but invalid due to V3 missing tail `177..180,194..300` |

Key timing / behavior evidence:

```text
TRACKING_REFERENCE_OCTREE enableRaycastReferenceMapQuality=false
raycastReferenceMapSec=0.000
raycastRefRequests=441
raycastRefGuidePoints=0
raycastRefOverlap=0.280
alignFrames=475
alignOrderedReferenceIcp=186
alignFailed=45
alignLargeUpdateReject=195
alignPclGicpRejectUngrounded=249
alignCompetingSec=24.292
runtimeRunSec=115.356
```

Decision: rejected and reverted. The point-map quality/reference-map build is not just a cheap scoring appendage in the current pipeline. Removing it only from the tracking-reference TSDF still changes quality/adoption and fine-alignment fallback behavior enough to create a long V3-only missing tail and a `5.1x` runtime blow-up. Do not repeat `enableRaycastReferenceMapQuality=false` as either a global or tracking-reference-only default.

Next direction:

- Keep Candidate 41c native ordered-reference access as the current useful experimental state, but treat Candidate 42 as closed.
- Do not target `raycastReferenceMapSec` by replacing quality semantics with ordered overlap.
- Remaining viable speed work must reduce actual work while preserving the same reference availability: e.g. reduce native publish/guide copy work, reduce raycast snapshot/native conversion copies, or pursue a truly resident TSDF/raycast path rather than host-roundtrip CUDA.

## Candidate 43: Guide-frame move publish

Implementation attempted and reverted:

- Changed three guide-frame handoff assignments in `LegacyOctreeTsdfBackend` from copy assignment to move assignment.
- Scope was intentionally narrow: no cadence changes, no threshold changes, no reference-quality changes, and no `PointImage` / `RangeImage` promotion into V3 core.
- The candidate targeted the measured guide/publish copy buckets after Candidate 41c, especially `integrateGuideUpdateSec` and `raycastGuideFramePublishSec`.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate43-guide-frame-move-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.240s` | `22.556s` | `0.941x` | `299/1` | `266/34` | FAIL: `292->293 sourceIndex=493`, `6.395mm / 9.819deg` |

Key timing evidence:

```text
Candidate 43 tracking-reference TSDF:
integrateGuideUpdateSec=1.164
raycastGuideFramePublishSec=0.239
raycastNativeFramePublishSec=0.073
raycastReferenceMapSec=1.223
runtimeRunSec=21.240
```

Decision: rejected and reverted. Runtime stayed faster than legacy on the focused row, but the strict adjacent RT gate failed badly. Because the change alters ownership/lifetime around guide-frame history, it is not safe to keep as a default optimization without a deeper equivalence proof. Do not repeat guide-frame move semantics as a standalone speed candidate.

Next direction:

- Avoid move/swap changes on guide-history objects unless a parity harness proves the old and new history snapshots are identical at the consumer boundary.
- Continue only with changes that preserve reference/guide history semantics exactly, or add instrumentation to expose the remaining CPU buckets before modifying them.

## Candidate 44: Native transform plus valid-count fusion

Implementation attempted and reverted:

- Added `PointImage::to_ori_coor_count_vaildNum()` to combine `to_ori_coor()` and `count_vaildNum()` into one coordinate pass.
- Replaced the TSDF raycast native publish path's separate transform and valid-count calls with the fused method.
- Scope was intentionally narrow: no reference quality, cadence, thresholds, guide history, or V3 core data types changed.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate44-native-transform-validcount-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.630s` | `22.514s` | `0.961x` | `299/1` | `258/42` | PASS: adjacent max `1.230mm / 0.973deg` |

Key timing evidence:

```text
Candidate 41c bare04 control:
raycastNativeTransformSec=0.200
raycastNativeValidCountSec=0.108
runtimeRunSec=21.059

Candidate 44:
raycastNativeTransformSec=0.874
raycastNativeValidCountSec=0.000
runtimeRunSec=21.630
```

Decision: rejected and reverted. RT stayed clean, but runtime regressed and the fused method made the coordinate transform serial while the original `PointImage::rigid_transformation()` used `std::execution::par_unseq`. Do not repeat this fusion unless the fused coordinate pass is also parallelized and proven faster than the existing two-pass implementation.

Next direction:

- The remaining native transform/count bucket is too small for serial rewrites.
- Continue only with either a real parallel-equivalent implementation or larger structural work such as resident TSDF/raycast; otherwise the expected gain is below run-to-run noise.

## Candidate 45: Tracking-pose retained-frame profile

Implementation attempted and reverted:

- Added `RetainedSurfaceFrameProfile::TrackingPose` so motion-prior / pipeline retained snapshots copied only `Positions`, `Normals`, `Colors`, and `Validity`.
- Kept deferred final-fusion retention on the default full profile so `Confidence`, `Labels`, and `Uv` were still available for final-fusion paths.
- Scope was intentionally narrow: no threshold, cadence, reference-quality, guide-history, CUDA, or V3 core data-type changes.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate45-retained-tracking-pose-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.398s` | `22.495s` | `0.951x` | `299/300` | `264/300` | PASS: relative max `1.610mm / 0.825deg` |

Key timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY retainSnapshotSec=0.305 motionPriorNotifySec=0.881 runtimeRunSec=21.398
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY integrateFusionSec=1.782 integrateGuideUpdateSec=1.142 raycastCallSec=1.340 raycastReferenceMapSec=1.226 raycastSnapshotSec=0.714
```

Decision: rejected and reverted. The focused row stayed RT-clean, but the runtime was effectively unchanged versus Candidate 41c (`21.427s` focused, `21.059s` same-row control). The measured `retainSnapshotSec` bucket was already around `0.30s`; removing three optional retained tensors does not address the dominant work. Do not spend more iterations on retained-frame tensor-profile trimming unless a new log shows retention growing beyond the current sub-second bucket.

Next direction:

- Continue on the actual stable hotspots: tracking-reference `mapUpdateSec` / `referenceSec`, especially `integrateFusionSec`, `integrateGuideUpdateSec`, `raycastCallSec`, `raycastReferenceMapSec`, and `raycastSnapshotSec`.
- Avoid further micro-copy work below roughly `0.3s` unless it is required by a larger structural change.

## Candidate 46: Precomputed local point handoff inside TSDF fusion

Implementation attempted and reverted:

- Passed the already-computed local point position from `integrate_tsdfvolume_speckle_teeth()` into the new `integrate_tsdfvolume_speckle_teeth_precomputed()` helper.
- Intended to avoid recomputing `rt * point - treeShift` for every valid point while preserving the same `volumeId`, the same 3x3 neighbor update order, TSDF update semantics, reference cadence, guide history, and TSDF raycast quality.
- Scope was intentionally CPU-local and did not change thresholds, cadence, CUDA, point-map search, or V3 core data types.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate46-precomputed-local-point-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.149s` | `22.520s` | `0.939x` | `299/1` | `269/31` | PASS: adjacent max `1.378mm / 1.185deg` |

Key timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY runtimeRunSec=21.149 referenceSec=5.504 mapUpdateSec=8.139 fineSec=3.086 coarseSec=1.966
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY integrateFusionSec=1.749 integrateFusionCollectSec=0.200 integrateFusionParallelSec=1.546 raycastCallSec=1.349 raycastReferenceMapSec=1.230 raycastSnapshotSec=0.701
```

Decision: rejected and reverted. RT stayed clean, but runtime did not improve against the Candidate 41c same-row control (`21.059s`) and the targeted integration buckets remained effectively unchanged. This confirms that removing one repeated local-coordinate calculation is below the measurable bottleneck floor in the current CPU octree path.

Next direction:

- Do not spend more iterations on single-expression math reuse inside `FusionTsdf` unless paired with broader layout/residency work.
- The remaining cost is still real TSDF/raycast work: `referenceSec` around `5.5s`, `mapUpdateSec` around `8.1s`, especially `raycastCallSec`, `raycastReferenceMapSec`, `raycastSnapshotSec`, `integrateGuideUpdateSec`, and the actual fusion parallel loop.
- Candidate 47 should be either a deterministic equivalence harness for risky speed changes, or a larger resident/reference architecture step. More tiny CPU math edits are not expected to reach `<=0.8x legacy`.

## Candidate 47: Parallel point-map reference-quality reduce

Implementation attempted and removed from the active code path:

- Reworked `PointCloudSurfaceMap::buildReference()` so TSDF raycast reference-quality sampling used a TBB `parallel_reduce`.
- Kept the same sampling stride, same per-sample `hasNeighborWithin()` geometry test, same `3.0mm` neighbor threshold, same reference-source selection, same TSDF raycast cadence, and same point-map quality/adoption semantics.
- Also pre-resolved the validity tensor layout and accumulated nearest-query counters once per reference build, instead of updating mutable stats inside every sampled query.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate47-parallel-pointmap-quality-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `20.397s` | `22.483s` | `0.907x` | `299/1` | `264/36` | FAIL: `295->296 sourceIndex=496`, `2.067mm / 3.019deg` |

Key timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY runtimeRunSec=20.397 referenceSec=4.881 mapUpdateSec=7.991 fineSec=3.059 coarseSec=2.065
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY raycastReferenceMapSec=0.694 raycastCallSec=1.328 raycastSnapshotSec=0.714 integrateFusionSec=1.745
```

Decision: rejected as a default candidate despite real speed movement. The focused row improved the quality bucket (`raycastReferenceMapSec` roughly `1.2s -> 0.7s`) and reached about `0.91x legacy`, but the strict adjacent RT gate failed near the tail. Since prior raycast/search scheduling edits also failed near end-of-segment adjacent RT, do not keep a parallel point-map quality path without a deterministic equivalence harness.

Next direction:

- Keep the useful sub-idea only in a stricter form: pre-resolve validity layout and batch nearest-query stat updates while preserving the original serial sample order.
- Candidate 48 should test that serial-equivalent cleanup separately. If it does not produce measurable speed without RT drift, revert it and stop spending time on point-map-quality bookkeeping.

## Candidate 48: Serial point-map quality cleanup

Implementation attempted and reverted:

- Kept the original serial sample order in `PointCloudSurfaceMap::buildReference()`.
- Pre-resolved the validity tensor layout once and batched nearest-query counters at the end of the reference-quality pass.
- Preserved the same sampling stride, same neighbor traversal order, same early-hit behavior, same reference-source selection, same TSDF raycast cadence, and same point-map quality semantics.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate48-serial-pointmap-quality-cleanup-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.213s` | `22.490s` | `0.943x` | `299/1` | `268/32` | FAIL: `197->198 sourceIndex=398`, `2.259mm / 1.522deg` |

Key timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY runtimeRunSec=21.213 referenceSec=5.439 mapUpdateSec=8.019 fineSec=2.988 coarseSec=2.321
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY raycastReferenceMapSec=1.179 raycastCallSec=1.343 raycastSnapshotSec=0.701 integrateFusionSec=1.749
```

Decision: rejected and reverted. The serial cleanup did not materially reduce `raycastReferenceMapSec` versus Candidate 41c controls and still failed the strict adjacent RT gate on the focused row. This closes the point-map-quality bookkeeping path for now; improvements here require a deterministic equivalence harness before any scheduling/search/stats rewrite is acceptable.

Next direction:

- Stop iterating on point-map quality bookkeeping, search order, and stats aggregation.
- Remaining viable path to `<=0.8x legacy` is larger structural work: resident TSDF/raycast or a deterministic raycast/reference equivalence harness that can safely unlock scheduler changes.

## Candidate 49: Legacy adapter `PointImage` build cache

Implementation attempted and reverted:

- Added a single-entry `PointImage` build cache inside `LegacyOctreeTsdfBackend`.
- Cache key included the `SurfaceFrame` pointer, frame id, positions/normals/validity/colors/labels tensor pointers, camera parameters, sampling options, depth-filter options, and view offset.
- Rewired legacy-adapter-private `buildPointImage()` call sites through the cache and logged cache hit/miss counts in the existing TSDF timing summaries.
- Scope was intentionally limited to the legacy adapter boundary: no reference source, TSDF raycast quality, cadence, guide policy, thresholds, or V3 core data types changed.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate49-pointimage-cache-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `22.329s` | `23.265s` harness / `23.391s` elapsed | `0.969x` harness | `299/1` | `263/37` | PASS: adjacent max `0.827mm / 1.104deg` |

Key timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY runtimeRunSec=22.329 referenceSec=5.702 mapUpdateSec=8.681 fineSec=2.957 coarseSec=2.536
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY pointImageBuildCacheHits=1 pointImageBuildCacheMisses=584 integratePointImageBuildSec=0.924 raycastTemplateBuildSec=0.855
TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING pointImageBuildCacheHits=1 pointImageBuildCacheMisses=144
```

Decision: rejected and reverted. RT stayed clean, but runtime regressed versus the Candidate 41c same-row control (`21.059s`) and the cache hit rate was effectively zero (`1` hit in `584` tracking-reference TSDF build attempts). The adapter sees mostly distinct retained/input frame objects at the build sites, so a one-entry exact cache does not attack the measured cost.

Next direction:

- Do not repeat exact `PointImage` conversion caching unless the ownership model changes enough to provide stable reused frame objects.
- Stop micro-optimizing sub-second conversion/copy paths without evidence of high reuse.
- The remaining credible paths are still larger structural work: device-resident TSDF/raycast, final-fusion decoupling that preserves reference semantics, or a deterministic equivalence harness to safely unlock reference/raycast scheduling changes.

## Candidate 50: Pending raycast guide view

Implementation attempted and reverted:

- Changed pending raycast-guide storage from an owned copied `PointImage` to a pointer view of the native raycast reference frame.
- Kept reference source, cadence, thresholds, and V3 core data types unchanged; the intended target was only avoiding one pending-guide copy before commit.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate50-pending-guide-view-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | --- |
| `20.988s` | `22.472s` | `0.934x` | `299/1` | FAIL: adjacent max `1.126mm / 4.317deg`, first hit `295->296 sourceIndex=496` |

Decision: rejected and reverted. The copy/lifetime shortcut produced a strict adjacent rotation failure on the focused row. Do not repeat pointer-view pending-guide ownership unless there is a boundary equivalence proof for the consumed guide frame.

## Candidate 51: Native history guide direct reuse

Implementation attempted and reverted:

- In `updateRaycastGuideFromAcceptedReference()`, reused the native raycast `LegacyPointImage` directly as the next history guide when available.
- This skipped accepted-frame guide projection and produced the largest focused speed win, but it changed history-guide semantics rather than just reducing work.

Verification before focused and controls:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused `bareEquip04_upper 201_500` output root:

```text
dist\tracking-v3-efficiency-1p5-candidate51-native-history-guide-focused
```

Focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | --- |
| `20.028s` | `22.504s` | `0.890x` | `299/1` | PASS: adjacent max `0.752mm / 0.991deg` |

Four-row controls output root:

```text
dist\tracking-v3-efficiency-1p5-candidate51-native-history-guide-controls
```

Control result:

| Dataset | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | Adjacent RT result |
| --- | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `26.920s` | `22.968s` | `1.172x` | FAIL: `6->7 sourceIndex=207`, `2.739mm / 3.807deg` |
| `bareEquip02_lower` | `21.158s` | `22.674s` | `0.933x` | FAIL: `109->110 sourceIndex=310`, `3.017mm / 1.972deg` |
| `bareEquip03_upper` | `21.266s` | `22.621s` | `0.940x` | FAIL: `66->67 sourceIndex=267`, `2.450mm / 1.632deg` |
| `bareEquip04_upper` | `20.146s` | `22.466s` | `0.897x` | PASS: adjacent max `1.444mm / 1.007deg` |

Decision: rejected and reverted despite real speed. Directly reusing the native raycast frame as a history guide is a semantic shortcut; controls fail strict adjacent RT on three of four rows. Do not keep this as default.

## Candidate 52: Parallel guide projection

Implementation attempted and reverted in two variants:

- Candidate 52a parallelized projection and target writes with atomic winners; this changed target conflict resolution and did not produce a meaningful focused speed gain.
- Candidate 52b changed to a stricter two-stage path: parallel projection-only into `projectedTargetBySource`, followed by serial source-order first-hit writes intended to preserve the original write order.

Candidate 52a focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate52-parallel-guide-projection-focused
```

Candidate 52a focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | --- |
| `21.367s` | `22.508s` | `0.949x` | `298/2` | PASS: adjacent max `1.012mm / 0.809deg` |

Candidate 52b focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate52b-two-stage-guide-projection-focused
```

Candidate 52b focused result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | --- |
| `20.724s` | `22.582s` | `0.918x` | `299/1` | PASS: adjacent max `0.871mm / 1.301deg` |

Candidate 52b four-row controls output root:

```text
dist\tracking-v3-efficiency-1p5-candidate52b-two-stage-guide-projection-controls
```

Control result:

| Dataset | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | Adjacent RT result |
| --- | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `25.590s` | `22.817s` | `1.122x` | FAIL: adjacent max `13.242mm / 10.626deg` |
| `bareEquip02_lower` | `22.097s` | `22.558s` | `0.980x` | PASS: adjacent max `0.633mm / 0.589deg` |
| `bareEquip03_upper` | `21.620s` | `22.589s` | `0.957x` | PASS: adjacent max `1.424mm / 1.045deg` |
| `bareEquip04_upper` | `21.049s` | `22.459s` | `0.937x` | FAIL: adjacent max `30.625mm / 17.612deg` |

Decision: rejected and reverted. Candidate 52b looked promising on the focused row, but controls exposed large adjacent branch splits on `bareEquip01_upper` and `bareEquip04_upper`. Guide projection scheduling remains too sensitive for default speed work without a deterministic equivalence harness.

Verification after reverting Candidate 52b:

```text
rg pendingRaycastReferenceGuideFrameView/native-history/std::atomic/parallel_for/projectedTargetBySource in LegacyOctreeTsdfBackend.cpp: no residue matches
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Next direction:

- Stop spending iterations on guide projection ownership/scheduling. Candidate 50, 51, 52a, and 52b all either failed RT or did not produce stable speed.
- Keep the current useful speed floor around Candidate 41c/native ordered-reference access, but the route to `<=0.8x legacy` needs larger structural work.
- Candidate 53 should avoid `PointImage`/`RangeImage` in V3 core and avoid threshold tuning. Prefer attacking repeated CPU reference work that can be proven semantically identical, or adding an equivalence harness before any reference/raycast scheduling change is allowed.

## Candidate 54: Raycast/reference equivalence contract gate

Implementation added and kept:

- Added a focused `TrackingV3ContractTest` helper that compares two independent `LegacyOctreeTsdfBackend::buildReference()` runs on the same synthetic TSDF/raycast setup.
- The gate checks status, backend/source, quality `validCount/sourceValidCount/overlap`, native reference kind, ordered-reference pose validity, backend raycast counters, guide source/count, and native `LegacyPointImage` valid-count plus coordinate/normal sums.
- This is deliberately a test-only harness. It does not change runtime behavior, config, thresholds, guide ownership, point-map traversal, raycast scheduling, or V3 core data types.

Verification:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Decision: keep. This is not a speed win, but it is now the required local equivalence gate before trying additional raycast/reference scheduler, cache, CUDA-output, or guide-boundary optimizations. The latest current-code focused rerun remains:

| Dataset | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip04_upper 201_500` | `21.135s` | `22.504s` | `0.939x` | `299/1` | FAIL: `295->296 sourceIndex=496`, `6.314mm / 4.003deg` |

Current hotspot evidence from that rerun:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY referenceSec=5.493 mapUpdateSec=8.122 coarseSec=2.077 fineSec=3.009
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.516 integrateTrackingReferenceMapSec=4.079 integrateFinalFusionMapSec=0.180
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY integrateFusionSec=1.778 raycastCallSec=1.343 raycastSnapshotSec=0.697 raycastReferenceMapSec=1.203 integrateGuideUpdateSec=1.152
```

Next direction:

- Do not repeat shallow cache/scheduler/guide projection changes without passing this contract gate first.
- Continue speed work against the actual remaining buckets: tracking-reference TSDF integration/raycast and reference-map quality, or implement real resident CUDA raycast/reference output with CPU fallback and this equivalence gate.

## Candidate 55: Raycast snapshot no-color copy

Implementation attempted and reverted:

- Changed `LegacyOctreeTsdfBackend::snapshotFromRaycastFrame()` so the internal raycast-reference `PointCloudSurfaceMapSnapshot` could skip copying colors.
- Applied it only to the TSDF raycast reference-map path. Reference source, raycast cadence, guide/history ownership, quality thresholds, point-map traversal, native `LegacyPointImage` publication, and V3 core data types were unchanged.
- Rationale: the raycast-reference map is used for quality/correspondence and not for colored mesh output, so color copy looked like a low-risk sub-bucket cut.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate55-raycast-snapshot-no-colors-focused
```

Focused result:

| Dataset | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip04_upper 201_500` | `21.360s` | `22.549s` | `0.947x` | `299/1` | PASS: adjacent max `1.232mm / 0.866deg` |

Timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY referenceSec=5.426 mapUpdateSec=7.955 coarseSec=2.463 fineSec=3.060
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.452 integrateTrackingReferenceMapSec=4.046
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY raycastSnapshotSec=0.699 raycastReferenceMapSec=1.192 integrateFusionSec=1.748
```

Decision: rejected and reverted. The focused RT result was clean, but runtime regressed versus the current same-row baseline (`21.135s`) and the targeted snapshot/reference-map buckets barely moved. Do not continue with color-copy removal in the raycast-reference snapshot path; it is below the measurable bottleneck floor.

Next direction:

- Keep Candidate 54 as the equivalence gate.
- Stop local snapshot/color bookkeeping edits. The remaining viable speed path is still structural: real resident CUDA tracking-reference raycast/reference output or another change that materially reduces TSDF integration/raycast work without altering guide/history semantics.

## Candidate 56: Guide projection count/move cleanup

Implementation attempted and reverted:

- Changed `projectGuideFrameFromSource()` to return a projected-count-derived value instead of rescanning the finished `PointImage` with `count_vaildNum()`.
- Changed `updateRaycastGuideFromAcceptedReference()` to move the temporary projected guide into `lastRaycastReferenceGuideFrame`.
- Intended scope was small: no raycast cadence change, no reference-source selection change, no quality-threshold change, no point-map traversal change, and no `PointImage` / `RangeImage` promotion into V3 core.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate56-guide-count-move-focused
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | --- |
| `20.778s` | `22.524s` | `0.923x` | `299/1` | PASS: adjacent max `1.452mm / 1.034deg` |

Four-row controls output root:

```text
dist\tracking-v3-efficiency-1p5-candidate56-guide-count-move-controls
```

Control result:

| Dataset | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper` | `26.910s` | `22.880s` | `1.176x` | `295/5` | PASS: adjacent max `1.583mm / 1.338deg` |
| `bareEquip02_lower` | `22.644s` | `22.635s` | `1.000x` | `299/1` | PASS: adjacent max `1.070mm / 0.987deg` |
| `bareEquip03_upper` | `21.408s` | `22.555s` | `0.949x` | `300/0` | FAIL: first adjacent hit `40->41 sourceIndex=241`, `3.249mm / 2.858deg`; max `4.169mm / 3.105deg` |
| `bareEquip04_upper` | `21.277s` | `22.516s` | `0.945x` | `299/1` | PASS: adjacent max `1.437mm / 0.857deg` |

Decision: rejected and reverted. The focused row looked faster and clean, but controls showed an adjacent RT branch split on `bareEquip03_upper`. This confirms that even seemingly local guide projection bookkeeping can perturb the strict RT envelope. Do not repeat guide projection count/lifetime/move cleanup without a dedicated field-equivalence harness for projected guide output and downstream raycast/reference decisions.

Verification after reverting Candidate 56 exact edits:

```text
git diff --check: PASS
Candidate 56 diff removed; remaining `LegacyOctreeTsdfBackend.cpp` diff belongs to pre-existing accepted/in-progress dirty worktree changes.
```

Next direction:

- Stop guide projection micro-edits as a default speed path; Candidate 50, 51, 52a, 52b, and 56 now all show guide-boundary sensitivity or unstable controls.
- Keep Candidate 54 as the local raycast/reference equivalence gate.
- Continue with either a real resident CUDA raycast/reference output path or exact-equivalence CPU work reduction outside guide projection, point-map traversal, raycast scheduler, and snapshot/color bookkeeping.

## Candidate 57: Reuse build-time valid-count for final integration count

Implementation attempted and reverted:

- Added a `coordinateValidPointCount` field to `BuildPointImageResult`.
- Used the build-time valid coordinate count as `finalPointCount` when frame consistency filtering did not remove points, avoiding a second `PointImage::count_vaildNum()` scan in integration and deferred-fusion preparation.
- Scope intentionally avoided guide projection, raycast scheduler/order, reference-source selection, quality thresholds, point-map traversal, and V3 core data types.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate57-final-count-reuse-focused
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | --- |
| `21.244s` | `22.602s` | `0.940x` | `299/1` | FAIL: first adjacent hit `197->198 sourceIndex=398`, `2.002mm / 1.100deg` |

Timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY referenceSec=5.411 mapUpdateSec=7.964 coarseSec=2.433 fineSec=2.993
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.434 integrateTrackingReferenceMapSec=3.999
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY integratePointImageBuildSec=0.703 integrateFusionSec=1.759 raycastCallSec=1.330 raycastSnapshotSec=0.702 raycastReferenceMapSec=1.204 integrateGuideUpdateSec=1.150
```

Decision: rejected and reverted without controls. It did not beat the current useful focused floor (`21.135s` runtimeRunSec) and it crossed the strict adjacent `2mm` translation gate on the focused row. Even count-only integration bookkeeping is not worth keeping without a stronger equivalence contract because the speed movement is within noise and the RT gate failed.

Verification after reverting Candidate 57 exact edits:

```text
git diff --check: PASS
rg coordinateValidPointCount src\TrackingV3\Map\LegacyOctreeTsdfBackend.cpp: no matches
```

Next direction:

- Stop final-count bookkeeping micro-edits; measured effect is below the useful floor and not stable enough for the strict gate.
- Remaining speed work should avoid guide projection, point-map traversal, raycast scheduler/order, snapshot/color, and final-count reuse.
- The credible next path is structural: resident CUDA ordered/raycast reference output, or an exact-equivalence CPU reduction with a dedicated contract before runtime runs.

## Candidate 58: Ordered-reference valid-count carry-through

Implementation kept:

- Changed `buildOrderedReferencePixels()` to return an `OrderedReferencePixelBuffer` containing both the pixel vector and the valid pixel count observed during construction.
- Used the build-time `validCount` for `orderedReferenceIcpFixedValidCount`, removing the later full scan over `referencePixels`.
- Scope is intentionally narrow: no sampling, threshold, candidate ordering, pose selection, guide projection, raycast scheduling, point-map traversal, or reference-source semantics changed.
- This keeps `PointImage` usage inside the existing private legacy/native adapter boundary and does not put `PointImage` / `RangeImage` back into V3 core.

Verification:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate58-reference-valid-count-focused
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.199s` | `22.538s` | `0.941x` | `299/1` | `267/33` | PASS: adjacent max `1.405mm / 0.986deg` |

Timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY referenceSec=5.503 mapUpdateSec=8.082 coarseSec=2.182 fineSec=2.962
TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY alignOrderedReferenceIcpSec=2.685 alignLegacyProjectiveSec=0.081 alignLegacyIcpSec=0.174
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.530 integrateTrackingReferenceMapSec=4.104
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY integratePointImageBuildSec=0.692 integrateFusionSec=1.793 raycastCallSec=1.334 raycastSnapshotSec=0.710 raycastReferenceMapSec=1.213 integrateGuideUpdateSec=1.162
```

Decision: keep as a small strictly-equivalent cleanup, but do not treat it as a material speed win. It passes the focused RT gate and remains below `1.5x` legacy, but it is not close to the preferred `0.8x` target and does not beat the best observed focused floor.

## Candidate 58b: Ordered-reference fallback center-pixel skip

Implementation attempted and reverted:

- After direct center-pixel and bilinear correspondence attempts failed, skipped `(dx=0, dy=0)` inside the radius search fallback.
- The intended equivalence argument was that the same direct center pixel had already failed before entering the fallback loop.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate58b-reference-valid-count-center-skip-focused
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.569s` | `22.500s` | `0.959x` | `299/1` | `261/39` | PASS: adjacent max `1.345mm / 0.841deg` |

Timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY referenceSec=5.586 mapUpdateSec=8.140 coarseSec=2.330 fineSec=3.055
TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY alignOrderedReferenceIcpSec=2.699 alignFailed=22 alignOrderedReferenceIcpFailed=22
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.613 integrateTrackingReferenceMapSec=4.157
```

Decision: rejected and reverted. It passed adjacent RT on the focused row, but slowed runtime and increased fine-alignment failure counts. Do not repeat this candidate without a stronger correspondence-level equivalence test and evidence that the fallback loop is actually the bottleneck.

Next direction:

- Candidate 58 confirms that tiny ordered-ICP bookkeeping reductions are below the useful floor.
- Continue away from threshold/fast-accept/guide/scheduler micro-edits.
- The remaining credible speed path is still structural: reduce tracking-reference TSDF integration/raycast work or implement real resident CUDA ordered/raycast reference output with CPU fallback and equivalence gates.

## Candidate 59: Lazy native-reference pixels for ordered ICP

Implementation attempted and reverted:

- Replaced eager `OrderedReferencePixel` buffer construction for native legacy `PointImage` references with a lazy pixel accessor.
- Intended to avoid copying and normalizing the full native raycast frame before ordered-reference ICP, while keeping `PointImage` usage inside the private legacy/native adapter boundary.
- No threshold, sampling, raycast cadence, guide projection, or reference-source selection changed.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate59-lazy-native-reference-pixels-focused
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `21.654s` | `22.620s` | `0.957x` | `299/1` | `263/37` | PASS: adjacent max `1.603mm / 0.947deg` |

Timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY referenceSec=5.462 mapUpdateSec=8.046 coarseSec=2.584 fineSec=3.129
TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY alignOrderedReferenceIcpSec=2.913 alignLegacyProjectiveSec=0.029 alignLegacyIcpSec=0.168
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.486 integrateTrackingReferenceMapSec=4.091
```

Decision: rejected and reverted. Although adjacent RT stayed within the strict gate, runtime regressed versus Candidate 58 and ordered-reference ICP got slower (`2.913s` vs `2.685s`). The lazy accessor saved the up-front full-frame copy but paid more in repeated per-correspondence native validity/normal reads. Do not repeat this route unless a cached native-row/span accessor is added with an equivalence test.

## Candidate 60: CUDA guided-raycast reference-output contract boundary

Implementation kept:

- Added an explicit default-off `CudaTsdfGuidedRaycastReferenceRequest` / `CudaTsdfGuidedRaycastReferenceResult` boundary on `CudaTsdfSurfaceState`.
- Added `supportsReferenceOutput()`, `supportsOrderedReferenceOutput()`, and `supportsRaycastReferenceOutput()` capability checks.
- Added `buildGuidedRaycastReference()` as a narrow callable seam that currently returns:
  - `DeviceUnavailable` when `trackingV3.cudaTsdfSurfaceState.enabled=false`,
  - `NotImplemented` when the resident CUDA state is enabled but does not yet provide ordered/raycast reference output.
- Added contract coverage that proves disabled and enabled-but-unimplemented CUDA reference output does not report `usedForTrackingReference=true`.
- Kept the default CPU tracking-reference path unchanged. No reference source, cadence, guide projection, point-map traversal, threshold, or `PointImage` / `RangeImage` ownership boundary changed.

Verification:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Decision: keep as CUDA infrastructure, not as a speed win. This candidate deliberately does not route runtime tracking through CUDA reference output yet, so it does not move `runtimeRunSec` or count toward the `<=0.8x legacy` target. Its value is that the next implementation now has a contract-protected boundary for real resident guided raycast output instead of another same-index/latest-frame shortcut or host-roundtrip CUDA prepass.

Next direction:

- Implement actual resident guided raycast output behind this boundary.
- Preserve CPU fallback/default-off behavior until the CUDA output can prove equivalent enough to avoid fine/reloc recovery growth.
- The first useful runtime benchmark should only happen once CUDA returns ordered/raycast reference arrays from resident state; otherwise it will only add work to the current CPU path.

## Candidate 61: Point-map validity layout reader

Implementation attempted and reverted:

- Changed `PointCloudSurfaceMap` to parse the UInt8 validity tensor layout once per `integrate()` / `buildReference()` call instead of inside every sampled `validityAt()` check.
- Intended scope was exact-equivalence bookkeeping only:
  - no point order change,
  - no sampling stride change,
  - no threshold change,
  - no point-map search traversal change,
  - no reference-source or guide cadence change.

Verification before focused run:

```text
git diff --check: PASS
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Focused output root:

```text
dist\tracking-v3-efficiency-1p5-candidate61-pointmap-validity-reader-focused
```

Focused `bareEquip04_upper 201_500` result:

| V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing | Adjacent RT result |
| ---: | ---: | ---: | ---: | ---: | --- |
| `20.079s` | `22.509s` | `0.892x` | `299/1` | `266/34` | FAIL: `296->297 sourceIndex=497`, `6.206mm / 4.576deg` |

Timing evidence:

```text
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY referenceSec=5.380 mapUpdateSec=6.945 coarseSec=2.315 fineSec=2.984
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.409 integrateTrackingReferenceMapSec=4.031 integrateReferenceMapSec=0.701
TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY raycastReferenceMapSec=1.208 integrateFusionSec=1.765 raycastCallSec=1.327
```

Decision: rejected and reverted. The focused runtime was the best seen in this row and below legacy, but the adjacent RT gate failed clearly near the tail. Because the current target rejects runtime wins with obvious RT divergence, this candidate cannot be promoted. Do not retry point-map validity/layout micro-edits unless a deterministic map-reference equivalence harness proves byte/field-equivalent results before runtime runs.

Next direction:

- Stop point-map validity/layout bookkeeping as a default speed path.
- Continue with the structural CUDA path: resident guided raycast reference output behind Candidate 60's boundary, or another exact-equivalence candidate that directly reduces tracking-reference TSDF integration/raycast without changing point-map search, guide projection, or reference cadence.

## Execution guardrail: do not disguise resident-buffer readback as CUDA reference output

Correction recorded after the Candidate 60/61 continuation:

- A short-lived local patch attempted to make `CudaTsdfSurfaceState::buildGuidedRaycastReference()` return host-side ordered vectors by reading back the resident latest-frame positions / normals / validity.
- That patch was immediately removed before validation. It is not a real speed candidate because it repeats the already rejected shallow host/device round-trip pattern.
- The attempted shape would only expose the latest resident frame buffers; it would not raycast the accumulated TSDF, would not preserve map-to-frame guided reference geometry, and would not reduce the measured CPU hot buckets (`integrateTrackingReferenceMapSec`, `refTsdfRaycastSec`, `raycastCallSec`, `raycastReferenceMapSec`).
- Do not set `referenceOutputSupported`, `orderedReferenceOutputSupported`, or `raycastReferenceOutputSupported` to true until CUDA can produce an actual guided raycast output from resident TSDF state, not just echo uploaded input buffers.
- Do not add host readback vectors to `CudaTsdfGuidedRaycastReferenceResult` as the next step. Limited readback is acceptable only after a device-resident raycast kernel exists and needs a parity/evidence surface for comparison.

Next CUDA boundary:

1. Keep Candidate 60's capability seam and default-off behavior.
2. Implement device-side guided raycast against the accumulated resident TSDF/counter state.
3. Produce ordered/raycast reference arrays from that device raycast, with CPU fallback still authoritative.
4. Add an equivalence/quality gate before routing runtime tracking to CUDA output.
5. Only then run focused `bareEquip04_upper 201_500`; do not benchmark shallow readback or latest-frame echo paths.

## Phase 2m extra sample: primary-coarse arbiter on one additional 12-row segment

Purpose: answer whether the rejected-but-promising Phase 2m primary-coarse arbiter can approach the `<=1.5x` runtime target beyond the original `201_500` control rows, without changing algorithm code or default `SlamSample/algPara.json`.

Setup:

- Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.primary-coarse-arbiter-after-ordered-sampling.json`
- Config flags confirmed:
  - `trackingV3.pipeline.deferPrimaryCoarseAlignment=false`
  - `trackingV3.pipeline.enablePrimaryCoarseArbiter=true`
- Extra sample selected from the 12-row matrix: `bareEquip03_upper 301_600`
- Output root: `dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip03-upper-301-600`
- No code change was made for this run; the CUDA/readback detour was already removed.

Build / test:

```text
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample: PASS
dist\bin\Release\TrackingV3ContractTest.exe: PASS
```

Runtime result:

| Dataset / range | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing |
| --- | ---: | ---: | ---: | ---: | ---: |
| `bareEquip03_upper 301_600` | `28.711s` | `23.400s` | `1.227x` | `300/0` | `269/31` |

Arbiter / timing evidence:

```text
TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY enabled=true considered=299 bypassed=142 bypassAccepted=141 largeStepRejected=150 lowReferenceRejected=7
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY totalSec=28.495 referenceSec=6.274 coarseSec=2.593 fineSec=3.139 mapUpdateSec=14.023
TRACKING_V3_COARSE_ALIGNER_SUMMARY attempts=161 totalSec=2.593 particleTrackSec=2.048 buildPointImageSec=0.423
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=6.271 integrateTrackingReferenceMapSec=4.688 integrateFinalFusionMapSec=5.929
```

RT result:

| Gate | Result |
| --- | --- |
| Common valid frames | `269` |
| Direct RT mean / p95 / max | `0.394mm / 0.722mm / 4.380mm`, `0.203deg / 0.483deg / 9.743deg` |
| Adjacent RT mean / p95 / max | `0.209mm / 0.547mm / 5.057mm`, `0.125deg / 0.416deg / 9.993deg` |
| First adjacent hit | `296->297 @sourceIndex 597`, `5.057mm / 9.993deg` |

Decision:

- Speed signal is strong: this extra 12-row sample is well inside the `<=1.5x` initial target at `1.227x`.
- Quality gate still fails: the tail adjacent split at `sourceIndex=597` is too large to promote Phase 2m globally.
- This reinforces the previous conclusion rather than replacing it: `enablePrimaryCoarseArbiter=true` is the clearest near-target speed shape, but it needs a branch-risk/lifecycle correction near tail windows before default promotion.
- Do not continue by stacking cooldowns/probes/thresholds. The next useful analysis should isolate why the arbiter bypass sequence around `296->297` underestimates the legacy tail step (`legacyStep=8.019mm`, V3 step `3.369mm`) while the preceding p95 remains clean.

## Phase 2m extra sample 2: primary-coarse arbiter on `bareEquip04_upper 000_300`

Purpose: test another non-`201_500` row from the 12-row matrix with the same Phase 2m config, again without changing algorithm code or default `SlamSample/algPara.json`.

Setup:

- Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.primary-coarse-arbiter-after-ordered-sampling.json`
- Config flags confirmed:
  - `trackingV3.pipeline.deferPrimaryCoarseAlignment=false`
  - `trackingV3.pipeline.enablePrimaryCoarseArbiter=true`
- Extra sample selected from the 12-row matrix: `bareEquip04_upper 000_300`
- Output root: `dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip04-upper-000-300`

Runtime result:

| Dataset / range | V3 runtimeRunSec | Legacy runtimeRunSec | Ratio | V3 valid/missing | Legacy valid/missing |
| --- | ---: | ---: | ---: | ---: | ---: |
| `bareEquip04_upper 000_300` | `28.399s` | `23.030s` | `1.233x` | `301/0` | `269/32` |

Arbiter / timing evidence:

```text
TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY enabled=true considered=295 bypassed=191 bypassAccepted=187 largeStepRejected=104 lowReferenceRejected=0
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY totalSec=28.185 referenceSec=6.000 coarseSec=2.176 fineSec=4.302 mapUpdateSec=13.185
TRACKING_V3_COARSE_ALIGNER_SUMMARY attempts=123 totalSec=2.175 particleTrackSec=1.816 buildPointImageSec=0.277
TRACKING_V3_REFERENCE_SUMMARY refTsdfRaycastSec=5.991 integrateTrackingReferenceMapSec=4.354 integrateFinalFusionMapSec=5.656
```

RT result:

| Gate | Result |
| --- | --- |
| Common valid frames | `269` |
| Direct RT mean / p95 / max | `1.516mm / 2.738mm / 2.901mm`, `1.682deg / 1.837deg / 2.302deg` |
| Adjacent RT mean / p95 / max | `0.173mm / 0.478mm / 1.006mm`, `0.074deg / 0.298deg / 1.668deg` |
| First adjacent hit | none |

Decision:

- This row is the cleanest Phase 2m extra sample so far: runtime is inside the `<=1.5x` target at `1.233x`, V3 has no missing poses, and adjacent RT passes the `2mm / 2deg` gate.
- Direct RT is biased versus legacy (`direct mean=1.516mm / 1.682deg`, p95 translation `2.738mm`), but it remains below the direct `5mm / 5deg` outlier threshold and the adjacent signal shows no fresh branch split.
- Combined with the first extra sample, Phase 2m should be treated as a real near-target speed mechanism rather than discarded. The unresolved blocker is not general instability; it is specific branch/tail windows such as `bareEquip03_upper 301_600 @sourceIndex=597` and earlier `bareEquip03_upper 201_500`.

## Current default choice: temporarily keep Phase 2m primary-coarse arbiter

Decision:

- Temporarily keep `trackingV3.pipeline.enablePrimaryCoarseArbiter=true` in `SlamSample/algPara.json`.
- This is not a claim that Phase 2m is fully accepted. It is the current best choice from imperfect candidates because it repeatedly reaches the `<=1.5x` speed band and preserves full V3 pose coverage on the newly sampled rows.
- Known risk remains: selected rows still show branch/tail adjacent RT failures, especially `bareEquip03_upper 301_600 @sourceIndex=597` and earlier `bareEquip03_upper 201_500`.
- Next work should diagnose those failing windows directly. Do not stack generic cooldowns, probes, threshold tweaks, or dataset-specific exceptions.
