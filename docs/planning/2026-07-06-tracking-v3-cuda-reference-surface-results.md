# Tracking V3 CUDA Reference Surface Implementation Result

Date: 2026-07-06

## Scope

This note records the implementation and verification result for the
device-resident tracking-reference surface attempt requested for the repo-local
`SlamSample` efficiency chase.

The run stayed within:

```text
Repository: D:\code\slam-refactor
Executable: dist\bin\Release\SlamSample.exe
Build: dist\build\x64-cuda
Dataset: bareEquip04_upper
Range: 201_500
Benchmark root: dist\tracking-v3-efficiency-1p5-cuda-tracking-reference-surface-bench
```

No downstream project was used.

## Implemented Code

The implementation adds a default-off CUDA tracking-reference backend:

```text
src\TrackingV3\Backend\CudaTrackingReferenceSurfaceState.h
src\TrackingV3\Backend\CudaTrackingReferenceSurfaceState.cpp
src\TrackingV3\Backend\CudaTrackingReferenceSurfaceState.cu
src\TrackingV3\Map\CudaTrackingReferenceSurfaceMap.h
src\TrackingV3\Map\CudaTrackingReferenceSurfaceMap.cpp
```

It is wired through:

```text
CMakeLists.txt
SlamSample\SlamSample.cpp
src\TrackingV3\Map\TrackingFusionSurfaceMap.h
```

The runtime switch is:

```json
{
  "trackingV3": {
    "reference": {
      "enableCudaTrackingReferenceSurfaceMap": true,
      "cudaTrackingReferenceMaxPoints": 600000,
      "cudaTrackingReferenceMaxDistanceMm": 3.0
    }
  }
}
```

The switch is default-off. When enabled, it replaces only the dedicated
tracking-reference map. Final fusion remains on the existing CPU legacy octree.

The implementation deliberately does not introduce `PointImage` or `RangeImage`
into V3 core.

## Verification

Build and smoke checks passed:

```text
cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample
  PASS

dist\bin\Release\TrackingV3ContractTest.exe
  PASS

git diff --check
  PASS, with the pre-existing FusionTsdf.hpp CRLF warning
```

## Runtime Result

Focused same-row benchmark:

| Case | Harness total | Runtime run | Ratio vs legacy total | Valid / missing |
| --- | ---: | ---: | ---: | ---: |
| Legacy CPU | `23.903s` | `22.954s` | `1.000x` | `264 / 36` |
| V3 CUDA reference off | `40.722s` | `40.514s` | `1.703x` | `299 / 1` |
| V3 CUDA reference on | `160.356s` | `160.258s` | `6.709x` | `19 / 281` |

Conclusion:

```text
Preferred target <= 0.8x legacy: NOT met.
Minimum target <= 1.5x legacy: NOT met.
CUDA reference-on vs CUDA reference-off: regressed from 40.722s to 160.356s.
```

## Timing Evidence

The CUDA reference backend did reduce the two buckets it targeted:

```text
referenceSec: 10.201s -> 3.934s
mapUpdateSec: 17.173s -> 0.705s
```

But it broke tracking quality, which moved runtime into recovery and repeated
alignment work:

```text
CUDA on:
frames=300
referenceBuilds=442
coarseCalls=485
fineCalls=860
mapUpdates=19
totalSec=160.088
motionPriorSec=20.410
fineSec=58.766
relocSec=67.016

CUDA off:
frames=300
referenceBuilds=303
coarseCalls=304
fineCalls=326
mapUpdates=299
totalSec=40.301
motionPriorSec=0.587
fineSec=2.661
relocSec=0.372
mapUpdateSec=17.173
```

The failure is therefore not that CUDA kernels cannot reduce map/reference
cost. The failure is that this first reference surface backend does not preserve
the geometry semantics that legacy TSDF raycast provides. Once the ordered
reference becomes weak, V3 repeatedly rejects frames and spends most time in
fine alignment plus ReLOC.

## RT / Quality Result

RT comparison was generated at:

```text
dist\tracking-v3-efficiency-1p5-cuda-tracking-reference-surface-bench\toggle_on\bareEquip04_upper\201_500\analysis\cuda_tracking_reference_surface_vs_legacy_summary.md
```

Statistics over common valid frames:

```text
common_frames=16
direct_translation mean=0.463157mm p95=1.443274mm max=1.501175mm
direct_rotation mean=0.301553deg p95=0.847898deg max=1.025001deg
relative_translation mean=0.331848mm p95=1.292492mm max=2.032841mm
relative_rotation mean=0.213487deg p95=0.875020deg max=1.086620deg
```

The numeric RT on the 16 common frames is not the main failure; the main quality
failure is coverage:

```text
V3 CUDA reference on: 19 valid / 281 missing
Legacy: 264 valid / 36 missing
V3 CUDA reference off: 299 valid / 1 missing
```

This is a large instability regression and is not acceptable for replacement.

## Failure Cause

The current prototype stores the latest accepted ordered surface directly in
device memory and returns same-index ordered reference points. That is not
equivalent to the legacy TSDF raycast reference.

Legacy does three important things this prototype does not yet preserve:

1. It builds a map-to-frame TSDF surface by raycasting from the current view.
2. It uses guide projection/history to produce a view-consistent reference even
   when same-index frame points are not geometrically corresponding.
3. It keeps map continuity across accepted frames rather than replacing the
   reference with a sparse latest-frame surface.

The result is a reference with low overlap:

```text
CUDA on lastTsdfRaycastOverlap=0.106
CUDA off lastTsdfRaycastOverlap=1.000
```

Once overlap collapses, V3 stops updating the map after frame 241:

```text
CUDA on valid sourceIndices: 201..241 only
CUDA on missing sourceIndices: 217;219-233;235-240;242-500
```

## Decision

Do not promote `enableCudaTrackingReferenceSurfaceMap=true`.

Keep the code default-off as an implementation scaffold and evidence point. It
is useful because it proves the boundary and logging work, but it does not meet
runtime or quality acceptance.

## Next Optimization Direction

The next viable CUDA work should not return same-index latest-frame references.
It must preserve TSDF raycast semantics while keeping state resident on device.

Concrete next plan:

1. Add a real GPU voxel/block TSDF for the tracking-reference map:
   - hash or dense local block table,
   - TSDF weight,
   - normal/color accumulation if needed,
   - persistent device state across frames.
2. Implement guided raycast against that device TSDF:
   - use current guide/history pixels as ray seeds,
   - output ordered reference for the CPU aligner,
   - keep only the ordered reference readback until aligner residency moves.
3. Keep final fusion CPU legacy octree untouched:
   - tracking-reference map is latency-oriented,
   - final mesh path remains legacy until a later validated backend exists.
4. Add explicit CUDA reference surface diagnostics:
   - integrate attempts/success/failure,
   - reference attempts/success/failure,
   - device upload/kernel/readback timing,
   - overlap and valid-count stats.
5. Validate on the same `bareEquip04_upper 201_500` row before any broader run:
   - speed target: primary `<=1.5x legacy`, preferred `<=0.8x legacy`,
   - quality gate: no V3-only missing block and no adjacent relative `2mm / 2deg` hit.

Expected impact if implemented correctly:

```text
Target buckets:
  refTsdfRaycastSec ~= 10s
  integrateTrackingReferenceMapSec ~= 7.6s

Do not accept a run where these buckets shrink but fine/reloc explode.
The acceptance metric is total runtime plus valid-pose coverage, not isolated kernel time.
```


## Follow-up Iteration Record

The current result did not meet the requested `<=1.5x` minimum or `<=0.8x`
preferred target, and the CUDA reference-on path introduced a large pose coverage
regression. The next iteration has been split into two planning records:

```text
docs\planning\2026-07-06-tracking-v3-cuda-conclusion-report.md
docs\planning\2026-07-06-tracking-v3-cuda-next-iteration-plan.md
```

Do not commit this CUDA result set as an accepted optimization. Continue from a
real device-resident tracking-reference TSDF backend that preserves guided
raycast semantics.
