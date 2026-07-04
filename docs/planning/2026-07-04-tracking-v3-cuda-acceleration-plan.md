# Tracking V3 CUDA Acceleration Plan

Date: 2026-07-04

## Scope

This note answers whether CUDA can be used to move Tracking V3 closer to about
`1.5x` legacy runtime, based on the repo-local `SlamSample` evidence already
collected for the Tracking V3 efficiency work.

Constraints:

- Use only `D:\code\slam-refactor` and built-in `SlamSample` evidence.
- Do not use downstream projects.
- Do not tune thresholds by trial-and-error.
- Do not put `PointImage` / `RangeImage` into V3 core, pipeline state,
  metrics, optimizer-facing APIs, or CUDA-facing public V3 data contracts.
- Keep CPU fallback deterministic and comparable with the current V3 path.

## Short Answer

CUDA can help, but not as a replacement for the failed small-switch attempts.

The evidence says the remaining time is concentrated in data-parallel
surface/reference work, while the rejected focused wins failed because they
removed useful legacy-particle correction behavior. CUDA can reduce the
`reference + mapUpdate` floor if it is introduced behind a proper V3 backend
and data-residency boundary. CUDA will not make unsafe primary-coarse bypasses
safe, and it will not fix ReLOC/recovery explosions caused by branch-state
changes.

Therefore:

- CUDA is feasible for structural speedup.
- The first CUDA target should be reference/raycast/surface-state compute, not
  policy arbitration.
- The acceptance gate must remain V3-vs-legacy `SlamSample` timing plus RT
  evidence, not a GPU microbenchmark alone.

## Failure Summary From The Recent Efficiency Loop

The repeated failures were caused by attacking visible counters without
removing the underlying lifecycle work.

### 1. Local skips moved cost instead of deleting work

Recent focused evidence after deferred final-volume work still had:

```text
V3 total=43.768s, legacy=23.810s, ratio=1.839x
referenceSec=11.060
coarseSec=7.969
mapUpdateSec=13.892
fineSec=2.719
relocSec=3.128
integrateTrackingReferenceMapSec=8.083
integrateFinalFusionMapSec=5.285
integrateFusionGuideUpdateSec=2.314
```

This means the expensive area is a coupled lifecycle:

- tracking-reference TSDF integration,
- TSDF raycast/reference build,
- final-fusion integration,
- guide/history refresh,
- primary coarse when the pipeline needs a strong initializer.

Small suppression or async switches reduced one field and moved cost into
another field, or into later recovery.

### 2. Primary coarse cuts proved runtime upside but failed equivalence

The focused row became fast when primary legacy-particle work was cut:

```text
old arbiter + final-guide suppression:
V3=32.013s, legacy=23.371s, ratio=1.370x
coarseCalls=121
coarseSec=2.781
integrateFusionGuideUpdateSec=0.000
```

Controls rejected that path:

```text
bareEquip01_upper: V3 valid=148/300, total=252.294s, relocSec=152.954
bareEquip02_lower: adjacent hit 185->186 @sourceIndex=386, 9.695036mm / 6.477433deg
bareEquip03_upper: adjacent hit 66->67 @sourceIndex=267, 2.167094mm / 1.275533deg
```

The conclusion is strict: legacy particle primary coarse is not only redundant
overhead. In specific windows it supplies a real basin correction before fine
alignment. CUDA cannot repair a policy that bypasses this correction
incorrectly.

### 3. Native primary initializer and guide suppression were useful but not enough

Default-off native primary initializer:

```text
V3=37.305s, legacy=23.336s, ratio=1.599x
referenceSec=10.549
coarseSec=3.111
mapUpdateSec=13.011
fineSec=2.711
relocSec=3.043
considered=298, bypassed=180, largeUpdateRejected=111, bypassAccepted=179
```

Default-off final-fusion guide suppression:

```text
V3=36.800s, legacy=23.305s, ratio=1.579x
integrateFusionGuideUpdateSec=0.000
guideRefreshSuppressedAfterTrackingReferenceReady=119
```

Both are real structural cuts, but they stop above the target as standalone
changes. Combining them made focused runtime excellent but controls failed,
again showing that lifecycle speed and branch correctness are coupled.

### 4. Async final fusion did not remove work

The async final-fusion candidate produced:

```text
V3=39.105s, legacy=23.399s, ratio=1.671x
asyncFusionQueued=157
asyncFusionIntegrated=157
integrateFusionGuideUpdateSec=1.941
adjacent hit 295->296 @sourceIndex=496, 1.937503mm / 4.438518deg
```

Scheduling alone did not reduce enough wall time and introduced RT risk. The
next speed path needs to remove or accelerate actual compute on the safe
surface/reference path, not only overlap queues.

## Current CUDA Readiness In The Repo

The current codebase already has naming placeholders, but not a real CUDA
implementation:

- `CMakeLists.txt` declares `project(Slam LANGUAGES CXX)`, not CUDA.
- No `find_package(CUDAToolkit)` or `.cu` sources are currently wired.
- `src/TrackingV3/Backend/CudaBackend.*` only reports device availability and
  marks a frame as `DeviceAvailable`; it does not allocate, upload, launch
  kernels, or download results.
- `GpuResourceManager`, `GpuResourceTypes`, and `DeviceFrameCache` are small
  interface placeholders.
- `SlamSample/algPara.json` still has legacy `trackParams.use_cuda=false`, but
  this flag is not sufficient to select a real Tracking V3 CUDA backend.

This is useful: the repo already expects backend/residency concepts, but the
real implementation should be a staged backend, not a direct CUDA patch inside
the pipeline.

## Where The Time Really Is

The runtime fields point to four CUDA-relevant compute pools:

| Pool | Evidence | CUDA fit | Notes |
| --- | ---: | --- | --- |
| TSDF raycast reference | `referenceSec ~= 9.5s..11.1s` | High | Per-pixel ray marching and normal/depth output are data-parallel. |
| Tracking-reference TSDF integration | `integrateTrackingReferenceMapSec ~= 8s` in focused evidence | Medium/High | Per-point/per-voxel updates are parallel, but current octree layout is pointer-heavy. |
| Final-fusion integration | `integrateFinalFusionMapSec ~= 5s` in focused evidence | Medium | Useful only if final mesh path keeps CPU fallback and deferred flush semantics. |
| Ordered/projective correspondence | part of reference/fine/coarse support | High | Per-pixel/per-point correspondence, reductions, residuals, and quality metrics fit CUDA well. |

Bad first targets:

- ReLOC internals: frozen unless explicitly approved, and not the dominant safe
  path cost.
- Primary-coarse policy: the failures are semantic. GPU acceleration of the
  wrong bypass policy only makes the wrong branch faster.
- Final mesh extraction first: mesh output is important, but benchmark-style
  runs should not optimize export before hot tracking-reference work.
- Small guide-refresh-only kernels: the standalone suppression already removed
  about `2s`; remaining target needs deeper surface/reference acceleration.

## CUDA Architecture Proposal

### Principle

Add CUDA as an implementation backend for V3 surface/reference data, not as a
new product-level runtime path and not as a leak of legacy image types into V3.

The public V3 contracts should continue to talk in terms of:

- `SurfaceFrame`,
- `SurfaceMapIntegrationRequest`,
- `SurfaceMapReferenceRequest`,
- `SurfaceMapReferenceResult`,
- `ReferenceQuality`,
- backend/residency metadata.

Legacy `PointImage` / `RangeImage` may remain private inside legacy adapters
that call legacy APIs, but CUDA-facing V3 core should use V3-native surface
tensors and reference views.

### New Internal Boundaries

Introduce these boundaries in stages:

```text
ComputeBackend
  CpuBackend
  CudaBackend

DeviceFrameCache
  Cpu passthrough
  CUDA upload/cache implementation

SurfaceStateBackend
  CpuLegacyOctreeTsdfBackend
  CudaTsdfSurfaceStateBackend

ReferenceViewBackend
  CpuTsdfRaycastReferenceView
  CudaTsdfRaycastReferenceView

ProjectiveCorrespondenceBackend
  CpuOrderedProjectiveCorrespondence
  CudaOrderedProjectiveCorrespondence
```

The pipeline chooses a backend through JSON config, but each stage must be able
to fall back to CPU and log the fallback reason through existing summary logs.

### Data Residency Model

The critical performance rule is to avoid per-frame host/device round trips.
CUDA only helps if the frame, surface state, and reference view stay resident
across adjacent operations.

Proposed internal device objects:

```text
DeviceSurfaceFrame
  frameId
  sourceIndex
  width / height
  device positions xyz
  device normals xyz
  device validity
  device color/label optional

DeviceSurfaceState
  versionId
  voxel blocks or compact voxel arrays
  TSDF / weight / color / label channels
  dirty block list

DeviceReferenceView
  source surfaceStateVersionId
  camera pose
  width / height
  device reference positions xyz
  device reference normals xyz
  device validity
  quality counters

DeviceCorrespondenceSet
  matched indices
  residuals
  normals
  reduced quality metrics
```

The CPU-visible result remains `SurfaceMapReferenceResult`. For CPU consumers,
download only compact outputs needed by current code:

- quality counters,
- accepted/reference pose metadata,
- optional ordered reference frame when a CPU fine-aligner still needs it.

The long-term direction is to move ordered correspondence and residual
reductions onto CUDA as well, so the reference view does not have to be fully
downloaded each frame.

## Implementation Plan

### Phase 0: CUDA Build And Runtime Capability, No Behavior Change

Goal: make CUDA availability explicit without changing Tracking V3 behavior.

Actions:

1. Add an opt-in CMake flag:

   ```text
   SLAM_ENABLE_CUDA=ON/OFF
   ```

2. When enabled, change the project language set to include CUDA or enable CUDA
   language conditionally.
3. `find_package(CUDAToolkit REQUIRED)` only when the flag is on.
4. Add a small `src/TrackingV3/Backend/CudaRuntimeProbe.*` that reports:
   device count, selected device name, compute capability, total memory, and
   failure reason.
5. Keep `CudaBackend` defaulting to unavailable unless the runtime probe
   succeeds.
6. Add summary logging:

   ```text
   TRACKING_V3_CUDA_BACKEND_SUMMARY available=... device=... fallbackReason=...
   ```

Exit criteria:

- `SLAM_ENABLE_CUDA=OFF` builds exactly like today.
- `SLAM_ENABLE_CUDA=ON` builds only when CUDA toolkit is present.
- Existing `TrackingV3ContractTest` and `SlamSample` run unchanged on CPU.

### Phase 1: DeviceFrameCache And Surface Tensor Upload

Goal: establish data residency before writing heavy kernels.

Actions:

1. Implement a real `CudaDeviceFrameCache`.
2. Convert `SurfaceFrame` into `DeviceSurfaceFrame` with structure-of-arrays
   layout.
3. Cache by `frameId + sourceIndex + frame revision`.
4. Record upload bytes, upload seconds, cache hits, and evictions.
5. Keep CPU output unchanged.

Exit criteria:

- CUDA path can upload/cache frames without changing acceptance decisions.
- Logs show upload cost separately from compute cost.
- If upload cost dominates, stop and redesign residency before adding kernels.

### Phase 2: CUDA Ordered Projective Correspondence And Reductions

Goal: accelerate the safest high-parallelism stage before touching TSDF volume
ownership.

Actions:

1. Add `ProjectiveCorrespondenceBackend`.
2. Port ordered reference/current-frame matching to CUDA:
   per-pixel validity, normal angle, distance residual, correspondence count,
   overlap, and reduced residual metrics.
3. Return compact reductions first; keep CPU fallback for full ordered frame.
4. Use the backend from reference quality and fine/coarse support code only
   where the CPU and CUDA results can be compared directly.
5. Add debug parity mode that runs CPU and CUDA correspondence for a small
   sampled subset and logs max/mean difference.

Expected benefit:

- Reduces repeated ordered/projective quality and correspondence work.
- Builds the device-resident path needed by later raycast and ICP kernels.

Exit criteria:

- CPU and CUDA correspondence metrics match within a fixed numeric tolerance.
- Focused `201_500` runtime improves without changing RT acceptance.
- No `PointImage` / `RangeImage` enters V3 core contracts.

### Phase 3: CUDA TSDF Raycast Reference View

Goal: attack `referenceSec ~= 9.5s..11.1s` directly.

Actions:

1. Add `CudaTsdfRaycastReferenceView` behind `ReferenceViewBackend`.
2. Port per-pixel ray marching from the TSDF surface state to CUDA.
3. Preserve guide semantics:
   guide narrows the ray marching search window; it is not the final reference
   point set.
4. Emit `DeviceReferenceView` and compact `ReferenceQuality`.
5. If CPU aligners still need an ordered frame, download only the selected
   reference view after quality selection.
6. Log:

   ```text
   TRACKING_V3_CUDA_REFERENCE_SUMMARY
   raycastCalls=...
   raycastKernelSec=...
   raycastUploadSec=...
   raycastDownloadSec=...
   cpuFallbackCount=...
   paritySampleMaxMm=...
   ```

Expected benefit:

- The most credible CUDA win is reducing `referenceSec` by several seconds.
- This is safer than changing primary-coarse arbitration because it preserves
  the map-to-frame reference concept.

Exit criteria:

- Focused row remains adjacent-RT clean.
- Control rows do not introduce first adjacent hits.
- `referenceSec` falls materially after accounting for transfer time.

### Phase 4: CUDA Tracking-Reference TSDF Integration

Goal: reduce the safe `mapUpdate` floor, especially tracking-reference
integration.

Actions:

1. Add `CudaTsdfSurfaceStateBackend` as a V3 backend, not as direct mutation of
   legacy `FusionTsdf` internals.
2. Start with a compact voxel/block representation suitable for GPU updates.
3. Keep a versioned CPU mirror or explicit download path for final mesh and
   diagnostics.
4. Integrate accepted frames into the CUDA tracking-reference state.
5. Preserve `SurfaceMapUpdateResult` semantics and existing lifecycle counters.
6. Record dirty blocks and surface version ids.

Expected benefit:

- Attacks `integrateTrackingReferenceMapSec` and part of `mapUpdateSec`.
- Enables raycast to consume device-resident TSDF state without download/upload.

Exit criteria:

- CPU/CUDA TSDF reference parity passes on focused samples.
- `mapUpdateSec + referenceSec` together decrease, not merely shift between
  fields.
- Final mesh output remains available through CPU fallback or a controlled
  export path.

### Phase 5: CUDA Fine ICP / Small Linear Reductions

Goal: only after reference/state residency is stable, reduce remaining
fine-alignment math.

Actions:

1. Move residual/Jacobian accumulation for ordered point-to-plane ICP to CUDA.
2. Keep the small linear solve on CPU initially unless GPU solve is already
   available through a stable dependency.
3. Use existing `alignOrderedReferenceIcp*` counters to isolate benefit.

Expected benefit:

- Secondary. Current useful rows show `fineSec ~= 2.5s..2.7s`, so this cannot
  carry the whole `1.5x` push.

Exit criteria:

- No change in accepted/rejected decisions except within numeric tolerance.
- Fine timing improves without adding transfer overhead.

### Phase 6: Reassess Primary Initializer After GPU Reference Exists

Goal: revisit V3-native primary initializer only after the reference and
correspondence data are device-resident.

Actions:

1. Feed native initializer with CUDA correspondence/reduction evidence.
2. Keep legacy particle coarse as a fallback adapter.
3. Do not re-enable broad bypass policies that already failed controls.
4. Measure whether stronger native evidence reduces `largeUpdateRejected` and
   recovery churn without threshold sweeps.

Expected benefit:

- This is where CUDA can indirectly support primary-coarse reduction by making
  richer native evidence cheap.
- It still does not replace the need for control-row RT gates.

## Validation Plan

Build checks after any C++ change:

```powershell
git diff --check
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

Focused timing gate:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-cuda-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply
```

RT plot:

```powershell
python tools\plot_world_pose_rt_comparison.py --v3-csv dist\tracking-v3-efficiency-1p5-cuda-current\bareEquip04_upper\201_500\v3\TrackingV3WorldPoseDiagnostics.csv --legacy-csv dist\tracking-v3-efficiency-1p5-cuda-current\bareEquip04_upper\201_500\legacy\LegacyWorldPoseDiagnostics.csv --out-dir dist\tracking-v3-efficiency-1p5-cuda-current\bareEquip04_upper\201_500\analysis --label cuda_bareEquip04_upper_201_500 --top-n 30
```

Control gate after focused improvement:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-cuda-controls --datasets bareEquip01_upper,bareEquip02_lower,bareEquip03_upper,bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply
```

Acceptance rules:

- Focused row must improve total ratio toward or below `1.5x`.
- No adjacent relative RT threshold hit at `2mm / 2deg`.
- No new V3-only missing-pose block.
- Logs must show actual CUDA compute savings after upload/download cost.
- CPU fallback must produce comparable results and remain selectable.

## Expected Impact

CUDA is most likely to help by reducing:

- `referenceSec` through CUDA TSDF raycast/reference construction,
- part of `mapUpdateSec` through CUDA tracking-reference integration,
- projective correspondence/reduction overhead that currently supports
  reference, fine alignment, and future native initialization.

CUDA is unlikely to help if implemented as:

- a wrapper around the existing null `CudaBackend`,
- a per-frame upload/download path with CPU consumers after every kernel,
- a final-fusion-only accelerator,
- a faster execution path for already rejected primary-coarse bypass policies.

The credible target is to reduce the safe baseline's `reference + mapUpdate`
floor by several seconds while preserving the current control-row RT behavior.
If this lands, the previously useful but default-off lifecycle cuts can be
re-evaluated from a lower and safer runtime floor.

## Decision

Proceed with CUDA only as a staged backend/residency implementation.

Do not start by CUDA-izing legacy particle coarse or by adding another arbiter
threshold. The first real implementation milestone should be:

```text
SLAM_ENABLE_CUDA + CudaRuntimeProbe + CudaDeviceFrameCache
```

followed by:

```text
CUDA ordered projective correspondence/reductions
```

and then:

```text
CUDA TSDF raycast reference view
```

This order gives measurable speed evidence early, keeps CPU parity intact, and
avoids repeating the previous failure mode where focused runtime wins by
damaging control-row branch behavior.
