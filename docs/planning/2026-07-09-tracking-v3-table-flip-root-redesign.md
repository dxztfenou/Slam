# Tracking V3 Table-Flip Root Redesign Plan

Date: 2026-07-09

## Decision

The previous `1.2x..1.5x legacy` Phase 2m result must not be treated as an
algorithm-efficiency win. It was a useful structural speed signal, but the
ratio was inflated by legacy feed pacing in `SlamSample`. With legacy feed
sleep removed, the current V3 path is still roughly `2.5x..3.3x` legacy on the
measured rows and is not close to the preferred `0.8x` target.

The next implementation must stop trying to shave individual copies, branch
guards, or thresholds. This is a table-flip refactor: replace the current V3
tracking-reference lifecycle with a single explicit tracking map service and a
device/host-resident reference product. The goal is to remove duplicated
lifecycles, not polish them.

## Evidence

### Timing correction

Historical Phase 2m evidence:

```text
bareEquip04_upper 201_500 focused:
  V3 34.706s / legacy 23.475s = 1.478x

201_500 controls:
  bareEquip01_upper 41.738s / 23.687s = 1.762x
  bareEquip02_lower 36.597s / 23.640s = 1.548x
  bareEquip03_upper 38.111s / 23.479s = 1.623x
  bareEquip04_upper 34.943s / 23.487s = 1.488x
```

Corrected feed-neutral evidence:

```text
legacy runtimeRunSec:             24.536s
legacy feedSleepSec:              15.697s
legacy runtimeRunNoFeedSleepSec:   8.839s
old harness ratio:                 1.159x
no-feed-adjusted ratio:            3.304x
```

Candidate 69 clean paired evidence:

```text
V3 runtimeRunSec:                 20.607s
legacy runtimeRunNoFeedSleepSec:   7.079s
runtime no-feed ratio:             2.911x
```

Candidate 72 evidence:

```text
Candidate 72 V3 runtimeRunSec:    21.011s
Candidate 69 V3 runtimeRunSec:    20.607s
Decision: rejected, slower end-to-end
```

Conclusion: Phase 2m proves that deleting routine primary coarse can move the
runtime shape. It does not prove the current architecture is within `1.5x`.

### Current hot buckets after the corrected timing gate

The recurring buckets across the latest evidence are:

```text
refTsdfRaycastSec ~= 5.0s..7.2s
integrateTrackingReferenceMapSec ~= 4.0s..4.9s
tracking-reference integrateFusionSec ~= 2.0s..2.3s
tracking-reference raycastCallSec ~= 1.4s..1.6s
tracking-reference raycastSnapshotSec ~= 0.8s..0.9s
tracking-reference raycastReferenceMapSec ~= 1.0s..1.5s
```

Smaller micro-buckets such as `integratePointImageBuildSec`,
`raycastTemplateBuildSec`, guide-copy construction, and validity-layout parsing
can be improved locally, but the accepted/rejected candidate history shows they
do not change the end-to-end ratio enough.

## Root Cause

### Root cause 1: V3 has multiple synchronous map lifecycles for one tracking decision

`TrackingFusionSurfaceMap` owns or drives:

- `referenceMap_`
- `fusionMap_`
- optional `trackingReferenceMap_`
- guide-history update state
- final-fusion deferral / flush state
- CUDA-state side hooks

Inside `TrackingFusionSurfaceMap::integrate()`, one accepted frame can still
flow through point/reference map integration, dedicated tracking-reference TSDF
integration, final-fusion map logic, guide updates, and bookkeeping. This is
structurally different from a lean tracking loop. The code is trying to
preserve every historical candidate surface at once and then arbitrate between
them.

The result is not a single tracking map; it is a reference/fusion multiplexer.
The multiplexer is now the cost center.

### Root cause 2: `LegacyOctreeTsdfBackend` is both an algorithm and a conversion boundary

The backend still pays for:

- building legacy `PointImage` inputs from V3 `SurfaceTensor`;
- integrating into the legacy octree/TSDF;
- building guide frames;
- running `raycast_teeth()`;
- snapshotting raycast output;
- converting the raycast result back into V3 ordered/reference forms;
- constructing point-map / quality reference products around that raycast.

This means every serious speed attempt ends up circling back to `PointImage`
or legacy raycast internals. Candidate 69 saved a real same-pose guide copy,
but Candidate 70/71/72 proved the remaining cost is not the copy edge; it is
the fact that the tracking-reference product is still manufactured through a
legacy CPU octree and then republished into V3 forms.

### Root cause 3: Phase 2m cuts the wrong symptom unless the map/reference lifecycle is replaced

Phase 2m reduces routine primary coarse calls. That is valuable, but it does
not eliminate the structural costs that keep appearing after the cut:

- motion-prior or recovery work grows when primary coarse is removed too
  broadly;
- tracking reference generation remains synchronous;
- raycast/reference-map quality still runs through the legacy backend;
- final/fusion reference state still needs separate maintenance.

This explains why Phase 2m can look good under old harness timing and still
fall short under no-sleep timing.

### Root cause 4: previous failures are not random trial noise

The rejected candidates cluster into a few failure classes:

| Failure class | Examples | What it proves |
| --- | --- | --- |
| Feed-timing illusion | Phase 2m old ratios | The measurement gate was not symmetric. |
| Guide/input-copy micro-optimization | Candidates 69-72 | Local copy costs exist but are not the main ratio gap. |
| Raycast scheduler/order edits | raycast `tbb`/index-buffer/signature candidates | The CPU legacy raycast path is order-sensitive and cannot be casually optimized in place. |
| Reference starvation | guide/reference cadence suppression candidates | Tracking quality depends on a live reference lifecycle; simple skipping creates recovery churn. |
| Final-fusion substitution | using tracking-reference map as final mesh | Final fusion and tracking reference are entangled in current code, so replacing outputs without a new lifecycle changes pose behavior. |
| Shallow CUDA prepass | host round-trip CUDA probes | CUDA without resident reference ownership only adds packing/transfer and does not remove CPU TSDF/raycast lifecycle. |

The common cause is architectural: the current V3 design is still adapting the
legacy tracking/fusion product every frame instead of owning a V3 tracking map.

## Non-Goals

Do not spend the next iteration on:

- threshold tuning;
- branch-specific dataset exceptions;
- stricter RT arbitration unless mesh/visual quality actually fails;
- more `PointImage` construction/copy micro-optimizations;
- putting `PointImage` / `RangeImage` back into V3 core;
- shallow CUDA host readback probes;
- making `raycast_teeth()` faster by changing execution order without exact
  output equivalence;
- using final mesh vertex count or PCA bbox alone as a correctness gate.

## Replacement Architecture

### New principle

V3 needs one explicit `TrackingReferenceMapService` that owns the tracking map
and publishes stable reference products. The service may use a CPU or CUDA
backend, but the pipeline must stop directly orchestrating separate reference,
tracking-reference, guide, final-fusion, and legacy container lifecycles.

### Required interfaces

```cpp
enum class TrackingMapBackendKind {
    CpuLegacyAdapter,
    CudaResidentTsdf,
};

struct TrackingReferenceUpdateRequest {
    int frameId;
    const SurfaceFrame* frame;
    Eigen::Matrix4f frameToMapPose;
    bool poseAccepted;
    bool fusionEligible;
    bool needsReferenceNow;
    bool finalMeshOnly;
};

struct TrackingReferenceProduct {
    int frameId;
    ReferenceSource source;
    SurfaceFrame orderedReference;
    Eigen::Matrix4f referenceToMapPose;
    int validCount;
    double overlap;
    bool guideUpdated;
    bool residentDevice;
};

class TrackingReferenceMapService {
public:
    virtual TrackingResult<void> updateAcceptedFrame(
        const TrackingReferenceUpdateRequest& request) = 0;

    virtual TrackingResult<TrackingReferenceProduct> acquireReference(
        const SurfaceMapReferenceRequest& request) = 0;

    virtual TrackingResult<MeshSnapshot> extractFinalMesh() = 0;
};
```

The first backend can wrap the current CPU legacy adapter, but only behind this
service boundary. The second backend must be a real resident CUDA TSDF/raycast
backend, not a CUDA prepass that immediately returns to CPU.

## Implementation Plan

### Phase A: Make one service boundary, then delete orchestration from the pipeline

1. Add `TrackingReferenceMapService` and route
   `SurfaceMapReferenceProvider` through it.
2. Move tracking-reference update decisions out of
   `TrackingFusionSurfaceMap::integrate()` and into the service.
3. Keep final mesh extraction behind the service, but make it explicitly
   non-blocking for the next tracking reference unless requested.
4. Collapse current duplicated fields into three counters:
   - `trackingMapUpdateSec`
   - `trackingReferenceAcquireSec`
   - `finalMeshFlushSec`
5. Keep legacy adapter behavior equivalent for the first pass.

Exit gate:

```text
Same focused row has no visual regression.
Timing summaries show one tracking-map update path, not separate reference/fusion/tracking-reference hot paths.
```

### Phase B: Split reference product from final-fusion product

1. Define the tracking reference as the primary product:
   ordered reference frame + pose + guide/reference validity.
2. Define final fusion as an output product:
   mesh extraction/flush only when requested or at finish.
3. Remove routine final-fusion synchronization from the per-frame accepted path.
4. If a final mesh needs frames that tracking reference skipped, replay from a
   retained compact frame journal at finish instead of blocking tracking.

This is the point where the current `TrackingFusionSurfaceMap` should become a
thin compatibility adapter or be removed from the hot path.

Exit gate:

```text
mapUpdateSec no longer scales as "tracking reference + final fusion" on every accepted frame.
Final mesh remains visually acceptable when exported.
```

### Phase C: Replace CPU legacy raycast/reference generation with resident CUDA

The CUDA path must own TSDF data residency.

Required data residency:

- active TSDF block/voxel storage on device;
- integrated weight/color/normal fields on device;
- accepted-frame integration on device;
- guided raycast on device;
- ordered reference output on device or one packed host transfer per frame;
- optional final mesh extraction batched at finish.

Forbidden CUDA shape:

```text
CPU PointImage -> pack -> CUDA probe -> unpack -> CPU legacy raycast/fusion
```

Required CUDA shape:

```text
SurfaceTensor -> resident CUDA TSDF update
resident CUDA TSDF -> guided raycast/reference product
reference product -> ordered ICP / quality
final mesh -> finish-time extraction
```

Expected speed impact:

| Bucket | Current shape | Target shape |
| --- | --- | --- |
| `integrateTrackingReferenceMapSec` | CPU legacy TSDF integration, guide update, container conversion | resident device integration |
| `raycastCallSec` | CPU legacy guided raycast | CUDA guided raycast |
| `raycastSnapshotSec` | CPU snapshot to V3 structures | direct compact reference product |
| `raycastReferenceMapSec` | point-map quality built from CPU raycast snapshot | device/ordered quality or exact CPU equivalence on compact output |

Exit gate:

```text
No host readback except the compact reference product required by current CPU ICP.
No PointImage / RangeImage in V3 core.
V3 runtime measured against legacy --legacy-feed-sleep-ms 0.
```

### Phase D: Remove Phase 2m as a central speed dependency

Once the tracking-map service exists, primary-coarse policy should be a quality
decision, not the main speed lever.

1. Keep Phase 2m as a selectable policy for comparison.
2. Do not rely on it for the headline speed claim.
3. Re-evaluate routine primary coarse only after the reference service is
   cheaper and deterministic.
4. If coarse still dominates, replace primary coarse with a V3-native reference
   initializer rather than more arbiter bypass rules.

Exit gate:

```text
The system can hit <=1.5x without needing a risky broad primary-coarse bypass.
```

## Validation Contract

All speed claims must use:

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --mode-set both `
  --output-root dist\<candidate-root> `
  --timeout-sec 300 `
  --finish-timeout-ms 300000 `
  --legacy-feed-sleep-ms 0
```

Report both:

```text
Harness ratio:
  V3 totalSec / legacy totalSec

Runtime no-feed ratio:
  V3 runtimeRunSec / legacy runtimeRunNoFeedSleepSec
```

Primary speed gate:

```text
runtime no-feed ratio <= 1.5x
preferred target <= 0.8x
```

Quality gate:

1. Mesh/visual parity first.
2. RT adjacent outliers are diagnostics, not automatic rejection, unless they
   match a visible mesh or pose failure.
3. Always provide V3 and legacy mesh paths for manual review when a new
   structural candidate changes reference/fusion behavior.
4. Preserve valid/missing pose counts and common-frame RT plots.

## First Concrete Code Cut

The next implementation should not start with CUDA kernels. It should first
cut the architecture boundary so CUDA has somewhere correct to plug in.

Recommended first PR-sized cut:

1. Introduce `TrackingReferenceMapService`.
2. Implement `CpuLegacyTrackingReferenceMapService` as a wrapper around the
   current `LegacyOctreeTsdfBackend` tracking-reference path.
3. Route `SurfaceMapReferenceProvider` through the service.
4. Keep behavior equivalent.
5. Replace scattered timing with service-level counters.
6. Prove the current CPU path still builds and produces the same mesh class.

Recommended second cut:

1. Move final-fusion update/flush out of routine tracking reference update.
2. Add a compact accepted-frame journal for finish-time final mesh replay if
   necessary.
3. Verify V3 and legacy meshes on one focused row.

Recommended third cut:

1. Add `CudaResidentTrackingReferenceMapService`.
2. Start with resident integration + CPU reference fallback disabled by
   default.
3. Then implement guided raycast on resident TSDF.
4. Measure only after the CPU fallback no longer handles the hot bucket.

## Success Definition

This redesign is successful only when all are true:

- no-sleep runtime ratio is `<=1.5x` on focused and control rows;
- the best rows move toward `<=0.8x`, not merely `1.4x` under harness timing;
- mesh visual parity remains acceptable;
- V3 core still uses `SurfaceTensor` / ordered reference products, not
  `PointImage` / `RangeImage`;
- the hot summary no longer shows duplicated tracking-reference integration,
  raycast snapshot, reference-map construction, and final-fusion lifecycle as
  separate routine per-frame costs.

## Bottom Line

The root problem is not that one loop is slow. The root problem is that V3 is
still running a compatibility-era reference/fusion multiplexer in the hot path.
The fix is to replace that multiplexer with a single tracking map service and
then make that service resident. Until that happens, the work will keep falling
back into small `PointImage`, guide-copy, and raycast-order changes that can
move a sub-bucket while leaving the algorithm ratio above legacy.

## 2026-07-09 Implementation Update - Service Hot Path Cut

This pass implements the next non-minimal table-flip cut after the independent
tracking-reference service:

1. Removed the native `PointImage` raycast-template cache candidate.
   - It produced cache hits but did not improve the end-to-end focused runtime.
   - The copy variant regressed the run; the move-after-fusion variant was
     tested while the machine had unrelated SLAM load and still landed slower
     than the retained service split.
   - More importantly, it is still a small legacy-container reuse path, not a
     lifecycle removal.
2. Added explicit service options:
   - `updatePointMapInHotPath`
   - `allowPointMapReferenceFallback`
3. Defaulted both options to `false` in `SlamSample` and `SlamInterface`.
4. Kept `PointImage` / `RangeImage` out of V3 core. The remaining legacy image
   use stays private to `LegacyOctreeTsdfBackend`.

The practical result is that the accepted-frame hot path no longer maintains
the compatibility point-map product by default. V3 now treats the dedicated
tracking-reference map as the tracking product and keeps point-map fallback as
an explicit compatibility mode rather than silent routine work.

Verification already run:

```powershell
git diff --check
cmake --build dist/build/x64-cuda --config Release --target TrackingV3ContractTest SlamSample
D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe
```

All passed. Residual search confirmed no remaining `nativePointImageCache`,
`raycastTemplateCache`, `lastAcceptedNativePointImage`, or
`NATIVE_POINT_IMAGE_CACHE` symbols in the touched cache path.

Short functional smoke under background-machine load:

```text
dataset/range: bareEquip03_upper 301..340
output root:   dist/tracking-v3-pointmap-hotpath-off-short-manual
machine state: not idle; unrelated slam-framework Optuna/precision-eval jobs
               were running, so timing is functional evidence only.
```

Observed service summary:

```text
updateAcceptedFrames=40
pointMapUpdateAttempts=0
pointMapUpdateSuccess=0
pointMapUpdateSkipped=40
trackingMapUpdateAttempts=24
trackingMapUpdateSuccess=24
trackingMapUpdateSkipped=16
finalFusionHotPathAttempts=0
pointMapFallbackAcquireSuccess=0
updateAcceptedSec=0.354
pointMapUpdateSec=0.000
trackingMapUpdateSec=0.354
acquireReferenceSec=0.685
trackingReferenceAcquireSec=0.685
```

The important conclusion is not the short-run ratio, because the host was not
idle. The important conclusion is structural: the compatibility point-map hot
stage is now actually zero in the service counters, and V3/legacy both complete
the same short segment with PLY/RT artifacts.

Short-run artifact paths for manual inspection:

```text
V3 mesh:
D:\code\slam-refactor\dist\tracking-v3-pointmap-hotpath-off-short-manual\bareEquip03_upper\301_340\v3\TrackingV3OctreeTsdfFusionMesh.ply

legacy mesh:
D:\code\slam-refactor\dist\tracking-v3-pointmap-hotpath-off-short-manual\bareEquip03_upper\301_340\legacy\FinalFusionFront.ply

RT summary:
D:\code\slam-refactor\dist\tracking-v3-pointmap-hotpath-off-short-manual\bareEquip03_upper\301_340\analysis\pointmap_hotpath_off_bareEquip03_upper_301_340_summary.md
```

Short-run RT comparison:

```text
common frames: 38
direct mean/p95/max:    0.324985 / 0.534803 / 1.078543 mm
direct mean/p95/max:    0.192303 / 0.385802 / 0.717052 deg
relative mean/p95/max:  0.225592 / 0.693224 / 0.882449 mm
relative mean/p95/max:  0.112504 / 0.400167 / 0.545993 deg
```

Short-run mesh summaries:

```text
V3:     18,681 vertices / 35,098 faces / PCA 22.323 x 20.225 x 17.871 mm
legacy: 20,308 vertices / 38,247 faces / PCA 26.555 x 20.225 x 18.178 mm
```

This pass still does not meet the final speed target. It removes another
routine compatibility lifecycle, but the largest remaining bucket remains CPU
legacy tracking-reference generation:

```text
trackingReferenceAcquireSec / referenceSec
tracking-reference TSDF integration
legacy guided raycast call
native-frame/reference publishing
```

Next implementation should not re-open cache, copy, or point-map fallback work.
The next table-flip cut should replace the tracking-reference backend itself:

1. Create a resident tracking-reference service implementation that owns a real
   TSDF state.
2. Implement resident guided raycast/reference output, not a latest-frame
   filtered readback.
3. Keep CPU legacy TSDF/raycast as a disabled fallback/control path.
4. Measure again only on an idle machine or explicitly mark the run as
   contaminated by other SLAM workloads.

## Phase C Implementation Note - 2026-07-09

Implemented the first true split out of the compatibility multiplexer by adding `TrackingReferenceSurfaceMapService`. Application paths now use an explicit tracking-reference service over the point map, dedicated tracking-reference TSDF map, and final-fusion map instead of calling `TrackingFusionSurfaceMap::integrate()` for every accepted frame.

Focused evidence on `bareEquip03_upper 301_600`:

```text
Phase A service-boundary runtimeRunSec:        23.797s
Phase B tracking-only multiplexer runtime:     24.646s
Phase C independent-service smoke runtime:     19.977s
Phase C paired V3 runtimeRunSec:               20.238s
Phase C paired legacy runtimeRunNoFeedSleep:    8.011s
Phase C runtime no-feed ratio:                  2.526x
```

Quality evidence from the paired run:

```text
V3 valid/missing:       298/2
legacy valid/missing:   269/31
direct mean/p95/max:    0.315 / 0.535 / 4.259 mm, 0.124 / 0.450 / 2.783 deg
adjacent p95/max:       0.720 / 4.410 mm, 0.459 / 2.849 deg
first adjacent hit:     159->160 @ sourceIndex 460, 4.186 mm / 2.849 deg
```

Hot-bucket conclusion:

```text
mapUpdateSec:           8.909s -> 3.828s
referenceSec:           6.203s -> 7.416s
tracking raycast calls: 304 acquireReference calls, 301 successful TSDF raycasts
```

This proves the table-flip split is useful but incomplete. The remaining root bottleneck is not final fusion; it is resident tracking-reference generation still implemented by CPU legacy TSDF/raycast. `CudaTsdfSurfaceState::buildGuidedRaycastReference()` currently returns `NotImplemented`, so the next implementation must add real resident guided raycast/reference output before any CUDA speed claim is credible.

## CUDA Resident Reference Negative Result - 2026-07-09

The first resident CUDA reference implementation proved that the device path can
be allocated, integrated, and returned as an ordered image-shaped reference, but
it also proved that an occupancy-only voxel map is not a valid replacement for
legacy TSDF guided raycast.

### What was fixed

- The original resident reference output was a packed voxel cloud with identity
  pose and placeholder normals. That violated the ordered-reference contract
  used by the current coarse/fine alignment adapters.
- The CUDA resident path now publishes guide-shaped tensors:
  `SurfaceTensorShape::image(height, width, channels)`, valid
  `orderedReferencePose`, ordered validity, and per-pixel normals/positions.
- This removed the early frame-2 `InvalidInput` failure caused by packed tensor
  shape and missing ordered pose semantics.

### What failed

Two CUDA resident reference variants were tested on
`bareEquip03_upper 301..340`. The workstation had unrelated SLAM load, so the
runtime numbers are functional evidence only, not a final speed claim.

```text
Ordered guide-point occupancy:
  exit: 0
  V3 world poses: 16/40 valid
  residentReferenceSuccess: 57
  residentReferenceValid final: 5635
  adjacent common-frame relative RT stayed small, but the valid block was too
  short and the mesh was materially smaller than legacy.

Image-space occupancy first-hit raycast:
  exit: 0
  V3 world poses: 7/40 valid
  residentReferenceValid final: 141122
  many frames failed after frame 8 with dense but wrong/ambiguous references.
```

The second result is the important evidence: more resident reference points made
the tracking result worse. The failure is semantic, not tuning. The current
device state stores occupancy-like weights (`weight += 1`) rather than signed
TSDF values, truncation bands, surface crossing, or gradient normals. First
occupied voxel along a ray is therefore not equivalent to legacy
`raycast_teeth()` output.

### Code decision

`trackingV3.cudaTsdfSurfaceState.enableOccupancyFirstHitRaycast` is now an
explicit option and defaults to `false`. The bad first-hit raycast path remains
only as a disabled diagnostic mode. The default resident output uses the
guide-point ordered occupancy contract, which is still incomplete but is less
misleading than dense first-hit occupancy.

### Next implementation rule

Do not continue by tuning CUDA occupancy first-hit thresholds. The next CUDA cut
must add real surface semantics:

1. store signed distance and weight, not occupancy-only weight;
2. integrate a truncation band in camera ray space;
3. compute guided raycast by zero crossing or minimum signed distance;
4. output normals from TSDF gradients or a validated normal accumulation path;
5. keep CPU legacy TSDF/raycast as a disabled fallback/control path, not as the
   benchmark hot path.

## CUDA Resident Signed TSDF Result - 2026-07-09

The next CUDA cut implemented the surface semantics required above. Device state
now integrates a normalized signed distance over a truncation band and the
resident guided reference path searches for a TSDF zero crossing or near-zero
fallback along the guide ray. This is the first resident CUDA result that
behaves like a tracking reference rather than a dense occupancy probe.

Short smoke evidence on `bareEquip03_upper 301..340`:

```text
V3 valid/missing:       40/0
legacy valid/missing:   35/5
resident attempts:      40
resident success:       39
resident fallback:      1
resident valid samples: 159484
```

RT comparison on common valid frames:

```text
common frames:                 35
direct translation mean/p95/max:    0.675597 / 1.197167 / 1.901352 mm
direct rotation mean/p95/max:       0.390825 / 0.655257 / 1.017789 deg
adjacent translation mean/p95/max:  0.428636 / 1.315768 / 1.376721 mm
adjacent rotation mean/p95/max:     0.249850 / 0.767683 / 0.886443 deg
adjacent threshold hit @ 2mm/2deg:  none
```

Mesh outputs:

```text
V3:
D:\code\slam-refactor\dist\tracking-v3-cuda-signed-tsdf-reference-smoke-bareEquip03-301-340\v3\TrackingV3OctreeTsdfFusionMesh.ply

legacy:
D:\code\slam-refactor\dist\tracking-v3-cuda-signed-tsdf-reference-smoke-bareEquip03-301-340\legacy\FinalFusionFront.ply
```

Mesh summaries:

```text
V3:     18,682 vertices / 35,112 faces / PCA 22.273 x 20.315 x 17.928 mm
legacy: 20,297 vertices / 38,232 faces / PCA 26.642 x 20.231 x 18.202 mm
```

Interpretation:

- This invalidates the occupancy-only CUDA path and confirms that the resident
  backend needs true TSDF surface semantics.
- Quality on the short row is promising enough to scale to a longer focused
  no-feed comparison.
- Runtime from this short smoke is not final because unrelated
  `slam-framework` Optuna / `SlamSample.exe` work was active on the machine.
- Next gate is a longer row with `--legacy-feed-sleep-ms 0`, reporting both
  speed ratio and timing buckets. If the ratio is still above target, the next
  structural cut should reduce resident integration/reference transfer cost
  rather than tune ray thresholds.

## CUDA Resident CV-Only Prior Focused Evidence - 2026-07-09

After the final-mesh journal fix and the routine CV-only prior path, the
focused `bareEquip03_upper 301_600` row reached the initial `<=1.5x` gate under
feed-neutral legacy timing, but not the preferred `<=0.8x` target.

```text
V3 runtimeRunSec:                  14.298s
legacy runtimeRunNoFeedSleepSec:    9.758s
runtime no-feed ratio:              1.465x
V3 / legacy valid poses:            300/300 vs 267/300
common frames:                      267
direct mean/p95/max:                0.588890 / 0.977069 / 1.953869 mm
direct mean/p95/max rotation:       0.110843 / 0.432329 / 1.586604 deg
adjacent mean/p95/max:              0.273808 / 0.691684 / 1.755627 mm
adjacent mean/p95/max rotation:     0.041078 / 0.271631 / 1.244215 deg
adjacent threshold hit @ 2mm/2deg:  none
```

Hot buckets:

```text
pipeline totalSec:     7.569s
motionPriorSec:        0.666s
referenceSec:          0.842s
coarseSec:             0.123s
fineSec:               2.672s
mapUpdateSec:          0.868s
motionPriorNotifySec:  1.350s
producerLoadSec:      14.028s
consumerWaitSec:       6.448s
```

Conclusion:

- The final-mesh journal solved the CPU final-mesh extraction failure without
  restoring per-frame CPU tracking-map updates.
- The routine CV-only prior path cut coarse particle work from the main
  bottleneck to a minor bucket.
- The remaining end-to-end ratio is dominated by source/prefetch/runtime gap
  plus fine alignment and motion-prior notification, not coarse alignment.
- The run was measured while unrelated `slam-framework` work was active, so it
  is a strong directional result but should be rerun on an idle machine before
  being treated as a final benchmark.

Mesh path for manual review:

```text
D:\code\slam-refactor\dist\tracking-v3-cuda-resident-cv-only-prior-r7\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply
```

## Next Low-Interference Validation Plan - 2026-07-09

The current workstation is not idle: CPU samples were roughly `54%..61%`, with
an unrelated `slam-framework` Optuna/evaluation `SlamSample.exe` still active.
Do not start a full 12-row matrix until either the machine is idle or the user
explicitly reserves resources for this run.

Next validation should therefore proceed in two stages:

1. Run build/contract verification only; this checks the signed CUDA TSDF and
   explicit config keys without competing for long benchmark time.
2. When machine load is acceptable, run one longer feed-neutral row with the
   explicit signed-TSDF config:

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --mode-set both `
  --output-root dist\tracking-v3-cuda-signed-tsdf-reference-r8 `
  --v3-config dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cuda-resident-reference-smoke.json `
  --legacy-config SlamSample\algPara.json `
  --datasets bareEquip03_upper `
  --ranges 301_600 `
  --timeout-sec 300 `
  --finish-timeout-ms 600000 `
  --legacy-feed-sleep-ms 0
```

Report:

```text
V3 runtimeRunSec / legacy runtimeRunNoFeedSleepSec
V3 runtimeRunSourceNeutralSec / legacy runtimeRunNoFeedSleepSec
V3 totalSec / legacy totalSec
TRACKING_V3_CUDA_TSDF_STATE_SUMMARY residentReference*
TRACKING_V3_REFERENCE_MAP_SERVICE_SUMMARY residentReference*
TRACKING_V3_SMOKE_INPUT_SOURCE producerLoadSec / consumerWaitSec
RT direct and adjacent-relative summary
V3 and legacy mesh paths
```

## CUDA Signed TSDF r8 Focused Result - 2026-07-09

The longer signed-TSDF CUDA row completed functionally and preserved mesh/RT
quality, but it exposed a timing-accounting problem that must be separated from
algorithm speed before judging the CUDA backend.

Run:

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --mode-set both `
  --output-root dist\tracking-v3-cuda-signed-tsdf-reference-r8 `
  --v3-config dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cuda-resident-reference-smoke.json `
  --legacy-config SlamSample\algPara.json `
  --datasets bareEquip03_upper `
  --ranges 301_600 `
  --timeout-sec 300 `
  --finish-timeout-ms 600000 `
  --legacy-feed-sleep-ms 0
```

Speed:

```text
V3 runtimeRunSec:                 40.639s
legacy runtimeRunNoFeedSleepSec:  16.138s
source-inclusive runtime ratio:    2.518x
V3 input producerLoadSec:         40.199s
V3 input consumerWaitSec:         18.064s
V3 source-neutral runtime:        22.575s
source-neutral runtime ratio:      1.399x
V3 totalSec / legacy totalSec:    49.014s / 21.339s = 2.297x
V3 meshExtractSec:                 8.024s
legacy meshExtractSec:             0.221s
```

Quality:

```text
V3 / legacy valid poses:           300/300 vs 267/300
common frames:                     267
direct mean/p95/max:               0.609488 / 1.015689 / 2.638993 mm
direct rotation mean/p95/max:      0.057268 / 0.313427 / 1.769383 deg
adjacent mean/p95/max:             0.304066 / 0.840566 / 2.485391 mm
adjacent rotation mean/p95/max:    0.047984 / 0.374092 / 1.548896 deg
first adjacent hit:                169->170 @ sourceIndex 470,
                                   2.485391 mm / 1.548896 deg
```

CUDA/service counters:

```text
residentReferenceAttempts:         302
residentReferenceSuccess:          301
residentReferenceFallback:         1
residentReferenceValid:            159605
pointMapUpdateAttempts:            0
trackingMapUpdateAttempts:         0
residentReferenceSec:              4.851s
pipeline totalSec:                22.381s
fineSec:                           5.546s
motionPriorNotifySec:              3.364s
qualitySec:                        3.375s
motionPriorSec:                    2.456s
mapUpdateSec:                      1.635s
```

Mesh paths:

```text
V3:
D:\code\slam-refactor\dist\tracking-v3-cuda-signed-tsdf-reference-r8\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply

legacy:
D:\code\slam-refactor\dist\tracking-v3-cuda-signed-tsdf-reference-r8\bareEquip03_upper\301_600\legacy\FinalFusionFront.ply
```

Interpretation:

- The signed CUDA resident reference path is semantically usable on this row:
  V3 has all 300 poses, resident reference succeeds on 301/302 attempts, and
  RT stays close enough for mesh-first review.
- The source-inclusive `2.518x` ratio is not a pure algorithm result because
  the V3 smoke runtime includes prefetch `nextFrame()` waiting/loading.
- The source-neutral `1.399x` ratio is the cleaner algorithm-side comparison
  for this harness shape, but it is still not the preferred `0.8x` target.
- The next structural work should not tune TSDF thresholds. It should:
  1. keep source-neutral timing in all matrix summaries;
  2. reduce resident reference host/device transfer and full-frame output cost;
  3. attack fine alignment, motion-prior notification, and quality evaluation;
  4. move final mesh extraction out of speed gates unless the run is explicitly
     measuring export cost.

## Quality Hint Cut - 2026-07-09

The first source-neutral cleanup after r8 removed a repeated full-frame quality
scan. V3 smoke frame construction already computes island-filtered valid point
counts while building the validity mask. `StaticFrameQualityEvaluator` was
scanning positions and normals again for the same answer.

Implementation:

```text
SurfaceFrameDescriptor::qualityHint
SlamSample attaches filtered valid/total counts during frame construction.
RetainedSurfaceFrame preserves the hint.
StaticFrameQualityEvaluator uses the hint when present and falls back to the
original tensor scan otherwise.
```

Short validation:

```text
output root:                       dist\tracking-v3-quality-hint-smoke-r10
dataset/range:                     bareEquip03_upper 301_340
V3 runtimeRunSec:                  1.664s
V3 runtimeRunSourceNeutralSec:     0.923s
legacy runtimeRunNoFeedSleepSec:   1.403s
source-inclusive ratio:            1.186x
source-neutral ratio:              0.658x
qualitySec:                        0.000s
pipeline totalSec:                 0.901s
V3 / legacy valid poses:           40/40 vs 38/40
direct mean/p95/max:               0.493297 / 1.031180 / 1.422760 mm
adjacent mean/p95/max:             0.440110 / 1.178746 / 1.291231 mm
adjacent threshold hit:            none
```

This short row now beats the preferred `0.8x` source-neutral goal. It is not a
final claim for the 300-frame row; the next validation must rerun
`bareEquip03_upper 301_600` and compare source-neutral timing against r8.

## Long-Row Quality Hint Result - 2026-07-09

The longer `bareEquip03_upper 301_600` row confirms that the quality hint cut
is real, but also shows the target is only nearly met, not decisively passed.

```text
output root:                       dist\tracking-v3-quality-hint-long-r11
V3 runtimeRunSec:                  12.506s
V3 runtimeRunSourceNeutralSec:      6.629s
legacy runtimeRunNoFeedSleepSec:    8.048s
source-inclusive ratio:             1.554x
source-neutral ratio:               0.824x
V3 / legacy valid poses:            300/300 vs 267/300
pipeline totalSec:                  6.495s
qualitySec:                         0.000s
referenceSec:                       0.906s
fineSec:                            2.754s
mapUpdateSec:                       0.851s
motionPriorNotifySec:               0.907s
```

RT:

```text
direct mean/p95/max:                0.573543 / 0.971982 / 4.000903 mm
direct rotation mean/p95/max:       0.339317 / 0.702815 / 2.539964 deg
adjacent mean/p95/max:              0.310250 / 0.912844 / 3.884751 mm
adjacent rotation mean/p95/max:     0.166532 / 0.580011 / 2.519005 deg
first adjacent hit:                 159->160 @ sourceIndex 460,
                                    3.884751 mm / 2.519005 deg
```

Mesh paths:

```text
V3:
D:\code\slam-refactor\dist\tracking-v3-quality-hint-long-r11\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply

legacy:
D:\code\slam-refactor\dist\tracking-v3-quality-hint-long-r11\bareEquip03_upper\301_600\legacy\FinalFusionFront.ply
```

A follow-up motion-prior retained-frame dedup run improved
`motionPriorNotifySec` but regressed the full long-row timing:

```text
output root:                       dist\tracking-v3-motion-prior-dedup-long-r12
V3 runtimeRunSourceNeutralSec:      6.935s
legacy runtimeRunNoFeedSleepSec:    8.031s
source-neutral ratio:               0.864x
motionPriorNotifySec:               0.579s
referenceSec:                       1.228s
mapUpdateSec:                       1.091s
```

Decision:

- Use r11 as the current best long-row evidence, not r12.
- Keep source-neutral timing as the primary algorithm-side speed metric.
- Do not claim the long row has achieved `0.8x`; it is close at `0.824x`.
- Next structural cuts should target the remaining r11 buckets:
  `fineSec=2.754s`, `referenceSec=0.906s`, `mapUpdateSec=0.851s`, and
  `motionPriorNotifySec=0.907s`.

## Fine Aligner Single-Pass Ordered Sample Result - 2026-07-09

The next implemented cut attacked the largest remaining r11 bucket,
`fineSec=2.754s`, without changing any alignment thresholds. The ordered
fine-aligner current-sample collection used to traverse the ordered image twice:
one pass to count valid finite candidates, and one pass to collect every
`candidateStride`-th candidate. It now traverses once, stores valid finite
candidates, and applies the same deterministic stride over that candidate
vector.

Implementation:

```text
src/TrackingV3/Align/PriorPoseFineAligner.cpp
  collectOrderedProjectiveSamples()
```

Unchanged by design:

```text
maxSourcePoints
legacyProjectiveStridePx
legacyProjectiveSearchRadiusPx
legacyProjectiveMinCorrespondences
residual / overlap / pose-update gates
ordered reference ICP adoption policy
```

Verification:

```powershell
git diff --check
cmake --build dist/build/x64-cuda --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

Short smoke, `bareEquip03_upper 301_340`, output root
`dist\tracking-v3-fine-sample-singlepass-smoke-r13`:

```text
V3 runtimeRunSourceNeutralSec:      0.768s
prior r10 source-neutral runtime:   0.923s
V3 pipeline totalSec:               0.750s
prior r10 pipeline totalSec:        0.901s
V3 fineSec:                         0.306s
prior r10 fineSec:                  0.406s
V3 / legacy valid poses:            40/40 vs 37/40
adjacent mean/p95/max:              0.435589 / 1.259773 / 1.307496 mm
adjacent threshold hit @ 2mm/2deg:  none
```

Long validation, `bareEquip03_upper 301_600`, output root
`dist\tracking-v3-fine-sample-singlepass-long-r14`:

```text
V3 runtimeRunSec:                   11.782s
V3 runtimeRunSourceNeutralSec:       5.879s
legacy runtimeRunNoFeedSleepSec:     9.505s
source-inclusive runtime ratio:      1.240x
source-neutral runtime ratio:        0.619x
V3 totalSourceNeutralSec:            8.811s
legacy totalNoFeedSleepSec:         10.785s
total source-neutral ratio:          0.817x
V3 / legacy valid poses:             300/300 vs 266/300
pipeline totalSec:                   5.755s
fineSec:                             2.187s
referenceSec:                        0.897s
mapUpdateSec:                        0.817s
motionPriorNotifySec:                0.870s
```

RT:

```text
direct mean/p95/max:                 0.575255 / 1.003656 / 2.437309 mm
direct rotation mean/p95/max:        0.055920 / 0.358740 / 0.927535 deg
adjacent mean/p95/max:               0.276082 / 0.719038 / 1.724250 mm
adjacent rotation mean/p95/max:      0.038568 / 0.296444 / 0.926833 deg
adjacent threshold hit @ 2mm/2deg:   none
```

Mesh paths:

```text
V3:
D:\code\slam-refactor\dist\tracking-v3-fine-sample-singlepass-long-r14\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply

legacy:
D:\code\slam-refactor\dist\tracking-v3-fine-sample-singlepass-long-r14\bareEquip03_upper\301_600\legacy\FinalFusionFront.ply
```

Conclusion:

- The focused long-row algorithm-side tracking runtime now meets the preferred
  `0.8x legacy` goal: `0.619x`.
- The harness source-inclusive runtime also meets the original `<=1.5x` gate:
  `1.240x`.
- If the benchmark definition includes finish-time mesh extraction/export,
  V3 is `0.817x` on total source-neutral time, just above the preferred `0.8x`
  line because V3 mesh extraction still costs `2.797s` versus legacy `0.140s`.
- No large RT instability regression is visible in this row: adjacent relative
  RT stays below `2mm / 2deg`.

Next decision:

- Treat r14 as the first focused-row success for tracking algorithm runtime.
- Before broad claims, validate more built-in `SlamSample` rows with the same
  source-neutral accounting.
- If total finish/export time is in scope, the next table-flip target should be
  V3 final mesh extraction rather than more fine-aligner threshold work.

## Final Mesh Export Split - 2026-07-09

After r14, the remaining total source-neutral gap was not in tracking itself.
The row had already reached `0.619x` on source-neutral runtime, while total
source-neutral time was still `0.817x` because V3 final mesh extraction cost
`2.797s` versus legacy `0.140s`.

Implementation:

```text
SlamSample/SlamSample.cpp
  TRACKING_V3_SMOKE_TIMING now reports:
    meshExtractSec
    meshServiceExtractSec
    meshPcaSummarySec
    meshExportSec

tools/run_slam_sample_dataset_matrix.py
  --skip-v3-tsdf-mesh
  manifest.skipV3TsdfMesh
  run_results.csv harnessMeshServiceExtractSec / harnessMeshPcaSummarySec
  summary.md mesh timing columns
```

The matrix flag disables only V3 final TSDF mesh extraction/export:

```text
SLAM_SAMPLE_EXPORT_TRACKING_V3_TSDF_MESH=0
```

It does not disable legacy mesh export and does not change Tracking V3 alignment
or mapping parameters. Default behavior remains mesh export enabled, so visual
review still uses the normal V3
`TrackingV3OctreeTsdfFusionMesh.ply` output.

Evidence:

```text
r15 mesh-enabled short row:
  output root: dist\tracking-v3-mesh-timing-split-smoke-r15
  dataset/range: bareEquip03_upper 301_340
  V3 runtimeRunSourceNeutralSec:   0.755s
  V3 meshExtractSec:               0.429s
  V3 meshServiceExtractSec:        0.429s
  V3 meshPcaSummarySec:            0.000s
  V3 meshExportSec:                0.006s
  legacy runtimeRunNoFeedSleepSec: 1.052s
  legacy meshExtractSec:           0.023s

r16 mesh-skipped short row:
  output root: dist\tracking-v3-skip-mesh-smoke-r16
  dataset/range: bareEquip03_upper 301_340
  V3 runtimeRunSourceNeutralSec:   0.779s
  V3 meshExtractSec:               0.000s
  V3 totalSourceNeutralSec:        0.877s
  legacy runtimeRunNoFeedSleepSec: 1.046s
  legacy totalNoFeedSleepSec:      1.629s
  adjacent max:                    1.243658 mm
  adjacent threshold hit:          none

r17 mesh-skipped long row:
  output root: dist\tracking-v3-skip-mesh-long-r17
  dataset/range: bareEquip03_upper 301_600
  machine caveat: background slam-framework job active; CPU samples
                  17%, 16%, 11%, 62%, 88%
  V3 runtimeRunSourceNeutralSec:   6.606s
  V3 totalSourceNeutralSec:        6.714s
  legacy runtimeRunNoFeedSleepSec: 11.558s
  legacy totalNoFeedSleepSec:      14.600s
  source-neutral runtime ratio:    0.572x
  total source-neutral ratio:      0.460x
  V3 / legacy valid poses:         299/300 vs 266/300
  direct mean/p95/max:             0.552853 / 0.966560 / 2.466376 mm
  adjacent mean/p95/max:           0.271618 / 0.650675 / 1.916769 mm
  adjacent threshold hit:          none
```

Conclusion:

- The final mesh bottleneck is specifically
  `trackingReferenceService.extractFinalMesh()`, not PCA summary or PLY export.
- `--skip-v3-tsdf-mesh` is the correct benchmark mode for pure tracking
  efficiency because mesh generation is an optional visual/export surface.
- r17 is promising but not final acceptance evidence because the machine was
  not idle and V3 produced `299/300` valid poses. The next validation step is an
  idle long rerun with the same command and no parameter changes.

### r18 invalid rerun note

A follow-up r18 long rerun was attempted with the same mesh-skip benchmark command.
It should not be used as acceptance evidence. V3 completed with `300/300` valid
poses and zero V3 mesh cost, but legacy hit the matrix process timeout after
exporting `FinalFusionFront.ply`. The legacy log stops at
`FusionAlgoManagerTeeth::release begin`, before `release finished`,
`LEGACY_WORLD_POSE_SUMMARY_JSON`, and `SLAM_SAMPLE_LEGACY_TIMING`.

This means r18 confirms the V3 skip path still runs, but it does not provide a
valid V3/legacy ratio or RT comparison. The next valid benchmark should be run
only when the background `slam-framework` workload is paused, or with a larger
process timeout, without changing algorithm parameters.
