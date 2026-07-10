# Tracking V3 Progress

Last slimmed: 2026-07-04

Full pre-slim history is archived at:

- `docs/planning/archive/2026-07-04-progress-before-slimming.md`

This file is intentionally short. Keep detailed experiment logs in dated plan
files or archive notes, and keep this file focused on current state, accepted
evidence, rejected paths, and next decisions.

## Current Objective

Continue the Tracking V3 efficiency work toward about `1.5x` legacy on
repo-local `SlamSample`, without downstream validation, without threshold
trial-and-error, and without putting `PointImage` / `RangeImage` into V3 core,
pipeline state, metrics, or optimizer-facing APIs.

Current replacement posture:

- Loose / visual parity: `12/12`.
- Strict adjacent RT parity: `4/12`.
- Stability is not the default workstream unless a new efficiency change causes
  a clear visual or adjacent-RT regression.

## Current Focused Baselines

### Current Deferred Final-Volume Baseline

Useful current artifact:

- `dist\tracking-v3-efficiency-1p5-current\bareEquip04_upper\201_500`

Focused result:

- V3 `43.768s`, legacy `23.810s`, ratio `1.839x`.
- V3 valid `299/300`, legacy valid `266/300`, common valid `266`.
- Pipeline timing: `totalSec=41.218`, `referenceSec=11.060`,
  `coarseSec=7.969`, `mapUpdateSec=13.892`, `fineSec=2.719`,
  `relocSec=3.128`.
- Tracking-reference TSDF: `raycastRefRequests=286`,
  `integratePointImageBuildSec=1.958`, `integrateFusionSec=1.777`,
  `integrateGuideUpdateSec=3.504`, `raycastTemplateBuildSec=1.832`,
  `raycastCallSec=1.719`, `raycastSnapshotSec=0.835`,
  `raycastReferenceMapSec=1.306`.
- Final-fusion deferred volume: `deferredQueued=156`,
  `deferredFlushed=156`, `deferredFlushSec=4.976`.
- Coarse: `attempts=304`, `primaryAttempts=300`, `primarySec=7.931`,
  `buildPointImageSec=2.444`, `particleTrackSec=4.703`.

Interpretation:

- This is still above the `1.5x` target.
- The remaining floor is coupled across tracking-reference TSDF lifecycle,
  raycast/reference construction, final-volume flush, and normal primary legacy
  particle coarse.

### Best Focused Arbiter Runtime

Useful artifact:

- `dist\tracking-v3-efficiency-1p5-current-arbiter-after-ordered-sampling\bareEquip04_upper\201_500`

Focused result:

- V3 `34.706s`, legacy `23.475s`, ratio `1.478x`.
- `coarseCalls=122`, `primaryAttempts=118`, `coarseSec=4.201`.
- Arbiter: `considered=298`, `bypassed=182`, `bypassAccepted=181`,
  `largeStepRejected=114`, `lowReferenceRejected=2`.
- Focused RT was clean.

Control rejection:

- `201_500` controls rejected this as default behavior.
- `bareEquip03_upper` had first adjacent hit at `66->67 @sourceIndex=267`,
  `2.534784mm / 1.649368deg`, with additional outliers around `259->260` and
  `260->261`.

Interpretation:

- Arbiter has the right runtime shape, but the control failure windows are mixed
  lifecycle/branch windows, not a single local predicate.
- Do not promote this path by stacking cooldowns, ordinal guards,
  consecutive-bypass guards, or broad accepted probes.

## Accepted / Kept Work

- Same-run timing fields and matrix parsing:
  - V3 emits `TRACKING_V3_SMOKE_TIMING`.
  - Legacy emits `SLAM_SAMPLE_LEGACY_TIMING`.
  - `tools/run_slam_sample_dataset_matrix.py` parses timing from log/stdout.
- Behavior-neutral or structural diagnostics:
  - Coarse attempt counts and timing summaries.
  - Primary coarse vs prior route/update/prior-to-refined summaries.
  - RT plotting fallback when `matplotlib` is unavailable.
  - Planning and matrix artifacts under `docs/planning`.
- Ordered-reference ICP sampling semantics fix:
  - `collectOrderedProjectiveSamples` counts finite valid source candidates
    first, then applies `maxSourcePoints`.
  - This retired most legacy ICP work on controls and kept V3 core on ordered
    `SurfaceTensor` access.
- Legacy adapter boundaries:
  - `LegacyIcpReferenceAligner`.
  - `LegacyParticlePoseAdapter`.
  - `LegacyFeatureReLOCAdapter`.
  - `RetainedSurfaceFrame`.
  - Keep legacy `PointImage` / `RangeImage` private inside adapters/backends.

## Rejected Paths Not To Repeat

Do not retry these as standalone efficiency paths without a materially stronger
equivalence model:

- Broad arbiter lifecycle/CV-chain guards.
- Accepted ordinal / cooldown / consecutive-bypass guard / broad accepted probe.
- Primary initializer override that prefers CV / surface priors after arbiter
  bypass.
- Backend/private guide-reference reuse and native-reference borrow/copy
  elision.
- Same-frame raycast geometry cache.
- Routine tracking-reference TSDF hard suppression.
- Final-fusion guide suppression.
- Async final-fusion lifecycle split with guide-only refresh.
- Synchronous prepared deferred final-fusion split using
  `LegacyOctreeTsdfBackend::prepareDeferredFusion()`.
- Reusable guide-only deferred final-fusion input.
- Tracking-reference TSDF as final mesh / deferred final mesh output path.
- Final deferred-flush-only cuts.
- Native moving `PointImage` coarse shortcut.
- Particle scratch/allocation micro-optimizations.
- Predicted-search-center-only combinations.
- Skip non-preferred ordered ICP as a target-level efficiency cut.
- Initial-geometry or coarse-initial fast accept.
- Primary coarse defer as default.

Key reason:

- These paths either gave back the runtime saving on controls, shifted cost into
  recovery / motion prior / reference / map update, or produced focused/control
  adjacent RT hits.

## Current Structural Read

The 2026-07-04 implementation pass executed the brainstormed candidate families
and found no safe default-ready `3s+` code candidate. Details are recorded in:

- `docs/planning/2026-07-04-tracking-v3-efficiency-implementation-results.md`

Excluded before coding:

- `prepareDeferredFusion()` for synchronous defer: already tested and rejected;
  it moves `PointImage` build / consistency / guide-state work back into the
  hot path.
- Same-frame reference reuse: current focused diagnostics have `304` reference
  rows for `300` frames, only `4` extra same-frame builds.
- Routine-cadence tracking-reference hard suppression: focused row has
  `132..133` supplemental updates, but earlier control evidence showed
  reference continuity / branch regressions when suppressing this class.

Implemented and rejected / held after measurement:

- Native primary initializer arbiter:
  - Focused `37.305s / 23.336s = 1.599x`, adjacent RT clean.
  - Useful but misses target as standalone.
- Final-fusion guide suppression:
  - Focused `36.800s / 23.305s = 1.579x`, adjacent RT clean.
  - `integrateFusionGuideUpdateSec` dropped to `0.000`; real structural cut,
    but still short of target.
- Native-primary plus final-guide suppression:
  - Focused fast path worked, but controls regressed.
  - `bareEquip01_upper` fell to V3 valid `150/300`, `relocSec=158.118`,
    and adjacent hit `151->152 @sourceIndex=352`,
    `5.865127mm / 3.707469deg`.
  - `bareEquip04_upper` also hit adjacent `296->297 @sourceIndex=497`,
    `5.448055mm / 3.623604deg`.
- Primary-coarse arbiter plus final-guide suppression:
  - Focused `32.013s / 23.371s = 1.370x`, adjacent RT clean.
  - Controls rejected it: `bareEquip02_lower` adjacent hit
    `185->186 @sourceIndex=386`, `9.695036mm / 6.477433deg`;
    `bareEquip03_upper` adjacent hit `66->67 @sourceIndex=267`,
    `2.167094mm / 1.275533deg`; `bareEquip01_upper` fell to V3 valid
    `148/300` and `252.294s`.
- Async final-fusion scheduling:
  - Focused `39.105s / 23.399s = 1.671x`.
  - Adjacent hit `295->296 @sourceIndex=496`,
    `1.937503mm / 4.438518deg`.

Current design gap:

- Remaining costs are not isolated duplicate calls.
- They are coupled lifecycle costs across:
  - tracking-reference TSDF integration and raycast reference,
  - guide/history refresh,
  - final-volume flush,
  - normal primary legacy particle initializer.

Next code change should only happen if it satisfies both:

- Removes a full lifecycle stage or introduces a V3-native replacement boundary.
- Has a clear equivalence argument and credible `3s+` focused-row saving before
  implementation.

## Next Useful Work

Prefer design work before more candidate coding.

Two viable larger boundaries:

1. V3-native primary initializer / reference boundary
   - Goal: preserve most arbiter savings without post-hoc guard stacking.
   - Must explain late legacy-step windows such as `296->297` and
     `bareEquip03_upper` branch windows.
   - Must avoid moving cost into legacy ICP, ReLOC, or recovery churn.

2. Deeper TSDF reference/fusion data-structure split
   - Goal: reduce total tracking-reference raycast/integration lifecycle cost
     without skipping updates or caching stale raycasts.
   - Must preserve guide/history continuity and final
     `TrackingV3OctreeTsdfFusionMesh.ply` output policy.

## Verification Commands

After C++ changes:

```powershell
git diff --check
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

Focused efficiency run:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --v3-config dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json --legacy-config SlamSample\algPara.json --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply
```

If a focused candidate is faster and acceptable, run `201_500` controls before
any 12-row matrix:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-201-500-controls --datasets bareEquip01_upper bareEquip02_lower bareEquip03_upper bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply
```

## 2026-07-09 Table-Flip Root Redesign

- Wrote `docs/planning/2026-07-09-tracking-v3-table-flip-root-redesign.md` as the root redesign plan after confirming the earlier `1.2x..1.5x` Phase 2m timing was feed-pacing-inflated.
- Core conclusion: stop micro-optimizing guide copies, `PointImage` construction, raycast order, or Phase 2m thresholds; replace the compatibility-era reference/fusion multiplexer with a single `TrackingReferenceMapService`.
- Next implementation sequence: service boundary first, split tracking reference from final fusion second, then implement a real resident CUDA TSDF/raycast backend that removes CPU legacy raycast from the hot path.
- Validation rule: all future speed claims must use `--legacy-feed-sleep-ms 0` and report `V3 runtimeRunSec / legacy runtimeRunNoFeedSleepSec`.

## 2026-07-09 09:41:32 Tracking V3 table-flip Phase C independent service

- Implemented independent `TrackingReferenceSurfaceMapService` so SlamSample / SlamInterface no longer route hot-path map updates through the `TrackingFusionSurfaceMap` reference/fusion multiplexer.
- Build passed: `git diff --check`, `cmake --build dist/build/x64-cuda --config Release --target TrackingV3ContractTest SlamSample`, and `dist/bin/Release/TrackingV3ContractTest.exe`.
- Focused smoke `bareEquip03_upper 301_600` improved from Phase A V3 runtime `23.797s` and Phase B `24.646s` to Phase C `19.977s..20.238s`.
- Paired no-sleep result: V3 runtime `20.238s`, legacy no-feed runtime `8.011s`, ratio `2.526x`; valid poses V3 `298/300`, legacy `269/300`.
- RT quality stayed visually/numerically close overall: direct mean `0.315mm / 0.124deg`, p95 `0.535mm / 0.450deg`; first adjacent hit `159->160 @ sourceIndex 460`, `4.186mm / 2.849deg`.
- Structural conclusion: final-fusion/multiplexer cost was reduced (`mapUpdateSec` about `8.909s -> 3.828s`), but the dominant remaining bucket moved to CPU legacy reference generation (`referenceSec=7.416s`, tracking-reference raycast requests `304`, raycastCall `2.585s`, raycastReferenceMap `1.480s`).
- CUDA finding: current `CudaTsdfSurfaceState::buildGuidedRaycastReference()` is still `NotImplemented`; only resident integration exists. Next CUDA work must implement resident guided raycast/reference output, not a host readback probe.

## 2026-07-09 11:45 Tracking V3 service hot-path cut

- Removed the native `PointImage` raycast-template cache candidate after the
  copy/move variants failed to show a credible end-to-end win. This avoids
  another legacy-container micro-optimization and keeps `PointImage` private to
  the legacy backend.
- Added service options `updatePointMapInHotPath` and
  `allowPointMapReferenceFallback`; both default to `false` in `SlamSample`
  and `SlamInterface`.
- New default behavior: the independent tracking-reference service does not
  maintain the compatibility point-map product in the accepted-frame hot path
  and does not silently fall back to point-map references.
- Verification passed:
  - `git diff --check`
  - `cmake --build dist/build/x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
  - `dist/bin/Release/TrackingV3ContractTest.exe`
- Residual search found no remaining cache symbols:
  `nativePointImageCache`, `raycastTemplateCache`,
  `lastAcceptedNativePointImage`, or `NATIVE_POINT_IMAGE_CACHE`.
- Machine-load caveat: the workstation was not idle. CPU samples were roughly
  `22%..32%`, and unrelated `slam-framework` Optuna / precision-evaluation
  jobs were running. Do not use the following short run as a final speed claim.
- Short functional smoke:
  - dataset/range: `bareEquip03_upper 301..340`
  - output root:
    `dist/tracking-v3-pointmap-hotpath-off-short-manual`
  - V3 runtime: `2.140s`
  - legacy no-feed runtime: `0.842s`
  - V3 mesh:
    `dist/tracking-v3-pointmap-hotpath-off-short-manual/bareEquip03_upper/301_340/v3/TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy mesh:
    `dist/tracking-v3-pointmap-hotpath-off-short-manual/bareEquip03_upper/301_340/legacy/FinalFusionFront.ply`
- Key service evidence from the short smoke:
  - `pointMapUpdateAttempts=0`
  - `pointMapUpdateSuccess=0`
  - `pointMapUpdateSkipped=40`
  - `pointMapFallbackAcquireSuccess=0`
  - `pointMapUpdateSec=0.000`
  - `trackingMapUpdateSec=0.354`
  - `trackingReferenceAcquireSec=0.685`
- RT short-smoke evidence:
  - common frames: `38`
  - direct mean/p95/max translation:
    `0.324985 / 0.534803 / 1.078543 mm`
  - direct mean/p95/max rotation:
    `0.192303 / 0.385802 / 0.717052 deg`
  - relative mean/p95/max translation:
    `0.225592 / 0.693224 / 0.882449 mm`
  - relative mean/p95/max rotation:
    `0.112504 / 0.400167 / 0.545993 deg`
- Current conclusion: the point-map compatibility hot stage has been
  structurally removed, but the target is still not achieved. The next
  meaningful cut must replace CPU legacy tracking-reference generation itself:
  resident TSDF integration plus true guided raycast/reference output, with
  CPU fallback disabled by default for benchmark candidates.

## 2026-07-09 CUDA resident reference occupancy result

- Rechecked machine load before CUDA timing: CPU samples were `71/32/40/33/45`
  and unrelated `slam-framework` Optuna / `SlamSample.exe` jobs were active, so
  new CUDA smoke timings are contaminated and must not be used as final speed
  claims.
- Fixed the resident CUDA reference contract from packed voxel cloud to ordered
  guide-shaped tensors with ordered pose, positions, normals, and validity.
- Functional smoke on `bareEquip03_upper 301..340` showed the ordered contract
  no longer fails at frame 2, but guide-point occupancy still produced only
  `16/40` V3 valid world poses.
- Image-space occupancy first-hit raycast was then tested and regressed to
  `7/40` valid world poses despite producing `141122` valid resident reference
  samples.
- Conclusion: the failure is semantic. Occupancy-only CUDA state cannot replace
  legacy TSDF guided raycast. Dense first-hit occupancy is now disabled by
  default behind `trackingV3.cudaTsdfSurfaceState.enableOccupancyFirstHitRaycast`.
- Next CUDA work must implement a real signed TSDF/truncation-band resident
  representation and guided zero-crossing raycast rather than further threshold
  tuning of occupancy first-hit output.

## 2026-07-09 CUDA resident signed TSDF smoke

- Implemented the first signed resident TSDF cut in `CudaTsdfSurfaceState`:
  device integration now accumulates normalized signed distance over a
  truncation band instead of occupancy-only weights, and guided reference
  generation uses zero crossing / near-zero TSDF fallback with gradient normals.
- Added runtime option
  `trackingV3.cudaTsdfSurfaceState.truncationDistanceMm`; the tested default is
  `1.0mm`.
- Preserved the rejected occupancy first-hit raycast only as a disabled
  diagnostic behind
  `trackingV3.cudaTsdfSurfaceState.enableOccupancyFirstHitRaycast=false`.
- Verification passed before smoke:
  - `git diff --check`
  - `cmake --build dist/build/x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
  - `dist/bin/Release/TrackingV3ContractTest.exe`
- Functional smoke:
  - dataset/range: `bareEquip03_upper 301..340`
  - output root:
    `dist/tracking-v3-cuda-signed-tsdf-reference-smoke-bareEquip03-301-340`
  - V3 valid world poses: `40/40`
  - legacy valid world poses: `35/40`
  - resident reference attempts/success/fallback: `40 / 39 / 1`
  - final resident reference valid samples: `159484`
- Short-run RT evidence:
  - common frames: `35`
  - direct mean/p95/max translation:
    `0.675597 / 1.197167 / 1.901352 mm`
  - direct mean/p95/max rotation:
    `0.390825 / 0.655257 / 1.017789 deg`
  - adjacent relative mean/p95/max translation:
    `0.428636 / 1.315768 / 1.376721 mm`
  - adjacent relative mean/p95/max rotation:
    `0.249850 / 0.767683 / 0.886443 deg`
  - no adjacent threshold hit at `2mm / 2deg`.
- Mesh paths for manual review:
  - V3:
    `D:\code\slam-refactor\dist\tracking-v3-cuda-signed-tsdf-reference-smoke-bareEquip03-301-340\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy:
    `D:\code\slam-refactor\dist\tracking-v3-cuda-signed-tsdf-reference-smoke-bareEquip03-301-340\legacy\FinalFusionFront.ply`
- Mesh summaries:
  - V3: `18,682 vertices / 35,112 faces / PCA 22.273 x 20.315 x 17.928 mm`
  - legacy: `20,297 vertices / 38,232 faces / PCA 26.642 x 20.231 x 18.202 mm`
- Timing caveat: machine-load checks still found unrelated `slam-framework`
  Optuna / `SlamSample.exe` work, so speed numbers are trend-only until rerun on
  an idle machine or under a clearly marked low-priority controlled run.
- Current conclusion: signed resident TSDF fixes the semantic failure of
  occupancy-only CUDA reference generation and is now the first CUDA path worth
  scaling to a longer no-feed comparison. It is not yet a final `<=1.5x` or
  `<=0.8x` speed claim.

## 2026-07-09 CUDA resident CV-only prior focused evidence

- Preserved the final-mesh journal path: per-frame CPU tracking-map hot updates
  stay off, while final mesh export can flush accepted frames once at finish.
- Focused row `bareEquip03_upper 301_600` with CUDA resident reference config
  and routine CV-only prior produced:
  - V3 `runtimeRunSec=14.298s`
  - legacy `runtimeRunNoFeedSleepSec=9.758s`
  - runtime no-feed ratio `1.465x`
  - V3 / legacy valid poses `300/300` vs `267/300`
  - common frames `267`
  - direct mean/p95/max `0.588890 / 0.977069 / 1.953869 mm`
  - adjacent relative mean/p95/max `0.273808 / 0.691684 / 1.755627 mm`
  - no adjacent `2mm / 2deg` threshold hit.
- Hot buckets from that focused row:
  - pipeline `totalSec=7.569s`
  - `coarseSec=0.123s`
  - `motionPriorSec=0.666s`
  - `referenceSec=0.842s`
  - `fineSec=2.672s`
  - `mapUpdateSec=0.868s`
  - `motionPriorNotifySec=1.350s`
  - input `producerLoadSec=14.028s`, `consumerWaitSec=6.448s`
- Conclusion: the initial `<=1.5x` target is reachable on this focused row,
  but the preferred `<=0.8x` target is not. Coarse is no longer the dominant
  bucket; the next work should separate source-loading timing from algorithm
  timing and then attack fine alignment / motion-prior notification / resident
  reference transfer.
- Machine-load caveat: CPU samples during this phase were around `54%..61%`
  with unrelated `slam-framework` Optuna/evaluation `SlamSample.exe` active.
  Treat timing as contaminated until rerun under idle or explicitly reserved
  machine resources.
- Config hygiene: made signed CUDA TSDF options explicit in both default and
  smoke configs:
  `enableOccupancyFirstHitRaycast=false`,
  `truncationDistanceMm=1.0`.

## 2026-07-09 CUDA signed TSDF r8 focused validation

- Ran one low-priority feed-neutral focused row while a background
  `slam-framework` job still existed but CPU samples were low (`4%..18%`).
- Output root:
  `dist/tracking-v3-cuda-signed-tsdf-reference-r8`.
- Source-inclusive speed did not meet target:
  - V3 `runtimeRunSec=40.639s`
  - legacy `runtimeRunNoFeedSleepSec=16.138s`
  - ratio `2.518x`
  - V3 `totalSec=49.014s`, legacy `totalSec=21.339s`
- The important timing correction is source-neutral:
  - V3 prefetch `producerLoadSec=40.199s`
  - V3 `consumerWaitSec=18.064s`
  - V3 `runtimeRunSourceNeutralSec ~= 22.575s`
  - source-neutral ratio vs legacy no-feed runtime `1.399x`
- RT/pose evidence:
  - V3 / legacy valid poses `300/300` vs `267/300`
  - common frames `267`
  - direct mean/p95/max `0.609488 / 1.015689 / 2.638993 mm`
  - adjacent mean/p95/max `0.304066 / 0.840566 / 2.485391 mm`
  - first adjacent hit `169->170 @ sourceIndex 470`,
    `2.485391mm / 1.548896deg`
- CUDA/service evidence:
  - `residentReferenceAttempts=302`
  - `residentReferenceSuccess=301`
  - `residentReferenceFallback=1`
  - `residentReferenceValid=159605`
  - `residentReferenceSec=4.851s`
  - `pointMapUpdateAttempts=0`
  - `trackingMapUpdateAttempts=0`
- Current conclusion:
  - Signed CUDA resident reference is functionally viable on this row.
  - It does not meet `0.8x`; source-inclusive ratio also does not meet `1.5x`.
  - Source-neutral algorithm-side ratio is about `1.399x`, so the historical
    "near 1.5x" result was not purely fake, but only after correcting for V3
    source wait.
  - Next implementation must reduce resident reference transfer/full-frame
    output, fine alignment, quality evaluation, and motion-prior notification.
- Harness change:
  - `TRACKING_V3_SMOKE_TIMING` now logs
    `runtimeRunSourceNeutralSec`, `inputProducerLoadSec`,
    `inputConsumerWaitSec`, and `totalSourceNeutralSec`.
  - `tools/run_slam_sample_dataset_matrix.py` now parses these fields and
    reports source-neutral runtime ratio beside the source-inclusive ratio.

## 2026-07-09 Quality hint source-neutral speed cut

- Added `SurfaceFrameQualityHint` to `SurfaceFrameDescriptor` and preserved it
  through `RetainedSurfaceFrame`.
- `SlamSample` now attaches the already-computed island-filtered valid count to
  each V3 smoke `SurfaceFrame`.
- `StaticFrameQualityEvaluator` uses the hint when present and falls back to
  the original tensor scan when absent. This removes a repeated full-frame
  positions/normals scan without changing thresholds.
- Verification passed:
  - `python -m py_compile tools\run_slam_sample_dataset_matrix.py`
  - `git diff --check`
  - `cmake --build dist/build/x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Short focused validation:
  - output root: `dist\tracking-v3-quality-hint-smoke-r10`
  - dataset/range: `bareEquip03_upper 301_340`
  - V3 / legacy valid poses: `40/40` vs `38/40`
  - V3 source-inclusive runtime: `1.664s`
  - V3 source-neutral runtime: `0.923s`
  - legacy no-feed runtime: `1.403s`
  - source-inclusive ratio: `1.186x`
  - source-neutral ratio: `0.658x`
  - V3 `qualitySec=0.000s`, down from r9 `0.118s`
  - pipeline `totalSec=0.901s`, down from r9 `1.648s`
  - RT direct mean/p95/max: `0.493297 / 1.031180 / 1.422760 mm`
  - RT adjacent mean/p95/max: `0.440110 / 1.178746 / 1.291231 mm`
  - no adjacent threshold hit.
- Interpretation:
  - On the 40-frame check, the corrected source-neutral runtime is now under
    the preferred `0.8x` target.
  - This is a structural duplicate-work removal, not parameter tuning.
  - The next gate is the longer `bareEquip03_upper 301_600` row, because r8
    still showed source-neutral `1.399x` before this cut.

## 2026-07-09 Quality hint long-row validation and motion-prior dedup check

- Long-row quality-hint validation:
  - output root: `dist\tracking-v3-quality-hint-long-r11`
  - dataset/range: `bareEquip03_upper 301_600`
  - V3 / legacy valid poses: `300/300` vs `267/300`
  - V3 `runtimeRunSec=12.506s`
  - V3 `runtimeRunSourceNeutralSec=6.629s`
  - legacy `runtimeRunNoFeedSleepSec=8.048s`
  - source-inclusive ratio `1.554x`
  - source-neutral ratio `0.824x`
  - V3 `qualitySec=0.000s`
  - pipeline `totalSec=6.495s`
  - direct mean/p95/max `0.573543 / 0.971982 / 4.000903 mm`
  - adjacent mean/p95/max `0.310250 / 0.912844 / 3.884751 mm`
  - first adjacent hit `159->160 @ sourceIndex 460`,
    `3.884751mm / 2.519005deg`
- Interpretation:
  - The long row is now very close to the preferred `0.8x` source-neutral
    target, but does not strictly meet it (`0.824x`).
  - Source-inclusive timing still does not meet `1.5x` because prefetch input
    wait remains in `runtimeRunSec`.
  - This is the best current long-row speed/quality tradeoff in this phase.
- Motion-prior retained-frame dedup validation:
  - output root: `dist\tracking-v3-motion-prior-dedup-long-r12`
  - V3 `runtimeRunSourceNeutralSec=6.935s`
  - legacy `runtimeRunNoFeedSleepSec=8.031s`
  - source-neutral ratio `0.864x`
  - `motionPriorNotifySec` improved from r11 `0.907s` to r12 `0.579s`
  - but `referenceSec` regressed `0.906s -> 1.228s` and
    `mapUpdateSec` regressed `0.851s -> 1.091s`
  - overall source-neutral runtime regressed versus r11.
- Decision:
  - Treat the motion-prior dedup as not proven by current long-row evidence.
  - Do not use r12 as the headline result.
  - Keep the quality-hint cut as the proven structural speed improvement.
  - Next work should target resident reference transfer/output shape and fine
    alignment cost, where r11 still spends `referenceSec=0.906s` and
    `fineSec=2.754s`.

## 2026-07-09 Fine aligner single-pass ordered sample cut

- Implemented a structural fine-alignment cleanup in
  `src/TrackingV3/Align/PriorPoseFineAligner.cpp`:
  `collectOrderedProjectiveSamples()` now traverses the ordered current image
  once, stores valid finite candidates, and then applies the same deterministic
  candidate stride. The previous path traversed the ordered image once to count
  candidates and a second time to collect the sampled candidates.
- This is not parameter tuning: `maxSourcePoints`,
  `legacyProjectiveStridePx`, correspondence radius, residual gates, and all
  adoption thresholds are unchanged.
- Verification passed after the code change:
  - `git diff --check`
  - `cmake --build dist/build/x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Short 40-frame smoke, output root
  `dist\tracking-v3-fine-sample-singlepass-smoke-r13`:
  - machine caveat: unrelated `slam-framework` Optuna/evaluation process was
    active; CPU samples before the run were `40%, 35%, 40%`
  - V3 `runtimeRunSourceNeutralSec=0.768s`
  - prior r10 V3 `runtimeRunSourceNeutralSec=0.923s`
  - V3 pipeline `totalSec=0.750s`, down from r10 `0.901s`
  - V3 `fineSec=0.306s`, down from r10 `0.406s`
  - V3 `referenceSec=0.112s`, down from r10 `0.122s`
  - V3 / legacy valid poses `40/40` vs `37/40`
  - adjacent RT mean/p95/max `0.435589 / 1.259773 / 1.307496 mm`
  - no adjacent `2mm / 2deg` threshold hit.
- Long 300-frame validation, output root
  `dist\tracking-v3-fine-sample-singlepass-long-r14`:
  - run launched as `BelowNormal` priority to reduce interference with the
    user's background `slam-framework` SLAM job
  - CPU samples before run were low: `9%, 5%, 10%, 9%, 6%`
  - V3 `runtimeRunSec=11.782s`
  - V3 `runtimeRunSourceNeutralSec=5.879s`
  - legacy `runtimeRunNoFeedSleepSec=9.505s`
  - source-inclusive runtime ratio `1.240x`
  - source-neutral runtime ratio `0.619x`
  - V3 `totalSourceNeutralSec=8.811s`
  - legacy `totalNoFeedSleepSec=10.785s`
  - total source-neutral ratio including mesh extraction/export `0.817x`
  - V3 / legacy valid poses `300/300` vs `266/300`
  - V3 pipeline `totalSec=5.755s`, down from r11 `6.495s`
  - V3 `fineSec=2.187s`, down from r11 `2.754s`
  - V3 `referenceSec=0.897s`, essentially flat vs r11 `0.906s`
  - V3 `mapUpdateSec=0.817s`, down from r11 `0.851s`
  - V3 `motionPriorNotifySec=0.870s`, down from r11 `0.907s`
  - RT direct mean/p95/max `0.575255 / 1.003656 / 2.437309 mm`
  - RT adjacent mean/p95/max `0.276082 / 0.719038 / 1.724250 mm`
  - no adjacent `2mm / 2deg` threshold hit.
- Current conclusion:
  - The algorithm-side source-neutral runtime has crossed the preferred
    `0.8x legacy` target on the focused long row: `0.619x`.
  - The source-inclusive harness runtime is within the initial `1.5x` gate:
    `1.240x`, but it still includes V3 source/prefetch wait and is therefore
    not the clean algorithm metric.
  - If final mesh extraction/export is included in total source-neutral time,
    the row is `0.817x`, slightly above the preferred `0.8x`; this is now the
    next structural target if the benchmark definition includes export.
  - RT did not show a large instability regression versus legacy on this row;
    adjacent relative RT stayed below the `2mm / 2deg` diagnostic threshold.
- Mesh paths for manual review:
  - V3:
    `D:\code\slam-refactor\dist\tracking-v3-fine-sample-singlepass-long-r14\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - legacy:
    `D:\code\slam-refactor\dist\tracking-v3-fine-sample-singlepass-long-r14\bareEquip03_upper\301_600\legacy\FinalFusionFront.ply`
- Next optimization direction:
  - If the success metric remains algorithm-side tracking runtime, broaden
    validation from this focused row to additional built-in `SlamSample` rows.
  - If the success metric includes total finish/export time, target V3 final
    mesh extraction first: r14 spends `meshExtractSec=2.797s` versus legacy
    `meshExtractSec=0.140s`.
  - The largest remaining tracking buckets after r14 are
    `fineSec=2.187s`, `referenceSec=0.897s`, `motionPriorNotifySec=0.870s`,
    and `mapUpdateSec=0.817s`.

## 2026-07-09 V3 final mesh export split

- Implemented a benchmark-only separation between Tracking V3 core runtime and
  final TSDF mesh extraction/export:
  - `SlamSample/SlamSample.cpp` now records V3 mesh timing as
    `meshExtractSec`, `meshServiceExtractSec`, `meshPcaSummarySec`, and
    `meshExportSec`.
  - `tools/run_slam_sample_dataset_matrix.py` now accepts
    `--skip-v3-tsdf-mesh`, which sets
    `SLAM_SAMPLE_EXPORT_TRACKING_V3_TSDF_MESH=0` only for V3 runs.
  - The default remains mesh export enabled, so visual PLY review is preserved
    unless the matrix benchmark explicitly requests the pure tracking path.
- r15 short diagnostic with mesh enabled, output root
  `dist\tracking-v3-mesh-timing-split-smoke-r15`:
  - row: `bareEquip03_upper 301_340`
  - V3 `runtimeRunSourceNeutralSec=0.755s`
  - V3 `meshExtractSec=0.429s`
  - V3 `meshServiceExtractSec=0.429s`
  - V3 `meshPcaSummarySec=0.000s`
  - V3 `meshExportSec=0.006s`
  - legacy `runtimeRunNoFeedSleepSec=1.052s`
  - legacy `meshExtractSec=0.023s`
  - conclusion: V3 final mesh overhead is in
    `trackingReferenceService.extractFinalMesh()`, not PCA summary or PLY
    writing.
- r16 short validation with `--skip-v3-tsdf-mesh`, output root
  `dist\tracking-v3-skip-mesh-smoke-r16`:
  - V3 `runtimeRunSec=1.358s`
  - V3 `runtimeRunSourceNeutralSec=0.779s`
  - V3 `inputConsumerWaitSec=0.579s`
  - V3 `meshExtractSec=0.000s`
  - V3 `meshServiceExtractSec=0.000s`
  - V3 `meshPcaSummarySec=0.000s`
  - V3 `meshExportSec=0.000s`
  - V3 `totalSec=1.457s`
  - V3 `totalSourceNeutralSec=0.877s`
  - legacy `runtimeRunNoFeedSleepSec=1.046s`
  - legacy `totalNoFeedSleepSec=1.629s`
  - RT common frames `38`; direct mean/max
    `0.492881 / 1.486273 mm`; adjacent max `1.243658 mm`; no adjacent
    threshold hit.
- r17 long validation with `--skip-v3-tsdf-mesh`, output root
  `dist\tracking-v3-skip-mesh-long-r17`:
  - machine caveat: unrelated background `slam-framework` job was still
    active; CPU samples before the run were `17%, 16%, 11%, 62%, 88%`; treat
    this run as load-contaminated and rerun when idle before a final speed
    claim.
  - V3 `runtimeRunSec=13.729s`
  - V3 `runtimeRunSourceNeutralSec=6.606s`
  - V3 `inputConsumerWaitSec=7.123s`
  - V3 mesh extract/service/PCA/export seconds were all `0.000s`
  - V3 `totalSec=13.837s`
  - V3 `totalSourceNeutralSec=6.714s`
  - legacy `runtimeRunNoFeedSleepSec=11.558s`
  - legacy `totalNoFeedSleepSec=14.600s`
  - harness ratio `0.948x`
  - source-neutral runtime ratio `0.572x`
  - total source-neutral ratio `0.460x`
  - V3 / legacy valid poses `299/300` vs `266/300`; V3 missing
    `frameId=176`, `sourceIndex=476`, which is also absent from legacy valid
    poses on this row.
  - direct mean/p95/max `0.552853 / 0.966560 / 2.466376 mm`
  - adjacent mean/p95/max `0.271618 / 0.650675 / 1.916769 mm`
  - no adjacent `2mm / 2deg` threshold hit.
- Current conclusion:
  - For pure tracking efficiency, mesh skipping is an output-scope cleanup, not
    an algorithm parameter change.
  - r17 indicates the total source-neutral benchmark can clear the preferred
    `0.8x legacy` target when the visual mesh path is excluded, but the run is
    load-contaminated and should be repeated under idle conditions before it is
    treated as final acceptance evidence.
  - When visual quality review is required, do not pass `--skip-v3-tsdf-mesh`;
    use the mesh-enabled r14/r15 style run and provide the V3
    `TrackingV3OctreeTsdfFusionMesh.ply` path plus legacy `FinalFusionFront.ply`.

## 2026-07-09 r18 long rerun invalidated by legacy exit hang

- r18 attempted to repeat the long `bareEquip03_upper 301_600` mesh-skipped validation under `BelowNormal` runner priority, output root `dist\tracking-v3-skip-mesh-long-r18`.
- Machine caveat was worse than r17: CPU samples before the run were `44%, 26%, 34%, 45%, 45%`, with the unrelated `slam-framework` Optuna/evaluation process and a `slam-framework` `SlamSample.exe` still active.
- V3 completed successfully:
  - `runtimeRunSec=13.389s`
  - `runtimeRunSourceNeutralSec=6.516s`
  - `inputConsumerWaitSec=6.872s`
  - mesh extract/service/PCA/export all `0.000s`
  - valid poses `300/300`
- Legacy is not comparable in r18:
  - the process hit the 300s matrix timeout;
  - it had already written `FinalFusionFront.ply` and logged `PLY_EXPORT_SUMMARY`;
  - the last log position shows it reached `FusionAlgoManagerTeeth::release begin` but did not reach `release finished`, `LEGACY_WORLD_POSE_SUMMARY_JSON`, or `SLAM_SAMPLE_LEGACY_TIMING`.
- Conclusion: r18 is useful only as a V3 mesh-skip smoke (`300/300`, no V3 mesh cost). It must not be used for speed ratio or RT comparison because legacy did not produce timing/pose diagnostics.
- Current accepted long-row comparison remains r17 for mesh-skip evidence, with the caveat that r17 was load-contaminated but did complete both V3 and legacy. For final acceptance, rerun when the machine is actually idle or extend the process timeout while keeping the same algorithm/config parameters.

## 2026-07-09 r20 default-off accepted particle confirmation cut

- User correction accepted: final mesh extraction is not Tracking core. Speed reporting now separates:
  - feed sleep: excluded via `--legacy-feed-sleep-ms 0`;
  - V3 final TSDF mesh extraction/export: excluded for pure Tracking timing via `--skip-v3-tsdf-mesh`;
  - visual checks: require mesh-enabled runs and user-visible PLY paths.
- Implemented a structural retry-cost cut:
  - added `trackingV3.pipeline.confirmAcceptedLowObservableLegacyIcpWithParticlePrior`;
  - default is `false`;
  - old accepted-low-observable legacy-ICP particle confirmation remains available as an explicit config switch;
  - default particle-prior retry now serves real alternative-hypothesis recovery instead of accepted-result speculation.
- Touched files:
  - `src/TrackingV3/Pipeline/BasicTrackingPipeline.h`
  - `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
  - `SlamSample/SlamSample.cpp`
  - `src/Interface/SlamInterface.cpp`
- Verification:
  - `git diff --check` passed.
  - `cmake --build dist/build/x64-cuda --config Release --target SlamSample` passed.
- r20 validation:
  - Output root: `dist\tracking-v3-alt-bareEquip04-000-300-r20-skipmesh`
  - Command used `--legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh`.
  - Machine was not idle: background `slam-framework` jobs were active; pre-run CPU samples were `40%, 39%, 26%, 26%, 42%`.
  - V3 `runtimeRunSourceNeutralSec=9.927s`.
  - Legacy `runtimeRunNoFeedSleepSec=8.159s`.
  - Corrected pure-Tracking ratio: `1.217x`.
  - This clears the initial `1.5x` target on this row but not the preferred `0.8x` ambition.
  - V3/legacy valid poses: `287/301` vs `275/301`, common valid `269`.
  - Adjacent RT mean/p95/max: `0.430533 / 1.137126 / 1.905510 mm`, `0.115976 / 0.795008 / 1.350983 deg`.
  - No adjacent `2mm / 2deg` threshold hit.
  - Direct RT offset remains large, but user has visually accepted the r19 mesh for the same row, so do not reject this row solely from direct RT.
- r20 cost shape:
  - `TRACKING_V3_PIPELINE_RUNTIME_SUMMARY`: `frames=301`, `referenceBuilds=315`, `coarseCalls=45`, `fineCalls=376`, `totalSec=9.803`.
  - Buckets: `motionPriorSec=1.323`, `referenceSec=1.125`, `coarseSec=0.570`, `fineSec=4.299`, `mapUpdateSec=0.909`, `motionPriorNotifySec=1.123`.
  - CSV retry diagnostics: `rows=376`, `uniqueFrames=301`, `extraAttempts=75`, `particleRetryAttempted=71`, `particleRetryAccepted=0`, `primaryAcceptedButParticleRetried=3`.
- Current conclusion:
  - Keep this cut as a clean default-path simplification.
  - Remaining work should target repeated recovery attempt topology, especially particle-prior retries that accept nothing on r20, plus fine alignment cost.
  - Do not return to mesh extraction as the Tracking bottleneck; keep it as a separate output-layer topic.

## 2026-07-09 r21-r28 retained-notify and budget follow-up

- Follow-up goal:
  - After r20, `motionPriorNotifySec=1.123s` was a real secondary cost.
  - Tested whether the already retained accepted frame could be reused when notifying the motion-prior provider, avoiding duplicate `retainSurfaceFrame()` work.
- Implemented but kept experimental:
  - added retained-frame overloads for `SurfacePoseProvider::notifyFrameAccepted()` and `MotionPriorEstimator::notifyFrameAccepted()`;
  - added `trackingV3.pipeline.reuseRetainedFrameForMotionPriorNotify`, now default `true` after r29 visual acceptance;
  - when enabled, pipeline can pass `lastAcceptedFrame_` / pending recovery retained frame into the motion-prior notify path;
  - the old `SurfaceFrame` notify path remains available by setting the option to `false` for A/B verification.
- Speed evidence:
  - r22/r25 showed the expected cost movement: `motionPriorNotifySec` dropped from roughly `1.1s` to `0.17s..0.19s`.
  - r25 source-neutral ratio reached `0.921x` on `bareEquip04_upper 000_300`, but strict adjacent RT exceeded the `2mm` gate (`206->207`, `2.679440mm`).
- Quality conclusion:
  - Correction after user visual-QA reminder: strict adjacent RT is not a hard reject in the current efficiency phase. Mesh visual acceptance is the primary quality gate; RT is used to explain and prioritize inspection points.
  - r22/r25 should be classified as "speed benefit proven, exact mesh visual acceptance still missing", not as a failed optimization solely from the adjacent RT line.
  - r29 mesh-enabled rerun provided the missing visual artifact:
    - V3: `D:\code\slam-refactor\dist\tracking-v3-retained-notify-meshcheck-bareEquip04-000-300-r29\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
    - legacy: `D:\code\slam-refactor\dist\tracking-v3-retained-notify-meshcheck-bareEquip04-000-300-r29\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`
  - User visually confirmed the r29 V3 mesh has no issue.
  - r29 source-neutral Tracking ratio was `1.130x` (`9.286s` V3 vs `8.220s` legacy no-feed), with V3 valid `290/301` vs legacy `274/301`.
  - Decision: promote retained-notify to the default path. Adjacent RT excursions remain diagnostics, not rejection criteria, once the mesh is visually accepted.
- Rejected recovery-block budget:
  - r21/r22/r27 tested `budgetParticlePriorRetryByRecoveryBlock`.
  - It did not provide a clean quality/speed tradeoff and could increase fine attempts or create adjacent RT hits.
  - The recovery-block budget state and default-path behavior were removed; no default code path depends on it.
- Timing caveat:
  - r26-r28 were run while the machine was not idle; CPU samples after r28 were `56%, 62%, 66%, 52%, 63%`, with an unrelated `slam-framework` `SlamSample.exe` active.
  - Treat r26-r28 strict RT and timing as load-contaminated diagnostics, not final acceptance evidence.
- Current code stance:
  - keep `confirmAcceptedLowObservableLegacyIcpWithParticlePrior=false` as the accepted default simplification from r20;
  - keep `reuseRetainedFrameForMotionPriorNotify=true` as the accepted default after r29 visual confirmation, with the config switch retained for explicit A/B disabling;
  - do not keep recovery-block budget as an active option;
  - next optimization should return to structural fine-attempt topology, not parameter tuning.


## 2026-07-09 r30-r32 default retained-notify validation

- Backup commit created before this validation: `2714975 perf(tracking-v3): 默认复用 retained motion prior 通知`.
- r30 default-path smoke confirmed the committed default logs `reuseRetainedFrameForMotionPriorNotify=true` on `bareEquip04_upper 000_300`.
  - V3 source-neutral runtime `8.720s`, legacy no-feed runtime `10.223s`, ratio `0.853x`.
  - `motionPriorNotifySec=0.183s`, confirming the retained notify cost cut remains active in the default path.
- r31 pure-Tracking controls (`--skip-v3-tsdf-mesh`) showed two classes:
  - Healthy rows: `bareEquip03_upper 000_300` ratio `0.768x`, `bareEquip04_upper 000_300` ratio `0.984x`.
  - Attempt-explosion rows: `bareEquip01_upper 000_300` ratio `2.498x` with `fineCalls=688` / `coarseCalls=229`; `bareEquip02_lower 000_300` ratio `6.353x` with `fineCalls=1147` / `coarseCalls=526`.
- r32 generated mesh-enabled visual check outputs for rows with large RT offsets:
  - `bareEquip01_upper`: `dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - `bareEquip02_lower`: `dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - `bareEquip03_upper`: `dist\tracking-v3-default-retained-notify-meshcheck-controls-r32\bareEquip03_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Current conclusion: retained-notify is accepted as a default cost cut. The next optimization target is repeated recovery/fine/coarse attempt topology on `bareEquip01_upper` and `bareEquip02_lower`, with mesh visual QA used before treating RT offset as a quality failure.
- Detailed report: `docs/planning/tracking-v3-retained-notify-r30-r32-validation.md`.

## 2026-07-10 r32 visual confirmation

- User visually reviewed all three r32 V3 meshes and reported no issue:
  - `bareEquip01_upper 000_300`
  - `bareEquip02_lower 000_300`
  - `bareEquip03_upper 000_300`
- The large direct/adjacent RT differences on these rows are therefore diagnostic differences, not visible mesh-quality failures.
- Keep retained-notify enabled by default.
- The next optimization target is now unambiguous: reduce repeated recovery/fine/coarse attempt expansion on `bareEquip01_upper` and `bareEquip02_lower`.
- Do not reopen strict adjacent-RT chasing unless a future change creates a visible reconstruction regression.
