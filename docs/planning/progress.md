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

## 2026-07-10 r31 recovery / fine / coarse structural analysis

- Confirmed the latest documentation backup commit is `348d965 docs(tracking-v3): 记录 retained-notify 控制组验证`; tracked worktree was clean before this analysis.
- Parsed r31 V3 runtime summaries, per-frame pose diagnostics, coarse attempt timing, fine sub-route timing, and matching legacy logs.
- Persistent failure tails are the structural trigger:
  - `bareEquip01_upper`: rejected tail `218..301`; dominant frames execute `4` or `6` fine calls.
  - `bareEquip02_lower`: rejected tail `102..301`; `78` frames execute `4` fine calls and `120` execute `6`.
- Slow-row cost concentration:
  - 01 motion prior + coarse + fine: `24.356s / 27.478s` (`88.6%`).
  - 02 motion prior + coarse + fine: `56.396s / 59.190s` (`95.3%`).
- Recovery yield is effectively zero:
  - particle retry accepted `1/87` on 01 and `0/202` on 02;
  - ReLOC accepted `0/85` and `0/201`;
  - ReLOC direct time is only `0.005s / 0.012s`, so the hotspot is the full branch matrix executed before ReLOC.
- Fine-route waste is measurable:
  - 01 legacy projective + legacy ICP consumed `8.803s`, with projective selected `0` times and legacy ICP selected `4`.
  - 02 consumed `19.886s`, with projective selected `0` times and legacy ICP selected `6`.
- Root cause is architectural: `runPoseAttempt` combines candidate creation with complete coarse/fine execution; every recovery branch can also run an alternate-prior fine evaluation. Persistent lost frames replay this topology against a stale accepted map.
- Next implementation should introduce row-level attempt identity, a shared per-frame tracking context, fine-only legacy rescue, progressive route escalation, and an explicit Healthy/Recovering/Lost lifecycle. Do not add thresholds or another retry budget.
- Detailed report: `docs/planning/tracking-v3-r31-recovery-fine-coarse-structural-analysis.md`.

## 2026-07-10 r33-r35 recovery topology implementation

- Added row-level fine diagnostics:
  - `attemptKind`
  - `attemptKindName`
  - `parentAttemptKind`
  - `alternatePriorHypothesis`
- r33 rejected shared-primary-coarse plus legacy-only rescue:
  - output `dist\tracking-v3-recovery-shared-coarse-r33`;
  - valid poses fell to `114/301` on 01 and `28/301` on 02;
  - evidence showed the old legacy rescue was a composite route, not a pure legacy-ICP fallback.
- r34 restored independent recovery coarse but retained legacy-only fine:
  - output `dist\tracking-v3-explicit-legacy-rescue-r34`;
  - pose coverage remained `114/28`;
  - legacy-only requested-route behavior was removed.
- Removed the unused fine-route enum/field after the experiment; actual ordered/projective/legacy execution remains visible in existing diagnostics.
- Implemented r35 accepted-state lost episode:
  - first recoverable failure keeps full escalation;
  - continuing lost frames execute one primary attempt only;
  - no threshold, dataset exception, or retry budget was added.
- r35 structural evidence, output `dist\tracking-v3-lost-episode-r35`:
  - 01 fine `688 -> 336`, with `287/301` frames at one fine row;
  - 02 fine `1147 -> 358`, with `279/301` frames at one fine row;
  - 02 coarse `526 -> 279`;
  - suppressed lost-episode escalations: `187 / 194`.
- r35 pose coverage:
  - 01 `112/301`, below r31 `216/301`, requires mesh visual review;
  - 02 `102/301`, close to r31 `100/301`.
- Build and contract verification passed after cleanup:
  - `git diff --check`
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Timing is not yet valid:
  - unrelated `D:\code\slam-framework` 12-hour Optuna/SLAM loop is active;
  - CPU sample min/avg/max `20.8% / 28.5% / 42.9%`;
  - r35 input loading time nearly doubled, so do not compare r35 wall time to r31/legacy.
- Next:
  - wait for an idle measurement window;
  - run mesh-enabled 01/02 and provide PLY paths;
  - run feed-neutral, mesh-skipped four-row controls for final ratio evidence.

## 2026-07-10 r36 visual rejection and r40 corrected validation

- User visually rejected r36:
  - `bareEquip01_upper` stopped after a short tracking segment;
  - `bareEquip02_lower` missed roughly the final one sixth.
- Root validation mistake:
  - accepted r32 used
    `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cuda-resident-reference-smoke.json`;
  - r36 used `SlamSample\algPara.json`;
  - these configurations select different primary coarse/LK/reference
    architectures.
- A same-config run with the CPU build was invalid:
  - `compiledWithCuda=false`;
  - resident TSDF state returned `DeviceUnavailable`;
  - only the bootstrap frame survived.
- Rebuilt the current source from `dist\build\x64-cuda` and reran the contract
  test successfully.
- r39 retained one forced-particle retry on every continuing-lost frame:
  - 01 `301/301`, fine `324`;
  - 02 `98/301`, fine `758`;
  - 02 executed `200` continuing-lost particle retries and accepted none.
- r40 removed repeated lost-tail particle escalation while retaining the
  primary alternate-prior hypothesis over the shared reference/coarse context.
- r40 result:
  - 01 valid `301/301`, fine `307`, coarse `7`, pipeline `4.721s`,
    mesh `86,563 / 164,766`;
  - 02 valid `98/301`, fine `535`, coarse `212`, pipeline `23.630s`,
    mesh `44,607 / 84,271`.
- 02 versus r39:
  - fine `758 -> 535` (`-29.4%`);
  - coarse `333 -> 212` (`-36.3%`);
  - pipeline `38.702s -> 23.630s` (`-38.9%`);
  - valid-pose distribution and mesh scale unchanged.
- 02 versus visually accepted r32:
  - fine `1151 -> 535` (`-53.5%`);
  - mesh scale remains close: r32 `44,691 / 84,416`, r40
    `44,607 / 84,271`.
- r40 PLYs pending user visual confirmation:
  - `dist\tracking-v3-lost-primary-alternate-cuda-meshcheck-r40\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - `dist\tracking-v3-lost-primary-alternate-cuda-meshcheck-r40\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Do not claim the final V3/legacy ratio until the meshes are accepted and
  both paths are rerun in the same idle, no-feed measurement window.

## 2026-07-11 r42-r45 lost-anchor fast-reject validation

- Background load caveat:
  - Validation was run while an unrelated `D:\code\slam-framework\dist\bin\Release\SlamSample.exe` was active.
  - R43/R44/R45 CPU samples were not fully idle; treat absolute seconds as load-contaminated, but same-window V3/legacy ratios are still useful.
- r42 baseline after once-per-lost-episode recovery escalation:
  - `bareEquip01_upper 000_300`: V3 `299/301`, legacy `275/301`, source-neutral ratio `0.743x`; mesh scale `90,841 / 172,029` vs legacy `77,120 / 144,693`.
  - `bareEquip02_lower 000_300`: V3 `100/301`, legacy `159/301`, source-neutral ratio `3.152x`; runtime dominated by stale-anchor lost recovery with `lostRecoveryEscalationsSuppressed=198`, `coarseCalls=209`, `fineCalls=520`, `motionPriorSec=8.047`, `fineSec=9.198`, `coarseSec=5.557`.
- First fast-reject attempt r43:
  - Marked the lost anchor exhausted immediately after the first full escalation still failed.
  - It cut repeated work sharply but was too aggressive:
    - `bareEquip01_upper`: V3 valid fell to `215/301`, source-neutral ratio `0.902x`, mesh `60,617 / 114,314`.
    - `bareEquip02_lower`: V3 valid fell to `51/301`, source-neutral ratio `1.872x`, mesh `23,499 / 44,096`.
  - Conclusion: reject this exact gate; it proves the speed lever exists but it truncates useful later recovery.
- Corrected fast-reject gate r44:
  - Moved exhaustion marking to the first suppressed frame, allowing one extra primary attempt after the full escalation.
  - `bareEquip02_lower`: V3 `100/301`, source-neutral ratio `1.438x`, mesh `44,637 / 84,367`; the original 1.5x target was met for this row.
  - `bareEquip01_upper`: V3 `213/301`, source-neutral ratio `0.884x`, mesh `60,551 / 114,291`; still too much truncation relative to r42 `299/301`.
  - Conclusion: not default-acceptable because 01 quality/coverage regressed.
- R44 diagnostic finding:
  - 01 has short lost episodes around frames 200/218 where continued attempts later recover the sequence; fast-rejecting those episodes cuts off the remainder of the scan.
  - 02 has a long same-anchor tail after frame 101 where repeated work remains unproductive; this is the intended fast-reject target.
- Narrowed fast-reject gate r45:
  - Requires the same lost anchor to accumulate `kLostRecoveryFastRejectMinSuppressedFrames=3` suppressed continuing-lost frames before entering lightweight fast reject.
  - Contract test now verifies that frames 704-706 still run the bounded primary path, while frame 707 fast-rejects without new fine alignment.
  - Verification passed:
    - `git diff --check`
    - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
    - `dist\bin\Release\TrackingV3ContractTest.exe`
  - R45 evidence:
    - `bareEquip01_upper`: V3 `216/301`, legacy `275/301`, source-neutral ratio `0.935x`, mesh `61,893 / 116,711`; speed is excellent but coverage still does not recover to r42/r40 quality.
    - `bareEquip02_lower`: V3 `100/301`, legacy `82/301`, source-neutral ratio `1.292x`, mesh `44,662 / 84,439`; this row meets the 1.5x target and is faster than r44.
- Current conclusion:
  - The stale-anchor fast-reject is structurally valid for long lost tails and solves the original 02 runtime explosion: `coarseCalls` drops from r42 `209` to r45 `14`, and `fineCalls` from r42 `520` to r45 `137`.
  - It is not yet safe as a default because even the narrowed gate still truncates 01 after frame 217 versus r42 `299/301`.
  - Do not commit/promote this gate without either visual acceptance for the shorter 01 mesh or an additional structural recovery condition that distinguishes short recoverable lost episodes from true long stale-anchor tails.
- R45 mesh paths for possible visual review:
  - V3 01: `D:\code\slam-refactor\dist\tracking-v3-lost-fastreject-cuda-feedneutral-r45\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - Legacy 01: `D:\code\slam-refactor\dist\tracking-v3-lost-fastreject-cuda-feedneutral-r45\bareEquip01_upper\000_300\legacy\FinalFusionFront.ply`
  - V3 02: `D:\code\slam-refactor\dist\tracking-v3-lost-fastreject-cuda-feedneutral-r45\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - Legacy 02: `D:\code\slam-refactor\dist\tracking-v3-lost-fastreject-cuda-feedneutral-r45\bareEquip02_lower\000_300\legacy\FinalFusionFront.ply`
- Next recommended direction:
  - Keep the diagnostics fields and runtime counters.
  - Do not promote the current fast-reject gate to production default yet.
  - Follow-up correction: reverting all lost-tail structure was wrong. The
    quality-preserving piece is r40/r42 bounded recovery: each lost episode may
    run one full recovery escalation, then continuing-lost frames keep the
    primary shared-context path plus alternate-prior hypothesis without
    repeating legacy rescue / TSDF retry / forced-particle retry.
  - The unsafe piece is r43-r45 fast-reject, which skips later tracking work and
    truncates short recoverable episodes. Do not promote that branch unless a
    future state-machine reacquisition path can prove visual quality.

## 2026-07-11 bounded recovery restored after fast-reject rollback

- Root cause of the apparent regression:
  - I removed the safe bounded-recovery structure together with the unsafe
    fast-reject branch.
  - That returned `bareEquip01_upper 000_300` to the older r31-like behavior
    (`216/301` valid) even with `enableLostRecoveryFastReject=false`.
  - Therefore the failure was not "fast-reject option leakage"; it was an
    over-broad rollback that discarded the r40/r42 recovery topology.
- Code correction:
  - Restored `lostRecoveryEpisodeFrameCount`,
    `lostRecoveryEscalationAllowedCount`, and
    `lostRecoveryEscalationSuppressedCount` diagnostics.
  - Restored one `lostRecoveryEscalationAnchorFrameId_` state field.
  - Restored bounded recovery ordering:
    - non-lost or first lost-episode frame: full recovery escalation;
    - continuing lost frame on the same anchor: suppress repeated full
      escalation, leaving primary/shared-context attempts and alternate-prior
      hypothesis;
    - no fast-reject early return and no exhausted-anchor state.
  - Kept attempt-kind diagnostic columns in `TrackingV3PoseDiagnostics.csv`.
- Verification passed:
  - `git diff --check`
  - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- R42-config focused smoke, background load noted:
  - A separate `D:\code\slam-framework\dist\bin\Release\SlamSample.exe` was
    still running, using about `10GB` working set.
  - CPU samples before 01: `13.2%`, `17.5%`, `0.5%`.
  - CPU samples before 02: `13.0%`, `50.8%`, `50.6%`.
- `bareEquip01_upper 000_300` result:
  - Output root:
    `dist\tracking-v3-bounded-recovery-r42config-smoke\bareEquip01_upper\000_300\v3`
  - V3 valid poses recovered to `301/301`, better than r42 `299/301` and far
    above the accidental rollback `216/301`.
  - Runtime: pipeline `4.579s`, source-neutral run `4.735s`,
    total source-neutral `7.819s`.
  - Attempts: coarse `7`, fine `323`, map updates `301`.
  - Mesh: `86,620 / 164,868`, PLY:
    `D:\code\slam-refactor\dist\tracking-v3-bounded-recovery-r42config-smoke\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- `bareEquip02_lower 000_300` result:
  - Output root:
    `dist\tracking-v3-bounded-recovery-r42config-smoke\bareEquip02_lower\000_300\v3`
  - V3 valid poses stayed at `100/301`, matching the long-lost-tail quality
    shape from r42/r45.
  - Runtime: pipeline `25.005s`, source-neutral run `25.159s`,
    total source-neutral `26.181s`.
  - Lost recovery counters: frames `200`, escalations allowed `1`,
    escalations suppressed `198`.
  - Attempts: coarse `209`, fine `517`; this is still the main remaining
    bottleneck for row 02.
  - Mesh: `44,665 / 84,396`, PLY:
    `D:\code\slam-refactor\dist\tracking-v3-bounded-recovery-r42config-smoke\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Current conclusion:
  - Bounded recovery should stay: it restores the recoverable 01 segment and
    avoids repeating full recovery escalation in the 02 stale-anchor tail.
  - Fast-reject should remain rejected: it can meet `<=1.5x` on 02 but cuts off
    01 after frame 217.
  - The next optimization is not another threshold retry. The remaining
    structural cost is that 02 still runs primary coarse/fine on every
    continuing-lost frame after the only useful escalation has already failed.
    That needs a proper `Lost` / reacquisition state, not an early reject that
    silently truncates potentially recoverable scans.

## 2026-07-11 r59 rescue-pending lightweight 鏀跺彛

- 宸查獙璇 r58/r59锛氬皢 legacy/particle rescue 绾冲叆 pending recovery锛岄伩鍏嶅崟甯 recovery 鍒嗘敮姹℃煋涓 lastAccepted銆
- r59 01锛歏3 301/301锛宺untimeRunSourceNeutralSec=5.089锛況60 legacy 01锛279/301锛宺untimeRunNoFeedSleepSec=6.813锛況atio=0.747x銆
- r59 02锛歏3 99/301锛宺untimeRunSourceNeutralSec=7.708锛況53 legacy 02锛196/301锛宺untimeRunNoFeedSleepSec=6.094锛況atio=1.265x銆俽60 legacy 02 褰撳墠宕╂簝锛屼笉鑳戒綔涓烘柊鍒嗘瘝銆
- 缁撹烘枃妗ｏ細docs/planning/tracking-v3-r59-rescue-pending-lightweight-summary.md

## 2026-07-11 R61 terminal lightweight 璐熸敹鐩婃挙鍥

- 宸查獙璇 R61 terminal lightweight锛01 source-neutral=7.413s锛02 source-neutral=7.916s锛屽潎鎱浜 r59锛涜ュ疄楠屾棤鏁堛
- 宸蹭粠浠ｇ爜鎾ゅ洖 terminal lightweight 寮鍏冲拰娴嬭瘯锛屽彧鍦 docs/planning/tracking-v3-r59-rescue-pending-lightweight-summary.md 淇濈暀澶辫触璁板綍銆

## 2026-07-11 R64 long-lost lightweight legacy ICP 鎶戝埗

- 鑳屾櫙璇佹嵁锛
  - r59/r63 鏃ュ織鏄剧ず锛宍bareEquip02_lower 000_300` 鍦 101 涔嬪悗杩涘叆闀 lost tail 鍚庯紝lightweight reacquisition 浠嶅弽澶嶈瘎浼 legacy ICP fallback銆
  - r59 閲岃ュ熬娈 legacy ICP 绾 `82` 娆″皾璇曘乣82` 娆″け璐ャ乣0` 娆′娇鐢锛宍alignLegacyIcpSec=1.674s`锛宲ipeline `7.567s`銆
  - r63 杩涗竴姝ヨ瘉鏄 ReLOC failure 瑕嗙洊 recoverable 鍊欓夌‘瀹炲瓨鍦锛屼絾淇濆瓨 recoverable pending candidate 涓嶈兘鎭㈠嶄笅涓甯э紱璇ュ疄楠屽凡鎾ゅ洖銆
- 浠ｇ爜瀹炵幇锛
  - 鏂板 request 绾 `AlignmentRequest::suppressLegacyIcpReferenceAlignment`銆
  - 鏂板 pipeline 閫夐」 `suppressLegacyIcpInLostRecoveryLightweightReacquisition=true`銆
  - 鍙鍦ㄢ滃悓涓 lost anchor 宸插畬鎴愪竴娆″畬鏁 escalation 涓旇繘鍏 lightweight reacquisition鈥濈殑璇锋眰涓婃姂鍒 legacy ICP reference alignment銆
  - 淇濈暀绗涓娆″畬鏁 recovery escalation銆佹櫘閫氳繛缁 tracking銆侀潪 lightweight recovery 鍒嗘敮鐨 legacy ICP 琛屼负銆
  - 鏂板 runtime counter `lostRecoveryLightweightLegacyIcpSuppressedCount`锛屽苟鍐欏叆 `TRACKING_V3_PIPELINE_RUNTIME_SUMMARY`銆
- 楠岃瘉锛
  - `git diff --check` 閫氳繃锛屼粎淇濈暀宸茬煡 `docs/planning/progress.md` CRLF 鎻愮ず銆
  - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` 閫氳繃銆
  - `dist\bin\Release\TrackingV3ContractTest.exe` 閫氳繃銆
- r64 focused `bareEquip02_lower 000_300` no-mesh:
  - 杈撳嚭锛歚dist\tracking-v3-r64-lost-lightweight-suppress-legacy-icp-no-mesh\bareEquip02_lower\000_300`
  - V3 source-neutral `5.655s`锛宻ame-run legacy no-feed `6.440s`锛宻ame-run timing ratio `0.878x`銆
  - V3 pipeline `5.536s`锛岀浉瀵 r59 pipeline `7.567s` 闄嶄綆绾 `2.031s`銆
  - `lostRecoveryLightweightLegacyIcpSuppressed=76`銆
  - legacy ICP 闄嶈嚦 `alignLegacyIcpCandidate=22 / alignLegacyIcp=4 / alignLegacyIcpFailed=18 / alignLegacyIcpSec=0.341s`銆
  - V3 world poses `101/301`锛屾湁鏁堝尯闂翠粛涓 `0..100`锛沴egacy same-run `91/301`锛屼絾 r53 legacy 鏇炬湁 `196/301`锛屽洜姝よヨ屼笉鑳界敤 same-run legacy 瑕嗙洊鐜囧緱鍑鸿川閲忔敼鍠勭粨璁恒
- r64 control `bareEquip04_upper 000_300` no-mesh:
  - 杈撳嚭锛歚dist\tracking-v3-r64-lost-lightweight-suppress-legacy-icp-control-no-mesh\bareEquip04_upper\000_300`
  - V3 source-neutral `8.128s`锛宭egacy no-feed `7.404s`锛宺atio `1.098x`銆
  - V3 pipeline `8.010s`锛宍lostRecoveryLightweightLegacyIcpSuppressed=34`銆
  - V3 world poses `269/301`锛宭egacy `277/301`銆
  - Adjacent relative RT max `2.194mm / 1.800deg`锛泃ranslation 鏈変竴娆＄暐杩 `2mm` 璇婃柇绾匡紝闇浣滀负鎺у埗琛屽悗缁鍏虫敞锛屼絾涓嶆槸褰撳墠闃舵电殑缁濆瑰惁鍐炽
- 褰撳墠缁撹猴細
  - R64 鏄鏈夋晥鐨勭粨鏋勬ч檷鑰楄ˉ涓侊細瀹冪爫鎺変簡闀 lost tail 涓宸茶瘉鏄庢棤鏁堢殑 legacy ICP 閲嶅嶈瘎浼帮紝骞舵妸 02 鐨勬牳蹇 runtime 浠 r59 鐨 `7.708s` source-neutral 闄嶅埌 `5.655s`銆
  - 瀹冧笉鏄 tracking 鎭㈠嶈ˉ涓侊細02 浠嶅湪 `101..300` missing锛岃存槑鐪熸ｈ川閲忛棶棰樹粛鏄 lost 鍚庢棤娉曢噸鏂拌幏寰楁湁鏁 reference/pose銆
  - 璇ヨˉ涓佸彲淇濈暀涓衡滈暱 lost lightweight 闃舵电殑澶辫触 fallback 鎶戝埗杈圭晫鈥濓紝浣嗕笉鑳戒綔涓 02 瀹屾暣杈炬爣缁撹恒
- 涓嬩竴姝ワ細
  - 涓嶇户缁璋 stride/闃堝笺
  - 鍒嗘瀽 02 鍦 `101` 鍚庝负浠涔 ordered/reference reacquisition 鍙浜х敓浣 overlap/浣 corr锛氶噸鐐圭湅 reference provider 涓 motion prior 鍦 lost anchor 鐘舵佷笅鏄鍚︿粛鍦ㄧ敤 stale anchor 鐢熸垚閿欒鍒濆笺
  - 濡傛灉瑕佺户缁鍘嬮熷害锛屼笅涓鍒搴旈拡瀵 `motionPriorSec=1.921s` 鍜 `coarseSec=1.161s` 鍦 long-lost lightweight tail 鍐呯殑蹇呰佹э紝鑰屼笉鏄鍐嶈 legacy ICP 鍏滃簳銆

## 2026-07-11 R65 ReLOC missing surface-map skip 澶辫触鎾ゅ洖

- 鑳屾櫙锛
  - r64 鏃ュ織鏄剧ず `bareEquip02_lower 000_300` 鐨 ReLOC 鍦 101 鍚庡弽澶嶈緭鍑 `stage=input status=-2`锛屽師鍥犳槸 `legacy feature ReLOC requires a current frame and surface map`銆
  - 浠ｇ爜纭璁ゅ綋鍓 `SlamSample` 涓庢帴鍙ｈ矾寰勬瀯閫 `BasicTrackingPipeline` 鏃朵紶鍏 `surfaceMap=nullptr`銆乣trackingMapService=&trackingReferenceService`锛涜 `LegacyFeatureReLOCAdapter` 闇瑕 mesh-capable `SurfaceMap`銆
- 瀹為獙锛
  - 鏇惧皾璇曚负 ReLOC adapter 澧炲姞 `requiresSurfaceMap()` 鑳藉姏锛屽苟鍦ㄧ己灏 `surfaceMap_` 鏃惰烦杩 ReLOC锛屾柊澧 `relocSkippedMissingSurfaceMap` 璁℃暟銆
  - 绗涓娆″疄鐜拌繃绮楋紝鐮村潖浜 contract test 閲屼笉渚濊禆 surface map 鐨 mock ReLOC锛涢殢鍚庢敼鎴 adapter 鑳藉姏澹版槑鍚庡戠害娴嬭瘯閫氳繃銆
- 缁撴灉锛
  - focused 02 杈撳嚭锛歚dist\tracking-v3-r65-reloc-missing-map-skip-no-mesh\bareEquip02_lower\000_300`
  - 02锛歏3 source-neutral `6.286s`锛屾參浜 r64 `5.655s`锛沺ipeline `6.140s`锛屾參浜 r64 `5.536s`锛沄3 valid 浠 `101/301`銆
  - control 04 杈撳嚭锛歚dist\tracking-v3-r65-reloc-missing-map-skip-control-no-mesh\bareEquip04_upper\000_300`
  - 04锛歏3 source-neutral `14.300s`锛屾槑鏄炬參浜 r64 `8.128s`锛沺ipeline `14.125s`锛宭egacy ICP candidate/failed 鍜 fineSec 閮芥樉钁椾笂鍗囥
- 缁撹猴細
  - ReLOC 绌鸿緭鍏ユ槸璇婃柇鍣澹板拰鏋舵瀯娆犺处锛屼絾涓嶆槸褰撳墠鏁堢巼涓昏楁椂锛況64 涓 `relocSec` 鍙鏈夌害 `0.001s..0.002s`銆
  - 璺宠繃 ReLOC 鏀瑰彉浜嗗悗缁 retry/summary 鏃跺簭锛屽弽鑰屾墿澶 fine/legacy ICP 宸ヤ綔锛屼笉鑳戒繚鐣欎负鎻愰熸柟妗堛
  - 宸叉挙鍥 r65 浠ｇ爜琛屼负锛屽彧淇濈暀鏈缁撹恒傚悗缁鑻ヨ佷慨 ReLOC锛屽簲璧扳滅粰 LegacyFeatureReLOCAdapter 鎻愪緵鐪熷疄 mesh-capable recovery map鈥濈殑鏋舵瀯绾匡紝鑰屼笉鏄璺宠繃銆

## 2026-07-11 R66 long-lost lightweight skip-primary 澶辫触鎾ゅ洖

- 瀹為獙鐩鐨勶細
  - r64 璇佹槑 long-lost lightweight 闃舵电殑 legacy ICP fallback 鏄鏃犳晥鑰楁椂锛屽彲浠ュ湪 request 绾ф姂鍒躲
  - 杩涗竴姝ュ皾璇曟妸鍚屼竴闃舵电殑 primary reference / primary coarse / primary fine 鍓嶇疆灏濊瘯涔熻烦杩囷紝鍙淇濈暀 cadence 閲嶈幏璺寰勩
  - 璇ュ疄楠屼笉鏄璋冮槇鍊硷紝鑰屾槸楠岃瘉鈥滈暱 lost tail 涓 primary path 鏄鍚﹀凡缁忓彉鎴愮函閲嶅嶄綆鏀剁泭璺寰勨濄
- 浠ｇ爜灏濊瘯锛
  - 涓存椂澧炲姞 `skipPrimaryAttemptInLostRecoveryLightweightReacquisition` 閫夐」鍜 `lostRecoveryLightweightPrimaryAttemptSkipped` 璁℃暟銆
  - 鍦 `lostRecoveryLightweightReacquisitionActive` 鏃惰烦杩 primary attempt锛屽啀鐩存帴杩涘叆 recovery retry銆
  - 鍚堝悓娴嬭瘯鏇炬毚闇蹭袱涓杈圭晫锛
    - 鍙璺宠繃 primary 浣嗕笉鏄惧紡鎵ц recovery retry锛屼細鐣欎笅 synthetic primary attempt锛
    - recovery retry 鍗充娇澶辫触锛屼篃搴斾綔涓烘渶缁堣瘖鏂 attempt锛屽惁鍒 CSV 浼氱户缁璇鎶 `finalAttemptKind=primaryReference`銆
  - 涓婅堪杈圭晫淇姝ｅ悗鍚堝悓娴嬭瘯鍙閫氳繃锛屼絾 runtime 缁撴灉鏄庢樉鍙樺樊锛屽洜姝ゅ凡瀹屾暣鎾ゅ洖 r66 浠ｇ爜銆
- focused 02 缁撴灉锛
  - 杈撳嚭锛歚dist\tracking-v3-r66-lightweight-skip-primary-no-mesh\bareEquip02_lower\000_300`
  - r66 V3 source-neutral `34.790s`锛屾槑鏄炬參浜 r64 `5.655s`銆
  - r66 pipeline `34.604s`锛屾槑鏄炬參浜 r64 `5.536s`銆
  - r66 `coarseCalls=225`銆乣fineCalls=525`銆乣motionPriorSec=17.935s`銆乣coarseSec=8.004s`銆乣fineSec=6.435s`銆
  - r64 瀵瑰簲涓 `coarseCalls=61`銆乣fineCalls=219`銆乣motionPriorSec=1.921s`銆乣coarseSec=1.161s`銆乣fineSec=1.806s`銆
  - V3 world poses 浠嶄负 `101/301`锛屾病鏈夋仮澶嶆敹鐩娿
- control 04 缁撴灉锛
  - 杈撳嚭锛歚dist\tracking-v3-r66-lightweight-skip-primary-control-no-mesh\bareEquip04_upper\000_300`
  - r66 V3 source-neutral `16.871s`锛屾參浜 r64 `8.128s`銆
  - r66 pipeline `16.676s`锛屾參浜 r64 `8.010s`銆
  - r66 valid `269/301`锛屼笌 r64 `269/301` 鍩烘湰涓鑷达紱娌℃湁璐ㄩ噺鏀剁泭銆
- 鏍瑰洜缁撹猴細
  - 杩欐潯鎬濊矾澶辫触鐨勬湰璐ㄤ笉鏄鈥滆烦寰椾笉澶熷氣濓紝鑰屾槸鎶 r64 鍘熸湰鍙 stride 鎺у埗鐨 lightweight reacquisition 鎵╁ぇ鎴愪簡杩戜箮姣忓抚鐨勫己鍒 particle / tsdf retry銆
  - r66 涓 `lostRecoveryLightweightReacquisitionAllowed=197`锛宍lostRecoveryLightweightSkipped=0`锛況64 涓 `allowed=38`銆乣skipped=159`銆
  - 鍥犳 r66 瀹為檯涓婄牬鍧忎簡 r64 鐨勯檷棰戞満鍒讹紝鎶 long-lost tail 鐨勪富鑰楁椂浠庡皯閲 cadence 鎺㈡祴鏀惧ぇ鎴愰噸澶 particle 绮楅厤鍑嗕笌 fine alignment銆
  - 涓嶈兘鍐嶆部鐫鈥滆烦杩 primary 鍚庡己鍒 recovery retry鈥濇柟鍚戠户缁锛涜繖浼氬洖鍒扮敤鎴峰凡鏄庣‘鍙嶅圭殑鍙嶅嶅皾璇/鍥為銆
- 褰撳墠淇濈暀鐘舵侊細
  - r66 浠ｇ爜宸叉挙鍥炪
  - marker scan 纭璁 `skipPrimaryAttemptInLostRecoveryLightweightReacquisition` 鍜 `lostRecoveryLightweightPrimaryAttemptSkipped` 宸蹭笉瀛樺湪銆
  - 鏋勫缓涓庡悎鍚屾祴璇曢氳繃锛
    - `git diff --check`
    - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
    - `dist\bin\Release\TrackingV3ContractTest.exe`
- 涓嬩竴姝ユ柟鍚戯細
  - 淇濈暀 r64锛氬畠鏄鐪熷疄缁撴瀯鎬ч檷鑰楋紝02 same-run ratio `0.878x`锛04 ratio `1.098x`銆
  - 涓嶅啀灏濊瘯鎶 lost tail 鐨 recovery retry 棰戠巼璋冮珮鎴栬皟浣庛
  - 鍚庣画鑻ョ户缁浼樺寲锛屼紭鍏堝勭悊鈥滀负浠涔 02 鍦 101 鍚庢病鏈夊彲鎻愪氦 recovery map / recovery reference鈥濓紝涔熷氨鏄缁 recovery branch 鎻愪緵鍙鐢ㄧ殑 map-to-frame reference 鎴 mesh-capable recovery map銆
  - 瀵圭函閫熷害鐩鏍囷紝褰撳墠鏈瀹夊叏鐨勪笅涓鍒涓嶆槸鏇村 retry锛岃屾槸璁╅暱 lost tail 鍦ㄨ板綍灞傞潰鏇村噯纭鍦板尯鍒嗭細
    - 宸茬粡璇佹槑鏃犳晥鐨 fallback 鍊欓夛紱
    - 浠嶅彲鑳芥仮澶嶇殑鐭 lost episode锛
    - 闇瑕佺湡瀹 recovery map 鎵嶈兘缁х画鐨 long-lost state銆

## 2026-07-11 R67 ReLOC service mesh 杈撳叆澶辫触鎾ゅ洖

- 瀹為獙鐩鐨勶細
  - r65 璇佹槑鈥滅己 surface map 鏃惰烦杩 ReLOC鈥濅笉鏄鎻愰熸柟妗堬紝浣嗕篃鏆撮湶褰撳墠 service-backed V3 pipeline 娌℃湁缁 `LegacyFeatureReLOCAdapter` 鎻愪緵 mesh-capable recovery map銆
  - r67 灏濊瘯涓嶈烦杩 ReLOC锛岃屾槸鍦 `ReLOCRequest` 涓浼犲叆 `TrackingReferenceMapService`锛屽綋 `surfaceMap_ == nullptr` 鏃剁敤 `trackingMapService->extractFinalMesh()` 鐢熸垚 legacy ReLOC 鎵闇 map mesh銆
- 瀹為獙缁撴灉锛
  - 璇ユ柟鍚戞槑纭澶辫触锛屼笖涓嶆槸鎬ц兘璐熸敹鐩婏紝鑰屾槸 V3 璁块棶鍐茬獊宕╂簝銆
  - `bareEquip02_lower 000_300` 杈撳嚭锛
    `dist\tracking-v3-r67-reloc-service-mesh-no-mesh\bareEquip02_lower\000_300`
    - V3 `returnCode=3221225477`锛宍timedOut=false`锛屾棤 `TrackingV3WorldPoseDiagnostics.csv`锛屾棤鏈夋晥 timing summary銆
    - stdout 鏈鍚庡仠鍦 legacy mesh/normal 鐩稿叧杈撳嚭锛歚Computing normals...OK`銆乣m_meanMeshRes: 0.1915`銆
    - legacy same-run 姝ｅ父缁撴潫锛岃存槑宕╂簝闄愬畾鍦 V3 r67 杈撳叆璺寰勩
  - `bareEquip04_upper 000_300` 杈撳嚭锛
    `dist\tracking-v3-r67-reloc-service-mesh-control-no-mesh\bareEquip04_upper\000_300`
    - V3 鍚屾牱 `returnCode=3221225477`锛屾棤 V3 world-pose CSV锛屼笉鑳戒綔涓烘ц兘鎴栬川閲忔牱鏈銆
    - legacy same-run 姝ｅ父缁撴潫锛宭egacy no-feed `7.107s`銆
- 鏍瑰洜缁撹猴細
  - 涓嶈兘鎶 `TrackingReferenceMapService::extractFinalMesh()` 鏀捐繘 ReLOC 鐑璺寰勩
  - 杩欎細鎶 final mesh journal flush / mesh extract / normal compute 杩欑被杈撳嚭灞傝屼负鎷夊叆 tracking/recovery 杩囩▼锛屽苟涓斿綋鍓嶅硅薄鐢熷懡鍛ㄦ湡/mesh 杈撳叆鍏煎规т笉瓒筹紝鐩存帴瀵艰嚧璁块棶鍐茬獊銆
  - r67 涓嶆槸鈥滈渶瑕佺户缁璋冧竴涓嬧濈殑鍊欓夛紱瀹冭繚鍙嶅綋鍓嶆晥鐜囩洰鏍囷紝涔熶笉绗﹀悎 recovery map 搴旂嫭绔嬩簬 final mesh 杈撳嚭灞傜殑鏋舵瀯杈圭晫銆
- 褰撳墠鐘舵侊細
  - 宸叉挙鍥 r67 浠ｇ爜锛
    - 绉婚櫎 `ReLOCRequest::trackingMapService`銆
    - 绉婚櫎 `LegacyFeatureReLOCAdapter` 瀵 `TrackingReferenceMapService` 鐨 include 鍜 `extractFinalMesh()` fallback銆
    - 绉婚櫎 `BasicTrackingPipeline` 涓 `relocRequest.trackingMapService` 璧嬪笺
  - 鏋勫缓涓庡戠害娴嬭瘯閫氳繃锛
    - `git diff --check` 閫氳繃锛屼粎淇濈暀鏃㈡湁 `docs/planning/progress.md` CRLF 鎻愮ず銆
    - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` 閫氳繃銆
    - `dist\bin\Release\TrackingV3ContractTest.exe` 閫氳繃銆
- 鍚庣画绾︽潫锛
  - 涓嶈佸啀鎶 final mesh extraction 褰撲綔 ReLOC 杈撳叆淇澶嶆柟寮忋
  - 濡傛灉缁х画淇 ReLOC 杈撳叆锛屽簲璁捐＄湡姝ｇ殑 recovery map snapshot / cached mesh-capable map锛屽湪 lost episode 澶栨垨涓娆℃ф瀯寤猴紝涓嶅厑璁告瘡娆 ReLOC attempt 璋 `extractFinalMesh()`銆
  - 褰撳墠鏁堢巼绾跨户缁淇濈暀 r64锛岄伩鍏嶆妸 r67 璇璁や负鍙浼樺寲鍒嗘敮銆

## 2026-07-11 R68 post-r67 revert 鍏抽敭澶嶆祴

- 鐩鐨勶細
  - 纭璁ゆ挙鍥 r67 鍚庯紝褰撳墠浠ｇ爜鍥炲埌 r64 绾у埆鐨勭ǔ瀹氳繍琛岀姸鎬併
  - 澶嶆祴鍓 CPU 鏍锋湰绾 `11.2% / 1.4% / 4.6% / 7.1% / 8.8%`锛屾湭鐪嬪埌娲昏穬 `SlamSample.exe`锛屾湰杞 timing 鍙浣滀负鐩稿瑰共鍑鐨 repo-local evidence銆
- 鍛戒护锛
  - `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-r68-post-r67-revert-keychecks-no-mesh --datasets bareEquip02_lower bareEquip04_upper --ranges 000_300 --timeout-sec 600 --finish-timeout-ms 300000 --config dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cuda-resident-lightweight-reacq-smoke.json --legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh`
- `bareEquip02_lower 000_300`锛
  - V3 `returnCode=0`锛宻ource-neutral `5.729s`锛宲ipeline `5.612s`銆
  - legacy no-feed `6.434s`銆
  - ratio `0.891x`锛屼笌 r64 `0.878x` 鍚岄噺绾э紝璇存槑 r67 鎾ゅ洖鍚庨檷鑰楃姸鎬佹仮澶嶃
  - V3 valid `101/301`锛宭egacy valid `87/301`锛沄3 鏈夋晥鍖洪棿浠嶅埌 `sourceIndex=100`锛岃繖浠嶆槸闄嶈楃粨璁猴紝涓嶆槸 02 鎭㈠嶆垚鍔熺粨璁恒
  - long-lost 璁℃暟锛歚lostRecoveryFrames=206`锛宍lostRecoveryEscalationsAllowed=2`锛宍lostRecoveryEscalationsSuppressed=40`锛宍lostRecoveryLightweightSkipped=159`锛宍lostRecoveryLightweightReacquisitionAllowed=38`锛宍lostRecoveryLightweightLegacyIcpSuppressed=76`銆
  - pipeline bucket锛歚motionPriorSec=1.986`锛宍coarseSec=1.231`锛宍fineSec=1.732`锛宍referenceSec=0.326`锛宍relocSec=0.003`銆
- `bareEquip04_upper 000_300`锛
  - V3 `returnCode=0`锛宻ource-neutral `8.723s`锛宲ipeline `8.602s`銆
  - legacy no-feed `7.030s`銆
  - ratio `1.241x`锛屼粛鍦 `1.5x` 浠ュ唴锛屼絾鎱浜 r64 control 鐨 `1.098x`锛涜ュ樊寮傚彲鑳芥潵鑷鏈娆 04 鏈夋洿澶氭湁鏁 V3 pose / fine attempt锛岄渶鍦ㄥ悗缁澶氳屾眹鎬讳腑鐢ㄥ悓鏈虹煩闃靛啀纭璁ゃ
  - V3 valid `291/301`锛宭egacy valid `276/301`銆
  - adjacent source-index relative RT锛歮ean `0.434mm / 0.122deg`锛宲95 `1.164mm / 0.745deg`锛宮ax `2.631mm / 1.355deg`锛泃ranslation 鏈変竴娆¤秴杩 `2mm` 璇婃柇绾匡紝浣嗚嗚夎川閲忎粛搴斾紭鍏堜簬涓ユ牸 RT gate銆
  - pipeline bucket锛歚fineSec=3.917` 鏄鏈澶ч」锛屽叾娆 `motionPriorSec=1.553`銆乣referenceSec=0.988`銆乣coarseSec=0.995`銆乣mapUpdateSec=0.669`銆
- 褰撳墠缁撹猴細
  - r67 宸茶璇佹嵁鍚﹀喅骞舵挙鍥炪
  - r68 璇佹槑褰撳墠淇濈暀浠ｇ爜娌℃湁宕╂簝锛屼笖鍏抽敭 02/04 鍧囩淮鎸 `<=1.5x` source-neutral銆
  - 浠嶆湭杈惧埌鐢ㄦ埛鏈熷緟鐨 `<=0.8x`锛涗笅涓杞涓嶅簲缁х画 ReLOC final-mesh 杈撳叆绾匡紝鑰屽簲鑱氱劍涓や釜鐪熷疄鐑鐐癸細
    - 04/瀹屾暣琛岋細鍑忓皯 `fineCalls > frames` 鍜 fine alignment 閲嶅嶅伐浣溿
    - 02/long-lost 琛岋細鍦 `sourceIndex=101` 鍚庡缓绔嬫槑纭 lost-state / recovery-map 璇涔夛紝閬垮厤 stale anchor 涓嬩粛杩涜屼綆鏀剁泭 motion prior + coarse/fine 鍛ㄦ湡鎬у皾璇曘

## 2026-07-11 R69-R71 accepted-prior-hypothesis 鏀剁獎澶辫触鎾ゅ洖

- 鍒嗘瀽鍔ㄦ満锛
  - r68 CSV 鏄剧ず `bareEquip04_upper 000_300` 鏈 `380` 鏉 pose diagnostics锛屽瑰簲 `301` 甯э紝棰濆 fine attempt `79` 鏉°
  - 鍏朵腑 alternate-prior hypothesis `38` 鏉★紝鐪熸ｆ垚涓烘渶缁堢粨鏋滅殑鍙鏈 `7` 鏉★紱琛ㄩ潰鐪嬪儚 accepted 鍚庣殑閲嶅嶄徊瑁併
  - 璇ュ垽鏂鏉ヨ嚜 `TrackingV3PoseDiagnostics.csv`锛屼笉鏄浠ｇ爜鐚滄祴銆
- R69 閰嶇疆 A/B锛
  - 鍙鐢熸垚涓存椂閰嶇疆 `algPara.v3.cuda-resident-lightweight-reacq-no-accepted-ungrounded-arb.json`锛屾妸 `trackingV3.pipeline.arbitrateAcceptedUngroundedReference=false`銆
  - 缁撴灉娌℃湁褰㈡垚缁撴瀯鎬ф敹鐩婏細
    - 02锛歴ource-neutral `5.432s`锛宺atio `0.858x`锛屼絾 legacy same-run 涓庢湁鏁堝抚鏁颁笉鍚岋紝涓嶅彲鍗曠嫭浣滀负鎻愰熺粨璁恒
    - 04锛歴ource-neutral `8.357s`锛宺atio `1.201x`锛宖ineCalls `382`锛屾病鏈夊噺灏 fine 閲嶅嶃
  - 缁撹猴細浠呮敼閰嶇疆涓嶈兘鐪熸ｅ叧鎺夎繖绫婚噸澶嶏紝鍥犱负浠ｇ爜浠嶄細瀵归儴鍒嗛潪 `trackingOnlyChain` prior candidate 杩愯 alternate hypothesis銆
- R70 涓存椂浠ｇ爜灏濊瘯锛
  - 灏 alternate prior hypothesis 杩涗竴姝ユ敹绐勪负鍙鏈 recoverable / 闈 accepted selected attempt 鎵嶅厑璁搞
  - 鏋勫缓涓庡悎鍚屾祴璇曢氳繃锛
    - `git diff --check`
    - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
    - `dist\bin\Release\TrackingV3ContractTest.exe`
  - 鐢ㄥ師 smoke 閰嶇疆璺 02/04锛涘洜 config 浠嶄负 `arbitrateAcceptedUngroundedReference=true`锛岃ヨ疆涓嶈兘浣滀负鍏抽棴 accepted-ungrounded 鐨勬渶缁堝垽鏂銆
- R71 缁勫悎楠岃瘉锛
  - 鐢 R70 涓存椂浠ｇ爜 + `arbitrateAcceptedUngroundedReference=false`锛孷3-only 澶嶆祴骞跺嶇敤 r68 legacy baseline锛
    `dist\tracking-v3-r71-narrow-plus-no-accepted-ungrounded-arb-no-mesh`
  - 02锛歏3 source-neutral `6.021s`锛宺68 legacy no-feed `6.434s`锛宺atio `0.936x`锛沄3 valid 浠 r68 `101/301` 闄嶅埌 `99/301`锛宲ipeline 浠 `5.612s` 澧炶嚦 `5.902s`銆
  - 04锛歏3 source-neutral `8.761s`锛宺68 legacy no-feed `7.030s`锛宺atio `1.246x`锛沄3 valid `291/301` 涓嶅彉锛屼絾 pipeline `8.638s` 娌℃湁浣庝簬 r68 `8.602s`锛宔xtra attempts 浠 `78`銆
  - 04 adjacent relative max 浠 r68 `2.630513mm / 1.355066deg` 鍙樹负 r71 `2.409750mm / 1.529287deg`锛屼笉鏄鏄庢樉璐ㄩ噺鏀剁泭銆
- 缁撹猴細
  - 璇ュ欓夊凡鎾ゅ洖锛屼笉淇濈暀浠ｇ爜鍙樻洿銆
  - 澶辫触鍘熷洜涓嶆槸鈥滄病璋冨归槇鍊尖濓紝鑰屾槸 accepted-ungrounded alternate-prior 骞堕潪褰撳墠 fine 閲嶅嶇殑涓诲洜锛涘叧闂鍚 particle retry / pending confirmation / recovery branch 浠嶄細琛ュ嚭绫讳技鏁伴噺鐨勯濆 fine銆
  - 鍚庣画涓嶈佺户缁鍦 `arbitrateAcceptedUngroundedReference` 涓婂厹鍦堛
  - 涓嬩竴鏉＄粨鏋勭嚎搴旀敼鏌ユ洿澶х殑瀹為檯娴璐癸細04 涓 `frameSummaryParticlePriorRetryAttempted=53` 涓 `frameSummaryParticlePriorRetryAccepted=0`锛屼互鍙 pending recovery confirmation / particle retry 涓轰粈涔堝湪瀹屾暣琛屼笂鍙嶅嶈Е鍙戜絾涓嶆彁浜ゃ

## 2026-07-11 R72 legacy projective guide 榛樿ょ儹璺寰勬媶闄

- 鏁版嵁渚濇嵁锛
  - r68 `bareEquip04_upper 000_300` 涓 `alignLegacyProjectiveCandidate=61`銆乣alignLegacyProjective=0`銆乣alignLegacyProjectiveSec=0.194s`锛涙病鏈変竴娆¤閲囩敤銆
  - r68 `bareEquip02_lower 000_300` 涓 `alignLegacyProjectiveCandidate=91`銆乣alignLegacyProjective=8`銆乣alignLegacyProjectiveSec=0.375s`锛屼絾閲囩敤琛屽潎钀藉湪 rejected/recoverable 灏炬碉紝鏈甯︽潵鏈夋晥 world pose 鎭㈠嶃
  - 鍥犳ゅ畠鏄浣庢敹鐩婅瘖鏂/鍊欓夎矾寰勶紝涓嶆槸褰撳墠 02/04 鐨勬湁鏁堟仮澶嶆満鍒躲
- 瀹炴柦锛
  - 灏 `PriorPoseFineAlignerOptions::enableLegacyProjectiveGuideAlignment` 榛樿ゅ兼敼涓 `false`銆
  - 淇濈暀 `trackingV3.fineAligner.enableLegacyProjectiveGuideAlignment` 鏄惧紡閰嶇疆寮鍚鑳藉姏锛涙病鏈夊垹闄 legacy projective 瀹炵幇锛屼篃娌℃湁鏀归槇鍊笺
  - 鏈寮曞叆 `PointImage` / `RangeImage` 鍒 V3 core銆
- 楠岃瘉锛
  - `git diff --check` 閫氳繃锛屼粎淇濈暀鏃㈡湁 `docs/planning/progress.md` CRLF warning銆
  - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` 閫氳繃銆
  - `dist\bin\Release\TrackingV3ContractTest.exe` 閫氳繃銆
  - 澶嶆祴鍛戒护锛
    `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-r72-disable-legacy-projective-no-mesh --datasets bareEquip02_lower bareEquip04_upper --ranges 000_300 --timeout-sec 600 --finish-timeout-ms 300000 --config dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cuda-resident-lightweight-reacq-smoke.json --legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh`
- 缁撴灉锛
  - 02锛歳68 V3 source-neutral `5.729s` / legacy `6.434s` / ratio `0.890x`锛況72 V3 `5.057s` / legacy `6.628s` / ratio `0.763x`锛孷3 valid `101/301` 涓嶅彉銆
  - 04锛歳68 V3 source-neutral `8.723s` / legacy `7.030s` / ratio `1.241x`锛況72 V3 `8.322s` / legacy `7.130s` / ratio `1.167x`锛孷3 valid `291/301` 涓嶅彉銆
  - r72 02 `alignLegacyProjectiveSec=0.000s`锛宲ipeline fineSec 浠 `1.732s` 闄嶈嚦 `1.327s`銆
  - r72 04 `alignLegacyProjectiveSec=0.000s`锛宲ipeline fineSec 浠 `3.917s` 闄嶈嚦 `3.612s`銆
- 閲嶈佺籂鍋忥細
  - `frameSummaryParticlePriorRetryAttempted=53` 鏄 frame summary 琚澶嶅埗鍒板悓甯у氭潯 diagnostics row 鍚庣殑琛屾暟锛屼笉鏄鐪熷疄 53 娆 particle retry銆
  - r72 04 鐪熷疄 coarse attempt summary 涓 `particlePriorRetryAttempts=9`銆乣particlePriorRetrySec=0.093s`锛屽叾鑷韬涓嶆槸涓嬩竴涓澶уご锛涘墿浣欑粨鏋勬ц楁椂鏇撮泦涓鍦 `fineCalls=371`銆乣alignLegacyIcpSec=1.748s`銆乣alignOrderedReferenceIcpSec=1.852s` 浠ュ強 `provisionalRecoveryAttempts=16` 甯︽潵鐨勯噸澶 fine 閾捐矾銆
- 褰撳墠缁撹猴細
  - r72 鏄鐪熷疄缁撴瀯鏀剁泭锛屼笖宸茬粡鎶 02 鎷夊埌鐢ㄦ埛鏈熷緟鐨 `<=0.8x`锛04 浠嶄负 `1.167x`锛屽皻鏈杈炬垚 `<=0.8x`銆
  - 涓嬩竴杞涓嶅簲缁х画鐩茬爫 particle retry锛涘簲鍒嗘瀽 04 鐨 provisional recovery confirmation / legacy ICP 閲嶅 fine锛岀‘璁よ兘鍚﹀彧鍦ㄤ綆瑙傛祴 pending 鍦烘櫙涓鍑忓皯閲嶅嶇‘璁わ紝鑰屼笉鐮村潖宸茶鐢ㄦ埛瑙嗚夋帴鍙楃殑鎭㈠嶉摼銆

## 2026-07-11 R73-R77 recovery/fine 閲嶅嶅皾璇曢檷鑰楃粨璁

- R73 瀹炴柦锛
  - 鏂板 `prioritizePendingRecoveryConfirmation=true`锛屽綋 pending recovery confirmation 涓庝笂涓甯ц繛缁涓旂‘璁ゆ垚鍔熸椂锛屽厛纭璁 pending 鍒嗘敮骞 short-circuit 涓昏矾寰勶紝閬垮厤鍚屼竴甯у啀璺 primary + downstream duplicate confirmation銆
  - 鏂板炶℃暟锛歚pendingRecoveryConfirmationPrioritized`銆乣pendingRecoveryConfirmationShortCircuit`銆乣pendingRecoveryConfirmationFallbackToPrimary`銆
  - 鏋勫缓楠岃瘉锛歚git diff --check`銆乣cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`銆乣dist\bin\Release\TrackingV3ContractTest.exe` 鍧囬氳繃銆
  - focused no-mesh锛歚bareEquip04_upper 000_300` V3 source-neutral `7.508s`銆乴egacy no-feed `7.012s`銆乺atio `1.071x`锛孷3 valid `291/301`銆乴egacy `275/301`銆
- R74 瀹炴柦锛
  - 鏂板 `suppressAcceptedOrderedPrimaryPriorHypothesis=true`锛屽綋 primary ordered-reference ICP 宸叉帴鍙椼佹湭鐢 legacy ICP銆佷笖涓嶉渶瑕 alternative hypothesis 鏃讹紝璺宠繃鍚屽抚 prior-hypothesis 澶嶅埗灏濊瘯銆
  - full 12-row no-mesh 杈撳嚭锛歚dist\tracking-v3-r74-suppress-accepted-ordered-prior-12x-no-mesh`銆
  - 12 缁勭粨鏋滐細`<=1.5x` 涓 `12/12`锛宍<=1.0x` 涓 `11/12`锛宍<=0.8x` 涓 `8/12`锛屾渶宸 `bareEquip04_upper 000_300 = 1.09x`锛屽钩鍧 `0.775x`銆
  - 鏈杈 `<=0.8x` 鍥涜岋細`bareEquip04_upper 000_300 = 1.09x`銆乣bareEquip02_lower 000_300 = 0.86x`銆乣bareEquip04_upper 301_600 = 0.85x`銆乣bareEquip01_upper 000_300 = 0.84x`銆
- R75 瀹炴柦锛
  - 鍩轰簬 r74/r75 CSV 璇佹嵁锛宍particlePriorRetry` 鐨 legacy ICP 鍦 12 缁勪腑娌℃湁涓娆℃渶缁堥噰鐢锛沗rescue prior-hypothesis` 鐨 legacy ICP 澶у氭暟涓哄け璐ユ垚鏈銆
  - 鏂板為粯璁ゅ紑鍚鐨勫垎鏀绾у紑鍏筹細`suppressLegacyIcpInParticlePriorRetry=true`銆乣suppressLegacyIcpInRescuePriorHypothesis=true`銆
  - 鍙鎶戝埗 retry / rescue-derived prior-hypothesis 涓鐨 legacy ICP锛沺rimary銆乴egacyIcpReferenceRescue銆乸ending confirmation 鐨 legacy ICP 淇濈暀銆
  - 鏂板炶繍琛岃℃暟锛歚particlePriorRetryLegacyIcpSuppressed`銆乣rescuePriorHypothesisLegacyIcpSuppressed`銆
  - focused no-mesh锛歚bareEquip04_upper 000_300` V3 source-neutral `7.106s`銆乴egacy no-feed `7.064s`銆乺atio `1.006x`锛孷3 valid `291/301`銆乴egacy `276/301`銆
  - r75 pipeline锛歚fineSec=3.038s`锛宍alignOrderedReferenceIcpSec=1.789s`锛宍alignLegacyIcpSec=1.240s`锛宍particlePriorRetryLegacyIcpSuppressed=9`锛宍rescuePriorHypothesisLegacyIcpSuppressed=24`銆
- R76 灏濊瘯涓庡惁鍐筹細
  - 澧炲姞鍙閰嶇疆浣嗛粯璁ゅ叧闂鐨 ordered ICP 鎶戝埗寮鍏筹細`suppressOrderedIcpInParticlePriorRetry=false`銆乣suppressOrderedIcpInRescuePriorHypothesis=false`銆
  - 涓存椂榛樿ゅ紑鍚楠岃瘉鍚庯紝`bareEquip04_upper 000_300` 閫鍖栦负 V3 `7.363s`銆乴egacy `7.022s`銆乺atio `1.049x`锛孷3 valid `290/301`銆
  - 铏界劧 ordered ICP candidate 浠 `356` 闄嶅埌 `335`锛屼絾 coarseCalls 浠 `50` 澧炶嚦 `57`銆乫ineCalls 浠 `359` 澧炶嚦 `367`銆乴egacyIcpSec 浠 `1.240s` 澧炶嚦 `1.341s`锛岃存槑杩欐潯绾夸細鎶婃垚鏈杞绉诲埌 recovery/coarse/fine 閲嶈瘯锛屼笉鏄鏈夋晥榛樿ゆ柟鍚戙
  - 鍥犳 ordered ICP 鎶戝埗鑳藉姏淇濈暀涓洪厤缃寮鍏筹紝浣嗛粯璁ゅ叧闂锛涘綋鍓嶆湁鏁堥粯璁ょ嚎鍥炲埌 R75銆
- R77 褰撳墠榛樿ゅ嶆牳锛
  - 杈撳嚭鐩褰曪細`dist\tracking-v3-r77-current-default-after-r76-revert-focused-04-000-300`銆
  - 鏈杞鐢ㄤ簬纭璁ゅ綋鍓嶄唬鐮佸凡鎭㈠嶅埌 R75 榛樿よ屼负锛涚粨鏋滀互璇ョ洰褰 `run_results.csv` 鍜 V3 log 涓哄噯銆
- 褰撳墠缁撹猴細
  - 鍩虹嚎鐩鏍 `<=1.5x legacy` 宸茬敱 R74 full 12-row 璇佹槑杈炬垚銆
  - focused 鏈闅捐 `bareEquip04_upper 000_300` 宸蹭粠 R74 `1.09x` 鏀舵暃鍒 R75/R77 绾 `1.0x`锛屼絾浠嶆湭杈惧埌鐢ㄦ埛鏈熷緟鐨 `<=0.8x`銆
  - 缁х画杩 `<=0.8x` 涓嶅簲鍐嶇洸鐮 retry 鍒嗘敮锛涘墿浣欑湡瀹炴垚鏈鍦 primary fine path锛歰rdered-reference ICP 涓 legacy ICP 鍚勭害 `1.2s..1.8s`锛屼笅涓杞搴斾粠涓昏矾寰 fine aligner 鐨勭畻娉曞疄鐜/鏁版嵁澶嶇敤鍏ユ墜锛岃屼笉鏄缁х画鎵╁ぇ recovery 鍒嗘敮鎶戝埗銆

## 2026-07-11 R78 ordered-reference cache 澶辫触涓 R79 鎾ゅ洖澶嶆祴

- R78 灏濊瘯锛
  - 鍦 `PriorPoseFineAligner` 鍐呬负 ordered current samples 涓 ordered reference pixel buffer 澧炲姞璺ㄨ皟鐢 cache銆
  - 鏋勫缓銆乣TrackingV3ContractTest` 鍧囬氳繃锛屼絾 focused no-mesh 瀹炴祴涓ラ噸閫鍖栥
  - 杈撳嚭鐩褰曪細`dist\tracking-v3-r78-fine-aligner-ordered-cache-focused-04-000-300`銆
  - `bareEquip04_upper 000_300`锛歏3 source-neutral `18.606s`銆乴egacy no-feed `6.911s`銆乺atio `2.692x`锛沄3 valid `274/301`銆
  - pipeline 閫鍖栫壒寰侊細`fineSec=10.558s`銆乣alignOrderedReferenceIcpSec=0.416s`銆乣alignLegacyIcpSec=10.128s`銆乣coarseSec=2.266s`銆乣coarseCalls=127`銆乣fineCalls=434`銆乣alignOrderedReferenceIcpFailed=421`銆
  - RT 涔熸槑鏄惧紓甯革細direct translation mean 鍗囪嚦绾 `20.21mm`銆
- 澶辫触鍘熷洜锛
  - 璇 cache key 鍙鐪 frame / native pointer / tensor data pointer / width-height-channel 绛夌墿鐞嗘暟鎹韬浠斤紝涓嶈冻浠ヨ〃杈 reference pose銆乺eference source銆乵ap/resident reference version銆佽涔夌敓鍛藉懆鏈熴
  - 涓鏃 reference 鏁版嵁澶嶇敤鍚屼竴鍐呭瓨鎴栧悓涓瀵硅薄浣嗚涔変笂涓嬫枃宸插彉鍖栵紝ordered ICP 鍙鑳戒娇鐢ㄨ繃鏈 reference pixel buffer锛涚粨鏋滀笉鏄鐪佹椂锛岃屾槸 ordered ICP 澶ч噺澶辫触骞舵妸鎴愭湰鎺ㄥ叆 legacy ICP / recovery銆
  - 杩欎笉鏄闃堝兼病璋冨癸紝鑰屾槸璺ㄨ皟鐢ㄧ紦瀛樿竟鐣岄敊璇銆
- R79 鎾ゅ洖锛
  - 浠呮挙鍥 R78 cache structs / cache counters / cached build helpers / cache members / reset 娓呯悊銆
  - 淇濈暀 R75/R76 鐨勫垎鏀绾 suppress 寮鍏充笌璇婃柇瀛楁碉紝涓嶅洖閫 unrelated dirty worktree銆
  - 楠岃瘉閫氳繃锛
    - `git diff --check`
    - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
    - `dist\bin\Release\TrackingV3ContractTest.exe`
  - 澶嶆祴鍛戒护锛
    `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-r79-after-r78-cache-revert-focused-04-000-300 --datasets bareEquip04_upper --ranges 000_300 --timeout-sec 600 --finish-timeout-ms 300000 --config dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cuda-resident-lightweight-reacq-smoke.json --legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh`
- R79 缁撴灉锛
  - V3 source-neutral `7.304s`锛宭egacy no-feed `6.870s`锛宺atio `1.063x`銆
  - V3 valid `290/301`锛宭egacy valid `276/301`銆
  - pipeline锛歚totalSec=7.182s`銆乣fineSec=2.990s`銆乣alignOrderedReferenceIcpSec=1.781s`銆乣alignLegacyIcpSec=1.199s`銆乣motionPriorSec=1.340s`銆乣referenceSec=1.007s`銆乣coarseSec=0.698s`銆乣mapUpdateSec=0.661s`銆乣retainSnapshotSec=0.309s`銆乣motionPriorNotifySec=0.130s`銆
  - adjacent source-index relative RT锛歮ean `0.441mm / 0.080deg`锛宲95 `1.150mm / 0.512deg`锛宮ax `2.514mm / 1.316deg`锛涙寜褰撳墠瑙勫垯杩欐槸璇婃柇淇″彿锛屼笉鏄鑷鍔ㄨ川閲忓惁鍐炽
- 褰撳墠缁撹猴細
  - R78 宸茶璇佹嵁鍚﹀喅骞舵挙鍥烇紝涓嶈兘浣滀负鍚庣画鏂瑰悜缁х画鎵╁睍銆
  - R79 鎭㈠嶅埌 R75/R77 閲忕骇锛岃存槑褰撳墠鏈夋晥榛樿ょ嚎浠嶆槸 R75 鍒嗘敮绾 legacy ICP suppression + R73/R74 閲嶅 fine 闄嶈椼
  - `<=1.5x legacy` 浠嶆弧瓒筹紱focused 闅捐岀害 `1.06x`锛屾湭杈剧敤鎴锋湡寰呯殑 `<=0.8x`銆
  - 涓嬩竴姝ュ繀椤讳粠鏃ュ織涓鐨勭湡瀹炰富鎴愭湰鍏ユ墜锛歱rimary fine path 鐨 `alignOrderedReferenceIcpSec + alignLegacyIcpSec 鈮 2.98s` 鍗 pipeline `41.5%`锛屽叾娆℃槸 `motionPriorSec`銆乣referenceSec`銆丆UDA TSDF map update / upload锛涗笉鑳藉啀鐢ㄥ急 key 鐨勮法璇涔 cache锛屼篃涓嶅簲缁х画鐩茬洰鍘 recovery 鍒嗘敮銆

## 2026-07-11 R80 legacyIcpReferenceRescue 娲剧敓 prior-hypothesis 鏀剁獎

- 鏁版嵁渚濇嵁锛
  - 姹囨 R74/R75/R77/R79 鐨 `TrackingV3PoseDiagnostics.csv` 鍏 `4738` 琛岋紝`parentAttemptKind=3 -> attemptKind=13` 鐨 legacyIcpReferenceRescue 娲剧敓 prior-hypothesis 鍏 `69` 琛岋紝`statusOk=0`銆乣selectedFinalRows=0`銆乣orderedReferenceIcpFailed=68`銆
  - 杩欐潯鍒嗘敮涓嶅悓浜 R76锛歊76 鏄鍘嬫帀 retry/rescue 娲剧敓鍒嗘敮涓鐨 ordered ICP 鎵ц岋紝瀵艰嚧鎴愭湰杞绉伙紱R80 鏄鐩存帴涓嶅啀鐢熸垚宸茶瘉鏄庢湭琚閫変腑鐨 `legacyIcpReferenceRescue` 娲剧敓 prior-hypothesis锛屼繚鐣 rescue 鏈浣撱乸rimary銆乸article retry銆乸ending confirmation銆
- 瀹炴柦锛
  - 鍦 `runPoseAttempt` 鍐咃紝褰 `attemptKind == legacyIcpReferenceRescue` 鏃惰烦杩 alternate prior-hypothesis 鐢熸垚銆
  - 鏂板 runtime counter锛歚legacyIcpRescuePriorHypothesisSuppressedCount`銆
  - 灏嗚 counter 鍐欏叆 `SlamSample` 鐨 `TRACKING_V3_PIPELINE_RUNTIME_SUMMARY`锛屼笉娣峰叆 session 鍒濆嬪寲 options 鏃ュ織銆
- 楠岃瘉锛
  - `git diff --check` 閫氳繃锛屼粎淇濈暀鏃㈡湁 `docs/planning/progress.md` CRLF warning銆
  - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` 閫氳繃銆
  - `dist\bin\Release\TrackingV3ContractTest.exe` 閫氳繃銆
  - focused no-mesh 杈撳嚭锛歚dist\tracking-v3-r80-suppress-legacy-rescue-priorhyp-focused-04-000-300`銆
- R80 缁撴灉锛
  - `bareEquip04_upper 000_300`锛歏3 source-neutral `7.287s`锛宭egacy no-feed `6.985s`锛宺atio `1.043x`銆
  - 瀵规瘮 R79锛歏3 source-neutral `7.304s -> 7.287s`锛宲ipeline `7.182s -> 7.166s`锛屽睘浜庡緢灏忔敹鐩婏紝涓嶆槸閫氬線 `0.8x` 鐨勪富绾裤
  - fineCalls `366 -> 353`锛宎lignFrames `366 -> 353`锛宭egacyIcpRescue prior-hypothesis suppressed `15`銆
  - `alignOrderedReferenceIcpSec=1.735s`锛宍alignLegacyIcpSec=1.274s`锛宖ineSec `3.018s`锛沷rdered ICP 灏戜簡涓浜涳紝浣 legacy ICP 娉㈠姩涓婂崌锛屾暣浣 fine 娌℃湁鏄庢樉涓嬮檷銆
  - V3 valid `289/301`锛宭egacy valid `273/301`銆
  - adjacent source-index relative RT锛歮ean `0.413mm / 0.100deg`锛宲95 `1.147mm / 0.642deg`锛宮ax `1.653mm / 1.553deg`锛屾棤 adjacent threshold hit锛涙湰杞璐ㄩ噺璇婃柇鏈鍙樺樊銆
- 褰撳墠缁撹猴細
  - R80 鍙淇濈暀涓轰綆椋庨櫓缁撴瀯娓呯悊锛屼絾閫熷害鏀剁泭寰堝皬銆
  - 鍚庣画涓嶈佺户缁闈犲皬鍒嗘敮 suppression 鏈熷緟澶у箙鎻愰燂紱R79/R80 閮芥樉绀哄墿浣欎富瑕佹垚鏈浠嶆槸涓 fine ICP 鏈浣擄細ordered-reference ICP 涓 legacy ICP 鍚堣＄害 `3.0s`銆
  - 涓嬩竴杞搴斾紭鍖 ordered-reference ICP 鐨勫疄鐜版垚鏈锛屼緥濡 residual trim / correspondence pass 鐨勬帓搴忎笌鎷疯礉銆侀 iteration 鍒嗛厤銆佹垨鏇存槑纭鐨 GPU/CPU 杈圭晫锛涗笉瑕佸啀浣跨敤寮 key 璺ㄨ涔 cache銆

## 2026-07-11 R81 nth_element trim 灏濊瘯澶辫触骞舵挙鍥

- 灏濊瘯锛
  - 灏 `trimCorrespondences()` 鐨 residual percentile 闃堝奸夋嫨浠庡叏閲 `std::sort` 鏀逛负 `std::nth_element`銆
  - 鐩鏍囨槸淇濇寔 percentile 璇涔夛紝鍚屾椂闄嶄綆 ordered-reference ICP 姣忚疆鎺掑簭寮閿銆
- 楠岃瘉锛
  - `git diff --check` 閫氳繃锛屼粎淇濈暀鏃㈡湁 `docs/planning/progress.md` CRLF warning銆
  - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` 閫氳繃銆
  - `dist\bin\Release\TrackingV3ContractTest.exe` 閫氳繃銆
  - focused no-mesh 杈撳嚭锛歚dist\tracking-v3-r81-nth-element-trim-focused-04-000-300`銆
- 缁撴灉锛
  - `bareEquip04_upper 000_300`锛歏3 source-neutral `7.320s`锛宭egacy no-feed `6.911s`锛宺atio `1.059x`銆
  - 瀵规瘮 R80锛歏3 `7.287s -> 7.320s`锛屾病鏈夐熷害鏀剁泭銆
  - fineSec `3.018s -> 2.928s` 鐪嬩技涓嬮檷锛屼絾 motionPrior/coarse 绛夊叾浠栨典笂鍗囷紝鏁翠綋 pipeline `7.166s -> 7.199s`銆
  - 璐ㄩ噺璇婃柇鏄庢樉鍙樺樊锛歏3 valid `289 -> 288`锛宒irect mean `5.207mm -> 5.912mm`锛宺elative outliers `0 -> 7`锛宎djacent relative max `1.653mm -> 3.815mm`锛宖irst adjacent hit `152->153`銆
- 澶辫触鍘熷洜锛
  - `nth_element` 淇濈暀鍚屼竴 rank 鐨勯槇鍊硷紝浣嗕笉淇濊瘉涓庡叏鎺掑簭瀹屽叏鐩稿悓鐨勮竟鐣岄泦鍚堥『搴/绛夊煎勭悊锛涘湪褰撳墠 ICP 杩浠ｄ腑锛宼rimmed correspondence 闆嗗悎鐨勭粏寰宸寮備細鏀瑰彉鍚庣画 delta锛屽睘浜庢暟鍊兼晱鎰熻矾寰勩
  - 杩欐潯绾挎病鏈夌ǔ瀹氶熷害鏀剁泭锛岃繕寮曞叆 RT 閫鍖栵紱宸叉挙鍥烇紝缁х画浣跨敤鍘 `std::sort`銆
- 褰撳墠缁撹猴細
  - 涓 fine ICP 鐨勫疄鐜扮骇浼樺寲涓嶈兘鍙鏇挎崲灞閮 STL 绠楁硶锛涢渶瑕佸厛澧炲姞鏇寸粏绮掑害鑰楁椂缁熻★紝纭璁 `collectOrderedReferenceIcpCorrespondences`銆乼rim銆乸oint-to-plane solve銆乴egacy ICP 鍚勮嚜鍗犳瘮锛屽啀鍋氭湁杈圭晫鐨勭粨鏋勬敼閫犮

## 2026-07-11 R86 Legacy ICP Breakdown Evidence

Context:
- R86 added behavior-neutral timing split inside `LegacyIcpReferenceAligner` and surfaced it in `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY`.
- The change is instrumentation only: no ICP thresholds, branch choice, reference selection, or fallback behavior was changed.
- Pre-run CPU load samples were `18,8,14,14,10`, average `12.8%`, so the focused timing was not obviously dominated by external machine load.

Verification:
- `git diff --check` passed with only the existing `docs/planning/progress.md` CRLF warning.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r86-legacy-icp-breakdown-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- V3 source-neutral runtime: `7.016s`.
- Legacy no-feed runtime: `7.183s`.
- Source-neutral ratio: `0.977x` legacy.
- Delta to preferred `0.8x`: V3 still needs about `1.270s` more saving on this row.
- Delta to hard `1.5x`: V3 is already `3.758s` inside the hard target on this row.
- V3 valid poses: `288`; legacy valid poses: `271`.

Runtime buckets:
- Pipeline total: `6.887s`.
- `fineSec=2.735s`, `motionPriorSec=1.361s`, `referenceSec=0.907s`, `coarseSec=0.720s`, `mapUpdateSec=0.665s`, `retainSnapshotSec=0.313s`, `motionPriorNotifySec=0.136s`.
- Fine summary: `alignOrderedReferenceIcpSec=1.533s`, `alignLegacyIcpSec=1.192s`.
- Ordered-reference ICP split: prepare `0.679s`, reference-pixel `0.484s`, collect `0.519s`, trim `0.179s`, solve `0.083s`, residual `0.020s`.
- Legacy ICP split: fixed point image `0.183s`, moving point image `0.206s`, core ICP `0.771s`, result read `0.000s`.

Legacy ICP trigger evidence:
- Pose diagnostic rows: `343` rows for `301` unique frames.
- Attempts: primaryReference `291`, particlePriorRetry `11`, tsdfRetry `1`, legacyIcpReferenceRescue `13`, provisionalRecoveryConfirmation `10`, priorHypothesis `17`.
- Legacy ICP attempts: `72`; used `39`; failed `33`.
- Legacy ICP by attempt: primaryReference `46`, legacyIcpReferenceRescue `13`, provisionalRecoveryConfirmation `7`, priorHypothesis `6`.
- Legacy ICP used by attempt: primaryReference `28`, legacyIcpReferenceRescue `1`, provisionalRecoveryConfirmation `7`, priorHypothesis `3`.
- Ordered-reference failure codes on legacy-ICP rows: code `5` for `68/72`, code `8` for `3/72`, code `0` for `1/72`.
- Used legacy ICP update mean/max: `1.090mm` / `3.581mm`.

RT interpretation:
- Adjacent relative mean/p95/max: `0.448455 / 1.141355 / 9.095254 mm`, `0.070766 / 0.176579 / 10.156033 deg`.
- First adjacent hit: `11->12 @sourceIndex 11`, caused by legacy step `9.139mm` versus V3 step `0.588mm`; this is diagnostic and not an automatic visual reject under the current user gate.
- No mesh was exported in this benchmark run, by design, so this row should not be used as a new visual-quality claim.

Conclusion:
- R86 falsifies the hypothesis that remaining legacy ICP cost is mainly adapter point-image copy/build. Point-image preparation is only about `0.389s`; the larger part is legacy ICP core `0.771s`.
- Blindly suppressing legacy ICP is still not justified: `39/72` attempts are used, including `28` primary-reference rows and all `7` provisional-recovery-confirmation rows.
- Even completely deleting legacy ICP would not reach the preferred `0.8x` target on this focused row by itself; the remaining saving requirement is about `1.270s`, while safe removable point-image preparation is much smaller.
- Next structural work should target duplicate fine/recovery topology and ordered-reference failure code `5`, not another branch-level suppress/revert loop.

## 2026-07-11 R87 Duplicate Legacy-Rescue Skip Rejected

Context:
- R87 tested a conservative structural cut after R86 showed repeated fine/recovery attempts on the same ordered reference.
- The attempted rule skipped `legacyIcpReferenceRescue` only when the primary attempt had already run legacy ICP, failed, and the ordered-reference ICP candidate failed with `PoseUpdateTooLarge`.
- This was intended to remove duplicated rescue work without touching ICP thresholds, reference quality thresholds, or `PointImage` / `RangeImage` ownership.

Verification before the focused run:
- `git diff --check` passed after removing a trailing blank line from `docs/planning/progress.md`; the only remaining note was the existing CRLF warning for this planning file.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Pre-run CPU load samples were `16,17,4,16,17`, average `14%`.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r87-duplicate-legacy-rescue-skip-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- V3 source-neutral runtime: `7.216s`.
- Legacy no-feed runtime: `7.250s`.
- Source-neutral ratio: `0.995x` legacy.
- V3 valid poses: `290`; legacy valid poses: `275`.
- Adjacent relative mean/p95/max: `0.432436 / 1.304948 / 2.039039 mm`, `0.031717 / 0.233963 / 1.247124 deg`.
- First adjacent hit: `296->297 @sourceIndex 296`.

Runtime evidence:
- `duplicateLegacyIcpReferenceRescueSuppressed=0`, so the new rule never actually fired on the focused row.
- R87 had `fineCalls=342`, `alignLegacyIcpCandidate=71`, `alignLegacyIcp=41`, and `alignLegacyIcpSec=1.225s`.
- R86 baseline had `fineCalls=343`, `alignLegacyIcpCandidate=72`, `alignLegacyIcp=39`, and `alignLegacyIcpSec=1.192s`.

Decision:
- R87 is rejected and the code gate was reverted because it added design surface without suppressing any work and did not improve timing.
- This reinforces the R86 conclusion: the next cut should not be another branch-level rescue suppressor. The real issue is the ordered-reference ICP code `5` / low-correspondence surface on the same reference, plus repeated alternative attempts that mostly reproduce that failure shape.

## 2026-07-11 R88 Ordered Code5 Expanded Sampling Rejected

Context:
- R86 showed many legacy-ICP rows were entered after ordered-reference ICP failed with code `5` (`too few correspondences`), often close to the unchanged `legacyProjectiveMinCorrespondences=800` gate.
- R88 tested a non-threshold structural hypothesis: only when the initial ordered-reference sample set was capped by `maxSourcePoints`, and only on a near-miss code-5 first iteration, rerun correspondence collection with the full stride-sampled valid current surface inside the same call.
- This did not lower `legacyProjectiveMinCorrespondences`, did not add dataset-specific guards, and did not reintroduce `PointImage` / `RangeImage` into V3 core.

Verification:
- `git diff --check` passed with only the existing `docs/planning/progress.md` CRLF warning.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Pre-run CPU load samples were `5,6,12,6,16`, average `9%`.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r88-ordered-code5-nearmiss-expanded-sampling-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- V3 source-neutral runtime: `7.185s`; legacy no-feed runtime: `6.978s`; ratio `1.030x`.
- V3 valid poses: `296`; legacy valid poses: `274`.
- Runtime shape: `fineSec=3.518s`, `alignOrderedReferenceIcpSec=2.826s`, `alignLegacyIcpSec=0.685s`.
- Expanded sampling fired on all targeted rows: `alignOrderedReferenceIcpExpandedSampleAttempts=45`, `Used=45`, `Rejected=0`.
- It reduced legacy ICP attempts materially (`alignLegacyIcpCandidate=45`, `alignLegacyIcp=21`) but shifted the cost into ordered-reference collection (`alignOrderedReferenceIcpCollectSec=1.596s`).

RT / quality diagnostics:
- Direct RT mean/max rose to `6.007mm / 10.701mm` and `2.781deg / 4.907deg`.
- Adjacent relative max was `2.601mm / 1.296deg`; first adjacent threshold hit was `152->153 @sourceIndex 152`.
- No mesh was exported in this benchmark, so this is not a visual acceptance row.

Decision:
- R88 is rejected and the code was reverted.
- The result proves that code-5 near-miss expansion is not free correspondence recovery. It converts legacy ICP cost into heavier ordered-reference collection and changes the accepted path enough to create a large direct RT offset.
- Do not revisit "collect more samples when close to 800" as a speed strategy. If code-5 is attacked again, it must improve correspondence quality per sampled point or reuse/accelerate collection mechanics, not increase the sample volume.

## 2026-07-11 R89-R90 Motion Prior Timing Split And Centroid Reuse

Context:
- After R88 was rejected, the next candidate bucket was `motionPriorSec` because R86 showed `motionPriorSec=1.361s`, second only to fine alignment on the focused no-mesh row.
- R89 added behavior-neutral timing decomposition to `SequentialSurfacePoseProvider` and emitted `TRACKING_V3_MOTION_PRIOR_TIMING_SUMMARY`.
- R90 then tested one narrow structural cleanup: reuse the centroid computed for an accepted retained frame when advancing both transient and tracking-only prior-chain state, instead of recomputing it twice for the same retained frame.

R89 focused no-mesh timing:
- Output root: `dist\tracking-v3-r89-motion-prior-timing-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- Pre-run CPU load samples were `6,0,11,10,16`, average `8.6%`.
- V3 source-neutral runtime: `6.835s`; legacy no-feed runtime: `6.966s`; ratio `0.981x`.
- V3 valid poses: `273`; legacy valid poses: `274`.
- Motion-prior split: `estimateCandidatesSec=1.506`, `estimatePrimarySec=0.898`, `estimateFromAnchorSec=0.951`, `lkEstimateSec=0.428`, `legacyParticleFallbackSec=0.677`, `retainFrameSec=0.321`, `centroidComputeSec=0.157`, `notifyAcceptedSec=0.123`.

R90 focused no-mesh timing:
- Output root: `dist\tracking-v3-r90-motion-prior-centroid-retain-reuse-focused-04-000-300`.
- Pre-run CPU load samples were `3,4,6,7,8`, average `5.6%`.
- V3 source-neutral runtime: `6.900s`; legacy no-feed runtime: `6.900s`; ratio `1.000x`.
- V3 valid poses: `272`; legacy valid poses: `277`.
- Motion-prior split: `estimateCandidatesSec=1.491`, `estimatePrimarySec=0.886`, `estimateFromAnchorSec=0.919`, `lkEstimateSec=0.418`, `legacyParticleFallbackSec=0.670`, `retainFrameSec=0.322`, `centroidComputeSec=0.153`, `notifyAcceptedSec=0.116`.

Decision:
- Keep the behavior-neutral timing decomposition because it identified the real sub-buckets and is useful for subsequent cuts.
- The R90 centroid reuse cleanup is technically valid but not a meaningful efficiency line: it saved only about `0.004s` in centroid work and about `0.016s` in total motion-prior timing, below run-to-run noise.
- Do not spend more time on centroid/retained-frame micro-optimizations as a route to `0.8x`.
- The largest remaining motion-prior sub-bucket is `legacyParticleFallbackSec鈮0.67s`; the next speed investigation should target why 27-30 particle fallback prior attempts remain necessary and whether their inputs/results can be structurally shared with the coarse particle path, without suppressing recovery branches by threshold.

## 2026-07-11 R91 Motion-Prior Legacy Particle Breakdown

Context:
- R91 split `legacyParticleFallbackSec` inside `LegacyParticlePoseAdapter` into fixed/moving `PointImage` build time, `ParticleTrack` core time, and legacy particle internal timing.
- This was behavior-neutral instrumentation. It does not change the particle fallback trigger, accepted pose, thresholds, branch arbitration, or V3 core data types.

Verification:
- `git diff --check` passed with only the existing `docs/planning/progress.md` CRLF warning.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Pre-run CPU load samples were `6,5,26,3,6`, average `9.2%`.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r91-motion-prior-legacy-particle-breakdown-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- V3 source-neutral runtime: `6.958s`; legacy no-feed runtime: `7.039s`; ratio `0.988x`.
- V3 valid poses: `290`; legacy valid poses: `276`.
- Pipeline: `totalSec=6.834`, `motionPriorSec=1.228`, `fineSec=2.854`, `referenceSec=0.896`, `coarseSec=0.735`, `mapUpdateSec=0.636`.

Motion-prior particle split:
- `legacyParticleAttempts=32`, `Success=29`, `Failed=3`.
- `legacyParticleFallbackSec=0.540`.
- `legacyParticleFixedPointImageSec=0.097`, `legacyParticleMovingPointImageSec=0.088`.
- `legacyParticleTrackSec=0.341`.
- Particle internals: `DataPrepare=0.020`, `RoughSearch=0.183`, `ResampleSearch=0.121`, `FineSearch=0.017`.

Reuse analysis:
- Particle-prior rows cluster in recovery windows (`194..205`, `243..282`, `295..301`) rather than appearing as routine per-frame primary work.
- Motion-prior particle fallback and coarse particle are not generally the same calculation: motion prior uses previous accepted / tracking-only frame as fixed, while coarse particle uses the selected TSDF/raycast reference as fixed. Direct result sharing would be wrong unless those references are proven identical in a specific attempt context.
- PointImage sharing can at most target about `0.185s` on this row, while the larger cost remains `ParticleTrack` search (`0.341s`). Sharing PointImage alone is unlikely to move the total ratio meaningfully.

Decision:
- Keep R91 timing instrumentation for now.
- Do not implement blind result reuse between motion-prior particle and coarse particle; the fixed reference semantics differ.
- The next viable structural line is narrower: use particle prior output as a coarse search-center signal only where coarse is still required on the same frame and reference semantics remain TSDF/raycast-based, or reduce duplicate recovery-window particle invocations by lifecycle state rather than by residual thresholds.

## 2026-07-11 R92 Predicted Search-Center Recheck Rejected

Context:
- R91 showed coarse particle alignment still costs `0.735s` on `bareEquip04_upper 000_300`, and the current CUDA/lightweight focused config had `enablePredictedPoseSearchCenter=false`.
- R92 did not retune thresholds. It created a focused candidate config from `algPara.v3.cuda-resident-lightweight-reacq-smoke.json`, enabled the existing default-off `legacyParticleReferenceUsePredictedPoseSearchCenter=true`, and preserved the previously safer boundary `legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter=false`.
- This was a recheck of an existing structural primitive under the current R91/R92 lightweight branch, not a new branch-specific rescue suppressor.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r92-predicted-center-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- V3 source-neutral runtime: `7.206s`; legacy no-feed runtime was represented by the same matrix run, with analysis common-valid count `270`.
- V3 valid poses: `290`; legacy valid poses: `276`.
- Direct RT mean/max worsened to `6.105mm / 10.463mm` and `3.200deg / 5.039deg`.
- Adjacent relative max was `2.203mm / 1.487deg`; first adjacent hit was `281->282 @sourceIndex 281`, `2.140mm / 0.849deg`.

Runtime evidence:
- `predictedPoseSearchCenterCount=35`; `nonContiguousParticleFallbackPredictedPoseSearchCenterSkipped=16`.
- Coarse timing barely improved versus R91: `0.735s -> 0.712s`, only about `0.023s` saved.
- Motion-prior particle fallback became worse: `0.540s -> 0.629s` and particle track `0.341s -> 0.419s`.
- Attempt topology did not improve materially: diagnostic rows remained `352`, primary rows stayed about `291`, particle-prior/recovery rows stayed in the same recovery-window pattern.

Decision:
- R92 is rejected. Keep the existing search-center primitive as a default-off tool, but do not enable it in the current CUDA/lightweight candidate.
- The result confirms that coarse particle search is no longer the dominant removable cost on this focused row: even when search-center fires 35 times, it only saves roughly `0.02s` and can bias the accepted path.
- The next efficiency work should target the larger current floor: repeated fine alignment and reference/ordered-reference mechanics (`fineSec鈮2.85s`, `orderedReferenceIcpSec鈮1.53s`, `legacyIcpSec鈮1.32s`, `referenceSec鈮0.90s`, `motionPriorSec鈮1.23s`), not predicted-search-center or coarse-particle micro-gating.

## 2026-07-11 R93 Recovery Ordered-ICP Suppression Rejected

Context:
- R91 showed the largest focused-row floor is still fine alignment, especially repeated ordered-reference ICP and legacy ICP in recovery windows.
- R93 tested an existing structural switch rather than threshold tuning: create `algPara.v3.cuda-resident-lightweight-reacq-suppress-recovery-ordered-r93.json` from the current CUDA/lightweight config and enable only `suppressOrderedIcpInParticlePriorRetry=true` plus `suppressOrderedIcpInRescuePriorHypothesis=true`.
- Intent was to skip known-bad ordered-reference ICP in particle/recovery alternate attempts, without changing Legacy ICP thresholds or adding dataset-specific gates.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r93-suppress-recovery-ordered-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- V3 source-neutral runtime worsened to `7.879s` runtime / `7.995s` total source-neutral, versus R91 `6.958s` runtime / `7.068s` total source-neutral.
- V3 valid poses: `289`; legacy valid poses: `270`; common valid frames: `266`.
- Direct RT mean/max: `5.817mm / 11.766mm`, `3.064deg / 5.904deg`.
- Adjacent relative max: `2.878mm / 1.590deg`; first adjacent hit `281->282 @sourceIndex 281`.

Runtime evidence:
- Fine calls increased instead of decreasing: `352 -> 384`.
- Fine timing worsened: `2.854s -> 3.386s`.
- Legacy ICP calls and time worsened: `alignLegacyIcp=43 -> 60`, `alignLegacyIcpSec=1.319s -> 1.784s`.
- Ordered ICP suppression did fire (`particlePriorRetryOrderedIcpSuppressed=11`, `rescuePriorHypothesisOrderedIcpSuppressed=10`), but it changed branch arbitration into more legacy ICP and more recovery attempts rather than reducing total work.
- Coarse and motion-prior also worsened: `coarseSec=0.735s -> 0.835s`, `motionPriorSec=1.228s -> 1.363s`.

Decision:
- R93 is rejected. Do not enable broad ordered-ICP suppression for particle/recovery alternate attempts in the current candidate.
- The failure mode is important: blindly removing an early ordered-reference attempt can make the pipeline spend more on later legacy ICP and recovery topology. This is not a valid speed cut.
- The next structural direction should reduce duplicate attempt topology at the scheduler/lifecycle level, or make primary ordered-reference ICP cheaper per successful attempt. It should not simply suppress one fine-aligner component inside alternate attempts.

## 2026-07-11 R94 Ordered-Reference Pixel Scratch Reuse Accepted Pending Visual Sweep

Context:
- R91 showed the largest focused-row floor was still fine alignment: `fineSec=2.854s`, with ordered-reference ICP at `1.526s`.
- The ordered-reference ICP split showed `alignOrderedReferenceIcpReferencePixelSec=0.491s` and `alignOrderedReferenceIcpPrepareSec=0.689s`, indicating a fixed per-call reference-pixel setup cost.
- R94 targeted that fixed setup cost directly. It does not change thresholds, branch arbitration, accepted-pose policy, Legacy special cases, or `PointImage` / `RangeImage` boundaries.

Implementation:
- `PriorPoseFineAligner` now owns a reusable ordered-reference pixel scratch buffer.
- Each ordered-reference ICP call still resets state against the current `OrderedSurfaceAccess`, so this is scratch reuse, not semantic reuse across different references.
- The cache resizes only when reference dimensions change and otherwise reuses pixel/state storage, avoiding repeated allocation and full pixel object rebuild on each ordered-reference ICP attempt.
- The matrix runner was also fixed so `--skip-existing` no longer deletes the output root before attempting to reuse `run_summary.json` files. This prevents evidence loss during interrupted matrix resumes.

Verification before/around R94:
- `git diff --check` passed, with only the existing `docs/planning/progress.md` CRLF warning.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r94-ordered-reference-cache-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- V3 source-neutral runtime: `6.228s`.
- Legacy no-feed runtime: `7.063s`.
- Focused source-neutral ratio: `0.882x`.
- V3 valid poses: `290`; legacy valid poses: `270`.
- Adjacent relative max stayed below the old diagnostic threshold: no adjacent `2mm / 2deg` hit in the focused run.
- Fine timing improved materially versus R91:
  - `fineSec`: `2.854s -> 2.202s`, saving about `0.652s`.
  - `alignOrderedReferenceIcpSec`: `1.526s -> 0.983s`.
  - `alignOrderedReferenceIcpPrepareSec`: `0.689s -> 0.187s`.
  - `alignOrderedReferenceIcpReferencePixelSec`: `0.491s -> 0.004s`.

Matrix run:
- Output root: `dist\tracking-v3-r94-ordered-reference-cache-matrix12-full-rerun`.
- Pre-run CPU samples were `2.5%, 14.0%, 0.0%, 0.0%, 6.1%`; no active unrelated `SlamSample.exe` process was observed before the matrix run.
- The matrix was run with `--legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh`, so the accepted timing comparison is V3 `runtimeRunSourceNeutralSec` versus legacy `runtimeRunNoFeedSleepSec`.
- Completed comparable rows: `11/12`. The only non-comparable row is `bareEquip04_upper 201_500`, where legacy timed out at `900s` after entering a legacy failure / ReLOC tail; V3 completed in `4.347s` with `283/300` valid poses.

R94 source-neutral ratios on the 11 completed comparable rows:
- `bareEquip01_upper 000_300`: `4.168s / 7.084s = 0.588x`, V3 valid `298/301`, legacy valid `278/301`.
- `bareEquip01_upper 201_500`: `3.751s / 7.591s = 0.494x`, V3 valid `300/300`, legacy valid `283/300`.
- `bareEquip01_upper 301_600`: `4.253s / 7.567s = 0.562x`, V3 valid `252/300`, legacy valid `285/300`.
- `bareEquip02_lower 000_300`: `4.531s / 6.436s = 0.704x`, V3 valid `101/301`, legacy valid `83/301`.
- `bareEquip02_lower 201_500`: `3.978s / 7.191s = 0.553x`, V3 valid `300/300`, legacy valid `277/300`.
- `bareEquip02_lower 301_600`: `4.502s / 7.111s = 0.633x`, V3 valid `300/300`, legacy valid `274/300`.
- `bareEquip03_upper 000_300`: `3.098s / 6.364s = 0.487x`, V3 valid `301/301`, legacy valid `287/301`.
- `bareEquip03_upper 201_500`: `4.025s / 6.750s = 0.596x`, V3 valid `300/300`, legacy valid `274/300`.
- `bareEquip03_upper 301_600`: `4.100s / 7.174s = 0.572x`, V3 valid `300/300`, legacy valid `265/300`.
- `bareEquip04_upper 000_300`: `6.813s / 6.966s = 0.978x`, V3 valid `289/301`, legacy valid `271/301`.
- `bareEquip04_upper 301_600`: `3.565s / 6.731s = 0.530x`, V3 valid `299/300`, legacy valid `232/300`.

Matrix conclusion:
- R94 reaches the hard target on all completed comparable rows: `<=1.5x` is `11/11`.
- R94 reaches the preferred `<=0.8x` target on `10/11` completed comparable rows.
- Mean source-neutral ratio on completed comparable rows is `0.609x`; median is `0.572x`; min is `0.487x`; max is `0.978x`.
- The only row above `0.8x` is `bareEquip04_upper 000_300`, which is still faster than legacy under the source-neutral timing definition.
- Adjacent RT diagnostics are not clean in the strict old sense: all completed comparison rows have at least one first adjacent hit in `comparison_results.csv`. Per the current replacement policy, this is a diagnostic signal for possible visual review, not an automatic rejection, because the user has repeatedly confirmed visually acceptable meshes even when strict adjacent RT reports excursions.

Decision:
- Keep R94. This is the first broad matrix result that is structurally faster than legacy by the corrected source-neutral Tracking-core timing metric.
- Do not keep chasing the old strict adjacent RT line as a hard gate unless a mesh or world-pose failure is visually evident.
- Do not classify `bareEquip04_upper 201_500` as a V3 speed failure; the missing ratio is caused by legacy timeout, while V3 completed normally. If that row is needed for a report table, rerun only legacy separately or mark it as `legacy timeout`.
- Next speed work should not return to rejected R92/R93 branch suppression. The remaining high-value target after R94 is the ordered-reference ICP correspondence collection/projection loop (`alignOrderedReferenceIcpCollectSec` stayed roughly flat in the focused run), plus the still-visible reference, legacy ICP core, and motion-prior buckets.

## 2026-07-11 R95 Ordered-Reference Collect Inner-Loop Micro-Optimization Rejected

Context:
- After R94 removed the ordered-reference pixel setup bottleneck, the focused row still showed `alignOrderedReferenceIcpCollectSec` around `0.5s`.
- R95 tested a behavior-intended inner-loop cleanup inside `collectOrderedReferenceIcpCorrespondences`: pre-normalize the transformed source normal once per sample, skip duplicate center-pixel evaluation in the fallback radius search, and reuse normalized target normals where possible.
- This was not threshold tuning and did not intentionally change branch arbitration.

Focused no-mesh run:
- Output root: `dist\tracking-v3-r95-ordered-reference-collect-normalized-focused-04-000-300`.
- Dataset/range: `bareEquip04_upper 000_300`.
- Pre-run CPU samples were `13.9%, 1.0%, 2.3%, 3.4%, 13.3%`; no active unrelated `SlamSample.exe` process was observed.
- V3 source-neutral runtime: `6.590s`.
- Legacy no-feed runtime: `6.936s`.
- Ratio: `0.950x`.
- V3 valid poses: `290/301`; legacy valid poses: `275/301`.
- Adjacent relative max: `3.241878mm / 1.885678deg`; first adjacent diagnostic hit `sourceIndex=152`, `2.011408mm / 0.690767deg`.

Runtime evidence:
- `alignOrderedReferenceIcpCollectSec` only moved from the R94 focused value of roughly `0.516s` to `0.500s`.
- Overall focused source-neutral runtime worsened versus R94 focused `6.228s -> 6.590s`.
- The strict adjacent diagnostic also became worse versus the R94 focused run, which had no adjacent `2mm / 2deg` hit.

Decision:
- R95 is rejected and the code was reverted.
- The attempted inner-loop cleanup was too small and too sensitive to justify keeping: it barely touched the collect bucket and lost total runtime.
- Do not keep spending effort on tiny arithmetic/normalization reshuffles inside collect unless profiler evidence shows a larger local win.
- The next viable speed direction should be structural: reduce how many ordered-reference ICP collect passes are required, or reduce reference / legacy ICP / motion-prior buckets with evidence, not micro-optimize the same accepted path.

## 2026-07-12 R96 Pending-Recovery Confirmation Cache Evaluated

Context:
- R94 already made V3 structurally faster than legacy under the corrected source-neutral Tracking-core metric, but `bareEquip04_upper 000_300` remained the only completed comparable row above the preferred `<=0.8x` target (`0.978x`).
- R94 diagnostics showed repeated `provisionalRecoveryConfirmation` / `priorHypothesis` attempts on the same source index during recovery tails. R96 tested one structural cut: cache the pending-recovery-confirmation attempt within a single frame so the early prioritized path and the later confirmation hook cannot execute the same confirmation attempt twice.
- This is not threshold tuning and does not add dataset-specific acceptance logic. It also does not move `PointImage` / `RangeImage` into V3 core.

Implementation:
- `BasicTrackingPipeline::processFrame` now holds a per-frame `cachedPendingRecoveryConfirmationAttempt` plus `pendingRecoveryConfirmationEvaluated` flag.
- Both the prioritized pending-recovery path and `maybeRunPendingRecoveryConfirmation()` consume the same optional attempt result.
- If the cached accepted attempt is moved into `finalAttempt`, the optional is reset, so it is not reused after ownership transfer.

Verification:
- `git diff --check` passed, with only the existing `docs/planning/progress.md` CRLF warning.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused and meshcheck evidence:
- Focused no-mesh `bareEquip04_upper 000_300`: output `dist\tracking-v3-r96-pending-confirmation-cache-focused-04-000-300`, V3 `5.441s`, legacy `6.981s`, ratio `0.779x`; valid poses were `267/301` for V3 and `275/301` for legacy, so this was not accepted solely on timing.
- Mesh-enabled check `bareEquip04_upper 000_300`: output `dist\tracking-v3-r96-pending-confirmation-cache-meshcheck-04-000-300`, V3 source-neutral `5.845s`, legacy no-feed `7.041s`, ratio `0.830x`; V3 valid `291/301`, legacy valid `275/301`; V3 mesh `77,660` vertices / `146,939` faces, legacy mesh `72,533` vertices / `137,457` faces.
- Mesh paths for visual review if needed:
  - V3: `D:\code\slam-refactor\dist\tracking-v3-r96-pending-confirmation-cache-meshcheck-04-000-300\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - Legacy: `D:\code\slam-refactor\dist\tracking-v3-r96-pending-confirmation-cache-meshcheck-04-000-300\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`

Matrix / supplement evidence:
- Main matrix root: `dist\tracking-v3-r96-pending-confirmation-cache-matrix12`.
- One matrix row, `bareEquip03_upper 301_600`, produced a non-credible stale run (`33450.550s`, valid `1/300`) caused by a long input/load stall and empty-map recovery tail. A fresh rerun at `dist\tracking-v3-r96-repro-bareEquip03-301-600-fresh` completed normally: V3 `4.402s`, legacy `7.125s`, ratio `0.618x`, V3 valid `299/300`, legacy valid `267/300`.
- `bareEquip01_upper 000_300` also had a non-repro matrix quality anomaly (`215/301` valid), while a fresh meshcheck at `dist\tracking-v3-r96-quality-meshcheck-01-000-300` completed normally: V3 `4.332s`, legacy `7.200s`, ratio `0.602x`, V3 valid `299/301`, legacy valid `273/301`; V3 mesh `88,036` vertices / `167,251` faces, legacy mesh `75,592` vertices / `144,003` faces.
- `bareEquip04_upper 201_500` remains non-comparable because legacy timed out again; V3 completed `3.407s` with `299/300` valid poses.

R96 combined source-neutral rows with fresh/supplement replacements for non-repro anomalies:
- `bareEquip01_upper 000_300`: `4.332s / 7.200s = 0.602x`, V3 valid `299/301`, legacy valid `273/301`.
- `bareEquip01_upper 201_500`: `3.719s / 7.437s = 0.500x`, V3 valid `300/300`, legacy valid `282/300`.
- `bareEquip01_upper 301_600`: `4.253s / 7.411s = 0.574x`, V3 valid `252/300`, legacy valid `285/300`.
- `bareEquip02_lower 000_300`: `4.713s / 6.590s = 0.715x`, V3 valid `101/301`, legacy valid `181/301`.
- `bareEquip02_lower 201_500`: `4.034s / 7.151s = 0.564x`, V3 valid `299/300`, legacy valid `273/300`.
- `bareEquip02_lower 301_600`: `4.567s / 7.059s = 0.647x`, V3 valid `300/300`, legacy valid `277/300`.
- `bareEquip03_upper 000_300`: `3.369s / 6.370s = 0.529x`, V3 valid `301/301`, legacy valid `273/301`.
- `bareEquip03_upper 201_500`: `4.133s / 8.372s = 0.494x`, V3 valid `300/300`, legacy valid `277/300`.
- `bareEquip03_upper 301_600`: `4.402s / 7.125s = 0.618x`, V3 valid `299/300`, legacy valid `267/300`.
- `bareEquip04_upper 000_300`: `6.490s / 6.935s = 0.936x`, V3 valid `273/301`, legacy valid `274/301`.
- `bareEquip04_upper 301_600`: `4.302s / 6.866s = 0.627x`, V3 valid `299/300`, legacy valid `224/300`.

Decision:
- R96 is not a clean overall replacement for R94. It improves the R94 worst row directionally (`bareEquip04_upper 000_300` max ratio moves from about `0.978x` to `0.936x` in the combined no-mesh view and `0.830x` in the meshcheck), but the combined mean is `0.619x` versus R94's `0.609x`, and several rows are slightly slower.
- R96 does not change the hard conclusion: V3 is already within `1.5x` legacy on all completed comparable rows and reaches the preferred `<=0.8x` target on `10/11` comparable rows.
- Treat R96 as a narrow recovery-topology candidate, not the next accepted baseline yet. The next high-value step should not keep adding small branch caches; it should either keep R94 as the accepted baseline or redesign the recovery scheduler so duplicate attempts are impossible by construction and measurable before/after on the full matrix.

### R96 Code Disposition

- After full/supplement validation, the R96 pending-recovery confirmation cache was removed from `BasicTrackingPipeline.cpp` and not kept as the active baseline.
- Reason: it improved `bareEquip04_upper 000_300` directionally but did not improve the combined matrix mean versus R94, and it added another branch-local cache rather than resolving the duplicate-attempt topology at the scheduler level.
- Active baseline returns to R94 ordered-reference scratch reuse plus the existing CUDA/lightweight configuration. R96 evidence remains in this document as a rejected/evaluated branch.

## 2026-07-12 R97 Frame-Attempt Cache Rejected

Context:
- After R96 was removed, the remaining slow path on `bareEquip04_upper 000_300` was still recovery-tail attempt topology rather than a single ICP kernel.
- R97 tested a frame-local attempt cache keyed by attempt kind, reference source, prior source, initial pose, and ICP suppression flags. The goal was to avoid executing the same fine-alignment signature multiple times within one source frame.

Focused evidence:
- Focused output: `dist\tracking-v3-r97-frame-attempt-cache-focused-04-000-300`.
- V3 source-neutral runtime: `6.490s`; legacy no-feed runtime: `7.039s`; ratio `0.922x`.
- V3 valid poses: `291/301`; legacy valid poses: `269/301`.
- Runtime summary showed `duplicateAttemptSuppressed=8`, `fineCalls=346`, `alignLegacyIcp=42`, `alignOrderedReferenceIcpFailed=94`.
- This was better than the noisy post-R96-revert focused run (`7.173s`) but not clearly better than R94 focused (`6.228s`) or enough to change the baseline.

Matrix evidence:
- Matrix output: `dist\tracking-v3-r97-frame-attempt-cache-matrix12`.
- Completed comparable rows: `11/12`; `bareEquip03_upper 301_600` had legacy timeout again while V3 completed normally.
- Source-neutral matrix result: `<=1.5x` on `11/11`; `<=0.8x` on `10/11`; mean `0.618x`, median `0.578x`, max `0.970x`, min `0.510x`.
- R94 comparison was mean `0.609x`, median `0.572x`, max `0.978x`. R97 only nudged the worst row from `0.978x` to `0.970x` while worsening the mean.

Decision:
- R97 was removed from active code and is not a new baseline.
- Reason: it added another branch-local cache and did not produce a broad structural speedup. The evidence supports the diagnosis that duplicate recovery attempts exist, but not this local cache as the right fix.
- Next speed work should target the largest remaining measured buckets without branch-cache proliferation: legacy ICP fixed/moving PointImage preparation plus core ICP cost, and broader recovery scheduler design if that remains dominant after ICP-cost reduction.

## 2026-07-12 R100 legacy ICP adapter reuse matrix conclusion

- Candidate: `LegacyIcpReferenceAligner` keeps legacy PointImage handling inside the adapter, avoids copying native fixed references, and reuses the current-frame moving PointImage for repeated legacy ICP attempts on the same frame.
- Rejected sub-candidate: `LegacyParticlePoseAdapter` PointImage caching was tried as R99 and removed. It did not improve total runtime and worsened the `bareEquip04_upper 000_300` RT diagnostic, so particle fallback still rebuilds fixed/moving PointImage per attempt.
- Verification passed after reverting R99 particle cache:
  - `git diff --check`
  - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused R100 row `bareEquip04_upper 000_300`:
  - V3 source-neutral `6.116s`, legacy no-feed `7.068s`, ratio `0.865x`.
  - This is better than the focused R94-like worst-row result, but still not under the preferred `0.8x` target.
- R100 full matrix summary under `dist\tracking-v3-r100-legacy-icp-reuse-matrix12`:
  - Comparable rows: `11/12`; `bareEquip04_upper 201_500` still lacks a legacy timing row.
  - `<=1.5x`: `11/11`.
  - `<=0.8x`: `10/11`.
  - Mean ratio `0.628x`, median `0.593x`, max `0.914x`.
- Compared with accepted R94 matrix:
  - R94 mean `0.609x`, median `0.572x`, max `0.978x`.
  - R100 improves only the worst row `bareEquip04_upper 000_300` from `0.978x` to `0.914x`, but worsens most other rows and raises the mean.
- Decision:
  - Do not promote R100 as the new global baseline yet.
  - Keep the evidence as a targeted candidate for the worst row only.
  - Next optimization should not expand PointImage caching. The remaining worst-row cost is distributed across fine alignment, motion prior particle fallback, reference build, and map/retained snapshot work:
    - `bareEquip04_upper 000_300` R100: `fineSec=2.112`, `motionPriorSec=1.383`, `referenceSec=0.917`, `mapUpdateSec=0.641`, `retainSnapshotSec=0.305`, `motionPriorNotifySec=0.129`.
    - Fine split: `alignOrderedReferenceIcpSec=1.014`, `alignLegacyIcpSec=1.090`, `alignLegacyIcpCoreSec=0.732`.
    - Motion prior split: `legacyParticleFallbackSec=0.659`, `legacyParticleTrackSec=0.437`.

## 2026-07-12 R101 No-Mesh Final-Mesh Journal Gating Accepted as Benchmark Hot-Path Fix

Context:
- R94 remains the accepted structural tracking baseline before this change: ordered-reference scratch reuse improved the matrix to `<=1.5x 11/11`, `<=0.8x 10/11`, mean `0.609x`, median `0.572x`, max `0.978x` on completed comparable rows.
- R100 legacy ICP adapter reuse improved only the worst row but worsened most other rows, so it was not promoted.
- The next profiler-supported issue was not tracking accuracy or ICP math: no-mesh benchmark runs still retained the final-mesh journal even when `--skip-v3-tsdf-mesh` disabled mesh extraction/export. That paid accepted-frame retention cost in the source-neutral tracking benchmark path.

Implementation kept:
- In `SlamSample/SlamSample.cpp`, `RunTrackingV3Smoke()` now gates `TrackingReferenceSurfaceMapServiceOptions::retainAcceptedFramesForFinalMesh` and `flushAcceptedFrameJournalForFinalMesh` on `outputOptions.exportOctreeTsdfMesh`.
- Result: no-mesh benchmark runs do not retain the final-mesh journal, while mesh-enabled visual/PLY runs still retain accepted frames for final TSDF mesh extraction.
- This is a measurement/hot-path correction, not threshold tuning, not RT special-casing, and it does not move `PointImage` / `RangeImage` into V3 core.

Repair needed during R101:
- R100 revert had accidentally removed instrumentation-only API required by current summaries.
- Restored only timing fields and summary accessors in `LegacyIcpReferenceAligner` / `LegacyParticlePoseAdapter`; caching/reuse behavior from R100/R99 remains removed.
- Verification after repair:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused validation:
- Clean no-mesh focused row: `dist\tracking-v3-r101-no-mesh-journal-gated-focused-04-000-300-clean`.
- `bareEquip04_upper 000_300`: V3 source-neutral `6.118s`, legacy no-feed `6.928s`, ratio `0.883x`; V3 valid `290/301`, legacy valid `272/301`.
- Log confirmed `finalMeshJournalFrames=0`, `finalMeshJournalFlushSec=0.000`, `meshExtractSec=0.000`.
- This shows the gating worked, but the single focused row alone was not enough to promote the change; full matrix was required.

Matrix validation:
- Main matrix root: `dist\tracking-v3-r101-no-mesh-journal-gated-matrix12`.
- One row in the first matrix pass, `bareEquip02_lower 000_300` legacy, crashed once with return code `3221225477` before producing harness timing. A clean focused rerun at `dist\tracking-v3-r101-no-mesh-journal-gated-focused-02-000-300-clean` completed normally and was used only to fill that legacy timing hole.
- Combined R101 source-neutral result across 12 comparable rows:
  - `<=1.5x`: `12/12`.
  - `<=0.8x`: `11/12`.
  - Mean ratio: `0.541x`.
  - Median ratio: `0.524x`.
  - Max ratio: `0.874x`.
- Per-row timings:
  - `bareEquip01_upper 000_300`: `3.780s / 7.188s = 0.526x`, V3 valid `299/301`, legacy valid `283/301`.
  - `bareEquip01_upper 201_500`: `3.379s / 7.619s = 0.443x`, V3 valid `300/300`, legacy valid `286/300`.
  - `bareEquip01_upper 301_600`: `3.961s / 7.491s = 0.529x`, V3 valid `251/300`, legacy valid `243/300`.
  - `bareEquip02_lower 000_300`: `4.639s / 6.513s = 0.712x`, V3 valid `101/301`, legacy valid `92/301`.
  - `bareEquip02_lower 201_500`: `3.348s / 7.140s = 0.469x`, V3 valid `300/300`, legacy valid `265/300`.
  - `bareEquip02_lower 301_600`: `4.185s / 6.915s = 0.605x`, V3 valid `299/300`, legacy valid `277/300`.
  - `bareEquip03_upper 000_300`: `2.872s / 6.409s = 0.448x`, V3 valid `301/301`, legacy valid `273/301`.
  - `bareEquip03_upper 201_500`: `3.937s / 13.279s = 0.296x`, V3 valid `300/300`, legacy valid `275/300`.
  - `bareEquip03_upper 301_600`: `3.698s / 7.088s = 0.522x`, V3 valid `300/300`, legacy valid `273/300`.
  - `bareEquip04_upper 000_300`: `6.282s / 7.188s = 0.874x`, V3 valid `291/301`, legacy valid `276/301`.
  - `bareEquip04_upper 201_500`: `3.764s / 6.810s = 0.553x`, V3 valid `300/300`, legacy valid `266/300`.
  - `bareEquip04_upper 301_600`: `3.596s / 6.931s = 0.519x`, V3 valid `299/300`, legacy valid `246/300`.

R101 versus R94:
- R101 improves every common comparable row versus R94 in the measured matrix comparison.
- Mean improves from `0.609x` to `0.541x`.
- Median improves from `0.572x` to `0.524x`.
- Worst completed ratio improves from `0.978x` to `0.874x`.
- The hard `<=1.5x` target is now met on `12/12` comparable rows.
- The preferred `<=0.8x` target is met on `11/12` rows; only `bareEquip04_upper 000_300` remains above preferred target at `0.874x`, but it is still faster than legacy.

Mesh-enabled validation:
- Mesh-enabled smoke root: `dist\tracking-v3-r101-mesh-enabled-smoke-04-000-300`.
- `bareEquip04_upper 000_300` with V3 TSDF mesh enabled: V3 source-neutral runtime `6.081s`, legacy no-feed `7.108s`, tracking-core ratio `0.856x` before mesh extraction cost.
- V3 mesh extraction itself cost `2.833s`; this remains outside tracking-core source-neutral comparison and is only paid when visual mesh output is requested.
- Log confirmed mesh-enabled path still retains journal: `finalMeshJournalFrames=290`.
- V3 PLY exists with `77,477` vertices / `146,700` faces; legacy PLY exists with `71,729` vertices / `136,112` faces.
- Mesh paths for visual review if needed:
  - V3: `D:\code\slam-refactor\dist\tracking-v3-r101-mesh-enabled-smoke-04-000-300\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - Legacy: `D:\code\slam-refactor\dist\tracking-v3-r101-mesh-enabled-smoke-04-000-300\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`

Decision:
- Accept R101 as the current active benchmark/hot-path fix on top of the R94 structural baseline.
- It is a safe retained change because it removes a no-mesh-only cost that should not be in the tracking-core benchmark, while preserving mesh-enabled behavior for visual checks.
- Current conclusion: Tracking V3 is faster than legacy on all 12 comparable rows under the corrected source-neutral tracking-core timing; it is within `1.5x` on `12/12` and reaches the preferred `0.8x` target on `11/12`.
- The remaining gap to the user's preferred `0.8x` target is localized to `bareEquip04_upper 000_300`, where R101 is `0.874x`. Next optimization should target the measured dominant buckets for that row, not broad threshold changes.

Next optimization direction:
- Do not continue PointImage cache expansion or branch-local duplicate-attempt caches unless new profiler evidence supports it.
- Remaining `bareEquip04_upper 000_300` R101 no-mesh buckets still show distributed cost: ordered-reference ICP, legacy ICP, motion-prior particle fallback, resident-reference acquire, retained-frame handling, and accepted-frame update.
- High-value next step is a scheduler-level attempt budget / attempt DAG cleanup that prevents duplicate recovery/fine/coarse attempt topology by construction, paired with per-attempt timing counters already present in diagnostics.
- Secondary target is mesh extraction only if visual-output wall time becomes the user-facing metric; it is not currently part of the tracking-core benchmark target.

## 2026-07-12 R104 Same-Particle Legacy-ICP Rescue Skip Rejected

Context:
- R101 remains the active accepted benchmark/hot-path fix: no-mesh benchmark runs no longer retain the final-mesh journal, and the corrected 12-row source-neutral matrix is `<=1.5x 12/12`, `<=0.8x 11/12`, mean `0.541x`, worst `bareEquip04_upper 000_300` at `0.874x`.
- After R102/R103 were rejected, the next narrow hypothesis was to skip legacy-ICP rescue only when a failed attempt had already used `ParticleFallback` and legacy ICP had already failed, avoiding a same-prior duplicate rescue without changing thresholds.

Focused validation:
- First focused root: `dist\tracking-v3-r104-same-particle-rescue-skip-focused-04-000-300`.
- Rerun root after correcting the optional-result check: `dist\tracking-v3-r104-same-particle-rescue-skip-focused-04-000-300-rerun`.
- Rerun timing on `bareEquip04_upper 000_300`: V3 source-neutral `6.018s`, legacy no-feed `7.031s`, ratio `0.856x`; V3 valid `291/301`, legacy valid `274/301`.
- Runtime summary showed `legacyIcpSameParticleRescueSuppressed=0`, so the rule never fired. The apparent timing movement is measurement noise / unrelated run variance, not a proven speedup.
- Diagnostics also showed the supposed duplicate cases were not actually same-prior primary attempts in the current pipeline: examples such as source `272` and `279` had primary prior `ConstantVelocity` followed by a `ParticleFallback` legacy-ICP rescue. Source `193` is the important counterexample where this CV-to-particle rescue is accepted and improves residual materially.

Decision:
- R104 is rejected and reverted. Do not keep the new counter or guard because it adds design surface with zero observed effect.
- The tighter conclusion is that legacy-ICP rescue is still a valuable CV-to-particle branch in some frames; the failed cases are expensive, but cannot be removed by a same-prior heuristic.
- Next work should use the already measured buckets instead of another rescue suppressor: `alignLegacyIcpSec`, ordered-reference ICP collect/trim, and motion-prior particle fallback. If attacking rescue again, it needs a pre-rescue predictor that distinguishes accepted CV-to-particle rescue from failed CV-to-particle rescue using logged geometry/support evidence, not a static branch-kind rule.

## 2026-07-12 R105 Legacy-ICP Capture-Radius Precheck Evaluated

Context:
- R101/R104 analysis showed full-matrix legacy ICP attempts with `legacyIcpInitialStepMm > 10mm` had `0` successful adoptions across `37` attempts, while successful legacy ICP maxed at about `9.53mm`.
- R105 implemented a precheck before invoking the legacy ICP adapter: skip legacy ICP when the current-to-reference initial translation exceeds `2 * max(legacyIcpDistanceMm)`. With the active config this is `10mm`, derived from the existing ICP correspondence radius rather than a new tuned threshold.

Focused validation:
- Output root: `dist\tracking-v3-r105-legacy-icp-capture-radius-focused-04-000-300`.
- Build and `TrackingV3ContractTest.exe` passed before the run.
- `bareEquip04_upper 000_300`: V3 source-neutral `6.108s`, legacy no-feed `7.034s`, ratio `0.868x`; V3 valid `290/301`, legacy valid `277/301`.
- R101 comparison on the same matrix row was V3 `6.282s`, legacy `7.188s`, ratio `0.874x`; V3 valid `291/301`, legacy valid `276/301`.
- Runtime effect: `alignLegacyIcpSkippedOutsideCaptureRadius=13`, `alignLegacyIcpSec 1.249s -> 1.172s`, `fineSec 2.269s -> 2.188s`. This is a real trigger but only about `0.08s` focused-row saving.
- Quality/RT signal was not cleaner: R105 first adjacent relative threshold hit moved to `152->153` with `2.661mm / 1.250deg`; R101 first adjacent hit was `268->269` with `2.077mm / 1.286deg`. The first R105 hit happens before any inferred skipped source, so it is not direct evidence that the precheck caused that branch, but the run does not improve the RT picture either.

Decision:
- R105 is not enough to reach the preferred `<=0.8x` target and does not justify expanding legacy-ICP branch gating further.
- Keep this as an evaluated candidate for now only if follow-up full-matrix evidence shows no visual/coverage regression; otherwise revert it. The measured saving is too small to be the main path.
- Next implementation work should shift from branch gating to implementation cost: reducing ordered-reference ICP collect/prepare work or legacy ICP adapter build/core cost. The repeated failed-rescue topology has been mined enough for static guards; further cuts need either better predictors from geometry support or lower-cost implementations.

## 2026-07-12 R105 Full-Matrix Rejection and Revert

Context:
- After the focused R105 run showed a small improvement only on `bareEquip04_upper 000_300`, a full 12-case matrix was run before deciding whether to keep the branch gate.
- Output root: `dist\tracking-v3-r105-legacy-icp-capture-radius-matrix12`.
- Timing comparison uses V3 `harnessRuntimeRunSourceNeutralSec` versus legacy `harnessRuntimeRunNoFeedSleepSec`; mesh export and feed sleep remain excluded from the tracking-core benchmark.

Full-matrix evidence:
- R105 comparable rows with complete V3/legacy timing: `11`.
- R105 result: `<=1.5x 11/11`, `<=0.8x 10/11`, mean ratio `0.581x`, median `0.551x`, worst `0.839x`.
- Accepted R101 active baseline remains better overall on the same extracted matrix timing set: `<=1.5x 11/11`, `<=0.8x 10/11`, mean ratio `0.526x`, median `0.522x`, worst `0.874x`; the prior combined R101 evidence remains `<=1.5x 12/12`, `<=0.8x 11/12`, mean `0.541x`, median `0.524x`, worst `0.874x`.
- R105 improved only the previous worst row `bareEquip04_upper 000_300`: V3 `6.282s -> 5.915s`, ratio `0.874x -> 0.839x`, with V3 valid world poses `291 -> 290`.
- R105 worsened most other V3 timings: examples include `bareEquip02_lower 201_500` `3.348s -> 3.835s`, `bareEquip03_upper 000_300` `2.872s -> 3.246s`, and `bareEquip01_upper 301_600` `3.961s -> 4.300s`.

Decision:
- R105 is rejected and reverted from active code.
- Reason: the capture-radius skip was a real branch gate but not a structural cost reduction. It traded a narrow worst-row improvement for broader matrix slowdown and added another design threshold/log surface.
- The revert removes only the R105-specific `legacyIcpSkippedOutsideCaptureRadius` branch gate and its dedicated summary fields. It preserves previously accepted instrumentation such as ordered-reference ICP timing split and legacy ICP fixed/moving/core/result timing.

Next structural direction:
- Do not add more static legacy-ICP rescue suppressors unless logs show a predictor with broad matrix benefit.
- Focus next on implementation cost rather than branch gating:
  - ordered-reference ICP collect/reference-pixel/trim/solve implementation cost,
  - legacy ICP adapter fixed/moving image and core execution cost,
  - motion-prior particle fallback cost,
  - scheduler-level duplicate attempt topology when it is measurable across rows.

## 2026-07-12 R106 Ordered-Reference Trim Implementation Cut

Context:
- R105 showed that branch gating around legacy ICP did not produce a broad structural win.
- R101 bucket analysis across 12 V3 rows showed fine alignment as the largest stable cost center: `alignTotalSec` was about `31.5%` of source-neutral runtime, and ordered-reference ICP alone was about `24.4%`.
- Inside ordered-reference ICP, `trimCorrespondences()` sorted all residuals every iteration even though the code only needs the percentile threshold.

Implementation:
- Replaced the full residual sort in `trimCorrespondences()` with `std::nth_element`.
- This preserves the same threshold-selection semantics for the percentile index and keeps the same final inclusion rule: correspondences with residual `<= threshold` are retained.
- No thresholds, validator gates, dataset-specific cases, or RT special handling were changed.
- No `PointImage` / `RangeImage` was introduced into V3 core.

Verification:
- `git diff --check` passed.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused evidence:
- Output root: `dist\tracking-v3-r106-nth-element-trim-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `5.447s`, legacy no-feed `7.296s`, ratio `0.747x`.
- V3 valid world poses: `290/301`; legacy valid world poses: `276/301`.
- Ordered-reference trim bucket dropped materially on the focused row: about `0.173s` in R101 to `0.054s` in R106.
- Ordered-reference ICP bucket dropped from about `1.011s` in R101 to `0.896s` in R106 focused.

Matrix and rerun evidence:
- First R106 matrix root: `dist\tracking-v3-r106-nth-element-trim-matrix12`.
- The first R106 full matrix had legacy-run anomalies: `bareEquip01_upper 201_500` legacy produced only `5` valid poses, and `bareEquip02_lower 000_300` legacy crashed with return code `3221225477`. Treat that matrix's ratio summary as contaminated by legacy instability.
- Despite the ratio caveat, the V3 bucket-level signal was consistent: every row reduced `alignOrderedReferenceIcpTrimSec` by roughly `0.06s..0.17s`, and ordered-reference ICP time dropped on every row.
- V3-only rerun root: `dist\tracking-v3-r106-nth-element-trim-v3-rerun-matrix12`.
- V3-only rerun confirmed the trim bucket remained low and stable, typically around `0.053s..0.073s` versus R101's `0.173s..0.240s` on full-valid rows.
- Total V3 runtime still fluctuated because legacy ICP and particle fallback branches vary by run and dataset; the implementation cut should be judged by the stable bucket-level reduction rather than one noisy total-runtime pass.

Decision:
- Keep R106 as a low-risk implementation optimization candidate.
- It is not another tuning rule or rescue suppressor; it removes unnecessary `O(n log n)` sorting from a hot path and keeps the same percentile threshold behavior.
- It does not by itself solve the remaining `bareEquip04_upper 000_300` variance, because that row is still dominated by legacy ICP and particle fallback spikes after ordered-reference trim is reduced.

Next structural direction:
- Continue attacking implementation cost rather than adding branch gates.
- The next highest-value target is ordered-reference correspondence collection, because it remains about `0.4s..0.5s` per full-valid row and dominates the ordered-reference bucket after R106.
- Secondary target remains legacy ICP / particle fallback implementation cost on `bareEquip04_upper 000_300`, but previous PointImage cache expansion attempts were mixed, so any new work must be narrower and evidence-driven.

## 2026-07-12 R107 Source-Normal Precompute Rejected and Reverted

Context:
- After R106 reduced ordered-reference trim cost, the remaining ordered-reference hotspot was correspondence collection.
- A narrow implementation attempt moved source-normal normalization from each candidate correspondence to once per sampled source point.

Focused evidence:
- Output root: `dist\tracking-v3-r107-source-normal-precompute-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `5.507s`, legacy no-feed `7.271s`, ratio `0.757x`.
- V3 valid world poses stayed `290/301`, matching the R106 focused run.
- Ordered-reference collect changed only from `0.527s` in R106 focused to `0.520s` in R107 focused.
- Total V3 time was slightly worse than R106 focused (`5.447s -> 5.507s`) because motion-prior particle and legacy ICP cost moved up in that run.

Decision:
- R107 was reverted.
- Reason: the code surface increased while the measured collect reduction was only about `0.007s` on the target row. This is not enough to justify retaining another helper/signature variant.
- R106 remains retained as the current implementation-level optimization because it gives a stable and material trim-bucket reduction.

## 2026-07-12 R108 Cached Reference Pixel Fast Path Rejected and Reverted

Context:
- After R107 was rejected, a narrower implementation attempt kept the per-sample source-normal precompute only for cached reference pixels and avoided re-normalizing already cached target normals.
- The intended target was ordered-reference correspondence collection, not validator thresholds or rescue branch behavior.

Focused evidence:
- Output root: `dist\tracking-v3-r108-cached-reference-pixel-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `5.917s`, legacy no-feed `7.210s`, ratio `0.821x`.
- V3 valid world poses dropped from the R106 focused `290/301` to `272/301`.
- Ordered-reference collect did improve from `0.527s` in R106 focused to `0.473s`, and ordered-reference ICP improved from `0.896s` to `0.843s`.
- The branch behavior shifted badly: particle fallback attempts rose to `48`, V3 rejected motion count rose to `29`, and total V3 runtime worsened (`5.447s -> 5.917s`).

Decision:
- R108 is rejected and reverted.
- Reason: even though it reduced the collect bucket, it changed numerical correspondence behavior enough to perturb later tracking decisions and coverage. That is not acceptable for this phase.
- Retained active optimization remains R106 only: `trimCorrespondences()` uses `std::nth_element` instead of full sort.

## 2026-07-12 R110 Native Fixed PointImage No-Copy Adapter Check

Context:
- After R106 retained `std::nth_element` for ordered-reference trim, the remaining focused-row cost was dominated by legacy ICP / particle adapter execution rather than trim.
- `IcpBaseOnCam::realTime_icp_and_check_teeth(...)` and `ParticleTrack::partical_track_teeth(...)` accept `const PointImage&`, so the native fixed reference does not need to be copied before calling legacy ICP.

Implementation:
- In `LegacyIcpReferenceAligner`, when the fixed reference arrives as a native legacy `PointImage`, pass it through as a const pointer for the ICP call instead of copying it into a local `LegacyPointImageTensorBuild`.
- This stays strictly inside the legacy adapter boundary; no `PointImage` / `RangeImage` was introduced into V3 core.
- No thresholds, branch gates, validators, or dataset-specific rules were changed.

Verification:
- `git diff --check` passed.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused evidence:
- No-mesh focused root: `dist\tracking-v3-r110-native-fixed-pointimage-no-copy-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `5.358s`, legacy no-feed `7.130s`, ratio `0.751x`; V3 valid `290/301`, legacy valid `268/301`.
- Mesh-enabled smoke root: `dist\tracking-v3-r110-native-fixed-pointimage-no-copy-mesh-smoke-04-000-300`.
- Mesh-enabled tracking-core timing: V3 source-neutral `5.669s`, legacy no-feed `7.183s`, ratio `0.789x`; V3 mesh exists with `77,280` vertices / `146,258` faces, legacy mesh exists with `71,029` vertices / `134,980` faces.
- Mesh paths for visual review if needed:
  - V3: `D:\code\slam-refactor\dist\tracking-v3-r110-native-fixed-pointimage-no-copy-mesh-smoke-04-000-300\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - Legacy: `D:\code\slam-refactor\dist\tracking-v3-r110-native-fixed-pointimage-no-copy-mesh-smoke-04-000-300\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`

Matrix evidence:
- Matrix root: `dist\tracking-v3-r110-native-fixed-pointimage-no-copy-matrix12`.
- Comparable rows: `12`.
- `<=1.5x`: `12/12`.
- `<=0.8x`: `11/12`.
- Mean ratio: `0.535x`; median ratio: `0.511x`; worst ratio: `0.864x`.
- Worst row remains `bareEquip04_upper 000_300`: V3 `6.087s`, legacy `7.044s`, ratio `0.864x`, V3 valid `290/301`, legacy valid `273/301`.
- Prior focused `0.751x` was not reproduced in the matrix pass; treat it as favorable run variance plus a small adapter saving, not as a robust new baseline.

Decision:
- Keep R110 only as a low-risk adapter cleanup if later matrix checks remain stable; do not present it as a major efficiency solution.
- The measured fixed-reference copy bucket only moved slightly (`alignLegacyIcpFixedPointImageSec` remains about `0.19s` on the prior worst row), so the dominant cost is still legacy ICP core, ordered-reference collect, and motion-prior / particle fallback branch variance.
- Next work should not add more branch gates. It should either reduce implementation cost in ordered-reference collect / legacy ICP core, or replace the current legacy-particle initializer role with a V3-native implementation that preserves the accepted visual mesh behavior.

## 2026-07-12 R111 Two-Pass Ordered Sample Collection Rejected

Context:
- R110 matrix showed ordered-reference ICP collect remained a stable cost bucket, with `alignOrderedReferenceIcpCollectSec` around `0.46s` mean and `0.525s` on `bareEquip04_upper 000_300`.
- Hypothesis: avoid materializing the full valid candidate vector in `collectOrderedProjectiveSamples()` by doing a first pass for candidate count and a second pass for final sampled points, preserving the same valid-candidate stride sequence.

Focused evidence:
- Output root: `dist\tracking-v3-r111-two-pass-sample-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `5.342s`, legacy no-feed `7.172s`, ratio `0.745x`; V3 valid `291/301`, legacy valid `274/301`.
- Runtime buckets did not support the hypothesis: `orderedReferenceIcpSampleSec` rose to `0.238s` versus about `0.199s..0.209s` in R110 evidence, while `orderedReferenceIcpCollectSec` stayed about `0.511s`.
- The lower total runtime was therefore run variance / branch-count movement (`coarseCalls=47`, `fineCalls=341`), not a proven collect-path implementation gain.

Decision:
- R111 is rejected and reverted.
- Reason: the two-pass scan removes a temporary candidate vector but doubles tensor/native access in the sampling stage. It does not reduce the measured hotspot and adds work before correspondence collection.
- Keep the lesson: ordered-reference collect cost is dominated by correspondence search and normal/candidate evaluation inside the ICP iterations, not by the initial sample vector materialization.

## 2026-07-12 R112 Direct Pixel Repeat Skip Rejected

Context:
- R110/R111 evidence showed ordered-reference collect remained a stable cost bucket, with `alignOrderedReferenceIcpCollectSec` around `0.5s` on the prior worst row.
- Hypothesis: after direct-pixel correspondence and bilinear correspondence both fail, the radius search currently evaluates the direct pixel `(dx=0, dy=0)` again. Skipping that duplicate pixel should be semantics-equivalent because the same direct pixel had already failed for the same source point and pose.

Focused evidence:
- Focused root: `dist\tracking-v3-r112-skip-direct-pixel-repeat-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `5.245s`, legacy no-feed `7.135s`, ratio `0.735x`; V3 valid `290/301`, legacy valid `275/301`.
- Focused buckets looked directionally useful: `alignOrderedReferenceIcpCollectSec=0.495s` versus R110 worst-row matrix `0.525s`.

Matrix evidence:
- Matrix root: `dist\tracking-v3-r112-skip-direct-pixel-repeat-matrix12`.
- Comparable rows: `12`.
- R112 result: `<=1.5x 12/12`, `<=0.8x 11/12`, mean `0.538x`, median `0.505x`, worst `0.869x`.
- R110 comparison: `<=1.5x 12/12`, `<=0.8x 11/12`, mean `0.535x`, median `0.511x`, worst `0.864x`.
- Bucket comparison versus R110 showed no real collect win: source-neutral total `+0.716s` over 12 rows, fine time `+0.679s`, ordered-reference ICP `+0.238s`, and ordered-reference collect `+0.138s`.

Decision:
- R112 is rejected and reverted.
- Reason: the focused-row improvement did not generalize. The duplicate direct-pixel evaluation is too small to matter, and run-to-run branch variance dominates the apparent focused gain.
- Current retained implementation optimizations remain R106 `nth_element` trim and R110 native fixed `PointImage` no-copy adapter cleanup.

## 2026-07-12 R113 Native Moving PointImage No-Copy Rejected and Reverted

Context:
- R110's fixed-reference no-copy adapter cleanup was safe enough to keep because it only avoided copying the native TSDF/raycast reference into a temporary `PointImage` before legacy ICP.
- R113 tested a broader adapter-private shortcut: pass native moving/current `PointImage` tensors directly into legacy particle fallback, legacy ICP moving input, and coarse particle alignment.
- This still stayed inside legacy adapters, but it touched the current-frame side of legacy algorithms rather than only the fixed reference side.

Focused evidence:
- Output root: `dist\tracking-v3-r113-native-moving-pointimage-no-copy-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `5.953s`, legacy no-feed `7.331s`, ratio `0.812x`.
- V3 valid world poses dropped from the R110 focused/matrix baseline of about `290/301` to `270/301`.
- The missing tail expanded from isolated late-frame misses into a long block around `276..300`.
- First adjacent RT diagnostic hit remained present at `152->153 @sourceIndex 152`, but the reject reason is coverage/branch behavior, not strict RT alone.

Decision:
- R113 is rejected and reverted.
- Reason: the apparent speed gain came with a clear tracking coverage regression. Legacy particle/ICP code accepts `const PointImage&`, but current/moving frame direct sharing is not behavior-equivalent to the copied tensor path.
- Keep the rule: fixed-reference no-copy may remain, but do not extend no-copy borrowing to moving/current frames without a deeper legacy isolation proof.

## 2026-07-12 R114/R115 Lightweight Retained SurfaceFrame Rejected and Reverted

Context:
- R110 matrix showed `retainSnapshotSec` around `0.308s` on the worst row, so a structural copy reduction looked like a safer target than more branch gates or moving-frame `PointImage` borrowing.
- Consumer scan showed two retained-frame roles:
  - final mesh journal needs full replay semantics and must keep the complete tensor set;
  - motion-prior/reference guide paths mostly read Positions / Normals / Colors / Validity.
- R114 first added a lightweight motion-prior retained-frame profile and wired it into `SequentialSurfacePoseProvider`.
- R115 then wired the same lightweight profile into the real pipeline hot-path snapshot at `BasicTrackingPipeline`'s accepted-frame retain point.

Focused evidence:
- R114 output root: `dist\tracking-v3-r114-lightweight-motion-prior-retain-focused-04-000-300`.
- R114 `bareEquip04_upper 000_300`: V3 `6.218s`, legacy `7.301s`, ratio `0.852x`, V3 valid `291/301`.
- R114 did not hit the intended hot bucket: `retainSnapshotSec=0.334s`, worse than R110's `~0.304s..0.308s`.
- R115 output root: `dist\tracking-v3-r115-lightweight-pipeline-retain-focused-04-000-300`.
- R115 `bareEquip04_upper 000_300`: V3 `7.510s`, legacy `8.138s`, ratio `0.923x`, V3 valid `289/301`.
- R115 retained snapshot still did not improve: `retainSnapshotSec=0.328s`.
- Worse, branch work expanded materially: `coarseCalls=65`, `fineCalls=367`, `motionPriorSec=1.999s`, `fineSec=2.860s`, versus R110 matrix `coarseCalls=54`, `fineCalls=353`, `motionPriorSec=1.343s`, `fineSec=2.137s`.
- R115 introduced extra missing frames and larger relative outliers around `275..297`.

Decision:
- R114/R115 are rejected and reverted.
- Reason: the copy-profile split did not reduce the measured retained snapshot bucket and changed downstream branch topology enough to increase fine/coarse/recovery work.
- Do not keep a lightweight retained-frame profile as a dormant abstraction. The current retained snapshot cost is not large enough to justify a semantic split without a measured bucket reduction.
- Current stable implementation boundary returns to R110 plus the already accepted diagnostics and parser improvements.

Next direction:
- Stop targeting retained-frame copy until a profiler/log proves it is a first-order cost.
- Do not attempt more moving/current `PointImage` no-copy shortcuts.
- Continue from the R110 stable baseline: remaining meaningful cost is legacy ICP core, ordered-reference correspondence collection, and particle fallback branch variance.

## 2026-07-12 R116 Recovery Confirmation Prior-Hypothesis Suppression Rejected

Context:
- R110 matrix topology showed repeated fine rows are mostly `priorHypothesis` and recovery-confirmation related, so a narrow structural cut was tested.
- The temporary R116 change made `kAttemptKindProvisionalRecoveryConfirmation` run only the confirmation attempt and disabled its internal alternate prior-hypothesis generation.
- This did not change thresholds, validators, public API behavior, or `PointImage` / `RangeImage` boundaries.

Verification:
- Machine-load check showed an unrelated `DentalScanSystem.exe` still running, so absolute seconds are load-contaminated; use same-run source-neutral ratio and structural counters.
- `git diff --check` passed.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused evidence:
- Output root: `dist\tracking-v3-r116-suppress-recovery-confirm-prior-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `6.705s`, legacy no-feed `7.495s`, ratio `0.895x`; V3 valid `290/301`, legacy valid `276/301`.
- The intended suppression worked mechanically: `parentAttemptKind=5` prior-hypothesis rows dropped from `6` to `0`, and selected prior-hypothesis rows dropped from `7` to `4`.
- But total work did not improve: fine rows increased from `353` to `356`, ordered-reference ICP attempts increased from `350` to `353`, legacy ICP used increased from `40` to `42`, provisional recovery attempts increased from `16` to `21`, and legacy rescue attempts increased from `13` to `15`.
- RT still showed the known adjacent diagnostic hit at `152->153 @sourceIndex 152` (`3.519009mm / 1.830609deg`), so there was no quality upside.

Decision:
- R116 is rejected and reverted.
- Reason: disabling alternate prior-hypothesis inside recovery confirmation removed one visible repeated branch, but the recovery lifecycle compensated by running more confirmation/rescue work. This is not a structural cost reduction.
- Do not pursue isolated branch deletion in recovery confirmation. Recovery confirmation and prior-hypothesis are coupled through candidate selection, so the next viable change must either improve the accepted primary/recovery initializer itself or reduce per-attempt fine cost without changing the branch topology.

## 2026-07-12 R117 Ordered Source Sample Cache Rejected and Reverted

Context:
- R110 matrix summed buckets showed ordered-reference ICP is now the largest stable fine-alignment cost: `orderedReferenceIcpSec=9.875s` across 12 rows, including `orderedReferenceIcpCollectSec=5.498s`, `orderedReferenceIcpPrepareSec=2.209s`, and `orderedReferenceIcpSampleSec=2.159s`.
- Hypothesis: repeated fine attempts on the same current `SurfaceFrame` rebuild the same ordered source sample vector, so a conservative per-frame source sample cache might reduce fixed ordered-ICP preparation cost.
- Temporary implementation cached ordered source samples inside `PriorPoseFineAligner` keyed by current frame pointer, tensor data pointers, image dimensions, channel layout, pixel stride, and `maxSourcePoints`. It did not cache across frames and did not cache reference pixels across references.

Verification:
- `git diff --check` passed.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused evidence:
- Output root: `dist\tracking-v3-r117-ordered-source-sample-cache-focused-04-000-300`.
- Machine-load check no longer showed the unrelated `DentalScanSystem.exe`, but use same-run source-neutral fields because background Python jobs still existed.
- `bareEquip04_upper 000_300`: V3 source-neutral `6.968s`, legacy no-feed `6.964s`, ratio `1.001x`; V3 valid `288/301`, legacy valid `275/301`.
- The target micro-bucket moved only slightly: `orderedReferenceIcpSampleSec` improved from R110 `0.204s` to `0.187s` on the focused row.
- The overall topology regressed: fine rows increased from `353` to `361`, ordered-reference ICP attempts from `350` to `358`, ordered failures from `100` to `111`, legacy ICP used from `40` to `42`, and missing world poses from `11` to `13`.
- Runtime buckets worsened versus R110 focused/matrix row: `fineSec=2.376s` vs `2.137s`, `motionPriorSec=1.547s` vs `1.343s`, `coarseSec=0.889s` vs `0.664s`.

Decision:
- R117 is rejected and reverted.
- Reason: source sample reuse is too small a bucket by itself, and the small sample-time reduction is dominated by normal branch variance. Keeping a new cache abstraction would add lifecycle risk without a measurable structural speed win.
- Do not pursue per-frame ordered source sample caching as a standalone optimization. The next ordered-reference work should target correspondence collection semantics or data layout directly, where the measured bucket is larger (`orderedReferenceIcpCollectSec`), not the sample-vector construction.

## 2026-07-12 R118 Source Normal Pre-Normalization Rejected and Reverted

Context:
- R110 matrix showed ordered-reference ICP collect time as a remaining visible fine-alignment bucket, so a narrow code-local candidate was tested.
- Temporary R118 changed ordered-reference correspondence collection to normalize the source normal once per sample and pass the normalized source normal through direct, bilinear, and radius-search candidate checks.
- This did not change thresholds, validators, branch gates, public API behavior, or PointImage / RangeImage boundaries.

Verification:
- Before timing, `git diff --check`, `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run used source-neutral timing with feed sleep and V3 mesh extraction excluded.
- After rejection/revert, the same build and contract test command passed again.

Focused evidence:
- Output root: `dist\tracking-v3-r118-source-normal-prenorm-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `6.585s`, legacy no-feed `8.169s`, ratio `0.806x`; V3 valid `288/301`, legacy valid `273/301`.
- The same-run ratio looked good only because legacy was slower in this run. Against the R110 focused/matrix row, V3 absolute runtime did not improve: R110 V3 was about `6.087s`, while R118 was `6.585s`.
- The target bucket did not improve: `orderedReferenceIcpCollectSec=0.534s`, versus R110 about `0.525s` on the same row.
- Other structural counters also did not improve: `fineSec=2.306s`, `motionPriorSec=1.476s`, `coarseSec=0.716s`, `fineCalls=354`, `coarseCalls=56`, `referenceBuilds=318`.
- Adjacent RT still had a known diagnostic hit at `281->282 @sourceIndex 281` (`2.751479mm / 0.000000deg`), so there was no quality upside.

Decision:
- R118 is rejected and reverted.
- Reason: source-normal pre-normalization did not reduce the measured collect bucket and did not reduce absolute V3 tracking runtime. It is a micro-optimization whose signal is lost under branch/runtime variance.
- Do not keep this signature/dataflow churn as a dormant abstraction. Future ordered-reference ICP work should target larger data-layout or correspondence-search costs with direct bucket evidence, not single-vector arithmetic inside candidate construction.

Next direction:
- Stop spending iterations on sub-0.1s ordered-reference arithmetic changes.
- Re-anchor on the current accepted baseline and attack larger remaining buckets: duplicate fine-attempt topology, motion-prior/recovery retry work, and any CUDA-resident/reference-map lifecycle costs that still show multi-second totals on matrix rows.

## 2026-07-12 R120 Theoretical Ordered-ICP Capacity Skip Rejected and Reverted

Context:
- R119 focused diagnostics showed `orderedReferenceIcpFailureCode=5` dominated failed ordered-reference ICP attempts, especially in low-observable recovery windows.
- Offline analysis showed many failed ordered-reference attempts had low actual fixed valid pixels and low correspondence counts, but broad suppression had already failed in R93 by causing more legacy ICP and recovery topology.
- R120 therefore tested a narrower non-threshold idea: skip ordered-reference ICP only when the theoretical maximum correspondences, derived from existing source-sample count and reference quality valid count, was already below `legacyProjectiveMinCorrespondences`.
- This was intended as a mathematical early-exit, not dataset-specific threshold tuning.

Verification:
- `git diff --check` passed with only the known `docs/planning/progress.md` CRLF warning.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

Focused evidence:
- Output root: `dist\tracking-v3-r120-impossible-correspondence-skip-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `6.424s`, legacy no-feed `7.193s`, ratio `0.893x`; V3 valid `289/301`, legacy valid `276/301`.
- The new skip counter stayed at zero: `alignOrderedReferenceIcpImpossibleCorrespondenceSkip=0`.
- Runtime did not improve structurally versus R119: `fineSec=2.164s` vs `2.141s`, `orderedReferenceIcpCollectSec=0.592s` vs `0.606s`, `motionPriorSec=1.399s` vs `1.374s`, `referenceSec=1.070s` vs `1.013s`.
- The apparent small source-neutral improvement is within normal same-row variance and not tied to the new skip path.

Decision:
- R120 is rejected and reverted.
- Reason: `ReferenceResult::quality.validCount` is too coarse to predict projected ordered-reference correspondence capacity. It remains high even when the actual ordered ICP fixed-valid/correspondence set collapses after projection.
- Do not keep this extra summary field or early-exit path. The useful conclusion is diagnostic: any future early-exit must use projection-local evidence or change ordered-reference data layout, not the global reference quality count.

Next direction:
- Stop trying scalar pre-gates around ordered ICP unless they are derived from projection-local data already computed for the attempt.
- Current focused row is already under `1.5x` and near `0.9x`; further gains need larger structural work: reducing duplicate recovery/fine-attempt topology, reducing motion-prior particle fallback cost, or lowering resident reference acquisition cost without triggering R93-style branch rebound.

## 2026-07-12 R121 Pending Recovery Confirmation Cache Rejected and Reverted

Context:
- R121 restored a historical R96-style idea: cache `runPendingRecoveryConfirmationAttempt()` within a frame so the prioritized confirmation path and the later comparison path could share the same provisional branch attempt.
- This was intended to remove duplicate pending-recovery work without changing thresholds, validators, public API semantics, or V3 core data types.
- The implementation added a per-frame optional cache and changed `runPendingRecoveryConfirmationAttempt()` to return a mutable cached optional reference.

Verification:
- `git diff --check` passed before timing.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed before timing.
- After rejection, the cache/reference-return part was reverted while preserving the accepted prioritized confirmation behavior, and `git diff --check`, the same CUDA build, and `TrackingV3ContractTest.exe` all passed again.

Focused evidence:
- Output root: `dist\tracking-v3-r121-pending-confirmation-cache-restored-focused-04-000-300`.
- `bareEquip04_upper 000_300`: V3 source-neutral `6.835s`, legacy no-feed `7.248s`, ratio `0.943x`; V3 valid `288/301`, legacy valid `275/301`.
- Runtime worsened against R119 current baseline on the same row: `fineSec=2.367s` vs `2.141s`, `motionPriorSec=1.507s` vs `1.374s`; only `coarseSec` improved (`0.844s` vs `1.000s`) and did not offset the broader rebound.
- Attempt topology also worsened: `fineCalls=367` vs `357`, `coarseCalls=64` vs `58`, `referenceBuilds=322` vs `320`, `lostRecoveryFrames=28` vs `24`, `alignOrderedReferenceIcpFailed=115` vs `103`, and `alignLegacyIcpCandidate=87` vs `79`.
- RT diagnostics worsened materially: adjacent first hit `296->297 @sourceIndex 296` reached `4.790558mm / 2.551823deg`; direct max reached `14.523468mm / 7.303066deg`.

Decision:
- R121 is rejected and reverted.
- Reason: under the current Phase 2m baseline, sharing the pending-confirmation attempt is not a harmless duplicate-work removal. It changes attempt topology enough to trigger more recovery/fine/legacy work and worsens RT diagnostics while increasing V3 absolute runtime.
- Do not restore R96/R121 pending-confirmation caching blindly. Future recovery-topology changes must first show, from logs, that they remove a repeated bucket without causing branch rebound.

Next direction:
- Keep the non-cached prioritized confirmation semantics that contract tests require.
- Avoid another small retry/cache patch. Re-anchor on current measured buckets and attack only structural costs with several-tenths expected saving: legacy particle cost shared between motion prior and coarse, projection-local ordered-reference correspondence collection/data layout, or resident reference acquisition/transfer cost.

## 2026-07-12 R122 Ordered ICP Projection Early Exit Rejected and Reverted

Context:
- R110/R119 evidence showed the largest stable remaining bucket was ordered-reference ICP, especially correspondence collection.
- R122 tested a projection-local early exit when remaining samples could no longer reach the existing `legacyProjectiveMinCorrespondences`, plus skipping the center pixel in radius search after direct-center correspondence had already failed.
- This did not change thresholds or add dataset-specific behavior, but it did change ordered-reference correspondence search topology.

Verification:
- `git diff --check` passed.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run used `dist\tracking-v3-r122-ordered-icp-projection-early-exit-focused-04-000-300` with `--skip-v3-tsdf-mesh`; machine load was contaminated by an active `DentalScanSystem.exe`, so same-run source-neutral and structural counters are the only useful timing evidence.

Focused evidence:
- `bareEquip04_upper 000_300`: V3 source-neutral `6.779s`, legacy no-feed `6.658s`, ratio `1.018x`; V3 valid `273/301`, legacy valid `274/301`.
- R119 same-row baseline was better: V3 source-neutral `6.577s`, V3 valid `290/301`.
- Fine collect did not improve enough to justify the topology change: `orderedReferenceIcpCollectSec=0.574s` versus R119 `0.606s`, while `motionPriorSec` rose to `1.748s` and lost recovery grew to `36` frames.
- RT diagnostics materially worsened: direct mean `5.962mm / 2.996deg`, first adjacent hit `153->154 @sourceIndex 153` with `3.485mm / 0.949deg`.

Decision:
- R122 is rejected and reverted.
- Reason: projection-local early exit and center-skip were not purely performance-neutral shortcuts; they reduced ordered-reference coverage around failure windows and pushed the pipeline into more lost/recovery work. The tiny collect-time saving was dominated by worse topology and quality.
- Do not pursue ordered-reference early exits that alter correspondence availability before solving. Future work on this bucket should change data layout or reuse pixel/materialized geometry without removing candidate pixels.

## 2026-07-12 R123 Ordered Reference Pixel Cache Reuse Rejected and Reverted

Context:
- R122 proved that removing/early-stopping ordered-reference candidate pixels changes recovery topology, so R123 tested a non-removal direction: retain the materialized ordered-reference pixel cache across fine attempts when the reference view key stayed identical.
- The intended benefit was to reduce repeated reference pixel reads while preserving correspondence availability, thresholds, validators, and PointImage / RangeImage boundaries.

Verification:
- Before timing, `git diff --check`, `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run used `dist\tracking-v3-r123-reference-pixel-cache-reuse-focused-04-000-300` with `--skip-v3-tsdf-mesh`.
- Machine load remained contaminated by active `DentalScanSystem.exe`, so same-run source-neutral fields and structural counters were used instead of absolute wall time.

Focused evidence:
- `bareEquip04_upper 000_300`: V3 source-neutral `7.049s`, legacy no-feed `6.220s`, ratio `1.133x`; V3 valid `289/301`, legacy valid `274/301`.
- R119 same-row baseline was better: V3 source-neutral `6.577s`, ratio about `0.899x`, V3 valid `290/301`.
- The target sub-bucket did not improve materially: `orderedReferenceIcpCollectSec=0.561s` versus R119 `0.606s`, but total `fineSec` worsened to `2.437s` and `legacyIcpSec` rose to `1.463s`.
- RT diagnostics worsened: first adjacent hit `132->133 @sourceIndex 132` reached `7.046mm / 4.217deg`, with direct mean `5.842mm / 3.076deg`.

Decision:
- R123 is rejected and reverted.
- Reason: the reference pixel materialization cost is not the dominant source of ordered-reference ICP time; retaining this cache did not produce a stable structural win and correlated with worse downstream legacy-ICP/recovery work.
- Do not keep cross-attempt ordered-reference pixel cache reuse. Future work should focus on larger row-level costs that do not perturb candidate availability: legacy particle / motion-prior sharing, legacy ICP duplicate evaluation, or resident reference acquisition/transfer with explicit counters.

## 2026-07-12 R124 Exact Legacy ICP Result Cache Rejected and Reverted

Context:
- R119/R110 CSV analysis showed repeated legacy-ICP rows by frame, especially on `bareEquip04_upper 000_300`, so R124 connected the already-present exact-key cache scaffold to `refinePoseWithLegacyIcpReference()`.
- The cache key required exact match on frame id, current frame pointer, reference frame/native view, reference pose, and initial pose. No thresholds, validators, candidate availability, or public API semantics were changed.
- A follow-up counter pass added `alignLegacyIcpExactCacheHit` and `alignLegacyIcpExactCacheStore` to prove whether the cache was actually active.

Verification:
- `git diff --check` passed.
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused runs were:
  - `dist\tracking-v3-r124-legacy-icp-exact-cache-focused-04-000-300`
  - `dist\tracking-v3-r124-legacy-icp-exact-cache-counters-focused-04-000-300`

Focused evidence:
- First R124 focused run under background load: V3 source-neutral `6.223s`, legacy no-feed `6.132s`, ratio `1.015x`; V3 valid `290/301`.
- Counter run without `DentalScanSystem.exe`: V3 source-neutral `6.069s`, legacy no-feed `5.817s`, ratio `1.043x`; V3 valid `269/301`.
- The decisive counter result was `alignLegacyIcpExactCacheHit=0` and `alignLegacyIcpExactCacheStore=49`.
- Therefore the observed timing movement was not caused by the new exact cache. It was normal branch/runtime variance plus changed topology in the run window.

Decision:
- R124 is rejected and reverted.
- Reason: same-frame repeated legacy-ICP rows are not exact duplicate requests; their initial poses or attempt contexts differ. An exact-match result cache adds a dormant design gate with zero measured hits.
- Do not keep this cache path. If legacy ICP duplication is attacked later, it must be by changing the attempt topology or making an explicit approximate reuse policy with quality gates, not by pretending exact duplicate calls exist.

Next direction:
- Current accepted baseline already clears the `1.5x` target on the R110 12-row matrix; additional work should prioritize mesh-confirmed quality plus broader current-code validation, not more no-hit cache experiments.
- The next structural speed candidates are: reduce legacy ICP candidate generation by attempt class where logs show low acceptance, improve resident reference acquisition/transfer counters, or use a matrix-wide current rerun under idle conditions to identify the next real multi-second bucket.

## 2026-07-13 R143 Dedicated Native Reference Cache Implemented

Context:
- R141/R142 fixed the persistent missing-tail quality issue by allowing
  same-frame native TSDF retry, but R142 showed the speed cost moved to
  reference acquisition: `referenceSec=41.172s` across the 12-row matrix, with
  `finalMeshJournalFlushSec=30.047s` from replaying accepted-frame journal
  history into the CPU tracking map.
- User asked to checkpoint first, then implement the documented structural
  native-reference cache plan.

Checkpoint:
- Backup commit created before implementation:
  `64d12b9 feat(tracking-v3): 修复恢复尾丢并记录效率瓶颈`.

Implemented:
- Added an optional dedicated `nativeReferenceMap` to
  `TrackingReferenceSurfaceMapService`.
- `SlamSample` and `SlamInterface` now provide a separate
  `nativeReferenceRecoveryOctreeMap` for native retry.
- Native retry replays a warm accepted-frame suffix into the recovery-native
  map and then only replays new journal entries. It no longer flushes the full
  journal into the tracking map during reference acquisition.
- Final mesh extraction remains complete: `extractFinalMesh()` still flushes
  the full journal into the tracking map.
- Added summary counters for cache hits, replay attempts, replayed frames, and
  replay seconds.

Verification:
- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- `git diff --check` passed.
- Focused sentinel output:
  `dist/tracking-v3-r143-native-cache-bareEquip04-000-300-no-mesh`.

Focused evidence:
- `bareEquip04_upper 000_300`: R142 V3 source-neutral `11.349s`, legacy no-feed
  `9.055s`, ratio `1.253x`; R143 V3 source-neutral `7.818s`, legacy no-feed
  `6.726s`, ratio `1.162x`.
- R143 service counters show the intended structural change:
  `finalMeshJournalFlushAttempts=0`, `finalMeshJournalFlushSec=0.000`,
  `nativeReferenceReplayAttempts=15`, `nativeReferenceReplayFrames=171`,
  `nativeReferenceReplaySec=1.818`.
- R143 pipeline buckets on the sentinel: `referenceSec=2.943s`,
  `fineSec=2.504s`, `mapUpdateSec=0.783s`, `residentReferenceSec=0.755s`,
  `motionPriorSec=0.515s`.
- Machine-load caveat: an external
  `D:\code\slam-framework\dist\bin\Release\SlamSample.exe` was active, so this
  is focused structural evidence rather than a final idle 12-row benchmark.

Decision:
- Keep R143. It removes the full journal-flush bottleneck without putting
  `PointImage` / `RangeImage` into V3 core and without changing final mesh
  completeness semantics.
- The hard `1.5x` target is satisfied on the focused sentinel (`1.162x`), but
  the preferred `0.8x` target is not yet satisfied on this row.
- Next pass should rerun the full matrix on an idle machine, then attack the
  remaining multi-second buckets: native replay, resident reference transfer,
  and fine alignment. Do not restart threshold trial-and-error.


## 2026-07-12 R126 Current-Code Matrix12 Timing Baseline

Context:
- Continued after R125 four-row controls showed aggregate V3 already below the preferred `0.8x` target, but `bareEquip04_upper 000_300` remained slightly slower than legacy on a single-row source-neutral timing basis.
- Ran the full 12-row current-code matrix under no active `DentalScanSystem.exe`; only low-CPU Python background processes were observed before the run.
- Benchmark mode used feed-neutral/source-neutral timing and `--skip-v3-tsdf-mesh`, so final mesh extraction/export cost is excluded as intended for tracking efficiency.

Evidence root:
- `dist/tracking-v3-r126-current-idle-matrix12`

Decision / conclusion:
- Current code clears the hard target across the 12-row matrix: every row is below `1.5x` legacy on the comparable timing fields.
- Current code also clears the preferred aggregate target: matrix sum ratio is below `0.8x` legacy.
- The remaining speed issue is not the historical map/fusion or TSDF raycast bucket in this config. The current largest aggregate buckets are fine alignment and motion prior, with per-row concentration in recovery/particle-prior windows rather than one obvious always-on hot path.
- Do not continue micro-optimizing ordered-reference early exits, exact ICP caches, source-normal arithmetic, or reference pixel materialization. R117/R118/R120/R122/R123/R124 already showed these either have no structural win or cause topology rebound.
- Next code work, if any, should be a deliberate structural pass over recovery/particle-prior attempt topology on the slow rows, with mesh/visual review as the quality gate. It should not be another threshold-tuning or tiny cache experiment.
