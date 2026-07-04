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
