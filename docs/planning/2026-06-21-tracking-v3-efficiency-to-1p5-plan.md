# Tracking V3 Efficiency To 1.5x Plan

Date: 2026-06-21

## Current Decision

Visual parity is now accepted as the primary replacement signal for the 12-row catch-up view:

- Loose / visual parity: 12/12
- Strict RT-adjacent parity: 4/12

Do not keep spending the next stage on stability chasing unless a new efficiency change creates an obvious visual or adjacent-RT regression. The next target is structural runtime reduction toward `<= 1.5x` legacy on repo-local `SlamSample`.

## Scope And Constraints

- Scope is only `D:\code\slam-refactor` and built-in `SlamSample`; do not use downstream projects.
- Preserve the dirty worktree and do not revert unrelated changes.
- Do not commit unless explicitly requested.
- Do not tune thresholds by trial and error.
- Do not layer new validators or dataset-specific guards to buy speed.
- Keep `PointImage` / `RangeImage` out of V3 core, V3 pipeline state, metrics, and optimization focus. They may remain private inside legacy adapters required to call legacy APIs.
- Preserve output policy for real-data checks: keep CSV, summary, RT plots, and the fused mesh `TrackingV3OctreeTsdfFusionMesh.ply`; do not keep huge diagnostic point clouds.
- Do not treat `dist\tracking-v3-current-12x-stability-efficiency` as current-code evidence. Its V3 artifacts were from 2026-06-13 and are stale for the latest algorithm.

## Current Timing Baseline

Latest confirmed current-code timing evidence is the smoke40 `bareEquip04_upper 201_500` run:

```text
V3 log:
dist\tracking-v3-smoke40\current_v3\log_tracking_v3_bareEquip04_upper_201_500_2026-06-21_11-42-41.l

Legacy log:
dist\tracking-v3-smoke40\legacy_compare\log_legacy_bareEquip04_upper_201_500_2026-06-21_11-44-01.log
```

V3 timing:

```text
TRACKING_V3_SMOKE_TIMING totalSec=58.077 runtimeRunSec=57.950
TRACKING_V3_PIPELINE_RUNTIME_SUMMARY frames=300 totalSec=57.777
  mapUpdateSec=18.455
  coarseSec=13.656
  referenceSec=10.796
  fineSec=8.038
  relocSec=3.061
  motionPriorSec=2.165
```

Legacy timing is about `24s` from the same smoke40 log timestamp window, but the legacy path does not yet emit a symmetric total timing summary. Treat the current ratio as approximately `2.4x`, not as a full-matrix claim.

Working target:

```text
If legacy is ~24s, 1.5x means ~36s.
V3 currently ~58s, so the first-order saving target is ~22s.
```

The latest high-cost buckets are:

1. Map update / fusion lifecycle: `mapUpdateSec=18.455`, with `integrateFusionMapSec=15.498`.
2. Coarse alignment: `coarseSec=13.656`, `coarseCalls=330` for 300 frames, including `particleTrackSec=9.269` and `buildPointImageSec=3.330`.
3. TSDF raycast reference lifecycle: `referenceSec=10.796`, `refTsdfRaycastSec=11.256`.
4. Fine alignment: `fineSec=8.038`, with `alignLegacyIcpSec=6.271`.

Earlier stages proved `1.40x..1.42x` is reachable on `bareEquip02_lower 201_500` with prefetch, retained snapshots, and reference-map cadence work. Those are useful direction signals, but the current execution baseline is the latest `bareEquip04_upper 201_500` smoke40 run above.

## Implementation Sequence

### Phase 0: Normalize The Timing Gate

Goal: make each efficiency change measurable without relying on stale matrix artifacts or stopwatch inference.

Implementation:

- Add or reuse a single `SlamSample` timing summary for both V3 and legacy runs, including total wall time, run time, finish time, mesh extraction/export time, and diagnostics time.
- Keep this as harness diagnostics, not product logic; do not add a new runtime configuration path or environment toggle.
- Confirm current V3 timing buckets are still emitted:
  - `TRACKING_V3_PIPELINE_RUNTIME_SUMMARY`
  - `TRACKING_V3_REFERENCE_SUMMARY`
  - `TRACKING_V3_COARSE_ALIGNER_SUMMARY`
  - `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY`

Exit criteria:

- Same focused segment reports a comparable V3/legacy ratio from log fields, not inferred timestamps.
- No algorithm behavior change is introduced by timing instrumentation.

### Phase 1: Cut Synchronous Map/Fusion Work First

Goal: reduce `mapUpdateSec` and especially `integrateFusionMapSec` without changing accepted-pose semantics or fused output quality.

Why first:

- It is the largest current bucket.
- It is structurally separate from ICP acceptance thresholds.
- Past rejected shortcuts show quality can collapse when the tracking reference is starved, so this phase must preserve reference continuity while moving final fusion work out of the hot path.

Implementation direction:

- Inspect `TrackingFusionSurfaceMap`, `LegacyOctreeTsdfBackend`, `FusionEligibilityPolicy`, and `BasicTrackingPipeline` for places where tracking state commit waits for final TSDF fusion that is not needed to produce the next tracking reference.
- Keep a dedicated tracking-reference TSDF lifecycle for pose continuity.
- Defer or batch final fused-output integration when it is not required for the next reference decision.
- Preserve the final fused mesh path used by `TrackingV3OctreeTsdfFusionMesh.ply`.
- Make skipped/deferred fusion visible in existing summaries, but do not add per-frame log spam.

Do not:

- Starve the raycast/reference guide as happened in the rejected guide-history split.
- Use point-count or bbox-only shortcuts as correctness proof.
- Reapply the rejected island-filter half-scan shortcut.

Expected saving target:

- First pass should aim to remove `8s..12s` from the current `18.455s` map-update bucket.

### Phase 2: Reduce Routine Coarse Particle Work

Goal: reduce `coarseCalls=330` and `coarseSec=13.656` without breaking recovery continuity.

Why second:

- The current V3 path invokes more coarse work than source frames.
- `particleTrackSec=9.269` and `buildPointImageSec=3.330` are legacy-adapter costs.
- Previous every-frame map-reference coarse work was stable but too slow; the direction must stay event-driven.

Implementation direction:

- Classify coarse invocations by attempt kind and outcome using existing frame summaries.
- Keep coarse for bootstrap, recovery, explicit failed-reference handoff, and low-observability rescue.
- Avoid routine coarse calls when constant-velocity / retained-reference tracking is already in a normal accepted path and no recovery branch is being evaluated.
- Reuse per-frame candidate context so a failed branch does not rebuild the same legacy particle inputs repeatedly.
- Prefer a V3-native ordered/reference coarse representation over more `PointImage` caching when the code shape allows it.

Do not:

- Add hard vetoes that turn failed coarse branches into long missing tails.
- Reapply the Stage 307 ownership-suppression guard.
- Narrow triggers only by thresholds; use pipeline attempt context and lifecycle state.

Expected saving target:

- Reduce coarse calls well below frame count on normal contiguous tracking.
- First pass should aim to remove `5s..8s` from coarse time.

### Phase 3: Rework TSDF Raycast Reference Frequency And Reuse

Goal: reduce `referenceSec=10.796` / `refTsdfRaycastSec=11.256` while preserving the map-to-frame reference concept.

Implementation direction:

- Identify raycast requests that are repeated in the same frame or after a pose/reference state that did not materially change.
- Cache or retain V3-native reference geometry at the provider/pipeline boundary, not as a V3 `PointImage`.
- Split reference validity from final-fusion eligibility so non-fusion frames can still have stable tracking references where required.
- Keep raycast map-quality arbitration unless a replacement has identical stability on controls.

Do not:

- Revive the rejected ordered-quality replacement for raycast map quality.
- Suppress ordered diagnostics as a shortcut.
- Make raycast optional only because the previous frame was accepted; low-observability and recovery paths still need valid references.

Expected saving target:

- First pass should aim to remove `4s..6s` from reference time.

### Phase 4: Assess Fine Alignment And Legacy ICP Replacement

Goal: reduce `fineSec=8.038` only after map/reference/coarse lifecycle costs are under control.

Why later:

- Legacy ICP still carries important correctness behavior.
- A previous native ordered-ICP sample increase reduced legacy ICP calls but moved cost elsewhere and worsened direct RT.

Implementation direction:

- Use existing `alignOrderedReferenceIcp*` and `alignLegacyIcp*` counters to find cases where ordered ICP fails but legacy ICP succeeds.
- Improve ordered-reference correspondence semantics before attempting to retire legacy ICP calls.
- Keep legacy ICP as a fallback until controls show no visual regression and no adjacent-RT regression.

Do not:

- Replace legacy ICP by simply increasing sample counts.
- Remove legacy ICP because one row remains adjacent-safe.

Expected saving target:

- Fine alignment is a second-stage saving pool, likely `2s..4s` after earlier phases.

## Verification Plan

After any C++ change:

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

Focused efficiency run first:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply
```

RT plot for the focused row:

```powershell
python tools\plot_world_pose_rt_comparison.py --v3-csv dist\tracking-v3-efficiency-1p5-current\bareEquip04_upper\201_500\v3\TrackingV3WorldPoseDiagnostics.csv --legacy-csv dist\tracking-v3-efficiency-1p5-current\bareEquip04_upper\201_500\legacy\LegacyWorldPoseDiagnostics.csv --out-dir dist\tracking-v3-efficiency-1p5-current\bareEquip04_upper\201_500\analysis --label bareEquip04_upper_201_500 --top-n 30
```

If the focused row is faster and still visually acceptable:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-201-500-controls --datasets bareEquip01_upper bareEquip02_lower bareEquip03_upper bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply
```

Only after the focused row and 201_500 controls stay acceptable, rerun the 12-row matrix. Do not start with the full 12-row matrix while the single-row bottleneck is still unresolved.

## Acceptance Gates

Efficiency gate:

- Primary: V3 `<= 1.5x` legacy on the focused current segment using same-run timing fields.
- Secondary: 201_500 controls should not regress back above about `2x` on any row after the main fix.

Quality gate:

- Visual loose parity remains acceptable for all checked rows.
- No new obvious layer-cake / unfused-surface output.
- No new adjacent `2mm / 2deg` hit on the focused row caused by the efficiency change.
- If strict RT remains 4/12 but visual 12/12 holds, do not reopen broad stability chasing without a specific artifact regression.

Artifact gate:

- Keep `TrackingV3OctreeTsdfFusionMesh.ply`.
- Keep CSV, summaries, and RT plots.
- Remove extra large diagnostic point clouds from generated output roots.

## Risks

- Moving fusion work out of the tracking hot path can silently starve reference continuity. This must be checked through RT plots and fused mesh inspection, not only timing.
- Reducing coarse calls can break recovery if attempt ownership is treated as a hard veto. Preserve branch continuity.
- Reference reuse can become stale if it crosses recovery or ReLOC boundaries. Cache keys must include pose/reference lifecycle changes, not only frame id.
- Fine-ICP replacement is tempting but risky; it should not lead the plan until lifecycle costs are reduced.

## 2026-06-21 Execution Notes

Phase 0 timing normalization was implemented in `SlamSample`:

- V3 continues to emit `TRACKING_V3_SMOKE_TIMING`.
- Legacy now emits `SLAM_SAMPLE_LEGACY_TIMING`.
- `tools/run_slam_sample_dataset_matrix.py` now parses harness timing fields and reports `Harness ratio`.

Focused baseline after Phase 0 on `bareEquip04_upper 201_500`:

- V3 harness `56.065s`, legacy harness `23.368s`, ratio `2.399x`.
- Adjacent relative max `0.865870mm / 1.105440deg`, no first adjacent hit.

Phase 1 async final-fusion integration was prototyped behind `trackingV3.reference.asyncFusionMapIntegration`, but default was left `false` after controls:

- Focused `bareEquip04_upper 201_500` improved to `46.511s / 23.637s = 1.968x`, with no adjacent hit.
- 201_500 controls exposed a regression on `bareEquip01_upper`: async-on produced `126/300` V3 valid poses and `285.507s`.
- A valid async-off A/B with the same code restored `bareEquip01_upper` to `297/300` V3 valid poses and `53.610s`.
- Conclusion: async final fusion is useful as a diagnostic/prototype boundary but is not safe as the default efficiency path.

Phase 2 coarse defer was prototyped by preserving LK when `deferPrimaryCoarseAlignment=true`, but default was left `false`:

- Focused `bareEquip04_upper 201_500` reduced `coarseCalls` from about `331` to `41`.
- Motion-prior time rose to `15.629s`, so total stayed high at `56.508s / 23.142s = 2.442x`.
- Conclusion: coarse defer alone mostly moves cost from particle coarse to LK motion prior; the next pass needs finer motion-prior/reference lifecycle decomposition rather than enabling this switch globally.

Phase 3a legacy-TSDF raycast geometry cache was added inside `LegacyOctreeTsdfBackend` only:

- Scope: private legacy adapter cache for repeated same-frame TSDF raycast geometry; V3 core/pipeline/metrics still do not own `PointImage` or `RangeImage`.
- Cache key includes `frameId`, `lastAcceptedFrameId`, TSDF `integratedFrameCount`, `forceUnguidedRaycast`, and raycast view pose.
- `tools/run_slam_sample_dataset_matrix.py` timing parsing now also scans `stdout.txt` / `stderr.txt`, because legacy timing can be missing from the extensionless `log_*` file while present in stdout.

Focused safe-config run after Phase 3a on `bareEquip04_upper 201_500`:

- Config confirmed: `deferPrimaryCoarseAlignment=false`, `asyncFusionMapIntegration=false`.
- V3 harness `55.355s`, legacy harness `23.905s`, ratio `2.315x`.
- Runtime buckets: `referenceSec=10.744`, `coarseSec=11.564`, `fineSec=7.586`, `mapUpdateSec=18.187`.
- Cache hit rate was too low for major savings: tracking-reference TSDF `14/307`, fusion-map TSDF `2/19`.
- Adjacent RT reported a first `2mm` hit at `frameId 197->198 / sourceIndex 398` (`2.695792mm / 1.727972deg`). This cache should be geometry-equivalent for same-key raycasts, but because the focused gate did not improve enough and strict RT worsened versus the earlier Phase 0 note, do not expand to controls from this result.
- Conclusion: same-frame raycast geometry caching is a small structural cleanup, not the main path to `1.5x`. The remaining primary bottleneck is still synchronous map/fusion lifecycle (`integrateFusionMapSec` around `15s`) plus routine coarse work under the safe config.

Phase 2b tested the root cause of the failed coarse-defer prototype: when `deferPrimaryCoarseAlignment=true`, preserve LK suppression instead of moving the cost into LK motion prior.

- Implementation hypothesis: routine contiguous frames should use constant velocity / retained reference first, and coarse should stay deferred to recovery branches.
- Focused result on `bareEquip04_upper 201_500`: V3 valid collapsed to `15/300`, legacy `275/300`, V3 harness `177.514s`, ratio `7.636x`.
- Runtime failure shape: `referenceBuilds=428`, `fineCalls=877`, `relocSec=86.224`, `motionPriorSec=29.810`, with long missing tail after `frameId 18`.
- Conclusion: suppressing both routine coarse and LK starves the normal tracking branch and creates recovery thrash. Restored `deferPrimaryCoarseAlignment=false`; do not pursue this path without a stronger V3-native prior/reference replacement.

Phase 1b tested using the dedicated tracking-reference TSDF as the final mesh source and skipping the separate final-fusion map hot path.

- Added option `trackingV3.reference.useTrackingReferenceMapForFinalMesh`, then tested it as `true` with `deferPrimaryCoarseAlignment=false` and `asyncFusionMapIntegration=false`.
- It reduced `mapUpdateSec` from about `18s` to `9.910s`, but did not reduce total runtime enough: V3 harness `57.080s`, legacy `23.504s`, ratio `2.429x`.
- Quality regressed immediately: direct mean `7.647543mm / 4.380910deg`, first adjacent hit at `frameId 2->3 / sourceIndex 203`, and large sustained direct offset near the end.
- Conclusion: the final fusion map is not only an output sink in the current lifecycle; replacing it with the tracking-reference TSDF perturbs downstream reference/pose behavior. Restored `useTrackingReferenceMapForFinalMesh=false`.

Current safe focused baseline after restoring failed switches:

- Config confirmed: `deferPrimaryCoarseAlignment=false`, `useTrackingReferenceMapForFinalMesh=false`, `asyncFusionMapIntegration=false`.
- V3 harness `57.703s`, legacy harness `23.380s`, ratio `2.468x`.
- Runtime buckets: `mapUpdateSec=18.471`, `coarseSec=11.878`, `referenceSec=11.555`, `fineSec=8.269`, `relocSec=3.162`.
- V3 valid `290/300`, legacy valid `264/300`.
- Adjacent relative max `1.333565mm / 0.902119deg`, no first adjacent hit.
- Raycast geometry cache has been disabled for behavior (`raycastGeometryCacheHits=0`) after the Phase 3a regression; keep the parser/logging improvements, but do not count the cache as an accepted efficiency path.

Phase 2 coarse-attempt breakdown instrumentation was added to the V3 runtime summary:

- New log line: `TRACKING_V3_PIPELINE_COARSE_ATTEMPT_SUMMARY`.
- It reports actual coarse calls by attempt kind plus success/failure counts and deferred-count diagnostics.
- No per-frame logs are added.

Safe focused rerun after adding the diagnostics and restoring behavior:

- Config confirmed: `deferPrimaryCoarseAlignment=false`, `useTrackingReferenceMapForFinalMesh=false`, `asyncFusionMapIntegration=false`.
- V3 harness `58.797s`, legacy harness `23.659s`, ratio `2.485x`.
- Runtime buckets: `mapUpdateSec=18.517`, `coarseSec=13.241`, `referenceSec=11.531`, `fineSec=7.956`, `relocSec=3.003`.
- Coarse breakdown: `total=330`, `primaryAttempts=300` (`298` success / `2` failure), `particlePriorRetryAttempts=18`, `legacyIcpRescueAttempts=10`, `tsdfRetryAttempts=1`, `provisionalRecoveryAttempts=1`, `acceptedProbeAttempts=0`.
- V3 valid `291/300`, legacy valid `268/300`.
- Direct max `0.994155mm / 1.626079deg`; relative max `1.297650mm / 1.367133deg`; adjacent max `0.796171mm / 1.367133deg`; no threshold hit.

Conclusion from the breakdown:

- The coarse cost is not primarily a recovery storm. It is routine primary-reference work: `300/330` coarse calls come from the normal primary attempt path.
- A simple attempt-count gate against recovery paths cannot deliver the needed savings; the normal accepted path still needs a replacement for the current legacy-particle primary initializer role.

Rejected Phase 2c hypothesis: cheap primary first, then same-reference coarse retry only after recoverable primary failure.

- Tested with `deferPrimaryCoarseAlignment=true` and routine LK suppressed so cost would not simply move from coarse to LK.
- It reduced coarse calls to `145` and coarse time to `5.915s`, but quality regressed: direct max `12.188901mm / 10.762397deg`; first adjacent threshold hit at `frameId 194->195 / sourceIndex 395`, `2.127511mm / 4.842438deg`.
- Runtime shifted into recovery/extra refinement: `referenceBuilds=378`, `fineCalls=461`, `motionPriorSec=5.613`, `referenceSec=12.419`, `fineSec=10.150`.
- The behavior change and config toggle were restored to the safe baseline. Do not pursue this path as-is.

Next evidence-driven Phase 2 direction:

- Keep the new coarse breakdown diagnostic.
- Add a primary-path initializer comparison before changing behavior: quantify, on accepted primary frames, how often the legacy-particle coarse pose materially changes the selected initializer versus the best non-LK/non-particle prior and how often ordered-reference ICP / legacy ICP would have accepted without it.
- The replacement target should be a V3-native primary initializer or prior-quality arbiter, not another hard deferral gate and not a `PointImage` / `RangeImage` object in V3 core.

Phase 2d primary coarse-vs-prior diagnostics were added:

- New log line: `TRACKING_V3_PRIMARY_COARSE_PRIOR_SUMMARY`.
- It compares the primary legacy-particle coarse pose against the best V3-native non-LK / non-particle prior candidate (`ConstantVelocity`, `SurfaceCorrespondence`, or `SurfaceCentroid`) without running extra alignment or changing behavior.
- It reports all comparable primary coarse attempts and the selected+accepted subset separately.

Focused diagnostic run on `bareEquip04_upper 201_500`:

- Config confirmed: `deferPrimaryCoarseAlignment=false`, `useTrackingReferenceMapForFinalMesh=false`, `asyncFusionMapIntegration=false`.
- V3 harness `53.944s`, legacy harness `23.178s`, ratio `2.328x`.
- Runtime buckets: `mapUpdateSec=17.189`, `coarseSec=12.018`, `referenceSec=10.860`, `fineSec=7.286`, `relocSec=2.520`.
- Coarse breakdown remains primary-path dominated: `total=331`, `primaryAttempts=300` (`298` success / `2` failure), `particlePriorRetryAttempts=19`, `legacyIcpRescueAttempts=9`, `provisionalRecoveryAttempts=2`.
- Primary coarse-vs-prior comparison:
  - All comparable primary coarse attempts: `compared=295`, `within0p5mm1deg=73`, `within1mm2deg=171`, `over2mm5deg=57`, `avgDelta=4.699mm / 3.129deg`, `maxDelta=167.325mm / 104.092deg`.
  - Selected+accepted primary coarse subset: `acceptedCompared=265`, `acceptedWithin0p5mm1deg=71`, `acceptedWithin1mm2deg=169`, `acceptedOver2mm5deg=32`, `acceptedAvgDelta=1.149mm / 0.731deg`, `acceptedMaxDelta=18.611mm / 11.505deg`.
  - Of selected+accepted primary frames, `107` used ordered-reference ICP and `160` used legacy ICP after coarse initialization.

Interpretation:

- There is a real replaceable slice: roughly `169/265` selected+accepted primary coarse frames are already within `1mm / 2deg` of a V3-native non-LK/non-particle prior.
- There is also a hard non-replaceable slice: `32/265` selected+accepted primary coarse frames differ by more than `2mm / 5deg`, so a global primary-coarse bypass remains unsafe.
- The next efficiency candidate should be a V3-native primary initializer arbiter for the close-prior slice, with coarse retained for the large-delta slice, bootstrap, recovery, and low-observability rescue.
- Do not pursue another all-or-nothing `deferPrimaryCoarseAlignment` switch.

Quality note from diagnostic-only focused runs:

- The latest diagnostic run had an adjacent threshold hit at `frameId 197->198 / sourceIndex 398` (`2.728999mm / 1.887527deg`) and larger adjacent outliers at `296->297` / `297->298`.
- The change only adds summary-side comparisons and does not alter pose selection, but the focused row shows run-to-run strict RT variability. Do not treat this diagnostic run as an accepted efficiency improvement; use it as evidence for primary-coarse replacement design only.

Phase 2e implemented and tested a conservative primary coarse arbiter:

- New option: `trackingV3.pipeline.enablePrimaryCoarseArbiter`.
- The C++ default remains `false`.
- The tested gate only bypassed primary legacy-particle coarse on contiguous accepted primary attempts when the best comparable prior was `ConstantVelocity`, the CV step was `<= 1.000mm / 2.000deg`, the reference was TSDF raycast ordered geometry, there was no pending recovery branch, and raycast coverage was not low-observable.
- New log line: `TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY`.
- No `PointImage` / `RangeImage` was added to V3 core; the gate only chooses whether to call the existing coarse adapter.

Focused `bareEquip04_upper 201_500` with the arbiter temporarily enabled:

- V3 harness `54.534s`, legacy harness `23.140s`, ratio `2.357x`.
- V3 valid `288/300`, legacy valid `260/300`.
- Runtime buckets: `referenceSec=11.797`, `coarseSec=8.235`, `fineSec=9.011`, `relocSec=3.209`, `mapUpdateSec=16.611`.
- Coarse breakdown: `total=210`, `primaryAttempts=145`, `particlePriorRetryAttempts=36`, `legacyIcpRescueAttempts=13`, `provisionalRecoveryAttempts=15`.
- Arbiter summary: `considered=271`, `bypassed=155`, `largeStepRejected=115`, `lowReferenceRejected=1`, `bypassAccepted=150`, `bypassRecoverable=5`, `bypassDropped=0`.
- RT stayed clean on this focused run: adjacent relative max `0.995961mm / 0.667111deg`, no adjacent threshold hit.

201_500 controls with the arbiter temporarily enabled:

- `bareEquip01_upper`: `178.335s / 23.740s = 7.512x`, V3 valid `194/300`, legacy valid `284/300`. Runtime showed recovery thrash: `relocSec=101.657`, `motionPriorSec=17.705`, `fineSec=25.991`; arbiter `bypassed=103`, `bypassRecoverable=3`.
- `bareEquip02_lower`: `50.774s / 23.328s = 2.177x`, V3 valid `292/300`, no adjacent hit.
- `bareEquip03_upper`: `54.852s / 22.948s = 2.390x`, V3 valid `291/300`, first adjacent hit `66->67 @sourceIndex 267` at `2.028178mm / 1.287494deg`.
- `bareEquip04_upper`: `52.924s / 22.973s = 2.304x`, V3 valid `289/300`, no adjacent hit.

Conclusion:

- The arbiter is directionally useful on the focused row and cuts primary coarse calls, but it is not a safe default because `bareEquip01_upper` turns into recovery/reloc thrash and `bareEquip03_upper` gets a new adjacent hit.
- Restored `SlamSample/algPara.json` to `enablePrimaryCoarseArbiter=false`.
- Keep the option and summary counters as a reversible experiment boundary, but do not count this as accepted progress toward the default `1.5x` target.
- The next structural direction should move away from primary coarse skip gates and into lifecycle cost that does not destabilize recovery, especially `integrateFusionMapSec` / map-update ownership or adapter-side reuse that preserves accepted-pose continuity.

Phase 1c split map-update timing and tested routine-cadence tracking-reference TSDF suppression:

- Added split timing fields to `TRACKING_V3_REFERENCE_SUMMARY`:
  - `integrateTrackingReferenceMapSec`
  - `integrateFinalFusionMapSec`
  - `integrateFusionGuideUpdateSec`
- Existing aggregate `integrateFusionMapSec` is preserved for compatibility.
- New option: `trackingV3.reference.integrateRoutineCadenceTrackingReferenceMap`.
- The C++ default is `true`; `SlamSample/algPara.json` was restored to `true` after the experiment.

Safe-config focused timing with split counters on `bareEquip04_upper 201_500`:

- Config: `integrateRoutineCadenceTrackingReferenceMap=true`.
- V3 harness `53.501s`, legacy harness `23.069s`, ratio `2.319x`.
- V3 valid `290/300`, legacy valid `265/300`.
- Runtime buckets: `mapUpdateSec=17.228`, `referenceSec=10.688`, `coarseSec=11.190`, `fineSec=7.517`, `relocSec=2.847`.
- Map split: `integrateFusionMapSec=14.411`, with `integrateTrackingReferenceMapSec=8.022`, `integrateFinalFusionMapSec=6.389`, `integrateFusionGuideUpdateSec=0.000`.
- RT was clean: adjacent relative max `1.113943mm / 1.413695deg`, no adjacent threshold hit.

Focused `bareEquip04_upper 201_500` with `integrateRoutineCadenceTrackingReferenceMap=false`:

- V3 harness `55.125s`, legacy harness `26.387s`, ratio `2.089x` because the same-run legacy was slower, but V3 absolute time did not improve versus the safe focused split run.
- V3 valid `290/300`, legacy valid `262/300`.
- Runtime buckets: `mapUpdateSec=15.171`, `referenceSec=12.431`, `coarseSec=12.101`, `fineSec=8.225`, `relocSec=2.977`.
- Map split: `integrateFusionMapSec=12.120`, with `integrateTrackingReferenceMapSec=4.974`, `integrateFinalFusionMapSec=7.146`.
- Tracking-reference map updates dropped to `158`, supplemental updates to `3`, skipped updates rose to `131`.
- RT stayed clean on the focused row: adjacent relative max `1.637855mm / 1.615186deg`, no adjacent threshold hit.

201_500 controls with `integrateRoutineCadenceTrackingReferenceMap=false`:

- `bareEquip01_upper`: `93.605s / 32.909s = 2.844x`, V3 valid `297/300`, no adjacent hit.
- `bareEquip02_lower`: `91.531s / 31.812s = 2.877x`, V3 valid `293/300`, no adjacent hit.
- `bareEquip03_upper`: `96.839s / 31.031s = 3.121x`, V3 valid `292/300`, no adjacent hit.
- `bareEquip04_upper`: `97.115s / 31.380s = 3.095x`, V3 valid `289/300`, first adjacent hit `185->186 @sourceIndex 386` at `4.369560mm / 2.459165deg`.
- Runtime shape worsened on controls: `referenceSec`, `coarseSec`, `fineSec`, and `mapUpdateSec` all inflated despite fewer routine tracking-reference updates.

Conclusion:

- The split timing is useful and should stay: the old `integrateFusionMapSec` bucket was conflating tracking-reference TSDF and final-fusion map work.
- Suppressing routine-cadence tracking-reference TSDF updates is not safe. It reduces `integrateTrackingReferenceMapSec` locally, but starves reference continuity enough to increase downstream raycast/coarse/fine work and creates an adjacent RT regression on `bareEquip04_upper`.
- Restored `SlamSample/algPara.json` to `integrateRoutineCadenceTrackingReferenceMap=true`.
- Next structural work should not suppress routine tracking-reference map maintenance. A better target is reducing per-update cost or duplication inside the TSDF backend / final-fusion backend while keeping the tracking-reference lifecycle populated.

## 2026-06-22 Execution Notes

Phase 1d added narrower TSDF backend timing for the dedicated tracking-reference map:

- `TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY` now includes `spaceContributionChecks`, `spaceContributionTotal`, `spaceContributionAvg`, `spaceContributionMin`, `spaceContributionMax`, `spaceContributionBelowThreshold`, and `integrateSpaceContributionSec`.
- This keeps the final-fusion TSDF and tracking-reference TSDF timing fields comparable without changing algorithm behavior.

Focused diagnostic run before behavior changes on `bareEquip04_upper 201_500`:

- V3 harness `99.147s`, legacy harness `31.732s`, ratio `3.125x`.
- Runtime buckets: `mapUpdateSec=30.321`, `referenceSec=18.563`, `coarseSec=22.981`, `fineSec=12.767`, `relocSec=6.518`.
- Split map time: `integrateFusionMapSec=24.856`, with `integrateTrackingReferenceMapSec=12.872`, `integrateFinalFusionMapSec=11.984`.
- Final-fusion TSDF internals: `integratePointImageBuildSec=1.416`, `integrateConsistencySec=6.090`, `integrateSpaceContributionSec=0.689`, `integrateFusionSec=1.561`, `integrateGuideUpdateSec=1.761`.
- Tracking-reference TSDF internals: `integratePointImageBuildSec=2.475`, `integrateConsistencySec=0.000`, `integrateSpaceContributionSec=1.840`, `integrateFusionSec=3.441`, `integrateGuideUpdateSec=4.157`.
- RT was clean on the focused row: adjacent max `1.075619mm / 0.840691deg`, no first adjacent hit.

Rejected Phase 1d candidate: skip final-fusion-map `refreshReferenceGuide` when a dedicated tracking-reference TSDF exists.

- Hypothesis: when `tsdfReferenceMap()` uses the dedicated tracking-reference TSDF, the final-fusion map no longer needs to maintain its own raycast guide frame.
- Initial focused `bareEquip04_upper 201_500` run improved to V3 `53.455s`, legacy `23.675s`, ratio `2.258x`, with no adjacent hit.
- Full 201_500 controls rejected the broad skip:
  - `bareEquip01_upper`: V3 `215.889s`, legacy `23.866s`, V3 valid `184/300`; severe recovery/runtime regression.
  - `bareEquip04_upper`: first adjacent hit `296->297 @sourceIndex 497` at `4.924125mm / 5.094864deg`.
- A safer variant that skipped only after `trackingReferenceMapReady_` fixed the severe runtime collapse:
  - `bareEquip01_upper`: V3 `53.063s`, legacy `23.774s`, V3 valid `296/300`.
  - `bareEquip04_upper`: V3 `53.105s`, legacy `23.125s`, no adjacent hit.
- The safer variant still produced a new `bareEquip01_upper` adjacent hit at `128->129 @sourceIndex 329` (`1.768095mm / 2.214686deg`), so it was also rejected and reverted.
- Conclusion: the final-fusion map's guide history is still part of the current lifecycle on at least some control rows. Do not skip final-fusion guide refresh as an efficiency shortcut without a deeper lifecycle split.

Phase 1e added a behavior-neutral backend diagnostics switch:

- New option: `trackingV3.legacyOctreeTsdf.enableSpaceContributionStats`.
- C++ default remains `true`; current `SlamSample/algPara.json` sets it to `false` for the efficiency run.
- Rationale: `get_space_contribution()` only feeds diagnostic counters in `LegacyOctreeTsdfBackend::integrate`; it does not gate or alter `fusion_one_frame_speckle_parallel_teeth`.

Focused `bareEquip04_upper 201_500` run with `enableSpaceContributionStats=false`:

- V3 harness `53.787s`, legacy harness `23.787s`, ratio `2.261x`.
- Runtime buckets: `mapUpdateSec=16.414`, `referenceSec=10.443`, `coarseSec=12.354`, `fineSec=7.373`, `relocSec=2.991`.
- Final-fusion TSDF `integrateSpaceContributionSec=0.000`.
- Tracking-reference TSDF `integrateSpaceContributionSec=0.000`, `spaceContributionChecks=0`.
- RT was clean: V3 valid `291/300`, legacy valid `261/300`, adjacent max `1.357975mm / 1.183993deg`, no adjacent hit.
- Net harness runtime stayed around the current safe `~53s` band, so this is accepted only as a small structural diagnostic-cost cut, not a meaningful move toward `1.5x`.

Rejected Phase 1f candidate: adapter-private `PointImage` build cache.

- Hypothesis: final-fusion TSDF and tracking-reference TSDF repeatedly build equivalent legacy `PointImage` objects from the same retained surface frame; a `LegacyOctreeTsdfBackend.cpp`-private thread-local cache could reduce duplicate tensor-to-`PointImage` conversion while keeping `PointImage` out of V3 core APIs.
- Focused `bareEquip04_upper 201_500` initially looked acceptable:
  - V3 harness `52.105s`, legacy harness `23.290s`, ratio `2.237x`.
  - Runtime buckets: `mapUpdateSec=15.984`, `referenceSec=10.750`, `coarseSec=11.171`, `fineSec=6.931`.
  - Cache counters confirmed real hits: final-fusion TSDF `buildPointImageCacheHits=152`, `buildPointImageCacheMisses=142`; tracking-reference TSDF `buildPointImageCacheHits=19`, `buildPointImageCacheMisses=595`.
  - RT was clean on the focused row: V3 valid `290/300`, adjacent max `1.423670mm / 1.069194deg`, no adjacent hit.
- 201_500 controls rejected the approach:
  - `bareEquip03_upper`: first adjacent hit `40->41 @sourceIndex 241` at `3.874757mm / 3.415922deg`, with relative max `5.532936mm / 4.753493deg`.
  - `bareEquip01_upper`: direct max `4.426733mm / 6.083185deg` and relative max `5.013785mm / 7.519661deg`, although adjacent max stayed below threshold.
  - `bareEquip02_lower` and `bareEquip04_upper` stayed adjacent-clean, but this is not enough to accept the cache.
- The cache was reverted. Do not reintroduce a shallow-copy `PointImage` cache as an efficiency shortcut; if adapter-side reuse is revisited, it needs a safer retained immutable representation or a V3-native reference/point-image-free boundary.

Rejected Phase 1g candidate: disable final-fusion TSDF frame-consistency filtering.

- Hypothesis: the dedicated tracking-reference TSDF already has its own consistency-filter setting, so the final-fusion TSDF consistency pass might be output-only work that could be removed from the Tracking V3 hot path.
- Temporary implementation added a V3-specific JSON override for the final-fusion legacy-octree backend and set it false for the experiment. The code and config were reverted after controls.
- Verification before the focused run passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500` looked promising:
  - V3 harness `45.890s`, legacy harness `23.359s`, ratio `1.965x`.
  - Runtime buckets: `mapUpdateSec=12.159`, `referenceSec=9.735`, `coarseSec=11.573`, `fineSec=6.398`, `relocSec=2.543`.
  - Split map time: `integrateFusionMapSec=9.538`, with `integrateTrackingReferenceMapSec=6.600`, `integrateFinalFusionMapSec=2.939`.
  - Final-fusion TSDF `integrateConsistencySec=0.000`.
  - RT was clean: V3 valid `291/300`, legacy valid `264/300`, adjacent max `1.210849mm / 1.126223deg`, no adjacent hit.
- 201_500 controls rejected the approach:
  - `bareEquip01_upper`: V3 `244.973s`, legacy `23.733s`, V3 valid `165/300`; recovery/reloc thrash with `relocSec=142.335`, `fineSec=36.325`, and first adjacent hit `128->129 @sourceIndex 329` at `1.818349mm / 2.744166deg`.
  - `bareEquip02_lower`: V3 `45.621s`, legacy `23.500s`, first adjacent hit `109->110 @sourceIndex 310` at `5.718347mm / 3.875144deg`.
  - `bareEquip03_upper`: V3 `47.070s`, legacy `23.324s`, first adjacent hit `66->67 @sourceIndex 267` at `2.212429mm / 1.614801deg`.
  - `bareEquip04_upper`: V3 `46.703s`, legacy `23.477s`, no adjacent hit.
- Conclusion: final-fusion frame consistency is not currently an isolated output-only cost. Like final-fusion guide-history suppression, removing it can destabilize control rows and trigger the same `bareEquip01_upper 128->129` adjacent rotation hit. Do not disable final-fusion consistency as a standalone shortcut; a deeper lifecycle split must preserve the reference/guide consequences before taking this cost out of the hot path.

Rejected Phase 1h candidate: optimize `filterInconsistentDepth` by precomputing current valid points and replacing per-point vote counters with a byte hit flag.

- Hypothesis: keep frame-consistency behavior enabled, but reduce CPU work by avoiding repeated `isValidLegacyPoint(thisData, pointId)` checks across historical offsets. The implementation kept `voteCount` increments and still removed points that had at least one consistency vote.
- Verification before data runs passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500` improved versus the current safe band:
  - V3 harness `49.280s`, legacy harness `23.359s`, ratio `2.109x`.
  - Runtime buckets: `mapUpdateSec=13.808`, `referenceSec=9.670`, `coarseSec=12.381`, `fineSec=6.751`, `relocSec=2.801`.
  - Final-fusion TSDF `integrateConsistencySec=1.763`.
  - RT was clean: V3 valid `290/300`, legacy valid `262/300`, adjacent max `1.006217mm / 0.764060deg`, no adjacent hit.
- 201_500 controls rejected the approach:
  - `bareEquip01_upper`: V3 `283.814s`, legacy `23.743s`, V3 valid `126/300`; severe recovery/reloc thrash with `relocSec=167.941`, `fineSec=42.787`, although no adjacent hit among the reduced common frames.
  - `bareEquip02_lower`: V3 `46.843s`, legacy `23.469s`, no adjacent hit.
  - `bareEquip03_upper`: V3 `47.543s`, legacy `23.478s`, first adjacent hit `259->260 @sourceIndex 460` at `2.458877mm / 1.892498deg`.
  - `bareEquip04_upper`: V3 `47.055s`, legacy `23.358s`, first adjacent hit `281->282 @sourceIndex 482` at `2.095965mm / 1.724096deg`.
- The code was reverted. Treat the legacy frame-consistency path as mutation/order-sensitive; do not optimize it by changing the vote data structure or current-frame scan order unless there is a stronger equivalence test around the legacy mutable `PointImage` / `RawDataQueue` behavior.

Rejected Phase 1i candidate: keep hot-path final-fusion eligibility-reason timing instrumentation.

- Hypothesis: add behavior-neutral attribution for final-fusion map integration by `FusionEligibilityReason`, so the next lifecycle split can target a reason class rather than guessing from aggregate `integrateFinalFusionMapSec`.
- Implementation added per-reason count/time arrays to `TrackingFusionReferenceSummary` and logged `TRACKING_V3_FINAL_FUSION_REASON_SUMMARY`. It did not change any eligibility or integration decision, but added extra `ScopedSeconds` work inside the final-fusion hot path.
- Verification before data runs passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Diagnostic evidence from two focused `bareEquip04_upper 201_500` runs:
  - Run 1: V3 harness `49.212s`, legacy `23.398s`, V3 valid `290/300`, first adjacent hit `14->15 @sourceIndex 215` at `4.587476mm / 4.441282deg`.
  - Run 1 final-fusion attribution: `eligibleCount=122`, `eligibleSec=5.122`, `insufficientPointsCount=34`, `insufficientPointsSec=0.741`; all other reason classes were `0`.
  - Run 2: V3 harness `52.694s`, legacy `23.469s`, V3 valid `288/300`, first adjacent hit `283->284 @sourceIndex 484` at `4.109020mm / 5.946274deg`, with a larger non-adjacent/direct outlier.
  - Run 2 final-fusion attribution: `eligibleCount=123`, `eligibleSec=5.249`, `insufficientPointsCount=32`, `insufficientPointsSec=0.713`; all other reason classes were `0`.
- The instrumentation was reverted because the focused row produced adjacent regressions on repeated runs. Keep the attribution conclusion, but do not keep fine-grained per-final-fusion timing in the hot path by default.
- Conclusion: under the current safe config, final-fusion cost is dominated by normal eligible integrations plus a small insufficient-points bypass slice. A reason-class skip for routine cadence / low overlap / recovery classes cannot remove the main cost. The next lifecycle split must address normal eligible final-fusion work while preserving the guide/history effects proven sensitive in Phase 1d/1g/1h.

Rejected Phase 1j candidate: async final-fusion lifecycle split with synchronous guide-only refresh.

- Implementation added a mutex-protected final-fusion map access path and, when `trackingV3.reference.asyncFusionMapIntegration=true`, executed a synchronous `ReferenceOnlyProvisional` guide update before queueing the retained frame for background final fusion.
- Focused `bareEquip04_upper 201_500` improved to V3 `46.717s`, legacy `23.533s`, ratio `1.985x`, with `mapUpdateSec=11.328`, `asyncFusionQueued=146`, `asyncFusionIntegrated=146`, and no adjacent `2mm / 2deg` hit.
- 201_500 controls rejected the candidate: `bareEquip01_upper` fell to V3 `45.899s`, legacy `23.844s`, with first adjacent hit `153->154 @sourceIndex 354` at `3.503195mm / 2.173014deg`; `bareEquip03_upper` fell to V3 `47.994s`, legacy `23.516s`, with first adjacent hit `68->69 @sourceIndex 269` at `10.253926mm / 7.771981deg`.
- `bareEquip02_lower` and `bareEquip04_upper` stayed adjacent-clean, but the candidate still cannot be accepted because it reintroduces adjacent regressions on controls. Restored `SlamSample/algPara.json` to `asyncFusionMapIntegration=false`.
- Keep the mutex / async plumbing only as a rejected experiment boundary if needed for future diagnosis; do not promote it as the default efficiency path.

Current next structural target:

- The remaining large buckets are still `mapUpdateSec`, `coarseSec`, `referenceSec`, and `fineSec`.
- Inside TSDF lifecycle, the shallow adapter-side `PointImage` copy cache is rejected; any future reuse must avoid changing legacy `PointImage` mutation/copy semantics.
- Better remaining directions are V3-native reference geometry reuse, lifecycle-level separation of output fusion from reference maintenance that preserves guide/history effects, or a primary-initializer replacement that does not hard-skip legacy coarse.
- Do not reattempt final-fusion guide suppression as a standalone shortcut.
- Do not disable final-fusion frame consistency as a standalone shortcut.
- Do not rewrite the legacy frame-consistency loop ordering as a standalone micro-optimization.
- Do not keep per-frame final-fusion reason timing in the hot path; use coarse aggregate timing or short diagnostic branches only.

## 2026-06-23 Deferred Final-Fusion Split Check

- Added a default-off prepare/flush boundary inside `LegacyOctreeTsdfBackend` for legacy final-fusion work.
- The boundary keeps `PointImage` private to the legacy adapter and lets `TrackingFusionSurfaceMap` queue only a flush step when `trackingV3.reference.asyncFusionMapIntegration=true`.
- Contract tests now cover the deferred prepare/flush lifecycle.
- Focused `bareEquip04_upper 201_500` with a temporary V3 config enabling `asyncFusionMapIntegration=true` was rejected:
  - V3 harness `65.983s`
  - legacy harness `23.867s`
  - ratio `2.765x`
  - adjacent RT stayed clean, but runtime regressed versus the safe baseline.
- Do not promote this path as an efficiency candidate. Keep `asyncFusionMapIntegration=false` in the default config and continue looking for a different structural cut.

## 2026-06-23 Execution Notes

Current-session scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

Tooling update:

- `tools/plot_world_pose_rt_comparison.py` now treats `matplotlib` as optional. When the local Python environment lacks it, the script still writes direct/relative/outlier CSVs and the markdown summary so the matrix runner can fill RT statistics instead of leaving the comparison row blank. PNG plots remain omitted in that environment.
- Verification passed:
  - `python -m py_compile tools\plot_world_pose_rt_comparison.py tools\run_slam_sample_dataset_matrix.py`

Focused current safe-config rerun:

- Command: `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply --skip-existing`
- Note: the runner cleaned/reran the row because `--no-clean` was not used; use this latest output as the current evidence for the fixed root.
- Config remained safe: `deferPrimaryCoarseAlignment=false`, `enablePrimaryCoarseArbiter=false`, `useTrackingReferenceMapForFinalMesh=false`, `asyncFusionMapIntegration=false`, `integrateRoutineCadenceTrackingReferenceMap=true`, `enableSpaceContributionStats=false`.
- V3 harness `52.796s`, legacy harness `23.807s`, ratio `2.218x`.
- V3 valid `291/300`, legacy valid `265/300`, common valid `265`.
- Runtime buckets: `mapUpdateSec=15.483`, `coarseSec=12.655`, `referenceSec=10.471`, `fineSec=7.211`, `relocSec=2.723`.
- Map split: `integrateFusionMapSec=12.755`, with `integrateTrackingReferenceMapSec=6.784`, `integrateFinalFusionMapSec=5.971`.
- Coarse breakdown remains primary-path dominated: `total=331`, `primaryAttempts=300` (`298` success / `2` failure), `particlePriorRetryAttempts=18`, `legacyIcpRescueAttempts=10`, `provisionalRecoveryAttempts=2`.
- Primary coarse-vs-prior signal stayed similar to the prior diagnostic shape: selected+accepted `acceptedCompared=263`, `acceptedWithin1mm2deg=172`, `acceptedOver2mm5deg=32`; all close and large comparable prior sources were `ConstantVelocity`.
- RT comparison now filled through CSV-only plotting fallback:
  - Direct mean/p95/max: `0.260170/0.478939/4.382244mm`, `0.260676/0.582408/7.287413deg`.
  - Adjacent relative mean/p95/max: `0.201511/0.401323/3.972541mm`, `0.156287/0.365598/7.244848deg`.
  - First adjacent hit: `281->282 @sourceIndex 482`, `3.868183mm / 7.244848deg`.
- Interpretation: this run did not change tracking behavior, only the RT plotting tool. Treat the adjacent hit as current safe-config strict-RT variability on the focused row, not as a new efficiency-candidate regression. Do not reopen broad stability chasing from this note alone.
- Current structural target is unchanged: reduce lifecycle cost without reviving rejected skip/cache/consistency shortcuts. The most defensible next code direction remains a deeper output-fusion/reference-maintenance separation that preserves final-fusion guide/history effects, or a V3-native primary initializer replacement that does not hard-skip the legacy coarse path.

## 2026-06-23 Coarse Attempt Timing Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added behavior-neutral coarse timing attribution:
  - `BasicTrackingPipelineRuntimeSummary::coarseAttemptSecondsByKind`
  - new log line `TRACKING_V3_PIPELINE_COARSE_ATTEMPT_TIMING`
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun:
  - Command: `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`
  - V3 harness `53.415s`, legacy harness `23.765s`, ratio `2.247x`.
  - V3 valid `289/300`, legacy valid `263/300`, common valid `263`.
  - Runtime buckets: `mapUpdateSec=15.960`, `coarseSec=12.530`, `referenceSec=10.402`, `fineSec=7.254`, `relocSec=3.082`.
  - Coarse timing by attempt kind: `primarySec=11.201`, `particlePriorRetrySec=0.756`, `legacyIcpRescueSec=0.541`, `provisionalRecoverySec=0.032`, `tsdfRetrySec=0.000`, `acceptedProbeSec=0.000`.
  - Coarse calls remained primary-path dominated: `primaryAttempts=300/332`.
  - RT was clean on this run: adjacent relative max `1.882363mm / 1.460661deg`, no adjacent `2mm / 2deg` hit.
- Interpretation: retry/probe coarse reuse has a low saving ceiling on the focused row because non-primary coarse attempts cost only about `1.329s`. The structural coarse target remains the normal primary legacy-particle path itself, not duplicate retry caching. Do not count this as runtime improvement; it is accepted only as attribution needed for the next cut.

Rejected Phase 2f candidate: reuse per-range correspondence scratch buffers inside legacy `ParticleTrack`.

- Hypothesis: the primary legacy-particle coarse path spends enough time in per-particle correspondence vectors that reusing `cloudCorr`, `disCorrespond`, and `pointWeight` scratch storage per TBB range could reduce allocation churn without changing particle search semantics.
- Implementation stayed inside `src/Tracking/*`; no `PointImage` / `RangeImage` entered V3 core. The candidate was reverted after the focused run.
- Verification before the focused run passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500` result did not justify keeping it:
  - V3 harness `52.403s`, legacy harness `23.735s`, ratio `2.208x`.
  - Coarse time was essentially unchanged: `coarseSec=12.469`, with `particleTrackSec=9.545` and `primarySec=10.663`.
  - Focused RT produced a first adjacent threshold hit at `15->16 @sourceIndex 216`, `2.105975mm / 1.917879deg`.
- Conclusion: scratch-vector reuse is not a meaningful structural savings path for the focused row. Do not repeat this allocation-only micro-optimization unless a profiler shows allocation churn dominates particle time. Restored the code and rebuilt Release targets.

Restored safe-config rerun after reverting Phase 2f:

- Command: `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`
- V3 harness `49.996s`, legacy harness `23.713s`, ratio `2.108x`.
- V3 valid `290/300`, legacy valid `259/300`, common valid `259`.
- Runtime buckets: `mapUpdateSec=15.192`, `coarseSec=10.645`, `referenceSec=9.983`, `fineSec=6.842`, `relocSec=2.963`.
- Coarse timing by attempt kind: `primarySec=9.706`, `particlePriorRetrySec=0.596`, `legacyIcpRescueSec=0.281`, `provisionalRecoverySec=0.062`.
- RT was clean: adjacent relative max `0.691694mm / 0.850468deg`, no adjacent `2mm / 2deg` hit.
- Interpretation: this restores `dist\tracking-v3-efficiency-1p5-current` to current-code evidence after rejecting the scratch candidate. Because the rejected code was removed before this rerun, the improved timing should be treated as current safe-config variability, not as proof that Phase 2f helped.

Rejected Phase 1k candidate: borrow native raycast reference `PointImage` by const view during adapter guide update.

- Hypothesis: `LegacyOctreeTsdfBackend` guide update copies `impl_->raycastReferenceNativeFrame` into a temporary `PointImage` before projecting the guide frame; borrowing it as a const adapter-local view might reduce `integrateGuideUpdateSec` without changing V3 core data types or fusion/filter ordering.
- Implementation stayed private to `LegacyOctreeTsdfBackend.cpp` and was reverted after the focused run. No `PointImage` / `RangeImage` entered V3 core, pipeline state, or metrics.
- Verification before the focused run passed:
  - `git diff --check`
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500` result rejected the candidate:
  - V3 harness `54.568s`, legacy harness `23.596s`, ratio `2.313x`.
  - Runtime buckets worsened versus the best recent safe run: `mapUpdateSec=15.752`, `referenceSec=11.705`, `coarseSec=11.446`, `fineSec=8.430`.
  - It produced a first adjacent threshold hit at `283->284 @sourceIndex 484`, `4.977367mm / 6.949292deg`.
- Conclusion: even adapter-local native-reference borrowing is not a useful structural cut here. Do not repeat this guide-update borrow/copy-elision path unless a deeper equivalence proof explains the changed timing/RT shape.

Restored safe-config rerun after reverting Phase 1k:

- Command: `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`
- V3 harness `56.958s`, legacy harness `23.452s`, ratio `2.429x`.
- V3 valid `289/300`, legacy valid `267/300`, common valid `267`.
- Runtime buckets: `mapUpdateSec=17.560`, `coarseSec=12.742`, `referenceSec=11.514`, `fineSec=7.915`, `relocSec=3.092`.
- Map split: `integrateFusionMapSec=14.568`, with `integrateTrackingReferenceMapSec=8.047`, `integrateFinalFusionMapSec=6.521`.
- Coarse timing by attempt kind: `primarySec=11.172`, `particlePriorRetrySec=0.796`, `legacyIcpRescueSec=0.735`, `provisionalRecoverySec=0.040`.
- Focused strict RT had a first adjacent hit at `286->287 @sourceIndex 487`, `2.202898mm / 1.386040deg`.
- Interpretation: because the Phase 1k code was removed before this rerun, treat the slower timing and strict adjacent hit as current safe-config variability, not as an efficiency-candidate regression. The fixed output root is again current-code evidence.

Phase 2g accepted diagnostic: primary coarse-vs-prior route attribution.

- Added behavior-neutral aggregate counters to split accepted primary coarse frames by whether the comparable V3 prior is close to or far from the legacy-particle coarse pose, and by which fine route was ultimately used.
- New log line: `TRACKING_V3_PRIMARY_COARSE_PRIOR_ROUTE_SUMMARY`.
- This does not change any initializer, coarse, fine, validation, or map-update behavior.
- Verification passed:
  - `git diff --check`
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun:
  - Command: `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`
  - V3 harness `54.277s`, legacy harness `23.455s`, ratio `2.314x`.
  - V3 valid `291/300`, legacy valid `268/300`, common valid `268`.
  - Runtime buckets: `mapUpdateSec=17.078`, `coarseSec=11.668`, `referenceSec=11.395`, `fineSec=7.523`, `relocSec=2.737`.
  - Coarse timing by attempt kind: `primarySec=10.583`, `particlePriorRetrySec=0.560`, `legacyIcpRescueSec=0.459`, `provisionalRecoverySec=0.066`.
  - RT was clean: adjacent relative max `1.027486mm / 1.297897deg`, no adjacent `2mm / 2deg` hit.
- New route attribution:
  - Accepted primary coarse selected and close to CV prior (`<=1mm / <=2deg`): `172` frames.
  - Of those close frames, `81` used ordered-reference ICP and `91` still used legacy ICP; no legacy ICP failures.
  - Accepted primary coarse selected and far from CV prior (`>2mm or >5deg`): `28` frames.
  - Of those far frames, `9` used ordered-reference ICP and `19` used legacy ICP; no legacy ICP failures.
- Interpretation: a future lazy primary initializer cannot safely key only on "CV prior close to legacy coarse". Roughly half of the close bucket still depends on the legacy ICP fine route, and the far bucket is mostly legacy-ICP-backed. The next primary-coarse cut needs a V3-native initializer/reference/fine-route condition that prevents cost from simply moving from coarse into legacy ICP or recovery.

Phase 2h accepted diagnostic: primary coarse prior-to-refined attribution.

- Added behavior-neutral aggregate counters for accepted primary-coarse-selected frames, measuring the comparable V3 prior against the final refined pose.
- New log line: `TRACKING_V3_PRIMARY_COARSE_PRIOR_REFINED_SUMMARY`.
- This does not change any initializer, coarse, fine, validation, map-update, config, or threshold behavior.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun:
  - Command: `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`
  - V3 harness `49.279s`, legacy harness `23.923s`, ratio `2.060x`.
  - V3 valid `290/300`, legacy valid `260/300`, common valid `260`.
  - Runtime buckets: `mapUpdateSec=15.150`, `coarseSec=11.121`, `referenceSec=9.862`, `fineSec=6.549`, `relocSec=2.837`.
  - Coarse timing by attempt kind: `primarySec=10.523`, `particlePriorRetrySec=0.272`, `legacyIcpRescueSec=0.288`, `provisionalRecoverySec=0.038`.
  - RT was clean: adjacent relative max `0.999595mm / 1.081928deg`, no adjacent `2mm / 2deg` hit.
- New prior-to-refined evidence:
  - Accepted primary-coarse-selected comparable frames: `270`.
  - Prior-to-refined within `0.5mm / 1deg`: `85`.
  - Prior-to-refined within `1mm / 2deg`: `183`, with `77` ordered-reference ICP and `106` legacy ICP.
  - Prior-to-refined over `2mm / 5deg`: `25`, with `9` ordered-reference ICP and `16` legacy ICP.
- Interpretation: a prior-only or lazy-primary path has a real ceiling on low-delta frames, but it must also avoid paying legacy ICP on the same frames or it will not deliver structural runtime reduction. The next primary-coarse candidate should look like a cheap V3-native prior/reference acceptance path for the `prior-to-refined` close bucket, with explicit fallback to current primary coarse for the nontrivial bucket.

Rejected Phase 2i candidate: initial-geometry fast accept after primary-coarse defer.

- Added a default-off option `trackingV3.fineAligner.enableInitialGeometryFastAccept`; default remains `false`.
- The candidate reuses existing geometry criteria only: `minCorrespondences` plus `maxCorrespondenceDistanceMm`, with no trial threshold tuning and no `PointImage` / `RangeImage` in V3 core.
- Verification before data runs passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- The first output root `dist\tracking-v3-efficiency-1p5-current-fastaccept-focused` should not be used as candidate evidence because the temporary config was placed under the output root and got deleted by the matrix runner cleanup before V3 launched.
- Real focused result used `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.fastaccept.json` and `dist\tracking-v3-efficiency-1p5-current-fastaccept-focused2`:
  - V3 config confirmed `deferPrimaryCoarseAlignment=true`, `skipLkWhenPrimaryCoarseAlignment=true`, `enableInitialGeometryFastAccept=true`.
  - V3 harness `137.445s`, legacy `23.399s`, ratio `5.874x`.
  - V3 valid `141/300`, legacy valid `267/300`, common valid `127`.
  - V3 missed `frameId 16..161`, then resumed with large accumulated direct offset.
  - Fast accept fired `126/126` eligible checks, but runtime shifted into recovery and repeated fine work: `relocSec=57.591`, `fineSec=26.128`, `motionPriorSec=22.073`.
  - Coarse calls stayed high in aggregate: `total=330`, with `160` primary attempts, `85` particle-prior retries, and `84` legacy-ICP rescues.
  - RT rejected the candidate: direct mean `33.958mm / 12.962deg`; first adjacent hit `166->167 @sourceIndex 367`, `2.175661mm / 1.471336deg`.
- Conclusion: direct initial-pose fast accept is not a safe replacement for the normal primary legacy-particle initializer. It confirms that a cheap local geometry gate can be too permissive when the lifecycle is missing a strong V3-native primary initializer. Do not run controls for this candidate and do not promote the option.

Rejected Phase 2j candidate: coarse-initial geometry fast accept after normal primary coarse.

- Added a second default-off option `trackingV3.fineAligner.enableCoarseInitialGeometryFastAccept`.
- This path does not defer primary coarse. It keeps the legacy-particle initializer, then skips fine refinement only when the coarse TSDF-raycast initial pose already passes the existing geometry evaluation.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.coarsefastaccept.json`, output root `dist\tracking-v3-efficiency-1p5-current-coarsefastaccept-focused`.
- Focused result on `bareEquip04_upper 201_500` rejected the candidate:
  - V3 harness `88.296s`, legacy harness `23.734s`, ratio `3.720x`.
  - V3 valid `189/300`, legacy valid `268/300`, common `173`.
  - V3 tail still broke after `frameId 228`; adjacent relative max `2.886792mm / 3.439166deg`.
  - The direct fine saving was outweighed by recovery churn and coarse retries: `relocSec=37.045`, `motionPriorSec=12.383`, `fineSec=13.295`, `referenceSec=13.215`, `coarseCalls=405`.
  - Coarse fast accept itself hit `242/243`, but the focused row still showed a first adjacent threshold hit at `11->12 @sourceIndex 212` and sustained drift.
- Conclusion: even without hard-defer of primary coarse, direct coarse-to-pass-through is not stable enough for the efficiency path. It reduces legacy ICP time, but the lifecycle spends the saving on recovery and missing-tail behavior. Do not promote the option. The next cut should stay structural and lifecycle-aware rather than a broader accept shortcut.

Rejected Phase 4a candidate: skip non-preferred ordered-reference ICP diagnostics.

- Added default-preserving option `trackingV3.fineAligner.evaluateNonPreferredOrderedReferenceIcp=true`.
- The candidate config set it to `false` so ordered-reference ICP is not evaluated when the legacy-ICP rescue/arbitration route is already preferred.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.skip-nonpreferred-ordered-icp.json`, output root `dist\tracking-v3-efficiency-1p5-current-skip-nonpreferred-ordered-icp`.
- Focused result on `bareEquip04_upper 201_500`:
  - V3 harness `51.545s`, legacy harness `23.716s`, ratio `2.174x`.
  - V3 valid `291/300`, legacy valid `266/300`, common `266`.
  - RT was clean: adjacent relative max `0.785856mm / 1.057839deg`, no adjacent `2mm / 2deg` hit.
  - Only `20` not-preferred ordered-reference ICP evaluations were skipped; `alignOrderedReferenceIcpSec=1.170`, `fineSec=6.813`.
- Conclusion: this path is low-risk but too low-ceiling for the `1.5x` target. It does not justify controls or promotion as the default. Keep the option as a diagnostic boundary if useful, but the next efficiency work must attack a larger lifecycle bucket.

Phase 2k accepted diagnostic: primary-coarse accepted ICP update attribution.

- Added behavior-neutral aggregate counters for accepted primary-coarse-selected frames, split by ordered-reference ICP and legacy ICP actual pose-update size.
- New log line: `TRACKING_V3_PRIMARY_COARSE_ACCEPTED_UPDATE_SUMMARY`.
- This does not change initializer, coarse, fine, validation, map-update, config, or threshold behavior.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun:
  - Command: `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`
  - V3 harness `50.101s`, legacy harness `23.678s`, ratio `2.116x`.
  - V3 valid `291/300`, legacy valid `264/300`, common valid `264`.
  - Runtime buckets: `mapUpdateSec=15.108`, `coarseSec=11.641`, `referenceSec=10.141`, `fineSec=6.795`, `relocSec=2.536`.
  - Primary coarse timing remained the coarse hotspot: `primarySec=10.935`.
  - RT had a strict adjacent hit at `198->199 @sourceIndex 399`, `2.858687mm / 1.886975deg`. Because this change is aggregate diagnostics only and the focused row has shown strict-RT variability under safe config, do not reopen broad stability chasing from this result alone.
- New ICP update evidence:
  - Ordered-reference ICP on accepted primary-coarse frames: `106` frames; `100` were within `1mm / 2deg`, `1` was over `2mm / 5deg`.
  - Legacy ICP on accepted primary-coarse frames: `159` frames; `136` were within `1mm / 2deg`, `11` were over `2mm / 5deg`.
  - Legacy ICP average update was `0.721mm / 0.454deg`, max `11.037mm / 7.320deg`.
- Interpretation: most legacy ICP work after primary coarse is a small correction, but a non-negligible tail still needs large correction. Offline CSV inspection did not show a clean pre-signal from coarse residual/correlation or initial step that separates the large-correction tail. Do not turn this into another threshold-based coarse-fast-accept or legacy-ICP skip. The next structural cut should improve the V3-native ordered/reference initializer so the small-correction bucket can be accepted without paying legacy ICP, while preserving fallback for the large-correction tail.

Phase 4b accepted cut: ordered-reference ICP valid-candidate sampling.

- Root cause:
  - Ordered-reference ICP failures after accepted primary coarse were dominated by `orderedReferenceIcpFailureCode=5`.
  - Current-source valid sample counts were artificially low because `maxSourcePoints=2000` was applied to the full ordered image grid before validity filtering.
  - This made sparse valid masks produce only hundreds of usable source samples even though the source frames had tens of thousands of valid points.
- Implementation:
  - `collectOrderedProjectiveSamples` now first counts finite valid source candidates using the existing pixel stride, then applies `maxSourcePoints` to valid candidates.
  - No threshold/config tuning was used.
  - No `PointImage` / `RangeImage` was introduced into V3 core; the path stays on ordered `SurfaceTensor` access.
- Verification:
  - `git diff --check` passed with only the known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused `bareEquip04_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-current`:
  - V3 `49.253s`, legacy `23.489s`, ratio `2.097x`.
  - V3 valid `299/300`, legacy valid `262/300`, common valid `262`.
  - Runtime buckets: `mapUpdateSec=18.533`, `coarseSec=13.316`, `referenceSec=11.108`, `fineSec=2.922`, `relocSec=0.447`.
  - Fine route: `alignOrderedReferenceIcp=298`, `alignLegacyIcp=0`, `alignOrderedReferenceIcpSec=2.260`, `alignLegacyIcpSec=0.526`.
  - CSV check on accepted primary-coarse frames: `orderedReferenceIcpMovingValid` mean `1897`, median `1918`, max `2000`; `orderedReferenceIcpCandidateCorr` mean `1228`, median `1346`.
  - RT was clean: adjacent max `1.384354mm / 0.811636deg`, no adjacent hit.
- `201_500` controls, output root `dist\tracking-v3-efficiency-1p5-201-500-controls`:
  - `bareEquip01_upper`: V3 `48.294s`, legacy `23.784s`, ratio `2.031x`, V3 valid `297/300`, no adjacent hit.
  - `bareEquip02_lower`: V3 `42.495s`, legacy `24.610s`, ratio `1.727x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `51.305s`, legacy `24.162s`, ratio `2.123x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip04_upper`: V3 `44.847s`, legacy `24.681s`, ratio `1.817x`, V3 valid `299/300`, first adjacent hit `297->298 @sourceIndex 498`, `3.371517mm / 2.118567deg`.
- Conclusion:
  - Accept the sampling semantics fix as a structural fine-alignment cut: it retires most legacy ICP work on controls while preserving strong valid-pose coverage.
  - The `bareEquip04_upper` tail strict hit matches an already-known unstable control-row area, so it is not enough by itself to reject this structural cut under the current loose `12/12`, strict `4/12` replacement policy.
  - This is still not enough for `1.5x`. The remaining target must return to map/fusion lifecycle, primary coarse, and reference raycast costs.

Rejected Phase 2l candidate: primary-coarse defer after ordered sampling fix.

- Why retest:
  - Earlier defer-primary candidates failed while ordered-reference ICP source sampling was starved.
  - After Phase 4b, a temporary config retested only `trackingV3.pipeline.deferPrimaryCoarseAlignment=true`.
  - Default config was not changed.
- Focused `bareEquip04_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-current-defer-after-ordered-sampling`:
  - V3 `44.205s`, legacy `23.509s`, ratio `1.880x`.
  - V3 valid `297/300`, legacy valid `270/300`.
  - `coarseCalls=10`, `deferred=295`, `coarseSec=0.167`.
  - `motionPriorSec` rose to `13.527`, so the coarse saving was partly moved rather than fully removed.
  - RT was clean: adjacent max `1.945724mm / 1.092434deg`, no adjacent hit.
- `201_500` controls, output root `dist\tracking-v3-efficiency-1p5-201-500-controls-defer-after-ordered-sampling`, rejected the candidate:
  - `bareEquip01_upper`: `45.572s / 23.738s = 1.920x`, V3 valid `299/300`, no adjacent hit.
  - `bareEquip02_lower`: `45.316s / 23.556s = 1.924x`, V3 valid `297/300`, first adjacent hit `186->187 @sourceIndex 387`, `8.356503mm / 5.644498deg`.
  - `bareEquip03_upper`: `45.242s / 23.435s = 1.931x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip04_upper`: `43.391s / 23.636s = 1.836x`, V3 valid `297/300`, first adjacent hit `198->199 @sourceIndex 399`, `2.393149mm / 1.560890deg`.
- Conclusion:
  - Do not promote `deferPrimaryCoarseAlignment=true` as a default.
  - The useful lesson is structural: primary coarse can be mechanically removed after the ordered ICP fix, but the lifecycle then pays through motion-prior work and branch errors. A narrower arbiter or a stronger V3-native prior boundary is required before routine primary coarse can be cut safely.

Rejected Phase 2m candidate: primary-coarse arbiter after ordered sampling fix.

- Why retest:
  - The existing `enablePrimaryCoarseArbiter` path is narrower than hard primary-coarse defer.
  - Earlier arbiter controls failed before Phase 4b fixed ordered-reference ICP source sampling.
  - A temporary config changed only `trackingV3.pipeline.enablePrimaryCoarseArbiter=true`; default config was not changed.
- Focused `bareEquip04_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-current-arbiter-after-ordered-sampling`:
  - V3 `34.706s`, legacy `23.475s`, ratio `1.478x`.
  - V3 valid `299/300`, legacy valid `261/300`.
  - `coarseCalls=122`, `primaryAttempts=118`, `coarseSec=4.201`.
  - Arbiter summary: `considered=298`, `bypassed=182`, `bypassAccepted=181`, `largeStepRejected=114`, `lowReferenceRejected=2`.
  - RT was clean: adjacent max `1.722157mm / 1.008054deg`, no adjacent hit.
- `201_500` controls, output root `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-after-ordered-sampling`, rejected the candidate:
  - `bareEquip01_upper`: `41.738s / 23.687s = 1.762x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip02_lower`: `36.597s / 23.640s = 1.548x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: `38.111s / 23.479s = 1.623x`, V3 valid `300/300`, first adjacent hit `66->67 @sourceIndex 267`, `2.534784mm / 1.649368deg`; top adjacent outliers also included `259->260` and `260->261` up to `4.013054mm / 2.583579deg`.
  - `bareEquip04_upper`: `34.943s / 23.487s = 1.488x`, V3 valid `299/300`, no adjacent hit.
- Conclusion:
  - This is the first focused path to hit the `1.5x` target and the runtime shape is directionally right.
  - Do not promote it as default because the `bareEquip03_upper` branch-risk windows are clear adjacent RT regressions.
  - A future accepted version needs a lifecycle/risk signal that preserves most arbiter bypasses while catching the `bareEquip03_upper` windows; do not solve this by threshold trial-and-error.

Rejected Phase 2n candidate: broad accepted-probe for arbiter bypass.

- Why tested:
  - Existing `validateAcceptedLocalBasinWithCoarseAlignment` already validates accepted deferred-primary poses with a coarse attempt when ordered-reference ICP appears locally unstable.
  - A temporary implementation extended that validation to accepted primary-coarse arbiter bypasses, reusing the same candidate arbitration path rather than adding thresholds.
- The temporary code was reverted after focused evidence:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-probe-existing.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-probe-after-ordered-sampling`.
  - Focused `bareEquip04_upper 201_500`: V3 `48.643s`, legacy `23.898s`, ratio `2.035x`.
  - V3 valid `299/300`, legacy valid `265/300`.
  - Probe was too broad: `acceptedProbeAttempts=148`, `acceptedProbeSec=5.875`, `coarseCalls=271`, `fineCalls=486`.
  - RT failed the focused strict gate: first adjacent hit `286->287 @sourceIndex 487`, `2.089432mm / 1.222352deg`.
- Offline follow-up on rejected arbiter controls:
  - `bareEquip03_upper` branch-risk windows are not isolated to a single bypass frame. The outlier windows span both bypassed frames and subsequent primary-coarse frames.
  - The `259->260` / `260->261` outliers happen after primary-coarse frames, so a same-frame accepted probe does not target the actual lifecycle break.
  - A simple consecutive-bypass cadence rule is also likely too broad; the arbiter run had many bypass streaks and a max streak of `12`.
- Conclusion:
  - Do not extend accepted coarse probes broadly to arbiter bypasses.
  - The next candidate needs a sharper lifecycle/risk signal than "accepted bypass looked locally unstable"; otherwise it gives back the coarse savings and can still regress RT.

Accepted Phase 4c cut: remove speculative particle-prior confirmation from the default accepted path.

- Why revisited:
  - The r19 `bareEquip04_upper 000_300` mesh-enabled run showed that final mesh extraction is output/visualization cost, not the Tracking core bottleneck.
  - The corrected Tracking metric is `runtimeRunSourceNeutralSec` versus legacy `runtimeRunNoFeedSleepSec`, with feed sleep and final mesh extraction excluded.
  - r19 diagnostics showed repeated fine-aligner and motion-prior work after an already accepted result:
    - `fineCalls=385` for `301` frames.
    - `particlePriorRetryAttempted=80`, but only `15` accepted.
    - Some particle-prior retries were being run for accepted low-observable legacy-ICP results as a speculative comparison, not because the current frame had already failed.
- Implementation:
  - Added `BasicTrackingPipelineOptions::validateAcceptedLowObservableLegacyIcpWithParticlePrior`, default `false`.
  - Kept the old accepted-low-observable particle validation path available behind this explicit switch.
  - Changed the default `maybeRunParticlePriorRetry` gate so particle-prior retry runs for real alternative-hypothesis recovery, not for accepted-result speculation.
  - Added JSON parsing and run-log visibility in both `SlamSample` and `SlamInterface`.
  - No threshold tuning was used.
  - No `PointImage` / `RangeImage` was introduced into V3 core.
- Verification:
  - `git diff --check` passed.
  - `cmake --build dist/build/x64-cuda --config Release --target SlamSample` passed.
  - Machine load caveat: background `slam-framework` Optuna/evaluation jobs were active; CPU samples before r20 were `40%, 39%, 26%, 26%, 42%`. Treat r20 timing as load-contaminated but still directionally comparable because both V3 and legacy ran in the same matrix invocation.
- r20 source-neutral validation:
  - Command used `--legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh`.
  - Output root: `dist\tracking-v3-alt-bareEquip04-000-300-r20-skipmesh`.
  - Dataset/range: `bareEquip04_upper 000_300`.
  - V3 `runtimeRunSourceNeutralSec=9.927s`.
  - Legacy `runtimeRunNoFeedSleepSec=8.159s`.
  - Source-neutral Tracking runtime ratio: `1.217x`.
  - V3 mesh extract/service/PCA/export all `0.000s`, so this is the pure Tracking-core view.
  - V3 valid `287/301`, legacy valid `275/301`, common valid `269`.
  - Adjacent RT mean/p95/max: `0.430533 / 1.137126 / 1.905510 mm`, `0.115976 / 0.795008 / 1.350983 deg`.
  - No adjacent `2mm / 2deg` threshold hit.
  - Direct RT remained offset-like: mean/p95 `6.032199 / 8.886524 mm`; user already confirmed the r19 mesh for this dataset visually OK, so direct RT offset alone is not treated as a blocker.
  - Pipeline runtime after the cut:
    - `referenceBuilds=315`
    - `coarseCalls=45`
    - `fineCalls=376`
    - `totalSec=9.803`
    - `motionPriorSec=1.323`
    - `referenceSec=1.125`
    - `coarseSec=0.570`
    - `fineSec=4.299`
    - `mapUpdateSec=0.909`
    - `motionPriorNotifySec=1.123`
  - Retry diagnostics after the cut:
    - CSV rows `376`, unique frames `301`, extra attempts `75`.
    - `particleRetryAttempted=71`.
    - `particleRetryAccepted=0`.
    - `primaryAcceptedButParticleRetried=3`.
- Conclusion:
  - This cut should be kept. It removes a default speculative accepted-result comparison from the Tracking core and keeps the behavior recoverable through an explicit config switch.
  - It reaches the initial `<=1.5x` target on the r19/r20 alternate row under the corrected pure-Tracking metric.
  - It does not reach the preferred `<=0.8x` ambition on this row; the remaining dominant cost is still fine alignment, with reference build, map update, and motion-prior notification as secondary buckets.
  - Do not reclassify mesh extraction as Tracking cost. Mesh extraction remains a separate output-layer optimization topic.
- Next structural direction:
  - Inspect why `particleRetryAccepted=0` on r20 despite `71` attempts. If this pattern holds on another row, the next cut is not threshold tuning; it is to make recoverable particle-prior retry conditional on a real historical acceptance rate / failure class or replace it with a cheaper explicit recovery candidate.
  - Continue reducing `fineCalls > frames` and duplicate attempts by classifying recovery attempt topology, not by changing validator thresholds.
  - Keep the Phase 2m arbiter idea available for rows where visual quality is accepted, but do not broaden accepted coarse probes again.

Rejected/experimental follow-up: retained motion-prior notify and recovery-block retry budget.

- Retained motion-prior notify:
  - Motivation was valid: r20 still spent `motionPriorNotifySec=1.123s`, mostly duplicate retained-frame work after the pipeline had already retained the accepted frame.
  - A retained-frame notify API was added behind `trackingV3.pipeline.reuseRetainedFrameForMotionPriorNotify`, default `false`.
  - r22/r25 proved the local cost reduction: `motionPriorNotifySec` dropped to about `0.17s..0.19s`.
  - Correction after user visual-QA reminder: r22/r25 should not be rejected solely because strict adjacent RT exceeded the old `2mm` diagnostic line. In this phase, mesh visual acceptance is the primary quality gate; adjacent RT is a diagnostic signal for where to inspect, not a hard veto when the mesh is visually accepted.
  - Current status is therefore "speed benefit proven, visual acceptance missing for the exact r22/r25 mesh outputs", not "quality failed".
  - Future work may revisit and potentially promote it after rerunning with mesh export enabled and giving the V3/legacy PLY paths for user visual confirmation. State-chain equality remains useful evidence, but runtime wins plus accepted mesh quality are the decisive replacement signal.
- r29 mesh-enabled confirmation:
  - Output root: `dist\tracking-v3-retained-notify-meshcheck-bareEquip04-000-300-r29`.
  - V3 mesh: `D:\code\slam-refactor\dist\tracking-v3-retained-notify-meshcheck-bareEquip04-000-300-r29\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`.
  - Legacy mesh: `D:\code\slam-refactor\dist\tracking-v3-retained-notify-meshcheck-bareEquip04-000-300-r29\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`.
  - User visually confirmed the V3 mesh has no issue.
  - r29 V3 valid `290/301`, legacy valid `274/301`; source-neutral Tracking ratio `1.130x`.
  - r29 still has adjacent RT diagnostic excursions, but they are not treated as a hard reject after visual acceptance.
  - Decision: promote retained motion-prior notify to the default path. Keep the JSON option so future runs can disable it for A/B verification if needed.
- Recovery-block particle retry budget:
  - Tested as a way to prevent repeated particle-prior retries inside the same recovery block.
  - It did not produce a clean result: some runs showed small speed changes, but r27 increased fine calls to `437` and worsened adjacent RT.
  - The recovery-block budget option/state was removed from the active code path.
- Operational caveat:
  - r26-r28 were run with an unrelated `slam-framework` `SlamSample.exe` active and CPU load around `52%..66%`.
  - Do not use those rows as final performance acceptance.
- Current accepted implementation boundary:
  - Keep the accepted-low-observable particle confirmation cut from Phase 4c.
  - Keep retained notify enabled by default after r29 visual acceptance; keep the config switch for explicit A/B disabling.
  - Do not promote recovery-block budget.
  - Next iteration should analyze duplicate fine-attempt topology and recovery branches using logs/CSV, not thresholds.

## New Conversation Prompt

```text
继续处理 D:\code\slam-refactor 的 Tracking V3 效率到 1.5x 工作。先读 D:\code\slam-refactor\AGENTS.md，然后读 docs/planning/2026-06-21-tracking-v3-efficiency-to-1p5-plan.md，并按计划执行。使用本项目已有的 slam-refactor-rt-arbitration-analysis 工作流。只看本仓库和内置 SlamSample，不看下游项目；不要 commit；保留 dirty worktree；不要调参试错；不要把 PointImage/RangeImage 放回 V3 core。当前 12 组贴近 legacy：宽松 12/12，严格 4/12；稳定性先不追，目标是结构性降耗到约 1.5x legacy。
```
