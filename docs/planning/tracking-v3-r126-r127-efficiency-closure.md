# Tracking V3 R126/R127 Efficiency Closure

Date: 2026-07-12

## Comparable Timing Conclusion

Use the feed-neutral/source-neutral benchmark fields only:

- V3: `harnessRuntimeRunSourceNeutralSec`
- Legacy: `harnessRuntimeRunNoFeedSleepSec`

The full current-code 12-row matrix is under the hard target and also clears the preferred aggregate target:

- Evidence root: `dist/tracking-v3-r126-current-idle-matrix12`
- Rows below `1.5x` legacy: `12/12`
- Rows below `0.8x` legacy: `10/12`
- Sum V3 source-neutral: `51.926s`
- Sum legacy no-feed: `76.583s`
- Aggregate ratio: `0.678x`

Therefore the current Tracking V3 timing target is achieved on the matrix timing gate. The earlier `1.5x` result was not just feed-sleep illusion after the harness-neutral timing fix; R126 excludes legacy feed sleep and V3 source wait/input pacing effects.

## Slow Rows

Worst current row:

- `bareEquip04_upper 000_300`: V3 `6.516s`, legacy `5.955s`, ratio `1.094x`.

Other near-slow row:

- `bareEquip02_lower 000_300`: V3 `6.183s`, legacy `6.523s`, ratio `0.948x`.

These rows are still below the hard `1.5x` gate. The aggregate matrix is already faster than legacy.

## Current Bottlenecks

R126 aggregate V3 buckets:

- `fineSec=14.800s`
- `motionPriorSec=11.153s`
- `referenceSec=9.539s`
- `coarseSec=4.899s`
- `mapUpdateSec=3.955s`
- `retainSnapshotSec=3.584s`

Fine sub-buckets:

- `alignOrderedReferenceIcpSec=11.109s`
- `alignOrderedReferenceIcpCollectSec=6.276s`
- `alignLegacyIcpSec=3.570s`

The old dominant buckets, map/fusion and TSDF raycast, are no longer the current bottleneck in this benchmark configuration. Current remaining cost is concentrated in fine alignment plus motion-prior/recovery topology, especially recovery/particle-prior windows on the slow rows.

## Rejected Directions

Do not continue the following as standalone speed work:

- Ordered-reference early exit or candidate-pixel removal.
- Exact legacy ICP result cache.
- Source-normal arithmetic micro-optimization.
- Cross-attempt ordered-reference pixel cache.
- More threshold/budget tuning around strict adjacent RT.

R117/R118/R120/R122/R123/R124 already showed these have no structural win or cause branch/topology rebound.

## Mesh Review Paths

R127 exported V3 meshes for the rows most worth visual review:

- `D:\code\slam-refactor\dist\tracking-v3-r127-quality-meshcheck-from-r126\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- `D:\code\slam-refactor\dist\tracking-v3-r127-quality-meshcheck-from-r126\bareEquip02_lower\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- `D:\code\slam-refactor\dist\tracking-v3-r127-quality-meshcheck-from-r126\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`

Available legacy comparison meshes:

- `D:\code\slam-refactor\dist\tracking-v3-r127-quality-meshcheck-from-r126\bareEquip01_upper\000_300\legacy\FinalFusionFront.ply`
- `D:\code\slam-refactor\dist\tracking-v3-r127-quality-meshcheck-from-r126\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`

`bareEquip02_lower 000_300` legacy mesh did not export in the R127 rerun. The legacy rerun exited with `returnCode=3221225477`; its earlier timing/pose summary exists, but `meshExists=false` in the final `run_summary.json`. Use V3 mesh-only review for this row unless a separate legacy visual artifact is required.

## Visual Regression: bareEquip01 Upper 000_300

User visual review found that the R127 V3 mesh for `bareEquip01_upper 000_300` is visibly incomplete compared with legacy:

- V3: `D:\code\slam-refactor\dist\tracking-v3-r127-quality-meshcheck-from-r126\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy: `D:\code\slam-refactor\dist\tracking-v3-r127-quality-meshcheck-from-r126\bareEquip01_upper\000_300\legacy\FinalFusionFront.ply`

This row must be treated as a real V3 visual-quality failure even though the R126/R127 timing target is achieved.

Frame-level evidence:

- V3 world-pose coverage is `215/301`; legacy is `274/301`.
- V3 has a continuous missing tail at `sourceIndex=217..300`.
- V3's last accepted source index is `216`; legacy continues tracking to `sourceIndex=300`.
- The V3 log reports `TRACKING_V3_WORLD_POSE_MISSING frameIds=6-7;218-301 sourceIndices=5-6;217-300`.
- Starting at `frameId=218 / sourceIndex=217`, V3 attempts primary, legacy-ICP rescue, particle-prior retry, and prior-hypothesis branches, but all end as `TrackingRiskReason::RelocFailed`.

Root cause:

- The immediate rejection reason is not mesh extraction and not a strict-RT-only issue.
- Ordered-reference ICP falls into failure code `5`, meaning too few correspondences after projection.
- Legacy-ICP rescue also fails in this window.
- Particle-prior/coarse produces candidates, but fine alignment cannot turn them into an accepted tracking pose.
- ReLOC is invoked but fails at input stage: `stage=input status=-2 reason=legacy feature ReLOC requires a current frame and surface map`.
- In code, `LegacyFeatureReLOCAdapter::tryRecover()` returns `ReLOCFailureStage::Input` when `request.frame == nullptr || request.surfaceMap == nullptr`.
- The current SlamSample/Tracking V3 path passes `surfaceMap=nullptr` to the ReLOC request, so V3 does not actually have a usable mesh-capable recovery map when it needs ReLOC.

Why legacy continues:

- Legacy keeps using particle rough initialization plus normal ICP.
- Around `sourceIndex=217..235`, legacy still has many successful `ICP_METRIC` rows with `initSource=particle`, residual near `0.01..0.04`, and correspondence counts from roughly `15k` to `60k`.
- Legacy can tolerate isolated failed frames and reattach on later frames; V3 instead anchors on the last accepted V3 frame and enters a long lost tail once recovery cannot produce a valid ReLOC input.

Design implication:

- This is a recovery-map ownership gap, not a timing-gate failure.
- Do not solve it by tuning thresholds or by treating adjacent RT as the hard acceptance gate.
- Do not put `PointImage` / `RangeImage` back into V3 core.
- Do not pull final mesh extraction into the tracking hot path as a ReLOC input workaround; earlier experiments showed this is unsafe and can crash or distort timing.

Implementation direction:

1. Add an explicit V3 recovery-map boundary that can provide a mesh-capable map/reference to ReLOC without depending on final output mesh extraction.
2. Keep this recovery map separate from the final fusion/export mesh lifecycle.
3. Feed the ReLOC adapter through a narrow interface that exposes only the recovery mesh/reference it needs.
4. Preserve CPU fallback and existing public API semantics.
5. Verify first on `bareEquip01_upper 000_300` with mesh export enabled, then rerun the 12-row timing matrix with mesh export disabled.
6. Use visual mesh review as the quality gate for rows with strict RT excursions.

## Next Optimization Direction

If speed work continues despite the target being achieved, the next real structural line is not map/fusion or CUDA conversion. It is attempt topology:

1. Separate normal contiguous tracking from recovery attempt expansion.
2. Reduce duplicate fine rows and particle-prior work only where logs show long recovery tails.
3. Keep visual mesh acceptance as the gate; strict adjacent RT remains diagnostic.
4. Do not add hidden dataset-specific validators or threshold tuning.

Because R126 already achieves `0.678x` aggregate, the next changes should be optional cleanup/robustness work, not required target work.

## Legacy Recovery Essence Not Yet Learned

The user's latest hypothesis is correct at the structural level: V3 has a ReLOC adapter and trigger surface, but it has not learned the legacy recovery essence. The important distinction is that the `bareEquip01_upper 000_300` legacy run did not primarily continue because feature ReLOC repeatedly succeeded. It continued because the legacy tracking loop keeps a recovery-capable map/state boundary alive and can reattach after isolated ICP failures through particle rough initialization plus normal fine ICP.

Evidence from the R127 visual-regression row:

- V3 loses the tail after `sourceIndex=216`: `TRACKING_V3_WORLD_POSE_MISSING frameIds=6-7;218-301 sourceIndices=5-6;217-300`.
- V3 invokes ReLOC from `frameId=218` onward, but every attempt fails before the algorithm body: `stage=input status=-2 reason=legacy feature ReLOC requires a current frame and surface map`.
- All ReLOC diagnostics report `mapV=0 mapF=0 frameV=0 frameF=0 candidates=0`, proving this is not a candidate-quality failure yet; the recovery input boundary is missing.
- Legacy has isolated failed ICP rows, for example `frameId=212`, `220`, and `227`, but `RELOC_DIAG` shows `passFailGate=false` for the first isolated failures because `_icpFailTime` has not exceeded `ReLOC_threshold`.
- Legacy then succeeds on later frames with `initSource=particle`, `reloc=false`, residuals around `0.008..0.044`, and correspondence counts often in the `15k..62k` range.

The code-level mechanism behind this difference:

- Legacy normal tracking always runs particle rough initialization before fine ICP on non-first frames (`TeethSLAM::track_and_fusion_thread_function`, normal path around `partical_track_teeth(referFrame, *pCurrentFrameCloud, _icpIniPosition, frameId)`).
- Legacy increments `_icpFailTime` on a failed fine ICP, but `trackFailedOperator(false)` does not immediately force feature ReLOC unless `isMust`, first-resume, or `_icpFailTime > ReLOC_threshold`.
- A skipped feature ReLOC does not poison the next frame. The next frame can still use the maintained `referFrame`, `_dataForTrack._globalPos`, `_framePre`, `_theLastFrame`, `_projectGuid`, and particle state to attempt ordinary tracking again.
- When feature ReLOC is genuinely entered, legacy calls `feature_align_updata_dataForTrack()`, which performs feature alignment, raycasts a usable refer frame from the existing map, then runs particle rough + fine ICP with `initSource=reloc_particle`.
- V3 currently reaches the recovery branch but passes no usable `surfaceMap` to `LegacyFeatureReLOCAdapter`, so the adapter fails at input and the pipeline converts the recoverable region into a long missing tail.

Revised conclusion:

- The missing legacy essence is not simply "call feature ReLOC more often".
- It is the combination of:
  1. a recovery-capable map/reference state that remains available after failed frames,
  2. particle rough initialization as a normal reattachment mechanism,
  3. tolerance of isolated ICP failures without locking the following frames to a dead recovery state,
  4. feature ReLOC as an escalation path that receives real current-frame and map inputs when sustained failure requires it.

## Recovery-Map Boundary Plan

The next implementation should target recovery ownership, not thresholds:

1. Introduce an explicit V3 `RecoveryReferenceProvider` / recovery-map boundary owned by the tracking session or pipeline, separate from final mesh extraction/export.
2. Feed `LegacyFeatureReLOCAdapter` with a real current frame plus mesh-capable recovery map through that boundary. The adapter may keep legacy `PointImage` / `RangeImage` internally if needed to call frozen legacy APIs, but V3 core must continue using V3 data structures and interfaces.
3. Preserve legacy's two-level recovery semantics:
   - isolated failure: allow next-frame ordinary particle/reference/fine tracking to reattach;
   - sustained failure: escalate to feature ReLOC with real map/current-frame inputs.
4. Keep the final `TrackingV3OctreeTsdfFusionMesh.ply` lifecycle separate. Do not use final mesh extraction as a tracking hot-path workaround.
5. Add diagnostics that distinguish:
   - no recovery map input,
   - recovery map too small,
   - feature candidate generation failed,
   - recovery coarse succeeded but fine failed,
   - ordinary next-frame reattachment succeeded without feature ReLOC.
6. Validate first on `bareEquip01_upper 000_300` with V3 and legacy mesh export enabled, then rerun `bareEquip04_upper 000_300` as a known visually accepted control. Only after the visual tail is fixed should the 12-row feed-neutral timing matrix be rerun.

Implementation guardrails:

- Do not tune ReLOC thresholds to force this one row through.
- Do not classify strict adjacent RT alone as failure if the mesh is visually accepted.
- Do not reintroduce `PointImage` / `RangeImage` into V3 core ownership.
- Do not pull final output mesh extraction into the tracking runtime path.
- Preserve the already-achieved timing gate: R126 aggregate V3 is `0.678x` legacy and `12/12` rows are below `1.5x`.

## R134 Recovery ReLOC Gate Implementation

Date: 2026-07-12

The implemented recovery-map boundary fixed the original `bareEquip01_upper 000_300` visual regression, but R130/R131 exposed a second structural cost: V3 was invoking feature ReLOC on recoverable/missing frames where legacy would normally keep ordinary particle/fine tracking alive and only enter feature alignment after sustained failure.

Evidence from focused R130-R134 logs:

- R130 recovery-map + incremental flush fixed the old `bareEquip01_upper 000_300` long missing tail: V3 `298/301`, missing only `6-7;199`, versus R127's missing tail `218..301`.
- R130 `bareEquip04_upper 000_300` still paid heavy feature ReLOC cost: `relocSec=9.264s`, `extractFinalMeshes=15`, V3 source-neutral `16.166s` vs legacy no-feed `5.829s` (`2.77x`).
- R131 episode-bound feature ReLOC reduced attempts but still over-triggered: `featureRelocAttemptsAllowed=9`, `relocSec=5.990s`, V3 source-neutral `12.926s` vs legacy `5.822s` (`2.22x`).
- R132 isolated-failure deferral reduced cost but caused a quality regression on `bareEquip04`: V3 valid only `273/301`, with a long missing tail `282..301`; this proved pure deferral was too aggressive.
- R133 recovery-anchor gating recovered tail quality but still spent on failed ReLOC: V3 valid `289/301`, `featureRelocAttemptsAllowed=3`, `relocSec=3.526s`, V3 source-neutral `11.654s` vs legacy `6.621s` (`1.76x`).
- R134 switched feature ReLOC to legacy-like sustained-failure gating. On the focused rows, feature ReLOC was deferred and never attempted because ordinary recovery kept reattaching before the threshold: `featureRelocAttemptsAllowed=0`, `featureRelocAttemptsDeferred=3/10`, `relocSec=0.000s`.

R134 focused results:

| Dataset | V3 valid | V3 missing | V3 source-neutral | Legacy no-feed | Ratio | Feature ReLOC | relocSec |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| `bareEquip01_upper 000_300` | `298/301` | `6-7;199` | `4.758s` | `6.791s` | `0.70x` | `0` | `0.000s` |
| `bareEquip04_upper 000_300` | `291/301` | `199;243;246;267;272-273;277;280;295;301` | `6.811s` | `6.448s` | `1.06x` | `0` | `0.000s` |

Conclusion:

- The user's hypothesis was directionally right: the missing legacy essence was not the feature ReLOC algorithm itself, but the legacy recovery trigger semantics around it.
- In these rows, every R130-R133 feature ReLOC attempt failed (`accepted=0`), while ordinary V3 recovery and pending recovery confirmation were sufficient to keep coverage close to or better than the earlier recovery-map versions.
- V3 now mirrors the useful legacy principle: isolated failures are not promoted immediately into expensive feature ReLOC; feature ReLOC is reserved for sustained failure (`legacyIcpFailureRelocThreshold`) and remains switchable with `boundFeatureRelocToLostRecoveryEpisode`.
- The recovery map adapter remains necessary because it fixed the original missing input boundary and preserves a real map path for future sustained ReLOC cases. The adapter does not put `PointImage` / `RangeImage` into V3 core.

Primary R134 evidence:

- V3 mesh: `D:\code\slam-refactor\dist\tracking-v3-r134-sustained-feature-reloc-gate-bareEquip01-04-000-300\bareEquip01_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy mesh: `D:\code\slam-refactor\dist\tracking-v3-r134-sustained-feature-reloc-gate-bareEquip01-04-000-300\bareEquip01_upper\000_300\legacy\FinalFusionFront.ply`
- V3 mesh: `D:\code\slam-refactor\dist\tracking-v3-r134-sustained-feature-reloc-gate-bareEquip01-04-000-300\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy mesh: `D:\code\slam-refactor\dist\tracking-v3-r134-sustained-feature-reloc-gate-bareEquip01-04-000-300\bareEquip04_upper\000_300\legacy\FinalFusionFront.ply`

Next verification before committing:

1. Run the 12-row feed-neutral matrix without mesh export to confirm aggregate timing remains below the already achieved gate.
2. If any row loses a long tail, inspect whether it truly exceeds the sustained failure threshold and only then allow feature ReLOC.
3. Use visual mesh review as the replacement quality gate for strict adjacent-RT excursions; do not reject solely on strict adjacent RT when mesh is visually accepted.

## R135 12-Row Matrix After Sustained Feature-ReLOC Gate

Date: 2026-07-12

R135 reran the full 12-row built-in `SlamSample` matrix without V3 TSDF mesh export, using the same CUDA-resident lightweight reacquisition config for V3 and legacy:

```text
D:\code\slam-refactor\dist\tracking-v3-r135-sustained-feature-reloc-gate-matrix12-no-mesh
```

Timing interpretation uses the feed-neutral fields:

- V3: `runtimeRunSourceNeutralSec`
- Legacy: `runtimeRunNoFeedSleepSec`

This avoids the known `SlamSample` simulated feed-sleep distortion and excludes V3 input wait/source pacing from the Tracking-core ratio.

Aggregate result:

- Rows completed: `12/12`
- Sum V3 source-neutral runtime: `63.554s`
- Sum legacy no-feed runtime: `81.414s`
- Aggregate ratio: `0.781x`
- Rows below `1.5x`: `12/12`
- Rows below `0.8x`: `9/12`

Therefore the hard `1.5x` target remains achieved after the recovery-map and sustained feature-ReLOC gate changes. The preferred `0.8x` ambition is nearly met in aggregate (`0.781x`), but not uniformly row-by-row.

| Dataset / range | V3 valid | Legacy valid | V3 source-neutral | Legacy no-feed | Ratio | Adjacent RT max | First adjacent hit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper 000_300` | `298/301` | `278/301` | `4.482s` | `6.996s` | `0.641x` | `2.441mm / 2.394deg` | `23->24` |
| `bareEquip01_upper 201_500` | `300/300` | `286/300` | `4.122s` | `7.372s` | `0.559x` | `1.802mm / 0.816deg` | `-` |
| `bareEquip01_upper 301_600` | `251/300` | `286/300` | `8.031s` | `7.274s` | `1.104x` | `3.899mm / 4.086deg` | `12->13` |
| `bareEquip02_lower 000_300` | `101/301` | `99/301` | `6.006s` | `6.601s` | `0.910x` | `7.451mm / 3.564deg` | `9->10` |
| `bareEquip02_lower 201_500` | `300/300` | `270/300` | `4.395s` | `6.947s` | `0.633x` | `3.413mm / 2.246deg` | `8->9` |
| `bareEquip02_lower 301_600` | `300/300` | `280/300` | `4.948s` | `6.903s` | `0.717x` | `4.316mm / 4.877deg` | `9->10` |
| `bareEquip03_upper 000_300` | `301/301` | `283/301` | `4.130s` | `6.167s` | `0.670x` | `5.489mm / 2.927deg` | `56->57` |
| `bareEquip03_upper 201_500` | `300/300` | `277/300` | `4.524s` | `6.658s` | `0.679x` | `2.160mm / 1.167deg` | `72->73` |
| `bareEquip03_upper 301_600` | `299/300` | `270/300` | `4.605s` | `6.780s` | `0.679x` | `1.684mm / 0.985deg` | `-` |
| `bareEquip04_upper 000_300` | `273/301` | `274/301` | `9.962s` | `6.708s` | `1.485x` | `2.945mm / 1.622deg` | `152->153` |
| `bareEquip04_upper 201_500` | `300/300` | `264/300` | `4.046s` | `6.478s` | `0.625x` | `5.160mm / 3.561deg` | `283->284` |
| `bareEquip04_upper 301_600` | `299/300` | `246/300` | `4.303s` | `6.530s` | `0.659x` | `3.413mm / 2.262deg` | `97->98` |

Notes:

- The R134 focused row `bareEquip01_upper 000_300` remains fixed from the R127 visual-regression failure pattern: R135 V3 has only `6-7;199` missing, not the old continuous missing tail after `sourceIndex=216`.
- The worst timing row is `bareEquip04_upper 000_300`, at `1.485x`; it passes the hard `1.5x` gate by a narrow margin but remains the row to watch.
- `bareEquip01_upper 301_600` and `bareEquip04_upper 000_300` still show sustained missing-tail patterns in R135:
  - `bareEquip01_upper 301_600`: V3 missing `sourceIndices=552-600`, `relocSec=2.921s`, ratio `1.104x`.
  - `bareEquip04_upper 000_300`: V3 missing `sourceIndices=281-300`, `relocSec=2.770s`, ratio `1.485x`.
- These are not reasons to reject the recovery-map fix or the sustained feature-ReLOC gate. They are the next recovery-topology quality targets if visual review confirms a material mesh deficit.

R135 runtime evidence on feature ReLOC:

- Most rows now have `featureRelocAttemptsAllowed=0` and `relocSec=0.000s`.
- Only sustained lost-tail rows allow feature ReLOC:
  - `bareEquip01_upper 301_600`: `featureRelocAttemptsAllowed=1`, `featureRelocAttemptsSuppressed=19`, `featureRelocAttemptsDeferred=2`, `relocSec=2.921s`.
  - `bareEquip02_lower 000_300`: `featureRelocAttemptsAllowed=1`, `featureRelocAttemptsSuppressed=38`, `featureRelocAttemptsDeferred=2`, `relocSec=0.995s`.
  - `bareEquip04_upper 000_300`: `featureRelocAttemptsAllowed=1`, `featureRelocAttemptsSuppressed=14`, `featureRelocAttemptsDeferred=10`, `relocSec=2.770s`.

Current conclusion:

- The implemented legacy-recovery essence is now correct at the trigger level: isolated failures are deferred; feature ReLOC is reserved for sustained failure.
- The implemented recovery-map boundary is still required because it repairs the original missing ReLOC input path without moving `PointImage` / `RangeImage` into V3 core.
- The remaining quality issue is narrower: when a sustained tail actually reaches the feature-ReLOC escalation, feature ReLOC still often fails to reattach. This is a real recovery algorithm/input-quality problem, not a reason to go back to per-frame feature ReLOC.
- The next work should inspect sustained-tail rows with mesh export enabled and compare visually against legacy before further code changes. If the mesh is visibly short, the next implementation target is feature-ReLOC entry quality and post-ReLOC particle/fine handoff, not threshold trial-and-error.

## R141 On-Demand Native TSDF Reference Retry

Date: 2026-07-13

R135 left two persistent-tail targets:

- `bareEquip01_upper 301_600`: V3 missing `sourceIndices=552-600`.
- `bareEquip04_upper 000_300`: V3 missing `sourceIndices=281-300`.

The root cause was not that feature ReLOC should be triggered more often. The
decisive failure happened earlier in the same-frame TSDF retry path: CUDA-resident
V3 often held a resident ordered TSDF reference, but the CPU native legacy
reference was either partial or unavailable because CPU tracking-map hot updates
were intentionally disabled for speed (`trackingMapUpdateAttempts=0`). In those
cases, legacy ICP diagnostics could fail against a partial fixed reference and
the pipeline did not immediately rebuild a legacy-equivalent native reference
before state drift accumulated into a lost tail.

Relevant legacy behavior reviewed in `src/Core/TeethSlam.cpp`:

- Normal non-first-frame tracking runs particle rough registration against
  `referFrame`, then dense fine ICP (`fine_regist()`).
- Isolated fine-ICP failures increment `_icpFailTime`, but feature ReLOC is only
  entered after sustained failure (`_icpFailTime > ReLOC_threshold`) or forced
  resume. The next frame can still try ordinary particle + dense ICP.
- `referFrame` is a full native `PointImage` reference (`referValid=169600` in
  the target logs), so dense ICP can recover on frames where a partial/non-native
  ordered reference has zero overlap.

Implemented V3 change:

- Added same-frame native TSDF retry detection in `BasicTrackingPipeline`: when
  a recoverable TSDF attempt uses a non-native reference, legacy ICP was
  attempted/diagnosed and failed, and the fixed valid count is missing or smaller
  than the source valid count, rerun TSDF retry with
  `ReferenceRequest::requireNativeLegacyReference=true`.
- Added an on-demand native-map refresh in
  `TrackingReferenceSurfaceMapService`: when native legacy reference is required,
  flush the accepted-frame final-mesh journal into the CPU legacy TSDF before
  acquiring the reference. This preserves the CUDA-resident fast path while
  making the dense-recovery reference available only when needed.
- Added contract coverage proving that a failed non-native TSDF attempt requests
  a native legacy retry in the same frame, accepts the native retry, and does not
  fall through to particle retry for this class of failure.

Clean no-mesh validation:

| Dataset / range | V3 valid | V3 missing | Legacy valid | V3 source-neutral | Legacy no-feed | Ratio | Tail conclusion |
| --- | ---: | --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip01_upper 301_600` | `298/300` | `553-554` | `254/300` | `8.689s` | `9.313s` | `0.933x` | old `552-600` tail fixed |
| `bareEquip04_upper 000_300` | `301/301` | `-` | `273/301` | `9.423s` | `7.986s` | `1.180x` | old `281-300` tail fixed |

Important interpretation notes:

- The timing comparison uses feed-neutral fields only: V3
  `runtimeRunSourceNeutralSec` versus legacy `runtimeRunNoFeedSleepSec`.
- `bareEquip01_upper 301_600` now exposes that legacy itself can miss a long
  middle/tail block in the clean run (`251..287`), while V3 continues after the
  two hard frames `253..254`. Therefore the useful legacy lesson is the native
  dense-reference mechanism, not blind acceptance of every legacy output row.
- `bareEquip04_upper 000_300` still shows a direct world-RT offset versus legacy,
  but adjacent relative drift is much smaller than the direct offset and V3 has
  no missing tail. This should be judged with mesh review rather than strict
  adjacent RT alone.
- On-demand flush has visible cost: focused rows spent several seconds in
  `finalMeshJournalFlushSec` during native-reference acquisition. This is
  acceptable as a recovery-only correctness bridge, but it is now a clear future
  optimization target.

R141 evidence paths:

- Clean timing / RT `bareEquip01_upper 301_600`:
  `D:\code\slam-refactor\dist\tracking-v3-r141-on-demand-native-map-bareEquip01-301-600-clean`
- Clean timing / RT `bareEquip04_upper 000_300`:
  `D:\code\slam-refactor\dist\tracking-v3-r141-on-demand-native-map-targets-clean`
- V3 mesh for visual check `bareEquip01_upper 301_600`:
  `D:\code\slam-refactor\dist\tracking-v3-r141-on-demand-native-map-meshcheck-bareEquip01-301-600-v3\bareEquip01_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- V3 mesh for visual check `bareEquip04_upper 000_300`:
  `D:\code\slam-refactor\dist\tracking-v3-r141-on-demand-native-map-meshcheck-bareEquip04-000-300-v3\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`

User visual review on 2026-07-13:

- `bareEquip01_upper 301_600` V3 mesh: accepted as normal.
- `bareEquip04_upper 000_300` V3 mesh: accepted as normal / no blocking visual issue.

Next work:

1. Ask for visual confirmation only if the R141 meshes appear short or direct
   RT offset remains concerning; do not reject these rows solely because strict
   direct RT differs from legacy.
2. If visual review passes, rerun the full 12-row no-mesh matrix to measure the
   aggregate impact of the on-demand native flush.
3. Optimize the native recovery bridge by reducing full journal flush cost, for
   example with an incremental CPU native reference cache around accepted frames
   needed for dense recovery. Do not re-enable unconditional per-frame CPU
   tracking-map hot updates unless the timing matrix proves it is affordable.

## R142 12-Row Matrix After Visual Acceptance

Date: 2026-07-13

After user visual review accepted both R141 target meshes:

- `bareEquip01_upper 301_600` V3: visually normal.
- `bareEquip04_upper 000_300` V3: visually normal / no blocking visual issue.

R142 reran the full 12-row no-mesh matrix:

```text
D:\code\slam-refactor\dist\tracking-v3-r142-on-demand-native-map-matrix12-no-mesh
```

Machine-load caveat:

- A background `DentalScanSystem.exe` process was detected before the matrix
  started, so this run should be treated as useful full-matrix evidence but not
  as a perfectly idle timing baseline.
- The timing comparison still uses feed-neutral fields: V3
  `runtimeRunSourceNeutralSec` versus legacy `runtimeRunNoFeedSleepSec`.

Aggregate R142 result:

- Rows completed: `12/12`
- Sum V3 source-neutral runtime: `90.482s`
- Sum legacy no-feed runtime: `96.021s`
- Aggregate ratio: `0.942x`
- Rows below `1.5x`: `12/12`
- Rows below `0.8x`: `1/12`

| Dataset / range | V3 valid | Legacy valid | V3 source-neutral | Legacy no-feed | Ratio |
| --- | ---: | ---: | ---: | ---: | ---: |
| `bareEquip01_upper 000_300` | `299/301` | `277/301` | `8.506s` | `8.464s` | `1.005x` |
| `bareEquip01_upper 201_500` | `300/300` | `284/300` | `3.929s` | `9.299s` | `0.423x` |
| `bareEquip01_upper 301_600` | `299/300` | `291/300` | `8.420s` | `7.851s` | `1.072x` |
| `bareEquip02_lower 000_300` | `101/301` | `99/301` | `6.931s` | `7.550s` | `0.918x` |
| `bareEquip02_lower 201_500` | `300/300` | `271/300` | `7.215s` | `7.377s` | `0.978x` |
| `bareEquip02_lower 301_600` | `299/300` | `276/300` | `8.003s` | `7.684s` | `1.042x` |
| `bareEquip03_upper 000_300` | `301/301` | `287/301` | `5.779s` | `6.682s` | `0.865x` |
| `bareEquip03_upper 201_500` | `299/300` | `277/300` | `6.678s` | `7.330s` | `0.911x` |
| `bareEquip03_upper 301_600` | `300/300` | `266/300` | `7.851s` | `9.139s` | `0.859x` |
| `bareEquip04_upper 000_300` | `300/301` | `277/301` | `11.349s` | `9.055s` | `1.253x` |
| `bareEquip04_upper 201_500` | `300/300` | `272/300` | `8.523s` | `8.410s` | `1.013x` |
| `bareEquip04_upper 301_600` | `297/300` | `245/300` | `7.298s` | `7.180s` | `1.016x` |

Quality / recovery conclusion:

- The two R135 persistent-tail targets no longer show the old missing tails:
  `bareEquip01_upper 301_600` is `299/300`, and `bareEquip04_upper 000_300` is
  `300/301`.
- `bareEquip04_upper 000_300` remains the worst timing row but is now safely
  below `1.5x` (`1.253x`) and has user-accepted visual output.
- Most feature ReLOC cost is gone (`relocSec` is effectively zero except a small
  `0.208s` on `bareEquip02_lower 000_300`), so the current regression is not
  from ReLOC loops.

Cost root cause:

- R142 total V3 pipeline time is dominated by reference acquisition:
  `referenceSec=41.172s` of `88.668s` pipeline time.
- The on-demand native bridge accounts for most of that new reference cost:
  `finalMeshJournalFlushSec=30.047s` across the 12 rows.
- Rows with many native flushes are the slowest:
  - `bareEquip04_upper 000_300`: `17` flush attempts, `4.249s` flush time,
    ratio `1.253x`.
  - `bareEquip01_upper 301_600`: `3` flush attempts, `3.543s` flush time,
    ratio `1.072x`.
  - `bareEquip04_upper 201_500`: `2` flush attempts, `3.723s` flush time,
    ratio `1.013x`.

Current conclusion:

- R141/R142 is the correct quality fix: it removes the persistent missing-tail
  failure without returning `PointImage` / `RangeImage` to V3 core and without
  restarting frequent feature ReLOC.
- The hard `1.5x` gate is still satisfied on all rows.
- The earlier near-`0.8x` aggregate is no longer satisfied after the native
  bridge; the next work is structural flush-cost reduction, not more recovery
  threshold tuning.

Next implementation target:

1. Replace full accepted-frame journal flush on each native-reference request
   with an incremental CPU native reference cache that stays dirty/updated by
   accepted-frame ordinal, so retry acquisition does not replay most of the row.
2. Keep the cache recovery-scoped and demand-driven; do not re-enable
   unconditional per-frame CPU tracking-map hot updates unless a clean matrix
   proves it cheaper.
3. Add counters separating "native reference already current" from "journal
   replay required" so future timing can show whether a retry paid real replay
   cost or used a warm cache.
4. Re-run the full 12-row no-mesh matrix on an idle machine after this change,
   with `bareEquip04_upper 000_300` as the primary speed sentinel.

## R143 Dedicated Native Reference Cache

Date: 2026-07-13

Pre-change checkpoint:

- Backup commit before implementation: `64d12b9 feat(tracking-v3): 修复恢复尾丢并记录效率瓶颈`.
- A background `D:\code\slam-framework\dist\bin\Release\SlamSample.exe` was
  active during the focused timing run, so R143 focused timing is useful
  same-machine evidence but not a clean idle baseline.

Implemented change:

- `TrackingReferenceSurfaceMapService` now accepts an optional dedicated
  `nativeReferenceMap` for `requireNativeLegacyReference` retry acquisition.
- `SlamSample` and `SlamInterface` instantiate a separate
  `nativeReferenceRecoveryOctreeMap` and pass it into the service.
- Native retry no longer flushes the accepted-frame journal into the tracking
  map used for final mesh extraction. It replays a demand-driven warm suffix
  into the recovery-native map, then only replays new accepted frames on later
  native retry requests.
- Final mesh extraction semantics are preserved: `extractFinalMesh()` still
  flushes the complete accepted-frame journal into the tracking map when
  `preferTrackingMapForFinalMesh=true`.
- Added counters:
  `nativeReferenceCacheHits`, `nativeReferenceReplayAttempts`,
  `nativeReferenceReplaySuccess`, `nativeReferenceReplaySkipped`,
  `nativeReferenceReplayFrames`, and `nativeReferenceReplaySec`.

Verification:

- `cmake --build dist\build\x64-cuda --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- `git diff --check` passed.
- New contract coverage proves:
  - native retry with a dedicated recovery map replays only the warm suffix
    before first native acquisition;
  - repeated native acquisition with no new accepted frames is a cache hit;
  - a later accepted frame replays only the incremental tail;
  - final mesh extraction still flushes the full journal into the tracking map.

Focused R143 sentinel:

```text
D:\code\slam-refactor\dist\tracking-v3-r143-native-cache-bareEquip04-000-300-no-mesh
```

`bareEquip04_upper 000_300` timing:

| Version | V3 source-neutral | Legacy no-feed | Ratio | V3 valid | Legacy valid |
| --- | ---: | ---: | ---: | ---: | ---: |
| R142 on-demand native bridge | `11.349s` | `9.055s` | `1.253x` | `300/301` | `277/301` |
| R143 dedicated native cache | `7.818s` | `6.726s` | `1.162x` | `301/301` | `275/301` |

Pipeline / service deltas for `bareEquip04_upper 000_300`:

| Metric | R142 | R143 |
| --- | ---: | ---: |
| `pipeline totalSec` | `11.176s` | `7.676s` |
| `referenceSec` | `5.541s` | `2.943s` |
| `finalMeshJournalFlushSec` | `4.249s` | `0.000s` |
| `nativeReferenceReplaySec` | n/a | `1.818s` |
| native replay / flush attempts | `17` full tracking-map flushes | `15` recovery-map replays |
| replayed accepted frames | full cold-prefix path | `171` frames total |

RT / quality note:

- Focused no-mesh RT comparison remains diagnostic rather than a hard visual
  rejection gate.
- R143 direct mean is `5.437mm / 2.777deg`; adjacent relative p95 is
  `1.319mm / 0.276deg`; first adjacent hit is `274->275 @sourceIndex 274`
  with `2.206mm / 0.000deg`.
- The run did not export a V3 mesh because it used `--skip-v3-tsdf-mesh`.
  Previous R141 visual meshes for this target were accepted by the user; rerun
  mesh export only if the next quality gate needs visual review.

Conclusion:

- The intended structural bottleneck was real: removing full tracking-map
  journal flush from native retry cut the sentinel V3 source-neutral runtime by
  about `31%` (`11.349s -> 7.818s`) and reduced `referenceSec` by about `47%`.
- The benefit is smaller than a return to the old R135/R126 `0.8x` aggregate
  state because the quality-preserving native retry still spends `1.818s` in
  recovery-map replay and the same-run legacy row was also faster
  (`9.055s -> 6.726s`) under the current machine state.
- Current R143 focused row satisfies the hard `1.5x` gate (`1.162x`) but does
  not satisfy the preferred `0.8x` target on this sentinel.

Next optimization direction:

1. Re-run the 12-row no-mesh matrix when the machine is idle; do not over-read
   the focused R143 ratio while an external SlamSample is running.
2. If the matrix still misses `0.8x`, the next real bucket is not full journal
   flush anymore. On the sentinel, remaining V3 pipeline time is roughly:
   `referenceSec=2.943s`, `fineSec=2.504s`, `mapUpdateSec=0.783s`,
   `residentReferenceSec=0.755s`, `motionPriorSec=0.515s`.
3. Attack native replay only if logs show replay frames remain high across the
   matrix. The likely structural options are:
   - keep a recovery-native map incrementally warm from accepted frames only
     during active risk windows, rather than cold-starting at native request;
   - or move native recovery reference acquisition toward resident CUDA output
     so retry does not need CPU octree replay.
4. Avoid threshold tuning or RT-only rejection. Mesh/visual review remains the
   quality gate when RT differs but tracking output is visually complete.
