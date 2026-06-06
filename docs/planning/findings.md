# Tracking V3 Active Findings

> Lightweight active findings. Detailed pre-Stage-150 history is archived under
> `docs/planning/archive/2026-05-27-tracking-v3-stage149/` and older material under
> `docs/planning/archive/2026-05-19-tracking-v3/`.

## Current Baseline

- Phase 1 completed at Stage 127.
- Phase 2 closed at Stage 143 as a baseline freeze, not final tracking parity.
- Active baseline policy remains `trackingV3.fallbackPolicy=legacyRaycastParticleReferenceRescue`.
- The fixed comparison directories remain:
  - V3: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
  - legacy: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`
- `legacy_compare` should not be refreshed unless the data segment, legacy code, runtime config, or comparison contract changes.

## Carry-Forward Evidence

- Phase 2 `0..800 step=2` closure evidence: legacy `355/401` world poses, V3 baseline `328/401`, `313` common poses, direct world-RT average `9.112mm / 7.018deg`.
- Persistent regression windows: frame `111`, pair `256 -> 257`, V3 missing spans around `276..320` and `322..329`, and cross-hole jump around `275 -> 321`.
- Fusion admission was not the immediate bottleneck in the Phase 2 baseline: accepted frames were fusion eligible/integrated.
- Remaining issue is pose/reference arbitration and accumulated drift under bad anchors.

## Phase 3 Candidate Results

- Stage 144: diagnostic `LkMotionPrior` is behind `MotionPriorEstimator`; default remains off (`enableDiagnosticLkCandidate=false`, `adoptDiagnosticLkCandidate=false`).
- Stage 145: PCL/GICP is constrained to grounded selected references by default (`pclGicpRequireGroundedReference=true`); blind point-map GICP remains disallowed.
- Stage 147: pre-ReLOC validator reason, frame quality, and last-accepted context are exported for diagnosis.
- Stage 148: stale accepted-pose restart guards prevent known wrong tail islands after long holes. This is a correctness guard, not recovery.
- Stage 149: bounded guide-frame stale restart is implemented and contract-tested as diagnostic infrastructure, but real-data smokes did not recover the long hole safely. It remains default-off (`allowGuideFrameStaleRestartRecovery=false`).

## Current Working Hypothesis

The next failure mode is not simply over-tight guide/reference risk gates. After long holes, V3 can still produce stationary or stale-pose commits where the final step from the stale accepted pose is near zero while the same-frame world RT is far from legacy. Stage 150 should diagnose this recovery-arbitration gap without relaxing Stage 148 guards, changing ReLOC internals, or re-enabling blind point-map GICP.

## 2026-06-05 Global Optimization Porting Survey

- Local context: the 2026-05 Tracking V3 overview explicitly says first-stage tracking may only record optimization events, but `OptimizationScheduler` must exist because later continuous / batch optimization backends must not pollute the tracking main path.
- Current code context: `SlamInterface::GlobalOptimization()` still returns success with a Tracking V3 noop log (`trackingOnly=true`), while legacy mode delegates to `_fusionMgr->global_optimization()`. This confirms global optimization is not yet implemented for V3.
- Screenshot context: the referenced image points to Guofeng Zhang / ZJUCVG work including ENFT, SegmentBA, and EIBA. Direct code portability differs sharply: EIBA is Apache-2.0 and worth prototyping; SegmentBA is GPL-3.0; ENFT is non-commercial and feature-tracking-only.
- Mature-system conclusion: do not transplant ORB-SLAM3, VINS-Fusion, SegmentBA, or ENFT as source code into the product DLL. Their frontend/data model is camera-feature / visual-inertial / SfM oriented, and several have GPL or non-commercial restrictions.
- Recommended first backend: build a V3 `OptimizationBackend` around a pose graph, preferably GTSAM first, g2o second, Ceres as self-owned fallback. Variables should be fusion-eligible/keyframe `Pose3`; factors should come from V3/legacy pairwise RT, residual, overlap, correspondence count, frame quality, and grounded-reference confirmation.
- Recommended phasing: first export optimization request/result and compare optimized pose CSV against the fixed legacy world-pose CSV; only after RT improvement should the result trigger batch TSDF re-fusion.
- Detailed artifact: `docs/planning/2026-06-05-global-optimization-portability-survey.md`.

## 2026-06-05 Stage 156 Matrix Chase Findings

- First-pass `201..500` evidence exists under `dist\tracking-v3-chase-201-500-first-pass`; it includes CSVs, summaries, and RT plots for `bareEquip01_upper`, `bareEquip02_lower`, `bareEquip03_upper`, and `bareEquip04_upper`.
- Priority order for the first fix remains: `bareEquip04_upper 201..500`, then `bareEquip02_lower 201..500`, then `bareEquip03_upper 201..500`, then `bareEquip01_upper 201..500`. The remaining `0..300` and `301..600` pairs are the full-matrix regression set, not the first debugging target.
- `bareEquip04_upper 201..500` has two separable symptoms:
  - Early adjacent split around `sourceIndex=217/218`: first adjacent hit `16->17`, max adjacent relative at `17->18`.
  - Main coverage failure: V3 valid poses stop after `frameId=164/sourceIndex=364`; V3 misses `165..300`, while legacy tracks most of that tail.
- Around `bareEquip04_upper frameId=164..170`, legacy behavior is not ReLOC rescue. Legacy frame `164` fails with `initSource=particle`, `ret7_no_correspondence`, and `RELOC_DIAG passFailGate=false`, but frames `165..170` all succeed with `initSource=particle`, `reloc=false`, normal ICP residual about `0.018..0.024`, and correspondence counts about `11k..23k`.
- V3 behavior at the same tail start:
  - Last accepted pose stays at frame `164`.
  - Frame `165` uses a guide/projective reference but rejects with pre-ReLOC `HighResidual`; the legacy-projective candidate has low overlap/corr and a `9.5mm` step from last accepted.
  - Frames `166..170` repeatedly attempt particle retry and TSDF/GICP candidates, but final particle retry has very low corr (`~460..688`) and residual `~0.26..0.41`; validator rejects and the hole becomes self-reinforcing.
  - Legacy projective candidate diagnostics often show higher corr (`3k..8k`) than the final particle/GICP attempt but large or unstable step from the stale last accepted pose; this needs code inspection before changing gates.
- Working hypothesis for `04_upper` tail: V3 is not missing ReLOC; it is failing to reproduce the legacy particle rough-registration plus normal ICP recovery path after a single bad/low-point frame. The likely fault is in V3 recovery candidate selection/reference grounding or in how legacy particle initialization is exposed to V3 fine alignment, not in TSDF mesh output or bbox quality.
- Rejected experiment: globally enabling `trackingV3.fineAligner.enableLegacyParticleReferenceInitialization=true` worsened `bareEquip04_upper 201..500` from `160/300` to `94/300` valid poses and shifted the last accepted anchor back to frame `100`; this is not a safe default recovery path.
- Diagnostic experiment: adding `trackingV3.poseValidator.minFrameValidPointCount=20000` proves weak low-point frames can become bad anchors. On `bareEquip04_upper 201..500`, frame `164` (`15759` valid points) is rejected instead of accepted, frame `165` recovers from frame `163`, and V3 valid poses improve to `291/300` with the long `165..300` missing block removed. This is evidence for the root cause, not an approved default config change.
- Regression guard: on `bareEquip02_lower 201..500`, the same low-point gate keeps V3 near baseline (`277/300` vs prior `278/300`) and slightly improves direct/adjacent metrics, but the `282->283/sourceIndex=483` adjacent outlier remains.
- Remaining `04_upper` precision issue after the low-point gate: the long tail is recovered, but `frame 179/sourceIndex 379` can still branch badly after a missing `178`. In the final default rerun, a strong projective candidate (`~0.018mm` residual, `~13k` corr) lost arbitration to a low-corr PCL/GICP-style candidate because its local step was near the current projective step gate; the resulting accepted step was `6.82mm`.
- Rejected follow-up experiment: increasing `legacyProjectiveMaxStepFromLastAcceptedTranslationMm` from `1.5mm` to `2.0mm` did not solve the `04_upper` tail precision issue; relative max worsened to about `9.21mm / 7.11deg`. Keep the gate unchanged and diagnose candidate arbitration more narrowly.
- Current direction: stop promoting one-off gates and fallback toggles. Stage 156 should inventory and slim the arbitration surface before another default behavior change.
- Stage 156 arbitration inventory found that default V3 can currently commit poses through too many winners: reference-level guide/TSDF/point-map selection, motion-prior LK/particle/constant-velocity/centroid fallbacks, fine-aligner legacy-projective versus PCL/GICP recovery arbitration, and pipeline-level forced particle retry. The first cut should remove default winners rather than add more thresholds.
- Highest-risk default winners to slim before the next matrix: PCL/GICP adoption paths, implicit pipeline forced particle-prior retry, TSDF rescue from `legacyRaycastParticleReferenceRescue`, and low-confidence constant-velocity/centroid motion-prior fallbacks. Legacy particle reference initialization is classified as remove/do-not-promote because the direct experiment was harmful.
- Over-broad slimming failed: disabling TSDF rescue and pipeline forced particle retry together with PCL/GICP adoption caused severe coverage and direct-RT regressions on both `bareEquip02_lower 201..500` and `bareEquip04_upper 201..500`. Do not batch-cut these recovery owners again without isolating them.
- Narrow PCL/GICP adoption cut is useful and should remain default-off: `bareEquip02_lower 201..500` preserved `278/300` V3 valid poses and improved direct mean to `2.881mm / 1.884deg`; `bareEquip04_upper 201..500` no longer has the original `165..300` tail loss, though it still has a `165..190` missing block and direct drift after restart.
- Remaining `bareEquip04_upper 201..500` focus after the cut: V3 accepts through frame `164`, misses `165..190`, then restarts at `191` with a `7.45mm` step and direct threshold hit. This points to recovery-anchor / reference-promotion semantics after weak accepted frames, not to re-enabling hidden PCL/GICP winners.
- Reference anchor split validates the structural hypothesis: after accepted-pose and reference-anchor ownership were separated, `bareEquip04_upper 201..500` improved to V3 `299/300` and direct mean `0.512mm / 0.515deg`; `bareEquip02_lower 201..500` improved to V3 `295/300` and direct mean `1.042mm / 0.988deg`. The fix works by preventing non-fusion-integrated accepted frames from becoming the next guide/reference anchor.
- Remaining `201..500` anchor-split validation:
  - `bareEquip01_upper 201..500`: V3 `300/300`, legacy `264/300`, common `264`; direct mean `4.679mm / 3.172deg`, direct p95 `6.657mm / 4.025deg`; adjacent relative mean `0.192mm / 0.084deg`, p95 `0.476mm / 0.395deg`, max `0.991mm / 1.034deg`; no adjacent relative threshold hit. This is now an accumulated/systematic offset case, not an immediate adjacent split.
  - `bareEquip03_upper 201..500`: V3 `297/300`, legacy `283/300`, common `281`; direct mean `7.070mm / 4.148deg`, direct p95 `14.583mm / 8.043deg`; adjacent relative mean `0.415mm / 0.205deg`, p95 `1.447mm / 1.065deg`, max `3.687mm / 2.697deg`; first adjacent hit `64->65/sourceIndex=265` at `3.120mm / 2.056deg`. This is the highest-priority remaining `201..500` accuracy issue.
- Current `201..500` priority after anchor split: `bareEquip03_upper` first because it still has adjacent branch-split evidence and large direct drift; `bareEquip01_upper` second because adjacent relative is clean but direct RT remains high; `bareEquip04_upper` third for small residual adjacent outliers; `bareEquip02_lower` fourth because it is largely below direct thresholds with only a small rotation-only adjacent exceedance.
- Completed the 12-pair anchor-split catch-up table in `docs/planning/2026-06-05-tracking-v3-12-pair-catchup-table.md`. The new adjacent-relative priority is `bareEquip04_upper 301_600`, `bareEquip03_upper 301_600`, then `bareEquip01_upper 301_600`; `bareEquip03_upper 201_500` remains the strongest `201..500` control.
- `bareEquip04_upper 301_600` top tail outliers show V3 accepting large TSDF/projective steps after guide risk rejection, while legacy succeeds with particle initialization plus normal ICP and no ReLOC at the same frames. Examples: frame `276/sourceIndex=576` legacy residual `0.008984`, corr `48582`, step `1.518mm`; V3 step `9.060727mm`, residual `0.224621`, corr `13427`. Frame `284/sourceIndex=584` legacy residual `0.011407`, corr `47453`, step `0.685mm`; V3 step `8.822971mm`, residual `0.169483`, corr `19753`.
- `bareEquip03_upper 301_600` has the same broad pattern around `175..178`: legacy uses particle-initialized normal ICP without ReLOC, while V3 guide references are risk-rejected and TSDF/projective paths can still commit large adjacent steps.
- Rejected experiment: making `legacyProjectiveMaxStepFromLastAccepted*` a hard projective rejection gate regressed `bareEquip03_upper 301_600` badly (`208` common frames, direct mean `28.044mm / 23.864deg`). Do not promote that hard gate.
- Rejected experiment: enabling `enableLegacyIcpReferenceAlignment=true` improved some `04_upper` direct p95 numbers but worsened adjacent max and degraded `03_upper` direct metrics. Do not promote global legacy ICP reference adoption.
- Rejected experiment: removing TSDF raycast rescue from `LegacyRaycastParticleReferenceRescue` regressed both `03/04_upper 301_600` direct metrics. TSDF rescue is still needed, even though it participates in the outlier path.
- Current root-cause direction: the next fix should clarify TSDF/guide/projective reference ownership after guide risk rejection. Simple global removal or hard gating of an existing owner is too broad.
- Committed-history world-pose export is now the correct RT comparison source; `TrackingV3PoseDiagnostics.csv` still has one row per fine-align attempt and must not be treated as final committed pose history.
- Continuity-aware candidate arbitration is useful only as a near-tie breaker. Multiplying fit score by step continuity over-pruned recovery (`bareEquip04_upper 301_600` dropped to V3 `211/300` and missed `217..300`), while a fit-dominance/tie-break rule preserves recovery jumps that have clearly better geometric support.
- Grounded-confirmed quarantine is the current best structural recovery result for `bareEquip04_upper 301_600`:
  - Output root: `dist\tracking-v3-grounded-quarantine-301-600-04`.
  - V3 valid `289/300`, legacy valid `250/300`, common `247`.
  - Direct mean/p95/max `0.805/1.490/6.353mm` and `0.627/1.322/5.039deg`.
  - Adjacent relative mean/p95/max `0.369/0.945/5.501mm` and `0.297/1.014/4.744deg`.
  - V3 missing is down to `172,209,211,213..214,220,235,250,256,258,263`.
- The same run proves the next bottleneck: tracking continuity recovers, but map/reference ownership does not. Runtime summary has `historySize=289` but `mapFrames=209`; `TrackingV3OctreeTsdfFusionMesh.ply` still has only `179` TSDF frames. Do not call this full fusion parity.
- Rejected follow-up experiment: immediate second-frame graduation from quarantine restored map integration (`mapFrames=292`) but worsened V3 trajectory against both legacy and the grounded-quarantine V3 path. Do not graduate a recovery chain purely because the next frame is consecutive and accepted.
- Current architectural direction: keep a separate tracking-continuity state and reference/fusion anchor. The missing piece is a provisional map/reference graduation mechanism that requires grounded confirmation; do not solve it by weakening a single validator/reference threshold.
- Rejected provisional-reference attempt:
  `dist\tracking-v3-provisional-reference-301-600-04`. Letting quarantined
  frames update the global point-map reference path polluted the ungrounded
  fallback path without improving TSDF coverage (`179` frames) and worsened
  `bareEquip04_upper 301_600` RT. Provisional recovery frames must not be added
  to the global point-map owner by default.
- Current local-anchor provisional result:
  `dist\tracking-v3-provisional-local-anchor-301-600-04`. Reference-only
  provisional frames now enter only projective history, and map-projective risk
  checks compare against the latest projective-history pose rather than the
  stale reference anchor. On `bareEquip04_upper 301_600`, this keeps V3
  `289/300` valid and removes the direct threshold hit: direct max drops to
  `2.717mm / 1.949deg`, adjacent max to `2.679mm / 2.343deg`.
- The same local-anchor change does not solve `bareEquip03_upper 301_600`:
  direct max remains `6.440mm / 9.962deg` and the true adjacent outlier remains
  at `177->178/sourceIndex=478` (`7.513mm / 8.179deg`). Use this pair as a
  control before declaring a general accuracy fix.
- New structural bottleneck: provisional projective history can become all
  provisional (`lastMapProjectiveFusionEligibleFrames=0`) after a long recovery
  chain, so map-projective cannot become a grounded reference even when the
  local step is sane. The next design should explicitly model graduation from
  provisional chain to grounded reference/fusion ownership.

## 2026-05-29 Review Fixes

- Validator stale-anchor diagnostics now preserve ungrounded-reference classification when both the raw point-map / ungrounded stale guard and the generic stale accepted-pose guard are enabled. This keeps default `algPara.json` failures attributable to `ReferenceInsufficient` instead of collapsing them into generic `LargeJump`.
- Guide-frame stale restart run summaries now distinguish risk-gate bypass from actual adoption: `guideStaleRestartBypass` counts bounded long-hole guide gate pass-through, while `guideStaleRestartRecovery` counts only guide references that are finally adopted into alignment.

## 2026-05-29 Compatibility Note

- For temporary downstream training replacement, `SlamInterface` now exports the latest old-chain compatibility methods needed by `dentalscanserviceinterface`. Tracking lifecycle and existing V3 logic remain unchanged; delete/selective/incremental-fusion compatibility methods are intentionally minimal no-op or empty-result shims.

## 2026-05-29 Downstream Realtime Replacement Findings

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260529-174211.log` used the legacy backend: `LEGACY_FRAME_POSE=1072`, `TRACKING_V3_INTERFACE_FRAME=0`, and stop logged `SlamInterface---> Stop.`.
- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260529-165427.log` used V3 but did not produce product-ready mesh output: processed `281`, accepted `111`, rejected `170`, and `TRACKING_V3_INTERFACE_OUTPUT kind=fusionData ... faces=0`.
- The requested calibration file `D:\code\dentalscanserviceinterface\build\Release\res\scan\config\calibParams.yml` reports `P_L.fx≈3107`, while the downstream runtime log shows effective SLAM intrinsics `fx≈3202.827`, `cx≈-52.061`, `cy≈221.489`. Verification must compare against the effective `SetCameraMatrix` log, not only the YAML content.
- First replacement slice should make V3 emit TSDF/marching-cube mesh through `MCChunkColorMeshCallBack` and `GetFusionData(..., isMesh=true, ...)`; raw point-map output is diagnostic only for the downstream realtime surface path.

## 2026-05-30 Downstream Realtime Mesh Findings

- The first no-mesh root cause was V3 TSDF fusion admission, not the downstream callback itself: default `fusionEligibility.minValidPointCount=50000` blocked integration for the early accepted frames; downstream `algPara.json` now uses `trackingV3.fusionEligibility.minValidPointCount=10000`.
- Local `SlamSample` evidence after the fix: `TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot` appeared at accepted frames with `faces>0`, and final `GetFusionData(..., isMesh=true)` returned `TRACKING_V3_INTERFACE_OUTPUT kind=mesh ... faces=47685` on the `0..80` Upper smoke.
- Downstream UI evidence after replacing the Release DLL: `developer_auto_scan.flag` produced realtime V3 mesh callbacks and `RenderMCChunkColorMeshVertex` calls; this confirms the first issue, realtime marching-cube mesh display, is connected through the downstream UI path.
- Downstream lifecycle differs from `SlamSample`: it calls `Pause()` at `StopScanner`, then later calls `Finish()` during `SetScanType`. V3 must accept `Finish()` from `Paused`; otherwise downstream reports a false finish timeout.
- Downstream also expects `SaveTsdfVolume/LoadTsdfVolume` across jaw switches and startup reload. V3 currently implements this as a mesh-cache compatibility layer, not a full legacy TSDF volume serializer. This is sufficient for `TryLoadAndRenderTsdf -> GetFusionData(true) -> RenderWholeJaw`, but it is not yet a true resume-from-volume implementation.
