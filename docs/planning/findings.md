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

- Stage 144: diagnostic `LkMotionPrior` is behind `MotionPriorEstimator`; default remains off (`useDiagnosticLkCandidate=false`, `useDiagnosticLkCandidateForPrior=false`).
- Stage 145: PCL/GICP is constrained to grounded selected references by default (`pclGicpRequireGroundedReference=true`); blind point-map GICP remains disallowed.
- Stage 147: pre-ReLOC validator reason, frame quality, and last-accepted context are exported for diagnosis.
- Stage 148: stale accepted-pose restart guards prevent known wrong tail islands after long holes. This is a correctness guard, not recovery.
- Stage 149: bounded guide-frame stale restart is implemented and contract-tested as diagnostic infrastructure, but real-data smokes did not recover the long hole safely. It remains default-off (`allowGuideFrameStaleRestartRecovery=false`).

## Current Working Hypothesis

The next failure mode is not simply over-tight guide/reference risk gates. After long holes, V3 can still produce stationary or stale-pose commits where the final step from the stale accepted pose is near zero while the same-frame world RT is far from legacy. Stage 150 should diagnose this recovery-arbitration gap without relaxing Stage 148 guards, changing ReLOC internals, or re-enabling blind point-map GICP.

## 2026-08-09 Tracking V3 ReLOC Adapter Handoff Facts

- Tracking V3 is the only product-default conclusion for
  `output2608051004_castModel_01`. Legacy is an internal diagnostic control
  whose useful reference is sustained quality-gated retry and the pose-chain
  principle in `src/Core/TeethSlam.cpp:2257-2354`, not a product fallback.
- The original product baseline is the second session of
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-100311.log`:
  line `1268` starts V3; lines `1988/1991/1994/2267` show accepted
  `206/207`, then rejected `208` through `298`; line `2001` is the sole
  FrameMesh failure (`frameV=0`, `candidates=0`); line `2270` has
  `integratedFrames=207`.
- Saved-frame revisit retrieval is evidence for possible revisits but not an
  acceptance proof. In
  `dist/tracking-v3-smoke40/current_v3/geometry_revisit_candidates_2608051004_0_298_baseline.csv`,
  frame `210` has only `3130` valid points and `18` normals, whereas frame
  `211` has `121184` valid points, `81234` normals, geometric old-frame top-1
  `49` at `0.643`, and ORB old-frame top-1 `86` with `154` good matches.
- Continuous eligible V3 ReLOC retry is already present in
  `src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp:192-214`; it changed
  product behavior from one attempt to `140` attempts in complete log
  `260805-112506.log`, but recovered zero frames. Therefore retry frequency is
  no longer the primary unknown.
- Parse of the `131` FineAlignment summaries in `260805-112506.log`: all have
  `fineRetVal=7`; `127` have `fineCorr=0`; positive correspondence exists only
  at frames `167`, `168`, `169`, and `205`, all with overlap `<0.1`. The next
  fact needed is whether the pose chain provides a geometrically plausible
  initial relative transform to fine ICP.
- `LegacyFeatureReLOCAdapter.cpp:536-617` feeds the feature world pose into a
  forced TSDF raycast, passes that reference and feature pose to particle
  coarse alignment, then uses coarse world pose as fine initial pose.
  `LegacyIcpReferenceAligner.cpp:221-276` converts world pose to
  `referencePose.inverse() * initialPose`, runs legacy ICP, then reconstructs
  `referencePose * refinedCurrentToReference`. Those composition boundaries
  are the first diagnostic owner.
- `LegacyRaycastParticleCoarseAligner.cpp:306-312` currently reports
  `coarseCorr=min(fixedValid,movingValid)`, which is a support proxy rather
  than a particle correspondence count. It must not be interpreted as proof
  of coarse geometric alignment in future reports.
- `ReLOCRequest.candidateLimit` is assigned `1` in
  `ReLOCRecoveryWorkflow.cpp:229-233` but is not consumed by the adapter.
  Current `candidateCount=1` is a pairwise adapter output rather than an
  evidence-backed statement about internal Hough/RANSAC hypothesis recall.

## 2026-06-05 Global Optimization Porting Survey

- Local context: the 2026-05 Tracking V3 overview explicitly says first-stage tracking may only record optimization events, but `OptimizationScheduler` must exist because later continuous / batch optimization backends must not pollute the tracking main path.
- Current code context: `SlamInterface::GlobalOptimization()` no longer returns successful placeholder work. V3 now reports `status=unsupported reason=OptimizationBackendNotInstalled` and returns `false`, while legacy mode still delegates to `_fusionMgr->global_optimization()`. This confirms global optimization is still not implemented for V3, but public API semantics no longer fake success.
- Screenshot context: the referenced image points to Guofeng Zhang / ZJUCVG work including ENFT, SegmentBA, and EIBA. Direct code portability differs sharply: EIBA is Apache-2.0 and worth prototyping; SegmentBA is GPL-3.0; ENFT is non-commercial and feature-tracking-only.
- Mature-system conclusion: do not transplant ORB-SLAM3, VINS-Fusion, SegmentBA, or ENFT as source code into the product DLL. Their frontend/data model is camera-feature / visual-inertial / SfM oriented, and several have GPL or non-commercial restrictions.
- Recommended first backend: build a V3 `OptimizationBackend` around a pose graph, preferably GTSAM first, g2o second, Ceres as self-owned fallback. Variables should be fusion-eligible/keyframe `Pose3`; factors should come from V3/legacy pairwise RT, residual, overlap, correspondence count, frame quality, and grounded-reference confirmation.
- Recommended phasing: first export optimization request/result and compare optimized pose CSV against the fixed legacy world-pose CSV; only after RT improvement should the result trigger batch TSDF re-fusion.
- Detailed artifact: `docs/planning/2026-06-05-global-optimization-portability-survey.md`.

## 2026-06-05 Stage 156 Matrix Chase Findings

- Stage 157 hygiene finding: the invalid
  `dist\tracking-v3-retained-frame-fix-rt` comparison was caused by a relative
  config path being interpreted from per-case output directories. Treat it as
  unusable for RT conclusions; use the absolute-config rerun under
  `dist\tracking-v3-retained-frame-fix-rt-abs` for that evidence point.
- Matrix runner contract update: V3 and legacy runs can now be given separate
  runtime JSONs through `--v3-config` and `--legacy-config`. Every generated
  command summary must show absolute config paths before its RT results are
  considered trusted.
- Stage 159 trusted matrix supersedes the stale `5/12` loose and `2/12`
  strict counts. With coverage included, the current count is loose `4/12` and
  strict coverage plus adjacent-safe `1/12`. Raw adjacent no-hit is `3/12`, but
  `bareEquip01_upper 201_500` has only `18/300` V3 valid poses and
  `bareEquip01_upper 301_600` misses the tail `257..300`, so neither should be
  called close to legacy.
- The new highest-priority target is `bareEquip01_upper 201_500`, because V3
  stops producing world poses after `sourceIndex=231` while legacy has
  `284/300` valid poses. This is a validator/reference/recovery coverage
  failure, not an adjacent RT precision problem.
- Stage 160 particle reference rescue fixes the `bareEquip01_upper 201_500`
  coverage collapse but not direct parity:
  - V3 valid improved from `18/300` to `300/300` on the focused pair.
  - The long missing block `17..27,29..30,32..300` is gone.
  - Direct mean/p95 remain high at `5.428/7.086mm` and
    `3.958/4.496deg`.
  - The first adjacent hit is now early:
    `7->8/sourceIndex=208`, `3.116mm / 3.490deg`.
  - Treat this as an L1 coverage/stability improvement, not as a close
    V3-vs-legacy row.
- The useful legacy principle for `bareEquip01_upper 201_500` is particle rough
  registration plus normal ICP, not ReLOC. In the legacy window around
  `17..28`, frame `19` recovers with `initSource=particle`, `reloc=false`,
  low residual, and high correspondence count; V3 previously treated the
  forced particle prior like an ordinary predicted pose and risk-gated the
  recovery reference path.
- Rejected Stage 161 narrowing: restricting particle retry to only
  already rejected/recoverable attempts delayed recovery on
  `bareEquip01_upper 201_500` and worsened direct mean to
  `14.107mm / 8.098deg` against the paired legacy run. Keep the broader
  Stage 160 particle rescue semantics for now.
- Stage 160 controls prevent overclaiming:
  - `bareEquip03_upper 201_500` still has true adjacent hit
    `40->41/sourceIndex=241`.
  - `bareEquip03_upper 301_600` still has true adjacent hit
    `177->178/sourceIndex=478` and worsened direct mean under the rescue
    change.
  - `bareEquip04_upper 000_300` remains adjacent-safe and is the current strict
    guard.
- The 12-pair count is not updated by this focused experiment. Until the next
  full matrix refresh, keep the Stage 159 count: loose `4/12`, strict coverage
  plus adjacent-safe `1/12`.
- Stage 163-165 guide-hint experiments are rejected and reverted. They proved
  that the remaining `bareEquip01_upper 201_500` issue is tied to weak internal
  ICP being committed when grounded guide evidence is blocked, but the guide
  hint itself is too broad:
  - broad guide hint improved the target pair but regressed
    `bareEquip03_upper 201_500` adjacent max to about `9.168mm / 6.036deg`;
  - constant-velocity-only hint gave the best target result, direct mean about
    `1.764mm / 1.181deg`, but still regressed the same control to direct mean
    about `7.376mm / 3.978deg`;
  - clear-evidence-only hint no longer improved the target, with direct mean
    about `6.626mm / 4.135deg`.
- Do not continue by tuning guide-hint filters. The next structural target is
  explicit fine-aligner candidate ownership plus low-support accepted-pose
  handling, so a rejected guide cannot silently become an alignment winner.
- Stage 166 promotion quarantine is also rejected and reverted. It attempted to
  keep weak ungrounded accepted poses for tracking continuity while blocking
  reference/fusion anchor promotion, but on `bareEquip01_upper 201_500` it
  dropped frames `17..19` and worsened direct mean to
  `13.969mm / 8.813deg`. With the option disabled, the same code returned to
  Stage160-like `300/300` valid poses and direct mean about
  `5.662mm / 4.080deg` against the Stage159 legacy baseline.
- The stronger conclusion is that post-validator state quarantine hits the
  wrong layer. The next cut must move earlier: internal ICP, legacy-projective,
  particle-reference, and PCL/GICP results need explicit candidate ownership
  before the final pose is selected.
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
- Rejected experiment: globally using the legacy particle reference initialization path worsened `bareEquip04_upper 201..500` from `160/300` to `94/300` valid poses and shifted the last accepted anchor back to frame `100`; this is not a safe default recovery path.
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
- Rejected experiment: enabling `useLegacyIcpReferenceAlignment=true` improved some `04_upper` direct p95 numbers but worsened adjacent max and degraded `03_upper` direct metrics. Do not promote global legacy ICP reference adoption.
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

## 2026-06-08 Stage 170 Findings

- `bareEquip03_upper 201_500` now has a strong loose result in the retained
  state: V3 `297/300`, common `277`, direct mean/p95/max
  `0.785/1.632/3.554mm` and `0.838/1.715/2.479deg`, with no direct threshold
  hit. It is still not strict adjacent-safe because `49->50`,
  `111->112`, and nearby pairs exceed `2mm / 2deg`.
- Fresh guide-anchor adoption is unsafe. When latest accepted frames became
  guide anchors for normal projective reference, guide-frame alignment behaved
  like frame-to-frame odometry and worsened `03_upper 201_500` to direct mean
  `13.065mm / 7.326deg`.
- Making guide-frame reference only a last-resort map-rescue fallback fixed
  mean RT but caused a V3-only tail missing block `281..300`. Coverage loss is
  not acceptable even when mean RT improves.
- Missing-gap guide restart and a broad legacy-projective continuity veto both
  over-pruned or formalized wrong recovery branches. Do not revive either as a
  global rule.
- The evidence points back to explicit ownership and graduation semantics:
  guide, TSDF rescue, map-projective history, and legacy-projective fine
  alignment need typed candidate ownership before any of them can become the
  committed tracking/reference/fusion owner.

## 2026-06-08 Stage 171-172 Guide/TSDF Phase Findings

- Retained code from this stage is diagnostic-only: `TrackingV3PoseDiagnostics.csv`
  now records `trackingContinuityOnly` for large-step legacy-projective
  candidates that pass arbitration but exceed the local continuity gate.
- `bareEquip03_upper 201_500` is not stable enough to call solved. The same
  retained code produced one bad full pair
  (`dist\tracking-v3-stage171-diagnostic-only-03-201-500`, direct mean
  `7.294mm / 3.920deg`) and then a good V3-only rerun
  (`dist\tracking-v3-stage171-diagnostic-only-rerun-03-201-500`, direct mean
  `0.773mm / 0.832deg` against the same legacy baseline).
- Root cause evidence: a tiny predicted particle step difference around the
  guide risk gate at `frameId=114/sourceIndex=314`
  (`4.509613mm` versus `4.476748mm`) shifts the guide/TSDF rescue cadence. The
  bad run then accepts guide at `frameId=138/sourceIndex=338`, while the good
  run lands on TSDF rescue.
- Rejected behavior experiments: hard large-step projective owner rejection,
  world-pose/tracking-only suppression, pure-provisional guide ownership,
  reference risk-gate tolerance, and guide budget cadence. Each fixed one
  symptom while regressing coverage, direct RT, or repeat-run stability.
- Next structural direction: stop adding single-gate fixes. Build an explicit
  multi-candidate ownership model where guide, TSDF rescue, map-projective, and
  legacy-projective hypotheses separately declare tracking-continuity,
  reference-anchor, projective-history, fusion, or provisional-only ownership.
  Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage171-172-guide-tsdf-phase.md`.

## 2026-06-08 Stage 173 Explicit Ownership / Anchor Freeze Findings

- Retained code from Stage 173 is structural and diagnostic:
  `BasicTrackingPipeline` now resolves explicit `ReferenceOwnership` into
  tracking/reference/projective/fusion owner fields before state/map promotion,
  and `TrackingV3PoseDiagnostics.csv` exports final frame-summary owner flags.
- `trackingContinuityOnly` must stay diagnostic-only. The rejected
  tracking-only owner attempt on `bareEquip03_upper 201_500` kept V3 valid at
  `297/300` but dropped `mapFrames` to `208` and did not remove the
  `73->74/sourceIndex=274` adjacent outlier.
- The narrower reference-owner-only attempt recovered map coverage
  (`mapFrames=296`) but still did not fix the outlier and slightly worsened
  mean/p95, so it is not the default behavior.
- Final retained verification:
  `dist\tracking-v3-stage173-explicit-owner-rerun-03-201-500`.
  V3 `297/300`, legacy baseline `280/300`, common `278`; direct mean/p95/max
  `0.734/1.573/10.093mm`, `0.818/1.744/6.691deg`; adjacent relative
  mean/p95/max `0.433/1.231/11.143mm`, `0.210/0.964/7.359deg`.
- Frame `74/sourceIndex=274` remains a one-frame V3 excursion. V3 accepts a
  large-step legacy-projective candidate (`~9.998mm` step from last accepted,
  residual `~0.064`, overlap `~0.726`, corr `~3070`) while legacy succeeds
  with particle rough registration plus normal ICP (`roughResidual=0.051807`,
  `residual=0.023796`, `corrCount=2512`, `stepT=2.298mm`) and no ReLOC.
- New root-cause direction: guide/reference anchor is frozen by TSDF fusion
  eligibility. In the final run, frame `73..75` reference diagnostics still use
  `lastAcceptedFrameId=39`; guide/map-projective are risk-rejected because the
  predicted step is `~26.8..30.2mm`. `FusionEligibilitySummary` reports
  `insufficientPoints=72`, including skipped frames `40..78`, so
  `BasicTrackingPipeline` cannot promote the reference anchor because it uses
  `mapUpdate.value.integrated`, which currently means TSDF-fused, not merely
  accepted into the reference map.
- Next fix should split reference-map acceptance, guide/reference anchor
  promotion, projective-history grounding, and TSDF fusion acceptance. Do not
  infer anchor promotion solely from TSDF fusion eligibility, and do not blindly
  promote every low-point accepted frame.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage173-explicit-ownership-and-anchor-freeze.md`.

## 2026-06-08 Stage 174 Reference / Anchor / Fusion Split Findings

- Stage 174 retained only diagnostic result fields:
  `SurfaceMapUpdateResult.referenceIntegrated` and
  `SurfaceMapUpdateResult.fusionIntegrated`.
- Directly promoting the pipeline reference anchor from `referenceIntegrated`
  validates the anchor-freeze diagnosis but is unsafe:
  - `bareEquip03_upper 201_500` improved anchor diagnostics and produced direct
    mean `0.743mm / 0.887deg`, but adjacent max remained
    `5.945mm / 3.718deg`;
  - controls regressed badly: `bareEquip03_upper 301_600` direct mean
    `7.505mm / 8.687deg`, `bareEquip04_upper 301_600` direct mean
    `9.526mm / 10.226deg`.
- Three safer graduation variants were also rejected:
  - reference-only projective history without anchor promotion:
    `03_upper 201_500` direct mean `7.208mm / 3.828deg`;
  - consecutive reference-only graduation:
    `03_upper 201_500` direct mean `7.034mm / 3.720deg`;
  - legacy-projective-only reference-only anchor:
    `03_upper 201_500` direct mean `2.792mm / 3.420deg`.
- Final retained diagnostic-only rerun still hit the known bad guide/TSDF phase:
  `dist\tracking-v3-stage174-result-fields-retained-03-201-500`, direct mean
  `7.153mm / 3.832deg`; do not count Stage 174 as a tracking-quality
  improvement.
- Updated root cause: anchor freeze is real, but anchor promotion is the wrong
  layer to fix by itself. The next structural cut must happen before final
  pose selection, separating raw internal ICP from legacy-projective, TSDF,
  guide-frame, and map-projective candidates with explicit ownership.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage174-reference-anchor-split-negative.md`.

## 2026-06-06 Stage 167 Candidate Ownership Findings

- Fine-aligner ownership guard is useful but narrow. On
  `bareEquip01_upper 201_500`, it blocks the weak-prior ungrounded internal ICP
  commit at `frameId=17/sourceIndex=217` and removes the adjacent source-index
  threshold hit, while keeping V3 coverage at `300/300`.
- The same run still has high direct drift: direct mean/p95
  `5.578/7.577mm`, `4.082/4.712deg`. Treat this as accumulated branch offset,
  not solved parity.
- Stage 168 proved that primary map-projective takeover after guide rejection
  is unsafe. Even with a high-quality local map-projective candidate, letting
  it replace point-map fallback worsened `bareEquip01_upper 201_500` direct
  mean to `10.065mm / 6.813deg`. Do not revive this path without a stronger
  map/trajectory ownership model.
- The strongest remaining controls after Stage 167 are still adjacent-split
  cases: `bareEquip03_upper 201_500`, `bareEquip03_upper 301_600`, and
  `bareEquip04_upper 301_600`.

## 2026-06-08 Stage 175-178 Reference Particle Findings

- Stage 175 retained the raw-validity versus fusion-validity split. On
  `bareEquip03_upper 201_500`, the focused output
  `dist\tracking-v3-stage175-validity-split-03-201-500` improved direct error
  to about `2.04mm / 1.69deg`, but still left V3 valid `272/300`, missing
  sourceIndex `[265, 461..463, 477..500]`, and adjacent max
  `6.910mm / 4.762deg`.
- Legacy late-window recovery is mostly particle rough registration plus normal
  ICP, not ReLOC. Examples include `277/sourceIndex=477`
  (`initSource=particle`, `reloc=false`, `corr=21463`,
  `roughResidual=0.032282`, `residual=0.009350`) and recovery after
  `283..284` failures at `285/sourceIndex=485` with `corr=26094`.
- The root difference is reference ownership: V3's motion-prior particle retry
  aligns against `SequentialSurfacePoseProvider::previousFrame_`, while legacy
  particle rough registration aligns against `_dataForTrack._referFrame`, the
  active tracking reference later used by fine ICP.
- Rejected behavior probes:
  - `advanceTransientStateOnEstimate=true` improved mean direct RT but dropped
    V3 coverage to `260/300` and lost `461..500`;
  - using last-accepted raw frame as the legacy ICP continuity reference raised
    coverage to `295/300` but froze selected poses and exploded direct RT to
    `11.324mm / 10.029deg`;
  - raycasting TSDF from predicted pose exploded direct RT to
    `26.579mm / 16.410deg`;
  - globally enabling reference-based particle initialization produced
    catastrophic tails, direct mean `10.870mm / 5.762deg`, p95
    `45.638mm / 24.075deg`.
- Next implementation should be an explicit reference-particle rough candidate
  against the selected `ReferenceResult`, with diagnostics and arbitration. It
  must not be a global adoption switch or a dataset-specific threshold tweak.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage175-178-reference-particle-root-cause.md`.

## 2026-06-09 Stage 183-185 Projective / Continuity Findings

- Important conclusion: the dominant V3-vs-legacy gap is coarse registration
  and reference selection, not fine ICP precision alone. Legacy prepares
  `_dataForTrack._referFrame` through TSDF/raycast reference generation, then
  runs particle rough registration and fine ICP against that same referFrame.
  V3 currently lacks an equally stable, cheap, reference-based coarse
  registration main path.
- Reference selection must be treated as the root design boundary: legacy is
  raycast-reference first, not previous-frame-reference first. The transferable
  principle is `raycast/reference-provider -> coarse estimator -> fine aligner`;
  fallback arbitration should stay secondary and evidence-backed.
- Code-backed legacy reference path:
  `TeethSLAM::rayCast()` fills `_dataForTrack._referFrame` via `raycast(...)`
  or `_fusionAttach->raycast_teeth(...)`; the tracking loop uses
  `referFrame = _dataForTrack._referFrame`; particle rough registration calls
  `partical_track_teeth(referFrame, currentFrame, ...)`; fine ICP then calls
  `fine_regist(referFrame, currentFrame, ...)`.
- `bareEquip03_upper 201_500` Stage 184 evidence: legacy frames `61..65`
  use `initSource=particle`, `roughResidual` about `0.023..0.030`, final
  `residual` about `0.011..0.013`, and `corrCount` roughly `3.5k..4.6k`.
  V3 in the same window can start from very large initial errors, for example
  frame `61` `initialStepMm=28.97`, then fit a low-overlap candidate in the
  wrong basin.
- Efficiency follows the same root cause: on that run V3 took `216.7s / 300`
  frames while legacy took `24.0s / 300`; V3 had `419` reference/validation
  attempts for `300` frames. This is candidate/retry explosion, not simply a
  slow fine ICP implementation.
- Support-dominant projective arbitration should not equate high
  correspondence count with strong evidence. On `03_upper 301_600`, frame
  `56/57` showed projective corr in the thousands but overlap only
  `0.249/0.320`, while competing internal ICP had overlap around `0.84`.
- Retained structural guard: support-dominant projective now requires both
  absolute overlap (`max(legacyProjectiveMinOverlap * 4, 0.45)`) and relative
  overlap (at least half of the competing candidate's overlap).
- This guard is helpful but not sufficient: it slightly improves
  `03_upper 301_600` and `04_upper 301_600`, but `03_upper 201_500` still has
  large adjacent outliers around the `60..65` and later `267->268` regions.
- A simple validator reject gate for weak `trackingContinuityOnly` candidates
  is rejected. It prevents some weak projective adoption but breaks continuity
  and creates worse direct drift on `03_upper 201_500`.
- Next root-cause direction: `trackingContinuityOnly` needs a candidate-specific
  state lane/graduation model. It should not be a full owner by default, but
  blanket owner suppression or hard rejection both failed on real data.
- Artifact:
  `docs/planning/2026-06-09-tracking-v3-stage183-185-projective-continuity.md`.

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

## 2026-08-09 ReLOC Pose-Chain Replay Findings

- The `finish` replay for `output2608051004_castModel_01\Upper` completed with
  V3 summary `processed=299 accepted=82 rejected=217`, last accepted `85`, and
  ReLOC `204/0`. It is explicitly an offline adapter diagnostic because it
  diverges from the downstream V3 product run; it must not replace the product
  result.
- The pose-chain logs show `raycastPoseDeltaFromFeatureMm=0` and composition
  errors under `0.01mm`, so this run does not support a feature/raycast/fine
  coordinate-composition bug as the dominant cause.
- `fineFirstCorr=-1` for every recorded fine attempt is not evidence of zero
  correspondence. `IcpBaseOnCam::realTime_icp_teeth()` owns the live fine
  loop but did not write the snapshot after its iteration-zero correspondence
  search. Record it before classifying legacy-core failures.
- The complete matrix CSV is a `RunTrackingV3Smoke` artifact. The ordinary
  `SlamInterface` harness has no `TrackingFrameSummary` sink, so lack of a CSV
  from the ordinary replay is expected rather than a product regression.

## 2026-08-09 Feature-Seeded Fine Hypothesis Boundary

- The explicit `v3-smoke` CSV contains `194` ReLOC rows and `174` fine-call
  rows. `156` rows are `fineCoreRet=7/finePostCheckRet=7`, but `147` of them
  have positive first correspondence; `17` other rows reach core `0` and are
  rejected by post-check.
- Feature and raycast poses remain self-consistent, while core-rejected
  particle poses move `46.630mm` median from feature. Legacy has the same
  particle order, so this is not evidence to change particle parameters.
- The bounded next probe is a diagnostic-only fine call seeded directly by the
  feature pose and checked by the same existing fine quality gates. It is not
  an accepted candidate or a legacy product fallback.

## 2026-08-09 Feature-Seeded Fine Replay Result

- The probe is implemented in `LegacyFeatureReLOCAdapter` with an independent
  `featurePoseFineIcp_` instance. It reads the exact raycast reference used by
  the main ReLOC chain, but is excluded from `result.candidates`, workflow
  selection, accepted history, and fusion.
- Isolated `v3-smoke` evidence for `output2608051004_castModel_01\Upper`
  source `0..298`: `TrackingV3ReLOCPoseChainDiagnostics.csv` has `204` ReLOC
  rows and `203` feature-pose fine calls. No direct hypothesis passed unchanged
  quality checks: legacy core reject `200`, post-check reject `3`, pass `0`.
  For internal frameId `>=208`, all `84` direct calls failed (`83` core,
  `1` post-check), despite positive first correspondence on all `84`.
- Direct feature-to-reference initial translation has maximum `1.71e-5 mm`.
  Combined with previous sub-`0.01mm` pose-composition errors, this rules out
  the adapter world/reference composition as the evidence-backed repair target.
- `candidateLimit=1` is not consumed by `LegacyFeatureReLOCAdapter`; the
  adapter calls `ReLOC::Align()` and takes its transforms vector. The replay
  reports raw transform count `1` on all `204` attempts, so increasing that
  request field would be an unsupported tuning change.
- Next evidence target is raw ReLOC candidate provenance/rank and recall. Do
  not change particle parameters, validator, fine ICP checks, or candidate
  limit on this evidence alone. The replay is offline-only and does not replace
  the V3 product baseline.
- Deployment readiness: `dist\bin\Release\Slam.dll` and
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll` were hash
  verified after copy as
  `D7ACB8F87FBB2F0E7536DCE493D6B66E294906E934A3BF360B0749EBA44A67D6`. The
  old downstream file is backed up as
  `Slam.dll.before-reloc-feature-pose-fine-20260809-1612`; product execution is
  user-driven and still required for a product conclusion.

## 2026-08-09 Flag-Driven Product ReLOC Recovery

- Product execution is no longer pending. A flag-only downstream harness in
  `D:\code\_worktrees\dssi-adapt-res1f\src\Widget.cpp:125-211` ran
  `output2608051004_castModel_01\Upper` frame `0..298`, stopped through the
  existing product lifecycle, exported PLY, and exited without mouse, keyboard,
  or window control.
- Product log `260809-163213.log` confirms Tracking V3 at line `50` and final
  `processed=299 accepted=173 rejected=126 mapFrames=172` at line `677`.
  Local replay first loses at frame `148`, not the original live session's
  frame `208`; preserve that comparability limit.
- ReLOC adapter attempts total `117`: FineAlignment `110`, CoarseAlignment `7`.
  Frame `249` is the only selectable fine candidate (`fineRetVal=0`, residual
  `0.011049`, overlap `0.338`, corr `27413`) and is accepted by the workflow.
  Interface `prior=6` proves `MotionPriorSource::Reloc`; frames `249..273` are
  then accepted consecutively.
- `TRACKING_V3_RELOC_ADAPTER_SUMMARY accepted=false` describes the adapter's
  pre-normalization candidate-facts result. It is not the workflow acceptance
  result. Final ReLOC accounting for this run is `117/1`; add an explicit
  workflow summary before relying on automatic parsers.
- The recovered PLY has `58,023` vertices / `111,076` faces in one connected
  component and PCA bbox `57.876 x 22.631 x 15.082mm`. Compared with the prior
  integrated-148 mesh, `96.31%` of new vertices are within `0.2mm` and
  `97.75%` within `1mm` of the old surface. There is no gross detached or bbox-
  explosion stitch signal, but this is not tooth-level visual/ground-truth
  acceptance.
- The retry repair is now product-positive without gate relaxation. Defer raw
  candidate internals until workflow acceptance is directly logged and a
  second identical product run establishes whether the recovery is repeatable.

## 2026-08-09 Repeat Product Run: Recovery Is Not Stable

- The repeat flag-driven product log is
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260809-170722.log`
  (SHA256
  `6A8741CCAF53ED54B3D7998BBEB14EBDD705560CABACFE0E41A30620DE9E6332`).
  Lines `25/50/837-851` prove the opt-in flag, Tracking V3, full `0..298`,
  Pause, fresh PLY export, and Stop.
- Final result is `149/299` accepted, `150` rejected, last accepted `148`, no
  accepted frame after `206`, and `integratedFrames=148`. Workflow ReLOC is
  `140/0`; adapter stages are FineAlignment `134`, CoarseAlignment `5`, and
  RaycastReference `1`.
- The new workflow summary is operational and unambiguous. Lines `271/835`
  bracket attempts from frame `151` through `298`; no attempt is accepted.
- Recovery differs before the first ReLOC attempt: frame `148` is rejected in
  successful run `260809-163213.log:265` but accepted in repeat run
  `260809-170722.log:265`. That changes map/reference state before candidate
  generation.
- Frame `249` changes from feature/particle deltas `107.346/49.033mm` and
  fine core `0` (`260809-163213.log:560`) to `100.474/58.210mm` and fine core
  `7` (`260809-170722.log:653`). Composition errors remain negligible.
- Therefore continuous retry and workflow logging are complete, but V3 ReLOC
  recovery is not stable. The next single owner is read-only raw feature,
  descriptor, match, Hough, and RANSAC provenance. Do not tune thresholds or
  change `candidateLimit` on this evidence.

## 2026-08-10 Raw Provenance Identifies Detector Nondeterminism

- Diagnostic DLL SHA256 is
  `EE4CCEF9B73E655B45D6ACE7AE96904C0239BFD5FED8E8D87CAAC59E6E448FB3` in
  source and downstream runtime. Offline CSV has `204` rows and valid raw
  feature/match/Hough/RANSAC/transform fields on every row.
- Product run `260810-152056.log` recovered at frames `217` and `256`, ending
  `182/299` accepted with `integratedFrames=180`. Identical run
  `260810-152549.log` recovered only frame `230`, ending `150/299` with
  `integratedFrames=149`.
- The runs share `64` ReLOC attempts before the first recovery. Frame feature
  order hash differs on all `64`; feature set hash differs on `62`; raw match
  count differs on all `64`; Hough support differs on `63`; RANSAC consensus
  differs on `60`; raw transform differs on all `64`.
- Frame `151` is a direct line-level example: both logs line `270` process the
  same saved frame but report feature counts `218/222`, matches
  `15339/19159`, Hough support `84/78`, consensus `40/51`, and unrelated raw
  transforms.
- `ApplyFlatPointsDetector_tbb()` creates `voxelVectors` from unordered-map
  iteration and copies concurrent-vector completion order directly to the
  hierarchical detector. Point order also controls equal-flatness tie
  selection. This is now the evidence-backed first repair layer.
- Canonical ordering is allowed because it changes no thresholds or quality
  gates. Top-k and fine/validator tuning remain unsupported.

## 2026-08-11 Deterministic ReLOC Input Repair Result

- The first canonicalization patch alone fixed output ordering but not feature
  set drift. Full double-run evidence before the second patch still had common
  attempts 204, with map feature count differing 187/204, frame feature count
  178/204, raw matches 204/204, Hough support 170/204, RANSAC consensus
  171/204, and raw matrix 185/204.
- The second patch addresses the unstable sources: ApplyFlatPointsDetector_tbb
  now uses thread-local KdTree queries, sorted neighbor ids, local coordinate
  buffers for parallel point reads, sorted voxel keys, and sorted feature
  output; LegacyFeatureReLOCAdapter canonicalizes mesh vertices/faces before
  VTK conversion.
- Short offline double-run reloc_canon_short_r1/r2 on
  output2608051004_castModel_01\Upper 0..100 produced 14 common ReLOC
  attempts (88..101) with 0/14 differences in map/current feature counts,
  order hashes, set hashes, raw matches, Hough support, RANSAC consensus, and
  RANSAC ratio. Raw matrix differed only for frame 94 at tiny float-print
  precision (1.237830/1.237832, 98.609657/98.609665).
- Full offline run log_reloc_canon_full_20260811_2026-08-11_13-47-25.log
  reached raw transform on all 204 attempts (88..299). Map feature count
  stayed 2576 and map feature hash stayed 7092653595140927367 on every
  attempt, proving the raw input repeatability blocker is removed for the
  offline replay.
- Recovery still failed: workflow accepted 0/204, including 0/84 attempts for
  frame >=208. The missing-pose summary is 86-299, so offline V3 still loses
  at frame 86 and never reacquires.
- Current failure layer is not trigger, current-frame mesh build, candidate=0,
  or raw ReLOC transform. It is V3 adapter refinement/selection after raw
  ReLOC: workflow stages FineAlignment 188, CoarseAlignment 16; fine exits
  legacy core rejected 167, legacy quality-check rejected 21, and not-run 16.
- Strongest post-206 evidence is frame 209: fine corr 685, overlap 0.250,
  raw Hough 69, RANSAC 37, but residual sentinel 1000000 and
  legacyQualityCheckRejected. Frame 287 also reaches quality-check reject with
  residual 0.058451. These are the next adapter-boundary diagnostic targets;
  do not relax gates on this evidence.

## 2026-08-11 Current-Frame Mesh Semantics Fix Restores Offline ReLOC

- The fine-stage failure above was caused by a V3 adapter input mismatch:
  legacy ReLOC constructs the current frame as a one-frame TSDF mesh, while V3
  was feeding a direct ordered-pixel triangle mesh. This is now fixed in
  `LegacyFeatureReLOCAdapter` by using a cached one-frame
  `FusionTsdf<LeafTSDFTeeth>` and Marching Cubes before invoking legacy
  ReLOC.
- Code locations: `LegacyFeatureReLOCAdapter.cpp:33` adds
  `LegacyReLOCFrameMeshBuilder`; `:684-720` chooses
  `legacyOneFrameTsdf` before direct fallback; `:956` uses the builder per
  request; `:969` logs fallback. Options are in
  `LegacyFeatureReLOCAdapter.h:23-25`; V3 component graph passes the legacy
  octree TSDF options at `TrackingV3ComponentGraph.cpp:60-63`.
- Full offline V3 replay on
  `D:\Data\output2608051004_castModel_01\Upper` source `0..298`
  now succeeds without gate relaxation: `193/299` unique accepted source
  frames, source `208..298` accepted `70`, and last accepted source
  `298`.
- Workflow ReLOC is `78/7`; post-206 accepted ReLOC frames are
  `212`, `235`, and `285`. CSV evidence is
  `dist/tracking-v3-smoke40/current_v3/TrackingV3ReLOCPoseChainDiagnostics.csv:72`,
  `:73`, and `:79`. The old `frameV=0/candidates=0` failure is gone:
  post-206 attempts use `frameMeshBuildMode=1` and
  `frameMeshFallbackUsed=0`.
- Mesh export produced
  `dist/tracking-v3-smoke40/current_v3/FinalFusionFront.ply` with
  `65805` vertices / `125252` faces and PCA bbox
  `57.727 x 28.638 x 22.666mm`. Tracking-reference TSDF reports
  `frames=179`.
- Automated mesh checks are mixed: no bbox explosion, and the old
  integrated-148 surface is covered by current mesh (`99.833% <=2mm` in the
  sampled reverse direction), but current-to-old has `11.583%` sampled
  vertices over `2mm` and face connectivity has multiple components. Because
  this offline run loses at source `146`, much earlier than the original live
  session, these components can be missing-bridge artifacts; they are not
  sufficient proof of wrong stitch, and also not sufficient proof of product
  mesh quality.
- Next finding target: recovery publish/fusion safety and product repeatability.
  Legacy remains only an internal diagnostic reference for sustained retry and
  one-frame mesh semantics; V3 remains the product-default path.
## 2026-08-12 ReLOC recovery attempts retrospective and next owner

### Attempts that did not close the problem

1. Continuous ReLOC retry fixed the one-attempt episode bound, but identical
   product replays still alternated between recovery and no recovery.
2. A diagnostic fine ICP seeded directly from the feature ReLOC pose ran
   `203` times and passed unchanged checks `0` times; direct feature-pose
   publication is unsupported.
3. Increasing `candidateLimit` was not justified: the V3 adapter did not
   consume it as a real top-k source, and raw ReLOC exported one transform per
   attempt.
4. Relaxing fine ICP, validator, ReLOC, or GO gates was deliberately rejected
   because historically bad hypotheses had low overlap, no correspondence, or
   large pose deltas.
5. Deterministic flat-point extraction and mesh canonicalization fixed raw
   feature/hash drift, but the full offline replay still did not recover.
6. The direct ordered-pixel current-frame mesh was semantically incompatible
   with the legacy ReLOC input. Replacing it inside the V3 adapter with a
   one-frame TSDF plus Marching Cubes mesh fixed `frameV=0` and restored
   product-path recovery.

### Current proven behavior

- Three downstream runs in
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release` all used Tracking
  V3 and recovered first at frame `211`.
- Later recovery points vary by one to three frames and output PLY hashes
  differ. The remaining issue is repeatability after recovery acceptance, not
  the existence of a V3 ReLOC hypothesis.

### Next diagnostic hypothesis

The earliest remaining split is expected in one of four layers:

1. accepted recovery result publication;
2. accepted-frame store commit/ordinal advancement;
3. tracking/recovery map projection catch-up and reference revision;
4. output fusion integration order.

The next implementation must add read-only fingerprints at these existing V3
boundaries. A repair is allowed only at the earliest layer proven to diverge.
Legacy may be inspected for ordering principles but must not regain product
ownership.

## 2026-08-12 Fingerprint replay locates the earliest remaining split

- Two identical Tracking V3 `SlamSample` replays used
  `D:\Data\output2608051004_castModel_01\Upper`, source `0..298`, the same
  `SlamSample/algPara.json`, config digest `33f5a23e1cdd6a90`, GO off, and mesh
  export enabled.
- Both runs produced the same accepted result: world poses `193/299`, last
  accepted source `298`, post-206 accepted `70`, history size `195`, tracking
  reference integrated frames `179`, and ReLOC accepted frames
  `90;118;123;140;212;235;285`.
- `TrackingV3WorldPoseDiagnostics.csv` is byte-identical between the runs.
  Every accepted pose fingerprint and the rolling accepted-sequence
  fingerprint match; no accepted-history or publication split exists in this
  offline pair.
- Recovery projection summaries also match exactly except timing:
  consumed ordinal `180`, last frame `273`, recovery episode `273`, pose hash
  `2021197496449435461`, sequence hash `2411507804563702729`, integrated
  points `87294`.
- The earliest non-timing split is inside a rejected ReLOC attempt at frame
  `179`. Raw feature/map counts and hashes still match, while the particle
  current-to-reference pose, fine initial/result pose, correspondence count,
  and selected delta diverge. The accepted context is unchanged.
- Additional ReLOC input drift appears at frame `190` (`rawMatchCount`) and
  frames `280..282` (recovery-map feature count/hash). The two PLY files have
  identical vertex/face counts and bbox but different binary hashes.
- Therefore the earliest proven owner is ReLOC particle/coarse refinement
  determinism, not accepted publication, commit ordinal advancement, or
  output fusion. Recovery-map mesh ordering/geometry remains a secondary
  nondeterminism to classify after the frame-179 owner is repaired.
- A CSV export defect was found during schema validation: missing-pose rows
  temporarily had 44 fields against a 45-field header. This is an observability
  bug only and is being corrected before the final replay evidence is archived.

## 2026-08-12 ReLOC input determinism decision boundary

- The previous publish/store/projection/fusion hypothesis is disproved as the
  first offline divergence for the current replay pair: accepted pose hashes,
  rolling accepted-sequence hashes, and recovery projection consumption are
  identical.
- Frame `179` is the earliest non-timing split currently known. Its accepted
  context, raw map/current feature count/hash, and raw feature transform agree
  to the available diagnostic precision, while particle current-to-reference
  pose and subsequent fine facts diverge.
- `ParticalTrack.cpp` uses fixed-index particle generation and currently runs
  with `codeNum=1`, but rough/resample selection uses `std::nth_element`, a
  floating cutoff, and an epsilon boundary filter. Those operations can
  amplify an upstream last-bit input difference or produce unstable ordering
  for equivalent scores. They are a suspect, not yet a proven owner.
- The missing evidence is the exact geometry consumed by particle refinement:
  ordered raycast reference positions/normals, native reference `PointImage`,
  and moving-frame `PointImage`. Exact-bit hashes must be compared before any
  selection code is changed.
- Decision rule:
  - different input hashes at frame `179` => repair recovery raycast/reference
    or PointImage construction determinism;
  - identical input hashes with different particle output => repair particle
    evaluation/ranking with deterministic total ordering and tie-breaking;
  - identical particle output with later divergence => move the same method to
    fine ICP inputs/results rather than changing gates.
- Frame `190` raw-match drift and frame `280..282` recovery-map feature drift
  remain secondary observations. They should be re-evaluated only after the
  frame-179 earliest owner is removed.

## 2026-08-12 Focused ReLOC input double replay preliminary result

- Added read-only exact-bit fingerprints for the actual ReLOC particle inputs:
  native fixed raycast `PointImage`, moving `PointImage`, and ordered raycast
  tensors when present. The current recovery path publishes no ordered raycast
  `SurfaceFrame`; it supplies a native legacy `PointImage`, so `raycastSlots=0`
  and `nativeFixedPointImageUsed=1` are expected on successful raycasts.
- Two identical Tracking V3 replays over source `0..190` used config digest
  `33f5a23e1cdd6a90`, VTK/mesh export off, and harness-only `feedSleepMs=0`.
  Both exited `0`; each exported `52` ReLOC rows with a valid `245`-column CSV.
- At frame `179`, raw feature counts/hashes/matches and the moving PointImage
  are identical. Moving combined hash is
  `14225011475785066172` in both runs.
- The actual native fixed raycast PointImage differs at frame `179` despite the
  same accepted context and moving input:
  - run 1 combined hash `17428170038772578927`;
  - run 2 combined hash `9426298484100739312`;
  - position, normal, and weight fingerprints all differ;
  - slot count `169600`, particle-valid count `44676`, and metadata hash
    `15089712177083183014` remain equal.
- Particle/fine results then diverge as a consequence: frame `179` fine first
  correspondence count is `327` vs `344`, and selected delta is
  `37.535701752mm` vs `31.469430923mm`.
- This evidence rejects particle rank selection as the first owner for frame
  `179`. The active owner is deterministic construction/publication of the
  recovery TSDF raycast native PointImage. Particle selection must remain
  unchanged until the fixed input is identical.

## 2026-08-12 Serial raycast uninitialized hit-point root cause

- The focused comparison found no differing ReLOC row before frame `179`.
  Frame `179` is the first and only fixed/moving PointImage fingerprint split
  through source `190`; frame `190` separately differs only in raw match count.
- Runtime `codeNum=1` selects the serial
  `FusionAttach::raycast_exactPoint_teeth_foreach()` path.
- That function declared an outer hit point, then shadowed it in its first
  zero-crossing branch. The branch set `bFound=true`, but the final result write
  used the uninitialized outer vector. This explains different position bits
  and the derived normal/weight drift at identical pixel slots and valid count.
- The repair initializes the output vector and assigns the first branch hit to
  it. It does not alter raycast search intervals, step size, zero-crossing
  priority, weight interpolation, particle logic, or acceptance gates.

## 2026-08-12 Post-fix focused replay moves the earliest remaining split

- The serial raycast repair is valid and removes the previously observed
  frame `179` split: both post-fix runs have identical values in all `245`
  ReLOC CSV columns at frame `179`, including fixed PointImage combined hash
  `13839167724049147909`, moving hash `14225011475785066172`,
  `fineFirstCorr=1669`, and `selectedDeltaMm=8.335355759`.
- The full focused pair is not yet deterministic. Both runs have the same
  `45` ReLOC frame IDs, but the first remaining non-timing split is frame
  `172`; another fixed PointImage split occurs at frame `190`, followed by a
  raw match-count difference at frame `191`.
- At frame `172`, map/current feature counts, order/set hashes, match count,
  Hough maxima/support, RANSAC consensus, transform slot count, and valid
  transform count are identical. Four raw transform elements differ at float
  precision before raycast begins, for example `rawTransform02` is
  `-0.275328815` vs `-0.275328845`, and `rawTransform03` is
  `42.396720886` vs `42.396724701`.
- The raycast reference pose inherits that raw transform difference. Fixed
  raycast slot/valid counts remain equal, but exact-bit geometry hashes and
  later particle/fine facts diverge. Therefore the fixed PointImage is no
  longer the earliest owner at frame `172`.
- The next owner is deterministic raw feature-transform estimation inside the
  legacy ReLOC adapter/module under identical exported feature/match/consensus
  facts. Particle ranking, raycast thresholds, and acceptance gates remain
  excluded.

## 2026-08-12 Horn-input replay moves owner to current-frame ReLOC mesh geometry

- Added read-only RANSAC consensus identity, score, and exact-bit target/
  reference point hashes. The archived CSV schema is now `254` columns.
- Two post-diagnostic replays `reloc_horn_input_probe_r1_20260812` and
  `reloc_horn_input_probe_r2_20260812` both exported `45` ReLOC rows over
  source `0..190` with identical frame IDs.
- Frames `156..160` differ only in the non-computational `matchScore` hash;
  current Hough is called with `useMatchScoreAsWeight=false`, and RANSAC/Horn
  consume point coordinates.
- The first calculation-affecting split is frame `161`: map/frame feature
  counts and index order/set hashes match (`3234/423`), raw match/Hough/RANSAC
  counts match (`42607/107/27`), consensus index order matches, and the
  consensus reference-point hash matches. The consensus target/current-point
  hash differs (`6217057177865754995` vs `4303759930977827218`).
- Raw transform then differs at float precision, followed by fixed raycast
  geometry drift and downstream pose-chain drift. This proves the next owner
  is current-frame ReLOC mesh/feature geometry construction, before RANSAC
  selection and before Horn consumes the target points. It does not justify a
  particle, fine ICP, validator, or threshold change.

## 2026-08-12 Canonical current-frame mesh removes pose-chain divergence

- `LegacyReLOCFrameMeshBuilder` now applies a stable triangle ordering after
  the one-frame TSDF plus Marching-Cubes extraction. Triangle start vertices
  are cyclically normalized while winding is preserved, so this changes
  traversal order but not mesh geometry or ReLOC acceptance policy.
- Focused replays `reloc_mesh_canonical_r1_20260812` and
  `reloc_mesh_canonical_r2_20260812` both cover source `0..190`, exit `0`, use
  config digest `33f5a23e1cdd6a90`, and contain `45` ReLOC rows with `254`
  columns.
- The two runs no longer differ in raw feature transform, fixed raycast
  PointImage, particle/coarse pose, fine-alignment result, selected delta, or
  final pose-chain facts. The previous calculation-path branches at frames
  `161/172/190` are removed.
- `34` diagnostic cells still differ. `30` are combined match/score hashes on
  ten frames; match identity is unchanged and the active Hough call has
  `useMatchScoreAsWeight=false`, so these are not calculation inputs in the
  current path. The remaining calculation-adjacent facts are consensus target
  point hashes at frames `161/168` and `rawMatchCount` differences of one at
  frames `188/191`.
- The evidence supports retaining canonicalization and moving observation one
  layer earlier. The next diagnostic must distinguish identical frame
  PointImage input with TSDF/MC drift from already-different frame input. It
  must also separate mesh order hashes from set hashes so order-only noise is
  not confused with geometry changes.
- Full `0..298` repeatability verification remains blocked until this focused
  boundary is classified. No threshold, candidate-count, Horn, particle, fine
  ICP, validator, or legacy-product change is justified.

## 2026-08-15 Frame-mesh boundary replay excludes mesh geometry

- Focused replays `reloc_mesh_boundary_r1_20260815` and
  `reloc_mesh_boundary_r2_20260815` both ran Tracking V3 source `0..190`,
  exited `0`, and produced `45` ReLOC rows with the same `277`-column schema.
  Runtime was `95.839s` and `95.587s`.
- Archived CSVs are
  `dist/tracking-v3-smoke40/current_v3/TrackingV3ReLOCPoseChainDiagnostics_reloc_mesh_boundary_r1_20260815.csv`
  with SHA256 `F5466FA4E69E73479B96946C50CAC2C2B1474BE830EEC8775A02CCBB8654AEB4`,
  and
  `dist/tracking-v3-smoke40/current_v3/TrackingV3ReLOCPoseChainDiagnostics_reloc_mesh_boundary_r2_20260815.csv`
  with SHA256 `6AC4CA0B14BC3F82E1066767B5A6280FC6B8DBC146734A47DB70E81D7E867E0D`.
- The frame sequence and schema match exactly. There are `84` differing cells
  on `28` frames. The earliest difference is frame `142`, but it is limited to
  raw Marching-Cubes vertex/triangle order hashes.
- All PointImage position/normal/weight hashes, TSDF tree shift, TSDF leaf
  counts, leaf coordinate/data order and set hashes, raw mesh vertex/triangle
  counts and set hashes, and every canonical mesh count/order/set hash match.
  The current-frame mesh geometry is therefore not the remaining semantic
  owner; unstable raw MC traversal is already neutralized by canonicalization.
- Remaining downstream differences are score-bearing consensus match hashes,
  consensus target-point hashes at frames `161/168/170/173`, and a one-match
  count difference at frame `191`. Consensus match identity/index hashes and
  reference-point hashes remain stable, and no raw transform, particle/fine,
  selected-delta, or final pose-chain field differs in this focused pair.
- Existing feature hashes cover only `Feature3D::index`, not exact feature
  coordinates, RF axes, feature score, or descriptor values. Code inspection
  also confirms pair `(0,1)` uses full-map view `0` as target and current-frame
  view `1` as reference. The differing target-point hashes are therefore
  map-side, while the current-frame reference-point hashes are stable.
- The next diagnostic boundary is canonical full-map mesh -> map/frame feature
  values -> descriptors. Current-frame canonical stability alone cannot rule
  out map materialization. This does not justify threshold or candidate tuning.

## 2026-08-15 Full-map extraction is the earliest remaining split

- Replays `reloc_feature_boundary_r1_20260815` and
  `reloc_feature_boundary_r2_20260815` both exited `0` over source `0..190` in
  `87.078s` and `87.935s`, with `45` ReLOC rows and an identical `293`-column
  schema. CSV SHA256 values are
  `355E763C43C96B29E7C7C5E23C282CC040C3F1E8994C219CA22C11E05236DF5B`
  and `56359B8E5A418928A0D214E83753FB00D2EEE91357A35B52C03B60860782E773`.
- The pair has `452` differing cells on all `45` rows. Canonical full-map
  vertex and triangle order/set hashes differ on every row, while map vertex
  and face counts match exactly (`63201/120161` at frame `142`, then
  `63495/120754`). Current-frame canonical mesh fields remain identical.
- This is not an accepted-history split. Both stdout logs report at line `484`
  the same recovery projection state: ordinal/attempts/success `140`, last
  frame `145`, pose hash `13887063137328804969`, and sequence hash
  `264649737527435468`.
- `LegacyOctreeTsdfBackend::extractMesh()` delegates to
  `RealtimeMarchingCubes::GetShowDataFullOctreeMesh()`. That method combines
  TBB-local chunks into an `unordered_map`, iterates the unordered chunk map,
  and deduplicates vertices by a `1e-5` quantized position/color key while
  retaining the first exact position encountered. Different chunk traversal
  order can therefore change exact representative vertices without changing
  mesh counts or accepted history.
- The evidence-backed repair is stable grid-coordinate chunk ordering before
  deduplication. It is an extraction determinism repair, not a tracking,
  ReLOC-threshold, candidate, fine ICP, validator, or fusion-policy change.

## 2026-08-15 Full-map deterministic merge repair implemented

- `RealtimeMarchingCubes::GetShowDataFullOctreeMesh()` now materializes a
  lightweight `(GridCoord, ChunkMesh*)` view and sorts it by the existing
  lexicographic `GridCoord::operator<` before quantized vertex deduplication.
- The change preserves TSDF data, Marching-Cubes geometry, the `1e-5`
  quantization scale, triangle winding, normal accumulation, and every ReLOC
  acceptance parameter. It only makes the existing first-hit representative
  choice deterministic.
- `TrackingV3LegacyTsdfContract` now extracts the same integrated TSDF mesh
  four times and requires exact float-bit equality for vertices, colors, and
  normals plus exact face-index equality. Build and replay verification are
  pending.

## 2026-08-15 Stable full-map merge closes the focused split

- Release `TrackingV3ContractTest` build and executable pass; Release
  `SlamSample` build passes. The exact-mesh contract uses a non-empty TSDF
  fixture seeded past the full-map MC weight threshold.
- Replays `reloc_map_merge_fix_r1_20260815` and
  `reloc_map_merge_fix_r2_20260815` both exited `0`, took `87.324s` and
  `87.518s` runtime, and produced matching `45x293` CSV schemas. SHA256 values
  are `E912396A88E2D1D771A7AA40BE17630F3B14BC7908AFB35F10C10629C3F1FB1F`
  and `16BA90F2D911F969D76B4B2D19A34BF0278422235C9F479B5D3B6DC05D846215`.
- The only `54` differing cells are
  `frameMeshRawVertexOrderFingerprint` and
  `frameMeshRawTriangleOrderFingerprint` on `27` frames. These are the known
  pre-canonical current-frame MC traversal facts.
- Every calculation-affecting field matches: canonical current-frame mesh,
  canonical full-map mesh, map/frame feature positions and RFs, descriptors,
  match/consensus identities, raw transform, fixed/moving PointImages,
  particle/coarse, fine alignment, selected delta, and final pose chain.
- Stable full-map chunk ordering therefore closes the earliest proven owner.
  Complete `0..298` product-path repeatability is now the active gate.

## 2026-08-15 Complete Tracking V3 relocation recovery verification

- Both complete replays use config digest `33f5a23e1cdd6a90`, source
  `D:\Data\output2608051004_castModel_01\Upper` indices `0..298`, Tracking V3
  smoke mode, VTK off, mesh export on, and harness-only `feedSleepMs=0`.
  Runtime was `138.161s` and `135.572s`; both exited `0`.
- In both runs, `TrackingV3WorldPoseDiagnostics.csv` has `299` rows with
  `216` poses and `83` missing. Source `298` remains accepted. Sources after
  `206` contribute `77` accepted poses in ranges
  `211-230;234;236-272;280-298`; the first recovered source is `211`, with a
  first continuous accepted run of `20` sources.
- ReLOC CSV has `67` attempted rows and `4` accepted rows. The accepted runtime
  frameIds are `142`, `212`, `235`, and `281`, corresponding to source indices
  `141`, `211`, `234`, and `280` in this one-based runtime frame numbering.
  After the target loss, runtime frameId `212` accepts with residual
  `0.010250`, overlap `0.721`, `58567` correspondences, and selected delta
  `1.672mm`; frameId `235` accepts at `0.017066/0.856/10734/4.718mm`; frameId
  `281` accepts at `0.013966/0.787/31168/15.275mm`.
- Run 2 evidence is in
  `reloc_map_merge_full_r2_20260815.stdout.log:652/663/684` for those three
  recovery accepts, line `712` for `216/83`, line `713` for missing ranges,
  line `721` for `trackingReferenceFrames=207`, and line `736` for final mesh
  `66823/127289` with PCA `57.661x29.004x22.809mm`.
- `trackingReferenceFrames=207` is not evidence of prefix-only integration.
  The world CSV marks `75` post-206 sources as tracking-map integrated in
  ranges `211-230;234;237-268;270-272;280-298`; source `298` is both accepted
  and integrated. The unchanged total versus the original live run is
  coincidental because the accepted source set changed.
- Cross-run deterministic artifacts:
  - world CSV SHA256
    `618134F0798F10B0625C4C3E4C90460D35ED9F54C73D667ADE8DB9BA044807DA`;
  - pose CSV SHA256
    `50C038A3E5BA9D70137BA00AD9F7A179BB405C4787AD203CEC69D38E0CAB99A8`;
  - reference CSV SHA256
    `5F02D08E2E1DA4C94C190DB44D1C64830BBC6A52D34891C8A7AFE97A6A6C722A`;
  - world-pose text SHA256
    `F4E9E9F8BAEF6C6F2BCEA813CE2241FAC967E7EFA1286E78DF19334B5850ACB5`;
  - final PLY SHA256
    `CAB9B79C41D5024A9F021C252813C7B954E4490606A3D830E64740252C254DCC`.
- The complete `67x293` ReLOC CSVs differ in `56` cells on `28` frames, only
  `frameMeshRawVertexOrderFingerprint` and
  `frameMeshRawTriangleOrderFingerprint`. All canonical mesh, full-map,
  feature/descriptor, transform, PointImage, particle/fine, selected-delta,
  and pose-chain values match.
- Mesh inspection found `533` connected components, with the largest holding
  `88.36%` of vertices; maximum triangle edge is `0.345520mm`. The same broad
  disconnected-fragment layout exists in the pre-fix offline fingerprint mesh
  (`520` components, largest `88.69%`, PCA
  `57.727x28.638x22.666mm`). Therefore the stable-order repair did not create a
  new gross wrong stitch, but disconnected-fragment cleanup remains distinct
  from the ReLOC recovery fix.
- Product ownership remains Tracking V3. The modified legacy MC code is used
  only behind the V3 TSDF/ReLOC adapter boundary; no legacy product result or
  legacy worker/manager ownership was restored.
