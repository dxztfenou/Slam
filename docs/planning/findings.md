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
