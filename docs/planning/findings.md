# Tracking V3 Active Findings

**2026-11-25 · P2 的两个配准陷阱：** 260921 源 44↔48 的六方向直接平面解覆盖超过 86%，与固定纹理对应却零吻合。源 85/86 有原生 XYZ 先验和普通 ICP 候选通过校验，但以连续性选出的实际提交明显偏离两类独立局部测量。源 88 的低覆盖部分由校正栅格裁切造成，不能把几何验边分母改成共视区后放行。鉴别方法和首断点见[同构建验证](progress.md#2026-11-25--rtlcp2sample-初值对照和-260921-的首断点)。

**2026-11-24 · 两个不同的 P2 缺口：** 260817 的原生目标平面复核和[八帧隔离账本试验](progress.md#260817-返窗八帧隔离写入试验)通过，证明可用原观测在私有副本精确追账；尾窗每帧仍对同一历史锚配准，不能拿其覆盖分数替代独立跨段验边。中段两条观测分量未接通，新增双目单侧深度路线也未通过相邻对照，暂不能判断 84 的离开。不从失跟、无匹配或归档等待推断离开。

**2026-11-23 · 图求解依赖与实验边界：** 当前顶层 CMake 未声明 GTSAM，配置的第三方目录未找到其 CMake 包。先仅供诊断目标使用；旧图分解求解且有旋转限幅，和 GTSAM 联合模型的差异不能直接归咎于数值库。区分依据见[实施方案](2026-11-23-go-mechanism-review-and-next-steps.md#implementation)。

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

## 2026-11-21 · 实时回环实施前核查

- 当前 checkout 的 `SlamSample.cpp` 步长为 1；`graph-optimization` 通过 `TrackingV3ContractTest --group` 直接分发。运行数以启动日志和源 ID 为准。
- `output2607291521_castModel_01/Upper` 可作有序回放基线；原 `2607301352` 路径不在。groupcoded 的三个静态模拟 CSV 可验 packed 输入，不是真实回环序列。未核得带独立标签的真实稀疏正负例。
- 位置积分核、FCGF 的 XYZ SDK 和宿主 full sync 都有可复用部分，分别不代表整条 TSDF、FCGF 输入适配或异步换版已经满足新契约。代码入口与对照实验见[实施手册](2026-11-21-realtime-loop-closure-runbook.md)。

- P0 实测已复现有序输入的 `off / batchEnd` 与独立诊断重融：四次均有 121/121 位姿并实际融合，批末用边为 27/25、最大源帧间隔均为 15。相同模式重跑的原始位姿并不完全一致，后续只能用同一份冻结的观测、RT 和因子来检验优化差异。数据和几何对照记录见 [progress.md](progress.md) 的 `RTLC/P0 基线通过`。

## 2026-11-21 · DSSI 后台优化回放准备

- 用户已指定的 `output2611211535/Upper` 有 2696 帧。原启动包目前配了另一份 2273 帧的 `output2611211550/Upper`；最近的 488 帧日志证实宿主已有自动停止与退出。原包的 `Slam.dll` 仍为 `b0ec307`，仓库 HEAD 已到 `8b5eaa7`，要区分运行版本。

- 已追踪到宿主 V3 的 `GlobalOptimization()` 只入队、`Finish()` 只排批末任务，真正的 `runNextOptimizationCycle()` 只有 SlamSample 和合同调用。DSSI 正常停扫用 Pause，不能靠改 JSON 让实时网格纠偏。本次为自动回放增加独立的批末 shadow 诊断：停扫线程冻结输入后在图快照上求解一次，保持原轨迹和地图；不把停扫求解记为扫描中优化。

- 宿主批末诊断能用真实 DSSI 位姿图完成求解；最长用边 77 帧且无牙位标注，最大位移超 5 mm。优先冻结这个图检查 309 条用边和造成大校正的因素，同时把 12.92 s 的候选检索/验边耗时与图求解分开。P4 使用同一份图和输入，不能将两次回放的网格差当成纠偏改善。

## 2026-11-22 · 更新环境复测

常用 DSSI 路径现已部署提速 EXE、ServiceInterface 和 SLAM，启用一帧预读与每帧增量牙面；全局优化配置仍是 off。常用 INI 指向 1550，本轮沿用先前指定的 1535，避免换数据带入差异。现有批末 shadow 诊断 SDK 和宿主 DLL 仍保存在上次验证目录；使用新 EXE，保留两组工件的身份。

- 更新环境复测仍得到 `ExcessivePoseDelta`，两轮批末最大校正分别为 7.294 mm 和 8.394 mm。优化发生在常规牙面导出之后。三轮在 803 到 846/847 间均有 28–33 s 的牙面回调空窗，发生在批末求解前。

## 2026-11-23 · P1 无输入法向的三条路径

- groupcoded packed 帧在 V3 保留原左相机毫米坐标、原图畸变 UV、event/burst、源行索引与标定引用；亚像素 UV 不构成有序深度。三份静态夹具的位姿均是各自的起扫锚，没有提供连续跟踪证据。
- 左图重投影无法单独验证毫米尺度或右相机基线。保留原右 UV 时可独立核对：+1 mm 右 Tx 控制的左图 P95 不变，右图 P95 升到 30.862 px。真实采集仍需用实际标定及来源证明。
- 缺失法向的点能进入点图并提供点对应；缺法向不等于沿 +Z。CUDA resident TSDF 可只用 XYZ 射线积分；有序 guide raycast 和旧 CPU 八叉树网格仍不能直接使用这类点。P1 的体素积分结果不能作为 P4 稀疏牙面重融、P5 换版或 P6 宿主导出的证据。见 [P1 实测](progress.md#2026-11-23--rtlcp1-稀疏入口合同通过真实跟踪待证)。

- 2026-11-24 用户改为已有真实牙扫后，1535 的 `0.exr` 应按 `rectified_left_camera_mm` 解释，像素取原文件行列，不按原始畸变域转换。`1.exr` 独立存法向，可在回放前排除。其事件 ID 不可从归档恢复；如需占用 packed 元数据字段，须明确仅为不可用标记。见 [此次核验](progress.md#2026-11-24--rtlcp1-改用现有真实-xyz不读取法向)。

## 2026-11-24 · P2 同牙几何与离开后返回是不同证据

- 1535 的 614–621 ↔ 654–661：仅用原始纹理与 XYZ，622–653 的 32/32 帧都找到相同牙冠，而且独立的纯 XYZ 两端投影检查也在名义 0.35、0.50、0.75 mm 容差下找到连续可见证据（599 个公共点位，`dist/rtlc-p2/prototype/temporal-support-8-13.json`）。修正拟合后对应点 P95 下降，只说明两段几何可以对齐。
- 1535 的 520–527 ↔ 2000–2007：原纹理与 XYZ 独立对应 63/64 帧对；留出的 16 对共 943 点。中间 1328–1343 原图显示其他冠；和三个锚的 48 对无有效对应。真实回访的标签不以历史 RT 生成。全跨度无输入法向回放负责验证位姿链、召回和验边，不能拼两次独立起扫的坐标。
- 回访判定需把「持续可见」「有观测证明离开」「未知」分开。无有效深度、失跟或位姿误差未约束时，缺少匹配只能判未知；候选帧间隔和闭环解的位置改变本身不是离开证据。先固定两端共同支持区和连续负例，再核对原位姿下的中间观测。
- 261013 的同病例校准在归档根目录，送入 120 帧的正深度计数和提交记录均独立对账，179–180 仍有同一磨牙的原始数据。首失跟与后续恢复用的旧 TSDF 布局拒绝是两个环节；无源法向返回帧未提交时，不能用旧位姿、独立起扫或原纹理拟合拼上同一轨迹。
- P2 的 1535 局部轨迹误差对单个跨窗刚体变换不可忽略。后验缩窗若同时缩了评分帧，会掩盖问题；偶帧修正插值也可能只救负例。复测沿用整窗留出与原对照。时序方面可将目标牙面 A 表达为同帧共见的稳定邻面 B 的局部坐标，再用中间帧独立测到的 B 验证 A 出界；观测到相邻 B 本身不证明 A 不在视野，实拍误差上界、可用原图合同与牙面身份仍须独立验证。
- 261013 的离线只读 XYZ 诊断路径虽能接到 231，回到同一牙时误差仍约 4.6 mm。窗口间按最近邻覆盖选解，甚至可以将独立牙面对应拉到 6.3 mm；偶帧纹理仅提议初值可减少错牙面位移，但原整窗覆盖不足，不能当闭环。优先用预先固定的牙面身份和独立留出裁决竞争解，不能把配准优化的最近邻等同于身份。原生恢复初值若要验证，仅通过常规精配准和校验；严禁将该轨迹当 accepted-store 数据。
- 261013 的独立 4096 点原生回放在不注入初值和不调校验下达 120/120，解决返回端未提交这一障碍；实际跨段几何仍 0/78。固定的奇帧原始对应在不同注册初值下均差于各帧对独立拟合，回返窗相邻 P95 亦达 1.771 mm。先把子图内误差与跨子图选择错面分别测量；任一新局部估计须原样保留整组奇帧及对照，不能把接受覆盖、单方向最近邻或单独估计的诊断位姿用作过关证据。
- 261013 的高双向覆盖、低正反向差与独立多视图正确性并不等价：辅助偶帧局部网络有明确三角矛盾（4.932 mm 最小差 vs 1.141 mm 上界），将矛盾边作为软残差一起优化也不构成可用局部位姿。1535 窗内覆盖还受视野变化限制；可以给窗口内估计引入共同可见性证据，但产品跨窗验边的原整体留出须持续评分，不能因裁去困难观测而报告通过。
- 从共见邻面推导出界，需要按空间分离的邻面对应复验，并对目标点距邻面中心的外推误差负责。1535 近邻两折可复现，但登记中段的直接 SIFT 和连续 LK 分别最多只剩 15、4 个邻面对应，无法独立约束当地外推。图像裁切、无匹配与前端位姿纵然方向一致，也没有提供独立的物理边界。
- 261013 偶帧 10 边闭合成立，但固定奇帧分数未支持修正，原始身份见证显示数条被保留的边错位。拓扑冗余、双向覆盖及闭合各自必要，然而重复的局部几何会产生有关联的多数错解。后续须在拟合集引入区分牙面的多视角几何，保留竞争假设；外观只供离线审计，不能据此宣称已有产品外观输入。
- 261013 的单帧起伏几何使同牙对应改善，但局部候选仍有同形错位。独立分折的奇帧档案纹理位姿表明，固定整窗缺覆盖大多符合视野不同；各窗局部位姿未对齐的残差又不能靠换跨窗初值抹掉。后续分别验证整窗完整性、预登记共同视野和相机留出对相对位姿的预测，不能按当前拟合残差反选分母。
- 1535 的桥接两路共享部分原观测，不能据此得出物理误差。2386 名义出界 +1.655 mm，但零额外见证误差下四套保守余量均为负。标定文件未记录物理真值验证；左图自投影只检验坐标合同。261013 的旧轨迹/无输入法向原轨迹对后窗的整云出界判断不一致。归档图像的解剖标注可以保留，时序物理误差界仍需独立证据。
- 261013 的 225/231 误差可以靠对窗以外的纯 XYZ 双锚局部定姿显著消除。分开同窗拟合与跨窗测量后，固定跨窗变换已将未参与两路拟合的 48 个同牙点对准到 P95 0.354 mm；整窗覆盖仍不足。两锚使用不同原始观测，但同窗封存锚位姿来自共同网络，不能据两路差推导物理误差。异牙和单向也各自能通过窗内双锚，仍须靠跨窗身份及时间区分。
- 260715 的 63/64 接受与预登记窗全部读回没有转化为可信测量。原生分窗和精确分窗均方向不一致；首位召回、六个可观测方向与输入几何通过是三回事。1535 台扫对端点的定位在屏蔽目标冠后仍成立；中段对台扫只有在封存短跳提案初始化下验证，支持离线离开，但不能把共享边的两条备选路径当独立物理证据。
- 260715 偶帧封存的几何候选明显改善奇帧同牙点误差，但正反拟合在同一组数据上自洽并不足够。分离偶帧组仍差 1.515°/0.555 mm，整窗独立留出也不到 75%。联合局部约束进一步表明，262 即使覆盖 81.62%，仍只有五个可靠方向；需要不同视角或能约束弱方向的独立 XYZ 特征，不能给弱方向补权重。旧档案栅格不是稳定的校正投影，不能根据名义投影或缺匹配断言物理离开。
- 260715 的辅助视角只能把后窗从 14 提到 15/18 方向，前窗和 262 没有补齐。显式 XYZ 地标的独立空间分折大多落在不同竞争解。用独立同牙测量后，两个不参与跨窗拟合的整云组仍只有约 51%/58%；1535 用台扫重新定位也仍只有约 90%/65%。视野差异和原位姿错误同时存在；整窗低覆盖不能单独归因于配准误差。下一次真实正例须事先证明视野有机会达到原全窗门槛，原窗口继续作为困难例保留。
- 1535 的 2386/2387 对左右相机视域的距离和强制入镜反例均支持离线离开标注。固定台扫的像素留出检查与标定参数共同限制结论；反例局部求解不能证明物理误差上界或运行时有独立离开检测。
- 1535 在另一段视野更接近的真实回访上，原始无输入法向 P2 几何已通过 (83.99%/93.32%、0.750°/0.133 mm、六个方向)；同一轨迹中持续可见的另一候选也可过几何门槛。两者还必须依靠独立时序证据区分。固定台扫显示两个端点多边形在中段的出界存在差异，不能把较先牙尖观测整个出界推广到后一端的所有观测。
- 2607291521 的偶帧两条参考路线支持名义冠心离开，但原生有位姿与可信几何仍是不同证据。反向留出和本地冗余不足；即使某两条短跳方向有可靠独立见证，也不能把低覆盖当错配或自动放宽门槛。
- 1535 的 488 在封存共同牙尖上只剩 0.205 mm 名义出界余量，扩大本病例校正画布也不增加余量。纯 XYZ 条件链和不共帧的多视角联合拟合都缺足够独立支撑，特别是 468 和中段的连接断开。即使 488 与邻面汇总云两向覆盖超过 75%，也不足以确保越过端点到中段断口或补齐弱方向。固定台扫上的全区强制重入显著破坏留出拟合，但边缘单点重入代价小，标定与位姿暂缺外部误差界。再补九个独立台扫探针仍只有 488 完全名义出界；不能把单帧或折间一致性转成物理真值。
- 1535 的 488 图像在缺深度区域仍能提供邻面对应，缓解了双边 XYZ 匹配不足；然而从左右时序独立用单边 XYZ 和 488 像素估计时，即使像素留出通过，三维复核仍相差 0.454–1.067 mm P95。不能只按重投影误差或点数判断沿射线方向和非平面位置是否充分受约束。
- 不用任何位姿的三视角纹理闭合与 XYZ 点间距离检查，能在 474/478/498/502 对同一冠区产生独立正证；在已知可见对照 466 也不能重复检出。因此 488 的零见证不能支持出界，检测到标记区仍可见的结果与台扫投影可作互补对照。
- 已有 2607291521 双目归档中，不同历史投影曝光可在同帧独立恢复相近视差，但跨时间还须同时看见足够的独立邻面。单张颜色的全极线匹配会产生大量轴向错配；主动曝光使相邻和端点对照合格，却仍无法给四个中段定姿。实时产品不以特定投影编码作为要求。
- 已有 2608171015 在读奇帧前锁定 10–17 ↔ 206–213，偶帧两条独立路线的完整两向覆盖均超过 83.9%。166 不是缺帧，双目看见不同场景且点云非空；可作为离线时序标注。六个真实缺失的源 ID 必须保留为断口，不能插值、重新编号或作为离开证据。

- 260817 的 156 仍有部分真实几何可配：只用先前 150/152/154 偶帧作上下文，156 正向 93.1%–94.2%，反向 58.4%–61.0%，最多一个独立原观察合格；不能确定唯一位姿。156→158 的双向共同支持低于 1.3%，有效 XYZ 从 98,049 降到 32,362。这是独立于 156 首次 LargeJump 的后续观测退化。
- 260817 后续 ReLOC 的 mapMesh 失败来自恢复投影的有序输入/法向要求，发生在任何 FCGF 候选之前。失跟后的全局返回要区分「检索锚」和「最近提交锚」；普通连续跟踪的陈旧锚限制仍会拒绝跨度大且几何可能正确的返回候选，不能把外部初值伪装成已验 FineAlignment。

- 260817 原生 `--trace` 区分 156 的初值输出（距锚 0.418 mm）和流水线选中的内部 ICP 候选（距锚 8.211 mm / 0.0900 rad）。两者都未提交；156 尚不触发旧地图投影错误。独立几何不能证任一候选是实际运动。整云 PCA 盲召回把正确历史块列在第 13–21，四个偶帧均未进入前四；拟合集上 200→38 两向高覆盖但身份未知。下一步需要能区分牙位且不随整帧视野变化的局部 XYZ 线索。

- 260817 局部 XYZ 距离特征将四个返回偶帧的正确历史块由第 13–21 提至第 1；独立轨迹对照仍显示候选相差最多 11.526°／1.397 mm，八个奇帧的独立局部定姿全未知。孤立后缀同配置 21/21 提交，说明局部连续性有可用信号；历史坐标系续接须重新从多个已隔离的相机观测验证，不能拼接到原世界位姿。相似异牙、无回环在新方法进入原生验边后仍 0/10、0/15；召回不是验收。

- 260817 的同一偶帧联合观测用点到点会产生多个高覆盖但不一致的解；换成仅由有足够单帧 XYZ 邻域支撑的局部平面后，四个正反拟合在独立偶帧交叉评分及 3°/0.35 mm 门槛内一致。成功取决于原场景及方向支持：用相同内核测试 260901 固定无回环窗（原生窗内基准）0/4，通过不了原几何；原 1535 异牙不具备两组各四个独立偶帧，不宣称完成同方法复核。
- 15/17 的无源法向局部定姿不能只靠单侧近端或原始双目曝光。用同组近端的像素位姿引导真实远端图—奇帧图匹配，并各自在另一组的完整支持上做检查，才补齐八个奇帧局部位姿；两锚组可分开复核，但每组的引导和匹配不完全独立，也不是绝对位姿真值。
- 260817 的 84 两条固定失跟前路径仍断开；局部平面无法补齐选定的四条缺边。1535 的纯几何通过仍不能替代时序：原生 Sample 的 `checkChronology` 只有持续可见的正证明，没有把几何拒绝、源缺帧或看不见解释为离开。精确三窗还省略了两个间隔。正向离开需另一套测量及可复核的误差余量。
- 260817 原 4+4 奇帧的整窗、逐相机串接与单相机留出在全部八个封存姿态组合上过原门槛。奇帧 XYZ 未参与跨窗或局部定姿，所有原有限正深度点均在分母内；证据支持下一步在原历史锚下验证恢复。原连续回放返窗 0/8，离线几何不能转成运行时提交或入图边。
- 260817 当前 206 的原始 rank 1 可仅用原提交 10 的有支撑平面精化；历史 14 的检查没用后续视角。已有连续校验器面对该实测约 48 mm 的重访跨度仍拒绝：即便重设诊断比较为真实历史 10，旋转和平移相对锚仍是跨时段量，不是连续帧步长。只读探针上 207 不可达；同病例短前缀证实候选先验后仍需读取下一帧并验证，输入指纹不符会退出；这些不构成长间隔的证据。
- 260817 的 206 原生配准结果固定后，可用原提交 14 交叉核对覆盖、残差、分布和六方向；历史 14 不参与这次配准。原 207 只从 206 的实测位姿开始向历史 10 重新配准，独立通过普通短步校验和历史 14 交叉检查。两个连续观测提供只读几何证据，但两者仍共用历史参考、标定和近期视野；不能推出原跟踪已经恢复、历史位姿正确或相机确实离开后返回。
- 260817 的 84、166 均有真实左右原始曝光且与封存哈希一致。84 是正式提交，独立定姿路径均断；166 仍可看到组织，原轨迹及旧位姿文件均无该源 ID，不能区分离开与遮挡。归档写入间隔也不能当作采集时间或运行时证据。1535 的另一窗口 2370–2377 ↔ 2402–2409 名义出界余量较大，但整窗反向覆盖只有 67.39%，缺与几何通过同一窗的独立离开证据。
- 260817 的 206/207 原生诊断可以在副本依次提交和追账；207 失败时隔离输出仍停在旧游标，重试只补运动历史。原会话不受副本影响；下一帧指纹错误时不启动副本。这个现象只验证账本和私有点图，不能推出正式恢复、TSDF 换版或真正离开。
- 260817 的普通 V3 位姿不能单独用作离开真值。已提交前缀名义投影无整块出界，旧归档在 84 的外扩投影余量较大，但原始纹理/XYZ 的两个独立中段定姿路线仍断。新短连边在不读取两套轨迹的条件下拟合，再比较同一 94 条的支持；旧轨迹整体相符更多，亦有反例，不能当绝对位姿或物理误差界。
- 起段 10→12 的无源法向 Sample 回放中，加入只由 10 和 12 拟合点得到的初值，原生 ICP 可以产生通过独立留出的另一候选，最终仍提交原位姿。私有单帧参考也能得到合格候选。需要检查候选级验证和相对于可能已偏的上个提交的择优；不能靠更长时序或直接把初值视为已接受来补救。
- 源 12 的两条原生路径均校验通过，实际由连续性分支选较短步；同一留出 54/61 对 1/61。源 14 预屏蔽匹配可在两套定姿下唯一支持较准候选，但源 16、18 不够，局部几何择优仍未知。这能定位改善入口，不能把候选当作已修位姿，更不能推出 84 的离开时序。
- 源 12 只在首次原生比较保留主候选，实际会被 TSDF 重试的同值替代位姿覆盖。隔离 Sample 在两次比较中分别核对原绑定后，实际读回主候选；原固定留出 1/61→54/61，三组都按原序号提交 8/8，关闭和错绑复现冻结。后续 13–17 位姿随之改变，精度待证；后到见证只支持局部离线反事实。
- 260817 的返窗局部位姿可以不借历史源 10：206/208/210/212 相邻双向支持平面测量封存后，原八个奇帧 XYZ 的全窗留出在 16 个固定组合上通过。独立起扫虽全提交，源 208 同点位移与支持平面链相差最高 0.746 mm P95；旧隔离历史参考与相邻链差不超过 0.070 mm P95。当前可区分子图几何、原生提交和物理时序，不能用任何一项替代另外两项。
- 同一返窗的 Sample 只读相邻点到面测量已复现独立几何，前后没有改变普通长回放；23–31 的两条早段路径用同一原生测量仍断，邻近对照通过。返窗几何可复现，断口却没有足够几何支撑，不能因此认定源 84 已离开或已获得可入图边。
- 260817 的 29–30 断口扩大为预封存的两侧短子图后，A 的同侧 30↔32 几何拒绝，B 的拟合与固定留出均可有六方向，但四个未拟合相机的双向整窗覆盖只有 47.25%–57.90%。满秩只描述已有对应的局部测量，不能弥补覆盖缺口。未取得早段桥；现有证据优先检查 1535 已通过几何的原生窗能否获得独立离开见证。
- 260822 exp800 在同一封存端点上改用直接双向 LK，相邻源 122 也只留下 5/46 个有支持同点，仍不能把中段低召回解释为离开。两组备选的偶帧粗测同样未达原覆盖门槛，奇帧未读。1535 优先等同病例独立时序或物理误差界，保留其已通过的原生整窗几何。
- 260805 的上颌→下颌→上颌是本地回放人为划段，不能证明原采集真的离开。260921 原始成对曝光能直接显示中间后牙视野，但相似的前牙端点只能提出候选；同样八帧的两个完整窗偶帧双折皆无可用解。要把可辨认的原场景变化与独立几何、真实提交落实在同一窗。

- 1535 462–511 的显式完整分窗保留全部原提交，精确两端整窗几何与旧三窗逐项相同。共同可见支持由旧视图 0/1 补到 4/5，唯一缺口是原 484–491 窗。固定台扫把名义完全出界由 488 扩到 487–489，但两处新探针的原采短步传递都有入界反例；方法间的差超过名义余量。二者均不是真实可见或离开的独立判定。保持现有 75% 整窗门槛、两个负例及持续可见对照，不能用这个候选启动图求解。

- 1535 2370–2377 ↔ 2402–2409 的覆盖缺口在固定台扫两折与原生位姿中都出现。原接受序列的两张附加偶帧 2410、2412 确有新增近点，但三种固定定位下计入全部原始返回点仍只有 73.24%–73.60%。该短窗不再调配准；从既有归档找同时有独立离开和充分共同视野的真实返回，保留原全窗门槛和奇帧留出。

- 260828 原曝光显示前牙候选两端之间确实拍到后牙和软组织，但尚无同窗通过的独立几何。前牙返窗的两个固定跨窗桥有就地解，纹理和原生相邻 XYZ 都没补齐后窗局部定位。原连续回放返窗只提交 200–203；源 200 与两份封存实测相差约 5.42 mm P95。在这个归档上优先查首次失跟和由失跟回到接受态的参考/择优，比继续移窗更有区分力。

- 260828 的相邻纯 XYZ 点到面测量可在当前帧到达时生成因果初值：只给 127 与给 127–130 在 96–130 都有 35/35 原生提交，但后者使 128/129 对独立两折的位移误差 P95 从约 0.98/1.21 mm 收敛到 0.14–0.17 mm；127 两臂仍约 0.42 mm。单初值相同前缀传播到原 96–203 得 84/108，实际 182 起失跟而返窗 0/8。固定 184–188 四个相邻对覆盖、六方向与正反一致均过门槛（最弱覆盖 76.82%、最大同点循环 P95 0.044 mm）。局部可测不等于实时已提交，也不能从 185 向前修补已从 182 断开的世界位姿。参考和择优须针对实际最早中断查证；不能用较多接受数代替完整返窗。
- 260828 连续初值全程也未延续短段收益：61/108，返窗 0/8；142 只在连续臂触发 LargeJump，162 两初值臂都触发 LargeJump。当前优先对同一真实相邻对检查参考、候选与提交链，避免在失跟以后用过时或未提交的锚强接返窗。
- 260828 的 161↔162 存在稳定共同观测。无源法向的双向 LK/XYZ 两折整帧覆盖至少 86.29%，同点位移折间 P95 0.156 mm；恒等下点到面零迭代不是无重叠。断口是原生 ICP 回退时保留的更新量（两臂 8.204/8.377 mm）超出 8 mm 校验上限，有效比较矩阵仅承载原预测。只加一次独立初值可在隔离和长轨迹提交 162；无干预的 163 在隔离拒绝，长轨迹则虽接受但两折均有约 1.15 mm 的全点位置分歧。用两帧真实提交作一次 SE(3) 预测可改善下一帧，需保留齐次末行并用原几何留出验收。接受数量和连续续接均不证明远端已有同牙回访。
- 260828 修复 Sample 外推矩阵齐次末行后，长回放的 163 与两份独立测量相符，87/108 仍只到源 184，原返窗 0/8。向后查到 183 虽恢复提交，但 181→183 跟两份独立桥的 P95 分歧达 3.40–3.42 mm，183→184 仍差约 1.39 mm。184↔185 的两种独立量测却只差 0.10–0.11 mm，指向更早的恢复位姿，而非证明 185 缺共同面。已有 184 提交不足以继续拼接长轨迹。
- 260828 对固定 163–178 做逐相邻独立量测，15 对均可测，C 臂读回仅 2 对相符。首个已测分歧 164 可在同一地图上只换独立初值而修复，且由未参与初值的另一折确认。下一帧 165 仍偏，同一试验新增的 200–203 位姿比无先验时更不符合封存偶帧测量；源 200 是由 184 旧锚普通接受。可见局部 ICP 可达、留存位姿数量与跨段回访正确性是三个不同结论。禁止将后四帧当作部分真边；返窗历史参考须另验。

- 260828 的源 196 用真实历史 96 原生精配，100 原读回下的覆盖 **64.50%/62.55%**，未确认 197；普通两臂、48 个原提交及地图计数完全不变。固定同一几何和候选，按独立历史局部测量评分 100 两方向约 **78%**，原读回 96→100 与该测量却差约 **2 mm P95**。可见源帧和提交指纹核对成功只证明身份，不能替代子图内局部位姿验证。102 即使用独立短段位姿仍低于覆盖门槛；只加 98 的局部目标几何也未改善。下一步分离共视不足与配准偏差，不把 198 通过或后四帧读回解释为整窗恢复。

- 260828 的 196→102 在 12 组固定姿态、原分母上，即使全原始目标点参与仍最高 **74.46%**；344 个持续原始无近点体素中 299 个始终名义投影出界。100 确实补到同一 196 分母的另一部分，但互补不能替代完整返窗。只用同侧原偶帧的双向 LK/XYZ 测量，早窗 **3/3**，返窗 **0/6**；198↔200 的覆盖足，次方向空间跨度不足，202 无可靠同侧边。当前优先核对返窗局部联通性，既不再改对 102 的单视图拟合，也不能把名义出界当成物理离开。

- 260828 的 198↔200 表明整帧覆盖和拟合一致性不能取代空间留出：两侧严格分点后，八组拟合都过整帧，跨拟合同点 P95 最大 **0.128 mm**，但独立留出 **0/8**（最弱 **70.63%**）；98↔100 同法 **8/8**。只能把 198↔200 保留作候选。

- 260828 的 200↔202 表明投影初值能找回少量光流对应，但还不能补齐同侧约束：原拒绝候选用全原始点仍只有 **69.21%/70.52%** 覆盖，带初值光流支持 **0→15**，两折均未通过。大量名义出界依赖未通过的候选和未验证的物理误差界。原返窗不连通，作为困难反例保留；没有新增因子。

- 260817 的 165/166 无可辨牙冠可由两眼独立的被动 L16/R16 曝光直接复看，且发生在缺源 167–171 前；172 以后重新拍到牙冠。两种曝光的跨缺口对应均 **0/9**，同侧检查 **0/6**，不能从匹配失败推断无共视。从真实中段画面得到的离线可见性见证，与同次会话连续性、物理孔径和 V3 普通回放是否提交返窗须分别记账；没有因子。两病例所查 EXR、PNG 与 BMP 也没有能绑定设备时序的文件头字段。

- 260817 下颌初选端窗的主要障碍不同：94–101 ↔ 224–231 有清楚的中段场景变化，但普通返窗无提交，4096 未改善。44–51 ↔ 110–117 两端均原生提交；固定偶帧的支持平面多视图并未补足共同覆盖，八个解用原始目标点也不超过 **59.92%** 的较弱方向，且均只有五方向支持。这些固定解不能作整窗或入图证据，封存奇帧不参与评分。

- 260921 `_28` 归档的 44–51 ↔ 128–135 前牙斑纹可独立从两眼复看，中段实拍后牙。原回放却从 55 起失跟且几何偶帧未通过。54↔55、55↔56 的独立测量证明首断点并非相邻帧缺少共同面；已提交的 52↔53 和 53↔54 也有约 1.1–1.2 mm 的同点分歧。57 起才发生 legacy 有序恢复地图入口拒绝，和 55 的 `LargeJump` 是两个问题。优先定位早期位姿分歧；不以外观、候选重定位或增加接受数取代整窗验边。

- 260921 的位姿分歧已经出现在 **44↔46**（纹理约 3.0 mm P95）和 **46↔48**（纯 XYZ 与纹理约 2.5–2.6 mm），首发时间仍未知。52→54 固定试验中，只切单帧参考仍偏约 2.2 mm，普通地图给相同独立局部初值后约 0.25–0.29 mm。沿用正常地图、逐帧用当前与真实上一提交的 XYZ 提供初值，52→56 四步实际 ICP 读回均由封存量测复核，弱向覆盖最低 86.35%，同点 P95 最高 0.262 mm。原生路径是否能在绑定结束后保持连续，及原 **128–135** 返窗能否独立验边，仍待证。此前缀不能解释为历史位姿已修正。

- 260921 同一长段只给 52–56 初值时，提交由 15/180 到 81/180、首拒到 88，原返窗仍 0/8。56→57 普通读回通过两份 XYZ 量测，但一份纹理折轻微超线；57→58 的读回两种量测都显示明显偏差，此后十个固定相邻对的原读回均与独立几何分歧。把同一初值策略用于 57–59 后，三步真实 ICP 读回都通过两种量测；60 恢复普通初值，虽仍接受，P95 又到 0.84–0.86 mm。说明当前初值在局部有效，且仅靠短时纠正当前读回和推迟失跟不能建立可用返窗。下一步比较由可测几何触发的候选及其拒绝机制，保持原长段、留出和负例。

- 261013 新冻结窗口 **80–87 ↔ 232–239** 的原图支持同牙和中段后磨牙观察。80–239 无源法向基础回放 **99/160、返窗 0/8**；仅在正常处理第 180 帧时给实际 178 锚的局部 XYZ 初值，读回与独立同点 P95 **0.297 mm**，实际提交 **153/160、返窗 2/8**，不把续接后的所有位姿都判合格。230→232 同点分歧 **1.321 mm**；232↔234 纯 XYZ 与纹理相符但较弱覆盖 **71.96%**，234↔236 正反差 **18.679° / 4.878 mm**。不能用 84↔236 的单帧高共视替代整窗，也不应把已接纳的 232 当作准确锚。保留原奇帧；下一步验证历史子图的因果候选，以及它能否区别同牙、异牙和无回环。

- 261013 的当前源 **236** 能纯 XYZ 召回封存的历史 **80–87**（第 1），未拟合源 86 的较弱方向覆盖 **90.88%**；同方法相似异牙、无回环未通过任何候选/精化组合。80→84 的历史读回与八条只用早窗正深度 XYZ 的局部测量差 **0.789–0.816 mm P95**；固定 236 点到点候选换用这些历史测量后，独立纹理同点误差 **0.306–0.321 mm P95**，点到面仍为 **0.457–0.484 mm**。保留原读回：候选误差和子图局部位姿误差必须分开核对，单帧未正式提交或整窗未独立验边时不能发因子。

- 261013 的 236 候选可由原生 ICP 复现，固定独立历史留出为 **92.32%/90.96%**，经局部路径的独立纹理差 **0.245–0.256 mm P95**。紧接的 237 虽过短步校验，固定留出却 **72.62%/59.08%**，不能确认。相反，232 的点到点候选对一帧历史几何覆盖通过，但有两份直接纹理测量各显示约 **1.1 mm** 偏差。这两种结果都要求把召回、局部定位与跨窗复核分别记账，不能据单帧阈值提交或发因子。

- 261013 的 237 确认失败有两个可区分的因素：早窗 86 的原读回偏差使反向覆盖降低约 **7 个百分点**；即使用八个局部位姿复核、对方所有原始点及相同分母，反向仍最多 **70.31%**。名义孔径内缺邻近深度的漏配在各路径下仍超过 300 个；这不是物理遮挡证明。后半返窗两个偶帧过渡在预封存解下也缺足够几何。不能用 236 本身的观测、换帧或视野裁剪充当 237 的独立确认，优先找未参与拟合的补充观察。

- 260715 **648–655 ↔ 776–783** 是实拍牙模的离开/返回人工见证与原生提交对照。正确历史窗有可复核的纯 XYZ 召回，但原生奇帧弱向 **63.05%**，固定全原始点仅 **64.21%**；用更多点或更换跨窗初值均未解决。后窗原生短步与独立纹理测量差 **0.389–0.863 mm P95**，提示先查同侧局部位姿，不能据此断言共视不足或已经找出唯一原因。1535 已通过几何但时序待证，不能和 260715 拼成一个验收正例。见 [取证记录](progress.md#2026-11-25--rtlcp2-260715-原图时序与原生整窗复核)。
- 2026-12-06：在线延迟包含原始帧入图队列和已封存验边队列；T6 独立从提交记录重建。恢复标记是开始/确认帧的稀疏标志，连续稳定帧不能按相同 recoveryEpisodeId 计数。
- 2026-12-06 续测：1.514 s 的首边帧 540 入图结束于 +384 ms，但封好的 532 窗先验边，到 +706 ms 才处理 540。该段每个 8 帧窗的封存本身约 70–87 ms；350 ms 的 T5 聚合按原方案保留。短段 45–130 后跳往原源 534/544/553 的三组均未恢复：FCGF 有粗候选但地图支持为 0，不能作 T2 正例。
- 2026-12-06 加速版：同 Release 回放源 540 首边排队 33 ms、几何 218 ms、聚合 353 ms。模拟实时源 546 首边几何 215 ms。两个正例共 88 条实际准入记录，留出均可读，合拢后固定点对 P95 中位数 0.250–0.253 mm。T2 源 147 确认、155 封窗、跨断口无边；受控转角对照同样无 T2 发布。
- 2026-12-06 末组补测：压力第四轮首边源 45 → 539，封窗 546，末帧提交到发布 624.476 ms；786 对固定留出 P95 25.765 → 0.325 mm。源 145 / 255 / 351 / 386 恢复后均完成跨断口检索，准入 0；进入 T2 检索与实际 T2 发布分别计数。
