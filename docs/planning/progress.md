# Tracking V3 Active Progress

This file is intentionally lightweight. Older detailed progress was archived to:

- `docs/planning/archive/2026-06-16-progress-pre-lightweight.md`
- earlier archive folders under `docs/planning/archive/`

## 2026-06-16 Current Checkpoint

Active scope remains Tracking V3 versus legacy on repo-local `SlamSample`; do not widen to downstream projects.

Current verified status:

- The original full 12-pair matrix has not been fully rerun after the latest reference-lifecycle work, so do not claim full 12-pair closure yet.
- Stage 306 fixed the most obvious retained failure on `bareEquip01_upper 201_500`: V3/legacy valid `297/292`, common `292`, direct mean/p95/max `0.488/0.811/2.208mm` and `0.425/0.663/1.899deg`, adjacent relative mean/p95/max `0.207/0.626/1.667mm` and `0.150/0.603/1.464deg`, runtime `51.766s / 24.328s = 2.13x`. There is no direct or adjacent threshold hit; the old `130->131 @ sourceIndex 331` branch split is now `0.602mm / 0.305deg`.
- Current `201_500` controls are not all strict-close after the latest paired reruns:
  - `bareEquip02_lower`: V3/legacy valid `292/268`, direct mean `0.533mm / 0.318deg`, adjacent max `1.707mm / 2.276deg`, first adjacent hit `202->203 @ sourceIndex 403` on rotation only, runtime `51.485s / 23.547s = 2.19x`.
  - `bareEquip03_upper`: V3/legacy valid `293/281`, direct mean `0.304mm / 0.199deg`, adjacent max `2.195mm / 1.447deg`, first adjacent hit `259->260 @ sourceIndex 460` on translation only, runtime `52.578s / 23.094s = 2.28x`.
  - `bareEquip04_upper`: V3/legacy valid `291/268`, direct mean `0.851mm / 0.779deg`, adjacent max `2.603mm / 1.716deg`, first adjacent hits `296->297` and `297->298`, runtime `53.640s / 23.344s = 2.30x`.
- Speed is no longer the original `16x` gap on the checked rows; current checked rows are roughly `2.1x..2.3x` legacy. This is still not the final efficiency target.

Latest accepted structural conclusion:

- The already-useful fix is separating the dedicated tracking reference TSDF lifecycle from final fusion eligibility. The reference TSDF now receives stable accepted frames needed for tracking continuity instead of being starved by final-fusion cadence/gates.
- The former `bareEquip01_upper 201_500` failure was a recovery-branch lifecycle problem, not a missing raycast reference. Stage 306 keeps the confirmed branch and provisional recovery branch separate instead of letting a forced particle retry immediately poison the single `lastAccepted` state.
- Stage 306's `kAttemptKindProvisionalRecoveryConfirmation` path is contract-tested. The real `bareEquip01_upper 201_500` run did not clearly prove that attempt kind as the final path; the real improvement appears through prior-hypothesis / branch-selection stabilization. Do not overclaim real-data proof for attempt kind `5`.
- Two simple guards that rejected or blocked particle handoff were tested in Stage 304/305 and reverted. They removed the adjacent outlier only by creating a long `130..300` missing block and runtime around `5x`; do not revive that approach.
- `bareEquip02_lower 201_500` is the next best target. Legacy frame `203` uses `initSource=particle`, normal ICP success, `roughResidual=0.065210`, `residual=0.044014`, `corrCount=4308`, no ReLOC. V3 at the same frame selected attempt kind `10` from constant velocity after reference-particle coarse / legacy ICP failed. This is most likely a basin-arbitration issue: a non-reference-coarse prior hypothesis can steal the final pose after the raycast/reference-particle branch fails.
- `bareEquip03_upper 201_500` is a lower-priority local-motion difference: both sides use particle/reference plus legacy ICP around the hit, with similar residual/correspondence, but V3's local motion differs.
- `bareEquip04_upper 201_500` is a ReLOC integration parity issue. Legacy has two ICP failures, then `RELOC_METRIC frameId=296 triggered=true success=true` and `initSource=reloc_particle`; V3 does not yet run an equivalent ReLOC event there.
- Stage 307 tested a narrow-looking but wrong ownership rule: suppressing all same-frame prior-hypothesis replacement after a failed raycast/reference-particle coarse branch. The experiment was reverted. It made `bareEquip02_lower 201_500` look adjacent-safe in one run, but broke coverage badly on controls: `bareEquip01_upper 201_500` fell to V3 valid `115/300` and `bareEquip03_upper 201_500` fell to `61/300`, both with long missing tails. Do not revive this as a guard; the next fix must preserve recovery continuity instead of turning failed coarse branches into hard stops.

## Current Evidence Roots

- `dist/tracking-v3-stage302-reference-low-overlap-01-201`
- `dist/tracking-v3-stage302-reference-low-overlap-04-201`
- `dist/tracking-v3-stage303-generalization-02-201`
- `dist/tracking-v3-stage303-generalization-03-201`
- `dist/tracking-v3-stage306-provisional-branch`
- `dist/tracking-v3-stage306-provisional-branch-controls`
- rejected ownership-suppression experiment:
  - `dist/tracking-v3-stage307-bareEquip02_lower-201_500`
  - `dist/tracking-v3-stage307-controls-201_500`
- rejected guard experiments:
  - `dist/tracking-v3-stage304-particle-provisional-01-201`
  - `dist/tracking-v3-stage305-continuous-particle-guard-01-201`

Validation after reverting the bad guards:

- `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- `git diff --check` reported only existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.

## Next Work

1. Do not block prior-hypothesis recovery globally after failed raycast/reference-particle coarse; Stage 307 showed that creates long missing blocks.
2. Reframe `bareEquip02_lower 201_500` as an arbitration/coverage tradeoff that needs branch continuity, not a hard veto. Any new candidate-ownership rule must keep `bareEquip01_upper` and `bareEquip03_upper` coverage near Stage 306 levels.
3. The next clean structural target is `bareEquip04_upper 201_500` ReLOC parity, because legacy's behavior is explicit there: two ICP failures followed by successful ReLOC and `reloc_particle` initialization. This is a clearer legacy-principle gap than adding more local fit gates.
4. If returning to `bareEquip02_lower`, add coverage-aware contract coverage: a failed coarse branch may defer state ownership, but must not turn recovery into a long missing tail.
5. Verify in this order:
   - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
   - `dist\bin\Release\TrackingV3ContractTest.exe`
   - `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-stage307-<name> --datasets bareEquip02_lower --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`
   - `tools\plot_world_pose_rt_comparison.py` outputs for the same pair.
6. If `bareEquip02_lower 201_500` improves without a missing block or runtime blow-up, rerun `bareEquip01_upper`, `bareEquip03_upper`, and `bareEquip04_upper` on `201_500` as controls.

Efficiency should resume after the branch lifecycle is stable. Do not add broad retries, more per-frame diagnostics, or dataset-specific thresholds as the next move.

## 2026-06-21 bareEquip04 ReLOC Diagnostic Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation.

- Added ReLOC sub-stage export to `TrackingV3PoseDiagnostics.csv`: failure stage, candidate count, selected delta, map/frame mesh counts, raycast-reference quality, coarse result, and fine result.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Reran `D:\Data\output260128_CastModel_bareEquip_04\Upper` range `201..500` into fixed smoke folders:
  - V3: `dist/tracking-v3-smoke40/current_v3`
  - legacy: `dist/tracking-v3-smoke40/legacy_compare`
  - RT plots: `dist/tracking-v3-smoke40/analysis`
- Current result: V3 `284/300`, legacy `260/300`, common `257`; direct mean `0.920mm / 0.589deg`; adjacent relative mean/p95/max `0.200/0.454/1.655mm` and `0.131/0.445/1.667deg`; no adjacent `2mm / 2deg` hit.
- V3 attempted ReLOC on 16 unique missing frames and accepted `0`. All 16 reached `FineAlignment` after successful map mesh, frame mesh, feature ReLOC, raycast reference, and coarse alignment. The failure mode is fine alignment quality: mostly `fineRetVal=7`, zero fine correspondence on many frames, or `fineResidual=1000000` on later frames.
- The older note that this row was mainly a V3-missing ReLOC parity gap is stale for the current tree. Legacy did not have a successful ReLOC near sourceIndex `267`: frameId `67` was ordinary `initSource=particle` ICP success. Legacy feature ReLOC triggered at frameIds `184`, `282`, and `290`, and all three were `success=false reason=fine_regist`.
- Current structural conclusion: do not tune ReLOC thresholds or add layered accepts. The ReLOC adapter now exposes the useful evidence; for this current tree, `bareEquip04_upper 201_500` is adjacent-safe and the remaining ReLOC question is why fine ICP over the ReLOC/raycast/coarse candidate yields no valid correspondence, not why earlier ReLOC stages fail.

## 2026-06-21 Efficiency Pivot

User visual review accepts the current 12-row point-cloud outcome as close enough for the loose replacement signal: loose / visual parity is now `12/12`, while strict RT-adjacent parity remains `4/12`. Do not continue broad stability chasing as the default next move.

Efficiency is now the primary Tracking V3 workstream. The latest current-code timing evidence is `bareEquip04_upper 201_500` under `dist/tracking-v3-smoke40`: V3 `TRACKING_V3_SMOKE_TIMING totalSec=58.077`, while the same legacy smoke40 log is about `24s` by timestamp window, so the current focused estimate is roughly `2.4x` legacy. Do not use the old 2026-06-13 12x V3 matrix artifacts as current algorithm evidence.

The largest current V3 buckets are `mapUpdateSec=18.455` (`integrateFusionMapSec=15.498`), `coarseSec=13.656` (`coarseCalls=330`, `particleTrackSec=9.269`, `buildPointImageSec=3.330`), `referenceSec=10.796` / `refTsdfRaycastSec=11.256`, and `fineSec=8.038` (`alignLegacyIcpSec=6.271`). The implementation plan for the next stage is `docs/planning/2026-06-21-tracking-v3-efficiency-to-1p5-plan.md`.

## 2026-06-22 Efficiency Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Accepted small cut from the active efficiency plan: `trackingV3.legacyOctreeTsdf.enableSpaceContributionStats=false` is behavior-neutral diagnostic-cost removal. Focused `bareEquip04_upper 201_500` was V3 `53.787s`, legacy `23.787s`, ratio `2.261x`, with adjacent max `1.357975mm / 1.183993deg` and no hit.
- Rejected final-fusion guide suppression, routine tracking-reference TSDF suppression, primary coarse skip/arbiter defaults, and shallow adapter-side `PointImage` build caching. Do not revive these as standalone shortcuts.
- Newly rejected candidate: disabling final-fusion TSDF frame-consistency filtering. Focused `bareEquip04_upper 201_500` improved to V3 `45.890s`, legacy `23.359s`, ratio `1.965x`, and stayed adjacent-clean, but controls rejected it: `bareEquip01_upper` regressed to V3 `244.973s`, valid `165/300`, first adjacent hit `128->129 @sourceIndex 329` at `1.818349mm / 2.744166deg`; `bareEquip02_lower` hit `109->110 @sourceIndex 310` at `5.718347mm / 3.875144deg`; `bareEquip03_upper` hit `66->67 @sourceIndex 267` at `2.212429mm / 1.614801deg`.
- Newly rejected candidate: frame-consistency loop micro-optimization inside `LegacyOctreeTsdfBackend::filterInconsistentDepth`. Focused `bareEquip04_upper 201_500` improved to V3 `49.280s`, legacy `23.359s`, ratio `2.109x`, with `integrateConsistencySec=1.763`, but controls rejected it: `bareEquip01_upper` fell to V3 `283.814s` and `126/300` valid with `relocSec=167.941`; `bareEquip03_upper` hit `259->260 @sourceIndex 460` at `2.458877mm / 1.892498deg`; `bareEquip04_upper` hit `281->282 @sourceIndex 482` at `2.095965mm / 1.724096deg`.
- Newly rejected candidate: hot-path final-fusion eligibility-reason timing. It showed useful attribution on `bareEquip04_upper 201_500`: final-fusion cost was dominated by normal eligible integrations (`eligibleCount=122..123`, `eligibleSec=5.122..5.249`) plus a small insufficient-points bypass slice (`32..34` frames, `0.713..0.741s`), with all other reason classes at zero. The instrumentation was reverted because repeated focused runs produced adjacent hits (`14->15 @sourceIndex 215` and `283->284 @sourceIndex 484`). Do not keep per-frame final-fusion reason timers in the default hot path.
- Newly rejected candidate: async final-fusion lifecycle split with synchronous guide-only refresh. Focused `bareEquip04_upper 201_500` improved to V3 `46.717s`, legacy `23.533s`, ratio `1.985x`, with `mapUpdateSec=11.328`, `asyncFusionQueued=146`, `asyncFusionIntegrated=146`, and no adjacent hit. Controls rejected it: `bareEquip01_upper` regressed to V3 `45.899s`, legacy `23.844s`, first adjacent hit `153->154 @sourceIndex 354` at `3.503195mm / 2.173014deg`; `bareEquip03_upper` regressed to V3 `47.994s`, legacy `23.516s`, first adjacent hit `68->69 @sourceIndex 269` at `10.253926mm / 7.771981deg`. `bareEquip02_lower` and `bareEquip04_upper` stayed adjacent-clean. Restored `asyncFusionMapIntegration=false`.
- The experiment config was restored to the safe value. Current safe config remains `deferPrimaryCoarseAlignment=false`, `enablePrimaryCoarseArbiter=false`, `useTrackingReferenceMapForFinalMesh=false`, `asyncFusionMapIntegration=false`, `integrateRoutineCadenceTrackingReferenceMap=true`, and `enableSpaceContributionStats=false`.
- Next structural target should preserve final-fusion guide/history effects while reducing normal eligible final-fusion work, or move to a V3-native reference/initializer replacement that does not hard-skip primary legacy coarse. Do not put `PointImage` / `RangeImage` back into V3 core.

## 2026-06-23 Efficiency Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Tooling fix: `tools/plot_world_pose_rt_comparison.py` no longer fails outright when `matplotlib` is missing. It still emits direct/relative/outlier CSVs and the markdown summary so `run_slam_sample_dataset_matrix.py` can populate RT statistics; PNG plots remain absent in that environment.
- Verification passed: `python -m py_compile tools\plot_world_pose_rt_comparison.py tools\run_slam_sample_dataset_matrix.py`.
- Current safe-config focused rerun, output root `dist\tracking-v3-efficiency-1p5-current`: V3 `52.796s`, legacy `23.807s`, ratio `2.218x`; V3 valid `291/300`, legacy valid `265/300`.
- Runtime buckets remain broad rather than one isolated hot spot: `mapUpdateSec=15.483`, `coarseSec=12.655`, `referenceSec=10.471`, `fineSec=7.211`, `relocSec=2.723`.
- Map split: `integrateTrackingReferenceMapSec=6.784`, `integrateFinalFusionMapSec=5.971`; coarse still dominated by normal primary path, `primaryAttempts=300/331`.
- Primary coarse-vs-prior signal remains mixed: selected+accepted `acceptedWithin1mm2deg=172/263`, but `acceptedOver2mm5deg=32/263`, so a global primary coarse bypass remains unsafe.
- RT statistics are now filled by the plotting fallback. This safe-config rerun had a strict adjacent hit `281->282 @sourceIndex 482` at `3.868183mm / 7.244848deg`. Because this turn only changed plotting/tooling, treat it as current strict-RT variability, not as a new efficiency-candidate regression. Do not reopen broad stability chasing from this alone.
- Next structural target is unchanged: avoid rejected skip/cache/consistency shortcuts; pursue either a deeper final-fusion/reference lifecycle split that preserves guide/history effects, or a V3-native primary initializer replacement that does not hard-skip legacy coarse.

## 2026-06-23 Deferred Final-Fusion Split Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added a default-off legacy-adapter phase boundary for final-fusion work:
  - `LegacyOctreeTsdfBackend::prepareDeferredFusion()` builds the private legacy `PointImage`, runs the existing depth/consistency/raw queue mutation, updates guide/history state, and stores the prepared item inside the legacy backend.
  - `LegacyOctreeTsdfBackend::flushDeferredFusion()` performs only the deferred `fusion_one_frame_speckle_parallel_teeth()` call and increments `integratedFrameCount`.
  - `PointImage` remains private to `LegacyOctreeTsdfBackend`; no V3 core/pipeline/metrics API now owns or transports it.
- `TrackingFusionSurfaceMap` now uses that prepare/flush boundary only when the existing default-off `trackingV3.reference.asyncFusionMapIntegration=true` path is explicitly enabled and the final-fusion backend is `LegacyOctreeTsdfBackend`. Safe config remains `asyncFusionMapIntegration=false`.
- Contract verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- The new contract coverage verifies that deferred prepare does not increment `integratedFrameCount`, preserves raycast guide-history usability before flush, and flush increments the real TSDF integration count while clearing the pending item.
- Focused candidate run with a temporary V3 config (`asyncFusionMapIntegration=true`) did not meet the efficiency gate:
  - Output root: `dist\tracking-v3-efficiency-1p5-deferred-async-focused`.
  - V3 harness `65.983s`, legacy harness `23.867s`, ratio `2.765x`.
  - V3 valid `291/300`, common frames `264`; RT was clean with adjacent relative max `0.721700mm / 0.677512deg`.
  - Runtime worsened instead of improving: `mapUpdateSec=21.474`, `referenceSec=13.650`, `coarseSec=14.120`, `fineSec=9.173`.
- Conclusion: the deeper prepare/flush split is structurally safer than the rejected guide-only async split, but it is not an accepted efficiency path because it makes the focused row slower. Do not run controls for this candidate and do not promote `asyncFusionMapIntegration=true`.

## 2026-06-23 Coarse Attempt Timing Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added behavior-neutral coarse timing attribution to `BasicTrackingPipelineRuntimeSummary` and emitted `TRACKING_V3_PIPELINE_COARSE_ATTEMPT_TIMING`.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun, output root `dist\tracking-v3-efficiency-1p5-current`: V3 `53.415s`, legacy `23.765s`, ratio `2.247x`; V3 valid `289/300`, legacy valid `263/300`, common `263`.
- Runtime buckets: `mapUpdateSec=15.960`, `coarseSec=12.530`, `referenceSec=10.402`, `fineSec=7.254`, `relocSec=3.082`.
- New coarse timing split: primary coarse `11.201s`; particle-prior retry `0.756s`; legacy-ICP rescue `0.541s`; provisional recovery `0.032s`; TSDF retry and accepted probe `0.000s`.
- RT was clean on this run: adjacent relative max `1.882363mm / 1.460661deg`, no adjacent `2mm / 2deg` hit.
- Conclusion: repeated retry/probe coarse calls are not the main savings pool on the focused row. The useful structural target is the normal primary legacy-particle coarse path itself, not caching or suppressing duplicate retry calls.

## 2026-06-23 Rejected Particle Scratch Reuse Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Tested and reverted a legacy `ParticleTrack` allocation-only optimization: reuse per-range `cloudCorr`, `disCorrespond`, and `pointWeight` scratch vectors inside `Count_one_particle_tbb`.
- It did not move the focused row enough to keep:
  - V3 `52.403s`, legacy `23.735s`, ratio `2.208x`.
  - Coarse remained `12.469s`; `particleTrackSec=9.545`; primary coarse timing `10.663s`.
  - First adjacent threshold hit appeared at `15->16 @sourceIndex 216`, `2.105975mm / 1.917879deg`.
- The candidate was reverted. Release rebuild and `TrackingV3ContractTest.exe` passed after the revert.
- Conclusion: the primary legacy-particle cost is not allocation dominated at this level. The next cut should change the primary coarse algorithm/interface shape, not just scratch vector lifetime.

Restored current evidence after the revert:

- Reran `bareEquip04_upper 201_500` into `dist\tracking-v3-efficiency-1p5-current` with the scratch candidate removed.
- V3 `49.996s`, legacy `23.713s`, ratio `2.108x`; V3 valid `290/300`, legacy valid `259/300`, common `259`.
- Runtime buckets: `mapUpdateSec=15.192`, `coarseSec=10.645`, `referenceSec=9.983`, `fineSec=6.842`, `relocSec=2.963`.
- Coarse timing split: primary `9.706s`; particle-prior retry `0.596s`; legacy-ICP rescue `0.281s`; provisional recovery `0.062s`.
- RT was clean: adjacent relative max `0.691694mm / 0.850468deg`, no adjacent `2mm / 2deg` hit.
- Treat this as current safe-config evidence after the rejected candidate was removed, not as an accepted Phase 2f improvement.

## 2026-06-23 Rejected Adapter Native Reference Borrow Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Tested and reverted an adapter-private `LegacyOctreeTsdfBackend` guide-update copy-elision candidate: when the ordered reference frame was the backend's native raycast frame, it borrowed `impl_->raycastReferenceNativeFrame` as a const view instead of copying it into a temporary `PointImage` before `projectGuideFrameFromSource`.
- The change did not put `PointImage` / `RangeImage` into V3 core, pipeline state, or metrics, but the focused row rejected it:
  - V3 `54.568s`, legacy `23.596s`, ratio `2.313x`.
  - Runtime buckets: `mapUpdateSec=15.752`, `referenceSec=11.705`, `coarseSec=11.446`, `fineSec=8.430`.
  - First adjacent hit: `283->284 @sourceIndex 484`, `4.977367mm / 6.949292deg`.
- The candidate was reverted. `git diff --check`, Release rebuild of `TrackingV3ContractTest` and `SlamSample`, and `TrackingV3ContractTest.exe` passed after the revert.
- Reran `bareEquip04_upper 201_500` into `dist\tracking-v3-efficiency-1p5-current` after the revert so the fixed output root is not left with rejected-candidate artifacts:
  - V3 `56.958s`, legacy `23.452s`, ratio `2.429x`.
  - V3 valid `289/300`, legacy valid `267/300`, common `267`.
  - Runtime buckets: `mapUpdateSec=17.560`, `coarseSec=12.742`, `referenceSec=11.514`, `fineSec=7.915`, `relocSec=3.092`.
  - First adjacent hit: `286->287 @sourceIndex 487`, `2.202898mm / 1.386040deg`.
- Treat the restored run as current safe-config variability after the rejected code was removed. Do not repeat this native-reference borrow/copy-elision path without a stronger equivalence proof.

## 2026-06-23 Primary Coarse Route Diagnostic

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added behavior-neutral primary coarse-vs-prior route attribution:
  - `BasicTrackingPipelineRuntimeSummary` now counts accepted primary coarse frames where the comparable V3 prior is close to or far from the selected legacy-particle coarse pose, split by ordered-reference ICP vs legacy ICP route.
  - `SlamSample` emits `TRACKING_V3_PRIMARY_COARSE_PRIOR_ROUTE_SUMMARY`.
  - No initializer, coarse, fine, validation, map-update, config, or threshold behavior changed.
- Verification passed:
  - `git diff --check`
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun, output root `dist\tracking-v3-efficiency-1p5-current`:
  - V3 `54.277s`, legacy `23.455s`, ratio `2.314x`.
  - V3 valid `291/300`, legacy valid `268/300`, common `268`.
  - Runtime buckets: `mapUpdateSec=17.078`, `coarseSec=11.668`, `referenceSec=11.395`, `fineSec=7.523`, `relocSec=2.737`.
  - Primary coarse timing was still the coarse hotspot: `primarySec=10.583`.
  - RT was clean: adjacent relative max `1.027486mm / 1.297897deg`, no adjacent `2mm / 2deg` hit.
- New route evidence:
  - Close accepted coarse-vs-CV bucket: `172` frames; `81` used ordered-reference ICP and `91` used legacy ICP.
  - Large accepted coarse-vs-CV bucket: `28` frames; `9` used ordered-reference ICP and `19` used legacy ICP.
- Conclusion: a future lazy primary initializer should not use only CV/coarse closeness as the bypass signal. About half of the close bucket still flows through legacy ICP, and the large bucket is mostly legacy-ICP-backed. The next structural cut needs to account for fine-route behavior so savings do not just move from primary coarse into legacy ICP or recovery.

## 2026-06-23 Primary Coarse Prior-To-Refined Diagnostic

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added behavior-neutral primary coarse prior-to-refined attribution:
  - `BasicTrackingPipelineRuntimeSummary` now measures, on accepted primary-coarse-selected frames, the distance from the comparable V3 prior to the final refined pose.
  - `SlamSample` emits `TRACKING_V3_PRIMARY_COARSE_PRIOR_REFINED_SUMMARY`.
  - No initializer, coarse, fine, validation, map-update, config, or threshold behavior changed.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun, output root `dist\tracking-v3-efficiency-1p5-current`:
  - V3 harness `49.279s`, legacy harness `23.923s`, ratio `2.060x`.
  - V3 valid `290/300`, legacy valid `260/300`, common valid `260`.
  - Runtime buckets: `mapUpdateSec=15.150`, `coarseSec=11.121`, `referenceSec=9.862`, `fineSec=6.549`, `relocSec=2.837`.
  - Primary coarse timing remained the coarse hotspot: `primarySec=10.523`.
  - RT was clean: adjacent relative max `0.999595mm / 1.081928deg`, no adjacent `2mm / 2deg` hit.
- New prior-to-refined evidence:
  - Accepted primary-coarse-selected frames with comparable prior: `270`.
  - Prior-to-refined within `0.5mm / 1deg`: `85`.
  - Prior-to-refined within `1mm / 2deg`: `183`.
  - Prior-to-refined over `2mm / 5deg`: `25`.
  - In the within `1mm / 2deg` bucket, `77` used ordered-reference ICP and `106` used legacy ICP.
  - In the over `2mm / 5deg` bucket, `9` used ordered-reference ICP and `16` used legacy ICP.
- Interpretation: there is a theoretical prior-only/lazy-primary ceiling on roughly two thirds of the accepted primary-coarse-selected frames, but the same bucket still heavily overlaps legacy ICP. A future structural cut should not simply skip primary coarse and keep the current fine-route policy; it needs a cheap V3-native validation/initializer path that can accept low-delta prior frames before invoking legacy ICP, while preserving recovery for the `25` clearly nontrivial frames.

## 2026-06-23 Rejected Initial Geometry Fast-Accept Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added a default-off fine-aligner candidate:
  - `trackingV3.fineAligner.enableInitialGeometryFastAccept=false` by default.
  - When explicitly enabled, non-coarse / non-particle / TSDF-raycast grounded references can accept the initial pose directly if the existing geometry evaluation already satisfies `minCorrespondences` and `maxCorrespondenceDistanceMm`.
  - This reused existing thresholds and kept `PointImage` / `RangeImage` out of V3 core.
  - `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY` now reports `alignInitialGeometryFastAcceptCandidate`, `alignInitialGeometryFastAccept`, and `alignInitialGeometryFastAcceptRejected`.
- Verification passed before data runs:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- One attempted run under `dist\tracking-v3-efficiency-1p5-current-fastaccept-focused` is invalid as candidate evidence because the temporary V3 config was placed inside the output root and the matrix runner cleaned it before execution. Do not use that root to judge fast-accept behavior.
- Real focused candidate run used config `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.fastaccept.json` and output root `dist\tracking-v3-efficiency-1p5-current-fastaccept-focused2`:
  - V3 config confirmed: `deferPrimaryCoarseAlignment=true`, `suppressLkWhenPrimaryCoarseAlignment=true`, `enableInitialGeometryFastAccept=true`.
  - V3 harness `137.445s`, legacy harness `23.399s`, ratio `5.874x`.
  - V3 valid `141/300`, legacy valid `267/300`, common valid `127`.
  - Missing block: V3 missed `frameId 16..161`, then continued with large accumulated direct offset.
  - Runtime shifted into recovery and extra fine work: `relocSec=57.591`, `fineSec=26.128`, `motionPriorSec=22.073`, `referenceSec=13.420`, `coarseSec=10.927`, `mapUpdateSec=6.043`.
  - Fast accept fired on all eligible low-cost checks: `alignInitialGeometryFastAcceptCandidate=126`, `alignInitialGeometryFastAccept=126`, `alignInitialGeometryFastAcceptRejected=0`.
  - Coarse calls were not structurally eliminated: `total=330`, `deferred=140`, `primaryAttempts=160`, `particlePriorRetryAttempts=85`, `legacyIcpRescueAttempts=84`.
  - RT rejected the candidate: direct mean `33.958mm / 12.962deg`; first adjacent hit `166->167 @sourceIndex 367`, `2.175661mm / 1.471336deg`.
- Conclusion: cheap initial-geometry acceptance after hard primary-coarse defer is unsafe and slower. It accepts locally plausible but globally drifting poses, causes a long missing block plus ReLOC churn, and does not remove enough legacy-particle rescue work. Do not run controls and do not promote this option as an efficiency path. A future primary-coarse cut needs stronger lifecycle state or a V3-native initializer, not a direct initial-pose accept gate.

## 2026-06-23 Rejected Coarse-Initial Geometry Fast-Accept Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added a second default-off fine-aligner candidate:
  - `trackingV3.fineAligner.enableCoarseInitialGeometryFastAccept=false` by default.
  - Unlike the rejected Phase 2i path, this does not defer primary coarse. It keeps the normal legacy-particle primary initializer, then skips fine refinement only when the coarse TSDF-raycast initial pose passes the existing geometry evaluation.
  - The candidate uses existing `minCorrespondences` and `maxCorrespondenceDistanceMm`; no threshold tuning and no `PointImage` / `RangeImage` in V3 core.
  - `TRACKING_V3_FINE_ALIGNER_OPTIONS` now logs `enableCoarseInitialGeometryFastAccept`.
  - `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY` now logs `alignCoarseInitialGeometryFastAcceptCandidate`, `alignCoarseInitialGeometryFastAccept`, and `alignCoarseInitialGeometryFastAcceptRejected`.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused candidate config:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.coarsefastaccept.json`
  - Output root: `dist\tracking-v3-efficiency-1p5-current-coarsefastaccept-focused`
  - Confirmed V3 options: `deferPrimaryCoarseAlignment=false`, `suppressLkWhenPrimaryCoarseAlignment=true`, `enableInitialGeometryFastAccept=false`, `enableCoarseInitialGeometryFastAccept=true`.
- Focused result on `bareEquip04_upper 201_500` rejected the candidate:
  - V3 harness `88.296s`, legacy harness `23.734s`, ratio `3.720x`.
  - V3 valid `189/300`, legacy valid `268/300`, common valid `173`.
  - V3 missed `frameId 229..300` after earlier isolated missing blocks.
  - Fine savings existed but were overwhelmed elsewhere: `alignCoarseInitialGeometryFastAccept=242/243`, `alignLegacyIcpSec=1.371`, yet `relocSec=37.045`, `motionPriorSec=12.383`, `fineSec=13.295`, and `referenceSec=13.215`.
  - Coarse calls increased to `405`: `primaryAttempts=300`, `particlePriorRetryAttempts=87`, `legacyIcpRescueAttempts=15`.
  - RT rejected the focused row: first adjacent hit `11->12 @sourceIndex 212`, `2.630051mm / 1.770696deg`; adjacent relative max `2.886792mm / 3.439166deg`.
- Conclusion: skipping fine refinement after legacy-particle coarse is not a safe standalone cut. It reduces legacy ICP time, but locally accepted coarse poses still perturb lifecycle state enough to trigger recovery churn, extra coarse attempts, and a missing tail. Do not run controls for this candidate. The next structural cut should avoid broad direct-accept shortcuts and instead either improve a V3-native primary initializer or separate final-output work from reference maintenance without starving pose continuity.

## 2026-06-23 Rejected Non-Preferred Ordered ICP Diagnostic Skip

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added a default-preserving fine-aligner option:
  - `trackingV3.fineAligner.evaluateNonPreferredOrderedReferenceIcp=true` by default, preserving existing behavior.
  - A temporary config can set it to `false` to skip ordered-reference ICP evaluation when the candidate is not preferred because legacy ICP rescue/arbitration owns the route.
  - `TRACKING_V3_FINE_ALIGNER_OPTIONS` logs the option.
  - `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY` logs `alignOrderedReferenceIcpSkippedNonPreferred`.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused candidate config:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.skip-nonpreferred-ordered-icp.json`
  - Output root: `dist\tracking-v3-efficiency-1p5-current-skip-nonpreferred-ordered-icp`
  - Confirmed V3 option: `evaluateNonPreferredOrderedReferenceIcp=false`.
- Focused result on `bareEquip04_upper 201_500` rejected the candidate as an efficiency path:
  - V3 harness `51.545s`, legacy harness `23.716s`, ratio `2.174x`.
  - V3 valid `291/300`, legacy valid `266/300`, common `266`.
  - RT was clean: adjacent relative max `0.785856mm / 1.057839deg`, no adjacent `2mm / 2deg` hit.
  - Only `20` ordered-reference ICP evaluations were skipped.
  - Fine timing did not materially improve versus the current safe evidence: `alignOrderedReferenceIcpSec=1.170`, `fineSec=6.813`, total `51.545s`.
- Conclusion: this is not a meaningful structural savings path. It slightly reduces diagnostic/secondary ordered-ICP work and keeps RT clean on the focused row, but the saving ceiling is too low and the total runtime did not improve enough to justify controls. Do not promote the temporary config as an efficiency candidate.

## 2026-06-23 Primary Coarse Accepted ICP Update Diagnostic

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added behavior-neutral primary-coarse accepted update attribution:
  - `BasicTrackingPipelineRuntimeSummary` now counts actual ordered-reference ICP and legacy ICP pose-update sizes on accepted primary-coarse-selected frames.
  - `SlamSample` emits `TRACKING_V3_PRIMARY_COARSE_ACCEPTED_UPDATE_SUMMARY`.
  - No initializer, coarse, fine, validation, map-update, config, or threshold behavior changed.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused safe-config rerun, output root `dist\tracking-v3-efficiency-1p5-current`:
  - V3 harness `50.101s`, legacy harness `23.678s`, ratio `2.116x`.
  - V3 valid `291/300`, legacy valid `264/300`, common valid `264`.
  - Runtime buckets: `mapUpdateSec=15.108`, `coarseSec=11.641`, `referenceSec=10.141`, `fineSec=6.795`, `relocSec=2.536`.
  - Primary coarse timing remained the coarse hotspot: `primarySec=10.935`.
  - RT produced a strict adjacent hit at `198->199 @sourceIndex 399`, `2.858687mm / 1.886975deg`. Because this was a diagnostics-only change and safe-config strict RT has varied across focused reruns, do not treat it as a new efficiency-candidate regression by itself.
- New update evidence:
  - Ordered-reference ICP on accepted primary-coarse frames: `106` frames; `100` within `1mm / 2deg`, `1` over `2mm / 5deg`.
  - Legacy ICP on accepted primary-coarse frames: `159` frames; `136` within `1mm / 2deg`, `11` over `2mm / 5deg`.
  - Legacy ICP average update was `0.721mm / 0.454deg`, max `11.037mm / 7.320deg`.
- Interpretation: there is real fine-side saving potential, but not enough evidence for another direct skip. Offline CSV inspection showed large legacy ICP corrections overlap with the small-correction group in coarse residual/correlation and initial-step signals. The next structural cut should avoid threshold-based coarse-fast-accept or legacy-ICP skip and instead improve a V3-native ordered/reference initializer with explicit fallback for the large-correction tail.

## 2026-06-23 Accepted Ordered-Reference ICP Valid-Candidate Sampling Cut

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Root cause from the previous diagnostic run:
  - Accepted primary-coarse frames where ordered-reference ICP fell back to legacy ICP all had `orderedReferenceIcpFailureCode=5`.
  - `orderedReferenceIcpMovingValid` was only hundreds even though each source frame had tens of thousands of valid points.
  - The old ordered-source sampler applied `maxSourcePoints=2000` to the full image grid before validity filtering, so sparse masks starved the ordered ICP candidate set.
- Code change:
  - `collectOrderedProjectiveSamples` now counts finite valid source candidates first using the existing pixel stride, then applies `maxSourcePoints` as a cap on valid candidates.
  - This is a sampling semantics fix, not a threshold/config change.
  - `PointImage` / `RangeImage` remain out of V3 core; the change stays on V3-native ordered `SurfaceTensor` access.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-current`:
  - V3 harness `49.253s`, legacy harness `23.489s`, ratio `2.097x`.
  - V3 valid `299/300`, legacy valid `262/300`, common `262`.
  - Runtime buckets: `mapUpdateSec=18.533`, `coarseSec=13.316`, `referenceSec=11.108`, `fineSec=2.922`, `relocSec=0.447`.
  - Fine summary: `alignOrderedReferenceIcp=298`, `alignLegacyIcp=0`, `alignOrderedReferenceIcpSec=2.260`, `alignLegacyIcpSec=0.526`.
  - Accepted primary-coarse CSV stats: `orderedReferenceIcpMovingValid` mean `1897`, median `1918`, max `2000`; `orderedReferenceIcpCandidateCorr` mean `1228`, median `1346`.
  - RT was clean on this focused run: adjacent max `1.384354mm / 0.811636deg`, no adjacent `2mm / 2deg` hit.
- `201_500` controls, output root `dist\tracking-v3-efficiency-1p5-201-500-controls`:
  - `bareEquip01_upper`: V3 `48.294s`, legacy `23.784s`, ratio `2.031x`, V3 valid `297/300`, no adjacent hit.
  - `bareEquip02_lower`: V3 `42.495s`, legacy `24.610s`, ratio `1.727x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `51.305s`, legacy `24.162s`, ratio `2.123x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip04_upper`: V3 `44.847s`, legacy `24.681s`, ratio `1.817x`, V3 valid `299/300`, first adjacent hit `297->298 @sourceIndex 498`, `3.371517mm / 2.118567deg`.
- Interpretation:
  - This is an accepted structural fine-bucket cut: controls reduced legacy ICP use dramatically and kept coverage strong.
  - The `bareEquip04_upper` tail strict hit is not a new shape versus earlier current-control evidence, where the same row already hit around `296->297` / `297->298`; do not reopen broad stability chasing from this alone.
  - The change does not reach `1.5x` by itself. Remaining dominant buckets are still map/fusion lifecycle, primary coarse, and TSDF raycast reference.

## 2026-06-23 Rejected Primary-Coarse Defer After Ordered Sampling Fix

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Rationale for retest:
  - Earlier primary-coarse defer candidates failed before ordered-reference ICP source sampling was fixed.
  - After valid-candidate sampling, a temporary V3 config retested only `trackingV3.pipeline.deferPrimaryCoarseAlignment=true`; default config was not changed.
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-primary-after-ordered-sampling.json`.
- Focused `bareEquip04_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-current-defer-after-ordered-sampling`:
  - V3 `44.205s`, legacy `23.509s`, ratio `1.880x`.
  - V3 valid `297/300`, legacy valid `270/300`, common `270`.
  - Coarse was structurally removed from the normal path: `coarseCalls=10`, `deferred=295`, `coarseSec=0.167`.
  - Runtime shifted into motion prior: `motionPriorSec=13.527`; map/reference/fine remained `15.868s / 9.640s / 2.411s`.
  - RT was clean on the focused row: adjacent max `1.945724mm / 1.092434deg`, no adjacent hit.
- `201_500` controls, output root `dist\tracking-v3-efficiency-1p5-201-500-controls-defer-after-ordered-sampling`, rejected default promotion:
  - `bareEquip01_upper`: V3 `45.572s`, legacy `23.738s`, ratio `1.920x`, V3 valid `299/300`, no adjacent hit.
  - `bareEquip02_lower`: V3 `45.316s`, legacy `23.556s`, ratio `1.924x`, V3 valid `297/300`, first adjacent hit `186->187 @sourceIndex 387`, `8.356503mm / 5.644498deg`.
  - `bareEquip03_upper`: V3 `45.242s`, legacy `23.435s`, ratio `1.931x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip04_upper`: V3 `43.391s`, legacy `23.636s`, ratio `1.836x`, V3 valid `297/300`, first adjacent hit `198->199 @sourceIndex 399`, `2.393149mm / 1.560890deg`.
- Conclusion:
  - Ordered sampling fixed enough of the fine path to make coarse defer viable on one focused row, but controls still reject it as a default structural cut.
  - Do not promote `deferPrimaryCoarseAlignment=true` under the current lifecycle.
  - Useful evidence: routine primary coarse can be eliminated mechanically, but without a better motion-prior/lifecycle boundary the cost moves into `motionPriorSec` and causes control-row branch errors.

## 2026-06-23 Rejected Primary-Coarse Arbiter After Ordered Sampling Fix

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Rationale for retest:
  - The existing `enablePrimaryCoarseArbiter` branch is narrower than full primary-coarse defer.
  - Earlier arbiter controls were rejected before ordered-reference ICP valid-candidate sampling was fixed.
  - Temporary V3 config changed only `trackingV3.pipeline.enablePrimaryCoarseArbiter=true`; default config was not changed.
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.primary-coarse-arbiter-after-ordered-sampling.json`.
- Focused `bareEquip04_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-current-arbiter-after-ordered-sampling`:
  - V3 `34.706s`, legacy `23.475s`, ratio `1.478x`.
  - V3 valid `299/300`, legacy valid `261/300`, common `261`.
  - Coarse was reduced but not fully removed: `coarseCalls=122`, `primaryAttempts=118`, `coarseSec=4.201`.
  - Arbiter summary: `considered=298`, `bypassed=182`, `bypassAccepted=181`, `largeStepRejected=114`, `lowReferenceRejected=2`.
  - RT was clean on the focused row: adjacent max `1.722157mm / 1.008054deg`, no adjacent hit.
- `201_500` controls, output root `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-after-ordered-sampling`, rejected default promotion:
  - `bareEquip01_upper`: V3 `41.738s`, legacy `23.687s`, ratio `1.762x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip02_lower`: V3 `36.597s`, legacy `23.640s`, ratio `1.548x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `38.111s`, legacy `23.479s`, ratio `1.623x`, V3 valid `300/300`, first adjacent hit `66->67 @sourceIndex 267`, `2.534784mm / 1.649368deg`; top adjacent outliers also included `259->260` and `260->261` up to `4.013054mm / 2.583579deg`.
  - `bareEquip04_upper`: V3 `34.943s`, legacy `23.487s`, ratio `1.488x`, V3 valid `299/300`, no adjacent hit.
- Conclusion:
  - Arbiter plus ordered sampling is the first focused run to hit the `1.5x` line, and three of four controls are runtime-promising.
  - It still cannot be promoted as the default because `bareEquip03_upper` reintroduces a clear adjacent branch difference.
  - The next structural path should preserve the arbiter's cost shape but add lifecycle evidence that catches these branch-risk windows without threshold trial-and-error.

## 2026-06-24 Rejected Broad Arbiter Accepted-Probe Extension

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Reuse the existing `probeAcceptedLocalBasinWithCoarseAlignment` mechanism for primary-coarse arbiter bypasses.
  - This was intended as a lifecycle probe, not a threshold change: if an accepted bypass looked locally unstable, run a coarse probe and let the normal candidate arbitration choose.
- Implementation was tested and then reverted:
  - Temporarily marked primary-coarse arbiter-bypassed `PoseAttempt`s.
  - Temporarily let `probeAcceptedLocalBasinWithCoarseAlignment=true` apply to those bypassed attempts.
  - Added then removed contract coverage after the real-data run showed the probe was too broad.
- Verification while testing the temporary change passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused result with temporary config `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-probe-existing.json`, output root `dist\tracking-v3-efficiency-1p5-current-arbiter-probe-after-ordered-sampling`:
  - V3 `48.643s`, legacy `23.898s`, ratio `2.035x`.
  - V3 valid `299/300`, legacy valid `265/300`, common `265`.
  - `acceptedProbeAttempts=148`, `acceptedProbeSec=5.875`, `coarseCalls=271`, `fineCalls=486`.
  - Runtime reverted near the safe path: `coarseSec=10.485`, `fineSec=3.909`, `mapUpdateSec=19.386`.
  - RT also failed the focused strict gate: first adjacent hit `286->287 @sourceIndex 487`, `2.089432mm / 1.222352deg`.
- Offline diagnosis of the rejected arbiter controls:
  - `bareEquip03_upper` outliers are not a single bypass-frame symptom. The bad windows include both arbiter-bypassed frames and subsequent primary-coarse frames.
  - The largest `bareEquip03_upper` outliers around `259->260` / `260->261` occur after coarse frames, so a same-frame accepted probe is not the right boundary.
  - Consecutive-bypass cooldown would also be too broad: the arbiter run had many bypass streaks and a max streak of `12`, so a simple cadence rule would likely give back most coarse savings.
- Conclusion:
  - Do not extend `probeAcceptedLocalBasinWithCoarseAlignment` to all arbiter bypasses.
  - The useful evidence remains that the arbiter cost shape can reach `1.5x`; the missing piece is a sharper lifecycle/risk signal for `bareEquip03_upper`, not a broad accepted probe.

## 2026-06-24 Rejected CV-Chain-Limited Primary-Coarse Arbiter

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Preserve the promising `enablePrimaryCoarseArbiter=true` cost shape, but only allow a primary-coarse bypass when the previous accepted pose also came from `MotionPriorSource::ConstantVelocity`.
  - Rationale: the rejected `bareEquip03_upper` arbiter control had bad windows after frames whose previous accepted state came from particle/coarse anchoring. Requiring a continuous CV chain was a lifecycle signal, not a threshold change.
- Implementation was tested and then reverted:
  - Temporarily added a `lastAcceptedPriorSource_ == ConstantVelocity` requirement inside `shouldBypassPrimaryCoarseWithArbiter`.
  - Temporarily added `lastNonCvRejected` to `TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY`.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused result with temporary config `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.primary-coarse-arbiter-after-ordered-sampling.json`, output root `dist\tracking-v3-efficiency-1p5-current-arbiter-cvchain-focused`:
  - V3 `44.435s`, legacy `23.686s`, ratio `1.876x`.
  - V3 valid `299/300`, legacy valid `269/300`, common valid `269`.
  - RT was clean: adjacent relative max `1.368355mm / 1.304849deg`, no adjacent `2mm / 2deg` hit.
  - Runtime shape was too conservative: `coarseCalls=264`, `primaryAttempts=260`, `coarseSec=8.836`.
  - Arbiter summary showed only `40` bypasses and `237` last-non-CV rejections, so the lifecycle gate gave back most of the original arbiter saving.
- Conclusion:
  - Do not promote or keep the CV-chain-limited arbiter behavior. It is safer on the focused row but misses the efficiency target by a wide margin.
  - The next arbiter candidate must be sharper than "previous accepted prior was CV"; otherwise it collapses back toward the safe primary-coarse path.

## 2026-06-24 Primary-Coarse Arbiter Risk-Signal Audit

Scope stayed repo-local: existing `SlamSample` CSV/log artifacts only, no downstream validation and no commit.

- Re-read the accepted safe/control evidence and the rejected arbiter controls after the CV-chain-limited arbiter was reverted.
- Compared `bareEquip03_upper 201_500` safe vs arbiter final per-frame diagnostics around the rejected adjacent-hit windows:
  - First rejected arbiter hit: `66->67 @sourceIndex 267`, `2.534784mm / 1.649368deg`.
  - Later rejected arbiter window: `259->260` / `260->261`, up to `4.013054mm / 2.583579deg`.
- Offline aggregate check across the four `201_500` arbiter controls:
  - `bareEquip01_upper`: `bypass=160`, `bypassAmplified=97`, `priorHypothesis=6`, no adjacent hit.
  - `bareEquip02_lower`: `bypass=162`, `bypassAmplified=106`, `priorHypothesis=9`, no adjacent hit.
  - `bareEquip03_upper`: `bypass=141`, `bypassAmplified=84`, `priorHypothesis=10`, first adjacent hit at `66->67`.
  - `bareEquip04_upper`: `bypass=181`, `bypassAmplified=144`, `priorHypothesis=9`, no adjacent hit.
- Interpretation:
  - The existing local-basin signal "ordered/fine update amplified relative to the initial step" is not specific enough. It is common on rows without adjacent hits, so turning it into another arbiter gate would likely repeat the rejected broad accepted-probe shape.
  - `bareEquip03_upper` is not explained by a single same-frame bypass. The first hit follows a mixed sequence of bypass and primary-coarse frames; the later `259..261` window occurs after primary-coarse frames.
  - Prior-hypothesis replacement appears in the bad neighborhood (`69`, `71`) but after the first adjacent hit, so disabling prior-hypothesis replacement would be too late for the first break and would not be a complete arbiter fix.
- Conclusion:
  - Do not implement a gate based on bypass update amplification, previous-prior source, consecutive-bypass cadence, or same-frame accepted probing.
  - The arbiter path still proves the `1.5x` cost shape is reachable, but the next accepted version likely needs a stronger V3-native primary initializer/reference boundary rather than another post-hoc arbiter risk filter.

## 2026-06-24 Rejected Ordered-Rigid Primary-Coarse Arbiter Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Use the existing V3-native ordered rigid fallback (`MotionPriorSource::SurfaceCorrespondence`) as a primary-coarse replacement prior inside the already default-off primary-coarse arbiter.
  - This was intended as a structural initializer/reference-boundary test, not threshold tuning and not a return of `PointImage` / `RangeImage` to V3 core.
- Temporary implementation was tested and then reverted:
  - Temporarily let `shouldBypassPrimaryCoarseWithArbiter` accept `SurfaceCorrespondence` in addition to `ConstantVelocity`.
  - Temporarily renamed the arbiter rejection counter/log from `nonCvPrior` to `unsupportedPrior` to reflect the wider replacement-prior set.
  - Default source config was not changed.
- Verification before the data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused candidate config and output:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-ordered-rigid.json`
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-ordered-rigid`
  - Config confirmed `enablePrimaryCoarseArbiter=true` and `enableOrderedRigidFallback=true`.
- Focused `bareEquip04_upper 201_500` result:
  - V3 `47.365s`, legacy `23.984s`, ratio `1.975x`.
  - V3 valid `298/300`, legacy valid `264/300`, common valid `264`.
  - RT was clean: adjacent relative max `0.919871mm / 1.008381deg`, no adjacent `2mm / 2deg` hit.
  - Runtime remained too high: `mapUpdateSec=18.012`, `referenceSec=11.236`, `coarseSec=9.446`, `fineSec=3.187`, `motionPriorSec=2.729`.
  - Ordered rigid fallback was active (`poseOrdered=234`), but the arbiter bypassed only `68/296` considered frames; `largeStepRejected=226`, so `coarseCalls` stayed high at `241` with `primarySec=9.261`.
- Conclusion:
  - Do not run controls or promote this candidate.
  - A raw ordered-rigid prior is too often outside the existing arbiter replacement step envelope, so it improves focused RT cleanliness but gives back too much coarse saving.
  - The next structural direction should not simply widen the arbiter to `SurfaceCorrespondence`; it needs a replacement-prior selection boundary that avoids letting a high-confidence but large-step ordered rigid estimate suppress otherwise cheap bypass evidence, or a different V3-native initializer that is closer to the final refined basin before primary coarse is invoked.

## 2026-06-24 Rejected Bounded Ordered-Rigid Arbiter Selection

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Keep the ordered-rigid candidate enabled, but let the primary-coarse arbiter select only replacement priors that already satisfy the existing `1mm / 2deg` replacement step envelope.
  - This avoids letting a high-confidence large-step `SurfaceCorrespondence` candidate block an otherwise usable `ConstantVelocity` bypass.
- Temporary implementation was tested and then reverted:
  - Arbiter candidate selection scanned replacement priors and ignored large-step `ConstantVelocity` / `SurfaceCorrespondence` candidates before choosing the best-confidence bypass prior.
  - Default source config was not changed and no threshold was changed.
- Verification before the data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused config/output:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-ordered-rigid.json`
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-ordered-rigid-bounded`
- Focused `bareEquip04_upper 201_500` result rejected the candidate:
  - V3 `44.131s`, legacy `23.482s`, ratio `1.879x`.
  - V3 valid `298/300`, legacy valid `266/300`, common valid `266`.
  - Runtime still retained too much primary coarse work: `coarseCalls=235`, `primarySec=7.679`, `coarseSec=7.935`, `mapUpdateSec=17.977`, `referenceSec=10.993`.
  - Arbiter bypassed only `71/297` considered frames; `largeStepRejected=224`.
  - RT failed the focused strict gate: first adjacent hit `197->198 @sourceIndex 398`, `2.113844mm / 1.253901deg`.
- Conclusion:
  - Do not run controls or promote this candidate.
  - Bounded selection fixes the candidate-choice semantics but still does not produce the original arbiter cost shape, and it introduces a focused adjacent hit.
  - Ordered rigid in its current same-pixel frame-to-frame form is not a strong enough primary initializer replacement for the `1.5x` path.

## 2026-06-24 Rejected Deferred Primary Coarse + Ordered-Rigid Prior

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Combine `deferPrimaryCoarseAlignment=true` with `enableOrderedRigidFallback=true`.
  - The goal was to use the V3-native ordered rigid prior to replace the missing strength that caused the earlier defer-only controls to regress.
- Temporary implementation was config-only and did not change defaults:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-primary-ordered-rigid.json`
  - Default source config `SlamSample\algPara.json` stayed unchanged.
- Verification before the data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500` result rejected the candidate:
  - V3 `57.770s`, legacy `24.833s`, ratio `2.326x`.
  - V3 valid `297/300`, legacy valid `268/300`, common `268`.
  - RT was clean: adjacent relative max `1.518636mm / 0.894377deg`, no adjacent `2mm / 2deg` hit.
  - Runtime shifted heavily into motion prior and map update instead of being removed: `motionPriorSec=14.927`, `referenceSec=13.176`, `mapUpdateSec=22.729`, `coarseSec=0.409`.
  - Coarse calls collapsed to `11`, but the total got worse than the safe baseline.
- Conclusion:
  - Do not run controls or promote this candidate.
  - Ordered rigid fallback is not enough to rescue defer-primary-coarse as a default efficiency path; it restores RT cleanliness but leaves the lifecycle too expensive.
  - The next structural cut needs either a cheaper V3-native prior that can replace part of the motion-prior cost itself, or a different phase boundary that does not simply move cost out of coarse into motion prior and map maintenance.

## 2026-06-24 Rejected LK Primary-Coarse Arbiter Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Make LK a V3-native replacement prior for the default-off primary-coarse arbiter.
  - This follows the current architecture direction that LK is the preferred replacement direction for particle-prior motion, and avoids adding `PointImage` / `RangeImage` to V3 core.
- Temporary implementation was tested and then reverted:
  - Temporarily included `MotionPriorSource::Lk` in primary-coarse replacement prior selection.
  - Temporarily allowed the arbiter to bypass primary coarse when the selected replacement prior was LK and still satisfied the existing `1mm / 2deg` replacement step envelope.
  - Temporarily renamed the summary step label from `maxCvStep*` to `maxReplacementStep*`.
  - Default source config was not changed.
- Temporary V3 config:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-lk.json`
  - Changed only `trackingV3.pipeline.enablePrimaryCoarseArbiter=true` and `trackingV3.pipeline.suppressLkWhenPrimaryCoarseAlignment=false`.
- Verification before and after the temporary candidate passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500` result rejected the candidate:
  - V3 `52.382s`, legacy `23.726s`, ratio `2.208x`.
  - V3 valid `298/300`, legacy valid `266/300`, common valid `266`.
  - Runtime got worse than the accepted safe run: `motionPriorSec=13.748`, `coarseSec=8.420`, `mapUpdateSec=15.728`, `referenceSec=9.659`.
  - Arbiter bypassed only `88/296` considered frames; `largeStepRejected=206`.
  - RT failed the focused strict gate on rotation: first adjacent hit `197->198 @sourceIndex 398`, `0.703885mm / 2.154007deg`.
- Conclusion:
  - Do not run controls or promote this candidate.
  - LK as currently wired is not a cheap drop-in replacement for routine primary coarse; it gives back too much runtime in `motionPriorSec` and still does not recover the original arbiter bypass volume.
  - The next candidate should not simply enable LK in the existing per-frame prior path. If LK remains the replacement direction, it needs a cheaper retained/lifecycle boundary rather than recomputing it on every routine primary frame.

## 2026-06-24 Predicted-Pose Search-Center Primary Coarse Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Implementation:
  - Added a default-off legacy particle search-center boundary: `trackingV3.fineAligner.legacyParticleReferenceUsePredictedPoseSearchCenter`.
  - `CoarseAlignmentRequest.predictedPose` now can seed the private legacy `ParticleTrack` search center when the option is enabled.
  - The predicted frame-to-map pose is converted to current-to-reference with `orderedReferencePose^-1 * predictedPose`.
  - `PointImage` remains private to the legacy coarse adapter; no `PointImage` / `RangeImage` is added to V3 core, pipeline state, or metrics.
  - `TRACKING_V3_COARSE_ALIGNER_SUMMARY` now reports `predictedPoseSearchCenterCount`, last predicted source, and last predicted step.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Search-center only focused result:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.predicted-search-center.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-predicted-search-center`.
  - `bareEquip04_upper 201_500`: V3 `39.413s`, legacy `23.684s`, ratio `1.664x`.
  - V3 valid `299/300`, legacy valid `263/300`, no adjacent hit.
  - Runtime shape: `coarseCalls=304`, `coarseSec=9.592`, `motionPriorSec=0.532`, `mapUpdateSec=15.574`.
  - Conclusion: predicted search-center alone is a real structural improvement versus the safe band, but not enough to reach `1.5x`.
- Search-center plus primary-coarse arbiter focused result:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.predicted-search-center-arbiter.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-predicted-search-center-arbiter`.
  - `bareEquip04_upper 201_500`: V3 `33.671s`, legacy `23.569s`, ratio `1.429x`.
  - V3 valid `299/300`, legacy valid `270/300`, no adjacent hit.
  - Runtime shape: `coarseCalls=121`, `primarySec=3.792`, `coarseSec=3.945`, `motionPriorSec=0.526`, `mapUpdateSec=15.407`.
  - Arbiter preserved the useful cost shape: `bypassed=183/298`, `bypassAccepted=182`.
- `201_500` controls with search-center plus arbiter:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-predicted-search-center-arbiter`.
  - `bareEquip01_upper`: V3 `41.900s`, legacy `23.801s`, ratio `1.760x`, V3 valid `297/300`, no adjacent hit.
  - `bareEquip02_lower`: V3 `36.669s`, legacy `23.573s`, ratio `1.556x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `37.567s`, legacy `23.576s`, ratio `1.593x`, V3 valid `297/300`, first adjacent hit `73->74 @sourceIndex 274`, `2.032724mm / 1.156314deg`.
  - `bareEquip04_upper`: V3 `34.383s`, legacy `23.589s`, ratio `1.458x`, V3 valid `299/300`, no adjacent hit.
- Conclusion:
  - This is the strongest current structural candidate: it keeps the arbiter's `~1.5x` cost shape while avoiding the old broad recovery/runtime failures and reducing the previous `bareEquip03_upper` arbiter regression from multiple large outliers to one near-threshold translation-only adjacent hit.
  - Do not promote it directly to the default yet because `bareEquip03_upper` is still not strict-clean on controls.
  - It is reasonable to either run the full 12-row matrix under this candidate for the loose replacement signal, or inspect the single `bareEquip03_upper 73->74` hit before promotion. Do not solve that hit with threshold tuning or broad accepted probes.

## 2026-06-24 Rejected 12-Row Predicted Search-Center + Arbiter Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Full 12-row matrix was run with:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.predicted-search-center-arbiter.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-12x-predicted-search-center-arbiter`.
- Efficiency summary:
  - `bareEquip01_upper`: `000_300` `40.900s / 23.775s = 1.720x`, `201_500` `40.426s / 23.765s = 1.701x`, `301_600` `39.786s / 25.680s = 1.549x`.
  - `bareEquip02_lower`: `000_300` V3 `201.009s` with only `99` valid poses and legacy exited with `3221225477`; `201_500` `37.918s / 23.492s = 1.614x`; `301_600` `37.284s / 23.569s = 1.582x`.
  - `bareEquip03_upper`: `000_300` `38.127s / 23.954s = 1.592x`, `201_500` `39.417s / 23.593s = 1.671x`, `301_600` `42.852s / 25.791s = 1.662x`.
  - `bareEquip04_upper`: `000_300` `180.556s / 23.698s = 7.619x` with only `19` valid poses; `201_500` `40.639s / 23.180s = 1.753x`; `301_600` `139.046s / 23.408s = 5.940x` with only `206` valid poses.
- RT / coverage failures:
  - Strict adjacent-clean count was only `6/12` by first-adjacent-hit reporting.
  - `bareEquip01_upper 000_300` had direct mean `14.048mm / 8.820deg`, first adjacent hit `69->70 @sourceIndex 69`, and relative max `17.903mm / 11.985deg`.
  - `bareEquip01_upper 201_500` hit `130->131 @sourceIndex 331` at `1.861mm / 11.655deg`; `301_600` hit `52->53 @sourceIndex 353` at `2.337mm / 1.438deg`.
  - `bareEquip03_upper 000_300` hit `92->93 @sourceIndex 92` at `3.451mm / 1.859deg`; `201_500` hit `69->70 @sourceIndex 270` at `2.175mm / 1.472deg`.
  - `bareEquip04_upper 000_300` had only `19/301` V3 valid poses and hit `16->17 @sourceIndex 16` at `3.476mm / 1.522deg`.
  - `bareEquip04_upper 301_600` did not report an adjacent threshold hit, but the `206/300` V3 valid-pose coverage and `5.940x` runtime are a broad replacement failure.
- Conclusion:
  - Reject `predicted-search-center + enablePrimaryCoarseArbiter` as a broad/default candidate.
  - Keep `trackingV3.fineAligner.legacyParticleReferenceUsePredictedPoseSearchCenter` as a default-off primitive because it is structurally useful on focused rows and does not put `PointImage` / `RangeImage` back into V3 core.
  - Do not pair it globally with `enablePrimaryCoarseArbiter=true`; the 12-row failures are early-range coverage/lifecycle collapses, not a threshold problem.
  - Next direction should be a lifecycle/initializer boundary that preserves the focused `~1.5x` cost shape without enabling arbiter bypass during bootstrap, early missing-pose patterns, or coverage-risk states. Avoid dataset-specific guards, threshold trial-and-error, and broad accepted probes.

## 2026-06-24 Rejected No-Particle Search-Center Filter

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The 12-row failures with predicted search-center plus arbiter had `lastPredictedPoseSource=5` on the worst rows, while the focused success row ended with `lastPredictedPoseSource=2`.
  - Avoid feeding `MotionPriorSource::ParticleFallback` back into the private legacy `ParticleTrack` search center, so the legacy particle coarse path is not guided by a legacy-particle-derived prediction.
  - This is a structural source-boundary test, not threshold tuning and not a return of `PointImage` / `RangeImage` to V3 core.
- Implementation:
  - Added default-compatible option `legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter`, defaulting to `true`.
  - Added `particleFallbackPredictedPoseSearchCenterSkipped` to `TRACKING_V3_COARSE_ALIGNER_SUMMARY`.
  - Added contract coverage that `MotionPriorSource::ParticleFallback` is skipped when the option is `false`.
  - Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.predicted-search-center-arbiter-no-particle-center.json`.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`.
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-predicted-search-center-arbiter-no-particle-center`.
  - V3 `37.160s`, legacy `23.661s`, ratio `1.571x`.
  - V3 valid `299/300`, legacy valid `261/300`, common valid `261`.
  - Filter was active but sparse on this focused row: `predictedPoseSearchCenterCount=122`, `particleFallbackPredictedPoseSearchCenterSkipped=2`.
  - Runtime shape stayed close but missed the target: `coarseCalls=127`, `coarseSec=4.407`, `motionPriorSec=0.586`, `referenceSec=10.217`, `mapUpdateSec=17.014`.
  - RT failed the focused strict gate: first adjacent hit `291->292 @sourceIndex 492`, `7.762923mm / 4.787431deg`.
- Conclusion:
  - Reject this candidate and do not run controls.
  - The ParticleFallback feedback-loop boundary is useful diagnostic plumbing, but this specific source filter gives back too much focused efficiency and introduces a tail RT hit.
  - The next candidate should not simply remove ParticleFallback search-center guidance globally; it needs a lifecycle-aware boundary that protects early coverage failures without disturbing late focused-row particle-guided recovery.

## 2026-06-24 Rejected Contiguous-Only Particle Search-Center Filter

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Keep ParticleFallback predicted search-center guidance for contiguous tracking, but suppress it when the last accepted frame is not adjacent to the current frame.
  - This targets the 12-row long-missing/recovery-collapse shape without removing late focused-row particle guidance.
- Implementation:
  - Added `lastAcceptedFrameId` to `CoarseAlignmentRequest`.
  - Added default-compatible option `legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter`, defaulting to `true`.
  - Added `nonContiguousParticleFallbackPredictedPoseSearchCenterSkipped` to `TRACKING_V3_COARSE_ALIGNER_SUMMARY`.
  - Added contract coverage for skipping non-contiguous ParticleFallback search-center while preserving contiguous ParticleFallback search-center.
  - Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.predicted-search-center-arbiter-contiguous-particle-center.json`.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`.
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Focused `bareEquip04_upper 201_500`:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-predicted-search-center-arbiter-contiguous-particle-center`.
  - V3 `38.652s`, legacy `23.760s`, ratio `1.627x`.
  - V3 valid `299/300`, legacy valid `260/300`, common valid `260`.
  - RT was clean: adjacent max `0.847833mm / 0.749587deg`, no adjacent hit.
  - The filter was active but sparse: `predictedPoseSearchCenterCount=118`, `nonContiguousParticleFallbackPredictedPoseSearchCenterSkipped=1`.
- Same-binary A/B of the original predicted-search-center + arbiter config:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-predicted-search-center-arbiter-rerun`.
  - V3 `38.135s`, legacy `23.599s`, ratio `1.616x`.
  - RT failed the focused strict gate: first adjacent hit `290->291 @sourceIndex 491`, `6.792147mm / 6.497306deg`.
  - Interpretation: the original candidate is no longer robust in this current tree/run context; the contiguous-only boundary improves RT cleanliness but does not restore the earlier `1.429x` focused timing.
- `201_500` controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-predicted-search-center-arbiter-contiguous-particle-center`.
  - `bareEquip01_upper`: V3 `40.734s`, legacy `23.822s`, ratio `1.710x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip02_lower`: V3 `37.438s`, legacy `23.347s`, ratio `1.604x`, V3 valid `299/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `42.345s`, legacy `23.056s`, ratio `1.837x`, V3 valid `297/300`, first adjacent hit `73->74 @sourceIndex 274`, `2.146706mm / 1.603528deg`.
  - `bareEquip04_upper`: V3 `38.140s`, legacy `23.637s`, ratio `1.614x`, V3 valid `299/300`, no adjacent hit by the summary gate.
- Conclusion:
  - Reject this candidate and do not run the 12-row matrix.
  - It is a cleaner lifecycle boundary than the global ParticleFallback filter, but it still misses the focused efficiency target and leaves the known `bareEquip03_upper 73->74` strict hit.
  - The remaining structural problem is not only ParticleFallback search-center feedback; the cost floor is now mostly `mapUpdateSec` plus residual primary coarse work. The next candidate should either reduce map/fusion hot-path work without starving guide/history, or replace more primary coarse work without post-hoc broad probes.

## 2026-06-24 Rejected Final-Fusion Cadence Lifecycle Counter

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Replace the current `frameId % routineFusionFrameStride` final-fusion cadence with a policy-local routine-candidate counter.
  - The intent was to make final-fusion cadence follow the fusion lifecycle rather than source/start-frame parity while keeping dedicated tracking-reference TSDF updates enabled for cadence-skipped frames.
  - This was a structural lifecycle test, not a threshold or parameter sweep.
- Implementation and verification:
  - Temporarily added a routine-candidate counter in `FusionEligibilityPolicy` plus `TRACKING_V3_FUSION_ELIGIBILITY_SUMMARY` reporting and contract-test updates.
  - `git diff --check` passed with only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused default-config result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-cadence-lifecycle`.
  - `bareEquip04_upper 201_500`: V3 `42.665s`, legacy `23.717s`, ratio `1.799x`.
  - V3 valid `299/300`, legacy valid `267/300`, no adjacent hit.
  - Runtime shape: `referenceSec=9.581`, `coarseSec=11.582`, `fineSec=2.508`, `mapUpdateSec=16.247`.
  - Final-fusion frame count did not drop: `TRACKING_V3_LEGACY_OCTREE_TSDF_SUMMARY frames=171` versus the earlier safe band around `166`; this is not a direct final-fusion cost cut.
- Focused predicted-search-center combination:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-cadence-lifecycle-predicted-search-center`.
  - V3 `41.302s`, legacy `23.469s`, ratio `1.760x`.
  - V3 valid `299/300`, legacy valid `269/300`, no adjacent hit.
  - Runtime shape still had `mapUpdateSec=16.220`, `referenceSec=9.629`, `coarseSec=10.426`.
  - This combination stayed clean but missed the target and was slower than the earlier predicted-search-center-only focused result.
- `201_500` controls rejected the default-config cadence lifecycle counter:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-cadence-lifecycle`.
  - `bareEquip01_upper`: V3 `282.554s`, legacy `23.944s`, ratio `11.801x`, V3 valid `127/300`; recovery thrash dominated (`relocSec=161.357`, `fineSec=43.562`, `motionPriorSec=35.567`).
  - `bareEquip02_lower`: V3 `42.535s`, legacy `23.497s`, ratio `1.810x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `44.353s`, legacy `23.329s`, ratio `1.901x`, V3 valid `299/300`, no adjacent hit.
  - `bareEquip04_upper`: V3 `42.269s`, legacy `23.085s`, ratio `1.831x`, V3 valid `299/300`, no adjacent hit.
- Conclusion:
  - Reject the policy-local routine-candidate cadence counter.
  - The focused row looked faster and RT-clean, but the control-row `bareEquip01_upper` coverage/runtime collapse is a hard failure.
  - The temporary behavior/log/test changes were reverted after the rejection; build and contract test passed again.
  - Do not revisit final-fusion cadence by replacing `frameId % stride` with a naive lifecycle counter. A future map/fusion cut needs a stronger state signal that avoids bootstrap/coverage collapse and reduces actual final-fusion work instead of merely shifting cadence phase.

## 2026-06-24 Arbiter-Bypass Diagnostic Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Offline CSV review of the rejected arbiter runs showed that the `bareEquip03_upper` adjacent RT outliers were not isolated to frames where primary coarse was bypassed. Several large pairs still had primary coarse on both frames, and `ReferenceDiagnostics` around the risk windows did not expose a clean reference-provenance boundary.
- The current low-observable arbiter gate is based on `reference.validCount / sourceValidCount`; directly changing that threshold would be parameter trial-and-error, so it was not pursued.
- Added behavior-neutral diagnostics to make the next analysis less indirect:
  - `TrackingFrameSummary::primaryCoarseArbiterBypassed`
  - `TrackingFrameSummary::referenceSourceValidCount`
  - `TrackingV3PoseDiagnostics.csv` now exports the arbiter-bypass flag plus reference valid/source-valid/overlap/support fields.
- Verification passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused default-config CSV validation:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-diagnostics-arbiter-bypass`.
  - `bareEquip04_upper 201_500`: V3 `46.394s`, legacy `23.787s`, ratio `1.951x`; V3 valid `299/300`, legacy valid `266/300`, common `266`.
  - RT was clean: adjacent relative max `1.478037mm / 1.017200deg`, no adjacent `2mm / 2deg` hit.
  - Default config has `enablePrimaryCoarseArbiter=false`; the new CSV field was present and `frameSummaryPrimaryCoarseArbiterBypassed` stayed `0/325`, as expected.
- Conclusion:
  - This checkpoint does not achieve the `1.5x` target and should not be treated as a performance candidate.
  - The accepted runtime state remains above target; the next structural candidate still needs to reduce map/fusion hot-path work without starving guide/history, or replace more primary coarse work without broad probes or threshold tuning.

## 2026-06-24 Rejected Cached/Guide Primary Reference Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Use a guide/map-projective primary reference on normal contiguous frames so the hot path can avoid TSDF raycast reference work, while keeping TSDF raycast plus legacy particle coarse as fallback.
  - This was a structural reference-provider/lifecycle test, not threshold tuning and not a `PointImage` / `RangeImage` core change.
- Temporary implementation and config:
  - Added a default-off `BasicTrackingPipelineOptions::preferCachedGuidePrimaryReference` and JSON/log plumbing.
  - When enabled on a contiguous accepted frame with a retained last frame, the primary attempt requested `ReferenceSource::Cached`; bootstrap and non-contiguous recovery stayed on the existing source selection.
  - Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.cached-guide-primary.json`.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`.
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Focused `bareEquip04_upper 201_500` rejected the candidate:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-cached-guide-primary`.
  - V3 `69.666s`, legacy `23.550s`, ratio `2.958x`.
  - V3 valid `300/300`, legacy valid `268/300`, common `268`.
  - RT failed the focused gate: first adjacent hit `146->147 @sourceIndex 347`, `4.659950mm / 2.547506deg`; direct max `9.314161mm / 5.532292deg`.
  - Runtime worsened instead of improving: `referenceSec=24.820`, `fineSec=12.435`, `coarseSec=9.256`, `mapUpdateSec=13.399`.
  - The attempted guide path did not actually remove TSDF reference cost: `referenceBuilds=466`, `tsdfRaycastCandidate=466`, `tsdfRaycastReference=235`, and `guideFrameReference=151`. The guide attempts created extra reference/fine work and then still fell back through TSDF on many frames.
- Conclusion:
  - Reject the cached/guide primary reference candidate and do not run controls.
  - The temporary code/log/config-facing option was reverted after the rejection; `git diff --check`, Release rebuild, and `TrackingV3ContractTest.exe` passed again.
  - A future reference cut must avoid the double-build shape explicitly; simply inserting guide primary before the existing TSDF rescue path gives back the reference savings and creates RT branch errors.

## 2026-06-24 Rejected Arbiter Lifecycle Guard Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The rejected arbiter control row showed the `bareEquip03_upper` `66->67` adjacent RT hit after a `finalAttemptKind=10` prior-hypothesis branch and only one following primary-coarse accepted anchor.
  - Temporarily require two consecutive accepted primary-reference anchors before allowing `enablePrimaryCoarseArbiter` to bypass primary coarse again.
  - This was a lifecycle-state guard, not RT threshold tuning and not a `PointImage` / `RangeImage` core change.
- Temporary implementation:
  - Added an internal `consecutivePrimaryReferenceAcceptedCount_` guard to `BasicTrackingPipeline`.
  - Added a `primaryCoarseArbiterUnstableLifecycleRejectCount` summary/log field so the run could show how much bypass work was suppressed.
  - The code was reverted after the candidate was rejected.
- Verification before data runs passed:
  - `git diff --check` reported only the existing CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`.
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-lifecycle-guard-focused`.
  - V3 `40.736s`, legacy `23.767s`, ratio `1.714x`.
  - V3 valid `299/300`, legacy valid `269/300`, common `269`.
  - RT was clean: adjacent relative max `1.109817mm / 0.848590deg`, no adjacent `2mm / 2deg` hit.
  - Runtime shape: `coarseCalls=142`, `coarseSec=5.414`, `referenceSec=11.201`, `fineSec=2.716`, `mapUpdateSec=18.461`.
  - Arbiter summary: `considered=298`, `bypassed=162`, `unstableLifecycleRejected=31`.
- `bareEquip03_upper 201_500` canary result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-lifecycle-guard-bareEquip03`.
  - V3 `39.967s`; legacy timing was not needed for acceptance because RT rejected the candidate.
  - V3 valid `300/300`, legacy valid `282/300`, common `282`.
  - The previous `66->67` hit was reduced below threshold, but the risk moved to `259->260 @sourceIndex 460` at `4.780141mm / 3.178644deg`, followed by `260->261` at `4.613011mm / 2.935025deg`.
  - Arbiter summary: `considered=297`, `bypassed=136`, `unstableLifecycleRejected=23`.
- Conclusion:
  - Reject the lifecycle guard candidate and do not run full controls.
  - The signal is real enough to change the early `66->67` window, but it is not a safe or sufficient structural fix: it gives back too much focused-row speed and shifts the `bareEquip03_upper` branch error to a later window.
  - Do not solve the arbiter rejection with a simple post-non-primary cooldown or stable-anchor count. The next arbiter attempt needs a sharper state signal than recent final-attempt kind.

## 2026-06-24 Rejected Arbiter Absolute-Support Guard Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Current safe-state cleanup:
  - Removed the reintroduced adapter-private native-reference borrow/copy-elision code from `LegacyOctreeTsdfBackend.cpp`; that Phase 1k path was already rejected and documented.
  - `git diff --check` passed with only the known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - Refreshed focused safe-config evidence at `dist\tracking-v3-efficiency-1p5-current`: `bareEquip04_upper 201_500` V3 `44.645s`, legacy `23.650s`, ratio `1.888x`; V3 valid `299/300`, legacy valid `267/300`, no adjacent `2mm / 2deg` hit. Runtime buckets were `mapUpdateSec=18.038`, `coarseSec=10.968`, `referenceSec=10.146`, `fineSec=2.577`.
- Hypothesis:
  - Offline review of `dist\tracking-v3-efficiency-1p5-current-arbiter-bareEquip03-diagnostics` showed the `bareEquip03_upper` `66->67` hit was not on a bypassed frame. A preceding frame `62` was bypassed with low absolute TSDF raycast support (`referenceValidCount=484`) even though coverage ratio was above the arbiter's `0.0075` low-reference gate.
  - Temporarily extend the arbiter low-observable reference check to reject bypass when `reference.validCount <= kLowObservableOrderedReferenceIcpMaxCorrespondence` (`512`), reusing an existing low-observable constant rather than adding a new threshold.
- Temporary implementation:
  - Added the absolute-support check inside `BasicTrackingPipeline`'s `lowObservableReferenceForPrimaryCoarseArbiter`.
  - Added a focused contract test that kept coverage ratio above the existing low-reference gate but forced absolute support to `512`, expecting primary coarse to run instead of arbiter bypass.
- Verification before data run passed:
  - `git diff --check` reported only the existing CRLF warnings.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`.
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Focused `bareEquip04_upper 201_500` result:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.primary-coarse-arbiter-after-ordered-sampling.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-abs-support-focused`.
  - V3 `39.454s`, legacy `23.424s`, ratio `1.684x`.
  - V3 valid `299/300`, legacy valid `265/300`, common `265`.
  - Runtime shape stayed arbiter-like but missed the target: `coarseCalls=125`, `coarseSec=4.733`, `referenceSec=10.799`, `fineSec=2.499`, `mapUpdateSec=18.647`.
  - Arbiter summary: `considered=298`, `bypassed=179`, `largeStepRejected=116`, `lowReferenceRejected=3`.
  - RT rejected the candidate on the focused gate: first adjacent hit `197->198 @sourceIndex 398`, `2.021015mm / 1.126972deg`.
- Conclusion:
  - Reject the absolute-support guard and do not run controls.
  - The guard is sharper than a cooldown and affects only a few bypasses, but it still misses the `1.5x` target and introduces a focused-row adjacent translation hit.
  - The temporary code and contract test were reverted. Do not pursue the arbiter path by adding low-support guards around the same bypass rule unless a stronger lifecycle model explains why the focused `197->198` hit is avoided.

## 2026-06-24 Rejected Raycast Ordered-Frame Native Source Hook

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `LegacyOctreeTsdfBackend::buildReference` creates both a native legacy raycast `PointImage` and an ordered `SurfaceFrame` wrapper for the same raycast result.
  - Temporarily attach the existing native raycast frame to the ordered frame's `SurfaceSource::legacyPointImageFrame`, hoping guide-update paths would reuse the already-built legacy representation instead of rebuilding a reference `PointImage` from tensors.
  - This was intended as adapter-private reuse and did not add `PointImage` / `RangeImage` to V3 pipeline state, metrics, or public core APIs.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-native-reference-source-focused`.
  - V3 `46.265s`, legacy `23.628s`, ratio `1.958x`.
  - V3 valid `299/300`, legacy valid `264/300`, common `264`.
  - RT was clean: adjacent relative max `1.240612mm / 1.314443deg`, no adjacent `2mm / 2deg` hit.
  - Runtime did not improve versus the current safe focused run: `mapUpdateSec=18.832`, `coarseSec=11.230`, `referenceSec=10.802`, `fineSec=2.565`.
  - Guide/update internals also did not improve: final-fusion `integrateGuideUpdateSec=1.653`, tracking-reference `integrateGuideUpdateSec=3.950`.
- Conclusion:
  - Reject this source hook and do not run controls.
  - The hook does not hit the actual TSDF backend hot path because `LegacyOctreeTsdfBackend` uses its own local `buildPointImage` helper for integration/guide update rather than `buildLegacyPointImageFromSurfaceFrame`.
  - The temporary code was reverted. Rebuild and `TrackingV3ContractTest.exe` passed afterward. Do not repeat this exact native-source hook; any future guide-update reuse must target the backend-local `buildPointImage` path directly without reviving the rejected Phase 1k stale/native-reference borrow.

## 2026-06-24 Rejected Backend-Local Native PointImage Build Fast Path

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Extend the previous source-hook idea so `LegacyOctreeTsdfBackend`'s own local `buildPointImage` helper can copy a backend-owned native legacy raycast frame when the ordered `SurfaceFrame` came from the same raycast result.
  - The guard required `SurfaceSourceKind::LegacyPointImage`, a non-null owner token, matching width/height, and matching `sampleX/sampleY`; ordinary tensor frames still used the existing tensor build path.
  - This remained adapter-private and did not put `PointImage` / `RangeImage` into V3 core, pipeline state, or metrics.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-backend-native-build-focused`.
  - V3 `46.418s`, legacy `23.222s`, ratio `1.999x`.
  - V3 valid `299/300`, legacy valid `267/300`, common `267`.
  - RT was clean: adjacent relative max `1.326014mm / 0.736517deg`, no adjacent `2mm / 2deg` hit.
  - Runtime still did not improve: `mapUpdateSec=18.867`, `coarseSec=11.540`, `referenceSec=10.588`, `fineSec=2.683`.
  - Guide/update internals worsened instead of improving: final-fusion `integrateGuideUpdateSec=1.734`, tracking-reference `integrateGuideUpdateSec=4.124`.
  - The path also changed the tracking-reference raycast source-valid count (`lastTsdfRaycastSourceValid=53742` versus the safe run's `~48059` band), so it is not a proven behavior-equivalent copy-elision.
- Conclusion:
  - Reject the backend-local native fast path and do not run controls.
  - Copying the native raycast `PointImage` is not equivalent enough to treat as a low-risk guide-update cut, and it does not move runtime toward `1.5x`.
  - The temporary code was reverted. Rebuild and `TrackingV3ContractTest.exe` passed afterward.
  - Do not pursue guide-update savings by copying or borrowing the native raycast `PointImage` as a shortcut. A future path needs a stronger immutable reference representation or a different lifecycle split, not another `PointImage` reuse variant.

## 2026-06-24 Rejected Tracking-Reference Colorless PointImage Build

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The dedicated tracking-reference TSDF is used for reference/raycast geometry, not for the final colored mesh output.
  - Temporarily keep final-fusion TSDF color population unchanged, but let the dedicated tracking-reference backend skip decoding/writing true input colors into `PointImage`, leaving the color container present for legacy fusion code.
  - This targeted input conversion cost only; it did not change fusion eligibility, coarse/fine tracking, or reference thresholds.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-backend-colorless-trackingref-focused`.
  - V3 `45.658s`, legacy `23.306s`, ratio `1.959x`.
  - V3 valid `299/300`, legacy valid `266/300`, common `266`.
  - RT was clean: adjacent relative max `1.225375mm / 0.806493deg`, no adjacent `2mm / 2deg` hit.
  - Runtime did not improve enough and stayed above the current safe focused evidence: `mapUpdateSec=18.213`, `coarseSec=11.621`, `referenceSec=10.547`, `fineSec=2.501`.
  - Tracking-reference build/raycast internals did not show the expected cut: `integratePointImageBuildSec=2.193`, `raycastTemplateBuildSec=2.178`, `integrateGuideUpdateSec=3.844`.
- Conclusion:
  - Reject this colorless tracking-reference build candidate and do not run controls.
  - Color decoding/writing is not the dominant tracking-reference point-image build cost on the focused row, and the candidate does not move runtime toward `1.5x`.
  - The temporary code was reverted. Rebuild and `TrackingV3ContractTest.exe` passed afterward.

## 2026-06-24 Rejected Arbiter CV-Chain Continuity Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The rejected primary-coarse arbiter controls showed branch-risk windows after prior-source changes rather than only on same-frame bypasses.
  - Temporarily require primary-coarse arbiter bypass to stay on a continuous ConstantVelocity accepted-prior chain; if the last accepted prior came from `ParticleFallback`, the arbiter would run primary coarse instead of bypassing.
  - This was a lifecycle-state signal, not RT-threshold tuning, low-support tuning, or a `PointImage` / `RangeImage` core change.
- Temporary implementation:
  - Added default-off `BasicTrackingPipelineOptions::requirePrimaryCoarseArbiterCvChainContinuity`.
  - Added JSON/log plumbing and a `cvChainRejected` arbiter summary count.
  - Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-cv-chain.json`.
- Verification before data run:
  - `git diff --check` reported only the known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-cv-chain-focused`.
  - V3 `50.558s`, legacy `23.602s`, ratio `2.142x`.
  - V3 valid `299/300`, legacy valid `258/300`, common valid `258`.
  - RT rejected the candidate: first adjacent hit `14->15 @sourceIndex 215`, `5.773647mm / 5.442402deg`.
  - Runtime also regressed versus both the accepted safe baseline and the earlier arbiter-focused path: `coarseCalls=268`, `coarseSec=12.302`, `referenceSec=11.465`, `mapUpdateSec=20.530`.
  - Arbiter summary showed the guard was too broad for the focused row: `considered=298`, `bypassed=36`, `cvChainRejected=246`.
- Conclusion:
  - Reject this candidate and do not run controls.
  - Continuous-CV-chain gating suppresses most arbiter bypasses, gives back the structural coarse saving, and introduces an early focused-row branch error.
  - The temporary option, log field, and candidate config were reverted. Do not pursue the arbiter fix by blocking bypass after every `ParticleFallback` prior transition; a future signal must preserve most focused-row bypasses while targeting the actual `bareEquip03_upper` risk windows more narrowly.

## 2026-07-02 Rejected Final-Fusion Guide Suppression With Dedicated Tracking Reference

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - When the dedicated tracking-reference TSDF exists and is ready, the final-fusion TSDF should not need to refresh its raycast guide for next-frame tracking.
  - Temporarily suppress final-fusion guide updates while leaving the dedicated tracking-reference TSDF integration enabled, aiming to cut final-fusion hot-path cost without starving the tracking reference.
- Temporary implementation:
  - Added default-off `TrackingFusionReferenceOptions::suppressFinalFusionGuideUpdateWithDedicatedTrackingReference`.
  - Added JSON/log plumbing in `SlamSample` and `SlamInterface`.
  - Added `TRACKING_V3_REFERENCE_SUMMARY suppressedDedicatedReferenceGuideUpdates`.
  - Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.suppress-final-guide.json`.
- Verification before data run:
  - `git diff --check` reported only the known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-suppress-final-guide-focused`.
  - V3 `52.255s`, legacy `23.990s`, ratio `2.178x`.
  - V3 valid `299/300`, legacy valid `267/300`, common valid `267`.
  - RT was clean: adjacent relative max `1.389785mm / 0.921294deg`, no adjacent `2mm / 2deg` hit.
  - The switch did fire, but did not reduce runtime enough: `suppressedDedicatedReferenceGuideUpdates=119`, `integrateFusionGuideUpdateSec=0.000`, `mapUpdateSec=20.289`, `referenceSec=13.076`, `coarseSec=12.490`, `fineSec=3.090`.
  - Tracking-reference TSDF work dominated the map/reference path: `integrateTrackingReferenceMapSec=10.715`, `integrateFinalFusionMapSec=6.174`, `refTsdfRaycastSec=13.123`.
- Conclusion:
  - Reject this candidate and do not run controls.
  - Suppressing the final-fusion guide update alone removes a visible substep but does not move the focused row toward `1.5x`; the hot path is now dominated by duplicate tracking-reference TSDF integration/raycast lifecycle plus routine primary coarse.
  - The temporary option, log field, and candidate config were reverted. Do not pursue this as a standalone guide-update shortcut; the next structural cut should target the broader duplicate TSDF reference/fusion lifecycle or the primary-coarse initializer path.

## 2026-07-02 Rejected No-Dedicated-Tracking-Reference TSDF Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Disable the dedicated tracking-reference TSDF and let the final-fusion TSDF provide raycast references, removing the duplicate tracking-reference integration cost.
  - This was a lifecycle A/B only; it did not change fusion thresholds, ICP thresholds, ReLOC internals, or V3 core data types.
- Temporary config:
  - Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.no-dedicated-tracking-ref.json`.
  - Set `trackingV3.reference.useDedicatedTrackingReferenceTsdfMap=false` while leaving `asyncFusionMapIntegration=false` and `routineFusionFrameStride=2`.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-no-dedicated-tracking-ref-focused`.
  - V3 `44.407s`, legacy `25.024s`, ratio `1.775x`.
  - V3 valid `299/300`, legacy valid `261/300`, common valid `261`.
  - Runtime shape moved in the intended direction for map update: `mapUpdateSec=11.532`, `integrateTrackingReferenceMapSec=0.000`, `integrateFinalFusionMapSec=8.225`.
  - The saving was offset by slower reference and coarse work: `referenceSec=12.760`, `coarseSec=13.063`, `fineSec=3.482`.
  - RT rejected the candidate on the focused row: first adjacent hit `198->199 @sourceIndex 399`, `3.221957mm / 1.886734deg`; the preceding non-adjacent pair `196->198` also crossed missing legacy frames with `4.398874mm / 2.835926deg`.
- Conclusion:
  - Reject this candidate and do not run controls.
  - Removing the dedicated tracking-reference TSDF cuts duplicate map integration, but the final-fusion TSDF reference lifecycle is not behavior-equivalent and introduces the exact kind of focused-row adjacent RT hit the efficiency gate disallows.
  - The candidate confirms the next acceptable path cannot simply collapse the two TSDF maps. A safer structural cut needs either a lower-cost dedicated reference lifecycle or a primary-coarse/runtime reduction that preserves dedicated-reference continuity.

## 2026-07-02 Accepted Primary-Coarse Arbiter Risk Diagnostics And Rejected Prior-Hypothesis Suppression

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Accepted diagnostic:
  - Added behavior-neutral per-frame summary / `TrackingV3PoseDiagnostics.csv` fields for primary-coarse arbiter context:
    - `frameSummaryPrimaryCoarseArbiterComparablePriorSource`
    - `frameSummaryPrimaryCoarseArbiterPriorStepMm`
    - `frameSummaryPrimaryCoarseArbiterPriorStepRad`
    - `frameSummaryPrimaryCoarseArbiterReferenceCoverage`
    - `frameSummaryPrimaryCoarseArbiterReferenceLowObservable`
  - The fields capture the comparable prior and reference-coverage context even when the arbiter rejects bypass and runs primary coarse.
  - This did not change initializer, coarse, fine, validation, map-update, thresholds, or default config behavior.
- Verification after diagnostics passed:
  - `git diff --check` reported only the known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused arbiter diagnostic run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-diagnostics.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-diagnostics-focused`.
  - `bareEquip04_upper 201_500`: V3 `37.505s`, legacy `23.817s`, ratio `1.575x`.
  - V3 valid `299/300`, legacy valid `269/300`, common valid `269`.
  - RT was clean: adjacent max `1.897368mm / 1.379689deg`, no adjacent `2mm / 2deg` hit.
  - Runtime shape: `coarseCalls=128`, `coarseSec=4.146`, `referenceSec=10.268`, `mapUpdateSec=17.061`, `bypassed=177`.
- `201_500` arbiter diagnostic controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-diagnostics`.
  - `bareEquip01_upper`: rejected; V3 `60.138s`, legacy `24.038s`, ratio `2.502x`, V3 valid `289/300`, first adjacent hit `6->7 @sourceIndex 207`, `2.563266mm / 3.226429deg`.
  - `bareEquip02_lower`: V3 `41.079s`, legacy `23.731s`, ratio `1.731x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `40.048s`, legacy `23.921s`, ratio `1.674x`, V3 valid `298/300`, no adjacent hit.
  - `bareEquip04_upper`: V3 `36.352s`, legacy `23.605s`, ratio `1.540x`, V3 valid `299/300`, no adjacent hit.
- Diagnostic interpretation:
  - The arbiter still provides the only observed structural route near `1.5x`, but the unsafe control row moved from the earlier `bareEquip03_upper` windows to `bareEquip01_upper`.
  - The new CSV fields show the `bareEquip01_upper` first hit follows a bypassed frame that needed a legacy ICP correction; frame `7` then selected a prior hypothesis after primary coarse rejected the comparable CV prior.
  - This suggested a narrow lifecycle hypothesis: if arbiter rejects a comparable CV prior because it is too large / low-observable, do not immediately promote that same replacement-prior family as the selected prior hypothesis.
- Rejected candidate:
  - Temporarily suppressed primary-coarse replacement-prior hypotheses when the primary-coarse arbiter had rejected the comparable prior for the same primary attempt.
  - Focused output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-reject-prior-hyp-focused`.
  - `bareEquip04_upper 201_500`: V3 `46.598s`, legacy `23.688s`, ratio `1.967x`.
  - V3 valid `298/300`, legacy valid `263/300`, common valid `263`.
  - RT rejected the candidate: first adjacent hit `197->198 @sourceIndex 398`, `2.623597mm / 1.716191deg`.
  - Runtime regressed: `coarseCalls=145`, `coarseSec=6.621`, `referenceSec=12.142`, `mapUpdateSec=20.188`, `legacyIcpRescueAttempts=16`.
  - The temporary behavior change was reverted; rebuild, `git diff --check`, and `TrackingV3ContractTest.exe` passed afterward.
- Conclusion:
  - Keep the arbiter risk diagnostics because they are behavior-neutral and useful for targeting control-row failures.
  - Do not pursue same-attempt replacement-prior suppression; it is too broad, gives back runtime, and creates a focused adjacent RT hit.
  - The next candidate should preserve most arbiter bypasses while targeting the lifecycle state after a bypass frame that required a large fine/legacy correction, rather than blocking prior hypotheses whenever the arbiter itself rejects a CV prior.

## 2026-07-02 Rejected Risky-Arbiter-Bypass Prior-Hypothesis Suppression

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The `bareEquip01_upper 201_500` arbiter-control failure followed an arbiter-bypassed frame whose final alignment needed legacy ICP / ordered-reference recovery.
  - Temporarily suppress primary-coarse replacement-prior hypotheses on the next primary attempt only after the previous accepted frame was an arbiter bypass with a risky fine-align signal.
  - This was intended as a lifecycle-state guard, not RT-threshold tuning, low-support tuning, or a `PointImage` / `RangeImage` V3-core change.
- Temporary implementation:
  - Added default-off `BasicTrackingPipelineOptions::suppressPrimaryCoarsePriorHypothesisAfterRiskyArbiterBypass`.
  - Added candidate runtime counter/log field `suppressedPriorHypothesisAfterRiskyBypass`.
  - Added candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-risky-bypass-prior-suppress.json`.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-arbiter-risky-bypass-prior-suppress-focused`.
  - V3 `35.191s`, legacy `23.855s`, ratio `1.475x`.
  - V3 valid `299/300`, legacy valid `263/300`, common valid `263`.
  - Adjacent RT was clean; first relative threshold hit was non-adjacent `284->287` with source-index gap `3`, `2.062994mm / 1.374343deg`.
  - The new guard did not fire on the focused row: `suppressedPriorHypothesisAfterRiskyBypass=0`.
  - Runtime shape was near target: `coarseCalls=121`, `coarseSec=4.341`, `referenceSec=9.465`, `mapUpdateSec=15.876`.
- `201_500` controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-risky-bypass-prior-suppress`.
  - `bareEquip01_upper`: rejected; V3 `55.634s`, legacy `24.624s`, ratio `2.260x`, first adjacent hit `6->7 @sourceIndex 207`, `2.478624mm / 3.351895deg`, `suppressedPriorHypothesisAfterRiskyBypass=1`.
  - `bareEquip02_lower`: clean; V3 `41.546s`, legacy `24.167s`, ratio `1.719x`.
  - `bareEquip03_upper`: rejected; V3 `48.133s`, legacy `23.603s`, ratio `2.039x`, first adjacent hit `259->260 @sourceIndex 460`, `4.844402mm / 2.843977deg`, `suppressedPriorHypothesisAfterRiskyBypass=0`.
  - `bareEquip04_upper`: clean but not enough; V3 `40.833s`, legacy `23.273s`, ratio `1.755x`.
- Cleanup / verification:
  - Reverted the temporary option, state, counter, JSON parsing, log field, and candidate config.
  - Confirmed no source remnants of `suppressPrimaryCoarsePriorHypothesisAfterRiskyArbiterBypass`, `suppressedPriorHypothesisAfterRiskyBypass`, or related risky-bypass state remain.
  - `git diff --check` passed without new issues.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Conclusion:
  - Reject this candidate.
  - It preserves the focused-row speed signal but does not repair the original `bareEquip01_upper` adjacent branch split and creates/does not prevent a second control failure on `bareEquip03_upper`.
  - The next candidate should not suppress replacement-prior hypotheses after risky bypass globally; inspect the accepted arbiter diagnostic fields and selected-attempt metrics around the actual control failures, then target a narrower structural branch-risk signal that preserves most bypasses.
2026-07-02 Tracking V3 efficiency continuation: rejected map/reference lifecycle shortcuts.

- Re-read the active `2026-06-21-tracking-v3-efficiency-to-1p5` plan and kept the run scoped to repo-local `SlamSample`.
- Tested `useTrackingReferenceMapForFinalMesh=true` as a structural duplicate-TSDF cut, using config `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.tracking-ref-finalmesh.json` and output `dist\tracking-v3-efficiency-1p5-current-tracking-ref-finalmesh-focused`.
  - Focused `bareEquip04_upper 201_500`: V3 `51.741s`, legacy `24.200s`, ratio `2.138x`.
  - V3 valid `295/300`; RT rejected with first adjacent hit `2->3 @sourceIndex 203`, `2.665196mm / 1.749459deg`, and sustained direct offset.
  - Runtime did remove final-fusion integration (`integrateFinalFusionMapSec=0.000`) but pushed cost into the tracking-reference map and degraded branch quality.
  - Conclusion: do not use the tracking-reference TSDF as the final mesh/map owner; it is not equivalent to preserving the final-fusion guide/history path.
- Tested `integrateRoutineCadenceTrackingReferenceMap=false` without primary-coarse arbiter, using config `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.supplemental-tracking-reference.json` and output `dist\tracking-v3-efficiency-1p5-current-supplemental-tracking-reference-focused`.
  - Focused `bareEquip04_upper 201_500`: V3 `47.083s`, legacy `23.657s`, ratio `1.990x`.
  - RT was clean, V3 valid `299/300`, but the cost cut was too small for the target.
  - Runtime evidence: tracking-reference updates fell to `166` and skipped `133`, but `integrateFinalFusionMapSec=7.795` and `refTsdfRaycastSec=12.364` remained large.
  - Conclusion: supplemental-only tracking-reference integration is safe on the focused row but not a sufficient standalone route to `1.5x`.
- Tested the same supplemental-only tracking-reference map with primary-coarse arbiter enabled, using config `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-supplemental-tracking-reference.json`.
  - Focused output `dist\tracking-v3-efficiency-1p5-current-arbiter-supplemental-tracking-reference-focused`: V3 `36.449s`, legacy `23.411s`, ratio `1.557x`, V3 valid `300/300`, no adjacent hit.
  - Controls output `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-supplemental-tracking-reference` rejected it:
    - `bareEquip01_upper`: `45.581s / 23.596s = 1.932x`, first adjacent hit `151->152 @sourceIndex 352`, `3.398128mm / 2.950499deg`.
    - `bareEquip02_lower`: `41.331s / 23.757s = 1.740x`, first adjacent hit `131->132 @sourceIndex 332`, `2.332844mm / 1.651353deg`.
    - `bareEquip03_upper`: `40.788s / 24.093s = 1.693x`, first adjacent hit `40->41 @sourceIndex 241`, `3.227065mm / 2.779066deg`, with a later large branch around `258..263`.
    - `bareEquip04_upper`: `38.309s / 23.807s = 1.609x`, no adjacent hit.
  - Failure-window inspection showed the rejected rows were not just missing routine tracking-reference TSDF updates: `bareEquip03_upper` early failure had full TSDF-raycast overlap and small local steps, while late failures used particle/prior branch changes. This again points back to primary-coarse arbiter / V3-native initializer lifecycle risk rather than a simple tracking-reference cadence rule.
  - Conclusion: do not promote arbiter plus supplemental-only tracking-reference integration. It improves runtime versus safe default but broadens strict RT regressions across controls.
- Tested enabling the dormant `LegacyOctreeTsdfBackend` raycast geometry cache by temporarily setting `kEnableRaycastGeometryCache=true`.
  - Verification before the data run passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
  - Focused output `dist\tracking-v3-efficiency-1p5-current-raycast-cache-focused`: V3 `46.796s`, legacy `23.724s`, ratio `1.973x`, V3 valid `299/300`.
  - RT rejected with first adjacent hit `296->297 @sourceIndex 497`, `6.312690mm / 4.561886deg`.
  - Cache evidence was effectively zero-ceiling: tracking-reference TSDF reported only `raycastGeometryCacheHits=1`, `raycastGeometryCacheMisses=285`.
  - Conclusion: revert the cache constant and do not pursue this as an efficiency route; raycast requests are not repeated enough under the current lifecycle.
- Net next direction:
  - Map/fusion duplicate-work shortcuts tested here either fail focused RT, miss the runtime target, or broaden control RT failures when combined with arbiter.
  - The current structural path remains a sharper V3-native primary initializer/reference boundary that can preserve most arbiter bypass savings without the branch-risk windows, not additional post-hoc arbiter vetoes or simple TSDF lifecycle skips.

## 2026-07-02 Current Predicted Search-Center + Arbiter Recheck

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Rebuilt current tree and reran the default-off `predicted-search-center + primary-coarse arbiter` candidate with current diagnostics.
- Focused `bareEquip03_upper 201_500` recheck:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-psc-arbiter-diagnostics-bare03`.
  - V3 `39.643s`, legacy `23.742s`, ratio `1.670x`.
  - V3 valid `299/300`, legacy valid `277/300`.
  - Adjacent RT was clean in this single-row rerun: adjacent max `1.367157mm / 1.018760deg`, no first adjacent hit.
  - Runtime was still above target: `mapUpdateSec=17.219`, `referenceSec=10.006`, `coarseSec=6.330`, `fineSec=2.866`.
- Current 4-row `201_500` control recheck:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-psc-arbiter-current`.
  - `bareEquip01_upper`: V3 `47.737s`, legacy `24.487s`, ratio `1.949x`, V3 valid `294/300`, first adjacent hit `157->158 @sourceIndex 358`, `2.787523mm / 1.671625deg`, with large direct offset (`direct mean 6.108mm / 4.785deg`).
  - `bareEquip02_lower`: V3 `42.285s`, legacy `23.557s`, ratio `1.795x`, V3 valid `300/300`, no adjacent hit.
  - `bareEquip03_upper`: V3 `43.508s`, legacy `23.556s`, ratio `1.847x`, V3 valid `299/300`, first adjacent hit `16->17 @sourceIndex 217`, `3.655214mm / 2.793450deg`.
  - `bareEquip04_upper`: V3 `41.162s`, legacy `23.662s`, ratio `1.740x`, V3 valid `299/300`, no adjacent hit.
- Runtime interpretation:
  - The earlier near-target shape did not hold in current controls. Coarse is reduced versus safe default, but `mapUpdateSec` is now `17.943 / 19.364 / 18.099 / 19.503s` across the four rows, and `referenceSec` remains `10.5..12.2s`.
  - `primary-coarse arbiter` still bypasses many frames (`134..181` bypasses by row), but the remaining runtime floor is map/reference dominated and the control rows still show branch-risk hits.
- Conclusion:
  - Do not promote `predicted-search-center + enablePrimaryCoarseArbiter` in the current tree.
  - Do not chase the old `bareEquip03_upper 73->74` single hit; it disappeared in a focused rerun, while current controls fail at different windows.
  - The next structural work should pivot back to reducing map/reference hot-path cost without the already rejected shortcuts: no tracking-reference-as-final-mesh owner, no supplemental-only tracking-reference promotion, no raycast geometry cache, no broad arbiter probes or threshold tuning.

## 2026-07-02 Rejected Pending Raycast Guide Reuse

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The dedicated tracking-reference TSDF spends several seconds rebuilding / projecting the accepted ordered reference guide during integration.
  - Its own same-frame TSDF raycast already leaves a pending guide frame, so a backend-local option could reuse that pending guide for the matching `TsdfRaycast` integration and skip the duplicate guide projection.
  - This kept `PointImage` private inside `LegacyOctreeTsdfBackend` and did not put `PointImage` / `RangeImage` into V3 core.
- Temporary implementation:
  - Added a default-off `LegacyOctreeTsdfBackendOptions::reusePendingRaycastGuideOnIntegrate`.
  - Wired it only to the dedicated tracking-reference TSDF in `SlamSample`; final-fusion TSDF was explicitly kept off.
  - Added temporary tracking-reference TSDF summary counters for pending-guide reuse and skipped guide projections.
- Verification before focused data run:
  - `git diff --check` passed with only the known CRLF warnings in `docs/planning/progress.md`, `src/Fusion/FusionAttach.hpp`, and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused `bareEquip04_upper 201_500` result:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.pending-guide-reuse.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-pending-guide-reuse-focused`.
  - V3 `47.263s`, legacy `23.810s`, ratio `1.985x`.
  - V3 valid `299/300`, legacy valid `263/300`, common valid `263`.
  - Adjacent RT rejected the candidate: first adjacent hit `267->268 @sourceIndex 468`, `0.688989mm / 5.765502deg`.
  - The optimization did fire: tracking-reference TSDF reported `integratePendingGuideReuse=283` and `integrateGuideProjectionSkipped=283`, cutting `integrateGuideUpdateSec` to `0.227s`.
  - Runtime remained dominated by other buckets: `referenceSec=12.521`, `coarseSec=12.889`, `mapUpdateSec=16.065`, `refTsdfRaycastSec=12.568`, `integrateFinalFusionMapSec=7.669`.
- Cleanup / verification:
  - Removed the temporary option, JSON parsing, counters, summary fields, and config-field default from source.
  - Confirmed no source remnants of `reusePendingRaycastGuideOnIntegrate`, `integratePendingGuideReuse`, or `integrateGuideProjectionSkipped` remain.
  - Rebuilt `TrackingV3ContractTest` and `SlamSample`, then reran `TrackingV3ContractTest.exe`; all passed.
- Conclusion:
  - Reject this candidate. It removes a measurable sub-cost, but the sub-cost is no longer large enough to move the focused row toward `1.5x`, and the focused row introduced a strict adjacent rotation hit.
  - Do not run controls for this candidate.
  - The next structural target should attack larger remaining costs: TSDF raycast reference build/call, final-fusion integration, or routine primary coarse work, without repeating the already rejected broad arbiter gates, supplemental-only tracking-reference cadence, raycast geometry cache, or final-mesh ownership swap.

## 2026-07-02 Rejected Final-Fusion Cadence Stride 3

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Since the dedicated tracking-reference TSDF remains updated every frame, raising only final-fusion cadence from stride `2` to `3` might reduce the final-fusion hot path while preserving the tracking reference lifecycle.
  - This used the existing `trackingV3.fusionEligibility.routineFusionFrameStride` plumbing; no thresholds were tuned and no `PointImage` / `RangeImage` was introduced into V3 core.
- Focused config / output:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.final-fusion-stride3.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-final-fusion-stride3-focused`.
- Focused `bareEquip04_upper 201_500` result:
  - V3 `48.416s`, legacy `27.102s`, ratio `1.786x`.
  - V3 valid `299/300`, legacy valid `260/300`, common valid `260`.
  - Adjacent RT rejected the candidate: first adjacent hit `187->188 @sourceIndex 388`, `3.371982mm / 2.736089deg`.
  - Runtime did reduce `integrateFinalFusionMapSec` to `5.660s`, but total map time worsened because tracking-reference work rose: `mapUpdateSec=17.773`, `integrateTrackingReferenceMapSec=9.183`, `referenceSec=11.788`, `coarseSec=12.615`.
  - Tracking-reference TSDF guide work also rose: `integrateGuideUpdateSec=4.143`.
- Conclusion:
  - Reject this candidate and do not run controls.
  - A simple final-fusion cadence increase does not structurally lower total cost; it shifts/perturbs cost into the tracking-reference TSDF and creates a focused adjacent branch hit.
  - Do not pursue cadence-only final-fusion skips further without a stronger lifecycle split that preserves tracking-reference guide quality and does not increase tracking-reference integration work.

## 2026-07-02 Current Predicted Search-Center-Only Rerun

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Rebuilt current tree and reran the existing default-off `legacyParticleReferenceUsePredictedPoseSearchCenter=true` candidate without enabling primary-coarse arbiter.
- Verification before the focused data run passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-predicted-search-center-rerun-20260702`.
  - V3 harness `51.199s`, legacy harness `24.058s`, ratio `2.128x`.
  - V3 valid `299/300`, legacy valid `267/300`, common valid `267`.
  - Runtime shape: `referenceSec=12.227`, `coarseSec=12.000`, `fineSec=2.913`, `mapUpdateSec=20.794`.
  - Predicted search center fired on almost every coarse attempt: `predictedPoseSearchCenterCount=301`, but primary coarse stayed high at `primarySec=11.834` and map/reference cost dominated.
  - RT failed the focused strict gate on rotation: first adjacent hit `194->195 @sourceIndex 395`, `0.928562mm / 2.217464deg`; top adjacent translation outliers also appeared at `197->198` and `198->199`.
- Conclusion:
  - Do not promote predicted-search-center-only in the current tree. It is no longer a reliable focused efficiency candidate and does not reduce the primary-coarse or map/reference floor enough.
  - Next work should stay on larger structural costs: TSDF raycast/reference build/call, final-fusion integration, or a stronger V3-native primary initializer boundary. Avoid repeating the rejected arbiter, cadence, async, guide-reuse, or raycast-cache shortcuts.

## 2026-07-02 Current Default Focused Rerun

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Reran current default config after rejecting predicted-search-center-only as a current candidate.
- Focused `bareEquip04_upper 201_500` result:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-default-rerun-20260702`.
  - V3 harness `46.342s`, legacy harness `23.838s`, ratio `1.944x`.
  - V3 valid `299/300`, legacy valid `260/300`, common valid `260`.
  - RT was strict-clean: adjacent max `1.648546mm / 1.253406deg`, no adjacent `2mm / 2deg` hit.
  - Runtime buckets: `mapUpdateSec=17.858`, `coarseSec=11.943`, `referenceSec=10.668`, `fineSec=2.753`, `relocSec=0.277`.
  - Coarse remained primary-path dominated: `primarySec=11.688` out of `coarseSec=11.943`.
  - Map/reference split stayed the main floor: `integrateTrackingReferenceMapSec=7.977`, `integrateFinalFusionMapSec=6.918`, `refTsdfRaycastSec=10.711`.
- Conclusion:
  - Current default is clean but still roughly `1.94x`, so the `1.5x` goal remains open.
  - The next candidate should not repeat rejected final-fusion cadence, async fusion, raycast cache, pending-guide reuse, cached-guide primary, or broad arbiter/probe paths. The viable target remains either a stronger V3-native primary initializer boundary or a deeper TSDF reference/fusion lifecycle split that preserves guide/history effects.

## 2026-07-02 Rejected Raycast Ordered-Quality Reference Shortcut

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The existing default-off `trackingV3.legacyOctreeTsdf.enableRaycastReferenceMapQuality=false` skips the TSDF-raycast reference's point-map quality pass and uses the backend's ordered raycast quality estimate instead.
  - This looked like a possible structural reference-cost cut because current default spends about `1s` in tracking-reference `raycastReferenceMapSec` on the focused row.
  - No thresholds were tuned and no `PointImage` / `RangeImage` was introduced into V3 core.
- Verification before focused data run:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused config / output:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.raycast-ordered-quality.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-raycast-ordered-quality-focused`.
- Focused `bareEquip04_upper 201_500` result:
  - V3 `53.592s`, legacy `24.361s`, ratio `2.200x`.
  - V3 valid `298/300`, legacy valid `267/300`, common valid `267`.
  - RT rejected the candidate: first adjacent hit `14->15 @sourceIndex 215`, `6.175565mm / 5.817441deg`; direct also hit at `frameId=14`, `6.761009mm / 5.926521deg`.
  - Runtime worsened rather than improved: `referenceSec=11.689`, `coarseSec=12.496`, `fineSec=4.530`, `mapUpdateSec=20.638`.
  - The shortcut fired (`raycastReferenceMapSkipped=296` on tracking-reference TSDF), but TSDF raycast and map/fusion buckets remained high and the quality change created early branch error.
- Conclusion:
  - Reject `enableRaycastReferenceMapQuality=false` for this chase.
  - Do not promote it or run controls. The reference map-quality pass is not the dominant bottleneck, and replacing it with the ordered estimate is behaviorally unsafe on the focused row.

## 2026-07-02 Rejected Final-Fusion Guide Refresh Suppression

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - With a dedicated tracking-reference TSDF already supplying raycast guidance, final-fusion TSDF guide refresh after tracking-reference readiness might be duplicate work.
  - A temporary default-off option suppressed final-fusion `refreshReferenceGuide` only after `trackingReferenceMapReady_`; it did not change final-fusion integration cadence, tracking-reference integration, thresholds, or V3 core data types.
- Temporary implementation:
  - Added `TrackingFusionReferenceOptions::suppressFinalFusionGuideRefreshWhenTrackingReferenceReady`.
  - Added a summary counter `suppressedFinalFusionGuideWhenTrackingReferenceReady`.
  - Wired JSON parsing in `SlamSample` / `SlamInterface` and added a contract-test assertion for the ready-state suppression.
- Verification before focused data run:
  - `git diff --check` passed with only known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused config / output:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.suppress-final-fusion-guide-ready.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-current-suppress-final-fusion-guide-ready-focused`.
- Focused `bareEquip04_upper 201_500` result:
  - V3 `48.332s`, legacy `23.375s`, ratio `2.068x`.
  - V3 valid `299/300`, legacy valid `266/300`, common valid `266`.
  - RT was clean: no direct `5mm / 5deg` hit, no relative or adjacent `2mm / 2deg` hit; adjacent max `1.846147mm / 1.177048deg`.
  - The suppression fired `119` times and reduced legacy final-fusion `integrateGuideUpdateSec` to `0.073s`.
  - Despite that, total runtime was worse than current default focused rerun: `referenceSec=11.910`, `coarseSec=11.995`, `mapUpdateSec=18.588`, `integrateTrackingReferenceMapSec=9.536`, `integrateFinalFusionMapSec=5.749`.
- Cleanup / verification:
  - Removed the temporary option, JSON parsing, summary counter, log field, and contract-test assertions.
  - Confirmed no source/document residual for `suppressFinalFusionGuideRefreshWhenTrackingReferenceReady`, `finalFusionGuideUpdateSuppressedTrackingReferenceReadyCount`, `suppressedFinalFusionGuideWhenTrackingReferenceReady`, or `trackingTsdfIntegratedAfterReady`.
  - Re-ran `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`; all passed, with only the known CRLF warnings.
- Conclusion:
  - Reject this candidate and do not run controls. It removes a real sub-cost and keeps focused RT clean, but the focused row stays above `2x` and regresses versus the current safe default.
  - The remaining structural target is still larger: primary coarse and TSDF reference/fusion lifecycle, not isolated final-fusion guide refresh.

## 2026-07-03 Rejected Particle-Prior Ungrounded Suppression For PSC Arbiter

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Added behavior-neutral diagnostics to V3 pose/reference CSVs so RT outliers can be aligned by `sourceIndex` and readable final attempt kind.
- Enhanced diagnostics rerun before the behavior change:
  - Output root: `dist\tracking-v3-efficiency-1p5-psc-arbiter-enhanced-diag-20260702`.
  - `bareEquip01_upper 201_500` diagnosed the old first adjacent hit at `sourceIndex=352`.
  - Failure shape: TSDF raycast `qualityRejected` -> point-map/projective fallback -> `particlePriorRetry` accepted an ungrounded large step.
- Candidate behavior change:
  - Extended ungrounded fallback prior-promotion suppression to `particlePriorRetry`, using existing lifecycle/arbitration structure and no threshold tuning.
  - Verification before data run passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Focused validation with `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.predicted-search-center-arbiter.json`:
  - Output root: `dist\tracking-v3-efficiency-1p5-psc-arbiter-suppress-particle-fallback-20260702`.
  - `bareEquip01_upper 201_500`: V3 `48.976s`, legacy `24.770s`, ratio `1.977x`, V3 valid `294/300`, legacy valid `284/300`.
  - `bareEquip01_upper`: old `sourceIndex=352` particle-prior bad commit no longer appears as the same direct adjacent hit, but it becomes a recovery/missing-frame break; first relative threshold hit is now non-adjacent `151->158 @sourceIndex=358`, `7.429520mm / 4.472352deg`.
  - `bareEquip01_upper`: still has a strict adjacent hit at `260->261 @sourceIndex=461`, `2.051889mm / 1.044454deg`.
  - Runtime buckets remained too high for the target: `mapUpdateSec=18.479`, `referenceSec=12.055`, `coarseSec=6.985`, `fineSec=6.405`.
  - `bareEquip03_upper 201_500`: V3 `45.195s`, legacy `23.506s`, ratio `1.923x`, V3 valid `298/300`, adjacent RT clean with max `1.769187mm / 1.498325deg`.
- Conclusion:
  - Reject the behavior change and do not run four-row controls.
  - It addresses the original `sourceIndex=352` symptom only by converting it into a recovery gap, does not keep `bareEquip01_upper` adjacent-clean, and does not preserve the near-`1.5x` runtime shape.
  - Keep the behavior-neutral CSV diagnostic export because it made the failure mode directly traceable by source frame.

## 2026-07-03 Particle Coarse Phase Timing Diagnostic

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Motivation:
  - Current safe default focused row was still around `1.9x` legacy, with coarse alignment and TSDF map/reference lifecycle as the main runtime buckets.
  - Prior map/reference inspection showed low ceiling for point-map fallback and unsafe/limited upside for sharing TSDF `buildPointImage` across tracking-reference and final-fusion maps.
  - Added behavior-neutral particle timing diagnostics only; no particle thresholds, counts, cadence, or V3 core data types were changed.
- Instrumentation:
  - Added `ParticleTrackTimingSummary` for `data_prepare`, seed generation, rough search/select, resample generate/search/select, fine search, and final select.
  - Aggregated those timings through `LegacyRaycastParticleCoarseAlignerSummary`.
  - Extended `TRACKING_V3_COARSE_ALIGNER_SUMMARY` with phase timings and last particle counts.
- Verification:
  - `git diff --check` passed with only known CRLF warnings in `docs/planning/progress.md`, `src/Fusion/FusionAttach.hpp`, and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused diagnostic run:
  - Output root: `dist\tracking-v3-efficiency-1p5-current-particle-phase-diag-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `43.763s`, legacy runtime `22.803s`, ratio `1.919x`.
  - V3 valid `299/300`, legacy valid `261/300`, common valid `261`.
  - RT had late adjacent threshold hits at `295->296` and `296->297` around `sourceIndex=496..497`; this run is diagnostic-only and not a behavior candidate.
- Runtime bucket split:
  - Pipeline: `referenceSec=9.804`, `coarseSec=11.266`, `fineSec=2.807`, `mapUpdateSec=16.890`.
  - Coarse aligner: `attempts=304`, `success=301`, `buildPointImageSec=2.147`, `particleTrackSec=8.426`.
  - Particle phases: `particleDataPrepareSec=0.309`, `particleSeedSec=0.001`, `particleRoughSearchSec=4.246`, `particleRoughSelectSec=0.001`, `particleResampleGenerateSec=0.001`, `particleResampleSearchSec=3.304`, `particleResampleSelectSec=0.001`, `particleFineSearchSec=0.558`, `particleFinalSelectSec=0.000`.
  - Last counts: `movingSamples=1500`, `initial=165`, `roughSelected=13`, `resample=117`, `resampleSelected=10`, `fine=10`.
- Conclusion:
  - The coarse particle bottleneck is not particle generation, sorting, or final selection.
  - The structural target inside coarse is `Count_one_particle_tbb` evaluation cost in the rough and resample searches.
  - Do not tune particle counts or thresholds from this evidence. Next work should inspect the per-particle evaluator for duplicated fixed-frame work, avoidable per-particle allocation/copy, or deterministic cache opportunities behind the legacy coarse adapter boundary.

## 2026-07-03 Particle Evaluation Buffer Reuse Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Structural change:
  - Added per-TBB-range `ParticleTrackEvaluationBuffers` for `cloudCorr`, `disCorrespond`, `pointWeight`, and `disCorrespondScratch`.
  - Kept the original `count_one_particle` API as a wrapper and routed `Count_one_particle_tbb` through the reusable buffers.
  - No thresholds, particle counts, candidate ordering, or V3 core data types were changed.
- Verification:
  - `git diff --check` passed with only known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused diagnostic run:
  - Output root: `dist\tracking-v3-efficiency-1p5-particle-buffer-reuse-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `46.484s`, legacy runtime `23.065s`, ratio `2.015x`.
  - V3 valid `299/300`, legacy valid `260/300`, common valid `260`.
  - RT still had late adjacent threshold hits around `296->297` and `297->298`; this remains a diagnostic/probe row, not a replacement-quality claim.
- Runtime comparison to the immediate particle-phase diagnostic:
  - Particle track sub-bucket improved from `8.426s` to `7.775s`.
  - Rough search improved from `4.246s` to `3.784s`; resample search improved from `3.304s` to `3.005s`.
  - Coarse total did not materially improve (`11.266s` to `11.332s`) because `buildPointImageSec` rose from `2.147s` to `2.676s`.
  - Pipeline total worsened (`43.334s` to `46.258s`) due to larger `referenceSec` and `mapUpdateSec`, so the change is not enough to move the overall ratio.
- Conclusion:
  - Buffer reuse is a valid structural cleanup for particle evaluation scratch allocation and it appears to shave roughly `0.6s` from the particle evaluator on this row.
  - It is not the 1.5x solution by itself. The next structural probe should target per-point transform/projection cost in `find_correspond`, `get_mat`, and `count_residual`, or return to the larger TSDF map/reference lifecycle buckets.

## 2026-07-03 Particle Transform Cache Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Structural change:
  - Added a local `transformPointCached` helper inside `ParticalTrack.cpp`.
  - Cached each particle pose's rotation/translation references inside `find_correspond`, `get_mat`, and `count_residual` instead of calling the non-inline `RigidMatrix::operator*(Eigen::Vector3f)` for every sampled point.
  - Kept the same math path as the existing operator: `(_rot * point.cast<double>() + _trans).cast<float>()`.
  - No thresholds, particle counts, candidate ordering, backend selection, or V3 core data types were changed.
- Verification:
  - `git diff --check` passed with only known CRLF warnings in `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-particle-transform-cache-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `40.298s`, legacy runtime `22.942s`, ratio `1.756x`.
  - V3 valid `299/300`, legacy valid `263/300`, common valid `263`.
  - RT was clean for this row: no direct `5mm / 5deg` hit, no relative or adjacent `2mm / 2deg` hit.
  - Direct max `1.525839mm / 1.484817deg`; adjacent relative max `0.904344mm / 0.915407deg`.
- Runtime comparison to the particle-phase diagnostic:
  - Coarse total improved from `11.266s` to `7.474s`.
  - Particle track improved from `8.426s` to `4.445s`.
  - Rough search improved from `4.246s` to `2.166s`; resample search improved from `3.304s` to `1.662s`; fine search improved from `0.558s` to `0.274s`.
  - Pipeline total improved from `43.334s` to `40.089s`, but the largest remaining buckets are still `mapUpdateSec=17.278` and `referenceSec=10.066`.
- Conclusion:
  - Keep this candidate: it is behavior-neutral by construction, directly targets the measured particle evaluator hotspot, materially reduces coarse runtime, and the focused row stayed RT-clean.
  - It gets the focused row from roughly `1.9x` to `1.76x`, but not to `1.5x`.
  - The next structural target should move back to map/reference lifecycle cost, because coarse is no longer the dominant bucket after this probe.

## 2026-07-03 Rejected Final-Fusion Consistency-Off Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - After the particle transform-cache cut, the largest remaining buckets were `mapUpdateSec=17.278` and `referenceSec=10.066`.
  - Final-fusion TSDF consistency filtering contributed `integrateConsistencySec=3.186` on the focused row, while the dedicated tracking-reference TSDF already runs with consistency filtering disabled.
  - Tested this as a config-only V3 probe by adding `track.enableFrameConsistencyFilter=false` in `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.final-fusion-consistency-off.json`; legacy stayed on `SlamSample\algPara.json`.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-final-fusion-consistency-off-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `42.781s`, legacy runtime `23.596s`, ratio `1.813x`.
  - V3 valid `299/300`, legacy valid `268/300`, common valid `268`.
  - RT stayed clean: no direct `5mm / 5deg` hit, no relative or adjacent `2mm / 2deg` hit; adjacent max `1.664043mm / 0.999500deg`.
- Runtime result:
  - Final-fusion `integrateConsistencySec` dropped from `3.186s` to `0.000s`, as expected.
  - `integrateFinalFusionMapSec` dropped from `6.698s` to `4.032s`.
  - Overall runtime still worsened versus the transform-cache baseline: V3 `40.298s -> 42.781s`.
  - Regression came from other buckets: `referenceSec=10.066s -> 11.559s`, `coarseSec=7.474s -> 8.672s`, and tracking-reference TSDF `integrateTrackingReferenceMapSec=7.711s -> 8.950s`.
- Conclusion:
  - Reject this candidate for default promotion. The local final-fusion saving is real, but it does not translate into row-level efficiency and shifts cost into reference/coarse/tracking-reference work.
  - Do not run controls for this config-only probe. Keep the config artifact only as evidence; do not change `SlamSample\algPara.json`.

## 2026-07-03 Rejected Native Guide Reuse Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - After the particle transform-cache cut, `mapUpdateSec=17.278` and `referenceSec=10.066` remained the largest buckets.
  - `LegacyOctreeTsdfBackend::buildReference` already produced a native legacy `PointImage` for the TSDF raycast reference, while guide refresh rebuilt a `PointImage` from the ordered reference frame before projecting the guide.
  - Tested opaque native reuse inside the legacy backend only; no `PointImage` / `RangeImage` was moved into V3 core, pipeline state, or public metrics.
- First native-reuse run:
  - Output root: `dist\tracking-v3-efficiency-1p5-native-guide-reuse-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `37.661s`, legacy runtime `23.039s`, ratio `1.635x`.
  - Runtime improved versus the transform-cache baseline (`40.298s -> 37.661s`), with `mapUpdateSec=14.377`, final-fusion `integrateGuideUpdateSec=0.507`, and tracking-reference `integrateGuideUpdateSec=1.271`.
  - RT regressed: first adjacent relative threshold hit at `286->287 @sourceIndex=487`, `2.413089mm / 1.541915deg`.
- Filtered native-reuse run:
  - Output root: `dist\tracking-v3-efficiency-1p5-native-guide-reuse-filtered-20260703`.
  - Added a stricter guide-source filter to approximate the old ordered rebuild path's normal/depth validity filtering.
  - `bareEquip04_upper 201_500`: V3 runtime `42.990s`, legacy runtime `22.996s`, ratio `1.869x`.
  - Runtime worsened versus the transform-cache baseline, and RT still regressed with first adjacent relative threshold hit at `286->287 @sourceIndex=487`, `2.127598mm / 1.446456deg`.
- Verification and cleanup:
  - Both native-reuse variants built and `TrackingV3ContractTest.exe` passed before data runs.
  - The native-reuse interface fields and backend fast path were reverted after rejection.
  - Rebuild after revert passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject native guide reuse for default promotion. The first version gave a real speedup toward `1.5x`, but changed guide behavior enough to create a strict adjacent RT hit; the filtered version lost the speedup and still did not recover the adjacent gate.
  - Do not repeat pending/native guide reuse without a stronger equivalence proof for the guide frame semantics. The next structural target should avoid changing the accepted raycast-guide history path and instead inspect TSDF lifecycle cost that does not feed the next reference guide, or continue reducing particle evaluator cost without altering candidate behavior.

## 2026-07-03 Rejected Particle Projection Inline Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - After the particle transform-cache cut, particle evaluation was still a meaningful coarse sub-bucket.
  - `find_correspond` and `count_residual` call `CameraInParam::point_to_image` inside per-point/per-particle loops.
  - Tested a local inline projection helper using the same camera parameters, while keeping particle counts, thresholds, candidate ordering, and V3 core data types unchanged.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-particle-projection-inline-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `40.486s`, legacy runtime `22.476s`, ratio `1.802x`.
  - Particle sub-bucket moved in the expected direction (`particleTrackSec=4.445s -> 3.297s`, rough search `2.166s -> 1.461s`, resample search `1.662s -> 1.189s`), but row-level runtime did not improve versus the transform-cache baseline because `mapUpdateSec` rose to `18.059s`.
  - RT regressed badly: first adjacent relative threshold hit at `197->198 @sourceIndex=398`, `2.105305mm / 1.457374deg`, and late direct max reached `5.096512mm / 6.319660deg`.
- Cleanup / verification:
  - Reverted only the local projection-inline helper and its uses.
  - Rebuild after revert passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. Although it reduces measured particle search time, even small projection arithmetic/order changes alter correspondence selection enough to create strict RT regressions.
  - Do not inline or approximate `CameraInParam::point_to_image` in the particle evaluator without a bitwise/equivalence harness. Future particle work should keep projection semantics untouched and target allocation, data access, or repeated transform work that preserves identical correspondence pixels.

## 2026-07-03 Rejected Particle Vector-Access Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - After rejecting projection inlining, tested whether keeping `CameraInParam::point_to_image` untouched but replacing hot-loop `get_vCoord` / `get_vNrv` calls with direct vector-reference access would reduce particle evaluation overhead.
  - This did not change thresholds, particle counts, candidate ordering, backend selection, or V3 core data types.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-particle-vector-access-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `41.880s`, legacy runtime `23.033s`, ratio `1.818x`.
  - Coarse worsened versus the kept transform-cache baseline: `coarseSec=7.474s -> 7.981s`, `particleTrackSec=4.445s -> 4.691s`.
  - RT also regressed by the strict adjacent gate: first adjacent relative threshold hit at `296->297 @sourceIndex=497`, `1.110516mm / 3.672441deg`; direct max `1.686052mm / 4.075127deg`.
- Cleanup / verification:
  - Reverted the vector-access substitutions and returned the particle loops to `get_vCoord` / `get_vNrv` access.
  - `rg -n "projectPointCached" src\Tracking\ParticalTrack.cpp` returned no matches.
  - Rebuild after revert passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. It neither improves row-level efficiency nor preserves the strict RT signal.
  - Do not continue with direct point/normal vector-access substitutions in the particle evaluator unless an equivalence harness proves identical correspondence behavior and measured runtime benefit.

## 2026-07-03 Rejected PointImage Vector-Fill Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - After the particle transform-cache cut, map/reference lifecycle remained the dominant runtime bucket.
  - `LegacyOctreeTsdfBackend::buildPointImage` and `LegacyPointImageTensorBuilder` rebuild legacy `PointImage` containers by repeatedly calling per-point setters.
  - Tested a narrow behavior-equivalent vector-fill path that wrote into existing `PointImage` backing vectors directly, without adding `PointImage` / `RangeImage` to V3 core and without changing thresholds, guide policy, reference selection, particle counts, or map cadence.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-pointimage-vector-fill-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `44.043s`, legacy runtime `22.592s`, ratio `1.950x`.
  - V3 valid `299/300`, legacy valid `263/300`, common valid `263`.
  - RT was clean: no direct `5mm / 5deg` hit and no relative or adjacent `2mm / 2deg` hit; adjacent max `1.620099mm / 1.170340deg`.
- Runtime result:
  - The change regressed the row-level runtime versus the kept transform-cache baseline: V3 `40.298s -> 44.043s`.
  - Map/reference buckets worsened instead of improving: `referenceSec=10.066s -> 11.189s`, `mapUpdateSec=17.278s -> 19.344s`.
  - Coarse build-point-image time also worsened: `buildPointImageSec=2.273s -> 3.178s`; tracking-reference TSDF `integratePointImageBuildSec=1.788s -> 2.310s`.
- Cleanup / verification:
  - Reverted the vector-fill changes in `Cloud.h`, `LegacyOctreeTsdfBackend.cpp`, and `LegacyPointImageTensorBuilder.cpp`.
  - Confirmed no vector-fill helper remnants remain beyond the original const vector getters.
  - Rebuild after revert passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. It is RT-clean, but it makes the main runtime buckets slower and moves away from the `1.5x` target.
  - Do not continue with direct `PointImage` vector-fill changes as an efficiency route; keep legacy `PointImage` access private to adapters/backends and return to larger lifecycle or particle-evaluator cuts with measured upside.

## 2026-07-03 Rejected Particle No-PointWeight Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `pointWeight` was pushed in `find_correspond`, stored in per-particle buffers, passed into `get_mat`, and then only assigned to `thisPointWeight`.
  - The matrix expressions still have the weight multiplication commented out, so removing the hot-path push/read looked behavior-equivalent while reducing per-correspondence work.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-particle-no-pointweight-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `42.972s`, legacy runtime `22.539s`, ratio `1.906x`.
  - V3 valid `299/300`, legacy valid `272/300`, common valid `272`.
  - RT was clean: no direct `5mm / 5deg` hit and no relative or adjacent `2mm / 2deg` hit; adjacent max `1.460721mm / 0.939426deg`.
- Runtime result:
  - Particle sub-buckets improved versus the kept transform-cache baseline: `particleTrackSec=4.445s -> 3.969s`, rough search `2.166s -> 1.723s`, resample search `1.662s -> 1.476s`.
  - The row-level runtime still worsened: V3 `40.298s -> 42.972s`.
  - The saving was outweighed by larger lifecycle buckets: `referenceSec=10.066s -> 10.837s`, `mapUpdateSec=17.278s -> 18.911s`, `coarseSec=7.474s -> 7.949s`, and coarse `buildPointImageSec=2.273s -> 3.043s`.
- Cleanup / verification:
  - Reverted only the no-`pointWeight` source changes, restoring the `pointWeight` buffer, `find_correspond` / `get_mat` signatures, push/read path, and `thisPointWeight` assignment.
  - Kept the accepted transform-cache optimization, range-local particle buffers, and coarse timing summaries intact.
  - Rebuild after revert passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. It is RT-clean and improves measured particle search time, but it regresses the focused row runtime and does not move toward the `1.5x` target.
  - Do not continue no-`pointWeight` removal without a broader row-level mechanism that prevents the map/reference/build-point-image buckets from giving back the particle saving.

## 2026-07-03 Rejected Async Final-Fusion Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The code already has a structural `trackingV3.reference.asyncFusionMapIntegration` path that can queue final-fusion map integration once the dedicated tracking-reference TSDF map is ready.
  - This looked like a safe lifecycle split to keep the tracking-reference TSDF hot path intact while moving final fused-output integration out of the frame feed path.
- Focused config:
  - Temporary artifact: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.async-final-fusion.json`.
  - Only changed `trackingV3.reference.asyncFusionMapIntegration=true`, keeping `useDedicatedTrackingReferenceTsdfMap=true` and `maxAsyncFusionMapQueueSize=3`.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-async-final-fusion-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `45.390s`, legacy harness `23.421s`, ratio `1.939x`.
  - V3 valid `299/300`, legacy valid `263/300`, common valid `263`.
  - RT regressed by the strict adjacent gate: first adjacent relative hit at `197->198 @sourceIndex=398`, `2.506288mm / 1.512808deg`.
- Runtime result:
  - The focused row worsened versus the kept transform-cache baseline: V3 `40.298s -> 45.390s`.
  - `mapUpdateSec` increased to `20.420s`, with `integrateFusionMapSec=17.059s`, `integrateTrackingReferenceMapSec=8.888s`, `integrateFinalFusionMapSec=6.665s`, and `integrateFusionGuideUpdateSec=2.820s`.
  - Async activity was real but not beneficial for the row-level gate: `asyncFusionQueued=157`, `asyncFusionIntegrated=157`, `asyncFusionFailed=0`, `asyncFusionWorkerSec=1.315s`.
  - Coarse and reference were also worse than the transform-cache baseline: `coarseSec=8.143s`, `referenceSec=11.152s`.
- Conclusion:
  - Reject this candidate. It does not reduce the feed-path total and introduces an adjacent RT hit on the focused row.
  - Do not promote `asyncFusionMapIntegration=true` as the default efficiency path in the current lifecycle shape. Future final-fusion work needs a sharper split than queueing the current legacy TSDF work, because the guide-update and tracking-reference costs remain in the hot path and the queued work still perturbs row-level behavior.

## 2026-07-03 Rejected Parallel Tracking/Final-Fusion TSDF Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Frames that integrate both the dedicated tracking-reference TSDF and the final-fusion TSDF appear to run two independent legacy TSDF map integrations in the same hot path.
  - Tested a default-off `trackingV3.reference.parallelDedicatedTrackingAndFusionIntegration` probe that ran the dedicated tracking-reference integration and final-fusion integration in parallel when both were needed, without changing thresholds, fusion eligibility, particle/coarse settings, ReLOC internals, or V3 core data types.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-parallel-tracking-final-fusion-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `38.490s`, legacy runtime `23.934s`, ratio `1.608x`.
  - V3 valid `299/300`, legacy valid `262/300`.
  - RT stayed clean on the focused row: no direct, relative, or adjacent threshold hit.
  - Runtime shape was promising: `mapUpdateSec=14.298s`, `referenceSec=10.533s`, `coarseSec=7.904s`, `integrateTrackingReferenceMapSec=8.647s`, `integrateFinalFusionMapSec=7.623s`, and `integrateFusionGuideUpdateSec=0.000s`.
- Controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-parallel-tracking-final-fusion-20260703`.
  - `bareEquip01_upper 201_500`: rejected. V3 runtime `47.345s`, legacy runtime `24.057s`, ratio `1.968x`; V3 valid `295/300`, legacy valid `283/300`; direct hit at `frameId=154 sourceIndex=354`, `5.505143mm / 4.086811deg`; first adjacent hit `151->152 @sourceIndex=352`, `5.958996mm / 4.249207deg`.
  - `bareEquip02_lower 201_500`: RT-clean, V3 runtime `39.764s`, legacy runtime `23.805s`, ratio `1.671x`, V3 valid `299/300`.
  - `bareEquip03_upper 201_500`: RT-clean, V3 runtime `39.079s`, legacy runtime `23.758s`, ratio `1.645x`, V3 valid `297/300`.
  - `bareEquip04_upper 201_500`: RT-clean, V3 runtime `36.622s`, legacy runtime `23.775s`, ratio `1.540x`, V3 valid `299/300`.
- Cleanup / verification:
  - Removed the temporary source option, JSON/log plumbing, and `std::async` parallel integration path after the control rejection.
  - Candidate-specific remnant search passed: no `parallelDedicatedTrackingAndFusionIntegration`, `TrackingReferenceIntegrationResult`, or `trackingReferenceMapMutex_` remains under `src`, `SlamSample`, or `tests`.
  - Rebuild after cleanup passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate for default promotion. It demonstrates useful cost shape and gets the focused row near the `1.5x` target, but the control-row regression on `bareEquip01_upper` is a clear adjacent/direct RT failure.
  - Do not retry this by thread scheduling, queue tuning, dataset-specific guards, or threshold tuning. A future structural map-update cut needs to preserve deterministic tracking-reference/final-fusion ordering or avoid running duplicate TSDF work by design rather than by concurrent execution.

## 2026-07-03 Rejected Moving PointImage Cache Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The remaining focused-row coarse bucket after the kept particle transform-cache cut was still about `7.474s`, with `buildPointImageSec=2.273s`.
  - Tested a narrow legacy-adapter-only cache for the moving-frame `PointImage` build inside `LegacyRaycastParticleCoarseAligner`, keyed by the same `SurfaceFrame*`, `frameId`, and point-image build options.
  - This did not move `PointImage` / `RangeImage` into V3 core and did not skip coarse, particle search, validation, thresholds, fusion eligibility, ReLOC, or reference selection.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-moving-pointimage-cache-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `39.572s`, legacy harness `23.911s`, ratio `1.655x`.
  - V3 valid `299/300`, legacy valid `264/300`, common valid `264`.
  - Runtime was only marginally better than the kept transform-cache baseline: `mapUpdateSec=16.851s`, `referenceSec=10.065s`, `coarseSec=7.174s`, `buildPointImageSec=2.250s`, `particleTrackSec=4.448s`.
  - The cache barely fired: `movingPointImageCacheHits=2`, `movingPointImageCacheMisses=299`.
  - RT regressed by the strict adjacent gate: first adjacent hit `296->297 @sourceIndex=497`, `4.803975mm / 3.096889deg`; direct max stayed below the `5mm / 5deg` gate at `4.533735mm / 2.983284deg`.
- Cleanup / verification:
  - Reverted the moving-frame cache fields, cache logic, and temporary summary log fields only.
  - Candidate-specific remnant search passed: no `movingPointImageCache`, `MovingPointImageCache`, `movingPointImageCacheHits`, or `movingPointImageCacheMisses` remains under `src`, `SlamSample`, or `tests`.
  - Rebuild after cleanup passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. The structural hit rate is too low to matter, and the focused row fails the adjacent RT gate.
  - Do not continue per-frame moving `PointImage` caching in the coarse adapter as an efficiency route. Future coarse work should either reduce routine particle invocations structurally or change the search center/representation with explicit RT controls.

## 2026-07-03 Rejected Valid-Leaf Refresh Skip Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `LegacyOctreeTsdfBackend::integrate()` refreshes `validLeafCount` with `get_vaild_leaf_num()` after every synchronous and deferred TSDF integration.
  - Repository search showed this value was used for summaries and `SurfaceMapUpdateResult::totalPointCount`, not as a next-frame reference, coarse, validation, or fusion eligibility input.
  - Tested a default-compatible temporary option `trackingV3.legacyOctreeTsdf.refreshValidLeafCountAfterIntegrate=false` to skip that post-fusion stats refresh while leaving TSDF fusion, guide update, reference selection, particle/coarse, validation, thresholds, and ReLOC unchanged.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.no-validleaf-refresh.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-no-validleaf-refresh-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `39.785s`, legacy harness `23.749s`, ratio `1.675x`.
  - V3 valid `299/300`, legacy valid `252/300`, common valid `252`.
  - RT stayed clean: no direct, relative, or adjacent threshold hit; adjacent max `0.973057mm / 0.740146deg`.
- Runtime result:
  - Runtime moved only marginally versus the kept transform-cache baseline: V3 `40.298s -> 39.785s`.
  - Main buckets were essentially unchanged: `mapUpdateSec=17.267s`, `referenceSec=10.032s`, `coarseSec=7.060s`, `integrateTrackingReferenceMapSec=7.791s`, `integrateFinalFusionMapSec=6.615s`.
  - The change also made summary `validLeaves=0` for both final-fusion and tracking-reference TSDF summaries, reducing observability of the generated TSDF state.
- Cleanup / verification:
  - Reverted the temporary option, JSON parsing, option logging, and conditional refresh logic.
  - Candidate-specific remnant search passed: no `refreshValidLeafCountAfterIntegrate` remains under `src`, `SlamSample`, or `tests`.
  - Rebuild after cleanup passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate for default promotion. It is RT-clean but too small to matter for the `~1.5x` target and weakens TSDF summary evidence.
  - Do not pursue post-fusion `validLeafCount` suppression as a structural efficiency path. Keep focusing on map/reference lifecycle work that removes real TSDF integration or raycast work, not summary-only accounting.

## 2026-07-03 Rejected Raycast Surface-Build Combine Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `LegacyOctreeTsdfBackend::buildReference()` builds both a `PointCloudSurfaceMapSnapshot` for raycast reference-map quality and an ordered V3 `SurfaceFrame` for native/ordered ICP from the same raycast `PointImage`.
  - Tested a backend-private combined raycast post-process pass that generated the snapshot and ordered frame together while keeping `PointImage` private to the legacy TSDF backend and preserving the original raycast/native coordinate split.
  - This did not move `PointImage` / `RangeImage` into V3 core and did not change thresholds, coarse/particle settings, fusion eligibility, ReLOC, or reference selection.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-raycast-surface-build-combine-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `43.547s`, legacy harness `23.779s`, ratio `1.831x`.
  - V3 valid `299/300`, legacy valid `268/300`, common valid `268`.
  - Runtime worsened versus the kept transform-cache baseline: `referenceSec=10.887s`, `mapUpdateSec=18.265s`, `coarseSec=8.228s`; tracking-reference TSDF `raycastSnapshotSec=1.585s`, `raycastReferenceMapSec=1.322s`, and final-fusion TSDF `raycastSnapshotSec=0.083s`.
  - RT failed the strict adjacent gate: first adjacent hit `197->198 @sourceIndex=398`, `2.144653mm / 1.226614deg`; worst adjacent hit `290->291 @sourceIndex=491`, `6.290709mm / 4.915606deg`.
- Cleanup / verification:
  - Reverted the combined raycast surface-build helper and restored the original separate `snapshotFromRaycastFrame()` and `populateOrderedSurfaceFrameFromRaycast()` post-processing path.
  - Candidate-specific remnant search passed: no `RaycastReferenceSurfaceBuildResult` or `buildRaycastReferenceSurface` remains under `src\TrackingV3\Map\LegacyOctreeTsdfBackend.cpp`.
  - Rebuild after cleanup passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. It adds post-process complexity, is slower on the focused row, and introduces adjacent RT regression.
  - Do not pursue raycast snapshot/ordered-frame traversal fusion as a structural efficiency route unless a future design removes the downstream `PointCloudSurfaceMap` quality path entirely with clean controls.

## 2026-07-03 Rejected Particle Scalar Row Accumulation Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `ParticleTrack::get_mat()` builds a small 7-element Eigen temporary for every retained correspondence while accumulating the 6x6 / 6x1 normal-equation terms.
  - Tested an implementation-only scalar row array inside the same loop, preserving the same correspondences, same `nth_element` trimming, same `pointWeight` path, same particle counts requested by the caller, and the same `get_iterRT()` solve.
  - This did not change thresholds, particle search parameters, coarse invocation policy, V3 core data types, reference selection, fusion eligibility, or ReLOC.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-particle-scalar-row-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `43.460s`, legacy harness `23.605s`, ratio `1.841x`.
  - V3 valid `299/300`, legacy valid `264/300`, common valid `264`.
  - RT stayed clean: no direct, relative, or adjacent threshold hit; adjacent max `1.287568mm / 1.351853deg`.
  - Particle track internals improved in isolation (`particleTrackSec=3.686s`, `particleRoughSearchSec=1.720s`, `particleResampleSearchSec=1.413s`) but the total focused row regressed versus the kept transform-cache baseline, with `mapUpdateSec=19.397s`, `referenceSec=11.119s`, and `coarseSec=7.758s`.
- Cleanup:
  - Reverted the scalar-row accumulation patch and restored the existing Eigen row temporary in `ParticleTrack::get_mat()`.
- Conclusion:
  - Reject this candidate for now. It is RT-clean and suggests `get_mat()` still has micro-optimization potential, but the end-to-end focused row regressed and the selected particle counts shifted enough that this is not a safe default promotion for the `~1.5x` goal.
  - Do not keep scalar normal-equation row rewrites unless a future candidate proves end-to-end speedup across the focused row and controls.

## 2026-07-03 Rejected Native Reference Guide-Update Reuse Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `LegacyOctreeTsdfBackend::buildReference()` already exposes a backend-private `nativeReferenceView` as a legacy `PointImage` for the raycast reference.
  - Tested passing that opaque native reference hint through `SurfaceMapIntegrationRequest` and reusing it during legacy TSDF guide update instead of rebuilding the accepted ordered reference `PointImage`.
  - The probe kept `PointImage` private to the legacy adapter/backend boundary and did not place `PointImage` / `RangeImage` in V3 core, pipeline state, metrics, or optimizer-facing types.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-native-guide-pointimage-reuse-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `41.114s`, legacy harness `23.353s`, ratio `1.761x`.
  - V3 valid `299/300`, legacy valid `262/300`, common valid `262`.
  - Runtime improved in the intended guide-update sub-bucket: final-fusion TSDF `integrateGuideUpdateSec=0.627s`, tracking-reference TSDF `integrateGuideUpdateSec=1.477s`.
  - The row still missed the `~1.5x` target: `mapUpdateSec=15.616s`, `referenceSec=11.511s`, `coarseSec=8.334s`, total pipeline `40.770s`.
  - RT failed the focused adjacent gate: first adjacent hit `267->268 @sourceIndex=468`, `4.825665mm / 2.898141deg`; the next adjacent pair `268->269 @sourceIndex=469` also showed `4.340788mm / 2.586071deg`.
- Cleanup / verification:
  - Reverted the opaque integration-request native-reference fields, pipeline propagation, async pending pointer clearing, backend helper, and the three guide-update reuse sites.
  - Candidate-specific remnant search passed for the integration path; only the pre-existing `ReferenceResult::nativeReferenceView` assignment in `buildReference()` remains.
  - Rebuild after cleanup passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. It cuts real guide-update work, but the focused row introduces a clear adjacent RT branch hit and still does not reach `1.5x`.
  - Do not propagate legacy `PointImage` native reference hints into `SurfaceMapIntegrationRequest` for guide-update reuse unless a future design can prove equivalent guide-frame semantics across focused and control rows.

## 2026-07-03 Rejected Tracking-Reference TSDF No Input Color Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The dedicated tracking-reference TSDF is used for reference/raycast geometry, while final-fusion TSDF still owns the colored mesh output.
  - Tested a backend-private option to skip source color tensor lookup/conversion only for the dedicated tracking-reference TSDF `PointImage` build, leaving final-fusion color population unchanged.
  - This did not change thresholds, fusion eligibility, coarse/fine tracking, ReLOC, reference selection, or V3 core data types.
- Verification before data runs:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-tracking-ref-no-input-color-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `39.239s`, legacy harness `24.087s`, ratio `1.629x`.
  - V3 valid `299/300`, legacy valid `257/300`, common valid `257`.
  - RT stayed focused-row clean: direct max `1.745967mm / 1.613181deg`, adjacent max `1.115218mm / 1.094323deg`, and no adjacent `2mm / 2deg` hit.
  - Runtime shape improved only modestly: `mapUpdateSec=16.907s`, `referenceSec=9.780s`, `coarseSec=6.920s`, `integrateTrackingReferenceMapSec=7.572s`, `integrateFinalFusionMapSec=6.508s`.
- Controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-tracking-ref-no-input-color-20260703`.
  - `bareEquip01_upper 201_500`: rejected. V3 `48.287s`, legacy `23.902s`, ratio `2.020x`; V3 valid `296/300`; direct hit at `frameId=154 sourceIndex=354`, `5.709361mm / 4.288517deg`; first adjacent hit `155->156 @sourceIndex=356`, `2.788204mm / 1.881776deg`.
  - `bareEquip02_lower 201_500`: RT-clean, V3 valid `300/300`, adjacent max `1.255537mm / 1.739229deg`.
  - `bareEquip03_upper 201_500`: rejected. V3 valid `299/300`; adjacent hits `259->260 @sourceIndex=460`, `2.232003mm / 1.562034deg`, and `260->261`, `2.479118mm / 1.541655deg`.
  - `bareEquip04_upper 201_500`: rejected in controls. V3 valid `299/300`; adjacent hits `296->297 @sourceIndex=497`, `3.284776mm / 2.452879deg`, and `297->298`, `3.289589mm / 2.408640deg`.
- Cleanup / verification:
  - Reverted the temporary `copyInputColors` option, the conditional color tensor lookup in `LegacyOctreeTsdfBackend::buildPointImage()`, and the tracking-reference-only option override in `SlamSample`.
  - Candidate-specific remnant search passed: no `copyInputColors` remains under `src`, `SlamSample`, `tests`, or `docs` before this note.
- Conclusion:
  - Reject this candidate. The focused row was useful and clean, but 3 of 4 control rows introduced adjacent RT regressions and the controls remained too far above the `~1.5x` target.
  - Do not continue by suppressing tracking-reference input color population as a default efficiency path. Future TSDF lifecycle cuts need to remove duplicate integration/raycast work structurally without perturbing guide/reference semantics.

## 2026-07-03 Rejected Primary-Coarse Arbiter Low-Observable Confirmation Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The existing `enablePrimaryCoarseArbiter` path removes routine legacy-particle primary coarse calls but has known branch-risk windows.
  - Tested combining it with the existing `confirmLowObservableParticleAfterArbiterBypass` provisional-recovery confirmation path, so low-observable particle branches would require next-frame confirmation instead of being promoted as ordinary steady-state.
  - This used existing lifecycle state and config plumbing; it did not tune thresholds, add dataset-specific gates, change TSDF/reference policy, or move `PointImage` / `RangeImage` into V3 core.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-confirm-lowobs.json`.
  - Fair split-config output root: `dist\tracking-v3-efficiency-1p5-arbiter-confirm-lowobs-splitcfg-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `40.278s`, legacy runtime `22.478s`, ratio `1.792x`.
  - V3 valid `299/300`, legacy valid `267/300`, common valid `267`.
  - Runtime did cut coarse work (`coarseCalls=128`, `coarseSec=3.669s`, `primaryAttempts=123`, `bypassed=177`) but cost moved into map/reference: `mapUpdateSec=19.621s`, `referenceSec=11.594s`, `integrateTrackingReferenceMapSec=9.031s`, `integrateFinalFusionMapSec=7.395s`.
  - RT failed the focused adjacent gate: first direct hit `frameId=297 sourceIndex=497`, `5.465290mm / 3.537244deg`; first adjacent hit `296->297 @sourceIndex=497`, `5.990184mm / 3.624714deg`, followed by `297->298`, `5.607489mm / 3.390211deg`.
- Cleanup / verification:
  - No source code was changed for this probe; the only candidate artifact is the generated config under `dist\tracking-v3-efficiency-1p5-configs`, which is generated/ignored output.
- Conclusion:
  - Reject this candidate on the focused row; do not run controls.
  - The existing low-observable confirmation hook does not make the arbiter safe enough and does not improve total runtime versus the kept transform-cache baseline. Future work should not keep layering arbiter guards; focus on non-arbiter map/reference duplicate-work removal or a genuinely different V3-native initializer boundary.

## 2026-07-03 Rejected Coarse PointImage No-Color Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `LegacyRaycastParticleCoarseAligner` only needs coordinates, normals, and weights for particle coarse search; `ParticleTrack` does not read `PointImage` color.
  - Tested disabling color population only in the coarse adapter's `LegacyPointImageTensorBuildOptions`, leaving TSDF/final-fusion color handling unchanged.
  - This did not change thresholds, primary-coarse call policy, TSDF/reference policy, ReLOC, or V3 core data types.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-coarse-no-color-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `66.470s`, legacy runtime `25.808s`, ratio `2.575x`.
  - V3 valid `299/300`, legacy valid `269/300`, common valid `269`.
  - RT stayed clean: no direct, relative, or adjacent threshold hit; adjacent max `1.518316mm / 1.011470deg`.
  - Runtime badly regressed versus the kept transform-cache baseline: `coarseSec=12.312s`, `buildPointImageSec=4.627s`, `particleTrackSec=6.198s`, `referenceSec=17.253s`, `mapUpdateSec=28.520s`.
- Cleanup / verification:
  - Reverted the coarse adapter `enableColor=false` line only.
- Conclusion:
  - Reject this candidate. Even if particle logic does not consume color directly, changing the coarse `PointImage` layout/input path perturbs runtime heavily and does not move toward `~1.5x`.
  - Do not continue coarse `PointImage` color suppression as an efficiency path.

## 2026-07-03 Rejected Retained Tracking-Geometry Snapshot Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - `BasicTrackingPipeline` keeps retained frames for last-accepted, pending-recovery, and reference-anchor state.
  - Tested a narrow `RetainedSurfaceFrameMode::TrackingGeometry` path that copied only `Positions`, `Normals`, and `Validity` for pipeline retained snapshots, while leaving async/fusion retained frames on the existing full-copy path.
  - This did not change thresholds, coarse/particle settings, TSDF/reference policy, ReLOC, or V3 core data types.
- Verification before data run:
  - `git diff --check` reported only the known CRLF warnings in `docs/planning/progress.md`, `src/DataStructures/Cloud.h`, `src/Fusion/FusionAttach.hpp`, and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-retained-tracking-geometry-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `46.712s`, legacy harness `23.814s`, ratio `1.962x`.
  - V3 valid `299/300`, legacy valid `266/300`, common valid `266`.
  - RT stayed clean: no direct, relative, or adjacent threshold hit; adjacent max `1.383717mm / 0.840242deg`.
- Runtime result:
  - The focused row regressed materially versus the kept transform-cache baseline: V3 `40.298s -> 46.712s`.
  - `retainSnapshotSec` itself was only `0.400s`, so tensor-copy slimming was not a meaningful bottleneck.
  - Main buckets worsened instead of improving: `mapUpdateSec=19.501s`, `referenceSec=11.807s`, `coarseSec=8.998s`, `integrateTrackingReferenceMapSec=8.702s`, and `integrateFinalFusionMapSec=7.544s`.
- Cleanup:
  - Reverted the `RetainedSurfaceFrameMode` API, the tracking-geometry tensor list, and the pipeline retained-snapshot call-site.
- Conclusion:
  - Reject this candidate. It is RT-clean but slower end-to-end, and retained snapshot copying is too small to matter for the `~1.5x` target.
  - Do not pursue retained-frame tensor slimming as a structural efficiency path unless a future profile shows it is actually dominant.

## 2026-07-03 Rejected Backend-Private Guide Reference Reuse Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Attribution instrumentation kept:
  - Added `integrateGuideReferenceBuildSec`, `integrateGuideProjectionSec`, `integrateGuideUpdateAttempts`, and `integrateGuideUpdateSuccess` to the legacy octree TSDF timing summaries.
  - Focused attribution root: `dist\tracking-v3-efficiency-1p5-guide-update-attribution-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `44.709s`, legacy runtime `22.992s`, ratio `1.944x`; RT clean with adjacent max `1.066952mm / 0.950466deg`.
  - Hotspot split: final-fusion TSDF `integrateGuideUpdateSec=1.480s` (`referenceBuild=1.038s`, `projection=0.442s`); tracking-reference TSDF `integrateGuideUpdateSec=3.792s` (`referenceBuild=2.686s`, `projection=1.106s`).
- Reuse hypothesis:
  - `LegacyOctreeTsdfBackend::buildReference()` already stores a backend-private `pendingRaycastReferenceGuideFrame` and pose.
  - Temporarily reused that pending native raycast frame inside the same backend when `updateRaycastGuideFromAcceptedReference()` received the same ordered-reference frame and pose.
  - This did not add `PointImage` / `RangeImage` to V3 core, pipeline state, metrics, or optimizer-facing types.
- Verification before data run:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-guide-reference-reuse-20260703`.
  - `bareEquip04_upper 201_500`: V3 runtime `39.779s`, legacy runtime `22.828s`, ratio `1.742x`.
  - V3 valid `299/300`, legacy valid `263/300`, common valid `263`.
  - RT stayed clean: no direct, relative, or adjacent threshold hit; adjacent max `1.031267mm / 0.727393deg`.
  - Intended sub-bucket improved: tracking-reference TSDF `integrateGuideReferenceBuildSec=0.161s` with `integrateGuideReferenceReuse=283/298`; map update fell to `15.721s`.
- Controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-guide-reference-reuse-20260703`.
  - `bareEquip01_upper 201_500`: rejected. V3 runtime `45.678s`, legacy runtime `23.192s`, ratio `1.970x`; V3 valid `298/300`; direct hit at `frameId=131 sourceIndex=331`, `5.132339mm / 7.941306deg`; first adjacent hit `130->131 @sourceIndex=331`, `6.073766mm / 8.687726deg`.
  - `bareEquip02_lower 201_500`: rejected. V3 runtime `41.682s`, legacy runtime `22.958s`, ratio `1.816x`; V3 valid `299/300`; first adjacent hit `131->132 @sourceIndex=332`, `2.294443mm / 1.852798deg`.
  - `bareEquip03_upper 201_500`: RT-clean, V3 runtime `40.789s`, adjacent max `1.691355mm / 0.959720deg`.
  - `bareEquip04_upper 201_500`: RT-clean, adjacent max `1.006972mm / 1.093415deg`.
- Cleanup:
  - Reverted the temporary same-backend pending guide-frame reuse and the `integrateGuideReferenceReuse` counter/log fields.
  - Candidate-specific remnant search passed: no `integrateGuideReferenceReuse`, `canReusePendingRaycastReference`, `builtReferencePointImage`, or `guide-reference reuse` remains under `src`, `SlamSample`, `tests`, or this progress file before this note.
- Conclusion:
  - Reject the reuse candidate. It cuts real guide-update work and improves the focused row, but it introduces clear control-row adjacent RT failures and still does not reach the `~1.5x` target across controls.
  - Keep the guide-update attribution instrumentation because it is behavior-neutral and useful for future structural map/reference work.
  - Do not retry guide-reference reuse by passing native `PointImage` through pipeline requests or by same-backend pending-frame substitution without an equivalence proof for guide-frame semantics.

## 2026-07-03 Rejected Final-Fusion Guide Suppression After Tracking-Reference Ready Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - With `useDedicatedTrackingReferenceTsdfMap=true` and `useTrackingReferenceMapForFinalMesh=false`, the dedicated tracking-reference TSDF owns the raycast/reference path after bootstrap.
  - Tested a default-off option that suppressed final-fusion TSDF guide refresh once the dedicated tracking-reference TSDF was ready.
  - The probe did not tune thresholds, change primary coarse/fine alignment policy, alter ReLOC, or move `PointImage` / `RangeImage` into V3 core.
- Verification before data runs:
  - `git diff --check` reported only known CRLF warnings in `docs/planning/progress.md`, `src/DataStructures/Cloud.h`, `src/Fusion/FusionAttach.hpp`, and `src/Tracking/IcpBaseOnCam.cpp`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.suppress-final-guide-after-tracking-ref-ready.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-suppress-final-guide-after-tracking-ref-ready-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `44.148s`, legacy harness `24.482s`, ratio `1.803x`.
  - V3 valid `299/300`, legacy valid `261/300`, common valid `261`.
  - RT stayed clean: no direct, relative, or adjacent threshold hit; adjacent max `1.329285mm / 0.937917deg`.
  - Intended final-fusion guide-update work was suppressed: final-fusion TSDF `integrateGuideUpdateAttempts=5`, `integrateGuideUpdateSec=0.065s`; `skippedRoutineGuideUpdates=119`.
  - End-to-end result still missed the target and did not improve enough: `runtimeRunSec=43.993s`, `mapUpdateSec=17.926s`, `referenceSec=11.633s`, and `integrateTrackingReferenceMapSec=9.046s`.
- Controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-suppress-final-guide-after-tracking-ref-ready-20260703`.
  - `bareEquip01_upper 201_500`: rejected. V3 `214.131s`, legacy `24.276s`, ratio `8.821x`; V3 valid only `185/300`; runtime shifted into recovery (`relocSec=134.691s`, `fineSec=31.600s`).
  - `bareEquip02_lower 201_500`: RT-clean but too slow. V3 `43.763s`, legacy `23.847s`, ratio `1.835x`; adjacent max `0.838712mm / 1.104531deg`.
  - `bareEquip03_upper 201_500`: RT-clean but too slow. V3 `41.075s`, legacy `23.649s`, ratio `1.737x`; adjacent max `1.680992mm / 1.030633deg`.
  - `bareEquip04_upper 201_500`: rejected. V3 `39.349s`, legacy `24.019s`, ratio `1.638x`; first adjacent hit `197->198 @sourceIndex=398`, `2.686799mm / 1.742075deg`; adjacent max `3.003175mm / 1.995628deg`.
- Cleanup / verification:
  - Reverted the default-off option, JSON parsing, log field, and final-fusion guide suppression branch.
  - Candidate-specific remnant search passed before this note: no `suppressFinalFusionGuideAfterTrackingReferenceReady` remained under `src`, `SlamSample`, `tests`, or this progress file.
  - Rebuild after cleanup passed: `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe`.
- Conclusion:
  - Reject this candidate. Final-fusion guide suppression removes the intended guide-update work, but it is not behavior-neutral across controls and can collapse into recovery on `bareEquip01_upper`.
  - Do not pursue final-fusion guide suppression after tracking-reference readiness as a default speed path.
  - Future map/reference lifecycle cuts still need to remove duplicate integration/raycast work without starving guide/history effects or destabilizing final-fusion/reference interaction.

## 2026-07-03 Rejected Map-Projective Reference Disable Probe

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - Current focused logs show only `mapProjectiveCandidate=2` and `mapProjectiveReference=0`, so disabling map-projective reference/history maintenance might remove unused point-map bookkeeping without changing the dominant TSDF raycast path.
  - Tested config-only `trackingV3.reference.mapProjectiveReferenceEnabled=false`.
  - This did not tune thresholds, change coarse/fine policy, alter TSDF cadence, touch ReLOC, or move `PointImage` / `RangeImage` into V3 core.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.no-map-projective-reference.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-no-map-projective-reference-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `48.766s`, legacy harness `24.032s`, ratio `2.029x`.
  - V3 valid `299/300`, legacy valid `267/300`, common valid `267`.
  - RT stayed clean: no direct, relative, or adjacent threshold hit; adjacent max `1.412879mm / 0.839138deg`.
  - Runtime regressed versus the kept transform-cache baseline and recent safe runs: `mapUpdateSec=21.151s`, `referenceSec=12.588s`, `coarseSec=8.860s`, `integrateTrackingReferenceMapSec=9.731s`, and `integrateFinalFusionMapSec=8.024s`.
- Cleanup / verification:
  - No source code was changed for this probe; only generated config/output artifacts under `dist`.
  - Controls were not run because the focused row was slower by a wide margin while still far from `~1.5x`.
- Conclusion:
  - Reject this candidate. Disabling map-projective reference/history does not remove a meaningful cost and appears to perturb the focused row into worse map/reference timing.
  - Do not use `mapProjectiveReferenceEnabled=false` as an efficiency path unless future architecture removes map-projective history for a separate correctness reason.

## 2026-07-03 Reference Attribution Diagnostic Checkpoint

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Goal:
  - Continue from the ordered-reference ICP sampling cut and the known primary-coarse arbiter near-target path.
  - Avoid retrying rejected arbiter guard/probe variants; inspect the remaining map/reference hot path.
- Current arbiter repros with `enablePrimaryCoarseArbiter=true`:
  - Focused `bareEquip04_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-arbiter-current-repro-20260703`: V3 `35.936s`, legacy `23.625s` in the later reference-attribution run's same legacy timing band implies the arbiter path is still around the `1.5x` target on the focused row; the direct repro run was RT-clean with adjacent max `1.801496mm / 1.019338deg`.
  - Canary `bareEquip03_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-arbiter-current-bare03-20260703`: V3 `38.447s`; RT had one adjacent hit at `73->74 @sourceIndex=274`, `2.251749mm / 1.541854deg`.
  - Same-code default `bareEquip03_upper 201_500`, output root `dist\tracking-v3-efficiency-1p5-default-current-bare03-20260703`: V3 `51.943s`; it also had a near-boundary adjacent hit at `111->112 @sourceIndex=312`, `2.040248mm / 1.707674deg`.
- Interpretation:
  - The arbiter remains the clearest structural route toward `~1.5x`, but the `bareEquip03_upper` risk is not isolated to the exact bypass frame. It appears as trajectory/branch sensitivity after earlier bypass/primary-reference lifecycle differences.
  - Do not revive the previously rejected broad lifecycle guard, CV-chain guard, accepted-probe expansion, or low-observable confirmation paths as-is; they either gave back the coarse saving or moved the RT failure window.
- Behavior-neutral implementation:
  - Added `TrackingFusionReferenceSummary` counters that classify dedicated tracking-reference TSDF integrations by reason:
    - `trackingReferenceFusionAlignedUpdates`
    - `trackingReferenceRoutineCadenceUpdates`
    - `trackingReferenceLowOverlapUpdates`
    - `trackingReferenceBootstrapUpdates`
    - `trackingReferenceOtherUpdates`
  - `SlamSample` now prints these counters in `TRACKING_V3_REFERENCE_SUMMARY`.
  - This changes only attribution logging; it does not change integration policy, coarse/fine tracking, reference selection, thresholds, ReLOC, or V3 core data types.
- Verification:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused attribution run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-current-repro.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-reference-attribution-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `43.417s`, legacy harness `23.625s`, ratio `1.838x`.
  - V3 valid `299/300`, legacy valid `268/300`, common valid `268`.
  - RT stayed clean: adjacent max `0.819210mm / 0.556453deg`, no adjacent `2mm / 2deg` hit.
  - Runtime shape: `referenceSec=12.576s`, `coarseSec=3.594s`, `fineSec=2.732s`, `mapUpdateSec=21.486s`.
  - Reference summary split: `trackingReferenceMapUpdates=299`, `trackingReferenceFusionAlignedUpdates=166`, `trackingReferenceRoutineCadenceUpdates=133`, `trackingReferenceLowOverlapUpdates=0`, `trackingReferenceBootstrapUpdates=0`, `trackingReferenceOtherUpdates=0`, `trackingReferenceSupplementalUpdates=133`.
  - Tracking-reference TSDF internals: `integrateGuideUpdateAttempts=298`, `integrateGuideUpdateSec=4.670s`, `integrateGuideReferenceBuildSec=3.326s`, `integrateGuideProjectionSec=1.344s`, `raycastRefRequests=286`.
- Conclusion:
  - Keep this attribution patch as behavior-neutral evidence plumbing.
  - The remaining large focused-row cost is now explicitly split: about `166` tracking-reference integrations are aligned with final-fusion frames, while `133` are routine-cadence supplemental tracking-reference updates.
  - Do not simply disable routine tracking-reference updates: earlier final-fusion/tracking-reference suppression and guide-reference reuse probes showed control-row RT/recovery regressions.
  - The next structural candidate should target duplicate work inside routine-cadence supplemental tracking-reference updates, or separate guide/history refresh from full TSDF integration with an equivalence check, rather than hard-skipping those updates.

## 2026-07-03 Rejected Routine-Cadence Tracking-Reference Guide Refresh Suppression

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Hypothesis:
  - The attribution checkpoint showed `133` routine-cadence supplemental tracking-reference TSDF updates on the focused arbiter row.
  - Tested a default-off option, `trackingV3.reference.suppressRoutineCadenceTrackingReferenceGuideRefresh=true`, that keeps routine-cadence tracking-reference TSDF integration but suppresses guide/history refresh for those supplemental updates.
  - The probe did not tune thresholds, change coarse/fine tracking policy, alter ReLOC, or move `PointImage` / `RangeImage` into V3 core.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-suppress-routine-tracking-ref-guide-refresh.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-suppress-routine-tracking-ref-guide-refresh-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `36.298s`, legacy harness `23.841s`, ratio `1.522x`.
  - V3 valid `299/300`; RT stayed adjacent-clean with adjacent max `1.424377mm / 0.695726deg`.
  - The intended guide work dropped: `routineGuideRefreshSuppressed=133`, guide-update attempts fell from about `298` to `165`, `integrateGuideUpdateSec=1.913s`, `integrateGuideReferenceBuildSec=1.345s`, and `integrateGuideProjectionSec=0.569s`.
- Controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-suppress-routine-tracking-ref-guide-refresh-20260703`.
  - `bareEquip01_upper 201_500`: rejected. V3 `222.933s`, legacy `24.015s`, ratio `9.283x`; V3 valid only `148/300`; first adjacent hit `5->6 @sourceIndex=206`, `2.074860mm / 5.226190deg`; runtime collapsed into recovery with `relocSec=149.178s`.
  - `bareEquip02_lower 201_500`: RT-clean but above target, V3 `40.867s`, legacy `23.748s`, ratio `1.721x`; adjacent max `1.328330mm / 1.015691deg`.
  - `bareEquip03_upper 201_500`: RT-clean but above target, V3 `38.427s`, legacy `23.697s`, ratio `1.622x`; adjacent max `1.466598mm / 0.937489deg`.
  - `bareEquip04_upper 201_500`: RT-clean and near target, V3 `35.119s`, legacy `23.745s`, ratio `1.479x`; adjacent max `1.971087mm / 0.975179deg`.
- Cleanup / current state:
  - The option remains default-off as a diagnostic boundary; `SlamSample/algPara.json` does not enable it.
  - The behavior-neutral reason attribution counters and `TRACKING_V3_TRACKING_REFERENCE_UPDATE_REASON_SUMMARY` log remain useful and should be kept.
- Conclusion:
  - Reject routine-cadence tracking-reference guide refresh suppression as a default speed path.
  - Do not run the 12-row matrix for this candidate.
  - The failure shape on `bareEquip01_upper` shows that routine supplemental guide/history effects are still carrying low-observable or quality-risk tracking continuity, even when focused rows look near `1.5x`.
  - The next structural cut should preserve those guide/history effects on risky rows while removing duplicate routine-cadence work only where the reference lifecycle proves equivalence.

## 2026-07-03 Backend Integration Attribution Diagnostic

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Goal:
  - The routine-cadence guide-refresh suppression probe proved that simply dropping guide/history refresh is unsafe on controls.
  - Added behavior-neutral TSDF backend attribution to split full integration time by caller role before attempting another structural cut.
- Implementation:
  - Added `SurfaceMapIntegrationAttribution` to `SurfaceMapIntegrationRequest`.
  - `TrackingFusionSurfaceMap` now tags dedicated tracking-reference TSDF integration as fusion-aligned, routine cadence, low-overlap, bootstrap, or other, and tags final-fusion map integration separately.
  - `LegacyOctreeTsdfBackendStats` now accumulates seconds and counts for these attribution buckets.
  - `SlamSample` logs the new backend buckets in `TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING` and `TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY`.
  - This is diagnostics-only: no integration decision, reference selection, coarse/fine tracking, ReLOC, threshold, or V3 core data type behavior changed.
- Verification:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused attribution run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-current-repro.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-backend-attribution-20260703`.
  - `bareEquip04_upper 201_500`: V3 harness `34.284s`, legacy harness `24.263s`, ratio `1.413x`.
  - V3 valid `299/300`, legacy valid `265/300`, common valid `265`.
  - RT stayed clean: adjacent max `0.960212mm / 0.791847deg`, no adjacent `2mm / 2deg` hit.
  - Runtime shape: `referenceSec=9.475s`, `coarseSec=3.167s`, `fineSec=2.870s`, `mapUpdateSec=15.873s`.
  - Integration split: `integrateTrackingReferenceMapSec=6.715s`, `integrateFinalFusionMapSec=6.441s`, `finalFusionIntegrateSec=6.440s / 166`.
  - Tracking-reference TSDF split: `fusionAlignedIntegrateSec=3.634s / 166`, `routineCadenceIntegrateSec=3.080s / 133`, low-overlap/bootstrap/other all `0`.
  - Tracking-reference internals: `integratePointImageBuildSec=1.480s`, `integrateFusionSec=1.872s`, `integrateGuideUpdateSec=2.679s`, `raycastCallSec=1.740s`, `raycastReferenceMapSec=1.285s`.
- Conclusion:
  - Keep the backend attribution diagnostics; they give a behavior-neutral way to compare future map/reference cuts.
  - On the focused arbiter row, routine-cadence tracking-reference full integration is about `3.1s`, not the whole remaining gap. Hard-skipping or guide-refresh suppression is already rejected by controls.
  - The larger remaining focused cost is the combined duplicate TSDF lifecycle: final-fusion integration `~6.4s`, tracking-reference fusion-aligned integration `~3.6s`, routine-cadence integration `~3.1s`, and reference raycast `~9.5s`.
  - The next structural candidate should target shared work between fusion-aligned tracking-reference integration and final-fusion integration, or a native/reference lifecycle that preserves guide/history effects while reducing duplicate TSDF updates. Do not retry routine-cadence guide suppression as a default path.

### 201_500 Controls With Backend Attribution

- Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-current-repro.json`.
- Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-backend-attribution-20260703`.
- Ratios:
  - `bareEquip01_upper 201_500`: V3 `41.426s`, legacy `23.784s`, ratio `1.742x`, V3 valid `298/300`.
  - `bareEquip02_lower 201_500`: V3 `36.487s`, legacy `23.538s`, ratio `1.550x`, V3 valid `299/300`.
  - `bareEquip03_upper 201_500`: V3 `35.979s`, legacy `23.517s`, ratio `1.530x`, V3 valid `299/300`.
  - `bareEquip04_upper 201_500`: V3 `33.933s`, legacy `23.516s`, ratio `1.443x`, V3 valid `299/300`.
- RT gate:
  - `bareEquip01_upper`: rejected by adjacent RT, first adjacent hit `6->7 @sourceIndex=207`, `2.403134mm / 3.369195deg`; adjacent max `8.716428mm / 17.037014deg`.
  - `bareEquip02_lower`: RT-clean, adjacent max `1.782464mm / 1.218115deg`.
  - `bareEquip03_upper`: rejected by adjacent RT, first adjacent hit `69->70 @sourceIndex=270`, `2.511577mm / 1.999129deg`.
  - `bareEquip04_upper`: RT-clean, adjacent max `0.846799mm / 1.295573deg`.
- Backend attribution:
  - `bareEquip01_upper`: `mapUpdateSec=16.498s`; final fusion `6.413s / 138`; tracking-reference fusion-aligned `3.408s / 138`; routine cadence `3.211s / 132`; low-overlap `23` supplemental updates.
  - `bareEquip02_lower`: `mapUpdateSec=17.364s`; final fusion `7.077s / 175`; tracking-reference fusion-aligned `4.263s / 175`; routine cadence `2.920s / 120`.
  - `bareEquip03_upper`: `mapUpdateSec=16.379s`; final fusion `6.696s / 189`; tracking-reference fusion-aligned `4.266s / 189`; routine cadence `2.578s / 107`.
  - `bareEquip04_upper`: `mapUpdateSec=16.047s`; final fusion `6.344s / 166`; tracking-reference fusion-aligned `3.809s / 166`; routine cadence `3.195s / 133`.
- Interpretation:
  - The arbiter configuration is now near the runtime target on three controls and below target on the focused/control `bareEquip04_upper` row, but it is still rejected as a default because `bareEquip01_upper` and `bareEquip03_upper` show adjacent RT hits.
  - Backend attribution is consistent across controls: the repeatable cost is not a single routine-cadence bucket but the pair of final-fusion integration plus fusion-aligned tracking-reference integration, with routine cadence adding another `~2.6s..3.2s`.
  - The next candidate should not be another broad arbiter guard or routine guide suppression. The better structural direction is a private TSDF-backend sharing/deferred path for fusion-aligned duplicate work, keeping guide/history effects and keeping `PointImage` / `RangeImage` inside legacy adapter internals only.

### Arbiter RT-Risk Window Check

- Follow-up compared the current backend-attribution arbiter controls against the latest nearby default / arbiter repros for the strict adjacent-hit windows.
- `bareEquip03_upper` remains strict-RT-sensitive even outside this exact backend-attribution run:
  - Current control with arbiter: first adjacent hit `69->70 @sourceIndex=270`, `2.511577mm / 1.999129deg`.
  - Earlier same-code arbiter repro: first adjacent hit `73->74 @sourceIndex=274`, `2.251749mm / 1.541854deg`.
  - Earlier same-code default repro: first adjacent hit `111->112 @sourceIndex=312`, `2.040248mm / 1.707674deg`.
- `bareEquip01_upper` is the stronger rejection signal for current arbiter default promotion:
  - Current control first adjacent hit `6->7 @sourceIndex=207`, `2.403134mm / 3.369195deg`, with adjacent max `8.716428mm / 17.037014deg`.
  - Pose diagnostics show accepted particle-prior and constant-velocity branches around early frames, including a large particle-prior step on frame `7` (`priorSource=5`, `initialStepMm=14.361518`, `refinedStepMm=14.193429`), so the issue is not just a missing-pose gap.
- Conclusion:
  - Do not reopen broad stability chasing from `bareEquip03_upper` alone because nearby default/current repros already show strict RT variability there.
  - Do not promote `enablePrimaryCoarseArbiter=true` as default yet because `bareEquip01_upper` has an early adjacent branch-risk window under the current control run.
  - The next accepted efficiency cut still needs to be structural and behavior-preserving, preferably reducing duplicated TSDF lifecycle cost while leaving the arbiter setting default-off until a sharper lifecycle signal catches `bareEquip01_upper` without giving back the runtime win.

### Accepted-Frame Ordinal Arbiter Diagnostic

- Goal:
  - Check whether the `bareEquip01_upper` arbiter risk is explained by allowing primary-coarse bypass too early in the accepted-frame lifecycle.
  - Added behavior-neutral diagnostics only: `acceptedFrameOrdinalBeforeFrame` in `TrackingFrameSummary` / `TrackingV3PoseDiagnostics.csv`, and arbiter summary counts split by bypasses before `16`, before `32`, and after `32` accepted frames.
  - This does not change bypass decisions, primary coarse, fine alignment, reference selection, map update, ReLOC, thresholds, or V3 core data types.
- Verification before data run:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Diagnostic run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-current-repro.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-arbiter-accepted-ordinal-diagnostic-20260703`.
  - `bareEquip01_upper 201_500`: V3 `131.614s`, legacy `23.830s`, ratio `5.523x`, V3 valid `225/300`; rejected by recovery/runtime collapse and adjacent hit `151->152 @sourceIndex=352`, `3.507429mm / 2.510717deg`.
  - `bareEquip03_upper 201_500`: V3 `37.127s`, legacy `23.606s`, ratio `1.573x`, V3 valid `298/300`; RT-clean, adjacent max `1.759088mm / 1.197226deg`.
  - `bareEquip04_upper 201_500`: V3 `34.397s`, legacy `23.587s`, ratio `1.458x`, V3 valid `299/300`; RT-clean, adjacent max `1.264580mm / 0.832101deg`.
- Arbiter ordinal split:
  - `bareEquip01_upper`: arbiter summary `bypassed=134`, `bypassBefore16Accepted=5`, `bypassBefore32Accepted=6`, `bypassAfter32Accepted=119`; CSV split showed duplicate-attempt rows but the same shape, with most bypasses after `32` accepted frames.
  - `bareEquip03_upper`: `bypassed=142`, `bypassBefore16Accepted=6`, `bypassBefore32Accepted=11`, `bypassAfter32Accepted=123`.
  - `bareEquip04_upper`: `bypassed=177`, `bypassBefore16Accepted=2`, `bypassBefore32Accepted=10`, `bypassAfter32Accepted=164`.
- Conclusion:
  - Keep the ordinal diagnostics for future arbiter analysis.
  - Do not add an early accepted-frame ordinal guard as the next candidate: the risky `bareEquip01_upper` run still had most bypasses after `32` accepted frames, so a simple bootstrap/early-lifecycle cutoff would not explain or fix the collapse.
  - The useful structural direction remains duplicated TSDF lifecycle reduction or a stronger V3-native primary initializer boundary, not another broad arbiter guard.

### Rejected Prepared-Input Sharing Probe

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Hypothesis:
  - Backend attribution showed repeated work between fusion-aligned tracking-reference TSDF integration and final-fusion TSDF integration.
  - Tested an opaque/private `LegacyOctreeTsdfBackend` prepared-input sharing cut that reused the built legacy input for fusion-aligned dual TSDF integration while keeping separate TSDF volumes, separate consistency queues, and no `PointImage` / `RangeImage` exposure in V3 core APIs.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-prepared-input-share-20260703`.
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-current-repro.json`.
  - `bareEquip04_upper 201_500`: V3 `34.333s`, legacy `23.779s`, ratio `1.444x`; V3 valid `299/300`.
  - RT stayed clean: adjacent max `1.767832mm / 1.317970deg`, no adjacent `2mm / 2deg` hit.
  - The final-fusion backend showed `integratePointImageBuildSec=0.000s`, but total map/update timing did not materially improve: `mapUpdateSec=16.412s`, `integrateFinalFusionMapSec=5.546s`, tracking-reference `fusionAlignedIntegrateSec=4.013s / 166`, and `routineCadenceIntegrateSec=3.337s / 133`.
- Controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-prepared-input-share-20260703`.
  - `bareEquip01_upper 201_500`: V3 `45.969s`, legacy `23.818s`, ratio `1.930x`; rejected by adjacent RT hit `156->157 @sourceIndex=357`, `3.185892mm / 4.303848deg`.
  - `bareEquip02_lower 201_500`: V3 `37.431s`, legacy `23.675s`, ratio `1.581x`; adjacent hit `14->15 @sourceIndex=215`, `1.956686mm / 2.025741deg`.
  - `bareEquip03_upper 201_500`: V3 `36.139s`, legacy `23.451s`, ratio `1.541x`; adjacent hit `73->74 @sourceIndex=274`, `2.565314mm / 1.745988deg`.
  - `bareEquip04_upper 201_500`: V3 `34.314s`, legacy `23.349s`, ratio `1.470x`; RT-clean, adjacent max `1.026527mm / 1.225206deg`.
- Cleanup / verification:
  - The prepared-input sharing code path was reverted after controls because it did not provide a durable structural win and worsened / failed control rows.
  - Verified no prepared-input sharing symbols remain in `LegacyOctreeTsdfBackend` or `TrackingFusionSurfaceMap`.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `git diff --check` passed with only known CRLF warnings.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Conclusion:
  - Reject this candidate. Eliminating the final-fusion `PointImage` build alone is not enough; the remaining cost is dominated by separate consistency/fusion/raycast lifecycle effects and run-to-run/control sensitivity.
  - Do not retry shallow prepared-input sharing as the next default path.
  - The next structural direction should be a deeper lifecycle change, such as reducing final-fusion hot-path dependency or replacing duplicate TSDF lifecycle work with a V3-native reference/fusion boundary, while preserving guide/history effects on risk rows.

### Final-Fusion Lifecycle Diagnostic

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Added behavior-neutral final-fusion lifecycle counters to `TrackingFusionReferenceSummary` and `SlamSample` logging:
  - `TRACKING_V3_FINAL_FUSION_LIFECYCLE_SUMMARY attempts=... withDedicatedTrackingReference=... beforeTrackingReferenceReady=... afterTrackingReferenceReady=... withReferenceGuideRefresh=... withFusionAlignedTrackingReferenceUpdate=...`.
  - The counters do not change reference selection, map integration, final-fusion scheduling, thresholds, arbiter decisions, ReLOC, or V3 core data types.
- Verification before data runs:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-final-fusion-lifecycle-diagnostic-20260703`.
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-current-repro.json`.
  - `bareEquip04_upper 201_500`: V3 valid `299/300`, legacy valid `260/300`.
  - V3 runtime summary: `totalSec=33.688`, `referenceSec=9.682`, `coarseSec=2.827`, `fineSec=2.591`, `mapUpdateSec=16.282` in the matching controls rerun.
  - Focused lifecycle: `attempts=166`, `withDedicatedTrackingReference=166`, `beforeTrackingReferenceReady=9`, `afterTrackingReferenceReady=157`, `withReferenceGuideRefresh=125`, `withFusionAlignedTrackingReferenceUpdate=166`.
- `201_500` controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-final-fusion-lifecycle-diagnostic-20260703`.
  - `bareEquip01_upper`: V3 valid `297/300`; first adjacent hit `130->131 @sourceIndex=331`, `2.466331mm / 3.045158deg`; lifecycle `attempts=138`, `beforeReady=7`, `afterReady=131`, `guideRefresh=136`, `fusionAlignedTrackingRef=138`; timing `totalSec=41.287`, `mapUpdateSec=17.403`.
  - `bareEquip02_lower`: V3 valid `299/300`; adjacent-clean, max `0.827252mm / 1.463129deg`; lifecycle `attempts=174`, `beforeReady=13`, `afterReady=161`, `guideRefresh=133`, `fusionAlignedTrackingRef=174`; timing `totalSec=37.049`, `mapUpdateSec=17.772`.
  - `bareEquip03_upper`: V3 valid `299/300`; first adjacent hit `259->260 @sourceIndex=460`, `4.524416mm / 3.042149deg`; lifecycle `attempts=189`, `beforeReady=10`, `afterReady=179`, `guideRefresh=115`, `fusionAlignedTrackingRef=189`; timing `totalSec=35.654`, `mapUpdateSec=16.725`.
  - `bareEquip04_upper`: V3 valid `299/300`; adjacent-clean, max `0.848103mm / 0.820269deg`; lifecycle `attempts=166`, `beforeReady=9`, `afterReady=157`, `guideRefresh=125`, `fusionAlignedTrackingRef=166`; timing `totalSec=33.688`, `mapUpdateSec=16.282`.
- Interpretation:
  - This diagnostic confirms the repeatable final-fusion cost is almost entirely after the dedicated tracking-reference TSDF is ready: `131/138`, `161/174`, `179/189`, and `157/166` final-fusion attempts happen after tracking-reference readiness on the four controls.
  - Every final-fusion attempt also has a fusion-aligned tracking-reference TSDF update in the same accepted-frame lifecycle. This strengthens the structural case that the hot path is doing duplicate TSDF lifecycle work even when the tracking-reference map already owns the next-reference path.
  - Most final-fusion attempts still request guide refresh (`136/138`, `133/174`, `115/189`, `125/166`), explaining why previous broad guide-refresh suppression and async/deferred final-fusion variants changed behavior and were rejected.
  - Keep this diagnostic. The next candidate should not be shallow prepared-input sharing or async final-fusion queueing. A sharper structural boundary would need to preserve final-fusion guide/history semantics while removing or relocating the output-fusion volume update from the tracking hot path after tracking-reference readiness.

### Deferred Final-Fusion Volume Candidate

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate:
  - Added default-off `trackingV3.reference.deferFinalFusionVolumeAfterTrackingReferenceReady`.
  - After the dedicated tracking-reference TSDF is post-bootstrap ready, final-fusion still performs synchronous `ReferenceOnlyProvisional` guide/history refresh when requested, but queues only the output volume integration until mesh/mesh-reference extraction needs it.
  - This keeps `asyncFusionMapIntegration=false`, keeps `useTrackingReferenceMapForFinalMesh=false`, and does not put `PointImage` / `RangeImage` into V3 core. The queued frame copy uses `RetainedSurfaceFrame`; legacy TSDF internals keep any legacy input representation private.
- Contract / build verification:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - Contract coverage now distinguishes synchronous final-fusion guide refresh from deferred full-volume flush and verifies pending volume is flushed before mesh extraction.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-20260703`.
  - `bareEquip04_upper 201_500`: V3 valid `299/300`, legacy valid `264/300`.
  - V3 timing: `runtimeRunSec=36.304`, `meshExtractSec=2.146`, `totalSec=38.489`; legacy `totalSec=23.582`; total ratio `1.632x`.
  - Pipeline timing: `totalSec=36.125`, `mapUpdateSec=12.167`, `referenceSec=9.569`, `coarseSec=6.863`, `fineSec=2.581`, `relocSec=2.894`.
  - Lifecycle: `attempts=166`, `afterTrackingReferenceReady=157`, `withReferenceGuideRefresh=125`, `deferredQueued=156`, `deferredFlushed=156`, `deferredFailed=0`, `deferredPending=0`, `deferredFlushSec=4.613`.
  - RT was clean: adjacent relative max `1.307111mm / 0.897748deg`, no adjacent `2mm / 2deg` hit.
- `201_500` controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-defer-final-volume-20260703`.
  - `bareEquip01_upper`: V3 `51.089s`, legacy `23.866s`, ratio `2.141x`; V3 valid `289/300`; adjacent-clean, max `1.572062mm / 1.503157deg`; lifecycle `deferredQueued=129`, `deferredFlushed=129`, `deferredFlushSec=4.798`.
  - `bareEquip02_lower`: V3 `40.869s`, legacy `23.602s`, ratio `1.732x`; V3 valid `300/300`; adjacent-clean, max `1.003294mm / 1.121904deg`; lifecycle `deferredQueued=160`, `deferredFlushed=160`, `deferredFlushSec=5.178`.
  - `bareEquip03_upper`: V3 `40.033s`, legacy `23.483s`, ratio `1.705x`; V3 valid `298/300`; first adjacent hit `259->260 @sourceIndex=460`, `3.858205mm / 2.966842deg`; lifecycle `deferredQueued=176`, `deferredFlushed=176`, `deferredFlushSec=5.043`.
  - `bareEquip04_upper`: V3 `37.642s`, legacy `23.517s`, ratio `1.600x`; V3 valid `299/300`; adjacent-clean, max `1.725653mm / 1.156207deg`; lifecycle `deferredQueued=156`, `deferredFlushed=156`, `deferredFlushSec=4.723`.
- Interpretation:
  - This is a useful structural hot-path cut: `mapUpdateSec` drops to roughly `11.9s..13.3s` on controls because full final-fusion volume work is removed from the tracking update path after tracking-reference readiness while guide/history refresh remains synchronous.
  - It is not enough to promote as the final default path because harness total still includes the deferred flush during mesh extraction; the saved hot-path work reappears as `~4.6s..5.2s` of `deferredFlushSec`.
  - Quality did not show a new broad regression on the focused row or three controls. The `bareEquip03_upper 259->260` adjacent hit matches an already-known strict-RT-sensitive window from the lifecycle diagnostic, so do not reopen broad stability chasing from this candidate alone.
  - Keep the default-off option and diagnostics as a structural boundary. The next efficiency step needs to reduce or replace total output-volume fusion cost rather than only moving it from `runtimeRunSec` to `meshExtractSec`, or combine this hot-path cut with a separately safe reduction in reference/coarse cost.

### Rejected Arbiter Plus Deferred Final-Fusion Combination

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-defer-final-volume.json`.
  - Enabled only existing `trackingV3.pipeline.enablePrimaryCoarseArbiter=true` plus the new default-off `trackingV3.reference.deferFinalFusionVolumeAfterTrackingReferenceReady=true`.
  - Kept `asyncFusionMapIntegration=false`, `useTrackingReferenceMapForFinalMesh=false`, and `integrateRoutineCadenceTrackingReferenceMap=true`.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-arbiter-defer-final-volume-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 valid `299/300`, legacy valid `266/300`.
  - Timing: V3 `totalSec=37.000`, legacy `23.907`, ratio `1.548x`; pipeline `totalSec=34.395`, `mapUpdateSec=12.956`, `coarseSec=3.217`, `referenceSec=9.987`, `fineSec=2.951`, `relocSec=2.964`.
  - Arbiter summary: `considered=298`, `bypassed=177`, `bypassAccepted=176`, `largeStepRejected=119`, `lowReferenceRejected=2`.
  - Deferred lifecycle: `deferredQueued=156`, `deferredFlushed=156`, `deferredFailed=0`, `deferredPending=0`, `deferredFlushSec=4.908`.
- Rejection:
  - Focused row had a new adjacent RT hit at `296->297 @sourceIndex=497`, `4.034452mm / 5.183206deg`, followed by `297->298` at `3.840927mm / 5.208235deg`.
  - This is a clear focused-row strict RT regression, so controls were not run.
- Conclusion:
  - Do not promote or expand the arbiter+deferred combination as-is.
  - The result confirms that simply stacking the existing primary-coarse arbiter with the final-volume defer boundary reaches the target runtime band but reintroduces the same kind of branch-risk behavior seen in previous arbiter controls.
  - The next candidate should stay away from broad arbiter enablement and instead reduce total TSDF output/fusion cost or reference/coarse work without changing the primary branch selection policy.

### Deferred Final-Fusion Late-Flush Scheduling Check

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Code / contract change:
  - Moved `flushDeferredFinalFusionVolumeIntegrations()` inside `TrackingFusionSurfaceMap::refreshMeshReferenceIfNeeded()` from the function entry to the point immediately before actual mesh extraction.
  - This preserves required flush-before-mesh behavior but avoids flushing pending final-volume work on reference builds that do not request or refresh mesh.
  - Added contract coverage in `TrackingV3ContractTest`:
    - A real mesh refresh still flushes pending deferred final-fusion volume before extracting mesh.
    - A non-mesh `TsdfRaycast` reference build keeps the pending deferred final-fusion volume queued.
    - `extractMesh()` still flushes the pending volume before final mesh extraction.
- Verification:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - `cmake --build dist\build\x64 --config Release --target SlamSample` passed.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-lateflush-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `44.656s`, legacy `24.395s`, ratio `1.831x`; V3 valid `299/300`, legacy valid `267/300`.
  - Pipeline timing: `totalSec=42.135`, `mapUpdateSec=14.580`, `referenceSec=11.015`, `coarseSec=8.116`, `fineSec=2.767`, `relocSec=3.183`.
  - Deferred lifecycle: `attempts=166`, `afterTrackingReferenceReady=157`, `withReferenceGuideRefresh=125`, `deferredQueued=156`, `deferredFlushed=156`, `deferredFailed=0`, `deferredPending=0`, `deferredFlushSec=4.992`.
  - RT stayed clean: adjacent max `1.311701mm / 1.099772deg`, no adjacent `2mm / 2deg` hit.
- Interpretation:
  - Keep this as a narrow scheduling/contract cleanup, but do not treat it as an efficiency candidate.
  - The current focused timing is slower than the prior deferred final-volume focused run (`38.489s / 23.582s = 1.632x`) and the summary still shows `meshRefresh=0`, `meshRefreshSkipped=2`, `refMeshRefreshSec=0.000`.
  - The bottleneck is therefore not early deferred flush from skipped mesh refresh on this focused path. Continue with a larger structural cut around total final-fusion / tracking-reference duplicate TSDF lifecycle, or a safe reference/coarse reduction that does not alter broad branch arbitration.

### Rejected Legacy Prepared Deferred Final-Fusion Split

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate:
  - Tested using `LegacyOctreeTsdfBackend::prepareDeferredFusion()` / `flushDeferredFusion()` for the default-off final-volume defer path.
  - The goal was to combine final-fusion guide/history update and deferred full-volume preparation for legacy TSDF so the hot path would not first pay `ReferenceOnlyProvisional` guide refresh and later pay full input build/consistency/fusion again.
  - The experiment kept legacy `PointImage` private inside `LegacyOctreeTsdfBackend`; no `PointImage` / `RangeImage` was exposed to V3 core, pipeline state, metrics, or optimizer-facing APIs.
- Verification before data run:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-prepared-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `56.828s`, legacy `23.747s`, ratio `2.393x`; V3 valid `299/300`, legacy valid `262/300`.
  - Pipeline timing regressed badly: `totalSec=55.802`, `mapUpdateSec=23.440`, `referenceSec=14.534`, `coarseSec=10.250`, `fineSec=3.387`, `relocSec=1.207`.
  - Deferred lifecycle: `attempts=167`, `afterTrackingReferenceReady=158`, `withReferenceGuideRefresh=126`, `deferredQueued=157`, `deferredFlushed=157`, `deferredFailed=0`, `deferredPending=0`, `deferredFlushSec=1.411`.
  - The flush itself became cheaper, but total cost moved into the hot path: `integrateFinalFusionMapSec=10.156`, `integrateFusionGuideUpdateSec=0.000`, and tracking-reference TSDF time also rose.
  - RT also regressed on the focused row: first adjacent hit `197->198 @sourceIndex=398`, `2.021520mm / 1.590448deg`.
- Cleanup / verification:
  - Reverted the prepared-split implementation after the focused run.
  - Kept the narrower late-flush scheduling/contract cleanup.
  - After targeted revert, `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe` all passed.
- Conclusion:
  - Reject this candidate. It reduces final deferred flush time but moves too much point-image build / consistency / guide-state work back into the tracking hot path and introduces a focused-row adjacent RT hit.
  - Do not retry legacy prepared deferred final-fusion as-is. The next structural cut needs to reduce total duplicate TSDF lifecycle cost without changing guide/history update timing or broad branch selection behavior.

### Rejected Deferred Final-Fusion Plus Predicted Search-Center Combination

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume-predicted-search.json`.
  - Started from the default-off deferred final-volume config.
  - Enabled only `trackingV3.fineAligner.legacyParticleReferenceUsePredictedPoseSearchCenter=true`.
  - Kept `trackingV3.pipeline.enablePrimaryCoarseArbiter=false`, `trackingV3.pipeline.deferPrimaryCoarseAlignment=false`, `asyncFusionMapIntegration=false`, `useTrackingReferenceMapForFinalMesh=false`, and `integrateRoutineCadenceTrackingReferenceMap=true`.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-predicted-search-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `45.972s`, legacy `23.928s`, ratio `1.921x`; V3 valid `299/300`, legacy valid `265/300`.
  - Pipeline timing: `totalSec=43.261`, `mapUpdateSec=14.448`, `referenceSec=11.264`, `coarseSec=8.584`, `fineSec=3.070`, `relocSec=3.294`.
  - Coarse summary: `coarseCalls=304`, `primaryAttempts=300`, `predictedPoseSearchCenterCount=301`, `primarySuccess=299`.
  - Deferred lifecycle: `attempts=166`, `afterTrackingReferenceReady=157`, `withReferenceGuideRefresh=125`, `deferredQueued=156`, `deferredFlushed=156`, `deferredFailed=0`, `deferredPending=0`, `deferredFlushSec=5.295`.
  - RT stayed clean: adjacent max `1.373850mm / 0.867838deg`, no adjacent `2mm / 2deg` hit.
- Conclusion:
  - Reject this combination and do not expand to controls. It is RT-clean on the focused row, but misses the efficiency target and is slower than the earlier deferred final-volume baseline (`38.489s / 23.582s = 1.632x`).
  - Predicted search-center still fires on nearly every primary coarse attempt, but it does not reduce the current primary-coarse, reference, or map/fusion floor enough when arbiter is disabled.
  - Continue with a larger structural cut around total TSDF output/reference lifecycle or a safer primary-initializer replacement; do not retry predicted-search-center-only or broad arbiter stacking as-is.

### Rejected Deferred Final-Fusion Tracking-Reference Final Mesh Candidate

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate:
  - Added default-off `trackingV3.reference.useTrackingReferenceMapForDeferredFinalMesh`.
  - This is narrower than the already-rejected `useTrackingReferenceMapForFinalMesh=true`: tracking still uses the normal final-fusion guide/history path, final-fusion volume work is deferred after tracking-reference readiness, and only the final `extractMesh()` output is taken from the dedicated tracking-reference TSDF instead of flushing queued final-volume integrations.
  - The option does not change primary/coarse arbitration, thresholds, reference selection during tracking, ReLOC internals, or V3 core data types.
- Contract / build verification:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - Contract coverage verifies that, when this option is enabled with final-volume defer, pending final-volume work is not flushed during final mesh extraction, the pending count is cleared as discarded-for-tracking-reference-mesh, and mesh extraction comes from the dedicated tracking-reference map.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume-tracking-ref-finalmesh.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-tracking-ref-finalmesh-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `44.377s`, legacy `24.198s`, ratio `1.834x`; V3 valid `299/300`, legacy valid `261/300`.
  - Pipeline timing: `totalSec=43.970`, `mapUpdateSec=16.933`, `referenceSec=12.585`, `coarseSec=8.595`, `fineSec=2.824`, `relocSec=0.329`.
  - Final-fusion lifecycle: `deferredQueued=156`, `deferredFlushed=0`, `deferredFailed=0`, `deferredPending=0`, `deferredDiscardedForTrackingReferenceMesh=156`, `deferredFlushSec=0.000`.
  - Mesh extraction dropped to `meshExtractSec=0.168`, but the feed path stayed high: `runtimeRunSec=44.159`, `integrateTrackingReferenceMapSec=9.953`, `refTsdfRaycastSec=12.625`, `coarseSec=8.595`.
  - RT stayed focused-row clean: adjacent max `1.035439mm / 0.943660deg`, no adjacent `2mm / 2deg` hit.
- Same-binary A/B against plain deferred final-volume:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-samebinary-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `41.030s`, legacy `23.902s`, ratio `1.717x`; V3 valid `299/300`, legacy valid `269/300`.
  - Pipeline timing: `totalSec=38.399`, `mapUpdateSec=12.909`, `referenceSec=10.167`, `coarseSec=7.558`, `fineSec=2.601`, `relocSec=2.932`.
  - Deferred lifecycle: `deferredQueued=157`, `deferredFlushed=157`, `deferredPending=0`, `deferredDiscardedForTrackingReferenceMesh=0`, `deferredFlushSec=4.934`.
  - RT stayed clean: adjacent max `1.300220mm / 1.162011deg`, no adjacent `2mm / 2deg` hit.
- Conclusion:
  - Reject this as an efficiency candidate and do not expand to controls. It proves the deferred final-volume flush can be removed from final mesh extraction, but the current run remains far above `1.5x` and is slower than both the earlier deferred final-volume baseline and the same-binary plain deferred A/B.
  - Keep it as a default-off diagnostic/output boundary only if future work needs to compare final output from the tracking-reference TSDF; do not promote it as the runtime path.
  - The remaining floor is now clearly not the final deferred flush alone. The next structural cut must reduce the tracking-reference TSDF integration/raycast path, routine primary coarse cost, or duplicate guide/history work without broad arbiter stacking or threshold tuning.

### Rejected Deferred Final-Fusion Plus Skip Non-Preferred Ordered ICP Combination

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume-skip-nonpreferred-ordered-icp.json`.
  - Started from the default-off deferred final-volume config.
  - Enabled only `trackingV3.fineAligner.evaluateNonPreferredOrderedReferenceIcp=false`.
  - Kept `trackingV3.pipeline.enablePrimaryCoarseArbiter=false`, `trackingV3.pipeline.deferPrimaryCoarseAlignment=false`, `asyncFusionMapIntegration=false`, `useTrackingReferenceMapForFinalMesh=false`, and `integrateRoutineCadenceTrackingReferenceMap=true`.
- Focused run:
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-skip-nonpreferred-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `43.520s`, legacy `23.730s`, ratio `1.834x`; V3 valid `299/300`, legacy valid `262/300`.
  - Pipeline timing: `totalSec=40.918`, `mapUpdateSec=14.207`, `referenceSec=10.805`, `coarseSec=7.776`, `fineSec=2.690`, `relocSec=3.114`.
  - Fine summary: `alignOrderedReferenceIcpSkippedNonPreferred=2`, `alignOrderedReferenceIcpSec=2.064`, `alignLegacyIcpSec=0.507`.
  - Deferred lifecycle: `deferredQueued=156`, `deferredFlushed=156`, `deferredPending=0`, `deferredDiscardedForTrackingReferenceMesh=0`, `deferredFlushSec=5.077`.
  - RT stayed focused-row clean: adjacent max `1.675777mm / 1.160776deg`, no adjacent `2mm / 2deg` hit.
- Conclusion:
  - Reject this combination and do not expand to controls. It is RT-clean, but only skips two non-preferred ordered-ICP evaluations and is slower than the same-binary plain deferred A/B (`41.030s / 23.902s = 1.717x`).
  - The remaining cost is still dominated by `mapUpdateSec`, `referenceSec`, and routine primary coarse. Do not continue combining small fine-path diagnostic switches with deferred final-volume unless a future profile shows a much larger skipped count.

### Rejected Native Moving PointImage Reference For Coarse Particle

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate:
  - In `LegacyRaycastParticleCoarseAligner`, tested avoiding a deep copy of the current-frame native legacy `PointImage` when the source `SurfaceFrame` already carried one.
  - The particle coarse path used the native current frame as a read-only `PointImage` reference, while keeping the fallback tensor-to-`PointImage` build for non-native frames.
  - This stayed inside the legacy coarse adapter; no `PointImage` / `RangeImage` was introduced into V3 core, pipeline state, metrics, or optimizer-facing APIs.
- Verification before data runs:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-native-moving-ref-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `38.600s`, legacy `23.713s`, ratio `1.628x`; V3 valid `299/300`, legacy valid `272/300`.
  - Pipeline timing: `totalSec=36.225`, `mapUpdateSec=12.252`, `referenceSec=9.516`, `coarseSec=6.885`, `fineSec=2.574`, `relocSec=2.858`.
  - Coarse summary: `attempts=304`, `buildPointImageSec=2.122`, `particleTrackSec=4.105`.
  - RT stayed focused-row clean: adjacent max `1.668020mm / 1.056149deg`, no adjacent `2mm / 2deg` hit.
- `201_500` controls:
  - Output root: `dist\tracking-v3-efficiency-1p5-201-500-controls-native-moving-ref-20260704`.
  - `bareEquip01_upper`: V3 `47.949s`, legacy `23.933s`, ratio `2.003x`; V3 valid `294/300`; rejected by adjacent hit `10->11 @sourceIndex=211`, `4.517136mm / 3.099365deg`, with large direct offset (`mean=6.308533mm / 4.030614deg`).
  - `bareEquip02_lower`: V3 `43.971s`, legacy `23.721s`, ratio `1.854x`; V3 valid `298/300`; rejected by adjacent hit `23->24 @sourceIndex=224`, `5.327108mm / 3.746690deg`, with large direct offset (`mean=5.100145mm / 3.205563deg`).
  - `bareEquip03_upper`: V3 `40.447s`, legacy `23.533s`, ratio `1.719x`; V3 valid `299/300`; adjacent hit `260->261 @sourceIndex=461`, `2.244099mm / 1.395280deg`.
  - `bareEquip04_upper`: V3 `38.718s`, legacy `23.550s`, ratio `1.644x`; V3 valid `299/300`; RT-clean, adjacent max `1.236246mm / 1.678736deg`.
- Cleanup / verification:
  - Reverted only the native-moving-reference code path after controls.
  - `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe` passed after the targeted revert.
- Conclusion:
  - Reject this candidate. The focused row improved and stayed RT-clean, but controls showed clear branch/pose regressions on `bareEquip01_upper` and `bareEquip02_lower`, plus a strict adjacent hit on `bareEquip03_upper`.
  - The difference indicates the current-frame `PointImage` copy is not a harmless implementation detail for the legacy particle coarse path; it likely preserves snapshot/value semantics expected by the old evaluator or surrounding lifecycle.
  - Do not retry a shallow native-current-frame reference shortcut. Future coarse work should target behavior-equivalent evaluator internals or a V3-native initializer boundary rather than aliasing legacy input object lifetime/ownership.

### Rejected Particle Moving-Sample Two-Pass Selection

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate:
  - In `ParticleTrack::data_prepare`, tested replacing the temporary `vaildIdRecord` vector with a two-pass valid-count / same-ordinal sampling loop.
  - The intended behavior was equivalent: preserve the same `numId * sampleRata` valid-point sampling sequence while avoiding a large temporary integer vector.
  - This stayed inside the legacy particle evaluator; no V3 core type, threshold, candidate set, or branch-selection behavior changed.
- Verification before data run:
  - `git diff --check` passed with only known CRLF warnings in existing dirty files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-twopass-sampling-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `40.775s`, legacy `24.016s`, ratio `1.698x`; V3 valid `299/300`, legacy valid `264/300`.
  - Pipeline timing: `totalSec=38.256`, `mapUpdateSec=12.373`, `referenceSec=9.842`, `coarseSec=7.679`, `fineSec=2.801`, `relocSec=3.306`.
  - Coarse summary: `attempts=304`, `buildPointImageSec=2.108`, `particleTrackSec=4.880`, `particleDataPrepareSec=0.405`.
  - RT did not show an adjacent threshold hit: adjacent max `1.985068mm / 1.432440deg`; the top relative hit was non-adjacent `287->290 @sourceIndex=490`, gap `3`.
- Cleanup / verification:
  - Reverted only the two-pass moving-sample selection change after focused evidence.
  - `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`, and `dist\bin\Release\TrackingV3ContractTest.exe` passed after the targeted revert.
- Conclusion:
  - Reject this candidate. It preserved focused-row adjacent RT, but it did not reduce total runtime and made `particleDataPrepareSec` worse (`0.405s` vs the same-binary plain deferred baseline around `0.319s`).
  - The large coarse cost is in per-particle correspondence/search loops, not in the temporary valid-id vector. Do not retry this micro-optimization as an efficiency path.

### Rejected Particle Inline Projection Repeat

- Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.
- Candidate:
  - Retested a narrow inline replacement for `CameraInParam::point_to_image` inside the legacy particle evaluator hot loop.
  - The intent was purely mechanical call overhead removal; particle counts, thresholds, candidate ordering, V3 core data types, and branch-selection policy were not intentionally changed.
- Focused run:
  - Config: `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root: `dist\tracking-v3-efficiency-1p5-defer-final-volume-inline-project-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `41.476s`, legacy `23.535s`, ratio `1.762x`; V3 valid `299/300`.
  - Pipeline timing: `totalSec=38.925`, `mapUpdateSec=12.517`, `referenceSec=9.754`, `coarseSec=6.985`, `fineSec=2.650`, `relocSec=3.061`.
  - Coarse summary: `particleTrackSec=4.116`, `buildPointImageSec=2.165`.
  - RT stayed focused-row clean: adjacent max `1.182679mm / 1.039928deg`, no adjacent `2mm / 2deg` hit.
- Cleanup:
  - Reverted the inline projection implementation after focused evidence.
  - This note records the evidence only; a full build/test should be rerun before claiming the post-revert state is verified.
- Conclusion:
  - Reject this candidate. It was slower than the same-binary plain deferred baseline and does not move the runtime toward `1.5x`.
  - Do not continue particle hot-loop micro-optimization as the next efficiency path. The next work should be design/evidence-first structural removal of duplicated TSDF/reference/coarse lifecycle work, with an explicit invariant and expected timing bucket before editing.

### 2026-07-04 Structural Reset After Trial/Revert Loop

Scope stayed repo-local: `SlamSample` only, no downstream validation and no commit.

- Re-read `AGENTS.md`, the active efficiency plan, and the
  `slam-refactor-rt-arbitration-analysis` workflow before continuing.
- Current working posture is now deliberately design/evidence-first:
  do not keep running small candidate switches just because they are easy to
  revert.
- Current safe/default config remains:
  `deferPrimaryCoarseAlignment=false`,
  `enablePrimaryCoarseArbiter=false`,
  `asyncFusionMapIntegration=false`,
  `useTrackingReferenceMapForFinalMesh=false`,
  `integrateRoutineCadenceTrackingReferenceMap=true`.
- Offline review of the accepted/rejected evidence confirms two separate
  runtime shapes:
  - `deferFinalFusionVolumeAfterTrackingReferenceReady=true` is the most
    behavior-stable structural hot-path cut so far, but total runtime still
    includes about `4.6s..5.2s` of deferred flush and controls remain around
    `1.60x..2.14x`.
  - `enablePrimaryCoarseArbiter=true` reaches the target shape on focused and
    some control rows (`~1.44x..1.55x`), but remains rejected as a default
    because `bareEquip01_upper` and `bareEquip03_upper` show adjacent RT
    branch-risk windows.
- Existing CSV/log evidence does not support another simple arbiter guard:
  - In the backend-attribution arbiter controls, `bareEquip01_upper` has
    frames `2..6` accepted after arbiter bypass, then the first clear break is
    around `frameId=7/sourceIndex=207` in a `priorHypothesis` / recovery path
    with a large accepted step, followed by recovery churn.
  - `bareEquip03_upper` around `frameId=69..74/sourceIndex=269..274` is mostly
    primary-coarse / legacy-ICP / `priorHypothesis` interaction, not a single
    same-frame bypass failure.
  - Therefore do not add cooldown, accepted-frame ordinal, consecutive-bypass,
    or broad accepted-probe guards unless a new lifecycle model explains both
    windows without giving back the coarse savings.
- Existing evidence also rejects the recent micro paths:
  - Native moving `PointImage` reference for legacy coarse particle regressed
    controls, so the current-frame copy is not a harmless ownership detail.
  - Two-pass moving-sample selection and inline projection did not improve the
    total and should not be repeated.
  - Prepared-input sharing, guide-reference reuse, and guide-refresh
    suppression cut real sub-buckets but disturbed guide/history or branch
    behavior on controls.

Current structural direction:

- Treat the next accepted cut as a lifecycle/API boundary, not a threshold or
  micro-optimization.
- The best remaining target is behavior-equivalent reduction of duplicate TSDF
  lifecycle work between fusion-aligned tracking-reference integration,
  final-fusion integration, and raycast/reference maintenance.
- Required invariant for the next code edit:
  final-fusion guide/history effects and tracking-reference continuity must
  remain equivalent; `PointImage` / `RangeImage` may stay private inside legacy
  adapters only, never in V3 core, pipeline state, metrics, or optimizer-facing
  APIs.
- Expected saving before a new focused run should be named explicitly against
  existing buckets, for example reducing duplicated tracking-reference/final
  TSDF work rather than hoping a small particle or logging change moves the
  total.

Verification after this reset note:

- `git diff --check` passed with only existing CRLF warnings in dirty files.
- `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.

### Default-Off Primary Arbiter Prior-Hypothesis Boundary

Scope stayed repo-local: `SlamSample` only, no downstream validation and no
commit.

- Structural invariant:
  - When `enablePrimaryCoarseArbiter=true` accepts a primary TSDF ordered
    reference path by bypassing routine primary coarse, that primary attempt is
    already explicitly scoped to the CV small-step / reference-coverage arbiter
    decision.
  - The same accepted primary attempt should not immediately be rewritten by
    the later alternate `priorHypothesis` competition, because that reopens the
    particle / prior branch interaction the arbiter was trying to avoid.
- Implementation:
  - `BasicTrackingPipeline` now suppresses the alternate prior-hypothesis
    branch only for an accepted primary attempt whose primary coarse arbiter
    actually bypassed coarse.
  - Added runtime counter
    `primaryCoarseArbiterPriorHypothesisSuppressedCount`, emitted in
    `TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY`.
  - Default config remains unchanged: `enablePrimaryCoarseArbiter=false`, so
    this is a default-off lifecycle boundary and not a promoted runtime path.
- Contract:
  - Added a focused pipeline contract where CV small-step + ordered TSDF
    reference triggers an arbiter bypass, while a particle prior would otherwise
    win the alternate fit competition.
  - The contract asserts the selected frame stays on the CV arbiter primary
    attempt (`finalAttemptKind=0`), no coarse call is made, and
    `primaryCoarseArbiterPriorHypothesisSuppressedCount==1`.
- Verification:
  - `git diff --check` passed with only known CRLF warnings in existing dirty
    files.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
    passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused run:
  - Config:
    `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.arbiter-defer-final-volume.json`.
  - Output root:
    `dist\tracking-v3-efficiency-1p5-arbiter-defer-final-volume-prior-lock-focused-20260704`.
  - `bareEquip04_upper 201_500`: V3 `42.873s`, legacy `23.731s`, ratio
    `1.807x`; V3 valid `299/300`, legacy valid `264/300`.
  - Runtime shape: `coarseSec=3.723`, `primaryAttempts=121`,
    `bypassed=179`, `priorHypothesisSuppressed=177`, but
    `referenceSec=11.767`, `mapUpdateSec=16.204`, and
    `integrateTrackingReferenceMapSec=9.499` dominated.
  - RT had a strict adjacent rotation hit at `296->297 @sourceIndex=497`,
    `1.828609mm / 2.256864deg`.
- Conclusion:
  - Keep the boundary and contract as a precise default-off lifecycle cleanup.
    It closes a real arbiter ownership leak without adding thresholds or
    moving `PointImage` / `RangeImage` into V3 core.
  - Reject it as an efficiency candidate and do not expand to controls: the
    focused row misses the `1.5x` target and has a strict adjacent hit.
  - The remaining target is still the TSDF/reference lifecycle floor rather
    than another arbiter guard.

### Rejected Legacy Prepared Deferred Final-Fusion Flush Candidate

Scope stayed repo-local: `SlamSample` only, no downstream validation and no
commit.

- Structural hypothesis:
  - Reuse `LegacyOctreeTsdfBackend::prepareDeferredFusion()` for synchronous
    deferred final-fusion volume mode, so final-fusion guide/history refresh
    and legacy input preparation happen once, and `extractMesh()` only flushes
    the prepared volume fusion.
  - This kept `PointImage` private inside the legacy TSDF backend and did not
    introduce it into V3 core.
- Verification before data run passed:
  - `git diff --check` reported only existing CRLF warnings.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
    passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused result:
  - Config:
    `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root:
    `dist\tracking-v3-efficiency-1p5-current-defer-final-volume-prepared`.
  - `bareEquip04_upper 201_500`: V3 `52.800s`, legacy `24.374s`, ratio
    `2.166x`; V3 valid `299/300`, legacy valid `268/300`.
  - RT was clean: adjacent relative max `1.618323mm / 0.979557deg`, no
    `2mm / 2deg` hit.
  - Runtime regressed: `mapUpdateSec=22.684`, `integrateFusionMapSec=20.621`,
    `integrateTrackingReferenceMapSec=10.655`,
    `integrateFinalFusionMapSec=9.965`.
  - Legacy final TSDF summary confirmed the candidate path was active:
    `deferredPrepared=156`, `deferredFlushed=156`, but the preparation moved
    into the hot map-update path instead of reducing the focused runtime.
- Conclusion:
  - Reject this candidate and do not expand to controls.
  - The backend-level prepared-deferred interface is semantically clean, but
    using it synchronously for the current deferred final-volume mode undoes the
    hot-path benefit that made deferred final-volume useful.
  - The useful invariant is narrower: avoid duplicate guide/history work only
    when it does not move final-fusion input preparation back onto the tracking
    hot path.

### Offline Arbiter Failure-Window Recheck

Scope stayed repo-local and used existing generated `SlamSample` CSV/log
artifacts only; no new data run was started.

- Reviewed the rejected arbiter controls from
  `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-after-ordered-sampling`.
- Focused windows:
  - `bareEquip01_upper`: early `frameId 1..15` and the later `120..160`
    break window.
  - `bareEquip03_upper`: `frameId 60..78` and `252..264`.
  - `bareEquip04_upper`: tail `292..300` as a clean-ish contrast window.
- Observation:
  - The bad windows are not explained by a single same-frame arbiter-bypass
    condition. They mix particle-prior-selected frames, legacy-projective
    zero-correlation candidate rows, legacy ICP rows, ordered-reference ICP
    rows, and large initial-step rows that still became accepted.
  - `bareEquip01_upper` around `130..156` and `bareEquip03_upper` around
    `69..74` both show branch interaction, but not the same local predicate
    that could be promoted to a non-tuned guard without giving back the coarse
    saving.
- Conclusion:
  - Do not add another arbiter cooldown, accepted-frame ordinal guard,
    consecutive-bypass guard, or broad probe from this evidence.
  - The next code candidate still needs either a genuinely different
    V3-native initializer boundary or a non-arbiter map/reference lifecycle
    change with a stronger invariant than these mixed failure windows provide.

### Rejected Reusable Guide-Only Deferred Final-Fusion Input

Scope stayed repo-local: `SlamSample` only, no downstream validation and no
commit.

- Structural hypothesis:
  - In deferred final-volume mode, final fusion first performs a synchronous
    `ReferenceOnlyProvisional` guide/history refresh, which already builds the
    current-frame private legacy `PointImage`.
  - Tested reusing that private guide-only input for the later deferred
    final-volume flush, while leaving consistency filtering and real TSDF
    fusion at flush time.
  - `PointImage` stayed private inside `LegacyOctreeTsdfBackend`; no V3 core,
    pipeline state, metrics, or optimizer-facing API exposed it.
- Verification before data run passed:
  - `git diff --check` reported only existing CRLF warnings.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
    passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused result:
  - Config:
    `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root:
    `dist\tracking-v3-efficiency-1p5-defer-final-volume-reusable-guide-input-focused`.
  - `bareEquip04_upper 201_500`: V3 `43.352s`, legacy `23.673s`, ratio
    `1.832x`; V3 valid `299/300`, legacy valid `265/300`.
  - RT was clean: adjacent relative max `0.898934mm / 0.932694deg`, no
    `2mm / 2deg` hit.
  - The reuse path was active: final TSDF `deferredInputReuse=119`,
    `deferredInputReuseMiss=0`, `deferredPrepared=119`,
    `deferredFlushed=119`.
  - Runtime still missed the efficiency target: `mapUpdateSec=14.263`,
    `referenceSec=10.657`, `coarseSec=8.022`,
    `deferredFlushSec=4.620`.
- Cleanup / verification:
  - Reverted only the reusable guide-only input path, its stats/log fields, and
    its focused real-backend contract.
  - Kept the existing deferred final-volume and prepared-flush boundaries.
  - `git diff --check`, `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`,
    and `dist\bin\Release\TrackingV3ContractTest.exe` passed after cleanup.
- Conclusion:
  - Reject this candidate and do not expand to controls.
  - It confirms duplicate final-fusion `PointImage` build can be removed, but
    the saving is too small and the lifecycle floor remains in deferred flush,
    tracking-reference TSDF integration, raycast reference, and routine primary
    coarse.
  - Do not retry guide-only input reuse as the next path unless a future
    lifecycle change removes the remaining flush/reference floor first.

### Post-Reuse Candidate Structural Read

Scope stayed repo-local and used existing source/log evidence only; no new data
run was started.

- Current focused deferred final-volume shape after the rejected reuse test:
  - Same-binary plain deferred A/B remains the useful baseline:
    `38.399s / 23.902s = 1.606x` process/harness-adjacent shape, with
    `referenceSec=10.167`, `coarseSec=7.558`, `mapUpdateSec=12.909`.
  - The rejected reuse candidate was slower at `43.352s / 23.673s = 1.832x`,
    despite removing duplicate final-fusion point-image build on `119` queued
    items.
- Code-path read:
  - `referenceSec` is almost entirely TSDF raycast reference from the dedicated
    tracking-reference TSDF (`refTsdfRaycastSec ~= 10s`, `raycastRefRequests=286`).
  - Final-fusion TSDF raycast is tiny by comparison (`raycastRefRequests=15`),
    so final-fusion guide/input reuse cannot remove the dominant reference
    floor.
  - Routine primary coarse remains a normal-path initializer dependency
    (`primaryAttempts=300/304`) and is entangled with pose initializer,
    ordered ICP, prior-hypothesis arbitration, validation, and state commit.
- Constraints reinforced by prior evidence:
  - Do not suppress routine tracking-reference TSDF updates; controls already
    showed reference continuity and RT regressions.
  - Do not revive same-frame raycast geometry cache, guide refresh suppression,
    final-mesh ownership swap, prepared-input sharing, or broad arbiter guards.
  - Do not keep stacking primary-coarse arbiter cooldowns/probes/ordinal guards;
    rejected control windows mix bypass, primary coarse, prior-hypothesis, and
    legacy ICP states rather than a single local predicate.
- Next viable structural options:
  - A genuine V3-native primary initializer / reference boundary that can
    preserve most arbiter savings without post-hoc guard stacking.
  - A deeper TSDF reference/fusion data-structure boundary that reduces the
    cost of tracking-reference raycast/integration while keeping guide/history
    continuity, rather than skipping updates or caching stale raycasts.

### Current Deferred Final-Volume Focused Rerun

Scope stayed repo-local: `SlamSample` only, no downstream validation and no
commit.

- Reran the current binary/config after reverting the rejected reusable
  guide-only input candidate.
- Command:
  `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-efficiency-1p5-current --v3-config dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json --legacy-config SlamSample\algPara.json --datasets bareEquip04_upper --ranges 201_500 --timeout-sec 600 --finish-timeout-ms 600000 --prune-extra-ply`.
- Focused result:
  - Output root:
    `dist\tracking-v3-efficiency-1p5-current\bareEquip04_upper\201_500`.
  - V3 `43.768s`, legacy `23.810s`, ratio `1.839x`.
  - V3 valid `299/300`, legacy valid `266/300`, common valid `266`.
  - Pipeline timing: `totalSec=41.218`, `referenceSec=11.060`,
    `coarseSec=7.969`, `mapUpdateSec=13.892`, `fineSec=2.719`,
    `relocSec=3.128`.
  - Tracking-reference TSDF summary: `raycastRefRequests=286`,
    `integratePointImageBuildSec=1.958`, `integrateFusionSec=1.777`,
    `integrateGuideUpdateSec=3.504`, `raycastTemplateBuildSec=1.832`,
    `raycastCallSec=1.719`, `raycastSnapshotSec=0.835`,
    `raycastReferenceMapSec=1.306`.
  - Final-fusion deferred volume summary: `deferredQueued=156`,
    `deferredFlushed=156`, `deferredFlushSec=4.976`.
  - Coarse timing: `attempts=304`, `primaryAttempts=300`,
    `primarySec=7.931`, `buildPointImageSec=2.444`,
    `particleTrackSec=4.703`.
- RT interpretation:
  - There is one strict adjacent hit at `292->293 @sourceIndex=493`,
    `10.683825mm / 6.859902deg`.
  - The same pair has legacy step `10.701212mm` and V3 step `0.548081mm`, so
    treat this as the current strict-RT variability / legacy local jump shape,
    not as a new efficiency regression from a code candidate.
- Conclusion:
  - Current focused runtime is slower than the prior best deferred final-volume
    focused evidence (`38.489s / 23.582s = 1.632x`) and the same-binary plain
    deferred A/B (`41.030s / 23.902s = 1.717x`).
  - Do not chase the `292->293` RT row as an efficiency task.
  - Do not start another small toggle experiment from this result. The next
    change needs a named structural invariant and an expected saving against
    either the tracking-reference TSDF lifecycle or the normal primary coarse
    initializer floor.

### Rejected Private Raycast-Reference Guide Reuse

Scope stayed repo-local: `SlamSample` only, no downstream validation and no
commit.

- Structural hypothesis:
  - `LegacyOctreeTsdfBackend::buildReference()` already produces a private
    legacy `PointImage` for the TSDF raycast native reference, then exposes an
    ordered `SurfaceFrame` wrapper for V3 ordered-reference ICP.
  - `updateRaycastGuideFromAcceptedReference()` later receives that ordered
    reference and rebuilds a private legacy `PointImage` from the wrapper.
  - Tested a backend-private reuse path that detects when the ordered reference
    is the same backend-owned raycast frame and reuses the existing private
    native `PointImage` instead of rebuilding it. This did not expose
    `PointImage` / `RangeImage` to V3 core, pipeline state, metrics, or
    optimizer-facing APIs.
- Verification before data run passed:
  - `git diff --check` reported only existing CRLF warnings.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
    passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused result:
  - Config:
    `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.defer-final-volume.json`.
  - Output root:
    `dist\tracking-v3-efficiency-1p5-guide-reference-reuse-focused`.
  - `bareEquip04_upper 201_500`: V3 `44.857s`, legacy `23.650s`, ratio
    `1.897x`; V3 valid `299/300`, legacy valid `271/300`.
  - The private reuse did fire: tracking-reference TSDF
    `integrateGuideReferenceBuildReuse=283`, reducing
    `integrateGuideReferenceBuildSec` to `0.174s`.
  - Runtime did not improve because other buckets rose:
    `referenceSec=11.844`, `coarseSec=8.281`, `mapUpdateSec=13.570`,
    `deferredFlushSec=5.356`, `totalSec=42.143`.
  - RT had a strict adjacent hit at `296->297 @sourceIndex=497`,
    `2.525012mm / 1.450686deg`.
- Cleanup:
  - Reverted the private reuse code, its temporary stats/log fields, and the
    contract assertions.
  - Confirmed no `integrateGuideReferenceBuildReuse`,
    `raycastReferenceNativeFramePose`, or `raycastReferenceNativeFrameId`
    symbols remain in the touched source/test/logging files.
- Conclusion:
  - Reject this candidate and do not expand to controls.
  - It proves the duplicate guide-reference rebuild is real, but the local
    saving is not enough and may perturb guide/reference behavior despite
    staying backend-private.
  - Do not retry this path as another ownership/cache shortcut. The remaining
    path still needs a larger lifecycle boundary, not point-object reuse inside
    the existing raycast-guide loop.

### Runtime Floor After Private Guide-Reuse Rejection

Scope stayed repo-local and used existing focused logs only; no new data run
was started.

- Compared current deferred final-volume baseline against the rejected private
  guide-reference reuse focused run:
  - Current: V3 `43.768s`, `runtimeRunSec=41.405`,
    `referenceSec=11.060`, `coarseSec=7.969`, `mapUpdateSec=13.892`,
    `meshExtractSec=2.315`.
  - Rejected guide reuse: V3 `44.857s`, `runtimeRunSec=42.335`,
    `referenceSec=11.844`, `coarseSec=8.281`, `mapUpdateSec=13.570`,
    `meshExtractSec=2.482`.
- The rejected reuse did exactly what it was supposed to do locally:
  `integrateGuideReferenceBuildSec` fell from `2.470s` to `0.174s`.
- The total still regressed because the surrounding lifecycle floor dominated:
  - `raycastTemplateBuildSec` increased from `1.832s` to `2.380s`.
  - `raycastCallSec` increased from `1.719s` to `1.793s`.
  - `coarse primarySec` increased from `7.931s` to `8.239s`.
  - `deferredFlushSec` increased from `4.976s` to `5.356s`.
  - `meshExtractSec` increased from `2.315s` to `2.482s`.
- Interpretation:
  - The TSDF reference floor is not mainly one redundant `PointImage` rebuild.
    It is the whole lifecycle: tracking-reference TSDF integration, raycast
    template construction, guided raycast, reference-map quality build, and
    downstream coarse/final-flush coupling.
  - A local backend cache/reuse optimization can show a clean sub-counter win
    while still failing the user-visible runtime gate.
  - This reinforces the user's concern: another small reversible candidate is
    not the right next move.
- Next structural requirement:
  - Do not start another cache, ownership, or object-reuse shortcut in
    `LegacyOctreeTsdfBackend`.
  - The next code change should only happen if it removes a full lifecycle
    stage or introduces a V3-native replacement boundary with a clear
    equivalence argument.
  - Candidate design should explicitly predict a `3s+` focused-row saving
    before implementation; otherwise record the design gap instead of coding.

### Rejected Primary Initializer Override Boundary

Scope stayed repo-local: `SlamSample` only, no downstream validation and no
commit.

- Structural hypothesis:
  - Move primary-coarse arbiter bypass semantics into the V3 initializer
    boundary instead of leaving it as an implicit "no coarse result" path in
    `BasicTrackingPipeline`.
  - Tested adding a `PoseInitializerInput` flag so
    `HighestConfidencePoseInitializer` would prefer the best
    primary-coarse-replacement prior (`ConstantVelocity`,
    `SurfaceCorrespondence`, or `SurfaceCentroid`) when the primary coarse
    arbiter bypassed routine legacy particle coarse.
  - This kept `PointImage` / `RangeImage` out of V3 core and did not add a
    threshold-tuning guard.
- Verification before focused data run passed:
  - `git diff --check` passed.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
    passed.
  - `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Focused result:
  - Config:
    `dist\tracking-v3-efficiency-1p5-configs\algPara.v3.primary-coarse-arbiter-after-ordered-sampling.json`.
  - Output root:
    `dist\tracking-v3-efficiency-1p5-initializer-arbiter-focused`.
  - `bareEquip04_upper 201_500`: V3 `38.934s`, legacy `23.992s`, ratio
    `1.623x`; V3 valid `299/300`, legacy valid `266/300`.
  - Runtime shape: `coarseCalls=122`, `coarseSec=3.169`,
    `referenceSec=11.085`, `fineSec=3.010`, `mapUpdateSec=18.303`.
  - Arbiter counters were unchanged in shape: `considered=298`,
    `bypassed=182`, `largeStepRejected=114`, `lowReferenceRejected=2`.
  - RT regressed against the focused acceptance gate with an adjacent hit at
    `296->297 @sourceIndex=497`, `3.795062mm / 3.113509deg`; legacy step was
    `4.213220mm` and V3 step was `0.748808mm`.
- Cleanup:
  - Reverted the `PoseInitializerInput` flag, `HighestConfidencePoseInitializer`
    override logic, pipeline wiring, and contract-test additions.
  - Confirmed no `preferPrimaryCoarseReplacementPrior` or
    `initializerArbiter` symbols remain.
  - Re-ran `git diff --check`,
    `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`,
    and `dist\bin\Release\TrackingV3ContractTest.exe`; all passed after
    cleanup.
- Conclusion:
  - Reject this candidate and do not expand to controls.
  - The initializer override is a cleaner boundary than another pipeline guard,
    but it still shifts late-segment motion behavior and does not reach the
    `<=1.5x` focused target.
  - Do not retry this exact "prefer CV prior after bypass" shape. The next
    viable primary-coarse replacement needs a stronger equivalence model for
    late legacy-step windows such as `296->297`, or it should move away from
    primary-coarse replacement and attack the remaining `mapUpdateSec` /
    tracking-reference lifecycle floor.

### Structural Triage After Initializer Override Rejection

Scope stayed repo-local and used existing source/log/CSV artifacts only; no
new data run was started and no code candidate was implemented.

- Rechecked the current `defer-final-volume` focused artifact:
  `dist\tracking-v3-efficiency-1p5-current\bareEquip04_upper\201_500`.
  Current shape remains V3 `43.768s`, legacy `23.810s`, ratio `1.839x`,
  with `referenceSec=11.060`, `coarseSec=7.969`, `mapUpdateSec=13.892`,
  tracking-reference `raycastRefRequests=286`, and primary coarse
  `primaryAttempts=300`.
- Rechecked the best focused arbiter artifact:
  `dist\tracking-v3-efficiency-1p5-current-arbiter-after-ordered-sampling`.
  It still has the right focused runtime shape (`34.706s / 23.475s =
  1.478x`) but remains rejected by control-row branch windows, especially
  `bareEquip03_upper`.
- Excluded three tempting repeat paths before coding:
  - `LegacyOctreeTsdfBackend::prepareDeferredFusion()` for synchronous
    final-volume defer was already tested twice and rejected because it moves
    PointImage build / consistency / guide-state work back into the hot path.
  - Same-frame reference reuse is not a material lifecycle cut: the inspected
    reference diagnostics show only `304` reference rows for `300` frames,
    with just `4` extra same-frame builds.
  - Hard-suppressing routine-cadence tracking-reference TSDF updates was
    already rejected on controls; the focused row has `132..133` supplemental
    updates, but previous suppression changed reference continuity and branch
    behavior.
- Current design gap:
  - Remaining costs are not isolated duplicate calls. They are coupled
    lifecycle costs across tracking-reference TSDF integration/raycast,
    guide/history refresh, final-volume flush, and the normal primary legacy
    particle initializer.
  - A new code change is not justified unless it either removes a full
    lifecycle stage or introduces a V3-native primary initializer/reference
    boundary with a clear equivalence model and a credible `3s+` focused-row
    saving.
- Decision:
  - Do not continue with another cache, object-reuse, cadence toggle,
    prepared-deferred split, or primary-coarse arbiter guard in this state.
  - Next useful work should be a design step for one of two larger boundaries:
    a V3-native replacement for the routine primary particle initializer, or a
    deeper TSDF reference/fusion data-structure split that reduces total
    lifecycle cost without starving guide/reference continuity.
