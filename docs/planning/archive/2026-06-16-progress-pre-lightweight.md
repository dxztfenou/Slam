# Tracking V3 Active Progress

> Lightweight session log. Detailed history was archived to
> `docs/planning/archive/2026-05-27-tracking-v3-stage149/` and earlier material to
> `docs/planning/archive/2026-05-19-tracking-v3/`.

## 2026-06-06 Phase 3 Follow-up Planning

- Reviewed the May 12 Tracking V3 overview design and aggressive refactor plan,
  current active plan, active findings, and Stage 156 progress.
- Created the detailed Phase 3 follow-up execution plan:
  `docs/planning/2026-06-06-tracking-v3-phase3-follow-up-plan.md`.
- Added Stage 157 to `docs/planning/task_plan.md` as the next planning umbrella:
  harden runner/config contracts, close the retained-frame lifetime evidence,
  refresh the trusted 12-pair matrix, then continue with provisional graduation
  and adjacent-split root-cause work.
- No C++ code was changed in this planning step.

## 2026-05-27 Planning Archive Reset

- Confirmed required skills are in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short --branch` before editing; the worktree already had Stage 149 C++/config/planning edits. No existing changes were reverted, committed, or pushed.
- Reviewed `AGENTS.md`, active planning files, and planning-file sizes.
- Archived bulky active history and dated planning documents into `docs/planning/archive/2026-05-27-tracking-v3-stage149/`.
- Recreated lightweight `docs/planning/findings.md` and `docs/planning/progress.md`, and updated `docs/planning/task_plan.md` archive pointers.
- Trimmed `docs/planning/task_plan.md` to the active Phase 2 closure / Phase 3 stages and pointed the Phase 2 closure artifact at the archive copy.
- No C++ behavior was changed in this archive reset.

## Current Checkpoint

Stage 149 is complete as a negative/diagnostic candidate result. Stage 150 is pending and should focus on long-hole stale stationary/no-motion commits and recovery arbitration, while preserving the Stage 148 stale restart guards and the no-blind-GICP boundary.

## 2026-06-05 Global Optimization Porting Survey

- Used the provided screenshot as a pointer to Guofeng Zhang / ZJUCVG work: ENFT, SegmentBA, and EIBA.
- Re-read active planning context and the May Tracking V3 design notes. Confirmed the intended architecture already requires `OptimizationScheduler`, but current V3 `GlobalOptimization()` is still a noop.
- Surveyed mature candidates: ZJUCVG/EIBA, ZJUCVG/SegmentBA, ZJUCVG/ENFT, ORB-SLAM3, VINS-Fusion, RTAB-Map, GTSAM, g2o, and Ceres.
- Created portability artifact:
  - `docs/planning/2026-06-05-global-optimization-portability-survey.md`
- Current conclusion: first prototype should be a V3 pose-graph backend, preferably GTSAM, with g2o/Ceres fallback. EIBA is a second-stage candidate only if we can produce stable non-consecutive feature tracks or an adapter that faithfully maps dental-scan observations to its feature/inverse-depth interface.
- Verification notes:
  - GitHub API metadata fetch hit `403 rate limit exceeded`, so repo license/README facts were rechecked through raw README/LICENSE pages and selected repository HTML pages.
  - A few `git ls-remote` / raw fetch attempts hit transient Windows schannel handshake failures. Successful raw reads still confirmed the key licensing and project-shape facts used in the artifact.

## 2026-05-29 Stage 149 Review Fixes

- Reviewed the current uncommitted Stage 147-149 C++/config/planning changes and found two diagnostic-semantics issues before Stage 150.
- Fixed validator stale gate ordering so ungrounded stale-anchor restarts keep `ReferenceInsufficient` classification when both ungrounded and generic stale guards are enabled by default config.
- Split guide-frame stale restart summary semantics: `guideFrameStaleRestartBypassCount` records bounded risk-gate pass-through, while `guideFrameStaleRestartRecoveryCount` now records only final guide-frame adoption into alignment.
- Added contract coverage for default dual-gate priority and for guide stale restart bypass without adoption.
- Verification passed:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
  - `cmake --build dist/build/x64 --config Release --target SlamSample`

## 2026-05-29 Downstream Training DLL Compatibility

- Fetched `D:\code\slam-framework` from origin and confirmed requested old-chain commit `6dcd7c46` is available as `origin/xycglobal`.
- Added minimal `SlamInterface` compatibility symbols used by the latest old-chain interface surface: paused/full-frame-ICP configuration methods, engine selection, old `ConfigureTeethScanOptDirectImpl` overload, incremental/delete/selective-fusion methods.
- Kept non-tracking compatibility methods as no-op or empty-result shims; no Tracking V3 behavior was changed for this temporary downstream training replacement.
- Verification passed:
  - `cmake --build dist/build/x64 --config Release --target Slam`
- Backed up downstream `Slam.dll` to `D:\code\dentalscanserviceinterface\build\Release\Slam.dll.bak-20260529-142726`.
- Replaced downstream `D:\code\dentalscanserviceinterface\build\Release\Slam.dll` with `D:\code\slam-refactor\dist\bin\Release\Slam.dll`.

## 2026-05-29 Stage 151 Downstream Realtime Replacement Start

- Scoped the replacement to realtime tracking, realtime fusion display, and `Stop` output only; `Pause` global optimization remains out of scope.
- Recorded the fixed downstream input target:
  - `D:\data\output260128_CastModel_bareEquip_01\Upper`
  - `D:\code\dentalscanserviceinterface\build\Release\res\scan\config\calibParams.yml`
- Confirmed the latest legacy log still ran legacy, while the prior V3 log returned point-map output with `faces=0`.
- Added implementation plan:
  - `docs/planning/2026-05-29-tracking-v3-realtime-legacy-replacement-plan.md`

## 2026-05-29 Stage 151 Realtime Mesh Output Implementation

- Updated the V3 `SlamInterface` path so `GetFusionData(..., isMesh=true, ...)` now attempts `TrackingFusionSurfaceMap::extractMesh()` first and logs `TRACKING_V3_INTERFACE_OUTPUT kind=mesh ... faces=<n>` on success.
- Replaced the product realtime callback source from accepted-frame triangulation to periodic TSDF mesh snapshots from `surfaceMap.extractMesh()`, logged as `TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot`.
- Kept point-map output as fallback/diagnostic when mesh extraction fails or has no faces.
- Generated Release DLL for manual replacement:
  - `D:\code\slam-refactor\manual_replace\Slam.dll`
  - SHA256 `E48D560E9062DE0DADF388463F2AD6FB0501A09E33364D6829EB9A406428F9B6`
- Verification passed:
  - `cmake --build dist/build/x64 --config Release --target Slam`
  - `cmake --build dist/build/x64 --config Release --target SlamSample`
  - `git diff --check` passed with existing CRLF normalization warnings for `src/Interface/SlamInterface.cpp` and `src/Interface/SlamInterface.h`.
  - `dumpbin /dependents manual_replace\Slam.dll` showed `Log.dll`, not `Log_d.dll`.

## 2026-05-30 Stage 151 Downstream Realtime Mesh Verification

- Confirmed local `SlamSample` with downstream `algPara.json` uses `TrackingV3`, effective intrinsics `fx=3202.827282 fy=3202.827282 cx=-52.061430 cy=221.489466`, emits realtime TSDF mesh callbacks, and exports final mesh output with faces.
- Confirmed downstream `developer_auto_scan.flag` flow uses the new V3 DLL and calls the UI realtime render path:
  - `TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot ... faces>0`
  - `RenderMCChunkColorMeshVertex ...`
- Fixed V3 lifecycle compatibility for downstream `StopScanner/Pause -> SetScanType/Finish`: `Finish()` now succeeds from `Paused` state and preserves the paused lifecycle state.
- Added a V3 `SaveTsdfVolume` / `LoadTsdfVolume` compatibility cache that persists the current TSDF/marching-cube mesh snapshot to the requested `.tsdf` path and reads it back for downstream `TryLoadAndRenderTsdf`.
- Verified downstream cache reload with no developer flag: `LoadTsdfVolume success=true`, `TRACKING_V3_INTERFACE_OUTPUT kind=loadedMeshCache vertices=2849 ... faces=5280`, `jawActor=true`, `jawActorShow=true`.
- Refreshed Release DLLs:
  - `D:\code\slam-refactor\manual_replace\Slam.dll`
  - `D:\code\dentalscanserviceinterface\build\Release\Slam.dll`
  - SHA256 `BC23A24F68DC75218BEF6D13D3F72E50D01BAF8F118F06C3C61E98A6D8F3812E`
- Verification passed:
  - `cmake --build dist/build/x64 --config Release --target Slam TrackingV3ContractTest`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
  - downstream auto-scan log `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260530-083443.log`
  - downstream reload log `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260530-083718.log`
  - `git diff --check` passed with existing CRLF normalization warnings for `src/Interface/SlamInterface.cpp` and `src/Interface/SlamInterface.h`.
  - `dumpbin /dependents D:\code\dentalscanserviceinterface\build\Release\Slam.dll` showed `Log.dll`, not `Log_d.dll`.

## 2026-05-30 Stage 151 Downstream Fine-Aligner Config Wiring

- Root cause for the downstream early collapse was a realtime `SlamInterface` config gap: `SlamSample v3-smoke` loaded `trackingV3.fineAligner`, but the realtime V3 session only constructed default `PriorPoseFineAlignerOptions` plus fallback policy.
- Wired `SlamInterfaceTrackingV3Session::MakeFineAlignerOptions()` through `LoadTrackingV3FineAlignerOptions(jsonConfig)` and added `TRACKING_V3_INTERFACE_FINE_ALIGNER_OPTIONS` startup logging.
- Refreshed Release DLLs:
  - `D:\code\slam-refactor\manual_replace\Slam.dll`
  - `D:\code\dentalscanserviceinterface\build\Release\Slam.dll`
  - SHA256 `D3A0F23DAA5E592D92941422F7B406455A4AC35D37558F94EA4A939B2461D094`
- Downstream auto-scan verification:
  - log `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260530-090044.log`
  - Upper segment: `frames=12 accepted=12 rejected=0`, `LEGACY_FRAME_POSE=0`, realtime TSDF chunk callbacks at frame `0/4/9`.
  - Fine-aligner log confirmed `enablePclGicp=true`, `adoptPclGicpRecovery=true`, `enableLegacyProjectiveGuideAlignment=true`, and `enableLegacyParticleReferenceInitialization=true` after fallback policy.
- Local `SlamSample` 40-frame comparison refreshed fixed outputs:
  - V3: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
  - legacy: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`
  - V3 mesh: `17,780 vertices / 33,404 faces / PCA 28.840 x 23.107 x 13.232mm`
  - legacy mesh: `17,590 vertices / 32,997 faces / PCA 28.758 x 23.160 x 13.234mm`
  - Common world-pose rows: `32`, average delta `0.553mm / 1.012deg`, max delta `1.646mm / 1.707deg`.

## 2026-05-30 Stage 152 Tracking V3 Nearest-Search Performance

- Rejected the `maxIterations=6` perf variant after comparing against fixed legacy poses: common rows `32`, average delta `1.047mm / 3.067deg`, max delta `1.731mm / 4.489deg`.
- Optimized `PointCloudSurfaceMap::findNearest()` by pruning voxel buckets with a point-to-voxel AABB lower-bound distance and scanning candidate voxels in increasing lower-bound order.
- Added `maxSourcePoints=2000` and `maxCorrespondenceDistanceMm=3.0` to the repo and downstream `algPara.json`; did not lower `maxIterations`.
- Wired `SlamInterface` to load `trackingV3.reference` options, matching the `SlamSample` config path, and added startup logs for reference and fine-aligner options.
- Verification passed:
  - `cmake --build dist/build/x64 --config Release --target SlamSample TrackingV3ContractTest`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` passed with existing CRLF normalization warnings for `src/Interface/SlamInterface.cpp` and `src/Interface/SlamInterface.h`.
- Local `SlamSample` 40-frame V3 run:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\log_codex_v3_0_78_pruned_nn_2026-05-30_09-59-40.log`
  - runtime phase about `14.2s`, `processed=40`, `accepted=36`, `rejected=4`, `mapFrames=36`.
  - nearest index stats: `nearestQueries=115731`, `nearestCandidates=45707359`, `avgCandidatesPerQuery=394.945`.
  - V3 mesh: `17,804 vertices / 33,437 faces / PCA 28.839 x 23.111 x 13.232mm`.
  - Legacy comparison mesh: `17,590 vertices / 32,997 faces / PCA 28.758 x 23.160 x 13.234mm`.
  - Common world-pose rows: `32`, average delta `0.568mm / 1.013deg`, max delta `1.733mm / 1.707deg`.
- Refreshed Release DLLs:
  - `D:\code\slam-refactor\manual_replace\Slam.dll`
  - `D:\code\dentalscanserviceinterface\build\Release\Slam.dll`
  - SHA256 `18A9A565834C5A5AD09371A03151EDBC389157EE5B4AE720279D8FF3168FC718`
  - Downstream previous DLL backup: `D:\code\dentalscanserviceinterface\build\Release\Slam.dll.bak-20260530-100200`
- Downstream auto-scan verification:
  - log `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260530-100306.log`
  - `backend=TrackingV3`, `LEGACY_FRAME_POSE=0`, `maxSourcePoints=2000`, `maxCorrespondenceDistanceMm=3.000`.
  - First run before forced close: `frames=27`, `accepted=25`, `rejected=1` (`not_running` after pause/close), `TRACKING_V3_INTERFACE_CHUNK_CALLBACK=6`, `RenderMCChunkColorMeshVertex=6`.
  - Saved cache `D:\code\dentalscanserviceinterface\build\Release\output\Upper.tsdf`, `vertices=7385`, `faces=13811`.
  - `dumpbin /dependents` on downstream DLL showed `Log.dll`, `MSVCP140.dll`, and `VCRUNTIME140.dll`; no `Log_d.dll`.

## 2026-05-30 Stage 152 200-Frame Validation

- Ran 200 source frames with `SlamSample` step=2 on `D:\data\output260128_CastModel_bareEquip_01\Upper`, range `0..398`.
- V3 output:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke200\current_v3\log_codex_v3_0_398_pruned_nn_2026-05-30_10-07-38.log`
  - `processed=200`, `accepted=127`, `rejected=73`, `mapFrames=127`.
  - Missing V3 world poses include a long contiguous gap: `frameId=110..172`, source indices `218..342`.
  - Main rejection buckets: `highResidual=39`, `largeJump=14`, `lowOverlap=4`, `lowFramePoints=8`.
  - Runtime phase about `101.4s`; nearest index stats stayed bounded at `avgCandidatesPerQuery=105.752`.
  - V3 TSDF mesh: `79,650 vertices / 149,573 faces / PCA 59.951 x 28.891 x 22.584mm`.
- Legacy comparison:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke200\legacy_compare\log_codex_legacy_0_398_compare_2026-05-30_10-11-07.log`
  - `ICP_SUMMARY attempted=196 success=183 failure=13 successRate=93.37%`.
  - `LegacyWorldPoseDiagnostics.csv`: `poses=183`, `missing=17`.
  - Legacy mesh: `106,899 vertices / 201,561 faces / PCA 69.797 x 52.730 x 29.854mm`.
- V3/legacy common pose comparison:
  - common world-pose rows: `123`.
  - average delta `7.149mm / 4.147deg`.
  - max delta `47.963mm` at frame `173`, max rotation delta `29.787deg` at frame `200`.
- Conclusion: 200-frame validation fails quality/parity despite the nearest-search performance fix. The current V3 path remains suitable only for short local segments, not as a robust 200-frame replacement.

## 2026-05-30 Stage 153 100-Frame Step-1 Validation

- Changed `SlamSample` fixed replay step from `2` to `1` so local validation matches the downstream external project's step-1 input cadence.
- Rebuilt Release `SlamSample.exe` and ran 100 source frames on `D:\data\output260128_CastModel_bareEquip_01\Upper`, range `0..99`.
- V3 output:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke100-step1\current_v3\log_codex_v3_0_99_step1_2026-05-30_10-16-25.log`
  - `processed=100`, `accepted=73`, `rejected=27`, `mapFrames=73`.
  - Missing world poses: `frameIds=1-6;21;28;38;65-82`, source indices `0-5;20;27;37;64-81`.
  - Main rejection buckets: `highResidual=6`, `largeJump=12`, `lowFramePoints=9`.
  - Runtime phase about `37.9s`; total including diagnostic PLY export about `65.8s`.
  - V3 TSDF mesh: `25,695 vertices / 48,622 faces / PCA 28.747 x 23.642 x 13.277mm`.
- Legacy comparison:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke100-step1\legacy_compare\log_codex_legacy_0_99_step1_compare_2026-05-30_10-17-56.log`
  - `ICP_SUMMARY attempted=94 success=85 failure=9 successRate=90.43%`.
  - `LegacyWorldPoseDiagnostics.csv`: `poses=86`, `missing=14`, `cumulativeTranslationMm=70.945`, `maxStepTranslationMm=2.948`.
  - Missing world poses: `frameIds=1-6;16;21;28;70;73-75;86`, source indices `0-5;15;20;27;69;72-74;85`.
  - Legacy mesh: `26,991 vertices / 48,299 faces / PCA 29.268 x 29.223 x 13.396mm`.
- V3/legacy common pose comparison:
  - common world-pose rows: `71`.
  - average delta `2.461mm / 2.203deg`.
  - max delta `9.577mm` at frame `100`, max rotation delta `7.752deg` at frame `90`.
- Conclusion: step=1 improves the short local segment relative to the failed 200-frame step=2 run, and the TSDF mesh counts are close to legacy. It still does not reach parity because V3 loses a continuous `65-82` frame span that legacy mostly tracks through.

## 2026-05-30 Stage 154 Guide Step Gate Step-1 Fix

- Diagnosed the 100-frame step-1 `65-82` V3 hole from `TrackingV3PoseDiagnostics.csv` and `TrackingV3ReferenceDiagnostics.csv`.
- Root cause: frame `65` had good frame quality, but guide-frame reference was rejected by the predicted-step risk gate at `guideStepMm=4.017852` against the default `guideMaxStepMm=4.0`. The pipeline then fell back to raw point-map alignment, produced large update / high residual decisions, ReLOC failed, and the last accepted anchor stayed at frame `64` until frame `83`.
- Config change:
  - `SlamSample/algPara.json`: added `trackingV3.reference.maxGuideFramePredictedStepMm=4.5`.
  - `D:\code\dentalscanserviceinterface\build\Release\algPara.json`: synced the same downstream runtime setting.
- V3 rerun on `0..99 step=1`:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke100-step1\current_v3\log_codex_v3_0_99_step1_guide45_2026-05-30_15-58-41.log`
  - `processed=100`, `accepted=91`, `rejected=9`, `mapFrames=91`.
  - Missing V3 world poses reduced to `frameIds=1-6;21;28;38`; the previous `65-82` continuous hole is gone.
  - Rejection buckets reduced to `lowFrameQuality=8/lowFramePoints=8`; `highResidual=0`, `largeJump=0`.
  - V3 TSDF mesh: `25,683 vertices / 48,814 faces / PCA 30.251 x 29.206 x 13.309mm`.
  - PLY comparison preview: `D:\code\slam-refactor\dist\tracking-v3-smoke100-step1\current_v3\TrackingV3_step1_guide45_preview_compare.png`.
- V3/legacy common pose comparison after the fix:
  - V3 poses `91`, legacy poses `86`, common rows `85`.
  - average delta `2.469mm / 1.787deg`.
  - max delta `6.752mm / 4.443deg` at frame `95`.
- Conclusion: this is a real step-1 coverage and mesh-parity improvement. It removes the continuous mid-run hole without increasing high-residual or large-jump accepts on this 100-frame segment.

## 2026-05-30 Stage 155 100-200 Step-1 Segment Check

- Ran source range `100..200` with step `1` on `D:\data\output260128_CastModel_bareEquip_01\Upper` using the Stage 154 `maxGuideFramePredictedStepMm=4.5` setting.
- V3 output:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke100-200-step1\current_v3\log_codex_v3_100_200_step1_guide45_2026-05-30_16-06-49.log`
  - `processed=101`, `accepted=97`, `rejected=4`, `mapFrames=97`.
  - Missing V3 world poses: `frameIds=64;80-81;99`, source indices `163;179-180;198`.
  - Rejection buckets: `lowFrameQuality=4`, `lowFramePoints=4`; `highResidual=0`, `largeJump=0`.
  - V3 TSDF mesh: `39,636 vertices / 75,341 faces / PCA 46.264 x 21.413 x 20.177mm`.
- Legacy comparison:
  - log `D:\code\slam-refactor\dist\tracking-v3-smoke100-200-step1\legacy_compare\log_codex_legacy_100_200_step1_compare_2026-05-30_16-08-47.log`
  - `ICP_SUMMARY attempted=100 success=99 failure=1 successRate=99.00%`.
  - `LegacyWorldPoseDiagnostics.csv`: `poses=100`, `missing=1`.
  - Missing legacy world pose: `frameId=81`, source index `180`.
  - Legacy mesh: `39,806 vertices / 75,643 faces / PCA 46.599 x 21.472 x 20.067mm`.
- V3/legacy common pose comparison:
  - common world-pose rows: `97`.
  - average delta `0.352mm / 0.250deg`.
  - max delta `1.099mm / 0.741deg` at frame `101`, source index `200`.
- PLY comparison preview: `D:\code\slam-refactor\dist\tracking-v3-smoke100-200-step1\current_v3\TrackingV3_step1_100_200_preview_compare.png`.
- Conclusion: no long-hole or mesh-parity anomaly was observed on `100..200 step=1`. The remaining difference is V3's stricter low-point rejection at source indices `163`, `179`, and `198`; source index `180` is rejected by both V3 and legacy.

## 2026-06-05 Stage 156 Matrix Chase Start

- Re-read AGENTS.md and the slam-refactor RT arbitration workflow.
- Restored current planning context and recorded the 12-pair chase priority in task_plan.md.
- First focused evidence points to bareEquip04_upper 201..500 tail loss after source 364; legacy recovers with particle initialization plus normal ICP, not ReLOC.
- Next hypothesis test: temporary config enabling fine-aligner legacy particle reference initialization on bareEquip04_upper and bareEquip02_lower 201..500, using first-pass legacy as baseline.

## 2026-06-05 Stage 156 First Fix

- Rejected global `enableLegacyParticleReferenceInitialization=true`: `bareEquip04_upper 201..500` fell to `94/300` V3 valid poses and introduced an earlier bad anchor.
- Verified `poseValidator.minFrameValidPointCount=20000` as a diagnostic low-point anchor experiment:
  - `bareEquip04_upper 201..500`: V3 valid improved from `160/300` to `291/300`; the `165..300` long missing block is gone.
  - `bareEquip02_lower 201..500`: V3 stayed near baseline (`277/300` valid) and direct/adjacent metrics were slightly better, but `282->283/sourceIndex=483` remains.
- Reverted the default `SlamSample/algPara.json` change after deciding this is root-cause evidence, not a safe default behavior change.
- Formal default-config V3 rerun output: `dist\tracking-v3-chase-201-500-min-frame-points-20000-final`.
- Rejected `legacyProjectiveMaxStepFromLastAcceptedTranslationMm=2.0`: it did not remove the `04_upper` tail precision branch and worsened relative max. Keep the current `1.5mm` gate.

## 2026-06-05 Stage 156 Direction Reset

- Created arbitration slimming plan: `docs/planning/2026-06-05-tracking-v3-arbitration-slimming-plan.md`.
- Updated active plan so Stage 156 is now an arbitration inventory/default-runtime cut before further 12-pair chasing.
- Kept the matrix runner improvements because they reduce diagnostic overhead and do not add runtime Tracking V3 complexity.

## 2026-06-05 Stage 156 Arbitration Inventory

- Created Stage A inventory artifact: `docs/planning/2026-06-05-tracking-v3-arbitration-inventory.md`.
- Confirmed default runtime currently has multiple pose winners:
  - pipeline primary attempt plus implicit forced particle-prior retry;
  - reference-level point-map / guide-frame / TSDF rescue arbitration;
  - motion-prior LK plus particle / constant-velocity / centroid fallbacks;
  - fine-aligner legacy projective and PCL/GICP recovery arbitration;
  - validator large-update/stale/ungrounded guards before commit.
- Classified PCL/GICP adoption, pipeline forced particle retry, TSDF rescue policy,
  constant-velocity fallback, centroid fallback, and legacy particle reference
  initialization as the main default-runtime slimming targets.
- No Tracking V3 runtime code or default `SlamSample/algPara.json` behavior was changed in this step.

## 2026-06-05 Stage 156 PCL/GICP Adoption Cut

- Rejected an over-broad default cut that disabled TSDF rescue, pipeline forced
  particle retry, and PCL/GICP adoption together:
  - Output root: `dist\tracking-v3-slim-cut-201-500-focused-rerun`.
  - `bareEquip02_lower 201..500`: V3 fell to `174/300` valid, direct mean
    `8.032mm / 6.005deg`.
  - `bareEquip04_upper 201..500`: V3 fell to `86/300` valid, direct mean
    `52.927mm / 21.043deg`.
  - Conclusion: TSDF/pipeline recovery cannot be cut together with PCL/GICP yet.
- Kept only the narrower PCL/GICP adoption cut:
  - `SlamSample/algPara.json`: `adoptPclGicpOnLargeInternalUpdate=false`,
    `adoptPclGicpRecovery=false`.
  - `src/TrackingV3/Align/PriorPoseFineAligner.h`: same C++ defaults now false.
  - Build passed: `cmake --build dist\build\x64 --config Release --target SlamSample`.
- Focused V3-vs-legacy rerun with first-pass legacy baseline:
  - Output root: `dist\tracking-v3-slim-cut-201-500-pcl-adoption-off`.
  - `bareEquip02_lower 201..500`: V3 `278/300`, common `256`, direct mean
    `2.881mm / 1.884deg`, adjacent relative max `2.138mm / 1.647deg`.
    The known adjacent hit `282->283/sourceIndex=483` remains.
  - `bareEquip04_upper 201..500`: V3 `281/300`, common `252`, direct mean
    `7.847mm / 6.445deg`, adjacent relative max `3.752mm / 5.305deg`.
- Post-build verification on the highest-priority pair:
  - Output root: `dist\tracking-v3-slim-cut-201-500-postbuild-04`.
  - `bareEquip04_upper 201..500`: V3 `266/300`, common `241`, direct mean
    `5.095mm / 2.567deg`, adjacent relative max `3.670mm / 2.964deg`.
  - Missing block is now `165..190` and `199..201` rather than the original
    long `165..300` tail loss.
- Current conclusion: PCL/GICP adoption should stay default-off. The remaining
  `04_upper` issue is a recovery-anchor / restart problem after the `165..190`
  missing block, not a reason to re-enable PCL/GICP as a hidden winner.

## 2026-06-05 Stage 156 Reference Anchor Split

- Implemented a structural cut instead of another threshold:
  - Tracking accepted pose still updates motion prior and lifecycle history.
  - Reference/guide anchor now promotes only after the accepted frame is actually
    integrated into the fusion map.
  - This separates pose continuity from reference ownership, so weak accepted
    frames no longer automatically become guide/reference anchors.
- Build passed: `cmake --build dist\build\x64 --config Release --target SlamSample`.
- Focused post-build V3-vs-first-pass-legacy validation:
  - `dist\tracking-v3-anchor-split-201-500-04`
  - `bareEquip04_upper 201..500`: V3 `299/300`, common `269`, direct mean
    `0.512mm / 0.515deg`, direct p95 `1.098mm / 1.255deg`, adjacent relative
    max `3.512mm / 2.169deg`. Original long tail loss and restart drift are
    gone; only frame `272` is V3-missing.
  - `dist\tracking-v3-anchor-split-201-500-02`
  - `bareEquip02_lower 201..500`: V3 `295/300`, common `271`, direct mean
    `1.042mm / 0.988deg`, direct p95 `1.860mm / 1.439deg`, adjacent relative
    max `1.673mm / 2.202deg`. The previous `282->283/sourceIndex=483`
    translation outlier is gone; remaining first adjacent hit is a small
    rotation-only exceedance at `6->7/sourceIndex=207`.
- Next validation: run `bareEquip01_upper 201..500` and
  `bareEquip03_upper 201..500` against the same first-pass legacy baseline
  before expanding to the full 12-pair matrix.

## 2026-06-05 Stage 156 Remaining 201..500 Validation

- Completed the remaining anchor-split V3 rerun against the first-pass legacy baseline:
  - Output root: `dist\tracking-v3-anchor-split-201-500-01-03`.
  - `bareEquip01_upper 201..500`: V3 `300/300`, legacy `264/300`, common `264`; direct mean `4.679mm / 3.172deg`, adjacent relative max `0.991mm / 1.034deg`; no adjacent threshold hit.
  - `bareEquip03_upper 201..500`: V3 `297/300`, legacy `283/300`, common `281`; direct mean `7.070mm / 4.148deg`, adjacent relative max `3.687mm / 2.697deg`; first adjacent hit `64->65/sourceIndex=265`.
- Interpretation: anchor split fixed the large missing/restart failures on `02/04`, but `03` still has true adjacent RT divergence. `01` is now a clean-adjacent accumulated-offset case.
- Next run: supplement the full 12-pair regression table by running only the 8 non-`201..500` pairs (`0..300` and `301..600`) in both V3 and legacy, with PLY pruning enabled.

## 2026-06-05 Stage 156 12-Pair Table And 301..600 Diagnosis

- Created `docs/planning/2026-06-05-tracking-v3-12-pair-catchup-table.md`.
- Confirmed the full 12-pair table can be assembled from:
  - `dist\tracking-v3-anchor-split-201-500-04`
  - `dist\tracking-v3-anchor-split-201-500-02`
  - `dist\tracking-v3-anchor-split-201-500-01-03`
  - `dist\tracking-v3-anchor-split-non201-matrix`
- Current minimum live recheck set is `bareEquip04_upper 301_600`, `bareEquip03_upper 301_600`, and `bareEquip03_upper 201_500`; no full-matrix rerun is needed before the next hypothesis.
- Extracted V3/legacy diagnostics for `04_upper 301_600` and `03_upper 301_600`. Main finding: legacy's winning behavior at the top adjacent outliers is particle initialization plus normal ICP, usually without ReLOC; V3 often accepts TSDF/projective candidates after guide risk rejection.
- Ran and rejected hardening the projective from-last-accepted step gate:
  - Output: `dist\tracking-v3-projective-step-hardgate-301-600-03-04`.
  - `bareEquip03_upper 301_600` regressed to `208` common frames and direct mean `28.044mm / 23.864deg`.
  - Code change was reverted.
- Ran and rejected global legacy ICP reference adoption:
  - Output: `dist\tracking-v3-legacy-icp-ref-301-600-03-04`.
  - `bareEquip04_upper 301_600` direct p95 improved, but adjacent max worsened to `11.681mm / 9.993deg`.
  - `bareEquip03_upper 301_600` direct mean worsened to `2.416mm / 3.498deg`.
  - Config change was reverted.
- Ran and rejected splitting TSDF rescue out of `LegacyRaycastParticleReferenceRescue`:
  - Output: `dist\tracking-v3-particle-policy-no-tsdf-rescue-301-600-03-04`.
  - Both `03/04_upper 301_600` direct metrics regressed.
  - Code change was reverted.
- Rebuilt `SlamSample` after reverting the rejected experiments:
  - `cmake --build dist\build\x64 --config Release --target SlamSample`

## 2026-06-05 Stage 156 Grounded-Confirmed Quarantine

- Fixed a world-pose diagnostics bug: `TrackingV3WorldPoseDiagnostics.csv` now exports committed `InMemoryFrameHistory` records instead of the last fine-align attempt per frame. This removed false adjacent outliers caused by multi-hypothesis diagnostics.
- Reworked pipeline candidate arbitration from a hard continuity multiplier into fit-dominance plus continuity tie-break:
  - obvious fit winners may still recover through a large step;
  - near-equivalent fits use continuity to avoid jumping branches.
- Added contract coverage for both directions: continuity wins only when fits are equivalent, and a strong fit winner is not rejected only because it is a larger recovery jump.
- Reworked accepted-after-gap quarantine into a split-state recovery path:
  - accepted recovery frames still commit to history and advance `lastAcceptedPose_` plus motion prior;
  - map integration and reference-anchor promotion remain suppressed until a grounded reference wins.
- Added contract coverage that quarantined frames advance the motion prior while keeping the fusion/reference anchor unchanged.
- Focused verification:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
  - `dist\tracking-v3-grounded-quarantine-301-600-04`
- Final selected `bareEquip04_upper 301_600` result:
  - V3 `289/300`, legacy `250/300`, common `247`.
  - Direct mean/p95/max `0.805/1.490/6.353mm`, `0.627/1.322/5.039deg`.
  - Adjacent relative mean/p95/max `0.369/0.945/5.501mm`, `0.297/1.014/4.744deg`.
  - Missing V3 frames: `172,209,211,213..214,220,235,250,256,258,263`.
- Rejected experiment in the same session: immediate second-frame graduation from quarantine (`dist\tracking-v3-quarantine-graduation-301-600-04`) improved map coverage (`mapFrames=292`) but worsened RT and introduced larger V3-vs-V3 trajectory differences. Keep graduation grounded-confirmed for now.
- Open follow-up: design provisional map/reference graduation for the quarantine chain. Current code restores pose continuity but keeps TSDF fusion at `mapFrames=209`; this is safer than polluting the map, but not final fusion parity.

## 2026-06-05 Stage 156 Provisional Projective History

- Implemented provisional/reference-only integration as a structural recovery
  state, not as another numeric gate:
  - quarantined accepted frames still commit to history and motion prior;
  - `SurfaceMapIntegrationMode::ReferenceOnlyProvisional` records them in
    projective-reference history without entering TSDF fusion;
  - reference-only frames no longer update the global point-map reference path;
  - map-projective risk gating uses the latest projective-history pose as its
    local anchor while still requiring fusion-eligible context.
- Added contract coverage for both semantics:
  - pipeline quarantine sends reference-only map updates while keeping the
    reference anchor pinned;
  - provisional projective history can include recent recovery frames without
    increasing TSDF/global point-map integration count.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
- Rejected the first provisional attempt:
  - Output: `dist\tracking-v3-provisional-reference-301-600-04`.
  - It wrote quarantined frames into the global point-map reference path, did
    not improve TSDF frames (`179`), and worsened RT
    (`04_upper 301_600` direct p95 `2.467mm / 1.874deg`, adjacent max
    `8.235mm / 5.141deg`).
- Current focused validation:
  - Output: `dist\tracking-v3-provisional-local-anchor-301-600-04`.
  - `bareEquip04_upper 301_600`: V3 `289/300`, legacy `245/300`, common
    `243`; direct mean/p95/max `0.831/1.479/2.717mm`,
    `0.638/1.327/1.949deg`; adjacent relative mean/p95/max
    `0.379/1.084/2.679mm`, `0.238/1.016/2.343deg`; no direct threshold hit.
  - TSDF still has `179` frames, so this is precision stabilization rather than
    fusion-parity recovery.
  - Output: `dist\tracking-v3-provisional-local-anchor-301-600-03`.
  - `bareEquip03_upper 301_600`: V3 `295/300`, legacy `270/300`, common
    `265`; direct mean/p95/max `1.089/2.237/6.440mm`,
    `1.862/2.817/9.962deg`; the true adjacent split remains at
    `177->178/sourceIndex=478` with `7.513mm / 8.179deg`.
- Current read: keep the local-anchor provisional structure as a candidate
  because it removes the worst `04_upper 301_600` tail drift without threshold
  tuning. The next bottleneck is explicit graduation: once provisional frames
  fill the projective window and no fusion-eligible frame remains selected,
  map-projective cannot become a grounded reference.

## 2026-06-06 Stage 157 Runner Config Contract

- Started Stage 157 by hardening `tools/run_slam_sample_dataset_matrix.py`
  before any new trusted full-matrix refresh.
- Added separate `--v3-config` and `--legacy-config` arguments while preserving
  `--config` as the shared default.
- Normalized executable, config, output-root, plot-script, and legacy-baseline
  paths to repository-absolute paths before launching `SlamSample` from per-run
  output directories.
- Run summaries now record the exact config used by each V3/legacy case, and
  `manifest.json` records default, V3, and legacy config paths.
- The runner now fails fast for missing mode-specific config paths and warns
  when a paired V3/legacy run still shares one config.
- Local script checks passed so far:
  - `python -m py_compile tools\run_slam_sample_dataset_matrix.py`
  - `python tools\run_slam_sample_dataset_matrix.py --help`
- Paired contract smoke passed:
  - Command:
    `python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\dist\tracking-v3-retained-frame-fix\algPara.trackingv3-interface.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root D:\code\slam-refactor\dist\tracking-v3-stage157-runner-contract-smoke --datasets bareEquip04_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000`
  - Output root:
    `dist\tracking-v3-stage157-runner-contract-smoke`.
  - V3 `299/300`, legacy `262/300`, common valid `261`.
  - Direct mean/p95/max `0.955/2.678/3.101mm`,
    `0.844/2.141/3.134deg`.
  - Adjacent relative mean/p95/max `0.261/0.658/2.847mm`,
    `0.141/0.631/2.431deg`.
  - First adjacent hit `149->150/sourceIndex=350` at
    `2.190mm / 1.166deg`.
  - `run_results.csv` and `manifest.json` record absolute V3 and legacy config
    paths.
  - Plot return code is `0`, and RT plots were generated under
    `bareEquip04_upper\201_500\analysis`.
  - PLY pruning left only
    `TrackingV3OctreeTsdfFusionMesh.ply`.

## 2026-06-06 Stage 159 Trusted Matrix Refresh

- Completed a full 4 dataset x 3 range x 2 mode matrix with the Stage 157
  split-config runner contract.
- Output root:
  `dist\tracking-v3-stage159-trusted-matrix`.
- All `24/24` runs exited `0`; no timeouts.
- All `12/12` RT plot rows have `plotReturnCode=0`.
- Matrix elapsed time was `3154.297s`.
- New artifact:
  `docs/planning/2026-06-06-tracking-v3-stage159-trusted-matrix.md`.
- Coverage-aware current counts:
  - loose close-to-legacy: `4/12`;
  - strict coverage plus adjacent-safe: `1/12`;
  - raw adjacent no-hit only: `3/12`, but `bareEquip01_upper 201_500`
    and `bareEquip01_upper 301_600` have large V3 missing blocks and are not
    true close cases.
- Current priority:
  1. `bareEquip01_upper 201_500`: V3 valid only `18/300`, missing
     `17..27,29..30,32..300`.
  2. `bareEquip03_upper 201_500`: true adjacent hit
     `40->41/sourceIndex=241`, `3.666mm / 3.195deg`.
  3. `bareEquip03_upper 301_600`: true adjacent hit
     `177->178/sourceIndex=478`, `7.607mm / 8.155deg`.
  4. `bareEquip02_lower 301_600`: early adjacent hit
     `9->10/sourceIndex=310`, `6.409mm / 6.644deg`.

## 2026-06-06 Stage 160 Particle Reference Rescue

- Diagnosed `bareEquip01_upper 201_500` as a legacy particle rough-registration
  plus normal-ICP recovery case, not a ReLOC case.
- Implemented a structural particle recovery path:
  - `BasicTrackingPipelineOptions::allowParticlePriorReferenceRescue`;
  - `legacyRaycastParticleReferenceRescue` enables map-projective rescue and
    particle-prior reference rescue;
  - map-projective risk gating lets `ParticleFallback + allowReferenceRescue`
    reach the quality gate instead of rejecting it only because the stale-anchor
    step is large.
- Added contract tests for particle retry rescue requests and map-projective
  particle-recovery risk-gate bypass.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Focused full pair:
  - `dist\tracking-v3-stage160-particle-reference-rescue-01-201-500`
  - `bareEquip01_upper 201_500`: V3 valid improved from Stage 159 `18/300`
    to `300/300`; common valid frames `290`; direct mean/p95
    `5.428/7.086mm`, `3.958/4.496deg`; adjacent mean/p95
    `0.206/0.471mm`, `0.106/0.432deg`; first adjacent hit
    `7->8/sourceIndex=208` at `3.116mm / 3.490deg`.
- Controls with Stage 159 legacy baseline:
  - `bareEquip03_upper 201_500`: V3 valid `277/300`; direct mean improved, but
    true adjacent hit `40->41/sourceIndex=241` remains.
  - `bareEquip03_upper 301_600`: V3 valid `296/300`; direct mean worsened and
    adjacent hit `177->178/sourceIndex=478` remains.
  - `bareEquip04_upper 000_300`: strict guard remains adjacent-safe.
- Rejected narrowing experiment:
  - `dist\tracking-v3-stage161-particle-recovery-only-01-201-500`
  - Restricting particle retry to already rejected/recoverable attempts worsened
    `bareEquip01_upper 201_500` direct mean to `14.107mm / 8.098deg` against
    the paired legacy run, so the narrowing was reverted.
- Artifact:
  `docs/planning/2026-06-06-tracking-v3-stage160-particle-reference-rescue.md`.

## 2026-06-06 Stage 163-165 Guide-Hint Experiments

- Tested three guide-hint directions after Stage 160 exposed the remaining
  `bareEquip01_upper 201_500` weak-ICP commit around `sourceIndex=217..219`.
- Stage 162 provisional accepted-state isolation was rejected:
  - ungrounded provisional isolation worsened direct mean to about
    `7.878mm / 6.397deg`;
  - anchor-only provisional handling worsened direct mean to about
    `12.725mm / 8.507deg`;
  - freezing accepted state made the motion prior stale.
- Stage 163 broad ordered-guide hint was rejected:
  - target direct mean improved to about `3.453mm / 2.481deg`;
  - control `bareEquip03_upper 201_500` regressed, with adjacent max about
    `9.168mm / 6.036deg`.
- Stage 164 constant-velocity-only guide hint was rejected:
  - target direct mean improved to about `1.764mm / 1.181deg`;
  - control `bareEquip03_upper 201_500` regressed against the Stage 159 legacy
    baseline, with direct mean about `7.376mm / 3.978deg` and relative max
    about `9.734mm / 6.332deg`.
- Stage 165 clear-evidence-only guide hint was rejected:
  - target direct mean regressed to about `6.626mm / 4.135deg`;
  - relative max was about `4.609mm / 3.817deg`.
- Code changes from these experiments were reverted. Keep the Stage 160
  particle-prior reference rescue, but do not revive the guide-hint path without
  explicit fine-aligner candidate ownership semantics.
- Artifact:
  `docs/planning/2026-06-06-tracking-v3-stage163-165-guide-hint-experiments.md`.

## 2026-06-06 Stage 166 Promotion Quarantine Negative Result

- Tested a structural accepted-pose/reference-anchor split for weak ungrounded
  poses after guide risk rejection.
- The code path was reverted.
- Enabled result on `bareEquip01_upper 201_500`:
  - output root:
    `dist\tracking-v3-stage166-promotion-quarantine-01-201-500`;
  - V3 dropped frames `17..19`;
  - common valid frames `286`;
  - direct mean/p95/max worsened to `13.969/16.945/17.376mm` and
    `8.813/9.534/9.696deg`;
  - first relative threshold hit crossed the new V3 hole:
    `14->20/sourceIndex=220`, gap `6`, `12.475mm / 8.554deg`.
- Same code with the quarantine option disabled returned to Stage160-like
  behavior:
  - output root:
    `dist\tracking-v3-stage166-promotion-quarantine-off-01-201-500`;
  - V3 `300/300` valid;
  - against the Stage159 legacy baseline, direct mean about
    `5.662mm / 4.080deg`;
  - no adjacent source-index threshold hit.
- Conclusion: do not solve this after validation by quarantining reference
  promotion. Move earlier into explicit fine-aligner candidate ownership.
- Artifact:
  `docs/planning/2026-06-06-tracking-v3-stage166-promotion-quarantine-negative.md`.

## 2026-06-06 Stage 167 Candidate Ownership

- Removed the rejected Stage 166 promotion-quarantine switch and config
  plumbing from the retained code path.
- Added a fine-aligner candidate-ownership guard for weak-prior ungrounded
  `ProjectiveMapAssociation` internal ICP: when it exceeds the existing
  step-from-last-accepted gate and no explicit recovery candidate owns the
  pose, the aligner now fails the candidate so the pipeline can try recovery
  hypotheses instead of silently accepting it.
- Verification passed:
  - `git diff --check` (with the existing `SlamInterface.cpp` CRLF warning);
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`;
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Focused pair:
  - `dist\tracking-v3-stage167-candidate-ownership-01-201-500`;
  - `bareEquip01_upper 201_500`: V3 `300/300`, legacy `284/300`, common
    `284`; direct mean/p95 `5.578/7.577mm`, `4.082/4.712deg`; adjacent
    relative max `1.092mm / 0.837deg`; no adjacent threshold hit.
- Controls:
  - `dist\tracking-v3-stage167-candidate-ownership-controls`;
  - `bareEquip04_upper 000_300` stayed adjacent-safe;
  - `bareEquip03_upper 201_500`, `bareEquip03_upper 301_600`, and
    `bareEquip04_upper 301_600` still have adjacent threshold hits and remain
    active controls.
- Rejected Stage 168 map-projective takeover experiment:
  - `dist\tracking-v3-stage168-map-projective-hypothesis-01-201-500`;
  - `bareEquip01_upper 201_500` direct mean worsened to
    `10.065mm / 6.813deg`;
  - code was reverted.
- Artifact:
  `docs/planning/2026-06-06-tracking-v3-stage167-candidate-ownership.md`.

## 2026-06-08 Stage 170 Guide Anchor and Arbitration

- Added/verified guide-anchor diagnostics and contracts, but rejected the
  behavior changes that made fresh guide anchors or guide-gap restart affect
  default tracking.
- Rejected experiments:
  - automatic fresh guide anchor:
    `dist\tracking-v3-stage170-guide-anchor-split-03-201-500`, direct mean
    `13.065mm / 7.326deg`;
  - guide last-resort only:
    `dist\tracking-v3-stage170-guide-lastresort-03-201-500`, direct mean
    improved but V3 dropped tail `281..300`;
  - gap-restart guide:
    `dist\tracking-v3-stage170-guide-gap-restart-03-201-500`, direct mean
    `10.381mm / 16.357deg`;
  - legacy-projective continuity veto:
    `dist\tracking-v3-stage170-legacy-projective-continuity-03-201-500`,
    common dropped to `182`.
- Retained/restored focused result:
  `dist\tracking-v3-stage170-guide-experiments-reverted-03-201-500`.
  `bareEquip03_upper 201_500` V3 `297/300`, legacy `278/300`, common `277`;
  direct mean/p95/max `0.785/1.632/3.554mm`,
  `0.838/1.715/2.479deg`; no direct threshold hit. Adjacent first hit remains
  `49->50/sourceIndex=250` at `3.180mm / 2.194deg`.
- Guard runs:
  - `bareEquip01_upper 201_500`: V3 `300/300`, common `291`, direct mean
    `5.559mm / 3.996deg`, adjacent p95 `0.620mm / 0.470deg`.
  - `bareEquip04_upper 301_600`: V3 `292/300`, common `238`, direct mean
    `4.048mm / 4.252deg`, adjacent max `5.116mm / 4.828deg`.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage170-guide-anchor-and-arbitration.md`.

## 2026-06-08 Stage 171-172 Guide/TSDF Phase

- Cleaned up failed `publishWorldPose` / tracking-only suppression remnants.
- Retained only the `trackingContinuityOnly` diagnostic path for large-step
  legacy-projective continuity evidence.
- Verified retained tree:
  - `git diff --check` passes, with the existing `SlamInterface.cpp` CRLF
    warning.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
    passes.
  - `dist\bin\Release\TrackingV3ContractTest.exe` exits `0`.
- Real-data evidence:
  - bad retained full pair:
    `dist\tracking-v3-stage171-diagnostic-only-03-201-500`;
  - good retained V3-only rerun:
    `dist\tracking-v3-stage171-diagnostic-only-rerun-03-201-500`;
  - rejected pure guide-provisional:
    `dist\tracking-v3-stage172-guide-provisional-03-201-500`;
  - rejected reference-risk tolerance:
    `dist\tracking-v3-stage172-reference-risk-tolerance-03-201-500`;
  - rejected guide budget cadence and rerun:
    `dist\tracking-v3-stage172-guide-budget-cadence-03-201-500`,
    `dist\tracking-v3-stage172-guide-budget-cadence-rerun-03-201-500`.
- Current conclusion: `bareEquip03_upper 201_500` exposes nondeterministic
  guide/TSDF phase coupling and should remain a control. Do not proceed with
  another local threshold rule; design explicit multi-candidate ownership.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage171-172-guide-tsdf-phase.md`.

## 2026-06-08 Stage 173 Explicit Ownership and Anchor Freeze

- Implemented an explicit `CandidateStateOwnership` resolution layer in
  `BasicTrackingPipeline` and exported final owner fields through
  `TrackingFrameSummary` / `TrackingV3PoseDiagnostics.csv`.
- Added a contract guard that `trackingContinuityOnly` remains diagnostic-only:
  it can be recorded on an alignment attempt, but it does not by itself
  suppress reference anchor or fusion ownership.
- Rejected the first behavior attempt where `trackingContinuityOnly` forced a
  tracking-only map update:
  - output:
    `dist\tracking-v3-stage173-tracking-only-ownership-rerun-03-201-500`;
  - V3 `297/300`, common `278`;
  - direct mean/p95/max `0.922/1.766/10.201mm`,
    `0.581/0.979/6.707deg`;
  - adjacent max `11.387mm / 7.548deg`;
  - `mapFrames=208`, `lastMeshFrames=167`.
- Rejected the narrower reference-owner-only attempt:
  - output:
    `dist\tracking-v3-stage173-reference-owner-only-rerun-03-201-500`;
  - V3 `296/300`, common `277`;
  - direct mean/p95/max `1.060/2.067/9.810mm`,
    `0.877/1.655/6.526deg`;
  - adjacent max `10.949mm / 7.258deg`;
  - `mapFrames=296`, `lastMeshFrames=224`.
- Final retained V3-only verification against the paired legacy baseline:
  - output:
    `dist\tracking-v3-stage173-explicit-owner-rerun-03-201-500`;
  - V3 `297/300`, legacy baseline `280/300`, common `278`;
  - direct mean/p95/max `0.734/1.573/10.093mm`,
    `0.818/1.744/6.691deg`;
  - adjacent mean/p95/max `0.433/1.231/11.143mm`,
    `0.210/0.964/7.359deg`;
  - `historySize=297`, `mapFrames=297`, `lastMeshFrames=225`;
  - owner counts from the CSV: `297` accepted frames remain full
    reference/fusion owners; `3` frames are missing.
- Verification passed:
  - `git diff --check` with the existing `src/Interface/SlamInterface.cpp`
    CRLF warning;
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`;
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Root-cause finding:
  `bareEquip03_upper 201_500` frame `74/sourceIndex=274` still accepts a
  large-step legacy-projective candidate in V3, while legacy uses particle
  rough registration plus normal ICP and no ReLOC. The stale V3 guide/reference
  anchor remains at frame `39` because frames `40..78` are not TSDF-fusion
  eligible due insufficient points, and the pipeline currently promotes the
  reference anchor only when `mapUpdate.value.integrated` is true.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage173-explicit-ownership-and-anchor-freeze.md`.

## 2026-06-08 Stage 174 Reference / Anchor / Fusion Split

- Added `SurfaceMapUpdateResult.referenceIntegrated` and `fusionIntegrated`,
  wired producers, and added contract assertions for reference-map acceptance
  versus TSDF fusion acceptance.
- Tested direct reference-map anchor promotion:
  - target `dist\tracking-v3-stage174-reference-anchor-split-03-201-500`;
  - controls `dist\tracking-v3-stage174-reference-anchor-split-controls`;
  - rejected because controls regressed to multi-mm / multi-degree direct drift.
- Tested three safer variants and rejected all:
  - `dist\tracking-v3-stage174-anchor-promotion-split-03-201-500`;
  - `dist\tracking-v3-stage174-reference-only-graduation-03-201-500`;
  - `dist\tracking-v3-stage174-legacy-projective-anchor-03-201-500`.
- Removed the behavior-changing anchor-promotion code and retained only
  diagnostic split fields.
- Final retained rerun:
  `dist\tracking-v3-stage174-result-fields-retained-03-201-500`; it still hit
  the known bad `03_upper 201_500` guide/TSDF phase, so Stage 174 is a negative
  result, not a quality improvement.
- Verification passed:
  - `git diff --check` with existing `src/Interface/SlamInterface.cpp` CRLF
    warning;
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`;
  - `dist\bin\Release\TrackingV3ContractTest.exe`.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage174-reference-anchor-split-negative.md`.

## 2026-06-08 Stage 175-178 Reference Particle Root Cause

- Verified the current tree after reverting Stage 176-178 behavior probes:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with the existing `src/Interface/SlamInterface.cpp`
    CRLF warning.
- Retained Stage 175 raw-validity versus fusion-validity split as the current
  baseline for the next cut.
- Focused result:
  `dist\tracking-v3-stage175-validity-split-03-201-500`.
  V3 valid `272/300`, missing sourceIndex `[265, 461..463, 477..500]`,
  common `255`, direct mean about `2.04mm / 1.69deg`, adjacent max
  `6.910mm / 4.762deg`.
- Diagnosed the late missing/recovery region against legacy logs:
  legacy uses particle rough registration against its active tracking
  `_referFrame`, then normal ICP, with no required ReLOC success.
- Rejected four behavior probes and reverted their behavior:
  `advanceTransientStateOnEstimate`, last-accepted raw-frame continuity ICP,
  predicted-view TSDF raycast, and global reference-particle initialization.
- Current root-cause hypothesis:
  V3 has a previous-frame particle prior, but not a typed
  reference-particle rough candidate against the selected map/raycast/guide
  reference. The next implementation should add the candidate and feed it into
  arbitration; do not enable it globally as an automatic trajectory winner.
- Artifact:
  `docs/planning/2026-06-08-tracking-v3-stage175-178-reference-particle-root-cause.md`.

## 2026-06-09 Stage 183-185 Projective / Continuity Follow-Up

- Verified after reverting the Stage 182 test-only mismatch:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with the existing `src/Interface/SlamInterface.cpp`
    CRLF warning.
- Stage 183 controls showed the support-dominant projective rule was too broad:
  high correspondence count with low overlap could beat a higher-overlap
  internal ICP candidate.
- Retained a narrowed support-dominant overlap guard in
  `PriorPoseFineAligner`: projective must satisfy both absolute overlap
  `max(minOverlap * 4, 0.45)` and at least half of competing overlap.
- Stage 184 evidence:
  - `dist\tracking-v3-stage184-projective-overlap-gate-controls`;
  - `03_upper 301_600` improved slightly but still failed strict adjacent;
  - `04_upper 301_600` improved adjacent max to about `2.004mm`;
  - `dist\tracking-v3-stage184-projective-overlap-gate-03-201-500` preserved
    most direct-RT gain, direct mean `1.019mm / 0.742deg`, but adjacent max
    remained high at `8.245mm / 5.948deg`.
- Stage 185 validator gate was rejected and reverted: rejecting weak
  `trackingContinuityOnly` alignments caused `03_upper 201_500` direct mean to
  regress to `3.327mm / 2.185deg` and max to `24.404mm / 16.591deg`.
- Artifact:
  `docs/planning/2026-06-09-tracking-v3-stage183-185-projective-continuity.md`.

## 2026-06-09 Coarse Registration Direction Reset

- Stopped adding new validator/gate logic and re-read the legacy tracking path.
- Confirmed legacy reference selection principle:
  `TeethSLAM::rayCast()` prepares `_dataForTrack._referFrame` from TSDF/raycast;
  the tracking loop then uses that referFrame for both particle rough
  registration and fine ICP.
- Recorded the key conclusion in
  `docs/planning/2026-06-09-tracking-v3-stage183-185-projective-continuity.md`:
  the primary V3 gap is coarse registration / reference selection, not fine ICP
  precision alone.
- Evidence anchor: `bareEquip03_upper 201_500` Stage 184. Legacy frames
  `61..65` have low particle `roughResidual` and low final ICP residual against
  the raycast referFrame, while V3 can begin from very large initial steps and
  then fit low-overlap candidates in the wrong basin.
- Next direction: build a V3 first-class raycast-reference coarse registration
  main path before adding more fallback arbitration or validation layers.

## 2026-06-09 Cleanup Before Raycast-Reference Coarse Path

- Rolled back uncommitted Stage 157+ algorithm experiment code in
  `src/TrackingV3`, `SlamSample`, and `tests` to the committed baseline while
  keeping planning docs and the matrix runner config-splitting improvement.
- Removed the already-rejected
  `quarantineAcceptedAfterDroppedUngroundedReference` option from:
  - `src/TrackingV3/Pipeline/BasicTrackingPipeline.*`;
  - `SlamSample/SlamSample.cpp`;
  - `src/Interface/SlamInterface.cpp`;
  - `SlamSample/algPara.json`;
  - `tests/TrackingV3ContractTest.cpp`.
- This cleanup intentionally does not add a new tracking heuristic. It removes
  a negative state-quarantine path so the next fix can be a clean architectural
  slice.
- New implementation plan:
  `docs/planning/2026-06-09-tracking-v3-raycast-reference-coarse-path-plan.md`.

## 2026-06-14 Stage 230 Efficiency Slimming Start

- Scope remains repo-local `SlamSample`; typical verification row is
  `bareEquip02_lower 000_300`.
- Started the first efficiency cut from the legacy-path principle:
  `TSDF/raycast reference -> reference-particle coarse -> one fine ICP -> fusion`.
- Reverted the latest retry-only low-overlap TSDF raycast rescue behavior from
  the default path because the `s7` experiment raised typical-row runtime from
  about `5.39x` to `6.19x` legacy while rescuing very little.
- Tested but rejected full point-map reference removal. It reduced nearest
  queries to zero, but repeated runs were unstable: V3 valid varied from `97`
  down to `21/301`, so the code/config was removed instead of retained.
- Preserved the proven native `PointImage` reuse and Null ReLOC availability
  fixes; those are not part of the rejected retry-rescue experiment.

## 2026-06-14 Stage 231 Point-Map Window

- Kept the user boundary explicit: do not move `PointImage` into V3 core; use
  legacy structures only inside adapter boundaries.
- Changed the default reference `PointCloudSurfaceMap` from unbounded global
  retention to a bounded local continuity window:
  `maxPointMapRetainedFrames=8`, `maxPointMapRetainedPoints=800000`,
  `maxPointMapSpatialIndexPoints=30000`, and max `8` indexed points per voxel.
- Added contract coverage for explicit retention limits and for the default
  `TrackingFusionSurfaceMap` local point-map window.
- Single clean efficiency row:
  `dist\tracking-v3-stage231-pointmap-window-02-201`.
  `bareEquip02_lower 201_500` stayed strict adjacent close with V3/legacy valid
  `276/276`, common `269`, direct mean `0.427mm / 0.278deg`, adjacent max
  `1.108mm / 0.738deg`, and runtime ratio `108.016s / 23.453s = 4.61x`.
- `bareEquip02_lower 000_300` was not a clean efficiency sample because legacy
  exited `0xC0000005`; V3 still had poor coverage there, so recovery remains
  separate from the successful-path efficiency work.
- Rejected and reverted the Stage 232 native legacy-ICP no-copy experiment:
  it dropped `bareEquip02_lower 201_500` V3 valid poses to `123/300` and slowed
  V3 to `139.125s`, confirming the legacy adapter still needs input snapshot
  isolation.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Artifact:
  `docs/planning/2026-06-14-tracking-v3-efficiency-slimming-plan.md`.

## 2026-06-14 Stage 233-234 Efficiency Boundary Reset

- Rejected and reverted the Stage 233 "skip projective guide when legacy ICP is
  adopted" experiment: it improved `bareEquip02_lower 201_500` runtime from
  `108.016s` to `98.984s`, but direct RT collapsed to
  `11.349mm / 7.291deg` mean and the first adjacent hit appeared at
  `src 218`.
- Tightened the user boundary around legacy data structures: `PointImage` can
  remain only at legacy adapter call sites, not in V3 core lifecycle state.
- Updated `BasicTrackingPipeline` retained-frame behavior so accepted/reference
  anchor frames keep only `SurfaceTensor` snapshots; retained frames explicitly
  clear `legacyPointImageFrame`.
- Next step is timing instrumentation for the clean strict-close row
  `bareEquip02_lower 201_500`, with aggregate costs for reference/raycast,
  legacy ICP adapter, projective guide, internal point-to-plane, and TSDF
  integration before making another structural efficiency cut.

## 2026-06-14 Stage 238 SurfaceTensor Input Boundary

- Tightened the `PointImage` boundary again: V3 input frames in `SlamSample`
  and `SlamInterface` are now tagged as `SurfaceSourceKind::SurfaceTensor`,
  keep only SurfaceTensor storage, and clear `legacyPointImageFrame`.
- Removed the entrance-layer `PointImage` snapshot from
  `TrackingV3SmokeFrame` / `TrackingV3OwnedFrame`; `PointImage` remains only
  as a temporary legacy adapter format.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Single-row rerun:
  `dist\tracking-v3-stage238-surface-tensor-input-02-201`.
  `bareEquip02_lower 201_500` stayed strict adjacent close with V3/legacy valid
  `268/274`, common `261`, direct mean `0.319mm / 0.218deg`, adjacent max
  `0.908mm / 1.180deg`, and runtime ratio
  `108.282s / 23.328s = 4.64x`.
- Timing shows the next efficiency root cause is not entrance `PointImage`
  construction: TSDF raycast reference is about `20.191s`, fine alignment
  about `29.316s`, fusion integration about `17.817s`, and legacy coarse
  particle about `10.743s`.
- Next structural path: build a V3-native ordered reference/coarse interface
  so raycast/reference/coarse/fine can share one ordered tensor view, while
  legacy `PointImage` remains adapter-only and gradually leaves the successful
  main path.

## 2026-06-14 Stage 239 TSDF Retry Dedup

- Removed one duplicate-work pattern in `BasicTrackingPipeline`: if the current
  attempt already built an explicit TSDF/raycast reference, or fell back from
  an explicit TSDF/raycast request, do not run a same-prior TSDF retry again.
- This keeps TSDF as the main reference path; it only avoids rebuilding the
  same raycast reference after the same request already failed/adopted/fell
  back.
- Single-row rerun:
  `dist\tracking-v3-stage239-dedup-tsdf-retry-02-201`.
  `bareEquip02_lower 201_500` stayed strict adjacent close with V3/legacy valid
  `271/274`, common `262`, direct mean `0.256mm / 0.223deg`, adjacent max
  `0.643mm / 0.684deg`, and runtime ratio
  `105.766s / 23.265s = 4.55x`.
- Dedup evidence:
  reference requests `332 -> 323`, pose/align rows `374 -> 353`,
  TSDF retry attempts `31 -> 3`, and V3 runtime `108.282s -> 105.766s`.
- Remaining bottlenecks on the clean row:
  TSDF raycast reference `19.642s`, fine alignment `27.681s`, fusion
  integration `18.001s`, and legacy coarse particle `10.746s`.

## 2026-06-14 Stage 240 Negative Result

- Tested skipping direct particle-prior retry when the current attempt had
  already selected reference-based coarse alignment with `ParticleFallback`.
- Rejected and reverted the behavior: on
  `dist\tracking-v3-stage240-dedup-particle-retry-02-201`,
  `bareEquip02_lower 201_500` collapsed to V3 valid `121/300` versus legacy
  `270/300`, with V3 missing `frameId=138..300`.
- The common RT window looked small, but common valid was only `114`, so this
  is a coverage failure.
- New conclusion: direct particle-prior retry cannot be removed wholesale even
  when it is not the final winner. It likely affects motion-prior transient
  state or recovery cadence. The next speed slice should split state
  maintenance from expensive downstream reference/align attempts instead of
  disabling the whole retry.

## 2026-06-14 Stage 241 Negative Result

- Read `SequentialSurfacePoseProvider`: `recordEstimateResult()` can call
  `advanceTransientFrame()` when `advanceTransientStateOnEstimate=true`.
- This explains why Stage 240 coverage collapsed even though particle-prior
  retry had `0` final adoptions: skipping the whole retry also skipped
  transient prior maintenance.
- Tested Stage 241 behavior: still run forced particle-prior estimate, but if
  the current final attempt already used reference-particle coarse, stop before
  duplicate reference build / coarse align / fine align.
- Rejected and reverted the behavior. On
  `dist\tracking-v3-stage241-prior-maintain-skip-align-02-201`,
  `bareEquip02_lower 201_500` dropped to V3 valid `120/300`, common `115`,
  direct mean `2.030mm / 1.475deg`, and runtime ratio `4.60x`.
- New conclusion: the downstream particle-prior reference/align attempt also
  affects reference/raycast state or cadence. The next efficiency cut must keep
  the path and optimize work inside it, not skip it.

## 2026-06-14 Stage 242 Projective Ordered View Reuse

- Kept the `PointImage` boundary: V3 core still owns `SurfaceTensor` /
  ordered-surface views; `PointImage` remains only a temporary legacy adapter
  input for legacy ICP / particle calls.
- Optimized `PriorPoseFineAligner::refinePoseWithOrderedProjectiveGuide()` by
  building V3-native ordered projective samples and normalized reference
  pixels once per projective guide call instead of rereading the same current
  tensor samples and normalizing the same reference pixels on every ICP
  iteration.
- This preserves the projective path after Stage 233 proved it cannot simply
  be skipped, while removing repeated tensor access inside the path.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Single-row rerun:
  `dist\tracking-v3-stage242-projective-cache-02-201`.
  `bareEquip02_lower 201_500` stayed strict adjacent close with V3/legacy valid
  `271/270`, common `258`, direct mean `0.254mm / 0.171deg`, adjacent max
  `0.763mm / 1.020deg`, and runtime ratio
  `102.391s / 23.515s = 4.35x`.
- Efficiency effect versus Stage 239:
  V3 runtime `105.766s -> 102.391s`; fine-aligner total
  `27.681s -> 23.612s`; projective guide
  `14.268s -> 10.296s`. Remaining major costs are still TSDF raycast
  reference (`20.030s`), fusion integration (`17.948s`), legacy ICP
  (`7.746s`), and legacy coarse particle (`10.409s`).

## 2026-06-14 Stage 243 Negative Result

- Tested disabling color population for the temporary legacy `PointImage`
  inputs used by V3's legacy particle / coarse / fine-ICP adapters.
- Rejected and reverted the behavior. On
  `dist\tracking-v3-stage243-no-color-adapter-02-201`,
  `bareEquip02_lower 201_500` still had V3/legacy valid `275/272`, but RT
  regressed badly: direct mean `0.972mm / 0.625deg`, direct max
  `6.348mm / 4.576deg`, and first adjacent hit `17->18 @ sourceIndex=218`
  with `6.095mm / 4.387deg`.
- Conclusion: even if the visible legacy particle/ICP code mostly consumes
  coordinates, normals, and weights, disabling color on the adapter-created
  `PointImage` changes legacy structure/layout or hidden quality behavior
  enough to break the known hard split. Do not trim legacy adapter fields by
  disabling `PointImage` components unless a narrower legacy-level audit proves
  it is behavior-preserving.

## 2026-06-14 Stage 244 Negative Result

- Tested a conservative per-`process()` cache for explicit TSDF raycast
  `ReferenceResult` reuse. The cache did not store `PointImage` in V3 core and
  only reused successful explicit raycast references with the same current
  frame and same retained `lastAcceptedFrame`.
- Rejected and reverted the behavior. On
  `dist\tracking-v3-stage244-tsdf-reference-cache-02-201`,
  `bareEquip02_lower 201_500` still had no adjacent threshold hit, but V3 valid
  dropped to `264/300` versus Stage 242's `271/300`, and direct RT regressed to
  `0.726mm / 0.433deg` mean with max `1.967mm / 2.112deg`.
- The speed gain was too small for the regression: reference requests dropped
  `324 -> 302` and `refTsdfRaycastSec` dropped `20.030s -> 18.761s`, but total
  V3 time only moved from about `102.391s` to `101.885s`.
- New conclusion: `LegacyOctreeTsdfBackend::buildReference()` is not a pure
  query. It updates pending/last raycast guide state that later participates in
  `integrate()`. The correct structural cut is to split raycast reference
  geometry from guide-history commit semantics, not to cache the whole
  `ReferenceResult` behind the pipeline.

## 2026-06-14 Stage 245 Lazy Projective Evaluation

- Implemented a narrower replacement for the rejected Stage 233 full projective
  disable: when `adoptLegacyIcpReferenceAlignment=true` and legacy ICP
  reference alignment succeeds, `PriorPoseFineAligner` now adopts legacy ICP
  immediately and does not pre-run projective guide. If legacy ICP fails, or if
  legacy ICP adoption is not active, projective guide still follows the
  existing diagnostic/arbitration path.
- This is a structural cut, not a threshold change, and it keeps `PointImage`
  only at legacy adapter boundaries.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Single-row rerun:
  `dist\tracking-v3-stage245-lazy-projective-02-201`.
  `bareEquip02_lower 201_500` stayed strict adjacent close with V3/legacy valid
  `274/269`, common `259`, direct mean `0.361mm / 0.245deg`, adjacent max
  `1.066mm / 0.998deg`, and runtime ratio
  `92.578s / 23.515s = 3.94x`.
- Efficiency effect versus Stage 242:
  fine align total `23.612s -> 14.061s`, projective guide
  `10.296s -> 0.900s`, and legacy projective candidates `341 -> 58`, while
  legacy ICP successes stayed `270`.
- Remaining major costs are now TSDF raycast reference (`~19.9s`), TSDF
  integration (`~18.3s`), coarse particle (`~10.1s`), and legacy ICP
  (`~7.5s`). Next cuts should split raycast geometry from guide-history commit
  semantics or move the successful coarse/ICP path toward V3-native ordered
  reference views, not spread `PointImage` into V3 core.

## 2026-06-14 Stage 246 Lazy Initial Geometry

- Kept the Stage 245 adoption path and moved `evaluatePoseGeometry(...)` in
  `PriorPoseFineAligner::align()` behind a lazy lambda. It now runs only when
  large-update fallback/rejection needs initial-pose residual / overlap /
  correspondence metrics.
- This is not a validator change and does not widen `PointImage` use:
  `PointImage` remains only inside legacy adapter/backend calls, while V3 core
  continues to pass `SurfaceFrame` / `SurfaceTensor` snapshots.
- Build and contract checks passed before the single-row validation:
  `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`,
  `dist\bin\Release\TrackingV3ContractTest.exe`, and `git diff --check`
  with only existing CRLF normalization warnings for
  `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- First run:
  `dist\tracking-v3-stage246-lazy-initial-geometry-02-201`.
  `bareEquip02_lower 201_500` stayed strict adjacent close, but V3/legacy
  valid was `263/274`, common `255`, direct mean
  `0.569mm / 0.325deg`, adjacent max `1.089mm / 1.108deg`, and runtime
  ratio `89.641s / 23.328s = 3.84x`.
- Repeat run:
  `dist\tracking-v3-stage246-lazy-initial-geometry-rerun-02-201`.
  V3/legacy valid was `266/268`, common `258`, direct mean
  `0.196mm / 0.239deg`, adjacent max `0.470mm / 0.572deg`, and runtime
  ratio `88.547s / 23.422s = 3.78x`.
- Efficiency effect versus Stage 245:
  `alignInitialGeometrySec` dropped from about `4.808s` to `0.030s`, and
  `alignTotalSec` dropped from about `14.061s` to `9.712s`.
- Stage 246 is retained as a small structural cut, but it does not change the
  root bottleneck. The repeat run still spends about `20.026s` in TSDF raycast
  reference, `17.785s` in map integration, `10.458s` in reference-particle
  coarse alignment, and `7.829s` in legacy ICP. Next work should split raycast
  reference geometry from guide-history commit semantics and move coarse/fine
  toward V3-native ordered reference views, not copy `PointImage` into V3 core.

## 2026-06-14 Stage 247 Fine-Aligner Ownership Negative Result

- Ran a temporary ablation to answer whether the typical row still really
  needs legacy ICP fine alignment after raycast-reference particle coarse.
- Temporary config:
  `dist\tracking-v3-stage247-fine-ownership-ablation\algPara_no_legacy_icp_adoption.json`.
  It disabled legacy ICP reference evaluation/adoption and the related
  legacy-ICP ReLOC diagnostics, without changing particle coarse, reference
  selection, or validator thresholds.
- Single-row rerun:
  `dist\tracking-v3-stage247-no-legacy-icp-adoption-02-201`.
  V3/legacy valid collapsed to `119/276`, common valid was only `115`, and V3
  missed `frameId=134..300`.
- Runtime also regressed:
  `147.359s / 23.390s = 6.30x`, worse than Stage 246's
  `88.547s / 23.422s = 3.78x`.
- Diagnosis from V3 summary:
  `alignLegacyIcp=0`, `alignCompetingSec=64.626s`,
  `alignPclGicpFallback=141`, `alignLargeUpdateReject=135`,
  reference requests `375`, and point-map fallback `156`.
- Conclusion: legacy ICP is currently a necessary convergence path, not a
  removable diagnostic. Removing it pushes the pipeline into expensive
  internal competing/PCL/point-map failure paths. The correct next structure is
  a V3-native ordered fine ICP with the same raycast-reference semantics:
  ordered raycast reference + current `SurfaceTensor` + coarse pose in,
  residual / corrCount / stable / pose update out. Do not solve this by
  sharing or persisting `PointImage` through V3 core.

## 2026-06-15 Stage 248 Native Ordered Reference ICP

- Implemented a V3-native ordered reference fine ICP candidate in
  `PriorPoseFineAligner`. It uses current ordered `SurfaceTensor` samples,
  selected raycast ordered reference `SurfaceFrame`, and the coarse initial
  pose; it does not cache, retain, or pass `PointImage` through V3 core.
- The candidate reuses V3 `IcpCorrespondence`, residual trimming, and
  point-to-plane / point-to-point fallback solvers. It records independent
  diagnostics: attempted/used/failed, residual, overlap, corr, fixed/moving
  valid counts, initial step, pose update, and failure code.
- Negative result: naive `adoptOrderedReferenceIcp=true` without preserving
  legacy rescue semantics collapsed `bareEquip02_lower 201_500` to
  `124/300` valid poses and a `142..300` missing block. Root cause was not
  the ordered data structure itself: primary native adoption short-circuited
  the explicit legacy ICP rescue path, so low-overlap native attempts could
  not fall back to the legacy adapter.
- Structural fix retained: when `allowLegacyIcpReferenceRescue=true`,
  `PriorPoseFineAligner` now forces the legacy ICP adapter instead of letting
  native ordered ICP adoption short-circuit the rescue. Pipeline raycast-coarse
  ownership checks now treat `legacyIcpUsed || orderedReferenceIcpUsed` as the
  ordered-reference fine ICP main-path identity.
- Efficiency fix retained: ordered current-frame sampling now obeys the
  existing `maxSourcePoints` budget using a 2D image stride, instead of
  scanning the full ordered image for every native ICP iteration.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Best Stage 248 single-row result:
  `dist\tracking-v3-stage248-ordered-reference-icp-adopt-budget-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy valid `268/274`, common `258`,
  direct mean/p95/max `0.307/0.684/1.200mm` and
  `0.213/0.455/0.748deg`, adjacent relative mean/p95/max
  `0.172/0.464/0.762mm` and `0.064/0.310/0.882deg`, with no direct or
  adjacent threshold hit.
- Runtime: V3 elapsed `83.593s`, legacy `23.454s`, ratio `3.56x`.
  V3 `runtimeRunSec=74.197s`; fine align total dropped to `5.535s`, with
  `alignOrderedReferenceIcpSec=1.123s`, `alignLegacyIcpSec=3.507s`, and
  `alignCompetingSec=0.649s`. Legacy ICP usage dropped from the Stage 246
  main path (`~262` successes) to `113` successes, while native ordered ICP
  accepted `156` frames.
- Conclusion: Stage 248 is a real structural step, not the final efficiency
  fix. It keeps strict adjacent stability on the typical row and reduces
  fine-align cost, but total ratio is still far above `<=1.5x`. The next
  efficiency root causes are now outside fine ICP: TSDF raycast reference
  construction, TSDF integration, and legacy reference-particle coarse
  registration.

## 2026-06-15 Stage 249 Efficiency Root-Cause Start

- User boundary restated: do not turn `PointImage` into a V3 core structure.
  Borrow legacy's raycast-reference / coarse / fine principle only behind
  V3-owned `SurfaceTensor` and adapter boundaries.
- Reviewed Stage 248 timing on the clean typical row
  `bareEquip02_lower 201_500`: V3 `83.593s`, legacy `23.454s`, ratio `3.56x`,
  no adjacent threshold hit, V3/legacy valid `268/274`.
- Current visible cost split: `refTsdfRaycastSec=19.931`,
  `integrateTotalSec=17.782`, `coarseParticleTotalSec=10.500`,
  `alignTotalSec=5.535`. Fine ICP is no longer the dominant bottleneck.
- Added Stage 249 to `docs/planning/task_plan.md` and appended the Stage 249
  action plan to
  `docs/planning/2026-06-14-tracking-v3-efficiency-slimming-plan.md`.
- Next implementation step: add missing timing buckets for motion prior,
  retained snapshot, map update, and TSDF backend substeps before promoting a
  behavior cut such as lazy coarse.

## 2026-06-15 Stage 249 Timing And Coarse Defer Experiments

- Added pipeline runtime timing and legacy TSDF backend sub-timing. Typical
  row `bareEquip02_lower 201_500` with default Stage 248 behavior showed V3
  still around `3.75x` legacy under instrumentation. The new split was:
  `motionPriorSec=21.219`, `referenceSec=20.806`,
  `mapUpdateSec=18.961`, `coarseSec=11.200`, `fineSec=5.887`.
- Fixed option precedence: fallback policy provides defaults, but explicit
  `trackingV3.motionPrior.*` JSON fields now override those defaults in both
  `SlamSample` and `SlamInterface`. This allowed a real no-motion-particle
  ablation instead of silently re-enabling legacy particle fallback.
- Fixed a legacy-adapter initialization bug found by
  `TrackingV3ContractTest`: `PointImage::ini()` resizes but does not zero
  coordinates, while `count_vaildNum()` counts by coordinate norm. The
  `LegacyPointImageTensorBuilder` and `LegacyOctreeTsdfBackend` adapter
  builders now call `setZero()` immediately after `ini()`. This keeps the
  `PointImage` fix inside adapter/backend boundaries.
- No-motion-particle rerun:
  `dist\tracking-v3-stage249-no-motion-particle-rerun-02-201`.
  `enableLegacyParticleFallback=false` was confirmed in logs. Result:
  V3/legacy valid `268/272`, common `258`, no direct/relative/adjacent
  threshold hit. V3 elapsed `69.859s`, legacy `23.828s`, ratio `2.93x`.
  Motion prior dropped from `21.219s` to `4.064s`; remaining large buckets
  were `referenceSec=19.594`, `mapUpdateSec=19.076`, `coarseSec=11.334`.
- Naive primary coarse defer was a useful negative result:
  `dist\tracking-v3-stage249-defer-primary-coarse-02-201`.
  Coarse calls fell to `21` and V3 elapsed `62.609s`, but frame `43->44`
  produced an adjacent threshold hit (`5.126mm / 4.479deg`) after a missing
  frame. Root cause: skipping coarse during re-entry after a miss let a
  stale/low-confidence prior enter the ordered/legacy ICP path.
- Retained refined coarse defer rule: only defer primary coarse on continuous
  accepted frames (`lastAcceptedFrameId == currentFrameId - 1`). After a miss,
  the next accepted attempt must run coarse as a re-entry step.
  Rerun:
  `dist\tracking-v3-stage249-defer-primary-coarse-contiguous-02-201`.
  Result: V3/legacy valid `291/274`, common `273`, no direct/relative/
  adjacent threshold hit. V3 elapsed `61.672s`, legacy `23.500s`, ratio
  `2.62x`. Coarse calls fell from `334` to `30`, and `coarseSec` fell to
  `1.023s`.
- Do not promote this combination as the default yet. It is stable on the
  typical row, but direct/relative means are higher than the no-motion-particle
  baseline, and only one row has been rerun. The next structural cost center is
  no longer particle/coarse/fine; it is `referenceSec ~= 19.5s` and
  `mapUpdateSec ~= 20.8s`, dominated by TSDF raycast/reference-map construction
  and integration.

## 2026-06-15 Stage 249 PointImage Boundary Tightening

- User boundary restated again: legacy ideas are useful, but `PointImage`
  must not become a Tracking V3 core data structure.
- Moved the legacy ICP reference path out of `PriorPoseFineAligner` into the
  dedicated `LegacyIcpReferenceAligner` adapter. `PriorPoseFineAligner` now
  sees only `SurfaceFrame`, ordered reference context, and a legacy-adapter
  result; `PointImage`, `IcpBaseOnCam`, and `LegacyPointImageTensorBuilder`
  are contained inside the adapter implementation.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Typical-row rerun:
  `dist\tracking-v3-stage249-legacy-icp-adapter-boundary-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy valid `272/273`, common `261`,
  direct mean/p95/max `0.266/0.568/1.037mm` and
  `0.183/0.394/0.815deg`, adjacent relative mean/p95/max
  `0.175/0.406/0.858mm` and `0.112/0.417/0.899deg`, with no direct,
  relative, or adjacent threshold hit.
- Runtime: V3 elapsed `88.704s`, legacy `23.421s`, ratio `3.79x`.
  V3 pipeline split was `motionPriorSec=21.318`,
  `referenceSec=20.583`, `mapUpdateSec=19.054`, `coarseSec=11.441`,
  and `fineSec=5.818`.
- Conclusion: adapter isolation did not regress RT, but it also confirms the
  next efficiency root cause is outside fine alignment. Continue toward
  V3-native ordered raycast/reference sharing and TSDF update slimming; do not
  add more fine-ICP guards or copy `PointImage` deeper into V3.
- Negative default-config attempt: changing `SlamSample/algPara.json`
  `trackingV3.motionPrior.enableLegacyParticleFallback` from `true` to `false`
  collapsed the same row to V3/legacy valid `24/268`, common `18`, with a
  long missing block from frame `40..300`. The short common RT remained small,
  but coverage failed, so the config change was reverted.
- Root-cause reading of that negative run: runtime dropped to V3 total
  `43.936s`, but `poseParticle=0`, `poseFailed=276`,
  `pointMapFallback=253`, and TSDF raycast quality rejected `250` references.
  The previous-frame particle path is still maintaining recovery cadence in
  the current design; it cannot be deleted wholesale. The structural fix is to
  split cheap state maintenance from expensive particle/reference work, not to
  switch it off.

## 2026-06-15 Stage 250 Plan Start

- User target: continue accelerating Tracking V3 toward `<=1.5x legacy`
  without significant stability loss.
- Wrote the Stage 250 plan:
  `docs/planning/2026-06-15-tracking-v3-stage250-efficiency-to-1p5x-plan.md`.
- Budget from current typical row:
  legacy `23.421s`, so `1.5x` is about `35s`; V3 currently takes
  `88.704s`, with `motionPriorSec=21.318`, `referenceSec=20.583`,
  `mapUpdateSec=19.054`, `coarseSec=11.441`, and `fineSec=5.818`.
- First implementation slice is not threshold tuning: enable the existing
  contiguous-frame-only primary coarse defer in the current config. It skips
  routine coarse only when the previous frame was continuously accepted and an
  ordered TSDF raycast reference exists; miss/re-entry still runs coarse.
- Expected result is to remove about `10s` of repeated coarse work while
  preserving re-entry stability. It will not reach `1.5x` alone; the next
  required cut is TSDF raycast/reference-map and map-update reuse.

## 2026-06-15 Stage 250A Contiguous Coarse Defer Result

- Implemented the first Stage 250 slice by enabling
  `trackingV3.pipeline.deferPrimaryCoarseAlignment=true` in
  `SlamSample/algPara.json`.
- Build and contract verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Typical-row validation:
  `dist\tracking-v3-stage250-contiguous-coarse-defer-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy valid `289/268`, common `266`,
  direct mean/p95/max `0.421/0.982/1.553mm` and
  `0.437/1.043/1.397deg`, adjacent relative mean/p95/max
  `0.208/0.544/1.118mm` and `0.130/0.480/1.266deg`.
  No direct, relative, or adjacent threshold hit.
- Runtime improved from Stage 249 adapter-boundary `88.704s / 23.421s =
  3.79x` to `75.750s / 23.563s = 3.22x`.
- Coarse cost is now mostly removed: `coarseCalls=32`, `coarseSec=0.860`
  versus the previous `coarseCalls=352`, `coarseSec=11.441`.
- Remaining dominant costs are now `motionPriorSec=20.077`,
  `referenceSec=19.231`, and `mapUpdateSec=19.705`. Hitting the user's
  `<=1.5x legacy` target requires a second structural cut in TSDF raycast
  reference / map-update reuse; coarse defer alone is not enough.

## 2026-06-15 Stage 250B/250C Efficiency Result

- Reconfirmed the user boundary: borrow legacy ideas, but do not copy
  `PointImage` into V3 core. The remaining direct legacy-particle dependency in
  `SequentialSurfacePoseProvider` has been moved behind
  `LegacyParticlePoseAdapter`; `PointImage`, `ParticleTrack`, and
  `LegacyPointImageTensorBuilder` are now adapter implementation details for
  this motion-prior fallback path.
- Negative reference-map ablation:
  `dist\tracking-v3-stage250-rqskip-with-coarse-defer-02-201`.
  Disabling raycast reference-map quality cut runtime to
  `66.843s / 23.532s = 2.84x`, but introduced an adjacent threshold hit at
  `164->165` / sourceIndex `365` (`2.733mm / 2.317deg`). Do not keep this.
  The correct path is lazy/fallback quality, not deleting the quality signal.
- Implemented and refined motion-prior particle gating. A full routine particle
  gate first reduced `motionPriorSec` to about `5s`, but a later rerun
  (`dist\tracking-v3-stage250-current-candidate-02-201`) produced an adjacent
  hit at `10->11` / sourceIndex `211` (`1.845mm / 2.035deg`). That version is
  rejected because large-LK-step particle arbitration is still a stability
  guard.
- Build and contract verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
- Full-gate typical-row validation, retained only as evidence:
  `dist\tracking-v3-stage250-routine-motion-particle-gate-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy valid `291/273`, common `270`,
  direct mean/p95/max `0.782/1.420/1.623mm` and
  `0.901/1.168/1.647deg`, adjacent relative mean/p95/max
  `0.242/0.679/1.711mm` and `0.126/0.453/1.508deg`, with no threshold hit.
- Final retained particle split: keep large-LK-step particle fallback, but skip
  LK low-confidence/failed routine particle search on continuous accepted
  frames. Validation:
  `dist\tracking-v3-stage250-particle-split-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy valid `289/276`, common `273`,
  direct mean/p95/max `0.488/0.887/1.165mm` and
  `0.368/0.566/0.823deg`, adjacent relative mean/p95/max
  `0.229/0.631/1.170mm` and `0.092/0.375/0.868deg`, with no threshold hit.
- Runtime for the retained split is `69.343s / 23.719s = 2.92x`.
  `motionPriorSec` drops to `12.563s`; `coarseSec=1.076s`.
  Remaining dominant costs are `referenceSec=19.900` and
  `mapUpdateSec=18.489`, with `raycastReferenceMapSec=10.701` and
  `integrateFusionMapSec=14.777`.
- Next work should attack TSDF raycast/reference-map/update reuse. Do not keep
  tuning particle/ICP thresholds; the root cost has moved to repeated reference
  and map-update construction.
- Additional negative result:
  `dist\tracking-v3-stage250-raycast-source-quality-02-201`.
  Replacing raycast reference-map quality with source-support-only quality
  lowered runtime to `52.188s / 24.015s = 2.17x`, but produced an adjacent
  threshold hit at `202->203` / sourceIndex `403`
  (`2.883mm / 3.471deg`). The experimental code/config were reverted. This
  confirms that the next fix must reuse or narrow the expensive quality path,
  not remove it globally.

## 2026-06-15 Stage 250F Reference Quality Query Slimming

- User boundary restated: borrow legacy's raycast-reference/coarse/fine
  principle, but do not copy `PointImage` into Tracking V3 core. `PointImage`
  remains a legacy adapter/backend implementation detail; V3 core continues to
  use `SurfaceFrame`, `SurfaceTensor`, and ordered reference snapshots.
- Implemented a V3-native existence query for reference quality:
  `PointCloudSurfaceMap::buildReference()` now calls `hasNeighborWithin()` for
  the quality sample test instead of `findNearest()`. It keeps the same spatial
  index and `3mm` distance condition, but avoids constructing and sorting the
  full voxel search list for every sampled point.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with only existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Typical-row validation:
  `dist\tracking-v3-stage250-quality-neighbor-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy valid `289/270`, common `267`,
  direct mean/p95/max `0.611/1.115/1.529mm` and
  `0.598/0.819/1.420deg`, adjacent relative mean/p95/max
  `0.220/0.652/0.993mm` and `0.133/0.469/0.984deg`, with no adjacent
  threshold hit.
- Runtime improved from the retained Stage 250E candidate
  `69.343s / 23.719s = 2.92x` to
  `61.219s / 23.469s = 2.61x`.
  `raycastReferenceMapSec` dropped from about `10.701s` to `1.228s`, and
  `referenceSec` dropped to `11.495s`.
- Remaining root bottleneck is now map update: `mapUpdateSec=19.773s`,
  `integrateFusionMapSec=15.677s`, and guide update/build work. Next work
  should target TSDF integration / guide update structure, not quality removal
  or more particle/ICP threshold changes.

## 2026-06-15 Stage 250G Backend Raycast Guide Reuse

- Added a backend-local reuse path in `LegacyOctreeTsdfBackend::integrate()`:
  when the accepted `orderedReferenceFrame` is the backend's current raycast
  reference frame, guide update uses the already-owned
  `raycastReferenceNativeFrame` copy instead of rebuilding a legacy frame from
  the ordered `SurfaceTensor`.
- This keeps `PointImage` inside `LegacyOctreeTsdfBackend`; it is not exposed
  through V3 pipeline/reference/provider ownership.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with only existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Typical-row validation:
  `dist\tracking-v3-stage250-guide-native-reuse-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy valid `291/275`, common `272`,
  direct mean/p95/max `0.533/0.823/1.323mm` and
  `0.489/0.770/1.940deg`, adjacent relative mean/p95/max
  `0.237/0.750/1.217mm` and `0.127/0.528/1.502deg`, with no adjacent
  threshold hit.
- Runtime improved slightly to `60.016s / 23.469s = 2.56x`.
  `integrateGuideUpdateSec` dropped from `3.724s` in 250F to `3.301s`, while
  `mapUpdateSec` remained high at `19.650s`.
- Conclusion: keep the small reuse, but stop expecting wrapper-level guide
  rebuild savings to reach `<=1.5x`. The root remaining gap is legacy TSDF
  integration as a backend architecture cost.

## 2026-06-15 Stage 251 Fusion Cadence and Prior Duplication

- Added `fusionEligibility.routineFusionFrameStride` and tested
  `routineFusionFrameStride=2` on the typical row
  `dist\tracking-v3-stage251-fusion-stride2-02-201`.
- Typical-row validation:
  `bareEquip02_lower 201_500` had V3/legacy valid `290/273`, common `270`,
  direct mean/p95/max `0.571/0.970/1.218mm` and
  `0.375/0.575/1.401deg`, adjacent relative mean/p95/max
  `0.229/0.718/1.755mm` and `0.135/0.444/1.653deg`, with no adjacent
  threshold hit.
- Runtime improved from Stage 250G `60.016s / 23.469s = 2.56x` to
  `55.218s / 23.750s = 2.32x`. `mapUpdateSec` dropped from `19.650s` to
  `13.917s`, and `integrateFusionMapSec=10.049s`.
- Do not raise the stride blindly: adjacent max is now close to the
  `2mm / 2deg` guard. The next structural target is duplicated motion-prior
  work: `motionPriorSec=12.424s`, `poseParticle=111`, and
  `poseTrackingOnly=59`.
- User boundary restated: `PointImage` is not a V3 core structure. The next
  fix should keep tracking-only prior lightweight and avoid adding a
  `PointImage` cache or propagating legacy data structures through V3 state.
- Stage 251B changed the tracking-only prior chain so it no longer invokes
  legacy particle fallback. This keeps tracking-only as a lightweight
  V3-native LK/CV/centroid path; the primary prior chain still retains legacy
  particle rescue.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage251b-tracking-only-no-particle-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply`
  - `git diff --check` with only existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Typical-row result improved again:
  `51.328s / 23.719s = 2.16x`, V3/legacy valid `290/276`, common `272`,
  direct mean/p95/max `0.553/0.918/1.257mm` and
  `0.423/0.646/1.435deg`, adjacent relative mean/p95/max
  `0.228/0.576/1.407mm` and `0.156/0.484/1.062deg`, with no adjacent hit.
- Runtime split after 251B:
  `motionPriorSec=8.449`, `referenceSec=10.367`, `fineSec=5.569`,
  `mapUpdateSec=13.800`. This is a retained improvement, but still not
  close enough to `<=1.5x`; the next root is primary-chain legacy particle
  overuse, not tracking-only duplication.

## 2026-06-15 Stage 252A Rejected Reference Cadence

- Tested a pipeline-level routine TSDF raycast reference cadence:
  continuous accepted routine frames requested `Cached` reference on skipped
  frames, allowing guide-frame/map-projective fallback to compete. The code and
  config option were removed after validation.
- Output:
  `dist\tracking-v3-stage252-reference-stride2-02-201`.
- Result on `bareEquip02_lower 201_500`: V3/legacy elapsed
  `68.797s / 23.531s = 2.92x`, V3/legacy valid `291/275`, common `273`.
  Direct mean/p95/max was `0.518/0.999/2.023mm` and
  `0.306/0.690/2.140deg`; adjacent relative mean/p95/max was
  `0.297/0.796/1.798mm` and `0.244/0.884/2.122deg`.
- Rejection reason: adjacent rotation threshold hit at
  `202->203 @ sourceIndex 403 = 1.112mm / 2.122deg`, and runtime regressed.
  `referenceSec` worsened from Stage 251B `10.367s` to `20.123s`,
  `fineSec` from `5.569s` to `10.998s`, and `mapUpdateSec` from
  `13.800s` to `15.879s`.
- Diagnosis: the guide/cache path did activate (`guideFrameReference=126`),
  but it introduced extra candidate competition, mesh refresh, legacy ICP
  fallback, and recovery attempts. Do not pursue pipeline-level routine
  reference source switching. Future speed work should reduce backend
  raycast/integration cost internally or reduce primary-chain legacy
  particle/legacy ICP overuse without adding another reference competition path.

## 2026-06-15 Stage 253A Rejected Native Fine ICP Cut

- Tested a temporary config with
  `trackingV3.fineAligner.enableLegacyIcpReferenceAlignment=false` and
  `adoptLegacyIcpReferenceAlignment=false`, leaving ordered-reference ICP
  enabled. The main `SlamSample/algPara.json` was not changed.
- Output:
  `dist\tracking-v3-stage253-no-legacy-icp-02-201`.
- Result on `bareEquip02_lower 201_500`: V3/legacy elapsed
  `86.812s / 23.438s = 3.70x`, V3/legacy valid `294/274`, common `273`.
  Direct mean/p95/max was `1.753/4.097/4.753mm` and
  `1.241/2.529/3.549deg`; adjacent relative mean/p95/max was
  `0.371/1.214/3.610mm` and `0.271/1.187/3.159deg`.
- Rejection reason: first adjacent hit at
  `10->11 @ sourceIndex 211 = 3.610mm / 3.159deg`, plus runtime regression.
  `fineSec` exploded to `40.089s` because
  `orderedReferenceIcpFailed=220` fell into PCL GICP competition/fallback
  rather than a stable native path.
- Diagnosis: legacy ICP is not just dead weight yet; it is currently masking
  ordered-reference ICP failure cases. Do not remove it as a config cut. The
  follow-up should either fix ordered-reference ICP failure reasons directly or
  pursue backend integration/guide-update cost reductions that do not affect
  fine alignment stability.

## 2026-06-15 Stage 254A Backend Template Cache

- Tried a backend-local `PointImage` cache inside `LegacyOctreeTsdfBackend`.
  It was keyed by `frameId + frameToMapPose` and used only to avoid rebuilding
  the raycast template from the same last accepted frame.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage254-template-cache-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply`
  - `git diff --check` with only existing CRLF normalization warnings for
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`.
- Typical-row result:
  V3/legacy elapsed `51.188s / 23.454s = 2.18x`, valid `293/271`,
  common `270`, direct mean/p95/max `0.618/1.038/1.342mm` and
  `0.522/0.744/1.301deg`, adjacent relative mean/p95/max
  `0.223/0.609/0.985mm` and `0.124/0.406/1.051deg`, no adjacent hit.
- Cache evidence:
  `pointImageCacheStores=293`, `raycastTemplateCacheHits=305`,
  `raycastTemplateBuildSec` dropped from Stage 251B `2.894s` to `2.046s`,
  and `referenceSec` dropped from `10.367s` to `9.743s`.
- Overall speed did not materially improve because more accepted/integrated
  frames shifted cost into `mapUpdateSec=15.751s` and `fineSec=6.023s`.
  The cache was removed after direction review: even if technically contained
  inside the legacy TSDF backend, it pulls the refactor back toward legacy
  `PointImage` reuse for too little benefit. Borrow legacy's map-to-frame
  raycast/reference principle, but do not make `PointImage` a V3 core,
  pipeline, state, metrics, or optimization focus. Reaching `<=1.5x` requires
  a larger structural cut: decouple tracking from synchronous full TSDF fusion
  or fix ordered-reference ICP enough to remove legacy fallback cost safely.

## 2026-06-15 Stage 255A Map-Reference Coarse Probe

- Wrote the direction record:
  `docs/planning/2026-06-15-tracking-v3-stage255-map-reference-coarse-plan.md`.
- Reverted the Stage 254 cache code and reran the typical row:
  `dist\tracking-v3-stage254-cache-reverted-02-201`.
  Result: V3/legacy elapsed `52.844s / 23.531s = 2.25x`, V3 valid `293`,
  common `274`, direct mean/p95/max `0.451/1.152/5.011mm` and
  `0.511/1.220/3.400deg`, adjacent relative mean/p95/max
  `0.279/0.709/5.065mm` and `0.197/0.509/3.334deg`.
- Root cause on this run: legacy used `reloc_particle` / particle rough
  registration around frame `109..111` and then normal ICP succeeded with high
  correspondence counts. V3 accepted a sparse ordered-reference local basin
  around the same frames because primary map-reference coarse was deferred.
- Ran a structural config probe with
  `trackingV3.pipeline.deferPrimaryCoarseAlignment=false`:
  `dist\tracking-v3-stage255-primary-coarse-02-201`.
  Accuracy improved strongly: no adjacent hit, direct mean/p95/max
  `0.404/0.770/1.140mm`, adjacent mean/p95/max `0.217/0.586/1.010mm`.
  But runtime regressed to `69.890s / 23.844s = 2.93x`, V3 valid dropped to
  `269`, and `coarseCalls=360`.
- Direction: do not enable coarse every frame and do not propagate `PointImage`.
  Implement an event-driven map-reference coarse proposal that only runs when
  the primary fast path has evidence of a wrong local basin, then arbitrate via
  the existing `PoseAttempt` / validation path.

## 2026-06-15 Stage 255B Event-Driven Coarse Probe

- Implemented `probeAcceptedLocalBasinWithCoarseAlignment` in
  `BasicTrackingPipeline`. It keeps `deferPrimaryCoarseAlignment=true`, then
  probes one map-reference coarse alternative only when an accepted primary
  ordered-reference ICP solution has a pose update larger than its initial
  step. The probe stays behind `CoarseAlignmentResult` and existing
  `PoseAttempt` arbitration; `PointImage` remains confined to the legacy
  coarse adapter boundary.
- Added a contract test for the accepted-local-basin probe path.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage255-event-coarse-probe-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply`
- Result on `bareEquip02_lower 201_500`:
  V3/legacy elapsed `55.312s / 23.594s = 2.34x`, valid `292/277`,
  common `275`, direct mean/p95/max `0.330/0.632/1.242mm` and
  `0.252/0.479/1.143deg`, adjacent relative mean/p95/max
  `0.217/0.591/1.389mm` and `0.116/0.400/1.178deg`, no adjacent hit.
- Runtime split:
  `motionPriorSec=8.132`, `referenceSec=11.120`, `coarseSec=3.703`,
  `fineSec=6.409`, `mapUpdateSec=15.412`, `coarseCalls=120`.
- Conclusion: Stage 255B is a stability/root-cause fix, not the efficiency
  endpoint. It is much cheaper than every-frame coarse (`2.34x` vs `2.93x`)
  and removes the adjacent outlier, but still slower than the default
  `2.25x`. Next efficiency work should target synchronous map update,
  reference raycast cost, and replacing legacy coarse internals with a
  V3-native `SurfaceTensor` backend rather than copying or caching
  `PointImage`.

## 2026-06-15 Stage 256 Efficiency Experiments

- Stage 256A tested `routineFusionFrameStride=4` as a pure synchronous fusion
  cadence cut. It is rejected: runtime only moved to
  `54.187s / 23.531s = 2.30x`, while direct RT worsened to
  `1.031mm / 0.805deg` mean. This proves final TSDF fusion cadence alone is
  not the correct replacement for tracking reference work.
- Stage 256B tested a point-map / projective primary variant. It is rejected:
  runtime regressed to `85.297s / 23.594s = 3.62x`, direct mean became
  `6.113mm / 4.369deg`, and the first adjacent hit was
  `12->13 @ sourceIndex 213 = 2.426mm / 2.088deg`. Current point-map /
  projective reference cannot replace TSDF raycast primary reference.
- Stage 256C narrowed the event-driven coarse probe trigger. It is rejected:
  it reduced `coarseCalls` to `85`, but missed a critical takeover and produced
  first adjacent hit `17->18 @ sourceIndex 218 = 11.919mm / 7.254deg`.
  The code has been reverted to the Stage 255B condition:
  pose update greater than the primary initial step.
- Boundary restated after the user's reminder: borrow legacy's
  raycast-reference / coarse / fine principle, but do not copy `PointImage` as
  a V3 structure. `PointImage` may remain only inside legacy adapter/backend
  implementations while V3 core continues to use `SurfaceFrame`,
  `SurfaceTensor`, and ordered reference snapshots.
- Stage 255B remains the retained baseline after this cleanup. The next
  efficiency path should split raycast geometry, guide-history commit, and
  final TSDF fusion responsibilities, and then replace legacy coarse/fine
  internals with V3-native ordered-reference implementations rather than
  adding more thresholds or caches.

## 2026-06-15 Stage 257A Rejected Current-Frame Guide Commit

- Tested a structural guide-history commit change inside
  `LegacyOctreeTsdfBackend`: instead of projecting the accepted raycast
  reference into the current frame during `integrate()`, directly commit the
  current accepted input frame as the next raycast guide history. `PointImage`
  remained backend-local.
- The intended target was real: reduce `integrateGuideUpdateSec` and separate
  guide-history commit from full TSDF fusion/reference projection.
- Result on `bareEquip02_lower 201_500`:
  `dist\tracking-v3-stage257-current-guide-commit-02-201`.
  V3/legacy valid dropped to `220/272`, common valid dropped to `202`, V3
  missed `231..256` and `258..300`, and first adjacent hit appeared at
  `27->28 @ sourceIndex 228 = 1.575mm / 3.100deg`.
- Timing improved in the wrong place:
  `integrateFusionMapSec=5.446s` and `integrateGuideUpdateSec=1.525s`, but
  raycast quality collapsed: `raycastRefValid` dropped to `11633` and
  `raycastRefOverlap` to `0.213`. The stable baseline was about `79763` and
  `0.996`.
- Downstream effect: `alignFailed=144`, `coarseCalls=218`, and
  `fineSec=15.236`, so the saved map-update work came back as worse
  reference/coarse/fine churn.
- Code has been reverted. Current-frame guide commit is not a valid replacement
  for the legacy raycast/reference-guide projection semantics. Future work
  should optimize or replace that projection with a V3-native ordered
  equivalent, not alter the guide geometry meaning.

## 2026-06-15 Stage 257B Rejected Guide Projection Micro-Optimization

- Tested a backend-local micro-optimization in
  `LegacyOctreeTsdfBackend::projectGuideFrameFromSource()`: pass
  `currentTemplate` by value, move it into `guideFrame`, and use direct
  `R * point + t` projection. `PointImage` stayed backend-local.
- Result on `bareEquip02_lower 201_500`:
  `dist\tracking-v3-stage257-guide-projection-move-02-201`. V3/legacy wall
  time was `56.672s / 23.516s = 2.41x`, valid `290/273`, common `270`,
  adjacent `0.229/0.602/1.267mm` and `0.136/0.442/0.898deg`.
- It is rejected as an efficiency direction: wall time did not improve over
  the Stage 255B record, and `integrateGuideUpdateSec=5.460s` was worse than
  the stable baseline.
- Reverted code and reran:
  `dist\tracking-v3-stage257-revert-guide-projection-move-02-201`. Wall time
  was `56.219s / 23.547s = 2.39x`, valid `291/271`, common `270`, and the
  first adjacent hit was
  `202->203 @ sourceIndex 403 = 2.255mm / 1.550deg`.
- Interpretation: the apparent "no-hit" result in the micro-optimization run
  was confounded by legacy missing frame 203. In the reverted rerun, legacy
  accepted frame 203 with `initSource=particle`, `roughResidual=0.066154`,
  `residual=0.044834`, `corrCount=5235`, no ReLOC. V3 used
  constant-velocity prior into legacy ICP with `residual=0.045112`,
  `corr=4658`, and no coarse proposal. This is a low-observability
  coarse/prior/reference issue, not a validator threshold issue.
- Next fix should be a V3-native map-reference coarse proposal for weak
  raycast/ordered-reference frames, based on `SurfaceTensor` / ordered
  references / raycast snapshots. Do not turn `PointImage` projection or cache
  tuning into the optimization focus.

## 2026-06-15 Stage 258 Low-Observable Legacy ICP Coarse Probe

- Added `probeLowObservableLegacyIcpWithCoarseAlignment`, enabled in
  `SlamSample/algPara.json`. It reuses the existing accepted coarse probe
  attempt kind and only triggers after an accepted primary TSDF raycast
  attempt where coarse was deferred, legacy ICP took over, ordered-reference
  ICP correspondence is very low, and raycast reference coverage relative to
  source valid points is extremely low.
- This keeps `PointImage` inside legacy adapter/backend boundaries. The
  pipeline decision uses `ReferenceQuality` and `AlignmentResult`, not
  `PointImage` caches or projection internals.
- Added a contract test for the low-observable legacy ICP case: primary
  accepted from constant velocity, then coarse probe competes and wins as
  `finalAttemptKind=4`.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with only existing CRLF warnings in
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`
  - single-row matrix:
    `dist\tracking-v3-stage258-low-observable-coarse-02-201`
- Result on `bareEquip02_lower 201_500`: V3/legacy elapsed
  `56.625s / 23.656s = 2.39x`, valid `290/276`, common `273`, direct
  `0.626/1.077/1.494mm` and `0.452/0.695/1.450deg`, adjacent
  `0.228/0.648/1.496mm` and `0.142/0.487/0.939deg`, no adjacent hit.
- The specific `sourceIndex 403` adjacent outlier fell from
  `2.255mm / 1.550deg` in the reverted baseline to `1.082mm / 0.547deg`.
  `coarseCalls` rose from `127` to `133`, so this is a narrowly-scoped
  stability fix, not another broad every-frame particle path.
- Efficiency remains unresolved: the row is still about `2.39x` legacy.
  Remaining hot spots are `mapUpdateSec=15.400`, `referenceSec=11.211`,
  `motionPriorSec=8.515`, and `fineSec=6.575`.

## 2026-06-15 Stage 266 Routine LK Bypass

- Root-cause timing after Stage 265 showed the typical row was no longer
  primarily losing in fine ICP. On `bareEquip02_lower 201_500`, legacy rough
  particle + ICP total was about `4.955s`, while V3 `motionPriorSec` alone was
  `8.349s`. The gap was V3 running LK as a routine prior before the TSDF
  raycast/reference-bound correction path.
- Implemented a structural ownership change rather than a threshold change:
  `MotionPriorRequest::enableLkCandidate` is now propagated through
  `SequentialMotionPriorEstimator` into `SurfacePoseRequest`. When
  `deferPrimaryCoarseAlignment` is active and the input frame is contiguous
  with the last accepted frame, `BasicTrackingPipeline` disables routine LK so
  the primary path uses cheap constant velocity into TSDF raycast reference +
  ordered/legacy ICP. Non-contiguous/recovery frames and explicit particle
  retry still keep the heavy prior paths.
- Added contract coverage that `enableLkCandidate=false` reaches
  `SequentialSurfacePoseProvider` and produces a constant-velocity prior
  without accepting LK.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with only existing CRLF warnings in
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`
  - single-row matrix:
    `dist\tracking-v3-stage266-routine-lk-bypass-02-201`
- Result on `bareEquip02_lower 201_500`:
  - V3/legacy wall elapsed: `44.750s / 23.719s = 1.89x`
  - V3/legacy valid: `293 / 274`, common valid `273`
  - direct mean/p95/max: `0.575/0.949/1.285mm`,
    `0.391/0.628/1.365deg`
  - adjacent mean/p95/max: `0.242/0.599/1.192mm`,
    `0.168/0.544/0.957deg`
  - no adjacent `2mm / 2deg` threshold hit
- Timing impact:
  - `motionPriorSec`: Stage 265 `8.349s` -> Stage 266 `0.666s`
  - pipeline `totalSec`: Stage 265 `42.020s` -> Stage 266 `34.246s`
  - end-to-end ratio: Stage 265 `2.19x` -> Stage 266 `1.89x`
- Remaining bottlenecks are now `loadFramesSec=10.068s`,
  `mapUpdateSec=11.559s`, `referenceSec=9.961s`, `fineSec=7.117s`, and
  `coarseSec=4.069s`. Further progress must come from reference/map lifecycle
  and input/preprocess structure, not from LK or validator thresholds.

## 2026-06-15 Stage 267 Rejected Island Half-Scan

- Tested an apparently equivalent optimization in
  `SurfaceFrameIslandFilter`: only scan the forward half of the neighborhood
  for union-find edges instead of all symmetric neighbor pairs.
- Result on `bareEquip02_lower 201_500`:
  `dist\tracking-v3-stage267-routine-lk-bypass-island-halfscan-02-201`.
  It caused a major direct drift:
  `8.122mm / 5.841deg` mean and max `12.619mm / 9.086deg`, despite no code
  changes in tracking thresholds.
- The change was rejected and reverted. Do not reapply this island-filter
  shortcut without first proving byte-for-byte identical validity masks on the
  same input frames.

## 2026-06-15 Stage 268 Prefetch Input and Retained Prior Frames

- Implemented the first useful end-to-end efficiency cut on the typical row by
  changing the V3 smoke path from full upfront frame retention to a bounded
  prefetching source. The world-pose CSV path now uses lightweight
  `TrackingV3SmokeFrameInfo`, so diagnostics no longer require retaining all
  source image buffers. Large diagnostic point clouds remain skipped by
  default.
- The initial prefetch experiment exposed a real lifecycle bug that full
  preloading had hidden: `SequentialSurfacePoseProvider` kept shallow
  `SurfaceFrame` copies for `previousFrame_` and
  `trackingOnlyPreviousFrame_`. Their tensors could still point at input-frame
  owner buffers after the producer released or reused them, and the next legacy
  particle fallback could crash while building a legacy point image.
- Fixed the lifecycle issue structurally by adding shared
  `RetainedSurfaceFrame` / `retainSurfaceFrame()`, moving both
  `BasicTrackingPipeline` and `SequentialSurfacePoseProvider` to retained
  snapshots for accepted/prior frames. This keeps `PointImage` inside private
  legacy adapter/backend code and makes V3 state own the tensor storage it
  depends on.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target SlamSample TrackingV3ContractTest`
  - `dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check` with only existing CRLF warnings in
    `src/Fusion/FusionAttach.hpp` and `src/Tracking/IcpBaseOnCam.cpp`
  - single-row matrix:
    `dist\tracking-v3-stage268-prefetch-retained-02-201`
- Result on `bareEquip02_lower 201_500`:
  - V3/legacy wall elapsed: `33.610s / 23.657s = 1.42x`
  - V3/legacy valid: `293 / 270`, common valid `270`
  - V3 missing source indices: `239,250,330,384,431,490,499`
  - direct mean/p95/max: `0.789/1.193/1.680mm`,
    `0.464/0.705/1.588deg`
  - adjacent mean/p95/max: `0.262/0.686/1.259mm`,
    `0.142/0.497/0.978deg`
  - no adjacent `2mm / 2deg` threshold hit
- Timing impact:
  - `TRACKING_V3_SMOKE_INPUT_SOURCE mode=prefetch retainedFrames=false
    loadedFrames=300 prefetchCapacity=2 producerLoadSec=12.168
    consumerWaitSec=0.037`
  - `TRACKING_V3_SMOKE_TIMING loadFramesSec=0.000 runtimeRunSec=33.354
    diagnosticsSec=0.030 meshExtractSec=0.088 meshExportSec=0.016
    totalSec=33.487`
  - `TRACKING_V3_PIPELINE_RUNTIME_SUMMARY totalSec=33.166
    motionPriorSec=1.053 referenceSec=9.901 coarseSec=3.617
    fineSec=6.201 mapUpdateSec=10.767 retainSnapshotSec=0.318`
- Interpretation: the elapsed-ratio win is real for the `SlamSample` harness,
  but it mainly removes V3-only pre-load wall time. The algorithmic hot spots
  remain `referenceSec`, `mapUpdateSec`, `fineSec`, and `coarseSec`. The next
  structural efficiency work should reduce synchronous TSDF
  reference/update cost or replace legacy ICP/coarse internals with V3-native
  ordered/reference logic, not add more thresholds or `PointImage` caches.

## 2026-06-15 Stage 269 Rejected Ordered-Diagnostic Skip

- Tested a structural fine-aligner dispatch change: when legacy ICP reference
  rescue/adoption was authoritative, skip the native ordered-reference ICP
  pre-evaluation and let the low-observable coarse probe use TSDF raycast
  coverage instead of ordered ICP candidate correspondence.
- The idea was rejected after the same single-row matrix:
  `dist\tracking-v3-stage269-skip-ordered-before-legacy-02-201`.
  V3/legacy elapsed became `34.312s / 23.625s = 1.45x`, slower than Stage
  268's `1.42x`; V3 valid dropped from `293` to `290`; missing grew to
  `17,39,50,130..131,155,184,231,290,299`. RT stayed under threshold
  (adjacent max `1.377mm / 1.298deg`), but this is not a useful efficiency
  improvement.
- Diagnosis: the tested condition only removed a small part of the ordered ICP
  work (`orderedAttempted 411 -> 393`) because most primary frames still use
  native ordered ICP as the preferred path before falling back to legacy ICP.
  Removing that diagnostic/rescue coupling this way also disturbed accepted
  coverage.
- Code from this experiment was reverted. Do not repeat this path by simply
  suppressing ordered-reference ICP before legacy ICP. The next efficiency
  work should return to TSDF raycast/reference-map/update lifecycle or a real
  native replacement for legacy coarse/fine, not a diagnostic shortcut.

## 2026-06-15 Stage 270 Rejected Raycast Ordered-Quality Shortcut

- Tested a backend-local split in `LegacyOctreeTsdfBackend`: make TSDF
  raycast reference use ordered-quality estimation instead of building the
  raycast `PointCloudSurfaceMap` quality/reference view, and avoid the
  snapshot allocation in that light path.
- The goal was structural, not threshold tuning: remove the per-reference
  `raycastReferenceMapSec` cost while keeping `PointImage` confined to the
  private legacy TSDF backend.
- Result on the same typical row:
  `dist\tracking-v3-stage270-raycast-ordered-quality-02-201`.
  V3/legacy elapsed regressed to `36.219s / 23.672s = 1.53x`, V3 valid
  dropped to `289`, and adjacent RT produced a threshold hit:
  `71->72 @ sourceIndex 272 = 4.308mm / 2.398deg`.
- Timing confirmed the shortcut did remove the intended local cost:
  `raycastReferenceMapSec=0.000` and `raycastReferenceMapSkipped=317`.
  But the ordered-quality estimate misclassified too many TSDF raycast
  references as low quality: point-map fallback rose from Stage 268's `4`
  to `23`, fine calls rose from `415` to `479`, coarse calls from `119` to
  `151`, and `alignCompetingSec` rose to `2.079s`.
- The code and config were reverted. Do not replace raycast map-quality with
  ordered-quality estimation until the quality model is made pose/reference
  equivalent to the map-quality path. The evidence says the current map-quality
  pass is not just bookkeeping; it stabilizes TSDF reference selection and
  prevents retry amplification.

## 2026-06-15 Stage 271 Timing Decomposition

- Re-ran the current typical row baseline to separate tracking costs before
  making another efficiency cut. The row remains
  `bareEquip02_lower 201_500`.
- Wall time was `33.688s / 23.656s = 1.42x` V3 versus legacy.
- V3 pipeline buckets:
  - `mapUpdateSec=10.699`
  - `referenceSec=9.796`
  - `fineSec=6.098`
  - `coarseSec=3.836`
  - `motionPriorSec=1.150`
- V3 fine-aligner split:
  - `alignTotalSec=6.097`
  - `alignOrderedReferenceIcpSec=1.652`
  - `alignLegacyIcpSec=4.249`
  - `alignCompetingSec=0.061`
- V3 TSDF/backend split:
  - `integrateReferenceMapSec=1.982`
  - `integrateFusionMapSec=6.929`
  - `raycastReferenceMapSec=1.528`
  - `raycastCallSec=1.855`
  - `raycastTemplateBuildSec=1.710`
  - `raycastOrderedFrameBuildSec=0.897`
- Legacy on the same row attempted `299` ICP rows, succeeded `274`, used
  particle rough registration on `299`, and did not use ReLOC. Aggregate timing
  was rough `1.106s`, fine `3.817s`, tracking `4.922s`.
- Conclusion: fine registration is not the single slowest V3 block. V3
  fine+coarse is still roughly twice legacy rough+fine, but the largest
  current structural gap is synchronous TSDF/reference/map lifecycle
  (`referenceSec + mapUpdateSec ~= 20.5s`). The next fix should keep attacking
  reference/map lifecycle and native ordered-reference internals, not another
  validator or ICP threshold layer.

## 2026-06-15 Stage 272 Point-Map Update Follows Fusion Map

- Implemented a small structural cut in `TrackingFusionSurfaceMap`:
  `TrackingFusionReferenceOptions::pointMapUpdateFollowsFusionMap`. When this
  option is enabled, frames that will not update the final fusion map no longer
  synchronously update the point-map/reference-map path. Fusion-eligible frames
  still update both maps.
- This follows the legacy direction that not every accepted tracking pose must
  expand the tracking reference map immediately. It does not copy `PointImage`
  into V3 core and does not alter ICP thresholds.
- The option is parsed by both `SlamSample` and `SlamInterface`, logged as
  `updateFollowsFusionMap`, and enabled in `SlamSample/algPara.json` for the
  current V3 experiment config.
- Added contract coverage that `pointMapUpdateFollowsFusionMap=true` skips
  reference-map integration on a routine cadence skip while preserving
  reference-map integration on the next fusion-eligible frame.
- Verification on the typical row:
  `dist\tracking-v3-stage272-pointmap-follows-fusion-02-201`.
  - V3/legacy elapsed: `33.125s / 23.656s = 1.40x`
  - V3/legacy valid: `293 / 273`
  - common valid: `273`
  - V3 missing source indices: `239,250,330,384,431,490,499`
  - direct mean/p95/max: `0.513/1.020/1.896mm`,
    `0.396/0.710/1.114deg`
  - adjacent mean/p95/max: `0.262/0.719/1.184mm`,
    `0.126/0.455/1.058deg`
  - no adjacent `2mm / 2deg` threshold hit
- Timing impact:
  - `skippedReferenceMapUpdates=133`
  - `integrateReferenceMapSec`: Stage 271 `1.982s` -> Stage 272 `1.058s`
  - `mapUpdateSec`: Stage 271 `10.699s` -> Stage 272 `9.783s`
  - end-to-end ratio: `1.42x -> 1.40x`
- Interpretation: this is a safe retained cut, but the absolute win is modest.
  The next structural work should attack `referenceSec` and remaining TSDF
  raycast/update costs without reviving the rejected ordered-quality shortcut
  or spreading legacy `PointImage` beyond backend adapters.

## 2026-06-16 Stage 273 Rejected Ordered-ICP Sample Fill

- Tested an effective-sample-fill change for V3 native ordered-reference ICP:
  keep the existing image-stride sampling, but add phase-fill sampling when
  sparse valid pixels leave the ordered candidate with too few moving samples.
- The intent was structural: native ordered ICP was failing mostly with
  `orderedReferenceIcpFailureCode=5` (too few correspondences), while the
  legacy ICP adapter could still find tens of thousands of correspondences.
  This was not a threshold-lowering experiment.
- Contract coverage for the sample-fill idea passed locally, but the real
  typical row rejected it:
  `dist\tracking-v3-stage273-ordered-sample-fill-02-201`.
  - V3/legacy elapsed: `34.015s / 23.828s = 1.43x`
  - V3/legacy valid: `299 / 274`, common `274`
  - direct mean/p95/max: `0.942/1.408/2.570mm`,
    `0.596/0.876/1.522deg`
  - adjacent mean/p95/max: `0.231/0.667/1.683mm`,
    `0.079/0.494/1.820deg`
  - no adjacent `2mm / 2deg` threshold hit
- The sample-fill did shift fine alignment away from legacy:
  `legacyIcpUsed` dropped from Stage 272's `165` rows to `18`, and
  `fineSec` dropped from `6.327s` to `3.836s`.
- But it was not a net win. The pipeline compensated with more coarse and map
  work: coarse calls rose `120 -> 176`, `coarseSec` rose `4.031s -> 5.596s`,
  `referenceSec` rose `9.892s -> 10.644s`, and `mapUpdateSec` rose
  `9.783s -> 11.151s`. Direct RT also worsened materially versus Stage 272.
- The code and the sample-fill contract test were reverted. Conclusion:
  native ordered ICP's gap is not solved by feeding it more pixels. It needs
  better correspondence semantics / quality arbitration to match legacy ICP;
  otherwise it can reduce fine time while increasing global retry and map
  churn.

## 2026-06-16 Stage 274-276 Accepted-Coarse-Probe Slimming

- Stage 274 tested a backend-local raycast reference ownership/move cleanup:
  move the raycast template into the output frame and avoid one intermediate
  `PointImage` copy before native/ordered reference publication. It was
  rejected and reverted. The typical row stayed adjacent-safe, but runtime
  regressed to `35.500s / 23.781s = 1.49x`; `referenceSec` and `mapUpdateSec`
  did not drop. Do not keep pursuing copy-level `PointImage` micro-optimizations
  as the main efficiency path.
- Stage 275 then tested a structural pipeline simplification: keep deferred
  primary coarse alignment, but disable the accepted-frame coarse probes
  (`probeAcceptedLocalBasinWithCoarseAlignment=false` and
  `probeLowObservableLegacyIcpWithCoarseAlignment=false`). This removes the
  pattern where a primary pose is already accepted and the pipeline then runs a
  second coarse+fine attempt anyway.
- Temporary-config validation:
  `dist\tracking-v3-stage275-no-accepted-coarse-probe-02-201`.
  `bareEquip02_lower 201_500` had V3/legacy elapsed
  `31.204s / 23.609s = 1.32x`, valid `292/273`, common `273`, direct
  `0.429/0.759/1.143mm` and `0.227/0.516/1.262deg`, adjacent
  `0.261/0.671/1.468mm` and `0.126/0.560/1.180deg`, with no adjacent hit.
  Pipeline evidence: `coarseCalls 120 -> 36`, `fineCalls 421 -> 339`.
- Stage 276 applied the same setting to `SlamSample/algPara.json` and reran
  the same row:
  `dist\tracking-v3-stage276-disable-accepted-coarse-probe-02-201`.
  V3/legacy elapsed was `32.875s / 23.562s = 1.40x`, valid `291/270`, common
  `269`, direct `0.478/0.860/1.289mm` and `0.277/0.560/1.372deg`, adjacent
  `0.263/0.673/1.147mm` and `0.124/0.542/1.414deg`, with no adjacent hit.
  Pipeline calls stayed lower: `coarseCalls=39`, `fineCalls=331`.
- Interpretation: the accepted-coarse-probe layer is mostly duplicated work on
  this typical row. Disabling it reduces attempt amplification and preserves
  strict adjacent RT, but V3 valid poses dropped by `1-2` frames across the two
  no-probe runs (`292` then `291` versus Stage 272's `293`). Treat this as a
  retained lightweight default for the current efficiency pass, not as a
  12-group stability conclusion. The next broad check should verify whether
  the extra missing frames (`219`, `355` in the rerun) are acceptable or need a
  cleaner pre-fine coarse decision rather than restoring post-accepted probes.

## 2026-06-16 Stage 277 Full 12-Pair Recheck

- Ran the full 4 dataset x 3 range x V3/legacy matrix with the Stage 276
  default config:
  `dist\tracking-v3-stage277-full12-disable-accepted-coarse-probe`.
- All 24 runs exited `0` and RT plots were generated. PLY pruning was enabled.
- Current close count:
  - loose close: `5/12`;
  - strict adjacent close: `2/12`;
  - runtime `<=1.5x legacy`: `7/12`.
- Conservative loose criterion used here: common valid `>=260`, no V3-only
  missing block `>=20`, direct p95 and max under `5mm / 5deg`, adjacent p95
  under `2mm / 2deg`, and adjacent max under `5mm / 5deg`. Strict additionally
  requires no adjacent `2mm / 2deg` threshold hit.

| row | read | valid V3/legacy/common | runtime | direct mean/p95/max mm; deg | adjacent mean/p95/max mm; deg | first adjacent hit |
|---|---|---:|---:|---|---|---|
| `bareEquip01_upper 000_300` | fail | `286/278/268` | `36.078/23.781 = 1.52x` | `4.676/4.959/17.238`; `1.650/2.212/9.360` | `0.352/1.125/9.824`; `0.193/0.996/5.697` | `71->72 @src71` |
| `bareEquip01_upper 201_500` | fail | `43/291/40` | `77.359/24.000 = 3.22x` | `0.671/1.421/2.001`; `0.771/1.606/2.635` | `0.671/1.437/2.191`; `0.789/1.609/2.635` | `1->2 @src202` |
| `bareEquip01_upper 301_600` | fail | `42/288/39` | `110.797/23.922 = 4.63x` | `0.495/1.053/1.566`; `0.588/1.006/1.729` | `0.283/0.962/1.311`; `0.250/0.643/0.905` | none |
| `bareEquip02_lower 000_300` | fail | `22/198/19` | `67.125/23.687 = 2.83x` | `7.556/9.589/14.617`; `2.987/4.566/8.070` | `1.409/3.099/6.003`; `1.386/2.969/4.188` | `7->8 @src7` |
| `bareEquip02_lower 201_500` | loose | `292/267/266` | `30.219/23.906 = 1.26x` | `1.216/1.620/2.681`; `0.666/0.936/2.604` | `0.279/0.693/2.651`; `0.089/0.520/2.394` | `131->132 @src332` |
| `bareEquip02_lower 301_600` | loose | `291/279/279` | `34.297/23.703 = 1.45x` | `0.355/0.693/4.215`; `0.280/0.799/3.132` | `0.288/0.773/4.186`; `0.112/0.613/2.942` | `129->130 @src430` |
| `bareEquip03_upper 000_300` | fail | `293/279/277` | `32.078/22.938 = 1.40x` | `1.354/2.330/12.034`; `0.776/1.496/6.520` | `0.506/1.833/3.289`; `0.336/1.232/2.698` | `56->57 @src56` |
| `bareEquip03_upper 201_500` | loose | `292/275/275` | `30.750/23.796 = 1.29x` | `0.557/0.930/3.105`; `0.350/0.610/4.078` | `0.359/0.964/3.220`; `0.245/0.795/4.246` | `40->41 @src241` |
| `bareEquip03_upper 301_600` | strict | `284/266/263` | `31.625/23.843 = 1.33x` | `2.058/3.535/4.699`; `1.312/1.913/2.138` | `0.254/0.713/1.444`; `0.143/0.586/1.157` | none |
| `bareEquip04_upper 000_300` | strict | `292/276/275` | `32.266/23.953 = 1.35x` | `2.167/3.569/4.091`; `1.842/2.104/2.450` | `0.272/0.712/1.608`; `0.128/0.567/1.125` | none |
| `bareEquip04_upper 201_500` | fail | `289/268/267` | `32.172/23.312 = 1.38x` | `0.760/1.628/8.012`; `0.724/1.966/6.193` | `0.373/1.052/7.038`; `0.147/0.646/5.322` | `280->281 @src481` |
| `bareEquip04_upper 301_600` | fail | `199/245/180` | `58.485/23.687 = 2.47x` | `0.949/1.610/2.646`; `0.659/1.242/1.904` | `0.317/1.013/2.147`; `0.189/0.684/1.615` | `96->97 @src397` |

- Main interpretation:
  - The typical row (`bareEquip02_lower 201_500`) is genuinely fast and close
    enough for the current pass: `1.26x` runtime and only one isolated adjacent
    outlier.
  - The global matrix is not ready. Four rows still show coverage collapse and
    those rows are also the slowest; speed and stability are coupled through
    failed reference/recovery loops.
  - The worst active root-cause cluster is not fine ICP accuracy. In
    `bareEquip01_upper 201_500`, legacy keeps running `initSource=particle`
    with rough residual around `0.02..0.05`, ICP residual around `0.01..0.02`,
    and `corrCount` often `20k..50k`; V3 falls into a long missing block after
    source `245`.

## 2026-06-16 Stage 278-280 Rejected Failure-Coarse Rescue

- Stage 278 tried a failure-only coarse rescue in `BasicTrackingPipeline`:
  when primary was a low-observable recoverable failure and primary coarse was
  deferred, run a coarse-seeded attempt before accepted-probe / reference-rescue
  / particle-prior retry.
- Contract coverage passed, but real `bareEquip01_upper 201_500` rejected it:
  `dist\tracking-v3-stage278-deferred-coarse-failure-rescue-01-201`.
  V3/legacy valid was `41/291`, common `39`, runtime
  `94.266s / 23.968s = 3.93x`; the long missing block still started at
  source `246`.
- Stage 279 adjusted the idea to rebuild a low-overlap `TsdfRaycast` rescue
  reference for the failure coarse attempt:
  `dist\tracking-v3-stage279-raycast-rescue-coarse-failure-01-201`.
  This also failed: V3/legacy valid `38/285`, common `36`, runtime
  `97.859s / 23.922s = 4.09x`. Coarse attempts rose to `493`, reference builds
  to `510`, and `fineSec` stayed high. The code was reverted.
- Stage 280 opened the two accepted coarse probes again only in a temporary
  config:
  `dist\tracking-v3-stage280-probes-on-01-201`.
  This did not recover the row either: V3/legacy valid `38/284`, common `36`,
  runtime `79.031s / 24.000s = 3.29x`. Therefore the Stage 277 collapse is not
  caused directly by disabling accepted-frame coarse probes.
- Updated root-cause read:
  - The long `bareEquip01_upper` collapse is not solved by more retries around
    the same selected V3 reference.
  - V3 low-overlap raycast/reference rescue still reaches legacy ICP with too
    little usable correspondence or the wrong basin, while legacy's native path
    keeps a particle rough-registration state that normal ICP can consume.
  - A direct source `246..250` comparison explains the mismatch. Legacy keeps
    `referValid=169600`, `currValid=82k..127k`, rough residual
    `0.026..0.044`, final residual `0.013..0.019`, and ICP corr
    `25k..48k`. V3 on the rescue attempt can expose fixed/moving inputs of
    similar raw size, but its legacy-ICP candidate corr is only `1k..2k` and
    the candidate initial step is already `5..9mm`; it is in the wrong basin
    before fine ICP.
  - Do not continue by adding broader coarse probes or lowering reference
    quality gates. The next structural direction should compare the legacy
    particle rough-registration input/state against V3's `LegacyRaycastParticle`
    adapter state and explain why legacy gets `20k..50k` ICP correspondences
    where V3 gets zero/failed legacy ICP after source `246`.
