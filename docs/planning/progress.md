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
