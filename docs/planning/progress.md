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
