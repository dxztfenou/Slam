# Tracking V3 Active Progress

> Lightweight session log. Detailed history was archived to
> `docs/planning/archive/2026-05-27-tracking-v3-stage149/` and earlier material to
> `docs/planning/archive/2026-05-19-tracking-v3/`.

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
