# Tracking V3 Active Progress

> Lightweight session log. Historical progress was archived to
> `docs/planning/archive/2026-05-19-tracking-v3/`.

## 2026-05-19 Planning Archive Reset

- Confirmed `superpowers:using-superpowers` and `planning-with-files-zht` are loaded and being used.
- Checked `git status --short --branch` before editing; the worktree already had many Tracking V3 modifications and one untracked Phase 2-0 planning document. No existing changes were reverted.
- Read the required repository and planning context before changing files.
- Archived the heavy active planning files into `docs/planning/archive/2026-05-19-tracking-v3/`.
- Recreated `docs/planning/task_plan.md`, `docs/planning/findings.md`, and `docs/planning/progress.md` as a slim active working set.
- No C++ algorithm code was modified in this archive reset.

## Current Checkpoint

Stage 139 remains `in_progress`. The next implementation work should stay focused on Tracking V3 Phase 2 reference/history grounding on the `0..400 step=2` segment, using the fixed V3 and legacy output directories.

## 2026-05-21 Stage 139 Selected Ordered Reference Implementation

- Continued with required `superpowers` workflow skills, `planning-with-files-zht`, and `cpp-pro`.
- Checked `git status --short` before editing; the worktree was already dirty with Tracking V3 C++ and planning changes. No existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, Phase 2-0 reference-grounding plan, and the three governing Tracking V3 design/review documents before editing.
- Before code edits, declared the intended file scope: `src/TrackingV3/Reference/ReferenceTypes.h`, `src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp`, `src/TrackingV3/Align/PriorPoseFineAligner.cpp`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Implemented the first slice of selected-reference ordered/projective alignment: TSDF raycast backend now exposes an owned V3 `SurfaceFrame` ordered reference snapshot, and `PriorPoseFineAligner` prefers that selected ordered reference before falling back to the previous accepted frame.
- Verification:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - `git diff --check` passed.
  - V3-only `0..400 step=2` smoke passed in fixed `current_v3`; `legacy_compare` was not refreshed.
- Latest default-policy smoke still keeps TSDF raycast adoption/rescue disabled, so the new selected ordered reference path is compiled and contract-tested but not broadly activated in the default run. Latest default-policy mesh: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `101197` vertices / `189011` faces / PCA `60.120 x 45.701 x 30.262`; world poses `163`, fusion integrated `157`, missing span still includes `107..136`.

## 2026-05-19 Design Conformance Review

- Re-read the three governing design documents:
  - `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`
  - `docs/planning/2026-05-12-tracking-v3-overview-design.md`
  - `docs/planning/2026-05-13-tracking-v3-architecture-review.md`
- Checked the current worktree status before review; no C++ changes were made in this review.
- Compared current `src/TrackingV3` structure and touched files against the design boundaries.
- Conclusion: current Stage 139 has not materially departed from the design, but follow-up C++ work must keep focus on reference/history grounding and must not global-enable rescue candidates or treat the temporary sequential prior as the final LK-prior implementation.

## 2026-05-19 Controlled Fallback Discussion

- User proposed a hybrid policy: keep some repeatedly fragile modules switchable at runtime so the system can temporarily route through a legacy-backed path when the new path is not yet reliable.
- Recorded the design takeaway: this is acceptable only as an explicit module-level fallback behind the same V3 contracts, not as a silent return to the old worker/manager chain.
- The fallback should stay temporary, config-driven, and measurable, so it can unblock progress without weakening the long-term refactor direction.

## 2026-05-19 Stage 139 Gate Fix And Breakpoint Evidence

- Continued with `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `planning-with-files-zht`, and `cpp-pro` loaded.
- Checked `git status --short --branch` before editing; existing Tracking V3 C++ and planning-file changes remain dirty and were not reverted.
- Reviewed latest fixed outputs under `dist/tracking-v3-smoke40/current_v3` and reused `dist/tracking-v3-smoke40/legacy_compare` as the reference output.
- Recorded the prior C++ change in `SlamSample/SlamSample.cpp`: TSDF raycast backend hard gate no longer inherits `fusionLimitNum`; `trackingV3.fallbackPolicy` now logs explicit fallback mode.
- Verified the negative TSDF rescue result from the latest artifacts: strict rescue adopted nothing, relaxed rescue adopted TSDF but collapsed accepted coverage and mesh size.
- Current evidence points to the next fix target: in frames `106..137`, V3 stays rejected while legacy accepts most frames; frame `106` already has a plausible guide-frame candidate, but point-map dominance prevents it from entering alignment.
- Latest PLY to inspect from the default gate-fix run: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`.

## 2026-05-20 Stage 139 Controlled PCL/GICP Recovery

- Continued with required `superpowers` skills and `planning-with-files-zht`; re-read active planning files, the Phase 2-0 plan, log schema, and governing design docs before editing.
- Checked `git status --short --branch` before editing. The worktree was already dirty with Tracking V3 C++ and planning-file changes; no existing changes were reverted, committed, or pushed.
- Implemented a bounded mature-library fine-align fallback in `PriorPoseFineAligner`: PCL/GICP can now be adopted only as a recovery path when internal ICP hits the large-update guard and the PCL/GICP candidate passes residual, overlap, correspondence, candidate-update, and last-accepted-pose-step gates.
- Propagated `largeUpdateRecoveryUsed` / `pclGicpRecoveryUsed` through `AlignmentResult`, validator, `BasicTrackingPipeline`, and `FusionEligibilityPolicy` so accepted recovery poses are not later rejected solely because the init-to-refined correction was large.
- Added JSON-loadable fine-aligner recovery options in `SlamSample`, runtime/CSV diagnostics for PCL/GICP recovery, and contract coverage for aligner recovery, validator large-update recovery, and fusion eligibility recovery admission.
- Verification:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - `git diff --check` passed with only existing LF-to-CRLF warnings.
  - V3-only smoke `0..400 step=2` passed using fixed `current_v3`; `legacy_compare` was not rerun.
- Latest smoke metrics: `historySize=190`, validator `accepted=190/rejected=11`, fusion `eligible=182/integrated=182`, `alignPclGicp=7`, `alignPclGicpRecovery=4`, `pclGicpRecoveryLargeUpdate=3`, `largePoseUpdateRecovery=3`.
- Latest PLY to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply` (`183916` vertices / `347181` faces / PCA `48.724 x 36.724 x 28.179`).

## 2026-05-20 RT-Only Legacy/V3 Diagnosis

- Continued with `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short --branch`; the worktree was already dirty with Tracking V3 C++ and planning-file changes. No existing changes were reverted, committed, or pushed.
- Read the active planning files and reused the fixed outputs:
  - legacy: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare\LegacyWorldPoseDiagnostics.csv`
  - V3: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3PoseDiagnostics.csv`
- Performed RT-only CSV analysis, ignoring PLYs. The diagnosis compared common legacy-valid plus V3-accepted rows by relative frame-pair transforms because the two logs choose different initial world-pose anchors.
- Result: RTs are not close enough. First soft relative divergence is frameId `12` / sourceIndex `22`; first strong adjacent divergence is frameId `17` / sourceIndex `32`. Rejected frames and strong RT outliers are bursty, not periodic every fixed number of frames.
- Updated `docs/planning/findings.md` with the RT-only evidence. Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-20 World-RT Contract Correction

- User corrected the RT comparison requirement: the intended output is a per-frame world RT list, directly comparable by frame id and usable to reconstruct the trajectory, like the old `D:\code\slam\.agent\scripts\compare_rt_poses.py` workflow.
- Rechecked the old script and old C++ `DEBUG_DUMP_RT_TXT` block. The script parses `Frame <id>:` plus `R(3x3)+t`; the old C++ writes `worldPose = print_rt * originalPose`.
- Before code edits, declared the intended file set: `SlamSample/SlamSample.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Added V3 world-pose diagnostics in `SlamSample`: `TrackingV3WorldPoseDiagnostics.csv` uses the same world-pose columns as `LegacyWorldPoseDiagnostics.csv`, and `TrackingV3WorldPoses.txt` uses the old script-readable text format. Also added future legacy text dump output `LegacyWorldPoses.txt`; the fixed `legacy_compare` directory was not rerun.
- Verification:
  - `cmake --build dist/build/x64 --config Release --target SlamSample` passed.
  - V3-only smoke `0..400 step=2` passed in fixed `current_v3`, producing `TrackingV3WorldPoseDiagnostics.csv` and `TrackingV3WorldPoses.txt`.
  - Imported the old `compare_rt_poses.py` parser and confirmed it loads `190` poses from `TrackingV3WorldPoses.txt`.
- Strict direct world-RT comparison using `TrackingV3WorldPoseDiagnostics.csv` vs fixed `LegacyWorldPoseDiagnostics.csv` shows the first common comparable frame is `frameId=7 / sourceIndex=12`; it already differs by `7.577mm` and `2.038deg`. Average direct translation disagreement over `168` common rows is `31.955mm`, p90 `60.147mm`, max `69.569mm`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-20 Git Line Ending Policy

- User requested fixing the large line-ending diff noise through `.gitattributes`.
- Checked `git status --short --branch` before editing; the worktree was already dirty with Tracking V3 changes and planning files. No existing changes were reverted, committed, or pushed.
- Found the root cause: `.gitattributes` forced `* text=auto eol=crlf`, while many tracked source/docs files are stored in the index as LF. With `core.autocrlf=true`, Git reported broad `LF will be replaced by CRLF` / `CRLF will be replaced by LF` warnings.
- Updated `.gitattributes` so source files, docs, JSON/XML, diagrams, and repo metadata stay `eol=lf`; the catch-all now only says `* text=auto`.
- Mechanically normalized line endings to LF for currently noisy modified files: `.gitattributes`, `SlamSample/SlamSample.cpp`, `src/Core/TeethSlam.cpp`, and archived planning markdown files under `docs/planning/archive/2026-05-19-tracking-v3/`.
- Verification: `git check-attr` now reports `text eol=lf` for representative C++/markdown files, `git ls-files --eol` shows `i/lf w/lf` for the normalized files, and `git diff --check` now emits no warnings or errors.

## 2026-05-20 TrackingV3WorldPoses Direct Legacy Recheck

- Continued with required `superpowers` skills and `planning-with-files-zht`; re-read `AGENTS.md`, active planning files, log schema, Phase 2-0 plan, and the governing Tracking V3 design/review documents before making the comparison.
- Checked `git status --short --branch` before editing. The worktree was already dirty with Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Reused fixed outputs only:
  - V3: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3WorldPoses.txt`
  - legacy: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare\LegacyWorldPoseDiagnostics.csv`
- `legacy_compare` still lacks `LegacyWorldPoses.txt`, so a temporary old-script-format text file was generated from the fixed legacy CSV. The legacy chain was not rerun.
- Imported the old parser from `D:\code\slam\.agent\scripts\compare_rt_poses.py` and parsed `190` V3 poses, `176` legacy poses, and `168` common frame ids.
- Result: `TrackingV3WorldPoses.txt` differs clearly from the legacy world-RT reference. The first common frame is `frameId=7 / sourceIndex=12`, already at `7.577297mm` translation disagreement and `2.038588deg` rotation disagreement. Direct same-frame disagreement averages `31.954683mm`; `162/168` common rows exceed `5mm`.
- The first-order pattern is not periodic frame loss. It starts with incompatible accepted/missing sets: legacy misses `1..3` while V3 accepts them; legacy has poses for `4..6` while V3 rejects them.

## 2026-05-20 MATLAB RT Comparison Script

- User requested a project-local MATLAB `.m` script modeled after `D:\code\slam\.agent\scripts\compare_rt_poses.m` for manual comparison of legacy and V3 RT poses.
- Continued with required `superpowers:using-superpowers` and `planning-with-files-zht`; checked `git status --short --branch` before editing and did not revert, commit, or push any existing changes.
- Read the old MATLAB script, active planning files, `TrackingLogSchema.md`, Phase 2-0 plan, and the governing Tracking V3 design/review documents before adding the helper.
- Added `tools/compare_tracking_v3_world_poses.m` instead of using `.agent/scripts`, because this repository ignores `/.agent` and `/scripts` while `tools/` is the existing project helper directory.
- The new script compares world RT by real `frameId`, prefers `TrackingV3WorldPoses.txt`, falls back to `TrackingV3WorldPoseDiagnostics.csv`, and falls back from missing `LegacyWorldPoses.txt` to `LegacyWorldPoseDiagnostics.csv`.
- The script prints accepted/missing frame sets, direct same-frame world RT differences, relative-pair motion differences, top translation outliers, and plots trajectory / per-frame error figures. It also writes `dist/tracking-v3-smoke40/current_v3/WorldPoseComparison_Legacy_vs_V3_matlab.csv` as a generated manual-run artifact.
- Added `*.m text eol=lf` to `.gitattributes` so MATLAB helper scripts follow the same LF policy as other source/script files.
- Verification: `D:\Programs\Matlab2023\bin\matlab.exe -batch "set(0,'DefaultFigureVisible','off'); run('D:\code\slam-refactor\tools\compare_tracking_v3_world_poses.m');"` passed and reproduced the known counts: V3 `190`, legacy `176`, common `168`, first direct threshold hit `frameId=7 / sourceIndex=12`, direct average translation difference `31.954683mm`.

## 2026-05-20 Stage 139 Start-Anchor Fix

- Continued with required `superpowers` workflow, `planning-with-files-zht`, and C++ implementation focus.
- Checked `git status --short --branch` before editing; the worktree was already dirty with Tracking V3 and planning changes. No existing changes were reverted, committed, or pushed.
- Confirmed root cause: legacy start and V3 start differed because V3 accepted low-point bootstrap frames `1..3` into history/world RT, while legacy only exported world RT after `_rtRecord` started at `frameId=4`. Fusion eligibility had already been rejecting those early V3 frames as `insufficientPoints`, so the V3 tracking accept gate and fusion/world pose gate were misaligned.
- Before code edits, declared the intended file set: `src/TrackingV3/Validate/SurfacePoseValidator.h`, `src/TrackingV3/Validate/SurfacePoseValidator.cpp`, `SlamSample/SlamSample.cpp`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Implemented `SurfacePoseValidatorOptions::minFrameValidPointCount`, wired `SlamSample` to default it from `fusionEligibility.minValidPointCount`, and added run-level validation summary/options fields for `lowFramePoints`, `lastFrameValidPoints`, and `minFrameValidPoints`.
- Added contract coverage for rejecting low valid-point frames before they can enter V3 accepted history.
- Verification:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - Cleared and reused fixed `current_v3`; did not refresh `legacy_compare`.
  - V3-only smoke command: `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 400 D:\code\slam-refactor\SlamSample\algPara.json v3-smoke phase140_start_gate_fix 300000`, environment `SLAM_SAMPLE_EXPORT_MESH=1 / SLAM_SAMPLE_ENABLE_VTK=0 / SLAM_SAMPLE_PRINT_PARAMS=0`, exit code `0`.
- Result: V3 world RT now starts at `frameId=4 / sourceIndex=6 / rtRecordIndex=0`, matching legacy start exactly. V3 missing set begins `1-3;11;33-39;91;100;105;110-131;188`; first common frame `4` has `0.0mm` translation difference.
- Latest point cloud / mesh outputs are under `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`; the main mesh to inspect is `TrackingV3OctreeTsdfFusionMesh.ply` (`140815` vertices / `266015` faces / PCA `53.943 x 42.913 x 24.733`).
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed. The next problem is the remaining mid-segment break around `110..131`, not start-anchor mismatch.

## 2026-05-20 Stage 139 Dense / Bootstrap Probe Handoff Sync

- Continued after context handoff with required `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, `planning-with-files-zht`, and `cpp-pro`.
- Checked `git status --short --branch`; the worktree was already dirty with Tracking V3 C++ and planning changes, plus the active planning archive reset. No existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 reference-grounding plan, and the governing Tracking V3 design/review documents before continuing.
- Recorded the previous dense-sampling / point-to-plane residual / bootstrap-gate experiments in `docs/planning/findings.md` so the next C++ step does not repeat failed nearest-neighbor tuning.
- Current implementation direction is no longer to tune point-cloud nearest-neighbor ICP/GICP. The evidence points to a projective or legacy-backed fine-aligner adapter behind the existing V3 `FineAligner` boundary.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-20 Stage 139 Camera / Prior Handoff Sync

- Continued with `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `superpowers:executing-plans`, `planning-with-files-zht`, and `cpp-pro` loaded.
- Checked `git status --short --branch` before further edits. The worktree is still dirty with Tracking V3 C++ and planning-file changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, Phase 2-0 reference-grounding plan, and the three governing Tracking V3 design/review documents.
- Recorded the latest handoff evidence in `docs/planning/findings.md`: V3 smoke camera口径 now matches legacy, default ordered-rigid fallback is a negative experiment, and normalized point-to-plane math improved fine alignment but did not close the world-RT gap.
- Current next step is code reading around the rough prior path: legacy `ParticleTrack::partical_track_teeth(...)` in `src/Core/TeethSlam.cpp` / `src/Tracking/ParticalTrack.cpp` versus V3 `SequentialMotionPriorEstimator` / `SequentialSurfacePoseProvider`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-20 Stage 139 Legacy Particle Prior Adapter

- Continued with required `superpowers` workflow, `planning-with-files-zht`, and C++ implementation focus. Rechecked `git status --short` first and did not revert, commit, or push existing changes.
- Re-read the active planning files, log schema, Phase 2-0 reference-grounding plan, and governing Tracking V3 design documents before editing.
- Before code edits, declared the file scope: `src/TrackingV3/Pose/SequentialSurfacePoseProvider.*`, `SlamSample/SlamSample.cpp`, `SlamSample/algPara.json`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`; `CMakeLists.txt` was added after the first build exposed a missing test-target dependency on `ParticleTrack`.
- Implemented a config-visible legacy particle fallback inside `SequentialSurfacePoseProvider`, with temporary `PointImage` construction kept inside the adapter boundary and old `ParticleTrack` failure detection so identity/zero-residual stdout-only failures are not accepted as valid priors.
- Added run-level logging fields for `enableLegacyParticleFallback`, legacy particle options, `poseParticle`, and `poseLastParticleResidual`. Updated `TrackingLogSchema.md` to document these fields.
- Added contract coverage for the fallback order and updated `CMakeLists.txt` so `TrackingV3ContractTest` links the legacy particle implementation files needed by the adapter.
- Verification:
  - `SlamSample/algPara.json` parsed successfully with `ConvertFrom-Json`.
  - First build exposed unresolved `ParticleTrack` symbols in `TrackingV3ContractTest`; after adding `src/Tracking/Count_one_particle_tbb.cpp` and `src/Tracking/ParticalTrack.cpp` to the contract source list, `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Controlled smoke with `enableLegacyParticleFallback=true` passed as a run but was a negative experiment: `poseParticle=29`, `accepted=126`, missing `110..175`, TSDF mesh `80843` vertices / `152488` faces / PCA `61.971 x 27.698 x 25.690`, and frame `5` still differed from legacy by about `9.161mm / 7.899deg`.
- Set `enableLegacyParticleFallback=false` in `SlamSample/algPara.json` so the latest fixed `current_v3` output is not the negative experiment, then reran V3-only smoke from the fixed output directory. `legacy_compare` was not rerun.
- Latest V3 output to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `101204` vertices / `189011` faces / PCA `60.120 x 45.701 x 30.261`; V3 world poses `163`, common with legacy `149`, first split remains frame `5`.
- Removed root-level smoke artifacts from the accidental run that used the repository root as working directory.
- Mechanically normalized `SlamSample/algPara.json` to LF to match the repo `.gitattributes` policy.
- Final local checks for this slice: `git diff --check` passed, and `git ls-files --eol SlamSample\algPara.json` reports `i/lf w/lf attr/text eol=lf`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed. The next C++ target should move the legacy/projective idea to the selected reference / `FineAligner` boundary rather than the previous-raw-frame sequential prior.

## 2026-05-21 Stage 139 Recovery Flag And Ordered Reference Cleanup

- Continued from the active Stage 139 handoff with required `superpowers` skills, `planning-with-files-zht`, and `cpp-pro` in use.
- Checked `git status --short` before editing; the worktree remained dirty with existing Tracking V3 C++ and planning-file changes. No existing changes were reverted, committed, or pushed.
- Implemented validator-to-fusion recovery flag propagation:
  - `src/TrackingV3/TrackingTypes.h` adds `TrackingDecision::largeUpdateRecoveryUsed`.
  - `src/TrackingV3/Validate/SurfacePoseValidator.cpp` sets the decision flag when grounded/PCL large-update recovery is accepted.
  - `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp` uses the decision flag for `SurfaceMapIntegrationRequest::alignmentLargeUpdateRecovery`.
  - `tests/TrackingV3ContractTest.cpp` covers validator and fusion eligibility propagation.
- Verification for the recovery flag slice:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - V3-only `0..400 step=2` smoke passed in fixed `current_v3`; `legacy_compare` was not rerun.
  - Result: fusion eligibility `skipped=0`, `integrated=163`; frame `106` entered TSDF fusion, but the world-pose break `107..136` remained.
- Implemented selected ordered-reference cleanup:
  - `src/TrackingV3/Align/PriorPoseFineAligner.cpp` no longer implicitly uses `lastAcceptedFrame` for ordered/projective alignment unless the selected reference explicitly provides an ordered reference.
  - `src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp` attaches `lastAcceptedFrame` / `lastAcceptedPose` as an ordered reference only when a guide-frame reference is selected.
  - `tests/TrackingV3ContractTest.cpp` now asserts that point-map fallback does not secretly run `legacyProjective` through stale `lastAcceptedFrame`.
- Verification for the ordered-reference slice:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - V3-only smoke passed.
  - Result: point-map frames no longer report `legacyProjectiveUsed=1`; the remaining `107..136` break is now exposed as real point-map correspondence weakness.
- Implemented deferred TSDF rescue semantics in `src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp` and contract coverage in `tests/TrackingV3ContractTest.cpp`.
- Verification for deferred TSDF rescue:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
  - Default-policy V3-only smoke passed with `allowTsdfRaycastReferenceRescue=false`.
- Latest default-policy V3 smoke metrics: `historySize=162`, validator `accepted=162/rejected=39`, fusion `eligible=162/integrated=162/skipped=0`, missing world poses `1-3;11;91;100;105;107-136;188;195`, `guideFrameReference=117`, `pointMapFallback=84`, `tsdfRaycastReference=0`, `alignLegacyProjective=117`, `alignPclGicp=2`, `alignPclGicpRecovery=2`.
- Latest PLY to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `101396` vertices / `188969` faces / PCA `61.075 x 48.980 x 30.051`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed. The next likely implementation direction is a controlled TSDF/map-projective rescue experiment or a real selected ordered/projective map-to-frame reference behind the existing V3 boundaries.

## 2026-05-21 Stage 139 Pipeline Retry Probe

- Checked `git status --short` before C++ edits; the worktree was already dirty with existing Tracking V3 and planning changes. No existing changes were reverted, committed, or pushed.
- Before code edits, declared the intended file scope: `src/TrackingV3/Pipeline/BasicTrackingPipeline.h`, `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`, `SlamSample/SlamSample.cpp`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Ran a pre-change controlled V3 smoke with a generated ignored temp config `dist/tracking-v3-smoke40/algPara_tsdf_rescue.json` using `fallbackPolicy=legacyTsdfReferenceRescue`. This adopted TSDF references (`tsdfRaycastReference=43`) but still missed `107..136`, so reference-provider-level TSDF rescue alone is not sufficient.
- Implemented `BasicTrackingPipelineOptions::retryRecoverableWithTsdfRaycastReference`, JSON load support under `trackingV3.pipeline.retryRecoverableWithTsdfRaycastReference`, and a run-level `TRACKING_V3_PIPELINE_OPTIONS` summary. Added contract coverage proving an enabled pipeline can retry with `ReferenceSource::TsdfRaycast` after recoverable validation rejection and commit only the accepted retry.
- Verification:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Controlled forced-on smoke was negative: `retryRecoverableWithTsdfRaycastReference=true` expanded the missing span to `110..175`, dropped `historySize` to `127`, and produced `TrackingV3OctreeTsdfFusionMesh.ply` with `81868` vertices / `152073` faces / PCA `64.790 x 26.759 x 24.809`.
- Based on that evidence, the TSDF retry option was kept default-off and was not wired to `legacyTsdfReferenceRescue`. It remains an explicit diagnostic switch, not a recommended path.
- Rebuilt after the policy adjustment:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Refreshed the fixed `current_v3` output with the default config; `legacy_compare` was not rerun. Latest default metrics: `historySize=162`, validator `accepted=162/rejected=39`, fusion `eligible=162/integrated=162/skipped=0`, missing world poses `1-3;11;91;100;105;107-136;188;195`, `tsdfRaycastReference=0`, `guideFrameReference=117`, `pointMapFallback=84`.
- Latest PLY to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `101385` vertices / `188969` faces / PCA `61.074 x 48.980 x 30.051`.
- `git diff --check` passed.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-21 Stage 139 Grounded Gate Probe

- Re-examined the restored default output around frames `100..110`. Frame `106` is accepted but already differs from fixed legacy by about `19.336mm`, making it the most likely bad anchor before the `107..136` missing span.
- Ran one controlled smoke with `trackingV3.poseValidator.maxGroundedReferencePoseUpdateTranslationMm=9.0` in a generated ignored temp config. A first attempt used the wrong key `trackingV3.validator`; the log still showed `maxGroundedReferencePoseUpdateMm=16.000`, so that run was discarded as non-evidence.
- Re-ran with the correct key `trackingV3.poseValidator.maxGroundedReferencePoseUpdateTranslationMm=9.0`. The option took effect, but the result was negative: `historySize=91`, validator `accepted=91/rejected=110`, missing world poses expanded to `105-106;108;110-201`, and the mesh shrank to `57531` vertices / `108747` faces / PCA `56.842 x 26.920 x 22.808`.
- Restored `current_v3` with the default config afterward; `legacy_compare` was not rerun.
- Latest default output to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `101393` vertices / `188969` faces / PCA `61.075 x 48.978 x 30.051`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-21 Stage 139 Reference-Bound Particle Initialization

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, `planning-with-files-zht`, and `cpp-pro`.
- Checked `git status --short --branch` before editing. The worktree was already dirty with Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 reference-grounding plan, and the governing Tracking V3 design/review documents before editing.
- Before code edits, declared the intended file scope: `src/TrackingV3/Align/PriorPoseFineAligner.cpp`, `src/TrackingV3/Align/PriorPoseFineAligner.h`, `SlamSample/SlamSample.cpp`, `SlamSample/algPara.json`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Finished the reference-bound particle initialization slice in `PriorPoseFineAligner`: the aligner can now run legacy `ParticleTrack` against the selected ordered reference/current frame for weak priors, then feed the resulting pose into projective or map ICP refinement. `PointImage` remains temporary inside the fine-aligner adapter.
- Added JSON load support and run-level logging for `trackingV3.fineAligner.enableLegacyParticleReferenceInitialization` plus the particle-reference gates. Added pose CSV and runtime summary fields for attempted/used/failed counts, residual, and update size. The default `SlamSample/algPara.json` keeps the switch `false`.
- Verification:
  - `SlamSample/algPara.json` parsed with `ConvertFrom-Json`.
  - First build exposed an incomplete-type destructor issue for `std::unique_ptr<ParticleTrack>` in `PriorPoseFineAligner.h`; fixed by defining `~PriorPoseFineAligner()` out of line in the `.cpp`.
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed after the destructor fix.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed after the contract test was adjusted to use a sloped ordered synthetic frame that the old particle path can solve.
  - Final fresh checks passed: `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample`, `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`, and `git diff --check`.
- Controlled V3-only smoke with `enableLegacyParticleReferenceInitialization=true` was negative: `historySize=131`, fusion `integrated=130`, missing world poses expanded to `110-168`, mesh `85262` vertices / `160009` faces / PCA `60.077 x 29.022 x 24.517`. The path did execute (`alignLegacyParticleReference=22`), so the result is useful negative evidence rather than a wiring failure.
- Restored the fixed `current_v3` directory with default config afterward; `legacy_compare` was not rerun. Latest output to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `101381` vertices / `188969` faces / PCA `61.074 x 48.979 x 30.052`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-21 Stage 139 Segmented 0..400 Smoke Split

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:systematic-debugging`, and `planning-with-files-zht`.
- Checked `git status --short --branch` before running experiments. The worktree remained dirty with existing Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 reference-grounding plan, and the governing Tracking V3 design/review documents before the experiment block.
- No C++ files were modified. The only tracked edits in this block are `docs/planning/findings.md` and `docs/planning/progress.md`.
- Built the current executable with `cmake --build dist\build\x64 --config Release --target SlamSample`; the build passed.
- Ran standalone legacy and V3 smoke outputs for four source-index segments at `step=2`:
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s000_100\legacy\FinalFusionFront.ply`
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s000_100\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s101_200\legacy\FinalFusionFront.ply`
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s101_200\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s201_300\legacy\FinalFusionFront.ply`
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s201_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s301_400\legacy\FinalFusionFront.ply`
  - `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s301_400\v3\TrackingV3OctreeTsdfFusionMesh.ply`
- All eight runs exited with code `0`. A generated machine-readable summary was written to `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\segment_summary.json`.
- Main conclusion: `101..200` is locally close to legacy by mesh and RT; `201..300` is locally broken even when started fresh, with V3 accepting only `8` world poses and missing frame ids `9-50`. This localizes the main long-run fracture to the source-index range around `217..300`, rather than pure accumulated drift from `0..200`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-21 Stage 139 `s201_300` Root-Cause Pass

- Continued after user visual review of the four segment outputs. Confirmed `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `planning-with-files-zht`, and `cpp-pro` are active for the current debugging/C++ workflow.
- Checked `git status --short --branch` before further work. The worktree remained dirty with existing Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read the active planning files and inspected `s201_300` generated CSV/log outputs under `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s201_300\`.
- Compared `s201_300` against the locally healthy `s101_200` segment. The failure starts after V3 frame `9`: frame `9` selects guideFrame but is rejected as `LargeJump`; frame `10` then rejects guideFrame as consecutive-risk and falls to weak pointMap, after which V3 misses frames `10..50`.
- Inspected `TrackingFusionSurfaceMap` and identified the likely code root cause: `recordGuideFrameAccepted()` is called during reference selection, before validation/commit. A rejected guideFrame attempt can therefore consume the guide-consecutive budget and block the next frame from using guideFrame.
- Recorded the finding in `docs/planning/findings.md`. The intended C++ fix is to move guide-frame consecutive state updates to accepted-frame map integration, with a contract test proving rejected guide attempts do not poison the next reference request.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-22 Stage 139 Fine-Aligner Distance Inheritance

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `planning-with-files-zht`, and `cpp-pro`.
- Checked `git status --short --branch` before editing. The worktree was already dirty with Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 reference-grounding plan, and the governing Tracking V3 design/review documents before editing.
- Verified the guide-consecutive state update is already on the accepted integration path in current code, so the next single-variable probe targeted legacy fine ICP correspondence distance rather than repeating that fix.
- First attempt to run the `s201_300` dist5-only probe failed before launching `SlamSample` because the script treated the output directory as the repo root during path validation. The script was corrected to use explicit `D:\code\slam-refactor`.
- Built `SlamSample` successfully, then ran `s201_300` with a generated ignored config that only set `trackingV3.fineAligner.maxCorrespondenceDistanceMm=5.0` and `legacyProjectiveMaxCorrespondenceDistanceMm=5.0`. This accepted `50/50`, integrated `50/50`, and produced `D:\code\slam-refactor\dist\tracking-v3-smoke40\segments\s201_300\v3\TrackingV3OctreeTsdfFusionMesh.ply`.
- The dist5-only local mesh was `38637` vertices / `71413` faces / PCA `34.285 x 22.111 x 17.530`; RT direct comparison against the local legacy segment averaged `8.372mm / 9.667deg`, so this is a continuity fix, not final RT parity.
- Before code edits, declared the intended file scope: `SlamSample/SlamSample.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Implemented the C++ fix in `SlamSample/SlamSample.cpp`: V3 fine-aligner and legacy projective correspondence distances inherit legacy `track.icpDis[0]` by default, while explicit `trackingV3.fineAligner.*` keys still override.
- Rebuilt `SlamSample` and reran `s201_300` with default `SlamSample/algPara.json`; `TRACKING_V3_FINE_ALIGNER_OPTIONS` now reports both distances as `5.000`. Default local result accepted `50/50`, integrated `50/50`, and produced `TrackingV3OctreeTsdfFusionMesh.ply` with `38632` vertices / `71413` faces / PCA `34.285 x 22.108 x 17.531`.
- Refreshed fixed long-run V3 output under `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`; `legacy_compare` was not rerun. The latest long mesh to inspect is `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `73887` vertices / `138570` faces / PCA `58.861 x 24.980 x 22.032`.
- The long run still is not solved: `historySize=111`, validator `accepted=111/rejected=90`, fusion `integrated=111`, missing world poses include `110-177` and `195-200`. RT comparison shows the long run already has about `29mm / 15deg` direct world-pose drift by frame `95`, before entering the local `s201_300` area.
- Verification passed:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-23 Stage 139 Legacy ICP Fine-Aligner Adapter

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `planning-with-files-zht`, and `cpp-pro`.
- Checked `git status --short --branch` before editing. The worktree was already dirty with Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 reference-grounding plan, and the governing Tracking V3 design/review documents before editing.
- Before code edits, declared the intended file scope: `CMakeLists.txt`, `src/TrackingV3/Align/PriorPoseFineAligner.cpp`, `src/TrackingV3/Align/PriorPoseFineAligner.h`, `tests/TrackingV3ContractTest.cpp`, `SlamSample/SlamSample.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Fixed the WIP legacy ICP adapter build by adding `src/Tracking/getIcpMat.cpp` and `src/Tracking/IcpBaseOnCam.cpp` to `TRACKING_V3_CONTRACT_SOURCES`.
- Decoupled legacy ICP evaluation from the projective guide switch in `PriorPoseFineAligner`; `enableLegacyIcpReferenceAlignment=true` now only requires a selected ordered reference, not `enableLegacyProjectiveGuideAlignment=true`.
- Added contract coverage proving a selected ordered reference attempts legacy ICP independently of the projective switch. The synthetic frame does not satisfy old `IcpBaseOnCam` correspondence assumptions, so the contract asserts the attempted/failed diagnostic path rather than a synthetic positive adoption.
- Added run-level `alignLegacyIcpCandidate`, `alignLegacyIcp`, and `alignLegacyIcpFailed` fields to `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY` and documented them in `TrackingLogSchema.md`.
- Verification:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Controlled V3-only smoke `0..100 step=2` with generated ignored config `dist\tracking-v3-smoke40\algPara_probe_legacy_icp.json` and `enableLegacyIcpReferenceAlignment=true` passed. It generated `D:\code\slam-refactor\dist\tracking-v3-smoke40\probes\legacy_icp_s000_100\TrackingV3OctreeTsdfFusionMesh.ply`, with `25109` vertices / `47527` faces / PCA `29.974 x 25.702 x 14.718`.
- Same-code default V3-only smoke `0..100 step=2` passed for comparison. It generated `D:\code\slam-refactor\dist\tracking-v3-smoke40\probes\default_s000_100\TrackingV3OctreeTsdfFusionMesh.ply`, with `25224` vertices / `47660` faces / PCA `30.009 x 25.867 x 14.683`.
- The legacy ICP probe was negative for coverage: both default and legacy-ICP probe produced `36` world poses and the same missing set `1-3;11-12;14-15;33-40`. The path is useful as a bounded diagnostic/fallback candidate but should remain default-off.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-23 Stage 139 Raycast + Reference-Particle Rescue Policy

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `superpowers:executing-plans`, `planning-with-files-zht`, and `cpp-pro`.
- Checked `git status --short --branch` before editing. The worktree was already dirty with Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 reference-grounding plan, and the governing Tracking V3 design/review documents before editing.
- Reused the fixed legacy output under `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`; legacy was not rerun.
- Ran the existing short combined probe through RT comparison: `tsdf_particle_ref_s000_100` had `47` V3 world poses, `44` common legacy/V3 poses, average direct world-RT error `0.800mm / 1.155deg`, and no row above `5mm` or `5deg`.
- Ran a full `0..400 step=2` combined V3-only probe in `D:\code\slam-refactor\dist\tracking-v3-smoke40\probes\tsdf_particle_ref_0_400` with generated config `algPara_probe_tsdf_particle_ref_0_400.json`. The run exited `0` and generated `TrackingV3OctreeTsdfFusionMesh.ply`.
- Full combined probe metrics: `historySize=192`, fusion integrated `192`, missing world poses `1-3;11;91;100;105;143;188`, mesh `107283` vertices / `204856` faces / PCA `71.556 x 53.633 x 29.645`.
- Full combined RT comparison against fixed legacy: `175` common poses, average direct world-RT error `2.517mm / 2.652deg`, p90 `4.501mm / 4.692deg`, max `5.971mm / 5.704deg`; adjacent relative-motion comparison had no pair above `5mm` or `5deg`.
- Before code edits, declared the intended file scope: `SlamSample/SlamSample.cpp`, `SlamSample/algPara.json`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Implemented explicit `legacyRaycastParticleReferenceRescue` fallback policy in `SlamSample`: it applies deferred TSDF raycast rescue to `TrackingFusionReferenceOptions` and enables reference-bound legacy particle initialization in `PriorPoseFineAlignerOptions`. The policy keeps global TSDF adoption disabled and does not enable sequential motion-prior particle fallback.
- Updated `SlamSample/algPara.json` so the active V3 smoke path uses the explicit `trackingV3.fallbackPolicy=legacyRaycastParticleReferenceRescue` preset instead of relying on a temporary probe JSON.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed yet because the final fixed `current_v3` smoke and verification are still pending.

## 2026-05-23 Stage 139 Feedback / Particle Follow-up

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `planning-with-files-zht`, and `cpp-pro`.
- Checked `git status --short --branch` before editing. The worktree was already dirty with Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 plan, and the three governing Tracking V3 design/review documents before further C++ work.
- Compared the previous strong probe `probes\tsdf_particle_ref_0_400` with the fixed `current_v3` output around frames `100..134`. The remaining direct RT jump now starts at frame `111`, while adjacent relative-motion after that point is mostly close to legacy.
- Tested two C++ hypotheses and reverted both after evidence:
  - A fresh `ParticleTrack` per reference-bound particle attempt prevented stale residual reuse but collapsed the run to `162` world poses and a `94693`-vertex TSDF mesh.
  - Restricting raycast guide feedback to selected TSDF references collapsed the run to `101` world poses and a `55450`-vertex TSDF mesh.
- Restored the fixed `current_v3` output with the active `legacyRaycastParticleReferenceRescue` preset; `legacy_compare` was not rerun.
- Latest V3 output to inspect: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `107564` vertices / `205275` faces / PCA `72.327 x 53.442 x 29.677`.
- Latest direct world-RT comparison against fixed legacy: `175` common poses, average `2.946mm / 3.285deg`, p90 `6.107mm / 6.143deg`, max `7.617mm / 7.283deg`, first threshold hit at frame `111`.
- Verification passed after restoring the final code/output state:
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-23 Stage 139 Temporary 0..800 Expansion

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short` before work. The worktree was already dirty with existing Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, `docs/planning/task_plan.md`, `docs/planning/findings.md`, `docs/planning/progress.md`, `docs/planning/TrackingLogSchema.md`, the Phase 2-0 plan, and the three governing Tracking V3 design/review documents.
- The user temporarily expanded the smoke segment from `0..400` to `0..800`. Because the data segment changed, `legacy_compare` was legitimately refreshed instead of reused.
- No C++ algorithm files were modified in this block. The tracked updates are this progress entry and the matching 0..800 evidence in `docs/planning/findings.md`.
- The current executable was built before the run with `cmake --build dist\build\x64 --config Release --target SlamSample`.
- Cleared and reused fixed output directories:
  - V3: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
  - legacy: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`
- Ran legacy `0..800 step=2` with mesh export into `legacy_compare`. Main output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare\FinalFusionFront.ply`, `142873` vertices / `274167` faces / PCA `70.035 x 54.005 x 34.945`.
- Ran V3 `0..800 step=2` with active `legacyRaycastParticleReferenceRescue` into `current_v3`. Main output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `171443` vertices / `324215` faces / PCA `73.089 x 53.539 x 35.872`.
- World-RT comparison found `313` common accepted poses. Direct same-frame error averaged `9.112mm / 7.018deg`, with first `>5mm or >5deg` at frame `111` / sourceIndex `220`. Adjacent relative-motion comparison averaged `0.370mm / 0.283deg`, but had `4` adjacent pairs above the threshold.
- The new expanded-run gap is V3 missing `276..320` and `322..329`; legacy misses only a shorter overlapping span plus scattered rows. This is the next likely long-segment target if work continues on `0..800`.
- Stage 139 remains `in_progress`; `docs/planning/task_plan.md` was not changed.

## 2026-05-26 Phase 2 Closure Start

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short` before editing. The worktree was already dirty with existing Tracking V3 C++ and planning changes; no existing changes were reverted, committed, or pushed.
- Re-read active planning files and the governing Tracking V3 design documents before updating planning state.
- Before editing, declared the intended file scope: `docs/planning/task_plan.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Updated `docs/planning/task_plan.md` so Stage 139-142 are closed as the Phase 2 grounding/baseline sequence, Stage 143 is now `in_progress` for Phase 2 baseline closure, and Stage 144/145 are pending Phase 3 plugin prework entries.
- Updated `docs/planning/findings.md` with the Phase 2 closure decision: current V3 has continuous TSDF fusion and explicit fallback/preset boundaries, but still has larger world-RT drift than legacy and must carry frame `111` plus `276..320` / `322..329` as Phase 3 regression windows.
- No C++ files were modified in this closure-start step.

## 2026-05-26 Phase 2 Closure Executed

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short --branch` before editing; the worktree was already dirty with existing Tracking V3 C++ and planning/archive changes. No existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the Phase 2-0 plan, and the three governing Tracking V3 design/review documents before editing.
- Rechecked fixed output artifacts under `dist/tracking-v3-smoke40/current_v3` and `dist/tracking-v3-smoke40/legacy_compare`, including current V3/legacy PLY presence and run-level summary log lines.
- Recomputed the `0..800` world-RT comparison from `TrackingV3WorldPoseDiagnostics.csv` and `LegacyWorldPoseDiagnostics.csv`: `313` common accepted poses, direct average `9.112mm / 7.018deg`, first threshold hit frame `111` / sourceIndex `220`, V3 missing spans include `276..320` and `322..329`.
- Before edits, declared the intended file scope: `docs/planning/2026-05-26-tracking-v3-phase2-baseline-closure.md`, `docs/planning/task_plan.md`, `docs/planning/findings.md`, and `docs/planning/progress.md`.
- Created `docs/planning/2026-05-26-tracking-v3-phase2-baseline-closure.md` to freeze the Phase 2 baseline, record residual RT windows, and define Phase 3 entry rules.
- Updated `docs/planning/task_plan.md`: Stage 143 is now `complete`; Stage 144/145 remain pending Phase 3 plugin prework.
- Updated `docs/planning/findings.md` with the closure artifact summary.
- No C++ algorithm code, runtime config, generated PLY, or fixed legacy output was modified in this closure step.

## 2026-05-26 Stage 144 Phase 3 Start

- Continued with required skills loaded and in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:verification-before-completion`, and `planning-with-files-zht`; `systematic-debugging` is loaded for any later build/test/runtime failure.
- Checked `git status --short --branch` before work. The worktree was already dirty with Tracking V3 C++ and planning/archive changes plus untracked active planning files; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the aggressive refactor plan, overview design, architecture review, Phase 2 reference-grounding plan, and Phase 2 baseline closure before code reading.
- Stage 144 is now `in_progress`. The scope is a diagnostic `LkMotionPrior` candidate behind `MotionPriorEstimator`, default-off unless explicitly enabled through JSON/config, coexisting with the active `legacyRaycastParticleReferenceRescue` bridge baseline.
- Fixed-output and validation boundary remains unchanged: do not refresh `legacy_compare` unless the data segment, legacy code, runtime config, or comparison contract changes; if real smoke is run, reuse `dist/tracking-v3-smoke40/current_v3` and produce PLY only.

## 2026-05-26 Stage 144 LK Diagnostic Prior Implementation

- Read current `MotionPriorEstimator`, `SequentialMotionPriorEstimator`, `SurfacePoseProvider`, `SequentialSurfacePoseProvider`, `BasicTrackingPipeline`, `SlamSample` Tracking V3 config loading, and `TrackingLogSchema.md` before implementation.
- Before code edits, declared the intended file scope: `src/TrackingV3/Prior/LkMotionPriorEstimator.*`, `src/TrackingV3/Prior/DiagnosticMotionPriorEstimator.*`, `CMakeLists.txt`, `SlamSample/SlamSample.cpp`, `SlamSample/algPara.json`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and this progress file.
- Added `LkMotionPriorEstimator` as a diagnostic `MotionPriorEstimator` plugin. It reuses the existing LK pose-provider implementation, records only real `MotionPriorSource::Lk` output as an LK candidate, and treats provider fallbacks as diagnostic failures.
- Added `DiagnosticMotionPriorEstimator` to append the diagnostic LK candidate behind the existing `SequentialMotionPriorEstimator` primary prior. Default diagnostic mode sets LK candidate confidence to `0`, so it cannot silently become the selected coarse prior.
- Wired `SlamSample` config/logging for `enableDiagnosticLkCandidate` and `adoptDiagnosticLkCandidate`, added `TrackingV3MotionPriorDiagnostics.csv`, and kept `SlamSample/algPara.json` default-off.
- Added contract coverage that proves a diagnostic-only LK candidate is emitted but remains non-usable, while the primary constant-velocity prior remains the selected initializer source.
- Verification passed:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check`
- Build emitted only existing third-party PCL/Boost CMake policy developer warnings. No real-data smoke was run in this implementation block, and `legacy_compare` was not refreshed.
- Stage 144 is complete. Stage 145 remains pending for later GICP / robust ICP candidate evaluation against grounded selected references only.

## 2026-05-26 Stage 145 Grounded GICP Candidate Boundary

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `planning-with-files-zht`, and `cpp-pro`; `verification-before-completion` is loaded for final checks, and `systematic-debugging` remains the required path for any build/test failure.
- Checked `git status --short --branch` before work. The worktree was already dirty with Tracking V3 C++ and planning/archive changes; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the aggressive refactor plan, overview design, architecture review, Phase 2 reference-grounding plan, and Phase 2 baseline closure before code reading.
- Read `PriorPoseFineAligner`, `AlignmentTypes`, `ReferenceTypes`, `TrackingFusionSurfaceMap`, `BasicTrackingPipeline`, `SlamSample` fine-aligner config/logging, and `TrackingV3ContractTest` around existing PCL/GICP coverage.
- Before code edits, declared the intended file scope: `src/TrackingV3/Align/AlignmentTypes.h`, `src/TrackingV3/Align/PriorPoseFineAligner.h`, `src/TrackingV3/Align/PriorPoseFineAligner.cpp`, `SlamSample/SlamSample.cpp`, `SlamSample/algPara.json`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, this progress file, and `docs/planning/task_plan.md`.
- Implemented `pclGicpRequireGroundedReference=true` as the default FineAligner boundary. PCL/GICP now skips raw point-map fallback references and records `UngroundedReference` / `alignPclGicpRejectUngrounded` instead of evaluating a blind point-set candidate.
- Added contract coverage proving ungrounded point-map alignment still uses internal ICP but does not attempt PCL/GICP, while the same request marked as grounded still evaluates the PCL/GICP diagnostic candidate.
- Verification passed:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
  - `git diff --check`
- No real-data smoke was run in this block, no PLY comparison image was generated, and `legacy_compare` was not refreshed.
- Stage 145 is complete. The grounded-only GICP boundary remains diagnostic/default-safe under the active `legacyRaycastParticleReferenceRescue` baseline.

## 2026-05-26 Stage 145 Data Smoke Follow-up

- Continued in Chinese per user request and kept the required skills in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:verification-before-completion`, `planning-with-files-zht`, and `systematic-debugging` for any failure. No build/test failure occurred in this follow-up.
- Checked `git status --short --branch` before running data. The worktree was already dirty; no existing changes were reverted, committed, or pushed.
- Reused fixed paths and did not refresh legacy:
  - V3 output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
  - legacy reference: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`
- Safely cleared only `current_v3` after resolving the absolute cleanup path. `legacy_compare` remained unchanged.
- Ran real-data V3 smoke:
  - command: `D:\code\slam-refactor\dist\bin\Release\SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 800 D:\code\slam-refactor\SlamSample\algPara.json v3-smoke stage145_v3_0_800_data 300000`
  - environment: `SLAM_SAMPLE_EXPORT_MESH=1`, `SLAM_SAMPLE_ENABLE_VTK=0`, `SLAM_SAMPLE_PRINT_PARAMS=0`
  - exit code: `0`
- Generated V3 PLY/diagnostics only. No point-cloud comparison image was generated.
- Main V3 output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`, `158864` vertices / `298136` faces / PCA `74.298 x 57.390 x 35.458`.
- Run summaries: `historySize=286`, validator `accepted=286/rejected=115`, fusion `eligible=286/integrated=286/skipped=0`, `alignPclGicpCandidate=17`, `alignPclGicp=0`, `alignPclGicpRecovery=0`, `alignPclGicpRejectUngrounded=42`.
- V3 world poses: `286/401`, missing `1-3;11;91;100;105;143;188;239;261-262;276-293;312-317;323-401`.
- Direct world-RT comparison against fixed legacy: `274` common poses, average `5.455mm / 7.166deg`, median `5.022mm / 5.115deg`, p90 `8.410mm / 23.109deg`, max `29.746mm / 42.200deg`, first threshold hit frame `111` / sourceIndex `220` at `4.869mm / 5.829deg`.
- Relative-motion comparison: `273` adjacent common pairs, average `0.703mm / 0.621deg`, first threshold hit `254 -> 255` at `5.276mm / 21.647deg`; carried pair `256 -> 257` is `0.205mm / 0.000deg`, while cross-hole `275 -> 294` remains large at `20.881mm / 12.016deg`.
- Data-smoke conclusion: Stage 145's grounded-only GICP boundary is active and prevents blind point-map GICP, but the current 0..800 result is not an accuracy/coverage improvement and should not be promoted beyond diagnostic candidate status.

## 2026-05-26 Stage 146 Regression Diagnosis Start

- Continued after commit `fe7c2bb65445fd70c0169f174c2fc1abc6cfe043`; user manually deleted the local `src/TrackingV3.rar` package.
- Checked `git status --short --branch` before work: the worktree is clean.
- Re-read `AGENTS.md`, active planning files, and the latest Stage 145 findings/progress.
- Stage 146 is now `in_progress`. Scope is diagnostic-only first: explain the Stage 145 `0..800` V3 regression (`286/401` world poses, `323..401` tail loss, shifted relative break windows) from existing `TrackingV3*Diagnostics.csv` and logs before proposing code changes.

## 2026-05-26 Stage 146 Regression Diagnosis Complete

- Rechecked `git status --short --branch` before continuing: only the planning files changed during this diagnostic block; `src/TrackingV3.rar` is absent and was not restored.
- Used `superpowers:systematic-debugging` for root-cause investigation and `superpowers:executing-plans` with `planning-with-files-zht`; no C++ behavior changes were made.
- Parsed existing `TrackingV3PoseDiagnostics.csv`, `TrackingV3ReferenceDiagnostics.csv`, `TrackingV3WorldPoseDiagnostics.csv`, and fixed `LegacyWorldPoseDiagnostics.csv`. `legacy_compare` was not refreshed and no comparison image was generated.
- Key evidence:
  - `pclGicpDecision=10` has `42` rows: `26;35;39;43;110-111;167;171;174;280-293;312-318;320;337;345-351;399-401`.
  - `276-293`: V3 misses `18` rows, legacy misses `278-293`; frames `280-293` are raw `pointMap` fallback with GICP skipped as ungrounded.
  - `312-317`: all selected `pointMap`, all skipped GICP as ungrounded; legacy still accepts `312-316`.
  - Accepted frames `318..322` are not a clean recovery: direct world-RT reaches about `26.4..29.7mm` and `32.7..42.2deg`, and `321 -> 322` relative error is `13.287mm / 13.025deg`.
  - Tail `323..401` begins after the bad frame-322 anchor. Frames `323-325` and `328-329` pass visible pose gates but are rejected, which points to the hidden low-valid-point frame gate because the run-level validator summary has `lowFrameQuality=24`, `lowFramePoints=24`, and `unstable=0`.
- Stage 146 conclusion: the regression is not a fusion admission failure. Stage 145's grounded-only GICP boundary removed prior blind point-map rescue, exposing bad-anchor recovery around `276..322` and a diagnostic gap where pre-ReLOC validator reasons / frame valid point counts are not exported per frame.
- Updated `docs/planning/findings.md` with the detailed Stage 146 evidence.
- Next suggested stage: add diagnostic-only fields for pre-ReLOC validator reason, frame valid point count/ratio, and last accepted frame/source context, then rerun V3-only `0..800` in `current_v3` without refreshing legacy.

## 2026-05-26 Stage 147 Diagnostic Field Implementation

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short --branch` before work. The worktree already had Stage 147 C++ and planning edits; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the aggressive refactor plan, overview design, architecture review, Phase 2 reference-grounding plan, and Phase 2 baseline closure before continuing.
- Implemented diagnostic-only frame-summary fields in the V3 pipeline and CSV export:
  - pre-ReLOC decision type/reason;
  - frame quality status/reason plus valid point count, total point count, and valid ratio;
  - last accepted pose validity, frame id, prior source, and reference source.
- Updated `TrackingV3ContractTest` to cover preservation of a pre-ReLOC `HighResidual` reason after final `RelocFailed`, frame quality count/ratio export, and last-accepted context propagation to the next frame.
- Verification already passed after the C++ changes:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample`
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
- No ReLOC internals were modified, no behavior toggle was changed, and `legacy_compare` was not refreshed.

## 2026-05-26 Stage 147 V3-Only Data Smoke

- Reused fixed output paths and generated V3 artifacts only under `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`; no point-cloud comparison image was generated.
- Current run tag: `stage147_v3_0_800_repeat`; command used `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 800 D:\code\slam-refactor\SlamSample\algPara.json v3-smoke stage147_v3_0_800_repeat 300000` with mesh export enabled and VTK/parameter printing disabled.
- Main V3 mesh: `TrackingV3OctreeTsdfFusionMesh.ply`, `183833` vertices / `347575` faces / PCA `79.418 x 56.630 x 36.747`.
- Runtime summary: `historySize=329`, validator `accepted=329/rejected=72`, fusion `eligible=329/integrated=329/skipped=0`.
- World poses: `329/401`, missing `1-3;11;91;100;105;143;188;239;261;276-330;358;365;398-401`.
- `TrackingV3PoseDiagnostics.csv` has `107` columns and includes all Stage 147 fields. Pre-ReLOC reason distribution is `Accepted=329`, `LowOverlap=2`, `HighResidual=35`, `LargeJump=11`, `FrameQualityLow=24`; final post-ReLOC reason distribution is only `Accepted=329` and `RelocFailed=72`.
- The new fields confirm that `323-329` are low-valid-point rejections before ReLOC (`FrameQualityLow`, valid points roughly `27397..42216`, below the `50000` gate), while `276..330` as a whole also contains high-residual and large-jump failures from stale last accepted frame `275`.
- Direct world-RT against fixed legacy: `314` common poses, average `18.088mm / 17.642deg`, median `5.811mm / 5.857deg`, p90 `74.423mm / 70.550deg`, max `80.176mm / 72.971deg`, first threshold hit frame `111` / sourceIndex `220` (`5.290mm / 6.370deg`).
- Adjacent common-pair comparison: `292` pairs, average `0.404mm / 0.264deg`, first threshold hit `254 -> 255` / sourceIndex `508` (`14.423mm / 10.862deg`). The current cross-hole common jump is `275 -> 331` at about `68.346mm / 54.994deg`.
- Repeat-run note: another Stage 147 run with the same intended config was observed at `335/401` poses, while the current artifact is `329/401`. This is nondeterminism/legacy-particle/runtime-path evidence, not proof that the diagnostic fields improved or worsened tracking.
- Updated `docs/planning/findings.md`, `docs/planning/progress.md`, and `docs/planning/task_plan.md`; Stage 147 is complete and Stage 148 is pending.

## 2026-05-27 Stage 148 Start

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short --branch` before work. The worktree already has Stage 147 C++ and planning edits; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the aggressive refactor plan, overview design, architecture review, Phase 2 reference-grounding plan, and Phase 2 baseline closure before continuing.
- Stage 148 is now `in_progress`. The scope is evidence-first: separate repeat-run variability from real reference/pose-arbitration behavior, inspect the bad-tail restart after the long `276..330` hole, and only then choose a bounded fix. Blind point-map GICP remains disallowed.

## 2026-05-27 Stage 148 Bad Tail Restart Diagnosis

- Reconfirmed the required skills are loaded and in use after context handoff: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Rechecked `git status --short --branch`: the worktree still has the expected Stage 147/148 edits and no changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the aggressive refactor plan, overview design, architecture review, Phase 2 reference-grounding plan, and Phase 2 baseline closure before continuing.
- Parsed the current fixed V3 output under `dist/tracking-v3-smoke40/current_v3` and reused fixed `legacy_compare`; no legacy rerun and no comparison image were generated.
- Key diagnosis: frame `331` restarts the tail from stale frame `275` using raw `pointMap` fallback. It passes existing validator gates because its `init->refined` update is only about `4.383mm`, but the final refined pose is about `23.343mm / 18.485deg` from the last accepted pose. Direct world-RT jumps to about `69.625mm / 72.805deg`.
- Chosen implementation direction: add a bounded, config-visible ungrounded-reference step-from-last-accepted guard in the validator. This targets stale point-map restarts and does not re-enable blind point-map GICP or change ReLOC internals.

## 2026-05-27 Stage 148 Guard Implementation And Smoke

- Modified files in this implementation block:
  - `src/TrackingV3/Validate/ValidationTypes.h`
  - `src/TrackingV3/Validate/SurfacePoseValidator.h`
  - `src/TrackingV3/Validate/SurfacePoseValidator.cpp`
  - `src/TrackingV3/Pipeline/BasicTrackingPipeline.h`
  - `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
  - `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
  - `SlamSample/SlamSample.cpp`
  - `SlamSample/algPara.json`
  - `tests/TrackingV3ContractTest.cpp`
  - `docs/planning/TrackingLogSchema.md`
  - `docs/planning/findings.md`
  - `docs/planning/progress.md`
  - `docs/planning/task_plan.md`
- Added validator options and run summaries for ungrounded-reference step-from-last-accepted and generic stale accepted-pose restart guards.
- Propagated `lastAcceptedFrameId`, `lastAcceptedPriorSource`, and `lastAcceptedReferenceSource` through `BasicTrackingPipeline` frame summaries so stale-anchor diagnostics are preserved in `TrackingV3PoseDiagnostics.csv`.
- Added contract coverage for:
  - adjacent ungrounded step remaining accepted while stale ungrounded restart is rejected;
  - grounded/reference-supported long-hole restart rejected by the generic stale accepted-pose guard;
  - frame summary last-accepted context and pre-ReLOC decision export.
- Real-data smoke note: one early run was accidentally launched from the repo root, so generated `TrackingV3*` artifacts and the matching log initially landed outside `current_v3`; those artifacts were moved into `current_v3`, and later reruns used `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3` as the working directory. `legacy_compare` was not refreshed.
- Final real-data smoke:
  - cwd: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
  - command: `D:\code\slam-refactor\dist\bin\Release\SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 800 D:\code\slam-refactor\SlamSample\algPara.json v3-smoke stage148_v3_0_800_stale_restart_rot015 300000`
  - env: `SLAM_SAMPLE_EXPORT_MESH=1`, `SLAM_SAMPLE_ENABLE_VTK=0`, `SLAM_SAMPLE_PRINT_PARAMS=0`
  - tag: `stage148_v3_0_800_stale_restart_rot015`
- Final smoke output:
  - V3 mesh `TrackingV3OctreeTsdfFusionMesh.ply`: `126350` vertices / `240735` faces / PCA `72.988 x 53.294 x 35.854`.
  - V3 world poses: `247/401`, missing `1-3;11;91;100;105;143;188;239;258-401`.
  - Fusion: `evaluated=247`, `eligible=247`, `integrated=247`, `skipped=0`.
  - Validator: `accepted=247`, `rejected=154`, `highResidual=57`, `largeJump=71`, `staleAcceptedPoseRestart=3`, `lowFrameQuality=24`, `lowFramePoints=24`.
  - Direct world-RT vs fixed legacy: `237` common poses, average `4.525mm / 4.045deg`, median `5.168mm / 5.538deg`, p90 `8.276mm / 6.413deg`, max `25.754mm / 17.669deg`, first threshold hit frame `111` / sourceIndex `220` at `5.311mm / 6.392deg`.
  - Adjacent common pairs: `221`, average `0.326mm / 0.271deg`, first threshold hit `254 -> 255` at `7.058mm / 20.263deg`.
- Interpretation: Stage 148 prevents a wrong pose island after the long hole, but it does not solve recovery. Coverage drops to `247/401` because the bad `258..401` tail is now rejected instead of accepted under a wrong anchor.

## 2026-05-27 Stage 148 Final Verification

- Fresh build passed:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample`
- Fresh contract test passed with exit code `0`:
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe`
- A PowerShell scratch script for RT comparison was attempted and rejected because its scalar conversion helper received arrays; its output was ignored. The current RT figures above were recomputed from the fixed CSVs with a corrected Node read-only script.

## 2026-05-27 Stage 149 Start

- Continued with required skills loaded and in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Checked `git status --short --branch` before work. The worktree already has expected Stage 147/148 Tracking V3 edits; no existing changes were reverted, committed, or pushed.
- Re-read `AGENTS.md`, active planning files, `TrackingLogSchema.md`, the aggressive refactor plan, overview design, architecture review, Phase 2 reference-grounding plan, and Phase 2 baseline closure before continuing.
- Stage 149 is now `in_progress`. Scope is evidence-first: inspect the current Stage 148 fixed-output CSV/log evidence around the `258..401` tail loss, then design a bounded grounded recovery / restart path without relaxing stale restart guards or re-enabling blind point-map GICP.

## 2026-05-27 Stage 149 Bounded Guide Restart Implementation

- Parsed the Stage 148 `TrackingV3PoseDiagnostics.csv`, `TrackingV3ReferenceDiagnostics.csv`, `TrackingV3WorldPoseDiagnostics.csv`, and fixed `LegacyWorldPoseDiagnostics.csv` before changing code. No legacy output was refreshed and no comparison image was generated.
- Key evidence: after frame `257`, guide/map-projective references are risk-rejected at a predicted `6.002mm / 0.0768rad` step, while selected TSDF/point-map candidates either produce high residuals or large/stale pose jumps. Candidate-vs-legacy checks show the rejected TSDF candidates are not safe enough to accept by relaxing the validator guard.
- Before code edits, declared the intended file scope: `src/TrackingV3/Map/TrackingFusionSurfaceMap.*`, `SlamSample/SlamSample.cpp`, `SlamSample/algPara.json`, `tests/TrackingV3ContractTest.cpp`, `docs/planning/TrackingLogSchema.md`, `docs/planning/findings.md`, and this progress file.
- Implemented a config-visible `guideFrame` stale restart recovery gate. It can reopen guide-frame reference evaluation after a long frame gap when the predicted pose remains within bounded restart step thresholds; the final refined pose still goes through the existing stale accepted-pose validator guard.
- Added `guideStaleRestartRecovery` diagnostics to `TrackingV3ReferenceDiagnostics.csv` and run-level `TRACKING_V3_REFERENCE_SUMMARY`, plus contract coverage for allowing bounded long-gap guide reference evaluation while still rejecting an excessive restart step.

## 2026-05-27 Stage 149 Data Smoke And Negative Promotion Decision

- Continued with required skills in use: `superpowers:using-superpowers`, `superpowers:executing-plans`, `superpowers:systematic-debugging`, `superpowers:verification-before-completion`, and `planning-with-files-zht`.
- Rechecked `git status --short --branch`; the worktree remains dirty with expected Tracking V3 and planning edits. No existing changes were reverted, committed, or pushed.
- Ran targeted verification before data:
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` passed.
  - `D:\code\slam-refactor\dist\bin\Release\TrackingV3ContractTest.exe` passed.
- Reused fixed outputs and cleared only `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3` after verifying the absolute path. `legacy_compare` was not refreshed and no point-cloud comparison image was generated.
- First Stage 149 data run:
  - tag: `stage149_v3_0_800_guide_stale_restart`
  - result: `297/401` V3 world poses, missing `1-3;11;91;100;105;143;188;239;261;276-361;363;365;392;398-401`
  - mesh: `157734` vertices / `300210` faces / PCA `72.731 x 53.654 x 35.319`
  - reference summary: `guideStaleRestartRecovery=0`, `guideRejectConsecutive=136`
  - direct world-RT: `283` common poses, average `11.009mm / 9.688deg`, first threshold hit frame `111` / sourceIndex `220` at `4.990mm / 6.002deg`
  - tail diagnosis: accepted tail `362..397` was wrong against legacy, averaging about `63.334mm / 54.933deg`; cross-hole pair `275 -> 362` was `72.818mm / 53.601deg`.
- Systematic debugging conclusion from the first run: the new gate did not fire because the long-hole guide risk was `ConsecutiveRejected`, not `PoseStepRejected`. All `80` long-gap rows with bounded guide step were still risk-rejected by the consecutive guide limit.
- Before the follow-up code edit, declared the file scope: `src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`, `tests/TrackingV3ContractTest.cpp`, and planning/config files.
- Extended the bounded stale guide restart gate to also bypass the guide consecutive-limit rejection after a long frame gap, still without relaxing fusion-risk or final validator guards. Added contract coverage for this case.
- Rebuilt and reran `TrackingV3ContractTest.exe`; both passed before the second data smoke.
- Second Stage 149 data run:
  - tag: `stage149_v3_0_800_guide_stale_consecutive_restart`
  - result: `261/401` V3 world poses, missing `1-3;11;91;100;105;143;188;191;214-215;239;261;263;276-397;399-401`
  - mesh: `141940` vertices / `269093` faces / PCA `73.277 x 58.316 x 35.886`
  - fusion: `evaluated=261`, `eligible=260`, `integrated=260`, `skipped=1` at frame `398`
  - reference summary: `guideFrameReference=233`, `guideStaleRestartRecovery=0`, `guideRejectConsecutive=45`
  - direct world-RT: `250` common poses, average `4.863mm / 5.311deg`, first threshold hit frame `111` / sourceIndex `220` at `4.846mm / 5.841deg`
  - remaining bad commit: frame `398` was accepted but wrong (`83.195mm / 63.709deg` from legacy) and skipped by fusion; this is not a valid recovery.
- Promotion decision: keep the code path and contract tests as explicit diagnostic infrastructure, but do not enable it by default. `SlamSample/algPara.json` now sets `trackingV3.reference.allowGuideFrameStaleRestartRecovery=false`.
- Stage 149 is a negative/diagnostic candidate result: it does not solve long-hole recovery and should not be interpreted as tracking improvement. Next stage should inspect stale stationary/no-motion commits after long holes rather than relaxing guide/reference gates or re-enabling blind point-map GICP.
