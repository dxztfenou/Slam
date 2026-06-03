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
