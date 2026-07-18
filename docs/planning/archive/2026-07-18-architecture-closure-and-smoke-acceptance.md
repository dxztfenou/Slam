# Tracking V3 architecture closure and smoke acceptance summary

Date: 2026-07-18

This archive note summarizes the active `progress.md` content before sealing the
Tracking V3 architecture replacement campaign state. The live `progress.md`
should stay short after this point.

## Scope

- Repository: `D:\code\slam-refactor`
- HEAD during closure: `c7886a358726da7b262524d38bcc9fb20522e474`
- No commit was made during the closure work.
- Existing dirty worktree was preserved; `manual_replace/` remains excluded.

## Architecture Closure

- Phase 1 source evidence: `SlamInterface` RAII-owns `TrackingV3Runtime`; no
  global `SlamInterface*` registry was found; `SlamInterface` and `SlamSample`
  share `TrackingV3ConfigLoader` and `TrackingV3SessionFactory`; runtime and
  sample input use owner-backed frames; retained-frame fallback deep-copy was
  removed/refused.
- Phase 2 source evidence: `AcceptedFrameCommitCoordinator::commitOwned()` is
  the accepted transaction boundary; critical tracking-map and motion-history
  projections gate publication; recovery/output projections consume
  `AcceptedFrameStore` records by commit ordinal; degraded records remain
  unpublished until explicit replay succeeds.
- Phase 3 source evidence: `TrackingModeStateMachine`, `AttemptPlanner`,
  `AttemptExecutor`, `CandidateSelector`,
  `TrackingAttemptOrchestrationWorkflow`, transaction, scheduler, publication,
  and rejected-frame workflows own production policy; `BasicTrackingPipeline`
  remains sequencing glue rather than the hidden workflow owner.
- Phase 4 source evidence: motion/fine/ReLOC adapters return candidate facts;
  selected workflow winner and accepted recovery outcome are owned by
  workflow-level selection/recovery components.
- Phase 5 source evidence: resident CUDA map update/reference/output is
  expressed through `TrackingResidentMapBackend` and
  `CudaResidentTrackingMapBackend`; direct `CudaTsdfSurfaceState` usage is
  confined to backend internals, config/options, composition ownership, or
  stats logging.
- Phase 6 source evidence: final audit and observability wording were updated;
  build/contract gates passed on this worktree.

## Verification

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` passed.
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` passed.
- `dist\bin\Release\TrackingV3ContractTest.exe` passed.
- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --parallel 1 -- /p:CL_MPCount=1` passed.
- `dist\bin\Release\SlamInterfacePublicApiContract.exe` passed.
- `git diff --check` passed for the edited planning/source subsets, with only
  CRLF warnings.

## Accepted Smoke

The user reviewed and accepted the V3 PLY:

`D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`

Smoke case:

- Dataset: `D:\Data\output260128_CastModel_bareEquip_02\Lower`
- Range: `201..500`
- V3 mode: `v3-smoke`
- Legacy mode: `finish`

Smoke result:

- V3 world poses: `296/300`
- Legacy world poses: `273/300`
- Common valid frames: `272`
- Direct RT mean/p95/max: `0.758570 / 1.409388 / 1.769339 mm`,
  `0.515587 / 0.850219 / 1.763566 deg`
- Adjacent source-index relative RT mean/p95/max:
  `0.218949 / 0.669257 / 1.746371 mm`,
  `0.106912 / 0.484560 / 2.033429 deg`
- Only threshold hit: `97->98 sourceIndex=298`, rotation `2.033429 deg` with
  translation `0.891882 mm`; this is a small rotation exceedance, not a new
  translation branch split.
- V3 mesh: `72381` vertices, `138941` faces,
  PCA bbox `66.785x29.864x28.341 mm`
- Legacy mesh: `71371` vertices, `137381` faces,
  PCA bbox `65.028x29.957x25.930 mm`
- Legacy diagnosis: `ICP_METRIC attempted=299 success=275`, all
  `initSource=particle`, `RELOC_METRIC=0`; this is not a ReLOC rescue segment.

Artifacts:

- `dist/tracking-v3-smoke40/current_v3/TrackingV3WorldPoseDiagnostics.csv`
- `dist/tracking-v3-smoke40/legacy_compare/LegacyWorldPoseDiagnostics.csv`
- `dist/tracking-v3-smoke40/analysis/smoke_bareEquip02_lower_201_500_summary.md`
- `dist/tracking-v3-smoke40/analysis/smoke_bareEquip02_lower_201_500_direct_error.png`
- `dist/tracking-v3-smoke40/analysis/smoke_bareEquip02_lower_201_500_relative_error.png`
- `dist/tracking-v3-smoke40/analysis/smoke_bareEquip02_lower_201_500_trajectory3d.png`

## Current Control Decision

- Do not invent Phase 7/8/9. The architecture replacement campaign is now
  source-evidenced and smoke-accepted for this representative row.
- The old "current immediate blocker: transaction accounting migration" is
  closed and must not remain the active queue entry.
- The next work should be delivery sealing or focused risk validation, not new
  architecture refactor:
  1. keep docs compact and source-of-truth aligned;
  2. optionally run three focused historical risk rows if replacement readiness
     needs more evidence;
  3. prepare a reviewed backup/formal commit only when explicitly requested.
