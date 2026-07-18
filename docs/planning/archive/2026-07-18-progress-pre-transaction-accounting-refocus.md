# Tracking V3 Progress Archive Before Transaction Accounting Refocus

Date: 2026-07-18

This archive summarizes the previously overgrown `docs/planning/progress.md`
before resuming the immediate accepted-frame transaction-accounting blocker.

## Current Control State

- The 2026-07-13 architecture review reopened completion judgment. Old Phase
  complete labels, build logs, and contract passes are implementation history,
  not final architecture proof.
- The 2026-07-18 remaining-work breakdown is the active queue for all further
  implementation.
- The immediate hard stop is the unverified accepted-frame transaction-accounting
  migration around `AcceptedFrameTransactionWorkflow` and
  `BasicTrackingPipeline`.
- `progress.md` had grown to 856 lines and mixed historical stage evidence,
  architecture audit notes, validation logs, and next-step instructions. It was
  slimmed back to current state plus the hard stop.

## Retained Architecture Findings

- `SlamInterface` has been moved toward RAII ownership of `TrackingV3Runtime`,
  with direct runtime internals access removed from the interface layer in the
  previously recorded source state.
- `TrackingSession` owns the pipeline, `AcceptedFrameStore`, and
  `AcceptedFrameCommitCoordinator`.
- `FrameHandle` / `FrameStorage` are the intended immutable frame ownership
  path; retained frames require owner-backed payloads instead of silent deep-copy
  fallback.
- `AcceptedFrameStore` / `AcceptedFrameCommitCoordinator` provide the critical
  projection barrier and degraded replay path.
- The main unresolved owner is still `BasicTrackingPipeline::process()`, which
  must keep losing workflow ownership to explicit components until it is a thin
  orchestrator.

## Accepted Workflow Cuts Recorded Before This Archive

- Post-commit continuation moved into `AcceptedFramePostCommitWorkflow`.
- Final frame publication and stage-log publication moved into
  `TrackingFramePublicationWorkflow`.
- Rejected lightweight lost-recovery publication moved into `RejectedFrameWorkflow`.
- Scheduler notifications moved into `TrackingFrameSchedulerWorkflow`.
- ReLOC trigger/accounting deltas moved into `ReLOCRecoveryWorkflow` without
  touching frozen ReLOC internals.
- Pending-recovery start/confirmation classification moved into
  `TrackingRecoveryTransitionWorkflow`.
- Accepted-frame transaction entry was partially moved into
  `AcceptedFrameTransactionWorkflow`; this is the current unverified blocker.

## Immediate Blocker Summary

The latest interrupted slice attempted to move accepted-frame transaction
accounting out of `BasicTrackingPipeline::process()` into
`AcceptedFrameTransactionWorkflow`.

The required exit boundary is:

- `AcceptedFrameTransactionWorkflow` owns retained snapshot count/time,
  map-update count/time, state-commit time, motion-prior stage statuses emitted
  by accepted-state advance, and primary-coarse accepted bucket counters.
- `BasicTrackingPipeline::process()` keeps only transaction request construction
  and publication facts.
- Commit decisions, critical projection barrier behavior, degraded replay,
  scheduler calls, and publication order do not change.

If the current partial migration is coherent, finish exactly this slice. If not,
back out only this unfinished slice and preserve all other dirty work.

## Verification Policy Carried Forward

- Do not run broad V3/legacy behavior matrices for ownership-only cuts.
- For this C++ slice, run:
  `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`.
- Because this slice touches accepted-frame transaction semantics, if `SlamSample`
  builds, also run:
  `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
  and `dist\bin\Release\TrackingV3ContractTest.exe`.

## Dirty Worktree Boundary For Next Step

Only these files are in the immediate code scope:

- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.h`
- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.cpp`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.h`
- `CMakeLists.txt`

Planning/archive files may be updated only to record the scoped step and real
verification result. All other dirty files are preserved and excluded.
