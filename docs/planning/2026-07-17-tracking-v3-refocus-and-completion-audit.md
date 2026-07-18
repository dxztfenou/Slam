# 2026-07-17 Tracking V3 Refocus and Completion Audit

## Why this exists

The current Tracking V3 work drifted toward helper extraction, naming cleanup,
and repeated verification loops. Those activities may be useful only when they
directly prove or advance the approved 2026-07-13 trunk replacement. They are
not themselves evidence that the architecture goal is complete.

This document reopens the completion audit before any checkpoint commit. The
repository may contain substantial implementation progress, but the six-phase
status in docs/planning/task_plan.md must no longer be treated as final proof
until each original architecture requirement is rechecked against production
composition roots and active code ownership.

## Original core requirements to prove

1. TrackingV3Runtime / TrackingSession are the real and unique runtime owners.
2. SlamInterface directly owns the V3 runtime with RAII semantics; there is no
   global SlamInterface* state table and no duplicate lifecycle bool owner.
3. SlamSample and SlamInterface share one TrackingV3ConfigLoader and one
   TrackingV3SessionFactory.
4. Immutable FrameHandle / FrameStorage define per-frame ownership; input is
   copied at most once, and retained-frame deep-copy fallback is gone.
5. A single AcceptedFrameStore is the accepted truth; commit ordinal drives
   tracking, recovery, output, and motion-history projections.
6. Critical projections finish before accepted state is externally published;
   projection failure enters degraded/replayable state and does not expose a
   half-committed accepted frame.
7. TrackingModeStateMachine, AttemptPlanner, AttemptExecutor, and
   CandidateSelector replace BasicTrackingPipeline::process() as workflow owner.
8. PriorPoseFineAligner, SequentialSurfacePoseProvider, and
   LegacyFeatureReLOCAdapter no longer own workflow-level candidate arbitration.
9. The real CUDA resident map backend is connected through typed
   projection/backend contracts, and CudaTsdfSurfaceState* is not an effective
   production bypass.

## Current stance

| Requirement | Current stance | Audit focus |
|---|---|---|
| Runtime/session ownership | Audit reopened | Check production composition roots, lifetime, and whether any legacy manager still owns V3 runtime state. |
| SlamInterface RAII ownership | Audit reopened | Prove direct RAII ownership and removal of global interface registry / mirrored lifecycle state. |
| Shared config/factory | Audit reopened | Prove SlamSample and SlamInterface use the same loader/factory path with no duplicate JSON decoder or production composition path. |
| Immutable frame ownership | Audit reopened | Prove retained frames require owner-backed handles and cannot silently deep-copy transient inputs. |
| Accepted-frame store/projections | Audit reopened | Prove a single store and ordinal-driven projections are the only accepted-frame truth path. |
| Critical projection barrier | Audit reopened | Prove publish happens only after critical projections and degraded replay has no half-commit exposure. |
| Pipeline workflow replacement | Suspect incomplete | BasicTrackingPipeline::process() must be source-audited; helper extraction and telemetry moves are not enough unless ownership moved. |
| Adapter arbitration boundaries | Audit reopened | Prove prior/fine/ReLOC adapters return candidate facts and do not decide workflow-level winners. |
| CUDA typed backend | Suspect incomplete | Prove the resident backend contract is the only production path and CudaTsdfSurfaceState* is not reachable as a bypass. |

## What not to do next

- Do not make another broad build/test loop the primary activity.
- Do not claim completion from prior complete labels in task_plan.md.
- Do not substitute wording cleanup, config key cleanup, or test-suite splitting
  for source-backed ownership proof.
- Do not add helper classes unless they remove or relocate real ownership from
  the old trunk.
- Do not add dataset-specific thresholds, phase-era switches, or local RT
  special rules.

## Immediate next work

1. Perform a requirement-by-requirement source audit against the nine original
   core requirements above.
2. Correct the six-phase status based on actual production ownership, not on
   prior validation volume.
3. Prepare a checkpoint commit only after the docs state that completion is not
   proven and the remaining architecture gaps are explicit.
4. Resume implementation only from audited gaps, starting with the largest trunk
   ownership mismatch rather than local helper extraction.

## Suggested checkpoint commit

Suggested title if the user later asks to commit:

chore(tracking-v3): checkpoint architecture refactor state

The body should explicitly state that this is a backup/checkpoint of current
worktree state and that the completion audit remains open. It must not describe
the Tracking V3 architecture replacement as complete.

## 2026-07-17 implementation step: post-commit workflow ownership

Before modifying code, the active docs were synced for the next code cut.

Target ownership cut:

- Move post-commit publication/scheduler/motion-prior continuation out of the inline BasicTrackingPipeline::process() body.
- The new owner must execute only after the accepted-frame commit barrier has reported a committed record.
- The cut must preserve public behavior and avoid any parameter or threshold changes.
- This is a Phase 3 ownership cut, not another completion claim.

Definition of done for this slice:

- BasicTrackingPipeline::process() no longer directly owns the accepted-frame post-commit continuation body.
- The continuation owner receives the committed record/report and performs the existing mode-state update, motion-prior notify, scheduler, metrics, and publish semantics without exposing half-committed state.
- No ReLOC internals, dataset rules, or backend behavior change.

## 2026-07-17 implementation step refinement: commit continuation first

The first code cut is narrowed to the accepted-frame commit continuation path.

- Move the post-commit continuation body out of BasicTrackingPipeline::process().
- Keep final frame summary publication in place for this slice if moving it would broaden risk.
- The continuation still runs only after AcceptedFrameCommitCoordinator reports a committed record.
- This is an incremental Phase 3 ownership cut toward a dedicated post-commit workflow owner.
