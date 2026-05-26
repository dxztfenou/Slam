# Tracking V3 Active Plan

> Lightweight active plan. Historical planning logs were archived to
> `docs/planning/archive/2026-05-19-tracking-v3/`.

## Current Goal

Tracking V3 has closed Phase 2 as a documented baseline freeze. The current baseline
can produce continuous TSDF fusion on the long real-data smoke runs, but its world-RT
trajectory still drifts more than the legacy reference. The active target now moves to
Phase 3 plugin prework while preserving the Phase 2 residual RT gaps as regression
windows and keeping legacy data types out of V3 core.

## Active Stage

| Stage | Status | Scope |
|---|---|---|
| 139 | complete | Long-segment reference/history grounding produced the current baseline: continuous fusion now works, but world-RT drift remains larger than legacy. |
| 140 | complete | Diagnosed the accepted/rejected split and confirmed the remaining gaps are reference/pose arbitration under bad anchors, not TSDF fusion eligibility. |
| 141 | complete | Added bounded reference/align rescue paths and rejected several unsafe global toggles; the active preset is explicit rather than silent fallback. |
| 142 | complete | Re-ran fixed-output smokes; `0..800` was allowed to refresh legacy because the data segment changed. |
| 143 | complete | Phase 2 baseline closure: freeze the current `legacyRaycastParticleReferenceRescue` baseline, record residual RT gaps, and define Phase 3 handoff windows. |
| 144 | complete | Phase 3 plugin prework: design a diagnostic `LkMotionPrior` candidate behind `MotionPriorEstimator` before making it a default coarse prior. |
| 145 | complete | Phase 3 plugin prework: evaluate GICP / robust ICP only as `FineAligner` candidates against grounded selected references, not as blind point-cloud replacement. |

## Fixed Output Directories

- V3 current output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
- Legacy reference output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`

## Closure Artifact

- Phase 2 baseline closure: `docs/planning/2026-05-26-tracking-v3-phase2-baseline-closure.md`
- Phase 2 closes as continuous-fusion baseline freeze, not final world-RT parity.
- Phase 3 opens with plugin candidates only behind V3 interfaces.

## Boundaries

- Do not count current work as Phase 1; Phase 1 ended at Stage 127.
- Do not move `PointImage` / `RangeImage` back into V3 core.
- Do not modify ReLOC internals in this stage.
- Do not rerun `legacy_compare` unless data segment, legacy code, config, or comparison口径 changes.
- Do not add new ICP/GICP/reference candidates just to guess; prefer evidence-led changes to reference grounding and pose commit semantics.

## Current Acceptance Direction

Phase 2 closure is complete. The carried regression windows are frame `111`,
pair `256 -> 257`, the `276..320` / `322..329` V3 missing spans, and the
cross-hole jump around `275 -> 321`.

Phase 3 acceptance should be stricter than visual continuity: any LK, GICP, robust ICP,
surfel, mesh-patch, or projective-map plugin must improve world-RT and break windows
against the fixed legacy reference before it can become default. Point-cloud comparison
images are not required; generate PLY outputs only.
