# 2026-07-17 Tracking V3 Progress Refocus Summary

This archive summarizes the thick pre-refocus docs/planning/progress.md.
The full pre-slim file is preserved beside this summary as:

- docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md

## Why archived

The active progress file had grown too large for every-step planning sync. The current Tracking V3 work must stay focused on the 2026-07-13 architecture trunk replacement rather than accumulating repeated validation logs, wording cleanup entries, and old efficiency-stage history.

## Current architecture stance

- Completion audit is reopened.
- The six-phase table is implementation history, not final proof.
- Phase 3 is the largest confirmed gap: BasicTrackingPipeline::process() still owns too much workflow orchestration.
- Phase 4/5 remain under audit: adapter arbitration and CUDA typed backend boundaries must be source-proven before completion is claimed.
- Validation loops are not the current priority unless code behavior changes require a scoped compile check.

## Important retained history categories

- Earlier efficiency-to-1.5x work, stage/r-run evidence, accepted/rejected candidate experiments, and timing logs are preserved in the full archive file.
- Dated planning files under docs/planning/2026-* remain the detailed source for historical decisions.
- docs/planning/2026-07-17-tracking-v3-refocus-and-completion-audit.md is now the active audit anchor.

## Immediate next implementation direction

Before each code step, update docs with the intended ownership cut. Then change code from the largest confirmed trunk gap:

1. Continue Phase 3 by moving real workflow ownership out of BasicTrackingPipeline::process().
2. Do not add helper splits unless the split removes ownership from the old process trunk.
3. Keep ReLOC internals frozen; only move trigger/request/result integration and logging boundaries.
4. Do not add thresholds, dataset-specific logic, or phase-era switches.
