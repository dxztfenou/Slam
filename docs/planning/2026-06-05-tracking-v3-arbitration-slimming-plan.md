# Tracking V3 Arbitration Slimming Plan

## Goal

Stop adding one-off gates and fallback branches for individual matrix failures. The next stage should reduce Tracking V3 arbitration complexity, keep only evidence-backed default paths, and make the 12-pair V3-vs-legacy matrix a regression gate for every promoted behavior.

## Why This Reset Is Needed

The `201..500` chase exposed a pattern: a narrow change can improve one symptom while creating another branch split. Examples from the first round:

- `bareEquip04_upper 201..500` long missing tail can be removed by rejecting low-point frame `164`, but the same run still has later restart outliers around `175->179`.
- Globally enabling `enableLegacyParticleReferenceInitialization` made `04_upper` much worse by moving the bad anchor earlier.
- Loosening `legacyProjectiveMaxStepFromLastAcceptedTranslationMm` to `2.0mm` did not fix the branch split and worsened max relative RT.

These are not independent bugs. They are signs that too many candidate producers and gates are competing without a simple ownership model.

## Immediate Policy

- Do not promote `minFrameValidPointCount=20000` into default config yet. Keep it as evidence that weak low-point commits can poison downstream recovery.
- Do not add another threshold to fix the `175->179` or `282->283` outlier.
- Do not add more PCL/GICP, guide-frame, stale-restart, or particle-reference variants until the existing paths are classified.
- Keep `tools/run_slam_sample_dataset_matrix.py` subset and PLY-pruning support; this is diagnostic harness infrastructure, not Tracking V3 runtime complexity.

## Arbitration Inventory

Audit the current default and experimental paths in these files:

- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
  - Primary projective attempt.
  - TSDF retry.
  - forced particle-prior retry.
  - final attempt selection before ReLOC.
- `src/TrackingV3/Align/PriorPoseFineAligner.cpp`
  - internal ICP.
  - legacy projective guide alignment.
  - optional legacy ICP reference alignment.
  - optional legacy particle reference initialization.
  - optional PCL/GICP and recovery adoption.
  - candidate scoring and arbitration.
- `src/TrackingV3/Validate/SurfacePoseValidator.cpp`
  - low frame quality gates.
  - correspondence/residual gates.
  - large update gates.
  - stale accepted-pose guards.
  - ungrounded reference guards.
- `SlamSample/algPara.json`
  - default-enabled runtime options.
  - default-off diagnostic options.

For each path, record:

- Whether it is default-enabled.
- Which failure it was introduced to diagnose or fix.
- Which dataset/range proves it helps.
- Which dataset/range proves it hurts.
- Whether it changes the committed pose or only records diagnostics.

## Target Shape

The default Tracking V3 path should be simple enough to reason about:

1. Build one selected reference with explicit provenance.
2. Produce one primary coarse prior.
3. Run one primary fine aligner.
4. If the primary result fails, run at most one named recovery path.
5. Validate with a small number of gates tied to physical correctness.
6. Commit only when the selected candidate has clear ownership and diagnostics explain why it won.

Candidate paths that are useful only for diagnosis should remain default-off and must not affect committed pose.

## Proposed Stages

### Stage A: Inventory And Classification

- Generate a table of all current Tracking V3 candidate producers and gates.
- Mark each as `default`, `diagnostic`, `deprecated`, or `remove`.
- Use first-pass and latest `201..500` evidence as examples, not as new tuning targets.
- Output: `docs/planning/2026-06-05-tracking-v3-arbitration-inventory.md`.

### Stage B: Runtime Default Cut

- Keep the current public API and JSON config surface stable.
- Make default runtime choose one primary branch and one explicit recovery branch.
- Move unproven or harmful candidate adoption behind default-off flags.
- Do not remove diagnostic logging fields yet; they are still useful for matrix analysis.

### Stage C: Regression Matrix Gate

- Rebuild the 12-pair matrix after the cut.
- Required report per pair:
  - V3 and legacy valid/missing world poses.
  - common valid count.
  - direct RT mean/p95/max.
  - adjacent relative RT mean/p95/max.
  - first adjacent threshold hit.
  - top outlier and candidate path used.
- PLY policy remains: keep CSV, summary, RT plots, and only `TrackingV3OctreeTsdfFusionMesh.ply`.

### Stage D: Focused Accuracy Work

Only after the default path is smaller, return to the top failures:

- `bareEquip04_upper 201..500`: solve the recovered-tail branch split around `175->179` without adding a dataset-specific gate.
- `bareEquip02_lower 201..500`: solve the `282->283/sourceIndex=483` adjacent outlier.
- Then confirm `bareEquip03_upper 201..500` and `bareEquip01_upper 201..500`.

## Non-Goals

- No downstream project work in this stage.
- No efficiency optimization until the default tracking path is stable enough to judge.
- No ReLOC internals changes.
- No new data structures imported from legacy core into V3 core.
- No more single-sample threshold promotion without a 12-pair regression check.

## Acceptance Criteria

- A reviewer can point to exactly one default candidate owner for a committed pose.
- Default-off diagnostic paths cannot silently win arbitration.
- The 12-pair matrix report is reproducible with `tools/run_slam_sample_dataset_matrix.py`.
- Any promoted behavior improves or preserves the matrix-level precision/stability profile, not just one frame window.
