# 2026-06-08 Tracking V3 Stage 171-172 Guide/TSDF Phase Findings

## Scope

Stage 171-172 focused on `bareEquip03_upper 201_500` after Stage 170 showed a
loose-success but not strict-adjacent-safe result. The goal was to explain and
stabilize the remaining branch behavior without per-dataset threshold tuning.

## Retained Code State

- Retain diagnostics only:
  - `TrackingV3PoseDiagnostics.csv` now includes `trackingContinuityOnly`.
  - `PriorPoseFineAligner` marks large-step legacy-projective candidates that
    pass arbitration but exceed the local continuity gate.
- Do not retain behavior changes from this stage:
  - no `publishWorldPose` suppression path;
  - no hard rejection of large-step legacy-projective solely by owner;
  - no guide-frame provisional ownership rewrite;
  - no reference-risk tolerance rewrite;
  - no guide-consecutive budget-cadence rewrite.

Verification after restoring the retained state:

- `git diff --check` passes, with the existing `SlamInterface.cpp` CRLF warning.
- `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample` passes.
- `dist\bin\Release\TrackingV3ContractTest.exe` exits `0`.

## Key Evidence

### Frame 74 Legacy-Projective Excursion

`bareEquip03_upper 201_500` can still expose a single-frame branch excursion at
`frameId=74/sourceIndex=274`:

- V3 accepts a particle-prior retry using a legacy-projective candidate.
- Candidate has strong local evidence (`residual~0.064`, `overlap~0.729`,
  `corr~3083`) but a large local step (`~10.3mm / 0.118rad`).
- The following frame returns near the previous branch, so adjacent RT shows a
  jump out and back.

Hard-rejecting this class of candidate was harmful:

- Output root:
  `dist\tracking-v3-stage171-legacy-projective-owner-03-201-500`.
- V3 valid `290/300`; common `273`.
- Direct mean worsened to about `10.746mm / 17.256deg`.

Conclusion: large-step projective is a real ownership signal, but it cannot be
fixed by deleting the candidate globally.

### Non-Deterministic Guide/TSDF Phase

Two runs of the same code on the same segment can diverge because guide-frame
reference and TSDF rescue are mutually exclusive, and a tiny predicted-step
difference can shift the guide-consecutive phase:

- Bad diagnostic-only pair:
  `dist\tracking-v3-stage171-diagnostic-only-03-201-500`
  - V3 `297/300`, legacy `276/300`, common `274`.
  - Direct mean `7.294mm / 3.920deg`.
  - First V3-vs-reference branch appears at `frameId=138/sourceIndex=338`.
- Immediate V3-only rerun of the same retained code:
  `dist\tracking-v3-stage171-diagnostic-only-rerun-03-201-500`
  - Direct mean returned to `0.773mm / 0.832deg`.

The first reference-selection phase difference occurs earlier:

- Around `frameId=114/sourceIndex=314`, the predicted particle step varied
  around the guide risk gate:
  - bad run: `4.509613mm`, guide risk-rejected;
  - good run: `4.476748mm`, guide adopted.
- That one-frame phase shift changes the later `guideConsecutive` cadence.
- At `frameId=138`, the bad run lands on an accepted guide path while the good
  run lands on TSDF rescue, producing the large branch.

Conclusion: the root cause is not the numeric value `4.5mm` by itself. The
current reference selection is a brittle single-winner state machine where
guide, TSDF rescue, point-map fallback, and map-projective candidates are
selected sequentially instead of being represented as explicit competing
hypotheses with ownership semantics.

## Rejected Experiments

### World-Pose / Tracking-Only Suppression

- `dist\tracking-v3-stage171-tracking-only-03-201-500`:
  V3 valid dropped to `242/300`.
- `dist\tracking-v3-stage171-tracking-only-large-step-03-201-500`:
  common `276`, direct mean about `6.758mm / 3.688deg`.
- `dist\tracking-v3-stage171-world-pose-suppression-03-201-500`:
  common `276`, direct mean about `7.291mm / 3.871deg`.

Reason for rejection: suppressing published world poses or commit validity is
not isolated from reference/map state in the current pipeline.

### Guide As Pure Provisional Reference

Output root:
`dist\tracking-v3-stage172-guide-provisional-03-201-500`.

- V3/legacy common `280`.
- Direct mean worsened to `8.760mm / 7.975deg`.

Reason for rejection: making every guide reference provisional keeps the
reference anchor too conservative and creates systematic drift.

### Reference Risk-Gate Tolerance

Output root:
`dist\tracking-v3-stage172-reference-risk-tolerance-03-201-500`.

- Common `266`.
- Direct mean still bad at `7.557mm / 4.072deg`.

Reason for rejection: a tolerance around the predicted-step gate fixes only one
boundary symptom and does not solve guide/TSDF phase coupling.

### Guide Budget Cadence

First run:
`dist\tracking-v3-stage172-guide-budget-cadence-03-201-500`.

- Common `271`.
- Direct mean improved to `0.823mm / 0.840deg`.
- Adjacent relative max was `2.374mm / 2.057deg`.

Immediate V3-only rerun:
`dist\tracking-v3-stage172-guide-budget-cadence-rerun-03-201-500`.

- Common fell to `180`.
- Direct mean worsened to `13.505mm / 17.634deg`.
- V3 developed a long missing/recovery failure beginning around `frameId=127`.

Reason for rejection: cadence accounting can fix one guide/TSDF phase but does
not address the broader missing-frame recovery and reference ownership problem.

## Conclusion

Stage 171-172 should not retain another narrow behavior rule. The safe retained
artifact is the `trackingContinuityOnly` diagnostic, plus the negative evidence
that guide/TSDF/projective candidates need a first-class multi-candidate
ownership model.

Next structural design should make each candidate explicit before validation:

- tracking-continuity owner;
- reference-anchor owner;
- projective-history owner;
- fusion owner;
- provisional-only recovery candidate.

The pipeline should evaluate and arbitrate these candidates as hypotheses, then
commit tracking/reference/fusion ownership separately. Do not continue by
adjusting a single guide threshold, projective threshold, or fallback toggle.
