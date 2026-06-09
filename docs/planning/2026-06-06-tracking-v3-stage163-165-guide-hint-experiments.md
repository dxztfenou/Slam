# Tracking V3 Stage 163-165 Guide-Hint Experiments

Date: 2026-06-06

Scope: repo-local `SlamSample` only. No downstream project was inspected.

## Purpose

After Stage 160 fixed the long missing-pose block on
`bareEquip01_upper 201_500`, the remaining problem was no longer simple
coverage. The important evidence was:

- `sourceIndex=208` was a mostly isolated adjacent spike; V3 recovered by the
  next frame.
- A more durable direct offset started around `sourceIndex=218..219`.
- V3 accepted frame `17/sourceIndex=217` through a weak internal ICP result:
  residual about `0.270965`, correspondence count about `1183`, and refined
  step about `5.446760mm`.
- Legacy did not solve this through ReLOC. It skipped/rejected weak frames and
  then recovered through particle rough registration plus normal ICP.

The experiments below tested whether the ordered guide path could carry that
recovery evidence safely. They were reverted because the mechanism was too
broad: it improved the target pair but introduced branch splits or direct drift
on controls.

## Stage 162 - Provisional Accepted State Isolation

Two variants were tested on `bareEquip01_upper 201_500`:

- `dist\tracking-v3-stage162-provisional-ungrounded-01-201-500`
- `dist\tracking-v3-stage162-anchor-only-provisional-01-201-500`

Result:

- Freezing provisional accepted state made the motion prior stale.
- Direct RT worsened to about `7.878mm / 6.397deg` in the first variant.
- Anchor-only provisional handling worsened further to about
  `12.725mm / 8.507deg`.

Conclusion: do not isolate accepted tracking state from recovery history without
a separate motion-prior ownership model. The accepted pose used for continuity
and the reference/fusion anchor cannot be collapsed into one boolean state.

## Stage 163 - Broad Ordered Guide Hint

The broad guide-hint experiment let a rejected ordered guide still hint the
alignment path after consecutive-guide risk rejection.

Target result:

- `bareEquip01_upper 201_500` improved to direct mean about
  `3.453mm / 2.481deg`.
- Adjacent max dropped to about `1.671mm / 1.612deg`.

Control regression:

- `bareEquip03_upper 201_500` regressed badly.
- Adjacent max rose to about `9.168mm / 6.036deg`.

Conclusion: the guide hint exposed a real mechanism, but the ownership was too
loose. A rejected guide cannot be reused as a default alignment owner without a
clear candidate contract.

## Stage 164 - Constant-Velocity-Only Guide Hint

The narrower variant allowed the guide hint only when the competing prior came
from constant velocity.

Target result:

- `bareEquip01_upper 201_500` had the best observed focused metric:
  paired direct mean about `1.764mm / 1.181deg`.
- Adjacent max was about `1.175mm / 1.050deg`.
- Against the fixed Stage 159 legacy baseline, direct mean was about
  `2.589mm / 1.688deg`.

Control regression:

- `bareEquip03_upper 201_500` regressed against the Stage 159 legacy baseline:
  direct mean about `7.376mm / 3.978deg`.
- Relative max rose to about `9.734mm / 6.332deg`.

Conclusion: narrowing by prior source is still not enough. The guide hint was
acting as a hidden candidate winner, not as a grounded recovery owner.

## Stage 165 - Clear-Evidence-Only Guide Hint

This variant attempted to keep only stronger hint cases.

Result:

- `bareEquip01_upper 201_500` regressed again:
  paired direct mean about `6.626mm / 4.135deg`.
- Relative max was about `4.609mm / 3.817deg`.

Conclusion: evidence filters around the same hint path did not make the design
safe. Do not keep tuning this route.

## Current Conclusion

The Stage 163-165 series is rejected and reverted.

The useful root-cause finding is structural:

- weak internal ICP can be committed when the grounded guide path is blocked;
- legacy's robust behavior comes from particle rough initialization plus normal
  ICP recovery, not from ReLOC;
- a rejected guide should not silently become an alignment owner;
- the next design needs explicit fine-aligner candidate ownership and
  validator-level handling for low-support accepted poses, rather than another
  guide-hint threshold.

Next promoted direction:

1. Model fine-aligner candidates as owned hypotheses with provenance,
   geometric support, continuity, and grounding evidence.
2. Treat weak accepted poses as tracking-continuity candidates until grounded,
   instead of allowing them to become reference/fusion anchors by side effect.
3. Preserve Stage 160 particle-prior reference rescue because it fixed the
   coverage collapse, but keep `bareEquip03_upper 201_500` and
   `bareEquip03_upper 301_600` as controls before any full-matrix count update.
