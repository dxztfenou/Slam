# Tracking V3 Stage 166 Promotion Quarantine Negative Result

Date: 2026-06-06

Scope: repo-local `SlamSample` only. No downstream project was inspected.

## Purpose

Stage 160 fixed the long missing-pose block on
`bareEquip01_upper 201_500`, but left direct RT drift and an early weak-ICP
region around `sourceIndex=217..219`.

Stage 166 tested a structural idea: keep weak ungrounded accepted poses for
tracking continuity, but prevent them from promoting the reference/fusion
anchor when the guide candidate was risk-rejected and the accepted internal ICP
support was low.

This was meant to separate accepted-pose continuity from reference/fusion
ownership. It was not a threshold-tuning experiment.

## Result

The code path was reverted.

With `quarantineWeakUngroundedReferencePromotion=true` on
`bareEquip01_upper 201_500`:

- Output root:
  `dist\tracking-v3-stage166-promotion-quarantine-01-201-500`.
- V3 valid poses dropped to `297/300`, with missing `17..19`.
- Common valid frames against the paired legacy run: `286`.
- Direct mean/p95/max worsened to `13.969/16.945/17.376mm` and
  `8.813/9.534/9.696deg`.
- Adjacent source-index relative remained clean, but the first relative
  threshold hit crossed the new V3 hole:
  `14->20/sourceIndex=220`, gap `6`, `12.475mm / 8.554deg`.

With the same code but the quarantine option disabled:

- Output root:
  `dist\tracking-v3-stage166-promotion-quarantine-off-01-201-500`.
- V3 returned to Stage160-like behavior: `300/300` valid poses.
- Against the Stage159 legacy baseline, direct mean was about
  `5.662mm / 4.080deg`.
- Adjacent source-index relative had no threshold hit.

## Diagnosis

The promotion-quarantine cut hit the wrong layer.

The failure was not a clean "accepted but not promoted" recovery. In the enabled
run, frames `17..19` were dropped before they could act as provisional accepted
poses:

- frame `17/sourceIndex=217` pre-ReLOC decision became
  `RejectedRecoverable` with `HighResidual`;
- final decision became `RelocFailed`;
- frame `20/sourceIndex=220` then restarted from frame `16`, creating a large
  cross-hole direct offset.

This is too close to the rejected Stage 162 behavior: separating accepted state
and anchor state after the fact can make the motion/reference context stale.

## Conclusion

Do not keep the promotion-quarantine code or config.

The next structural cut should move earlier, into fine-aligner candidate
ownership:

- the internal ICP result, legacy-projective result, particle-reference result,
  and PCL/GICP result should be explicit candidates with provenance and support;
- arbitration should decide which candidate is allowed to become the final pose;
- pipeline commit should not infer candidate ownership indirectly from guide
  risk, map source, or post-validator state.

In short: rejected guide information is useful evidence, but reference-anchor
quarantine after validation is not the right mechanism.
