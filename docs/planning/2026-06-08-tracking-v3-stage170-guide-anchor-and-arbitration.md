# 2026-06-08 Tracking V3 Stage 170 Guide Anchor and Arbitration Findings

## Scope

Stage 170 focused on `bareEquip03_upper 201_500` after Stage 167. The goal was
to explain the stale reference-anchor symptoms without adding per-dataset
thresholds, then verify with paired V3/legacy `SlamSample` runs and RT plots.

## Retained State

- Build and contract checks passed after reverting failed behavior experiments:
  - `git diff --check` passes, with the existing `SlamInterface.cpp` CRLF
    warning.
  - `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
    passes.
  - `dist\bin\Release\TrackingV3ContractTest.exe` exits `0`.
- The retained code keeps Stage 160/167 behavior and adds guide-anchor
  diagnostics/contracts, but does not let the latest accepted frame become an
  automatic guide anchor in the default pipeline.

## Focus Result

Output root:
`dist\tracking-v3-stage170-guide-experiments-reverted-03-201-500`

`bareEquip03_upper 201_500`:

- V3 valid `297/300`; legacy valid `278/300`; common valid `277`.
- V3 missing: `126,260,276`.
- Direct RT mean/p95/max:
  - `0.785/1.632/3.554mm`
  - `0.838/1.715/2.479deg`
- No direct `5mm / 5deg` threshold hit.
- Adjacent relative RT mean/p95/max:
  - `0.367/1.264/3.888mm`
  - `0.196/0.883/2.435deg`
- First adjacent hit remains `49->50/sourceIndex=250`,
  `3.180mm / 2.194deg`.
- Top adjacent outliers are `111->112`, `112->113`, `49->50`,
  `64->65`, and `65->66`.

Interpretation: this row is now a loose-success candidate because coverage and
direct RT are close, but it is not strict adjacent-safe.

## Rejected Experiments

### Automatic Fresh Guide Anchor

Output root:
`dist\tracking-v3-stage170-guide-anchor-split-03-201-500`

- Guide anchor advanced to the latest accepted tracking frame and guide-frame
  reference became eligible in normal projective requests.
- Result regressed to direct mean `13.065mm / 7.326deg`, common `273`.
- Root cause: guide-frame alignment acted like frame-to-frame odometry and
  accumulated drift, instead of remaining a map-to-frame recovery aid.

### Guide Last-Resort Only

Output root:
`dist\tracking-v3-stage170-guide-lastresort-03-201-500`

- Map-derived rescue was made to win before guide-frame reference.
- Direct mean improved to `0.401mm / 0.255deg`, but V3 valid dropped to
  `277/300` with a tail missing block `281..300`.
- Rejected because stability/coverage regressed.

### Gap Restart Guide

Output root:
`dist\tracking-v3-stage170-guide-gap-restart-03-201-500`

- Guide-frame reference was re-enabled only after a missing-frame gap.
- Result regressed badly: common `223`, direct mean
  `10.381mm / 16.357deg`.
- Rejected because missing-gap guide adoption still formalized wrong branches.

### Legacy-Projective Continuity Veto

Output root:
`dist\tracking-v3-stage170-legacy-projective-continuity-03-201-500`

- A pipeline arbitration rule prevented `legacyProjectiveUsed` retry candidates
  from replacing a more continuous accepted candidate.
- Result regressed badly: common `182`, direct mean
  `14.368mm / 17.663deg`.
- Rejected because it over-pruned real recovery candidates.

## Guard Runs

`bareEquip01_upper 201_500`
(`dist\tracking-v3-stage170-guide-experiments-reverted-guards-01-201-500`):

- V3 valid `300/300`; legacy valid `291/300`; common `291`.
- Direct mean/p95/max `5.559/7.421/7.855mm`,
  `3.996/4.626/4.751deg`.
- Adjacent p95 is low (`0.620mm / 0.470deg`) but first adjacent hit remains
  `7->8/sourceIndex=208`.
- Interpretation: accumulated branch offset remains; not strict/direct parity.

`bareEquip04_upper 301_600`
(`dist\tracking-v3-stage170-guide-experiments-reverted-guards-04-301-600`):

- V3 valid `292/300`; legacy valid `239/300`; common `238`.
- Direct mean/p95/max `4.048/9.265/11.460mm`,
  `4.252/7.857/8.814deg`.
- Adjacent p95 is low (`0.974mm / 0.777deg`) but max remains
  `5.116mm / 4.828deg`, with first adjacent hit
  `49->50/sourceIndex=350`.
- Interpretation: still a high-priority control for branch/anchor ownership.

## Conclusion

Stage 170 confirms the root problem is not a single threshold. The dangerous
surface is ownership: guide frame, TSDF rescue, map-projective history, and
legacy-projective fine alignment can each become a pose owner under different
conditions. Making guide or continuity rules broader improves one metric and
breaks coverage or another control.

Next structural direction: design explicit candidate ownership and graduation
semantics before letting any provisional guide/projective recovery become a
tracking, reference, or fusion owner.
