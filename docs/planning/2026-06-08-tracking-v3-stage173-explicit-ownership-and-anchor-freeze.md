# Tracking V3 Stage 173: Explicit Ownership and Anchor Freeze

## Scope

This stage followed the Stage 171-172 conclusion that guide / TSDF / map-projective
phase instability should not be fixed by another threshold. The implementation
slice introduced an explicit state-ownership resolution layer in
`BasicTrackingPipeline`, but the real-data check also proved that
`trackingContinuityOnly` must remain diagnostic-only for now.

## Retained Code Direction

- `ReferenceOwnership` remains the explicit source of ownership intent:
  tracking continuity, reference anchor, projective-history grounding,
  provisional reference, and fusion integration.
- `BasicTrackingPipeline` resolves `ReferenceOwnership` into a
  `CandidateStateOwnership` before map/state promotion.
- `TrackingFrameSummary` and `TrackingV3PoseDiagnostics.csv` now expose final
  owner fields:
  `frameSummaryTrackingContinuityOwner`,
  `frameSummaryReferenceAnchorOwner`,
  `frameSummaryProjectiveHistoryGroundingOwner`,
  `frameSummaryProjectiveHistoryProvisionalOwner`, and
  `frameSummaryFusionIntegrationOwner`.
- `trackingContinuityOnly` from the fine aligner is intentionally diagnostic
  only. A contract test now guards that it does not by itself suppress
  reference or fusion ownership.

## Rejected Experiment

The first Stage 173 attempt used `trackingContinuityOnly` to force a
tracking-only map update. It was rejected.

Output:
`dist\tracking-v3-stage173-tracking-only-ownership-rerun-03-201-500`

Result on `bareEquip03_upper 201_500`:

- V3 valid `297/300`, common `278`.
- Direct mean/p95/max: `0.922/1.766/10.201mm`,
  `0.581/0.979/6.707deg`.
- Adjacent relative max: `11.387mm / 7.548deg`.
- `mapFrames=208`, `lastMeshFrames=167`.

This did not remove the single-frame outlier and caused excessive map/fusion
loss, so it must not be promoted.

The narrower reference-owner-only attempt was also not a fix:

Output:
`dist\tracking-v3-stage173-reference-owner-only-rerun-03-201-500`

- V3 valid `296/300`, common `277`.
- Direct mean/p95/max: `1.060/2.067/9.810mm`,
  `0.877/1.655/6.526deg`.
- Adjacent relative max: `10.949mm / 7.258deg`.
- `mapFrames=296`, `lastMeshFrames=224`.

It recovered fusion coverage, but it still left the frame-74 adjacent split and
slightly worsened mean/p95 versus the retained diagnostic-only behavior.

## Final Verification Run

Final retained behavior keeps `trackingContinuityOnly` diagnostic-only.

Output:
`dist\tracking-v3-stage173-explicit-owner-rerun-03-201-500`

Against the paired legacy baseline in
`dist\tracking-v3-stage173-tracking-only-ownership-03-201-500`:

- V3 valid `297/300`, legacy valid `280/300`, common `278`.
- V3 missing: `126,260,276`.
- Direct mean/p95/max: `0.734/1.573/10.093mm`,
  `0.818/1.744/6.691deg`.
- Adjacent relative mean/p95/max: `0.433/1.231/11.143mm`,
  `0.210/0.964/7.359deg`.
- First adjacent threshold hit: `49->50/sourceIndex=250`.
- Top adjacent outlier remains `73->74/sourceIndex=274`,
  `11.143mm / 7.359deg`; frame `74->75` returns with
  `10.750mm / 7.041deg`.
- Runtime: `historySize=297`, `mapFrames=297`, `lastMeshFrames=225`.
- Owner counts from pose diagnostics: missing `3`, full owner `297`.

Verification commands passed:

```powershell
git diff --check
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

`git diff --check` still reports only the pre-existing
`src/Interface/SlamInterface.cpp` CRLF warning.

## Root-Cause Evidence

The final run still uses stale reference context around the frame-74 outlier:

- V3 frame `73..75` reference diagnostics show `lastAcceptedFrameId=39`.
- `guideStepMm` / `mapProjectiveStepMm` are around `26.8..30.2mm`, so guide
  and map-projective references are risk-rejected.
- The chosen recovery path is TSDF / point-map with a legacy-projective fine
  candidate. At frame `74`, the legacy-projective candidate step from last
  accepted is about `9.998mm`, residual about `0.064`, overlap about `0.726`,
  corr about `3070`, and it is marked `trackingContinuityOnly`.
- Legacy at frame `74/sourceIndex=274` does not use ReLOC. It succeeds with
  `initSource=particle`, `roughResidual=0.051807`, `residual=0.023796`,
  `corrCount=2512`, `stepT=2.298mm`, `stepRDeg=1.977`.
- Legacy at frame `75/sourceIndex=275` again succeeds with
  `initSource=particle`, `roughResidual=0.046363`, `residual=0.023182`,
  `corrCount=4536`, `stepT=1.741mm`, `stepRDeg=1.523`.

The anchor freeze is not caused by the Stage 173 code. In the final retained
run, `FusionEligibilitySummary` reports `insufficientPoints=72`, and skipped
frames include `40..78`. Since `BasicTrackingPipeline` currently promotes the
reference anchor only when `mapUpdate.value.integrated` is true, low-point
frames that are accepted into tracking/reference-map history still cannot
advance the guide/reference anchor. This lets the guide anchor remain stuck at
frame `39` through the frame-74 outlier window.

## Next Structural Step

Do not revive the tracking-only/world-pose suppression path.

The next cut should separate these state channels explicitly:

- tracking history owner;
- reference-map update owner;
- guide/reference anchor owner;
- projective-history owner;
- TSDF fusion owner.

`SurfaceMapUpdateResult` likely needs to distinguish reference-map acceptance
from TSDF fusion acceptance. The pipeline should not infer guide/reference
anchor eligibility solely from TSDF fusion eligibility, but it also must not
blindly promote every low-point accepted frame. The new policy should explain
why a frame is allowed to anchor even when it is not TSDF-fused.
