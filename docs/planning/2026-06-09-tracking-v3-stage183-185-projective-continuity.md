# Tracking V3 Stage 183-185 Projective / Continuity Findings

Date: 2026-06-09

## Scope

Focused follow-up after Stage 181 support-dominant projective arbitration on:

- `bareEquip03_upper 201_500`
- `bareEquip03_upper 301_600`
- `bareEquip04_upper 301_600`

All runs used repo-local `SlamSample` and paired V3/legacy comparison with
`tools/run_slam_sample_dataset_matrix.py --prune-extra-ply`.

## Retained Behavior

Keep the support-dominant projective arbitration idea, but narrow it with an
absolute and relative overlap guard:

- projective correspondence count must still dominate the competing candidate;
- projective overlap must be at least `max(legacyProjectiveMinOverlap * 4, 0.45)`;
- projective overlap must also be at least half of the competing candidate's
  overlap.

This is structural, not a dataset-specific threshold: high correspondence count
alone is not enough evidence if the projected support covers only a small part
of the surface.

## Evidence

### Stage 183 Controls, Before Overlap Guard

Output:
`dist\tracking-v3-stage183-support-dominant-controls`

- `bareEquip03_upper 301_600`: V3 `296/300`, legacy `271/300`, common `268`;
  direct mean `8.989mm / 6.056deg`, adjacent max `4.624mm / 3.833deg`.
- `bareEquip04_upper 301_600`: V3 `296/300`, legacy `245/300`, common `243`;
  direct mean `5.239mm / 3.906deg`, adjacent max `3.004mm / 1.644deg`.

Root detail:

- `03/301_600` frame `56/57` had projective candidates with high corr but low
  overlap (`0.249` and `0.320`) competing against internal ICP with overlap
  around `0.84`.
- The original support-dominant rule allowed these candidates because
  `legacyProjectiveMinOverlap` was low enough that `minOverlap * 4` was still
  not a strong coverage signal.

### Stage 184 Overlap Guard

Outputs:

- `dist\tracking-v3-stage184-projective-overlap-gate-controls`
- `dist\tracking-v3-stage184-projective-overlap-gate-03-201-500`

Controls:

- `bareEquip03_upper 301_600`: direct mean improved from `8.989` to
  `8.143mm`, adjacent max from `4.624` to `4.043mm`, but still not strict-safe.
- `bareEquip04_upper 301_600`: direct mean improved from `5.239` to
  `5.056mm`, adjacent max from `3.004` to `2.004mm`, still just over the
  2mm strict threshold.

Target:

- `bareEquip03_upper 201_500`: V3 `297/300`, legacy `275/300`, common `272`;
  direct mean/p95/max `1.019/2.826/9.256mm`,
  `0.742/1.883/6.422deg`;
  adjacent mean/p95/max `0.506/1.753/8.245mm`,
  `0.267/1.227/5.948deg`.

Conclusion:

- The overlap guard is mildly positive on controls and preserves most Stage 181
  direct-RT benefit on `03/201_500`, but it does not solve the key adjacent
  outliers.

### Stage 185 Rejected Validator Gate

Output:
`dist\tracking-v3-stage185-continuity-only-validator-03-201-500`

Experiment:

- reject weak `trackingContinuityOnly` alignments in `SurfacePoseValidator`
  based on overlap/correspondence.

Result:

- V3 valid/common dropped to `270` common frames;
- direct mean regressed to `3.327mm / 2.185deg`;
- direct max regressed to `24.404mm / 16.591deg`;
- relative max was `19.416mm / 12.435deg`.

Conclusion:

- Do not keep a simple validator reject gate for `trackingContinuityOnly`.
  It prevents some bad anchor promotion but breaks continuity and produces a
  worse branch split.

## Coarse / Fine Registration Diagnosis

The current Tracking V3 gap should be attributed first to coarse registration
and reference selection, not to fine ICP precision in isolation.

### Reference Selection Conclusion

Legacy's reference choice is raycast-reference first. The normal tracking path
does not treat the previous frame as the main geometric reference and then ask
particle/ICP to repair it. Instead, it builds a map-grounded raycast view into
`_dataForTrack._referFrame`, and both rough and fine registration consume that
same reference:

- `TeethSLAM::rayCast()` fills `_dataForTrack._referFrame` from TSDF/raycast
  output, using `_projectGuid` when guide data exists and falling back to
  `_fusionAttach->raycast_teeth(...)` otherwise.
- The tracking loop binds `referFrame = _dataForTrack._referFrame`.
- Particle rough registration runs
  `partical_track_teeth(referFrame, currentFrame, ...)`.
- Fine ICP then runs `fine_regist(referFrame, currentFrame, ...)`.

This is the important structural difference to carry forward: legacy's useful
coarse registration is a raycast-reference coarse estimator, not merely a
previous-frame motion prior. V3 should therefore promote
`raycast/reference-provider -> coarse estimator -> fine aligner` to a single
primary path, then use fallback arbitration only as evidence-backed recovery.
Continuing to add late validators or threshold patches around weak candidate
selection will not address the root gap and also explains why V3 is much slower
than legacy.

On `bareEquip03_upper 201_500`, legacy uses a simple and fast main chain:

1. `TeethSLAM::rayCast()` prepares `_dataForTrack._referFrame` from the TSDF
   map via raycast. With guide points it calls `raycast(...)`; otherwise it
   calls `_fusionAttach->raycast_teeth(...)`. The result is converted back with
   `to_ori_coor()`.
2. The tracking loop binds `const PointImage& referFrame =
   _dataForTrack._referFrame`.
3. Particle rough registration runs against that raycast reference:
   `_particleTrackRough->partical_track_teeth(referFrame, currentFrame, ...)`.
4. Fine ICP then uses the same `referFrame`:
   `fine_regist(referFrame, currentFrame, ...)`.

This means legacy's particle rough registration is reference-frame based. It is
not merely a previous-frame motion prior. The rough pose and fine ICP are tied
to the same raycast reference surface.

Representative evidence from
`dist\tracking-v3-stage184-projective-overlap-gate-03-201-500`:

- legacy frames `61..65`: `initSource=particle`, `roughResidual` around
  `0.023..0.030`, fine `residual` around `0.011..0.013`, with
  `corrCount` from about `3.5k` to `4.6k`;
- V3 in the same window has large rough/initial errors such as
  frame `61` `initialStepMm=28.97`, then tries low-overlap projective or
  low-support internal ICP candidates;
- V3 fine residual can still be numerically low after such a candidate, but it
  may be low in the wrong basin and therefore still produces RT drift.

Efficiency points in the same direction:

- `03_upper 201_500` Stage 184 V3 took `216.7s / 300` frames, legacy took
  `24.0s / 300` frames;
- V3 produced `419` validation/reference attempts for `300` input frames;
- legacy mostly runs one particle-rough plus one normal ICP path per tracked
  frame, often in about `8..20ms` from the `ICP_METRIC trackMs` log.

Conclusion: the next structural replacement should build a V3 main path around
the same principle: generate a stable map/raycast reference, run particle/LK
coarse registration against that reference as a first-class estimator, and then
run one fine alignment. More validation layers or late fallback arbitration
will not solve the root gap and will keep V3 slower than legacy.

## Root-Cause Update

`trackingContinuityOnly` is currently only a diagnostic/tag from the fine
aligner. Treating it as a hard reject is unsafe; treating it as a full
reference/fusion owner is also unsafe in low-overlap cases. The next structural
slice should give continuity-only candidates their own state lane:

- preserve last accepted pose continuity when needed;
- do not blindly graduate them into reference anchor / projective history /
  fusion ownership;
- avoid the Stage 182 global owner suppression regression by using
  candidate-specific graduation, not a blanket rule.
