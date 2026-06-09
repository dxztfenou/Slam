# Tracking V3 Stage 175-178 Reference Particle Root Cause

Date: 2026-06-08

Scope: continue the 12-pair Tracking V3 versus legacy catch-up inside
`D:\code\slam-refactor` using only repo-local `SlamSample`.

## Baseline

- Current matrix-level close-to-legacy count is still Stage 159:
  loose `4/12`, strict coverage plus adjacent-safe `1/12`.
- Focus case for this slice:
  `bareEquip03_upper 201_500`.
- Retained Stage 175 structural result:
  split raw tracking `Validity` from `FusionValidity`, so accepted frames can
  stay valid for tracking/reference diagnostics even when TSDF fusion rejects
  them for insufficient or unstable fusion support.
- Stage 175 focused output:
  `dist\tracking-v3-stage175-validity-split-03-201-500`.
- Stage 175 metrics:
  V3 valid `272/300`, missing sourceIndex
  `[265, 461..463, 477..500]`, common `255`, direct mean
  `2.04mm / 1.69deg`, adjacent max `6.910mm / 4.762deg`.

## Legacy Evidence

Late missing/recovery frames are not ReLOC-dominated. Legacy usually succeeds
with particle rough registration followed by normal ICP:

- frame `277/sourceIndex=477`:
  `initSource=particle`, `reloc=false`, `corr=21463`,
  `roughResidual=0.032282`, `residual=0.009350`.
- frame `285/sourceIndex=485`:
  after frame `283..284` failures, legacy recovers with
  `corr=26094`, `stepT=10.828`, and no successful ReLOC requirement.

The important difference is the reference frame used by rough registration:

- V3 motion-prior particle fallback currently aligns the current frame against
  `SequentialSurfacePoseProvider::previousFrame_`.
- Legacy particle rough registration aligns the current frame cloud against
  `_dataForTrack._referFrame`, the active raycast/guide tracking reference,
  then fine ICP uses that same reference.

This explains why a forced V3 particle retry can improve a prediction without
matching legacy recovery behavior.

## Rejected Experiments

### Stage 176: Advance transient state on estimate

- Config probe:
  `dist\tracking-v3-stage175-transient-probe-config.json`.
- Output:
  `dist\tracking-v3-stage175-transient-probe-03-201-500`.
- Result:
  direct improved to `1.165mm / 0.886deg`, adjacent max
  `4.398mm / 3.061deg`, but V3 valid dropped to `260/300` with missing
  `461..500`.
- Conclusion:
  advancing the motion-prior transient state on rough estimates can reduce
  drift but stales or poisons accepted/reference separation. Do not retain it
  as a default behavior fix.

### Stage 176: Last accepted raw frame as legacy ICP continuity reference

- Output:
  `dist\tracking-v3-stage176-last-accepted-continuity-03-201-500`.
- Result:
  V3 valid `295/300`, common `275`, but direct error exploded to
  `11.324mm / 10.029deg`.
- Failure shape:
  many frames selected legacy ICP with `refinedStepMm=0`, effectively freezing
  the pose and accumulating drift.
- Conclusion:
  legacy `_referFrame` is not the previous raw accepted frame. Do not use
  last-accepted raw frame as the V3 legacy-ICP reference.

### Stage 177: TSDF raycast view pose equals predicted pose

- Output:
  `dist\tracking-v3-stage177-raycast-predicted-view-03-201-500`.
- Result:
  direct error exploded to `26.579mm / 16.410deg`.
- Conclusion:
  using last accepted pose for raycast view selection is stabilizing in the
  current architecture. Predicted-view raycast is unsafe with the current
  reference/guide logic.

### Stage 178: Global reference-based particle initialization

- Config probe:
  `fineAligner.enableLegacyParticleReferenceInitialization=true`.
- Output:
  `dist\tracking-v3-stage178-reference-particle-probe-03-201-500`.
- Result:
  median local behavior looked plausible, but tail errors were catastrophic:
  direct mean `10.870mm / 5.762deg`, p95 `45.638mm / 24.075deg`,
  adjacent relative max `23.782mm / 15.297deg`.
- Conclusion:
  reference-based particle initialization matches the legacy principle better
  than previous-frame particle fallback, but global adoption is unsafe.

## Next Structural Cut

Do not add another threshold or global fallback switch. The next implementation
slice should introduce an explicit rough-reference candidate:

1. Build a `ReferenceParticleInitialization` candidate against the selected
   `ReferenceResult`, not against the previous accepted raw frame.
2. Record rough residual, correspondence/valid counts, rough pose update,
   reference source, and reference frame id even when the candidate is not
   adopted.
3. Feed the candidate into the existing fine-aligner arbitration as a typed
   hypothesis beside internal ICP, legacy-projective, TSDF/guide, and PCL/GICP
   hypotheses.
4. Let ownership and validator logic decide adoption; do not make the candidate
   a global replacement path.

Verification after the next behavior change must include:

- `cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample`
- `dist\bin\Release\TrackingV3ContractTest.exe`
- `git diff --check`
- paired V3/legacy matrix run for `bareEquip03_upper 201_500`
- RT plots under the focused output root
