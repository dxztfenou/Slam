# Tracking V3 Stage 160 Particle Reference Rescue

Date: 2026-06-06

Scope: repo-local `SlamSample` only. No downstream project was inspected.

## Purpose

Stage 159 made `bareEquip01_upper 201_500` the highest-priority failure:
V3 had only `18/300` valid world poses while legacy had `284/300`. The
diagnostics showed legacy recovering through particle rough registration plus
normal ICP, not ReLOC.

This stage tests a structural recovery change: a forced particle-prior retry can
request reference rescue explicitly, and map-projective risk gating no longer
treats a particle recovery pose as an ordinary stale-anchor prediction. This is
not a threshold increase.

## Code Direction

- `BasicTrackingPipelineOptions::allowParticlePriorReferenceRescue` controls
  whether a forced particle retry may request reference rescue.
- `legacyRaycastParticleReferenceRescue` enables:
  - map-projective rescue availability;
  - particle-prior reference rescue at the pipeline level.
- `TrackingFusionSurfaceMap` still records the particle recovery step, but lets
  `ParticleFallback + allowReferenceRescue` reach the map-projective quality
  gate instead of rejecting it only because the step from the stale anchor is
  large.
- Contract tests cover:
  - particle retry reference requests carry the rescue bit only when explicitly
    enabled;
  - map-projective ordinary large LK steps still risk-reject;
  - particle recovery rescue does not increment the map-projective step-reject
    counter.

## Focused Result

Output root:

`dist\tracking-v3-stage160-particle-reference-rescue-01-201-500`

Command used a full V3/legacy pair with split absolute configs and PLY pruning.

`bareEquip01_upper 201_500`:

| Metric | Stage 159 | Stage 160 focused pair |
|---|---:|---:|
| V3 valid poses | `18/300` | `300/300` |
| Legacy valid poses | `284/300` | `290/300` |
| Common valid frames | `17` | `290` |
| Direct mean | `0.717mm / 0.648deg` on the tiny common subset | `5.428mm / 3.958deg` |
| Direct p95 | `4.513mm / 3.786deg` | `7.086mm / 4.496deg` |
| Adjacent relative mean | `0.111mm / 0.091deg` on the tiny common subset | `0.206mm / 0.106deg` |
| Adjacent relative p95 | `0.213mm / 0.231deg` | `0.471mm / 0.432deg` |
| First adjacent hit | none on the tiny common subset | `7->8/sourceIndex=208`, `3.116mm / 3.490deg` |

Interpretation:

- The long V3-only missing block is fixed for this segment.
- This is an L1 coverage/stability improvement, not an L3 direct-RT parity fix.
- The new first adjacent hit at `sourceIndex=208` is earlier than the original
  collapse window around `217..231`, so accumulated direct drift remains a
  separate problem.

To reduce legacy rerun noise, the same Stage 160 V3 output was also plotted
against the Stage 159 legacy baseline:

- Common frames: `284`.
- Direct mean: `5.724mm / 4.132deg`.
- Adjacent first hit remains early, so this is not close-to-legacy yet.

## Controls

Output roots:

- `dist\tracking-v3-stage160-particle-reference-rescue-03-controls`
- `dist\tracking-v3-stage160-particle-reference-rescue-04-guard`

Controls reused the Stage 159 legacy baseline and reran V3 only.

| Pair | Result |
|---|---|
| `bareEquip03_upper 201_500` | V3 valid fell from `297/300` to `277/300`; direct mean improved to `0.999mm / 0.808deg`, but the true adjacent hit remains at `40->41/sourceIndex=241` (`3.669mm / 3.193deg`). Not a clean win. |
| `bareEquip03_upper 301_600` | V3 valid `296/300`; direct mean worsened to `2.584mm / 3.757deg`; the known adjacent split remains at `177->178/sourceIndex=478` (`7.746mm / 8.200deg`). |
| `bareEquip04_upper 000_300` | Strict guard stayed safe: V3 `300` valid rows with one missing source row, direct mean `1.228mm / 0.841deg`, adjacent max `1.650mm / 1.695deg`, no adjacent threshold hit. |

## Rejected Narrowing Experiment

A follow-up experiment restricted particle retry to only already
recoverable/rejected attempts, excluding accepted ungrounded arbitration.

Output root:

`dist\tracking-v3-stage161-particle-recovery-only-01-201-500`

Result:

- V3 valid `297/300`, missing `17..19`.
- Direct mean against the paired legacy run worsened to
  `14.107mm / 8.098deg`.
- Against the fixed Stage 159 legacy baseline, direct mean was still
  `13.273mm / 7.667deg`.

Conclusion: do not keep this narrowing. It delayed recovery until a worse branch
was selected.

## Current Conclusion

Keep the Stage 160 structural change as a coverage-recovery candidate, but do
not mark `bareEquip01_upper 201_500` as close to legacy yet.

The current full-matrix count remains the Stage 159 count until another full
matrix refresh: loose `4/12`, strict coverage plus adjacent-safe `1/12`.

Next root-cause target:

1. Diagnose the early `bareEquip01_upper 201_500` adjacent/direct offset around
   `sourceIndex=208`.
2. Keep `bareEquip03_upper 201_500` and `bareEquip03_upper 301_600` as controls,
   because both still expose true adjacent splits under this recovery change.
