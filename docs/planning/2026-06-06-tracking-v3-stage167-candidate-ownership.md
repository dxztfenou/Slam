# Tracking V3 Stage 167 Candidate Ownership

Date: 2026-06-06

Scope: repo-local `SlamSample` only. No downstream project was inspected.

## Purpose

Stage 160 fixed the long V3-only missing block on
`bareEquip01_upper 201_500`, but the segment still had direct RT drift and an
early adjacent hit. The failure window showed a weak-prior, ungrounded
`ProjectiveMapAssociation` internal ICP candidate becoming the final accepted
pose after guide-frame risk rejection. This stage moves that decision earlier
into fine-aligner candidate ownership rather than adding another validator
threshold.

## Code Direction

- Removed the rejected Stage 166 promotion-quarantine option from the pipeline,
  config parsing, interface logging, and contract tests.
- Added a fine-aligner ownership guard:
  - only applies to `MotionPriorSource::ConstantVelocity` or `None`;
  - only applies to ungrounded `ProjectiveMapAssociation`;
  - only applies when the final candidate is internal ICP and no explicit
    recovery candidate owns the result;
  - reuses the existing projective step-from-last-accepted gate as the signal
    that a recovery-capable candidate is required.
- Added a contract test proving an ungrounded weak-prior internal projective
  candidate fails when it exceeds the existing step gate, while ordinary LK and
  grounded recovery paths remain valid.

## Verification

Passed:

```powershell
git diff --check
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
```

`git diff --check` still prints the existing CRLF warning for
`src/Interface/SlamInterface.cpp`.

## Focused Result

Output root:

`dist\tracking-v3-stage167-candidate-ownership-01-201-500`

`bareEquip01_upper 201_500`:

| Metric | Result |
|---|---:|
| V3 valid poses | `300/300` |
| Legacy valid poses | `284/300` |
| Common valid frames | `284` |
| Direct mean | `5.578mm / 4.082deg` |
| Direct p95 | `7.577mm / 4.712deg` |
| Direct max | `7.857mm / 4.946deg` |
| Adjacent relative mean | `0.195mm / 0.077deg` |
| Adjacent relative p95 | `0.479mm / 0.460deg` |
| Adjacent relative max | `1.092mm / 0.837deg` |
| Adjacent threshold hit | none |
| First relative threshold hit | `16->18/sourceIndex=218`, gap `2`, crosses a legacy-missing frame |

Interpretation:

- The weak internal ICP commit at frame `17/sourceIndex=217` is now blocked.
- The primary adjacent source-index hit is removed.
- Direct RT remains far from legacy, so this is not a full catch-up result.
- The remaining first relative hit crosses a missing legacy frame and should
  not be interpreted as a single adjacent ICP split.

## Controls

Output root:

`dist\tracking-v3-stage167-candidate-ownership-controls`

The command ran V3-only against the Stage 159 legacy baseline for six control
combinations because both datasets and all three requested ranges were
expanded.

| Pair | V3 valid | Common | Direct mean | Adjacent status |
|---|---:|---:|---:|---|
| `bareEquip03_upper 000_300` | `300/301` | `286` | `4.660mm / 5.861deg` | hit `87->88/sourceIndex=87` |
| `bareEquip03_upper 201_500` | `297/300` | `274` | `1.003mm / 0.918deg` | hit `40->41/sourceIndex=241` |
| `bareEquip03_upper 301_600` | `295/300` | `261` | `3.539mm / 4.512deg` | hit `164->165/sourceIndex=465` |
| `bareEquip04_upper 000_300` | `300/301` | `276` | `1.289mm / 0.876deg` | no adjacent threshold hit |
| `bareEquip04_upper 201_500` | `299/300` | `270` | `0.637mm / 0.506deg` | hit `149->150/sourceIndex=350` |
| `bareEquip04_upper 301_600` | `293/300` | `248` | `6.254mm / 5.397deg` | hit `49->50/sourceIndex=350` |

Conclusion:

- Keep Stage 167 only as a narrow candidate-ownership guard.
- It is not a matrix-wide precision fix.
- `bareEquip03_upper 201_500`, `bareEquip03_upper 301_600`, and
  `bareEquip04_upper 301_600` remain active adjacent-split controls.

## Rejected Stage 168 Experiment

Experiment:

- Let a high-quality map-projective candidate become a pending hypothesis for
  primary `ProjectiveMapAssociation` requests even when
  `allowReferenceRescue=false`, so it could take over after guide-frame risk
  rejection.

Output root:

`dist\tracking-v3-stage168-map-projective-hypothesis-01-201-500`

Result on `bareEquip01_upper 201_500`:

- Direct mean worsened to `10.065mm / 6.813deg`.
- Direct p95 worsened to `13.596mm / 8.725deg`.
- Relative max worsened to `4.778mm / 4.340deg`.

Conclusion:

- Do not promote primary map-projective takeover after guide rejection.
- The map-projective candidate can be locally high quality while still
  formalizing the wrong map branch.
- The next structural direction should compare candidates with explicit
  trajectory/map ownership, not simply let map-projective replace point-map
  fallback.
