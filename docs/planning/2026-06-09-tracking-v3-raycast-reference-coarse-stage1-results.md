# Tracking V3 Raycast-Reference Coarse Stage 1 Results

Date: 2026-06-09

## Scope

Executed the Stage 1 plan from
`docs/planning/2026-06-09-tracking-v3-raycast-reference-coarse-path-plan.md`.

Verification commands:

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-raycast-reference-coarse-stage1 --datasets bareEquip03_upper bareEquip04_upper bareEquip02_lower --ranges 201_500 301_600 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
git diff --check
```

## Code Changes

- Added `CoarseAligner` boundary and `LegacyRaycastParticleCoarseAligner`.
- `BasicTrackingPipeline` now calls coarse alignment after reference selection and before pose initialization.
- `HighestConfidencePoseInitializer` can select a coarse candidate, but the fine aligner still runs once.
- Removed the hidden `enableLegacyParticleReferenceInitialization` adoption path from `PriorPoseFineAligner`.
- Added coarse diagnostics to frame summaries, `TrackingV3PoseDiagnostics.csv`, and `TRACKING_V3_INTERFACE_FRAME`.

## Focused Matrix

| row | V3 valid | legacy valid | common | direct mean mm/deg | adjacent max mm/deg | first adjacent hit | coarse frames attempted/used |
|---|---:|---:|---:|---:|---:|---|---:|
| `bareEquip02_lower 201_500` | 296 | 275 | 273 | 1.278 / 1.116 | 2.423 / 3.414 | `158->159` src `359` | 76 / 0 |
| `bareEquip02_lower 301_600` | 295 | 280 | 278 | 1.260 / 1.517 | 5.011 / 6.347 | `54->55` src `355` | 78 / 1 |
| `bareEquip03_upper 201_500` | 297 | 278 | 277 | 7.131 / 3.786 | 7.659 / 4.470 | `111->112` src `312` | 108 / 0 |
| `bareEquip03_upper 301_600` | 294 | 267 | 262 | 0.993 / 1.885 | 3.188 / 2.224 | `11->12` src `312` | 79 / 2 |
| `bareEquip04_upper 201_500` | 299 | 263 | 263 | 0.921 / 0.575 | 2.172 / 1.188 | `149->150` src `350` | 88 / 0 |
| `bareEquip04_upper 301_600` | 292 | 241 | 240 | 1.381 / 2.188 | 2.096 / 1.450 | `49->50` src `350` | 69 / 0 |

Artifacts live under:

```text
dist/tracking-v3-raycast-reference-coarse-stage1/
```

## Main Finding

The structural seam is correct, but this implementation pass did not produce a
usable legacy-like basin. V3 often reached the coarse stage against
`ReferenceSource::TsdfRaycast`, but the rough residual was usually very high
and the initializer almost never selected it.

Examples:

- `bareEquip03_upper 201_500`: coarse attempted on 108 unique frames, used on 0.
  Top coarse residuals were `101.903`, `82.380`, `54.374` mm. Direct RT drift
  regressed to `7.131 mm / 3.786 deg`.
- `bareEquip02_lower 301_600`: coarse used only once, at frame `92`, with
  `coarseResidual=0.102521`, `coarseCorr=138701`,
  `coarseInitialToRefinedMm=2.282434`. The first adjacent split still happened
  at `54->55`.
- `bareEquip04_upper 201_500`: coarse attempted on 88 unique frames, used on 0.
  The first adjacent hit at `149->150` happened while V3 still depended on
  projective/fine alignment rather than a selected coarse candidate.

## Legacy Behavior At Outliers

Legacy almost always used particle rough initialization plus ordinary ICP at
the same positions. ReLOC was not the main rescue mechanism.

Representative rows:

- `bareEquip03_upper 201_500 frame 112`: `initSource=particle`,
  `roughResidual=0.031372`, `residual=0.018515`, `corrCount=4553`,
  `reloc=false`.
- `bareEquip03_upper 201_500 frame 138`: `initSource=particle`,
  `roughResidual=0.039264`, `residual=0.019324`, `corrCount=21836`,
  `reloc=false`.
- `bareEquip02_lower 301_600 frame 55`: `initSource=particle`,
  `roughResidual=0.040978`, `residual=0.016597`, `corrCount=3698`,
  `reloc=false`.
- `bareEquip04_upper 301_600 frame 265`: `initSource=particle`,
  `roughResidual=0.021656`, `residual=0.012130`, `corrCount=36792`,
  `reloc=false`.

## Stop-Rule Conclusion

Do not respond by adding another validator or confidence threshold. The next
root-cause check should inspect reference generation quality:

- whether V3 `orderedReferenceFrame` is geometrically equivalent to legacy
  `_dataForTrack._referFrame`;
- whether `orderedReferencePose` composes the same current-to-reference
  transform expected by `ParticleTrack`;
- whether TSDF raycast reference has enough source support at the split frames;
- whether `ProjectiveMapAssociation` and `TsdfRaycast` are using the same
  camera/raycast view convention as legacy `rayCast`.

## 2026-06-10 Follow-Up

The later raycast/reference work found two additional issues:

- Raycast ordered references must exclude invalid coordinate or invalid normal
  samples before being converted to the legacy particle `PointImage`.
- `_projectGuid` update semantics are separate from the final reference used
  by the current accepted pose. V3 now keeps the latest successful ordered
  TSDF raycast reference available for guide update even when another final
  reference wins the pose attempt.

### Legacy ICP Reference Alignment Experiment

Global adoption of `enableLegacyIcpReferenceAlignment` was rejected. It fixed
`bareEquip02_lower 201_500` valid pose coverage, but regressed control rows:

| row | V3 valid | legacy valid | direct mean mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` global legacy ICP | 282 | 275 | 1.938 / 1.128 | 0.936 / 0.924 | none |
| `bareEquip03_upper 000_300` global legacy ICP | 284 | 274 | 2.636 / 1.494 | 2.944 / 2.052 | `62->63` |
| `bareEquip03_upper 201_500` global legacy ICP | 281 | 276 | 0.797 / 0.873 | 18.112 / 13.609 | `46->47` |
| `bareEquip04_upper 201_500` global legacy ICP | 284 | 262 | 9.073 / 6.456 | 1.171 / 0.727 | none |

Artifact root:

```text
dist/tracking-v3-raycast-primary-stage3-legacy-icp-03-04/
dist/tracking-v3-raycast-primary-stage3-legacy-icp-02-201/
```

Decision: keep legacy ICP reference alignment only as a pipeline-triggered
rescue after the primary fine alignment has reached a recoverable validator
decision. Do not let it replace normal accepted frames.

### Rescue-Only Result

The rescue-only path kept the `02_lower 201_500` long-missing-block fix without
global adoption, but it did not explain all `03_upper` adjacent outliers.

| row | V3 valid | legacy valid | direct mean mm/deg | adjacent max mm/deg | first adjacent hit | legacy ICP used |
|---|---:|---:|---:|---:|---|---:|
| `bareEquip02_lower 201_500` | 287 | 272 | 0.924 / 0.552 | 2.841 / 2.558 | `73->74` | 1 |
| `bareEquip03_upper 201_500` | 291 | 276 | 0.523 / 0.714 | 4.497 / 13.762 | `40->41` | 2 |

Artifact root:

```text
dist/tracking-v3-raycast-primary-stage3-legacy-icp-rescue-02-03-201/
```

The largest `03_upper` outliers did not line up with the adopted legacy ICP
rescue frames. The more important finding was that coarse often produced a
good map/raycast basin, but `HighestConfidencePoseInitializer` still chose a
motion-prior candidate because it only compared confidence.

### Coarse Priority Result

`HighestConfidencePoseInitializer` now treats a valid
`ReferenceParticle + TsdfRaycast` coarse result as the preferred fine-ICP basin.
This is a structural rule: the reference-based coarse pose belongs to the
selected map/raycast reference, so it is not just another motion-prior score.

| row | V3 valid | legacy valid | direct mean mm/deg | direct p95 mm/deg | adjacent max mm/deg | first adjacent hit | coarse used |
|---|---:|---:|---:|---:|---:|---|---:|
| `bareEquip02_lower 201_500` | 285 | 271 | 0.978 / 0.797 | 1.474 / 0.986 | 6.181 / 3.486 | `73->74` | 305 |
| `bareEquip03_upper 201_500` | 286 | 277 | 0.494 / 0.475 | 0.864 / 0.752 | 4.154 / 2.784 | `57->58` | 316 |
| `bareEquip04_upper 201_500` | 281 | 267 | 0.469 / 0.393 | 0.910 / 0.731 | 3.103 / 1.745 | `197->198` | 306 |

Artifact roots:

```text
dist/tracking-v3-raycast-primary-stage3-coarse-priority-02-03-201/
dist/tracking-v3-raycast-primary-stage3-coarse-priority-04-201/
```

Interpretation:

- The coarse-priority rule is worth keeping. It removed the large
  `03_upper 201_500` direct rotation spike around frame `126` and kept
  `04_upper 201_500` close to the previous guide-update baseline.
- `02_lower 201_500` no longer has the old long missing block, but the largest
  adjacent outlier is now a short-lived mismatch at source `274..275`: legacy
  makes two large steps (`5.516mm`, `6.165mm`) while V3 stays much smoother
  (`0.955mm`, `1.114mm`). This is not a low-correlation fine-ICP collapse and
  should not be handled with another validator threshold.
- Remaining work should compare the legacy particle rough pose and V3 coarse
  pose at those large-step frames, then decide whether the motion model or
  reference raycast pose is under-following true scanner motion.

### Outlier Window Classification

The current top adjacent outliers are not one class of failure.

| row | first/top adjacent window | legacy behavior | V3 behavior | classification |
|---|---|---|---|---|
| `bareEquip02_lower 201_500` | `73->74`, source `274`, `6.181mm / 3.486deg` | frame `73` first failed ICP, then ReLOC succeeded (`initSource=reloc_particle`, `roughResidual=0.031958`, `residual=0.016333`, `corrCount=53704`, `stepT=6.266mm`); frames `74/75` then accepted normal particle+ICP large steps (`5.516mm`, `6.165mm`) | frames `72..77` all used `TsdfRaycast + ReferenceParticle` coarse; residual/corr stayed usable, and V3 steps stayed around `0.75..1.11mm` | legacy ReLOC/large-step branch mismatch, not V3 fine ICP collapse |
| `bareEquip03_upper 201_500` | `57->58`, source `258`, `4.154mm / 2.647deg` | frame `57` first failed ICP, then ReLOC succeeded (`initSource=reloc_particle`, `roughResidual=0.502941`, `residual=0.017237`, `corrCount=17972`, `stepT=4.137mm`); frames `58/59` continued with particle+ICP large steps (`4.547mm`, `3.257mm`) | frames `55..60` used `TsdfRaycast + ReferenceParticle` coarse and stayed much smoother (`0.19..1.34mm` around the hit) | legacy ReLOC/large-step branch mismatch |
| `bareEquip03_upper 201_500` | `64->65`, source `265`, `3.559mm / 2.784deg` | legacy frames `61..66` were normal particle+ICP with residual around `0.0116..0.0135` and no ReLOC | V3 had recoverable TSDF attempts around `61/64`; projective particle-prior retry was accepted at `61/64` with low corr (`197`, `165`) and then frame `65` returned to TSDF coarse with a `4.339mm` step | real V3 retry/reference routing risk, but projective rescue also prevents a worse missing-pose drift |
| `bareEquip04_upper 201_500` | `197->198`, source `398`, `3.103mm / 1.745deg` | frame `198` accepted normal particle+ICP (`roughResidual=0.039588`, `residual=0.021798`, `corrCount=4345`, `stepT=3.223mm`) | frames `195..200` all used `TsdfRaycast + ReferenceParticle` coarse; frame `198` V3 step was only `0.588mm`, and direct error recovered on frame `199` | short legacy large-step mismatch, not a V3 collapse |

The most actionable V3-side issue is the `03_upper` `61/64/65` retry path.
The `02_lower` and `04_upper` windows are mostly legacy branch jumps that V3
smooths over and then recovers from quickly. Pulling V3 toward those jumps
globally would trade stability for legacy-specific local motion.

### Negative Experiment: Preserve TSDF Source During Particle Retry

A structural experiment changed particle-prior retry so that, when the current
candidate already used a grounded reference, the retry requested another
`TsdfRaycast` reference instead of `ProjectiveMapAssociation`.

Result on `bareEquip03_upper 201_500`:

| experiment | V3 valid | direct mean mm/deg | direct p95 mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---|
| coarse priority baseline | 286 | `0.494 / 0.475` | `0.864 / 0.752` | `4.154 / 2.784` | `57->58` source `258` |
| preserve TSDF source during particle retry | 281 | `8.124 / 14.602` | `22.634 / 23.996` | `6.473 / 3.403` | `113->114` source `314` |

The code was reverted. The regression showed that projective particle-prior
retry is not just noise: when TSDF/coarse truly reaches a recoverable branch,
the projective rescue can preserve valid tracking. The wrong next step is to
ban projective retry or force every particle retry through TSDF. The better
structural direction is to keep projective rescue as recovery, but prevent it
from becoming the normal map/raycast reference path or promoting stale anchors
when a grounded TSDF/coarse candidate is already clearly healthy.

Artifacts:

```text
dist/tracking-v3-stage179-particle-retry-preserve-reference-03-201-500/
```

### Projective Retry Correlation

`bareEquip03_upper 201_500` coarse-priority CSV shows that accepted
`finalAttemptKind=2` / `ReferenceSource::ProjectiveMapAssociation` frames are
not uniformly bad:

| frame | source | direct mm/deg | adjacent context | note |
|---:|---:|---:|---|---|
| `38` | `238` | `0.385 / 0.219` | `37->38 0.133/0.050`, `38->39 0.074/0.000` | harmless projective particle-prior retry |
| `61` | `261` | `2.827 / 1.670` | `60->61 3.113/1.851`, `61->62 1.371/1.454` | bad local rescue after TSDF primary recoverable decision |
| `64` | `264` | `3.306 / 2.704` | `62->64 0.999/0.552`, `64->65 3.559/2.784` | bad local rescue followed by TSDF reacquisition step |
| `73` | `273` | `1.769 / 0.977` | `72->73 1.649/0.887`, `73->74 0.865/0.701` | acceptable recovery |
| `78` | `278` | `0.584 / 0.453` | `77->78 0.578/0.513`, `78->79 0.444/0.347` | acceptable recovery |

So the issue is not "projective retry is always wrong". It is an information
boundary problem: `TrackingFusionSurfaceMap` has detailed map-projective
diagnostics (`RiskRejected`, `AdoptionDisabled`, grounded/provisional frame
counts, support counts), but `ReferenceResult` only exposes coarse fields such
as `source`, `quality`, `supportsLargeUpdateRecovery`, and
`selectedFromGuideFrame`. By the time `BasicTrackingPipeline` arbitrates
attempts, it cannot distinguish a healthy projective rescue from a weak
recovery reference except through generic residual/corr scoring.

Do not patch this by adding another pipeline-side residual/corr threshold. A
cleaner next design is to carry reference provenance/risk metadata across the
`ReferenceProvider` boundary, then let recovery commits and reference-anchor
promotion depend on that provenance. That keeps projective rescue available
without letting a weak rescue silently become a normal map/raycast anchor.

### Negative Experiment: Block Fallback/Rescue Anchor Promotion

After adding `ReferenceResult::provenance`, a behavior experiment prevented
`Fallback` / `Rescue` references from promoting `lastReferenceAnchorFrame`.
The intent was to keep weak projective recovery references from becoming the
next raycast anchor while still allowing the pose itself to be accepted.

Result on `bareEquip03_upper 201_500`:

| experiment | V3 valid | common | direct mean mm/deg | direct p95 mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---:|---|
| coarse priority baseline | 286 | 277 | `0.494 / 0.475` | `0.864 / 0.752` | `4.154 / 2.784` | `57->58` source `258` |
| block fallback/rescue anchor promotion | 263 | 248 | `20.342 / 10.801` | `33.945 / 17.161` | `10.275 / 24.749` | `15->16` source `216` |

The behavior was reverted. The failure means fallback/rescue references are
currently part of the continuity mechanism, not only throwaway recovery
diagnostics. The safe retained part is the metadata plumbing itself:
`ReferenceResult::provenance` now records generic selection provenance
(`Requested`, `Rescue`, `Fallback`) plus map-projective contributing frame and
point counts where available. Future fixes should first use this metadata for
diagnostics and controlled experiments, not for a blanket anchor-promotion ban.

Artifacts:

```text
dist/tracking-v3-stage180-reference-provenance-anchor-03-201-500/
```

### Provenance Diagnostics Plumbing

The retained provenance metadata is now surfaced through
`TrackingFrameSummary` and `TrackingV3PoseDiagnostics.csv` without changing
tracking behavior. New `frameSummaryReference*` columns record:

- requested reference source and final selection kind (`Requested`, `Rescue`,
  `Fallback`);
- whether the selected reference came from an adoption-disabled rescue path;
- whether risk or quality rejection was observed during reference selection;
- map-projective contributing, grounded, provisional frame counts, and point
  count when available.

This is intentionally diagnostic-only. The next behavior change should use
these fields to compare healthy projective recoveries against the bad
`bareEquip03_upper 201_500` `61/64/65` window before changing anchor promotion
or retry routing.

### Stage183: Same-Reference Multi-Initializer Arbitration

The retained behavior change is same-reference multi-initializer arbitration.
When the primary initializer selects a `ReferenceParticle + TsdfRaycast` coarse
pose, `BasicTrackingPipeline` also runs the best non-identical motion-prior
hypothesis through the same fine-aligner and validator, then uses the existing
post-fine-alignment `candidateBeatsCurrent()` arbitration. This is not another
threshold: both hypotheses share the same reference and the same downstream
acceptance path.

Focused results:

| row | V3 valid | legacy valid | common | direct mean mm/deg | direct p95 mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 296 | 274 | 272 | `0.406 / 0.554` | - | `1.625 / 1.349` | none |
| `bareEquip03_upper 201_500` | 299 | 278 | 278 | `0.414 / 0.239` | `0.778 / 0.488` | `3.785 / 3.226` | `40->41` source `241` |
| `bareEquip04_upper 201_500` | 299 | 267 | 267 | `0.558 / 0.623` | - | `3.576 / 2.112` | one adjacent hit |
| `bareEquip01_upper 201_500` | 289 | 286 | 277 | `6.437 / 4.396` | - | low p95 | direct threshold at frame `28` source `228` |

Artifacts:

```text
dist/tracking-v3-stage183-multi-initializer-03-201-500/
dist/tracking-v3-stage183-multi-initializer-controls-201-500/
dist/tracking-v3-stage183-multi-initializer-01-201-500/
```

Interpretation:

- `02/03/04 201_500` were primarily single-hypothesis basin problems. The
  coarse reference-particle pose and the motion-prior pose both need to reach
  fine alignment before choosing the winner.
- `01 201_500` is different. Adjacent relative error is not the first signal;
  V3 drops frames `17..27`, and direct drift starts after the missing block.
  This is a continuity / recovery-state problem, not the same coarse-vs-prior
  local basin problem.

### Stage184: Negative Experiment, Global Transient Advance

Global `advanceTransientStateOnEstimate=true` was rejected.

| row | V3 valid | legacy valid | common | direct mean mm/deg | adjacent max mm/deg | missing / first hit |
|---|---:|---:|---:|---:|---:|---|
| `bareEquip01_upper 201_500` | 300 | 288 | 288 | `1.051 / 0.755` | `1.006 / 0.974` | no adjacent hit |
| `bareEquip02_lower 201_500` | 250 | - | - | `14.129 / 2.170` | crosses missing block `16.435 / 2.369` | missing `68..105,191,230,291..300` |

Artifacts:

```text
dist/tracking-v3-stage184-transient-advance-01-201-500/
dist/tracking-v3-stage184-transient-advance-controls-201-500/
```

Conclusion: a raw estimate can bridge `01`, but it cannot become the normal
previous-state anchor before fine alignment and validation. The correct
structure is separate state:

- accepted / committed chain for history, world RT, fusion and reference anchor;
- tracking-only raw chain for the next frame's motion-prior hypotheses;
- final commit only after the normal fine-aligner and validator accept a frame.

### Stage185: Negative Experiment, Particle Map-Projective Rescue Bypass

The particle-predicted map-projective rescue bypass was also rejected. Enabling
map-projective rescue for particle prior and bypassing the risk gate kept
`bareEquip02_lower 201_500` good, but pushed `bareEquip01_upper 201_500` to
`9.437mm / 5.964deg` direct mean. The regression means large particle-predicted
map-projective references can enter the wrong branch if they bypass the normal
reference risk gate.

Artifacts:

```text
dist/tracking-v3-stage185-particle-map-projective-rescue-01-02-201-500/
```

Retained rule: keep projective rescue available as a recovery reference, but do
not let particle-predicted map-projective references bypass the map risk gate or
silently become the normal reference path.

### Stage201: Low-Point TSDF Bypass For Raycast Reference Support

Date: 2026-06-12

Root cause update:

- The remaining `201_500` failures were not coarse-registration success-rate
  failures by themselves. On `bareEquip03_upper frame 85`, V3 had a very low
  coarse residual but only about `8.8k` fixed raycast-reference points, produced
  a wrong large-motion initial pose, and then failed legacy ICP. Legacy used the
  normal raycast reference, particle rough registration, and ordinary ICP at
  the same frame.
- The deeper gap was TSDF raycast reference starvation. V3 accepted frames were
  being filtered a second time by `FusionEligibilityPolicy` before reaching the
  legacy-octree TSDF used for raycast references. Legacy does not apply this
  tracking-quality eligibility gate between accepted tracking and its raycast
  reference TSDF.
- A full bypass of the fusion gate fixed `03` but regressed clean `04`, so it
  was rejected. The retained structure only bypasses the TSDF fusion gate for
  `FusionEligibilityReason::InsufficientPoints`; `LowOverlap` and other
  tracking-quality risks remain gated and are not promoted as projective
  grounded references.

Code-level retained behavior:

- `FusionEligibilityOptions::bypassFusionMapGateForInsufficientPoints`.
- `TrackingFusionSurfaceMap::integrate()` still records eligibility and keeps
  low-point frames ungrounded for projective-reference history, but it lets
  accepted low-point frames feed the TSDF raycast-reference map.
- `SlamSample` runtime defaults this bypass on and logs
  `bypassInsufficientPoints=true`.

Verification:

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage201-tsdf-lowpoint-bypass-03-04-201-500 --datasets bareEquip03_upper bareEquip04_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage201-tsdf-lowpoint-bypass-02-201-500 --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
```

Focused `201_500` results:

| row | V3 valid | legacy valid | common | direct mean mm/deg | direct p95 mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower` | 282 | 274 | 270 | `0.347 / 0.282` | `0.641 / 0.576` | `1.208 / 1.078` | none |
| `bareEquip03_upper` | 285 | 273 | 271 | `0.768 / 0.620` | `1.412 / 1.019` | `1.992 / 1.628` | none |
| `bareEquip04_upper` | 277 | 262 | 258 | `0.476 / 0.394` | `1.148 / 0.866` | `1.743 / 1.101` | none |

Important frame evidence:

- `bareEquip03_upper frame 85` changed from V3 missing to accepted.
- The same frame now uses coarse + legacy ICP with `legacyIcpUsed=1`,
  `legacyIcpCandidateResidual=0.019208`, `legacyIcpCandidateCorr=14772`,
  `legacyIcpFixedValid=23926`, and `legacyIcpMovingValid=58849`.
- TSDF fusion integration count for `bareEquip03_upper 201_500` is now `265`,
  not the over-broad full-bypass `288`, and not the starved pre-fix `190`.

Rejected experiment:

- `gateFusionMapIntegration=false` for all skipped eligibility reasons. It fixed
  `03` but regressed `bareEquip04_upper 201_500` to an adjacent relative
  threshold hit at `197->198` (`2.574mm / 1.736deg`), so it must not be kept.

### Stage224: Explicit TSDF Rescue Candidate Broadening Rejected

Date: 2026-06-13

Hypothesis:

- Restore mesh/map-projective/guide candidate evaluation even when
  `BasicTrackingPipeline` explicitly requests `TsdfRaycast` and TSDF adoption is
  disabled but rescue is allowed.
- The intent was to recover the stage201-style fallback candidate surface while
  keeping TSDF raycast as the primary request.

Result:

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage224-explicit-tsdf-rescue-01-03-201-500 --datasets bareEquip01_upper bareEquip03_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
```

| row | V3 valid | legacy valid | common | direct mean mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---:|---|
| `bareEquip01_upper 201_500` | 296 | 292 | 292 | `2.588 / 3.693` | `4.581 / 6.076` | `7->8`, source `208` |
| `bareEquip03_upper 201_500` | 278 | 284 | 272 | `1.093 / 0.754` | `4.444 / 3.554` | `20->21`, source `221` |

Interpretation:

- This was a clear regression and was reverted.
- The broad candidate restore made guide/mesh candidates dominate too often:
  `bareEquip01_upper` had `guideFrameReference=183` and
  `tsdfRaycastReference=116`; `bareEquip03_upper` had
  `guideFrameReference=239` and `tsdfRaycastReference=96`.
- Do not reintroduce full mesh/map-projective/guide evaluation under explicit
  `TsdfRaycast` rescue without a narrower structural rule. The regression is a
  branch-selection problem, not a missing-threshold problem.

Next:

- Re-run `bareEquip01_upper 201_500`; earlier evidence says its direct drift
  starts after a missing block, so it is likely a continuity/recovery-state
  issue rather than the low-point TSDF starvation fixed here.

### Stage226: Current 201_500 Focus Recheck

Date: 2026-06-13

Reason:

- After Stage224 was rejected, the next useful step was to recheck the current
  executable on the high-signal `201_500` rows rather than infer from stale
  artifacts.
- `bareEquip02_lower 201_500` was demoted as a first fix target for this pass:
  Stage201 legacy tracked frames `16..18` normally and missed frame `19`, while
  the current Stage225 legacy run failed frames `16..18`, triggered ReLOC at
  frame `18`, and then accepted a large frame `19` step. That direct RT jump is
  a legacy branch difference, not evidence that V3 fine ICP is continuously
  worse.

Commands:

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage226-current-01-201-500 --datasets bareEquip01_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage226-current-03-201-500 --datasets bareEquip03_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
```

Current focused results:

| row | V3 valid | legacy valid | common | direct mean mm/deg | direct p95 mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---:|---:|---|
| `bareEquip01_upper 201_500` | 294 | 287 | 284 | `0.960 / 1.139` | `1.462 / 2.062` | `2.046 / 1.395` | `150->151`, source `351` |
| `bareEquip03_upper 201_500` | 291 | 276 | 275 | `0.559 / 0.358` | `0.956 / 0.636` | `3.095 / 3.103` | `66->67`, source `267` |
| `bareEquip04_upper 201_500` | 288 | 269 | 269 | `0.574 / 0.488` | `1.287 / 1.107` | `0.992 / 0.798` | none |
| `bareEquip02_lower 201_500` | 290 | 273 | 271 | `17.917 / 10.526` | `21.879 / 11.250` | `17.996 / 10.880` | `18->19`, source `219`; legacy ReLOC branch mismatch |

Interpretation:

- The current `201_500` problem shape has changed from broad direct drift to
  a small number of adjacent branch splits.
- `bareEquip01_upper 201_500` is now close in direct RT and coverage; its
  remaining issue is a single translation-only adjacent exceedance at
  `150->151`.
- `bareEquip03_upper 201_500` has the clearest remaining real V3-vs-legacy
  precision issue in this interval: direct RT is good, but five adjacent
  relative hits remain, led by `66->67`, `148->149`, `149->150`, and
  `269->270`.
- `bareEquip02_lower 201_500` should not drive the next code change unless a
  fresh repeated run shows the same legacy ReLOC branch is stable. Stage201 and
  Stage225 legacy disagree in the early `16..19` window, so using direct RT
  alone there would chase baseline nondeterminism.

Next:

- Diagnose `bareEquip03_upper 201_500` around `66..70` and `148..150`.
  Compare final attempt kind, coarse usage, reference source, legacy ICP
  success/failure, residual, correspondence count, and legacy log behavior.
- Keep `bareEquip04_upper 201_500` as the control row because it currently has
  no adjacent threshold hit.

### Stage227: Coarse-Selected Path Uses A Single Fine Alignment

Date: 2026-06-13

Root cause:

- `BasicTrackingPipeline` already had the raycast-reference coarse path, but an
  accepted coarse-selected attempt could still be followed by a hidden
  prior-hypothesis fine alignment on the same reference.
- That made the pipeline violate the intended contract: one selected coarse
  estimate should feed one fine ICP path. A later prior-hypothesis attempt could
  steal the result back into a local prior basin even after map/raycast coarse
  had selected the correct reference basin.

Retained code behavior:

- Suppress the extra prior-hypothesis alignment whenever the selected attempt
  used coarse alignment.
- Keep the older suppression for accepted/failed
  `TsdfRaycast + ParticleFallback + legacyIcp` attempts.
- Update contract tests so the coarse-selected path expects two fine-aligner
  calls instead of three and no `finalAttemptKind=10` prior-hypothesis
  override.

Verification:

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest
dist\bin\Release\TrackingV3ContractTest.exe
cmake --build dist\build\x64 --config Release --target SlamSample
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage227-coarse-single-fine-03-04-201-500 --datasets bareEquip03_upper bareEquip04_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage227-coarse-single-fine-01-201-500 --datasets bareEquip01_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
```

Results:

| row | V3 valid | legacy valid | common | direct mean mm/deg | direct p95 mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---:|---:|---|
| `bareEquip03_upper 201_500` | 280 | 278 | 271 | `0.278 / 0.204` | `0.605 / 0.453` | `1.277 / 1.156` | none |
| `bareEquip04_upper 201_500` | 264 | 268 | 252 | `0.322 / 0.268` | `0.546 / 0.488` | `1.047 / 1.256` | none |
| `bareEquip01_upper 201_500` | 271 | 283 | 262 | `1.158 / 0.858` | `1.470 / 1.180` | `2.139 / 2.025` | `30->31`, source `231` |

Interpretation:

- The retained fix is strong for the original `03/04` coarse-vs-prior branch
  split. `03` improved from an adjacent max around `3.095mm / 3.103deg` to
  `1.277mm / 1.156deg`; `04` stayed clean.
- `01` remains a different problem. It is not the old hidden prior override:
  V3 and legacy both use particle/coarse style initialization, but V3 still has
  isolated adjacent peaks at `30->31`, `39->40`, and `144->145`.
- Legacy on those `01` windows uses normal `initSource=particle` plus ordinary
  ICP, no ReLOC. Example frame `31`: legacy `roughResidual=0.055869`,
  `residual=0.034409`, `corrCount=39847`; V3 `legacyIcpUsed=1`, but
  `legacyIcpCandidateCorr=9690`. This points to reference/current data
  equivalence and raycast-reference quality, not another validator threshold.

### Stage228/229: PointImage Input Equivalence Experiments Rejected

Date: 2026-06-13

Hypotheses tested and reverted:

- Stage228: keep a raw-validity `PointImage` snapshot for legacy-style
  coarse/fine adapters while leaving V3 tensors filtered by
  `SurfaceFrameIslandFilter`.
- Stage229: remove the extra normal finite/non-zero gate in
  `BuildTrackingV3LegacyPointImageSnapshot` so the V3 legacy `PointImage`
  current-frame valid count more closely matches legacy `InputFrameMat`.

Commands:

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage228-raw-legacy-pointimage-01-201-500 --datasets bareEquip01_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
python tools\run_slam_sample_dataset_matrix.py --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe --v3-config D:\code\slam-refactor\SlamSample\algPara.json --legacy-config D:\code\slam-refactor\SlamSample\algPara.json --output-root dist\tracking-v3-stage229-legacy-pointimage-normal-gate-01-201-500 --datasets bareEquip01_upper --ranges 201_500 --prune-extra-ply --timeout-sec 600 --finish-timeout-ms 600000
```

Results:

| experiment | V3 valid | legacy valid | common | direct mean mm/deg | adjacent max mm/deg | first adjacent hit |
|---|---:|---:|---:|---:|---:|---|
| Stage227 baseline, filtered snapshot | 271 | 283 | 262 | `1.158 / 0.858` | `2.139 / 2.025` | `30->31`, source `231` |
| Stage228 raw-validity snapshot | 265 | 286 | 258 | `2.193 / 2.150` | `5.602 / 8.355` | `1->2`, source `202` |
| Stage229 relaxed normal gate | 261 | 289 | 257 | `5.051 / 3.866` | `4.696 / 6.703` | `10->11`, source `211` |

Important observations:

- Stage228 disproved the simple "raw is closer to legacy" hypothesis. It made
  the early branch split much worse and was reverted.
- Stage229 did make some current-frame counts and correspondences look closer
  to legacy. For example frame `31` changed to `movingValid=110060` and
  `legacyIcpCandidateCorr=38612`, close to legacy `currValid=81353..110k`
  scale and `corrCount=39847`.
- Despite that local input improvement, the trajectory regressed immediately.
  V3 missed frames `5..9`, then accepted frame `10` using a stale
  `lastAcceptedFrameId=4` raycast context; the first adjacent split became
  `10->11` with V3 step `6.056mm` versus legacy `1.625mm`.

Decision:

- Both experiments are reverted. Do not reapply them as isolated fixes.
- The useful conclusion is narrower: V3's legacy-style adapters still need a
  cleaner data-equivalence boundary, but current point validity, raycast
  reference construction, and accepted/reference-anchor continuity are coupled.
  Changing only the current `PointImage` validity semantics can increase
  correspondences while making the trajectory worse.
- The next correct path is to compare the actual legacy raycast reference
  `_dataForTrack._referFrame` against V3 `TsdfRaycast` reference at the first
  remaining `01` adjacent peaks, especially reference support and stale-anchor
  behavior after missing blocks. Avoid another broad input-validity or threshold
  experiment.
