# Tracking V3 Phase 2m Root-Cause Analysis

Date: 2026-07-08

## Scope

This note analyzes why the current temporary Phase 2m speed path
(`enablePrimaryCoarseArbiter=true`, `deferPrimaryCoarseAlignment=false`)
can reach the `<=1.5x legacy` runtime band but still fails selected
branch/tail RT windows.

No parameter sweep, threshold tuning, or algorithm experiment was used for
this analysis. Evidence comes from existing logs/CSV outputs and the current
candidate-selection code.

Primary evidence paths:

- Failing row:
  `dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip03-upper-301-600\bareEquip03_upper\301_600`
- Passing comparison row:
  `dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip04-upper-000-300\bareEquip04_upper\000_300`
- Relevant code:
  `src\TrackingV3\Pipeline\BasicTrackingPipeline.cpp`
  and `src\TrackingV3\Init\HighestConfidencePoseInitializer.cpp`

## Short Conclusion

The Phase 2m tail RT outlier is not primarily caused by random arbiter bypass
or by simply skipping coarse alignment on the bad frame. It is also not, by
itself, enough to declare the output geometrically wrong.

At the failure center (`bareEquip03_upper 301_600`, `sourceIndex=596..597`),
V3 does run the primary coarse path. The coarse initializer is initially
available and selected, but the subsequent prior-hypothesis arbitration
replaces it with the constant-velocity/prior branch because the current
`fitScore` strongly favors the prior branch's ordered-reference ICP result.

Legacy behaves differently in the same low-observable tail: it accepts a
particle-initialized large jump with very low fixed overlap/correspondence.
That jump is not "clean" by V3's ordered-reference scoring, but it is the
legacy continuity path for this segment. V3's fit/continuity arbitration
therefore explains the same motion as smaller continuous steps and enters a
different pose branch. The adjacent RT failure at `296->297 @ sourceIndex=597`
is the observable pose-diagnostic result.

However, the mesh evidence changes the acceptance interpretation. The user
visually inspected:

```text
D:\code\slam-refactor\dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip03-upper-301-600\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply
```

and confirmed that the mesh has no visible issue. The generated V3/legacy
projection previews also showed high shape agreement for this row:

```text
V3 PCA bbox:     64.648 x 35.111 x 28.974 mm
Legacy PCA bbox: 65.538 x 35.015 x 29.063 mm
V3/legacy ratio: 0.986 x 1.003 x 0.997
```

Therefore this row should be treated as:

```text
strict RT branch mismatch, but visually acceptable fused mesh
```

not as a confirmed Tracking V3 geometry failure.

In other words:

```text
Phase 2m speed mechanism is real.
The remaining RT mismatch is a candidate-arbitration / low-observable branch
selection issue, but it is diagnostic rather than an automatic visual-failure
verdict. Do not respond by adding generic probes, cooldowns, or threshold
trial-and-error.
```

## Updated Working Conclusion

The newest conclusion is that Phase 2m is not invalidated by the
`bareEquip03_upper 301_600` RT outlier. That outlier is real as a pose-branch
diagnostic, but the user-confirmed mesh and close PCA bbox show it is not a
confirmed geometry failure. For the current efficiency phase, visual/mesh
parity must outrank strict RT parity.

This also means earlier rejected speed designs should be reviewed under a more
precise split:

```text
Can re-review:
  Candidates rejected mainly for isolated adjacent RT hits, if they had useful
  runtime movement and no known mesh/PLY failure.

Keep rejected:
  Candidates with visual collapse, layer-cake fusion, large V3-only missing
  blocks, reference starvation, non-equivalent ordered traversal, or changes
  that perturb legacy adapter semantics without an equivalence test.
```

The most important methodological correction is to stop treating RT as a
single-metric acceptance gate. Adjacent RT should locate where V3 and legacy
choose different branches; it should not by itself prove that the final fused
surface is worse.

## Timing Caveat: Legacy Feed Pacing

There is also a timing asymmetry in current `SlamSample` evidence:

```text
SlamSample.cpp:
  legacy main loop uses nFPS=22 and sleeps for 1000 / nFPS ms after each
  InputFrameMat call.
  SLAM_SAMPLE_LEGACY_TIMING feedFramesSec and runtimeRunSec include this sleep.

RunTrackingV3Smoke:
  TRACKING_V3_SMOKE_TIMING measures the V3 smoke runner without the same
  simulated per-frame feed pacing.

tools/run_slam_sample_dataset_matrix.py:
  the summary ratio uses V3 harnessTotalSec / legacy harnessTotalSec.
```

For a 300-frame row, the legacy simulated input delay is roughly:

```text
300 * floor(1000 / 22) ms = 13.5s
```

This means current wall-clock ratios are not sleep-neutral algorithm ratios.
They may make V3 look better relative to legacy than a pure algorithm-time
comparison would. Future timing reports should therefore include both:

```text
harness ratio:
  current end-to-end SlamSample wall-clock behavior

sleep-neutral ratio:
  legacy runtime minus measured/estimated feed sleep, compared with V3 runtime
```

Do not make a final `<=1.5x` or `<=0.8x` claim until the report states which
ratio is being used.

## Runtime Context

Phase 2m extra samples confirm the speed shape is worth preserving:

| Row | V3 runtime | Legacy runtime | Ratio | V3 poses | Adjacent RT |
| --- | ---: | ---: | ---: | ---: | --- |
| `bareEquip03_upper 301_600` | `28.711s` | `23.400s` | `1.227x` | `300/0` | FAIL at `sourceIndex=597` |
| `bareEquip04_upper 000_300` | `28.399s` | `23.030s` | `1.233x` | `301/0` | PASS |

The arbiter summaries are also consistent with a structural speed win:

```text
bareEquip03_upper 301_600:
considered=299 bypassed=142 bypassAccepted=141 largeStepRejected=150 lowReferenceRejected=7
coarseCalls=161 coarseSec=2.593

bareEquip04_upper 000_300:
considered=295 bypassed=191 bypassAccepted=187 largeStepRejected=104 lowReferenceRejected=0
coarseCalls=123 coarseSec=2.176
```

So the current question is not "does Phase 2m save time?" It does. The
question is why the tail branch can diverge even when V3 keeps full pose
coverage.

## Failure Window Evidence

Failing row: `bareEquip03_upper 301_600`.

The first adjacent RT hit is:

```text
296->297 @ sourceIndex=597
translation=5.057mm
rotation=9.993deg
```

V3 world steps around the failure:

| sourceIndex | V3 stepT |
| ---: | ---: |
| `595` | `3.075mm` |
| `596` | `5.655mm` |
| `597` | `3.369mm` |
| `598` | `3.834mm` |

Legacy world steps around the same source indices:

| sourceIndex | legacy stepT | legacy stepR | legacy note |
| ---: | ---: | ---: | --- |
| `596` | `4.732mm` | `2.328deg` | particle ICP success |
| `597` | `8.019mm` | `10.918deg` | particle ICP success, `largeJump=true` |
| `598` | `4.672mm` | `8.866deg` | particle ICP success |

Legacy `ICP_METRIC` evidence:

```text
frameId=296 success=true initSource=particle corrCount=2176 overlapFix=0.0128
stepT=4.732 stepRDeg=2.328 initToFinalT=0.914 initToFinalRDeg=0.807

frameId=297 success=true initSource=particle corrCount=1121 overlapFix=0.0066
stepT=8.019 stepRDeg=10.918 initToFinalT=3.747 initToFinalRDeg=4.178 largeJump=true

frameId=298 success=true initSource=particle corrCount=14753 overlapFix=0.0870
stepT=4.672 stepRDeg=8.866 initToFinalT=0.443 initToFinalRDeg=1.762
```

This matters because legacy is not avoiding the large jump. It explicitly
accepts a particle-initialized large jump in a low-observable tail window.

## What V3 Did On The Same Frames

At `sourceIndex=596`:

```text
referenceCoverage=0.004907
referenceLowObservable=1
primary coarse attempted=1
coarse residual=0.027988
coarse corr=6892
coarse selected in final summary=0

coarse / particle branch:
  priorSource=ParticleFallback
  orderedReferenceIcpFailed=1
  orderedReferenceIcpCandidateCorr=371
  legacyIcpAttempted=1
  legacyIcpFailed=1
  overlap=0.082269
  corr=567

prior-hypothesis branch:
  priorSource=ConstantVelocity
  orderedReferenceIcpUsed=1
  residual=0.026417
  overlap=0.588329
  corr=1109
  update=0.679mm
```

At `sourceIndex=597`:

```text
referenceCoverage=0.007430
referenceLowObservable=1
primary coarse attempted=1
coarse residual=0.019109
coarse corr=4432
coarse selected in final summary=0

coarse / particle branch:
  priorSource=ParticleFallback
  orderedReferenceIcpFailed=1
  orderedReferenceIcpCandidateCorr=226
  legacyIcpAttempted=1
  legacyIcpFailed=1
  overlap=0.000000
  corr=0

prior-hypothesis branch:
  priorSource=ConstantVelocity
  orderedReferenceIcpUsed=1
  residual=0.024843
  overlap=0.639136
  corr=1006
  update=1.386mm
```

At `sourceIndex=598`, after the branch split is already visible:

```text
referenceCoverage=0.101285
primary coarse attempted=1
coarse selected=1
legacyIcpUsed=1
legacyIcpCorr=13786
legacyIcpUpdate=1.844mm
```

So the evidence says:

- `596` and `597` are low-observable tail frames.
- V3 did not merely bypass coarse there; it attempted coarse.
- The final selected attempt became `priorHypothesis`.
- The prior branch looked much better under V3's ordered-reference fit metric.
- Legacy accepted a large particle jump at `597`, even with very low overlap.

## Why The Current Code Picks The Prior Branch

`HighestConfidencePoseInitializer` deliberately selects the coarse candidate
when it is a TSDF-raycast reference-particle basin:

```text
coarseUsable && coarseIsMapReferenceBasin -> selectedPriorSource=ParticleFallback
```

But `BasicTrackingPipeline` then builds a second `priorHypothesis` attempt
when a usable prior differs from the selected initializer. That alternate
attempt can replace the coarse attempt through `candidateBeatsCurrent()`.

The replacement score is:

```text
fitScore = residual / (sqrt(correspondenceCount) * overlap)
```

Lower is better. A candidate wins immediately when its fit dominates by the
`1.15x` dominance ratio; only near-ties fall back to continuity.

Computed from the actual CSV values:

| Frame | Candidate | residual | corr | overlap | fitScore |
| --- | --- | ---: | ---: | ---: | ---: |
| fail `596` | coarse / particle | `0.027988` | `567` | `0.082269` | `0.014287` |
| fail `596` | prior hypothesis | `0.026417` | `1109` | `0.588329` | `0.001348` |
| fail `597` | coarse / particle | `0.019109` | treated as `1` | clamped to `0.001` | `19.109` |
| fail `597` | prior hypothesis | `0.024843` | `1006` | `0.639136` | `0.001226` |
| fail `598` | coarse + legacy ICP | `0.014340` | `13786` | `0.115422` | `0.001058` |
| clean `294` | coarse / particle | `0.111370` | treated as `1` | clamped to `0.001` | `111.370` |
| clean `294` | prior hypothesis | `0.028529` | `1158` | `0.713933` | `0.001174` |

The prior branch is not winning by a marginal continuity tie. It dominates
the current fit score. This is why adding more generic probes or cooldowns
has been ineffective: the scoring model itself considers the prior branch
better in exactly the low-observable window where legacy's accepted answer is
a particle large jump.

## Why The Passing Row Does Not Fail

Passing comparison row: `bareEquip04_upper 000_300`.

It also has a low-observable prior-hypothesis case around `sourceIndex=294`:

```text
referenceCoverage=0.006654
primary coarse attempted=1
finalAttemptKind=priorHypothesis
coarse branch failed fine alignment
prior branch ordered-reference ICP succeeded
```

But legacy's local behavior after that point is not the same branch-risk
shape:

```text
frameId=296 legacy stepT=2.142 stepRDeg=1.279 corrCount=10539
frameId=297 legacy stepT=1.369 stepRDeg=0.432 corrCount=26208
frameId=298 legacy stepT=0.744 stepRDeg=0.310 corrCount=24167
```

There is no legacy `8mm / 11deg` accepted tail jump to preserve. The prior
branch remains compatible with the legacy trajectory, so adjacent RT passes.

This separates the real failure class from ordinary low-observable frames:

```text
Low observability alone is not enough to fail.
Failure occurs when low observability coincides with a legacy-accepted
particle large-jump branch that V3's ordered-reference fit metric prefers
to reinterpret as a smaller prior-hypothesis continuation.
```

## Visual Check Update

After the original RT-focused analysis, the V3 mesh for
`bareEquip03_upper 301_600` was inspected manually and confirmed visually OK.
Legacy mesh was regenerated under:

```text
dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip03-upper-301-600\bareEquip03_upper\301_600\analysis\legacy_mesh_regen\FinalFusionFront.ply
```

The comparison previews are:

```text
dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip03-upper-301-600\bareEquip03_upper\301_600\analysis\mesh_preview\bareEquip03_upper_301_600_principal_overlay.png
dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip03-upper-301-600\bareEquip03_upper\301_600\analysis\mesh_preview\bareEquip03_upper_301_600_thickness_overlay.png
```

Interpretation:

- RT adjacent outliers should remain useful for locating branch differences.
- RT adjacent outliers should not be a single-metric veto when the fused mesh
  is visually acceptable and PCA shape is close.
- For this efficiency phase, the acceptance priority should be speed plus
  visual/mesh parity. Strict RT remains a diagnostic warning, not an automatic
  rejection signal.

## Rejected Explanations

### Not "arbiter bypass randomly skipped coarse"

At the failure center, `frameSummaryCoarseAttempted=1`. The arbiter rejected
bypass due to large step / low reference, so coarse was actually run.

### Not "legacy ReLOC rescued the segment"

Legacy `ICP_METRIC` shows `reloc=false` for the relevant frames. The segment
was carried by particle initialization plus normal ICP, not by ReLOC.

### Not "missing-pose handling"

V3 has `300/0` valid poses on the failing row. The failure is a branch split
with full pose coverage, not a dropped-frame gap.

### Not "this RT outlier proves the mesh is bad"

The inspected V3 mesh for `bareEquip03_upper 301_600` has no visible issue,
and its PCA bbox is very close to the regenerated legacy mesh. The RT outlier
indicates a pose-branch mismatch relative to legacy, but in this row it does
not imply a user-visible fused-surface defect.

The user later reconfirmed this same V3 mesh visually OK:

```text
D:\code\slam-refactor\dist\tracking-v3-efficiency-1p5-phase2m-extra-bareEquip03-upper-301-600\bareEquip03_upper\301_600\v3\TrackingV3OctreeTsdfFusionMesh.ply
```

A separate timing-repair smoke V3 mesh was also visually confirmed OK:

```text
D:\code\slam-refactor\dist\tracking-v3-feed-neutral-timing-smoke\bareEquip04_upper\000_300\v3\TrackingV3OctreeTsdfFusionMesh.ply
```

So the current quality conclusion is stronger than the earlier RT-only read:
these known rows should remain in the visually acceptable bucket unless a later
comparison finds a specific mesh defect.

### Not "more speed work in CUDA/raycast can solve this directly"

CUDA/raycast residency may still be needed for the preferred `<=0.8x` target,
but it does not by itself explain the `sourceIndex=597` RT branch mismatch.
Given the visual confirmation, speed work can continue with this row recorded
as a strict-RT warning rather than a visual blocker.

## Structural Fix Direction

Do not solve this by tuning the existing numeric thresholds on the current
dataset. If this strict-RT mismatch later correlates with a visible mesh defect
on another row, the needed change is a different arbitration class:

```text
low-observable particle-large-jump arbitration
```

A credible implementation should:

1. Trigger only when primary coarse has already run or was explicitly rejected
   by the arbiter for large-step / low-reference reasons.
2. Treat a particle coarse candidate in a low-observable tail as a branch
   hypothesis, not merely as a local fit candidate.
3. Compare the candidate's downstream continuity over one or two subsequent
   frames, or keep it as a pending branch requiring confirmation, instead of
   letting same-frame ordered-reference fit always dominate.
4. Preserve Phase 2m's speed savings by avoiding broad accepted probes. The
   prior broad probe generated too many coarse calls and lost the speed win.
5. Avoid dataset-specific frame/sourceIndex rules.

The implementation shape should be closer to:

```text
If low-observable primary coarse is attempted and the current scoring prefers
a non-particle prior-hypothesis branch, do not immediately collapse the
particle branch. Keep the particle branch as pending recovery/confirmation
when legacy-like evidence indicates a plausible large jump, then require the
next frame to confirm or reject it.
```

The current code already has a pending recovery confirmation concept. The
next design should reuse that lifecycle boundary where possible instead of
adding another independent special-case validator.

## Practical Next Step

Before editing behavior, add or reuse diagnostics that report, per frame:

- selected final attempt kind,
- whether a particle coarse branch was replaced by prior hypothesis,
- low-observable coverage,
- coarse residual/corr,
- prior-hypothesis ordered ICP residual/corr/overlap,
- and whether the next frame would have confirmed the particle branch.

Then implement the smallest structural branch-retention change that only
affects the identified class. The verification target should start with:

1. `bareEquip03_upper 301_600` to confirm `sourceIndex=597` no longer splits.
2. `bareEquip04_upper 000_300` to ensure the clean prior-hypothesis case is
   not forced into an unnecessary particle jump.
3. The existing `201_500` controls before any broader claim.

The expected outcome is not necessarily faster than current Phase 2m. The
goal would be to preserve the Phase 2m speed band while reducing confirmed
visual branch/tail failures. For now, `bareEquip03_upper 301_600` should not
block Phase 2m on visual grounds.
