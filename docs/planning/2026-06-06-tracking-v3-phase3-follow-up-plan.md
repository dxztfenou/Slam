# Tracking V3 Phase 3 Follow-up Plan - 2026-06-06

## Purpose

This document turns the May 12 Tracking V3 overview design into the next
execution plan after the current Stage 156 work.

The core position is:

- Phase 1 ended at Stage 127.
- Phase 2 closed at Stage 143 as a baseline freeze, not final parity.
- Phase 3 has already built and exercised the plugin boundaries, but has not
  yet achieved robust V3-vs-legacy parity on the 12 real-data pairs.
- The next work should continue structural fixes, not one-off threshold chasing.

## Source Documents

- Overview design:
  `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-12-tracking-v3-overview-design.md`
- Aggressive refactor plan:
  `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-12-aggressive-tracking-refactor-plan.md`
- Architecture review:
  `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-13-tracking-v3-architecture-review.md`
- Phase 2 closure:
  `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-26-tracking-v3-phase2-baseline-closure.md`
- Current active plan:
  `docs/planning/task_plan.md`
- Current active findings:
  `docs/planning/findings.md`
- Current Stage 156 matrix artifact:
  `docs/planning/2026-06-05-tracking-v3-12-pair-catchup-table.md`
- Trusted Stage 159 matrix artifact:
  `docs/planning/2026-06-06-tracking-v3-stage159-trusted-matrix.md`
- Stage 160 particle-reference rescue artifact:
  `docs/planning/2026-06-06-tracking-v3-stage160-particle-reference-rescue.md`
- Arbitration slimming artifacts:
  `docs/planning/2026-06-05-tracking-v3-arbitration-slimming-plan.md`
  and
  `docs/planning/2026-06-05-tracking-v3-arbitration-inventory.md`

## Current State

### What Is Already Real

The May 12 design is no longer only a sketch. These pieces are already present
or actively used:

- `SurfaceFrame` / `SurfaceTensor` / `SurfaceStorage` as the canonical frame
  model.
- A V3 pipeline with explicit stage contracts.
- `ReferenceProvider`, `MotionPriorEstimator`, `FineAligner`, `PoseValidator`,
  `ReLOCAdapter`, `StateCommitStage`, `TrackingMetricsSink`, and
  `OptimizationScheduler` boundaries.
- `SlamSample` V3 real-data execution.
- V3 world-pose diagnostics, pose diagnostics, reference diagnostics, RT plots,
  and subset-capable matrix runner support.
- TSDF/marching-cube mesh output through V3.
- ReLOC pose-bearing contract.
- Retained accepted-frame snapshots so `lastAcceptedFrame` no longer points at
  transient input-frame storage.

### What Is Not Solved

- The 12-pair V3-vs-legacy matrix has not reached final parity.
- Stage 159 is the current trusted full-matrix refresh: loose `4/12`, strict
  coverage plus adjacent-safe `1/12`.
- Stage 160 fixed the `bareEquip01_upper 201_500` coverage collapse in a
  focused run, but it has not been folded into a new full-matrix count and does
  not yet solve direct RT parity.
- V3 is still much slower than legacy. Efficiency is explicitly lower priority
  until accuracy and stability converge.
- V3 `GlobalOptimization()` no longer reports successful tracking-only placeholder work;
  until an optimization backend is installed it returns unsupported/failure.
- Fusion ownership after recovery is still incomplete: tracking continuity can
  recover before TSDF/reference ownership is safe to promote.

## Operating Rules

1. Keep the work local to this checkout and `SlamSample` unless explicitly told
   otherwise.
2. Preserve public `SlamInterface` semantics.
3. Do not move `PointImage` / `RangeImage` back into V3 core.
4. Do not modify ReLOC internals. Only adapter, trigger, result integration,
   and diagnostics are normal surfaces.
5. OptimizationBackend is being developed in a separate worktree. Do not
   duplicate that implementation in the main tracking worktree; absorb it later
   when the user explicitly asks.
6. Do not promote LK, GICP, robust ICP, particle reference initialization, or
   any other candidate to default because it improves one segment.
7. Do not make threshold-only fixes for one dataset. A numeric gate change must
   be justified by a structural state or ownership model.
8. Preserve RT evidence:
   - valid/missing world poses;
   - common valid frames;
   - direct RT mean/p95/max;
   - relative and adjacent-relative RT mean/p95/max;
   - first threshold hit;
   - top outliers;
   - legacy behavior at V3 failure frames.
9. Use absolute config paths in matrix runs. A relative config path can silently
   fall back to executable defaults when the runner changes working directory.
10. Keep only required artifacts. Preserve CSV, summary, RT plots, and
   `TrackingV3OctreeTsdfFusionMesh.ply`; prune large diagnostic point-cloud PLYs.

## Acceptance Levels

The next stages should not use a single pass/fail label. Use these levels:

| Level | Meaning | Required evidence |
|---|---|---|
| L0 crash-safe | Process exits cleanly and `Finish status=0` | no `readFloat3`, access violation, or `0xC0000005` |
| L1 coverage-safe | V3 valid pose count is close to or better than legacy | valid/missing spans, no large V3-only missing block |
| L2 adjacent-safe | No meaningful single-frame branch split | adjacent relative RT below `2mm / 2deg`, or an explained isolated outlier |
| L3 direct-safe | No major accumulated drift | direct RT mean/p95/max within agreed matrix thresholds |
| L4 replaceable | Stable across all 12 pairs | full matrix summary, plots, no special-case config |

Do not call a change complete at L4 because it passes L0-L2 on one dataset.

## Stage Plan

### Stage 157 - Baseline Hygiene And Runner Contract

Goal: make the next matrix rerun trustworthy before more algorithm work.

Tasks:

- Add or document a runner contract that separates V3 config and legacy config.
- Require absolute config paths in generated command summaries.
- Add a warning or failure when a requested config path does not exist from the
  actual run working directory.
- Preserve `--prune-extra-ply`.
- Keep a note that `dist/tracking-v3-retained-frame-fix-rt` is an invalid
  relative-config artifact and should not be used for conclusions.
- Prefer a fresh output root for the next trusted full matrix.

Acceptance:

- A small paired run produces non-degenerate common valid frames.
- `run_results.csv` command lines show absolute config paths.
- `comparison_results.csv` and summary plots are generated.

Recommended verification:

```powershell
python tools/run_slam_sample_dataset_matrix.py `
  --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe `
  --v3-config D:\code\slam-refactor\SlamSample\algPara.json `
  --legacy-config D:\code\slam-refactor\SlamSample\algPara.json `
  --output-root D:\code\slam-refactor\dist\<trusted-output-root> `
  --datasets bareEquip04_upper `
  --ranges 201_500 `
  --prune-extra-ply
```

If V3 and legacy need different backend JSONs, keep them explicit in
`--v3-config` and `--legacy-config`; do not rely on a relative `--config` path.

### Stage 158 - Close SurfaceFrame Lifetime Fix

Goal: finish the retained accepted-frame snapshot fix as a baseline structural
stability improvement.

Current evidence:

- Contract test covers mutation of original input buffer after first accepted
  frame.
- `bareEquip01_upper 0..38` exits cleanly with `Finish status=0`.
- Focused real-data checks show no lifetime crash.
- `bareEquip04_upper 201..500` with valid absolute-config RT comparison is now
  stable enough to use as an evidence point.

Tasks:

- Review the retained-frame implementation for all stored frame pointers:
  `lastAcceptedFrame`, reference anchor frame, reference requests, and alignment
  requests.
- Audit whether any other V3 component stores a `SurfaceFrame` whose tensors
  point into an input owner with shorter lifetime.
- Keep the implementation local unless a second owner requires a reusable
  retained-frame utility.
- Keep ReLOC pose-bearing changes separate in review notes if they are in the
  same diff.

Acceptance:

- `TrackingV3ContractTest` passes.
- `SlamSample` crash segment `bareEquip01_upper 0..38` passes.
- One full-length hard segment such as `bareEquip04_upper 201..500` passes L0
  and produces valid V3 diagnostics.

Verification:

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
```

### Stage 159 - Trusted 12-Pair Matrix Refresh

Goal: update the stale `5/12` loose and `2/12` strict count with a trustworthy
current matrix.

Dataset scope:

- `bareEquip01_upper`: `D:\Data\output260128_CastModel_bareEquip_01\Upper`
- `bareEquip02_lower`: `D:\Data\output260128_CastModel_bareEquip_02\Lower`
- `bareEquip03_upper`: `D:\Data\output260128_CastModel_bareEquip_03\Upper`
- `bareEquip04_upper`: `D:\Data\output260128_CastModel_bareEquip_04\Upper`

Ranges:

- `0..300`
- `201..500`
- `301..600`

Rules:

- `step=1`.
- Timeout `600s` per run.
- Use absolute config paths.
- Do not keep bulky diagnostic PLYs.
- Keep CSV, summaries, RT plots, and V3 TSDF mesh.

Required table columns:

- V3 valid and missing spans.
- Legacy valid and missing spans.
- Common valid frames.
- Direct RT mean/p95/max.
- Relative RT mean/p95/max.
- Adjacent source-index relative RT mean/p95/max.
- First threshold hit.
- Top outlier.
- Legacy behavior at V3 failure frames:
  `initSource`, ICP success, `roughResidual`, residual, `corrCount`, ReLOC.

Acceptance:

- The full matrix produces a new current count for:
  - loose close-to-legacy pairs;
  - strict adjacent-safe pairs;
  - crash/stability failures;
  - V3-only missing-block failures.
- `docs/planning/2026-06-05-tracking-v3-12-pair-catchup-table.md` is either
  updated or superseded by a new dated table.

### Stage 160 - Re-rank Remaining Work

Goal: decide the next algorithm target from the refreshed matrix, not from
memory or a single fresh run.

Expected current priority before refresh:

1. `bareEquip03_upper 301..600`: true adjacent split remains in the latest
   local-anchor provisional run.
2. `bareEquip03_upper 201..500`: still has adjacent branch-split evidence after
   anchor split.
3. `bareEquip01_upper 201..500`: adjacent relative looks clean, but direct drift
   remains high; treat as accumulated/systematic offset, not a fresh split.
4. `bareEquip04_upper 301..600`: improved by local-anchor provisional history
   but still not fusion parity.
5. `bareEquip02_lower 201..500`: mostly improved, remaining failures appear
   narrower.

Ranking rule:

- Adjacent relative divergence outranks direct drift.
- V3-only missing block outranks a small direct offset.
- A case where legacy itself fails or misses heavily is a noisy baseline and
  should not drive risky defaults.
- A case that improves only by changing thresholds should not be promoted until
  it is explained structurally.

Acceptance:

- A short ordered list is added to `docs/planning/findings.md` or the current
  matrix artifact.
- The next code stage names one primary target and one control target.

### Stage 161 - Provisional Graduation Design

Goal: solve the current structural bottleneck where tracking continuity recovers
but fusion/reference ownership remains unsafe to promote.

Problem statement:

- Grounded-confirmed quarantine protects the map from wrong recovery chains.
- Reference-only provisional history improves projective local anchoring.
- However, a long provisional chain can become all-provisional, leaving no
  fusion-eligible frames for map-projective to become grounded.
- Immediate graduation after a consecutive accepted frame was rejected because
  it worsened RT.

Design direction:

Introduce explicit recovery ownership states:

| State | Meaning | Can update history | Can update motion prior | Can update projective history | Can update TSDF | Can become reference anchor |
|---|---|---:|---:|---:|---:|---:|
| `GroundedAccepted` | accepted from grounded reference and fusion eligible | yes | yes | yes | yes | yes |
| `QuarantinedAccepted` | tracking pose accepted after recovery but not map trusted | yes | yes | no or local only | no | no |
| `ReferenceOnlyProvisional` | accepted recovery used only for local projective continuity | yes | yes | yes, local only | no | no |
| `GraduationCandidate` | provisional chain has enough independent confirmation | yes | yes | yes | pending | pending |
| `GraduatedAccepted` | provisional chain confirmed safe for map ownership | yes | yes | yes | yes | yes |
| `DiscardedRecovery` | recovery chain failed confirmation | optional | optional | no | no | no |

Graduation should require independent confirmation, not just consecutive
acceptance. Candidate confirmation signals:

- a grounded reference wins again;
- adjacent relative RT against nearby legacy/control window stays below limit;
- projective local step remains sane across multiple frames;
- residual, overlap, correspondence count, and frame valid point ratio stay
  coherent;
- pose direction is consistent with motion-prior history;
- no single provisional source owns both the reference and the acceptance proof.

Implementation surfaces:

- `BasicTrackingPipeline` ownership state.
- `StateCommitStage` / map update mode.
- `SurfaceMapIntegrationMode`.
- `ReferenceProvider` candidate summaries.
- `TrackingV3ReferenceDiagnostics.csv`.
- `TrackingV3PoseDiagnostics.csv`.
- contract tests for graduation and non-graduation cases.

Primary target:

- `bareEquip04_upper 301..600`, because local-anchor provisional history already
  improves RT but TSDF remains under-integrated.

Control target:

- `bareEquip03_upper 301..600`, because it still has a true adjacent split and
  should prevent overfitting the graduation policy to `04`.

Acceptance:

- `04_upper 301..600` improves map/TSDF frame count without worsening direct
  or adjacent RT.
- `03_upper 301..600` does not regress and does not hide the true adjacent
  split behind more accepted bad frames.
- No new default threshold-only config is required.

### Stage 162 - Reference Ownership Simplification

Goal: reduce the number of default pose winners so the pipeline can be reasoned
about.

Current risk:

- Reference provider arbitration, motion-prior fallback, fine-aligner recovery,
  pipeline retry, TSDF rescue, and ReLOC can all influence the final accepted
  pose.
- Local changes can improve one segment while creating a different branch split.

Tasks:

- Define a primary reference path and one explicit recovery path per failure
  class.
- Keep PCL/GICP adoption default-off unless a grounded target proves it is safe.
- Keep legacy particle reference initialization do-not-promote unless isolated
  as a diagnostic adapter with clear ownership.
- Make TSDF rescue ownership explicit rather than hidden inside a broad fallback
  policy.
- Remove or demote low-confidence constant-velocity/centroid fallbacks only
  after control-pair evidence says coverage will not collapse.

Acceptance:

- The inventory in
  `docs/planning/2026-06-05-tracking-v3-arbitration-inventory.md` is updated
  with a reduced default path.
- The full matrix does not lose major valid-pose coverage.
- `bareEquip02_lower 201..500` and `bareEquip04_upper 201..500` do not regress
  to the over-broad slimming failure mode.

### Stage 163 - Legacy Particle Principle As A V3 Adapter

Goal: borrow the principle that helps legacy without moving legacy ownership
back into V3 core.

Observed legacy behavior:

- Several V3 outliers are not saved by ReLOC.
- Legacy often uses `initSource=particle` followed by normal ICP success.
- The useful principle is coarse registration before fine ICP, not legacy
  worker/manager state or `PointImage` as a V3 core type.

Tasks:

- Design a `ParticleRoughPriorAdapter` or equivalent behind
  `MotionPriorEstimator` / `PoseInitializer`, not inside map ownership.
- Ensure the adapter produces a candidate with:
  - pose;
  - confidence;
  - rough residual;
  - correspondence count or sampled support;
  - frame/source context;
  - explicit data conversion boundary.
- Do not let it directly commit or promote reference anchors.
- Compare it against LK/projective candidates through the same candidate scoring
  and validator path.

Primary targets:

- frames around legacy particle wins in `bareEquip03_upper 301..600`;
- `bareEquip04_upper 301..600` top adjacent outliers;
- any refreshed matrix row where legacy ICP succeeds with particle init and V3
  accepts a bad TSDF/projective jump.

Acceptance:

- Adjacent relative outliers improve on the primary target.
- No broad direct RT regression appears on `02/04 201..500`.
- Diagnostics clearly show when the particle adapter wins and why.

### Stage 164 - True Adjacent Split Investigation

Goal: remove the strongest current adjacent divergences by diagnosing candidate
ownership, not by relaxing gates.

Likely cases before refresh:

- `bareEquip03_upper 301..600`: local-anchor provisional result still has
  `177->178/sourceIndex=478` as a true adjacent outlier.
- `bareEquip03_upper 201..500`: anchor-split result still has first adjacent
  hit around `64->65/sourceIndex=265`.

Required diagnosis:

- Compare V3 final committed pose, all attempted aligner candidates, and legacy
  ICP metrics at the same source indices.
- Mark whether the outlier follows a missing frame or is a true adjacent
  single-frame split.
- Identify whether V3's winning candidate had:
  - worse residual but better continuity;
  - better residual but wrong reference ownership;
  - low correspondence;
  - stale reference;
  - ungrounded reference;
  - failed guide reference;
  - missing particle rough prior.

Acceptance:

- The first adjacent threshold hit is removed or explained by legacy instability.
- Direct RT improves or at least does not worsen.
- A control pair confirms no hidden branch split was introduced.

### Stage 165 - Accumulated Direct Drift Investigation

Goal: address rows where adjacent relative is clean but direct RT remains high.

Likely case:

- `bareEquip01_upper 201..500` after anchor split: no adjacent threshold hit,
  but direct RT remains high.

Interpretation:

- This should not be treated as a single bad ICP frame.
- Possible causes include systematic prior/reference bias, early branch offset,
  pose convention drift, or accumulated small local differences.

Tasks:

- Plot direct error over source index and identify whether error ramps, steps,
  or stays as a constant offset.
- Compare cumulative translation and rotation trends.
- Inspect early common frames before the direct offset becomes large.
- Check whether V3 and legacy valid sets differ enough to bias direct comparison.
- Avoid changing adjacent-recovery logic for a direct-only problem.

Acceptance:

- The direct-drift mechanism is classified as offset, ramp, or post-missing
  accumulated drift.
- A targeted structural fix is proposed only if the mechanism is clear.

### Stage 166 - Optimization Backend Prework

Goal: prepare global optimization without polluting tracking.

This stage should wait until tracking pose diagnostics and ownership state are
stable enough to produce useful pose graph inputs.

Tasks:

- Define `OptimizationBackend` request/result data structures behind
  `OptimizationScheduler`.
- Export a pose graph request for accepted/fusion-eligible frames.
- Include factors from:
  - adjacent accepted pose steps;
  - grounded-reference confidence;
  - residual and overlap;
  - correspondence count;
  - frame quality;
  - optional legacy comparison data for offline evaluation only.
- Prototype an offline backend first, preferably GTSAM if available and license
  constraints fit; otherwise g2o/Ceres/self-owned pose-graph solve.
- Compare optimized pose CSV before touching TSDF re-fusion.

Acceptance:

- `GlobalOptimization()` remains API-compatible.
- Tracking path does not depend on optimizer success.
- Offline optimized pose CSV improves direct RT on selected windows without
  destroying adjacent consistency.

### Stage 167 - Efficiency Pass After Quality

Goal: reduce runtime only after accuracy/stability changes are validated.

Candidate areas:

- nearest search and correspondence pruning;
- TSDF extraction cadence;
- diagnostic output volume;
- map-projective candidate construction;
- repeated tensor copies after retained-frame ownership is settled;
- CPU/GPU backend boundary if CUDA becomes real.

Rules:

- No performance change should alter the winning pose candidate unless the
  change is explicitly an algorithm change and is revalidated as such.
- Use the full or focused matrix before and after the change.
- Keep efficiency results separate from accuracy results.

## Immediate Next Steps

1. Finish Stage 158 review and commit preparation only when requested.
2. Harden Stage 157 runner/config contract before the next full matrix.
3. Run Stage 159 trusted 12-pair refresh with absolute configs and PLY pruning.
4. Re-rank with Stage 160.
5. Start Stage 161 provisional graduation design using `04_upper 301..600` as
   the primary target and `03_upper 301..600` as the control.

## Stop Conditions

Stop and write findings before more code changes if any of these happen:

- A run uses a missing or relative config and produces degenerate common frames.
- A fix improves one pair but regresses direct RT badly on another pair.
- A change increases valid pose count by accepting a known wrong pose island.
- A candidate requires moving `PointImage` / `RangeImage` into V3 core.
- A proposed ReLOC change touches internals rather than adapter/result wiring.
- A full matrix cannot reproduce the focused improvement.

## Deliverables Checklist

For each promoted structural change:

- contract test;
- focused V3/legacy pair with RT plots;
- at least one control pair;
- updated planning/progress note;
- no large diagnostic PLYs retained;
- `git diff --check`;
- build/test command appropriate to touched files.
