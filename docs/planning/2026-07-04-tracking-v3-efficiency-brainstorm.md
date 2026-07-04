# Tracking V3 Efficiency Brainstorm

Date: 2026-07-04

This note records the post-mortem and design brainstorm for the Tracking V3
efficiency push toward about `1.5x` legacy on repo-local `SlamSample`.

Scope is intentionally narrow:

- Use only `D:\code\slam-refactor` and built-in `SlamSample` artifacts.
- Do not use downstream projects.
- Do not tune thresholds by trial-and-error.
- Do not put `PointImage` / `RangeImage` back into V3 core, pipeline state,
  metrics, or optimizer-facing APIs.
- Treat the current replacement posture as: loose / visual parity `12/12`,
  strict adjacent RT parity `4/12`; stability is not the primary workstream
  unless a new efficiency design creates a clear regression.

## Evidence Base

The latest useful evidence comes from existing logs, CSVs, and summaries under:

- `dist\tracking-v3-efficiency-1p5-current\bareEquip04_upper\201_500`
- `dist\tracking-v3-efficiency-1p5-defer-final-volume-samebinary-focused-20260704\bareEquip04_upper\201_500`
- `dist\tracking-v3-efficiency-1p5-current-arbiter-after-ordered-sampling\bareEquip04_upper\201_500`
- `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-after-ordered-sampling\bareEquip01_upper\201_500`
- `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-after-ordered-sampling\bareEquip02_lower\201_500`
- `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-after-ordered-sampling\bareEquip03_upper\201_500`
- `dist\tracking-v3-efficiency-1p5-201-500-controls-arbiter-after-ordered-sampling\bareEquip04_upper\201_500`

Focused timing summary:

| Scenario | V3 total | Legacy total | Ratio | Map update | Reference | Coarse | Fine | ReLOC |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| current deferred final-volume | `43.768s` | `23.810s` | `1.839x` | `13.892s` | `11.060s` | `7.969s` | `2.719s` | `3.128s` |
| same-binary deferred final-volume | `41.030s` | `23.902s` | `1.717x` | `12.909s` | `10.167s` | `7.558s` | `2.601s` | `2.932s` |
| arbiter focused best | `34.706s` | `23.475s` | `1.478x` | `15.696s` | `9.480s` | `4.201s` | `2.615s` | `0.263s` |

Arbiter control timing:

| Control row | V3 total | Legacy total | Ratio | Map update | Reference | Coarse | Fine | Primary attempts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| bareEquip01_upper | `41.738s` | `23.687s` | `1.762x` | `16.796s` | `10.719s` | `6.488s` | `4.031s` | `138` |
| bareEquip02_lower | `36.597s` | `23.640s` | `1.548x` | `16.913s` | `9.843s` | `4.852s` | `2.501s` | `138` |
| bareEquip03_upper | `38.111s` | `23.479s` | `1.623x` | `16.178s` | `9.529s` | `7.249s` | `2.611s` | `159` |
| bareEquip04_upper | `34.943s` | `23.487s` | `1.488x` | `15.720s` | `9.604s` | `4.396s` | `2.547s` | `119` |

Legacy same-segment ICP evidence:

- Focused current-defer legacy: `302` `ICP_METRIC` rows, `269` successes,
  `initSource=particle` on `299`, `initSource=reloc_particle` on `3`.
- Same-binary legacy: `301` ICP rows, `271` successes,
  `initSource=particle` on `299`, `reloc_particle` on `2`.
- Arbiter focused legacy: `303` ICP rows, `264` successes,
  `initSource=particle` on `299`, `reloc_particle` on `4`.
- Arbiter controls are similar: normal legacy tracking overwhelmingly starts
  from `particle`, not from ReLOC.

The data says V3's remaining wall time is not fine alignment. After the
ordered-reference sampling fix, `fineSec` is around `2.5s` to `2.7s` on the
useful focused/control rows. The expensive buckets are coupled across:

- tracking-reference TSDF integration and raycast construction,
- map/update and guide/history refresh,
- final-volume lifecycle and flush,
- normal legacy particle primary coarse.

## Why The Previous Loop Failed

The repeated failed attempts were mostly rational local experiments, but they
were aimed at the wrong abstraction level.

### 1. Local Hotspots Were Not Independent Costs

Several changes reduced a visible counter but moved cost into another stage.
Examples:

- Deferring or suppressing final fusion shifted work into deferred flush,
  guide/history refresh, or mesh extraction.
- Suppressing routine tracking-reference updates saved local work but damaged
  reference continuity and produced branch risk on controls.
- Reusing or caching same-frame reference state had little upside because the
  current focused diagnostics already show about `304` reference rows for
  `300` frames; only a handful are extra same-frame builds.

The correct conclusion is that these are lifecycle costs, not duplicated calls
that can be safely deleted one by one.

### 2. Fine Alignment Became A Solved Subproblem

The ordered-reference ICP sampling fix was a real structural improvement:
it corrected the valid-candidate sampling semantics and retired most legacy ICP
use on controls. After that, `fineSec` became too small to carry the remaining
runtime reduction.

More attempts to skip ordered ICP, skip legacy ICP, or fast-accept after
initial geometry do not have enough remaining upside and carry tracking risk.

### 3. Primary Coarse Arbiter Proved The Target But Not The Equivalence

The best arbiter focused run hit the headline target:

- `34.706s / 23.475s = 1.478x`
- `primaryAttempts=118`, down from routine `300`
- focused adjacent RT was clean

But controls rejected it:

- `bareEquip03_upper` first adjacent hit at `66->67 @sourceIndex=267`:
  `2.534784mm / 1.649368deg`
- later outliers also appear around `259->260` and `260->261`

This means the arbiter removed a real legacy-particle correction role. It was
not just deleting redundant primary coarse work.

### 4. Guard Stacking Returned The Cost Without Solving The Branch

Broad accepted probes, cooldowns, ordinal rules, consecutive-bypass guards, and
similar mechanisms are structurally weak because the failure windows are mixed:
some outliers happen on bypassed frames, some after primary-coarse frames, and
some reflect lifecycle state carried across frames.

The broad accepted-probe attempt demonstrates the trap:

- focused V3 rose to `48.643s`
- `acceptedProbeSec=5.875s`
- `coarseCalls=271`
- focused strict RT still hit `286->287 @sourceIndex=487`

So the path gives back coarse savings and still does not guarantee stability.

## Brainstormed Improvement Families

### Family A: V3-Native Primary Initializer

Goal: preserve most arbiter savings while replacing the useful part of legacy
particle primary coarse with a V3-native initializer.

Core idea:

- Stop treating primary coarse as an all-or-nothing legacy adapter call.
- Introduce a V3-native primary initializer interface that produces a
  confidence-scored initial pose from ordered surface/reference data, retained
  recent surfaces, and motion-prior state.
- Keep legacy particle coarse as a fallback adapter during transition, but make
  the V3 initializer the normal path for frames that currently become arbiter
  bypasses.

What this must explain:

- Why focused arbiter can bypass about `181/298` considered frames without
  visual/adjacent RT failure.
- Why `bareEquip03_upper` windows need correction even though broad local
  probes are too expensive.
- How to detect a weak local basin without adding dataset-specific thresholds.
- How to avoid moving the cost into legacy ICP, ReLOC, or recovery churn.

Potential design shape:

- `PrimaryInitializer` interface:
  - input: current ordered `SurfaceTensor`, selected reference, motion prior,
    retained short history, frame quality summary;
  - output: candidate pose, covariance/confidence, degeneracy flags, and
    optional fallback request.
- `PrimaryInitializerArbiter`:
  - compares CV/LK/surface-correspondence candidate, ordered-reference local
    basin evidence, and retained-history consistency;
  - requests legacy particle only when the native initializer reports
    structural ambiguity, not by fixed cadence or cooldown.
- `LegacyParticlePoseAdapter` remains private adapter code and may continue to
  own `PointImage` / `RangeImage` internally.

Expected saving:

- The successful arbiter row shows the available coarse saving is about
  `3.7s` to `4.0s` on focused data versus routine primary coarse.
- A useful version can afford some native initializer cost if it preserves most
  of the `primaryAttempts` reduction and avoids broad probes.

Main risk:

- This is an algorithmic replacement, not a cleanup. It needs an equivalence
  argument against legacy particle's correction role, especially for
  `bareEquip03_upper`.

Verdict:

- Best first design candidate if the next implementation phase wants a direct
  route to `1.5x`.

### Family B: Reference/Fusion Lifecycle Split

Goal: reduce the `mapUpdate + reference` floor without skipping necessary
updates or serving stale raycasts.

Core idea:

- Treat tracking reference, guide/history, and final mesh production as three
  related consumers of surface data, not as loosely duplicated TSDF lifecycles.
- Introduce a shared versioned surface-state boundary so reference construction
  can reuse integration products without making the final mesh path the
  tracking-reference path.

What this must explain:

- Why `mapUpdateSec` remains around `13s` to `17s` even when coarse is reduced.
- Why `referenceSec` remains around `9.5s` to `11.1s` with about
  `284..288` raycast reference requests.
- How guide/history continuity is preserved without routine hard suppression.
- How final `TrackingV3OctreeTsdfFusionMesh.ply` output policy remains intact.

Potential design shape:

- `SurfaceStateStore`:
  - owns versioned integrated surface state;
  - separates tracking-reference-ready state from final-volume mesh state;
  - exposes immutable snapshots with version ids and residency metadata.
- `ReferenceProvider`:
  - consumes `SurfaceStateSnapshot`;
  - builds raycast/reference views incrementally where the surface version and
    camera pose make reuse semantically valid;
  - records whether a reference is fresh, reused, or incrementally updated.
- `FusionCommitPolicy`:
  - controls when final-volume updates must be flushed;
  - keeps guide/history refresh explicit rather than piggybacked on final mesh
    work.

Expected saving:

- The combined `mapUpdate + reference` floor is about `25s` to `27s` in current
  useful rows. A structural split does not need to remove all of it; a credible
  first milestone is a `3s+` reduction without changing primary coarse policy.

Main risk:

- This can become another cache/reuse trap if it only memoizes raycast outputs.
  The design must remove repeated lifecycle work, not just reuse same-frame
  geometry.

Verdict:

- Best medium-depth architectural candidate. It attacks the largest remaining
  floor but needs more design before code.

### Family C: Pipeline Scheduling And Overlap

Goal: reduce wall time by overlapping work that is currently serialized.

Core idea:

- Keep numerical semantics fixed, but allow reference preparation, final-volume
  flush, and selected map update tasks to run behind explicit lifecycle
  barriers.

Potential design shape:

- `TrackingPipelineScheduler` with dependency nodes:
  - current-frame alignment,
  - tracking-reference integration,
  - guide/history update,
  - deferred final-volume flush,
  - diagnostics/mesh extraction.
- Each node declares the minimum pose/surface version it consumes and produces.

Expected saving:

- There is visible wall-time work in final flush and reference/map update, but
  the current code path has already shown async/split experiments can disturb
  guide state. Scheduling alone is unlikely to be the first accepted cut unless
  it is built on a cleaner lifecycle boundary.

Main risk:

- It can hide coupling rather than remove it. If introduced before the
  reference/fusion boundary is clean, debugging branch regressions will get
  harder.

Verdict:

- Defer until Family B has explicit state/version boundaries.

### Family D: Micro-Optimization And Adapter Scratch Reuse

Goal: reduce allocations, temporary conversions, and wrapper overhead.

Rejected as the main route:

- Particle scratch/allocation micro-optimizations were already identified as
  insufficient.
- Native moving `PointImage` coarse shortcuts violate the intended V3 boundary
  if they leak legacy data types into V3 core.
- Small adapter copies cannot plausibly remove the remaining `8s+` gap to the
  target.

Verdict:

- Only do this opportunistically after a larger boundary is chosen.

## Recommended Direction

The best next route is a two-track design, not another single-switch experiment.

### Track 1: Design V3-Native Primary Initializer First

Reason:

- It has the clearest proven upside because arbiter already demonstrated
  `1.478x` focused runtime.
- The rejected control row tells exactly what the missing equivalence is:
  preserve the legacy particle correction role on branch-risk windows without
  broad probes.

First design deliverables:

1. Offline classify arbiter rows by accepted bypass, primary coarse, and later
   adjacent RT outlier windows using existing CSV/log artifacts.
2. Identify signals that are structural rather than thresholds:
   reference version freshness, retained-history agreement, local basin
   consistency, and native ordered-reference update shape.
3. Define `PrimaryInitializer` and `PrimaryInitializerArbiter` interfaces.
4. Keep legacy particle fallback behind `LegacyParticlePoseAdapter`.
5. Estimate expected focused saving before coding:
   - target primary attempts near the arbiter focused/control profile,
   - no broad accepted probe,
   - no routine legacy ICP expansion.

Acceptance gate before implementation:

- The design must explain `bareEquip03_upper` windows `66->67`,
  `259->260`, and `260->261` without fixed frame ordinals or dataset-specific
  constants.
- The expected saving must be at least `3s` on the focused row.

### Track 2: Prepare Reference/Fusion Lifecycle Design In Parallel

Reason:

- Even with arbiter, `mapUpdate + reference` remains about `25s`.
- This is the real floor after coarse is reduced.

First design deliverables:

1. Map current consumers of tracking-reference TSDF, guide/history, final mesh,
   diagnostics, and retained surfaces.
2. Define a versioned `SurfaceStateSnapshot` concept with CPU/CUDA-ready
   residency metadata.
3. Separate reference freshness from final mesh flush policy.
4. Specify diagnostics needed to prove work was removed, not moved:
   - reference version id,
   - surface update version id,
   - raycast build reason,
   - guide refresh reason,
   - final-volume flush reason.

Acceptance gate before implementation:

- The design must remove or combine a full lifecycle stage, not just cache a
  same-frame raycast.
- It must preserve guide/history continuity and final
  `TrackingV3OctreeTsdfFusionMesh.ply` output.
- It must have a credible `3s+` focused-row saving independent of primary
  coarse changes.

## What Not To Do Next

Do not spend the next iteration on:

- threshold sweeps,
- cooldown / ordinal / consecutive-bypass rules,
- broad accepted probes,
- same-frame raycast caches,
- hard suppression of routine tracking-reference updates,
- final flush only cuts,
- skipping fine alignment as the headline optimization,
- putting `PointImage` / `RangeImage` into V3 core,
- measuring only focused `bareEquip04_upper` without the `201_500` controls
  once a candidate looks good.

These are already either too small, semantically unsafe, or known to shift cost
into another bucket.

## Proposed Next Planning Step

Write a focused design document for Track 1:

```text
docs/planning/2026-07-04-tracking-v3-primary-initializer-design.md
```

That document should not include code yet. It should define:

- the native initializer interface,
- the structural confidence signals,
- the fallback contract to legacy particle,
- the CSV/log evidence needed to validate the design,
- the minimum focused/control run matrix for acceptance.

Only after that design has a concrete equivalence story should the next code
change begin.
