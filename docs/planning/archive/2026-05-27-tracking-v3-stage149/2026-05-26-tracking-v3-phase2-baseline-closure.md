# Tracking V3 Phase 2 Baseline Closure

Date: 2026-05-26

## Purpose

This document closes Phase 2 as a baseline freeze, not as final tracking parity.
The current V3 path can run long real-data smoke segments through runtime,
history, reference arbitration, validation, TSDF backend, and continuous TSDF
fusion. It still has larger world-RT drift than the legacy reference, so the
remaining errors become Phase 3 regression windows.

## Fixed Artifacts

- V3 output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
- Legacy reference output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`
- V3 mesh: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`
- Legacy mesh: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare\FinalFusionFront.ply`
- V3 world RT: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3WorldPoseDiagnostics.csv`
- Legacy world RT: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare\LegacyWorldPoseDiagnostics.csv`

The `legacy_compare` directory is a fixed reference answer. Refresh it only when
the data segment, legacy code, runtime config, or comparison contract changes.

## Baseline Policy

The active baseline is explicit:

- `trackingV3.fallbackPolicy=legacyRaycastParticleReferenceRescue`
- Deferred TSDF raycast reference rescue is enabled.
- Reference-bound legacy particle initialization is enabled inside the
  `FineAligner` boundary.
- Global TSDF raycast adoption remains disabled.
- Sequential motion-prior legacy particle fallback remains separate.

This is a bridge preset. It keeps old `PointImage` construction inside backend
or fine-aligner adapters and does not reintroduce the old worker/manager chain
or old data types into V3 core.

## Phase 2 Completed

Phase 2 produced the first useful continuous V3 TSDF fusion baseline:

- V3 now reaches accepted history, reference summaries, pose diagnostics, world
  RT export, fusion eligibility, and octree TSDF mesh export on long real data.
- The positive `0..400 step=2` preset had `192` V3 world poses, missing only
  `1-3;11;91;100;105;143;188`, with mesh `107564` vertices / `205275` faces /
  PCA `72.327 x 53.442 x 29.677`.
- The same `0..400` baseline compared against fixed legacy over `175` common
  poses with direct world-RT average `2.946mm / 3.285deg`; first threshold hit
  was frame `111`.
- The expanded `0..800 step=2` run confirmed V3 can keep producing a full TSDF
  mesh at larger scale, but also exposed residual drift and missing spans.

## 0..800 Closure Evidence

Legacy `0..800 step=2`:

- Mesh: `142873` vertices / `274167` faces / PCA `70.035 x 54.005 x 34.945`
- World poses: `355/401`, missing `46`
- Cumulative translation: `694.626mm`
- Max accepted step: `13.961mm`
- Legacy log summary: `ICP_SUMMARY attempted=395 success=355 failure=40 relocTriggered=6 relocSuccess=0`

V3 `0..800 step=2`:

- Mesh: `171443` vertices / `324215` faces / PCA `73.089 x 53.539 x 35.872`
- World poses: `328/401`, missing `73`
- Runtime: `loadedFrames=401`, `processedFrames=401`, `historySize=328`
- Fusion eligibility: `evaluated=328`, `eligible=328`, `integrated=328`, `skipped=0`
- Reference distribution: `guideFrameReference=228`, `tsdfRaycastReference=124`,
  `pointMapFallback=49`, `raycastRefSuccess=397/401`
- Direct same-frame world-RT over `313` common accepted poses:
  average `9.112mm / 7.018deg`, median `5.916mm / 5.947deg`,
  p90 `27.002mm / 19.128deg`, max `29.787mm / 20.922deg`

Fresh CSV recheck for this closure found the first direct threshold hit at
frame `111` / sourceIndex `220` with `5.335mm / 6.426deg`. It also confirmed
four adjacent relative-motion threshold hits, with the first around
`256 -> 257`, and a large cross-hole relative jump around `275 -> 321`
of about `34mm / 26.5deg`.

## Residual Regression Windows

Carry these windows into Phase 3:

- Frame `111` / sourceIndex `220`: first persistent direct world-RT threshold
  hit in both `0..400` and `0..800` comparisons.
- Frame pair `256 -> 257` / sourceIndex around `512`: first large adjacent
  relative-motion hit in the expanded run.
- V3 missing spans `276..320` and `322..329`: long-segment break exposed by
  `0..800`, while legacy has a shorter overlapping miss interval and scattered
  misses.
- Cross-hole comparison `275 -> 321`: large inherited pose discontinuity after
  the V3 missing span.

These are reference/pose arbitration problems under bad local anchors, not a
TSDF fusion admission failure. In the expanded run, V3 fused every accepted pose.

## Negative Experiments To Avoid Repeating

- Do not globally enable TSDF raycast adoption as a default shortcut.
- Do not tighten grounded gates globally until coverage collapse is ruled out.
- Do not force TSDF retry from the pipeline without a per-frame reason and RT
  comparison.
- Do not narrow accepted ordered-reference feedback globally to TSDF-only.
- Do not recreate `ParticleTrack` per reference-bound attempt as a default.
- Do not use blind nearest-neighbor GICP as a replacement for grounded
  projective/map-to-frame alignment.

## Phase 3 Entry Rules

Phase 3 may start after this closure, but only behind V3 interfaces:

- First target: diagnostic `LkMotionPrior` behind `MotionPriorEstimator`.
- Keep Particle as fallback and benchmark comparison during the transition.
- Evaluate GICP / robust ICP only as `FineAligner` candidates against a selected
  grounded reference and known initial pose.
- Keep ReLOC internals frozen unless explicitly approved.
- Keep `PointImage` / `RangeImage` out of V3 core.
- A plugin can move toward default only if it improves same-frame world-RT,
  residual windows, fusion continuity, and fixed-output reproducibility.

## Closure Decision

Phase 2 is closed as a baseline freeze. It establishes a useful continuous V3
fusion baseline and a clear set of regression windows. It does not claim that V3
has matched legacy tracking accuracy.
