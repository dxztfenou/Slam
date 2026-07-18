# Tracking V3 Arbitration Inventory

## Scope

This inventory records the current `SlamSample` Tracking V3 arbitration surface before
the Stage 156 default-runtime cut. It is intentionally not a tuning proposal for one
dataset window. The goal is to identify which paths can win a committed pose today,
which paths are diagnostic only, and which default-enabled recovery branches should be
cut before the next 12-pair matrix run.

Current runtime reference:

- Config: `SlamSample/algPara.json`
- Main pipeline: `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- Reference arbitration: `src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`
- Motion prior: `src/TrackingV3/Pose/SequentialSurfacePoseProvider.cpp`
- Fine alignment: `src/TrackingV3/Align/PriorPoseFineAligner.cpp`
- Commit validator: `src/TrackingV3/Validate/SurfacePoseValidator.cpp`

## Current Default Shape

`SlamSample/algPara.json` currently sets
`trackingV3.fallbackPolicy=legacyRaycastParticleReferenceRescue`. In `SlamSample.cpp`
that policy enables TSDF raycast reference rescue and legacy particle fallback in the
motion prior. It does not change fine-aligner options directly.

The committed pose can currently be affected by more than one arbitration layer:

1. `BasicTrackingPipeline` runs a primary `ProjectiveMapAssociation` attempt.
2. `TrackingFusionSurfaceMap` may internally select point-map, TSDF raycast rescue,
   map-projective rescue, or guide-frame reference for that single reference request.
3. `SequentialSurfacePoseProvider` may return LK, legacy particle fallback, constant
   velocity, or centroid priors.
4. `PriorPoseFineAligner` may select legacy projective guide alignment, internal ICP,
   or PCL/GICP recovery candidates.
5. `BasicTrackingPipeline` may force a second particle-prior attempt after a recoverable
   validator failure.
6. `SurfacePoseValidator` can accept, reject, or request ReLOC. If accepted, the pose is
   committed and updates the motion-prior state and fusion map.

This is too many default ways for a pose to win. Stage B should cut it to one primary
path plus one named recovery path before more dataset-specific accuracy work.

## Candidate Producers And Gates

| Area | Path or gate | Default enabled? | Can change committed pose? | Evidence / risk | Classification | Stage B direction |
|---|---|---:|---:|---|---|---|
| Pipeline | Primary `ProjectiveMapAssociation` attempt | Yes | Yes | Main V3 path and required for matrix comparison. It still hides reference sub-selection in `TrackingFusionSurfaceMap`. | default | Keep, but require selected reference provenance in diagnostics. |
| Pipeline | `retryRecoverableWithTsdfRaycastReference` | No | Yes if enabled | Config loader supports it, but current default is off. This duplicates TSDF rescue already possible inside the reference provider. | diagnostic | Keep default-off; do not use as a second recovery branch. |
| Pipeline | `retryRecoverableWithParticlePrior` forced retry | Yes by C++ default; not explicit in `algPara.json` | Yes | In `bareEquip04_upper 201..500`, particle retry after frame `165` produced low-corr/high-residual attempts and helped make the hole self-reinforcing. It is separate from motion-prior particle fallback and is easy to confuse with it. | deprecated | Cut from default or make it the only explicit recovery after removing competing fine-aligner recovery. Do not leave it as an implicit second attempt. |
| Pipeline | ReLOC after `NeedsReloc` / recoverable failure | Yes | Yes | Needed as adapter boundary, but `04_upper 201..500` legacy evidence shows the tail recovery was not ReLOC. ReLOC internals remain frozen. | default | Keep adapter, but do not tune ReLOC internals for Stage 156. |
| Reference | Point-map fallback | Yes | Yes | Always available after enough accepted map points; also used as bootstrap fallback. Ungrounded point-map recovery caused earlier Phase 2 risk, so validator guards matter. | default | Keep as primary reference fallback, but do not let ungrounded large-update commits bypass stale guards. |
| Reference | Guide-frame reference | Yes, `adoptGuideFrameReference=true` | Yes | Stage 154 guide step gate improvement was real for short step-1 coverage. It still has consecutive and predicted-step risk gates. | default | Keep as primary grounded reference candidate, with explicit guide/point-map selected source recorded. |
| Reference | Guide-frame stale restart recovery | No | Yes if enabled | Stage 149 did not safely recover long holes; current config leaves it off. | diagnostic | Keep default-off; avoid more stale-restart variants. |
| Reference | TSDF raycast rescue from `fallbackPolicy` | Yes via policy; `adoptTsdfRaycastReference=false`, rescue allowed | Yes | Phase 2 baseline used raycast rescue policy. It is another default reference winner and can obscure whether primary map/guide reference failed. | deprecated | Candidate for default-off in the runtime cut unless the matrix proves it is the single chosen recovery. |
| Reference | Map-projective reference rescue | No | Yes if enabled | Code supports rescue/adoption, but current config does not enable rescue. | diagnostic | Keep default-off. |
| Reference | Mesh-patch reference | Candidate enabled, adoption disabled | No by default | Useful for diagnostics only today. | diagnostic | Keep default-off; consider disabling evaluation later for efficiency, not in Stage A. |
| Motion prior | Sequential first-frame identity | Yes | Yes | Bootstrap behavior. | default | Keep. |
| Motion prior | LK prior | Yes | Yes | Primary intended motion prior direction. | default | Keep as primary prior, but make fallback ownership explicit. |
| Motion prior | Legacy particle fallback inside prior | Yes via policy/config, threshold `2.0mm` | Yes | Prior matrix evidence shows this fixed earlier LK overstep windows. Legacy `04_upper 201..500` also recovers tail with particle rough init plus normal ICP, not ReLOC. | default | Keep as the one explicit coarse-prior recovery candidate unless Stage B chooses otherwise. |
| Motion prior | Ordered rigid fallback | No | Yes if enabled | Default off. | diagnostic | Keep default-off. |
| Motion prior | Constant velocity fallback | Yes after LK/particle failure | Yes | Low-confidence fallback can still seed fine alignment. It is less explainable than LK/particle. | deprecated | Consider default-off or diagnostic-only after deciding the one recovery branch. |
| Motion prior | Centroid fallback | Yes after other prior failures | Yes | Last-resort low-confidence prior. Can hide missing-prior failures. | deprecated | Candidate for default-off in Stage B. |
| Motion prior | Diagnostic LK candidate | No | No when diagnostic-only; yes if used for prior selection | Current config has `enableDiagnosticLkCandidate=false`, `useDiagnosticLkCandidateForPrior=false`. | diagnostic | Keep default-off. |
| Motion prior | `advanceTransientStateOnEstimate` | No | Indirectly yes if enabled | Current config false; advancing on estimates can alter later priors without commit. | diagnostic | Keep default-off. |
| Fine aligner | Internal point-to-plane / point-to-point ICP | Yes | Yes | Baseline fine aligner and candidate against projective guide. | default | Keep as primary fine alignment. |
| Fine aligner | Legacy projective guide alignment | Yes, adopt true with local gates | Yes | Provides strong grounded candidates. In `04_upper` recovered-tail evidence, a good projective candidate later lost to another candidate around frame `179`. | default | Keep, but make it the primary owner or reject it explicitly; avoid ambiguous late arbitration. |
| Fine aligner | Legacy projective local step arbitration | Yes | Yes | `1.5mm` gate protected some cases; loosening to `2.0mm` worsened `04_upper`. | default | Keep current gate while simplifying competing candidate adoption. |
| Fine aligner | Legacy ICP reference alignment | No | Yes if enabled/adopted | Code supports it but default off. | diagnostic | Keep default-off; remove from default mental model. |
| Fine aligner | Legacy particle reference initialization | No | Yes if enabled | Global enable worsened `04_upper 201..500` from `160/300` to `94/300` valid poses. | remove | Do not promote. Consider deleting or isolating after matrix gate if no later use remains. |
| Fine aligner | PCL/GICP candidate evaluation | Yes in `SlamSample` loader/config | Not by `adoptPclGicp=false`, but recovery flags can adopt | `pclGicpRequireGroundedReference=true` reduces risk, but `04_upper` evidence showed a low-corr PCL/GICP-style candidate can beat a strong projective candidate in a recovered tail. | deprecated | Make all PCL/GICP adoption default-off for the slim runtime; keep diagnostics only if needed. |
| Fine aligner | PCL/GICP large internal update adoption | Yes, `adoptPclGicpOnLargeInternalUpdate=true` | Yes | Adds another hidden winner when internal ICP update is large. | deprecated | Default-off in Stage B. |
| Fine aligner | PCL/GICP recovery adoption | Yes, `adoptPclGicpRecovery=true` | Yes | Adds a second recovery branch inside the fine aligner, separate from pipeline particle retry and ReLOC. | deprecated | Default-off in Stage B. |
| Validator | Low confidence / low overlap / low correspondence / high residual gates | Yes | Yes | Core physical gates. | default | Keep. |
| Validator | `minFrameValidPointCount` | No, current default 0 | Yes if enabled | `20000` proved low-point weak commits can poison `04_upper`, but it is not an approved default. | diagnostic | Keep default 0 until matrix-level policy exists. |
| Validator | `minFrameValidRatio` | Yes via fusion eligibility | Yes | Basic input quality gate. | default | Keep. |
| Validator | Large-step low-corr gate | Yes via config (`3000`, `8mm`, `0.09rad`) | Yes | Physical guard against weak large jumps. | default | Keep. |
| Validator | Ungrounded reference stale-step guard | Yes via config (`8mm`, `0.5rad`, frame gap 8) | Yes | Prevents ungrounded point-map restarts after long holes. | default | Keep. |
| Validator | Stale accepted-pose restart guard | Yes via config (`8mm`, `0.15rad`, frame gap 8) | Yes | Stage 148 correctness guard: reject wrong tail islands instead of accepting continuity. | default | Keep. |
| Validator | Grounded/PCL large-update recovery allowances | Yes in code/options | Yes | Allows grounded or PCL recovery to bypass some large-update rejection. This is reasonable only if there is one trusted recovery owner. | deprecated | Tie to the chosen single recovery path; do not let PCL/GICP keep a broad bypass. |

## Evidence Summary

- `bareEquip04_upper 201..500`: Legacy recovers after frame `164` with
  `initSource=particle`, normal ICP residual about `0.018..0.024`, high correspondence
  counts, and no ReLOC rescue. V3 accepts a weak low-point frame `164`, then gets a
  long `165..300` missing block in the default first pass.
- Diagnostic `minFrameValidPointCount=20000` rejects that weak frame and improves
  `04_upper 201..500` valid poses to `291/300`, proving weak anchors can poison
  recovery. This remains diagnostic evidence, not a promoted default.
- Global `enableLegacyParticleReferenceInitialization=true` is harmful on
  `04_upper 201..500`; it moved the bad anchor earlier and reduced V3 valid poses to
  `94/300`.
- Loosening `legacyProjectiveMaxStepFromLastAcceptedTranslationMm` to `2.0mm` worsened
  the `04_upper` tail relative max and should not be promoted.
- The remaining `bareEquip02_lower 201..500` adjacent outlier survives the low-point
  diagnostic experiment, so the next fix cannot be another low-point threshold patch.

## Stage B Recommended Cut

The next code/config change should not add thresholds. It should remove default winners:

1. Keep primary prior as LK with legacy particle fallback as the one explicit coarse-prior
   recovery path.
2. Keep primary fine alignment as internal ICP plus legacy projective guide alignment,
   but require a single clear winner and diagnostic reason.
3. Disable PCL/GICP adoption by default, including large-internal-update and recovery
   adoption. If retained, it should record candidate diagnostics only.
4. Disable implicit pipeline-level forced particle retry by default unless it becomes the
   single named recovery branch replacing fine-aligner recovery.
5. Keep ReLOC adapter as the final external recovery hook, but do not modify ReLOC
   internals.
6. Leave `minFrameValidPointCount=20000` out of default config until after the slim
   runtime matrix proves whether low-point policy is still needed.

After this cut, rerun the 12-pair matrix and use adjacent relative RT first, direct RT
second, and missing-pose blocks third to decide the next accuracy work.

## Stage B Update

The first combined cut was too broad. Disabling TSDF rescue, pipeline forced particle
retry, and PCL/GICP adoption together caused severe regressions on both focused
`201..500` pairs. Keep TSDF rescue and pipeline forced particle retry unchanged until
they can be isolated.

The narrower cut is accepted for now:

- `adoptPclGicpOnLargeInternalUpdate=false`
- `adoptPclGicpRecovery=false`

Focused evidence:

- `bareEquip02_lower 201..500`: V3 `278/300`, common `256`, direct mean
  `2.881mm / 1.884deg`, adjacent relative max `2.138mm / 1.647deg`; known
  `282->283/sourceIndex=483` remains.
- `bareEquip04_upper 201..500` post-build: V3 `266/300`, common `241`, direct mean
  `5.095mm / 2.567deg`, adjacent relative max `3.670mm / 2.964deg`; original
  `165..300` tail loss is reduced to a `165..190` missing block plus restart drift.

Next diagnosis should target recovery-anchor / reference-promotion semantics after weak
accepted frames, not PCL/GICP re-adoption.

## Reference Anchor Split Result

The recovery-anchor hypothesis was validated by splitting accepted-pose state from
reference-anchor state. Accepted frames still notify the motion prior, but only frames
that are actually integrated into the fusion map become guide/reference anchors.

Focused results:

- `bareEquip04_upper 201..500`: V3 `299/300`, common `269`, direct mean
  `0.512mm / 0.515deg`, direct p95 `1.098mm / 1.255deg`, adjacent relative max
  `3.512mm / 2.169deg`.
- `bareEquip02_lower 201..500`: V3 `295/300`, common `271`, direct mean
  `1.042mm / 0.988deg`, direct p95 `1.860mm / 1.439deg`, adjacent relative max
  `1.673mm / 2.202deg`.

This is a structural default-owner cut, not a new threshold. It removes weak accepted
frames as implicit reference winners and should now be checked on the remaining
`201..500` pairs before a full 12-pair matrix.

Remaining `201..500` check:

- `bareEquip01_upper 201..500`: V3 `300/300`, common `264`, direct mean
  `4.679mm / 3.172deg`, direct p95 `6.657mm / 4.025deg`; adjacent relative max
  `0.991mm / 1.034deg`, with no adjacent threshold hit. This is an accumulated
  offset case after legacy gaps, not an immediate adjacent branch split.
- `bareEquip03_upper 201..500`: V3 `297/300`, common `281`, direct mean
  `7.070mm / 4.148deg`, direct p95 `14.583mm / 8.043deg`; adjacent relative max
  `3.687mm / 2.697deg`, first adjacent hit `64->65/sourceIndex=265`. This is
  the next best candidate for root-cause analysis after the 12-pair regression
  table is refreshed.
