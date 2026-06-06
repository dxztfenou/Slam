# Tracking V3 Active Plan

> Lightweight active plan. Detailed pre-Stage-150 planning history is archived under
> `docs/planning/archive/2026-05-27-tracking-v3-stage149/`; older material remains under
> `docs/planning/archive/2026-05-19-tracking-v3/`.

## Current Goal

Tracking V3 has closed Phase 2 as a documented baseline freeze. The current baseline
can produce continuous TSDF fusion on the long real-data smoke runs, but its world-RT
trajectory still drifts more than the legacy reference. The active target now moves to
Phase 3 plugin prework while preserving the Phase 2 residual RT gaps as regression
windows and keeping legacy data types out of V3 core.

## Active Stage

| Stage | Status | Scope |
|---|---|---|
| 143 | complete | Phase 2 baseline closure: freeze the current `legacyRaycastParticleReferenceRescue` baseline, record residual RT gaps, and define Phase 3 handoff windows. |
| 144 | complete | Phase 3 plugin prework: design a diagnostic `LkMotionPrior` candidate behind `MotionPriorEstimator` before making it a default coarse prior. |
| 145 | complete | Phase 3 plugin prework: evaluate GICP / robust ICP only as `FineAligner` candidates against grounded selected references, not as blind point-cloud replacement. |
| 146 | complete | Diagnosed the Stage 145 real-data regression: grounded-only GICP exposed blind point-map rescue dependence, bad anchors around `318..322`, and hidden low-frame-point rejections at the tail start. |
| 147 | complete | Added diagnostic-only pre-ReLOC validator reason / frame-quality / last-accepted-context fields and confirmed them on V3-only `0..800` without changing tracking behavior. |
| 148 | complete | Added stale accepted-pose restart guards after long holes; final smoke rejects the bad tail instead of accepting a wrong pose island, exposing missing recovery. |
| 149 | complete | Tested bounded guide-frame stale restart recovery as a diagnostic candidate; it is contract-covered but not promoted because real-data smokes did not recover the long hole safely. |
| 150 | pending | Diagnose long-hole stale stationary/no-motion commits and recovery arbitration without relaxing Stage 148 stale restart guards or enabling blind point-map GICP. |
| 151 | in_progress | Downstream realtime legacy replacement slice: keep V3 lifecycle, return TSDF/marching-cube mesh to downstream callbacks/GetFusionData, and verify on `output260128_CastModel_bareEquip_01\Upper` with effective calibration logged. |
| 156 | in_progress | Tracking V3 arbitration slimming reset: stop one-off fallback/gate patches, inventory current candidate paths, cut default runtime complexity, then rerun the 12-pair V3-vs-legacy matrix. |
| 157 | pending | Phase 3 follow-up hygiene: harden matrix runner/config contracts, close retained-frame lifetime evidence, refresh the trusted 12-pair matrix, then continue with provisional graduation and adjacent-split root-cause work. |

## Fixed Output Directories

- V3 current output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
- Legacy reference output: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`

## Planning Archive

- Active planning root now keeps only lightweight current-state files plus `TrackingLogSchema.md`.
- Pre-Stage-150 planning history: `docs/planning/archive/2026-05-27-tracking-v3-stage149/`
- Older planning archive: `docs/planning/archive/2026-05-19-tracking-v3/`

## Closure Artifact

- Phase 2 baseline closure: `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-26-tracking-v3-phase2-baseline-closure.md`
- Phase 2 closes as continuous-fusion baseline freeze, not final world-RT parity.
- Phase 3 opens with plugin candidates only behind V3 interfaces.

## Boundaries

- Do not count current work as Phase 1; Phase 1 ended at Stage 127.
- Do not move `PointImage` / `RangeImage` back into V3 core.
- Do not modify ReLOC internals in this stage.
- Do not rerun `legacy_compare` unless data segment, legacy code, config, or comparison口径 changes.
- Do not add new ICP/GICP/reference candidates just to guess; prefer evidence-led changes to reference grounding and pose commit semantics.

## Current Acceptance Direction

Phase 2 closure is complete. The carried regression windows are frame `111`,
pair `256 -> 257`, the `276..320` / `322..329` V3 missing spans, and the
cross-hole jump around `275 -> 321`.

Phase 3 acceptance should be stricter than visual continuity: any LK, GICP, robust ICP,
surfel, mesh-patch, or projective-map plugin must improve world-RT and break windows
against the fixed legacy reference before it can become default. Point-cloud comparison
images are not required; generate PLY outputs only.

Stage 146 found enough evidence to avoid a blind fix: Stage 145's grounded-only GICP
boundary is working as designed, but it exposed dependency on ungrounded point-map rescue
and a bad accepted anchor before the `323..401` tail loss. Stage 147 should be
diagnostic-only at first: preserve the pre-ReLOC validator reason, frame valid point count
/ ratio, and last accepted frame/source context in the CSV/logs before changing behavior.
Stage 147 completed that diagnostic slice. Stage 148 separated a stable bad-tail restart
mechanism from repeat-run accepted-count variability and added a correctness guard: after
long holes, V3 now refuses large stale accepted-pose restarts rather than committing a
wrong tail island. This is not tracking parity or coverage progress. Stage 149 tested a
bounded guide-frame stale restart candidate but did not produce safe long-hole recovery,
so it remains default-off diagnostic infrastructure. Stage 150 should inspect the next
failure mode exposed by the data: a long-hole candidate can have near-zero final step
from the stale accepted pose yet still be far from the legacy trajectory.

## Stage 156 Tracking V3 Arbitration Slimming

The original 12 V3-vs-legacy pairs remain the regression gate, but the next
work is no longer to add local fixes for each outlier. The immediate goal is
to reduce Tracking V3 arbitration complexity so the default runtime has one
clear primary candidate and one explicit recovery path before more accuracy
tuning.

Planning artifact:
`docs/planning/2026-06-05-tracking-v3-arbitration-slimming-plan.md`.

Inventory artifact:
`docs/planning/2026-06-05-tracking-v3-arbitration-inventory.md`.

The first `201..500` chase produced useful evidence but also showed the current
failure pattern: local gates and fallback toggles can remove one symptom while
creating another branch split. Treat `minFrameValidPointCount=20000` as
evidence that low-point weak commits can poison recovery, not as an approved
default config change.

Current matrix artifact:
`docs/planning/2026-06-05-tracking-v3-12-pair-catchup-table.md`.

Phase 3 follow-up plan:
`docs/planning/2026-06-06-tracking-v3-phase3-follow-up-plan.md`.

Latest focused 301..600 result:

- First provisional-reference attempt
  (`dist\tracking-v3-provisional-reference-301-600-04`) was rejected. It let
  quarantined frames enter the global point-map reference path, did not improve
  TSDF frames (`179`), and worsened RT.
- Current local-anchor provisional attempt
  (`dist\tracking-v3-provisional-local-anchor-301-600-04`) keeps provisional
  frames out of the global point map and uses the latest projective-history pose
  as the map-projective risk anchor.
- `bareEquip04_upper 301_600`: V3 `289/300`, common `243`, direct mean/p95/max
  `0.831/1.479/2.717mm`, `0.638/1.327/1.949deg`; adjacent relative
  mean/p95/max `0.379/1.084/2.679mm`, `0.238/1.016/2.343deg`; no direct
  threshold hit. This is a precision/stability improvement over the old
  `04_upper 301_600` tail outliers, but fusion still stalls at TSDF `179`
  frames.
- `bareEquip03_upper 301_600`
  (`dist\tracking-v3-provisional-local-anchor-301-600-03`) remains a live
  adjacent-split control: V3 `295/300`, common `265`, direct mean/p95/max
  `1.089/2.237/6.440mm`, `1.862/2.817/9.962deg`; adjacent relative max
  `7.513mm / 8.179deg` at `177->178/sourceIndex=478`.

Next actions:

1. Keep PCL/GICP adoption default-off; do not re-enable it as a hidden winner.
2. Do not promote any of the rejected 301..600 experiments: hard projective
   step gate, global legacy ICP reference adoption, or removal of TSDF rescue
   from `LegacyRaycastParticleReferenceRescue`.
3. Keep the local-anchor provisional structure as a candidate because it reduces
   `04_upper 301_600` large RT outliers without adding a threshold, but do not
   call it fusion parity: TSDF frame count is still unchanged.
4. Next structural target is map-projective graduation ownership. Current logs
   show provisional frames can fill the projective window while
   `mapProjectiveFusionEligibleFrames` drops to zero; the recovery chain then
   cannot become a grounded map-projective reference. This needs an explicit
   graduation state, not a fixed-frame or threshold shortcut.
5. Use `bareEquip03_upper 301_600` and `bareEquip03_upper 201_500` as controls
   for the next hypothesis, then rerun only the affected V3/legacy pair and RT
   plot before expanding the matrix.

## Downstream Realtime Replacement Slice

Stage 151 is a scoped downstream replacement slice driven by
`D:\data\output260128_CastModel_bareEquip_01\Upper` and the downstream runtime
configuration under `D:\code\dentalscanserviceinterface\build\Release`. It does
not replace the Stage 150 diagnostic work; it fixes the product-facing realtime
surface path first because the current V3 downstream run returned raw point-map
data with `faces=0` and therefore could not display marching-cube surface
updates.

Implementation plan:
`docs/planning/2026-05-29-tracking-v3-realtime-legacy-replacement-plan.md`.

Realtime-display checkpoint:
local `SlamSample` and downstream `developer_auto_scan.flag` both now show
`TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot ... faces>0`.
Downstream startup reload also succeeds through the V3 mesh-cache compatibility
path (`LoadTsdfVolume success=true`, `fusionData ... F=5280`). Stage 151 remains
open for the separate efficiency/parity problem and for replacing the mesh-cache
shim with true V3 map persistence if resume-quality work requires it.
