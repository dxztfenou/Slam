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
| 157 | complete | Baseline hygiene and runner/config contract: split V3/legacy configs, force absolute run paths, and validate the contract with a single paired RT smoke. |
| 158 | complete | SurfaceFrame lifetime baseline fix: retained frame snapshots and pose-bearing ReLOC contract were committed in `524430b`. |
| 159 | complete | Trusted 12-pair matrix refresh with absolute V3/legacy configs and PLY pruning, before the next structural tracking change. |
| 160 | complete | Re-rank the trusted matrix and test the first particle-reference recovery candidate: `bareEquip01_upper 201_500` coverage collapse improved from V3 `18/300` to `300/300`, but direct RT and an early adjacent hit remain. |
| 161 | complete | Diagnose the remaining `bareEquip01_upper 201_500` early adjacent/direct offset: evidence points to weak internal ICP being committed near `sourceIndex=217..219`, not ReLOC. |
| 162 | rejected | Provisional accepted-state isolation made the motion prior stale and worsened direct RT on `bareEquip01_upper 201_500`. |
| 163 | rejected | Broad ordered-guide hint improved the target pair but caused a severe adjacent regression on `bareEquip03_upper 201_500`. |
| 164 | rejected | Constant-velocity-only guide hint gave the best target metric but still regressed the same control, so it is not promotable. |
| 165 | rejected | Clear-evidence-only guide hint no longer improved the target. Stop tuning guide-hint filters and move to explicit fine-aligner candidate ownership. |
| 166 | rejected | Post-validator promotion quarantine for weak ungrounded accepted poses dropped frames `17..19` on `bareEquip01_upper 201_500` and worsened direct RT; code reverted. |
| 167 | complete | Added a narrow fine-aligner ownership guard for weak-prior ungrounded internal ICP, removed rejected promotion-quarantine plumbing, and verified `bareEquip01_upper 201_500` no longer has an adjacent source-index threshold hit. |
| 168 | rejected | Primary map-projective takeover after guide rejection worsened `bareEquip01_upper 201_500` direct mean to `10.065mm / 6.813deg`; code was reverted. |
| 169 | pending | Diagnose explicit candidate/trajectory ownership after guide rejection without letting a locally good map-projective candidate formalize the wrong map branch. |
| 170 | complete | Rejected fresh-guide-anchor adoption, guide-gap restart, and broad legacy-projective continuity veto; retained guide/reference diagnostics only. |
| 171-172 | complete | Confirmed `bareEquip03_upper 201_500` repeat-run guide/TSDF phase instability; retained only diagnostic `trackingContinuityOnly`. |
| 173 | complete | Added explicit ownership resolution/CSV owner diagnostics; rejected default tracking-only owner behavior; identified reference-anchor freeze caused by tying anchor promotion to TSDF fusion eligibility. |
| 174 | complete | Negative result for reference-map / guide-anchor / TSDF split: retained diagnostic result fields, rejected all default anchor-promotion behavior experiments because they either regressed 301..600 controls or failed the 03_upper 201_500 target. |
| 175 | pending | Move earlier than anchor promotion: explicit candidate selection and ownership before final pose commit, especially separating raw internal ICP from legacy-projective / TSDF / guide candidates under low-support frames. |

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
- Do not duplicate the separate OptimizationBackend worktree in this main worktree.
  Treat it as external parallel work that will be absorbed later only when
  explicitly requested.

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

Trusted Stage 159 matrix artifact:
`docs/planning/2026-06-06-tracking-v3-stage159-trusted-matrix.md`.

Stage 160 particle-reference rescue artifact:
`docs/planning/2026-06-06-tracking-v3-stage160-particle-reference-rescue.md`.

Stage 163-165 rejected guide-hint experiments artifact:
`docs/planning/2026-06-06-tracking-v3-stage163-165-guide-hint-experiments.md`.

Stage 166 rejected promotion-quarantine artifact:
`docs/planning/2026-06-06-tracking-v3-stage166-promotion-quarantine-negative.md`.

Stage 167 candidate-ownership artifact:
`docs/planning/2026-06-06-tracking-v3-stage167-candidate-ownership.md`.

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

Latest focused 201..500 result:

- `dist\tracking-v3-stage167-candidate-ownership-01-201-500`
  keeps `bareEquip01_upper 201_500` at V3 `300/300` valid poses and removes
  the adjacent source-index threshold hit.
- This is still not direct-RT parity. Direct mean/p95 are
  `5.578/7.577mm`, `4.082/4.712deg`; first remaining relative hit crosses a
  legacy-missing frame (`16->18/sourceIndex=218`, gap `2`).
- Control runs in `dist\tracking-v3-stage167-candidate-ownership-controls`
  show `bareEquip03_upper 201_500`, `bareEquip03_upper 301_600`, and
  `bareEquip04_upper 301_600` still expose true adjacent splits. Keep them as
  controls before promoting the candidate-ownership guard into a full-matrix
  count.

Next actions:

1. Keep PCL/GICP adoption default-off; do not re-enable it as a hidden winner.
2. Do not promote any of the rejected 301..600 experiments: hard projective
   step gate, global legacy ICP reference adoption, or removal of TSDF rescue
   from `LegacyRaycastParticleReferenceRescue`.
3. Keep the local-anchor provisional structure as a candidate because it reduces
   `04_upper 301_600` large RT outliers without adding a threshold, but do not
   call it fusion parity: TSDF frame count is still unchanged.
4. Next structural target is explicit candidate/trajectory ownership after
   guide rejection. Stage 168 showed that a locally strong map-projective
   hypothesis can still formalize the wrong branch, so do not simply let it
   take over point-map fallback.
5. Treat the Stage 163-165 guide-hint line as rejected. It proved the mechanism
   but is unsafe without explicit candidate ownership.
6. Treat Stage 166 post-validator promotion quarantine as rejected. It hits the
   same stale-context failure class as earlier provisional state isolation.
7. Diagnose `bareEquip01_upper 201_500` as an accumulated branch-offset case,
   not as a solved row: adjacent source-index motion is now safe, but direct
   RT is still high.
8. Use `bareEquip03_upper 301_600`, `bareEquip03_upper 201_500`, and
   `bareEquip04_upper 301_600` as controls
   for the next hypothesis, then rerun only the affected V3/legacy pair and RT
   plot before expanding the matrix.
9. Stage 170 rejects fresh-guide-anchor adoption, guide gap restart, and broad
   legacy-projective continuity veto. Keep
   `docs/planning/2026-06-08-tracking-v3-stage170-guide-anchor-and-arbitration.md`
   as the handoff artifact.
10. Stage 171-172 confirms `bareEquip03_upper 201_500` has repeat-run
    guide/TSDF phase instability. Keep
    `docs/planning/2026-06-08-tracking-v3-stage171-172-guide-tsdf-phase.md`
    as the current handoff artifact.
11. Next structural step: design candidate ownership/graduation explicitly.
    A candidate should declare whether it owns tracking continuity, reference
    anchoring, fusion integration, or only provisional recovery. Do not solve
    this by promoting another single fallback threshold.
12. Concrete next implementation slice: introduce a candidate-arbitration
    object before `SurfacePoseValidator` that can carry multiple accepted
    hypotheses (`guideFrame`, `tsdfRaycast`, `mapProjective`, point-map,
    legacy-projective) plus explicit ownership fields. Commit tracking history,
    reference anchor, projective history, and fusion eligibility from that
    ownership result separately.
13. Stage 173 keeps the ownership-resolution infrastructure but rejects
    automatic `trackingContinuityOnly` owner suppression. The next concrete
    slice is reference-anchor/fusion decoupling: `SurfaceMapUpdateResult`
    should distinguish reference-map acceptance from TSDF fusion acceptance, so
    the pipeline no longer infers guide/reference anchor promotion solely from
    `mapUpdate.integrated`.
14. Stage 174 confirms that this decoupling cannot be solved by anchor
    promotion alone. Direct reference-map anchor promotion unfreezes
    `03_upper 201_500` but badly regresses `03/04_upper 301_600`; conservative
    graduation variants fail the target. Keep only diagnostic
    `referenceIntegrated/fusionIntegrated` fields and move Stage 175 to
    candidate selection ownership before final pose commit.
15. Stage 175-178 confirms the next candidate-selection root cause:
    legacy's particle rough registration is reference-based
    (`_dataForTrack._referFrame`), while V3's motion-prior particle fallback is
    previous-frame based. Keep Stage 175 validity/fusion split, but reject
    global transient-state advancement, last-accepted raw-frame legacy ICP,
    predicted-view raycast, and global reference-particle adoption. Next code
    slice: introduce an explicit reference-particle rough candidate with
    diagnostics and arbitration rather than another global fallback switch.
16. Stage 183-185 provided evidence, but the support-dominant projective guard
    and continuity-only validator/state-lane direction are not the main fix
    path. Treat them as rejected for implementation until a stronger
    architecture requires a narrow diagnostic hook.
17. The next slice pivots to the actual
    legacy advantage: raycast-reference-based coarse registration. Legacy
    builds `_dataForTrack._referFrame` from TSDF/raycast, runs particle rough
    registration against that referFrame, then fine ICP against the same
    referFrame. V3 must add an equivalent cheap main path before adding more
    fallback arbitration; otherwise it will remain both slower and less stable.
18. Implementation plan:
    `docs/planning/2026-06-09-tracking-v3-raycast-reference-coarse-path-plan.md`.
    First task is to add a `CoarseAligner` boundary after `ReferenceProvider`
    and before `PoseInitializer`, then implement a raycast-reference particle
    coarse adapter behind that boundary.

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
