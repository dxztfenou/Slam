# Tracking V3 活跃计划

> 这是当前唯一活跃计划入口。Stage 150 之前的详细历史已归档到
> `docs/planning/archive/2026-05-27-tracking-v3-stage149/`；更早材料保留在
> `docs/planning/archive/2026-05-19-tracking-v3/`。

## 当前目标

Tracking V3 当前不是继续“完成 Phase 1~6 标签”，而是要把
`2026-07-13` 架构复审文档中的九个原始目标逐项落到生产源码所有权上。
Phase 1~6 仍是执行顺序，但任何 “complete” 标签、构建日志或 contract
通过记录，都不能单独证明目标完成；只有源码中真实 owner、唯一 truth
source、明确 projection/backend contract 和 public API 语义闭环才算收敛。

现有历史阶段表只作为证据索引，不作为当前工作优先级。后续优先级以
`docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md` 为准。

## 2026-07-18 目标偏离复盘

此前连续多天执行所谓 Phase 1~6，消耗了大量时间和 token，但用户侧没有看到
清晰的架构改善。这说明之前的执行方式已经偏离原始目标：

- 把 “从大函数中抽出 workflow/helper” 误当成 “生产所有权已经迁移”。
- 把反复构建、contract 通过、阶段 complete 标签误当成完成证据。
- 对 `BasicTrackingPipeline::process()` 的局部切片过多，但没有持续回到九个原始目标做闭环审计。
- 对 Phase 4 adapter arbitration 和 Phase 5 CUDA typed backend 的主干目标推进不足。
- 进度记录过厚且混杂，导致真正未完成项不够突出。

纠偏规则：

- 每步先改 docs，再改代码。
- 每步必须引用剩余工作清单中的 Phase/子项。
- 只做能移走真实 owner、删除重复路径、闭合 projection/backend contract 的改动。
- ownership-only 切片不再用大范围验证消耗时间。
- 如果一步不能说明它推进了九个原始目标之一，就不做。

### 2026-07-17 重新聚焦记录

### 2026-07-18 剩余工作队列

后续任何代码修改前，必须先遵守这个显式队列：
`docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`。

当前立即硬停止点：先稳定或只回退当前未验证的
accepted-frame transaction-accounting 切片；在它闭环前不开始其他实现。


完成审计已重新打开。此前的 phase 标签和验证日志只是实施历史，不是原始
架构目标完成的最终证据。必须把
`docs/planning/2026-07-17-tracking-v3-refocus-and-completion-audit.md`
与生产 composition root 和实际 owner 对齐后，才能重新判断完成度。

停止 helper 拆分、措辞清理和重复验证循环，除非该改动直接推进以下目标：
唯一 runtime/session owner、`SlamInterface` RAII owner、共享 config/factory、
immutable frame ownership、单一 `AcceptedFrameStore` 与 projection barrier、
workflow replacement、adapter arbitration boundary、typed CUDA resident backend
contract。

Phase 2 目前已有已验证的 critical commit barrier：map/history projection
失败会让 session 进入 degraded 且不对外发布，直到显式 replay 成功。
`RecoveryMapProjection` 和 `OutputFusionProjection` 按 ordinal 消费 committed
store；旧 reference-service final-mesh journal / native recovery cache 已移除。
Phase 3 可以在不保留旧 journal ownership 模型的前提下继续替换有状态的
`BasicTrackingPipeline::process()` workflow。

## 历史 Stage 索引

| Stage | 状态 | 范围 |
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
| 230 | complete | Efficiency slimming negative result: removed the bad TSDF retry-rescue behavior, but full point-map removal was rejected because `bareEquip02_lower 000_300` coverage collapsed on repeat. |
| 231 | complete | Point-map reference bounded to a local sliding window; retained strict adjacent close on `bareEquip02_lower 201_500` while reducing unbounded nearest-search cost. |
| 238 | complete | V3 input boundary switched to `SurfaceTensor`; entrance-layer `PointImage` snapshot removed so legacy structures stay adapter-only. |
| 239 | complete | Deduplicated explicit TSDF/raycast retry after the same attempt already requested TSDF; typical row improved to `4.55x` legacy without RT regression. |
| 240 | rejected | Skipping direct particle-prior retry after reference-particle coarse collapsed `bareEquip02_lower 201_500` coverage to V3 `121/300`; behavior reverted. |
| 241 | rejected | Keeping particle-prior estimate but skipping downstream reference/align still collapsed `bareEquip02_lower 201_500` coverage to V3 `120/300`; behavior reverted. |
| 242 | complete | Reused V3-native ordered samples/reference pixels inside projective guide; typical row improved to `4.35x` legacy without adjacent RT regression. |
| 243 | rejected | Removing color population from temporary legacy adapter `PointImage` inputs caused a hard adjacent RT regression; behavior reverted. |
| 244 | rejected | Caching explicit TSDF raycast `ReferenceResult` treated stateful guide-history updates as pure query and regressed coverage/direct RT; behavior reverted. |
| 245 | complete | Lazy projective evaluation when legacy ICP selection succeeds; typical row improved to `3.94x` legacy while staying strict adjacent close. |
| 246 | complete | Lazy initial-geometry evaluation in `PriorPoseFineAligner`: avoided the expensive surface-map geometry pass on successful legacy ICP main path. Repeat validation stayed strict adjacent close and improved the typical row to about `3.78x` legacy, but remaining cost is still TSDF raycast, TSDF integration, coarse particle, and legacy ICP. |
| 247 | rejected | Fine-aligner ownership ablation: disabling legacy ICP reference selection collapsed `bareEquip02_lower 201_500` coverage to V3 `119/300` and made runtime worse at `6.30x` legacy. Legacy ICP is currently a required convergence path, not a removable diagnostic. |
| 248 | complete | Implement V3-native ordered raycast fine ICP as the replacement path for legacy `IcpBaseOnCam`: reuse `SurfaceTensor` ordered current/reference frames, camera projection correspondence, residual trimming, and stable/corr diagnostics without copying `PointImage` into V3 core. |
| 249 | in_progress | Efficiency root-cause pass after native ordered ICP: expose the unaccounted runtime buckets, then attack duplicated particle/coarse and retained-frame/map-update costs without moving `PointImage` into V3 core or weakening adjacent stability. |
| 250 | in_progress | Push typical-row runtime toward `<=1.5x legacy`: first promote contiguous-frame-only coarse defer as the current candidate, then attack TSDF raycast reference/map-update reuse without reducing adjacent stability or moving `PointImage` into V3 core. |
| 251 | complete | Split tracking reference cadence from final TSDF fusion cadence and remove duplicated legacy-particle work from the tracking-only prior chain; retained the typical row at `2.16x` legacy without adjacent hit. |
| 252 | rejected | Pipeline-level routine raycast reference cadence caused extra candidate competition, worsened runtime to `2.92x`, and introduced an adjacent rotation hit. |
| 253 | rejected | Native-only fine ICP cut disabled legacy ICP too early; coverage collapsed into ordered/PCL fallback and runtime regressed to `3.70x`. |
| 254 | rejected | Backend-local `PointImage` template cache produced only small savings and pulled optimization effort back toward legacy containers. |
| 255 | complete | Event-driven map-reference coarse probe fixes a local-basin failure on `bareEquip02_lower 201_500`; retained as stability/root-cause baseline, not efficiency endpoint. |
| 256 | rejected | Fusion stride=4, projective primary, and narrowed coarse-probe trigger are all rejected; next work must split raycast geometry / guide commit / final fusion instead of tuning cadence or copying `PointImage`. |
| 257 | rejected | Directly committing the current accepted frame as raycast guide lowered guide-update timing but collapsed raycast reference quality and valid coverage; code reverted. |
| 258 | complete | Low-observable legacy-ICP coarse probe retained: fixes a local low-support adjacent outlier without making particle/coarse every-frame again. |
| 259-265 | complete | Retained tracking-only prior suppression, guide lifecycle split, and backend-private `buildPointImage` fast path; typical row reached about `2.19x` legacy while staying strict adjacent close. |
| 266 | complete | Routine contiguous LK bypass retained: propagates `useLkCandidate=false` into the pose provider, cuts `motionPriorSec` from `8.349s` to `0.666s`, and moves typical row to `44.750s / 23.719s = 1.89x` with no adjacent hit. |
| 267 | rejected | SurfaceFrame island-filter half-neighborhood scan caused large direct drift on the typical row; reverted and must not be reused without identical-mask proof. |
| 268 | complete | Prefetch input plus retained prior-frame snapshots remove V3-only upfront frame loading and fix shallow `SurfaceFrame` lifetime; typical row reached `33.610s / 23.657s = 1.42x` with no adjacent hit. |
| 269 | rejected | Skipping ordered-reference ICP pre-evaluation before legacy ICP rescue/selection regressed speed and valid coverage; code reverted. |
| 270 | rejected | Replacing raycast map-quality with ordered-quality removed local `raycastReferenceMapSec` but destabilized reference arbitration and introduced an adjacent hit; code reverted. |
| 271 | complete | Timing decomposition confirmed fine registration is not the single dominant gap: V3 fine+coarse is still above legacy rough+fine, but synchronous `referenceSec + mapUpdateSec` is the largest bucket. |
| 272 | complete | Point-map/reference-map updates now optionally follow final fusion cadence; typical row reached `33.125s / 23.656s = 1.40x`, valid `293/273`, direct `0.513mm / 0.396deg`, adjacent max `1.184mm / 1.058deg`, no adjacent hit. |
| 273 | rejected | Effective-sample-fill for native ordered ICP reduced legacy ICP usage but amplified coarse/reference/map-update work and worsened direct RT; code reverted. |
| 274 | rejected | Backend-local raycast reference move/copy cleanup stayed adjacent-safe but slowed the typical row to `1.49x`; reverted as a `PointImage` micro-optimization dead end. |
| 275-276 | complete | Accepted-frame coarse probes are disabled in `SlamSample/algPara.json`; this removes post-accepted coarse+fine amplification (`coarseCalls` about `120 -> 39`, `fineCalls` about `421 -> 331`) while keeping adjacent RT under threshold on `bareEquip02_lower 201_500`. Treat as typical-row evidence only because V3 valid dropped by `1-2` frames. |
| 277 | complete | Full 12-pair recheck after accepted-probe slimming: current close count is loose `5/12`, strict adjacent `2/12`, and runtime `<=1.5x legacy` on `7/12`. The typical row remains good, but `bareEquip01_upper 201_500`, `bareEquip01_upper 301_600`, `bareEquip02_lower 000_300`, and `bareEquip04_upper 301_600` still have coverage collapse and slowdowns. |
| 278-280 | rejected | Failure-only coarse rescue and low-overlap raycast rescue were tested on `bareEquip01_upper 201_500` and rejected. They increased coarse/reference/fine attempts but did not recover coverage; re-enabling the two accepted coarse probes also stayed collapsed, so the root cause is not the Stage 275-276 probe switch. |

## Fixed Output Directories

## 2026-07-13 Architecture Replacement Campaign

The R143 architecture review supersedes the older "small ownership cleanup"
interpretation for the following work. The public API remains stable, but the
internal trunk is being replaced according to the six-phase ownership model.

| Phase | Status | Exit boundary |
|---|---|---|
| 1. Real session, shared config, immutable frame ownership | audit_reopened | Reprove one runtime/session owner, shared factory/decoder, one host payload per frame, and no duplicate production JSON decoder/composition path. |
| 2. AcceptedFrameStore and projection cursors | audit_reopened | Reprove `AcceptedFrameCommitCoordinator::commitOwned` is the production accepted-frame transaction; tracking-map, motion-history, recovery-map, and output-fusion projections advance by store ordinal; failed critical projection leaves the record degraded/unpublished until replay. |
| 3. Mode/planner/executor/selector pipeline | audit_reopened | Source-audit whether `TrackingModeStateMachine`, `AttemptPlanner`, `AttemptExecutor`, and `CandidateSelector` truly own workflow execution, rather than `BasicTrackingPipeline::process()` retaining production ownership behind helper calls. |
| 4. Algorithm aggregators and ReLOC workflow | audit_reopened | Source-audit whether `SequentialSurfacePoseProvider`, `PriorPoseFineAligner`, and `LegacyFeatureReLOCAdapter` return candidate facts only and no longer own workflow-level candidate arbitration. |
| 5. Typed map projections and CUDA-resident backend | audit_reopened | Source-audit whether `TrackingResidentMapBackend` is the production contract and `CudaTsdfSurfaceState*` is not reachable as an effective side-channel bypass. |
| 6. Observability and test closure | audit_reopened | Treat observability/test cleanup as supporting evidence only; it cannot close the campaign until Phases 1-5 are source-proven against the original architecture requirements. |

Phase 1 moved runtime/session ownership, removed the global Interface registry
and production Null graph, introduced `FrameStorage`/`FrameHandle`, and removed
the duplicated SlamSample/SlamInterface JSON decoders. Only pure host-adapter
helpers remain beside the shared immutable config; they do not parse JSON.

Phase 2 moved the remaining accepted-frame copies out of
`TrackingReferenceSurfaceMapService`: `RecoveryMapProjection` exposes the frozen
ReLOC-facing `SurfaceMap` adapter while consuming `AcceptedFrameStore`, and
`OutputFusionProjection` alone replays final mesh input. A recovery reference no
longer flushes final-mesh history. Phase 3 is complete for the current
architecture campaign: the explicit mode, planning, execution, selection,
accepted-coarse validation, and ReLOC workflow objects are now in the production
path. Phase 4 should now cut adapter responsibility: prior/fine/ReLOC adapters
must return candidate facts and leave final arbitration at the workflow boundary.
The first Phase 4 cut moves the motion-prior candidate path so
`SequentialSurfacePoseProvider::estimateCandidates()` returns both the LK
candidate and the legacy-particle fallback candidate when the old single-result
path would have internally preferred the particle fallback for a large LK step.
`estimate()` keeps the previous single-result order, so this is an ownership /
candidate-surface cut rather than a parameter or threshold change.
The workflow executor now calls `FineAligner::alignCandidates()` and preserves
the returned candidate list on `TrackingPoseAttempt`; `CandidateSelector`
chooses the authoritative fine-alignment candidate from that list. This
establishes the production call surface needed to move
`PriorPoseFineAligner`'s internal ordered/legacy/PCL candidate selection out to
workflow-level selection.
`PriorPoseFineAligner` now overrides that surface and returns
`AlignmentResult` entries with `AlignmentCandidateSource` for initial-pose,
internal ICP, ordered reference ICP, legacy projective guide, legacy ICP
reference, and PCL GICP. The candidate list now carries real pose-valid
refinement outputs when those refiners run. `CandidateSelector` now selects the
authoritative fine-alignment winner from those candidates and `AttemptExecutor`
normalizes the selected winner's diagnostics; wrapper failure no longer hides a
usable candidate from workflow arbitration. `LegacyFeatureReLOCAdapter` now
publishes `ReLOCCandidate` facts for feature-pose, coarse, and fine stages, and
`ReLOCRecoveryWorkflow` derives the accepted ReLOC result from selectable fine
candidates instead of blindly trusting adapter-level wrapper status. Phase 4 is complete for the current architecture campaign: accepted ReLOC now must come from selectable candidate facts, and the frame summary / CSV records the selected ReLOC candidate source. Phase 5 is complete for the current architecture campaign: the reference-service resident CUDA hook and the fusion surface map resident integration hook both use `TrackingResidentMapBackend`, with `CudaResidentTrackingMapBackend` as the sole adapter around `CudaTsdfSurfaceState`; backend integration failures now flow through normal `TrackingResult` error handling. Phase 6 is complete for the current architecture campaign: it removed the discarded metrics/publisher shims; `.gitignore` now explicitly tracks `src/TrackingV3/Publish/**`; focused metrics/publisher/public-API contracts are split out; V3 `GlobalOptimization()` no longer reports successful placeholder work when no optimization backend is installed; the production source table no longer carries Tracking V3 `Null*` shims (`NullGpuResourceManager`, `NullDeviceFrameCache`, `NullFrameHistory`, `NullSurfaceMap`, `NullStateCommitStage`, or pipeline-stage null components); component failure coverage now lives in `TrackingV3RejectingComponentContract`; production selection options now use `select*` wording; diagnostic LK, motion-prior, fine-aligner, pipeline, coarse/reference, resident CUDA, and legacy TSDF options now use explicit `use*` wording without old-key aliases; SlamInterface V3 activation uses backend selection rather than a bool enable alias; accepted-coarse workflow naming uses validation wording; active source/tests no longer carry no-op/placeholder/suppression wording and only keep `Adopted` as a result-state enum/string.

Phase 4 boundary cleanup now also removes direct `PointImage` type access from
`PriorPoseFineAligner`: ordered tensor/reference reading is routed through
`OrderedSurfaceAccess`, while native legacy point-image reads are isolated in
`LegacyOrderedSurfaceAccess`. This keeps the fine-aligner on a typed ordered
surface access contract and leaves `PointImage` handling behind the legacy
adapter boundary.

Phase 6 retained-frame cleanup now also removes the production `retainSurfaceFrame()` deep-copy fallback: retained frames must carry an owner-backed `FrameHandle` / payload owner, and focused contract fixtures create owner-backed synthetic frames instead of relying on transient `SurfaceFrame(descriptor)` inputs.

Phase 6 test-topology naming cleanup now also reserves `null*` wording for real pointer/nullopt semantics: focused rejecting-component fixtures use `rejecting*` / `failure*` variables rather than advertising failure fixtures as no-op/null defaults.

Phase 6 CUDA runtime availability naming cleanup now removes active `probe*` wording from the CUDA runtime detection surface: `CudaRuntimeAvailability` / `queryCudaRuntimeAvailability()` describe capability detection without a phase-era probe surface.

Phase 6 OptimizationScheduler request-surface cleanup now makes `pollRequest()` explicitly fail with `NotImplemented` when no optimization request backend is installed, instead of successfully returning an empty request.

Phase 6 log-schema cleanup now anchors `TrackingLogSchema.md` to the current source-emitted `TRACKING_V3_*` labels from `SlamSample`, `SlamInterface`, and adapter summaries. Historical stage field lists remain diagnostic explanations only; new default labels or field moves must update the schema from the actual `LogInfo/LogDebug` strings rather than preserving stale phase-era field tables.

Phase 6 CUDA compile-capability naming cleanup now replaces the internal build macro `AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA` with `AIDITE_SLAM_TRACKING_V3_WITH_CUDA`. The user-facing CMake option and JSON runtime capability fields are unchanged; this removes enable-era wording from the V3 source/test compile guards without adding a new runtime switch.

Phase 6 reference-candidate naming cleanup now distinguishes candidate evaluation from final selection: mesh / TSDF raycast / map-projective / guide-frame reference candidate toggles use `use*ReferenceCandidate`, while `select*Reference` remains the only final-selection wording. No old JSON-key aliases were retained, and `SlamInterface` / `SlamSample` info logs use the same candidate wording.

Phase 6 run-summary wording cleanup now removes enable-era field names from the primary-coarse arbiter, native-primary initializer, and final-fusion consistency-skip summaries. These run-level summaries now log `usePrimaryCoarseArbiter`, `useNativePrimaryInitializerArbiter`, and `skipFinalFusionConsistencyAfterTrackingReferenceReady`, matching the existing config/option field names without changing behavior.

Phase 6 legacy octree / tracking-reference TSDF wording cleanup now replaces the remaining V3 map-backend enable-era option names with explicit use wording: depth-range filter, frame-consistency filter, raycast-reference map quality, CUDA ordered-reference quality, CUDA TSDF integration prepass, space-contribution stats, and the raycast geometry cache all use `use*` / `kUse*` names. The built-in JSON config and focused legacy-TSDF/lifecycle contracts use the new keys only; no old-key aliases were retained.

Phase 6 CUDA TSDF surface-state wording cleanup now replaces the remaining V3 CUDA resident-state activation/output option names with explicit use wording: `useCudaTsdfSurfaceState`, `useResidentReferenceOutput`, and `useOccupancyFirstHitRaycast`. `SlamSample`, built-in JSON config, CUDA backend contracts, and lifecycle config parity now use the new keys only; no old-key aliases were retained.

Phase 6 CUDA state documentation cleanup now updates dated planning references that still named retired CUDA state activation/output keys; current planning docs now point to the same `useCudaTsdfSurfaceState` / `useOccupancyFirstHitRaycast` JSON keys as the code and built-in config.

Phase 6 active enabled-wording cleanup now changes the tracking-reference TSDF summary field from `enabled` to `active` and renames local helper parameters to `useCandidate`, leaving result-state `Adopted`, existing `SLAM_SAMPLE_ENABLE_VTK`, and legacy adapter `enableColor` semantics intact.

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

1. Keep PCL/GICP selection default-off; do not re-enable it as a hidden winner.
2. Do not promote any of the rejected 301..600 experiments: hard projective
   step gate, global legacy ICP reference selection, or removal of TSDF rescue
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
19. Efficiency follow-up plan:
    `docs/planning/2026-06-14-tracking-v3-efficiency-slimming-plan.md`.
    Full point-map removal is rejected. The next speed cut should preserve the
    continuity role of point-map reference while bounding it as a sliding/lazy
    map, then verify only `bareEquip02_lower 000_300` before considering wider
    runs.
20. Current efficiency target is `<=1.5x legacy` without significant RT,
    valid-pose, or adjacent-relative regression. Stage 240 proved that direct
    particle-prior retry cannot be removed wholesale, and Stage 241 proved that
    preserving only the prior estimate is not enough; those paths affect
    recovery/reference cadence. Stage 242 kept the path and optimized inside
    projective guide by reusing V3-native ordered samples/reference pixels,
    improving the clean typical row from
    `105.766s / 23.265s = 4.55x` to
    `102.391s / 23.515s = 4.35x` while staying strict adjacent close. Remaining
    cost is dominated by TSDF raycast reference, fusion integration, legacy
    coarse particle, and legacy ICP. Next cuts should preserve behavior and
    optimize structured data reuse; do not cache or propagate `PointImage`
    through V3 core.
21. Stage 247 proves legacy ICP is not removable yet: disabling it collapses
    `bareEquip02_lower 201_500` coverage to `119/300` and pushes V3 into
    expensive internal/PCL/point-map fallback. Stage 248 should therefore
    replace the algorithmic principle, not the data structure: implement a
    V3-native ordered fine ICP that projects current `SurfaceTensor` samples
    into the raycast ordered reference, trims residuals, solves point-to-plane,
    and reports the same residual/corr/stable signals. `PointImage` remains
    adapter-only.
22. Stage 248 first implementation is retained with guardrails:
    `useOrderedReferenceIcp=true`, `selectOrderedReferenceIcp=true` in
    `SlamSample/algPara.json`, primary native ordered ICP adoption, and forced
    legacy ICP when `allowLegacyIcpReferenceRescue=true`. The native path must
    stay `SurfaceTensor`/`SurfaceFrame` based; `PointImage` remains only inside
    legacy adapters. Typical-row result:
    `bareEquip02_lower 201_500` V3/legacy valid `268/274`, no adjacent hit,
    V3 elapsed `83.593s` vs legacy `23.454s` (`3.56x`). Next work should not
    tune ICP thresholds; it should attack the remaining structural costs:
    TSDF raycast reference construction, TSDF integration, and legacy
    reference-particle coarse registration.
23. Stage 249 starts from the Stage 248 timing split. Fine ICP is no longer the
    dominant bottleneck (`alignTotalSec=5.535`), while the visible heavy items
    are TSDF raycast reference (`refTsdfRaycastSec=19.931`), TSDF/reference-map
    integration (`integrateTotalSec=17.782`), and reference-particle coarse
    (`totalSec=10.500`). The missing bucket is still large, so first add
    timing for motion prior, retained-frame snapshot, state commit, map update,
    and per-frame pipeline stages before making another broad behavior cut.
24. Stage 249 candidate cuts must be structural and reversible:
    - lazy coarse: try the existing best motion prior plus native ordered ICP
      first, and run reference-particle coarse only when that candidate fails
      validation;
    - particle de-dup: separate motion-prior particle state maintenance from
      expensive reference/coarse/fine attempts, preserving the Stage 240/241
      recovery lesson;
    - retained snapshot slimming/timing: retain only the ordered tensors used by
      reference/raycast/coarse/fine lifetimes, with no `PointImage` retention.
    Validate each cut only on the typical `bareEquip02_lower 201_500` row before
    expanding.
25. Stage 249 latest typical-row status:
    - confirmed timing root cause after instrumentation;
    - explicit motion-prior JSON overrides now work after fallback-policy
      defaults;
    - no-motion-particle ablation is stable on `bareEquip02_lower 201_500` and
      improves ratio to `2.93x`;
    - naive primary coarse defer is rejected because it creates an adjacent
      outlier after a missing frame;
    - continuous-frame-only primary coarse defer is retained as an experiment:
      `291/274` valid, no adjacent hit, `61.672s / 23.500s = 2.62x`, coarse
      calls `30`;
    - do not promote the combination as a global default until more rows are
      checked, because direct/relative means are higher than the no-motion
      baseline.
26. Next efficiency cut should target the remaining large buckets:
    `referenceSec ~= 19.5s` and `mapUpdateSec ~= 20.8s`. Prefer structural
    reuse in the TSDF/raycast/reference-map path. Do not re-expand
    `PointImage` into V3 core; keep it adapter/backend-only.
27. Stage 250 keeps the continuous-frame coarse defer and refines motion-prior
    particle gating into two responsibilities. Full routine particle gating is
    rejected after a rerun produced an adjacent hit at `10->11`; the retained
    250E candidate keeps large-LK-step particle arbitration but skips
    low-confidence/failed-LK routine particle search on continuous accepted
    frames. Typical row `bareEquip02_lower 201_500` now runs at
    `69.343s / 23.719s = 2.92x`, with V3/legacy valid `289/276`, common
    `273`, and no adjacent threshold hit. `motionPriorSec=12.563s`, so it is
    improved but no longer the only target; the next work item is TSDF
    raycast/reference-map/update reuse: `referenceSec=19.900`,
    `mapUpdateSec=18.489`, `raycastReferenceMapSec=10.701`,
    `integrateFusionMapSec=14.777`. A direct raycast reference-map quality skip
    is rejected because it produced an adjacent hit, so the fix must be
    lazy/fallback quality rather than deleting the quality signal.
28. Stage 250D source-support-only raycast quality is also rejected. It reduces
    the typical row to `52.188s / 24.015s = 2.17x`, but creates an adjacent
    hit at `202->203` / sourceIndex `403` (`2.883mm / 3.471deg`). The next
    reference/update optimization must reuse or narrow the full quality path
    instead of replacing it with a weaker global proxy.
29. Stage 250F keeps full reference quality semantics but slims the query:
    `PointCloudSurfaceMap::buildReference()` now uses a V3-native
    `hasNeighborWithin()` existence query for quality sampling instead of
    full nearest-point search with per-sample voxel sorting. This does not
    change thresholds or expand `PointImage` beyond legacy adapter/backend
    boundaries. Typical row `bareEquip02_lower 201_500` runs at
    `61.219s / 23.469s = 2.61x`, with V3/legacy valid `289/270`, common `267`,
    and no adjacent threshold hit. `raycastReferenceMapSec` drops to `1.228s`;
    remaining dominant cost is now `mapUpdateSec=19.773s`, especially TSDF
    integration / guide update.
30. Stage 250G reuses the backend-owned raycast native frame inside
    `LegacyOctreeTsdfBackend::integrate()` when the accepted
    `orderedReferenceFrame` is exactly the backend's current raycast reference.
    This avoids one internal legacy-frame rebuild without exposing `PointImage`
    outside the backend. Typical row improves modestly to
    `60.016s / 23.469s = 2.56x`, V3/legacy valid `291/275`, common `272`, and
    no adjacent threshold hit. The remaining root cost is still
    `mapUpdateSec=19.650s`; further progress likely requires replacing or
    structurally splitting legacy TSDF integration, not adding more guards.
31. Stage 251A splits routine TSDF fusion cadence from tracking reference
    cadence with `routineFusionFrameStride=2`. On
    `bareEquip02_lower 201_500`, ratio improves to
    `55.218s / 23.750s = 2.32x`, V3/legacy valid `290/273`, common `270`,
    and no adjacent threshold hit. `mapUpdateSec` drops to `13.917s`, but
    adjacent max rises to `1.755mm / 1.653deg`; do not continue by simply
    increasing stride.
32. Stage 251B should remove duplicated legacy-particle work from the
    tracking-only prior chain. The primary prior chain may still use legacy
    particle as a rescue, but tracking-only must remain lightweight
    V3-native LK/CV/centroid style. Do not add `PointImage` caching or move
    legacy frame structures into V3 core.
33. Stage 251B result is retained on the typical row:
    `51.328s / 23.719s = 2.16x`, V3/legacy valid `290/276`, common `272`,
    direct mean/p95/max `0.553/0.918/1.257mm` and
    `0.423/0.646/1.435deg`, adjacent relative mean/p95/max
    `0.228/0.576/1.407mm` and `0.156/0.484/1.062deg`, no adjacent hit.
    `motionPriorSec` drops to `8.449s`, while `mapUpdateSec=13.800s` and
    `referenceSec=10.367s` remain. Next work should reduce primary-chain
    legacy-particle dependence through a V3-native rough prior / anomaly
    fallback split, not by caching `PointImage`.
34. Stage 252A reference cadence is rejected. It activated guide/cache
    (`guideFrameReference=126`) but caused more candidate competition,
    `referenceSec=20.123s`, `fineSec=10.998s`, total
    `68.797s / 23.531s = 2.92x`, and an adjacent hit at
    `202->203 @ sourceIndex 403 = 1.112mm / 2.122deg`. The experimental
    `routineTsdfRaycastReferenceStride` code/config was removed. Record:
    `docs/planning/2026-06-15-tracking-v3-stage252-reference-cadence-plan.md`.
35. Stage 253A native-only fine ICP cut is rejected. Temporary config disabled
    legacy fine ICP while keeping ordered-reference ICP enabled, but
    `orderedReferenceIcpFailed=220` fell into PCL competition/fallback,
    `fineSec=40.089s`, total `86.812s / 23.438s = 3.70x`, and first adjacent
    hit `10->11 @ sourceIndex 211 = 3.610mm / 3.159deg`. Legacy ICP cannot
    be removed until ordered-reference ICP failure causes are fixed. Record:
    `docs/planning/2026-06-15-tracking-v3-stage253-native-fine-icp-cut-plan.md`.
36. Stage 254A backend-local raycast template cache is rejected after direction
    review. It produced cache hits and reduced `raycastTemplateBuildSec`, but
    total speed stayed about `51.188s / 23.454s = 2.18x`, and the approach
    keeps drawing optimization effort back to legacy `PointImage`. Borrow
    legacy's map-to-frame raycast/reference principle, but do not make
    `PointImage` a V3 core, pipeline, state, metrics, or optimization focus.
    Next real path is not another local cache: either decouple synchronous full
    TSDF fusion from tracking, or fix ordered-reference ICP enough to retire
    legacy ICP safely.
37. Stage 255A proves the map-reference coarse direction but rejects the
    every-frame version. With `deferPrimaryCoarseAlignment=false` on
    `bareEquip02_lower 201_500`, adjacent RT becomes clean
    (`max=1.010mm / 0.743deg`), but runtime worsens to
    `69.890s / 23.844s = 2.93x`, V3 valid drops to `269`, and
    `coarseCalls=360`. Implement the next fix as an event-driven
    map-reference coarse proposal behind V3 `CoarseAlignmentResult`, not as
    another `PointImage` cache or a permanent every-frame legacy particle path.
    Record:
    `docs/planning/2026-06-15-tracking-v3-stage255-map-reference-coarse-plan.md`.
38. Stage 255B implements the event-driven coarse proposal. On
    `bareEquip02_lower 201_500`, V3/legacy becomes
    `55.312s / 23.594s = 2.34x`, valid `292/277`, direct
    `0.330/0.632/1.242mm`, adjacent `0.217/0.591/1.389mm`, no adjacent hit.
    `coarseCalls=120`, much lower than every-frame coarse `360`, but the
    runtime is still above the default `2.25x`. Treat this as a
    stability/root-cause fix. The next efficiency step is not more threshold
    layering: reduce synchronous `mapUpdateSec/referenceSec/motionPriorSec`
    and replace legacy coarse internals with a V3-native `SurfaceTensor`
    backend over time.
39. Stage 256A/B/C are rejected. Fusion stride=4 barely improved speed and
    worsened direct RT; point-map/projective primary both regressed speed and
    created an adjacent hit; narrowed coarse-probe trigger missed the key
    local-basin takeover at sourceIndex `218`. The code has been restored to
    the Stage 255B broad probe condition.
40. The `PointImage` boundary is non-negotiable for the next efficiency work:
    it may remain inside legacy adapter/backend implementations required to
    call old ICP / particle / TSDF APIs, but it must not become a V3 core data
    structure, cache, pipeline state, metric, or optimization focus.
41. Next structural direction: split raycast geometry, guide-history commit,
    and final TSDF fusion so tracking no longer waits on full synchronous
    fusion; in parallel, replace legacy coarse/fine internals with
    `SurfaceTensor` ordered-reference implementations. Do not continue by
    adding thresholds, broad validators, or dataset-specific probes.
42. Stage 257A rejects the naive guide-history split. Direct current-frame
    guide commit lowered `integrateGuideUpdateSec` but collapsed
    `raycastRefValid` / `raycastRefOverlap`, dropped V3 valid to `220/300`,
    and introduced an adjacent hit. The code is reverted. Future work must
    preserve the raycast/reference-guide projection semantics while optimizing
    the implementation, or replace it with a V3-native ordered equivalent.
43. Stage 257B rejects guide-projection micro-optimization as a real path. The
    backend-local pass-by-value/direct-projection version ran
    `56.672s / 23.516s = 2.41x` on `bareEquip02_lower 201_500` and did not
    reduce `integrateGuideUpdateSec`. After reverting, the same row exposed
    the real low-observability issue at
    `202->203 @ sourceIndex 403 = 2.255mm / 1.550deg`: legacy used particle
    rough init then ICP (`roughResidual=0.066154`, `residual=0.044834`,
    `corrCount=5235`, no ReLOC), while V3 entered legacy ICP from
    constant-velocity prior (`residual=0.045112`, `corr=4658`) without coarse
    proposal. Next implementation should be a V3-native map-reference coarse
    proposal for weak ordered/raycast references, not more `PointImage`
    projection/cache tuning.
44. Stage 258 implements the first narrow version of that structural fix:
    `validateLowObservableLegacyIcpWithCoarseAlignment` reuses accepted coarse
    probe arbitration when TSDF raycast ordered reference has extremely low
    coverage, ordered-reference ICP correspondence is low, and legacy ICP has
    taken over from a non-particle prior. On `bareEquip02_lower 201_500`,
    V3/legacy is `56.625s / 23.656s = 2.39x`, valid `290/276`, common `273`,
    direct `0.626/1.077/1.494mm`, adjacent `0.228/0.648/1.496mm`, no
    adjacent hit. The `sourceIndex 403` outlier is reduced to
    `1.082mm / 0.547deg`; `coarseCalls` rises only from `127` to `133`.
    Treat this as a stability/root-cause improvement, not an efficiency fix.
45. Stage 266 implements routine LK bypass as a structural efficiency fix:
    contiguous primary tracking now uses cheap constant velocity into the
    TSDF raycast/reference-bound path while recovery and explicit retry keep
    heavier prior paths. On `bareEquip02_lower 201_500`, elapsed improved to
    `44.750s / 23.719s = 1.89x`, valid `293/274`, adjacent max
    `1.192mm / 0.957deg`, no adjacent hit. The remaining costs moved to
    `mapUpdateSec/referenceSec/fineSec/coarseSec`.
46. Stage 267 rejects the island-filter half-scan shortcut. It looked like an
    equivalent neighborhood optimization but caused major direct drift on the
    typical row. Do not reapply that shortcut unless identical validity masks
    are proven first.
47. Stage 268 implements prefetch input plus retained prior-frame snapshots.
    It removes V3-only upfront frame loading from the `SlamSample` harness and
    fixes the shallow `SurfaceFrame` prior-frame lifetime bug exposed by
    streaming input. On `bareEquip02_lower 201_500`, elapsed is now
    `33.610s / 23.657s = 1.42x`, valid `293/270`, common `270`, direct
    `0.789/1.193/1.680mm`, adjacent `0.262/0.686/1.259mm`, no adjacent hit.
48. Stage 269 rejects the ordered-diagnostic skip. Skipping native ordered ICP
    pre-evaluation before legacy ICP rescue/selection did not improve the
    typical row (`34.312s / 23.625s = 1.45x`), reduced V3 valid poses to
    `290`, and was reverted. Do not repeat this as a shortcut; ordered/legacy
    handoff needs a real native replacement path, not a diagnostic suppression.
49. Stage 270 rejects replacing raycast map-quality with ordered-quality
    estimation. It removed `raycastReferenceMapSec` locally, but destabilized
    reference selection on `bareEquip02_lower 201_500`: elapsed regressed to
    `36.219s / 23.672s = 1.53x`, V3 valid dropped to `289`, and adjacent RT
    hit `71->72 @src272 = 4.308mm / 2.398deg`. The code was reverted. The
    raycast map-quality path is currently part of stable TSDF reference
    arbitration, not disposable logging.
50. Next step: stop widening validators, thresholds, and coarse probes.
    Efficiency pursuit should target synchronous
    `referenceSec/mapUpdateSec/fineSec/coarseSec` and replacing legacy
    ICP/coarse internals with V3-native ordered-reference implementations.
    Keep `PointImage` confined to private legacy adapter/backend code.
51. Stage 271 timing decomposition says the next root cause is reference/map
    lifecycle, not another ICP threshold pass. On `bareEquip02_lower 201_500`,
    V3 was `33.688s / 23.656s = 1.42x`; pipeline buckets were
    `mapUpdateSec=10.699`, `referenceSec=9.796`, `fineSec=6.098`,
    `coarseSec=3.836`, and `motionPriorSec=1.150`. Legacy rough+fine was
    about `4.923s` total. V3 fine+coarse remains higher than legacy, but the
    largest single cost is still synchronous TSDF/reference-map lifecycle.
52. Stage 272 keeps a structural reference-map cadence cut:
    `trackingV3.reference.pointMapUpdateFollowsFusionMap=true`. Non-fusion
    frames no longer synchronously expand the point-map/reference-map path;
    eligible fusion frames still update both maps. On the typical row it skipped
    `133` reference-map integrations, reduced `integrateReferenceMapSec`
    from `1.982s` to `1.058s`, and kept strict adjacent RT close:
    elapsed `33.125s / 23.656s = 1.40x`, V3/legacy valid `293/273`,
    common `273`, direct `0.513/1.020/1.896mm` and
    `0.396/0.710/1.114deg`, adjacent `0.262/0.719/1.184mm` and
    `0.126/0.455/1.058deg`, with no adjacent `2mm / 2deg` hit.
53. Next structural efficiency target remains TSDF raycast/reference lifecycle
    (`referenceSec` around `9.8s`) and native ordered-reference replacement
    of legacy coarse/fine internals. Do not revive the rejected ordered-quality
    shortcut, ordered-diagnostic skip, or dataset-specific validators.
54. Stage 273 rejects simply increasing effective native ordered-ICP samples.
    It reduced legacy ICP usage from `165` to `18` rows and fine time from
    `6.327s` to `3.836s`, but shifted work into coarse/reference/map update:
    coarse calls rose `120 -> 176`, elapsed regressed to
    `34.015s / 23.828s = 1.43x`, and direct RT worsened to
    `0.942mm / 0.596deg` mean. Adjacent stayed under threshold, but this is
    not a replacement-quality or efficiency win. The code was reverted.
    Native ordered ICP needs better correspondence semantics, not just more
    sampled pixels.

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
