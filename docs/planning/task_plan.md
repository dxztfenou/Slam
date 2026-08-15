# Tracking V3 活跃计划

> 这是当前唯一活跃计划入口。Stage 150 之前的详细历史已归档到
> `docs/planning/archive/2026-05-27-tracking-v3-stage149/`；更早材料保留在
> `docs/planning/archive/2026-05-19-tracking-v3/`。

## 当前目标

Tracking V3 当前进入 GO loop closure / pose graph 下一阶段。执行依据是
`docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md`。

GO-1：Graph snapshot 与后台 scheduler owner 已完成。GO-2 与 GO-CFG 已完成。
GO-3 shadow pose graph backend 已完成。GO-3B real robust pose graph shadow
solve 已完成。GO-3C fixed-data shadow evidence 已完成：V3 smoke harness 能在
固定数据结束后消费一次 shadow request 并记录 overlay/backlog/bad-edge summary。
GO-3D full-scan RT/PLY loop evidence 已完成：四组 bareEquip 全量 texture RT 均
出现非相邻近邻回访窗口，四组 V3 full run 均产出 `FinalFusionFront.ply`；但当前
surface edge 仍全部停留在 rejected/diagnostic，shadow changed poses=0。GO-3E
optimized RT delta logging 已完成：优化产生 changed pose 时会打印优化前/后的
RT，用于确认确实发生位姿变动。GO-3F real-data revisit debug harness /
diagnostics prep 已完成：SlamSample 会打印真实数据 rejected reason 分布和 top
geometry-mismatch 摘要。GO-3G loop-candidate recall distribution 已完成：候选
召回不再只偏向最近或首个 anchor。GO-3H verifier centroid-gate diagnostics 已完成：
真实数据 `GeometryMismatch` 全部死在 pre-ICP centroid gate。GO-3I
centroid-seeded verifier prealignment 已完成：raw centroid 超限候选已进入
verifier ICP，但当前短段转为 `LowCorrespondence`。GO-3J distributed verifier
patch sampling 已完成：surface revisit accepted edges 与 optimized pose delta 已出现。
GO-3K shadow overlay quality validation 已完成：优化确实改变 RT，但 switched edge 与 pose mismatch 过高。GO-3L accepted-edge quality / robust switch tightening 已完成：used edge 最大 mismatch 被压到约 5mm 内。GO-3M shadow correction accumulation bound 已完成：单条 loop edge 不再拖动 downstream tail，shadow delta 已收敛到 bounded diagnostic correction。GO-3N real pose graph solver handoff / backend integration prep 已完成：shadow summary 可区分 backend/fallback/gate，且有效图会标记 externalSolverInputReady。GO-3O real pose graph backend implementation 已完成：有效图切到 `InternalPoseGraph`，输出分布式 translation-only shadow optimized poses。GO-3P pose graph backend quality validation / SE(3) gate 已完成：shadow result 现在打印 pose delta 与 refusion gate，0..78 smoke 因 max delta 7.397793mm 被 `ExcessivePoseDelta` gate 拦住。GO-3Q SE(3) rotation solve / backend quality tightening 已完成：`InternalPoseGraph` 同时输出 translation/rotation shadow optimized poses，rotation max 0.073610148rad 未超 5°，但 translation max 6.778506mm 仍触发 `ExcessivePoseDelta`。GO-3R pose-graph quality tightening / used-edge robustness 已完成：surface revisit solve weight 降为 sequential 的 0.15，0..78 smoke 收敛到 `Se3BackendNotValidated`，translation max 4.885296mm、rotation max 0.079282337rad。GO-3S fixed-data backend quality validation 已完成：四段固定短段中 03U 因 rotation max 0.275350022rad 触发 `ExcessivePoseDelta`，GO-4 继续 blocked。GO-3T rotation robustness / angular edge conditioning 已完成：0.065rad bounded rotation correction 使 03U/01U/04U 不再 excessive。GO-3U fixed-data edge stability / refusion entry audit 已完成：no-edge 场景独立打印 `NoUsableSurfaceRevisitEdges`，不再混入泛化 `NotReady`。GO-4-preflight 已收口：GO-4 前只保留一个进入/阻断判定，不再继续开 GO-3V/GO-3W 或新的 preflight 子阶段。GO-4-data-gate 已完成：两组 260729 新数据证明有真实 loop/global-opt 救场需求，但当前 V3 shadow graph 因节点/可用边不足仍不能直接 refusion。GO-4-MVP shadow version 已收口：当前版本只发布 versioned overlay、优化前/后 RT delta 和 gate 诊断，不发布 optimized mesh。GO-4 refusion
继续 blocked，不能仅凭 PLY 存在进入
optimized mesh 发布。2026-07-31 provisional recovery 生命周期审计已完成最小诊断字段；当前新数据前缀的主要阻断不是 pending confirmation 长期卡住，而是后续帧没有持续产生可 start / 可晋升的 provisional recovery，仍属于前端可达性问题。runbook 复验显示 260729 新数据仍缺 usable overlay，GO-4A 暂缓；下一步回到 V3 前端可达性。
2026-07-31 early bridge / pollution arbitration 诊断已完成第一版：新增 selected candidate status/pose-valid/from-last-accepted step 诊断列后复跑 `output2607291530_castModel_02/Upper 0..40`，确认 source `11` 首个断点是 validator `LargeJump`，source `12` 是 `HighResidual`，source `13+` 才进入 same-anchor `lostRecoveryEscalationDeferred`；GO-4A 继续 blocked，下一步只允许打开 bridge 候选 provisional/delayed-promotion 行为 owner。bridge delayed confirmation retention 已完成最小版：pending recovery 首帧确认失败后最多保留到 `gap=2`，`gap=3` 自动丢弃；`0..40` 从 `7/41` 提升到 `9/41` world poses，但 `0..120` 仍为 `9/121` 且 `NoUsableSurfaceRevisitEdges` / `changedPoses=0`，下一 owner 固定为 source `12` 之后的 reference / aligner continuity，不进入 GO-4A。post-confirmation 诊断确认 source `13` 已使用 frame `13` committed anchor，但 raycast reference 被 qualityRejected，转 projective map fallback 后 fine-aligner 产生 `LegacyFailure` / 大 step；source `18` 是 `statePromotionDeferred=1` 的 pending recovery，不是 world pose。DSSI 当前实时导出链路另行复核：`D:\code\_worktrees\dssi-adapt-res1f\build\Release\output\Upper 0..120` 用 DSSI Release config 跑当前 V3 smoke 得到 `96/121` graph-visible world poses、`accepted=106/121`、`mapFrames=106`，因此不能用 `output2607291530` 的 `9/121` 结论描述 DSSI 实时窗口。DSSI 当前输出改用 batchEnd 配置后，graph gate 已到 `Ready`：`backend=InternalPoseGraph`、`externalSolverInputReady=true`、`usedSurfaceEdges=21`、`changedPoses=42`、delta max `1.716mm`；但 `refusionGate=Se3BackendNotValidated` 且 `maxPoseMismatchMm=88.203`，只能进入 GO-readiness / diagnostic refusion dry-run 前置质量诊断，仍不能发布 optimized mesh。

2026-07-31 最新备份数据 `D:\Data\output2607301352_castModel_01\Upper` 改为当前优先基准：数字帧 `924` 个，texture RT `799` 个，source `35..45` 附近 RT 连续且邻帧 step 正常。stale particle residual 已修，confirmed provisional smoke 诊断已修：被后续 `currentFrameConfirmsPendingRecovery=1` 确认的 pending frame 会在 `TrackingV3WorldPoseDiagnostics.csv` 标为 `v3-provisional-confirmed`，未确认 provisional 仍不计入 GO graph。DSSI Release config `0..120` 两次复跑收敛到 `34/121`、`35/121`，但主断点仍在 source `36/37` 后；当前 owner 仍是 latest-data 前端恢复连续性 / reference-aligner continuity，不调 GO 权重，不放宽 validator，不发布 optimized mesh。

执行规则：

1. 每次只打开一个 owner boundary；GO-3E 已关闭，GO-4 仍不得越过 gate。
2. 代码修改前先更新 `docs/planning/progress.md`，写清 target / non-target /
   touched files / exit criteria。
3. GO-3 字母子阶段到 GO-3U 截止；后续按 `GO-4-preflight` / `GO-4` 里程碑命名。
4. 不直接 merge `D:\code\slam-refactor-global-opt`，不改 ReLOC internals，不把
   `SurfaceMapIntegrationRequest` 的裸指针带到后台线程。
5. `GlobalOptimization()` 在 V3 首版只做异步 request enqueue；`true` 表示入队，
   不表示优化或重融合完成。

## GO-4 前收尾定义

目的：

- 收口 GO-3 shadow pose graph：确认后台优化是否已经能产生稳定、可审计、与前端隔离的 `OptimizedPoseOverlay`。
- 把下一步变成单一决策：是否开始 GO-4 的 versioned background refusion 实现；不再继续用 GO-3 字母阶段做小修小补。
- 在 GO-4 打开前明确失败原因，使“不进入 GO-4”也是可交付结论，而不是继续无限延伸。

任务边界：

- 只允许固化现有证据、entry gate、阻断原因、日志/合同测试口径和 versioned refusion 安全契约。
- 不再新增 GO-3V/GO-3W，不继续调 loop detector / verifier / robust weight 阈值；除非某个 gate 无法被观测，才允许补最小诊断日志。
- 不进入 GO-4 refusion，不发布 optimized mesh，不修改 front-end tracking truth、accepted truth、motion prior 或 live TSDF。
- GO-4 的第一版只能消费独立 snapshot + global pose overlay，输出独立 global mesh/version；失败时丢弃该版本，不能回写前端事实。
- `GlobalOptimization()` 仍只表示 request enqueue；任何 optimized RT / mesh 完成状态必须由 result/log/version 字段表达。
- 新数据到手后的验证入口固定为 `docs/planning/2026-07-29-go4-new-data-validation-runbook.md`；先按 runbook 做 RT/edge/shadow summary 判定，再决定是否打开 GO-4 implementation。

GO-4 可开始实现的最低条件：

1. `graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`externalSolverInputReady=true`，且 no-edge 场景明确返回 `NoUsableSurfaceRevisitEdges` 并跳过本次 refusion。
2. 优化后 RT 变化可审计：changed pose 有 before/after RT，delta/rotation 不触发 `ExcessivePoseDelta`，坏边有 rejected/switched 解释。
3. versioned refusion 只读 snapshot / overlay，不读取 live `AcceptedFrameStore`，不持有 tracking/runtime mutex，不携带 `SurfaceMapIntegrationRequest` 裸指针跨线程。
4. 发布路径有 epoch/version 校验、取消/失败回滚、空 mesh 拦截和“继续前端输入时旧 overlay 过期”的保护。
5. 固定数据 smoke 能证明 GO-4 入口不会把 `NoUsableSurfaceRevisitEdges`、`ExcessivePoseDelta` 或 stale overlay 当作可发布 mesh。

如果打不成目的，优先怀疑：

- 真实牙扫 surface revisit 边不足或不稳定：同一牙不同面有点云重合，但 6DoF 位姿约束不足，导致可用边太少或角度/平移拉动不可信。
- verifier / switch-out 虽能接受边，但跨数据集质量不一致：某些段正常，某些段 no-edge、changed pose 过大或 edge mismatch 过高。
- pose graph backend 仍只能产生 shadow diagnostic correction，尚未证明 refusion 后 mesh 比当前 V3/legacy baseline 更好。
- 当前 map/refusion ownership 还不能安全隔离：如果 versioned mesh 需要回写 accepted truth、live TSDF 或 tracking map，GO-4 必须继续 blocked。
- 后台实时性不满足：优化/refusion 耗时造成 request backlog、stale overlay 或前端 Stop/Finish 语义不清。
- 证据集不足：如果固定 bareEquip 短段不能代表真实长扫回环，就只能给出 blocked 结论，不能用单段 PLY 非空替代质量证明。

收尾判定：

- 满足最低条件并经用户明确同意后，进入 GO-4 implementation。
- 任一关键条件失败时，记录阻断原因并保持 GO-4 blocked；不再创建新的 GO-3 字母阶段。

## 2026-07-27 GO loop closure / pose graph 工作计划

| 阶段 | 状态 | 进入条件 | 退出条件 |
|---|---|---|---|
| GO-0：方案与证据基线 | complete | 用户确认下一阶段方向 | 独立方案文档完成，`git diff --check` 通过 |
| GO-1：Graph snapshot 与 scheduler owner | complete | 当前计划落盘后，先写 progress scope | snapshot/edge/request 契约和 contract test 通过；不调用真实 solver |
| GO-2：Conservative LoopCueDetector + SurfaceRevisitVerifier | complete | GO-1 验收通过 | 产生可解释 `SurfaceRevisitEdgeFact`、reject reason、false-positive 记录 |
| GO-CFG：global optimization JSON mode | complete | GO-2C contract 通过 | `trackingV3.globalOptimization.mode` 能配置 V3 scheduler 自动模式，不覆盖 legacy |
| GO-3：Incremental Robust Pose Graph shadow backend | complete | GO-2 + GO-CFG 验收通过 | shadow `OptimizedPoseOverlay`、bad-edge 隔离、baseEpoch/backlog 证据稳定 |
| GO-3B：Real robust pose graph shadow solve | complete | GO-3 overlay owner 完成 | accepted/promoted edge 在 shadow overlay 中产生 bounded pose correction；坏边被 switch out |
| GO-3C：Fixed-data shadow evidence | complete | GO-3B shadow solve 完成 | V3 smoke harness 可消费 shadow request 并输出 overlay/backlog/bad-edge summary |
| GO-3D：Full-scan RT/PLY loop evidence | complete | GO-3C harness 证据完成 | 四组 bareEquip 全量 RT/PLY 输出与近邻候选表完成；只给 GO-2/GO-3 诊断输入 |
| GO-3E：Optimized RT delta logging | complete | 用户要求像 legacy 一样打印优化前/后 RT | shadow result 对 changed pose 打印 before/after RT；changed=0 时明确可见 |
| GO-3F：Real-data revisit debug harness / diagnostics prep | complete | GO-3E 完成且 GO-4 gate 未满足 | shadow summary 暴露 rejected reason 分布与 top mismatch 诊断；不改优化算法 |
| GO-3G：Loop-candidate recall distribution | complete | GO-3F 诊断显示真实数据候选主要被 GeometryMismatch 拒绝 | 有限候选覆盖 near/mid/far admitted anchors；不放宽 verifier |
| GO-3H：Verifier centroid-gate diagnostics | complete | GO-3G 后仍主要 GeometryMismatch | 区分 centroid-gate reject 与 ICP residual mismatch；不改变判定 |
| GO-3I：Centroid-seeded verifier prealignment | complete | GO-3H 证明 GeometryMismatch 全部是 pre-ICP centroid gate | Raw centroid 超限候选可进入 ICP correspondence；最终 residual/corr/observability 门槛不放宽 |
| GO-3J：Distributed verifier patch sampling | complete | GO-3I 后短段全部转为 LowCorrespondence | Patch samples 覆盖整帧有效点序列；不放宽 correspondence/residual 门槛 |
| GO-3K：Shadow overlay quality validation | complete | GO-3J 已产生 accepted surface edges 与 changed poses | 固定数据验证优化 RT/edge 质量；在通过前 GO-4 继续 blocked |
| GO-3L：Accepted-edge quality gate / robust switch tightening | complete | GO-3K 显示 changed poses 真实存在但 switched/mismatch 过高 | 减少错误 accepted edges；保留优化输出但不进入 refusion |
| GO-3M：Shadow correction accumulation bound / solver handoff gate | complete | GO-3L 后 used edge 质量改善但 optimized delta 仍偏大 | 限制 shadow 多边累计拉尾段伪优化，或明确进入真实 pose graph solver 前置 gate；不进入 refusion |
| GO-3N：Real pose graph solver handoff / backend integration prep | complete | GO-3M 已将 shadow correction 收敛为 bounded diagnostic | 明确真实 solver backend 接口、输入图质量 gate 和 fallback 语义；不进入 refusion |
| GO-3O：Real pose graph backend implementation | complete | GO-3N 已定义 backend/fallback/gate 输出契约，且固定数据图 `externalSolverInputReady=true` | 接入真实 pose graph backend 产生 shadow optimized poses；不进入 refusion，不修改前端 tracking truth |
| GO-3P：Pose graph backend quality validation / SE(3) gate | complete | GO-3O 已产生 `InternalPoseGraph` shadow optimized poses | result 暴露 pose delta 与 refusion gate；translation-only 0..78 smoke 因 delta 过大阻止 refusion |
| GO-3Q：SE(3) rotation solve / backend quality tightening | complete | GO-3P 显示 translation-only backend 可改 RT 但不能进入 refusion | 最小 SE(3) shadow solve 与 rotation delta summary 完成；translation delta 仍阻止 refusion |
| GO-3R：Pose-graph quality tightening / used-edge robustness | complete | GO-3Q 已有 SE(3) shadow solve，但 0..78 translation max 仍 > 5mm | Surface revisit solve weight 保守收敛；0..78 smoke 不再 excessive delta，仍不进入 refusion |
| GO-3S：Fixed-data backend quality validation | complete | GO-3R 单段 quality gate 已从 excessive delta 收敛为 `Se3BackendNotValidated` | 四段固定短段完成；03U rotation max 0.275350022rad 触发 `ExcessivePoseDelta`，GO-4 继续 blocked |
| GO-3T：Rotation robustness / angular edge conditioning | complete | GO-3S 证明 03U translation 不超限但 rotation delta 超 5° | 0.065rad bounded rotation correction 使 03U/01U/04U 不再 excessive；仍只输出 shadow overlay，不 refusion |
| GO-3U：Fixed-data edge stability / refusion entry audit | complete | GO-3T 解决 rotation excessive，但 02L 仍可能 NoUsableSurfaceRevisitEdges | `NoUsableSurfaceRevisitEdges` 独立成为 refusion gate；no-edge 只跳过本次 refusion opportunity |
| GO-4-preflight：Versioned refusion preflight / entry design | complete | GO-3U 已明确 no-edge / quality gate 语义 | GO-4 前收尾边界、目的、entry gate、失败原因、不再延伸规则和新数据验证 runbook 已写清；仍不发布 optimized mesh |
| GO-4-data-gate：New-data GO-4 candidate validation | complete | 用户提供 `output2607291521_castModel_01` / `output2607291530_castModel_02` 新鲜裂开数据 | 数据有大量 legacy/global-opt loop pairs 和 9–12mm pre→post RT 修正；当前 V3 shadow 因 no-edge / 前端不可达保持 GO-4 blocked |
| GO-4-MVP：Versioned shadow optimization closeout | complete | 用户明确要求先做一个版本并收尾 | 后台 shadow 优化链路、versioned overlay、before/after RT 诊断和 gate 语义作为第一版收口；不发布 optimized mesh |
| latest-data smoke determinism | active | 最新 `2607301352` 数据 RT 连续，但 smoke world-pose count 强摆动 | 先固定/解释前端 smoke 复现性，再评价 GO-4A |
| GO-4A：Versioned diagnostic refusion dry-run | blocked | 需要可复现的 usable `OptimizedPoseOverlay`；当前最新数据 smoke 结果仍不稳定 | 独立诊断 mesh version 可生成/丢弃；不替代实时输出，不回写前端 truth |
| GO-4B：Optimized mesh publish gate | blocked | diagnostic refusion 证明 mesh 质量优于当前 V3/legacy baseline | 有 epoch/version/quality/rollback 保护后，才允许讨论产品发布 |
| GO-4 long-path audit | complete | 长路径文档存在阶段与实现边界不一致 | runbook 已拆分 G0-G3 gate，补齐可复跑产物归档、长缺口边界和 `Se3BackendNotValidated` 的 LP3.5 前置任务 |

GO-1 最小实施队列：

1. GO-1A scope baseline：复查 `AcceptedFramePostCommitWorkflow`、
   `AcceptedFrameStore`、`OptimizationScheduler`、`TrackingV3Runtime`、
   `SurfaceMapIntegrationRequest`、`ReLOCResult` 当前契约；只记录事实，不改算法。
2. GO-1B graph contract types：新增/补齐 `Optimization/GraphTypes.*`，定义
   `GraphFrameSnapshot`、`PredecessorContinuity`、node admission、typed edge facts、
   `OptimizedPoseOverlay` 和 request state。
3. GO-1C snapshot publication：在 post-commit continuation 末尾生成 immutable
   snapshot；复制 scalar facts 并持有 retained `SurfaceFrame`，不得复制裸指针 view。
4. GO-1D scheduler/mailbox：让 `OptimizationScheduler` 接收 snapshot / edge fact /
   explicit request，区分 empty queue、rejected、stale、cancelled 和 backlog overflow。
5. GO-1E public API semantics：V3 `SlamInterface::GlobalOptimization()` 改为异步入队；
   legacy `_fusionMgr` 同步语义不变。
6. GO-1F contract verification：覆盖 snapshot ownership、`RecoveryGap/Unknown` 不生成
   sequential edge、overflow `NeedsResync`、stale epoch reject、request enqueue 状态。

GO-1 非目标：

- 不接 GTSAM/g2o/Ceres，不实现 pose graph solver。
- 不做 `LoopCueDetector` / `SurfaceRevisitVerifier` 的几何验证。
- 不做 refusion，不发布 optimized mesh，不修改前端 tracking pose / accepted truth。
- 不调 tracking acceptance threshold，不改变 ReLOC 内部算法。

GO-2 当前实施队列：

1. GO-2A contract baseline：新增 `LoopCueDetector` / `SurfaceRevisitVerifier`
   最小事实层；metadata temporal exclusion 只做非相邻候选召回；verifier 使用
   retained surface owned-storage 门禁和 positions centroid 粗几何残差，输出
   accepted/rejected `SurfaceRevisitEdgeFact`、reject reason、sample count 和
   recovery context。状态：complete。
2. GO-2B surface verifier：补 robust point-to-plane correspondence、
   normal coverage、observability / information matrix 和 CSV 所需字段。
   状态：complete；GO-2B1 metric baseline 与 GO-2B2 independent CSV writer 已关闭，runtime 自动落盘未打开。
3. GO-2C recovery promotion：记录 `RecoveryObservation`，做 anchor attribution 和
   多帧一致性 promotion；ReLOC internals 仍冻结。状态：complete。

GO-CFG 当前实施队列：

1. 只解析 `trackingV3.globalOptimization.mode` 到现有 `OptimizationMode::Mode00/01/10/11`。
2. `TrackingV3Runtime` 安装 scheduler 后应用该模式；`SlamSample` 不再用 legacy direct-impl bool 覆盖 V3 JSON。
3. contract 覆盖默认 off、batchEnd、continuous、continuousAndBatchEnd；不接 solver、不加 runtime CSV 自动落盘。状态：complete。

GO-2A 非目标：

- 不接 solver，不调用 pose graph backend。
- 不做 refusion / optimized mesh。
- 不把 centroid 门禁声称为 robust ICP；它只是第一版可复盘 false-positive 过滤。

GO-2B 已完成内容：

- verifier 读取 retained `SurfaceFrame` 的 positions/normals/validity。
- 使用有界 brute-force point-to-plane correspondence 与 Huber 权重，输出 residual、
  overlap、correspondence、normal coverage、observable DoF、observability score
  和 6x6 information matrix。
- typed reject reason 覆盖 missing normals、low correspondence、low observability
  和 geometry mismatch。

GO-2B 非目标：

- 不做 runtime 自动落盘；当前 CSV writer 是调用方传入 `std::ostream` 的无副作用序列化函数。
- 不做多帧 promotion，不进入 pose graph backend。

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

当前 transaction-accounting 硬停止点已闭合；不要再把该切片作为下一轮入口。
后续只能进入交付封箱或聚焦风险验证。


完成审计已重新打开。此前的 phase 标签和验证日志只是实施历史，不是原始
架构目标完成的最终证据。必须把
`docs/planning/2026-07-17-tracking-v3-refocus-and-completion-audit.md`
与生产 composition root 和实际 owner 对齐后，才能重新判断完成度。

停止 helper 拆分、措辞清理和重复验证循环，除非该改动直接推进以下目标：
唯一 runtime/session owner、`SlamInterface` RAII owner、共享 config/factory、
immutable frame ownership、单一 `AcceptedFrameStore` 与 projection barrier、
workflow replacement、adapter arbitration boundary、typed CUDA resident backend
contract。

Phase 1-6 的当前源码证据、验证和用户验收结果见下方
`2026-07-13 Architecture Replacement Campaign` 表格，以及归档：
`docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`。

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
| 1. Real session, shared config, immutable frame ownership | source_evidenced | `SlamInterface` RAII-owns `TrackingV3Runtime` via `std::unique_ptr`; no global `SlamInterface*` registry was found; V3 lifecycle is delegated to runtime/facade state; `SlamInterface` and `SlamSample` both use `TrackingV3ConfigLoader` and `TrackingV3SessionFactory`; production host input uses owner-backed `SurfaceFrame` / `FrameHandle`, and retained-frame capture no longer deep-copies transient frames. |
| 2. AcceptedFrameStore and projection cursors | source_evidenced | `AcceptedFrameCommitCoordinator::commitOwned` is the accepted transaction boundary; tracking-map and motion-history critical projections gate publication; recovery/output projections consume `AcceptedFrameStore` records by commit ordinal; degraded records remain unpublished until replay. |
| 3. Mode/planner/executor/selector pipeline | source_evidenced | `TrackingModeStateMachine`, `AttemptPlanner`, `AttemptExecutor`, `CandidateSelector`, `TrackingAttemptOrchestrationWorkflow`, transaction, scheduler, publication, and rejected-frame workflows own production policy; `BasicTrackingPipeline::process()` remains sequencing glue for preprocess/quality/prior/ReLOC/transaction ordering. |
| 4. Algorithm aggregators and ReLOC workflow | source_evidenced | `FineAligner::alignCandidates()` / `PriorPoseFineAligner::alignCandidates()` no longer publish selected winners; `SequentialSurfacePoseProvider` returns fallback candidate facts; `LegacyFeatureReLOCAdapter` returns candidate facts while `ReLOCRecoveryWorkflow` owns accepted recovery outcome. |
| 5. Typed map projections and CUDA-resident backend | source_evidenced | `TrackingResidentMapBackend` is the resident CUDA update/reference/output contract; runtime and SlamSample composition roots inject `CudaResidentTrackingMapBackend`, with `CudaTsdfSurfaceState` reachable only inside backend internals, config/options, composition ownership, or stats logging. |
| 6. Observability and test closure | source_evidenced | Current source audit and documentation cleanup are recorded; `SlamSample`, `TrackingV3ContractTest`, and `SlamInterfacePublicApiContract` build/run gates passed on this worktree. |

### 2026-07-18 Phase 6 Source Audit Snapshot

This section replaces older completion prose. It is a current source-audit
snapshot, not a historical phase label.

- Phase 1 evidence: `SlamInterface` owns V3 through `_trackingV3Runtime` RAII;
  V3 lifecycle calls delegate into `TrackingV3Runtime`; `_isRunning` and
  `_resumePendingAfterLoad` remain legacy-chain state and are reset on V3 init.
  `SlamInterface` and `SlamSample` both load JSON through
  `TrackingV3ConfigLoader` and install sessions through
  `TrackingV3SessionFactory`. Production runtime/SlamSample frames are
  owner-backed; `retainSurfaceFrame()` now refuses transient frames instead of
  deep-copying fallback storage.
- Phase 2 evidence: `AcceptedFrameCommitCoordinator::commitOwned()` owns the
  accepted transaction; critical tracking-map and motion-history projections
  gate publication; recovery/output projections consume `AcceptedFrameStore`
  by commit ordinal; degraded records are replayed explicitly before external
  publication.
- Phase 3 evidence: `BasicTrackingPipeline::process()` still sequences
  preprocess, quality, motion-prior, ReLOC, transaction, scheduler and
  publication ordering, but candidate/recovery-mode policy, transaction
  accounting, scheduler events, publication records, and rejected-frame state
  transitions live in explicit workflow objects.
- Phase 4 evidence: align/motion/ReLOC adapters publish candidate facts rather
  than final workflow winners; `AttemptExecutor + CandidateSelector` and
  `ReLOCRecoveryWorkflow` own selected alignment and accepted recovery outcomes.
- Phase 5 evidence: resident CUDA update/reference/output reaches
  `CudaTsdfSurfaceState` only through `CudaResidentTrackingMapBackend`;
  service/map/runtime/SlamSample consume the typed `TrackingResidentMapBackend`
  contract.
- Phase 6 evidence: observability wording was normalized against the current
  source. The SlamInterface V3 init log reports `selection=JsonTrackingV3`
  instead of the old enable-era `enabledByJson=true`, and the three required
  gates passed: `SlamSample`, `TrackingV3ContractTest`, and
  `SlamInterfacePublicApiContract`.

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

## 2026-07-22 P0 Bounded Closure Plan

Rule of execution:
- Open exactly one owner boundary at a time.
- Before code changes, write target / non-target / exit boundary in
  `docs/planning/progress.md`.
- Exit boundary has at most three grep/build/test-verifiable checks.
- Once the exit boundary passes, close the slice. New findings go to backlog;
  they do not expand the current slice.
- Do not reopen P0-3 unless committed accepted/recovery truth regresses.

### P0-4A: Attempt executor arbitration boundary

Status: complete.

Target: `AttemptExecutor` runs adapter work and returns candidates/evidence;
winner arbitration is owned outside executor by selector/orchestration.

Non-target: no prior/fine/validator/ReLOC internals rewrite, no threshold
tuning, no CUDA changes, no real-data matrix.

Exit:
1. `AttemptExecutor` no longer directly owns or calls winner selection.
2. Contract proves selector/orchestration is the sole winner owner for attempts.
3. `TrackingV3ContractTest`, Release `SlamSample` build, and `git diff --check`
   pass.

### P0-4B: ReLOC adapter final-accept boundary

Status: complete.

Target: freeze ReLOC internals; adapter publishes feature pose/status facts,
while workflow/selector owns final accept/reject.

Non-target: no ReLOC algorithm split, no mesh/coarse/fine internal rewrite, no
parameter tuning.

Exit:
1. ReLOC adapter does not publish accepted store/scheduler/publication side
   effects.
2. Workflow consumes adapter facts and owns final accept/reject handoff.
3. Focused contract/build/check pass. If adapter already has no final side
   effects, close with evidence only.

### P0-5C: Typed CUDA resource owner decision

Status: complete.

Target: decide whether concrete `CudaTsdfSurfaceState` ownership is a current
production semantic split or only future CUDA architecture debt.

Non-target: no CUDA output fusion implementation, no broad buffer/stream
framework.

Exit:
1. If current semantic split exists, make the smallest owner patch.
2. If not, record P1/backlog stop-line and close P0-5C.
3. Focused grep/build/check evidence recorded.

### P0-5D: Active map-manager duplication boundary

Status: complete.

Target: clarify or remove only active-path duplication between
`TrackingFusionSurfaceMap` and `TrackingReferenceSurfaceMapService`.

Non-target: no TSDF algorithm rewrite, no output fusion change, no CUDA resident
reference change.

Exit:
1. Active update/reference/output owner is unique, or documented as intentionally
   split by projection role.
2. Legacy/support-only duplication is stop-lined instead of deleted blindly.
3. Focused contract/build/check pass.

## 2026-07-23 P1 Bounded Execution Plan

Status: complete.

Plan document:
`docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`.

Purpose: give the next conversation a bounded P1 queue and stop the previous
pattern of reopening P0 or adding endless "closeout" slices.

Rules:
- P0 bounded closure is complete; do not reopen P0 unless committed
  accepted/recovery truth regresses.
- Old P1 `sourceIndex=460` accepted false-positive is closed; architecture P1
  starts from the new bounded plan.
- P1-0 dirty scope baseline and P1-1 public API/output owner are complete.
- Open one owner boundary at a time; evidence-close if current code already
  satisfies the boundary.
- Before code changes, update `docs/planning/progress.md` with target,
  non-target, touched files, and at most three exit criteria.
- New findings go to backlog, not into the current slice.

Completed P1 results:

- P1-1A through P1-1D: public lifecycle/output/mesh-cache semantics are
  documented and their focused public contracts are closed.
- P1-3A/P1-3B: metrics/schema boundary evidence-closed.
- P1-4A: aggregate contract groups are independently filterable. P1-4B is
  closed: `TRACKING_V3_SHARED_SOURCES` and
  `TRACKING_V3_LEGACY_DEPENDENCY_SOURCES` remove duplicated CMake source
  ownership across the main library, aggregate contracts, contract runner, and
  SlamSample without adding an unnecessary library target.
- P1-2A classified `failure.value` users. P1-2B has now closed the selected
  backlog owners through targeted cleanup or evidence-close, including
  `TrackingFusionSurfaceMap`, `PriorPoseFineAligner`,
  `LegacyOctreeTsdfBackend`, `SequentialSurfacePoseProvider`, source/history
  adapters, reference services, resident CUDA backend wrappers, and
  `CudaTsdfSurfaceState`. The current production direct writer count is 120.

Current active owner: none. P1-2 smoke-readiness check on fixed smoke40 segment
passed; P1-2 selected backlog owner closure is complete.

P1 closure: complete. P1-0 through P1-4 are closed, current active owner is
none, and P1 should not be reopened for count reduction or stale phase labels.
P2 is opened only at entry-audit level: do not repeat CUDA active/fallback or
speed proof; choose a single typed backend/projection/workflow-policy owner
before any code change.

Latest closed P2-1 owner: output projection capability boundary. Current source
and contract evidence show CUDA resident backend is a tracking-reference
capability only: final mesh output is owned by `OutputFusionProjection` bound to
`legacyOctreeMap_`, `TrackingV3OutputFusionProjectionCapability` reports
`LegacyOctreeTsdf` with `residentOutputFusionProjection=false`, and CUDA resident
`projectOutputSurface()` remains `NotImplemented`. No C++ change was made; next
P2 work must choose exactly one typed backend/projection/workflow-policy owner.

Latest closed P2-2 owner: compute context / residency identity boundary. Current
runtime and SlamSample composition roots both derive frame-processing context
from `TrackingV3ComponentGraph::sessionComputeContext()`, so GPU sessions are
`DevicePreferred` / `Cuda` / no frame-level CPU fallback while CPU sessions keep
the default host context. The older assessment bullet claiming runtime/SlamSample
still force HostOnly/Cpu/fallback-allowed is stale; no C++ change was needed.

Latest closed P2-3 owner: CUDA resident state ownership boundary. Production
`CudaTsdfSurfaceState` ownership now lives behind `CudaResidentTrackingMapBackend`;
`TrackingV3ComponentGraph` exposes the state through the backend for existing
runtime/SlamSample logging, while focused tests can still inject an external state
seam. CUDA output fusion, kernel/state internals, ReLOC, thresholds, dataset gates,
and workflow-policy were not changed.

Latest closed P2-4 owner: typed device/resource residual boundary. P2-1/P2-2/P2-3
closed the current CUDA resident backend/capability scope. Remaining typed device
RAII context/stream/buffer/view work and `TrackingFusionSurfaceMap` raw resident
backend route / two-map-manager cleanup are not current P2 required items; they
must move to P3/backlog under a new single-owner boundary. P2 is closed and the
current active owner is none.

Latest closed P1-4B owner: CMake source ownership split. The duplicated
`SOURCE_FILES` / `TRACKING_V3_CONTRACT_SOURCES` cpp ownership was replaced by
shared source variables for TrackingV3 production cpp and contract legacy
dependencies. Literal duplicate cpp ownership between the main source list and
contract source list is now 0; `TrackingV3ContractTest`, contract runner,
Release `SlamSample`, configure, and `git diff --check` passed.

Previously closed P1-2B owner: `TrackingV3Runtime::getFusionData()` generic
failed-mesh diagnostic. The failed output path now logs typed
code/module/reason without reading `SurfaceMapMeshResult::value`; successful
empty mesh logging, loaded mesh-cache fallback, and return policy are
unchanged. Production direct writer count remains 160 because this owner closed
a runtime reader, not a producer writer.

Previously closed P1-2B owner: `TrackingFusionSurfaceMap` partial-update facts
semantic audit. The five retained writes at `389`, `498`, `1434`, `1509`, and
`1536` carry reference/fallback partial-update workflow facts; no C++ change
was made and production direct writer count remains 160.

Previously closed P1-2B owner: `PriorPoseFineAligner` failure-value semantics
audit. Its failed `IcpRefinement`, `AlignmentResult`, and candidate-vector
payloads are candidate/degraded diagnostic facts consumed by
`alignCandidates()`, `AttemptExecutor`, candidate selection, summaries, and
pose-align contracts. No C++ change was made and production direct writer count
remains 160. The next step must select exactly one new P1-2 backlog owner before
code changes.

Previously closed P1-2B owner: `LegacyOctreeTsdfBackend` failure-value semantics
audit. Its 23 failed update/reference/mesh payloads carry legacy backend,
frame, integration, TSDF raycast quality, deferred-fusion, or output mesh
diagnostic facts. The high-gate raycast failure is an active reader dependency
through `TrackingFusionSurfaceMap::recordTsdfRaycastReferenceQuality()`, and
the legacy TSDF contract already asserts failed integrate backend/frame facts.
No C++ change was made and production direct writer count remains 160. The next
step must select exactly one new P1-2 backlog owner before code changes.

Previously closed P1-2B owner: `SequentialSurfacePoseProvider` failure-value
semantics audit. Six empty vector failure payload writes were removed from the
`estimateCandidates()` / `poseVectorFailure()` path because they carried no
candidate facts and downstream motion-prior conversion ignores failed vector
values. The remaining 15 direct writes carry LK/ordered rigid estimate facts or
failed pose frame identity. Production direct writer count is now 154. The next
step must select exactly one new P1-2 backlog owner before code changes.

Latest closed P1-2B owner: `SequentialMotionPriorEstimator` empty candidate
failure payload cleanup. Two empty failed `MotionPriorCandidateSet` payload
writes were removed; missing-frame and pose-provider failure branches now return
typed errors without manufacturing empty candidate sets. Production direct
writer count is now 152. The next step must select exactly one new P1-2 backlog
owner before code changes.

Latest closed P1-2B owner: `TrackingV3ContractRunner` failure-value semantics
audit. Its two `ContractRejectingPipeline` failed `TrackingPipelineResult`
payloads are contract-runner in-band pipeline summary facts consumed by
`SourceDrivenTrackingRuntime` and runtime-runner contracts to distinguish
payload-backed frame rejection from payload-free runtime failure. No C++ change
was made and production direct writer count remains 152. The next step must
select exactly one new P1-2 backlog owner before code changes.

Latest closed P1-2B owner: `HistoryStateCommitStage` failure-value semantics
audit. Its two failed `StateCommitResult` payloads carry rejected commit,
history-event, frame-record, and log facts consumed by accepted-frame
transaction/projection diagnostics. No C++ change was made and production
direct writer count remains 152. The next step must select exactly one new
P1-2 backlog owner before code changes.

Latest closed P1-2B owner: `BasicTrackingPipeline` failure-value semantics
audit. Its two failed `TrackingPipelineResult` payloads carry in-band
pending-critical-projection replay or final rejected/degraded frame facts that
`SourceDrivenTrackingRuntime` consumes for runtime summary and publication
diagnostics. The prior null-input guard remains payload-free. No C++ change
was made and production direct writer count remains 152. The next step must
select exactly one new P1-2 backlog owner before code changes.

Latest closed P1-2B owner: `LegacyParticlePoseAdapter` empty failed pose
payload cleanup. Six failed `SurfacePoseResult` payload writes were removed
because they only carried the initialized frame/source shell and downstream
fallback/candidate conversion uses the typed error, not the failed value.
Fallback order, summary counters, success pose/residual fields, thresholds, and
legacy particle algorithm behavior are unchanged. Production direct writer
count is now 146. The next step must select exactly one new P1-2 backlog owner
before code changes.


Latest closed P1-2B owner: `LegacyIcpReferenceAligner` failure-value reader
dependency audit. Its five failed `LegacyIcpReferenceAlignmentResult` payloads
are actively read by `PriorPoseFineAligner::refinePoseWithLegacyIcpReference()`
when constructing failed `IcpRefinement` diagnostics; the post-ICP quality
failure carries real residual/correspondence/valid-count/retVal/timing facts.
No C++ change was made and production direct writer count remains 146. Any
future cleanup of the pre-ICP shell payloads must open the caller wrapper as
its own owner boundary.


Latest closed P1-2B owner: `CudaDeviceFrameCache` empty failed payload
cleanup. Five failed `DeviceFrameCacheResult` payload writes were removed
because production does not read failed cache values and the result type
already defaults to `DeviceUnavailable` without a frame business payload. The
backend resource contract now locks the no-CUDA CudaDeviceFrameCache failure
as typed-error-only. Production direct writer count is now 141.

Latest closed P1-2B owner: `LkMotionPriorEstimator` empty missing-frame
payload cleanup. One empty failed `MotionPriorCandidateSet` payload write was
removed from the missing-frame guard; PoseAlign contract now locks that failure
as typed-error-only with an empty value. LK diagnostic success behavior,
fallback order, and accepted-frame notification are unchanged. Production
direct writer count is now 140.

Latest closed P1-2B owner: `InMemoryFrameHistory` empty lastFrame payload
cleanup. One failed `OptionalTrackingFrameRecord` payload write was removed
from the empty-history guard; HistoryCommit contract now locks empty history as
typed-error-only with no record value. FrameHistory interface, non-empty
success path, and commit stage behavior are unchanged. Production direct
writer count is now 139.

Latest closed P1-2B owner: `PassThroughPreprocessStage` empty missing-frame
payload cleanup. One failed `PreprocessResult` payload write was removed from
the missing-frame guard; RejectingComponent contract now locks that failure as
typed-error-only/default-value. Non-null frame success quality-request behavior
and rejecting test-helper payloads are unchanged. Production direct writer
count is now 138.

Latest closed P1-2B owner: `SurfacePoseProvider` default estimateCandidates
empty payload cleanup. One failed `std::vector<SurfacePoseResult>` payload
write was removed from the default wrapper because failed candidates are
typed-error-only and the default value is already empty. Success wrapping of
`estimate()` and `SequentialSurfacePoseProvider` production logic are
unchanged. Production direct writer count is now 137.

Latest closed P1-2B owner: `SurfaceFrameIslandFilter` invalid-input empty
payload cleanup. One failed `SurfaceFrameIslandFilterResult` payload write was
removed from the invalid-input helper because runtime callers only consume the
typed error and the contract now locks failed output as default-value. Successful
island filtering counters, validity-mask mutation, and config options are
unchanged. Production direct writer count is now 136.

Latest closed P1-2B owner: `CudaBackend` unavailable empty payload cleanup.
One failed `BackendPrepareResult` payload write was removed from the
device-unavailable branch because CPU fallback only consumes the typed status
and fallback success synthesizes its own backend log. Successful CUDA prepare,
CPU fallback synthesis, ComputeBackend interface, and CUDA output fusion are
unchanged. Production direct writer count is now 135.

Latest closed P1-2B owner: `HighestConfidencePoseInitializer` failure-value
reader dependency audit. Its failed `PoseInitializerResult` payload is retained
because `AttemptExecutor::executeWithInitializer()` reads initializer value fields
to build the downstream alignment request even when the initializer stage fails.
No C++ change was made and production direct writer count remains 135.

Latest closed P1-2B owner: `SurfacePoseValidator` rejected-decision payload
audit. Its failed `TrackingDecision` payload is retained because rejected
recoverable decisions carry domain reason/type/pose facts consumed by attempt
selection, publication, and ReLOC recovery trigger paths. No C++ change was
made and production direct writer count remains 135.

Latest closed P1-2B owner: `StaticFrameQualityEvaluator` failure-value
semantics audit. Its five failed `FrameQuality` payloads are retained because
pipeline, validator, publication, and metrics paths consume quality reason/count
facts even when the quality stage fails. No C++ change was made and production
direct writer count remains 135.

Latest closed P1-2B owner: `FineAligner` default alignCandidates failed-vector
audit. Its failed `std::vector<AlignmentResult>` payload is retained because the
default wrapper turns a failed single alignment into an explicit candidate
carrier that AttemptExecutor/candidate selection can inspect. No C++ change was
made and production direct writer count remains 135.

Latest closed P1-2B owner: `CpuSurfaceMapTrackingReferenceMapService` failed
reference payload cleanup. One failed `ReferenceResult` payload write was
removed from the non-InvalidInput map-reference rewrap because upper workflows
only consume the typed reference failure; successful forwarding and InvalidInput
bootstrap fallback are unchanged. Production direct writer count is now 134.

Latest closed P1-2B owner: `LegacyRaycastParticleCoarseAligner` failure-value
semantics audit. Its failed `CoarseAlignmentResult` payload is retained because
coarse attempt/publication/initializer paths consume coarse source/reference and
attempt fields as diagnostic handoff facts. No C++ change was made and
production direct writer count remains 134.

Latest closed P1-2B owner: `ScannerSurfaceFrameSource` failure-value reader
dependency audit. Its failed `SurfaceFrameSourceOutput` payload is retained
because `SourceDrivenTrackingRuntime` reads failed source frameId into the run
summary before returning the typed source failure. No C++ change was made and
production direct writer count remains 134.

Latest closed P1-2B owner: `SyntheticSurfaceFrameSource` failure-value reader
dependency audit. Its failed `SurfaceFrameSourceOutput` payload is retained
for the same source-runtime frameId summary dependency as the scanner source.
No C++ change was made and production direct writer count remains 134.

Latest closed P1-2B owner: `LegacyFeatureReLOCAdapter` failure-value semantics
audit. Its failed `ReLOCResult` payload is retained because adapter contracts
and recovery diagnostics consume frame/log/stage/candidate facts. ReLOC
internals were not changed and production direct writer count remains 134.

Latest closed P1-2B owner: `PointCloudSurfaceMap` empty-reference payload
audit. Its failed `SurfaceMapReferenceResult` payload is retained because the
empty point-map reference still carries backend/source/quality/surface-map facts
used by reference fallback and diagnostics. No C++ change was made and
production direct writer count remains 134.

Latest closed P1-2B owner: `SurfaceMapReferenceProvider` missing-service
payload audit. Its defensive failed `ReferenceResult.frameId` payload is
retained because public constructors always bind a service and there is no safe
public null-service contract path for deleting the guard payload in this slice.
No C++ change was made and production direct writer count remains 134.

Latest closed P1-2B owner: `TrackingReferenceSurfaceMapService` failure-value
semantics audit. Its three failed `ReferenceResult` payload writes are retained
because active reference arbitration/fallback diagnostics consume failed
frame/source/quality/provenance facts through `finishWithDiagnostic()`.
No C++ change was made and production direct writer count remains 134.

Latest closed P1-2B owner: `CudaResidentTrackingMapBackend` failure-value
semantics audit. Its four direct writes across resident update, reference, and
output-projection failures are retained because they carry CUDA resident backend
kind/frame/status/source/projection facts. No C++ change was made,
`CudaTsdfSurfaceState` was not touched, and production direct writer count
remains 134.

Latest closed P1-2B owner: `CudaTsdfSurfaceState` guided-reference failed
value cleanup. Fourteen failed `CudaTsdfGuidedRaycastReferenceResult` payload
writes were removed because the only production caller propagates
code/module/reason and default value fields already preserve failure 判定
semantics. TrackingV3ResidentMapContract now locks disabled CUDA state failures
as typed-error-only/default-value. Production direct writer count is now 120.

P1-2 closure: selected backlog owners are either cleaned or evidence-closed.
Do not continue splitting `failure.value` solely for count reduction; open a
new P1-3/P1 follow-up owner boundary before further architecture work.

Latest smoke result: fixed `bareEquip02_lower 201_500` V3/legacy smoke passed
on 2026-07-23. V3 generated `TrackingV3OctreeTsdfFusionMesh.ply` with
72,834 vertices / 139,647 faces / PCA bbox 66.730 x 29.841 x 28.415 mm.
Legacy generated `FinalFusionFront.ply` with 70,903 vertices / 136,473 faces /
PCA bbox 65.017 x 29.916 x 25.761 mm. This is smoke evidence only, not a full
matrix or visual acceptance.

## 2026-08-09 Tracking V3 ReLOC Recovery: Adapter Pose-Chain Diagnostics

Status: in_progress.

Current evidence: Tracking V3 remains the default product path. The original
product baseline `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-100311.log`
second session is `207` accepted / `92` rejected over frames `0..298`, with
last accepted frame `207`; its only attempt at line `2001` failed at FrameMesh
with `frameV=0`. After the continuous-retry fix, full local-frame log
`260805-112506.log` reached fine ICP `131` times without recovery, so the next
owner is adapter pose/reference/coarse-to-fine consistency, not another trigger
gate or threshold change. Detailed evidence is maintained in
`docs/planning/2026-08-09-tracking-v3-reloc-recovery-current-status.md`.

Target:

- `LegacyFeatureReLOCAdapter` diagnostics that make the feature world pose,
  raycast reference pose, particle coarse pose, fine initial/result relative
  poses, final world pose, and composition invariants observable.
- Fine ICP diagnostics that distinguish observable correspondence/overlap/
  residual facts from opaque legacy-core `RetVal_MULTIPLY_REGIONS` exits.
- Contract coverage for pose composition and no mutation from a rejected
  ReLOC candidate.

Non-target:

- No legacy product default, no ReLOC-internal Hough/RANSAC rewrite, no
  candidate-count or threshold tuning, no validator/GO/fine-ICP relaxation,
  and no recovery acceptance-policy change in this slice.

Touched files:

- `docs/planning/2026-08-09-tracking-v3-reloc-recovery-current-status.md`
- `docs/planning/task_plan.md`
- `docs/planning/findings.md`
- `docs/planning/progress.md`
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.*`
- `src/TrackingV3/Recovery/ReLOCTypes.h`
- `src/TrackingV3/Align/LegacyIcpReferenceAligner.*`
- `src/Tracking/IcpBaseOnCam.*` only for behavior-neutral diagnostic snapshots
- `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp`
- `SlamSample/SlamSample.cpp` for offline pose-chain CSV export
- `src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.*` only if the
  actual particle support can be exported without behavioral change
- `tests/TrackingV3RelocPipelineContract.cpp`

Exit criteria:

1. A focused contract proves the adapter pose-chain composition and preserves
   rejection isolation.
2. Release `TrackingV3ContractTest` build/exe and Release `SlamSample` build
   pass, followed by `git diff --check`.
3. The source DLL is hash-synchronized to
   `D:\code\_worktrees\dssi-adapt-res1f\build\Release` and a user-driven
   frame `0..298` local-frame replay records the new diagnostics, accepted /
   rejected counts, ReLOC counts, mesh integration, and exported PLY hash.

### 2026-08-09 Active Substep: Fine-Core First-Correspondence Coverage

Status: complete.

Evidence: the completed ordinary `finish` replay is useful for runtime log
facts (`299` processed, `82` accepted, `204` ReLOC attempts) but cannot emit
the smoke-only CSV. Its `fineFirstCorr=-1` on all attempts is an instrumentation
coverage gap, because `IcpBaseOnCam::realTime_icp_teeth()` does not assign the
existing snapshot after its first correspondence search.

Plan:

1. Add the read-only assignment at iteration zero in that loop.
2. Build/contracts, then run `Upper` `0..298` with explicit `v3-smoke` mode.
3. Use the resulting CSV only to distinguish zero initial correspondence,
   core convergence failure, and post-check rejection before deciding whether
   any adapter behavior warrants change.

Non-goals: no policy or threshold adjustment, no ReLOC-internal rewrite, and
no legacy product fallback.

### 2026-08-09 Active Substep: Feature-Seeded Fine Diagnostic

Status: complete - negative result, no promotion.

The completed pose-chain CSV has positive first correspondence on `147` of
`156` fine-core rejections. Run the unchanged fine ICP from the feature world
pose against the same raycast reference as a diagnostic-only hypothesis. Its
result must not affect candidate selection, accepted history, or fusion.

Completed implementation and evidence:

- The probe is now isolated in `LegacyFeatureReLOCAdapter` through a second,
  same-option `LegacyIcpReferenceAligner`; it has no `ReLOCCandidate` entry
  and cannot affect selected recovery pose or map mutation.
- The isolated `v3-smoke` replay processed source `0..298`, wrote `204` ReLOC
  rows, and recorded `203` direct feature-pose fine calls. None passed existing
  checks: `200` core rejects and `3` post-check rejects. Internal frameId
  `>=208` has `84/84` direct attempts, `0` passes.
- Feature-to-raycast initial relative translation is at most `1.71e-5mm`;
  this rejects a pose-composition explanation for this replay. This is still
  offline diagnostic evidence, not the product result.
- Build and contract gates passed after the isolated implementation:
  `TrackingV3ContractTest` build/exe and `SlamSample` Release build.

### 2026-08-09 Next Owner: Raw Feature Candidate Provenance

Status: deferred after product recovery evidence.

Evidence now shows that `candidateLimit=1` is not an adapter cap:
`ReLOCRecoveryWorkflow.cpp` writes it, but `LegacyFeatureReLOCAdapter` ignores
it and consumes `ReLOC::Align()`'s transforms vector. The isolated replay has
raw transform count exactly `1` on all `204` attempts. Do not change the limit
or promote feature-pose fine.

Plan:

1. Inspect and expose minimal ReLOC raw-candidate provenance: descriptor
   support, Hough/verification rank, and all available transform count.
2. Re-run the same V3 smoke segment and classify whether raw candidate quality,
   raw candidate recall, raycast reference quality, or fine ICP basin remains
   the first failed layer.
3. Only if multiple raw candidates are actually available and a non-top-1
   candidate passes unchanged fine checks, add a conservative configuration
   bounded top-k adapter evaluation. It must keep the existing workflow
   selector and validator unchanged.
4. Synchronize the verified V3 DLL to
   `D:\code\_worktrees\dssi-adapt-res1f\build\Release` and obtain the
   user-driven product `0..298` log before treating offline observations as
   product repair evidence.

Deployment status: complete. Source and downstream runtime `Slam.dll` SHA256
both equal `D7ACB8F87FBB2F0E7536DCE493D6B66E294906E934A3BF360B0749EBA44A67D6`;
the previous target DLL is preserved as
`Slam.dll.before-reloc-feature-pose-fine-20260809-1612`. Product replay remains
pending user-driven scan and log collection.

The pending statement above is superseded by the completed flag-driven product
run `260809-163213.log`. That run processed `0..298`, accepted `173`, rejected
`126`, and recovered through the ReLOC workflow at frame `249` with unchanged
fine checks (`residual=0.011049`, `overlap=0.338`, `corr=27413`). It then
accepted `249..273` consecutively and exported a mesh with
`integratedFrames=172`.

### 2026-08-09 Active Substep: Workflow ReLOC Result Observability

Status: in_progress.

Evidence:

- Product log `260809-163213.log:559` reports adapter candidate facts with
  `accepted=false` even though the candidate is selectable and valid.
- `ReLOCRecoveryWorkflow.cpp:107-128` normalizes that candidate and
  `280-290` accepts it; interface line `561` confirms frame `249`
  `accepted=true prior=6`, where `prior=6` is `MotionPriorSource::Reloc`.
- Correct final count is workflow ReLOC `117/1`, not adapter-summary `117/0`.

Plan:

1. Emit one compact workflow-level summary per actual attempt after candidate
   normalization, with final accepted and selected quality facts.
2. Add focused contract coverage where practical, then run Release
   `TrackingV3ContractTest` build/exe and `SlamSample` build.
3. Hash-sync `Slam.dll` and rerun the same flag-driven downstream product
   `0..298` pass to assess recovery repeatability without UI control.
4. Resume raw feature candidate provenance only if the repeat run shows that
   candidate recall is unstable; do not tune candidate count or quality gates.

Non-goals: no legacy product output, no ReLOC/fine/validator threshold change,
no direct feature-pose promotion, and no acceptance-policy change.

### 2026-08-09 Active Substep: Raw ReLOC Candidate Provenance

Status: in_progress. Supersedes the workflow-observability substep after its
repeatability gate failed.

Repeat-run evidence:

- `260809-170722.log:25/50/837-851` proves a second flag-driven Tracking V3
  product pass completed source `0..298`, Pause, mesh export, and Stop.
- It ended at `accepted=149/rejected=150`, last accepted `148`, post-206
  accepted `0`, `integratedFrames=148`, and workflow ReLOC `140/0`.
- The workflow summary added in the preceding substep worked: line `271` is
  the first failed attempt and line `835` the last. The observability owner is
  therefore complete, but recovery is not repeatable.
- The successful and failed runs diverge before ReLOC at frame `148`: first
  run line `265` rejected it, repeat-run line `265` accepted it. At frame 249,
  feature/particle deltas and fine-core outcome also differ. Current evidence
  points to raw candidate provenance/recall, not a quality-gate threshold.

Plan:

1. Add read-only diagnostics in `ReLOC::PrepareRegistration/Align` for
   per-view feature and descriptor counts, raw match count, Hough maxima and
   support, RANSAC consensus count/ratio, and raw transform validity/value.
2. Carry the diagnostics through `LegacyFeatureReLOCAdapter`, the compact V3
   attempt log, and the existing offline ReLOC CSV without changing candidate
   generation or acceptance.
3. Run Release contract/executable and SlamSample build, hash-sync the product
   DLL, then use the one-shot flag to rerun product source `0..298` without UI
   control.
4. Only after raw evidence identifies the first divergent stage may the next
   behavior change address deterministic feature ordering or bounded top-k.

Non-goals: no legacy product output; no detector/Hough/RANSAC parameter,
particle, fine ICP, validator, trigger, `candidateLimit`, or map mutation
change in this diagnostic slice.

### 2026-08-10 Active Substep: Deterministic Flat-Point Extraction

Status: in_progress. Raw provenance has identified the first divergent layer.

Evidence:

- Raw-diagnostic product run `260810-152056.log` ended `182/117`, ReLOC `108/2`
  at frames `217/256`, post-206 accepted `33`, integrated frames `180`.
- Identical run `260810-152549.log` ended `150/149`, ReLOC `138/1` at frame
  `230`, post-206 accepted `1`, integrated frames `149`.
- Before either run's first recovery, `64` common attempts can be compared.
  Frame feature order differs `64/64`, feature set `62/64`, raw matches
  `64/64`, Hough support `63/64`, RANSAC consensus `60/64`, and raw transform
  `64/64`.
- `ReLOC_LRF.cpp:1275-1323` forwards unordered-map iteration and concurrent
  completion order into the hierarchical detector without canonicalization.

Plan:

1. Sort point ids within each voxel, sort voxels by key, and sort concurrent
   best-point output before it becomes the next detector input.
2. Keep every detector/Hough/RANSAC parameter and all V3 acceptance gates
   unchanged.
3. Rebuild contracts/SlamSample, run two identical offline V3 smoke passes,
   and require per-frame feature count/set/order hashes to match.
4. Hash-sync the product DLL and run repeated flag-driven product `0..298`
   passes. Recovery may move relative to historical nondeterministic runs, but
   repeated runs must converge before the ReLOC fix is accepted.

Non-goals: no sequential legacy product fallback, no threshold tuning, no
top-k, and no validator/fine ICP relaxation.

### 2026-08-11 Active Substep: Stable ReLOC Inputs, Fine-Stage Failure

Status: complete. Superseded by the one-frame TSDF current-frame mesh repair
below.

Evidence:

- src/ReLoc/ReLOC_LRF.cpp now canonicalizes flat-point extraction with sorted
  voxel point ids, sorted voxel keys, thread-local KdTree queries, sorted
  neighbor ids, and sorted best-point output. This keeps detector parameters
  and all gates unchanged.
- src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp now canonicalizes the
  map/current mesh vertex and face order before VTK conversion, so marching
  cubes/map traversal order no longer changes ReLOC feature indexes.
- Release TrackingV3ContractTest build/exe and SlamSample build passed.
- Short offline double-run reloc_canon_short_r1/r2 0..100 produced matching
  map/current feature counts, order/set hashes, raw matches, Hough support,
  RANSAC consensus, and RANSAC ratio on all 14 common ReLOC attempts
  (88..101). The only remaining difference was raw matrix float formatting
  at frame 94 in the last decimal places.
- Full offline run reloc_canon_full_20260811 0..298 completed with 204 ReLOC
  attempts (88..299), 0 accepted, 84 post-206 attempts and 0 post-206
  accepted. Raw stage reached transform on all attempts; map feature
  count/hash was stable (2576, 7092653595140927367) on all attempts.
- Failure distribution is now after raw candidate generation: workflow stages
  FineAlignment 188, CoarseAlignment 16; fine exits legacy core rejected 167,
  legacy quality-check rejected 21, not-run 16.

Plan:

1. Preserve the deterministic input repairs; they remove the repeatability
   blocker without threshold tuning.
2. Add the next diagnostic owner at the V3 adapter boundary: compare raw
   feature pose, feature-seeded fine, raycast reference, particle/coarse pose,
   and final fine rejection facts for the strongest frames (209, 287, and
   high-correlation pre-206 controls such as 177/135).
3. Use the legacy chain only as an internal diagnostic reference for how ReLOC
   pose is refined/accepted after continuous retry; do not expose legacy output
   as the product/default result.
4. Do not relax validator/fine ICP gates. Only consider bounded top-k raw
   export if evidence proves a correct alternate raw hypothesis exists and is
   currently discarded.

Non-goals: no old-chain product fallback, no ReLOC/fine/validator threshold
relaxation, no blind candidateLimit change, and no accepted-history/map
mutation without line-level evidence.

### 2026-08-11 Active Substep: Legacy one-frame TSDF ReLOC Frame Mesh

Status: implemented and offline-verified; product flag replay still pending.

Evidence:

- The previous full offline replay had stable raw transforms on all `204`
  ReLOC attempts but accepted `0`, so the remaining failure was after raw
  ReLOC candidate generation.
- Legacy ReLOC builds the current-frame mesh by fusing the current
  `PointImage` into a one-frame TSDF and extracting mesh. V3 had been sending
  a direct ordered-pixel triangle mesh. This was an adapter semantic mismatch,
  not a threshold problem.
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:33` now owns
  `LegacyReLOCFrameMeshBuilder`; `:684-720` chooses
  `legacyOneFrameTsdf` first and only falls back to direct mesh when allowed.
  `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h:23-25` keeps this
  enabled by default and records fallback state.
- Release `TrackingV3ContractTest` build/exe and Release `SlamSample` build
  passed before the full replay.
- Full V3 smoke `0..298` on
  `D:\Data\output2608051004_castModel_01\Upper` now has `193/299`
  unique accepted source frames, last accepted source `298`, and source
  `208..298` accepted `70` frames:
  `211-230;234;237-268;271-272;284-298`.
- ReLOC workflow is `78/7`; post-206 accepted ReLOC frames are
  `212;235;285`. The post-206 attempts all report
  `frameMeshBuildMode=1` and `frameMeshFallbackUsed=0`.
- Mesh export run wrote
  `dist/tracking-v3-smoke40/current_v3/FinalFusionFront.ply` with
  `65805` vertices, `125252` faces, PCA bbox
  `57.727 x 28.638 x 22.666mm`, and tracking-reference TSDF `frames=179`.

Current caveat:

- The offline PLY has one main component plus multiple smaller components
  (`520` total face components; main component `88.69%` of vertices).
  This is not enough to prove wrong stitching because this offline replay
  loses at source `146`, much earlier than the original live session around
  `208`, so intermediate connecting surfaces are missing. It is also not
  enough to declare product mesh acceptance.

Plan:

1. Preserve the one-frame TSDF frame mesh repair; it fixes the evidence-backed
   V3 adapter mismatch without changing ReLOC/fine/validator gates.
2. Update planning docs with the new baseline and artifact paths.
3. Next owner is recovery publish/fusion safety and product-path repeatability:
   record enough recovery-episode/fusion evidence to distinguish valid revisit
   islands from wrong detached stitch, then run the downstream flag replay from
   `D:\code\_worktrees\dssi-adapt-res1f\build\Release` after DLL sync.
4. Do not tune `candidateLimit`, detector/Hough/RANSAC, particle, fine ICP,
   validator, or GO weights on this evidence.

Non-goals: no legacy product fallback, no threshold relaxation, no direct
manual UI control, and no product conclusion from offline PLY alone.
## 2026-08-12 Tracking V3 ReLOC recovery publish/fusion repeatability

### Goal

Preserve the restored Tracking V3 ReLOC capability on
`D:\Data\output2608051004_castModel_01\Upper` while locating and removing
the first nondeterministic state split after a successful recovery. Legacy is
diagnostic reference only; Tracking V3 remains the product/default result.

### Evidence boundary

- The original product failure accepted no frame after source `207`.
- Three corrected downstream Tracking V3 runs all first recovered at frame
  `211`, but later recovery points and final fusion counts differ:
  `227/72 @ 211,234,282`, `224/75 @ 211,235,284`, and
  `227/72 @ 211,234,281`.
- Current-frame one-frame TSDF construction fixed the original
  `frameV=0/candidates=0` failure. The remaining issue is downstream of raw
  ReLOC availability.

### Rejected approaches

- Do not relax ReLOC trigger, fine ICP, validator, GO, or fusion gates.
- Do not tune `candidateLimit`; the evidence does not show top-k selection as
  the active blocker.
- Do not publish the raw feature pose directly; its diagnostic fine hypothesis
  passed unchanged quality checks zero times.
- Do not return to legacy ownership or expose legacy output as the product
  result.
- Do not treat repeated ReLOC attempts alone as the fix; continuous retry was
  necessary but previously remained non-repeatable.

### Single owner and execution phases

1. **Document current evidence and excluded directions** - complete.
2. **Add read-only recovery state fingerprints** - in progress.
   Record recovery episode state, accepted commit ordinal, tracking-map
   projection ordinal, motion-history projection ordinal, reference/map
   revisions or equivalent stable counters, and fusion integration attribution.
3. **Locate the first split** - pending.
   Compare identical replays around `232..235` and `279..284`; distinguish
   ReLOC-result divergence from publish/projection/fusion divergence.
4. **Repair the earliest proven owner** - pending.
   Change ordering/state ownership only after the fingerprint evidence
   identifies the first mismatching layer.
5. **Verify** - pending.
   Build and run `TrackingV3ContractTest` and `SlamSample`, then repeat the
   required replay. Product acceptance requires stable accepted sequence,
   ReLOC accepted frames, integrated-frame count, and no wrong-stitch evidence.

### Current non-targets

- No threshold or weight adjustment.
- No product configuration environment variable.
- No legacy default result.
- No commit or push.

## 2026-08-12 Tracking V3 ReLOC input determinism owner

### Current evidence conclusion

- The one-frame TSDF plus Marching Cubes current-frame mesh repair remains the
  product fix for the original `frameV=0/candidates=0` failure. Tracking V3 is
  still the default/product path; legacy is diagnostic reference only.
- Two identical offline Tracking V3 replays are accepted-history identical:
  `193/299` world poses, last accepted source `298`, post-206 accepted `70`,
  ReLOC accepted `90;118;123;140;212;235;285`, and tracking-reference map
  frames `179`.
- Accepted publication, AcceptedFrameStore sequence, recovery projection, and
  output-fusion consumption fingerprints match. They are not the earliest
  split in this replay pair.
- The earliest substantive divergence is rejected ReLOC frame `179`: the
  accepted context and raw ReLOC feature facts match, but particle/coarse and
  later fine-alignment facts differ. Raycast/reference PointImage geometry has
  not yet been fingerprinted, so particle ranking is not yet proven as the
  root cause.

### Single owner

Classify and repair the first nondeterministic input or selection inside the
Tracking V3 ReLOC adapter, without changing algorithm parameters or acceptance
gates.

### Execution phases

1. **Restore executable baseline** - complete.
   Rebuild and run Release `TrackingV3ContractTest` after the diagnostics-only
   CSV missing-row separator fix; then rebuild `SlamSample`.
2. **Fingerprint ReLOC refinement inputs** - complete.
   Record exact-bit ordered hashes and valid counts for the raycast reference
   positions/normals, native legacy reference `PointImage`, and particle
   moving-frame `PointImage`. Export the facts through existing V3 diagnostics.
3. **Run focused identical replays** - complete.
   Replay through at least frame `190` twice and compare frame `179` under the
   same accepted-sequence fingerprint.
4. **Repair only the proven layer** - in progress.
   If input hashes differ, canonicalize/fix the recovery raycast or PointImage
   construction. If input hashes match while particle output differs, replace
   unstable particle evaluation/rank selection with deterministic ordering and
   explicit tie-breaking while preserving the same particle set and gates.
5. **Full verification** - pending.
   Run two complete Tracking V3 replays over source `0..298`; require stable
   accepted sequence, ReLOC accepted frames, map/fusion counts, and mesh
   topology statistics before returning to downstream flag validation.

### Explicit exclusions

- No ReLOC, fine ICP, validator, GO, fusion, or particle threshold changes.
- No `candidateLimit` change or raw feature-pose publication.
- No unbounded retry policy change.
- No legacy product output, commit, push, or UI control.

### Focused replay decision

- Phase 3 is complete: two identical `0..190` replays first diverge at ReLOC
  frame `179`.
- Raw ReLOC facts and moving PointImage are identical; the native fixed raycast
  PointImage differs in position, normal, weight, and combined hashes.
- Phase 4 is now in progress. The proven owner is the serial legacy raycast
  output used by the V3 adapter, not particle ranking.
- The concrete defect is a shadowed hit-point variable in
  `FusionAttach::raycast_exactPoint_teeth_foreach()`: the first zero-crossing
  branch marked a hit but left the outer result point uninitialized.
- Verification order: Release contracts and `SlamSample`, repeat `0..190`
  twice, then run complete `0..298` validation only after fixed-input hashes
  and particle/fine facts are stable.
- Post-fix Release `TrackingV3ContractTest` build/executable and Release
  `SlamSample` build pass. Focused replays
  `reloc_raycast_temp_fix_r1_20260812` and
  `reloc_raycast_temp_fix_r2_20260812` both exited `0`, used config digest
  `33f5a23e1cdd6a90`, and exported `45` valid `245`-column ReLOC rows with one
  row for frame `179` in each run.
- The next gate is a field-level comparison of all common ReLOC rows. Full
  `0..298` replay remains blocked until frame `179` fixed PointImage,
  particle, fine, and selected-delta facts are identical.
- Frame `179` now satisfies that gate, but the complete focused pair does not:
  the first remaining split is frame `172`, where identical exported
  feature/match/Hough/RANSAC facts produce a few last-bit differences in the
  raw feature transform before raycast. Phase 4 therefore remains active with
  raw feature-transform estimation as the new single owner. Full replay stays
  blocked until the complete `0..190` ReLOC sequence is stable.
- The expanded Horn-input replay moved the first calculation-affecting split
  earlier to frame `161`: consensus indices and reference coordinates match,
  but current-frame target coordinates differ before Horn. The single owner is
  now the current-frame one-frame TSDF/Marching-Cubes mesh builder. Keep the
  existing mesh semantics and gates; repair only construction determinism.

### Canonical frame-mesh replay decision

- `reloc_mesh_canonical_r1_20260812` and
  `reloc_mesh_canonical_r2_20260812` both replayed source `0..190`, exited `0`,
  used config digest `33f5a23e1cdd6a90`, and exported `45` ReLOC rows with
  the same `254`-column schema.
- Stable triangle ordering removed the prior frame `161/172/190`
  raw-transform, fixed PointImage, particle, fine-alignment, selected-delta,
  and final pose-chain divergence. The canonicalization keeps triangle
  winding and geometry semantics unchanged.
- The remaining cross-run difference is `34` diagnostic cells: `30` combined
  match/score hashes on ten frames where match identity is unchanged and
  `useMatchScoreAsWeight=false`; consensus target-point hashes at frames
  `161/168`; and one raw-match-count difference at each of frames `188/191`.
- The frame-mesh boundary replay is now complete. PointImage input, TSDF
  tree/leaf data, raw mesh geometry sets, and the complete canonical mesh are
  identical across the focused pair. Only pre-canonical raw mesh traversal
  order differs, and canonicalization removes that difference before ReLOC.
- Phase 4 is now narrowed to full-map Marching-Cubes merge determinism. The
  accepted-store projection pose and sequence fingerprints match across the
  focused pair, but canonical full-map exact vertex/triangle set hashes differ
  on every ReLOC row while counts match. `GetShowDataFullOctreeMesh()` merges
  TBB-local chunks into an unordered chunk map and then keeps the first exact
  vertex encountered for each quantized deduplication key. Sort chunks by grid
  coordinate before deduplication, then repeat the focused pair. Do not change
  detector parameters, Hough/RANSAC policy, Horn, particle ranking, fine ICP,
  validator, or `candidateLimit`.

### Current execution slice

1. **Document canonical replay evidence** - complete.
2. **Fingerprint the frame-mesh construction boundary** - complete.
   Record exact-bit input PointImage position/normal/weight hashes, generated
   TSDF leaf/tree facts where safely observable, and pre/post-canonical mesh
   vertex/triangle order and set hashes.
3. **Repeat focused replay** - complete.
   Run two source `0..190` replays and classify the first difference as input
   PointImage, TSDF leaf data, Marching-Cubes geometry, or downstream feature
   detector sensitivity.
4. **Repair only the earliest proven layer** - complete.
   Canonical full-map mesh differs under identical accepted pose/sequence
   fingerprints. Make `GetShowDataFullOctreeMesh()` consume chunks in stable
   grid-coordinate order before quantized vertex deduplication. Re-run the
   focused pair before any complete replay.
5. **Full verification** - complete.
   Only after the focused ReLOC calculation path is stable, run two complete
   source `0..298` Tracking V3 replays and compare accepted sequence, ReLOC
   accepted frames, map/fusion counts, and mesh statistics.

### Full-map merge focused decision

- `reloc_map_merge_fix_r1_20260815` and
  `reloc_map_merge_fix_r2_20260815` both completed source `0..190` with `45`
  ReLOC rows and `293` columns.
- The pair differs in only `54` cells: the current-frame pre-canonical raw
  vertex/triangle order fingerprints on `27` frames. All other `291` columns,
  including canonical current-frame mesh, canonical full-map mesh,
  feature/descriptor values, raw transform, particle/fine alignment, and
  pose-chain facts, are identical.
- The focused determinism gate is satisfied. Proceed with complete `0..298`
  Tracking V3 verification; keep legacy diagnostic-only and keep all ReLOC,
  fine, validator, fusion, GO, and `candidateLimit` parameters unchanged.

### Complete replay decision

- `reloc_map_merge_full_r1_20260815` and
  `reloc_map_merge_full_r2_20260815` both completed source `0..298` on the
  Tracking V3 product path. Each produced `216 accepted / 83 rejected`, last
  accepted source `298`, and `77` accepted sources after `206` in ranges
  `211-230;234;236-272;280-298`.
- First recovery after the target loss is source `211` (runtime frameId `212`),
  followed by `20` consecutive accepted sources. Later ReLOC accepts are
  source `234` and `280`. Across the full run, ReLOC has `67` attempted rows
  and `4` accepts including the earlier source `141` recovery.
- The complete world-pose CSV, pose diagnostics, reference diagnostics,
  world-pose text dump, and final PLY are byte-identical across the pair. The
  `67x293` ReLOC CSV pair differs only in the two pre-canonical current-frame
  raw MC order fingerprints on `28` frames.
- Final tracking-reference mesh is identical across runs: `207` integrated
  frames, `66823` vertices, `127289` faces, PCA bbox
  `57.661x29.004x22.809mm`, SHA256
  `CAB9B79C41D5024A9F021C252813C7B954E4490606A3D830E64740252C254DCC`.
- The final integrated-frame total happens to equal the original live value
  `207`, but it is not the old prefix-only map: `75` sources after `206` are
  marked `acceptedTrackingMapIntegrated`, in ranges
  `211-230;234;237-268;270-272;280-298`, and the last integrated source is
  `298`.
- No new gross ReLOC-induced wrong-stitch signature is visible relative to the
  prior offline fingerprint mesh: dimensions and disconnected-fragment pattern
  remain close, and maximum triangle edge is `0.346mm`. The tracking-reference
  mesh still contains disconnected scan fragments (`533` components, largest
  `88.36%` of vertices), so this evidence closes relocation repeatability but
  does not claim final product cleanup is a single connected surface.
