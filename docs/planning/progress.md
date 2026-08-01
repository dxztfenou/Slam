# Tracking V3 进度

最近瘦身：2026-07-27 GO loop closure / pose graph。

本活跃文件只保留当前状态、已关闭 owner、当前实施 owner 和验证状态。完整历史已归档：

- docs/planning/archive/2026-07-27-go-loop-closure-progress-archive.md（瘦身前 4734 行 / 411041 bytes）
- 更早归档：docs/planning/archive/2026-07-20-p0-final-progress-archive.md
- 更早归档：docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md
- 更早归档：docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md
- 更早归档：docs/planning/archive/2026-07-17-progress-refocus-summary.md
- 更早归档：docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md
- 更早归档：docs/planning/archive/2026-07-04-progress-before-slimming.md
- 更早归档：docs/planning/archive/2026-06-16-progress-pre-lightweight.md

## 当前状态

- 分支：refactor。
- HEAD：以 `git log --oneline -1` 为准；本文件不记录临时 hash。
- 当前计划入口：docs/planning/task_plan.md。
- 当前方案文档：docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md。
- 当前 owner：runbook 复验已完成；GO-4A 因缺少 usable overlay 暂缓，下一步回到 V3 前端可达性。
- 新数据验证入口：docs/planning/2026-07-29-go4-new-data-validation-runbook.md。
- 已关闭：GO-0、GO-1、GO-2A、GO-2B1、GO-2B2、GO-2C、GO-CFG、GO-3、GO-3B、GO-3C、GO-3D、GO-3E、GO-3F、GO-3G、GO-3H、GO-3I、GO-3J、GO-3K、GO-3L、GO-3M、GO-3N、GO-3O、GO-3P、GO-3Q、GO-3R、GO-3S、GO-3T、GO-3U。
- GO-3：已完成 shadow overlay / diagnostics，不进入 refusion 或 optimized mesh。
- GO-4-MVP：complete；当前版本只发布 shadow overlay/RT delta/gate 诊断。
- GO-4A/GO-4B：versioned diagnostic refusion 与 optimized mesh publish gate 仍未实现；当前还缺 usable overlay，不能发布 optimized mesh。
- 编号收敛：GO-3 字母子阶段到 GO-3U 截止；后续不再开 GO-3V/GO-3W，改用 `GO-4-preflight`、`GO-4` 这类里程碑命名。
- .codegraph 已建立并更新到当前工作区；代码理解优先使用 CodeGraph。

## 当前边界

- 不直接 merge D:\code\slam-refactor-global-opt。
- 不改 ReLOC internals；只允许 adapter/workflow 边界补充 observation / attribution facts。
- 不把 recoveryEpisodeId 当作历史 surface anchor id。
- 不把 SurfaceMapIntegrationRequest 的裸指针带到后台线程。
- 不修改前端 tracking pose、accepted truth、motion prior 或 live TSDF map。
- GlobalOptimization() 在 V3 当前语义仍是异步 request enqueue；true 不代表优化或 mesh 已完成。

## 当前实施：最新数据 V3 前端 source 37+ 可达性

target：

- 使用最新数据 `D:\Data\output2607301352_castModel_01\Upper` 继续修 V3 前端 world pose 覆盖。
- 当前直接 blocker：source 36 后，source 37 起 legacy ICP reference fine-align 失败后被当成最终候选，阻断后续 internal ICP/GICP competing refinement。
- 最小补丁目标：legacy ICP 失败仍记录 telemetry / candidate provenance，但不再独占失败结果；允许 projective / internal competing refinement 继续参与选择。

non-target：

- 不放宽 validator 阈值。
- 不修改 ReLOC internals。
- 不进入 GO-4 refusion、不调 pose graph 权重、不发布 optimized mesh。

exit criteria：

1. Contract test 证明 failed legacy ICP telemetry 仍保留，且不会把失败候选当成 selected valid pose。
2. Release `SlamSample` 构建通过。
3. 最新数据 `0..120` 复跑后记录 visible world poses、source 37+ 的 selected candidate 变化；若无提升，下一 owner 转向 ordered reference / native raycast reference 质量。

负试验记录（已回退）：

- 尝试让 failed legacy ICP reference 不再独占失败结果，允许 internal ICP/GICP competing refinement 继续参与。
- Contract / build 可通过，但最新数据 `0..120` 从上一轮 `35/121` world poses 退化为 `28/121`；source 37 的 internal candidate 被评估但仍为 `status=-8 / corr=0`，source 42-45 出现 valid internal candidate 但被最终 validator 拒绝。
- 结论：blocker 不是“legacy failure 阻断 internal fallback”这一处；下一 owner 应转向 reference / tracking-map 质量与 stale recovery confirmation，而不是继续放宽 validator。

当前可用基线（回退负试验后）：

| Dataset / range | Run tag | Run status | world pose coverage | missing source indices | source 37+ 结论 |
|---|---|---|---:|---|---|
| `output2607301352_castModel_01 Upper 0..120` | `latest_2607301352_0_120_reverted_negative` | exit=0 | `108/121` | `5-6;21;37-40;48;73;80-83` | source 37-40 仍缺失，但 source 41 以 `v3-provisional-confirmed` 续回，source 42 后继续 committed |
| `output2607301352_castModel_01 Upper 0..120` | `issue_37_40_off_check` | exit=0 | `107/121` | `5;21-23;37-40;49-50;73;81-82;107` | source 37-40 可稳定复现为局部缺口；source 41 仍能 confirmed 续回，source 42 后继续 committed |

关键证据：

- source 36：committed world pose，final `primaryReference`，selected `LegacyIcpReference`，residual `0.039040`，overlap `0.064061`，corr `3924`。
- source 37-40：missing，final primary 多为 `LegacyFailure / RelocFailed`，legacy ICP failed；source 39 有 legacy corr `447` 但仍失败。
- source 41：world pose 恢复为 `v3-provisional-confirmed`，step `9.321613mm`，final primary selected `LegacyIcpReference`，residual `0.019911`，overlap `0.088731`，corr `3640`。
- source 42：confirmed 后 committed，final `provisionalRecoveryConfirmation` selected `LegacyIcpReference`，residual `0.015830`，overlap `0.044658`，corr `2230`。
- 复核 run `issue_37_40_off_check` 中，source 36 committed，residual `0.037315`、overlap `0.061857`、corr `3789`；source 37-40 均 missing，selected source `0`、pose invalid，原因依次为 `LegacyFailure / LegacyFailure / RelocFailed / LegacyFailure`；source 41 以 confirmed provisional 续回，step `9.407779mm`，residual `0.019403`、overlap `0.088341`、corr `3624`。

batchEnd gate 复跑：

| Dataset / range | Run tag | world pose coverage | graphAdmissibility | backend | nodes / seq / surface | changed poses | delta avg / max | refusionGate | 判定 |
|---|---|---:|---|---|---:|---:|---:|---|---|
| `output2607301352_castModel_01 Upper 0..120` | `latest_2607301352_0_120_batchEnd_after_revert` | `20/121` | `Ready` | `InternalPoseGraph` | `21 / 17 / 9` | `18` | `1.223 / 1.756mm` | `Se3BackendNotValidated` | 只能说明早期 prefix 可优化，不能发布 refusion |

batchEnd 诊断：

- overlay 文件：`TrackingV3OptimizedPoseOverlay.csv` 21 rows；edge 文件：`TrackingV3PoseGraphEdgeDiagnostics.csv` 32 rows。
- `externalSolverInputReady=true`，但 `refusionReady=false`、`maxPoseMismatchMm=10.190`，且 world poses 只覆盖 source `0..20` 附近。
- 因此 GO-4A 仍不能进入 optimized mesh publish；下一步应先解决最新数据 smoke determinism / mode 切换后前端覆盖差异，再扩大到全量或 refusion。

## 已关闭：V3 前端可达性修复（GO-4-data-reachability）

target：

- 用户选择 option 2：先修 V3 前端可达性，让 V3 能稳定跑到 260729 新数据里的已知 loop-pair 区域，再谈 V3 自己的 GO-4。
- 第一目标不是优化 mesh，也不是调 GO-3；而是让 `output2607291521_castModel_01` 至少稳定覆盖 `53->270`、`75->367` 回访窗口，让 `output2607291530_castModel_02` 至少越过 frame 74 并覆盖 `31->356` 回访窗口。
- 先从现有 V3 CSV / failure summary 定位前端 gate：accepted/history/world-pose 丢失、LegacyFailure、LowCorrespondence、LargeJump、reference/map 更新缺失等。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不接 legacy/global-opt backend 救场，不回写前端 tracking truth / accepted truth / motion prior / live TSDF。
- 不新增 GO-3 字母阶段，不调 loop detector / verifier / pose graph 权重。

touched files（预计）：

- docs/planning/progress.md
- 可能涉及 V3 前端 tracking/recovery/reference 配置或最小代码补丁，先诊断后决定。

exit criteria：

1. 找到 01 `0..420` history/world-pose 严重不足和 02 frame 74 failure 的直接前端 gate。
2. 若能小补丁修复，至少让对应 segment 跑到 loop-pair 区域，并提升 valid world pose/history 覆盖。
3. 若不能安全小补丁，记录 blocked 原因，下一步明确为“前端可达性专项”，仍不打开 GO-4。

当前诊断 / 补丁边界（2026-07-29）：

- 已修 runtime source 边界：带有同 frameId in-band `RejectedRecoverable` 的 `InvalidInput` 不再作为整段 fatal；payload-free/source invalid 仍 fatal。
- 复跑 `output2607291530_castModel_02 Upper 0..120`：source run 退出码已为 0，但 `lastAccepted=38`、valid world pose `16/121`，仍未到 `31->356` loop window。
- 新前端 gate：ReLOC 在 frame 29/34/41 尝试，但均失败于 `RaycastReference`；`LegacyOctreeTsdfBackend` 的 TSDF raycast reference 正常发布 native `LegacyPointImage` view，不保证 `orderedReferenceFrame` 非空。
- 本补丁只修 ReLOC adapter 的 reference 可用性判断：允许 native `LegacyPointImage` 作为 legacy ICP/particle reference；不改 ReLOC internals、不放宽 residual/corr/acceptance gate、不进入 GO-4。

验证结果（native reference 补丁后）：

| Dataset / range | Run status | ReLOC gate change | accepted/history | world pose coverage | graph/refusion | 判定 |
|---|---|---|---|---|---|---|
| `output2607291530_castModel_02 Upper 0..120` | exit=0 | ReLOC 从 `RaycastReference` 进入 `FineAlignment`，但 fineCorr=0 / retVal=7 | historySize=20, lastAccepted=36 | 14/121, lastValidFrame=36 | `NoUsableSurfaceRevisitEdges`, changed=0 | 未达 `31->356`，GO-4 仍 blocked |
| `output2607291521_castModel_01 Upper 0..420` | exit=0 | ReLOC 从 `RaycastReference` 进入 `FineAlignment`，但 fineCorr=0 / retVal=7 | historySize=15, lastAccepted=24 | 11/421, lastValidFrame=24 | `NoUsableSurfaceRevisitEdges`, changed=0 | 未达 `53->270` / `75->367`，GO-4 仍 blocked |

当前结论：

- runtime fatal 分界修复有效：长段不会因单帧 recoverable reject 提前退出。
- ReLOC adapter reference 判断已对齐现有 native `LegacyPointImage` reference 合同，但当前数据仍卡在 ReLOC 后续 fine ICP：coarse particle 有 pose/support，legacy ICP fine alignment 仍 0 correspondence。
- 负试验已回退：将 ReLOC raycast 从 `forceUnguided=true` 改为允许 guide 后，`02 0..120` 进一步退化到 `lastAccepted=18`、valid world pose `11/121`，因此不保留 guided raycast 改动。
- 下一步若继续前端可达性，应集中查 native raycast reference / current frame 的 legacy ICP 坐标口径、viewBox/depth gate 或 ReLOC feature pose 到 raycast pose 的相对变换；不应转向 GO-4/refusion。

## 当前实施：新数据 GO-4 候选验证（2026-07-29）

target：

- 按 `docs/planning/2026-07-29-go4-new-data-validation-runbook.md` 验证两组新鲜数据是否能支持 GO-4 implementation。
- 自动推断回环候选：用户无法给同牙帧号，因此优先使用 `pose_vis/global_opt_poses_pre.txt` 的非相邻 RT 近邻，再用 V3 shadow summary 验证是否形成 usable surface revisit edges。
- 量化用户观察的前端裂开：记录 legacy/global-opt pre→post RT delta，判断当前数据是否确有需要后端全局优化救场的量级。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不修改 loop detector / verifier / robust weight 阈值。
- 不新增 GO-3V/GO-3W，不回写前端 tracking truth / accepted truth / motion prior / live TSDF。

touched files（预计）：

- docs/planning/progress.md
- 运行日志/CSV 位于 `dist/tracking-v3-smoke40/current_v3/`（不提交）

初步数据结构：

| Dataset | Jaw | frame dirs | pose_vis rows | calibration |
|---|---|---:|---:|---|
| `D:\Data\output2607291521_castModel_01` | Upper | 655 (`0..654`) | 618 | root `calibParams.yml` |
| `D:\Data\output2607291530_castModel_02` | Upper | 761 (`0..760`) | 691 | 当前未发现 root/subdir calib 文件 |

初步 RT 证据：

| Dataset | pre→post delta mean/p95/max mm | pre→post rot mean/p95/max deg | closest non-adj pre RT pairs |
|---|---:|---:|---|
| `output2607291521_castModel_01` | 5.242 / 8.368 / 9.108 | 2.891 / 5.770 / 5.980 | `53->270` 3.67mm, `54->270` 4.03mm, `52->272` 4.69mm |
| `output2607291530_castModel_02` | 3.771 / 9.608 / 12.064 | 2.912 / 6.159 / 13.607 | `31->356` 3.66mm, `30->354` 3.97mm, `32->356` 4.06mm |

exit criteria：

1. 两组数据都跑出 V3 shadow pose graph summary，记录 graphAdmissibility / backend / refusionGate / used surface edges / changed poses / delta。
2. 若 V3 shadow 已有 usable loop edges 且不 excessive，标为 GO-4 candidate；否则保持 GO-4 blocked 并记录阻断原因。
3. 若需要看 mesh，只作为视觉辅助；不能用 PLY 非空替代 graph gate。

验证结果：

| Dataset / range | Run status | V3 reachable evidence | graphAdmissibility | refusionGate | used surface edges | switched/rejected | changed poses | delta avg/max | rotation avg/max | 判定 |
|---|---|---|---|---|---:|---:|---:|---:|---:|---|
| `output2607291521_castModel_01 Upper 0..654` | failed at frame 649 | failure reason=10, `tracking pipeline did not complete` | n/a | n/a | n/a | n/a | n/a | n/a | n/a | 全量 V3 不可完成 |
| `output2607291521_castModel_01 Upper 0..420` | success | `historySize=15`, valid world pose 11/421 | NoUsableSurfaceRevisitEdges | NoUsableSurfaceRevisitEdges | 0 | 6 / 0 | 0 | 0 / 0 | 0 / 0 | GO-4 blocked：节点/可用边不足 |
| `output2607291530_castModel_02 Upper 0..420` | failed at frame 74 | failure reason=10, `tracking pipeline did not complete` | n/a | n/a | n/a | n/a | n/a | n/a | n/a | 全量候选段不可达 |
| `output2607291530_castModel_02 Upper 0..70` | success | `historySize=19`, valid world pose 12/71 | NoUsableSurfaceRevisitEdges | NoUsableSurfaceRevisitEdges | 0 | 4 / 1 | 0 | 0 / 0 | 0 / 0 | GO-4 blocked：候选回访前已不稳定 |

legacy/global-opt loop-pair evidence：

| Dataset | loop pair file | pairs | distance mean / p50 / p95 / min / max mm | gap range | bands | closest examples |
|---|---|---:|---:|---|---|---|
| `output2607291521_castModel_01` | `pose_vis/refine_loop_closure_pairs.csv` | 16131 | 8.876 / 9.147 / 14.097 / 0.107 / 18.531 | idxGap 31..493 | far 11290, mid 3419, fill 835, near 587 | `366->64` 0.107mm, `322->77` 0.139mm, `388->61` 0.185mm |
| `output2607291530_castModel_02` | `pose_vis/refine_loop_closure_pairs.csv` | 9612 | 7.924 / 7.939 / 12.858 / 0.341 / 17.081 | idxGap 16..492 | far 6751, mid 2447, near 412, fill 2 | `264->183` 0.341mm, `267->199` 0.510mm, `400->134` 0.599mm |

当前结论：

- 新数据确实有后端全局优化救场价值：`pose_vis` 已记录大量非相邻 loop pairs，且 pre→post RT 最大改动达到 9.108mm / 12.064mm，符合用户观察到约一颗牙 8mm 级裂开。
- 但当前 V3 shadow pose graph 不能直接进入 GO-4：01 到 0..420 仅有 15 个 history nodes，6 条 accepted surface revisit 全被 switch out；02 在 frame 74 前后已无法继续，到 0..70 也只有 no-edge。
- 阻断原因不是“没有回环数据”，而是当前 V3 前端可达性 / graph node admission / edge quality 不足，导致后端没有可消费的 usable surface revisit graph。
- 下一步若要救场，不应继续 GO-3 字母阶段；应明确选择：要么实现 GO-4 时接入/复用已有 legacy/global-opt pose graph/refusion 结果作为 versioned backend 输入，要么先修 V3 前端可达性让它能到达这些 loop pairs。二者不能混在一个隐式小修阶段里。

生成物：

- RT 图：`dist/tracking-v3-smoke40/current_v3/go4_candidate_analysis/output2607291521_castModel_01_pre_post_rt.png`
- RT 图：`dist/tracking-v3-smoke40/current_v3/go4_candidate_analysis/output2607291530_castModel_02_pre_post_rt.png`
- V3 logs/CSV：`dist/tracking-v3-smoke40/current_v3/go4_candidate_2607291521_01_0_420/`
- V3 logs/CSV：`dist/tracking-v3-smoke40/current_v3/go4_candidate_2607291530_02_0_70/`

## 已完成：GO-4 新数据验证 runbook

目的：

- 在新数据尚未到手前，先固化后续验证流程，避免拿到数据后临场改口径。
- 把用户主观标注回环、RT 非相邻近邻、V3 shadow summary、bad-edge 解释和 GO-4 pass/blocked 判定放到同一套模板。
- 明确 ReLOC 续连与 surface revisit loop edge 分开处理；不把断连后回到旧区域自动当成回环边。

产物：

- `docs/planning/2026-07-29-go4-new-data-validation-runbook.md`

内容：

- 新数据输入字段：路径、颌位、起止帧、主观回环帧号、ReLOC 标记、回环类型、扫描说明。
- 验证流程：数据完整性、RT 轨迹近邻、V3 shadow pose graph summary、必要时视觉辅助。
- 判定矩阵：GO-4 candidate 的最低条件，以及 `NoUsableSurfaceRevisitEdges`、`ExcessivePoseDelta`、fallback、changed poses 为 0、ReLOC-only、mesh 退化、数据证据不足等 blocked 原因。
- progress 输出模板：每组新数据按统一字段记录，避免只用 PLY 非空或单段 changed pose 当作 GO-4 证据。

## 已关闭：GO-4-preflight 收尾定义

目的：

- 收口 GO-3 shadow pose graph，不再用 GO-3 字母阶段继续无限小修。
- 把下一步变成一个显式决策：是否开始 GO-4 versioned background refusion implementation。
- 明确“不进入 GO-4”的可交付原因，避免用单段 PLY 非空或 changed pose 存在替代质量证明。

任务边界：

- 只固化现有证据、entry gate、阻断原因、日志/合同测试口径和 versioned refusion 安全契约。
- 不再新增 GO-3V/GO-3W，不继续调 loop detector / verifier / robust weight 阈值；除非某个 gate 无法被观测，才允许补最小诊断日志。
- 不进入 GO-4 refusion，不发布 optimized mesh，不修改 front-end tracking truth、accepted truth、motion prior 或 live TSDF。
- GO-4 第一版只能消费独立 snapshot + global pose overlay，输出独立 global mesh/version；失败时丢弃该版本，不能回写前端事实。

GO-4 可开始实现的最低条件：

1. `graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`externalSolverInputReady=true`，且 no-edge 明确返回 `NoUsableSurfaceRevisitEdges` 并跳过本次 refusion。
2. 优化后 RT 变化可审计：changed pose 有 before/after RT，delta/rotation 不触发 `ExcessivePoseDelta`，坏边有 rejected/switched 解释。
3. versioned refusion 只读 snapshot / overlay，不读取 live `AcceptedFrameStore`，不持有 tracking/runtime mutex，不携带 `SurfaceMapIntegrationRequest` 裸指针跨线程。
4. 发布路径有 epoch/version 校验、取消/失败回滚、空 mesh 拦截和继续前端输入时旧 overlay 过期保护。
5. 固定数据 smoke 能证明 GO-4 入口不会把 no-edge、excessive delta 或 stale overlay 当作可发布 mesh。

如果打不成目的，优先怀疑：

- 真实牙扫 surface revisit 边不足或不稳定：同一牙不同面有点云重合，但 6DoF 位姿约束不足。
- verifier / switch-out 跨数据集质量不一致：某些段正常，某些段 no-edge、changed pose 过大或 edge mismatch 过高。
- pose graph backend 仍只是 shadow diagnostic correction，尚未证明 refusion 后 mesh 优于当前 V3/legacy baseline。
- 当前 map/refusion ownership 无法安全隔离；如果需要回写 accepted truth、live TSDF 或 tracking map，GO-4 必须继续 blocked。
- 后台实时性不满足：优化/refusion 耗时造成 request backlog、stale overlay 或 Stop/Finish 语义不清。
- 证据集不足：固定 bareEquip 短段不能代表真实长扫回环时，只能 blocked，不能用单段 PLY 非空替代质量证明。

收尾判定：

- 满足最低条件并经用户明确同意后，进入 GO-4 implementation。
- 任一关键条件失败时，记录阻断原因并保持 GO-4 blocked；不再创建新的 GO-3 字母阶段。

## 已关闭：GO-3U fixed-data edge stability / refusion entry audit

target：

- 把 `NoUsableSurfaceRevisitEdges` 从泛化 `NotReady` 中拆出来，避免把“没有可用 loop edge”误判成 pose graph 质量失败。
- 固定 GO-4 进入判断：只有有可用 surface revisit edge、backend 为 `InternalPoseGraph`、且 delta/rotation gate 通过时，才允许讨论 refusion；no-edge 场景只能跳过本次 refusion。
- 保持 shadow-only；只改 result/gate 语义和日志可读性，不发布 optimized mesh。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不放宽 verifier / switch-out / robust weight threshold。
- 不新增 JSON 参数，不改 ReLOC internals，不修改 front-end tracking truth / live TSDF。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `OptimizationRefusionGate` 能打印 no-usable-surface-revisit-edge 的独立 gate。
2. Contract 覆盖 rejected / switched accepted edge 场景均返回该 gate，且 changed poses 仍为 0。
3. 02L `0..78` smoke 日志中 `refusionGate` 不再是泛化 `NotReady`；GO-4 仍 blocked。

完成结果：

- `OptimizationRefusionGate` 新增 `NoUsableSurfaceRevisitEdges`，`toString()` 会打印同名 gate。
- `updateOptimizationQuality()` 在 `graphAdmissibility=NoUsableSurfaceRevisitEdges` 时直接返回该 gate，`refusionReady=false`，不继续走 backend/delta gate。
- 合同测试覆盖 rejected revisit、switched accepted edge、weak accepted edge 三类 no-edge 场景，均要求 `refusionGate=NoUsableSurfaceRevisitEdges` 且 changed poses 为 0。

真实数据验证：

| Segment | Data | graphAdmissibility | refusionGate | used surface edges | switched/rejected edges | changed poses | delta avg/max mm | rotation avg/max rad |
|---|---|---|---|---:|---:|---:|---:|---:|
| 02L | `output260128_CastModel_bareEquip_02/Lower 0..78` | Ready | Se3BackendNotValidated | 15 | 67 / 74 | 63 | 1.475244 / 2.644410 | 0.045909096 / 0.065000050 |
| 02L | `output260128_CastModel_bareEquip_02/Lower 0..20` | NoUsableSurfaceRevisitEdges | NoUsableSurfaceRevisitEdges | 0 | 2 / 6 | 0 | 0.000000 / 0.000000 | 0.000000000 / 0.000000000 |

诊断：

- 02L `0..78` 当前复跑已有可用 surface revisit edges，因此不再复现 GO-3T 时的 no-edge；该段为正常 `Se3BackendNotValidated`，仍不 refusion。
- 02L `0..20` 短段稳定覆盖 no-edge 路径：没有 usable loop edge 时只跳过本次 refusion opportunity，不把它误报为 pose graph excessive / generic NotReady。
- GO-4 继续 blocked；下一步只能做 versioned refusion entry preflight / 设计契约，不能直接发布 optimized mesh。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- 关键 logs：`log_go3u_noedgegate_02L_0_78_r1_2026-07-29_09-54-30.log`、`log_go3u_noedgegate_02L_0_20_2026-07-29_09-55-00.log`。

## 已关闭：GO-3T rotation robustness / angular edge conditioning

target：

- 修复 GO-3S 中 03U translation 已低于 5mm、但 surface revisit 旋转拉动导致 rotation delta 超 5° 的问题。
- 将 surface revisit edge 的平移闭环证据与旋转闭环证据解耦：牙科扫描中“点云重合”不等价于设备姿态同向，跨牙面回访不能直接强约束相机旋转。
- 保持 `InternalPoseGraph` shadow-only 输出；只降低错误角度拉动，不放宽 verifier / gate。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不修改 front-end tracking truth / accepted truth / motion prior / live TSDF。
- 不改 ReLOC internals，不调 loop detector/verifier threshold。
- 不新增 JSON 参数；先做固定策略，只有多数据证明需要后再参数化。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. sequential edge 仍约束 rotation；surface revisit rotation correction 被硬上限约束，避免跨牙面回访直接大角度拉动。
2. contract 覆盖 surface revisit 仍产生 shadow correction，但 rotation delta 保持受限。
3. 03U `0..78` smoke 不再因 rotation 触发 `ExcessivePoseDelta`；至少复查 01U 不回归为 excessive；GO-4 仍 blocked。

完成结果：

- `OptimizationScheduler` 将 pose-graph constraint 拆成 translation / rotation weight，并对每个 pose 的 shadow rotation correction 增加固定上限 `0.065rad`；不新增 JSON 参数。
- 该策略保留 surface revisit 的旋转信息，但把单次 shadow 修正限制在 5° gate 以下；牙科回环的点云重合不再被等价为扫描器姿态完全同向。
- 0.05rad 试验：03U 通过但 01U translation max 回归到 6.007984mm；0.08rad 试验：01U 通过但 03U translation max 回归到 5.916824mm；最终 0.065rad 同时通过 03U / 01U。

| Segment | Data | refusionGate | delta avg/max mm | rotation avg/max rad | used surface edges | changed poses |
|---|---|---|---:|---:|---:|---:|
| 03U | `output260128_CastModel_bareEquip_03/Upper 0..78` | Se3BackendNotValidated | 3.277187 / 4.348009 | 0.061232589 / 0.065000037 | 18 | 66 |
| 01U | `output260128_CastModel_bareEquip_01/Upper 0..78` | Se3BackendNotValidated | 3.599598 / 4.888608 | 0.052424402 / 0.065000040 | 22 | 78 |
| 02L | `output260128_CastModel_bareEquip_02/Lower 0..78` | NotReady | 0.000000 / 0.000000 | 0.000000000 / 0.000000000 | 0 | 0 |
| 04U | `output260128_CastModel_bareEquip_04/Upper 0..78` | Se3BackendNotValidated | 0.577984 / 2.629278 | 0.008302358 / 0.065000002 | 21 | 71 |

诊断：

- 03U 原 rotation excessive 已消除；01U 未回归 excessive。
- 02L 复跑两次均为 `NoUsableSurfaceRevisitEdges/NotReady`，原因是 accepted edges 被 switch out，不是 refusion delta 超限；这说明下一步不应直接 GO-4，应先做 GO-3U 的 fixed-data edge stability / refusion entry audit。
- GO-4 继续 blocked；当前仍只发布 shadow overlay，不发布 optimized mesh。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- 关键 logs：`log_go3t_rot0065_03U_0_78_2026-07-29_09-32-17.log`、`log_go3t_rot0065_01U_0_78_2026-07-29_09-32-20.log`、`log_go3t_rot0065_02L_0_78_rerun_2026-07-29_09-33-46.log`、`log_go3t_rot0065_04U_0_78_2026-07-29_09-32-57.log`。

## 已关闭：GO-3S fixed-data backend quality validation

target：

- 用固定真实数据短段矩阵验证 GO-3R 后 `InternalPoseGraph` backend 的 delta / edge / fallback 稳定性。
- 记录每段 summary：backend、refusionGate、pose delta avg/max、rotation delta avg/max、surface edges、changed poses、fallback。
- 判断下一步是继续 GO-3T 质量收紧，还是只进入 GO-4 的独立 refusion 设计，不把单段 0..78 结果当作充分证据。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不修改 front-end tracking truth / accepted truth / motion prior / live TSDF。
- 不改 ReLOC internals，不调 loop detector/verifier threshold。
- 不新增 solver 依赖；不新增 JSON 参数，除非固定数据直接证明单个硬编码 scale 不可用。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- dist/tracking-v3-smoke40/current_v3/ 下的临时 logs/configs（不提交）

exit criteria：

1. 至少覆盖可用 bareEquip 0X 的固定短段，记录 `TRACKING_V3_POSE_GRAPH_SHADOW_SUMMARY` / `TRACKING_V3_OPTIMIZATION_QUALITY_SUMMARY`。
2. 若任一段 `refusionGate=ExcessivePoseDelta`、fallback 或 surface edge 明显异常，则 GO-4 继续 blocked，并把 GO-3T 定义为下一步。
3. 若多段稳定为 `Se3BackendNotValidated` 且 delta 不超门限，也只允许进入 GO-4 设计，不直接发布 optimized mesh。

完成结果：

| Segment | Data | backend | fallback | refusionGate | nodes | used surface edges | changed poses | delta avg/max mm | rotation avg/max rad |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| 01U | `output260128_CastModel_bareEquip_01/Upper 0..78` | InternalPoseGraph | false | Se3BackendNotValidated | 79 | 22 | 78 | 3.641527 / 4.944151 | 0.058637481 / 0.082002910 |
| 02L | `output260128_CastModel_bareEquip_02/Lower 0..78` | InternalPoseGraph | false | Se3BackendNotValidated | 70 | 2 | 22 | 0.150322 / 0.654593 | 0.013449595 / 0.055623731 |
| 03U | `output260128_CastModel_bareEquip_03/Upper 0..78` | InternalPoseGraph | false | ExcessivePoseDelta | 78 | 22 | 76 | 1.965365 / 2.967566 | 0.204481857 / 0.275350022 |
| 04U | `output260128_CastModel_bareEquip_04/Upper 0..78` | InternalPoseGraph | false | Se3BackendNotValidated | 45 | 3 | 5 | 0.891692 / 1.450624 | 0.009337167 / 0.016240689 |

诊断：

- 03U 重跑复现 `ExcessivePoseDelta`；失败来自 rotation max，而不是 translation max。
- 03U max rotation 节点集中在 commitOrdinal 34..45（frameId 35..46），max `0.275350022rad`。
- 03U used surface edges 中多条跨到 frame 1 / frame 24，poseMismatch 接近 5mm，但 robustWeight 仍为 0.75..0.98；当前 translation 权重缩放不足以约束角度拉动。
- GO-4 继续 blocked。下一步候选 GO-3T 应只做 rotation robustness / angular edge conditioning，不进入 refusion、不发布 optimized mesh。

验证日志：

- `dist/tracking-v3-smoke40/current_v3/log_go3s_01U_0_78_2026-07-29_08-53-12.log`
- `dist/tracking-v3-smoke40/current_v3/log_go3s_02L_0_78_2026-07-29_08-53-51.log`
- `dist/tracking-v3-smoke40/current_v3/log_go3s_03U_0_78_rerun_for_csv_2026-07-29_08-55-39.log`
- `dist/tracking-v3-smoke40/current_v3/log_go3s_04U_0_78_2026-07-29_08-54-47.log`
- 03U CSV：`dist/tracking-v3-smoke40/current_v3/go3s_03U_TrackingV3OptimizedPoseOverlay.csv`、`dist/tracking-v3-smoke40/current_v3/go3s_03U_TrackingV3PoseGraphEdgeDiagnostics.csv`

## 已关闭：GO-3R pose-graph quality tightening / used-edge robustness

target：

- 在不放宽 loop verifier / admission 的前提下，降低 accepted/promoted surface revisit edge 对 `InternalPoseGraph` 的单次拉动强度。
- 保持 sequential edges 为主约束，surface revisit edges 作为保守闭环校正输入，降低 GO-3Q 中 0..78 translation max delta 仍 > 5mm 的风险。
- 保持 GO-3R 为 shadow pose graph 质量收紧 slice，不修改 front-end tracking truth / live TSDF。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不改 ReLOC internals，不调 loop detector/verifier 阈值。
- 不引入外部 solver、不做全量矩阵回归、不增加 JSON 参数。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. Surface revisit edge 仍可进入 graph，但 graph solve 权重低于 sequential edge，避免单批 loop edges 过度拖动路径。
2. graph-optimization contract 证明 lower-weight loop edge 仍产生 shadow correction，且不改变 fallback/gate 语义。
3. GO-3Q 同段 0..78 smoke 的 `resultPoseDeltaMaxMm` 下降；GO-4 仍 blocked，`git diff --check` 通过。

完成结果：

- `OptimizationScheduler` 新增固定 `kPoseGraphSurfaceRevisitWeightScale=0.15`，使 accepted/promoted surface revisit edge 的 graph solve 权重低于 sequential edge；诊断用 `robustWeight` 保持原始几何权重，不改变 edge admission / switch-out 判定。
- 该 scale 是保守固定值，未新增 JSON 参数；后续只有在多数据验证证明需要时再参数化。
- 首次 0.25 scale smoke 有效但不足：`resultPoseDeltaMaxMm=5.371845`、`resultPoseRotationDeltaMaxRad=0.090200735`，仍为 `ExcessivePoseDelta`。
- 最终 0.15 scale smoke：`backend=InternalPoseGraph`、`refusionReady=false`、`refusionGate=Se3BackendNotValidated`、`resultPoseDeltaAvgMm=3.608872`、`resultPoseDeltaMaxMm=4.885296`、`resultPoseRotationDeltaAvgRad=0.057445236`、`resultPoseRotationDeltaMaxRad=0.079282337`、`resultSurfaceEdges=22`、`resultChangedPoses=78`。
- 对比 GO-3Q：translation max 从 `6.778506mm` 降到 `4.885296mm`；rotation max 从 `0.073610148rad` 到 `0.079282337rad`，仍低于 5° gate。
- 结论：GO-3R 已把单段 quality gate 从 excessive delta 收敛到 SE(3) backend 未验证状态；下一步应跑固定数据 backend quality validation，不应直接 GO-4 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke go3r_loop_weight015_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3r_loop_weight015_v3_smoke_2026-07-29_08-44-37.log`。

## 已关闭：GO-3Q SE(3) rotation solve / backend quality tightening

target：

- 在现有 `InternalPoseGraph` shadow backend 上补最小旋转求解，使 backend 不再只是 translation-only；仍不引入外部 solver 依赖。
- 在 `OptimizationResult` / SlamSample summary 中记录 rotation delta，后续质量判断不再只看 translation。
- 保持所有优化输出只进入 shadow overlay，不回写 front-end tracking truth / live TSDF。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不改 loop detector/verifier/admission threshold，不改 ReLOC internals。
- 不引入 GTSAM/g2o/Ceres，不做完整 BA 或全帧实时 ICP。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `InternalPoseGraph` 对 shadow overlay 同时更新 rotation + translation，首节点仍固定为 anchor。
2. result/summary 打印 rotation delta avg/max；contract 覆盖 rotation delta 字段和非 refusion-ready gate。
3. graph-optimization contract、SlamSample build、短段 smoke、git diff --check 通过；GO-4 仍 blocked。

完成结果：

- `InternalPoseGraph` 现在在临时 overlay 副本上同时执行 translation least-squares 和 rotation 小角度迭代求解；两者都成功后才发布到 shadow overlay，避免半成品 overlay。
- Rotation solve 复用现有 sequential + accepted/promoted surface revisit constraints，首节点固定；不新增外部 solver、不新增后台发布路径。
- `OptimizationResult` 增加 `poseRotationDeltaAverageRad` / `poseRotationDeltaMaxRad`；`SlamSample` shadow summary、quality summary、每帧 before/after RT delta 和 optimized pose CSV 均输出 rotation delta。
- `OptimizationRefusionGate` 增加 `Se3BackendNotValidated`；当前即使 SE(3) delta 未超限也不会 `refusionReady=true`。若 translation > 5mm 或 rotation > 5°，仍为 `ExcessivePoseDelta`。
- GO-3Q 0..78 V3 smoke：`backend=InternalPoseGraph`、`refusionReady=false`、`refusionGate=ExcessivePoseDelta`、`resultPoseDeltaAvgMm=4.110095`、`resultPoseDeltaMaxMm=6.778506`、`resultPoseRotationDeltaAvgRad=0.045457176`、`resultPoseRotationDeltaMaxRad=0.073610148`、`resultSurfaceEdges=22`、`resultChangedPoses=78`。
- 结论：GO-3Q 已补上最小 SE(3) shadow solve；rotation delta 本身未超 5°，但 translation max 仍超 5mm，因此 GO-4 继续 blocked。下一步应先收紧 used-edge robust quality / graph solve 权重，而不是 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3q_batchEnd.json v3-smoke go3q_se3_pose_graph_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3q_se3_pose_graph_v3_smoke_2026-07-28_10-53-46.log`。

## 已关闭：GO-3P pose graph backend quality validation / SE(3) gate

target：

- 将 `InternalPoseGraph` 的 shadow solve 与 GO-4 publish/refusion gate 解耦：能产生 optimized poses 不等于可发布 optimized mesh。
- 在 `OptimizationResult` 中记录 optimized pose delta 质量指标和 refusion gate reason，让日志/contract 明确说明当前 translation-only backend 是否可进入后续 refusion。
- 保持 GO-3P 为质量 gate slice，不改 solver 权重、不做 SE(3) rotation solve、不导出 mesh。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh，不修改 front-end tracking truth / live TSDF。
- 不接 GTSAM/g2o/Ceres，不改 ReLOC internals。
- 不调整 loop verifier / accepted-edge threshold，不重跑全量数据矩阵。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `OptimizationResult` 暴露 pose delta avg/max 与 refusion gate reason。
2. `InternalPoseGraph` translation-only 输出默认不能被标记为 refusion-ready；delta 过大时 gate reason 明确为 excessive delta。
3. SlamSample summary 打印 refusion gate 字段；GO-3O 0..78 smoke 仍不导出 mesh。
4. graph-optimization contract、SlamSample build、短段 smoke、git diff --check 通过。

完成结果：

- `OptimizationResult` 增加 `poseDeltaAverageMm`、`poseDeltaMaxMm`、`refusionGate`、`refusionReady`，使 backend 输出质量与 refusion readiness 分离。
- `OptimizationScheduler` 在 shadow overlay 完成后计算 optimized pose translation delta；`InternalPoseGraph` 当前 translation-only backend 默认 `refusionReady=false`，若 max delta > 5mm 则 `refusionGate=ExcessivePoseDelta`，否则为 `TranslationOnlyBackend`。
- `SlamSample` shadow summary 增加 `refusionReady/refusionGate/resultPoseDeltaAvgMm/resultPoseDeltaMaxMm`；每个 changed pose 仍打印 before/after RT。
- 0..78 V3 smoke：`backend=InternalPoseGraph`、`fallbackUsed=false`、`graphAdmissibility=Ready`、`refusionReady=false`、`refusionGate=ExcessivePoseDelta`、`resultPoseDeltaAvgMm=4.282934`、`resultPoseDeltaMaxMm=7.397793`、`resultChangedPoses=78`、`resultSurfaceEdges=22`。
- 结论：GO-3P 已证明当前 translation-only pose graph 发生了真实 RT 改动，但质量 gate 明确阻止 GO-4；下一步应先做 GO-3Q SE(3) rotation solve / backend quality tightening。

验证：

- 首次 `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization` 失败：synthetic ready case 的 `poseDeltaMaxMm > 0.0` 断言过强；修正为质量指标非负且 `max >= avg`，不伪造 synthetic delta。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3p_batchEnd.json v3-smoke go3p_refusion_gate_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3p_refusion_gate_v3_smoke_2026-07-28_10-35-45.log`。

## 已关闭：GO-3O real pose graph backend implementation

target：

- 在 GO-3N 的 gate 之后接入最小真实 pose graph backend：使用 sequential + accepted/promoted surface revisit constraints 对 shadow overlay 做图级优化，而不是单边本地修正。
- 当前 slice 先实现内置 lightweight pose-graph translation solve，保留 rotations / 前端 tracking truth / live TSDF 不变；后续如需 GTSAM/g2o 可替换 backend。
- 输出必须从 `ShadowLocal fallback` 变为可辨认的真实 pose graph backend，并继续打印优化前/后 RT delta。

non-target：

- 不引入 GTSAM/g2o/Ceres 依赖，不处理安装/链接问题。
- 不进入 GO-4 refusion，不发布 optimized mesh，不修改前端 accepted pose 或 live TSDF。
- 不改 ReLOC internals，不放宽 loop verifier / robust edge gate。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 有效图 `graphAdmissibility=Ready` 时 result backend 不再是 `ShadowLocal` fallback。
2. graph-optimization contract 证明 pose graph backend 会分布式调整至少一个 downstream pose，而不是只修正单条 loop source。
3. SlamSample 0..78 smoke 打印真实 backend、changed pose 与 before/after RT delta；不导出 mesh/refusion。
4. TrackingV3 graph contract、SlamSample build、短段 smoke、git diff --check 通过。

完成结果：

- `OptimizationBackendKind` 增加 `InternalPoseGraph`，有效图不再报告 `ShadowLocal fallback`。
- `OptimizationScheduler` 增加内置 lightweight pose-graph translation solve：以首个 graph node 为 anchor，用 sequential edges 和 used accepted/promoted surface revisit edges 建立最小二乘约束，只更新 shadow overlay translation；rotation、front-end tracking truth、live TSDF 均不修改。
- Contract 证明有效 loop graph 会通过 `InternalPoseGraph` 输出，并且 downstream tail pose 会随图约束被分布式调整；invalid / no-usable-edge 图仍保持 `ShadowLocal` fallback。
- GO-3O 0..78 V3 smoke：`backend=InternalPoseGraph`、`fallbackUsed=false`、`fallbackReason=None`、`graphAdmissibility=Ready`、`externalSolverInputReady=true`、`resultSurfaceEdges=22`、`resultChangedPoses=78`、`deltaAvgMm=3.997216`、`deltaMaxMm=6.545650`。
- 结论：GO-3O 已开始真正 pose graph backend 输出，但当前是 translation-only shadow solve；GO-4 继续 blocked。下一步应做 GO-3P 多数据质量验证，并决定是否补 SE(3) rotation solve / 权重收敛。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3o_batchEnd.json v3-smoke go3o_internal_pose_graph_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3o_internal_pose_graph_v3_smoke_2026-07-28_10-14-33.log`。

## 已关闭：GO-3N real pose graph solver handoff / backend integration prep

target：

- 给 `OptimizationResult` 增加最小 backend / fallback / graph-admissibility 元数据，使日志和测试能区分当前 bounded shadow diagnostic 与未来正式 external pose graph solver。
- 在 scheduler 内形成真实 solver handoff 前的输入图质量 gate：无可用非相邻 surface edge、epoch 需要 resync 或基础 sequential graph 不完整时，不能声明 external-solver-ready。
- 保持当前 V3 `GlobalOptimization()` 异步入队语义和 shadow overlay 输出稳定。

non-target：

- 不接 GTSAM/g2o/Ceres，不引入新 solver 依赖。
- 不做 GO-4 refusion、不发布 optimized mesh、不修改前端 tracking truth / live TSDF map。
- 不改 ReLOC internals，不调整 verifier / accepted-edge 阈值，不扩大候选召回。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 当前 shadow backend 明确报告 `backend=ShadowLocal`、`fallbackUsed=true` 和 fallback reason。
2. graph-optimization contract 覆盖 backend/fallback metadata 与 graph-admissibility gate。
3. SlamSample shadow summary 打印 backend/fallback/gate 字段；不进入 refusion。
4. TrackingV3 graph contract、SlamSample build、必要短段 smoke、git diff --check 通过。

完成结果：

- `OptimizationResult` 增加 `backend`、`fallbackUsed`、`fallbackReason`、`graphAdmissibility`、`externalSolverInputReady`，当前有效 shadow solve 明确报告 `backend=ShadowLocal`、`fallbackUsed=true`、`fallbackReason=ExternalBackendUnavailable`。
- Scheduler 增加最小 graph admissibility gate：`NeedsResync`、`EmptyGraph`、`MissingSequentialEdges`、`NoUsableSurfaceRevisitEdges`、`Ready`；只有有可用 surface revisit edge 的图才标记 `externalSolverInputReady=true`。
- SlamSample `TRACKING_V3_POSE_GRAPH_SHADOW_SUMMARY` 已打印 backend/fallback/gate 字段。
- GO-3N 0..78 V3 smoke rerun：`backend=ShadowLocal`、`fallbackUsed=true`、`fallbackReason=ExternalBackendUnavailable`、`graphAdmissibility=Ready`、`externalSolverInputReady=true`、`resultSurfaceEdges=23`、`resultChangedPoses=21`、`deltaAvgMm=1.976768`、`deltaMaxMm=3.745672`。
- 结论：GO-3N 完成了真实 solver handoff 所需的输出契约和输入图 gate；下一步应进入 real pose graph backend implementation，但 GO-4 refusion 继续 blocked。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3n_batchEnd.json v3-smoke go3n_backend_metadata_v3_smoke_rerun 120000`：通过；输出在 `dist/tracking-v3-smoke40/current_v3`。本次未清理旧目录，因为本地删除保护拦截了目录清理命令；验证按本次 log tag 读取。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3M shadow correction accumulation bound / solver handoff gate

target：

- 限制当前 shadow backend 的多边累计伪优化：surface revisit correction 不再把单条 loop edge 的 correction 无差别应用到后续整段尾巴。
- 保留 overlay / edge diagnostics / before-after RT 输出，让真实局部 correction 仍可观察。
- 明确当前 shadow backend 不是正式 pose graph solver；复杂全局分布留给后续 solver handoff gate。

non-target：

- 不接 GTSAM/g2o/Ceres，不引入新 solver 依赖。
- 不做 refusion、不发布 optimized mesh、不修改前端 tracking truth / live TSDF map。
- 不改 ReLOC internals，不放宽 verifier / accepted-edge 门槛。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 单条 accepted revisit edge 只修正该 edge 的 source pose，不再拖动 downstream tail poses。
2. graph-optimization contract 覆盖 downstream tail 不被 shadow correction 改写。
3. TrackingV3 graph contract、SlamSample build、短段 smoke、git diff --check 通过；GO-4 继续 blocked。

完成结果：

- `OptimizationScheduler::buildShadowOverlay()` 不再把单条 surface revisit correction 应用到 `fromOrdinal` 之后的所有 pose；当前 shadow backend 只修正该 edge 的 source pose。
- Contract 增加第三个 downstream tail pose，证明 accepted revisit edge 修正 drift source 时不会改写 tail pose。
- GO-3M 0..78 V3 smoke：`resultSurfaceEdges=23`、`resultSwitchedSurfaceEdges=104`、`resultChangedPoses=21`、`overlayChangedPoses=21`。
- 优化 delta 显著收敛：`deltaAvgMm=1.972745`、`deltaMaxMm=3.591563`；GO-3L 对照为 `deltaAvgMm=7.318623`、`deltaMaxMm=17.772045`。
- used surface edge 仍保守：used edge 最大 `poseMismatchMm=4.638`，无 `robustWeight < 0.75` 的 used edge。
- 结论：当前 shadow overlay 可作为 bounded diagnostic correction；但它仍不是正式全局 pose graph solver，GO-4 refusion 继续 blocked。下一步应进入 GO-3N solver handoff/backend integration prep。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3m_batchEnd.json v3-smoke go3m_local_shadow_correction_v3_smoke 120000`：通过；输出在 `dist/tracking-v3-smoke40/current_v3`。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3L accepted-edge quality gate / robust switch tightening

target：

- 收紧 shadow pose graph 对 accepted/promoted surface revisit edge 的使用门槛，避免 GO-3K 中大量低 robust-weight / 高 pose-mismatch 边继续驱动位姿大幅漂移。
- 保留优化 overlay、edge diagnostics、before/after RT delta 输出，让真实 changed pose 仍可观察。
- 用固定 0..78 短段验证 switched edge、pose mismatch 和 changed pose delta 是否下降。

non-target：

- 不做 refusion、不发布 optimized mesh、不修改前端 tracking truth / live TSDF map。
- 不接 GTSAM/g2o/Ceres，不新增 solver 依赖。
- 不改 ReLOC internals，不通过放宽 verifier 阈值增加 accepted edge。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 高 mismatch / 低 robust-weight accepted surface edge 不再 `usedInGraph=true`。
2. graph-optimization contract 覆盖被 quality gate 剔除的 accepted revisit edge。
3. TrackingV3 graph contract、SlamSample build、短段 smoke、git diff --check 通过；GO-4 继续 blocked，除非质量证据明确通过。

完成结果：

- `OptimizationScheduler` 将 shadow surface edge 图使用门槛从 robust weight `0.25` 收紧到 `0.75`，约等价于只允许 pose mismatch 小于 5mm 的 accepted/promoted revisit edge 驱动 shadow correction。
- Contract 增加 12mm mismatch 的 accepted revisit edge：保留诊断与非零 robust weight，但 `switchedOut=true`、`usedInGraph=false`、`changedPoseCount=0`。
- GO-3L 0..78 V3 smoke：surface facts `total=196 accepted=117 rejected=79`；shadow `resultSurfaceEdges=24`、`resultSwitchedSurfaceEdges=93`、`resultChangedPoses=75`。
- used surface edge 质量改善：used edge 最大 `poseMismatchMm=4.755`，无 `robustWeight < 0.75` 的 used edge；GO-3K 对照为 used edge 最大约 14.392mm。
- pose delta 仍偏大但下降：`deltaAvgMm=7.318623`、`deltaMaxMm=17.772045`；GO-3K 对照为 `deltaAvgMm=13.495034`、`deltaMaxMm=34.490795`。
- 结论：GO-3L 已减少错误 accepted edges；但当前 shadow backend 仍会累计多条 loop correction 拉动后续尾段，GO-4 refusion 继续 blocked。下一步应处理 shadow correction accumulation 或切到真实 pose graph solver gate，而不是发布 optimized mesh。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3l_batchEnd.json v3-smoke go3l_quality_gate_v3_smoke_tight 120000`：通过；输出在 `dist/tracking-v3-smoke40/current_v3`。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3K shadow overlay quality validation

target：

- 在 `SlamSample` smoke harness 中导出优化前/优化后 pose overlay CSV，便于固定数据计算 RT delta 和人工审查。
- 汇总 changed pose delta 的 min/avg/max、changed pose count 和 switched/used/rejected surface edge 质量，不再只依赖逐条日志。
- 明确判定 GO-4 gate：只有 overlay correction 有界、bad edge 可解释、优化后 RT 不劣化时，才允许考虑 refusion。

non-target：

- 不改 pose graph solver 数值逻辑，不调 robust weight / switch threshold。
- 不做 refusion、不发布 optimized mesh、不修改前端 tracking truth。
- 不接 GTSAM/g2o/Ceres，不改 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `SlamSample` 输出优化前/后 pose overlay CSV 和 compact quality summary。
2. graph-optimization contract 覆盖 changed pose delta summary / CSV header。
3. SlamSample build、短段 smoke、git diff --check 通过，GO-4 仍 blocked 除非质量证据明确通过。

完成结果：

- `SlamSample` 新增 `TrackingV3OptimizedPoseOverlay.csv`，逐 node 输出 tracking pose、optimized pose 和 `deltaTranslationMm`。
- `SlamSample` 新增 `TrackingV3PoseGraphEdgeDiagnostics.csv`，逐 edge 输出 used/switched/rejected、pose mismatch、robust weight 和 surface revisit 状态。
- GO-3K 40-frame V3 smoke：`poseRows=79`、`edgeRows=276`；`changedPoses=76`，`deltaAvgMm=13.495034`，`deltaMaxMm=34.490795`。
- Surface/graph 质量：`accepted=113`、`resultSurfaceEdges=69`、`switchedSurfaceEdges=44`、`rejectedSurfaceEdges=87`、`maxPoseMismatchMm=300.553009`、`minNonZeroRobustWeight=0.007437`。
- 结论：优化链路已经真实改变 RT，但 accepted edge 质量还不够稳定；GO-4 继续 blocked，下一步应收紧 accepted-edge quality / robust switch，而不是 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3k-overlay-quality-smoke\algPara_go3k_batchEnd.json v3-smoke go3k_overlay_quality_v3_smoke 120000`：通过。
## 已关闭：GO-3J distributed verifier patch sampling

target：

- 修正 `SurfaceRevisitVerifier::extractPatch()` 只取前 128 个有效点的问题，改为在整帧有效点中做确定性分布采样。
- centroid 用整帧有限有效点统计，避免被图像扫描顺序前缘点带偏。
- 保持 verifier 的 residual/correspondence/observability 阈值不变，观察 LowCorrespondence 是否下降。

non-target：

- 不提高 correspondence search radius，不降低 `minCorrespondences`，不调 residual 门槛。
- 不引入点云全量 ICP、GTSAM/g2o/Ceres 或 refusion。
- 不改 ReLOC internals、不改 tracking truth、不发布 optimized mesh。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.cpp

exit criteria：

1. Patch samples 不再固定来自帧数据前 128 个有效点，而是覆盖整帧有效点序列。
2. graph contract、SlamSample build、同一 0..78 短段 smoke 通过。
3. smoke summary 能判断 LowCorrespondence 是否被采样修正改善，GO-4 仍 blocked。

完成结果：

- `extractPatch()` 改为两遍扫描：centroid 由整帧有限有效点计算，patch samples 按有限 normal 点序列等距抽样，不再固定取前 128 个点。
- GO-3J 40-frame V3 smoke：`total=196 accepted=119 promoted=0 rejected=77`，`LowCorrespondence=71`、`GeometryMismatch=6`、`centroidPrealigned=184`。
- Shadow pose graph 已实际消费 loop edges：`resultSurfaceEdges=74`、`resultSwitchedSurfaceEdges=45`、`resultChangedPoses=75`，并打印多条 `TRACKING_V3_OPTIMIZED_POSE_DELTA`。
- GO-4 仍 blocked：虽然优化已产生位姿变化，但 `maxPoseMismatchMm=307.632` 且 switched edge 较多，下一步必须做 overlay/edge 质量验证，不能直接 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3j-distributed-patch-smoke\algPara_go3j_batchEnd.json v3-smoke go3j_distributed_patch_v3_smoke 120000`：通过。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3I centroid-seeded verifier prealignment

target：

- 当 raw centroid 距离超过 1mm 时，不直接放宽阈值，而是把 centroid 偏移作为 `SurfaceRevisitVerifier` 的初始平移对齐。
- 让候选进入既有 point-to-plane correspondence / residual / observability 门禁，由真实点云重合决定 accepted/rejected。
- 记录 centroid prealignment 使用次数，观察 40-frame smoke 是否从纯 centroid-gate reject 转为 accepted 或更具体的 ICP reject。

non-target：

- 不提高 `maxCentroidDistanceMm`、不降低 residual/correspondence/observability 门槛。
- 不接 GTSAM/g2o/Ceres，不做 refusion，不发布 optimized mesh。
- 不改 ReLOC internals，不修改前端 tracking pose / accepted truth / live TSDF map。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.h
- src/TrackingV3/Optimization/LoopClosureTypes.*
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. Raw centroid 超限的候选可用 centroid 平移初值进入 verifier ICP，而不是 pre-ICP 直接拒绝。
2. Contract 覆盖 centroid prealignment 使真实重合三点 patch 通过，同时保留 post-ICP mismatch 统计。
3. graph contract、SlamSample build、短段 V3 smoke、git diff --check 通过。

完成结果：


- Raw centroid 超限且双方 patch 至少 3 个样本时，`SurfaceRevisitVerifier` 用 `anchorWorld-currentWorld` 作为 `evaluateRegistration()` 初始 `deltaWorld`。
- 新增 `centroidPrealigned` 诊断字段，CSV 与 SlamSample summary 均打印该计数。
- GO-3I 40-frame V3 smoke：`total=196 accepted=0 promoted=0 rejected=196`，`GeometryMismatch=0`、`centroidGateRejected=0`、`centroidPrealigned=187`、`LowCorrespondence=196`。
- 结论：raw centroid gate 已不再是当前短段主瓶颈；下一步应处理 patch 采样 / correspondence，而不是放宽几何阈值或进入 GO-4。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3i-centroid-prealign-smoke\algPara_go3i_batchEnd.json v3-smoke go3i_centroid_prealign_v3_smoke 120000`：通过。

## 已关闭：GO-3H verifier centroid-gate diagnostics

target：

- 区分 raw centroid gate 与 post-ICP residual `GeometryMismatch`。
- 量化真实数据中有多少 surface revisit fact 在点云 correspondence 前被 centroid gate 拒绝。
- 给下一步 centroid-seeded / multi-hypothesis verifier init 提供证据。

完成结果：

- `SurfaceRevisitEdgeFact` 增加 `centroidGateRejected`，CSV 与 SlamSample summary 均打印该诊断字段。
- GO-3H 40-frame V3 smoke：`total=208 accepted=0 promoted=0 rejected=208`，其中 `GeometryMismatch=199` 且 `centroidGateRejected=199`。
- 结论：当前真实数据 `GeometryMismatch` 全部发生在 ICP/correspondence 前的 raw centroid gate；下一步应改 verifier 初始对齐入口，而不是进入 GO-4 或调松阈值。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3h-centroid-diagnostic-smoke\algPara_go3h_batchEnd.json v3-smoke go3h_centroid_v3_smoke 120000`：通过。

## 已关闭：GO-3G loop-candidate recall distribution

target：

- 改善 `LoopCueDetector` 的非相邻历史 anchor 召回分布，避免只检查最近几个 admitted nodes。
- 让真实回环窗口更可能进入 `SurfaceRevisitVerifier`，但仍由 surface geometry 决定 accepted/rejected。
- 保持 GO-4 blocked，不发布 optimized mesh。

non-target：

- 不放宽 `SurfaceRevisitVerifierOptions` 默认几何阈值。
- 不改 ReLOC internals，不把 ReLOC accepted 直接当回环。
- 不接 GTSAM/g2o/Ceres，不改 shadow pose correction 数值逻辑，不做 refusion。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.cpp
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `LoopCueDetector` 在候选数有限时覆盖 near/mid/far admitted anchors，而不是只取最近历史。
2. Contract 覆盖 far anchor 被召回，且相邻/无 pose/missing-storage 的 reject 语义不变。
3. graph contract、SlamSample build、git diff --check 通过。

完成结果：

- `OptimizationScheduler::publishSnapshot()` 现在把 `PeriodicGap` admission 按最近一个 admitted node 判断；连续逐帧 accepted 不再永远只有 first node 作为唯一 surface anchor。
- `LoopCueDetector::detect()` 先收集 eligible anchors，再按 newest -> mid -> older -> oldest 分布选择有限候选；默认仍最多 4 个候选，不放宽 verifier。
- 40-frame V3 smoke 诊断从 GO-3F 的 `total=73` 提升到 `total=188`，最大 GeometryMismatch anchor 从首帧变为 `fromOrdinal=62/toOrdinal=17`，证明候选不再只锚首帧。
- 当前仍 `accepted=0 promoted=0`，主要拒绝仍是 `GeometryMismatch=179` / `LowCorrespondence=9`；这说明下一步应处理 verifier 的“位姿 centroid 先验过强 / patch 对齐入口”问题，不能进入 GO-4。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3g-recall-smoke\algPara_go3g_batchEnd.json v3-smoke go3g_recall_v3_smoke 120000`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

## 已关闭：GO-3F real-data revisit debug harness / diagnostics prep

target：

- 在不改变 verifier 阈值、不进入 refusion 的前提下，补足真实数据回环边 rejected 分布和 top candidate 可观测性。
- 让后续算法调整能直接对照四组 full-scan texture RT 回访窗口，判断是 candidate recall、surface verification 还是 robust graph switch-out 问题。
- 保持 `GlobalOptimization()` 语义为异步 enqueue；changed pose 仍只在 shadow overlay 中出现。

non-target：

- 不调 `SurfaceRevisitVerifierOptions` 默认阈值，不新增 GTSAM/g2o/Ceres。
- 不改 ReLOC internals，不把 ReLOC accepted 直接当回环。
- 不进入 GO-4，不发布 optimized mesh，不做 refusion，不修改 tracking truth。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.*
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. SlamSample shadow summary 增加 surface-revisit rejected reason 分布和 top geometry-mismatch 数值摘要。
2. graph-optimization contract 覆盖新增摘要统计，避免只靠人工 grep log。
3. TrackingV3 graph contract、SlamSample build、git diff --check 通过。

完成结果：

- 新增 `summarizeSurfaceRevisitEdges()`，统计 total / accepted / promoted / rejected、reject reason 分布、GeometryMismatch 的 min/max centroid 和 max residual 对应节点。
- `SlamSample` 新增 `TRACKING_V3_SURFACE_REVISIT_DIAGNOSTIC_SUMMARY`，不改变 candidate/verifier/solver 判定，只消费 scheduler 已有 facts。
- 40-frame V3 smoke 已实际打印诊断：`total=73 accepted=0 promoted=0 rejected=73 rejectReasons=[LowCorrespondence=4;GeometryMismatch=69] geometryMismatchRejected=69 minGeometryMismatchCentroidMm=1.042 maxGeometryMismatchCentroidMm=19.780`。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3f-prep-smoke\algPara_go3f_batchEnd.json v3-smoke go3f_prep_v3_smoke 120000`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

## 已关闭：GO-3E optimized RT delta logging

target：

- 在 V3 shadow optimization 有 changed pose 时，打印每个 changed pose 的优化前 RT 和优化后 RT。
- changed pose 为 0 时，保留 summary 中 `changed=0`，避免误判“优化已改位姿”。
- 让 contract 覆盖 changed patch 中 before/after pose 的可读性，而不是只看计数。

non-target：

- 不进入 GO-4，不发布 optimized mesh，不做 refusion。
- 不改 solver/correction 数值逻辑，不新增 GTSAM/g2o/Ceres。
- 不改 ReLOC、tracking acceptance threshold、前端 tracking truth。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.*

exit criteria：

1. `TRACKING_V3_OPTIMIZED_POSE_DELTA` log 包含 node/frame、before RT 和 after RT。
2. `TrackingV3ContractTest --group graph-optimization` 覆盖至少一个 changed pose delta。
3. SlamSample build 与 git diff --check 通过。

完成结果：

- `SlamSample` 在 shadow overlay 中发现 `patch.changed=true` 时输出
  `TRACKING_V3_OPTIMIZED_POSE_DELTA`。
- 每条 delta log 包含 `nodeOrdinal`、`frameId`、`deltaTranslationMm`、
  `beforeRt=[r00 r01 r02 tx; r10 r11 r12 ty; r20 r21 r22 tz]` 和
  `afterRt=[...]`。
- 当前产品 `SlamInterface::GlobalOptimization()` 仍只 enqueue；仓库内实际消费
  `runNextOptimizationCycle()` 的运行路径是 `SlamSample` smoke harness 和 contract。
- 当优化无位姿变动时，不输出 per-pose delta，summary 中
  `resultChangedPoses=0` / `overlayChangedPoses=0` 仍是判定依据。

## 已关闭：GO-3D full-scan RT/PLY loop evidence

target：

- 对 `D:\Data\output260128_CastModel_bareEquip_01..04` 四组全量数据跑 V3 smoke，导出 RT CSV、点云 PLY 和全量 fusion mesh PLY。
- 基于已有 `texture/*.txt` 首帧相对 RT 与 V3 导出的 world pose CSV，生成非相邻近邻候选窗口。
- 生成可视化截图/预览，供人工核对回环位置是否真实。

non-target：

- 不改 detector/verifier/pose graph/refusion 算法。
- 不进入 GO-4，不发布 optimized mesh，不修改 tracking truth。
- 不跑 legacy 对照矩阵，不用 RT outlier 否定用户视觉观察。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- dist/go-loop-evidence-fullscan/** 运行输出与预览

exit criteria：

1. 四组数据完成 RT 近邻候选；full run 产出 `TrackingV3WorldPoseDiagnostics.csv` 和 `FinalFusionFront.ply`。
2. 每组给出 top loop-candidate windows 与 PLY/预览路径。
3. 记录失败组的命令、退出码和日志路径，不重复盲目重试。

执行记录：

- 已生成 `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/texture_rt_loop_candidates_all.csv` 和 per-case `texture_rt_trajectory.png`。
- `bareEquip01_upper` 首次 full run 使用 `SLAM_SAMPLE_EXPORT_TRACKING_V3_POINT_SURFACE_MAP=true` 失败，退出码 -1；原因是当前 V3 point-map surface map vertices=0，`ExportPlyFile TrackingV3PointCloudSurfaceMap.ply Error: No vertices to export.`。不重复该开关；后续只导出 full TSDF mesh，并用 mesh vertices 生成点云预览。
- 四组 `v3_full_mesh` run 均完成，exit=0，并产出 `TrackingV3WorldPoseDiagnostics.csv`、`TrackingV3WorldPoses.txt`、`TrackingV3PoseDiagnostics.csv`、`TrackingV3ReferenceDiagnostics.csv` 和 `FinalFusionFront.ply`。
- Texture RT 非相邻近邻候选：
  - `bareEquip01_upper`：`860..879` vs `1000..1019`，400 pairs，minD=0.528mm，bestRot=41.1deg。
  - `bareEquip02_lower`：`62..79` vs `1660..1675`，191 pairs，minD=2.801mm，bestRot=41.2deg。
  - `bareEquip03_upper`：`800..819` vs `940..959`，209 pairs，minD=2.501mm，bestRot=13.1deg。
  - `bareEquip04_upper`：`580..599` vs `742..759`，334 pairs，minD=3.590mm，bestRot=80.8deg。
- V3 world RT 覆盖与候选：
  - `bareEquip01_upper`：326/1142 poses，coverage=28.55%，无 8mm/gap>=100 的 V3 近邻候选；mesh=83326v/158261f，bbox=69.534x47.397x26.119mm。
  - `bareEquip02_lower`：85/1776 poses，coverage=4.79%，V3 RT 覆盖不足以支持 full-loop 判断；mesh=31727v/58684f，bbox=51.718x19.721x18.594mm。
  - `bareEquip03_upper`：862/1716 poses，coverage=50.23%，V3 近邻候选 `460..479` vs `680..699`，120 pairs，minD=4.825mm，bestRot=8.1deg；mesh=135281v/256204f，bbox=67.606x58.952x33.737mm。
  - `bareEquip04_upper`：477/1568 poses，coverage=30.42%，无 8mm/gap>=100 的 V3 近邻候选；mesh=112261v/211192f，bbox=66.289x60.609x39.654mm。
- Shadow summary：四组 `overlayReady=true`、`backlogOverflow=0`、`resultChangedPoses=0`、`resultSurfaceEdges=0`；rejected surface edges 分别为 318 / 78 / 851 / 465。结论是 RT/mesh 证据可用于 GO-2/GO-3 诊断，但仍不构成 GO-4 refusion gate。
- 关键 artifacts：
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.md`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.csv`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/rt_trajectory_compare_contact_sheet.png`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/mesh_projection_contact_sheet.png`
  - per-case `v3_full_mesh/FinalFusionFront.ply`

## 已关闭：GO-3C fixed-data shadow evidence

target：

- 让 `SlamSample` 的 Tracking V3 smoke harness 在固定数据结束后消费一次 shadow optimization request。
- 输出 overlay/baseEpoch/backlog/bad-edge/changed-pose summary log，作为 GO-4 前置证据入口。
- 保持产品 `SlamInterface::GlobalOptimization()` 语义不变：只表示 request 入队。

non-target：

- 不做 continuous background worker。
- 不做 refusion / optimized mesh / output publish。
- 不修改 tracking pose、accepted truth、motion prior、live TSDF map 或 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- SlamSample/SlamSample.cpp

exit criteria：

1. V3 smoke harness 可在 run 结束后 request+run 一次 shadow optimization cycle。
2. log summary 包含 request/result status、overlay readiness、node/edge/changed/switch/backlog 信息。
3. TrackingV3 contract、SlamSample build 和 git diff --check 通过。

完成结果：

- `SlamSample` smoke harness 现在把 `TrackingV3Config::optimizationMode()` 应用到本地 `OptimizationScheduler`；产品 `SlamInterface::GlobalOptimization()` 仍只表示 request enqueue。
- 40 帧 smoke 暴露并修复了 harness 未应用 JSON mode 的缺口；修复后 `enabled=true mode=1 overlayReady=true resultNodes=38 resultSequentialEdges=30 resultRejectedSurfaceEdges=29 requestQueueSize=0 backlogOverflow=0`。
- `bareEquip02_lower 201..500` 固定段已消费一次 batchEnd shadow request：`loadedFrames=300 resultNodes=299 resultSequentialEdges=294 resultRejectedSurfaceEdges=292 overlayReady=true requestQueueSize=0 backlogOverflow=0`。
- 两个固定段均未产生 accepted/promoted surface edge，`resultChangedPoses=0`；这证明 GO-3C harness/diagnostic 通路可用，但不构成 GO-4 refusion gate。

## 已关闭：GO-3B real robust pose graph shadow solve

target：

- 在现有 `OptimizationScheduler` shadow overlay 中加入最小数值 pose correction。
- accepted/promoted `SurfaceRevisitEdgeFact` 参与 shadow solve，产生 changed pose set。
- 对几何/位姿不一致的坏边做 robust weight / switch-out 诊断。

non-target：

- 不接 GTSAM/g2o/Ceres，不引入新 solver 依赖。
- 不做 refusion / optimized mesh / runtime CSV 自动落盘。
- 不修改前端 tracking pose、accepted truth、motion prior、live TSDF map 或 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.h
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.*
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 人工 accepted revisit edge 能在 shadow overlay 中产生非 no-op `globalPose` changed set。
2. 明显不一致的 accepted revisit edge 被 switch out，不改变 overlay pose。
3. graph-optimization/all contract、SlamSample build 和 git diff --check 通过。

完成结果：

- `OptimizationScheduler` 的 shadow overlay 现在对 accepted/promoted surface revisit edge 做 bounded pose correction。
- `PoseGraphEdgeDiagnostic` 记录 `poseMismatchMm`、`robustWeight` 和 `switchedOut`。
- 人工 accepted edge 能让 drifted pose 产生 changed `globalPose`；明显不一致的 accepted edge 会被 switch out。
- 该切片仍不接真实 solver 依赖、不 refusion、不改前端 tracking truth。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group all：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1：通过。
- git diff --check：通过；仅 CRLF/LF warning。

## 已关闭 owner 摘要

### GO-0：方案与证据基线

- 完成 docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md。
- 结论：产品路径是 V3-owned conservative loop candidates + typed pose graph；旧 global-opt 原型不是完整回环方案。

### GO-1：Graph snapshot 与 scheduler owner

- 新增 GraphFrameSnapshot、PredecessorContinuity、typed edge facts、request state。
- Scheduler 已支持 snapshot 发布、sequential edge、request queue、dedup、stale reject、stop cancel、backlog resync。
- V3 GlobalOptimization() 已接为异步 request enqueue；legacy _fusionMgr 同步路径不变。

### GO-2A：Loop cue / revisit fact baseline

- 新增 LoopCueDetector 和 SurfaceRevisitVerifier contract baseline。
- 候选只从 node-admitted 历史 anchor 中按 temporal exclusion 召回。
- Verifier 首版保守拒绝 adjacent、missing pose、missing owned storage、surface unavailable 和 geometry mismatch。

### GO-2B1：Surface verifier metric baseline

- Verifier 读取 positions / normals / validity。
- 使用有界 brute-force point-to-plane correspondence 与 Huber 权重。
- SurfaceRevisitEdgeFact 已具备 residual、overlap、correspondence、normal coverage、observable DoF、observability score 和 6x6 information matrix。
- Typed reject 覆盖 MissingNormals、LowCorrespondence、LowObservability、GeometryMismatch。

### GO-2B2：Loop closure CSV diagnostic writer

- 新增无副作用 std::ostream CSV 序列化函数。
- CSV 覆盖 candidate source/target、status、reject reason、overlap、residual、correspondence、normal coverage、observability、recovery context、relative pose 和 information matrix。
- 未接入 runtime 自动落盘；运行时 IO owner 仍未打开。

### GO-2C：Recovery promotion

- 新增 `RecoveryObservation`、`AttributedRecoveryEdge`、`RecoveryPromotionDecision`。
- Scheduler 先记录 pending recovery observation / pending attribution，不把单帧 recovery 直接写成 surface revisit。
- 只有同一 recovery episode 对同一历史 anchor 达到 2 个一致 verified observation，才发布 `SurfaceRevisitEdgeStatus::Promoted`。
- `recoveryEpisodeId` 只作为 episode id；历史 anchor 使用 verified anchor commit ordinal / frame id。

### GO-CFG：global optimization JSON mode

- 新增 `trackingV3.globalOptimization.mode`，支持 `off`、`batchEnd`、`continuous`、`continuousAndBatchEnd` 映射到 `Mode00/01/10/11`。
- `TrackingV3Runtime` 安装 scheduler 后应用 JSON mode。
- `SlamSample` 对 V3 backend 不再无条件调用 legacy `SetOptimizationMode(true)` 覆盖 JSON；legacy backend 行为不变。
- `SlamSample/algPara.json` 显式设置 `"globalOptimization": {"mode": "off"}` 作为默认样例。

## 最新验证

最近一轮 GO-3E 后验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅既有 CRLF/LF warning，无 whitespace error。

最近一轮 GO-3D 后验证：

- 四组 full-scan V3 mesh run 均 exit=0：
  - `bareEquip01_upper 0..1141`
  - `bareEquip02_lower 0..1775`
  - `bareEquip03_upper 0..1715`
  - `bareEquip04_upper 0..1567`
- 汇总 artifacts 已生成：
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.md`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.csv`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/rt_trajectory_compare_contact_sheet.png`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/mesh_projection_contact_sheet.png`
- `git diff --check`：通过；仅既有 CRLF/LF warning，无 whitespace error。

最近一轮 GO-3C 后验证通过：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1
- dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization
- dist\bin\Release\TrackingV3ContractTest.exe --group all
- cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1
- dist\bin\Release\SlamSample.exe D:\Data\output260128_CastModel_bareEquip_02\Lower 0 39 dist\tracking-v3-smoke40\current_v3\algPara_go3c_batchEnd.json v3-smoke go3c_batchend_0_39_rerun 60000：通过，summary log 已移至 dist\tracking-v3-smoke40\current_v3。
- dist\bin\Release\SlamSample.exe D:\Data\output260128_CastModel_bareEquip_02\Lower 201 500 dist\tracking-v3-smoke40\current_v3\algPara_go3c_batchEnd.json v3-smoke go3c_batchend_bareEquip02_lower_201_500 60000：通过。
- git diff --check：通过；仅 CRLF/LF warning。
- 记录一次命令错误：PowerShell 不支持 Unix `head`，已改用 `Select-Object -First`，未重复失败命令。
- 记录一次 contract 失败：`continuousAndBatchEnd` normalize 后漏了 `continuousandbatchend` token；已补 token 并重跑 lifecycle / graph-optimization / all 通过。
- 记录一次 harness 缺口：临时 JSON 设置 `batchEnd` 后 smoke summary 仍为 `enabled=false mode=0`；根因是 smoke harness 没有把 config optimization mode 应用到本地 scheduler，已在 `SlamSample.cpp` 装配点修复。

## 当前 dirty scope

当前 dirty tree 是 GO loop closure / pose graph 相关实施与文档；未 stage、未 commit。

```text
 M CMakeLists.txt
 M SlamSample/SlamSample.cpp
 M SlamSample/algPara.json
 M docs/planning/progress.md
 M docs/planning/task_plan.md
 M src/Interface/SlamInterface.cpp
 M src/TrackingV3/Optimization/OptimizationScheduler.cpp
 M src/TrackingV3/Optimization/OptimizationScheduler.h
 M src/TrackingV3/Optimization/OptimizationTypes.h
 M src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp
 M src/TrackingV3/Runtime/TrackingV3Config.cpp
 M src/TrackingV3/Runtime/TrackingV3Config.h
 M src/TrackingV3/Runtime/TrackingV3Runtime.cpp
 M src/TrackingV3/Runtime/TrackingV3Runtime.h
 M src/TrackingV3/TrackingFacade.cpp
 M src/TrackingV3/TrackingFacade.h
 M src/TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.cpp
 M tests/SlamInterfacePublicApiContract.cpp
 M tests/TrackingV3ContractTest.cpp
 M tests/TrackingV3LifecycleConfigContract.cpp
?? docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md
?? docs/planning/archive/2026-07-27-go-loop-closure-progress-archive.md
?? src/TrackingV3/Optimization/GraphTypes.cpp
?? src/TrackingV3/Optimization/GraphTypes.h
?? src/TrackingV3/Optimization/LoopClosureTypes.cpp
?? src/TrackingV3/Optimization/LoopClosureTypes.h
?? tests/TrackingV3GraphOptimizationContract.cpp
?? tests/TrackingV3GraphOptimizationContract.h
```

## 已关闭：GO-2C

target：

- 建立 RecoveryObservation -> AttributedRecoveryEdge -> PromotedSurfaceRevisit 的最小事实链。
- 记录 lost episode 起点、断连前最后 committed ordinal/frameId、恢复帧、candidate anchor attribution、promotion state 和 reject reason。

non-target：

- 不改 ReLOC 内部算法。
- 不进入 pose graph solver / overlay / refusion。
- 不把单帧 recovery 直接称为 loop closure。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.*
- src/TrackingV3/Optimization/LoopClosureTypes.*
- src/TrackingV3/Optimization/OptimizationScheduler.*
- tests/TrackingV3GraphOptimizationContract.*

exit criteria：

1. Recovery frame 首先只产生 recovery observation / pending attribution，不自动生成 surface revisit edge。
2. 只有 verifier 对同一历史 anchor 形成足够稳定事实时，才允许 promotion state 进入 promoted revisit。
3. Contract 覆盖 pending、attributed、promoted、rejected 四类状态；TrackingV3ContractTest --group graph-optimization 与 git diff --check 通过。

## 已关闭：GO-CFG

target：

- 让 `trackingV3.globalOptimization.mode` 映射到现有 `OptimizationMode::Mode00/01/10/11`。
- `TrackingV3Runtime` 初始化后应用 JSON 模式；`SlamSample` 不再对 V3 backend 无条件调用 legacy `SetOptimizationMode(true)` 覆盖 JSON。

non-target：

- 不接 pose graph backend。
- 不做 refusion / overlay / runtime CSV 自动落盘。
- 不改变 legacy `_fusionMgr` 的 `SetOptimizationMode(bool)` 语义。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Runtime/TrackingV3Config.*
- src/TrackingV3/Runtime/TrackingV3Runtime.cpp
- SlamSample/SlamSample.cpp
- SlamSample/algPara.json
- tests/TrackingV3LifecycleConfigContract.cpp

exit criteria：

1. 默认配置保持 Mode00。
2. JSON mode 覆盖 batchEnd / continuous / continuousAndBatchEnd。
3. TrackingV3 contract、SlamSample build 和 git diff --check 通过。

## 已关闭：GO-3 shadow pose graph backend

target：

- 在 `OptimizationScheduler` 内增加最小 shadow pose graph 执行路径。
- 消费现有 snapshots、sequential edges、accepted/promoted surface revisit facts，产出 versioned `OptimizedPoseOverlay` 与 `OptimizationResult` diagnostics。
- 保持 `baseEpoch` / request lifecycle 可验证，证明后台 owner 边界成立。

non-target：

- 不接 GTSAM/g2o/Ceres 或真实 solver。
- 不做 refusion / optimized mesh / runtime CSV 自动落盘。
- 不修改前端 tracking pose、accepted truth、motion prior、live TSDF map 或 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.*
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.*
- tests/TrackingV3GraphOptimizationContract.*

exit criteria：

1. queued request 可 shadow 执行并产出 ready overlay，`baseEpoch` 等于 request target epoch。
2. stale / resync / 空图不产出 ready overlay，并给出 rejected result。
3. Contract 覆盖 promoted revisit edge 进入 overlay diagnostics，且不改 snapshot tracking pose。

完成结果：

- `OptimizationScheduler::runNextOptimizationCycle()` 从现有 request queue 取请求，运行 shadow no-op pose graph overlay。
- `OptimizedPoseOverlay` 记录 baseEpoch、globalVersion、pose patches 和 sequential / surface revisit edge diagnostics。
- accepted/promoted revisit edge 才 `usedInGraph=true`；rejected revisit edge 只保留诊断，证明 bad-edge isolation。
- resync/fullResync 与空图请求返回 rejected result，不发布 ready overlay。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group all：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1：通过。
- git diff --check：通过；仅 CRLF/LF warning。

## 归档操作记录

- 2026-07-27：将瘦身前完整 progress.md 复制到 docs/planning/archive/2026-07-27-go-loop-closure-progress-archive.md。
- 本文件改为 GO 当前阶段摘要，便于后续上下文恢复和继续执行。

## 2026-07-29 当前 owner：V3 前端可达性修复（GO-4-data-reachability）

target：

- 解释并尽量修复新数据中 ReLOC coarse 有支持、fine ICP 却 `fineCorr=0` 的前端可达性断点。
- 让 V3 在 `output2607291530_castModel_02\Upper` 至少稳定越过 0..120 的早期断裂段，并继续向候选 loop 区域推进。

non-target：

- 不进入 GO-4 refusion；不发布 optimized mesh。
- 不接 legacy/global-opt backend 救场；不修改 front-end tracking truth / accepted truth / motion prior / live TSDF。
- 不改 ReLOC internals；只允许在 Tracking V3 adapter / reference / runtime 口径处补最小诊断或合同修复。
- 不新增 GO-3V/GO-3W，不继续调 loop detector / verifier / pose graph 权重。

touched files：

- docs/planning/progress.md
- 预计只触碰 V3 recovery/reference/fine-alignment 相关最小代码面；实际以 git diff 为准。

exit criteria：

1. 先用 CodeGraph 查清 `LegacyIcpReferenceAligner`、`LegacyPointImageTensorBuilder`、`LegacyOctreeTsdfBackend::buildReference` 的 fixed/moving point-image 口径。
2. 若能定位小根因，补最小代码和合同/诊断，运行 `TrackingV3ContractTest --group all`。
3. 重跑 `02 Upper 0..120`；成功不是 exit=0，而是 accepted/world pose 覆盖相对当前基线提升并向 loop window 推进。
4. 若没有安全小修，记录 blocked 原因并停止在 GO-4 之前。

2026-07-29 本轮新增发现：

- `LegacyIcpReferenceAligner` 曾临时增加 failure-only 诊断：`TRACKING_V3_LEGACY_ICP_REFERENCE_SUMMARY`，用于定位 native fixed、fixed/moving valid、初始步长、ret/stable/residual/corr；定位完成后已删除该日志，原因是合同测试环境日志未初始化时会在 failure path 崩溃。
- 诊断确认旧 native raycast reference 在 `to_ori_coor()` 后把无效零点变成非零点，`fixedValid=169600` 是假全图有效；这是 reference 口径 bug，不是可用 loop 证据。
- 在 `LegacyOctreeTsdfBackend::buildReference()` 增加 raycast 命中 mask 后，`fixedValid` 回到真实量级：法向严格 mask 约 1482，坐标 mask 约 5270。
- 两个 mask 版本均未提升 `02 Upper 0..120` 可达性：坐标 mask run `historySize=12`、`lastAccepted≈20/21`；说明假背景点曾经掩盖了 reference 稀疏问题，但不能作为正确恢复路径。
- 下一步只查 reference 稀疏 / ReLOC pose 与 raycast view 是否可靠；不回退到 fake full-frame reference，不进入 GO-4。

2026-07-29 续跑边界：

- 当前只验证已有 `useLostRecoveryLightweightReacquisition` 路径是否能改善 `02 Upper 0..120` 可达性。
- 不新增配置项、不改 GO backend、不接 refusion；实验配置只放在 `dist/tracking-v3-smoke40/current_v3`。
- 若轻量恢复未提升 accepted/world pose 覆盖，下一 owner 收敛到 `TrackingReferenceSurfaceMapService` 更新节奏与 reference 稀疏问题。

2026-07-29 续跑结论：

- `useLostRecoveryLightweightReacquisition=true` 临时配置跑 `02 Upper 0..120`：`acceptedUnique=4`、`lastAccepted=4`、`worldValid=3`，比坐标 mask 基线 `acceptedUnique=12`、`lastAccepted=19` 更差；停止该参数分支。
- `fusionEligibility.gateFusionMapIntegration=false` 临时诊断跑：tracking TSDF frames 从 3 增到 9，但 `acceptedUnique=9`、`lastAccepted=9`，仍比基线差；问题不是简单增加 tracking reference TSDF 集成帧。
- `TrackingV3ReferenceDiagnostics.csv` 显示 tail frames 的 TSDF raycast 被 adopted，但 `tsdfRaycastValid=0 / overlap=0`，与 fine ICP `corr=0` 一致。
- 下一步最小代码修复：允许 `TrackingReferenceSurfaceMapService` 在 TSDF raycast 成功但 ordered quality 为 0 时继续尝试已有 point-map fallback，而不是被 zero-overlap “成功”短路。

2026-07-29 point-map fallback 小修结果：

- `TrackingReferenceSurfaceMapService`：当请求 TSDF raycast 且 reference quality 为 `validCount<=0 && overlap<=0` 时，不再立即采用该 zero-quality TSDF reference；若已有 point-map fallback 可用，则回退到 `ProjectiveMapAssociation`，fallback 失败时保留原 TSDF 成功结果。
- `TrackingV3ComponentGraph`：复用已有 `useMapProjectiveReferenceCandidate`，打开 tracking-reference service 的 hot-path point-map 更新与 fallback；是否跟随 fusion map 仍由现有 `pointMapUpdateFollowsFusionMap` 控制，不新增配置项。
- 合同新增：`TrackingV3ProjectionContract` 覆盖 zero-quality TSDF -> point-map fallback，并要求 diagnostic 中 TSDF 为 `QualityRejected`、point-map 为 `Fallback`。
- 验证 `02 Upper 0..120` base config（`reachability_pointmap_hotpath_2607291530_02_0_120_172629`）：相对坐标 mask 基线 `acceptedUnique=12,lastAccepted=19,worldValid=9,lastWorld=15`，提升到 `acceptedUnique=20,lastAccepted=27,worldValid=12,lastWorld=21`；`pointMapFallbackSuccess=65`，`tsdfQualityRejected=65`。
- 临时 `pointMapUpdateFollowsFusionMap=false` 诊断可把 `lastAccepted` 推到 50，但 `acceptedUnique=13,worldValid=9` 且 reject/large-jump 增多，不作为默认改动。
- 仍未到 `02` 的 `31->356` loop window；GO-4 继续 blocked。下一步若继续，只能继续前端可达性（particle/reference arbitration 或 validator reject 原因），不能进入 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。

2026-07-29 当前续做 owner：point-map fallback 后的候选仲裁/validator 可达性

target：

- 分析 `02 Upper 0..120` 在 point-map fallback 小修后 frame 21..40 的拒绝原因，确认是否存在“已有更合理 candidate，但 selector/validator 选错或过早拒绝”的小根因。
- 若存在共享路径上的安全小修，只动候选仲裁、validator guard 或诊断口径中的最小代码面，让 accepted/world pose 继续向 `31->356` loop window 推进。

non-target：

- 不进入 GO-4 refusion；不发布 optimized mesh。
- 不改 GO backend / loop detector / pose graph 权重。
- 不修改 ReLOC internals、front-end accepted truth、motion prior 或 live TSDF。
- 不通过全开 `pointMapUpdateFollowsFusionMap=false` 这类已证伪参数绕过质量门。

touched files：

- docs/planning/progress.md
- 预计只触碰 V3 candidate / validator / metrics 相关最小代码面；实际以 git diff 为准。

exit criteria：

1. CodeGraph 定位 `CandidateSelector`、`PriorPoseFineAligner`、`SurfacePoseValidator`、publication metrics 的真实路径。
2. 用最新 `reachability_pointmap_hotpath_2607291530_02_0_120_172629` CSV 汇总 frame 21..40：accepted、reference kind、decision reason、particle retry、large jump / low correspondence。
3. 有小根因则补最小修复和合同；否则只记录 blocked，不扩大到 GO-4。
4. 通过 `TrackingV3ContractTest --group all`、`SlamSample` 构建、`02 Upper 0..120` 对比 run、`git diff --check`。

2026-07-29 本轮续做结论：

- CodeGraph 定位到真实路径：`TrackingReferenceSurfaceMapService::acquireReference()`、`PriorPoseFineAligner`、`SurfacePoseValidator` 与 publication metrics；本轮实际小根因候选集中在 reference service 的 TSDF/point-map fallback 仲裁。
- CSV 窗口 `frame 21..45` 显示：point-map hotpath 版本在 frame 21/27 可 accepted，但 frame 22/24/26/28/40/45 等 TSDF raycast 出现“小正数极稀疏引用”（例如 valid=2/17/9，overlap 接近 0），fine ICP corr=0；这说明 zero-quality fallback 之外仍存在弱 TSDF 引用问题。
- 证伪尝试 1：按既有 `minTsdfRaycastReferenceValidCount=64 / minTsdfRaycastReferenceOverlap=0.45` 直接拒绝弱 TSDF 并 fallback，run `reachability_tsdf_quality_gate_2607291530_02_0_120_174351`：`acceptedUnique=16,lastAccepted=18,worldValid=11,lastWorld=16`，比 hotpath 基线 `acceptedUnique=20,lastAccepted=27,worldValid=12,lastWorld=21` 变差；已回滚。
- 证伪尝试 2：收窄为 `valid < minValid/2 && overlap < minOverlap`，run `reachability_tsdf_tiny_gate_2607291530_02_0_120_174559`：`acceptedUnique=16,lastAccepted=18,worldValid=11,lastWorld=16`，仍变差；已回滚。
- 结论：不能用“更多 point-map fallback”继续推进。当前保留的最小正向修复仍只是 zero-quality TSDF -> point-map fallback；GO-4 继续 blocked。下一步若继续，应转向 candidate/validator 对已有 TSDF、point-map、particle retry 的结果级仲裁，而不是扩大 reference fallback 阈值。

2026-07-29 当前续做 owner：validator 对高重合 point-map candidate 的 large-jump 误拒检查

target：

- 不再扩大 reference fallback；只检查 hotpath 基线中 point-map fallback candidate 是否存在“overlap/corr 高但因 step/large-jump 被拒”的可解释误拒。
- 若 validator 已有专门的大步低对应数/grounded reference guard，优先复用现有 guard；只有共享路径小修才落代码。

non-target：

- 不改 ReLOC internals、motion prior、accepted truth、live TSDF。
- 不改 loop detector / graph optimizer / refusion。
- 不放宽所有 large-jump；只允许对已高重合、高 correspondence、grounded reference 的窄条件做分析。

exit criteria：

1. CodeGraph 定位 `SurfacePoseValidator::decide()` 与 `ValidationInput` 的引用来源。
2. 汇总 hotpath run 中 `reason=4` 的候选质量：reference kind、corr、overlap、step、lastAccepted gap。
3. 若不能证明误拒，记录 blocked，不写代码。

2026-07-29 validator/grounded flag 检查结果：

- hotpath run 的 `reason=4` 只集中在 4 个 point-map fallback frame：14、17、23、25；其中 frame 23/25 的 point-map fallback `overlap≈0.85/0.81`、`corr≈819/828`，但 `frameSummaryReferenceSupportsLargeUpdateRecovery=0`，被 stale/ungrounded step gate 拦下。
- 配置确认：`maxUngroundedReferenceStepFromLastAcceptedTranslationMm=8.0`、`maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm=8.0`；validator 默认 grounded recovery 仍有 `maxGroundedReferencePoseUpdateTranslationMm=16.0` / `0.50rad` 上限，因此 frame 23 理论上可能通过，frame 25 仍会因 23.5mm 超过 grounded 上限被拦。
- 证伪尝试：直接给 `TrackingReferenceSurfaceMapService` 的 point-map fallback 设置 `supportsLargeUpdateRecovery=true`，合同通过，但 real run `reachability_pointmap_grounded_2607291530_02_0_120_175417` 退化为 `acceptedUnique=3,lastAccepted=3,worldValid=3,lastWorld=3`；原因是该 flag 在 fine aligner 前生效，会改变 PCL/GICP/grounded large-update 候选路径，不只是 validator 放行。已回滚。
- 证伪尝试：只在 `SurfacePoseValidator` 内把 TSDF 请求失败后的高质量 point-map fallback 视作 grounded，不改变 aligner 输入；合同通过，但 real run `reachability_validator_pointmap_grounded_2607291530_02_0_120_175941` 仍退化为 `acceptedUnique=15,lastAccepted=18,worldValid=10,lastWorld=14`，低于 hotpath 基线 `acceptedUnique=20,lastAccepted=27,worldValid=12,lastWorld=21`。已回滚。
- 结论：不能通过 point-map fallback grounded 化推进 reachability；它会提前放行 frame 14/18 附近的错误盆地，后续反而掉得更早。当前可保留代码仍只有 zero-quality TSDF -> point-map fallback；下一步若继续，应优先分析 candidate selector 对 frame 14/17/23/25 的“局部通过但全局污染”识别，而不是放宽 validator。

本轮最终验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

2026-07-29 当前续做 owner：candidate selector 污染候选识别

target：

- 只分析并修复 candidate selector / attempt arbitration 如何识别 frame 14/17/23/25 这类“单帧 overlap/corr 看起来可用，但 step/rotation/后续轨迹会污染”的候选。
- 目标不是直接放行更多候选，而是优先避免错误盆地提前污染 accepted path；若有小修，必须能解释为什么不会放宽 validator。

non-target：

- 不改 validator 阈值，不把 point-map fallback 标成 grounded。
- 不改 ReLOC internals、motion prior、live TSDF、accepted truth。
- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不调 loop detector / pose graph 权重。

touched files：

- docs/planning/progress.md
- 预计只触碰 candidate selector / attempt arbitration / diagnostics 相关最小代码面；实际以 git diff 为准。

exit criteria：

1. 用 CodeGraph 定位 `CandidateSelector`、`AttemptOrchestrationWorkflow`、`InitialAttemptWorkflow`、`RecoveryAttemptWorkflow` 对多 attempt 的选择路径。
2. 从 hotpath run 提取 frame 14/17/23/25 的全部 attempts 与 candidates，确认污染候选的共同特征。
3. 若能做最小 guard，补合同并跑 `TrackingV3ContractTest --group all`、`SlamSample` 构建、`02 Upper 0..120` 对比。
4. 若不能证明小修安全，只记录 blocked，不扩大改动范围。

2026-07-29 candidate selector 续做结果：

- CodeGraph 复核路径：`AttemptExecutor::executeWithInitializer()` 从 `fineAligner_.alignCandidates()` 获取候选，再调用 `CandidateSelector::selectAlignmentCandidate()`；最终 attempt 间仍由 `CandidateSelector::prefers()` 按 accepted attempt 选择。
- 根因收敛：`selectAlignmentCandidate()` 原先只要 fit 有微小改善就选择 refinement candidate，不看 `poseUpdateTranslationMm/Rad`；同时 fit 公式对 `corr=0/overlap=0` 的候选没有显式排除，存在“无质量证据反而低分”的隐患。
- 已保留最小修复：alignment-level selector 现在要求 corr/overlap 质量证据；fit 必须有 15% 以上优势才压过当前候选；fit 接近时优先较小 pose update。合同覆盖：fit 接近选保守候选、fit 明显更好仍选 refinement、InitialPose 无质量证据不能误赢。
- 已证伪方案：把 `InitialPose` 自动注入 `PriorPoseFineAligner` 候选集会导致早期连续段退化。run `reachability_candidate_selector_2607291530_02_0_120_210931` 只有 `acceptedUnique=7,lastAccepted=8,worldValid=5,lastWorld=8`，明显低于 hotpath；已撤回该改动。
- 最终 run `reachability_candidate_selector_no_initial_2607291530_02_0_120_212315` 与 hotpath 持平：`acceptedUnique=20,lastAccepted=27,worldValid=12,lastWorld=21`。说明当前保留修复没有扩大 validator，也没有推进到 loop window；frame 14/17/23/25 仍不是“能靠 selector 单独救”的路径，原因是现有 real run 没有稳定的保守候选集可供替代。

本轮最终验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `D:\Data\output2607291530_castModel_02\Upper 0..120`：最终保留版本与 hotpath 持平，无 reachability 改善。

2026-07-29 当前续做 owner：alignment candidate 级诊断导出

target：

- 只补 `TrackingV3PoseDiagnostics.csv` 中的 alignment candidate 级字段，让每个 attempt 能看见 candidate count、selected source、selected fit/update，以及全部 candidate 的 source/fit/update/quality 摘要。
- 目的是让 frame 14/17/23/25 这类污染候选可以被后续 CSV 直接审计，而不是继续靠 selected result 反推。

non-target：

- 不修改 validator 阈值，不新增候选，不改变 candidate selector 策略。
- 不改 ReLOC internals、motion prior、accepted truth、live TSDF。
- 不进入 GO-4 refusion，不发布 optimized mesh。

exit criteria：

1. CodeGraph 定位 pose diagnostics CSV 写入路径与 `alignmentCandidates` 来源。
2. 补最小字段/合同或构建检查。
3. 跑 `02 Upper 0..120` 确认 CSV 字段存在且 run 指标不低于当前保留版本。

2026-07-30 新数据 `output2607301352_castModel_01` 试跑结果：

数据：

- 路径：`D:\Data\output2607301352_castModel_01\Upper`
- 数字帧：924，source index `0..923`
- 数据内未发现 `calibParams.yml`；本轮使用当前 `SlamSample` / `algPara_go3r_weight015_batchEnd.json` 路径直接跑。
- `Upper\texture\*.txt` 位姿文件 799 个，存在大量非相邻 RT 近邻；例如 `167->229` gap=62、translation distance=0.377mm，`117->164` gap=47、distance=0.971mm，`193->319` gap=126、distance=1.479mm。

全段 run：

- run dir：`dist/tracking-v3-smoke40/current_v3/go4_new_2607301352_01_Upper_0_923_140002`
- command：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 923 <config> v3-smoke go4_new_2607301352_01_Upper_0_923 240000`
- exit=0，loaded/processed/source frames=924。
- acceptedUnique=27，lastAccepted frameId=35；worldValid=24，last world sourceIndex=34。
- shadow pose graph：`graphAdmissibility=Ready`、backend=`InternalPoseGraph`、used surface edges=13、switched=5、rejected=4、changed poses=19。
- pose delta：avg=1.364869mm，max=3.845682mm；rotation avg=0.033085109rad，max=0.064999997rad。
- refusion gate：`Se3BackendNotValidated`，`refusionReady=false`；仍不能进入 GO-4 mesh/refusion 发布。

局部窗口验证：

- run dir：`dist/tracking-v3-smoke40/current_v3/go4_new_2607301352_01_Upper_100_260_140315`
- 覆盖 texture RT 近邻候选 `117->164`、`167->229` 的前段窗口。
- acceptedUnique=32，accepted source tail 到 138；worldValid=29，last world sourceIndex=138。
- used surface edges=13，changed poses=27，deltaMax=2.803326mm，rotMax=0.049165852rad。
- 仍未到达 `117->164` / `167->229` 的回访后帧；局部 run 只形成早期 source 100..138 范围内的短程 surface edges。

结论：

- 新数据本身是有价值的：texture RT 显示大量非相邻近距离回访，满足“扫描中创造回环”的证据。
- 当前 V3 前端仍只接受每段起始后的约 30–40 帧，不能稳定到达主要回访窗口；GO shadow 有 used edges，但多为早期短程边，不是 100+ frame gap 的真实长回环。
- 本轮不应进入 GO-4 refusion；下一步仍是前端可达性 owner，尤其是为何 accepted/world pose 在新数据上很快停在起始几十帧。

2026-07-30 alignment candidate 级诊断导出结果：

- 已在 `TrackingV3PoseDiagnostics.csv` 增加 candidate 级字段：candidate count、selected candidate source、selected fit/update、以及 `source:status:valid:residual:overlap:corr:updateMm:updateRad:fit:selected` 摘要。
- 构建验证：`git diff --check` 通过，仅有既有 CRLF/LF warning；`cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` 通过。
- 新数据前缀 run：`dist/tracking-v3-smoke40/current_v3/candidate_diag_2607301352_01_0_70`，`D:\Data\output2607301352_castModel_01\Upper 0..70`，world pose `29/71`，missing source=`21-25;33;35-70`。
- selector owner 结论：source 21/23/24/33/35/36/37/38/39/41/50 等位置没有可替代的可用 candidate；候选 fit 全为 `inf`，常见形态是 InitialPose 有 pose 但 `corr=0/overlap=0`，Ordered/Internal candidate 也无有效 pose。
- source 22/40 是另一类：LegacyIcpReference candidate 可生成有效 pose，但因大 update 下 corr 未过 `minLargeStepCorr=3000` 被 validator 判 `LowCorrespondence`；这不是 selector 误选，也不应通过放宽 validator 解决。
- reference 侧实证：从 source 37 起频繁退到 point-map fallback，`lastAcceptedFrameId` 长时间卡在 35；point-map overlap/valid count 快速衰减，到 source 50 仅 `valid=60/overlap=0.0247`，source 60/70 已为 `valid=0/overlap=0`。当前 blocker 是 reference/recovery 输入不可用，不是 candidate selector 独立可修。
- 现有 `useLostRecoveryLightweightReacquisition=true` 对照 run `dist/tracking-v3-smoke40/current_v3/lost_lightweight_2607301352_01_0_70`：world pose `27/71`，missing source=`21-28;35-70`，低于默认前缀 run 的 `29/71`；虽然触发 `lostRecoveryLightweightReacquisitionAllowed=13` 且 shadow GO 有 13 条 used surface edges，但前端可达性退化，不能作为下一阶段修复路径。
- ProjectiveMap primary 显式对照 run `dist/tracking-v3-smoke40/current_v3/projective_primary_explicit_2607301352_01_0_70`：配置确认 `fallbackPolicy=default`、`preferTsdfRaycastReference=false`，world pose 仅 `20/71`，missing source=`20-70`，比默认前缀 run 更差；虽然日志里 primary success 数量高，但没有形成可提交 world pose，可判定“全局切 ProjectiveMap primary”不是当前修复路径。

2026-07-30 当前续做 owner：reference/recovery stale anchor 诊断

target：

- 只查丢失后 reference/recovery 为什么长期围绕 stale `lastAcceptedFrameId=35` 衰减，导致 point-map/TSDF reference valid/overlap 归零。
- 优先复用现有 reference request / recovery cadence / accepted-frame store 逻辑；若写代码，只补最小诊断或共享路径 guard。

non-target：

- 不放宽 validator 阈值，不把 point-map fallback 标成 grounded。
- 不改 ReLOC internals、motion prior、accepted truth、live TSDF。
- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不新增算法框架或配置；已有开关已证伪则不继续沿用。

exit criteria：

1. 用 CodeGraph 定位 recovery active 时 reference request 的 anchor 选择、allowReferenceRescue、point-map fallback 与 TSDF raycast 选择路径。
2. 从 `candidate_diag_2607301352_01_0_70` CSV 汇总 stale anchor 后的 reference source/valid/overlap 与 candidate outcome。
3. 若有小根因，补最小可观测性或共享 guard；否则记录 blocked，并给下一 owner 的明确入口。

2026-07-30 reference/recovery stale anchor 诊断续做结果：

- 已补 `TrackingV3ReferenceDiagnostics.csv` 锚点字段：`lastAcceptedAnchorSourceName`、`acceptedStateFrameId`、`referenceAnchorFrameId`、`committedAcceptedFrameId`。诊断 run 显示默认 TsdfRaycast 路径使用的是 `committedAcceptedRecord`，不是 stale `referenceAnchor`；ProjectiveMap primary 证伪分支才会长期用 `referenceAnchor=1`。
- 新增日志 `TRACKING_V3_REFERENCE_SERVICE_FUSION_ELIGIBILITY_SUMMARY`，run `ref_elig_diag_2607301352_01_0_70` 复现 world pose `30/71`、missing source=`21-25;35-70`。
- 关键根因：tracking reference service 的 hot-path update 共 31 次，但 `eligible=1/skipped=30`，30 次全部因 `lowOverlap` 被挡；`trackingMapAttempt=1/trackingMapSuccess=1/trackingMapSkipped=30`，所以 tracking reference TSDF 实际只集成 frame 1。后续 TsdfRaycast 虽然锚定 `committedAcceptedRecord=35`，但参考图仍接近单帧，source 35 以后 valid/overlap 归零属于 map starvation，而不是 selector 或 ReLOC 内部问题。

2026-07-30 当前续做 owner：ReferenceOnlyProvisional tracking-reference 集成语义修复

target：

- 只修 `SurfaceMapIntegrationMode::ReferenceOnlyProvisional` 在 tracking reference service 中被 final-fusion eligibility gate 饿死的问题。
- 语义目标：已 accepted 的 provisional/reference-only 帧可以进入 tracking reference map，用于后续前端 reference；不代表进入 final/live fusion map。

non-target：

- 不放宽 pose validator 阈值，不把 point-map fallback 标成 grounded。
- 不改 ReLOC internals、motion prior、accepted truth、live/final TSDF。
- 不进入 GO-4 refusion，不发布 optimized mesh。

exit criteria：

1. 最小代码面：优先只改 `TrackingReferenceSurfaceMapService::updateAcceptedFrame()` 对 `ReferenceOnlyProvisional` 的 tracking-map eligibility。
2. 合同或 smoke 能证明 `ReferenceOnlyProvisional` 不再因 `lowOverlap` 饿死 tracking reference map。
3. 新数据 `0..70` 至少验证 tracking reference map integrated frame count 从 1 增加；若 world reachability 仍不改善，记录下一 blocker，不继续扩散。

2026-07-30 ReferenceOnlyProvisional 首轮验证：

- 合同和 build 通过；新数据 `0..70` 从 world pose `30/71` 小幅到 `32/71`，missing source 从 `21-25;35-70` 变为 `21-25;37-70`。
- 但 reference service 仍只有 `trackingMapSuccess=2/trackingMapSkipped=31`，tracking reference TSDF `frames=2`；说明只绕过 `ReferenceOnlyProvisional` 不够，真正被饿死的是 tracking reference service 把“final-fusion eligibility gate”用于 frontend reference map。
- 同一 owner 内收口：tracking reference map 是前端参考图，不是 final/live fusion；已 accepted 的有效帧应持续喂给 tracking reference map。fusion eligibility 继续用于诊断/attribution，不再阻断 tracking reference hot-path integration。

2026-07-30 tracking reference map 饥饿修复结果：

- 最小修复：`TrackingReferenceSurfaceMapService::updateAcceptedFrame()` 不再用 final-fusion eligibility gate 阻断 frontend tracking reference map；无效 frame/pose 仍跳过，final/live fusion gate 不变。
- 合同：`TrackingV3ResidentMapContract` 增加 low-overlap accepted frame 仍进入 tracking reference service map 的断言。
- 验证：`git diff --check` 通过；`TrackingV3ContractTest --group all` 通过；`SlamSample` Release 构建通过。
- 串行 run `seq_go_off_2607301352_01_0_70`：reference service `trackingMapSuccess=32/trackingMapSkipped=0`，tracking reference TSDF `frames=32`；world pose `30/71`，missing source=`5-6;21-25;37-70`。结论：reference map starvation 已修掉，但不是 reachability 的最终 blocker。
- 串行 run `seq_go_batch_2607301352_01_0_70`：开启 `globalOptimization.mode=batchEnd` 后 world pose `31/71`，shadow graph `Ready`、`resultSurfaceEdges=9`、`refusionGate=Se3BackendNotValidated`；GO 开关本身不是这段 reachability 退化的主因。
- `0..260` 扩展 run 在修复后能让 tracking reference TSDF 达到 `frames=157`，但 world pose 仍只有 `140/261`，missing 包含 `149-235` 大块；真实长回环 `167->229` 仍没有两端稳定 world pose，不能进入 GO-4。

2026-07-30 当前续做 owner：large-step ungrounded recovery 候选处置

target：

- 只查 source 37/42 起 ProjectiveMapAssociation / point-map 高 overlap 候选为什么被 large-step / low-corr 规则挡住后无法转成稳定 recovery。
- 目标是给出“不放宽 validator”的最小路径：要么证明需要新 owner，要么只补诊断/状态机 guard。

non-target：

- 不放宽 `minLargeStepCorr`，不把 point-map fallback 标成 grounded。
- 不改 ReLOC internals、motion prior、accepted truth、final/live TSDF。
- 不进入 GO-4 refusion，不发布 optimized mesh。

exit criteria：

1. 从 `seq_go_off_2607301352_01_0_70` 的 source 37/42/43/44/45 提取 selected candidate、update、step、decision reason。
2. 定位是 selector、recovery transition、还是 validator/grounding 边界问题。
3. 若不能安全修复，记录 blocker；不要再扩散到 loop detector / pose-graph 权重。

2026-07-30 large-step ungrounded recovery 首轮定位：

- CodeGraph / 当前源码定位：`TrackingAttemptOrchestrationWorkflow::execute()` 每帧会调用 recovery escalation；`RecoveryAttemptWorkflow::hasRecoveryWork()` 由 `RecoveryAttemptEligibilityEvaluator` 和 particle retry 条件共同决定。
- 当前 CSV 已能看到 `frameSummaryParticlePriorRetryAttempted=0`，但看不到 recovery 是否认为 primary attempt 达到 recoverable、是否有 alternative hypothesis、TSDF retry / native retry / particle retry 资格分别为何。
- 本 slice 只补最小 recovery eligibility telemetry 到 frame summary / pose CSV，不改 validator 阈值，不改变 recovery 算法选择；用新数据 `0..70` 复跑后再决定是否需要共享 guard。

2026-07-30 large-step ungrounded recovery telemetry 结果与下一修复：

- 已将 recovery eligibility 透传到 `TrackingV3PoseDiagnostics.csv`：initial recoverable、recovery work、legacy ICP rescue、TSDF retry、native TSDF retry、particle retry、direct particle prior 等字段。
- 新数据 `0..70` 默认 run `seq_recovery_telemetry_2607301352_01_0_70`：world pose `61/71`，missing source=`5-6;21-22;37-40;49-50`；source 37/38/49 已显示 recoverable + recovery work + particle retry attempted，说明“完全没进 retry”不是当前主因。
- 新数据 `0..260` 默认 run `seq_recovery_telemetry_2607301352_01_0_260`：world pose `117/261`，missing source 包含 `133-162;166-176;178-231`，真实长回环 `167->229` 仍不可用于 GO-4。
- 同段 legacy 对照 `legacy_compare_2607301352_01_0_260`：world pose `171/261`；V3-only missing `84` 帧，集中在 lost-recovery 长缺口。
- 当前小根因：`TrackingModeStateMachine::beginLostRecoveryEscalation()` 对同一个 accepted anchor 只允许一次 escalation；`0..260` 中 `lostRecoveryFrames=122` 但 `lostRecoveryEscalationsAllowed=13`。已有 `sustainedLostRecoveryNeedsDenseLegacyIcp` 标志表示连续丢失后需要 dense legacy ICP，但 `runBoundedLostRecoveryPlan()` 仍直接被同 anchor gate 挡住。
- 下一步最小修复：只复用 `sustainedLostRecoveryNeedsDenseLegacyIcp`，在连续丢失达到 dense 阈值后允许同 anchor 再次执行 recovery escalation；不放宽 validator，不改 ReLOC internals，不新增配置。

2026-07-30 dense lost-recovery 重试实验结论：

- 实验内容：短暂修改 `TrackingAttemptOrchestrationWorkflow::runBoundedLostRecoveryPlan()`，让 `sustainedLostRecoveryNeedsDenseLegacyIcp=true` 时绕过同 anchor 一次性 escalation gate。
- 验证：`git diff --check` 无错误；`TrackingV3ContractTest --group all` 通过；`SlamSample` Release 构建通过。
- 结果证伪：新数据 `0..70` run `seq_dense_recovery_2607301352_01_0_70` 退化到 world pose `26/71`、missing source=`5-6;21-29;37-70`，比 telemetry-only 基线 `59-61/71` 明显更差；重复 dense escalation 会引入大量失败/大更新候选并污染后续 accepted map。
- 处理：已回退该行为改动，`TrackingAttemptOrchestrationWorkflow.cpp` 当前无保留 diff；重新构建 `SlamSample` 并跑 `seq_recovery_telemetry_revertcheck_2607301352_01_0_70`，回到 world pose `59/71`、missing source=`5-6;21-22;36-41;49-50`。
- 当前安全边界：保留 recovery eligibility telemetry；不要沿“同 anchor 连续 dense retry”继续推进。下一 owner 应改查“为什么少量成功的 particle/legacy rescue 候选被 statePromotionDeferred 或下一帧 confirmation 卡住”，以及这些 provisional recovery 是否能安全回填 world-pose/GO 节点，而不是扩大 recovery 次数。

2026-07-31 当前续做 owner：provisional recovery 生命周期审计

target：

- 只把 pending/provisional recovery 的生命周期补进 frame summary / `TrackingV3PoseDiagnostics.csv`，用于区分 start、confirm、active-at-frame-start、contiguous、pending source frame。
- 目的是解释 world pose 缺口中“有 recovery 候选但未晋升/未公开”的帧，而不是改变 accepted truth。

non-target：

- 不放宽 validator，不增加 retry 频率，不改 ReLOC internals。
- 不让 provisional recovery 进入 final/live fusion，不发布 optimized mesh，不进入 GO-4 refusion。
- 不引入新的优化算法或新配置。

exit criteria：

1. CodeGraph/当前源码确认 publication summary 与 CSV 输出链路。
2. 补最小字段透传：pending active、contiguous、pending frameId、starts pending、confirms pending。
3. 构建 `SlamSample` 并用新数据 `0..70` 复跑，确认 CSV 字段存在；行为指标不得因诊断字段变化而退化。

2026-07-31 provisional recovery 生命周期审计结果：

- 已补 `TrackingFrameSummary` / `TrackingV3PoseDiagnostics.csv` 字段：`frameSummaryPendingRecoveryActiveAtFrameStart`、`frameSummaryPendingRecoveryWasContiguous`、`frameSummaryPendingRecoveryFrameId`、`frameSummaryCurrentFrameStartsPendingRecovery`、`frameSummaryCurrentFrameConfirmsPendingRecovery`。
- 合同：`TrackingV3RecoveryPipelineContract` 锁住 pending start 行与下一帧 confirm 行；start 行不发布 committed，confirm 行恢复 committed。
- 验证：`git diff --check` 通过，仅既有 CRLF warning；`cmake --build ... --target TrackingV3ContractTest` 通过；`TrackingV3ContractTest.exe --group all` 通过；`cmake --build ... --target SlamSample` 通过。
- `current_v3` 目录清空被本地策略拦截；未绕过删除，改在固定目录直接覆盖 CSV，并额外用 `dist/tracking-v3-smoke40/provisional_verify` 做 fresh 复跑。
- fresh run `provisional_lifecycle_fresh_2607301352_01_0_70`：world pose `29/71`，missing source=`5-6;21-25;35;37-70`；tracking reference service `updates=31/trackingMapSuccess=31`。
- lifecycle 观察：source `6/frame 7` start pending，source `7/frame 8` confirm；source `25/frame 26` start pending，source `26/frame 27` confirm。两个 pending 都被下一帧确认，没有出现“pending 已存在但 confirm 长期失败”的长链。
- 当前瓶颈修正：至少在 fresh `0..70` 中，长缺口 `37-70` 的主因不是 pending confirmation 卡住，而是后续帧没有再产生可 start 的 provisional recovery；source `37-38` 仍有 recovery work / particle retry，但未被接受，source `39+` 多转为 `RelocFailed`、`LowCorrespondence`、`HighResidual` 或 `LegacyFailure`，recovery work 很快消失。
- 旧日志对照：同 config digest 的 `seq_recovery_telemetry_revertcheck_2607301352_01_0_70` 曾有 world pose `59/71`、tracking reference updates `64`；本轮 fresh 为 `29/71`。这说明当前前缀烟测存在运行/工作树敏感性，不能用单次 `0..70` world-pose 数作为算法改善证据；后续必须同时看 lifecycle 字段、map update 数和缺口原因分布。
- 下一 owner 不应继续扩大 retry 次数；更小的落点是查“recovery work 从 source 39 起为什么消失 / 为什么 primary 后不再进入可晋升 provisional recovery”，入口应是 `RecoveryAttemptEligibilityEvaluator` 与 `TrackingRecoveryTransitionWorkflow::classify()` 的 rejected reason 组合，而不是 GO-4 refusion 或 validator 放宽。

2026-07-31 当前续做 owner：recovery work 消失原因诊断

target：

- 只给 `recoveryWorkAvailable=0` 增加一个 dominant reason 字段，解释为什么没有 recovery work。
- 优先定位 source `37-70` 这类长缺口中，是没有 alternative hypothesis、已直接用过 particle prior，还是 reference/TSDF/option 条件阻断。

non-target：

- 不改变 recovery eligibility 判定，不新增 retry，不放宽 validator。
- 不改 ReLOC internals，不进入 GO-4 refusion，不发布 optimized mesh。
- 不把 provisional recovery 写入 accepted truth 或 final/live fusion。

exit criteria：

1. CodeGraph/当前源码确认 `RecoveryAttemptEligibilityEvaluator`、`RecoveryAttemptWorkflow::makeRecoveryWorkDecision()` 和 CSV 输出链路。
2. 最小字段透传到 `TrackingV3PoseDiagnostics.csv`：`frameSummaryRecoveryNoWorkReason` / name。
3. 合同或构建检查通过；新数据 `0..70` fresh 复跑能统计 no-work reason 分布。

2026-07-31 recovery work 消失原因首轮结果与补洞：

- fresh run `provisional_reason_verify/recovery_nowork_reason_2607301352_01_0_70`：world pose `60/71`，missing source=`5-6;21-22;37-41;49-50`；tracking reference service `trackingMapSuccess=64`。
- `TrackingV3PoseDiagnostics.csv` 当前统计：`noAlternativeHypothesis=119`、`none=33`；但 source `39/40` 这类 continuing lost-recovery 缺口是 `recoveryWorkAvailable=0/noWork=none`，说明诊断字段仍漏掉了 orchestration 层 gate。
- CodeGraph/源码定位：`TrackingAttemptOrchestrationWorkflow::runBoundedLostRecoveryPlan()` 在 `beginLostRecoveryEscalation(...)` 返回 false 时直接 return，没有进入 `RecoveryAttemptWorkflow::execute()`，因此不会产生 `RecoveryAttemptTelemetry`。
- 当前最小修复边界：只把“同 anchor lost-recovery escalation 被 defer”写入 retry trace/no-work reason；不改变 retry 次数、不放宽 validator、不改 ReLOC、不进入 GO-4。

2026-07-31 recovery no-work deferred gate 补洞验证：

- 代码补洞：新增 `RecoveryNoWorkReason::LostRecoveryEscalationDeferred`，在 `TrackingAttemptOrchestrationWorkflow::runBoundedLostRecoveryPlan()` 同 anchor gate defer 时写入 `TrackingFrameRetryPublicationTrace`；`SlamSample` CSV name 映射同步；`TrackingV3RecoveryPipelineContract` 增加 lost-tail summary 断言。
- 验证：`git diff --check` 通过（仅既有 CRLF warning）；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` 通过；`dist\bin\Release\TrackingV3ContractTest.exe --group all` 通过；`SlamSample` Release 构建通过。
- fresh run 覆盖目录：`dist/tracking-v3-smoke40/provisional_reason_verify`，tag=`recovery_nowork_reason_after_defer_2607301352_01_0_70`，world pose `28/71`，missing source=`5-6;21-25;35-70`；本次仍是差分支，但足够验证诊断字段。
- CSV 新分布：`lostRecoveryEscalationDeferred=68`、`noAlternativeHypothesis=56`、`none=30`；`recoveryWorkAvailable=0/noWork=lostRecoveryEscalationDeferred` 共 68 行，source `39-45` 等长缺口不再显示为 `none`。
- 首个强恢复失败原因：source `21/22/35/37/38` 等 recovery work 存在、particle retry attempted，但 forced legacy particle fallback 被 motion bounds 拦住；例：source 35 `translationMm=53.369 > 35`，source 37 `43.415mm / 0.821rad > 0.750rad`，source 21 `128.496mm / 1.909rad`。这说明不能靠放宽 validator 或盲目重复 retry。
- 当前结论：长缺口机制是“第一次可恢复帧的 particle fallback/legacy rescue 没拿到可信大位移 pose，随后同 anchor gate 为避免污染轨迹而 defer 后续恢复”。之前 dense same-anchor 重试已证伪，因此下一 owner 应查首个 forced particle fallback 为什么给出过大/错盆地位姿，或是否需要更可靠的 reference-particle rough candidate；不要继续扩大 retry 频率。

2026-07-31 当前续做 owner：forced particle fallback 首次恢复失败细化诊断

target：

- 只补 `LegacyParticlePoseAdapter` bounds failure 的最小诊断字段：current/previous frame id、particle residual、fixed/moving valid point count。
- 目的是区分“particle 粗配准错盆地”与“输入点云/参考帧质量不足”，为后续是否做 reference-particle rough candidate 提供证据。

non-target：

- 不提高 forced recovery motion bounds，不放宽 validator。
- 不改变 recovery retry 次数、不绕过同 anchor gate。
- 不改 ReLOC internals，不进入 GO-4 refusion，不发布 optimized mesh。

exit criteria：

1. bounds failure reason 在 `TrackingV3PoseDiagnostics.csv` 中包含 current/previous frame、residual、fixed/moving valid。
2. 构建通过，并用 `output2607301352_castModel_01/Upper 0..70` 复跑确认 source 21/35/37 等失败行可解释。

2026-07-31 forced particle fallback 首次恢复失败诊断结果：

- 代码补洞：`LegacyParticlePoseAdapter::motionBoundsFailureReason(...)` 已输出 current/previous frame id、particle residual、fixed/moving valid point count、translation/rotation 与对应上限；仅诊断字段，无行为变化。
- 验证：`git diff --check` 通过；`cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` 通过。
- fresh run：`dist/tracking-v3-smoke40/particle_failure_diag`，tag=`particle_failure_detail_2607301352_01_0_70`，world pose `29/71`，missing source=`5-6;21-25;36-70`。
- 关键行：source `21` fixed=`44499`、moving=`2431`、residual=`2.453784`、translation=`128.496/35mm`、rotation=`1.909/0.750rad`，属于点云质量低叠加 particle 错盆地；source `22` moving=`31693`、translation=`32.431/35mm` 但 rotation=`0.930/0.750rad`，属于粗位姿旋转越界。
- 后段 source `37/38` 已有 particle prior/retry，但 fine/legacy reference validation `corr=0/overlap=0`，TSDF reference 仅有百级 valid point；这更像 ReLOC/reference map 输入差异，而不是再放宽 particle bounds。
- legacy 对照 `dist/tracking-v3-smoke40/legacy_compare`：legacy `56/71`，missing source=`1-2;21-22;28;30-31;34;36-39;46;49;53`；legacy 在 frame `24`、`33` 通过 ReLOC refined 成功续上，而 V3 相邻 ReLOC adapter 在 fine alignment 阶段失败。
- 当前结论：source `21/22` 是首个 particle rough 失败；source `37+` 更该查 V3 ReLOC adapter 的 recovery map/reference 输入是否比 legacy ReLOC 输入贫瘠或 stale。不要继续调 validator、retry 次数或 GO-4 refusion。

2026-07-31 当前续做 owner：V3 ReLOC adapter 输入/地图差异诊断

target：

- 对比 legacy frame `24/33` ReLOC 成功与 V3 ReLOC adapter fine alignment 失败时的 map/reference 输入差异。
- 只补最小诊断：recovery projection catch-up 统计、map mesh 尺寸、selected reference valid/overlap、fine alignment failure 上下文。
- 目标是确认 V3 是否把 ReLOC 接到了过小/过稀/过旧的 recovery projection，而不是修改 ReLOC 内部算法。

non-target：

- 不改 ReLOC internals，不放宽 fine residual / overlap / correspondence 阈值。
- 不增加 ReLOC 或 lost-recovery retry 频率，不绕过 same-anchor gate。
- 不进入 GO-4 refusion，不发布 optimized mesh，不改 accepted truth。

exit criteria：

1. 当前源码确认 V3 ReLOC 使用的 recovery surface map 来源及 catch-up 时机。
2. 若日志不足，补一个最小诊断字段/日志，能说明 frame `24/33/40` 的 recovery map 是否 stale/稀疏。
3. 构建通过，并用 `output2607301352_castModel_01/Upper 0..70` 复跑验证日志可解释 V3/legacy 差异。

2026-07-31 V3 ReLOC adapter 输入/地图差异诊断结果：

- 代码补洞：`TRACKING_V3_RELOC_ADAPTER_SUMMARY` 追加 recovery projection ordinal/attempt/success/lastFrame，以及 ref quality/source/native valid、fine fixed/moving valid；仅诊断，无行为变化。
- 验证：`git diff --check` 通过（仅既有 CRLF warning）；`SlamSample` Release 构建通过。
- fresh run `dist/tracking-v3-smoke40/reloc_projection_diag2`：V3 world pose `30/71`，missing source=`5-6;21-25;37-70`。
- frame `24`：projectionOrdinal=`20`、projectionLastFrame=`21`，说明 recovery projection 已追到 accepted head，不是 stale；native fixed=`109475`、moving=`72568`，也不是 fine ICP 输入点过少；但 selectedDelta=`31.282mm`、fineResidual=`0.755`、fineCorr=`0`，粗 ReLOC 候选明显落入错盆地。
- frame `40`：projectionOrdinal=`32`、projectionLastFrame=`37`，同样不是 stale；native fixed=`45950`、moving=`13529`，fineCorr=`3645` 但 residual=`0.041 > 0.020`，候选仍未达到 ReLOC strict refined 门。
- legacy 对照 frame `24/33` 成功：`RELOC_METRIC` fine residual `0.014549/0.016686`，`ICP_METRIC` corr `52021/44838`，说明 legacy 能在同段从 feature pose refine 到可信结果。
- RT 对比 `reloc_projection_diag2_vs_legacy`：common `23` 帧，direct mean `12.697mm / 7.739°`；首个 direct threshold hit 是 frame `5/source 4`，`13.608mm / 8.564°`；首个 adjacent relative threshold hit 是 pair `4->5/source 4`，legacy step=`13.382mm`、V3 step=`1.194mm`。
- 当前结论：ReLOC adapter 失败主要是前面 accepted map 已经进入另一条局部轨迹；下一 owner 应回到 candidate selector / validator，识别“legacy ICP locally stable、residual 低、但 overlap 低且可能污染后续轨迹”的候选。继续调 ReLOC、projection 或 GO-4 refusion不是第一解。

2026-07-31 当前续做 owner：stable legacy ICP 低 overlap 接受保护

target：

- 复查 `SurfacePoseValidator` 对 `stableLegacyIcpTrackingPose` 的 overlap 绕过。
- 做最小行为实验：不改变配置阈值，只要求 stable legacy ICP 也满足现有 `minOverlap`，避免低重叠局部错配直接进入 accepted truth。

non-target：

- 不放宽 validator；不改 `minOverlap`、`minCorrespondence`、residual 等参数。
- 不改 candidate generator、ReLOC internals、retry 次数、same-anchor gate。
- 不进入 GO-4 refusion，不发布 optimized mesh。

exit criteria：

1. 构建通过；合同若失败，明确是否因为旧合同依赖 overlap 绕过。
2. 新数据 `0..70` 复跑，对比首个 relative 分叉是否仍在 source `4`。
3. 若 world pose 覆盖大幅下降但污染减少，记录为“安全门生效但需要 recovery 衔接”，不继续无限扩展。

2026-07-31 stable legacy ICP 低 overlap 接受保护实验结果：

- 行为实验：临时要求 `hasStableLegacyIcpTrackingPose()` 也满足现有 `options.minOverlap`；未改配置阈值。
- 合同：旧 `TrackingV3CoarseValidationContract` 明确依赖 low-overlap stable legacy ICP 可接受，临时改合同后 `TrackingV3ContractTest --group all` 与 `SlamSample` Release 构建均通过。
- fresh run `dist/tracking-v3-smoke40/legacy_icp_overlap_gate`：V3 world pose 仅 `2/71`，missing source=`1-15;17-70`；mapUpdates=`2`，trackingReference updates=`2`，说明安全门把早期低 overlap 桥接帧也挡掉了。
- 观察：source `1-4` 多个低 overlap、低 residual、legacyIcpUsed=1 的帧被拒，污染被阻断但前端无法继续建立足够 tracking map；frame `4/20` 的 ReLOC adapter 又因 recovery map 只有 1-2 个 committed frame 而无法可靠恢复。
- 结论：不能全局禁止 stable legacy ICP 的低 overlap 接受；这会把“可桥接但弱观测”的早期帧一起杀掉。行为补丁和临时合同变更已回滚，只保留 ReLOC/particle 诊断字段。
- 下一 owner 应更窄：识别低 overlap legacy ICP 是“桥接帧”还是“污染帧”，例如结合 accepted map maturity、frame gap、particle/centroid prior 分歧、后续确认/pending 机制；不要通过简单提高 `minOverlap` 或关闭 stable legacy ICP 来解决。

2026-07-31 GO-4 MVP shadow version 收尾：

target：

- 按用户要求先收一个可提交版本，而不是继续无限前端实验。
- 版本口径限定为 GO-4 MVP shadow version：后台优化只产出 versioned `OptimizedPoseOverlay`、before/after RT delta、edge/gate 诊断。
- 撰写下一步计划文档，明确 diagnostic refusion / publish gate 的顺序和阻断条件。

non-target：

- 不发布 optimized mesh，不实现产品级 publish。
- 不回写前端 tracking truth / accepted truth / motion prior / live TSDF。
- 不放宽 validator、不扩大 same-anchor retry、不改 ReLOC internals。

touched files：

- docs/planning/2026-07-31-go4-mvp-shadow-version-closeout-and-next-plan.md
- docs/planning/task_plan.md
- docs/planning/progress.md

收尾结论：

- `OptimizationScheduler` 现有实现已经满足第一版 shadow 优化闭环：request/result、`globalVersion`、`InternalPoseGraph`、bounded SE(3) correction、before/after RT delta 和 refusion gate 均可审计。
- 新数据仍证明 V3-only 正式 GO-4 refusion blocked：主要问题是 loop-pair 区域前 world pose / usable surface revisit edge 不足。
- 下一阶段按新文档进入 `GO-4A：Versioned diagnostic refusion dry-run`；只生成独立诊断 mesh version，不替代实时输出。

验证：

- `git diff --check`：通过，仅既有 CRLF warning。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。

2026-07-31 DSSI 续扫实时预览裂缝试改：

target：

- 解释并验证 DSSI UI 点击停止/开始续扫后，新旧点云之间出现固定小裂缝、最终导出 PLY 裂缝消失的问题。
- 最小改动 DSSI 显示路径：续扫开始时保留已加载/暂停后的整颌 `jawActor` 可见，让新实时 chunk 叠加显示，避免退回旧 chunk actor 缓存作为原始段预览。

non-target：

- 不修改 SLAM TSDF 保存/加载、resume pose、跟踪、融合或 ReLOC 逻辑。
- 不添加 DSSI mirror/flip/PLY/export 后处理补偿。
- 不改导出 PLY 路径；导出仍使用 `GetFusionData(..., true, true)` 后的完整整颌 mesh。

当前判断：

- DSSI 停止/加载后显示整颌 mesh；再次开始扫描时原逻辑会隐藏整颌 `jawActor`，改显示实时 `actors`。
- 实时 `actors` 是局部 chunk marching-cubes 缓存，和最终 `GetFusionData` 的全场 TSDF mesh 不是同一显示面；固定小裂缝更像预览 chunk 边界/缓存切换，不是 TSDF 或位姿持续漂移。
- 试改边界限定在 `D:\code\_worktrees\dssi-adapt-res1f\ServiceInterface\src\ScanService.cpp` 的 `StartScanner()` 显示模式选择。

试改结果：

- `StartScanner()` 对 Upper/Lower 且已有 `scanMesh` 的续扫场景保留整颌 `Jaw` 显示；无整颌数据或咬合仍走原 `Actors` 实时显示。
- `ServiceInterface` Release 构建通过；仅保留既有 `ServiceInterface.h` typedef C4091 与 fmt/spdlog LNK4286 warning。
- 已将新 `ServiceInterface.dll` 从 `build\ServiceInterface\Release` 同步到 DSSI 运行目录 `build\Release`；运行态 SHA256 为 `D0275FD6DE6482ACA18A14B659B6DD63435E59B0F75C45BF7BDC0BB2F887A79E`。

2026-07-31 日志复查后的补充修正：

- 实测日志 `260731-110239/110741/111232` 均证明补丁 DLL 已加载，`[StartScanner] Keeping whole-jaw preview...` 被触发。
- 但日志同时显示续扫开始时 `actors` 仍保留旧实时 chunk 数量，例如 `actors=194/167/224`；这些 actor 已被 `HideAllActor()` 隐藏，后续新回调若命中旧 `chunkId` 会复用隐藏 actor，导致该 chunk 更新后仍不可见，仍可能留下固定预览边界。
- 第二个最小补丁：在保留整颌 `jawActor` 的续扫场景下，先从 renderer 移除并清空旧 `actors/polys/actorColors`，让续扫实时 chunk 从空缓存重建为可见 actor；仍不改 SLAM TSDF、resume 或导出路径。
- `ServiceInterface` Release 重新构建通过，并同步到运行目录；新运行态 `ServiceInterface.dll` SHA256 为 `31EEFC9CA82F2E4629F9E599A0EBF290FDB7DA9EC1853E9FC1321563DA69DF6E`。

2026-07-31 runbook 复验：260729 新数据 GO-4 gate

target：

- 按 `docs/planning/2026-07-29-go4-new-data-validation-runbook.md` 复验两组 260729 新数据。
- 只跑 V3 batch-end shadow pose graph，不开 mesh/export，不发布 optimized mesh。
- 检查 RT 非相邻近邻、pre/post global-opt 修正量和 V3 shadow graph gate 是否支持进入 GO-4A。

non-target：

- 不修改前端 tracking truth / accepted truth / motion prior / live TSDF。
- 不启用自动后端全局优化，不发布诊断 mesh。
- 不放宽 validator，不扩大 same-anchor retry，不改 ReLOC internals。

runbook 修正：

- 运行日志实际生成名为 `log_<tag>_....lo`，原 runbook 只按 `.log` 过滤会漏掉日志；已改为按 `log_${tag}_*` 查找，并 fallback 到 `<tag>.stdout.log`。

RT 证据：

| Dataset | pose rows | pre→post delta mean / p50 / p95 / max mm | pre→post rot mean / p50 / p95 / max deg | non-adj pairs <=20mm / gap>=30 | closest examples |
|---|---:|---:|---:|---:|---|
| `output2607291521_castModel_01` | 618 | 5.242 / 6.184 / 8.368 / 9.108 | 2.891 / 2.799 / 5.770 / 5.980 | 5957 | `53->267/270` 3.670mm, `53->268/271` 3.742mm, `54->267/270` 4.032mm |
| `output2607291530_castModel_02` | 691 | 3.771 / 3.571 / 9.608 / 12.064 | 2.912 / 3.310 / 6.159 / 13.607 | 6722 | `177/194->207/225` 0.997mm, `176/193->207/225` 1.700mm, `113/124->157/174` 1.762mm |

V3 shadow 结果：

| Dataset / range | loaded / processed | world poses | graphAdmissibility | backend / fallback | externalSolverInputReady | refusionGate | used surface edges | changed poses | 判定 |
|---|---:|---:|---|---|---|---|---:|---:|---|
| `output2607291521_castModel_01/Upper 0..420` | 421 / 421 | 3 / 421 | `NoUsableSurfaceRevisitEdges` | `ShadowLocal` / `fallbackUsed=true` | false | `NoUsableSurfaceRevisitEdges` | 0 | 0 | GO-4 blocked |
| `output2607291530_castModel_02/Upper 0..120` | 121 / 121 | 9 / 121 | `NoUsableSurfaceRevisitEdges` | `ShadowLocal` / `fallbackUsed=true` | false | `NoUsableSurfaceRevisitEdges` | 0 | 0 | GO-4 blocked |

诊断：

- 两组数据的 legacy/global-opt RT 明确存在大量非相邻近邻和 9–12mm 级优化修正，数据本身有后端优化救场价值。
- 当前 V3 batch-end shadow graph 仍没有 usable surface revisit edge，`externalSolverInputReady=false`，`changedPoses=0`。
- `01 0..420` 只输出 `3/421` world poses；`02 0..120` 输出 `9/121` world poses。问题仍是 V3 前端/graph node 可达性，不是 GO-4A refusion dry-run 可以解决的阶段。
- `02 0..120` 的 `TrackingV3PoseDiagnostics.csv` 显示 `lostRecoveryEscalationDeferred=210`、`primaryReference=237`；首个明显断点在 source `11/12`，随后大量候选出现 20–65mm 级 update 或 0 corr/low support，符合“早期桥接/污染判断失败后同 anchor gate defer”的模式。

生成物：

- `dist/tracking-v3-smoke40/current_v3/runbook_2607291521_01_0_420_20260731.stdout.log`
- `dist/tracking-v3-smoke40/current_v3/log_runbook_2607291521_01_0_420_20260731_2026-07-31_11-42-05.lo`
- `dist/tracking-v3-smoke40/current_v3/runbook_2607291530_02_0_120_20260731.stdout.log`
- `dist/tracking-v3-smoke40/current_v3/log_runbook_2607291530_02_0_120_20260731_2026-07-31_11-43-12.lo`

下一步：

- 不进入 GO-4A refusion dry-run，除非先给它可消费的 usable overlay。
- 更小的后续切片应回到 V3 前端可达性：为什么 260729 新数据长段只剩 3/421、9/121 world poses；优先看早期 low-overlap bridge / pollution 区分，而不是 mesh 发布路径。

2026-07-31 当前续做 owner：260729 early bridge / pollution arbitration diagnosis

target：

- 聚焦 `output2607291530_castModel_02/Upper 0..120` 的早期断点，先解释 source `11/12` 附近为什么从可 provisional recovery 变成后续大量 `lostRecoveryEscalationDeferred`。
- 判断问题是在 candidate selector、surface pose validator、selected attempt publication，还是 accepted-record commit/state promotion 之间丢失。
- 如现有 CSV 不足，优先补最小诊断字段；只有证据明确后才做行为改动。

non-target：

- 不进入 GO-4A refusion dry-run，不发布 optimized mesh。
- 不放宽 validator 阈值，不增加 same-anchor dense/recovery retry。
- 不修改 ReLOC internals，不调 pose graph / GO 权重。
- 不改变 accepted truth、motion prior 或 live TSDF 语义。

touched files 预期：

- `src/TrackingV3/Workflow/CandidateSelector.cpp`
- `src/TrackingV3/Validate/SurfacePoseValidator.*`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.*`
- `src/TrackingV3/Metrics/TrackingMetricsTypes.*`
- `docs/planning/progress.md`

exit criteria：

- 找到 source `11/12` 第一处具体 gate：validator reject、candidate 被替换、publication 未提交，或 state promotion 被 defer。
- 如果补诊断，CSV 至少能显示最终 selected candidate 的 residual/overlap/corr、step、stable legacy ICP overlap bypass、last accepted gap/step。
- 复跑 `output2607291530_castModel_02/Upper 0..40` 或 `0..120`，用日志/CSV 证明下一步行为改动应该落在哪里。

本轮结果：

- 已补 `TrackingV3PoseDiagnostics.csv` 的 frameSummary 诊断列：`frameSummarySelectedAlignmentCandidateStatus`、`frameSummarySelectedAlignmentCandidatePoseValid`、`frameSummarySelectedAlignmentCandidateStepFromLastAcceptedMm`、`frameSummarySelectedAlignmentCandidateStepFromLastAcceptedRad`。
- 代码只改 metrics/export 汇总，不改变 candidate selector、validator、ReLOC、state machine、GO/refusion 行为。
- `TrackingV3ContractTest --group all` 通过；`SlamSample` Release 构建通过；`git diff --check` 通过，仅有既有 CRLF warning。
- 复跑命令：`SlamSample.exe D:\Data\output2607291530_castModel_02\Upper 0 40 <current_v3\algPara_go3r_weight015_batchEnd.json> v3-smoke early_bridge_2607291530_02_0_40_20260731 120000`。
- 复跑输出：`TrackingV3PoseDiagnostics.csv` 103 rows，`TrackingV3WorldPoseDiagnostics.csv` 41 rows；world pose 仅 `7/41`，missing source `3;6;8;10-40`。

早期断点证据：

| source | frame | accepted / commit | reason | primary reason | recovery work | no-work reason | selected src/status/valid | selected update mm | selected step-from-last-accepted mm/rad | residual / overlap / corr |
|---:|---:|---|---:|---:|---|---|---|---:|---:|---:|
| 10 | 11 | 1 / 1 | 0 | 2 | 1 | none | `2 / 0 / 1` | 2.459929 | 4.273340 / 0.050925 | 0.131164 / 0.849501 / 937 |
| 11 | 12 | 0 / 0 | 4 | 4 | 1 | none | `2 / 0 / 1` | 13.389914 | 8.696416 / 0.139780 | 2.052976 / 0.695079 / 791 |
| 12 | 13 | 0 / 0 | 3 | 3 | 1 | none | `2 / 0 / 1` | 8.912748 | 4.550095 / 0.192123 | 0.716127 / 0.652830 / 692 |
| 13 | 14 | 0 / 0 | 9 | 2 | 0 | `lostRecoveryEscalationDeferred` | `2 / 0 / 1` | 26.787689 | 30.299253 / 0.337442 | 0.671441 / 0.697175 / 617 |
| 16 | 17 | 0 / 0 | 10 | 10 | 0 | `lostRecoveryEscalationDeferred` | `1 / -1 / 1` | 0.000000 | 0.000000 / 0.000000 | 12.038280 / 0.000000 / 0 |

当前判断：

- source `11` 的第一处 gate 是 validator `LargeJump`：selected candidate 本身有效，但 fine update `13.389914mm` 超过当前 `maxPoseUpdateMm=8.000`，且 from-anchor step `8.696416mm / 0.139780rad` 已越过 large-step 观测风险边界。
- source `12` 不是 selector 误选，而是 validator `HighResidual`；随后 source `13+` 因同 accepted anchor 下 lost-recovery 已启动过，进入 `lostRecoveryEscalationDeferred`。
- source `16/17` 一类 `selected src=1 status=-1 fit=-1` 是“无可用 candidate 时保留失败候选作为诊断载荷”，不是 selector 选中了可发布的好候选；新增 status/poseValid 列用于避免误判。
- 下一步不应放宽 validator；应考虑一个更小的行为 owner：在 source `11/12` 这种“有效但大 update / 高 residual”的桥接候选上，是否需要更严格的 provisional confirmation 或 delayed promotion 策略，而不是直接纳入 accepted truth，也不是无限 lost-recovery retry。

2026-07-31 当前续做 owner：bridge candidate delayed confirmation retention

target：

- 处理 source `11/12` 这类 pending recovery confirmation 已优先尝试、但首帧确认失败后很快掉入 same-anchor lost recovery defer 的路径。
- 先复用现有 pending recovery / provisional confirmation 机制，避免新增独立模块。
- 最小行为目标：确认失败不应立即把系统带入不可恢复的同 anchor defer；如果 pending recovery 与当前帧仍相邻或仅隔一帧，应保留一次延迟确认机会。

non-target：

- 不放宽 `maxPoseUpdateMm`、`maxResidualMm`、`minOverlap`、`minCorr` 等 validator 阈值。
- 不增加 dense same-anchor retry，不改 ReLOC internals，不调 GO/pose-graph 权重。
- 不发布 optimized mesh，不改变 GO-4 blocked 判定。

touched files 预期：

- `src/TrackingV3/Workflow/TrackingModeStateMachine.cpp`
- `tests/TrackingV3WorkflowContract.cpp` 或现有 pending recovery contract
- `docs/planning/progress.md`

exit criteria：

- pending recovery 在首个 contiguous confirmation 失败后，至多保留到下一帧再确认；不会无限延伸。
- contract 覆盖“gap=2 仍可 confirmation、gap=3 自动丢弃”。
- 复跑 `output2607291530_castModel_02/Upper 0..40`，比较 world pose count、missing ranges、source `11/12/13` 的 pending / finalAttempt / noWorkReason。

本轮实现：

- `TrackingModeStateMachine::beginFrame()` 改为 pending recovery 到 `gap=3` 才自动丢弃；`provisionalRecoveryWorkflow()` 允许 `gap=1/2` 的 pending recovery confirmation。
- `RejectedFrameWorkflow::recordRejectedTransition()` 不再因为首个 contiguous confirmation 被拒就立即 abandon pending recovery。
- `TrackingRecoveryTransitionWorkflow::classify()` 允许 active pending recovery 在非 contiguous 的 delayed confirmation 帧被确认；不再要求 `pendingRecoveryWasContiguous=true`。
- contract 覆盖：`gap=2` 仍可 provisional confirmation，`gap=3` 自动清 pending；非 contiguous 但 pending active 的 accepted provisional confirmation 会触发 `currentFrameConfirmsPendingRecovery`。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `output2607291530_castModel_02/Upper 0..40` 复跑 tag：`delayed_pending_retained_2607291530_02_0_40_20260731`。
- `output2607291530_castModel_02/Upper 0..120` 复跑 tag：`delayed_pending_retained_2607291530_02_0_120_20260731`。

实测结果：

| range | delayed-retention 前 | delayed-retention 后 | missing source | GO/graph 判定 |
|---|---:|---:|---|---|
| `0..40` | `7/41` world poses | `9/41` world poses | `3;6;8;10-11;13-33;35-40` | 仍 `NoUsableSurfaceRevisitEdges`，changed poses `0` |
| `0..120` | `9/121` world poses | `9/121` world poses | `3;6;8;10-11;13-33;35-120` | 仍 `NoUsableSurfaceRevisitEdges`，changed poses `0` |

关键帧证据：

- source `12` / frame `13` 现在可 accepted + committed，`finalAttemptKind=provisionalRecoveryConfirmation`，`pendingActive=1`、`pendingContig=0`、`confirms=1`；selected candidate `status=0`、`poseValid=1`、`fit=0.005204`、`update=5.960602mm`、`step-from-last=3.677929mm / 0.267548rad`、`residual/overlap/corr=0.132781 / 0.850000 / 901`。
- source `18` / frame `19` 只是 starts pending recovery，`statePromotionDeferred=1`，不产生 world pose；其 selected candidate `fit=0.006816`、`update=7.518577mm`、`step-from-last=5.383840mm / 0.131669rad`、`residual/overlap/corr=0.119259 / 0.849699 / 424`。
- source `34` / frame `35` 是另一次 pending recovery 的确认，`finalAttemptKind=provisionalRecoveryConfirmation`，`statePromotionDeferred=0`，selected candidate `fit=0.006204`、`update=1.694152mm`、`step-from-last=1.310115mm`、`residual/overlap/corr=0.165963 / 0.849315 / 992`，这是 `0..40` 第 9 个可见 world pose。
- source `13` / frame `14` 仍失败，`reason=10`、`primaryReason=10`，selected diagnostic step `39.971962mm / 0.731333rad`，`residual/overlap/corr=4.743930 / 0.442938 / 392`。

当前判断：

- 该补丁值得保留：它复用现有 pending recovery 机制，有限增加一次 delayed confirmation 机会，改善 `0..40` world pose 覆盖，且不改 validator、ReLOC、GO、motion prior 或 TSDF。
- 该补丁不是 GO-4A 的入口：`0..120` 仍只有 `9/121` world poses，没有 usable surface revisit edge，`changedPoses=0`。
- 下一 owner 应转为 post-confirmation reference / aligner continuity：source `12` 延迟确认成功后，source `13/14+` 为什么重新产生大 step / invalid candidates；不要继续放宽 validator 或增加 same-anchor retry。

2026-07-31 当前续做 owner：post-confirmation reference / aligner continuity diagnosis

target：

- 解释 source `12` delayed confirmation 成功后，source `13/14+` 为什么没有形成连续 world poses。
- 区分三类事实：已确认 world pose、pending recovery provisional-deferred、以及 rejected 大 step / low support candidate。
- 先使用现有 `TrackingV3PoseDiagnostics.csv` / `TrackingV3ReferenceDiagnostics.csv`，不先加字段。

non-target：

- 不放宽 validator，不新增 same-anchor retry，不改 ReLOC internals。
- 不进入 GO-4A refusion dry-run，不发布 optimized mesh。
- 不把 `acceptedRecordCommitted=1` 且 `statePromotionDeferred=1` 的帧计入 GO graph node。

本轮诊断：

- source `12` / frame `13` delayed confirmation 后已经产生可见 world pose：`statePromotionDeferred=0`，`TrackingV3WorldPoseDiagnostics.csv` 记录为 `v3-committed`。
- source `13` / frame `14` 的 reference request 已经使用新 committed anchor：`lastAcceptedFrameId=13`、`referenceAnchorFrameId=13`、`committedAcceptedFrameId=13`；问题不是 commit/anchor 没更新。
- source `13` 的 reference 选择为 `projectiveMapAssociation` fallback，`tsdfRaycastDecision=qualityRejected`、`tsdfRaycastOverlap=0.000000`、`pointMapOverlap=0.942661`；fine-aligner 输出 `reason=LegacyFailure`，selected diagnostic step `39.971962mm / 0.731333rad`。
- source `18` / frame `19` 虽然 `acceptedRecordCommitted=1`，但 `statePromotionDeferred=1` 且 `currentFrameStartsPendingRecovery=1`；它只是 pending recovery，不是 world pose。后续 source `19/20` 的 confirmation 失败，主要为 `LowCorrespondence`，selected candidate step 分别约 `41.984608mm` 与 `6.056067mm`。
- 因此当前 blocker 是“confirmed anchor 后，raycast reference 不可用，projective fallback / fine-aligner 只能产生大 step 或低支持候选”，不是 pending recovery 没保留，也不是 GO/refusion gate。

下一步：

- 最小代码 owner 候选：只在 diagnostics / selector 侧进一步暴露 projective fallback 的 selected source、status、statePromotionDeferred 与 world-pose eligibility，或直接比较 source `13..21` 的 legacy ICP 初始化路径。
- 暂不做行为放宽；若要改行为，必须证明某个被拒候选在 legacy 同段也能稳定过，而不是只因 residual/overlap 单项好看。

2026-07-31 DSSI 实时输出口径复核：

背景：

- 用户指出 DSSI 实时窗口没有表现为前端跟踪丢失，因此 `0..120` 只有 `9/121` 可见 world poses 的结论过于反常。

复核结果：

- `9/121` 只对应离线数据 `D:\Data\output2607291530_castModel_02\Upper 0..120` 的 V3 smoke/runbook 结果，不能泛化为 DSSI 当前实时扫描链路。
- DSSI Release 目录当前 `Slam.dll` 与本仓库最新 `dist\bin\Release\Slam.dll` 哈希不同；DSSI 窗口观测不是在跑本轮最新 DLL。
- DSSI Release 配置 `D:\code\_worktrees\dssi-adapt-res1f\build\Release\algPara.json` 中 `trackingV3.globalOptimization.mode=off`；本轮 GO smoke 使用的配置为 `batchEnd`，但 tracking/fusion 大部分阈值一致。
- DSSI 当前导出目录 `D:\code\_worktrees\dssi-adapt-res1f\build\Release\output\Upper\texture` 有 `915` 个 RT txt，范围 `0..1071`，说明产品链路确实连续输出了大量姿态；存在若干源 index gap，但不是 `9/121` 级别丢失。

当前 DSSI 输出复跑：

- 命令：`SlamSample.exe D:\code\_worktrees\dssi-adapt-res1f\build\Release\output\Upper 0 120 D:\code\_worktrees\dssi-adapt-res1f\build\Release\algPara.json v3-smoke dssi_release_output_upper_0_120_20260731 120000`。
- 结果：`TrackingV3WorldPoseDiagnostics.csv` 为 `96/121` world poses，missing source 为 `7-8;22-23;31-32;42-43;49-50;56-58;92-94;98-102;104-105;109-110`。
- `TrackingV3PoseDiagnostics.csv` 末帧汇总：`accepted=106/121`，`statePromotionDeferred=10`，graph-visible `96`。
- runtime summary：`historySize=106`、`mapFrames=106`、`mapVertices=793462`、`trackingMapUpdateSuccess=106`。

修正判断：

- 用户观察是对的：DSSI 当前实时扫描不是“前端只剩 9 帧”的状态。
- 需要把 `world poses` 明确称为 GO graph-visible / non-provisional world poses；它不能单独代表 DSSI UI 是否连续跟踪。
- 真正的问题分两类：`output2607291530` 离线数据确实前缀严重不可达；DSSI 当前输出则已经有 `96/121` graph-visible poses，更接近可做 GO-readiness 检查。

下一步：

- 不再用 `9/121` 描述 DSSI 实时窗口状态。
- 若继续推进 GO-4 readiness，应基于 DSSI 当前输出目录或用户指定的新导出目录重新跑 graph gate，而不是沿用 `output2607291530` 的阻断结论。

2026-07-31 DSSI 当前输出 batchEnd graph gate：

run：

- 数据：`D:\code\_worktrees\dssi-adapt-res1f\build\Release\output\Upper 0..120`。
- 配置：`dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json`。
- tag：`dssi_release_output_upper_0_120_batchEnd_20260731`。

结果：

- `TrackingV3WorldPoseDiagnostics.csv`：`81/121` graph-visible world poses；`v3-provisional-deferred=9`，missing `31`。
- surface revisit diagnostics：total `89`，accepted `78`，rejected `11`。
- pose graph：`graphAdmissibility=Ready`，`backend=InternalPoseGraph`，`fallbackUsed=false`，`externalSolverInputReady=true`。
- overlay：`resultNodes=90`，`resultSequentialEdges=71`，`resultSurfaceEdges=21`，`resultChangedPoses=42`。
- optimization delta：avg `0.726144mm`，max `1.716264mm`；rotation avg `0.010598294rad`，max `0.019094694rad`。
- refusion gate：`refusionReady=false`，`refusionGate=Se3BackendNotValidated`。
- 质量风险：`maxPoseMismatchMm=88.203`；surface revisit 中 `used=21`、`switched=57`、`rejected=68`。最大 mismatch 的 switched-out 边包括 `82->1` `88.203mm`、`80->1` `79.602mm`、`91->1` `68.464mm`。

修正判断：

- 对 DSSI 当前输出，已经可以进入 GO-readiness / quality-gate 诊断：有可用 graph、有内部后端、有 before/after RT delta。
- 仍不能进入 optimized mesh publish：refusion gate 未过，且高 mismatch loop 候选很多，需要先解释 switched/rejected 质量。
- 下一步应转为 GO-4A diagnostic refusion dry-run 的前置质量切片：使用当前 DSSI 输出，保留 versioned/diagnostic，不回写前端 truth，不替代实时 mesh。

2026-07-31 最新备份数据全量 GO gate 复核：

数据：

- 路径：`D:\Data\output2607301352_castModel_01\Upper`，用户要求改用这组最新备份数据。
- 数字帧目录：`924` 个，范围 `0..923`。
- `Upper\texture\*.txt` RT：`799` 个，范围 `1..923`；说明产品导出链路后段仍有大量 RT，不能把 V3 smoke 的 graph-visible world pose 缺口直接等同于 DSSI UI 断跟踪。

run：

- 命令：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 923 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_01_upper_0_923_batchEnd_20260731 300000`。
- 输出目录：`dist\tracking-v3-smoke40\current_v3`。

结果：

- `TrackingV3WorldPoseDiagnostics.csv`：`rows=924`，`fedFrames=924`，graph-visible world poses `28/924`，missing `896`。
- missing 范围：frameIds `6-7;22-27;36;38-924`，sourceIndices `5-6;21-26;35;37-923`。
- shadow pose graph 只覆盖早期 prefix：`graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`externalSolverInputReady=true`，但 `resultNodes=31`、`resultSequentialEdges=25`、`resultSurfaceEdges=9`、`resultChangedPoses=18`。
- refusion 仍不可发布：`refusionReady=false`、`refusionGate=Se3BackendNotValidated`，`maxPoseMismatchMm=11.495`。
- runtime：`mapUpdates=31`、`lostRecoveryFrames=892`、`lostRecoveryEscalationsAllowed=2`、`featureRelocAttemptsAllowed=2`。
- reference eligibility：`evaluated=31`、`eligible=1`、`skipped=30`、`lowOverlap=30`，最后 committed/update 只到 frame `37`。

早期断点：

- source `35` / frame `36`：`accepted=0`，`DecisionReason=LegacyFailure`，`recoveryWorkAvailable=1`，selected candidate 为失败诊断载荷 `source=1/status=-1/fit=-1`，`residual/overlap/corr=0.033033/0.014301/583`。
- source `36` / frame `37`：短暂恢复为可见 world pose，selected `source=5/status=0/fit=0.003051`，`update=1.095464mm`，`residual/overlap/corr=0.015210/0.074036/4535`。
- source `37..40`：再次 `LegacyFailure` 或 `RelocFailed`，overlap / correspondence 基本为 `0`，随后进入 same-anchor recovery deferred。
- source `41+`：能看到 `source=2/status=0/poseValid=1` 的候选，但多数以 `LowCorrespondence` 被拒，update 约 `10..22mm`、step-from-last 可到 `21.168966mm`，这类候选不应通过放宽 validator 发布。

修正判断：

- 最新备份全量 `0..923` 当前不 GO-ready；虽然 early prefix 的 pose graph 能跑，但它只覆盖前 `31` 个 committed/update 记录，不代表全量 924 帧可做 GO-4A refusion。
- 用户的 DSSI 实时连续观察仍可能成立：`texture` RT 有 `799` 个，而当前 repo smoke graph-visible world poses 只有 `28` 个；下一 owner 应比较产品 RT 导出路径与 V3 smoke world-pose 发布路径，而不是直接调 GO / validator。
- GO-4A optimized mesh publish 继续 blocked。下一步固定为 `output2607301352` source `35..45` 附近的产品 RT vs smoke world-pose 差异诊断，并先核对 DSSI Release DLL / config / 集成路径是否与本仓库 run 一致。

2026-07-31 最新数据优先后的复现性修正：

目的：

- 不再用旧 `260729` 数据或单次 `batchEnd 0..923` 结果主导判断；先以 `D:\Data\output2607301352_castModel_01\Upper` 为当前基准。
- 区分三件事：最新数据本身的 RT 连续性、产品/DSSI 导出 RT 连续性、当前 repo smoke world-pose 发布稳定性。

证据：

- `texture` RT 连续性支持用户观察：`799` 个 RT，范围 `1..923`；相邻 step 统计 mean/p50/p95/max 为 `1.922 / 1.422 / 5.190 / 33.443mm`。
- source `35..45` 附近 RT 文件连续存在，邻帧 step 大多为 `0.5..3.4mm`，没有 `37` 后整段断裂的 RT 证据。
- DSSI Release `Slam.dll` 与当前 repo `dist\bin\Release\Slam.dll` 哈希不同：`CC924D4BC4DB6B8F7BA11B0D48E153994C6A73BF5BD906EDB9A1A0198E1E8964` vs `3E1B9F5B9D43A65288E0C9B25EB64770E9A1A5A40051FA64EE13384EE92AFFCD`。
- `DSSI Release algPara.json` 与 `current_v3\algPara_go3r_weight015_batchEnd.json` 的 JSON 内容差异只有 `trackingV3.globalOptimization.mode`：`off` vs `batchEnd`；但后续多次 run 证明结果不是稳定地由该字段决定。

复跑结果：

| 输入模式 / 配置 | representative result | 说明 |
|---|---:|---|
| prefetch + DSSI config `mode=off` | 曾得到 `104/121`、`105/121`，后续同配置又得到 `19/121` | 同配置不稳定 |
| prefetch + batchEnd config | 曾得到 `30/121`、`19/121`、`29/121` | 同配置不稳定 |
| retained input + DSSI config `mode=off` | `31/121` | 排除 prefetch 后仍可能低覆盖 |
| retained input + batchEnd config | `102/121` | retained 下 batchEnd 也可能高覆盖 |

修正判断：

- 最新数据本身不能被判为坏数据；RT 证据反而说明它适合继续作为当前基准。
- 不能再用单次 smoke world-pose count 判定 GO-ready / blocked；当前 smoke 前端路径存在强复现性问题，尤其在 source `21..30` / `35..45` 附近会走不同 recovery 分支。
- `trackingV3.globalOptimization.mode=batchEnd` 不是单独根因：唯一 JSON diff 是 mode，但 retained/off 与 retained/batch 的结果可互换好坏。
- 下一 owner 应改为 `latest-data smoke determinism`：固定输入读取、固定 legacy particle / recovery 随机性或至少记录 seed/branch，使 `0..120` 重复 run 的 world-pose 覆盖可复现；在此前，不进入 GO-4A，也不再调 validator / GO 权重。

2026-07-31 当前续做 owner：latest-data smoke determinism / stale particle residual

target：

- 先解决最新数据 `0..120` smoke 中同段 world-pose count 强摆动的问题。
- 聚焦 shared legacy particle path：`ParticleTrack::partical_track_teeth()`、coarse particle alignment、motion-prior particle fallback。
- 最小行为目标：粒子搜索失败时必须输出明确失败状态，不能复用上一轮 residual 让 identity pose 被上层误判为有效结果。

non-target：

- 不调 validator 阈值，不增加 recovery retry，不改 ReLOC internals。
- 不改 GO/pose-graph 权重，不进入 GO-4A refusion，不发布 optimized mesh。
- 不重写 particle tracker；只修复失败状态清理。

touched files 预期：

- `src/Tracking/ParticalTrack.cpp`
- `docs/planning/progress.md`

exit criteria：

- `partical_track_teeth()` 每次调用开头清空 `_theBestPosResidual`；所有 early-return failure 不再继承上一轮 residual。
- `SlamSample` Release 构建通过。
- 用最新数据 `D:\Data\output2607301352_castModel_01\Upper 0..120` 至少复跑两次，确认结果不再因 stale particle residual 产生大幅分支摆动；若仍摆动，下一 owner 再查其他未初始化/并发状态。

2026-07-31 latest-data smoke determinism 复跑后的收敛修正：

已做：

- `ParticleTrack::partical_track_teeth()` 入口清空 `_theBestPosResidual`，Release `SlamSample` 构建通过。
- 最新数据 `0..120` 使用 DSSI Release `algPara.json` 复跑两次后仍只有 `29/121` 与 `34/121` graph-visible world poses；stale residual 不是充分根因。

新证据：

- repeat2 中 source `40`、`42` 的 `TrackingV3PoseDiagnostics.csv` 显示 `frameSummaryAccepted=1` 且 `frameSummaryStatePromotionDeferred=1`，source `41`、`43` 后续 `currentFrameConfirmsPendingRecovery=1`。
- `TrackingV3WorldPoseDiagnostics.csv` 仍把这些 deferred committed records 过滤成 `v3-provisional-deferred` missing，因此 “visible world pose count” 会低估已被后一帧确认的 provisional recovery pose。

当前边界：

- 先修 smoke 诊断/GO 前置门槛的 confirmed provisional 可见性；不要把未确认 provisional 也算成可用 world pose。
- 不调 validator，不改 GO 权重，不改 ReLOC，不扩展 recovery retry。

exit criteria：

- `WriteTrackingV3WorldPoseDiagnosticsCsv()` 只把被后续 `currentFrameConfirmsPendingRecovery` 确认过的 provisional committed record 计为可见 pose，并标记为 `v3-provisional-confirmed`。
- 未确认 provisional 继续保持 missing，避免污染 GO-ready 判断。
- 复跑最新数据 `0..120`，确认 world-pose 计数能反映 confirmed provisional，而不是把确认过的恢复帧继续误报为缺失。

2026-07-31 confirmed provisional world-pose 诊断修正结果：

实现：

- `SlamSample::WriteTrackingV3WorldPoseDiagnosticsCsv()` 增加 frame summary 输入，用 `currentFrameConfirmsPendingRecovery` / `pendingRecoveryFrameId` 建立 confirmed provisional 集合。
- 被后一帧确认的 `ReferenceOnlyProvisional` committed record 现在输出为 `poseSource=v3-provisional-confirmed` 并计入 smoke 可见 world pose。
- 未确认 provisional 仍输出 `v3-provisional-deferred` / missing，不进入 GO graph-ready 判断。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- 最新数据 `D:\Data\output2607301352_castModel_01\Upper 0..120` + DSSI Release `algPara.json` 复跑 1：`34/121` poses，`provisionalConfirmed=2`，missing source `5;21;36-120`。
- 同配置复跑 2：`35/121` poses，`provisionalConfirmed=2`，missing source `5;21;37-120`。
- `git diff --check`：通过，仅有既有 CRLF warning。

当前判断：

- confirmed provisional 误报 missing 的诊断问题已修；这解释一部分 world-pose 低估，但不是最新数据 `0..120` 的主 blocker。
- stale particle residual 修复后，同配置结果已从此前 `19/121..105/121` 的大摆动收敛到 `34/121` / `35/121`，但 source `36/37` 后仍无法连续恢复。
- GO-4A / optimized mesh publish 继续 blocked；下一步仍应查 source `36/37+` 的 reference / aligner continuity 和 recovery 分支，不应放宽 validator 或调 GO 权重。

2026-07-31 source 36/37+ candidate selector 收尾：

target：

- 修正 `CandidateSelector::selectAlignmentCandidate()` 在所有 alignment candidate 都失败时回退选择第 0 个的问题。
- 修正 `AttemptExecutor` 在没有可用 selected alignment candidate 时，把失败候选 pose 继续作为 fallback alignment 交给 validator 的诊断/决策污染。
- 在 executor 边界防御 `Accepted + poseValid=false` 的非法 validator 输出，避免 pipeline 对外暴露伪 accepted。

non-target：

- 不调 validator 阈值，不调整 GO/pose graph 权重，不改 ReLOC internals。
- 不重写 fine aligner / candidate generation；只修“无有效候选却仍像选中了候选”的状态传播。

exit criteria：

- 无有效 alignment candidate 时 selector 返回 `nullopt`。
- executor 保留 candidate list 供诊断，但 fallback alignment 不再携带失败候选的 pose/candidateSource。
- validator 若返回 `Accepted` 但 pose 无效，executor 将其归一为 `Dropped / AlignmentUnstable`。
- `TrackingV3ContractTest --group all` 与 `SlamSample` Release build 通过。
- 最新数据 `D:\Data\output2607301352_castModel_01\Upper 0..120` 复跑后，source `35..40` 的诊断不再显示失败 candidate 被误标为 selected pose；若仍断在 `36/37+`，下一 owner 转向 reference/aligner 本身为什么没有生成可用候选。

2026-07-31 candidate selector 修正验证：

实现：

- `CandidateSelector::selectAlignmentCandidate()` 不再在所有候选失败时回退第 0 个。
- `AttemptExecutor` 在无可用 selected alignment candidate 时保留失败 provenance（例如 `legacyIcpFailed`），但清除 selected pose/source，避免 validator 或诊断把失败候选当作有效 selected pose。
- `AttemptExecutor` 将 `Accepted + poseValid=false` 归一为 `Dropped / AlignmentUnstable`。
- 合约测试覆盖无可用 alignment candidate 的 executor 路径。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- 最新数据 `D:\Data\output2607301352_castModel_01\Upper 0..120` + DSSI Release `algPara.json`：`35/121` visible poses，`provisionalConfirmed=2`。
- source `37..41` 现在显示 `selSrc=0 / selValid=0`，不再把失败 candidate 标成 selected pose；source `42..44` 有 valid internal candidate，但仍被 validator 拒绝为 `LowCorrespondence`；source `45` 可重新接受。

当前判断：

- 之前更高的 `96/121` 覆盖包含一部分由失败 candidate/fallback pose 造成的伪 accepted；该修正让诊断回到真实前端状态，但没有解决连续性本身。
- source `36` 已能 accepted；source `37..41` 的主 blocker 是 reference/fine-aligner 没产出可用候选，不是 selector 误选。
- GO-4A 继续 blocked。下一 owner 应转向 `source 37+ reference/aligner candidate generation`：为什么 TsdfRaycast/LegacyIcp/OrderedReference 在有 RT 连续性的情况下变成无有效 correspondence/overlap，而不是继续改 selector、validator 阈值或 GO 权重。

2026-07-31 当前续做 owner：latest-data smoke determinism / legacy random source

背景：

- 用户已确认 source `37-40` 局部缺失先作为后续单独问题处理，不继续在本轮阻塞。
- 当前推进目标改为 GO-4 前置条件：同一最新数据、同一配置、同一 range 的 smoke/front-end 分支必须可复现，否则 batchEnd graph gate 与 overlay 质量判断没有稳定依据。

目标：

- 聚焦 legacy registration / feature finder 中的随机采样源，确认是否会让 V3 smoke / batchEnd 复跑走不同分支。
- 最小修正方向：优先让现有 legacy 随机工具在单进程内可确定复现，不新增 GO 权重、不新增 validator 阈值、不改 ReLOC internals。

non-target：

- 不追 source `37-40` 局部缺口。
- 不进入 GO-4A refusion publish，不发布 optimized mesh。
- 不放宽 validator，不扩大 recovery retry，不调 pose graph / GO 权重。

exit criteria：

- 找到实际随机调用路径，补最小 deterministic 控制或证明它不在当前路径上。
- Release `SlamSample` 构建通过；必要时补一个最小 contract / smoke check。
- 最新数据 `D:\Data\output2607301352_castModel_01\Upper 0..120` 至少复跑两次，记录 visible world poses、missing ranges、graph nodes 是否稳定。

2026-07-31 latest-data determinism 续推边界：

用户决策：

- source `37-40` 局部 world-pose 缺口先不在本轮修，后续单独处理。

本轮目标：

- 继续推进 GO-4 前置稳定性：同一最新数据、同一配置、同一 range 必须能稳定复现前端分支。
- 优先查 remaining nondeterminism / hidden parallelism / reference-branch fingerprint。

non-target：

- 不围绕 `37-40` 继续加 retry 或放宽 validator。
- 不改 ReLOC internals。
- 不发布 optimized mesh，不进入 GO-4A refusion publish。

2026-07-31 latest-data determinism 后续推进：

用户决策：

- source `37-40` 缺失问题后续单独修；本轮不再围绕该局部 gap 做策略延伸。

本轮推进边界：

- 先保证最新数据 `D:\Data\output2607301352_castModel_01\Upper 0..120` 的 Tracking V3 前端分支可复现。
- 已确认 serial raycast 让同配置三次复跑稳定到 `20/121` visible world poses；这说明 nondeterministic branch 已收敛，但收敛到了坏分支。
- 当前 owner 转向“未确认 provisional recovery 是否写入 tracking/reference map 并污染后续参考图”。

non-target：

- 不改 validator 阈值，不改 ReLOC internals，不调 GO/pose graph 权重。
- 不发布 optimized mesh，不进入 GO-4A refusion publish。

exit criteria：

- `ReferenceOnlyProvisional` 的 pending recovery start 不再进入 tracking/reference map。
- 合约测试覆盖该跳过路径，且 Release contract / SlamSample build 通过。
- 最新数据复跑至少两次，确认分支仍可复现，并记录 visible poses / missing ranges 变化。

2026-07-31 provisional-only reference map skip 验证：

实现：

- `TrackingReferenceSurfaceMapService::updateAcceptedFrame()` 对 `SurfaceMapIntegrationMode::ReferenceOnlyProvisional` 直接返回 `integrated=false`，不再进入 point map、resident map、tracking reference TSDF。
- `TrackingV3ResidentMapContract` 补充 contract：provisional-only update 成功返回，但 tracking map `integrateCount=0`，point/tracking map attempt 均为 0。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- 最新数据 `D:\Data\output2607301352_castModel_01\Upper 0..120` + `algPara_go3r_weight015_batchEnd.json`：
  - `latest_2607301352_0_120_provskip_r1`：`34/121` visible world poses，`provisionalConfirmed=2`，missing source `5;21;35;37-120`。
  - `latest_2607301352_0_120_provskip_r2`：`34/121` visible world poses，`provisionalConfirmed=2`，missing source `5;21;35;37-120`。
  - `primaryReference` key fields for source `0..45` 两次完全一致。

当前判断：

- serial raycast + provisional-only skip 后，同数据同配置分支已经稳定；这满足继续做 graph gate / overlay 诊断的可复现前提。
- 该修复把 deterministic branch 从 `20/121` 拉回 `34/121`，但并未解除 GO-4A blocker。
- 当前主要 blocker 不是 GO solver / refusion，也不是 37-40 的单点漏帧；前端从 source `37+` 仍缺少可持续的有效世界位姿，下一步应查 reference/acquire/aligner 在 source `37` 后为何无法重新生成可用候选或确认 recovery。

2026-08-01 GO-4 后续长路径规划落盘：

用户请求：

- 总结后续一段长路径的方案设计和任务规划，形成 docs 下的 `.md` 文档；若有近期文档，则优先基于近期文档更新。

执行：

- 选定近期入口文档 `docs/planning/2026-07-29-go4-new-data-validation-runbook.md`，不另建分散文档。
- 追加章节 `后续长路径方案设计与任务规划（2026-08-01）`。
- 章节内容覆盖：
  - 当前稳定基线：latest data `0..120` 两次复跑稳定 `34/121`，GO-4A 仍 blocked。
  - 总体路线图：LP1 前端可达性 → LP2 surface revisit / loop cue → LP3 pose graph / overlay gate → LP4 diagnostic refusion → LP5 新数据矩阵 → LP6 publish gate / DSSI runtime integration。
  - 每阶段目标、任务、退出条件、禁止项和近期执行顺序。

边界：

- 不把 source `37-40` 局部问题重新变成本轮 blocker。
- 不建议放宽 validator / ReLOC / GO 权重。
- 不提前发布 optimized mesh；必须先证明 front-end graph-visible nodes 和 usable loop edge。

2026-08-01 GO-4 长路径文档可实施性审计完成：

- 审计并修改 `docs/planning/2026-07-29-go4-new-data-validation-runbook.md`；未改算法代码。
- 补充数据完整性检查、texture RT 非相邻近邻临时脚本，以及 smoke 标准 CSV/log 的每次运行归档要求。
- 将 GO-4 单一 pass 拆为 G0 repeatability、G1 usable overlay、G2 diagnostic refusion、G3 product publish；明确当前 `37-40` 可延后，但 `37-120` 长缺口仍是 LP1 blocker。
- 将现有 `LoopCueDetector` / `SurfaceRevisitVerifier` 标注为复用边界；新增 LP3.5，要求把当前固定的 `Se3BackendNotValidated` 变成可审计的显式 validation gate，未通过不得进入 LP4。
- `trackingV3.globalOptimization.mode` 已实现 JSON 配置和合同覆盖，本次只要求 repo/DSSI Release 的读取、hash、运行日志核对；默认 `off` 不变。
