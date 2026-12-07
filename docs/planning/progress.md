# Tracking V3 进度

**2026-11-23 · 实时回环实施计划修订（仅文档）：** 已将 Cartographer 子图、GTSAM 批量 LM、iSAM2 的职责、固定图/配对重融、阶段验收与结果分流写入[实施方案](2026-11-23-go-mechanism-review-and-next-steps.md#implementation)。G0 待执行；本次未接入 GTSAM、未回放或部署。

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

## 当前实施：2026-08-05 新数据 0..120 G0 / legacy 对照

target：

- 用户提供两组新数据：`D:\Data\output2608041734_castModel_01`、`D:\Data\output2608041746_castModel_02`。
- 两组数据均使用 `Upper` 数字帧目录，标定文件位于数据根目录：`calibParams.yml` / `calibResult.json`。
- 本轮只做前端可达性、batchEnd shadow gate 和 legacy 同段对照；不改源码、不调 validator / ReLOC gate / GO 权重、不发布 optimized mesh。

验证命令：

- V3：`SlamSample.exe <dataset>\Upper 0 120 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke <tag> 120000`，`SLAM_SAMPLE_EXPORT_MESH=0`，两组各跑 r1/r2。
- legacy：`SlamSample.exe <dataset>\Upper 0 120 SlamSample\algPara.json finish <tag> 120000`，`SLAM_SAMPLE_EXPORT_MESH=1`。
- RT 对比：`tools\plot_world_pose_rt_comparison.py --v3-csv <V3 world csv> --legacy-csv <legacy world csv> --out-dir dist\tracking-v3-smoke40\analysis_260804_0_120_20260805\<tag> --label <tag> --top-n 20`。

G0 结果：

| Dataset / range | V3 r1 | V3 r2 | missing source indices | G0 判定 |
|---|---:|---:|---|---|
| `output2608041734_castModel_01 Upper 0..120` | `33/121` | `33/121` | `5-8;14;38-120` | 稳定 |
| `output2608041746_castModel_02 Upper 0..120` | `6/121` | `6/121` | `4;7-120` | 稳定 |

legacy 对照：

| Dataset / range | legacy world pose | legacy missing source indices | legacy mesh |
|---|---:|---|---|
| `output2608041734_castModel_01 Upper 0..120` | `62/121` | `0-12;14-15;40-44;52;58-63;65;74-75;85-120` | `FinalFusionFront_legacy_new2608041734_01_upper_0_120_20260805.ply`，`30394` vertices / `56200` faces |
| `output2608041746_castModel_02 Upper 0..120` | `61/121` | `4;7-21;23-24;26-27;38-39;41;43;46;62;69-99;109-112` | `FinalFusionFront_legacy_new2608041746_02_upper_0_120_20260805.ply`，`37931` vertices / `70909` faces |

RT 对比：

| Dataset | common valid frames | source range | direct avg / p95 / max | adjacent relative avg / p95 / max | 判定 |
|---|---:|---|---|---|---|
| `2608041734_01` | `23` | `13..37` | `6.527 / 7.475 / 7.969mm` | `0.425 / 0.920 / 1.831mm` | 共同帧相邻 RT 不超 `2mm / 2deg`，但 V3 在 source `38` 后掉线 |
| `2608041746_02` | `6` | `0..6` | `0.277 / 0.545 / 0.554mm` | `0.193 / 0.320 / 0.327mm` | 共同帧过少，早段姿态一致；V3 在 source `7` 后掉线 |

batchEnd / graph gate：

- `2608041734_01` r2：`TRACKING_V3_POSE_GRAPH_SHADOW_SUMMARY` 为 `graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`fallbackUsed=false`、`externalSolverInputReady=true`、`validationPassed=true`、`refusionGate=Ready`、`resultNodes=33`、`resultSequentialEdges=28`、`resultSurfaceEdges=4`、`resultChangedPoses=30`、`deltaAvg/Max=0.526797/2.503554mm`。但 graph 只覆盖短 prefix，不能作为产品 publish 证据。
- `2608041746_02` r2：overlay 仅 `6` rows，`changed=3`、`maxDelta=0.403455mm`；共同帧只到 source `6`，不能支持 GO-4。
- 本轮出现 diagnostic shadow PLY：`FinalFusionFront_go4_shadow_new2608041734_01_upper_0_120_r2_20260805.ply`、`FinalFusionFront_go4_shadow_new2608041746_02_upper_0_120_r2_20260805.ply`。它们只是 batchEnd diagnostic 输出，不代表可发布 mesh。

断点观察：

- `2608041734_01`：source `33..37` 正常 accepted，selected candidate 多为 source `5`、residual `~0.012-0.018`、corr `~1900-5000`；source `38` world pose 丢失，最后诊断行 `LegacyFailure`，虽然有一条 legacy ICP `ret=0 / corr=2641 / residual=0.014378 / overlap=0.040149`，最终未发布；source `39` 出现 `LowCorrespondence`，source `40+` 进入 `lostRecoveryEscalationDeferred`。
- `2608041746_02`：source `0..3` accepted，source `4` `LegacyFailure`；source `5` 作为 pending/provisional start、source `6` confirmed；source `7` 后再次 `LegacyFailure`，source `9+` 进入 `lostRecoveryEscalationDeferred`。source `17/20` 可见 selected valid candidate，但仍未形成 world pose，需区分 validator / publication gate。

当前结论：

- 两组新数据 G0 稳定，但都不是 GO-4 publish candidate；V3 前端可达性仍是 blocker。
- `2608041734_01` 比 `2608041746_02` 更适合作为下一步 owner：它覆盖到 source `37`，且 source `38/39` 附近有可读的 legacy ICP / candidate 诊断。
- 下一步单 owner：查 `2608041734_01` source `38/39` 的 candidate publication / validator 路径，尤其是“有低 residual/corr 的 legacy ICP 行但最终 world pose 未发布”的分支；不要转向阈值、ReLOC internals 或 GO/refusion。

产物：

- V3 r2 CSV/log：`dist/tracking-v3-smoke40/current_v3/*new2608041734_01_upper_0_120_r2_20260805*`、`dist/tracking-v3-smoke40/current_v3/*new2608041746_02_upper_0_120_r2_20260805*`。
- legacy CSV/log/PLY：`dist/tracking-v3-smoke40/legacy_compare/*260804*`。
- RT plots / summaries：`dist/tracking-v3-smoke40/analysis_260804_0_120_20260805\new2608041734_01_upper_0_120_r2_20260805\`、`dist/tracking-v3-smoke40/analysis_260804_0_120_20260805\new2608041746_02_upper_0_120_r2_20260805\`。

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

2026-08-01 LP1.1/LP1.2 source 35..50 诊断与当前 owner：

目标：

- 用归档 `latest_2607301352_0_120_provskip_r1/r2` CSV 固定 source `35..50` 的状态机、reference acquire 和 alignment candidate 分类。
- 只打开一个 owner：`TrackingReferenceSurfaceMapService` / `PriorPoseFineAligner` 的 reference fallback 与 candidate generation 质量，不再改 selector、pending 生命周期、validator、ReLOC 或 GO 权重。

事实：

- 两次 provskip run 在 source `35..50` 的 accepted/deferred/start/confirm/reason/selected candidate 字段完全一致。
- V3 source `36` 是唯一 normal accepted；source `35/37-40` 为 candidate invalid / no usable selected pose；source `41-50` 有 `ProjectiveMapAssociation` candidate，但被 validator 以 `LowCorrespondence` / `HighResidual` 拒绝。
- source `41-50` 的 reference fallback 来自 point-map/projective path，reference valid count 约 `1880 -> 756`、overlap `0.899 -> 0.392`，但 fine candidate corr 只有 `852 -> 352`、residual 约 `0.94 -> 1.35`，不足以发布 world pose。
- legacy 同段不是 ReLOC 救回：source `41-46/48/49` 为 `initSource=particle` + normal ICP 成功，corr `2474..4424`；source `39/40` 的 ReLOC 触发但失败。

非目标：

- 不放宽 validator / ReLOC gate。
- 不把 unconfirmed provisional 或 invalid fallback 当 accepted / graph node。
- 不进入 GO-4A refusion、不发布 optimized mesh、不调 pose graph 权重。

预计 touched files：

- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp` 或 `src/TrackingV3/Align/PriorPoseFineAligner.cpp`
- 对应 focused contract test
- `docs/planning/progress.md`

退出标准：

1. 合约测试锁住：weak TSDF/raycast reference 不应过早被 point-map fallback 隐式改写为可选择的 final candidate，或 aligner 必须保留更高质量 reference-based candidate 参与选择。
2. `TrackingV3ContractTest --group all` 和 Release `SlamSample` build 通过。
3. 最新数据 `0..120` 用唯一 tag 至少复跑两次并立即归档 CSV/stdout/log，报告 source `35..50` 分类、visible world poses、missing ranges、graph summary。

2026-08-01 LP1.2 continuation / explicit TSDF fallback owner：

目标：

- 继续只处理 LP1 前端可达性；本轮 owner 收窄到 `TrackingFusionSurfaceMap` 的 explicit `TsdfRaycast` reference 失败后 fallback 顺序。
- 不修改 validator / ReLOC / GO 权重，不把 rejected pose 发布成 world pose，不发布 optimized mesh。

新增事实：

- 当前补丁状态下 `TrackingV3ContractTest --group all` 通过，`SlamSample` Release build 通过。
- 最新数据 `0..120` 复跑两次 `latest_2607301352_0_120_lp1_candidate_r1/r2_20260801`：均为 `34/121` visible world poses，`provisionalConfirmed=2`，missing source `5;21;35;37-120`，source `35..50` 分类与 provskip 基线完全一致。
- source `41..50` 的 `TrackingV3ReferenceDiagnostics` 显示 `requestedSource=tsdfRaycast`、`allowReferenceRescue=0`、`tsdfRaycastDecision=qualityRejected` 后直接 `selectedCandidate=pointMap` / `pointMapDecision=fallback`；`mapProjective` 和 `guide` 均 `notEvaluated`。
- 试验性放开 `LegacyRaycastParticleCoarseAligner` 接受 `ProjectiveMapAssociation` 无效：复跑 `latest_2607301352_0_120_coarse_projective_r1/r2_20260801` 仍为 `34/121`，source `41..50` 的 `coarseAttempted=0`，因为裸 pointMap fallback 没有 `orderedReferenceFrame` / native ordered reference；该代码改动已撤回。
- PowerShell 读源码时出现一次字符串插值 `"$p:$s"` 解析错误，已改用 `-f` 格式化重跑。

当前判断：

- 阻断不在 coarse source 枚举，也不在 validator 阈值；根因是 explicit TSDF request 在 raycast quality rejected 后立即返回裸 pointMap fallback，绕过 `TrackingFusionSurfaceMap` 已有的 map-projective / guide-frame candidate 逻辑。
- 下一步最小实现：explicit TSDF raycast 低质时不要立即 `returnPointMapFallback()`；先进入现有 projective/guide fallback 候选，只有这些候选失败后再退回裸 pointMap。

退出标准：

1. 合同测试覆盖 explicit TSDF 低质时仍会给 guide/map-projective fallback 机会，而不是直接裸 pointMap。
2. `TrackingV3ContractTest --group all` 和 Release `SlamSample` build 通过。
3. 最新数据 `0..120` 用唯一 tag 复跑两次并归档，报告 visible poses、missing ranges、source `35..50` 分类和 graph gate；若仍 blocked，记录下一个单 owner，不调阈值。

2026-08-01 LP1.2 owner 修正：TrackingReferenceSurfaceMapService hot path：

事实：

- 当前构建补跑 `latest_2607301352_0_120_lp1_explicit_tsdf_fallback_current_r1_20260801` 后仍为 `34/121`，missing `5;21;35;37-120`。
- `TrackingV3ReferenceDiagnostics` 的 source `41/42/49` 仍显示 `selectedCandidate=pointMap`、`tsdfRaycastDecision=qualityRejected`、`mapProjective/guide=notEvaluated`。
- 同次 stdout 中 `TRACKING_V3_REFERENCE_SUMMARY requested=0`，而 `TRACKING_V3_REFERENCE_SERVICE_SUMMARY acquire=125`，证明实际 hot path 是 `TrackingReferenceSurfaceMapService::acquireReference()`，不是 `TrackingFusionSurfaceMap::buildReference()`。

目标：

- 只修 `TrackingReferenceSurfaceMapService` 的 explicit `TsdfRaycast` 弱参考 fallback：当 TSDF/raycast 返回有 native ordered reference 但质量评估为 weak 时，不再立即用裸 pointMap 覆盖掉 reference candidate。

非目标：

- 不调 validator / ReLOC / GO 权重。
- 不新增 retry 或新 fallback 框架。
- 不发布 optimized mesh，不把 rejected pose 当 accepted。

预计 touched files：

- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp`
- focused contract test
- `docs/planning/progress.md`

退出标准：

1. 合同锁住 weak-but-native TSDF reference 不被 pointMap fallback 覆盖。
2. `TrackingV3ContractTest --group all` 与 Release `SlamSample` build 通过。
3. 最新数据 `0..120` 复跑两次归档，报告 source `35..50` 和 gate 状态。

2026-08-01 LP1.2 service-native-reference 修复验证：

实现：

- `TrackingReferenceSurfaceMapService::acquireReference()` 对 weak `TsdfRaycast` reference 增加 native-reference 保留条件：若 TSDF/raycast quality weak 但仍带 `orderedReferenceFrame` 或 legacy native reference view + valid pose，则保留 `TsdfRaycast` reference，不立即落到裸 pointMap fallback。
- `TrackingV3ProjectionContract` 覆盖两条路径：
  - weak TSDF 且无 native reference：仍允许 pointMap fallback。
  - weak TSDF 但有 `LegacyPointImage` native reference view：保留 `TsdfRaycast`，pointMap 未评估。
- 清理掉本轮无效方向：`TrackingFusionSurfaceMap` explicit fallback 改动不在最新 smoke hot path；最终未保留该文件内容 diff。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过，仅既有 CRLF/LF warning。

最新数据两次复跑：

- 配置：`dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json`。
- 数据：`D:\Data\output2607301352_castModel_01\Upper 0..120`。
- `latest_2607301352_0_120_lp1_service_native_view_r1_20260801`：`109/121` world poses，`provisionalConfirmed=7`，missing `5;21;35;37-40;49;73;81-82;107`。
- `latest_2607301352_0_120_lp1_service_native_view_r2_20260801`：`109/121` world poses，`provisionalConfirmed=7`，missing `5;21;35;37-40;49;73;81-82;107`。
- source `41..48` 与 `50` 从裸 pointMap fallback 改为 `selectedCandidate=tsdfRaycast`，source `41` 为 qualityRejected/native reference retained + pending start，source `42` confirmed pending，source `43..48/50` normal accepted。
- graph gate 两次一致：`graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`fallbackUsed=false`、`externalSolverInputReady=true`、`usedSurfaceEdges=25`、`changedPoses=75`、`deltaMax=2.461994mm`、`rotationMax=0.065rad`，但 `refusionGate=Se3BackendNotValidated`，仍不得进入 LP4/refusion publish。

当前判断：

- LP1 主阻断从 `37-120` 长缺口收敛为离散缺口 `37-40/49/73/81-82/107`，G0 repeatability 满足。
- G1 usable overlay 的图侧条件已满足，但 G2 仍 blocked 在显式 SE(3) backend validation gate；不能发布 optimized mesh。
- 下一步不再修 service fallback；应按 runbook 进入 LP3.5：把 `Se3BackendNotValidated` 从固定保护态变成可审计 validation pass/fail，或先专门处理 source `37-40` 局部缺口（按用户优先级决定）。

2026-08-01 LP3.5 explicit SE(3) backend validation gate：

目标：

- 只打开 `OptimizationScheduler` 结果质量 gate owner，把固定 `Se3BackendNotValidated` 保护态改成显式 SE(3) validation pass/fail 证据。
- 合同与 smoke summary 必须打印 `validationPassed`；只有 validation 通过时才允许 `refusionGate=Ready` / `refusionReady=true`。

非目标：

- 不进入 LP4 diagnostic refusion，不生成或发布 optimized mesh。
- 不修改 GO/pose-graph 权重、validator、ReLOC、motion prior、live TSDF 或 accepted truth。
- 不继续 service fallback / source `37-40` 局部缺口 owner。

预计 touched files：

- `src/TrackingV3/Optimization/OptimizationTypes.h`
- `src/TrackingV3/Optimization/OptimizationScheduler.cpp`
- `SlamSample/SlamSample.cpp`
- `tests/TrackingV3GraphOptimizationContract.cpp`
- `docs/planning/progress.md`

退出标准：

1. 合同覆盖 validation pass 与 validation fail：未验证或非法 SE(3) 输出保持 `Se3BackendNotValidated`；通过后才 `Ready`。
2. `TrackingV3ContractTest --group all` 与 Release `SlamSample` build 通过。
3. 最新数据 `0..120` 用唯一 tag 复跑并归档，报告 `validationPassed`、`refusionGate`、world poses 和 graph summary；仍不发布 mesh。

2026-08-01 LP3.5 explicit SE(3) backend validation gate 验证：

实现：

- `OptimizationResult` 增加 `se3BackendValidationPassed`，`SlamSample` summary 以 `validationPassed` 打印。
- `OptimizationScheduler::updateOptimizationQuality()` 在 graph ready、InternalPoseGraph、delta/rotation gate 均通过后，显式校验 overlay 输出 pose 是否为有限、正交、`det≈1`、bottom row `[0,0,0,1]` 的 SE(3)；通过才设置 `refusionGate=Ready` / `refusionReady=true`。
- `TrackingV3GraphOptimizationContract` 覆盖正常 InternalPoseGraph validation pass，以及有限但非 SE(3) pose 的 fail 路径；fail 仍保持 `Se3BackendNotValidated`。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

最新数据两次复跑：

- 配置：`dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json`。
- 数据：`D:\Data\output2607301352_castModel_01\Upper 0..120`。
- `latest_2607301352_0_120_lp35_se3_validation_r1_20260801`：exit `0`；`109/121` world poses；missing `5;21;35;37-40;49;73;81-82;107`；`provisionalConfirmed=7`；edge rows `242`；used surface edges `25`；`validationPassed=true`；`refusionReady=true`；`refusionGate=Ready`；`changedPoses=75`；delta avg/max `1.695329/2.461994mm`；rotation avg/max `0.050946155/0.065000000rad`。
- `latest_2607301352_0_120_lp35_se3_validation_r2_20260801`：exit `0`；`109/121` world poses；missing `5;21;35;37-40;49;73;81-82;107`；`provisionalConfirmed=7`；edge rows `242`；used surface edges `25`；`validationPassed=true`；`refusionReady=true`；`refusionGate=Ready`；`changedPoses=75`；delta avg/max `1.695329/2.461994mm`；rotation avg/max `0.050946155/0.065000000rad`。

当前判断：

- LP3.5 的固定 `Se3BackendNotValidated` blocker 已转为显式 validation pass/fail；最新数据 `0..120` 上 G2 validation gate 通过。
- 本轮未进入 LP4，也未生成/发布 optimized mesh；下一 owner 应是 LP4 versioned diagnostic refusion dry-run，仍需版本隔离和回滚证据后才能讨论 publish。

2026-08-01 LP4.1/LP4.2 versioned diagnostic refusion dry-run：

目标：

- 只打开 `SlamSample` diagnostic export owner：从 `OptimizedPoseOverlay` + `AcceptedFrameStore` committed immutable frame 构建独立 refusion input。
- 生成带 `go4_shadow`、global version、base generation 的诊断 mesh PLY；不替换 `FinalFusionFront.ply`，不触碰 `GetFusionData()` 产品输出。

非目标：

- 不发布 optimized mesh，不写回 `AcceptedFrameStore` / tracking truth / motion prior / live TSDF。
- 不复用 `OutputFusionProjection` cursor，不读取 live TSDF / tracking reference map 作为 refusion 输入。
- 不修改 GO 权重、validator、ReLOC 或前端可达性 owner。

预计 touched files：

- `SlamSample/SlamSample.cpp`
- `docs/planning/progress.md`

退出标准：

1. no-edge / excessive / validation-fail / stale overlay 不生成 diagnostic refusion mesh，并打印 gate reason。
2. validation pass 时生成 `FinalFusionFront_go4_shadow_v<version>_g<generation>.ply`，日志打印 version、base generation、integrated frames、vertices/faces、PCA bbox 和 output fusion cursor before/after，证明不污染 live output projection。
3. `SlamSample` Release build 通过；最新数据 `0..120` smoke 生成并归档 diagnostic shadow mesh，仍不替代 `FinalFusionFront.ply`。

2026-08-01 LP4.1/LP4.2 versioned diagnostic refusion dry-run 验证：

实现：

- `SlamSample` 新增 `ExportTrackingV3Go4ShadowRefusionMesh()`，只在已有 shadow optimization result + overlay + `refusionGate=Ready` + `se3BackendValidationPassed=true` 时运行。
- refusion input 来自 `AcceptedFrameStore::record(commitOrdinal)` 的 committed immutable frame，pose 使用 overlay `globalPose`；临时 `LegacyOctreeTsdfBackend` 独立构建 mesh。
- 不复用 `OutputFusionProjection`，不调用 `componentGraph.extractFinalMesh()`，不写回 `AcceptedFrameStore`，不替换 `FinalFusionFront.ply`。
- 输出文件名为 `FinalFusionFront_go4_shadow_v<globalVersion>_g<baseGeneration>.ply`，归档时额外复制为带 smoke tag 的 PLY。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅既有 CRLF/LF warning。
- mode `off` gate smoke：`latest_2607301352_0_20_lp4_gate_mode_off_20260801`，`attempted=false`、`exported=false`、`gate=NoOptimizationResult`、output projection cursor `0 -> 0`。

最新数据两次 refusion dry-run：

- 数据 / 配置：`D:\Data\output2607301352_castModel_01\Upper 0..120` + `dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json`。
- `latest_2607301352_0_120_lp4_shadow_refusion_r1_20260801`：exit `0`；`validationPassed=true`；`refusionGate=Ready`；`attempted=true`；`exported=true`；file `FinalFusionFront_go4_shadow_v1_g109.ply`，归档 `FinalFusionFront_go4_shadow_latest_2607301352_0_120_lp4_shadow_refusion_r1_20260801.ply`；integrated frames `109`；vertices/faces `81473 / 147203`；PCA bbox `46.872 x 29.020 x 22.630mm`；output projection cursor `0 -> 0`。
- `latest_2607301352_0_120_lp4_shadow_refusion_r2_20260801`：exit `0`；同样 `validationPassed=true`、`refusionGate=Ready`、`attempted=true`、`exported=true`；integrated frames `109`；vertices/faces `81473 / 147203`；PCA bbox `46.872 x 29.020 x 22.630mm`；output projection cursor `0 -> 0`。

当前判断：

- LP4.1/LP4.2 的 versioned diagnostic mesh 已实现并通过最新数据重复性验证；它仍是 diagnostic-only，不进入产品输出路径。
- 下一步按 LP4.4 做 pre/post PLY 与 overlay RT 对照：同段生成当前 live `FinalFusionFront.ply` 与 `go4_shadow` mesh，比较 vertex/face/PCA 和 changed-pose 分布；不能用 PLY 非空当成功。

2026-08-01 LP4.4 pre/post PLY 与 overlay RT 对照：

目标：

- 用同一段 `output2607301352_castModel_01 Upper 0..120` 同时输出当前 live mesh 与 GO-4 shadow diagnostic mesh。
- 只做诊断对照，不发布、不替换 `FinalFusionFront.ply`，不把 PLY 非空当成功。

验证：

- command：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 120 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_120_lp44_prepost_mesh_20260801 120000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- graph：`validationPassed=true`、`refusionReady=true`、`refusionGate=Ready`、`changedPoses=75`、delta avg/max `1.695329/2.461994mm`、rotation avg/max `0.050946155/0.065000000rad`。
- live pre mesh：`FinalFusionFront_pre_latest_2607301352_0_120_lp44_prepost_mesh_20260801.ply`，vertices/faces `46593 / 87829`，PCA bbox `47.876 x 25.168 x 22.350mm`。
- shadow post mesh：`FinalFusionFront_go4_shadow_latest_2607301352_0_120_lp44_prepost_mesh_20260801.ply`，vertices/faces `81473 / 147203`，PCA bbox `46.872 x 29.020 x 22.630mm`。
- shadow refusion summary：attempted/exported `true/true`，file `FinalFusionFront_go4_shadow_v1_g109.ply`，integrated frames `109`，output projection cursor `0 -> 0`。
- overlay top translation deltas：commit/frame `65/73` `2.461994mm`, `64/72` `2.456823mm`, `63/71` `2.344669mm`, `16/17` `2.319157mm`, `17/18` `2.318229mm`；rotation max stays bounded at `0.065rad`.

当前判断：

- LP4 diagnostic refusion 已具备版本隔离、重复性、pre/post mesh 产物和 RT delta 证据。
- 仍不能宣布产品 publish：尚未做局部裂缝视觉/退化判读、DSSI Release 验证、版本 publish API/回滚策略；下一 owner 应进入 LP5 新数据矩阵或 LP6 publish gate 设计，而不是直接替换实时输出。

2026-08-01 LP5 new-data matrix / 260729 前缀复验：

目标：

- 用统一 `0..120` 前缀复验 `output2607291521_castModel_01/Upper` 与 `output2607291530_castModel_02/Upper`，对齐当前 `2607301352 0..120` 基准。
- 记录 world poses、missing、graph gate、validation/refusion gate、pre/post mesh 或 blocked reason。

非目标：

- 不扩大到全量 `0..654/760`，除非前缀证明 gate 进入条件稳定。
- 不调 validator / ReLOC / GO 权重，不修改前端 tracking truth，不发布 optimized mesh。
- 不把 legacy/global-opt RT 混成 V3 truth；本轮只做 V3 shadow + diagnostic refusion 前缀矩阵。

预计 touched files：

- `docs/planning/progress.md`

退出标准：

1. 两组 260729 数据均有唯一 tag 的 stdout/log、TrackingV3 CSV、overlay/edge CSV；若 gate ready，则归档 pre/live mesh 与 go4_shadow mesh。
2. 对每组记录 world-pose 覆盖、missing ranges、provisional confirmed、graph summary、refusion summary 和 mesh PCA。
3. 明确是否可进入更长范围验证；blocked 时记录第一个仍然阻断的 gate。

2026-08-01 LP5 new-data matrix / 260729 前缀复验结果：

输入概况：

- `D:\Data\output2607291521_castModel_01\Upper`：frame dirs `655`，first/last `0/654`，texture RT `617`，texture RT 非相邻近邻候选 top3 为 `270->53 gap=217 trans=3.669mm rot=9.834deg`、`271->53 gap=218 trans=3.742mm rot=10.156deg`、`270->54 gap=216 trans=4.032mm rot=8.410deg`。
- `D:\Data\output2607291530_castModel_02\Upper`：frame dirs `761`，first/last `0/760`，texture RT `690`，texture RT 非相邻近邻候选 top3 为 `174->124 gap=50 trans=1.762mm rot=3.849deg`、`173->124 gap=49 trans=1.857mm rot=3.610deg`、`274->227 gap=47 trans=2.722mm rot=6.081deg`。
- 对照 `D:\Data\output2607301352_castModel_01\Upper`：frame dirs `924`，first/last `0/923`，texture RT `799`，texture RT 非相邻近邻候选 top3 为 `229->167 gap=62 trans=0.377mm rot=2.754deg`、`229->168 gap=61 trans=0.799mm rot=2.725deg`、`164->117 gap=47 trans=0.971mm rot=10.058deg`。

V3 prefix matrix：

- `matrix_2607291521_01_upper_0_120_lp5_20260801`：exit `0`；`28/121` world poses；missing source `9-18;24;26;40-120`；`provisionalConfirmed=3`；`statePromotionDeferred=6`；graph `backend=ShadowLocal`、`fallbackUsed=true`、`fallbackReason=ExternalBackendUnavailable`、`graphAdmissibility=NoUsableSurfaceRevisitEdges`、`externalSolverInputReady=false`、`validationPassed=false`、`refusionReady=false`、`refusionGate=NoUsableSurfaceRevisitEdges`、nodes `29`、sequential edges `21`、surface edges `0`、rejected/switched surface edges `8/13`、changed poses `0`；shadow refusion `attempted=false exported=false gate=RefusionGateNotReady`；pre/live mesh `FinalFusionFront_pre_matrix_2607291521_01_upper_0_120_lp5_20260801.ply` vertices/faces `31400 / 60515`，PCA `41.311 x 19.217 x 10.083mm`。
- `matrix_2607291530_02_upper_0_120_lp5_20260801`：exit `0`；`8/121` world poses；missing source `2-7;11-12;16-120`；`provisionalConfirmed=2`；`statePromotionDeferred=4`；graph `backend=ShadowLocal`、`fallbackUsed=true`、`fallbackReason=ExternalBackendUnavailable`、`graphAdmissibility=NoUsableSurfaceRevisitEdges`、`externalSolverInputReady=false`、`validationPassed=false`、`refusionReady=false`、`refusionGate=NoUsableSurfaceRevisitEdges`、nodes `9`、sequential edges `3`、surface edges `0`、rejected/switched surface edges `1/1`、changed poses `0`；shadow refusion `attempted=false exported=false gate=RefusionGateNotReady`；pre/live mesh `FinalFusionFront_pre_matrix_2607291530_02_upper_0_120_lp5_20260801.ply` vertices/faces `9567 / 17697`，PCA `25.170 x 19.940 x 7.418mm`。
- 注意：`dist\tracking-v3-smoke40\current_v3\FinalFusionFront_go4_shadow_matrix_2607291521_01_upper_0_120_lp5_20260801.ply` 是一次归档脚本误复制的 stale shadow PLY；对应日志明确 `exported=false`，该文件不得作为 LP5 证据引用。

Legacy prefix comparison：

- `legacy_2607291521_01_upper_0_120_lp5_20260801`：exit `0`；`5/121` world poses；missing source `1-2;4;7;9-120`；`ICP_SUMMARY success=4/210`；`RELOC_METRIC success=0/100`；legacy mesh `FinalFusionFront_legacy_2607291521_01_upper_0_120_lp5_20260801.ply` vertices/faces `21837 / 41648`，PCA `24.718 x 17.757 x 6.101mm`。
- `legacy_2607291530_02_upper_0_120_lp5_20260801`：exit `0`；`11/121` world poses；missing source `3;7;9-16;18-24;26-28;30-35;37-120`；`ICP_SUMMARY success=19/215`；`RELOC_METRIC success=1/97`；legacy mesh `FinalFusionFront_legacy_2607291530_02_upper_0_120_lp5_20260801.ply` vertices/faces `19139 / 35073`，PCA `45.398 x 25.805 x 11.106mm`。

当前判断：

- 两组 260729 prefix 均没有 usable surface revisit loop edge，V3 blocked 在前端 graph-visible reachability / `NoUsableSurfaceRevisitEdges`，不应进入 LP4 diagnostic refusion，也不应归档或引用 shadow mesh。
- Legacy 也没有稳定救回 260729 prefix：`2607291530` 有 1 次 ReLOC success，但两组 legacy 都存在长 missing tail；该证据不能用来绕过 V3 front-end gate。
- LP5 下一步不继续扩大 260729；短路径是只把 `2607301352` 作为 latest-good 继续做更长段 `0..260` 验证，检查原始 loop 证据区 `167->229` 是否在当前 LP4 pipeline 下可进入 G1/G2/diagnostic refusion。

2026-08-01 LP5 latest-good `2607301352 0..260` 延伸验证：

运行与归档：

- command：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp5_extend_r1_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：`latest_2607301352_0_260_lp5_extend_r1_20260801.stdout.log`、runtime log `log_latest_2607301352_0_260_lp5_extend_r1_20260801_*`、`TrackingV3WorldPoseDiagnostics_*.csv`、`TrackingV3WorldPoses_*.txt`、`TrackingV3PoseDiagnostics_*.csv`、`TrackingV3ReferenceDiagnostics_*.csv`、`TrackingV3OptimizedPoseOverlay_*.csv`、`TrackingV3PoseGraphEdgeDiagnostics_*.csv`、`FinalFusionFront_pre_latest_2607301352_0_260_lp5_extend_r1_20260801.ply`、`FinalFusionFront_go4_shadow_latest_2607301352_0_260_lp5_extend_r1_20260801.ply`。

结果：

- world poses `161/261`；missing source `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`；目标 texture RT 重访区 `167->229` 落在缺失段内。
- graph summary：`graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`fallbackUsed=false`、`externalSolverInputReady=true`、`validationPassed=true`、`refusionReady=true`、`refusionGate=Ready`、nodes `161`、sequential edges `132`、surface edges `27`、rejected/switched surface edges `132/135`、changed poses `81`、delta avg/max `1.624643/2.459628mm`、rotation avg/max `0.044630676/0.065000007rad`。
- surface revisit summary：total `294`、accepted `162`、rejected `132`，reject reasons `LowCorrespondence=113; GeometryMismatch=19`。
- used surface edges 没有触及 `149..230`；最大 frame gap 的 used edge 是 `120->68 gap=52 residual=0.766 overlap=0.695 corr=89 mismatch=3.636 weight=0.818`，其次为 `124->101 gap=23`、`122->101 gap=21`。因此日志级 Ready 不能解释为原始 loop 区 `167->229` 已可用于 GO-4。
- diagnostic refusion：`attempted=true exported=true gate=Ready`，file `FinalFusionFront_go4_shadow_v1_g161.ply`，integrated frames `161`，vertices/faces `100856 / 183391`，PCA `59.706 x 29.180 x 28.507mm`，output projection cursor `0 -> 0`。
- live pre mesh：`FinalFusionFront_pre_latest_2607301352_0_260_lp5_extend_r1_20260801.ply`，vertices/faces `60405 / 113813`，PCA `59.771 x 27.849 x 26.209mm`。

缺失段诊断：

- source `145..148` 正常 accepted；source `149` 开始 missing，`decisionReason=10`、`recoveryWorkAvailable=1`、reference valid/overlap `64 / 0.640`，但 selected candidate invalid。
- source `151` 触发 ReLOC，`frameSummaryRelocAttempted=1`、`RelocAccepted=0`、`RelocFailureStage=7`；source `152..230` 主要为 `recoveryNoWorkReasonName=lostRecoveryEscalationDeferred`，没有新的 accepted world pose。
- source `231/232/233` 才重新 accepted，其中 `231` starts pending recovery，`232` confirms pending recovery；source `234..236` 再次 missing，source `237/238` 再次 pending/confirmation。

当前判断：

- `2607301352 0..260` 相比旧 `117/261` reachability 有改善到 `161/261`，但 GO-4 原始 loop 区仍不是 graph-visible；本 run 的 `Ready + exported` 只说明早段/中段已有 surface revisit edge 和版本化 refusion能运行，不能作为 `167->229` loop edge 或 publish 证据。
- 下一 owner 仍应落在 front-end recovery/state-machine：重点看 `lostRecoveryEscalationDeferred` 之后是否存在安全的 alternative hypothesis / provisional confirmation 路径；不得用“增加同 anchor 重试频率”或放宽 validator 来硬穿 `149..230`。

2026-08-01 LP5.1 lost-recovery lightweight reacquisition A/B：

目标：

- 不写新 recovery 逻辑，先用已有 `useLostRecoveryLightweightReacquisition` 机制验证 `lostRecoveryEscalationDeferred` 之后是否能安全提供额外 reacquisition work。
- 对照 latest-good `2607301352 0..260`，只看 `149..230` 是否有更多 graph-visible world poses / usable surface edge；若没有，确认此 owner 不是短路径。

非目标：

- 不放宽 validator、ReLOC gate、GO 权重。
- 不恢复 dense same-anchor lost-recovery bypass。
- 不发布 optimized mesh；diagnostic refusion 仍只作为 gate 证据。

预计 touched files：

- `docs/planning/progress.md`
- generated config under `dist\tracking-v3-smoke40\current_v3\`

退出标准：

1. 生成独立 JSON config，明确 `useLostRecoveryLightweightReacquisition=true`，保留 batchEnd GO 配置。
2. `2607301352 0..260` 用唯一 tag 运行并归档 stdout/log/CSV/edge/overlay/pre/shadow PLY。
3. 对比 baseline `161/261`、missing `149-230`、used surface edges 是否触及 `149..230`；若未改善，停止此配置方向。

2026-08-01 LP5.1 lost-recovery lightweight reacquisition A/B 结果：

配置：

- 生成 `dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd_lwreacq.json`，相对 baseline 只显式增加 `trackingV3.pipeline.useLostRecoveryLightweightReacquisition=true`、`lostRecoveryLightweightReacquisitionStride=8`、`lostRecoveryLightweightReacquisitionMinDeferredFrames=0`，`globalOptimization.mode=batchEnd` 保持不变。

运行与归档：

- command：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd_lwreacq.json v3-smoke latest_2607301352_0_260_lp51_lwreacq_r1_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：stdout/runtime log、`TrackingV3WorldPoseDiagnostics_*.csv`、`TrackingV3WorldPoses_*.txt`、`TrackingV3PoseDiagnostics_*.csv`、`TrackingV3ReferenceDiagnostics_*.csv`、`TrackingV3OptimizedPoseOverlay_*.csv`、`TrackingV3PoseGraphEdgeDiagnostics_*.csv`、`FinalFusionFront_pre_*.ply`、`FinalFusionFront_go4_shadow_*.ply`。

结果：

- 明显回退：world poses 从 baseline `161/261` 降为 `34/261`；missing source 变为 `5;21;35;37-260`，目标 `149..230` 完全不可见。
- runtime summary：`lostRecoveryFrames=226`、`lostRecoveryEscalationsAllowed=1`、`lostRecoveryLightweightSkipped=193`、`lostRecoveryLightweightReacquisitionAllowed=28`；coarse attempts 仅 `45`，provisionalRecovery `2/2`。
- graph 虽仍 `Ready`，但只有 nodes `34`、surface edges `9`、changed poses `18`；diagnostic shadow mesh 只集成 `34` frames，vertices/faces `22889 / 42317`，PCA `23.419 x 22.763 x 14.472mm`。
- live pre mesh vertices/faces `18539 / 34814`，PCA `24.829 x 22.301 x 13.964mm`。

当前判断：

- 直接打开现有 lightweight reacquisition 不是短路径；它通过 stride skip 让长 lost-recovery 段更早冻结，回退到 `37-260`。
- 不继续试 `stride=1` 或 dense same-anchor retry；这会重新进入已验证的坏方向。下一步应回到 baseline，聚焦为什么 source `149/150` 在 reference valid/overlap 仍可观时 selected alignment candidate invalid，以及为什么 source `151` 后只有 deferred 而没有安全 alternative hypothesis。

2026-08-01 LP5.1 current legacy `2607301352 0..260` 对照：

运行与归档：

- command：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 SlamSample\algPara.json finish legacy_2607301352_01_upper_0_260_lp51_current_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：stdout/runtime log、`LegacyWorldPoseDiagnostics_legacy_2607301352_01_upper_0_260_lp51_current_20260801.csv`、`LegacyWorldPoses_*.txt`、`LegacyWorldPoseSummary_*.json`、`FinalFusionFront_legacy_2607301352_01_upper_0_260_lp51_current_20260801.ply`。

结果：

- legacy 当前构建 `169/261` world poses；missing source `1-2;21;28;31;34-35;38-39;46;49;51;57-58;66-67;72-73;79;81-82;92;97;104;107-108;114-115;120;122;127;133;136;146;149-152;154;157;162;166-167;178-179;192;194-205;207-238;243;246`。
- legacy mesh vertices/faces `66615 / 123255`，PCA `61.907 x 30.545 x 28.158mm`。
- legacy `ICP_SUMMARY success=168/279`，`relocTriggered=33`，`relocSuccess=5`；ReLOC success source `3;36;109;180;239`。
- 在 `140..245`，legacy valid ranges 为 `140-145;147-148;153;155-156;158-161;163-165;168-177;180-191;193;206;239-242;244-245`，missing ranges 为 `146;149-152;154;157;162;166-167;178-179;192;194-205;207-238;243`。
- 关键：legacy 的 `153..206` 多数成功是 `initSource=particle` + normal ICP，非 ReLOC；`239` 是一次 `reloc_particle` ReLOC success 后接 `240..242/244..245` particle ICP。

当前判断：

- source `149..152` 同时困住 V3 与 legacy，不是 V3-only；但 legacy 随后能用普通 particle ICP 间歇承接 `153..206`，V3 baseline 却持续 missing 到 `231`。
- 下一 owner 不应修改 ReLOC internals；应查 V3 lost-recovery deferred 状态下 primary/particle rough + legacy ICP rescue 为什么没有像 legacy 一样承接 `153..206` 的普通 particle ICP 成功。

2026-08-01 LP5.2 guide stale-restart reference A/B：

目标：

- 不改代码，测试已有 `allowGuideFrameStaleRestartRecovery` 是否能在现有限制下提供更稳定 reference，而不是使用裸 pointMap 或 dense retry。
- 对照 baseline `2607301352 0..260`，检查 `153..206` 是否能出现 V3 accepted world poses，并检查是否触及目标 loop 区 `167->229`。

非目标：

- 不放宽 `maxGuideFrameStaleRestartStepMm=8.0`、`maxGuideFrameStaleRestartRotationRad=0.15`、`minGuideFrameStaleRestartFrameGap=8`。
- 不修改 ReLOC、validator、GO 权重、motion prior 或 publish path。

预计 touched files：

- `docs/planning/progress.md`
- generated config under `dist\tracking-v3-smoke40\current_v3\`

退出标准：

1. 生成独立 JSON config，只打开 `trackingV3.reference.allowGuideFrameStaleRestartRecovery=true`。
2. `2607301352 0..260` 用唯一 tag 运行并归档 stdout/log/CSV/edge/overlay/pre/shadow PLY。
3. 对比 baseline `161/261`、V3 missing `149-230`、legacy valid `153..206` 是否有改善；无改善则停止此方向。

2026-08-01 LP5.2 guide stale-restart reference A/B 结果：

配置：

- 生成 `dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd_guide_stale.json`，相对 baseline 只改 `trackingV3.reference.allowGuideFrameStaleRestartRecovery=true`；`maxGuideFrameStaleRestartStepMm=8.0`、`maxGuideFrameStaleRestartRotationRad=0.15`、`minGuideFrameStaleRestartFrameGap=8` 未改。

运行与归档：

- command：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd_guide_stale.json v3-smoke latest_2607301352_0_260_lp52_guide_stale_r1_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：stdout/runtime log、`TrackingV3WorldPoseDiagnostics_*.csv`、`TrackingV3WorldPoses_*.txt`、`TrackingV3PoseDiagnostics_*.csv`、`TrackingV3ReferenceDiagnostics_*.csv`、`TrackingV3OptimizedPoseOverlay_*.csv`、`TrackingV3PoseGraphEdgeDiagnostics_*.csv`、`FinalFusionFront_pre_*.ply`、`FinalFusionFront_go4_shadow_*.ply`。

结果：

- 与 baseline 完全一致：world poses `161/261`，missing source `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`。
- graph summary 与 baseline 一致：nodes `161`、surface edges `27`、changed poses `81`、`validationPassed=true`、`refusionGate=Ready`。
- reference summary 确认配置生效：`guideAllowStaleRestart=true`，但 `guideStaleRestartBypass=0`、`guideStaleRestartRecovery=0`；`TrackingV3ReferenceDiagnostics` 中 `guideStaleRestartRecovery` rows `0`。
- diagnostic shadow mesh 与 baseline 一致：integrated frames `161`，vertices/faces `100856 / 183391`，PCA `59.706 x 29.180 x 28.507mm`；live pre mesh vertices/faces `60405 / 113813`，PCA `59.771 x 27.849 x 26.209mm`。

当前判断：

- guide stale-restart gate 没有触发，不是短路径。
- 当前更具体的差异：V3 在 `153..206` 的 `LegacyIcpReference` candidate 大多固定参考只有 `4745/8202` 点或 corr/overlap 为 0，legacy 当前构建在同区间多次用 `initSource=particle` + normal ICP 成功，reference 为 full `169600` 点。下一 owner 应查 V3 lost-recovery reference request 是否在长缺口里错误绑定了过小 tracking-reference map，而不是继续增加 retry 次数或打开 stale-restart。

2026-08-01 LP5.3 lost-recovery deferred native-reference owner：

目标：

- 只打开 `TrackingAttemptOrchestrationWorkflow` / reference request owner，处理 source `149` 后同一 accepted anchor 的 lost-recovery escalation 已使用但后续帧只走小 tracking reference 的问题。
- baseline 证据：`2607301352 0..260` 中 legacy 在 `145..206` 有 `37` 个有效 world pose，V3 只有 `145..148`；V3 `153..206` 多数 `legacyIcpFixedValid=4745` 或 `8202`，legacy 同段普通 particle ICP 使用 `referValid=169600`。

非目标：

- 不放宽 validator、ReLOC gate、GO/pose-graph 权重或 ICP 阈值。
- 不重新打开 lightweight reacquisition、dense same-anchor bypass、ReLOC internals、motion prior 或 publish/refusion path。
- 不把 deferred frame 写入 accepted truth / `AcceptedFrameStore` / live TSDF。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`
- focused contract under `tests/TrackingV3WorkflowContract.cpp` or nearest existing workflow/pipeline retry contract。

退出标准：

1. lost-recovery escalation 已使用且同 anchor 已出现 deferred frame 后，后续 TsdfRaycast reference request 走现有 native recovery reference path。
2. `TrackingV3ContractTest --group all` 通过，`SlamSample` Release 构建通过。
3. 用唯一 tag 复跑 `D:\Data\output2607301352_castModel_01\Upper 0..260` 并归档 stdout/runtime log/CSV/edge/overlay/pre/shadow PLY；若 `153..206`、world pose count 或 `167->229` graph-visible 不改善，停止该 owner 并记录失败。

2026-08-01 LP5.3 lost-recovery deferred native-reference owner 结果：

实现尝试：

- 临时把 `TrackingAttemptOrchestrationWorkflow::prepareFrame()` 的 `sustainedLostRecoveryNeedsDenseLegacyIcp` 判定从 `deferred >= legacyIcpFailureRelocThreshold` 改为 `deferred > 0`，使同 anchor 已 deferred 后的 TsdfRaycast 请求更早走 existing native recovery reference path。
- 临时补充 `TrackingV3RecoveryPipelineContract` 断言 deferred 后的 TsdfRaycast request 需要 `requireNativeLegacyReference`。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- 首次 `TrackingV3ContractTest --group all` 暴露旧断言仍要求 `lostRecoveryLightweightLegacyIcpSkippedCount > 0`；按尝试语义调整后，全组通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp53_native_deferred_r1_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：`latest_2607301352_0_260_lp53_native_deferred_r1_20260801.stdout.log`、runtime log、`TrackingV3WorldPoseDiagnostics_*.csv`、`TrackingV3WorldPoses_*.txt`、`TrackingV3PoseDiagnostics_*.csv`、`TrackingV3ReferenceDiagnostics_*.csv`、`TrackingV3OptimizedPoseOverlay_*.csv`、`TrackingV3PoseGraphEdgeDiagnostics_*.csv`、`FinalFusionFront_pre_*.ply`、`FinalFusionFront_go4_shadow_*.ply`。

结果：

- 不合格并已撤回源码/测试改动：world poses 从 baseline `161/261` 回退到 `138/261`；missing source 变为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-260`。
- 目标 loop 区 `167->229` 仍完全不 graph-visible；`145..260` 只有 `145-148;231-233` 有 world pose。
- graph 仍显示 `Ready` / `validationPassed=true` / `refusionGate=Ready`，但 nodes 只有 `138`，diagnostic mesh `FinalFusionFront_go4_shadow_v1_g138.ply` 只集成 `138` frames，vertices/faces `98453 / 178589`，PCA `59.512 x 28.834 x 28.302mm`。
- native recovery projection 确实被更多使用：`recoveryOrdinal=138`，ReLOC summaries 出现 `refNativeValid=116430/128094`；但 primary path 的 `153..206` 仍主要 `legacyIcpFixedValid=4745`、corr/overlap 低，不能承接 legacy 的 `153..206` 普通 particle ICP 成功段。
- 额外副作用：尾段 `234..260` 从 baseline 只缺 `234-236;243` 回退为全缺，说明“更早 dense/native”会污染后续候选选择/状态，不是安全短路径。

当前判断：

- 不保留 LP5.3 代码；该 owner 证明 “提前 sustained/native flag” 不是解法。
- 下一 owner 应更低一层：比较 legacy `initSource=particle` 成功时的 rough particle pose 与 V3 `MotionPriorSource::ParticleFallback`/coarse result 在 `153..206` 的初始位姿差异，重点查 V3 particle rough search / search center / accepted-anchor reference，而不是继续改 lost-recovery gate 或 reference flag。

2026-08-01 LP5.4 low-observable raycast legacy-ICP reference owner：

目标：

- 只打开 `PriorPoseFineAligner` / legacy ICP reference owner，处理 `2607301352 0..260` 长缺口中 TSDF raycast reference 极低可观测（`reference.validCount` 常为 `0/6/8/64`、`sourceValidCount=4745/8202`）时仍把 legacy ICP 固定参考限制在小 raycast frame 的问题。
- baseline 对齐证据：V3 `153..206` 多数 `legacyIcpFixedValid=4745` 且 corr/overlap 为 0；legacy 同段多次用 full previous-frame reference（`referValid=169600`）+ `initSource=particle` + normal ICP 成功，如 `153/155/158/181/206`。

非目标：

- 不放宽 validator、ReLOC gate、GO/pose-graph 权重或 ICP 阈值。
- 不修改 ReLOC internals、motion-prior fallback、AcceptedFrameStore、live TSDF、publish/refusion path。
- 不保留 LP5.3 “更早 sustained/native flag” 尝试。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Align/PriorPoseFineAligner.cpp`
- focused contract under `tests/TrackingV3PoseAlignContract.cpp`。

退出标准：

1. legacy ICP candidate 在 low-observable TsdfRaycast reference 且存在 `lastAcceptedFrame/lastAcceptedPose` 时，使用 last accepted full frame/pose 作为固定参考；普通 ordered/native reference 路径不变。
2. `TrackingV3ContractTest --group all` 通过，`SlamSample` Release 构建通过。
3. 用唯一 tag 复跑 `D:\Data\output2607301352_castModel_01\Upper 0..260` 并归档 stdout/runtime log/CSV/edge/overlay/pre/shadow PLY；若 `153..206`、world pose count 或 `167->229` graph-visible 不改善，停止该 owner 并记录失败。

2026-08-01 LP5.4 low-observable raycast legacy-ICP reference owner 结果：

实现尝试：

- 临时在 `PriorPoseFineAligner` 中加入 low-observable TsdfRaycast 判定：当 `reference.quality.validCount < 512` 且有 `lastAcceptedFrame/lastAcceptedPose` 时，仅 legacy ICP candidate 使用 last accepted frame/pose 作为 fixed reference。
- 临时补充 `TrackingV3PoseAlignContract` 断言 low-observable raycast 会让 legacy ICP fixed reference 使用 last accepted full frame。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke command：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp54_lowobs_legacyicp_r1_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 注意：该 smoke 从 repo 根目录运行，标准输出文件先写到 `D:\code\slam-refactor\`，随后已按 tag 复制归档到 `dist\tracking-v3-smoke40\current_v3\`；stdout 归档为 `latest_2607301352_0_260_lp54_lowobs_legacyicp_r1_20260801.stdout.log`，runtime log 为 `log_latest_2607301352_0_260_lp54_lowobs_legacyicp_r1_20260801_2`。
- `FinalFusionFront_go4_shadow_latest_2607301352_0_260_lp54_lowobs_legacyicp_r1_20260801_stale_do_not_use.ply` 是第一次错误归档时从旧 `current_v3` 标准文件复制出的 stale 文件；本次 LP5.4 run 的 refusion `attempted=false/exported=false`，不要引用该 shadow PLY。

结果：

- 不合格并已撤回源码/测试改动：world poses 从 baseline `161/261` 退化到 `1/261`，missing source `1-260`。
- pose graph 退化：`graphAdmissibility=NoUsableSurfaceRevisitEdges`、`backend=ShadowLocal`、`fallbackUsed=true`、`externalSolverInputReady=false`、`validationPassed=false`、`refusionGate=NoUsableSurfaceRevisitEdges`、nodes `1`、surface edges `0`、changed poses `0`。
- diagnostic refusion 未执行：`attempted=false`、`exported=false`、gate `RefusionGateNotReady`。
- failure signature：source `1/2/4/5/149/153/181/206/231/234` 的 legacy ICP fixed reference 均变为 early single-frame reference `fixedValid=12611`，corr 多为 `0`、ret `7`；该改法把所有后续帧绑定到过早 last accepted anchor，污染了全程 tracking。
- live mesh 只剩 bootstrap reference：`FinalFusionFront.ply` vertices/faces `1880 / 2766`，PCA `15.866 x 12.724 x 5.852mm`。

当前判断：

- 不保留 LP5.4 代码；“low raycast -> last accepted full frame” 范围过宽，会把 early anchor 固定参考强行用于全程。
- 下一 owner 不应再改 fine aligner reference fallback。更短的方向是诊断/约束 motion-prior particle rough 的 anchor 选择：只允许接近 legacy 的 contiguous particle rough search center，而不是把 non-contiguous lastAcceptedFrame 当通用 ICP fixed reference。

2026-08-01 LP5.5 existing pipeline reference preference A/B：

目标：

- 不写 C++，先用现有 `trackingV3.pipeline.preferTsdfRaycastReference=false` 验证 recovery particle retry 是否需要绕开长缺口中的小 TSDF raycast reference。
- baseline 证据：`2607301352 0..260` source `149..206` 中只有 `149/150` 尝试 particle retry；`151..206` 均为 `lostRecoveryEscalationDeferred`，主路径仍请求 TsdfRaycast，`153..206` 多数 `tsdfRaycastSourceValid=4745`、`legacyIcpRetVal=7`。

非目标：

- 不修改 C++、validator、ReLOC、GO/pose-graph 权重、AcceptedFrameStore、motion prior state、live TSDF 或 refusion publish path。
- 不保留任何生成标准 CSV/PLY 的未归档状态。

退出标准：

1. 用唯一 tag 跑 `D:\Data\output2607301352_castModel_01\Upper 0..260` 并归档 stdout/runtime log/CSV/edge/overlay/pre/shadow PLY。
2. 若 world pose count 低于 baseline `161/261` 或 `149..230` 无改善，停止该配置方向；若改善，再决定是否需要 C++ owner。

2026-08-01 LP5.5 existing pipeline reference preference A/B 结果：

验证：

- 首次 config `algPara_go3r_weight015_batchEnd_prefer_projective.json` 仅写 `pipeline.preferTsdfRaycastReference=false`，但 runtime 仍打印 `preferTsdfRaycastReference=true`；原因是 `fallbackPolicy=legacyRaycastParticleReferenceRescue` 在 `readPipelineOptions()` 后覆盖 pipeline options。已归档 tag `latest_2607301352_0_260_lp55_prefer_projective_r1_20260801`。
- 有效 config `algPara_go3r_weight015_batchEnd_prefer_projective_effective.json` 改为 `fallbackPolicy=default`，显式保留 legacyRaycastParticleReferenceRescue 等价 reference/motion/pipeline 选项，仅令 `preferTsdfRaycastReference=false`。runtime 确认 `policy=default`、`preferTsdfRaycastReference=false`。已归档 tag `latest_2607301352_0_260_lp55_prefer_projective_effective_r1_20260801`。

结果：

- 无效首次 A/B 与 baseline 一致：world poses `161/261`，missing source `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`；`149..230` 仍全缺；particle retry 仍只有 source `149/150`。
- 有效 A/B 明显退化：world poses `34/261`，missing source `5;21;35;37-260`；live mesh vertices/faces `18539 / 34814`，PCA `24.829 x 22.301 x 13.964mm`。
- 有效 A/B 在 source `35..50` 只保留 source `36` accepted，`37..50` 大多 `lostRecoveryEscalationDeferred`；reference diagnostics 显示 request 名义上为 `projectiveMapAssociation`，但 selected 仍为 `tsdfRaycast` 且 mapProjective `notEvaluated`，早段 tracking reference 更新只剩 `32` frames。

当前判断：

- 不保留 LP5.5 配置方向；全局关闭 `preferTsdfRaycastReference` 不是短路径。
- 下一 owner 必须是 C++ 局部逻辑：只在 bounded lost-recovery deferred 后允许一个受限 particle-prior recovery attempt，不能全局切 reference preference，也不能再改 fine-aligner fixed reference fallback。

2026-08-01 LP5.6 bounded deferred particle-prior recovery owner：

目标：

- 只打开 `TrackingAttemptOrchestrationWorkflow` 的 bounded lost-recovery deferred 分支。
- 当同一 anchor 的 lost-recovery escalation 已用过、当前帧仍需要 alternative hypothesis 时，不再直接停止；只允许一个 particle-prior retry recovery path，禁用 legacy reference rescue / Tsdf retry 全套重试。
- particle-only path 仅用于诊断/恢复当前帧候选，不回写 accepted truth、motion prior state、live TSDF 或 refusion publish。

非目标：

- 不修改 ReLOC internals、validator、GO/pose-graph 权重、fine-aligner fixed-reference fallback、TrackingReferenceSurfaceMapService 或 config fallbackPolicy。
- 不放宽任何 residual/corr/overlap 阈值，不把 ReLOC continuation 当 loop edge。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`
- focused contract in `tests/TrackingV3RecoveryPipelineContract.cpp` 或最近现有 pipeline retry contract。

退出标准：

1. 合同覆盖 deferred 分支会继续发起 particle-prior retry，但不会打开 legacy reference rescue/Tsdf retry。
2. `TrackingV3ContractTest --group all` 和 `SlamSample` Release build 通过。
3. 用唯一 tag 复跑 `2607301352 0..260` 并归档；若 world poses 低于 `161/261` 或 `149..230` 无改善，撤回该 owner。

2026-08-01 LP5.6 bounded deferred particle-prior recovery owner 结果：

实现尝试：

- 临时修改 `TrackingAttemptOrchestrationWorkflow`：同 anchor lost-recovery escalation 被 deferred 时，不再直接 return；用局部 `BasicTrackingPipelineOptions` 副本禁用 `retryRecoverableWithTsdfRaycastReference` / `retryRecoverableWithLegacyIcpReference`，只保留 particle-prior retry，并以 recovery context 的 `sustainedLostRecoveryNeedsDenseLegacyIcp=true` 允许 particle retry 走 legacy ICP/native reference。
- 临时修改 `TrackingV3RecoveryPipelineContract`：旧 deferred no-work 断言改为 deferred 后有 particle-prior retry，且不跑 Tsdf retry。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp56_deferred_particle_r1_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：stdout、runtime log、`TrackingV3WorldPoseDiagnostics_*.csv`、`TrackingV3WorldPoses_*.txt`、`TrackingV3PoseDiagnostics_*.csv`、`TrackingV3ReferenceDiagnostics_*.csv`、`TrackingV3OptimizedPoseOverlay_*.csv`、`TrackingV3PoseGraphEdgeDiagnostics_*.csv`、`FinalFusionFront_pre_*.ply`、`FinalFusionFront_go4_shadow_*.ply`。

结果：

- 不合格并已撤回源码/测试改动：world poses 仍为 baseline `161/261`；missing source 仍为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`，`149..230` 仍全缺。
- LP5.6 确实让 source `149..206` 的 primary summary 中 particle retry 从 baseline `149/150` 扩大到 `57` 个 source，但没有产生 accepted pose。
- 关键失败签名未变：source `153/190/206` 等 particle retry 仍使用 `legacyIcpFixedValid=4745` 的小 TSDF reference，corr 多为 `0` 或低值，`legacyIcpRetVal=7`；`TrackingV3ReferenceDiagnostics` 中 source `153` 额外 particle row 仍为 `requestedSource=tsdfRaycast`、`tsdfRaycastNativeValid=0`、`tsdfRaycastSourceValid=4745`、`tsdfRaycastValid=0`。
- graph/refusion 表面仍为 Ready，但只覆盖原早/中段：diagnostic mesh 与 baseline 等价，live pre mesh vertices/faces `60405 / 113813`，PCA `59.771 x 27.849 x 26.209mm`。

当前判断：

- 不保留 LP5.6 代码；“多跑 particle retry”不是解法。
- 已排除三个短路径：全局 projective preference、deferred particle-only retry、fine-aligner last accepted full-frame fallback。
- 下一 owner 应查 `TrackingReferenceSurfaceMapService` / tracking reference TSDF guide 更新为什么在 source `153..206` 仍只提供 `4745` 小 reference；目标是让 recovery reference 局部拿到 legacy 同段的 full `169600` 风格 ordered/native reference，但必须锚定当前/相邻 tracking chain，不能把 early lastAccepted 当全程 fixed reference。
- 撤回后重新验证：`TrackingV3ContractTest --group all` 通过，`SlamSample` Release build 通过，`git diff --check` 仅剩既有 CRLF/LF warning。

LP5.4 失败补充诊断：

- 失败 run 从 source `1` 就满足 `frameSummaryRecoveryInitialLegacyIcpReferenceRescueAllowed=1`，临时 low-reference fallback 因此把 fixed reference 改成 source `0/1` 的 early anchor，导致 source `1/2/4/5/149/153` 等均用 `fixedValid=12611` 并 ret `7`。
- baseline source `1/2/4` 原本是 normal accepted，legacy ICP fixed reference 分别约 `10818/11768/19836` 且 corr `1408..4097`、ret `0`；LP5.4 不是局部修复，而是破坏了 early normal tracking reference。
- baseline source `149` 的 legacy ICP rescue allowed，source `153` 起变成 `lostRecoveryEscalationDeferred`；这说明下一步要在 `RecoveryAttemptWorkflow` / motion-prior candidate 侧约束“何时允许 full previous-frame particle/ICP”，不能在 `PriorPoseFineAligner` 里按 low reference 全局替换。

2026-08-01 LP5.7 native recovery raycast view owner:

目标：

- 只打开 `LegacyOctreeTsdfBackend::buildReference` 的 native recovery raycast view 选择。
- 当前证据：`2607301352 0..260` source `153..206` 的 recovery / particle rows 仍以 `lastAcceptedFrameId=149` 生成 `legacyIcpFixedValid=4745` 的小 raycast fixed reference；legacy 同段用 particle rough + normal ICP，对 `referValid=169600` 的完整参考成功。
- 根因候选：`LegacyOctreeTsdfBackend` 在有 `lastAcceptedPose` 时总用 last accepted pose 做 raycast view，导致 require-native recovery 的 `predictedPose` / particle hypothesis 没有影响 fixed reference 视角。

非目标：

- 不修改 ReLOC internals、validator、GO/pose-graph 权重、fallbackPolicy、AcceptedFrameStore、motion prior state、live TSDF 或 refusion publish path。
- 不增加 retry 次数，不使用 early lastAccepted full-frame 作为 fine-aligner fallback，不全局切 projective preference。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp`
- focused contract in `tests/TrackingV3LegacyTsdfContract.cpp` if an existing raycast-view contract can cover it cheaply.

退出标准：

1. 合同证明 native legacy reference request 使用 predicted pose 作为 raycast view，而普通 request 仍保留 lastAccepted pose 行为。
2. `TrackingV3ContractTest --group all` 和 `SlamSample` Release build 通过。
3. 用唯一 tag 复跑 `2607301352 0..260` 并归档；若 world poses 低于 baseline `161/261` 或 `149..230` 无改善，撤回该 owner。

2026-08-01 LP5.7 native recovery raycast view owner 结果：

实现尝试：

- 临时修改 `LegacyOctreeTsdfBackend::buildReference()`：当 `SurfaceMapReferenceRequest.requireNativeLegacyReference=true` 且 `predictedPoseValid=true` 时，用 `predictedPose` 作为 raycast view pose；普通 request 仍优先 `lastAcceptedPose`。
- 临时补充 `TrackingV3LegacyTsdfContract`：普通 request 保持 last-accepted view pose，native recovery request 使用 predicted view pose。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp57_native_recovery_view_r1_20260801 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：stdout、runtime log、world/pose/reference/overlay/edge CSV、`FinalFusionFront_latest_2607301352_0_260_lp57_native_recovery_view_r1_20260801.ply`、`FinalFusionFront_go4_shadow_latest_2607301352_0_260_lp57_native_recovery_view_r1_20260801.ply`。

结果：

- 不合格并已撤回源码/测试改动：world poses 从 baseline `161/261` 退化到 `34/261`；missing source `5;21;35;37-260`。
- source `149/153/181/190/231` 多数退化为 `lostRecoveryEscalationDeferred` 且 `legacyIcpFixedValid=0`；source `206` 虽然 fixed reference 变为 `23696`，但 corr `0`、ret `7`，仍不可用。
- graph 表面仍 `Ready` / `validationPassed=true` / `refusionGate=Ready`，但 nodes 只有 `34`，used surface edges `9`，changed poses `18`，不能覆盖目标 loop 区。
- diagnostic refusion 只集成 `34` frames：`FinalFusionFront_go4_shadow_v1_g34.ply` vertices/faces `22889 / 42317`，PCA `23.419 x 22.763 x 14.472mm`；live pre mesh `18539 / 34814`，PCA `24.829 x 22.301 x 13.964mm`。
- failure signature：把 native recovery raycast 视角切到 predicted pose 会破坏早段 tracking reference 更新，trackingReferenceFrames 仅 `32`，tracking reference TSDF 的 acceptedInputPoints 降到 `2219264`，从 source `37` 后基本不可达。

当前判断：

- 不保留 LP5.7；“native recovery raycast view = predictedPose” 不是安全短路径。
- 这进一步说明卡点不是单一 raycast view pose，而是 lost-recovery / particle rough / reference guide 的 owner 组合问题；下一步应只做诊断字段，证明 `requireNativeLegacyReference` 分支的 guide source、raycast view pose、native fixed valid、particle rough center 与 legacy `initSource=particle` 成功段的差异，不再先改行为。

2026-08-01 LP5.8 reference / particle handoff diagnostic-only owner：

目标：

- 只打开现有 diagnostics 链路，补齐 `2607301352 0..260` source `153..206` 需要的 reference / particle / fixed-reference handoff 字段。
- 证明每帧是否请求 native legacy reference、reference service 是否走 dedicated native map、raycast view pose 来源是 lastAccepted 还是 predicted、fine aligner reference 是否携带 native view、legacy ICP 是否实际用 native fixed reference、particle rough 是否使用 predicted search center。

非目标：

- 不修改 tracking 行为、ReLOC internals、validator、GO/pose-graph 权重、fallbackPolicy、AcceptedFrameStore、motion prior state、live TSDF 或 refusion publish path。
- 不增加 retry 次数，不改变 raycast view 选择，不把 ReLOC continuation 当 loop edge。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Reference/TrackingReferenceDiagnostics.h`
- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp`
- `src/TrackingV3/Coarse/CoarseAlignmentTypes.h`
- `src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.cpp`
- `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp`
- `src/TrackingV3/Align/PriorPoseFineAligner.h`
- `src/TrackingV3/Align/PriorPoseFineAligner.cpp`
- `SlamSample/SlamSample.cpp`

退出标准：

1. `TrackingV3PoseDiagnostics.csv` 和 `TrackingV3ReferenceDiagnostics.csv` 包含上述诊断字段，便于直接对照 legacy `ICP_METRIC initSource=particle` 成功段。
2. `TrackingV3ContractTest --group all` 和 `SlamSample` Release build 通过。
3. 若代码构建通过，再用唯一 tag 复跑 `2607301352 0..260` 并立即归档；本轮不根据 diagnostics 直接改行为。

2026-08-02 LP5.8 reference / particle handoff diagnostic-only owner 结果：

实现：

- 只补 diagnostics 字段，没有修改 tracking 行为、validator、ReLOC、GO 权重、AcceptedFrameStore、motion prior、live TSDF 或 refusion publish。
- `TrackingV3ReferenceDiagnostics.csv` 新增：`requireNativeLegacyReference`、`raycastViewPoseSourceName`、`dedicatedNativeReferenceMapRequested`、`dedicatedNativeReferenceMapFallbackUsed`、selected native/ordered-reference 可用性。
- `TrackingV3PoseDiagnostics.csv` 新增：aligner 实际 reference/native 状态、coarse fixed/moving valid、coarse predicted search center 状态、legacy ICP 是否实际使用 native fixed reference。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过，仅既有 CRLF/LF warning。
- smoke：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp58_refdiag_r1_20260802 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：stdout、runtime log、world/pose/reference/overlay/edge CSV、`FinalFusionFront_pre_latest_2607301352_0_260_lp58_refdiag_r1_20260802.ply`、`FinalFusionFront_go4_shadow_latest_2607301352_0_260_lp58_refdiag_r1_20260802.ply`。

结果：

- world poses 仍为 baseline `161/261`；missing source 仍为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`。
- diagnostic refusion 仍为 Ready：`FinalFusionFront_go4_shadow_v1_g161.ply`，integrated `161`，vertices/faces `100856 / 183391`，PCA `59.706 x 29.180 x 28.507mm`；live pre mesh vertices/faces `60405 / 113813`，PCA `59.771 x 27.849 x 26.209mm`。
- source `153/181/190/206/229` 均显示 `requireNativeLegacyReference=1`、`dedicatedNativeReferenceMapRequested=1`、`dedicatedNativeReferenceMapFallbackUsed=0`、`raycastViewPoseSourceName=lastAccepted`、selected native view available。
- 同段 fine aligner 也确认实际用了 native fixed reference：`legacyIcpUsedNativeReference=1`，但 fixed reference 只有 `4745` 点；典型帧 source `153` corr `880` ret `7`，source `190/206/229` corr `0` ret `7`。
- coarse particle reference 也用同一个小 native reference：`frameSummaryCoarseNativeReferenceUsed=1`、`frameSummaryCoarseFixedValid=4745`；`frameSummaryCoarsePredictedSearchCenterUsed=0`，因为当前配置 `usePredictedPoseSearchCenter=false`。
- 对照 legacy 成功段 `153..206` 的 `referValid=169600`，当前差异已收窄到：V3 recovery native map 的 raycast/fixed reference 被 lastAccepted 视角和小可见面限制住，particle rough 与 legacy 的 full previous/current frame reference 机制不同；不是“没有请求 native map”或“没有走 native ICP”。

当前判断：

- 本轮诊断达标但 GO-4 仍 blocked：`167->229` texture RT loop 仍没有 graph-visible world poses。
- 下一 owner 应只打开 `RecoveryAttemptWorkflow` / `AttemptExecutor` 的 recovery-specific particle rough reference 构造：在 sustained lost recovery 且 native TSDF fixed reference 退化为小 `4745` 面时，评估是否可局部使用相邻 accepted/current frame 的 full ordered PointImage 做 particle rough，然后仍用现有 validator/ICP 审核；不能复用 LP5.4 那种全局 fine-aligner early-anchor fallback。

2026-08-02 LP5.9 sustained lost recovery accepted-frame coarse reference owner：

目标：

- 只打开 `AttemptExecutor` 到 `LegacyRaycastParticleCoarseAligner` 的 coarse reference handoff。
- 当前证据：`2607301352 0..260` source `153..229` 仍在 primary attempt / sustained lost recovery 中使用 native TSDF raycast fixed reference，但 fixed reference 只有 `4745` 点；legacy 同段成功依赖 full reference frame particle rough + normal ICP。
- 最小行为：仅当 sustained lost recovery 需要 dense legacy ICP、accepted state 持有 retained `SurfaceFrame`、且 native fixed reference 点数低于既有 `legacyIcpFailureRelocMinValidPoints` 时，coarse particle rough 改用 accepted full frame 构建 fixed PointImage；fine aligner、validator、reference result 和 graph/refusion gate 仍保持原语义。

非目标：

- 不修改 ReLOC internals、validator、GO/pose-graph 权重、fallbackPolicy、AcceptedFrameStore、motion prior state、live TSDF 或 refusion publish path。
- 不增加 retry 次数，不改变 raycast view 选择，不把 full accepted frame 伪装成 TSDF/reference-map success，不发布 optimized mesh。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Coarse/CoarseAlignmentTypes.h`
- `src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.cpp`
- `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- `src/TrackingV3/Workflow/AttemptExecutor.cpp`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp`
- `SlamSample/SlamSample.cpp`
- `tests/TrackingV3CoarseValidationContract.cpp`

退出标准：

1. 合同证明普通 native coarse request 仍使用 native PointImage；只有显式 recovery opt-in 且 native fixed reference 低于最小点数时才使用 accepted-frame fixed reference。
2. `TrackingV3ContractTest --group all` 和 `SlamSample` Release build 通过。
3. 用唯一 tag 复跑 `2607301352 0..260` 并归档；若 world poses 低于 baseline `161/261` 或 `149..230` 无改善，撤回本 owner。

2026-08-02 LP5.9 sustained lost recovery accepted-frame coarse reference owner 结果：

实现尝试：

- 临时给 coarse request 增加 accepted retained frame fixed-reference 输入；`AttemptExecutor` 只在 `sustainedLostRecoveryNeedsDenseLegacyIcp` 且 accepted state 持有 retained `SurfaceFrame` 时传入。
- `LegacyRaycastParticleCoarseAligner` 临时在 native fixed reference 点数低于既有 `legacyIcpFailureRelocMinValidPoints=10000` 时，用 accepted frame 构建 fixed PointImage，并使用 `lastAcceptedPose` 作为 fixed reference pose。
- 临时补充 pose diagnostics 字段和 coarse validation contract，用于确认 fallback 是否触发。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp59_accepted_frame_coarse_r1_20260802 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，exit `0`。
- 已归档：stdout、runtime log、world/pose/reference/overlay/edge CSV、`FinalFusionFront_pre_latest_2607301352_0_260_lp59_accepted_frame_coarse_r1_20260802.ply`、`FinalFusionFront_go4_shadow_latest_2607301352_0_260_lp59_accepted_frame_coarse_r1_20260802.ply`。

结果：

- 不合格并已撤回源码/测试/CSV 字段改动：world poses 从 baseline `161/261` 退化到 `135/261`；missing source 变为 `5;21;35;37-40;49;73;81-82;107;127;138;149-260`。
- fallback 实际触发：`frameSummaryCoarseAcceptedFrameReferenceUsed=1` 共 `211` 行，source `153+` 开始触发；coarse fixed valid 从 `4745` 增至 `33356`，但 coarse residual 变差到约 `0.316..0.448`。
- 目标段仍不能通过 fine/validator：source `153/181/190/206/229/231` 的 `legacyIcpCandidateCorr=0`、`legacyIcpRetVal=7`，并且 source `231` 从 LP5.8 可 accepted 退化为 `lostRecoveryEscalationDeferred`。
- 说明“用 last accepted full frame 直接替换 coarse fixed reference”不是安全短路径；它扩大了 particle support，但没有给 fine aligner 提供一致 reference，反而破坏了原本 source `231` 的恢复。

当前判断：

- LP5.9 不保留；行为代码已撤回，仅保留失败证据和归档产物。
- 下一步不要再做 accepted-frame coarse fixed reference 的直接替换。若继续此 owner，应先证明 fine aligner 的 native reference 与 coarse fixed reference 坐标系/几何来源一致，或改为独立 candidate 而不是覆盖 primary coarse。

2026-08-02 LP5.10 coarse/fine reference-space diagnostic owner：

目标：

- 只补充诊断字段，把 coarse 输出的 initial pose 与 fine legacy ICP 实际使用的 reference pose/view 的相对 step 暴露到 pose diagnostics。
- 用该字段确认 LP5.9 失败根因：coarse reference 与 fine native reference 坐标系/几何来源不一致时，`legacyIcpInitialStepMm` 会被放大，source `231` 这类 baseline 可恢复帧会被推离 native reference basin。

非目标：

- 不修改 tracking 行为，不新增 coarse/fine candidate，不替换 reference view，不调整 validator、ReLOC、GO/pose-graph 权重、AcceptedFrameStore、motion prior、live TSDF 或 publish/refusion path。
- 不恢复 LP5.9 的 accepted-frame coarse fixed reference direct replacement。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Align/PriorPoseFineAligner.h`
- `src/TrackingV3/Align/PriorPoseFineAligner.cpp`
- `SlamSample/SlamSample.cpp`
- 仅在既有测试覆盖不含 CSV/diagnostic 字段编译面时追加最小合同。

退出标准：

1. 新字段为诊断-only，不影响 alignment 结果选择。
2. `TrackingV3ContractTest --group all` 和 `SlamSample` Release build 通过。
3. 若字段编译接入成功，再用唯一 tag 复跑 `2607301352 0..260` 并归档 pose/world/reference/overlay/edge CSV、stdout/log；当前仍以 baseline `161/261` 为不能退化的最低线。

2026-08-02 LP5.10 coarse/fine reference-space diagnostic owner 结果：

实现：

- `PriorPoseFineAlignerFrameDiagnostic` 新增 `initialCoarseFineReferenceStepValid`、`initialCoarseFineReferenceStepTranslationMm`、`initialCoarseFineReferenceStepRotationRad`。
- `recordDiagnostic()` 仅在 `initialFromCoarseAlignment && initialPoseValid && orderedReferencePoseValid` 时计算 `orderedReferencePose.inverse() * initialPose`，不参与 candidate 选择、不改变 alignment/validation/map/publish 行为。
- `TrackingV3PoseDiagnostics.csv` 输出上述 3 个字段，并在既有 pose-align 合同中断言该 diagnostic step 与 legacy ICP 实际 initial step 一致。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过，仅既有 CRLF/LF warning。
- smoke：`SlamSample.exe D:\Data\output2607301352_castModel_01\Upper 0 260 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke latest_2607301352_0_260_lp510_refspace_diag_r1_20260802 300000`，`SLAM_SAMPLE_EXPORT_MESH=1`，stderr 为空。
- 已归档：stdout、runtime log、world/pose/reference/overlay/edge CSV、`FinalFusionFront_pre_latest_2607301352_0_260_lp510_refspace_diag_r1_20260802.ply`、`FinalFusionFront_go4_shadow_latest_2607301352_0_260_lp510_refspace_diag_r1_20260802.ply`。

结果：

- world poses 未退化：`161/261`；missing source 仍为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`。
- 新字段存在于 tag CSV：`TrackingV3PoseDiagnostics_latest_2607301352_0_260_lp510_refspace_diag_r1_20260802.csv`。
- `source 153` coarse initial 到 fine reference step 为 `8.729653mm / 0.068955rad`，legacy ICP corr `880`、ret `7`、candidate invalid。
- `source 206` coarse initial 到 fine reference step 为 `177.401459mm / 2.091259rad`，legacy ICP corr `0`、ret `7`、candidate invalid，说明 coarse 输出已远离 fine native reference basin。
- `source 231` coarse initial 到 fine reference step 为 `6.767861mm / 0.024415rad`，legacy ICP corr `1017`、ret `0`、candidate valid、accepted；这解释了 LP5.8 baseline 在同一小 native fixed reference 下仍可恢复的边界。

当前判断：

- LP5.10 只增加了可审计诊断，未解开 GO-4 blocker：`167->229` texture RT loop 区仍没有 graph-visible world poses。
- 下一行为 owner 不能再直接替换 coarse fixed reference；若继续，应做独立、reference-consistent recovery candidate：coarse 的 fixed reference pose/view 必须与后续 fine legacy ICP 使用的 reference pose/view 成对传递，或只作为候选诊断不覆盖 primary coarse。

2026-08-02 LP5.11 reference-consistent accepted-frame recovery candidate owner：

目标：

- 只打开 `RecoveryAttemptWorkflow` / `AttemptExecutor` 的完整 recovery attempt seam。
- 当 sustained lost recovery 需要 dense legacy ICP，且当前 TSDF/native legacy ICP fixed reference 低于既有 `legacyIcpFailureRelocMinValidPoints` 时，追加一个独立候选：使用 accepted retained `SurfaceFrame` + accepted pose 构造同一个 ordered reference，让 coarse particle rough 与 fine legacy ICP 消费同一 reference pose/view。
- 该候选只参与现有 attempt selector；不覆盖 primary coarse，不改 validator / ReLOC / GO 权重。

非目标：

- 不修改 ReLOC internals、AcceptedFrameStore truth、motion prior state、live TSDF、publish/refusion path。
- 不恢复 LP5.9 的 coarse-only accepted-frame replacement，不新增 retry 阈值，不把 `Cached` reference 伪装成 TSDF raycast success。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp`
- `src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.cpp`
- `src/TrackingV3/Init/HighestConfidencePoseInitializer.cpp`
- `tests/TrackingV3CoarseValidationContract.cpp`
- `tests/TrackingV3RecoveryPipelineContract.cpp`

退出标准：

1. 合同证明 `Cached` ordered reference 可作为 coarse/fine 一致的 reference candidate，普通 TSDF coarse 行为不变。
2. `TrackingV3ContractTest --group all` 和 `SlamSample` Release build 通过。
3. 用唯一 tag 复跑 `2607301352 0..260` 并归档；若 world poses 低于 baseline `161/261` 或 `149..230` 无改善，撤回本 owner。

2026-08-03 LP5.11 continuation / deferred escalation entry:

目标：

- 补完 `RecoveryAttemptWorkflow` 的 `Cached` accepted-frame candidate 对 orchestration 的入口：当 lost recovery escalation 已经对同一 anchor 用过、常规 plan 被 deferred，但当前 failed TSDF/native attempt 仍满足 reference-consistent accepted-frame rescue 条件时，允许这一个独立 candidate 执行。
- 保持候选仍通过 coarse/fine/validator/selector，不写回 accepted truth，不绕过 ReLOC/GO gate。

非目标：

- 不扩大普通 retry 次数，不放宽 validator / ReLOC / GO 权重。
- 不修改 ReLOC internals、AcceptedFrameStore truth、motion prior state、live TSDF、publish/refusion path。

预计 touched files：

- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.h`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp`
- `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`
- `tests/TrackingV3RecoveryPipelineContract.cpp`

退出标准：

1. header/implementation 编译一致；`lostRecoveryEscalationDeferred` 不再提前挡住唯一的 accepted-frame cached rescue。
2. 合同覆盖 direct workflow 与 pipeline/orchestration deferred 两条路径。
3. `TrackingV3ContractTest --group all`、`SlamSample` Release build 和唯一 tag latest-data smoke 通过后记录结果。

2026-08-03 LP5.11 eligibility diagnostic follow-up:

目标：

- 只补充 `accepted-frame reference rescue` 的 eligibility 条件诊断，定位 real smoke 中 deferred rows 未进入 cached rescue 的实际 false 条件。
- 诊断必须落在现有 frame summary / pose diagnostics CSV，不改变 recovery 策略、selector、validator、ReLOC、GO 或 publish 行为。

非目标：

- 不放宽任何阈值，不新增 rescue 入口，不修改 AcceptedFrameStore truth / motion prior / live TSDF / refusion path。
- 不把这次诊断当作行为修复；若条件证据明确，再开下一个单 owner 修复。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.h`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp`
- `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.h`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp`
- `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- `SlamSample/SlamSample.cpp`

退出标准：

1. latest-data smoke CSV 对 `153/181/190/206/229` 输出 sustained/rejected/tsdf/low-fixed/accepted-pose/accepted-frame/eligible 条件。
2. `TrackingV3ContractTest --group all` 与 `SlamSample` Release build 通过。
3. 用唯一 tag 复跑并归档 stdout/stderr/runtime log/pose diagnostics。

2026-08-03 LP5.11 eligibility diagnostic r2 result:

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke tag：`latest_2607301352_0_260_lp511_eligdiag_r2_20260803`，exit 0，stderr 为空；stdout/runtime log/pose/world/reference/overlay/edge/world-poses/pre PLY/shadow PLY 已归档到 `dist/tracking-v3-smoke40/current_v3/`。

结果：

- world poses 仍为 `161/261`；missing source 仍为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`。
- `153/181/190/206/229` 的 accepted-frame rescue eligibility 条件全部为 `1`，说明前一轮 blocker 不是 eligibility false。
- `legacyIcpReferenceRescue` cached candidate 已执行，但未 accepted：cached reference frame 为 `149`，`legacyIcpRetVal=7`、`legacyIcpCandidateValid=0`；典型行 `181` 的 coarse-to-fine-reference step 为 `175.911682mm / 2.120237rad`，fine corr `0`。
- 当前根因转为 candidate 质量失败：入口已打通，accepted-frame cached reference 与 long-gap frame 的 fine ICP basin 不稳定；下一步应检查 ret=7 质量门和 coarse/fine pose/reference 时序，而不是继续改 deferred gate。

2026-08-03 LP5.11 predcenter A/B negative result:

验证：

- 新建运行配置 `dist/tracking-v3-smoke40/current_v3/algPara_go3r_weight015_batchEnd_predcenter.json`，仅打开 `legacyParticleReferenceUsePredictedPoseSearchCenter=true` 及两个 allow 开关。
- smoke tag：`latest_2607301352_0_160_lp511_predcenter_r1_20260803`，exit 0，stderr 为空；stdout/runtime log/pose/world/reference/overlay/edge/world-poses/pre PLY 已归档到 `dist/tracking-v3-smoke40/current_v3/`。

结果：

- 0..160 短段退化到 `32/161` world poses，missing source 为 `5;21-24;37-160`。
- predicted search center 被用于 primary coarse，且 source `149..160` 仍全部未 accepted；典型 `149` coarse-to-fine step 为 `83.381714mm / 1.003581rad`、`legacyIcpRetVal=7`。
- 结论：不能把 coarse predicted search center 作为 LP5.11 修复方向；它扩大了 primary coarse 影响面且使 latest-data 前端可达性更差。

2026-08-03 LP5.11 cached rescue withdrawal owner:

目标：

- 按 LP5.11 退出标准撤回无改善的 accepted-frame cached rescue 执行路径。
- 保留 eligibility 诊断字段，让 deferred 行继续解释为什么“理论可触发”，但不再执行已证明无改善的 cached candidate。

非目标：

- 不删除 coarse/fine reference-consistency 基础设施，不改 validator / ReLOC / GO 权重。
- 不扩大 PCL/GICP、predcenter 或新的 recovery 策略。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.h`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp`
- `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`
- `tests/TrackingV3RecoveryPipelineContract.cpp`

退出标准：

1. `lostRecoveryEscalationDeferred` 不再执行 `Cached` accepted-frame rescue candidate。
2. 合同更新为证明 deferred 行只记录 eligibility diagnostics，而不是 accepted/cached rescue。
3. `TrackingV3ContractTest --group all` 和 `SlamSample` Release build 通过；若需要 smoke，复跑唯一 tag 验证不低于 baseline。
2026-08-03 LP5.11 cached rescue withdrawal result:

实现：

- 撤回 `RecoveryAttemptWorkflow` 的 accepted-frame `Cached` reference candidate 构造和执行路径。
- `TrackingAttemptOrchestrationWorkflow` 在 `lostRecoveryEscalationDeferred` 分支只记录 accepted-frame rescue eligibility diagnostics，不再因 eligible 执行 recovery escalation。
- 更新 recovery pipeline 合同：direct workflow 不再产生 `Cached` candidate；deferred 行保持 `lostRecoveryEscalationDeferred`，同时保留 eligibility/accepted-frame-available 诊断。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke r1/r2：`latest_2607301352_0_260_lp511_withdraw_cached_r1_20260803`、`latest_2607301352_0_260_lp511_withdraw_cached_r2_20260803` 均 exit 0，stderr 为空，产物已归档。

结果：

- r1/r2 均为 `161/261` world poses，missing source 均为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`。
- r1/r2 `TrackingV3PoseDiagnostics` 均为 `Rows=526`、`CachedRows=0`，确认无改善 cached rescue 行为已撤回。
- target rows `153/181/190/206/229` 仍显示 `acceptedFrameReferenceRescueEligible=1`、`recoveryNoWorkReasonName=lostRecoveryEscalationDeferred`，可解释但不执行。
- LP5.11 结论：accepted-frame cached rescue 不是可交付修复；当前 blocker 回到 long-gap recovery candidate 质量/可达性，而不是 deferred gate。

2026-08-03 LP5.12 dedicated native reference sparse fallback owner:

目标：

- 修复 latest-data `149..230` long-gap 中 V3 使用 dedicated native TSDF reference 时拿到稀疏 raycast native view 后仍当作成功 reference 的问题。
- 仅让 dedicated native reference 在 source/overlap 质量不足时回到已有 tracking map reference fallback，不新增阈值、不放宽 validator。

证据：

- `latest_2607301352_0_260_lp511_withdraw_cached_r1_20260803` 中 source `149` 是第一个硬失败，primary decision 为 `RejectedRecoverable/LegacyFailure`，`legacyIcpRetVal=7` 即 `RetVal_MULTIPLY_REGIONS`。
- V3 断点 reference 为 TSDF raycast native legacy view，但 source `149` fixed/reference support 只有 `8202` 点，source `153/181/190/229` 固定为 stale accepted frame 后只有 `4745` 点，overlap 多数为 `0`。
- legacy same-data compare 在对应段使用 `referValid=169600` 的 reference，并能在 frame `154/156/157/159/160/161` 重新产出 tracking world pose；差异集中在 V3 reference acquisition / sparse native view，而不是 RetVal 放行。

非目标：

- 不放宽 ICP/validator/ReLOC gate，不修改 ReLOC internals。
- 不恢复 accepted-frame cached rescue 执行，不改 motion prior、AcceptedFrameStore truth、live TSDF 或 refusion/publish path。

预计 touched files：

- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp`
- `tests/TrackingV3RecoveryPipelineContract.cpp` 或现有最小 reference/contract 测试文件
- `docs/planning/progress.md`

退出标准：

1. dedicated native reference map 返回低 source/overlap sparse raycast 时，服务层不再把仅有 native view 当作强成功，而会复用已有 tracking map fallback。
2. 合同覆盖 sparse dedicated-native reference fallback 行为。
3. `TrackingV3ContractTest --group all`、`SlamSample` Release build 通过；latest-data smoke 使用唯一 tag 复跑并归档，要求不低于 `161/261`，若不能提升则撤回行为改动、保留诊断结论。

2026-08-03 LP5.12 sparse fallback negative result:

验证：

- 尝试在 `TrackingReferenceSurfaceMapService` 中让 dedicated native sparse TSDF reference fallback 到 tracking map reference，并补充 `TrackingV3ProjectionContract` 合同；`TrackingV3ContractTest --group all` 与 `SlamSample` Release build 在尝试期间通过。
- smoke tag：`latest_2607301352_0_260_lp512_dednative_fallback_r1_20260803`，exit 0，stderr 为空；stdout/pose/world/reference/overlay/edge/world-poses/final PLY 已归档到 `dist/tracking-v3-smoke40/current_v3/`。

结果：

- 该行为改动退化到 `34/261` world poses，missing source 为 `5;21;35;37-260`，显著低于撤回前 `161/261` baseline。
- reference diagnostics 显示 dedicated fallback 触发 `193` 次，但 source `149..156/181/190/229` 仍为 `lostRecoveryEscalationDeferred` + `LegacyFailure` / `RetVal_MULTIPLY_REGIONS`，且 last accepted 回退停在 frame `37`。
- 结论：不能把 sparse dedicated-native reference fallback 作为 LP5.12 修复；它破坏了现有可达性。行为代码和合同已撤回，仅保留此负结果与归档产物。

撤回后验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke tag：`latest_2607301352_0_260_lp512_withdraw_sparsefb_r1_20260803`，exit 0，stderr 为空；stdout/runtime log/pose/world/reference/overlay/edge/world-poses/final PLY 已归档。
- 撤回后 world poses 回到 `161/261`，missing source 为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`；`dedicatedNativeReferenceMapFallbackUsed=0`，确认失败行为未残留。

2026-08-03 LP5.13 lost-recovery predicted raycast-view diagnostic owner:

目标：

- 只验证一个假设：long-gap lost recovery 中 TSDF raycast 固定用 last accepted pose 作为 view，导致 primary native reference 在 source `149..230` 远离当前帧；尝试仅在 `sustainedLostRecoveryNeedsDenseLegacyIcp` 且有可用 predicted pose 时，让 TSDF raycast view 使用 predicted pose。
- 不改变 coarse particle search center、不改 fine ICP/validator/ReLOC/GO 阈值；失败立即撤回。

证据：

- 撤回后 baseline `latest_2607301352_0_260_lp512_withdraw_sparsefb_r1_20260803` 仍为 `161/261`，source `149..230` 缺口未解。
- ReLOC adapter 在 frame `152` 能从 recovery projection 得到 dense reference（`refNativeValid=116430`），但 primary TSDF reference 仍围绕 last accepted view 产生 source `149=8202`、`153/181/190/229=4745` 级别 sparse native view；说明“view pose / basin”比单纯 fallback 更可疑。

非目标：

- 不恢复 sparse dedicated fallback，不恢复 accepted-frame cached rescue 执行。
- 不修改 ReLOC internals、AcceptedFrameStore truth、motion prior state、live TSDF、publish/refusion path。

预计 touched files：

- `src/TrackingV3/Workflow/TrackingReferenceRequestFactory.cpp`
- focused contract test if current contract lacks this seam
- `docs/planning/progress.md`

退出标准：

1. 诊断 CSV 能显示 target lost-recovery TSDF reference 的 `raycastViewPoseSource=predicted`，且不改变非 lost-recovery TSDF request。
2. `TrackingV3ContractTest --group all` 与 `SlamSample` Release build 通过。
3. `2607301352 0..260` 唯一 tag smoke 不低于 `161/261`；若 `149..230` 无改善或覆盖率退化，撤回代码、保留负结果。

实施切片：

- 最小 seam：只在 `TrackingReferenceRequestFactory` 生成 sustained lost-recovery TSDF request 且 predicted pose 可用时，让现有 request 走 predicted raycast view；不新增 backend 字段或阈值。

2026-08-03 LP5.13 predicted raycast-view negative result:

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke tag：`latest_2607301352_0_260_lp513_predview_r1_20260803`，exit 0，stderr 为空；stdout/runtime log/pose/world/reference/overlay/edge/world-poses/pre PLY/shadow PLY 已归档。

结果：

- predicted raycast view 确认生效：target lost-recovery TSDF rows 中 `181/190/206/229/231` 的 `raycastViewPoseSourceName=predicted`、`lastAcceptedPoseValid=0`、`requireNativeLegacyReference=1`；非 lost-recovery `149/153` 仍为 `lastAccepted`。
- 行为退化到 `143/261` world poses，低于撤回前 baseline `161/261`；missing source 为 `5;21;35;37-41;48-50;73;81-82;102;107;121;125;127;138;151;155;157;166-260`。
- `149/153` 可 accepted，但 `181/190/206/229/231` 仍失败，典型为 `LegacyFailure` / `RetVal_MULTIPLY_REGIONS`，corr 多数为 `0`，说明仅把 raycast view 切到 predicted 没有解开 long-gap ICP basin。
- 按退出标准撤回 `TrackingReferenceRequestFactory` 行为改动和对应合同断言；保留本负结果。下一 owner 不应继续改 raycast view，应转向 rough pose / fine ICP basin 诊断。

撤回后验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke tag：`latest_2607301352_0_260_lp513_withdraw_predview_r1_20260803`，exit 0，stderr 为空；stdout/runtime log/pose/world/reference/overlay/edge/world-poses/pre PLY/shadow PLY 已归档。
- 撤回后 world poses 回到 `161/261`，missing source 为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`；target TSDF rows `149/153/181/190/206/229` 均回到 `raycastViewPoseSourceName=lastAccepted`。

后续诊断结论：

- predview 行为只短暂补出 `149-150;152-154;156;158-165`，但丢失 `231-233;237-242;244-260` 等 baseline 已恢复尾段，覆盖率净退化。
- baseline 尾段恢复点 `231` 的 legacy ICP 初始到 fine reference step 为 `6.767861mm`、corr `1017`、ret `0`；predview 下 `231` 变为 predicted view，legacy ICP ret `7`、corr `0`，说明 predicted view 会改变后续可恢复 basin。
- V3 wrapper 已把 `LegacyIcpReferenceAligner` 失败结果完整传回 CSV：`retVal`、corr、residual、fixed/moving valid、initial step 都在 `PriorPoseFineAligner` / pose diagnostics 中可见；当前不需要新增 fallback 才能继续诊断。
- 下一 owner 应只补 coarse/fine/legacy reference-pose 对照诊断：把 primary coarse reference pose/view、fine legacy ICP reference pose/view 与 legacy `_dataForTrack._referFrame` 同段成功路径对齐，确认 ret=7 是粗位姿 basin 错、reference view 错，还是两者组合错；不调阈值、不改 raycast view。

2026-08-03 LP5.14 coarse/fine reference-pose basin diagnostic owner:

目标：

- 只补齐 latest-data long-gap 的 coarse/fine reference-pose 对照证据，定位 `RetVal_MULTIPLY_REGIONS` 是 coarse 初值 basin 错、fine legacy ICP reference view/pose 错，还是两者组合错。
- 对比 baseline `latest_2607301352_0_260_lp513_withdraw_predview_r1_20260803` 与 negative predview `latest_2607301352_0_260_lp513_predview_r1_20260803`，优先看 `149..166` 短暂恢复段、`181/190/206/229` 持续失败段、`231+` baseline 尾段恢复点。

非目标：

- 不修改 validator / ReLOC / GO 权重，不恢复 predicted raycast view、sparse fallback 或 cached rescue。
- 不改 `AcceptedFrameStore` truth、motion prior state、live TSDF、publish/refusion path。
- 不把 ReLOC continuation 当 loop edge，不发布 optimized mesh。

预计 touched files：

- `docs/planning/progress.md`
- 若现有 CSV 不足，只补最小诊断字段到 `SlamSample/SlamSample.cpp` 或现有 diagnostics struct；不改行为策略。

退出标准：

1. 用现有或最小新增 CSV 字段列出 target sources 的 reference view source、coarse reference frame/source、fine legacy ICP initial-step/corr/retVal、selected candidate status。
2. 若无需代码即可定位，记录证据闭环并不做 C++ 改动；若字段不足，补诊断后跑 `TrackingV3ContractTest --group all`、`SlamSample` Release build 和唯一 tag smoke。
3. 明确下一 code owner：coarse rough pose、fine ICP reference acquisition，或 legacy 对照采样；不得用阈值放宽替代根因。

2026-08-03 LP5.14 coarse/fine reference-pose basin diagnostic result:

验证：

- 使用现有归档 CSV / log，无 C++ 行为改动：`TrackingV3PoseDiagnostics_latest_2607301352_0_260_lp513_withdraw_predview_r1_20260803.csv`、`TrackingV3ReferenceDiagnostics_latest_2607301352_0_260_lp513_withdraw_predview_r1_20260803.csv`、negative predview 同名 CSV、legacy 对照 `log_legacy_2607301352_01_upper_0_260_lp51_current_20260801_2026`。
- 现有字段已覆盖本 owner：`frameSummaryCoarseReferenceFrameId`、`frameSummaryCoarseReferenceSource`、`initialCoarseFineReferenceStepMm`、`legacyIcpRetVal`、`referenceNativeViewKindName`、`frameSummarySelectedAlignmentCandidateStatus` 均存在；无需新增诊断字段。

结果：

- V3 baseline target rows 全部使用 `legacyPointImage` native view；`181/190/206/229` 这类 long-gap 失败不是“没有 native view”，而是 native view + coarse/fine pose 组合仍落在 ret=7 basin。
- V3 baseline 在 `181/190/206` 的 coarse reference frame 分别为 `182/191/207`，coarse corr 固定约 `4745`，fine legacy ICP 仍 ret `7`；legacy 同 source 可用 `referValid=169600`、particle rough + normal ICP 成功：`181` corr `41776` residual `0.010257`，`190` corr `4954` residual `0.008746`，`206` corr `3812` residual `0.012050`。
- predicted raycast view 使 `181/190/206/229/231` 的 fine initial step 近似 `0`，但仍 ret `7`、corr 近零；这证明“把 view pose 改到 predicted”只是把 reference 坐标系跟 initial pose 对齐，并没有产生 legacy 所需的有效 referFrame/rough pose basin。
- baseline 能在 `231` 恢复：fine initial step `6.767861mm`、corr `1017`、ret `0`；predview 下同 source 变为 ret `7`、corr `0`，说明当前 baseline 的 stale lastAccepted raycast 虽稀疏，但保留了后续恢复 basin，不能被粗暴替换。
- legacy 对照同样不是全程成功：`229/231` 对齐 frame 仍 ret=7；可借鉴的是 `181/190/206` 的“dense referFrame + particle rough + normal ICP”成功路径，而不是放宽 ret=7 或 ReLOC gate。

当前判断：

- LP5.14 关闭为诊断结论：当前 blocker 更像 fine ICP reference acquisition / referFrame density-and-pose owner，而不是 coarse initial pose 单独错误。V3 coarse corr `4745` 与 legacy referValid `169600` 的数量级差异是最强证据。
- 下一 code owner 应打开最小的 `TrackingReferenceSurfaceMapService` / native TSDF reference acquisition 诊断或修复：在不改 validator/RetVal/ReLOC/GO 的前提下，让 lost-recovery fine ICP 能获得与 legacy raycast referFrame 等价密度/pose 的 reference，或明确为何 V3 不能构造该 reference。

2026-08-03 LP5.15 native TSDF reference acquisition owner:

目标：

- 只定位 latest-data long-gap 中 V3 native TSDF reference 为何只形成约 `4745` 支持、而 legacy raycast referFrame 可达 `169600` valid 的差异来源。
- 优先检查 `TrackingReferenceSurfaceMapService` 与 legacy TSDF backend 的 native reference 构造、统计和 CSV 暴露路径。

非目标：

- 不修改 validator / RetVal / ReLOC / GO 权重，不恢复 predicted raycast view、sparse fallback 或 cached rescue。
- 不写 invalid fallback / 未确认 provisional pose 到 accepted、graph node、motion prior、live TSDF 或 publish/refusion path。
- 不把 ReLOC continuation 当 loop edge，不发布 optimized mesh。

预计 touched files：

- `docs/planning/progress.md`
- 若现有 CSV 不足，只补最小 reference acquisition 诊断字段到 `src/TrackingV3/Reference/*` / backend stats 映射；不改行为策略。

退出标准：

1. 明确 selected native reference 的 valid-count / source-count / raycast-template 或 guide 支持统计是否已经存在并可归档。
2. 若字段不足，补最小诊断字段后跑 `TrackingV3ContractTest --group all`、`SlamSample` Release build 和唯一 tag smoke。
3. 只在证据证明构造路径错误时做最小行为修复；若 coverage 低于 `161/261` 或未改善 `149..230`，撤回行为改动并保留负结果。

2026-08-03 LP5.15 native TSDF reference acquisition result:

实现：

- 给 `TrackingReferenceSurfaceMapService` 补齐 direct backend stats 记录；当 `requireNativeLegacyReference` 走 `RecoveryMapProjection` 时，解包其只读 projected map 后读取 `LegacyOctreeTsdfBackendStats`。
- 复用现有 CSV 列：`tsdfRaycastTemplateValid`、`tsdfRaycastNativeValid`、`tsdfRaycastGuidePoint`、`tsdfRaycastGuideSource`；未新增 CSV schema，未改 validator / RetVal / ReLOC / GO / accepted truth / refusion。
- 中途尝试把 `raycastReferenceNativeValidPointCount` 从 `PointImage::count_vaildNum()` 改为坐标计数；smoke 后 native 仍为 0、coverage 不变，按退出标准撤回该行为改动。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- diagnostic smoke tag：`latest_2607301352_0_260_lp515_projectionstats_r1_20260803`，exit 0，stderr 为空；stdout/runtime log/pose/world/reference/overlay/edge/world-poses/pre PLY 已归档。

结果：

- 覆盖率保持 baseline：`161/261` world poses，missing source 仍为 `5;21;35;37-40;49;73;81-82;107;127;138;149-230;234-236;243`。
- 普通 TSDF 行可见 stats：source `149/153` 的 `tsdfRaycastTemplateValid` 约 `32297/33219`、`tsdfRaycastNativeValid` 约 `9191/8202`、`tsdfRaycastGuidePoint` 约 `37238/36839`。
- long-gap `requireNativeLegacyReference=1` 行现在可见 recovery backend stats：source `181/190/206/229/231` 均为 `templateValid=33219`、`guidePoint=33219`、`guideSource=1`，但 selected/fine native reference 的 `sourceValid/nativeValid` 仍只有 `4745`。
- target fine ICP 仍失败：source `181/190/229/231` 为 `legacyIcpRetVal=7`；source `206` 的 reference overlap 为 `1.0` 且 ret `0`，但没有恢复 world-pose gap。

当前判断：

- LP5.15 关闭为 diagnostic-only 有效改动：原先 CSV 的 `nativeValid=0/guidePoint=0` 对 `RecoveryMapProjection` 是 stats 映射缺口，不是 backend 一定无 guide。
- 真正差距仍在 raycast 输出给 fine ICP 的 native referFrame：V3 recovery map 可构造约 `33219` template/guide 点，但最终 native/source support 只有 `4745`，仍远小于 legacy 同 source 的 `referValid=169600`。
- 下一 owner 不应继续补 CSV；应只打开 `LegacyOctreeTsdfBackend::buildReference` / `FusionAttach::raycast_teeth` native referFrame 密度 owner，确认为何 legacy old-chain raycast referFrame 保留整幅 ordered reference，而 V3 TSDF native raycast 只留下稀疏 surface hits。

2026-08-03 LP5.16 legacy raycast referFrame density owner:

目标：

- 只比较 legacy old-chain `_dataForTrack._referFrame` raycast 与 V3 `LegacyOctreeTsdfBackend::buildReference` 调用 `FusionAttach::raycast_teeth` 后的 native referFrame 密度差异。
- 明确 `referValid=169600` 与 V3 `native/sourceValid=4745` 的差异来自 raycast 输入模板、guide、coordinate transform、valid-count 口径，还是输出 frame 被稀疏化。

非目标：

- 不修改 validator / RetVal / ReLOC / GO 权重。
- 不恢复 predicted raycast view、sparse fallback、cached rescue，不写 invalid/provisional pose 到 accepted/graph/motion prior/live TSDF。
- 不重写 worker/manager ownership，不把 PointImage / RangeImage 放回 V3 core，不发布 optimized mesh。

预计 touched files：

- `docs/planning/progress.md`
- 若现有日志不足，只补最小 `LegacyOctreeTsdfBackend` raycast input/output 诊断；不改行为策略。

退出标准：

1. 找到 legacy old-chain raycast 调用和 V3 TSDF raycast 调用的具体参数差异。
2. 若只需现有代码/CSV/log 即可定位，记录结论不改 C++；若字段不足，只补最小 diagnostic 并跑 `TrackingV3ContractTest --group all`、`SlamSample` Release build 和唯一 tag smoke。
3. 若提出行为修复，必须保持 coverage 不低于 `161/261` 且改善 `149..230`；否则撤回行为改动。

2026-08-03 LP5.16 legacy raycast referFrame density result:

实现：

- 在 `TrackingReferenceRequestFactory` 中仅对 `source=TsdfRaycast` 且 `sustainedLostRecoveryNeedsDenseLegacyIcp=true` 的 native legacy reference request 设置 `forceUnguidedRaycast=true`。
- 补 `TrackingV3WorkflowContract` 断言：dense lost-recovery TSDF request 必须 force unguided；projective request 不受影响。
- 未修改 validator / RetVal / ReLOC / GO 权重，未恢复 predicted raycast view / fallback rescue，未写 accepted/graph/motion prior/live TSDF truth。

代码证据：

- legacy old-chain `TeethSLAM::rayCast()` 使用 `_projectGuid` 作为 guide 调用 `FusionAttach::raycast_teeth(..., ifGuide, ...)`，正常 ICP log 中 `referValid=169600`。
- V3 primary lost-recovery fine ICP 之前虽然 recovery backend 可构造 `template/guide≈33219`，但 selected native/source support 只有 `4745`。
- V3 ReLOC adapter 走同类 recovery map 时显式设置 `forceUnguidedRaycast=true`，同段可得到 `refNativeValid=116430`；因此 force-unguided 是当前最小可测差异，不是阈值放宽。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- smoke r1：`latest_2607301352_0_260_lp516_forceunguided_r1_20260803`，exit 0，stderr 为空；标准产物已归档。
- smoke r2：`latest_2607301352_0_260_lp516_forceunguided_r2_20260803`，exit 0，stderr 为空；标准产物已归档。

结果：

- r1/r2 稳定为 `164/261` world poses，missing source 均为 `5;21;35;37-40;48-49;73;81-82;102;107;127;133;138-140;151;156-157;166-168;178-180;192-260`。
- 相比 baseline `161/261`、missing `149-230`，force-unguided 确认缩短并后移 long-gap：`153` 和 `190` 变为 ret `0`/accepted，`181` 仍 ret `7`，`206` reference/native 变为 dense `77205` 且 ret `0`，但 selected candidate status 为 `InvalidInput`，未形成 world pose。
- 新问题是 tail 退化：baseline 的 `231+` 尾段恢复被打断，当前 `192-260` 连续缺失；因此 LP5.16 只是部分正向，不是 GO-4 前端可达性修复完成态。

当前判断：

- 保留 LP5.16 WIP 行为用于下一 owner，因为它稳定提升 coverage 且证明 dense native reference 可显著改变 `149..191` basin。
- 仍 blocked：`206` 已出现 dense reference + `legacyIcpRetVal=0` 却被 `InvalidInput` candidate summary 拦截；下一单 owner 应检查 dense recovery candidate publication / selected candidate invalid path，不能调 validator 阈值。

2026-08-05 2608051004 V3 ReLOC episode-bound retry owner:

当前证据：

- 产品日志第二次扫描确认走 V3：`260805-100311.log` 中 `backend=TrackingV3` / `TRACKING_V3_INTERFACE_FRAME`；session 处理 `0..298` 共 299 帧。
- 产品基线为 accepted `207` / rejected `92`；last accepted `207`；frame `208..298` 无重新 accepted；Pause mesh `integratedFrames=207`。
- 唯一 ReLOC attempt 在 frame `210`：`stage=frameMesh status=-2 reason=ReLOC current frame has no valid points frameV=0 frameF=0 candidates=0 projectionLastFrame=207`。
- 保存帧采样显示 frame `210` 有效点/法线极少（约 `3130/18`），但 frame `211+` 多数重新变密；轻量 centroid/PCA/ORB 检索显示 `211/212/220/240/260/280/298` 均可找到旧帧 top-k 候选，支持“扫回旧区域”。

单 owner：

- 修复 V3 ReLOC workflow 的 episode-bound 尝试消耗：frame-mesh / input 类 InvalidInput 失败不得永久占用同 anchor 的唯一 feature ReLOC 尝试；后续 dense frame 仍可重新触发。

非目标：

- 不把旧链路作为产品默认输出；旧链路只作内部对照。
- 不调 validator、ReLOC gate、GO 权重，不用阈值放宽制造成功。
- 暂不修改 `candidateLimit=1` 或 ReLOC 内部候选生成；若 retry 到达 candidate/fine ICP 后仍失败，再用候选证据单独处理。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp`
- `tests/TrackingV3RelocPipelineContract.cpp`

退出标准：

1. 合约测试覆盖：FrameMesh/Input InvalidInput 失败不消耗同 anchor feature ReLOC episode；FineAlignment 失败仍消耗，避免无限重试。
2. 跑 `TrackingV3ContractTest` build + exe、`SlamSample` Release build。
3. 复跑 `D:\Data\output2608051004_castModel_01\Upper 0..298` V3；报告修复后首次恢复帧或仍失败的层级，不把离线结果等同产品 DLL 结果。

2026-08-05 2608051004 V3 ReLOC episode-bound retry result:

实现：

- `ReLOCRecoveryWorkflow` 对 bound feature ReLOC 增加当前帧质量门：同 lost-recovery episode 只有在当前帧 valid points 超过既有 `legacyIcpFailureRelocMinValidPoints` 后才允许进入 adapter，避免 frame `210` 这类低质量帧提前消耗机会。
- `ReLOCRecoveryWorkflow` 将 `recordFeatureRelocAttempt()` 从 adapter 调用前移到 adapter 结果归一化后；`Input` / `FrameMesh` 的 `InvalidInput` 失败不再消耗同 anchor 的 feature ReLOC attempt，`FineAlignment` 等真实候选/精配准失败仍消耗。
- 合约测试覆盖三件事：低质量帧只 defer、不调用 adapter；dense frame 的 FrameMesh InvalidInput 可对同 anchor 重试；FineAlignment 失败后同 anchor 后续请求会被 episode-bound skip。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check -- src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp tests/TrackingV3RelocPipelineContract.cpp docs/planning/progress.md`：通过，仅 CRLF 提示。
- 离线复跑 tag `new2608051004_01_upper_0_298_reloc_retry_r1_20260805`：exit 0。

结果：

- 产品日志基线仍是本轮真实现场证据：accepted `207/299`，last accepted `207`，post-206 accepted `0`，ReLOC attempt `1/0`，frame `210` 为 `FrameMesh InvalidInput` 且 `frameV=0/candidates=0`，mesh `integratedFrames=207`。
- 保存帧几何检索支持用户描述：frame `211/212/220/240/260/280/298` 对 `0..207` 均有可解释 top-k 旧帧候选；frame `210` 仅 `3130` points / `18` normals，是差触发帧。
- 离线当前仓库复跑仍提前在 source `84/88` 断开：world poses `84/299`，post-206 valid `0`；唯一 ReLOC attempt 在 source `87` / frame `88`，失败层是 `FineAlignment`，不是产品现场的 frame `210` `FrameMesh`。因此本轮代码合约验证了根因修复，但离线 `SlamSample` 不能证明产品 DLL 已恢复 frame `211+`。

下一步：

- 若需要产品级闭环，需把本次 `Slam.dll` 同步到 DSSI Release 运行目录，用同一现场配置重跑/实扫，再看 frame `211+` 是否重新进入 ReLOC 并恢复 accepted；当前仓库不提交、不推送。

2026-08-05 2608051004 downstream product rerun r1:

执行：

- 同步目标改为现场实际目录 `D:\code\_worktrees\dssi-adapt-res1f\build\Release`，不是 `D:\code\dentalscanserviceinterface\build\Release`。
- 已备份并替换 runtime `Slam.dll`，同步后 hash 与 `D:\code\slam-refactor\dist\bin\Release\Slam.dll` 一致：`C0AE17AB807BD8D75D6DB9832163E90733A00B4296B2E1FEE981F2447938DBD5`。
- `[LocalFrame]` 指向 `D:/Data/output2608051004_castModel_01`，本轮由用户手动点击开始/停止。

日志证据：

- 最新日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-110223.log`。
- 进入 V3：`SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start`。
- 处理 `0..298` 共 299 帧，summary 为 `processed=299 accepted=149 rejected=150 mapFrames=148`。
- mesh 输出 `integratedFrames=148`，导出 `Upper.ply` 成功，hash `8E184879B8670C9A022C4FC6064EF395780114253B141BC134EA3BE6EFC230F5`。

结果：

- 未恢复；当前同步构建比现场原始 `260805-100311.log` 更早断在 frame `149` 后，last accepted 为 `148`，post-206 accepted 仍为 `0`。
- 唯一 ReLOC attempt 从原始 frame `210` / `FrameMesh InvalidInput` 前移到 frame `151` / `RaycastReference InvalidInput`：`legacy TSDF raycast reference produced too few valid points`，`candidates=1`，但 `refValid/refNativeValid/fineCorr=0`。
- 这说明上一版只处理 `Input/FrameMesh InvalidInput` 不够；`RaycastReference InvalidInput` 仍属于 adapter 基础输入/参考构建失败，不应永久消耗同 anchor 的唯一 feature ReLOC episode 尝试。

下一修复：

- 扩展 `shouldConsumeFeatureRelocEpisodeAttempt()`：`RaycastReference + InvalidInput` 不消耗 episode；`FineAlignment` 仍消耗。
- 补合同约测试覆盖 reference-build invalid retry，再重建、同步、产品复跑。

2026-08-05 2608051004 downstream product rerun r2:

当前证据：

- 最新产品日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-111223.log`。
- runtime `Slam.dll` 与仓库 Release 输出 hash 一致：`419381C806E27060A8CE5525C6168519D4965C696695778D00F487D4C56D2276`。
- 产品仍确认走 V3：日志 line 49 为 `SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start`。
- 处理 `0..298` 共 299 帧，accepted `149` / rejected `150`，last accepted `148`，post-206 accepted `0`，mesh `integratedFrames=148`。
- ReLOC 已从一次尝试推进到两次尝试：frame `151` 为 `RaycastReference InvalidInput`，frame `152` 进入 `FineAlignment`，但 `fineRetVal=7/fineCorr=0/fineOverlap=0/fineCandidateValid=0`。

单 owner：

- 按 legacy 作为内部诊断参考的持续重定位原则，修正 V3 lost-recovery feature ReLOC episode-bound：一次 fine ICP 失败不能永久封锁同 anchor 后续 dense 帧继续 ReLOC；保留当前帧质量门和持续失败门，避免低质量帧/孤立失败刷 adapter。

非目标：

- 不把 legacy 作为产品默认输出。
- 不放宽 validator、ReLOC gate、GO 权重、fine ICP 质量检查。
- 不修改 ReLOC 内部候选生成或 `candidateLimit=1`，除非后续日志证明候选数量是阻断。

预计 touched files：

- `docs/planning/progress.md`
- `src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp`
- `tests/TrackingV3RelocPipelineContract.cpp`

退出标准：

1. 合约测试证明 FrameMesh/RaycastReference InvalidInput 可重试，FineAlignment 失败后也不会永久 skip 后续同 anchor eligible frames。
2. 重新运行 `TrackingV3ContractTest` build + exe、`SlamSample` Release build。
3. 同步到 `D:\code\_worktrees\dssi-adapt-res1f\build\Release` 后产品复跑同数据，报告 ReLOC attempted/accepted、首次恢复帧或当前失败层。

2026-08-05 2608051004 continuous ReLOC retry + fine ICP evidence:

实现：

- `ReLOCRecoveryWorkflow` 去掉同 accepted anchor 的 feature ReLOC 一次性硬封锁；lost-recovery episode 内仍保留持续失败门和当前帧有效点门，但后续 eligible dense frame 可以持续进入 adapter。
- `TrackingV3RelocPipelineContract` 更新：FrameMesh / RaycastReference / FineAlignment 失败后均不会永久 skip 后续同 anchor eligible frames；低质量帧仍 defer。
- 追加只读诊断字段：`fineMovingBoxValid`，用于确认 legacy fine ICP 的 `90..115mm` box-depth 裁剪后 moving 点是否被误杀。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check -- src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp tests/TrackingV3RelocPipelineContract.cpp src/TrackingV3/Align/LegacyIcpReferenceAligner.cpp src/TrackingV3/Align/LegacyIcpReferenceAligner.h src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp src/TrackingV3/Recovery/ReLOCTypes.h docs/planning/progress.md`：通过，仅 CRLF warning。

离线证据：

- `new2608051004_01_upper_0_298_reloc_continuous_r1_20260805`：ReLOC attempts `204`，accepted `0`；world pose `81/299`，last valid source `84`，post-206 valid `0`。
- 对比上一版离线只 1 次 ReLOC，说明 episode 硬封锁已解除。
- `new2608051004_01_upper_0_100_reloc_boxdiag_r1_20260805`：`fineMovingBoxValid` 基本等于 `fineMovingValid`，证明当前阻断不是 box-depth 裁剪把 moving 点清零。

产品复跑证据：

- 同步目录：`D:\code\_worktrees\dssi-adapt-res1f\build\Release`。
- 同步 `Slam.dll` hash：`E52BA7E8EAB52032F5073E4608ED0189921E99CB99E1E8743A686992A86846B2`，source/runtime 一致。
- 产品日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-114331.log`。
- 本次由用户手动开始/停止；日志实际处理 `0..247`，不是完整 `0..298`。
- V3 confirmed：line 49 `SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start`。
- accepted `149` / rejected `99`，last accepted `148`，post-206 accepted `0`，mesh `integratedFrames=148`。
- ReLOC attempts `94`，accepted `0`；stage 分布：`RaycastReference=1`、`CoarseAlignment=5`、`FineAlignment=88`。
- frame `151`：`RaycastReference InvalidInput`；frame `152..154` 多为 coarse pose invalid；frame `155+` 大量进入 `FineAlignment`。
- 典型 fine 失败：frame `168` `coarseCorr=48130/coarseResidual=0.034637`，但 `fineCorr=1665/fineOverlap=0.032/fineRetVal=7/fineMovingBoxValid=51862`；frame `208` `fineCorr=654/fineOverlap=0.238/fineRetVal=7/fineMovingBoxValid=2743`。

当前结论：

- 已修复并验证 V3 “只尝试一次 ReLOC” 的 episode-bound 行为问题：现在会像 legacy 诊断原则一样持续尝试后续帧。
- 仍未恢复 accepted；当前失败层已明确下沉到 ReLOC adapter 的 candidate/fine ICP 质量：coarse/reference 可产生候选，但 legacy fine ICP overlap/stability 检查 `RetVal_MULTIPLY_REGIONS(7)` 拒绝。
- 下一单 owner 应查 `LegacyFeatureReLOCAdapter` 的 ReLOC pose / raycast reference / particle coarse pose 到 `LegacyIcpReferenceAligner` 的 pose 语义与支撑点一致性；不要放宽 fine ICP overlap/stability 检查来制造成功。

2026-08-09 2608051004 ReLOC recovery current-status document:

整理：

- 新增集中状态页：`docs/planning/2026-08-09-tracking-v3-reloc-recovery-current-status.md`。
- 文档固化当前结论：产品默认路径仍是 V3，原始现场基线 `260805-100311.log` 第二 session 是 accepted `207/299`、frame `208..298` 无恢复、唯一 ReLOC 在 line `2001` 因 `frameV=0/candidates=0` 失败、mesh `integratedFrames=207`。
- 文档补充现存产品复跑状态：`260805-112506.log` 是完整 `0..298` 但无 Pause/mesh/export 的中间证据，ReLOC `140/0`；`260805-114331.log` 是当前 hash `E52BA7E8EAB52032F5073E4608ED0189921E99CB99E1E8743A686992A86846B2` 的 stop/export 证据，但实际只到 frame `247`，ReLOC `94/0`。
- 最新现存 `260805-195322.log` 仅 V3 初始化，无 frame / ReLOC 标记，不能作为本问题验证日志。

当前方案：

- 下一单 owner 固定为 `LegacyFeatureReLOCAdapter` pose/reference/coarse-to-fine consistency。
- 先补齐当前 hash 产品链 `0..298` 完整复现；若仍失败，只查 adapter handoff 事实与缺失诊断，不调 validator / ReLOC gate / GO 权重 / fine ICP 质量检查，不把 legacy 作为默认产品输出。

验证：

- `git diff --check -- docs/planning/progress.md`：通过，仅 `docs/planning/progress.md` 既有 CRLF warning。
- `git diff --check --no-index -- NUL docs/planning/2026-08-09-tracking-v3-reloc-recovery-current-status.md`：通过；退出码 `1` 仅表示 NUL 与新文件存在 diff，无 whitespace error。

2026-08-09 2608051004 ReLOC adapter pose-chain diagnostics: pre-edit boundary

Target:

- 在 `LegacyFeatureReLOCAdapter` / `LegacyIcpReferenceAligner` 记录 feature
  world pose、raycast reference pose、particle coarse pose、fine input/result
  relative pose、final world pose 和组合不变量；澄清 `RetVal_MULTIPLY_REGIONS`
  的可观测退出事实。
- 为被拒绝 ReLOC candidate 加 known-transform 与 rejection-isolation 合约。

Non-target:

- 不改 Tracking V3 对外默认路径；legacy 只作内部诊断参考。
- 不改 ReLOC candidateLimit、内部 Hough/RANSAC、trigger gate、validator、GO
  权重、fine ICP quality checks 或任何 accepted/map mutation 策略。

Touched files planned:

- `docs/planning/2026-08-09-tracking-v3-reloc-recovery-current-status.md`
- `docs/planning/task_plan.md`
- `docs/planning/findings.md`
- `docs/planning/progress.md`
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.*`
- `src/TrackingV3/Recovery/ReLOCTypes.h`
- `src/TrackingV3/Align/LegacyIcpReferenceAligner.*`
- `src/Tracking/IcpBaseOnCam.*` (仅增加 fine ICP core/check/first-iteration
  只读诊断快照)
- `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp`
- `SlamSample/SlamSample.cpp`（仅离线 CSV）
- `tests/TrackingV3RelocPipelineContract.cpp`

Exit criteria:

1. 代码只增加 observability，pose/candidate acceptance 行为与阈值保持不变。
2. `TrackingV3ContractTest` build + exe、`SlamSample` Release build、
   `git diff --check` 通过。
3. source/runtime Slam.dll hash 一致后，以
   `D:\code\_worktrees\dssi-adapt-res1f\build\Release` 完成
   `output2608051004_castModel_01\\Upper` frame `0..298` 产品 local-frame
   重跑，记录新 summary、accepted/rejected、mesh、PLY hash；若仍失败据事实选择
   下一 owner。

Pre-edit evidence:

- `260805-112506.log`：ReLOC `140/0`，其中 FineAlignment `131`；故持续 retry
  不是当前主阻断。
- `260805-112506.log` FineAlignment 重解析：`fineRetVal=7` 为 `131/131`，
  `fineCorr=0` 为 `127/131`；需要检查 pose/reference handoff，不放宽 ICP。
- `LegacyIcpReferenceAligner.cpp:221-276` 以 `referencePose.inverse() *
  initialPose` 作为 legacy fine ICP 初值；`LegacyFeatureReLOCAdapter.cpp:536-617`
  提供该两端的世界位姿。

2026-08-09 2608051004 ReLOC adapter pose-chain diagnostics: implementation and build

Implemented, without changing ReLOC candidate count, trigger/validator/fine-ICP
thresholds, or workflow acceptance:

- `ReLOCTypes.h` now carries a structured feature/raycast/particle/fine/final
  pose chain plus unambiguous delta fields and composition errors. Existing
  `selectedDelta` remains compatibility-only.
- `IcpBaseOnCam` now snapshots first-iteration correspondence, the underlying
  teeth-ICP core return, and the post-check return. The existing public return
  path remains unchanged: a core failure still maps to
  `RetVal_MULTIPLY_REGIONS`; the new fields disclose that mapping rather than
  changing it.
- `LegacyIcpReferenceAligner` copies those snapshots and both relative poses.
  `LegacyFeatureReLOCAdapter` publishes them in
  `TRACKING_V3_RELOC_POSE_CHAIN`; its existing fine candidate construction and
  acceptance eligibility are unchanged. `coarseCorr` is explicitly exported
  as a support proxy, because it remains `min(fixedValid,movingValid)`.
- `TrackingFrameSummary` and `SlamSample` now write the complete matrices to
  `TrackingV3ReLOCPoseChainDiagnostics.csv` for offline V3 replay.
- `TrackingV3RelocPipelineContract` now locks known feature/raycast/particle/
  fine pose composition deltas.

Build/contract evidence:

- First `TrackingV3ContractTest` link attempt failed once because the new
  inline `Matrix4f::inverse()` helper lacked `<Eigen/LU>`. Added that header;
  no algorithmic code changed in the retry.
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`: passed.
- `dist\\bin\\Release\\TrackingV3ContractTest.exe`: passed.
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`: passed.
- Both builds retain the pre-existing `src/DataStructures/CloudWithWeight.h:116`
  C4172 warning. `git diff --check` for this slice passed with only CRLF
  conversion warnings.

Next active action:

- Run `D:\\Data\\output2608051004_castModel_01\\Upper` through the current
  V3 `SlamSample` with source folders `0..298` (the current harness step is
  `1`, verified at `SlamSample.cpp:5603-5605`), then inspect the new pose-chain
  CSV and runtime log before synchronizing the product DLL.

2026-08-09 2608051004 pose-chain replay closure: pre-edit boundary

Current replay evidence:

- Standard `finish` replay archived to
  `dist/tracking-v3-smoke40/current_v3/reloc_pose_chain_2608051004_0_298_20260809.stdout.log`
  and `log_reloc_pose_chain_2608051004_0_298_20260809_2026-08-09_15-20`.
  It processed `299`, accepted `82`, rejected `217`, last accepted frame `85`,
  and attempted ReLOC `204` times with `0` accepted. This is offline adapter
  diagnostics only, not a substitute for the product-chain baseline.
- The replay confirmed pose composition is self-consistent: all observed
  fine/final composition errors are below `0.01mm`. It also showed that the
  current first-correspondence snapshot remains `-1` for every fine attempt;
  the snapshot was not assigned in the actual `realTime_icp_teeth()` loop.
- `TrackingV3ReLOCPoseChainDiagnostics.csv` is intentionally emitted by
  `RunTrackingV3Smoke`, not the normal `SlamInterface` `finish` harness. The
  standard replay therefore correctly did not emit that CSV. The next offline
  diagnostic replay must use the explicit `v3-smoke` mode; it remains an
  internal diagnostic and does not replace downstream product reproduction.

Target before the next replay:

- Assign the already-existing read-only first-iteration snapshot immediately
  after the first `get_correspond_and_disAvg()` call in
  `IcpBaseOnCam::realTime_icp_teeth()`.
- Run the same data in `v3-smoke` mode to create the complete pose-chain CSV
  and classify core exits using actual first-iteration correspondence.

Non-target:

- No candidate-count, trigger, validator, fine-ICP quality, or accepted-map
  behavior change. No legacy output becomes a product result.

Exit criteria:

1. First-correspondence remains a read-only metric and preserves every ICP
   return path.
2. Release `TrackingV3ContractTest` build/exe and `SlamSample` build pass.
3. The `v3-smoke` CSV has one row per ReLOC attempt and provides a factual
   next owner for the downstream `0..298` product replay.

2026-08-09 2608051004 feature-seeded fine hypothesis: pre-edit boundary

Evidence from `TrackingV3ReLOCPoseChainDiagnostics.csv`:

- `194` ReLOC rows were emitted; `174` executed fine ICP. Of those, `156`
  returned `fineCoreRet=7/finePostCheckRet=7`, while `147` still had positive
  first-iteration correspondence (mean `377`). Another `17` reached core `0`
  and were rejected by post-check `7`.
- The core-rejected group has `particleDeltaFromFeature` median `46.630mm`,
  mean `53.361mm`, and maximum `169.504mm`; pose composition errors remain
  below `0.01mm`. This is a hypothesis-quality signal, not a proven coordinate
  error.
- Legacy preserves the same order, feature -> unguided raycast -> particle ->
  fine (`TeethSlam.cpp:2257-2316`), and the current V3 particle values match
  legacy (`interDistance=200`, `interNum=4`, `sample=1500`).

Target: add a diagnostic-only fine ICP from the feature ReLOC world pose
against the same raycast reference. The particle-seeded fine result remains the
only behavior path; record both hypotheses in the existing compact log/CSV.

Non-target: no candidate promotion, `candidateLimit`, ReLOC-internal,
validator, threshold, accepted-history, or fusion change.

Exit criteria: Release contract/SlamSample builds pass and an explicit
`v3-smoke` replay establishes whether this direct hypothesis passes the
unchanged quality checks on any post-loss frame.

2026-08-09 2608051004 feature-seeded fine hypothesis: implementation and replay

Implemented a diagnostic-only fine ICP hypothesis in
`LegacyFeatureReLOCAdapter` after the raycast reference is validated and before
particle coarse alignment. It uses the feature ReLOC world pose as `initialPose`
against the same `referenceFrame/referencePose/nativeReferenceView` as the
main fine call. The result is stored in `ReLOCResult::featurePoseFine`, emitted
in the compact `TRACKING_V3_RELOC_POSE_CHAIN` log, copied to
`TrackingFrameSummary`, and fully exported by
`TrackingV3ReLOCPoseChainDiagnostics.csv`; it is not added to candidates or
accepted/map output.

Initially the probe shared `legacyIcp_`. This was replaced before final evidence
with a separate same-option `featurePoseFineIcp_` member, so its internal ICP
state cannot affect the main particle->fine invocation. The shared-instance
replay is excluded from conclusions.

Contract/build verification after isolation:

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest`: passed.
- `dist\\bin\\Release\\TrackingV3ContractTest.exe`: passed.
- `cmake --build dist/build/x64 --config Release --target SlamSample`: passed.

Final isolated artifacts:

- stdout: `dist/tracking-v3-smoke40/current_v3/reloc_feature_pose_fine_isolated_2608051004_0_298_20260809.stdout.log`.
- runtime log: `dist/tracking-v3-smoke40/current_v3/log_reloc_feature_pose_fine_isolated_2608051004_0_298_20260809_` prefix; CSV write is line `459`, timing is line `479`.
- CSV: `dist/tracking-v3-smoke40/current_v3/TrackingV3ReLOCPoseChainDiagnostics.csv`.
- source `Slam.dll` SHA256 after this build:
  `D7ACB8F87FBB2F0E7536DCE493D6B66E294906E934A3BF360B0749EBA44A67D6`.

Final facts: source `0..298` processed `299` frames; ReLOC CSV has `204` rows
with raw transform count `1` each and no ReLOC accepted. The feature-pose fine
probe ran `203` times, passed unchanged checks `0` times (`200` core rejects,
`3` post-check rejects). Internal frameId `>=208` has `84` probes and `0`
passes, while all `84` have positive first correspondence. Feature initial pose
relative to its raycast reference is identity within `1.71e-5mm` translation.

Decision: do not promote feature pose, tune particle, relax fine/validator, or
change `candidateLimit`. `ReLOCRecoveryWorkflow.cpp:232` sets that field but
the adapter does not consume it; its raw transforms vector had one element on
every attempt. Next owner is raw feature candidate provenance and recall.

2026-08-09 downstream runtime synchronization

Verified `DentalScanSystem` was not running, backed up
`D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll` to
`Slam.dll.before-reloc-feature-pose-fine-20260809-1612`, then copied the
verified V3 source DLL from `dist\bin\Release`. Post-copy source/target SHA256
both equal `D7ACB8F87FBB2F0E7536DCE493D6B66E294906E934A3BF360B0749EBA44A67D6`.
No scan UI was started; the next product `0..298` local-frame run is user-driven
and must be evaluated separately from offline smoke evidence.

2026-08-09 flag-driven downstream product replay and ReLOC recovery

Automation boundary:

- Added an opt-in downstream test entry at
  `D:\code\_worktrees\dssi-adapt-res1f\src\Widget.cpp:125-211`. It only runs
  when `developer_auto_local_scan.flag` exists, reads the existing
  `LocalFrame.start_frame/max_frames`, starts Upper after initialization,
  waits for the exclusive target frame, calls the normal `StopScanner`, and
  exits. No mouse, keyboard, screenshot, or window-control tool was used.
- Built `cmake --build build --config Release --target DentalScanSystem`.
  The build passed with existing C4091/fmt linker warnings. The generated
  `ServiceInterface.dll` was backed up and copied from
  `build\ServiceInterface\Release` into runtime `build\Release`; post-copy
  SHA256 is
  `E65E1EB343D0570BA3C85814839F0AA056E7B639DD2F3B2F28CF9A478040B48D`.
- Source/runtime V3 `Slam.dll` remained hash-equal at
  `D7ACB8F87FBB2F0E7536DCE493D6B66E294906E934A3BF360B0749EBA44A67D6`.
  The one-shot flag was disabled after completion.

Product evidence:

- Log:
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260809-163213.log`;
  archived log SHA256
  `C0CD5E009345A7ADF4749580F76D0854E1BB42A04AF1C032DB6EA4C3C9CB00D0`.
- Lines `25/49/50` prove flag, exact Upper `0..298` setup, and Tracking V3.
  Lines `663/665/671/675/676/677` prove max frame, auto target, PauseSlam,
  new PLY export, completed Stop, and final summary.
- Final frames: processed `299`, accepted `173`, rejected `126`, last accepted
  `273`, accepted after frame `206` = `25` at the contiguous range
  `249..273`. Mesh output has `integratedFrames=172`.
- ReLOC attempts `117`: FineAlignment `110`, CoarseAlignment `7`. Frame `249`
  is the sole workflow acceptance. Adapter line `559` records unchanged-gate
  fine success (`ret=0`, residual `0.011049`, overlap `0.338`, corr `27413`);
  interface line `561` records `accepted=true prior=6`, i.e. Reloc.
- The adapter summary's `accepted=false` is pre-normalization candidate-facts,
  not final workflow acceptance. Code evidence is
  `ReLOCRecoveryWorkflow.cpp:107-128` and `280-290`.

Mesh evidence:

- Fresh `Upper.ply`: `58,023` vertices / `111,076` faces, SHA256
  `CB9D627EBA3A5B65C02D67FF561B909C69B2041BA64D7B5797B43CCED128A6A8`.
- One connected component; PCA bbox
  `57.876 x 22.631 x 15.082mm`. Relative to the prior integrated-148 product
  mesh, new-to-old surface distance has median `0.0030mm`, p95 `0.0166mm`,
  `96.31% <= 0.2mm`, and `97.75% <= 1mm`.
- Overlay artifact:
  `dist/tracking-v3-smoke40/current_v3/product_reloc_recovery_249_overlay.png`.
  No gross detached component, duplicate jaw, or bbox explosion is present;
  local stitch accuracy remains outside this automated acceptance.

Decision:

- Continuous retry is now product-positive on the required saved data without
  threshold or acceptance-gate changes. Do not proceed directly to raw
  candidate tuning.
- Next owner is workflow-level ReLOC result logging followed by a second
  identical product run. The repeat run decides whether raw candidate
  provenance/recall is still the next algorithm owner.

2026-08-09 workflow summary validation and repeat product replay

Implementation/build state:

- `ReLOCRecoveryWorkflow` now emits one guarded
  `TRACKING_V3_RELOC_WORKFLOW_SUMMARY` after candidate normalization. The log
  distinguishes adapter facts from final workflow acceptance.
- The initial log call crashed the logger-less contract path; the final code
  guards it with `aftercure::Log::GetLog() != nullptr`.
- `TrackingV3ContractTest` build/exe and `SlamSample` Release build passed.
- Source/runtime `Slam.dll` SHA256 before the repeat run was
  `13D36071A088E24AA5F69546D80FA6E4FD7693F6FA1E07D7974694C035DACA0D`.

Repeat product evidence:

- One-shot flag run, no mouse/keyboard/window control. Log:
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260809-170722.log`,
  SHA256
  `6A8741CCAF53ED54B3D7998BBEB14EBDD705560CABACFE0E41A30620DE9E6332`.
- Lines `25/50/837-851` prove flag, Tracking V3, frame `0..298`, Pause, mesh,
  PLY export, automatic Stop, and final `processed=299 accepted=149
  rejected=150 mapFrames=148`.
- Last accepted is frame `148`; post-206 accepted count is `0`; mesh
  `integratedFrames=148`. ReLOC workflow attempted `140`, accepted `0`;
  stages: FineAlignment `134`, CoarseAlignment `5`, RaycastReference `1`.
- Repeat output `Upper.ply` SHA256 is
  `FD5A4ACC8D27B7968BBA0E31118F0BD945247EFE6B8C63ABF9501D4258FDC0A6`.
- The prior successful run rejected frame `148`; this repeat accepted it.
  Frame 249 changed from feature/particle delta `107.346/49.033mm` and core
  pass to `100.474/58.210mm` and core reject. Recovery is therefore not
  repeatable and raw candidate provenance/recall becomes the next owner.

2026-08-09 raw ReLOC candidate provenance: pre-edit boundary

Target:

- Add read-only diagnostics for map/current feature and descriptor counts,
  raw matches, Hough maxima/support, RANSAC consensus count/ratio, and raw
  transform; carry them through the V3 adapter log and offline CSV.

Non-target:

- No legacy product output and no candidate generation, detector/Hough/RANSAC
  parameter, particle, fine ICP, validator, trigger, candidate limit,
  accepted-history, or map behavior change.

Planned files:

- `src/ReLoc/ReLOC.h`
- `src/ReLoc/ReLOC.cpp`
- `src/TrackingV3/Recovery/ReLOCTypes.h`
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp`
- `src/TrackingV3/Metrics/TrackingMetricsTypes.h`
- `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp`
- `SlamSample/SlamSample.cpp`
- focused ReLOC contract only if a stable public diagnostic contract can be
  asserted without coupling tests to feature-extractor output.

Exit criteria:

1. Diagnostics are reset per `Align()` call and preserve every existing ReLOC
   return and transform.
2. Release `TrackingV3ContractTest` build/exe and `SlamSample` build pass.
3. Source/runtime DLL hashes match before a flag-driven product `0..298` run;
   the new log identifies the first raw stage where successful and failed
   attempts differ.

2026-08-10 raw ReLOC provenance implementation and repeated product evidence

Implementation:

- `ReLOC` now records per-view feature/descriptor counts, feature order/set
  hashes, pair raw matches, Hough maxima/support, RANSAC consensus/ratio,
  transform slot/valid counts, and the raw matrix.
- V3 carries this as `ReLOCRawFeatureDiagnostics`, logs one
  `TRACKING_V3_RELOC_RAW_SUMMARY` per attempt, and writes the fields plus raw
  matrix to `TrackingV3ReLOCPoseChainDiagnostics.csv`.
- No ReLOC candidate, threshold, acceptance, map, particle, fine ICP, or
  validator behavior changed.

Verification:

- `TrackingV3ContractTest` build passed; executable passed.
- `SlamSample` Release build passed.
- Offline `v3-smoke 0..298` completed in `294.962s`; CSV has `204` rows,
  `224` columns, raw stage `Transform` and valid raw transform on all rows.
- Source/runtime diagnostic DLL SHA256:
  `EE4CCEF9B73E655B45D6ACE7AE96904C0239BFD5FED8E8D87CAAC59E6E448FB3`.

Repeated product runs:

- `260810-152056.log`: `182/117`, last accepted `273`, post-206 accepted
  `33` in `217..231;256..273`, workflow ReLOC `108/2` at `217/256`, mesh
  `integratedFrames=180`, PLY SHA256
  `44890F38971914EC786E6E520BCB4463CDD266F91217645E2520BE2974FBC05F`.
- `260810-152549.log`: `150/149`, last accepted `230`, post-206 accepted `1`,
  workflow ReLOC `138/1` at `230`, mesh `integratedFrames=149`, PLY SHA256
  `CA8F9F3AABCEDEABD6F32B43A6219C5E3FF77C7FAD54EC770525CCCB932CD4FC`.
- Both flags were disabled after completion; no product process remains.

Cross-run raw comparison before first recovery:

- Common attempts: `64`.
- Frame feature count differs `58`, order hash `64`, set hash `62`.
- Map feature count/order/set differ `64/64`.
- Raw match differs `64`, Hough support `63`, RANSAC consensus `60`, raw
  transform `64`.
- Frame `151` line `270` in both logs is the compact proof: same saved frame,
  different feature set and all downstream raw facts.

2026-08-10 deterministic flat-point extraction: pre-edit boundary

Target:

- Canonicalize `ApplyFlatPointsDetector_tbb()` output by sorting point ids
  inside each voxel, sorting voxels by key, and sorting the concurrent
  best-point result before hierarchical reuse.

Non-target:

- No detector parameter, flatness score, matcher, Hough, RANSAC, particle,
  fine ICP, validator, trigger, candidate, accepted-history, or map change.

Planned file:

- `src/ReLoc/ReLOC_LRF.cpp` only, plus planning evidence and existing tests.

Exit criteria:

1. Contract/SlamSample Release builds pass.
2. Two identical offline runs have matching frame feature count/set/order hash
   and raw transform for common attempts.
3. Repeated product runs converge on accepted/rejected, ReLOC accepted frames,
   integrated frames, and PLY hash or expose the next deterministic layer.

2026-08-11 deterministic ReLOC input repair and full offline replay

Implementation:

- src/ReLoc/ReLOC_LRF.cpp:
  - sorted voxel point ids and voxel keys before flatness reduction;
  - changed parallel point reads to local coordinate buffers;
  - changed flatness radius queries to thread-local ReLOC::KdTree;
  - sorted neighbor ids before cosine accumulation;
  - sorted final best-point ids before hierarchical reuse.
- src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:
  - canonicalizes map/current mesh vertex order and remaps/sorts faces before
    ConvertToVtkPolyData.

Verification:

- git diff --check for the two edited files passed.
- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest passed.
- dist/bin/Release/TrackingV3ContractTest.exe passed.
- cmake --build dist/build/x64 --config Release --target SlamSample passed.
- Short double-run reloc_canon_short_r1/r2 0..100 passed the raw determinism
  gate for feature counts/hashes, matches, Hough, RANSAC, and ratio on all 14
  common attempts; only raw matrix frame 94 differed at last printed decimals.
- Full run reloc_canon_full_20260811 0..298 completed in 402.527s. ReLOC
  attempted 204, accepted 0; post-206 attempted 84, accepted 0; raw reached
  transform on every attempt; map feature count/hash stayed fixed at
  2576 / 7092653595140927367.

Current status:

- The repeatability bug in raw ReLOC input construction is fixed for offline
  replay. The remaining failure is adapter refinement/selection after raw
  ReLOC, not trigger coverage or current-frame mesh construction.
- Full replay still has missing world poses 86-299 and no reacquisition.
- Next owner: compare raw feature pose, raycast reference, particle/coarse
  pose, feature-seeded fine, and final fine rejection for frames 209/287 and
  internal controls 177/135; use legacy only as a diagnostic reference.

2026-08-11 one-frame TSDF ReLOC frame-mesh repair

Implementation:

- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp` now builds the
  current ReLOC frame mesh through a legacy-equivalent one-frame TSDF and
  Marching Cubes path before falling back to the old direct ordered-pixel mesh.
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h` defaults this path on
  with `useLegacyOneFrameTsdfFrameMesh=true` and records fallback state.
- `src/TrackingV3/Runtime/TrackingV3ComponentGraph.cpp` passes the existing
  legacy octree TSDF options into the adapter, so the repair stays inside the
  V3 adapter boundary and does not add a second product configuration path.
- Diagnostics now carry `frameMeshBuildMode` and
  `frameMeshFallbackUsed` through ReLOC result, frame metrics, summary, and
  `TrackingV3ReLOCPoseChainDiagnostics.csv`.

Verification:

- Release `TrackingV3ContractTest` build passed.
- Release `dist/bin/Release/TrackingV3ContractTest.exe` passed.
- Release `SlamSample` build passed.
- Full offline V3 smoke on
  `D:\Data\output2608051004_castModel_01\Upper` source `0..298`:
  `193/299` unique accepted source frames, `106` rejected, last accepted
  source `298`.
- source `208..298` accepted `70` frames:
  `211-230;234;237-268;271-272;284-298`; longest continuous post-206 span
  is `237-268` (`32` frames).
- ReLOC workflow `78/7`; accepted frames
  `90;118;123;140;212;235;285`; post-206 accepted frames
  `212;235;285`. The post-206 attempts all used
  `frameMeshBuildMode=1`, `frameMeshFallbackUsed=0`.
- Evidence artifacts:
  `D:\code\slam-refactor\log_reloc_oneframe_full_20260811_2026-08-11_14-37-43.log`;
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\log_reloc_oneframe_mesh_20260811_2026-08-11_14-44-07.log`;
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3WorldPoseDiagnostics.csv`;
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3ReLOCPoseChainDiagnostics.csv`.

Mesh / risk state:

- Exported
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\FinalFusionFront.ply`
  has `65805` vertices / `125252` faces, PCA bbox
  `57.727 x 28.638 x 22.666mm`, and tracking-reference TSDF `frames=179`.
- Face connectivity has one main component (`58362` vertices, `88.69%`) and
  smaller components; sampled current-to-integrated148 distance has
  `88.417% <=2mm`, while integrated148-to-current has `99.833% <=2mm`.
- This is positive recovery evidence but not final mesh acceptance. The offline
  replay loses at source `146`, earlier than the original online session, so
  disconnected components can come from missing connecting frames. Product
  flag replay with the corrected DLL is still required before a product
  conclusion.

Current status:

- V3 ReLOC no longer fails because of trigger coverage, current-frame
  `frameV=0`, raw feature nondeterminism, candidate absence, or direct
  pixel-mesh semantics.
- The next single owner is recovery publish/fusion safety plus downstream
  product-path repeatability. Do not tune ReLOC/fine/validator thresholds,
  `candidateLimit`, particle parameters, or GO weights.

2026-08-12 downstream product repeatability checkpoint

Boundary:

- Default/product conclusion remains Tracking V3. Legacy is only a diagnostic
  reference and is not reported as the external product result.
- The downstream runtime used in this checkpoint is
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release`.
- The active one-shot `developer_auto_local_scan.flag` was disabled after the
  third run as
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release\developer_auto_local_scan.flag.disabled-after-260812-171534`.

Implementation/code evidence for the currently tested V3 DLL:

- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:33` defines
  `LegacyReLOCFrameMeshBuilder`.
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h:23` defaults
  `useLegacyOneFrameTsdfFrameMesh=true`.
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:701` selects the
  one-frame TSDF current-frame mesh path; line `707` records build mode
  `kFrameMeshBuildLegacyOneFrameTsdf`.
- `src/TrackingV3/Runtime/TrackingV3ComponentGraph.cpp:60` passes the
  legacy octree TSDF options into the V3 ReLOC adapter.
- `src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp:315` emits the final
  workflow-level `TRACKING_V3_RELOC_WORKFLOW_SUMMARY`, after adapter facts
  are normalized into product recovery acceptance.
- `src/TrackingV3/Recovery/ReLOCTypes.h:224`,
  `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp:175`, and
  `SlamSample/SlamSample.cpp:2842` carry/export `frameMeshBuildMode` and
  `frameMeshFallbackUsed`.

Product path evidence, same saved Upper `0..298`:

- Run 1 log
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260812-165910.log`
  SHA256 `367EC4E10B8D702D2B1951F727161106598E7B847924041DE80C8F1144C6C5E8`.
  Lines `49/50` prove LocalScanner and Tracking V3 Start. Line `711`
  proves max frame `299`; line `724` reports `processed=299 accepted=227
  rejected=72 mapFrames=225`. Accepted frames after source `206`: `78`,
  ranges `211-231;234-273;282-298`. Workflow ReLOC accepted frames:
  `211@L564;234@L603;282@L685`. Final mesh line `717`:
  `vertices=67505 faces=128599 integratedFrames=225`. Export line `722`.
  PLY backup
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Upper.ply.before-oneframe-tsdf-r2-20260812-170629`
  SHA256 `7529C3F8BD081E131B9E38065037B089EC7350200972C65D4A256A368697C1E4`.
- Run 2 log
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260812-170629.log`
  SHA256 `07AC745070627BC7396B0EC431A2C827C1E4AD0A67E8173EC342D6A728DE53F6`.
  Lines `49/50` prove LocalScanner and Tracking V3 Start. Line `720`
  proves max frame `299`; line `734` reports `processed=299 accepted=224
  rejected=75 mapFrames=222`. Accepted frames after source `206`: `75`,
  ranges `211-231;235-273;284-298`. Workflow ReLOC accepted frames:
  `211@L564;235@L608;284@L697`. Final mesh line `727`:
  `vertices=67499 faces=128592 integratedFrames=222`. Export line `732`.
  PLY backup
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Upper.ply.before-oneframe-tsdf-r3-20260812-171534`
  SHA256 `154DEEF10B5CA0058EA4B918E86AAED692B7230452EE7ED9690570F4518D7CAB`.
- Run 3 log
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260812-171534.log`
  SHA256 `611D1292D9BB294ED7F7EE6DB5507E6B8CD1A2214687D46D21E964043A40FB24`.
  Lines `49/50` prove LocalScanner and Tracking V3 Start. Line `710`
  proves max frame `299`; line `724` reports `processed=299 accepted=227
  rejected=72 mapFrames=225`. Accepted frames after source `206`: `79`,
  ranges `211-231;234-273;281-298`. Workflow ReLOC accepted frames:
  `211@L568;234@L605;281@L682`. Final mesh line `717`:
  `vertices=67269 faces=128163 integratedFrames=225`. Export line `722`.
  Current PLY
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Upper.ply`
  SHA256 `7EFB69F2386E16BB54CC3A9C6C64ED634F1440BE370D502018F10A3B54F8634B`.

Run 3 accepted ReLOC detail:

- `260812-171534.log:568`: frame `211`, `accepted=true`,
  `selectedSource=fineAlignment`, `residual=0.010580`, `overlap=0.437`,
  `corr=35518`, `selectedDeltaMm=6.891`.
- `260812-171534.log:605`: frame `234`, `accepted=true`,
  `selectedSource=fineAlignment`, `residual=0.016567`, `overlap=0.480`,
  `corr=6020`, `selectedDeltaMm=1.072`.
- `260812-171534.log:682`: frame `281`, `accepted=true`,
  `selectedSource=fineAlignment`, `residual=0.014558`, `overlap=0.405`,
  `corr=13159`, `selectedDeltaMm=4.425`.
- `260812-171534.log:683` confirms the product interface accepted frame
  `281` with `prior=6` (Reloc); `260812-171534.log:709` confirms frame
  `298` remained accepted, so recovery continued to the end of the saved
  segment.

Current conclusion:

- The original symptom, where V3 lost tracking after frame `208` and never
  accepted again, is fixed on the required product path. Three downstream
  Tracking V3 runs over the same saved `0..298` sequence all recovered after
  frame `206`; the first recovery was consistently frame `211`.
- The result is not bit/trajectory identical. Run-level totals and later ReLOC
  recovery points differ: `227/72 @ 211,234,282`,
  `224/75 @ 211,235,284`, and `227/72 @ 211,234,281`.
- Therefore the next owner is not ReLOC trigger availability, current-frame
  `frameV=0`, raw candidate recall, fine ICP gate relaxation, validator
  relaxation, or `candidateLimit` tuning. The next owner is recovery
  publish/fusion safety and residual product-path repeatability around the
  second/third recovery episodes, especially frames `232..235` and
  `279..284`.
2026-08-12 recovery publish/fusion repeatability execution started

- Synchronized the retrospective and next-phase owner into
  `docs/planning/task_plan.md` and `docs/planning/findings.md`.
- Current product fact remains: all three corrected Tracking V3 downstream
  runs recover first at frame `211`; later ReLOC frames and integrated-frame
  totals are not identical.
- Excluded from this phase: ReLOC/fine/validator/GO threshold tuning,
  `candidateLimit`, raw feature-pose publication, legacy product output, and
  unbounded retry changes.
- Active implementation phase: add read-only fingerprints through recovery
  publication, accepted-frame commit, map projection, and fusion integration,
  then run the existing Release contracts and a focused replay.

2026-08-12 recovery projection fingerprint instrumentation implemented

- Extended `AcceptedFrameStoreProjectionStats` with the last consumed
  recovery episode ID, pose fingerprint, accepted-sequence fingerprint,
  update status, integrated flag, and integrated point count.
- Both normal projection integration and the explicitly skippable output
  fusion no-valid-points path now retain the exact committed-record
  fingerprints before advancing the projection cursor.
- Extended `TRACKING_V3_STORE_PROJECTION_SUMMARY` and
  `TRACKING_V3_FINAL_MESH_SOURCE_SUMMARY` with these read-only facts.
- Extended `TrackingV3WorldPoseDiagnostics.csv` and
  `TrackingV3PoseDiagnostics.csv` with lost-recovery anchor, context accepted
  fingerprints, current accepted fingerprints, and tracking-map integration.
- Added focused AcceptedFrameStore and recovery/output projection assertions,
  including the skippable output-fusion path. No tracking, ReLOC, validation,
  threshold, candidate, or fusion decision behavior was changed.
- Verification is pending: Release contracts, `SlamSample`, then two identical
  V3 replays over saved Upper `0..298`.

2026-08-12 first fingerprint double replay completed

- Release `TrackingV3ContractTest` build and executable passed; Release
  `SlamSample` build passed; `git diff --check` reported only existing line
  ending warnings.
- Completed two identical Tracking V3 replays tagged
  `reloc_recovery_fingerprint_r1_20260812` and
  `reloc_recovery_fingerprint_r2_20260812`; both exited `0`.
- Both runs are accepted-history identical: `193/299` world poses, last source
  `298`, post-206 accepted `70`, ReLOC accepted
  `90;118;123;140;212;235;285`, history `195`, tracking-reference map frames
  `179`, mesh `65805/125252`, bbox `57.727x28.638x22.666mm`.
- All accepted pose/sequence fingerprints match. Recovery projection ends at
  ordinal `180`, frame `273`, sequence hash `2411507804563702729`, integrated
  points `87294` in both runs.
- Earliest substantive split is frame `179` inside rejected ReLOC
  particle/coarse refinement under the same accepted context. This rules out
  publication/accepted-store/fusion as the earliest owner for this pair.
- Found and corrected a diagnostics-only missing-row CSV separator error;
  rebuild/replay is required before treating the archived CSV pair as final.
- Next action: inspect and remove particle/coarse nondeterministic state without
  changing particle parameters or acceptance thresholds, then repeat the same
  double replay.

2026-08-12 ReLOC input determinism execution resumed

- Re-read repository guidance, historical ReLOC diagnostics/design documents,
  and the current planning files before changing the execution owner.
- Updated the plan after the first fingerprint double replay: publication,
  AcceptedFrameStore, map projection, and output fusion are no longer treated
  as the earliest offline split.
- Active owner is now frame `179` ReLOC refinement input determinism. The next
  instrumentation will hash raycast positions/normals and the native/moving
  PointImage inputs before particle refinement.
- The repair decision is evidence-gated: input mismatch selects
  raycast/PointImage construction; identical inputs with different particle
  output select deterministic particle evaluation/ranking.
- No product decision, threshold, candidate, retry, or legacy ownership change
  is part of this phase.

2026-08-12 executable baseline restored

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest`
  passed.
- `dist/bin/Release/TrackingV3ContractTest.exe` passed with exit code `0`.
- `cmake --build dist/build/x64 --config Release --target SlamSample` passed.
- This validates the prior diagnostics-only CSV missing-row separator repair.
- Started the read-only ReLOC refinement-input fingerprint phase.

2026-08-12 ReLOC refinement-input fingerprints and focused replay

- Added structured fixed/moving PointImage slot counts, particle-valid counts,
  metadata/position/normal/weight/combined exact-bit hashes, plus ordered
  raycast tensor hashes when available.
- Propagated the fields through `CoarseAlignmentResult`, `ReLOCResult`, frame
  metrics, `TRACKING_V3_RELOC_RAW_SUMMARY`, and
  `TrackingV3ReLOCPoseChainDiagnostics.csv`.
- Added a coarse contract proving identical inputs keep identical fingerprints
  and a `0.001mm` native fixed-point change alters fixed position/combined
  hashes while leaving the moving hash unchanged.
- Release `TrackingV3ContractTest` build/executable passed after the change;
  Release `SlamSample` build passed.
- Completed focused replays `reloc_input_fingerprint_r1_20260812` and
  `reloc_input_fingerprint_r2_20260812` over `0..190`, both exit `0`.
- Preliminary frame `179` result: moving input and raw feature facts match,
  native fixed raycast PointImage differs, followed by particle/fine drift.
  Next action is to prove the earliest differing frame and inspect deterministic
  TSDF raycast/native PointImage construction rather than particle ranking.

2026-08-12 serial raycast root cause repaired

- Cross-run comparison confirmed frame `179` is the first differing ReLOC row
  through frame `190`; only native fixed PointImage hashes differ before
  particle/fine output diverges.
- Located undefined behavior in the active serial raycast path: the first
  zero-crossing branch shadowed the result point and then published an
  uninitialized vector.
- Replaced the shadowing declaration with assignment to an initialized result
  point. No threshold, retry, candidate, particle, fine ICP, validator, fusion,
  or product-default change was made.
- Next: rebuild contracts and `SlamSample`, then rerun the same focused pair.

2026-08-12 serial raycast repair focused verification started

- Post-fix Release `TrackingV3ContractTest` build passed and the executable
  exited `0`; Release `SlamSample` build passed.
- Completed focused replays `reloc_raycast_temp_fix_r1_20260812` and
  `reloc_raycast_temp_fix_r2_20260812` over source `0..190` with VTK and mesh
  export disabled and harness-only `feedSleepMs=0`.
- Both runs exited `0`, used config digest `33f5a23e1cdd6a90`, and took
  `88.941s` and `89.912s` runtime respectively.
- Each archived ReLOC CSV has `45` data rows, `245` columns, and exactly one
  row for frame `179`. Field-level comparison is the active verification gate;
  no determinism conclusion has been made yet.

2026-08-12 post-fix focused comparison result

- Frame `179` is now fully identical across all `245` ReLOC diagnostic fields.
  The serial raycast uninitialized hit-point defect is therefore closed for
  its original reproducer.
- The complete focused pair still has `210` differing cells, concentrated at
  frames `172` and `190`, plus `rawMatchCount=8844/8845` at frame `191`.
- The first remaining split is frame `172`. Raw feature counts/hashes, match
  count `11853`, Hough support `57`, RANSAC consensus `20`, and one valid raw
  transform agree, but four raw transform float elements differ before the
  raycast reference is built.
- Full `0..298` replay was correctly not started because the focused
  determinism gate failed. Active owner moved upstream to raw feature-transform
  estimation in the legacy ReLOC module used through the V3 adapter.
- One PowerShell comparison command failed with an empty pipe element; it was
  replaced by an explicit result array and did not affect generated evidence.

2026-08-12 consensus/Horn input diagnostics

- Added read-only RANSAC consensus index order/set hashes, consensus match
  identity order/set hashes, score-only hash, and exact-bit target/reference
  point-coordinate hashes consumed by Horn orientation.
- The first short `0..172` probe pair had identical computed ReLOC outputs;
  its only differences were combined match hashes whose identity and score
  contributions had not yet been separated.
- Confirmed current Hough invocation does not use `matchScore` as weight and
  RANSAC/Horn consume feature point coordinates, not match scores.
- A parallel build attempt against the same MSBuild tree caused a
  `ZERO_CHECK.lastbuildstate` file-lock failure for `SlamSample`; the contract
  target succeeded. Verification continues serially because this was a build
  orchestration error, not a source failure.

2026-08-12 Horn-input replay result

- Rebuilt `TrackingV3ContractTest` and `SlamSample` serially; contract exe
  passed. Two `0..190` replays with the expanded schema both exited `0` and
  produced `45` rows with `254` columns.
- The first calculation-affecting divergence is frame `161`. Consensus index
  order and reference point hash are equal, while target/current point hash is
  `6217057177865754995` vs `4303759930977827218`. Raw transform and fixed
  raycast hashes diverge afterward.
- Full `0..298` replay remains blocked. The active owner is now the current
  frame one-frame TSDF/Marching-Cubes mesh geometry used as ReLOC target input.

2026-08-12 canonical current-frame mesh focused replay

- Added stable triangle ordering to the one-frame TSDF/Marching-Cubes current
  frame mesh while preserving triangle winding and all algorithm parameters.
- Release `TrackingV3ContractTest` build/executable and Release `SlamSample`
  build passed before the focused replays.
- Replays `reloc_mesh_canonical_r1_20260812` and
  `reloc_mesh_canonical_r2_20260812` both exited `0` over source `0..190`,
  used config digest `33f5a23e1cdd6a90`, and exported `45` rows with `254`
  columns.
- Cross-run comparison has `34` remaining diagnostic-cell differences: `30`
  combined match/score hashes with unchanged identity and inactive score
  weighting, consensus target-point hashes at frames `161/168`, and
  `rawMatchCount` differences at frames `188/191`.
- Corrected these frame assignments from a handoff-summary transcription after
  direct comparison of the two archived CSV files; the total remains `34`.
- There are no remaining cross-run differences in raw transform, fixed
  PointImage, particle/coarse, fine alignment, selected delta, or final
  pose-chain facts. Stable mesh ordering therefore removes the previous
  downstream trajectory split and remains part of the current repair.
- Current target: add read-only fingerprints at the frame PointImage ->
  one-frame TSDF -> Marching-Cubes mesh boundary, repeat `0..190` twice, and
  repair only the earliest layer proven to differ.
- Current non-targets: no detector/Hough/RANSAC, Horn, particle, fine ICP,
  validator, trigger, fusion, GO, `candidateLimit`, legacy-product, commit,
  push, or UI-control change.

2026-08-15 frame-mesh boundary fingerprint implementation

- Added typed read-only diagnostics for the current-frame PointImage input,
  one-frame TSDF tree/leaf facts, and raw/canonical Marching-Cubes mesh order
  and set hashes.
- Propagated the diagnostics through `ReLOCResult`, `TrackingFrameSummary`,
  `TRACKING_V3_RELOC_FRAME_MESH`, and the existing ReLOC pose-chain CSV.
- Added contract assertions proving representative diagnostics survive the
  ReLOC publication path.
- First Release contract build failed at
  `LegacyFeatureReLOCAdapter.cpp:173`: `PointImage::get_vn()` is `size_t`, so
  `std::max(get_vn(), 0)` had no common template type. The fix is an explicit
  conversion to the existing frame-count `int` representation; no behavior or
  algorithm gate changed.

2026-08-15 frame-mesh boundary focused replay completed

- Ran `reloc_mesh_boundary_r1_20260815` and
  `reloc_mesh_boundary_r2_20260815` serially over saved Upper source `0..190`
  with absolute config path, VTK off, mesh export off, and the harness-only
  ninth argument set to `0`. Both exited `0` in `95.839s` and `95.587s`.
- Each archived ReLOC CSV has `45` rows and `277` columns. SHA256 values are
  `F5466FA4E69E73479B96946C50CAC2C2B1474BE830EEC8775A02CCBB8654AEB4` and
  `6AC4CA0B14BC3F82E1066767B5A6280FC6B8DBC146734A47DB70E81D7E867E0D`.
- Cross-run comparison found `84` differing cells on `28` frames. The earliest
  split, frame `142`, is raw MC vertex/triangle order only. PointImage, TSDF
  leaf/tree, raw geometry sets, and canonical mesh counts/order/sets are fully
  identical.
- Pair-direction inspection corrected the next owner: ReLOC pair `(0,1)` uses
  full-map view `0` as target and current-frame view `1` as reference. The
  differing target-point hashes are map-side; current-frame reference-point
  hashes are stable.
- The next instrumentation must hash the canonical full-map mesh plus exact
  map/frame feature coordinates, RF axes, scores, and descriptor values before
  matching.
- Full `0..298` replay remains blocked until the focused feature/descriptor
  path is classified and stable. No product threshold, candidate, trigger,
  particle, fine ICP, validator, fusion, or legacy-default change was made.
- One initial schema-comparison PowerShell expression used invalid
  `ForEach-Object Count -eq 0` syntax. It was replaced by an explicit
  `Compare-Object` result array; generated replay evidence was unaffected.

2026-08-15 full-map feature-boundary replay completed

- Added canonical full-map, per-view exact feature position/RF/scalar, and
  descriptor value fingerprints. Release `TrackingV3ContractTest` build/exe
  and Release `SlamSample` build passed.
- Replays `reloc_feature_boundary_r1_20260815` and
  `reloc_feature_boundary_r2_20260815` both exited `0` over source `0..190`,
  took `87.078s` and `87.935s`, and emitted `45x293` ReLOC CSVs.
- Comparison found `452` differing cells. Full-map canonical vertex/triangle
  order and set hashes differ on all `45` rows although mesh counts match.
  Current-frame canonical mesh remains stable.
- Both stdout line `484` projection summaries have identical accepted-state
  pose and sequence hashes. The earliest owner is therefore full-map mesh
  extraction under identical accepted history.
- Code inspection identified unordered chunk traversal followed by first-hit
  quantized vertex deduplication in
  `RealtimeMarchingCubes::GetShowDataFullOctreeMesh()` as the concrete owner.
  The next edit will sort chunks by grid coordinate before deduplication.
- A concise comparison command initially used invalid multi-property
  `Sort-Object Count -Descending,Name` syntax. It was replaced with explicit
  property descriptors; replay artifacts were unaffected.

2026-08-15 full-map deterministic merge repair started

- Implemented stable grid-coordinate ordering of full-map Marching-Cubes
  chunks before quantized vertex deduplication.
- Added repeated exact mesh extraction coverage to
  `TrackingV3LegacyTsdfContract`.
- An initial patch matched the earlier chunk merge helper in the same header;
  `git diff` caught it immediately. That edit was removed and the change was
  placed specifically in `GetShowDataFullOctreeMesh()`.
- Next gate: Release contract build/executable and Release `SlamSample`, then
  two identical source `0..190` focused replays.

2026-08-15 deterministic mesh contract fixture correction

- The first Release contract build passed, but the executable stopped at the
  new non-empty mesh assertion. The existing `24x24` one-frame fixture supports
  integration and raycast checks but does not reach the full-map MC leaf
  weight threshold of `50`.
- Kept the non-empty requirement and changed the fixture to repeat the same
  small-frame integration with frame-consistency filtering explicitly skipped
  before extraction. This exercises the real quantized merge path instead of
  allowing an empty mesh to satisfy the determinism contract vacuously.

2026-08-15 full-map merge focused verification passed

- Release `TrackingV3ContractTest` build/executable passed after correcting
  the non-empty mesh fixture; Release `SlamSample` build passed.
- Focused replays `reloc_map_merge_fix_r1_20260815` and
  `reloc_map_merge_fix_r2_20260815` both exited `0` over source `0..190` in
  `87.324s` and `87.518s`.
- Both archived ReLOC CSVs have `45` rows and `293` columns. Their SHA256
  values are `E912396A88E2D1D771A7AA40BE17630F3B14BC7908AFB35F10C10629C3F1FB1F`
  and `16BA90F2D911F969D76B4B2D19A34BF0278422235C9F479B5D3B6DC05D846215`.
- Cross-run comparison found `54` differing cells on `27` frames, exclusively
  the pre-canonical current-frame raw MC vertex/triangle order fingerprints.
  The remaining `291` fields are identical, including full-map geometry,
  feature/descriptor, transform, refinement, and pose-chain diagnostics.
- Focused determinism is closed. Next: two complete Tracking V3 replays over
  saved Upper source `0..298`.

2026-08-15 complete Tracking V3 relocation verification passed

- Ran `reloc_map_merge_full_r1_20260815` and
  `reloc_map_merge_full_r2_20260815` over saved Upper source `0..298`, with VTK
  off, mesh export on, and `feedSleepMs=0`. Both exited `0`; runtime was
  `138.161s` and `135.572s`.
- Both runs produced `216 accepted / 83 rejected`, last accepted source `298`,
  and `77` accepted sources after `206`. First recovery is source `211`, then
  `20` consecutive accepted sources. Later ReLOC accepts are source `234` and
  `280`.
- Each full ReLOC CSV has `67` rows and `293` columns. The pair has only `56`
  differences, all in the two current-frame pre-canonical raw MC traversal
  fingerprints. Every calculation and publication field is identical.
- World pose, pose diagnostics, reference diagnostics, world-pose text, and
  final PLY hashes are identical across the full pair. Final mesh source is the
  Tracking V3 tracking-reference map with `207` integrated frames; PLY is
  `66823/127289`, PCA `57.661x29.004x22.809mm`.
- Of those `207` integrated sources, `75` are after source `206`, in ranges
  `211-230;234;237-268;270-272;280-298`; the last integrated source is `298`.
  Thus the total matching the original live `207` does not mean the late
  recovery segment was omitted.
- Added orthographic inspection artifacts
  `reloc_map_merge_full_r1_20260815_orthographic.png` and
  `reloc_map_merge_current_vs_prefix_fingerprint.png`. The current mesh has no
  long bridge triangles (`max edge 0.345520mm`) and its detached-fragment
  pattern is close to the pre-fix offline fingerprint output, so no new gross
  wrong-stitch signature is attributed to this repair. Product mesh cleanup is
  a separate output-stage concern.
- Final repair locations are `src/Utils/RealtimeMarchingCubes.h:1231` for the
  stable chunk ordering and `tests/TrackingV3LegacyTsdfContract.cpp:277/692`
  for exact repeated non-empty mesh extraction coverage.
- Verification complete:
  `TrackingV3ContractTest` Release build passed, executable exited `0`,
  `SlamSample` Release build passed, and `git diff --check` has no whitespace
  errors (only existing CRLF/LF warnings).
- Execution corrections recorded: an initial patch matched the earlier helper
  in the same header and was removed; the first exact-mesh test used an empty
  one-frame fixture and was corrected by seeding past weight `50`; bare
  `python` was unavailable, so the bundled Codex Python runtime was used for
  PLY inspection; one multi-file PowerShell comparison expression produced an
  incomplete table and was replaced by direct per-artifact hash plus ReLOC
  field comparison.
- No thresholds, candidate limit, retry bounds, fine ICP, validator, fusion,
  GO, product backend default, commit, push, or downstream UI control changed.

## 2026-11-21 · RTLC/P0 交接（待执行）

- 本次交付为[实施手册](2026-11-21-realtime-loop-closure-runbook.md)和[用例清单模板](loop-closure-case.example.json)。核对了当前源码、已注册测试组、本机数据路径和模拟 CSV 字段；未构建、未运行算法回放或宿主，不计作 P0 通过。
- 下一位从手册 P0 的 Release 配置/构建命令和 `tests/TrackingV3ContractTest.cpp` 开始，记录第一对 `off / batchEnd` 有序回放结果。同时登记真实稀疏重访用例的采集或定位状态。旧病例缺失和新例无标签分别记录，不能互相替代。

## 2026-11-21 · RTLC/P0 基线通过

- **范围与版本：** `slam-refactor/refactor@b0ec307`，算法源码与默认 JSON 未改。同机核对外部参考：`groupcodedmultiline3d/zhou/cicd@3e0304a`、`slam-framework/zhou/normal-fusion-latency-20261121@d1c6e6d`、`dentalscanserviceinterface/zhou/normal-fusion-latency-20261121@9586223`；后两库已有工作区修改，本阶段未使用它们的二进制。表内 legacy 是 **本仓同一 Release 的 legacy 跟踪链**，不代表新版 FCGF 或 legacy GPU 移植对照。
- **构建和合同：** 新配置 `cmake -S . -B dist/build/x64 -G "Visual Studio 17 2022" -A x64 -DSLAM_BUILD_CONTRACT_TESTS=ON`；Release 构建 `TrackingV3ContractTest SlamSample`，再运行 `dist/bin/Release/TrackingV3ContractTest.exe --group graph-optimization`，三步退出码均 0。CMake 3.31.9 / MSVC 19.44 / CUDA 12.8；Core Ultra 9 275HX、RTX 5060 Laptop（驱动 592.01）、32 GB RAM。V3 日志确认此配置的 CUDA TSDF 状态可用且已分配。
- **固定输入：** `dense_p0_1521_upper`，`D:/Data/output2607291521_castModel_01/Upper`，源 0..120，实际步长 1；三件文件各帧齐全，均无可选掩膜。输入清单（363 个文件）SHA256 `40b330630a3d16f09b7db64c36f34a4ec4cb6b0de7db8b25640a4d4e7cfb0e8a`；同病例 `calibParams.yml` 的 4×4 Q，文件 SHA256 `6c1c612d258afa259d307172d4d45fd090fe9e962db4e663b7593a37667983a2`。此用例无牙位标签。

| 运行（统一前缀 `p0_1521_`） | 读入 / 接受 / 有世界位姿 / 跟踪图实际融合 | 位姿图与独立诊断重融 |
| --- | --- | --- |
| `off_r1`、`off_r2` | 各 121 / 121 / 121 / 121，无缺帧 | 未求解；`NoOptimizationResult`，未生成诊断 PLY |
| `batchEnd_r1` | 121 / 121 / 121 / 121，无缺帧 | 121 节点，用 27 条重访边，拒 182 条、降权剔除 167 条；120 个位姿变动，最大平移 4.952 mm；诊断网格 99,934 点 / 188,938 面 |
| `batchEnd_r2` | 121 / 121 / 121 / 121，无缺帧 | 121 节点，用 25 条重访边，拒 185 条、降权剔除 166 条；120 个位姿变动，最大平移 4.329 mm；诊断网格 98,432 点 / 185,711 面 |
| `off_geom` | 121 / 121 / 121 / 121，无缺帧 | V3 最终 TSDF：79,151 点 / 152,833 面，PCA 57.104 × 50.828 × 20.279 mm |
| `legacy_geom` | 121 / 120 / 120 / 120；源 104（内部 frameId 105）配准 ret=7 | legacy 最终 TSDF：79,445 点 / 153,361 面，PCA 58.058 × 50.847 × 20.437 mm |

模式对照用 `v3-smoke` 且关闭常规网格导出；几何轮才启用导出，legacy 用 `finish <log_tag> 120000`。六次退出码均 0，stderr 均空。两个 `batchEnd` 的 overlay、边表与 PLY 头已对账：`version=1`、`baseGeneration=121`、`Ready`，独立重融各 121 帧，跳过与失败均 0，实时输出游标 0 → 0。V3/legacy 的正常 `FinalFusionFront.ply` 在同轴正投影下整体轮廓相近；这是基线检查，不能代表局部精度。

**复跑边界：** 帧覆盖可复跑，RT 和边集不完全相同。同模式原始世界位姿最大平移差：`off` 1.255 mm（源 40），`batchEnd` 1.048 mm（源 44）；两次批末用边交集 24、并集 28。两次已用边的最大源帧间隔均为 15，不能当成标注的长程闭环。现有小图 shadow 周期约 2.1–2.2 ms，后续诊断含独立重融和 PLY I/O 约 9.2–9.3 s，不能当作产品可见延迟。P2/P3/P4 用冻结的帧、位姿和因子做配对，不以这四次独立回放的差值评价 GO 改善。

**本机证据：** `dist/rtlc-p0/` 包含 `case.json`、`inputs.csv`、`binary-sha256.json`、构建/合同日志、六个标签下的精确命令/配置/运行日志/CSV/PLY、`summary.json`（含文件 SHA256、用边源 ID 与位姿对照）、`p0-v3-legacy-orthographic.png`。生成物不入 Git。

**下一步 P1：** 从 `src/TrackingV3/Surface/SurfaceTensor.h` 和 `tests/TrackingV3SurfaceAdapterContract.cpp` 做源缓存覆写后的 packed XYZ/UV/ID 所有权合同，再接原生稀疏回放。groupcoded 三份模拟 CSV 已确认可用；未找到带标定和独立牙位标签的真实稀疏整弓同牙/异牙/无回环输入，历史 `2607301352` 原路径仍不可用。实扫标注和产品几何/延迟预算待补，接口工作可继续。

## 2026-11-21 · 暂停旧数据验证，交付独立 DSSI 实扫包

用户希望先人眼观察和手动扫描。已部署 `zhou/dssi-slam-refactor-live` 独立 DSSI worktree 的 Release，使用本仓 `b0ec307` 的 Tracking V3 SDK，并核验无采集启动和病例目录隔离。用户指定后续用例 `D:/Data/output2611211535/Upper`（2,696 帧），实扫包使用该用例自带标定；目前未自动回放这份数据。操作、文件合同及后续验收边界见[实扫交接](2026-11-21-dssi-live-tracking-v3-handoff.md)。

## 2026-11-21 · DSSI 实测后台优化（进行中）

- 已确认工作区与原运行包有其他回放改动；保留它们，使用独立日志命名空间和工作目录做 1000 帧对照。

- 已复制部署运行依赖到 `dist/dssi-go-replay1000/runtime`，原 EXE、配置、病例未改。检查了 0..999 四件帧文件，源标定根目录和 Upper 副本 SHA256 一致。

- 批末诊断代码已实现。中间两次分段文本插入因源码混合换行或锚点不唯一而停止，随后按字节定位唯一方法签名补齐，`git diff --check` 通过。Slam Release 和 `graph-optimization` / `SlamInterfacePublicApiContract` 通过，已将新 SDK 安装到试验目录，DSSI 的 ServiceInterface 使用同一份头和导入库单独编译。

## 2026-11-21 · DSSI 1000 帧后台优化验证完成

使用用户指定的 `output2611211535/Upper 0..999` 和配套标定，原 EXE 的隔离副本自动开扫、停扫并退出。关闭与批末组分别接受 939、933 帧，送入均为 1000。关闭组明确跳过求解；批末组在 DSSI 停扫线程完成一次 shadow：933 节点，309 条用边，905 个位姿变化，最大平移 7.294 mm，`ExcessivePoseDelta`。诊断用时 14.04 s，其中 12.92 s 为补做候选检索与验边。未发布纠偏牙面。两轮日志、正常牙面和复现步骤见[回放验证](2026-11-21-dssi-go-replay1000.md)；本轮不推进 P1/P4/P5。

## 2026-11-22 · DSSI 更新后复测（进行中）

常用路径的三件 EXE/DLL 与部署清单一致。将测试放到同一验证目录的独立副本，保存常用包本身的关闭组与诊断对照。

复用之前的检查脚本时，首次替换因 Python 把 Windows 的 \b 当作转义而未写入脚本；改用原始字符串后，脚本解析通过，并已启动首轮。共享运行包没有写入。

常用 DLL 关闭组和诊断 DLL 关闭组均完整送入 0–999 并在退出前导出上颌。二者分别接受 941、942 帧。带诊断 DLL 的开启组开始回放。补查截面卡顿时首次用模板拼装 Python 路径触发 \t；改用 pathlib 拼接路径后，确认常用 DLL 组最大牙面回调空窗 33.374 s，位于源帧 803–846 之间（其中 42 帧有结果，仅 1 帧接受）。

### 更新环境复测结果

三轮均送入 1000 帧并自动停扫退出。批末求解保留 319 条重访边，最大平移校正 8.394 mm，超过 5 mm 重融门槛。没有发布纠偏牙面，也没有运行扫描中的增量求解。 三轮送入 0..999，跟踪接受 941 / 942 / 940，供帧 87.88 / 83.09 / 77.71 s；批末诊断 14.82 s，其中 13.67 s 为补做候选检索与验边。见[复测记录](2026-11-22-dssi-go-retest1000.md)。

## 2026-11-23 · G0 冻结 1535 上颌 550–680（通过）

- 目标：一次稠密前端，封存同一接受帧序、融合观测与实际求解因子，以 614↔658 / 自动两组旧解和独立进程 A/A 验收。
- 范围：`SlamSample` 诊断入口、Tracking V3 旧求解图导出/重放、图合同和本记录；保留现有工作树改动。GTSAM、G1、DSSI、产品 P0/P1 不在本轮。
- 退出条件：Release 构建及合同通过，冻结及独立只读检查退出 0；记录图计数、门槛、A/A、路径及 SHA256。

**执行。** `refactor@8b5eaa7` 加本轮工作树改动。冻结包在 `D:/code/slam-refactor/dist/go-compare-1535/frozen/`，证据在同级 `evidence/`。完整环境、参数、工作目录、日志与退出码见 `evidence/commands.jsonl`。

```powershell
$repo = 'D:/code/slam-refactor'
$out = "$repo/dist/go-compare-1535"
$exe = "$repo/dist/bin/Release/SlamSample.exe"
$data = 'D:/Data/output2611211535/Upper'
cmake --build "$repo/dist/build/x64" --config Release --target SlamSample TrackingV3ContractTest
& "$repo/dist/bin/Release/TrackingV3ContractTest.exe" --group graph-optimization
Push-Location $out
$env:SLAM_SAMPLE_CALIB_PARAMS = "$data/calibParams.yml"
$env:SLAM_SAMPLE_ENABLE_VTK = '0'
$env:SLAM_SAMPLE_EXPORT_MESH = '0'
& $exe $data 550 680 "$out/evidence/algPara.json" v3-go-freeze go_1535 120000 614 658
Pop-Location
Push-Location "$out/evidence"
Remove-Item Env:SLAM_SAMPLE_CALIB_PARAMS,Env:SLAM_SAMPLE_ENABLE_VTK,Env:SLAM_SAMPLE_EXPORT_MESH
& $exe --go-check-frozen "$out/frozen/manifest.json"
Pop-Location
```

- 最终 Release 构建、图合同、冻结、只读复现退出码均为 **0**。首次构建退出 1，修复 `MeshData` 命名空间后通过，当时尚未启动跟踪。病例只跑一次前端。冻结约 30.3 s，独立检查含重融约 9.1 s，均为离线命令总耗时。
- 源帧 550–680（步长 1）全部送入和接受，**131/131**。614↔658 对应内部 65↔109，实际测量方向 109→65，沿用本次自动验边事实 `revisit:456`。接受序列指纹 `18304813769272974741`，与旧目录另一轮回放不同。冻结包记录源帧映射、原 RT、首锚、实际标定、TSDF 参数和 644,310,400 字节融合观测。
- 图共 546 条边记录：顺序 130；回环候选 416，含 96 入图、122 因鲁棒权重低剔除、198 验边拒绝。348 条记录有 `Zij`，覆盖全部入图边；232 条有非零验边信息矩阵，未作为旧求解器权重。逻辑事件序号不代表在线到达时刻。

| 边策略 | 节点 / 顺序 / 回环 | 最大平移、旋转校正 | 5 mm / 5° 门槛 | 后网格点 / 面 |
| --- | --- | --- | --- | --- |
| 仅人工核实 614↔658 | 131 / 130 / 1 | 1.428034 mm、0.914694° | Ready | 11,027 / 20,294 |
| 全部自动入图回环 | 131 / 130 / 96 | 4.910592 mm、3.724234° | Ready | 15,871 / 29,194 |

**独立进程验收。** 在 `evidence/` 仅从清单读取，逐字段复现 InternalPoseGraph 两组的原位姿、求解位姿、节点/边计数和门槛。包内文件的检查前后 SHA256 均相同。A/A 用原 RT 从空 TSDF 独立重融：全段 131 帧（11,096 点 / 20,294 面）与起扫锚区 20 帧（6,332 点 / 11,888 面）的顶点、法向、RGB8 和三角面均逐项相同，最大顶点差 0 mm。离线重融使用冻结 TSDF 参数并限制为单 TBB worker。独立审计 `python dist/go-verify/audit-package.py` 退出 0；另在物理副本仅给 `graph.json` 附加一个 LF 后运行只读检查，退出 7，报 `SHA256 mismatch: graph.json`。

关键产物如下，完整列表见 `evidence/run-sha256.json`。

| 产物（相对冻结工作目录；二进制相对仓库） | SHA256 |
| --- | --- |
| `frozen/manifest.json` | `f60cc6a99989dc98dbd350994d7bf930a8427e5aa28b6a15b8d02ae78d2be5ed` |
| `frozen/graph.json` | `34c757efa86bc40b31c8b18c917f7e3382e6f888be3b4ada25f5f93b8739b815` |
| `frozen/internal/anchor.ply` | `81ba3d80625ffaf45666c5ade17860e7788cf1d8d51e2fbc4ad0e9d732808333` |
| `frozen/internal/automatic.after.ply` | `9b5e57410e06746f6fd78373b1dcb09f008cf981cc6611f86b3b2e47d6707040` |
| `frozen/internal/automatic.poses.json` | `d384ac3beac0bd6186ed368b7e87ac070873538f62f7ca4b891794a7264e36ac` |
| `frozen/internal/before.ply` | `890724f1cdd8c58c78637bc5c852f84320f6d4ac7f1d61832b741eb31c84c769` |
| `frozen/internal/reviewed.after.ply` | `dccd19d85afb63a7c5831d1a7e421c1ec880d98a394cea22f04ce45e26a14980` |
| `frozen/internal/reviewed.poses.json` | `23d932dc305a23d8ed1296a7a947ac275d902a78f6093bd5f3fc2d59e9dec6fd` |
| `frozen/observations.bin` | `efa1cdb8bb4d643f66de0f02774fe31d14f32cedec206da6b5b2c8a17e7d7951` |
| `frozen/provenance/algPara.json` | `9807c7f8b860d0ea033a6dab3bd45983a5481e8b87a5285ff61c6881d08dd154` |
| `frozen/provenance/calibParams.yml` | `186d60dbef314073c320be0deb609988972527d0014b25b0e37720a3d22b9f55` |
| `evidence/source-inputs.csv` | `3db3dc59cc7d24b50b1bef65881f6b78f4a0ce34b63f1efefc513ffeec96954a` |
| `evidence/commands.jsonl` | `c4a6a443312e9ad6b8d3b6db9bef427b94b207ac73d56c7f80fcc6de627b83ef` |
| `evidence/check-frozen-20261123-103412-927.json` | `dd74f5c4d322e12015fee321fc264b7a24b04314c6d33cc713b2b47151e53871` |
| `evidence/package-audit.json` | `d7345d1e2cf5752f3d412d7211781c619187d6e21de615232ac4e9a33bd43a44` |
| `evidence/run-sha256.json` | `8b3c02dfae391f35824385ff4cfd6fc57a2704a44078773171e492c4277467bf` |
| `dist/bin/Release/Slam.dll` | `65a8601de9906848d733b247bf3b4781b7e4120e3363f0e09458c0770e168945` |
| `dist/bin/Release/SlamSample.exe` | `7aaec8cd9cf02f1f8e4644b2020ab285f73ec415fae9f9db64079f2122be4555` |
| `dist/bin/Release/TrackingV3ContractTest.exe` | `f23a213e13f2f39812476cbb01849c8b0a1064b8e69092fb9b9d2fd27d3bfbfe` |

**游标。** G0 已通过，具备领取 G1 的冻结输入。G1 未启动，未安装 GTSAM、未部署 DSSI。产品仍为 P0 通过 / P1 待执行。A/A 和位姿门槛不用于判定台扫几何收益。

## 2026-11-23 · 同图比较与牙面改善验证（局部改善已复现）

- 目标：用已有测试病例证明 GO 优化后牙面有可复现的实际改善；G0 包保持只读，优先在冻结图比较旧解、GTSAM LM 与 iSAM2，再做单项因子实验。首先量同锚、同台扫、同采样的 G0 实体网格基线。
- 验证范围：`SlamSample --go-refusion`、独立求解诊断/合同、固定牙面测量，以及有双层可验证的阳性与负例查找。仅在离线样本与 tests 验证，产品阶段和 DSSI 不动。
- 退出标准：报告所用测试数据、原 RT 对照、待验证牙面的层间距及留出距离、保护区和覆盖变化；只过 5 mm / 5° 或图残差变小不算改善。550–680 依原方案作为防退化段。

- **G1/G2 数值合同通过。** 独立 Release 诊断程序使用固定的 GTSAM 4.2.0 提交 `4f66a491ffc83cf092d0d818b11dc35135521612`，与产品 DLL 隔离；OFF 缺包可配置，ON 缺包明确退出 1。`TrackingV3GtsamReplay.exe --self-test`、`--case <frozen/manifest.json> --out <gtsam-solves-final>` 均退出 0，重复求解的位姿和残差相同。六个批次/撤边检查最大 LM–iSAM2 差为 0.00001281 mm、0.00000112 rad、相对代价差 3.15e-13。诊断用的是 G0 逻辑事件，不代表实时延迟。命令、配置和哈希见 `dist/go-compare-1535/evidence/gtsam-g1-g2.json`（SHA256 `8901c97eb8e5bb4c3751ea53c127019d0678ff88821c1e4adce4ca8bbf1aa6b7`）。初次链接和运行分别暴露 VS 全局 vcpkg 的 Boost 版本串用、以及全局 AVX2 与 GTSAM Eigen ABI 不匹配；修正独立构建后重跑通过，未调整系统配置。
- 四个原始 GTSAM 解均在 `SlamSample --go-refusion` 拒绝（整条命令退出 0，分支 `ExcessivePoseDelta`、无后网格）。人工单边的 LM/iSAM2 最大约 2.125 mm / 15.27°；全自动约 5.700 mm / 47.17°。未用较小的图目标函数证明牙面改善。
- **G3 重融合同通过。** `SlamSample --go-refusion <frozen/manifest.json> <g3-baseline-solves/index.json> <g3-baseline-meshes-v2>`（退出 0）从只读冻结包重新生成两份 InternalPoseGraph 的后网格，SHA256 与 G0 同一对应文件完全相同。移动首锚、超 5 mm 和无回环三个夹具均被拒，无后网格。早期命令写完第一份 PLY 后 CDB 捕获 `0xC0000005`；诊断入口未初始化 logger，改为共用 PLY 写入、关闭日志路径后通过。最终 Release `SlamSample` / `TrackingV3ContractTest --group graph-optimization` 通过。未重跑前端。
- **台扫基线与同图替换。** 固定公共锚、样本、保护区和截面，A/A 得分逐字段一致（`fixed-geometry/settings.json`，SHA256 `32af2a7be982fb7c168c62b2f5c18cc470d8dcd0212a5fac11479af726610401`）。原 RT 留出网格→台扫 P95 0.2368 mm；旧单边 0.2942、全自动 1.7579。把同一 `Zij` 的信息矩阵变换至测量残差坐标、按牙面中心和支撑半径度量，也未改善该 P95（单边 0.3407，自动超位姿门槛）。96 条原自动边中 6 条通过两方向独立几何复验；稠密重测 22 条通过。按预先固定的筛选只保留一条长边重测，P95 由同掩码旧测量的 0.3060 降到 0.2785 mm，仍差于原 RT；分组重测结果为 0.3622 mm。无一通过全段诊断改善门槛。评分在 `fixed-geometry/{baseline,directional,remeasured}-score.json`，重测验边记录在 `fixed-geometry/independent-loop-audit-v1.json`。
- **只保留原旋转的测边实验。** 冻结全部顺序边，按事先固定的双向留出判据重新测量回环平移，只用最强长边或五个去重簇。长边重测 P95 为 0.2573 mm，对照原边 0.3060，仍劣于 0.2368 mm 的原 RT；五簇为 0.2823 mm，固定核心反向 P95 略降但覆盖下降 0.85 百分点。`fixed-geometry/translation-factor-score.json` 留存全部结果。
- **局部帧对齐改善没有转成牙面改善。** `tools/refit_go_local_revisit.py` 用同病例其他视角的纹理与 XYZ 训练，台扫从未参与拟合；只移动源 560/564/565/567 四个相机的平移。231 个留出匹配的 P95 从 1.126 降到 0.427 mm，法向 P95 从 0.541 降到 0.263 mm，最大平移 1.141 mm、旋转不变；重融门槛通过。但独立锁定 1,269 个台扫点的目标区，回放→台扫 P95 由 0.17182 升到 0.18285 mm，反向 0.13646 升到 0.13970 mm，保护区 P95 持平，固定截面无减层。没有用帧配准精度代替网格收益。证据在 `local-refit-meshes/`、`case-audit/reposcript-translation/`、`fixed-local-geometry/local-refit-score.json`。
- **延长病例，保持旧包不动。** 归档 0–999 网格有候选分层区（方位对应源约 483–495 和 936–972），另一个 540→726/756 的候选在历史 RT 中主要是一帧弱偏差。新目录 `dist/go-compare-1535-extended` 启动一次 470–980 连续跟踪，病例标定同原用例。`SlamSample.exe D:/Data/output2611211535/Upper 470 980 <go-compare-1535/evidence/algPara.json> v3-go-freeze go_1535_extended 120000` 退出 0，511 送入、460 接受；自动图 460 节点、455 顺序边、175 回环，校正 5.877 mm 超门槛、无后网格。冻结清单 SHA256 `a1451a512a6f454723e6cbcb327ec277cb5799e5d4b4967cdb61113cdcafb46b`。这里未登记人工边，独立分析须定位实际重叠、使用新冻结包原 RT 做配对并检查真实层间距。另一个 260715 归档病例只做了原始观测复核，最强留出 P95 差约 0.012 mm，无新 V3 前端或网格收益证据。

- **扩展包独立检查。** 在 `dist/go-compare-1535-extended` 运行 `../bin/Release/SlamSample.exe --go-check-frozen frozen/manifest.json`，退出 0；自动策略复现 460 节点、455 顺序边、175 回环及 `ExcessivePoseDelta`。原 RT 全段和公共锚区均通过 A/A，原网格 41,599 点 / 77,469 面。检查日志 `frozen-check.log` SHA256 `a8e18d3da91140a0528aef6d3fa4ce40acbd16b12fe2d003b7d3b4a4cf49ab34`。下列实验只读此包，未重跑前端；两份配对重融的输入均是相同 460 帧、同 TSDF、同原 RT 对照、同公共起扫锚。
- **扩展段两个单帧分支未改善牙面。** 源 540 的独立留出 XYZ P95 由 0.690 降到 0.243 mm，法向 P95 由 0.483 降到 0.185 mm。源 892 的无约束解超门槛；仅用训练视角重算的有界解为 4.950 mm / 2.833°，局部邻帧留出法向 P95 由 0.765 降到 0.267 mm，独立重访留出由 0.844 降到 0.378 mm。两支 `--go-refusion` 均退出 0、各改一帧。台扫不参与位姿拟合；依据各自独立重访留出 XYZ，在读取候选网格前冻结台扫样本、截面与门槛。

| 分支（固定台扫样本） | 目标网格→台扫 P95/mm | 固定目标台扫→网格 P95/mm | 目标 0.50 mm 内覆盖 | 结论 |
| --- | --- | --- | --- | --- |
| 540（424） | 0.11884 → 0.11998 | 0.11539 → 0.11555 | 100% → 100% | 未达牙面改善 |
| 892（356） | 0.05297 → 0.05519 | 0.05407 → 0.05418 | 100% → 100% | 两条多交点射线消失，但无距离改善，未达门槛 |

- **复现入口（仓库根目录）。** 540 用 `python tools/refit_go_local_revisit.py --manifest dist/go-compare-1535-extended/frozen/manifest.json --source 534 543 --fit-targets 720 726 750 753 --holdout-targets 714 723 729 741 747 756 762 765 --output <fresh>`；892 的有界拟合为 `python dist/go-compare-1535-extended/892-constrained-rigid-check.py`。两支用 `dist/bin/Release/SlamSample.exe --go-refusion <manifest> <local-refit-534-543 或 local-refit-892-rigid/index.json> <fresh>`。训练/留出、解表及 SHA256 汇总：`dist/go-compare-1535-extended/revisit-diagnostic-filehashes.json`；评分与截面在同目录 `geometry-reference/target-540/`、`geometry-reference/target-892/`。后网格 SHA256 分别为 `93587b731afbd92314968aa8e21bcc82b302e91b5ee797e2fe0477c6e4d3e323`、`50a390e69b679d3a23587f8618be0a340690438e373ef320f6690dc9561f4456`。
- **508–523 固定区间平移未放行。** `$env:OPENCV_IO_ENABLE_OPENEXR = '1'; python dist/go-compare-1535-extended/short-return-508-523.py` 退出 0。移动训练帧与留出帧分开，参考视角也分开。平移量约 0.131 mm，训练中位数 0.253 → 0.177 mm，但训练尾部无收益且无连续帧通过独立留出门槛；无后网格。报告 `short-return-508-523/support.json` SHA256 `d1efa09fd55130859ea5f313f05c1ccc858a5d5005e49b54def6f389d8d08974`。848 的有界刚体在训练上改善，同侧与重访独立留出法向误差均上升，亦未重融。
- **tile8 排除伪分层。** `python dist/go-compare-1535-extended/gtsam-tile8-attribution/attribute.py` 退出 0，逐帧三角化所有 460 帧的冻结 XYZ，不修改位姿。原先按绝对夹角计出的 7/224 多交点，均由朝向相反的面组成，同向计数为 0/224；33 个相同的后段视角分别支撑相邻两个探针的正常面与反向面。这个区域不作为错层纠偏正例。证据 `gtsam-tile8-attribution/attribution-signed.json` SHA256 `e96b2084d14010e0d0f7b7f9adcb8bb9f23d02b1873f30e6d2f9e36f8130dd58`。

- **扩展包的自动边独立复验。** `python tools/audit_go_frozen_loop_factors.py --manifest dist/go-compare-1535-extended/frozen/manifest.json --out dist/go-compare-1535-extended/dense-loop-audit.json` 退出 0。对 175 条自动入图边做互不共享采样像素的训练/留出；旧测量 0 条通过双向留出，稠密重测 14 条通过。仅 2 条内部帧间隔达到 20，较弱方向 P95 增益小于 0.009 mm，未把这组几何外推为牙面改善。报告 SHA256 `0485b51cc2eba41e7d6f12e68a814983539489b3c7d5e00c7cd57948f507de84`。
- **新增独立的同向分层诊断。** `tools/evaluate_go_frozen_geometry.py score --signed-crossings` 在原有固定距离与射线指标外另报同向交点；先排除台扫本身多层/掠射探针，再统计 0.30 mm 及以上的同向交点间距。原 540/892 协议不回改。以 tile8 固定掩膜运行两份相同原网格，评分逐字段相等，252 个台扫单面探针中 0 个同向分层；`geometry-reference/tile8/signed-aa-score.json` SHA256 `24297f589f8eb80c7e179c33905452b18b6a81ff69e737f4571d88f16470fe17`。
- **在同一病例定位第三次重访再冻结。** 不使用 999 以后不存在的归档 RT。对原始纹理和 XYZ 作互相匹配与刚体几何核验：晚段源 2001–2012 重访早段源 525/531 一带，2004–2008 中多帧也独立匹配中段 726/741/750/756。粗筛第 531→2008 对有 65 个几何内点，原坐标独立刚体残差 P95 0.130 mm；该结果只证明候选同区重访，未包含 Tracking V3 漂移估计。另起 `dist/go-compare-1535-third-visit`，按 `freeze-command.json` 连续送入 470–2032，一次前端；原 G0、扩展包继续只读。训练先锁晚段奇数源 2003/2005/2007/2009 对早段 525/531/543/549；留出用晚段偶数源对未参加拟合的中段视角。

- **第 876 帧得到可复现的局部改善，仍低于验收量。** `python dist/go-compare-1535-extended/gtsam-dense-submap/fit-876.py` 仅在冻结稠密 XYZ 上拟合，独立视角和源图空间条带分开，七份相互分开的留出视角法向误差 P95 均下降 0.0257–0.0612 mm。仅移动源 876 平移 0.06548 mm、旋转 0°；`SlamSample.exe --go-refusion <extended/frozen/manifest.json> <gtsam-dense-submap/solve-876/index.json> <fresh>` 两次退出 0 并通过位姿门槛，两次原网格、锚网格和结果网格的 SHA256 都相同。后网格 SHA256 `6d79c4d97b26786a62dd9641177103c506eb9491e8d6838a03e5a88457a2ac5f`；首轮和独立复跑命令在 `gtsam-dense-submap/refusion-876{-repeat}-evidence.json`。冻结的 457 个目标台扫点、保护掩膜和固定截面未改；前向 P95 0.22716 → 0.20853 mm（改善 0.01863），反向 0.22475 → 0.20852 mm（改善 0.01623），0.50 mm 内覆盖 100% → 100%，保护区反向分数不变。同向分层 0 → 0，三剖面无新增错层；八个额外网格采样种子的前向改善均为 0.01574–0.01638 mm。未达到预登记的 0.030 mm 目标改善门槛。评分 `geometry-reference/target-876/refit-score.json` SHA256 `2756411cff64e776f18b36f0165933d97d40dfe4654771fc5327a28b4caf4eb1`。875/877、695/696、960 未获一致留出支持，不生成后网格。
- **长回放冻结失败的原因及修复。** 第一次 470–2032 连续尝试退出 7，未生成冻结包，日志为 `dist/go-compare-1535-third-visit/freeze.log`。源码说明离线 harness 也用了默认 1024 个调度快照上限，超过后标记 `NeedsResync`，批末不产出图；日志同时显示第三次重访后段的多帧 ReLOC 被拒，这与快照容量是两件事。现只对 `v3-go-freeze` 按请求的连续帧数设置上限，失败时打印快照数、代次和溢出；普通回放和产品保留原上限。Release 构建及 `TrackingV3ContractTest --group graph-optimization` 退出 0，日志在同目录 `release-capacity-*.log`。最终独立长试验从实际起扫源 0 连续到 2032，保存在新目录 `dist/go-compare-1535-third-visit-full`；不借用失败尝试的接受帧或图。

- **真起扫长冻结及独立检查通过。** 在 `dist/go-compare-1535-third-visit-full` 执行 `SlamSample.exe D:/Data/output2611211535/Upper 0 2032 <G0 algPara.json> v3-go-freeze go_1535_third_visit_full 120000`，使用病例配套 Q，退出 0。2033 帧送入 / 1802 接受（0–999 接受 939），融合观测 8,862,956,800 字节，接受指纹 `11071376323393935629`。另一个进程在 `independent-check` 执行 `SlamSample.exe --go-check-frozen <manifest.json>`，退出 0；复现旧自动图 1802 节点 / 1766 顺序边 / 573 回环、位姿与 6.48992 mm 校正拒绝。全段原 RT A/A 198,324 点 / 375,515 面，锚区 6,807 点 / 12,466 面，顶点、法向、RGB8、三角面逐项一致。冻结清单 SHA256 `34828f8828c3b959d3432eac8c4d4345755fcc1b3dbf9e105dfd0b197c7ad88d`；图 `f8c29796a28f2740f050ac57c3148f9fd4dc37224b34f6d5a088fdba76b9749e`；融合观测 `edc4522e1f1558f3c0f78ecbc9dd0b4026c5f6171654bdef5345cf5303325844`；独立检查日志 `0194f3d6b85c95c46900d0f602f8d26e987859dd3ab4a37eff8e511fe7089bad`。检查前后清单哈希相同。
- **预登记的第三次重访不需纠偏。** 源 1998–2013 全接受。预先分开的训练和留出视角验证 2004–2008：训练 604 对，原 RT 的 3D 中位误差 0.124 mm，法向 P95 0.119 mm；留出 191 对，3D P95 0.235 → 0.260 mm，法向 P95 0.121 → 0.135 mm。没有同向的显著漂移，不输出候选位姿。与第一次 470 起扫尝试的拒帧不能互相替代。
- **真起扫几何基线。** 仅以新的前 20 个接受帧做共同锚精配准，锚区独立样本 P95 0.10676 mm；同一参考与样本的评分 A/A 逐项相同。留出牙面整体回放→台扫 P95 2.54456 mm，固定留出台扫→回放 P95 1.69135 mm。探针排除对向面后，在 141,840 个台扫单面探针中有 139 个同向分层；两处最高聚集区的中位间距约 0.58 / 0.83 mm。正在对这些区域做冻结原始观测跨时段归因，禁止用台扫直接拟合相机位姿。全局评分设置 SHA256 `22aa0be5337120f771f35b41aeca14a113bedd471a580b8061398dfaf77c4de2`，位于上述长冻结目录 `geometry-reference/global/`。

- **实际双层的首个三帧修正未通过。** 长冻结中同向分层区域 17631：源 330–367 在较远层，1753–1757 的三个有效视角在距离台扫较近层。以两段较早稠密原始观测拟合共同平移 `[-0.515056, 0.257325, 0.207276] mm`、旋转 0°；1757 完全不参与拟合，三帧对八个未参与拟合的原始参考视角的法向 P95 均下降 0.368–0.612 mm。无台扫位姿拟合。候选测量设置在开网格前锁定（SHA256 `4b6b52f249ae1b0e42c547857542a2005df638e74f8f63839b19fd4a69e2c92a`）。同一 1802 帧重新融合，`SlamSample.exe --go-refusion <full manifest> <gtsam-raw-duplicates/solve-17631/index.json> <gtsam-raw-duplicates/refusion-17631-gtsam>` 退出 0，位姿门槛 `Ready`。同向分层从 30/329 降到 15/329；但目标正向 P95 0.74624 → 0.81713 mm、反向 0.51562 → 0.56529 mm，0.50 mm 内覆盖减少 6.08 个百分点。减少的是靠近台扫的表面，该分支不接受。保护区通过。评分和截面在 `geometry-reference/target-17631/`，评分 SHA256 `8c3d772745eedc4e5d9dc5aa0314442f0b0804e3e277936270bbb06fd649abfc`；后网格 SHA256 `9c211e46cd0bf89937ad105f45ea992524bfd669245eb920a84371f41f08cecc`。两条并行命令同时计划写同一目录时已停止，保留未完成目录，无有效结果；上面是之后在独立目录的一条完整命令。

- **33780 同向分支也未找到有足够位姿支持的纠偏。** 对两个候选时段、11 个源帧做双目标段/空间留出检验，正常轴共同相机平移仅 0.0135 mm，留出最佳法向 P95 改善 0.013 mm，未达预设 0.10 mm 原始观测门槛；不能为了消掉 8 条局部射线而移动整帧。无位姿候选、无后网格。报告 `gtsam-raw-duplicates/fit-33780.json` SHA256 `487836d1698230f9a614df7deeb331ec85f09cfe562aaca8b9d3606fe57ec014`，原始分析命令退出 0。

- **80389：同一份长冻结病例的局部牙面通过配对几何门槛。** 目标位于原 V3 世界坐标约 `[15.1878, -2.1408, 117.9246] mm`。原始稠密观测表明源 1388–1416 的一组视角相对于两个较晚参考时段有同方向的偏差；仅拟合共用法向平移 `[-0.150535, -0.021500, +0.055015] mm`，共 22 帧、最大 0.161708 mm / 0°，其余 1780 帧与首锚不动。拟合与验证分开使用源视角、固定参考视角及源图条带；两个训练参考时段独立估计 −0.17035 / −0.15307 mm；66 组留出视角对法向 P95 全部下降 0.112–0.158 mm，但观测组之间有重叠，不是 66 次独立实扫。台扫不参与位姿拟合。用 242 个留出原始观测点冻结 469 个目标台扫面积样本和 145,373 个保护补集样本，之后才生成和读取后网格。
- **固定目标测量。** 正向网格→台扫 P95 **0.45879 → 0.31930 mm**，反向台扫→网格 P95 **0.42466 → 0.32688 mm**；0.50 mm 内覆盖 **99.79% → 100%**，同向分层 0 → 0。保护区反向 P95 1.67557 → 1.67515 mm，覆盖 51.821% → 51.880%；全弓留出正向 P95 2.54456 → 2.54243 mm，未证明全弓改善。三个固定截面已核对，无新明显分层、穿插或缺面。固定区域的八个独立高密度面采样种子正向 P95 均改善 0.1011–0.1035 mm；固定反向的 469 个点中，384 个改善超过 0.01 mm，78 个退化超过 0.01 mm，退化集中于区边界，完整目标照常计分。
- **80389 命令及证据。** 在仓库根目录运行下列命令，构件放于 `dist/go-compare-1535-third-visit-full`，原冻结包只读。拟合、解表导出、首次重融与台扫评分均退出 0。首次重融实际融合 1802 帧，输出 198,307 点 / 375,516 面。锚区与原 RT 网格等同冻结包。精确命令、时间、进程退出码、输入及产物哈希另见 `raw-local-80389/refusion-evidence.json`（SHA256 `1833b6a068650f9f9d227f41e97e371468ddc3291cd8aa79514f0ff157f0793d`）。

```powershell
$full = 'dist/go-compare-1535-third-visit-full'
$run = "$full/raw-local-80389"
$roi = "$full/geometry-reference/target-80389"
$manifest = "$full/frozen/manifest.json"
$repro = "$run/reproduction"
New-Item -ItemType Directory -Path $repro -ErrorAction Stop
python "$run/fit-group-80389.py" --protocol "$run/protocol.json" --manifest $manifest --out "$repro/fit.json"
python "$full/gtsam-raw-duplicates/make-refusion-input.py" --fit "$repro/fit.json" --manifest $manifest --out "$repro/solve"
python tools/evaluate_go_frozen_geometry.py freeze-target --settings "$full/geometry-reference/global/settings.json" --evidence "$repro/fit.json" --field heldoutTargetWorldXYZ --output "$repro/target"
& dist/bin/Release/SlamSample.exe --go-refusion $manifest "$repro/solve/index.json" "$repro/refusion"
python tools/evaluate_go_frozen_geometry.py score --settings "$repro/target/settings.json" --mesh "dense-common-normal-80389=$repro/refusion/dense-common-normal-80389/TrackingV3GoPairAfter.ply" --signed-crossings --output "$repro/score.json" --section-dir "$repro/sections"
```

| 80389 产物 | SHA256 |
| --- | --- |
| `raw-local-80389/protocol.json` | `0a3af2c601361f34cb514ec7eb32c5be3d4f9dd3ed8209b80577f868f73e35ec` |
| `raw-local-80389/fit.json` | `6e775a4d052bf45433e1c0e848eef1f57864e11773b3925b36cb868186835608` |
| `raw-local-80389/solve/index.json` | `d4d9eee7ea5c64f93df5769f44801a4d81e5472ad54ba0f07457ae14ed3cd5d4` |
| `geometry-reference/target-80389/settings.json` | `e2e2111214aa882ab747137a056bf6a9b58f1471cc70eb4cfe6fddbc621841eb` |
| `geometry-reference/target-80389/refit-score.json` | `c1892516399156eb23621c63e2bfbe30c3e11ba34cc96f1fc37146aac530b0e3` |
| `geometry-reference/target-80389/numeric-gate.json` | `d77e0bd5008b400a187cafc97d896e5444fb46ead61f8f2ce79384341a7e54a1` |
| `geometry-reference/target-80389/sampling-sensitivity.json` | `a10a5f0145ad66d374648c3f8eebaeea3943cbe1212b7875b50c0fc42ee2713e` |
| `raw-local-80389/refusion/dense-common-normal-80389/TrackingV3GoPairAfter.ply` | `d1e3b20f1372088673bfbb9cb2af67704bc39ce4cf99c8c59dde9f349d06e468` |

- **独立复融及反向证据。** `SlamSample.exe --go-refusion` 再读同一冻结包和解表、输出到 `raw-local-80389/refusion-repeat`，退出 0。原网格、公共锚网格、纠偏网格以及 `TrackingV3GoPair.json` 四项 SHA256 分别完全相同；`refusion-repeat-evidence.json` SHA256 `ca391368ef02a03825730cd9699ca588ecbbbdf8be30ad5cd8183597aacd850d`。另一个固定稀疏纹理检查发现，未参与稠密拟合或既定留出的源 1422–1427 参考视角上，24 个独立对应点的法向 P95 由 0.091 升至 0.173 mm；排除训练条带及保护间隔后，9 点仍由 0.075 升至 0.168 mm。原登记的稠密留出视角上，另 8 个纹理对应点全部改善（P95 0.209 → 0.048 mm）。见 `patch-80389-fixed-translation-texture-holdout.json`（SHA256 `d530f61fb2dadc84890d1127abe3a5ce76e788af36705470a0e85d4343cd3a88`）。结论限本病例固定区域的重融牙面；不推断为解决整弓、分层或所有回访，不接入产品 G4，P0/P1 游标不动。

## 2026-11-23 · RTLC/P1 稀疏入口合同通过，真实跟踪待证

- **范围。** `refactor@e5e54ec` 加工作树改动，保留既有 G0–G3、宿主 shadow 及其他修改。只实现 P1，未改默认 JSON、公开 `SlamInterface` API 或 ReLOC 内部，未引入新依赖、发布纠偏行为或部署 DSSI。
- **输入与跟踪。** `buildSparseSurfaceFrame` 将 SDK 形态的观察复制到 V3 自有 packed XYZ、亚像素 UV、可选 RGB、每点 event 和原输入行索引；帧保留源 ID、burst ID 和标定引用。只保留有限、正深度点；同 event 的完全相同 UV 保留第一笔有效点，跨 event 同 UV 保留。无 Normals 张量、无有序栅格；没有将原畸变 UV 当针孔坐标。旧 `InputFrameMat` 共用拥有型帧构造，维持已有图像域处理。新回放通过 `SourceDrivenTrackingRuntime` 生成原始世界位姿，GO 显式关闭。packed 帧使用点图对应，缺失法向不参与点到面；可用时同步调用既有 CUDA 位置积分。旧有序 CPU 八叉树只接收有序帧。未生成稀疏牙面网格，CUDA 体素更新不计为牙面显示或重融通过。
- **构建与合同。** `cmake --build dist/build/x64 --config Release --target SlamSample SlamInterfacePublicApiContract TrackingV3ContractTest --parallel 7` 退出 0；`TrackingV3ContractTest --group frame-storage/backend/graph-optimization/lifecycle/commit-projection/all`（每个组单独运行）及 `SlamInterfacePublicApiContract.exe` 均退出 0。首两次 Sample 构建因日志初始化函数只在 main 翻译单元可见而失败，复用 main 的初始化后通过。误试的 `--group runner` 退出 2，runner 由 `lifecycle` 执行。合同验证空输入、非有限点、重复 UV、多 event、无输入法向、真实 `AcceptedFrameStore` 读回、覆写及销毁 SDK 源缓存后哈希仍一致；独立 MSVC ASan 检查退出 0，无诊断（`dist/tracking-v3-go-p1/ownership-asan/ownership-asan.log` SHA256 `724e9d4a14c50140c6732c4fcfdd9fbf982a01780943b8491b875f7a7e210031`）。CUDA 小夹具 1 帧、2 点、上传法向 0、10 次体素更新；点图合同核对显示侧几何、RGB 和最近邻的缺失法向标记，未做 DSSI 显示验收。

| 独立静态夹具 | 源 ID / burst | 输入及保留点数 | 提交 / 接受 / 世界位姿 | 点图 / CUDA TSDF / 有序 CPU TSDF 积分帧 |
| --- | --- | ---: | --- | --- |
| `crowns_noise` | 101 / 1 | 34,501 / 34,501 | 1 / 1 / 1 | 1 / 1 / 0 |
| `plane` | 202 / 1 | 36,523 / 36,523 | 1 / 1 / 1 | 1 / 1 / 0 |
| `step` | 303 / 1 | 32,520 / 32,520 | 1 / 1 / 1 | 1 / 1 / 0 |

- **夹具判读。** 三份分别起扫，event 为 2、3、4、5，世界位姿均为各自起扫的单位变换，无注入 RT。已提交记录按源 ID 读回，XYZ/UV/event/原索引指纹逐帧一致，burst 和标定引用一致，各重复两轮均退出 0、同病例报告 SHA256 相同。使用生成这些夹具的 groupcoded 标定 `D:/code/groupcodedmultiline3d/config/calibParams.yml`（SHA256 `f1e6c1f3e8418f5324ea58c408d3d5ddc4f97258ef4f49815db390aae401197a`），原左畸变图 P95 为 `2.185e-5` 至 `2.196e-5 px`，右图含基线尺度检查 P95 为 `2.955e-5` 至 `3.015e-5 px`。把复制标定的右相机 Tx 调大 1 mm，左图误差不变、右图 P95 增到 `30.862 px`；工具报告差异，不把诊断退出 0 当标定放行。缺标定退出 2 且不写报告。
- **有序输入回归。** 使用 P0 的 `D:/Data/output2607291521_castModel_01/Upper` 源 0..120、原标定和 `off` 策略。`dist/rtlc-p0/replay.ps1 -Mode off -Run p1geom -Geometry` 与 `-Mode legacy -Run p1geom -Geometry` 均退出 0。SlamSample V3 送入/接受/有世界位姿/跟踪图融合均 121，79,153 点 / 152,874 面，PCA `57.059 × 50.822 × 20.285 mm`；同仓 legacy 121 输入、120 位姿和融合，仍缺源 104，80,235 点 / 153,322 面，PCA `57.796 × 51.552 × 20.393 mm`。另外用 V3 `finish p1_dense_interface 120000` 真走 `InputFrameMat`，121/121 接受和 TSDF 积分、Finish status 0，79,115 点 / 152,803 面，PCA `57.218 × 50.779 × 20.268 mm`。非逐位一致测试；有序入口帧覆盖及整体尺寸未见明显退化。
- **复用冻结工具。** `SlamSample.exe --go-check-frozen dist/go-compare-1535/frozen/manifest.json` 在独立目录退出 0，复现 131 帧冻结图、审阅单边与自动 96 边两种解及配对输入检查；清单前后 SHA256 均为 `f60cc6a99989dc98dbd350994d7bf930a8427e5aa28b6a15b8d02ae78d2be5ed`。未重采该图，也不把既有 G1–G3 稠密结果用作稀疏证据。
- **复现与证据。** 在仓库根用 `dist/bin/Release/SlamSample.exe --sparse-replay dist/rtlc-p1/crowns_noise.manifest.json SlamSample/algPara.json <新的输出报告路径>`，另外两份用同目录 `plane`、`step` 清单。清单可参考 [sparse-replay.example.json](sparse-replay.example.json)，实际采集填 `captured_sequence`，每条源帧引用该 burst 原始 `points.csv` 和全序列配套标定。`dist/rtlc-p1/sparse-fixtures/summary.json` 和 `sparse-fixtures-repeat/summary.json` 含完整命令、退出码、逐报告 SHA256；`sparse-calibration-audit/audit-summary.json` 含标定对照。`verification-sha256.json` 记录生成物，SlamSample SHA256 `f7f2c5944334f9630d17335a81e5ac9c1a68037b4f821ed42344f5cf6bdd6470`，合同 SHA256 `237fb22acf3e40dfee190f87685309a27c9afce490e32f8f6e0e49825a413841`。另有 `dense-interface/run.json`、`g0-check/run.json` 与 `dist/rtlc-p0/p0_1521_{off,legacy}_p1geom/run.json`。
- **阶段门槛。** `D:/Data` 与 groupcoded 本地资料未核得带配套标定、连续 burst 且无输入法向的真实序列。P1 记 **仅夹具通过**；需要短段连续实采 packed XYZ/UV/event（可选 RGB、右图对应）及同一采集标定，验证真实数据的可用点数、非首帧 accepted/world pose、失跟段及按源 ID 读回，才进入 P2。真实同牙/相似异牙/无回环的独立标签以及几何和时延预算仍待补；本轮不领取 P2。

## 2026-11-23 · RTLC/P1 非首帧跟踪合同和真实采集缺口

- **复现与修复。** 新增两帧、每帧 140 点的已知平移夹具，运行实际 V3 组件图，不输入 RT、不提供法向。默认关闭点到点回退时，原实现只提交起扫源 ID 11；源 12 缺少足量目标法向，无法从已有 XYZ 对应求增量。仅在 packed 输入无法走点到面时，启用已有点到点分支；不改对应点筛选、位姿校验阈值、默认 JSON 和有序输入行为。修复后 2/2 提交并进入点图，源 12（burst 1012）为非起扫位姿，120 对应，平移误差 `1.83678e-06 mm`，旋转矩阵与单位阵的 Frobenius 差小于 `0.001`。断言同时检查真实迭代属于点到点。该结果只证明已知运动夹具可通过。
- **最终构建与复跑。** `cmake --build dist/build/x64 --config Release --target SlamSample TrackingV3ContractTest` 退出 0；`TrackingV3ContractTest.exe --group lifecycle`、`--group all` 均退出 0。修复前同一新合同因实际只提交 1 帧而触发断言（`-1073740791`）；日志及 SHA256 在 `dist/rtlc-p1/packed-motion-contract/`。Release `SlamSample.exe` SHA256 `05895d9dd84e6e942a68ae4bbbfe81bcbf58780f0b08f3d4fcc1851f812eff55`，合同 SHA256 `bb6dc0ef8d1468e4f1398aa552b4bad51a0e77b68efb25235ebaa9c9eb044833`。
- **最终回放。** `dist/rtlc-p1/run-sparse-fixtures.ps1 -RunName sparse-fixtures-packed-motion` 中三份 `--sparse-replay` 均退出 0；各为 1 接受、1 起扫位姿、0 非起扫位姿，按源 ID 的读回一致，各完成 1 帧 CUDA 位置积分。报告新增每帧 `bootstrapPose`、对应点数和残差，以及 `nonBootstrapWorldPoses` / `nonBootstrapReadbackPoses` 总数，用于区分起扫、失跟和可读回的跨帧位姿。相同有序 `InputFrameMat` 病例 0..120 再跑 `finish`，退出 0，121/121 接受及融合，79,222 点 / 152,903 面，PCA `57.130 × 51.085 × 20.304 mm`；与上轮相比帧覆盖相同，整体尺寸接近。命令、报告和哈希见 `dist/rtlc-p1/{sparse-fixtures-packed-motion/summary.json,dense-interface-packed-motion/run.json,packed-motion-contract/sha256.json}`。本轮未改动或重算 G0–G3 工件。
- **当前缺口。** 实际双目序列中，一批是互补 Gray Code 与相移，另一批是灰相位；有 groupcoded 事件计划的 DLP 包仅有离线固件和标定，未找到配套相机 burst。SDK 现成 18 槽示例是模拟平面，示例 PLY 缺 UV 和 event。实际验收需要连续 groupcoded 的 SDK 点表及同批标定，或有投影槽位、图像方向和配套标定的原始双目序列。验收时先对账清单、读取及提交帧数，再核对非起扫位姿、对应点、失败段和源 ID 读回。缺实采数据，P1 游标不动；未领取 P2，也未部署 DSSI。

## 2026-11-24 · RTLC/P1 改用现有真实 XYZ，不读取法向

- **目标口径更新。** 使用现有真实牙扫，不要求新采 groupcoded、特定投影编码或点密度；输入 XYZ 不依赖源法向。先验 1535 的 `550..570`，再对齐已有冻结对照的 `550..680`，均步长 1、关闭 GO、不给初始 RT。P1 仍在执行；只有真实非起扫位姿、源 ID 读回、连续性证据齐备才放行 P2；牙面改善及显示另验。
- **输入核验。** 1535 源 `550..680` 的 131 份 `0.exr` 均为 `424×400` 的 float32 XYZ；只统计有限正深度点，每帧 17,528–107,335 点。XYZ 和文件栅格已经在校正后左相机域，用病例 `P_L` 直接投影，逐帧 P95 为 0.142–0.438 px；不用原左畸变模型，也不据此宣称绝对尺度或位姿真值。标定 SHA256 `186d60dbef314073c320be0deb609988972527d0014b25b0e37720a3d22b9f55`。原文件、标定、哈希及逐帧统计见 `dist/rtlc-p1/1535-no-input-normals/source-audit.json`；没有读取 `1.exr`。
- **入口实现。** `SlamSample --sparse-replay` 新增 `recorded_xyz_sequence`，只接受 `<源 ID>/0.exr`；原 CSV 分支继续支持实际和模拟点表。保留真实像素行列作为 UV、保留 `v*width+u` 为原索引，进框架前从实际存储检查无 Normals；提交后再核对无 Normals、观测指纹、源 ID 和标定引用。归档无曝光 event 或独立 burst ID，报告明确 `event=0` 仅表示不可用，burst 字段借用源 ID；二者不能作为额外的采集证据。
- **构建与复跑。** `cmake --build dist/build/x64 --config Release --target SlamSample TrackingV3ContractTest --parallel 7` 与 `TrackingV3ContractTest.exe --group all` 均退出 0。用归档里 `1.exr` 替换点表路径被拒（退出 2，无报告）；原 `crowns_noise` 静态 CSV 仍退出 0。首次归档命令误用历史 batchEnd 配置，被入口拒绝（退出 2）；随后复制该配置只把 GO 改为 off，两次真实回放均退出 0。工作树默认 JSON、ReLOC 和 DSSI 未改动。

```powershell
$p1 = "dist/rtlc-p1/1535-no-input-normals"
& dist/bin/Release/SlamSample.exe --sparse-replay "$p1/full.manifest.json" "$p1/tracking-v3-off.json" "<新的报告路径>"
python tools/audit_v3_no_normal_replay.py "$p1/full-go-off/report.json" --first 550 --last 680 --with-normals-graph dist/go-compare-1535/frozen/graph.json --out "<新的审计路径>"
```

| 真实源帧（步长 1） | 读取 / 提交 / 接受 | 非起扫位姿与读回 | 点图 / CUDA 位置积分帧 | 失跟区间 |
| --- | ---: | ---: | ---: | --- |
| 550–570 | 21 / 21 / 21 | 20 / 20 | 21 / 21 | 无 |
| 550–680 | 131 / 131 / 131 | 130 / 130 | 131 / 131 | 无 |

- **位姿复核。** [回放审计](../../tools/audit_v3_no_normal_replay.py) 两段均退出 0；全部输入和提交帧法向数均为 0。长短段重合的 21 条逐帧记录完全相同；131 帧的保留点数均与独立 XYZ 统计一致。长段 CUDA 位置积分 7,253,853 点；有序 CPU TSDF 为 0。相同源范围的旧 legacy 有法向对照采用 55 ms 间隔，退出 0，131 送入、118 位姿，前网格 10,938 点/20,164 面，PCA `20.158×15.831×14.291 mm`；0 ms 快跑仅 95 位姿，不作同覆盖对照。本阶段没有无输入法向的 PLY，不比较不同地图的网格精度。
- **独立局部连续性。** 固定间隔 1、4、8 的 380 个帧对，在原纹理上双向匹配，仅用 XYZ 独立刚体筛选（没有读法向，也不以两套被测 RT 筛选），再分别用本次 RT 和历史 G0 原 RT 变换对应点。两套世界 XYZ 距离 P95（本次/历史）为相邻 `0.363/0.344 mm`（12,195 对应）、间隔 4 `0.409/0.294 mm`（7,985）、间隔 8 `0.422/0.337 mm`（6,006）。相邻支持 P1 连续跟踪；较长间隔有退化。首锚对齐后相机原点位置差 P95 17.458 mm、旋转差 P95 16.396°；同帧纹理三维质心差 P95 1.674 mm。相机原点差包含绕牙面的旋转，不能当牙面误差；历史轨迹也不是真值。单列 614↔658 的 16 个对应，P95 `0.720/0.363 mm`，仍需独立跨段验边。审计不宣称绝对精度或回环、减层通过。
- **工件与下一步。** 证据根 `dist/rtlc-p1/1535-no-input-normals/`；短/长报告 SHA256 分别为 `8d8997150fd7d29161ea639f97107ea94a97192958c6d673b8d4365ecc614d3b`、`eef79b0db7d365b7d89b2485ea08c37ee2b9cdac83874bae8314d097af15610e`；长段纹理复核 SHA256 `4da926fcd357b2e95f895a12c7d55267c1b115a4235e83dfbefd31035017b778`。命令在各 `run.json`，匹配复跑脚本在同根，`evidence-sha256.json` 记录输入、配置、二进制、报告和历史 G0 graph/manifest；原 G0、G1–G3 保留。长段约 105.5 s（包含读盘、诊断及跟踪，非产品时延）。**P1 放行；P2 待领取。** 下一阶段优先同一套无源法向观测和 RT、实际分离的短段验边窗口，再以标注正负例独立验证；不接产品纠偏，不把本次世界位姿当牙面精度或发布依据。

## 2026-11-24 · RTLC/P2 短段子图与独立验边

本轮只复核 P2 已有病例：连续跑 261013 的预选返回窗，独立核对源计数和已提交位姿；用 1535 同一冻结序列分离子图内位姿误差与公共区选择误差。新增实验脚本和工件留在 `dist/rtlc-p2/`；不改产品阈值、提交位姿或地图。返回两端均进入同一世界轨迹才有资格做原生验边，诊断拟合和原始图像标签不能代替提交记录。

- **冻结口径。** 正例保持 P1 的 1535 源 550–680（无源法向）原 RT、源 ID 和打包指纹。归档 SHA256 与病例标定保持相同。分段固定 8 帧、每源 ID 唯一主归属，按失跟源 ID 断开；起扫为局部锚，偶偏移整帧拟合、奇偏移整帧留出。P2 离线入口同时核对 SHA256、点数、XYZ/UV/event/源栅格指纹。没有再跑正例前端，也未将历史有法向图用于验边。
- **标签和对照。** `dist/rtlc-p2/case-labels/case-labels.json`（SHA256 `0f771aa3a188bca7d4806cad1abfe032512854c8dc9ad4b84b1646bed938fb12`）由原纹理、原 XYZ 和连续视角标注：614–621 与 654–661 都有相同红点和裂沟；502–509 与 550–557 的主要牙冠不同，在中间帧 522、526 可同时辨认。502–557 逐帧为从一冠扫到邻冠的无返回段，允许顺扫观测重叠；不能把 550–680 里长时间还看得见同一冠的窗口当异牙负例。负例另跑同一配置和标定，56 送入、55 接受，仅 551 `ComputeFailed:4`；不与正例 RT 混合。负例可用末端窗为 552–557。
- **首次原生验边及局部平面改动。** `SlamSample --revisit-submaps` 在同一冻结输入上只读 `0.exr`，用只从一帧拟合观测估计的目标局部平面替换混合子图估计，并采用由粗到细的距离筛选。3° 双向分歧门槛不变。`positive-native.json` 至 `positive-isolated-planes.json`：接受 3/91 → 7/91，614–621 ↔ 654–661 排名保持 2；其分歧 3.902° → 1.136°，新版留出双向覆盖 94.18%/86.73%，匹配 P95 0.344/0.371 mm。同一新版在真实无返回段仍拒绝 10/10；登记异牙 502–509 ↔ 552–557 排名 4，因弱方向拒绝。新版两个报告 SHA256 `6a03c812bf86b0a610f320b5840ae4bdb09a4af9503204fe7aceadd248e63d0a`、`11076bc60280df31596e92ac83ef6ca4afe67ff5e48f11468227d5a77fe4e808`；对应 SlamSample SHA256 `dcb93aa8a8ca636f7929ba132327149521a47cc5b55d3b4efdb988aaabf19648`。五项入口拒绝控制通过 (`dist/rtlc-p2/ingress-controls-final/results.json`)，但同版 `TrackingV3ContractTest --group graph-optimization` 的合成正例未通过，暂不放行。
- **证据口径复核。** 以原生报告 `windows[].members[].holdout` 为准：偶偏移拟合，奇偏移留出。独立纹理特征以双向匹配和 XYZ 刚体相容性建立对应，未使用被测 RT 筛选。登记同牙窗的 16 对留出帧共 536 个对应，世界距离 P50 0.474 → 0.213 mm，P95 0.822 → 0.376 mm；同一病例内帧对共享观测，不能把 536 当独立样本。纹理审计 SHA256 `a041dc1ef3e4ee67e7b04f4bc9adc9848b349591d836f46bab757764bafdb6e4`。`positive-route-614-678.jpg` 每隔 4 源帧的原纹理显示同一冠持续可见，故这组数据仅证明跨段同牙几何，可作发展对照，不能作离开视野后重访的正例。待补可独立标注退出和返回的原始窗、跨病例对照，并修复合成验边合同。未接产品图或地图。
- **Release 合同恢复。** 隔离平面后，原合成正例的最小与最大特征值比约 0.013–0.014，低于保持不变的 0.02 门槛；去掉最后距离剪裁仍弱，不用调门槛放行。合成正例改用三个分离、具有互补方向的可见曲面，已知 SE(3) 与精度断言保持，平面/异牙/邻段拒绝断言也保留。迭代在临时弱方向仅沿受支持轴更新；最终两方向及测量仍须满秩。Release `--group graph-optimization`、`--group all` 退出码均为 0。复跑 `positive-observable-coarse.json`、`control-observable-coarse.json` 分别 7/91 和 0/10；登记同牙边 1.128°/0.039 mm，留出覆盖 94.18%/86.73%，P95 0.344/0.371 mm。两报告 SHA256 `698a7bc511a8e8865d00d6614d32274082b5a8aa2c8077933caa5c2c912114e8`、`c653338e95554095a7a10f65a4db40cc034ede7650e272bee240a6bafea39e4e`。
- **跨病例无返回控制。** `D:/Data/output2609011458_realTeeth/Upper` 24–79；逐帧原纹理及 XYZ 检查显示首颗磨牙离开、邻冠出现，没有观察到返回；允许邻窗看到共同组织。只读 `0.exr` 的冻结回放 56/56 通过，55 非起扫；7 子图 0/10 几何测量，双向分歧 6、留出不足 3、弱方向 1。`dist/rtlc-p2/260901-no-return-24-79/{route-evidence.json,frozen-p2.json,submaps-observable-coarse.json}`；验边 SHA256 `d584900d5f99124c3d92a538d28c12da3ea9a1abb27bdc9c4ecc9fced3eaeb9c`。该段不支持普遍的误报率。
- **真实离开并返回。** 预登记 1535 522–529 ↔ 2002–2009，原纹理与原 XYZ 的 64/64 对端点有效，奇偏移留出的 16/16 对共 904 个对应；中间 1328–1343 的原图是不同区域，与三锚的 48 对均无有效对应。标签报告 SHA256 `0bc4a92be2d064175d269d57a75d2152db6308b3d3903401d24e343f7dcdbefb`。连续回放 522–2013 以已有 off 配置启动，工件 `dist/rtlc-p2/1535-return-522-2013/`；先哈希并逐帧确认 1492 个 `0.exr` 的点数，`source-audit-p2.json` SHA256 `8660d9d8eb51fc80d56309dd00183ec2e4fa36e7604be44d586ca0f5d9b1cc79`。进行中日志首次 ReLOC 投影拒绝在 702，恢复适配器的 CPU legacy octree 网格要求有序帧，CUDA resident 参考已启用但不能替该网格。是否丢掉返回端点、实际接受及失跟区间待完整报告。不得用手工标签、旧轨迹或拼接两个起扫位姿替代该次冻结验边。
- **时序证据进入原生报告。** report 标明 `acceptanceScope=geometry_only_no_revisit_factors`。对几何通过的边，以两端共同留出支持为见证，分别使用两端的原 RT 检查各中间子图 fit/holdout。连续、全部支持才标 `continuous_support`；缺帧、没有匹配或中间证据不全为 `departure_unproven`，都不会形成回环因子。新增持续可见、观测缺失合同；Release graph-optimization 与 all 退出 0。1535 550–680 的 7 条几何测量全部 `continuous_support`；1535 502–557、260901 24–79 仍各 0/10。三个 `*-chronology.json` 的 SHA256 依次为 `5504ff4832650a7af74abb26f17b893ffd638e3b37f7adb9d15a1c4996dac482`、`5eeda95a4bd41dff2d4f16e8ce698d933a56ead70c46fa09b72f2de4f3f27e5d`、`da5b59a94f88382c43d3062f22e632bda17b229aecb6642180ce4164fbe40d0a`。长回放占用 `Slam.dll`，常规构建链接报 LNK1104；新改动只在 Sample 和合同目标，以同一已链接库重建（MSBuild `/p:BuildProjectReferences=false`），没有停止长回放。Sample/合同 SHA256 `c54a435665229e3815d9b54c491ba1cca72804daf8440622ff7e5a0a657aa89d` / `1e94bda453fd55347a0ecaf8d4d48cede36c5dbde746163d6bd0e6a8180f6349`。
- **定位长程轨迹障碍。** 701→702 在原始纹理和 `0.exr` 中仍能跨帧找到同冠，53/54 对应，独立刚体 P95 0.231 mm，匹配集中在画面右缘；707–709 则每帧仅 586–1082 有效 XYZ，不能把失跟当离开。`first-loss-701-702-raw-witness.json` SHA256 `ba982aa23135f4523e149f4e4cd6bdda093c9c9a155f39691706b0d298d330d7`。真实有序栅格只能过布局门槛；旧恢复 TSDF 及当前帧网格都还要求真实法向张量。独立起扫尾段 1994–2013 同配置仅 10/20 接受（1994–2003），其余 2004–2013 失跟；只作前端定位。用拟合帧独立原纹理产生 522–529 ↔ 2002–2009 粗变换并用奇偏移帧检查，0.5 mm 内全窗覆盖仅 74.5%/68.8%；拟合帧预定公共区内达 99.5%/89.1%，但反向 P95 0.462 mm 仍高于 0.45 mm。该诊断报告 SHA256 `2c39d9ecd063058c9b40feecd1855248e2d81630878e9d9b564d526a39957f70`；不足以改门槛或接图。
- **更短的真实返回窗，连续世界位姿可用。** 1535 2370–2418 只读 `0.exr` 连续回放，49 送入、44 接受（2370–2413 没有缺帧，2414–2418 失跟），43 个非起扫位姿。原图 2377↔2407 可辨认同一皱褶牙冠；2386–2394 目标冠离开，画面可见相邻牙冠。精确原生窗口 2370–2377 ↔ 2402–2409（子图 0↔4）排名 1；双向拟合分歧 0.213°/0.047 mm、可观测 6 维。独立留出 P95 0.312/0.436 mm；0.50 mm 内双向全窗覆盖由 RT 初值 61.6%/44.2% 到 90.7%/67.4%，反向未达 75%，拒绝；全段 0/6。独立原始纹理与 XYZ 的奇数帧 14/16 对有匹配，P95 从 RT 先验的 2.206 降到独立拟合诊断的 1.112 mm，仍差；诊断相对原生先验的旋转修正为 16.228°，不能用它验收，且手绘冠区中段匹配为零，符合离开后返回的原图标注。证据 `dist/rtlc-p2/1535-short-return-2370-2418/`，原生报告 SHA256 `dcf8ba7c72c68a0a9136d8ead2c60c9b47cfd0b232e8e8562aa2d02040f9df78`，点数审计 `cb8815b166356374eb7fb0e625b08c6ef6cb620a634f7bae6cf7d735da236cd3`，纹理证据 `4f0e4a3bd950f48d490c80b8c2253cc68b76e84e3aef3244dd3e04c33c803bcc`。长段 522–2013 仍在跑、且无法借有序旧 TSDF 恢复；尾端独立 1994–2013 只接受到 2003。P2 正例因此确认已召回、独立验边按冻结标准拒绝；时序身份来自原始纹理，不能掩盖轨迹/几何精度缺口。下一步应先从同一原始留出序列评估预定公共牙面 ROI，报告占全窗的覆盖分母、空间支持和双向误差，同时和异牙、无回环、连续可见对照比较；不放宽 75%、0.45 mm 门槛、不接入图。
- **长跨度回放已结束。** 522–2013 全送入 1492 帧、接受 182、非起扫读回 181，送入和 retained 均无输入法向。2026-11-24 本次离线回放约 1700.7 s，包含读盘、失跟及恢复尝试，不能用作产品时延。700–1393、1403–2013 连续失跟；1394–1402 有短暂接受。2002–2009 的真返回窗 0/8 接受，无节点可验边。`report.json` SHA256 `c5ad82ab4ca3970acd995af1bc5d46560cf26e8371d72e6388874e0d672366a0`；`replay-audit.json` `31dd7c6dbf3697cbf8a7de31003723cd6d67033943cecdbc831cb4eb33e532a1`。审计退出 0 只代表输入和报告一致。P2 优先继续短正例，长程无源法向恢复单列待证。
- **共同可视范围不能单独放行。** 使用短正例同一次冻结局部 RT；只用偶偏移拟合观测的互惠、重复可见 XYZ 点确定公共区，再评分奇偏移观测。0.75 mm 共同范围内正例留出达到 91.1%/96.3% 覆盖和 0.434/0.308 mm P95（先扫→后扫/反向）；共同区占原全窗样本 73.5%/93.4%。相似异牙、260901 单向、1535 同牙持续可见在各自共同区也都有高覆盖和低残差。公共区占比分别仅 11.6%/17.2%、47.4%/51.4%、87.5%/92.5%，有区分线索但不能用同一轮样本调门槛、替代时序证据或外推。两次诊断字节一致，`prototype/frozen-regional-holdout.json` SHA256 `3cd11407b4d609d31dd9c21d9bf8d76f1a0a21f011025d8419ae33276ca4fcd9`。短正例原始标签 `case-labels/1535-short-2370-raw-label.json` SHA256 `2a0483ba6fd89c447ef86b0c4a4035abdf93fd5c43683b20786a71216236ad51`。P2 游标不动；未执行 P3、历史双层重融、换版与宿主发布。
- **短正例出界敏感性。** 只用原 XYZ 和病例投影，手工对准的两端留出冠面在原回放位姿下 2386–2388 全出右边界；把独立纹理诊断修正分别极端施加给任意一端后，2386–2387 仍出界，最小余量 8.329/18.122 px（折合允许任意方向位移 0.221/0.484 mm）。两帧仍观测到 36,820/39,938 个有效点，原图可见其他表面。0.5 mm 假设误差下仍可确认出界的比例 99.01%/99.99%，但该误差是敏感性假设，缺独立误差上界，不能将手工冠区判定当自动门槛。`1535-short-return-2370-2418/crown-geometric-departure.json` SHA256 `d138c6e2a83975f5ed90a01cf1a133cb89779e5cd26cb3b897a58be0c99921ef`。长回放结束释放 DLL 后，常规 Release 两个目标重建退出 0。
- **共同区诊断进入原生 P2。** `commonFitSupport` 仅以至少两拟合帧复观测的 XYZ 和跨段互惠近邻固定共同区，在同样的两整帧组留出上报告分子、分母、残差及跨度。保留全窗门槛与 `anchorFromCurrent=null` 的拒绝合约；未通过的拟合只在 `diagnosticFitAnchorFromCurrent` 可读，用于独立纹理复核。短正例 1,007 个互惠拟合点，区域留出覆盖 96.28%/91.02%、P95 0.308/0.432 mm（后扫→先扫/反向），全窗仍 90.70%/67.39%。较强单向对照 2↔5 裁区后也达到 96.98%/93.27% 和 0.348/0.396 mm，且三态诊断识别 `continuous_support`；同牙持续观测 7 个通过全窗门槛的候选继续全部为 `continuous_support`。已验收的长短留出分数及两个真实负例 0/10 均未改变。Release 双目标和 `TrackingV3ContractTest --group all` 退出 0。四份 `*fit-footprint.json`（短、异牙、独立单向、同牙连续）SHA256 `6dfd970e68f7bc7acb9d1b11349588327c993ef11e4deafdae936786af17c98a`、`abd53aa62989f6d6baefcbecca2adfed042eadc68105933292698250d21eb2fd`、`d369f485682ab529b482a07357fe147c5b4cb90d08b163a7b52347ed910854b5`、`2170af6240c252f9527ab46d0cbc72d7d174cf2d650654f3efe96d801c54c2c8`。

- **独立真实口内返回的标签与连续回放。** `D:/Data/output2610131015_color/Upper` 的 112–119 ↔ 224–231 重见同一前牙组和特有纹理，160–175 的有效原图显示后磨牙。原纹理和原 XYZ 的端点 42/64 对有效；113↔224 有 54 个匹配、配对刚体 P95 0.161 mm。中间跨端点 0/96、短段内部 14/16 有效，后者用来区分原片有观测与仅缺匹配。`case-labels/261013-color-return-exact.json` SHA256 `522d053fdd95ea072ee8366cd030c6ab849fb9eb839c1d5ebfa705f3bf5b8556`。标定用该归档根目录 `calibParams.yml`（不是 `Upper` 内）SHA256 `f1e6c1f3e8418f5324ea58c408d3d5ddc4f97258ef4f49815db390aae401197a`；8 帧抽查用 `P_L` 回到 424×400 原栅格，P95 0.139–0.221 px，未据此推断物理误差或曝光同步。
- **261013 的返回端尚未融合。** 使用同一个 off 配置和 Release `SlamSample --sparse-replay` 连续送入 112–231 的 120 帧，只读 `0.exr`；独立正深度计数 120/120 一致，所有输入及提交记录均无法向。67 帧接受并按源 ID 读回，其中 66 个非起扫位姿；112–178 连续，179–231 拒绝，返回窗 224–231 为 0/8。`--revisit-submaps` 退出 0 并重建 9 个子图，前缀 15 个候选 0 通过；实际返回未进入验边，不能把 0/15 当这个正例的几何失败，也不能当无回环负例。目录 `dist/rtlc-p2/261013-return-112-231/`；`report.json`、`source-audit-p2.json`、`submaps-fit-footprint.json` SHA256 分别为 `0dbae3dec143c1fab7a6c618e074018ef8785b525469db3d876cd15de75867c0`、`05838fd564f62ea86ec0ebe06aacad4789589f309962648c28ac1c96376e318e`、`d0ff8ac806005ebcee55b9ca47e51a7b441d4165eee73aa73b83fc97bd4ed42c`。92.98 s 包括离线解码和失跟，不是产品预算。
- **261013 定位失跟。** 179/180 为 `LargeJump`（对齐残差 0.298/0.520 mm），181 开始 `RelocFailed`；恢复日志在 `mapMesh` 明确拒绝 packed 布局，未进入特征准备。178–181 每帧仍有 77,690–114,728 个有效 XYZ，原图同一磨牙持续可见。独立原纹理与 XYZ 的 178→179、179→180、180→181 配对各有 11/12/66 个内点，拟合 P95 0.191/0.229/0.173 mm，旋转约 8.14°/5.57°/1.82°。这排除原始帧断档，提示突转附近普通跟踪失败后旧恢复不可用；不能把原始局部拟合当作世界位姿真值或直接提交。`case-labels/261013-color-loss-neighborhood.json` SHA256 `843b55423595f30e3d063214fdfbdce5289d0901ae83bdb1d7f9c0c2d07f17a6`。
- **1535 固定留出定位并否决简单短窗/插值。** 以原生拒绝拟合的精确变换复算，同牙奇帧对应全图 P95 2.206→0.948 mm，手绘冠区 1.811→0.903 mm；无返回控制的独立对应也能改善。2375→2376 与 2376→2377 的相邻冻结位姿 P95 为 1.498/2.071 mm，同一原始对应点单对刚体可达 0.225/0.147 mm。跨窗独立拟合分歧在冠中心最多 1.550 mm。短窗 2372–2375 ↔ 2404–2407 看似误差较低，但在同一裁后留出冠区上原拟合/短拟合为 0.462/0.464 mm；放回全部原留出则为 0.905/0.901 mm，全窗双向覆盖仍 73.1%/91.3%。只拟合偶帧的 stride-2 相邻对应并插值校正奇帧位姿，使用完全相同的原奇帧对应和同一估计器对照，1535 冠区 P95 反而从 1.083 升至 1.977 mm（194 个帧对点），260901 单向控制全图却从 0.980 降至 0.506 mm。不保留这些位姿或改变门槛。`prototype/{short-return-frame-localization,short-window-exploration,even-local-trajectory-holdout}.json` SHA256 分别为 `12ab7cff4341701cbab104c667b9ab7dcd22a9966d03749b9c1bcec76c6a45a4`、`72b8cc98f3a77e2a069a353be1d30b95c3a2c334df9f96daad0c9c920b783d86`、`dd391b0de5939973b24e301fd23464abef2440b76ecb3d45652e73495183d8a6`。
- **放行决定。** P2 仍开着。已有真实正例出现了两种可重复障碍：1535 返回进入轨迹但子图内部形变破坏整帧留出；261013 失跟后返回根本未进入同一轨迹。下一步在 Sample 离线隔离验证无源法向的局部恢复提案与原接受序列对照，独立复核局部位姿并保持异牙、单向、持续可见的拒绝，之后才复测跨段因子。同时以同帧共现的附近固定牙面作中间可见性参照，先报告投影安全余量；误差上界、原图输入合同、验收预算仍待证。未开放产品恢复行为、未启用图校正、未进入 P3。

本轮 P2 恢复实验先对原 XYZ 生成候选，只用冻结源帧，不提交估计位姿。以 261013 连续失跟附近为首测，独立原纹理只在候选冻结后评分；同时检查 1535 已登记异牙和常规连续扫。初始化出错、局部旋转不稳、负例趋同均是明确的停止条件，不把单向配准误差或改写报告当恢复通过。

- **只用 XYZ 的候选取舍。** 深度局部起伏的 SIFT 在 261013 的 56 个相邻帧对中只产生 2 个弱提案，未形成桥接；`prototype/261013-depth-relief.json` SHA256 `6ad16b1a08d7954fd0dd82dfba8a76ae0a8b91d49a36beb7180dcdc9cd0375cf`。稠密局部配准仅以每一张观测的 XYZ 分别估计目标平面，偶行偶列拟合、奇行奇列同帧空间留出，原纹理完全独立。单对 178→180 在几何检查 83.5%/97.6%、6 自由度、正反向 0.029°/0.003 mm；独立另一实现用原纹理评分 P95 0.325 mm，179→180 却有 0.859 mm（成对原始刚体拟合 0.229 mm），正反向约 0.112°。1535 的 2375→2377 跳帧独立纹理 P95 0.740→0.359 mm ，但一侧整体覆盖仅 66.3%。对照 1535 预登记异牙抽查 0/3 通过稠密局部检查、260901 单向远窗 0/1；两病例的相邻同面各有 1/1 通过。这只定位了局部可用初值，不能凭几何循环确认牙面。`prototype/xyz-adjacent-local/report.json` SHA256 `68c1fbd7f4b1c776f8755aa2faf66ca93361f40ffa323af50b2be5bbee6ce1d2`（两次字节一致）。
- **离线候选能延伸到返回窗，但不是 V3 恢复。** 原型将已提交的最近三帧作为锚，之后只累乘几何通过的局部提案；保留基线报告。初版的 constant-step 放大了浮点旋转误差，223/224 的正交误差近 0.0049，被独立评分工具拒绝。修正版只在原型内部将锚旋转投影到 SO(3)，对每次候选保持正交性断言，输出原锚逐元素不变。两条诊断轨迹分别从 179 连续到 231，或跳过 179、从 180 到 231。二者都没有提交到 V3。返回端固定 8 个可评分的奇帧原始纹理对 P95 分别 **4.638 / 4.619 mm**；新估计尾段仅看相邻也有 **0.785 / 0.787 mm**。前缀相同 12 对 P95 仍 0.432 mm。`prototype/261013-{dense-v2,dense-skip179-v2,v2-holdout}.json` SHA256 分别为 `6c28b0f357a69754750f7b7a4dc0627021eef596e47a121c4506e5054a1b7212`、`e6a628fe7384f03d0fe15b0c3ed91a5457ab77e8384163751bc331e20cc21e1e`、`e804e7e2fd35319624bab3a4cd137f52e5b193d0e30a2e0bf364d18f1e5d1c42`。
- **独立原始对应排除了整窗最近邻的假改善。** 在完整诊断轨迹上固定 112–119 ↔ 224–231；用偶帧 XYZ 拟合、奇帧整帧检查。纯几何质心初值下，全窗双向覆盖 **80.25% / 81.30%**，匹配 P95 **0.425 / 0.445 mm**，看似达到两项几何标准，但正反向冠中心差 **0.598 mm** 超过原 0.35 mm 门槛，且同一组 174 个原始奇帧纹理/XYZ 对应 P95 **4.639→6.261 mm**，即拟合错位。另用仅偶帧原纹理提议初值，重新只以 XYZ 做双向拟合，奇帧原纹理独立 P95 **4.639→0.972 mm**，正反向中心差 **0.162 mm**，但全窗覆盖只有 **49.24% / 50.08%**；两方案都不能入图，偶帧纹理初值也不代表生产输入具备原图合同。跳帧变体结果相同。原报告 `prototype/261013-cross-v2.json` / `prototype/261013-cross-even-seed-v2.json` SHA256 `66055bc5573ed2ba765b54f08fd491844889e22b699dd620a0e6db926846c8e0` / `aa61a2dfb614664453522f2d2622051fa4693f55381c50249e338cce26bcac9e`。
- **阶段决定。** 不接诊断轨迹或纹理变换到 V3 提交流程。下一步可单独对 178→180 的只读 XYZ 先验做 Sample 原生重放；仍通过正常参考选择、精配准和校验，只在实际提交锚上生成，不用 ReLOC 接受分支直接换位姿，也不放宽大步条件。对跨窗检索，要落实两端共同且有身份的牙冠支持、错牙竞争假设和实测中段出界余量；仅换初值或按最高重叠选解还会对错表面。当前没有端到端时延预算或物理误差上界。现有 Release `TrackingV3ContractTest --group graph-optimization` 退出 0；未改产品源、未运行 P3 或 DSSI。

原生隔离实验：`SlamSample --sparse-replay` 可显式读取一份短步长、带来源哈希的局部初值。只挂接组件图内部 motion-prior 注入点，并对指定源帧记录候选与实际精配准输入；默认组件不变，正常参考、精配准、位姿校验、失跟与提交全部继续使用 V3。对照在同配置、同一份 261013 输入、同 Release 构建下做两次无初值和一次 178→180；不跳过源文件，不注入第二个初值。若未提交、错误配准或无法独立证实后续均不放行。

- **261013 原生 A/A/B。** `dist/rtlc-p2/261013-native-one-shot/`。同一 Release 构建和病例标定，A/A 报告字节相同 (`0dbae3dec143c1fab7a6c618e074018ef8785b525469db3d876cd15de75867c0`)，B 的源输入和 112–179 记录与 A 完全相同。120/120 只读 `0.exr`，原始/提交无源法向，A 与 B 都只提交 112–178 的 67 帧。错误输入哈希退出 2，无报告；独立 A/A/B 审计 SHA256 `7c20b59f8f03fa87882e1a93a16de7779d55d9733410941c4272873ff188355c`。构建、`TrackingV3ContractTest --group all` 和 `git diff --check` 通过。离线 wall A/AA/B 78.11/78.05/77.79 s，不代表实时预算。
- **定位到 V3 大步支持量门槛。** B 只有 180 帧提供新 `SurfaceCorrespondence` 候选，没有替换原条目，初值由实际已提交的 178/ordinal 67 合成；最优排序置信度参与现有 aligner 的初值置信度，B 是“变换加优先级”的试验，不能据此宣称独立置信度已校准。实际用初值跑 15 次精配准，残差 0.517→0.182 mm，重叠 84.99%，最后匹配 1,682；实际步长 11.464 mm / 0.12174 rad，超过 8 mm / 0.09 rad，3000 个支持门槛触发 `LowCorrespondence`，无 ReLOC 接受、无提交或尾段改善。原纹理与独立 XYZ 同一 178→180 帧对 P95 0.463→0.284 mm（原始成对拟合 0.217 mm），这是被拒精配准的局部质量证据，返回仍不可评分。B 报告 SHA256 `588826411236cefc4a9c29129f344edeb09a17a6e69a16d94a39e860b60fb05a`；独立留出 SHA256 `1ee4fc43caddb3ee1f29c8d1a83326640cf03653906e6793f39587f17d6bdc13`。

同一 P2 内预先固定下一项离线消融：将 Sample 诊断 JSON 的 `fineAligner.maxSourcePoints` 从 2000 改为 4096，保持位姿校验的 3000 对应、8 mm/0.09 rad 及所有其余参数不变。4096 足以测试原约 84% 对应比例下是否可满足原门槛。先跑无初值的 4096 基线；若已通过，不重复人为注入。若仍卡 179/180，再在同配置、实测最新提交锚上运行至多一帧诊断提案。对比候选前缀、独立局部误差和后续接纳，禁止应用于产品。

- **261013 原生 4096 消融到达返回窗。** 只改 Sample JSON 的 `fineAligner.maxSourcePoints`，未注入初值，位姿门槛不变。112–231 全部 120/120 提交、接受并按源 ID 对账，119 非起扫位姿，原始和提交法向均为 0；179/180 的末次对应为 3470/3363。`--sparse-replay` 与 `--revisit-submaps` 均退出 0；不再运行 4096 注入组。提交覆盖恢复不等于局部轨迹准确。
- **真实返回边仍拒绝。** 同一冻结输入形成 15 子图，0/78 原生候选通过。登记 112–119 ↔ 224–231 为第 4 候选，全留出双向覆盖 34.75%/36.14%，正反向差 3.463°/1.578 mm。独立原始纹理与 XYZ 的奇帧返回 P95 15.941 mm、回返窗相邻 P95 1.771 mm。对 174 个双端去重奇帧对应，精确原生拟合 P95 15.922→15.091 mm；仅用偶帧纹理作初值再独立拟合 XYZ，得 4.776 mm，但全窗只 63.04%/61.18%，方向差 4.561°。单个纹理初值为 4.611 mm，各原始帧对分别拟合为 0.141 mm；这是子图内误差线索，后者不是真值。两边均禁止形成因子。
- **冻结证据与决策。** `dist/rtlc-p2/261013-native-support4096/` 下 `A4096.json`、`submaps.json`、`independent-holdout.json`、`native-cross-exact.json`、`native-cross-appearance.json` 的 SHA256 依次为 `d2f7483d6708d5aeee3071d4d305369f3078c90592937b8847e1cbb284caf946`、`dce9e33cffd03b79b746760cafce394a2c9659f76148053ca946450e15b014fe`、`6d18a62fd65577b6f3cf3e1d98d6faa4277d7fde5b84608ab198d52b8ada3c9d`、`27dcfcca43a6b630d411e4b1b527b5b60f07276d15b52c13806cefa4da3257ac`、`e532b9a9f88d63298fc64b75afa7affba50283a4ef8fbba8bed3066c07ffff2f`。先在冻结窗口内测相邻和短跳步，用不读纹理的单帧 XYZ 几何拟合偶帧局部约束；对原奇帧整帧评分保持原分母，且不用奇帧来选估计器或拟合跨段边。时序仍需肯定的独立离开证据，物理误差上界和产品预算均待证。P2 不放行。

- **误差定位到返回前和窗口内部。** 固定原始纹理/XYZ 匹配，不用被测轨迹选点；旧报告 45 对的数值逐值复现。261013 的 220→224 与 224→228 的提交轨迹 P95 分别 **4.374、3.283 mm**，同一组点分开拟合约 **0.215、0.211 mm**。原始 221→222→223 和 224→226→228 两跳与直达分别闭合至 0.039、0.064 mm；178→180 的提交 P95 0.326 mm，而经 179 的原始三角闭合较弱，不把全程漂移归因于 179。221–231 区间的部分相邻帧虽走 `ProjectiveMapAssociation` 且原精配准残差约 0.242–0.270 mm，独立相邻证据仍可达 1.8 mm。1535 更差的是较早窗，相邻 P95 1.439 mm，返回窗为 0.303 mm。质心差、三角闭合和对照见 `261013-native-support4096/local-drift/fixed-local-pair-audit.json`，SHA256 `db5a4f806bc4695fb6b44424830a09e48b6629850996a6e5929cff3329164b97`；单帧对拟合为样本内下限，非实测真值。
- **偶帧局部网络隔离了候选精度和网络一致性。** 只读偶帧 XYZ 建单帧目标平面，六个帧对分别正反拟合，要求可观测、双向覆盖、方向一致，并要求删任一边仍可达。锚定第一个偶帧，按源序号插值局部改变量；奇帧原始 XYZ 和纹理只在评分阶段打开。261013 首窗 5/6 局部边通过，固定 572 个奇帧对应 P95 **1.602→0.473 mm**；返回窗 3/6，224 不连通。1535 首窗 1/6，返回窗 4/6 但 2402 只靠一条边，没有两端同时可用的局部结果。相似异牙继续无几何同牙支持；跨病例单向控制的相邻误差也能下降，跨窗仍只有 49.35%/44.19% 覆盖，不能把局部改善当返回。目录 `dist/rtlc-p2/prototype/local-even-network/`；261013/1535 JSON 两次各字节相同，SHA256 `3017410ee29c09693b1cb73633b55caa2e0702c5c826d9f61d7d5cd757d28bca` / `54198451070a121037c376af334700766dfb4bbb759f821c13e040bac9a34fc5`。
- **辅助偶帧恢复连接，但未通过闭合。** 261013 只新增原轨迹里已接受的 218/220/222 作为返回窗的局部约束，八帧归属和奇帧验边分母不改。11/21 局部帧对通过且网络有冗余，但 220↔222 单对双向覆盖约 88.6%/88.7%、方向循环 0.101°/0.008 mm，与共同网络却差 4.030 mm/4.045°。保留全部 11 边时穷举已有的 59,049 种候选组合均无解：224←220←222 与 224←222 的独立已有候选最小差 4.932 mm，固定门槛推导上界至多 1.141 mm。不是求解器未收敛；下次可在拟合集辨别冲突/竞争几何，不能按奇帧误差删边。`261013-aux-218-220-222.json` / `261013-aux-cycle-assignment.json` SHA256 `70462eabe0c75c4ceafba9d18b57c292f4bbbacc81b5769556c3cc6664debba8` / `8e3d23e5ecec671551d131587eec14217117e977c16f2ab62c51e454cf396791`。
- **1535 中段没有足够可重复的共见邻面观测。** 排除已标冠区并扩 9 px，只用其余原图对应和 `0.exr` 配准，不用 V3 或跨窗变换。既测直接双向 SIFT，也测从端点沿每帧做正反跟踪的 LK，按空间格交叉验证，原 ROI 投影完全独立。两种方法各 8/12 近邻共视对可复现，名义投影见到端点牙冠；两种却均为 0/32 中段对可复验，直接最多 15 个去重外部对应，LK 最多 4 个。没有可用的物理误差上界，不能据缺支持判离开。`1535-short-return-2370-2418/local-neighbor-visibility-sift-current-a.json` / `local-neighbor-visibility-lk.json` 两种报告各重复字节一致，SHA256 `e03a4115af0db70284599cf11e826094a6d8b7a3fd64702954bef954de424297` / `4ee673123161dcea2c418b38c8c38a549399305f5f5038e03bfc1d77aaec2e49`。纹理只作离线审计，产品输入合同仍待证。
- **逐帧 LK 第二种种子未改变时序结论。** 保持同样 9 px 冠区屏蔽、逐帧双向跟踪和整段往返条件，改用档案特征点而不是角点播种。32 个中段对共 64 个空间折评分全部因支持不足拒绝，最高仅跟踪 2 点。两次报告字节完全一致，SHA256 `a2007b1c4ad57ff5d24229bfe645e1f872112751586a31829ad638810a71f558`。这排除该初始化变体的误检，不证明中段牙冠离开视野。
- **端点到中段的另一条无纹理验证路线也断开。** 1535 两端人工冠区各自外扩 9 px 后屏蔽，仅用校正 XYZ 的偶像素几何拟合相邻帧和跳 2 帧候选，奇像素只作评分，不参与选解。沿用双向 75% 覆盖、0.45 mm P95、满六自由度及 3°/0.35 mm 方向差。2375 侧第一邻帧边、2405 侧回返前最后边不通过，两边相邻链均未启动，因而无法与跳步测量交叉验证，也未计算出界距离。r2/r3 报告字节一致，`neighbor-chain-xyz-r3.json` SHA256 `0653b1175ad064c8a97acceae19e42686545919f547d21b36fc9e1eb18dc880b`，脚本 `neighbor-chain-xyz.py` SHA256 `a5345bc751918b5cd17e206a44e140dcd007026c9fb9976cd60b9572bcda1bf0`。实测困难为可观测性/链断开；不得放宽门槛以换取一个名义投影。
- **从拟合集得到一个可独立检验的局部候选。** 261013 只用现有偶帧候选与同批偶帧 XYZ 质心，对 59,049 个有限选项的三角必要条件筛选，取覆盖 7 帧且删任一边仍连通的最大保留集合。三个 10 边集合分别用自己的最小三角代价组合，再做局部刚体联合拟合；其中只有排除 220↔222 的组合全边通过，保留边最大质心偏差 **0.145 mm**、最大旋转 **2.541°**。另外两组最大质心差为 1.469/1.175 mm。这里只证明所比较的网络中有一个能闭合，没有证明所有候选模型中解唯一，更不证明删掉的是实际错误边。用全部奇帧独立验证前不接入地图。冻结文件 `prototype/local-even-network/261013-max-consensus-sealed.json` SHA256 `949531835ee75abc0d773abdc0be5483430a3889e36769fe1ed08203341f0980`。
- **校正栅格投影配准作独立局部对照。** 对 261013 的 11 个偶帧对，只用病例 P_L 与 XYZ，冻结三类初值并在双方实际投影支持上检验；无纹理、无输入法向。2/11 对通过原双向几何/方向门槛（220↔222、226↔228），没有 224 相关通过边。先封存变换，再对单张奇帧按全栅格固定步长 2 取样，以已配准的邻近偶帧为参考：221 的 27,377 个点的 P95 0.323→0.289 mm；227 的 33,458 个点为 0.271→0.267 mm。两次拟合与评分文件分别字节一致。这两个局部评分不构成原回访整窗留出，不用来挑子图边，也不证实哪条闭合矛盾边错。异牙和单向对照各试两个偶帧对，均 0/2，不能从这四对推断误报率。`prototype/even-projective/{report-expanded,odd-whole-source-score,distinct-control,one-way-control}.json` 的 SHA256 依次为 `6a1c5bbd7770c41b6de2d6be53d1fffc5917701b6e5990698b4623e0daf84509`、`c8207cd2f98eeb7d258c24f04681dc1e2fa77cf4dd264ab44fdfbe8d01f5cd11`、`66f42402350bd5cf9ddfbda78332ec89835f0a1bae5bd92c29edffee249c08e5`、`208385f1e4499fd5ee33f175112bff7c62a358695d5628f662c881d226e52f88`。
- **固定奇帧留出否决 10 边网络。** 先封存双方局部轨迹和跨段变换，再读原 8 个奇帧；原 174 个纹理/XYZ 对应、固定窗成员和完整几何留出不改。10 边方案全窗双向覆盖 36.72%/37.88%（同评估器重建原生变换 34.77%/36.26%），固定逐源体素样本数的覆盖 40.22%/41.35%。174 点跨窗 P95 **15.091→15.212 mm**，返回窗内 **2.601→2.817 mm**，返回前相邻奇帧控制 **2.463→2.837 mm**。偶帧拟合的跨窗方向差 13.078°/2.111 mm；少数指标变化不能推翻拒绝。首窗修正、返回未修正的对照覆盖 46.84%/48.14% 且 P95 12.866 mm；11 边不筛选的诊断对照覆盖 45.62%/46.06%、P95 13.382 mm，两者亦未通过。封存与评分各两次字节一致：`261013-max-consensus-edge-full-local-sealed.json` SHA256 `6c3fba61b35d3b32423c811d9ecd62af8789912ba16ac00b0a17b14388207484`，`261013-max-consensus-fixed-holdout.json` SHA256 `0740ed0161be0897104e16c05ee88f78d270a9ab3b83a7ad626bd6a4eccd0e2f`。
- **排查错牙面假设，停止只增加边或调整闭合权重。** 网络封存后另读偶帧原纹理作解剖审计，用独立双向匹配和原始 XYZ 刚体筛选固定对应，未改网络。四条保留边（224←218/220、226←222、228←222）的真实对应 P95 4.823–5.639 mm，各自成对参考 0.124–0.215 mm。被剔除 220←222 在网络中为 5.365 mm，原来独立 XYZ 配准为 0.607 mm，另类投影配准为 1.309 mm；因此内部闭合可能让一组相关的错位候选占多数，不能当身份。两次 `edge-identity-post-seal.json` 复测字节一致，SHA256 `d2360c41b37f59ef0ff7875e00aaa6b9978606636878a19728304c5a1a33dc43`。下一步需为 224 两侧局部约束提供跨视角可辨认的几何点或区域，先做不读奇帧的几何粗对应，再独立验边；档案原图可作离线对照，产品输入合同、时序误差界及端到端预算仍待证。P2 留在当前游标，无回环因子、无轨迹或地图回写。
- **阶段决定。** 这轮只更新规划与离线诊断，Release `TrackingV3ContractTest --group all` 退出 0，实际报告 78/78 未输出 `anchorFromCurrent`。先在原固定样本上用与双方覆盖不同的局部多视图一致性识别冲突，要求对保留下来的全部窗口帧有冗余支持、没有同样可信的错位解；再用原奇帧评分。一对高覆盖或正反一致仍不足。时序继续从可复核的独立观测取证，必要时将邻面匹配改为可交叉验证的短桥接，保留持续可见与单向对照。P2 未放行，不进入批量求图。

**几何粗对应试验口径。** 仍只做 P2。冻结 1535 和 261013 的原子图成员、接受姿态、源哈希以及异牙/单向对照；只用已接受偶帧 `0.exr` 生成粗候选，完整奇帧只在候选封存后开启。比较位置几何描述、单帧目标几何配准及独立身份对应。档案纹理初值另列能力上界，不用于无纹理选解。可验证结果须改善完整奇帧留出并保持负例拒绝；不以候选排名、拟合集覆盖或闭合投票单独放行。打包脚本及中间产物只放 `dist/rtlc-p2/prototype/`，不更改运行产品或默认参数。

**固定留出失败归因。** 复核已封存的几何候选和纹理初值对照，在不改门槛、不迁出原整窗样本的前提下，把 261013 的缺覆盖分解为跨视角不可见、观测空缺和可复核的几何不一致。1535 独立检查短跳拟合的留出误差是否能约束牙冠投影的外推；不能把路径一致或局部残差当成标定误差上界。仅使用已有病例；本轮范围是 `dist/rtlc-p2` 的离线证据和规划记录。

- **261013 无纹理候选变好，验边仍失败。** 候选只使用已接受偶帧 `0.exr` 的局部起伏和 XYZ，纹理仅在封存后衡量原 174 个身份对应。跨窗 P95 为 15.091→1.429 mm，首窗/返回窗的窗内 P95 为 1.602→0.473 / 2.601→1.456 mm。原全窗合并体素双向覆盖从 34.77%/36.26% 到 **52.04%/54.50%**；固定每源样本为 57.11%/57.22%。拟合窗双向覆盖仅 62.89%/63.74%，低于原 75% 门槛，即使正反方向差仅 0.099°/0.035 mm、两个方向均有六个可观测自由度，仍拒绝。几何起伏也出现同形错位，不能用局部验边分数单独判断牙面身份。原相似异牙、单向对照保持拒绝；它们复用冻结结果。归档纹理候选照跑对照时全窗 52.11%/54.38%，同 174 点 P95 1.446 mm；1535 同法覆盖 90.87%/67.43% 且无有效修正。`prototype/local-even-network/{261013-relief-cross-sealed,261013-relief-fixed-holdout}.json` 分别与复跑字节一致，SHA256 `8d0726c5b8359a594f9da12ffb8aa1b71a91ba2be4e9c711064baf29da2c116f` / `23f3e9f4f98d2678f9c47d8dd4eb299b7620a034fda994f9fdca0b7334a05234`。
- **固定整窗缺覆盖主要符合视野差异。** 用 261013 原奇帧纹理与 XYZ 建立两个按空间分折的离线对照位姿，全覆盖 8 帧、16/28 条边获双折支持，任删一条仍连通；两个分折在各相机的几何中心最多差 0.035 mm、转角最多差 0.941°。保持首→返/返→首原 6124/5915 个每源体素样本，两个分折的近邻覆盖仍约 54.67%/55.03%。同被两个分折恢复的原漏匹配仅 59/132，对达到原 75% 尚需的 1089/1059；两个分折均把 2508/2620（95.73%）和 2377/2537（93.69%）的原漏匹配投在对方所有栅格外。假设每点变换误差最多 0.50 mm，仍有 89.54%/86.40% 留在栅格外。该对照读过奇帧，仅解释覆盖失败；没有独立物理误差界，不能将条件投影或新分母用于原样本放行。`prototype/relief-visibility-independent/{bridge,bridge-margins}.json` 均逐字节复跑，SHA256 `4300e8d9778c6b78653ec5011a0864ea7324a5ff66002e07d59bd9b8e84e8dc1` / `e1e13f42048a35a6351d8453df455b6b9b2c9aa952a4c9d49c4d6071bd44c48c`。
- **1535 时序：有桥接，仍无出界证书。** 每跳重新取样的光流从 2405、2407 到 8 个原中段探针各存两条备选路径；7/8 帧四套投影均名义出界，2386 最小余量 +1.655 mm。2375、2377 未连上；持续可见对照在全部探针仍保有名义入界点。后续按实际边集合复核：16 组晚端与探针对中，边不交叠为 0/16，路径中有公共边，旧 `edgeDisjoint` 字段曾把 max-flow=1 时的备选路径误记为不交叠；持续可见对照的 max-flow=2 路径通过边集合复核。`chronology-error-budget.py` 复算原四档条件界，并数值求解还能保证整冠出界的统一见证误差上限。2386 即使将额外见证误差设为零，2405 的四套最差余量为 −2.266 mm，最好也只有 −1.090 mm；两晚端的所有探针、两种匹配方法均没有可成立的四套全冠误差预算。病例标定 `truth_validation_status=not_evaluated`，标定误差、同源左图回投、分折差或右投影的灵敏度均不能给出物理空间误差界。首试用了左右投影左子矩阵相同的错误假设，被断言拦截；改按病例完整 `P_R` 对左视线求导。`1535-short-return-2370-2418/chronology-error-budget-r{2,3}.json` 退出 0、字节一致，SHA256 `28c64531526c6f593e2bf9a9117a8f5d411cd82725906c586c70a9a5fa1276cf`；原桥接 r2/r3 SHA256 `3a8bba85d07903e7d175bd96a77cdaae61bafcff9b2cb3b1a59dc3bb7a5a79eb0`。
- **261013 时序：标注与运行证据分开。** 两个已存 legacy 位姿版本都把两个端窗的原有效点完整投出 16/16 个已标注中段画面，最小有符号出界余量分别为 5.697/9.685 mm；同源 4096 无输入法向实际轨迹对前窗为 16/16，对后窗为 0/16。后者不能推出目标牙仍可见，只说明整云出界结论依赖位姿假设。中段后牙/两端前牙的原图是有用离线标注，旧轨迹和台扫标称精度都不能给独立的跨时间误差界。`261013-native-support4096/chronology-archive-audit-r{1,2}.json` 两次一致，SHA256 `6e888e97a65ee33b25c025054114fbd815706469fa780294422a2445b4e66557`。
- **定量排除「再换一个跨段初值就能解决」。** 固定 174 个同牙对应和已封存的窗内位姿，计算两窗内各对相同见证的距离差。29 组无共用见证的距离矛盾均大于 0.9 mm，每组至少有一个点不能被同一跨窗刚体同时对齐；由此得到两种候选的固定留出 P95 下界均为 0.759 mm，不依赖求解器或跨段初值。225/231 的个别帧对平均偏移为 1.22–1.45 mm，去各自偏移后的 P95 仅 0.166–0.215 mm，说明除了视野分母，还需检验留出相机的窗内位姿。1535 无局部修正的固定留出下界 0.780 mm，单向对照修正后反而只有 0.272 mm；低残差不证明重访。`prototype/heldout-rigidity-comparison/report.json` 两次独立复跑 SHA256 `c336f32d0ba72a5403b351d40bc66f4f9c2d2e22dbb1b9eb4ef655de912a478a`。该下界仅适用于已封存的局部位姿和固定留出，不是物理误差界。
- **放行决定。** Release `TrackingV3ContractTest --group all` 退出 0。以上对照未读取源法向、没有改变原回放接受序列或产品逻辑；P2 仍拒绝，未发回环因子。新一轮在未参与本轮选解的已有病例/分段上预登记共同视野估计，留出完整相机或相机对，以不相交的 XYZ 局部锚独立定位，复核封存的跨窗测量能否同时预测至少两条分散支持路径。分别报告原整窗覆盖、共同可观测范围、两侧支持分布和不确定位姿下的下界；不能用候选自身的配准挑掉不匹配点。优先复用完整牙弓固定参考和已有病例标定，若仍无可复核的误差界，保留时序未知。只有独立同牙验边、实测离开再返回以及两类负例拒绝同时成立才推进 P3。端到端预算仍待证。

**整帧视角交叉检验预登记。** 仅 P2、不改产品。261013 的跨窗测量保持现有偶帧几何封存；每个原奇帧按源 ID 固定两个最近同窗偶帧为互不相交的相机锚，奇帧栅格分给两路拟合及两路留出，只有两路可观测、各自通过原几何条件且在同一相机坐标一致时才输出局部位姿用于独立跨窗预测。任何失败记未知；对照仍报告原全部留出和 75% 门槛。该交叉检验已知使用过 261013 训练方向，仅作机制诊断。另选有病例标定的旧归档先封存正例标签和帧范围，再运行无输入法向的原生回放。1535 独立尝试固定台扫参照，不复用 V3 世界位姿选中段视角。实验文件放 `dist/rtlc-p2`，记录有效支持、错配和复跑哈希。

- **261013 独立定局部相机位姿后，原跨窗测量能传递到同牙见证。** 按固定 8 px 栅格封存两路纯 XYZ 局部拟合，在未用像素检查正反覆盖、P95、六自由度和互相预测。原 8/8 奇帧均有两路支持，最大两路差 0.305°/0.029 mm，交叉预测最差双向覆盖 84.97%、最高 P95 0.404 mm。保持原跨窗变换不动，复用逐对像素哈希一致的 174 个同牙对应，P95 **1.429→0.352 mm**；其中两端像素均未参与局部拟合的 48 点 P95 0.354 mm。原 225/231 相关高误差帧对从 1.286–1.475 降至 0.306–0.402 mm。原整窗合并体素覆盖仍为 **55.23%/52.71%**，原逐源固定体素覆盖 57.19%/56.35%，均不改 P2 原判。除 48 点的附加对照外，整窗评分包含做过同窗局部定位的奇帧像素，只作诊断；不作为未接触样本的放行证据。`prototype/heldout-two-anchor/general-{fit,score,identity}-r{1,2}.json` 各两次字节一致，SHA256 `8ac3b71e95ee41f24a6c22aded63d689d66a8e7858eb1fb80ae0b3d07e65ec37` / `9a01c2cdbe0d73cff0c6faef3d213c9b6db044f3cbbee704f9418d15533f39f9` / `bc5712a649dcf923b74e2caa96b16f32ba09c33c3c4c9cd90b791456a5af9747`。
- **盲评和负例。** 同一封存跨窗测量覆盖首/返两个方向的全部 16 对视角和 502,933/491,143 个正深度原始点，不因位姿未知删除样本。以旧局部插值为对照，在原逐源固定体素分母上，两组对侧视角同时支持 35.12%→33.96% / 31.14%→29.60%；一侧支持而另侧出现名义冲突的体素由 180→35 / 89→22。名义投影分桶与位姿共用假设，不能当物理出界证书。缺 225/231 位姿的夹具保留 3,090 个未知源体素。`prototype/blind-cross-view/general-report-r{1,2}.json` SHA256 `77c3d86f9b1618d1870fea20c69839f31f5fdd326310e2d21cc8dcfc34507f15`。同一局部方法在相似异牙 7/7、单向 8/8 也能定相机位姿；保持各自独立封存跨窗测量，两对照仍以原全窗 **24.11%/14.14%** 和 **50.37%/45.39%** 拒绝。1535 只有 5/8 奇帧获双锚支持，2371、2373、2377 记未知，未计算删帧后的整窗分数。`1535`、`distinct`、`one-way` 的 fit/score 也分别字节复现，三个 `*-score-r1.json` SHA256 `6a5b88e91458a8f402b1b9dd65c86fadeac2bb4fb6d3281340430a1c9922c86c` / `7ceea7350da8f2fed9671ee30a12d576cc14f2239e8f2546212e718015fb0acb` / `515a434667c90125151c682799c3ca57103498ebfdc47b13834d87b0ea2e7b9b`。
- **1535 固定台扫给出时序佐证。** 以已有同牙弓台扫为固定参照，按病例 `P_L` 用 XYZ 原始栅格分折分别拟合，不使用 V3 世界位姿。四个端点 2375/2377/2405/2407 都在盲搜中稳定定位；端点拟合避开原牙冠 ROI 及 9 px 邻域，未参与拟合的整冠首交点射线 P95 0.117–0.164 mm。持续可见对照 614/634/654 也能定位，两个端点原云投到 634 时均未出界。中段全局盲搜、近层裁剪与按接触面重新播种均失败；改将原封存的 16 个局部光流提案仅作起点（路径可能共边），用一组中段 XYZ 栅格拟合台扫、按拟合折选优，再评分另一折。2386–2393 未裁点射线 P95 0.175–0.285 mm、至少 97.0% 在 0.45 mm 内；255/256 个局部求精结果回到所选解 0.05 mm P95 范围内。原两端牙冠在 2386–2390 的 16 个端点/分折组合中均名义出界，每帧最小余量分别 +1.139/+1.165/+0.641/+0.374/+0.073 mm。剔除所有可能与初值重复的像素后，留出支持仍为 96.97–98.69%。此复核用不同测量参照，支持离线标注；原光流初值与台扫拟合仍可能有观测相关性，无法给出已标定的物理误差上界。`1535-fixed-reference-probe/bridge-seeded-bench-r{1,2}.json` 两次字节一致，SHA256 `6f6eb70d19a741c3bbd3a6b8bda96b3a438d9a36f6065f2faf2910d2d87a7a62`；`seed-overlap-audit.json` SHA256 `97707f1f6d6d2f501c9d43e675393df6c279776124fd52f611b31cece7bb9d28`。
- **预先封存的 260715 旧模型能形成完整返回窗。** `D:/Data/output260715_sharp_mach6_01/Upper` 先固定 200–263 连续帧、200–207 ↔ 256–263 的原图对应和 244/248 中段离开标注，再读回放结果。病例标定 SHA256 `cf7aa9b9e2f9c3d225295ffbccb804cd3d57ba52662bdc8992157900e4eca512` 相符，真值未评估，归档按 `P_L` 自投影最大逐帧 P95 5.487 px，不能解释为物理误差界。原离线 2000 精配准取样读/送 64/64，接受/世界位姿 38，返回窗仅 1/8；同 EXE/DLL、同源帧和清单，仅套用已有离线 4096 取样后接受/世界位姿 **63**，62 个非起扫读回，仅源 237 拒绝，两个封存端窗均为 8/8，全部 4+4 奇帧可用。两次均 0 输入/保留法向帧、退出 0；未调整任何验证阈值。仅为相同病例的原生前端 A/B，暂无端到端预算和体内病例证据。`prototype/reserve-260715/sealed-reserve-label.json` SHA256 `f6c223d9bbde0f9aece1018faa7914cde7306f4feb3934ee27cbc9a5f1720f4c`，两份 `native-replay.json` SHA256 `a4a6a972ec5f6778113d6d273d8fea0e0f86c85ebeb49fd510f254986f2f17f3` / `d854f0d5a2a754b44a5394f1d9cd35d28131bed4ca4a2b81404c31c37ed966e6`。
- **260715 原生分窗实际 0/13 通过。** `SlamSample --revisit-submaps` 退出 0，对 63 个原生接受观测生成 9 子图。237 失跟令 238 重新起窗，原生返回候选是 200–207 ↔ 254–261，262–263 成为不可验证短尾。该候选粗召回第一（81.85%），全奇帧覆盖 38.36%/43.71%，双向拟合差 11.612°/2.729 mm，拒绝且无变换或信息矩阵输出；中间连续可见的 0↔3、0↔4、1↔4 同样拒绝，其他候选是 8 弱方向和 1 个未进前列。原生分窗结果未包含预登记的精确 200–207 ↔ 256–263；快照和回放接受集不因此重写。`prototype/reserve-260715-support4096/submaps.json` SHA256 `c615b7a016e4435e5e6a97cdfadf4cc1db08cab97d6d11b9fc310522bc65111a`。
- **260715 预登记精确窗口也未通过。** 额外离线视图仅引用同一原生回放的 24 条原行，不改源 ID、位姿或提交序号；预先锁定 200–207、244–251（包含两个离开探针）、256–263。仍使用同一本体和验边门槛，精确 0↔2 粗召回第一（83.06%），整奇帧 1,059/2,908 和 923/1,986，覆盖 **36.42% / 46.48%**、匹配 P95 0.463/0.455 mm，正反差 **10.630° / 2.699 mm**，六个可观测方向。两条候选均拒绝，无变换/信息矩阵输出；原生分窗偏移不能解释失败。该派生视图不承担全程召回或时序验收。`prototype/reserve-260715-support4096/fixed-three-window-audit/submaps.json` SHA256 `ce8775e7d27ca7440f10b12b140f6ab7780d3a631fbdae9162fcc4bb017e4689`。
- **阶段决定。** Release `TrackingV3ContractTest --group graph-optimization` 与 `git diff --check` 通过；未启用任何新产品路径。下次先在 260715 已封存精确窗仅用偶帧定位正反配准的分歧，试同窗双锚和已验证的几何初值；不在 260715 奇帧上挑选方案，并保持两类负例及原全窗门槛。1535 已改善离开时序的离线证据，仍需不依赖失败候选的运行时证据或可复核物理误差界。阶段保持 P2；没有生成可入图回环因子，端到端预算待证。

**260715 几何测量复核预登记。** 只做 P2。以原 4096 无源法向全回放和已封存的 200–207 ↔ 256–263 精确窗为依据。偶帧只读 `0.exr`；局部用同窗偶帧成对测量，先检查冗余和原位姿闭合约束，再固定本地位姿。跨窗粗候选限定原预测、原诊断测量、固定六组偶帧对的三维局部起伏和现有 FPFH；按两组不共用偶帧的相互预测及完整拟合指标排序，两个方向、完整原门槛同时报告。密封所有候选和排序后才打开完整奇帧；同法复测原异牙、单向对照。标定栅格误差单独审计，不用猜测的像素修正建立跨窗测量；无可靠时序上界仍记待证。仅新增 `dist/rtlc-p2` 诊断与规划记录。

- **位姿和方向排除。** 对照 200/202/204/206 和 256/258/260/262 偶帧的原始纹理/XYZ 双向对应（只作独立审计）。原生初值严格等于原世界位姿 `W200^-1 W256`，原窗成员与各自原始世界位姿复合一致；原生内部对逆向求精正确取逆，报告只导出中点。跨窗独立同牙对应按单对刚体评分 P95 0.175 mm，原生初值为 8.072 mm，原生诊断中点为 6.941 mm。两窗内原生位姿 P95 1.827/1.539 mm，独立单对 0.195/0.167 mm。用原局部位姿表达 16 组同牙刚体的跨度最多 6.190°/1.789 mm；仅用原始同窗对应定局部锚的离线对照降至 1.408°/0.087 mm。既有 10.630°/2.699 mm 矛盾更符合初值偏离及窗内形变，未发现方向号错误。`reserve-260715-support4096/even-direction-audit/report{,-repeat}.json` 两次字节一致，SHA256 `4cd986e255c66eb53b5f6380dfcdcfcd74a0986f31a7d15a564ad4ef1c0b5791`。
- **栅格偏差不能统一校正。** 原 5.487 px 来自全段 237 的已有审计记录，本轮不读该图。八个锁定偶帧 `P_L` 自投影 P95 4.004–5.030 px，17.55–49.51% 超 1 px，偏差含两个轴的正负且有大量近零模式。200 的 (300,170) 点与偏移后 (295,175) 保存完全相同 XYZ；260 有映到距离 3.564 mm 的另一表面的点。相同种子和独立像素评分的 12 个窗内帧对，显式 XYZ 达到 4/12，名义投影 2/12，按目标像素自洽筛选后 1/12。不能因投影分桶把未知转成物理离开。`prototype/260715-even-raster/report.json` 与复测字节一致，SHA256 `40f5b9609657c7925636f1f594198bb0eb1a4a238eff77fdcdc407cffc77fa50`。
- **260715 同牙身份强，物理时序仍待证。** 仅 8 个偶帧端点与 244/248 中段。16/16 跨窗原始帧对有可信冠面匹配，14/16 通过双折空间复核；未参与拟合的冠内 372/377 点在 0.45 mm 内（跨帧对不去重）。原图支持中段离开标注，但放大屏蔽冠面后，端点到 244/248 的 16 个短对均缺足够证据；旧轨迹也缺这些中段及返回起始位姿。原生接受轨迹不能让两端冠区都在中段完整出界。260715 未找到来源可绑定的独立固定台扫，未套用 1535 参考。`260715-allowed-chronology/report-r{1,2}.json` 两次字节一致，SHA256 `7861b01506a3a56b73bd6af1132e3b347fdb028541a558ac4b790c66a2c05c2f`。
- **仅偶帧建立跨窗候选与负例。** 260715 的原严版局部网只能接纳 2/6、3/6，均无冗余连通；200、262 多个方向只够五自由度。保留该原生窗内姿态的对照，29 个原测量/三维起伏/FPFH 初值分别拟合，最佳封存候选双向拟合覆盖 63.97%/67.58%，自己正反差约 0.204°/0.041 mm，但不共用偶帧的两组相差 1.515°/0.555 mm，没有通过。异牙的全奇帧覆盖在该算法的最强诊断方案可到 55.46%/37.97%，单向最多 50.24%/44.12%，两者均未达原门槛；再次证明只看覆盖增量会偏向错牙。所有三例候选封存各两次字节一致；异牙、单向的完整奇帧评分各两次一致。初试脚本缺右括号，修正后发现两个负例的原生弱边没有报告诊断变换字段，按缺失处理而不是插入替代数据。目录 `prototype/reserve-260715-multiview`。
- **原全部奇帧留出验证。** 偶帧封存候选在不改变留出点或接受序列时，覆盖由原生 36.42%/46.48% 提升到 **54.00%/68.03%**；同一组 1,025 个独立同牙对应的 P95 由 **7.326 降到 2.231 mm**，余下较大偏差主要涉及返回帧 257/259。真实同牙有改善，仍低于原 75% 门槛；不由奇帧反选方案。`prototype/reserve-260715-multiview/260715-{fit,score,identity}-r{2,3}.json` 三对分别字节一致，SHA256 `c1bb0f73e46fa97191cbb40b0240b48db0eeab73fda5fbf442152898ef834f04` / `66945d4a5d20b9d679cecb8a473f6397ab7b482601f0b2f6cfce01aecaa051d4` / `414f8f29686b33992165f33a453fb9433eb8a4634cfff47fbc9163b045318ef7`。
- **联合约束没有补足局部自由度。** 仅堆叠有支持的 XYZ 平面方向，严版下两个窗均 **14/18**，部分可见性诊断均 **15/18**。早窗的弱方向远低于谱门槛，262 帧即使局部覆盖 81.62%、匹配 P95 0.241 mm，仍只有五个方向；不导出位姿。`prototype/260715-local-joint-observability/report{,-repeat}.json` SHA256 `e2869cdacad49b0a14489d0324742b4f72e8a9f82a20105ebece72015036b6c`。
- **阶段决定。** Release `TrackingV3ContractTest --group graph-optimization` 通过。只从拟合集选择额外偶数视角或互补的 XYZ 约束，验证缺失方向是否可恢复；原精确窗、原整组奇帧和两类负例不动。260715 的物理离开待证，1535 的台扫仍只提供较强的离线证据。P2 未放行，无可入图边、无地图写回，不进入 P3。

### 2026-11-24 · RTLC/P2 区分真实视野差异和子图位姿误差

- **260715 辅助偶数视角改善有限。** 只用原生无源法向轨迹元数据提前选定 208/210/218/222 和 240/250/252/254，再读原端点加辅助 16 帧的 `0.exr`。原门槛下前窗核心方向 **14→14/18**，后窗 **14→15/18**；去掉 254 后新增方向消失，200/262 均未获得直接有效的辅助边，262 仍只有五个方向。诊断不读奇帧或纹理，不重分窗，不导出位姿。两次 `prototype/260715-local-aux-observability/report{,-repeat}.json` 字节相同，SHA256 `3dee04a9bf0b2f001a2f81b806533a91e9707ecb6a37ba2ca6dbde807efb0a86`。
- **纯 XYZ 局部地标暂不能补切向。** 12 个偶帧对各用两个空间分折，内外特征支撑不相交。24 个分折均有竞争假设，只有 **2/24** 的内外独立方向在原 3°/0.35 mm 容差内一致；同两对的另一空间分折又失败，返回窗 **0/12**。260←262 曾达到 80.1%/90.5% 中区覆盖，但独立变换差 13.849°/0.479 mm。不能把地标匹配数或覆盖当作切向正确证据。`prototype/260715-invariant-landmarks/report.json` 复跑 SHA256 `450cf39b9e118869ca9a5ae57b97a0a429b354159589c7fbf5e79b0cbb3a8082`。
- **260715 用未参与跨窗拟合的偶帧检查整云覆盖。** 分别用 200↔256 和 202↔258 的既有独立同牙测量固定跨窗位置；仅用各自窗内同牙测量定位 204/206 与 260/262。两套测量对这些留出帧对的姿态预测，与独立直接对应的点位移 P95 为 **0.119–0.288 mm**，而相同原始 XYZ 在固定 0.50 mm 半径的整组得分仍只有 **51.42%/57.99%** 与 **50.85%/58.32%**，原生预测仅 24.99%/30.38%。本试验独立于跨窗留出、未读奇帧、保留原始 XYZ 分母；说明位姿误差解释了一部分低覆盖，恢复可信位姿也并未让这组视角达到 75%。不是全窗数学上界或物理真值。`prototype/260715-reference-overlap/report-r{1,2}.json` SHA256 `4605b91ac757517f7ae88c01da63538a2691904584508f8b82168fe7708ff999`。
- **1535 用固定台扫分开检查位姿与视野。** 保留 2370–2377 ↔ 2402–2409 原窗和 44 个提交，只打开其中八个偶帧的 `0.exr`；使用已封存的同窗台扫位姿元数据给初值，两组独立像素折分别拟合。方向由台扫测量固定，没有按跨窗覆盖选解；各帧另一折射线 P95 **0.090–0.230 mm**。整组 XYZ 双向从原位姿的 **59.20%/43.36%** 改为 **89.71–89.93%/65.12–65.19%**；只评分未拟合像素仍为 90.86–90.99%/65.79–66.52%。未重评分原奇帧；原生全奇帧结论仍是 90.70%/67.39%，不能只优化位姿来解释反向低覆盖。台扫结果不作为候选或物理误差上界。`prototype/1535-bench-window-overlap/report-r{1,2}.json` SHA256 `77d729865f1585ec443b58c6bab95e37e89b13408c4ffe65e803510997783769`。
- **1535 离开证据增加双目和反例验证。** 固定封存台扫姿态与病例标定时，2386/2387 的观测冠区距双目共同视野至少 **1.139/1.165 mm**，两侧单相机均出界，右侧最近 **0.616/0.729 mm**。扩大到完整校正画布不改变结果；持续可见对照全部 296,960 个投影点仍可见。32 个训练折强制目标重新入镜的可行姿态中，最佳双目反例的中段未拟合射线 P95 **1.387 mm**，封存姿态 **0.175–0.222 mm**；最佳仅右目反例为 0.798 mm。29 次收敛、3 次到迭代上限；这只拒绝已测试的固定标定竞争解，不能用射线残差替代相机、模型及标定的物理误差界。`1535-bench-reentry-profile/{rig,reentry}-r{1,2}.json` 各对字节一致，SHA256 `afc33cccc78c333196c556e4480d215d755995e079bf2e8df81c70087c6e424a` / `350f36f4fd3ef0a617a77e427d96951ace65591794662ef6b94ad5de0ba13520`。
- **验证与放行条件。** Release `SlamSample --revisit-submaps` 复核 1535 的同一冻结输入仍为 44 观测/6 子图、0/6 几何通过，新旧报告 SHA256 同为 `6dfd970e68f7bc7acb9d1b11349588327c993ef11e4deafdae936786af17c98a`；Release `TrackingV3ContractTest --group all` 退出 0。P2 不放行：下一次应预先锁定已有数据中双方观察范围相近的真实返回段和两个负对照，再看全窗留出能否达原门槛；共同可见区诊断继续和全窗一起报告。继续寻找独立的离开证据或可复核物理误差边界。原接受序列、门槛、产品行为不改；无可入图回环因子，P3 未开始。

### 2026-11-24 · RTLC/P2 1535 新返回窗通过整窗几何，时序继续验

- **按看见的牙面和偶帧证据封存，不用验边结果选窗。** 1535 保留新候选 **462–469 ↔ 504–511**，原图可见光滑黑缘牙尖内部在两端，中段 484/486/488/490 主要拍到有沟纹的圆邻牙，边缘可能仍可见。两个完整四偶帧组的 16 个原始视角对均有独立同牙对应，完整两向覆盖中位数 **92.21%/85.25%**，14/16 个对两向均至少 75%，仅作拟合集可行性。504–509 同时是原相似异牙对照的一端，另一端为 550–557；保留该对照，不将其当独立病例。更早的 794–801 ↔ 840–847 候选只有 73.40%/67.64% 且仅 11/16 帧对有可用身份支持，未打开奇帧。新病例标签 `1535-alternate-even-freeze/sealed-alternate-label.json` SHA256 `0253a4972a0bfe9d9d6611de89bb22b962a15afbc60e798e2e5435cb15792e32`。
- **1535 新正例通过原几何门槛。** 同病例标定、源 462–511 连续只读 `0.exr`，使用已有离线 4096 精配准取样配置；50/50 有已接受世界位姿与源 ID，49 个非起扫读回，输入及保留带法向数均为 0，独立点数逐帧一致。原分窗 7 子图，0↔5（502–509）排名 1、覆盖 83.54%/91.25%，另一个几何通过边 1↔5 明确为 `continuous_support`。按封存端点仅建立原提交行的只读视图，不改世界位姿、帧、提交序号或轨迹；0↔2 排名 1，整奇帧 **1,863/2,218（83.99%）/1,803/1,932（93.32%）**，匹配 P95 **0.379/0.330 mm**，方向差 **0.750°/0.133 mm**，六个方向可观测。报告时序仍为 `departure_unproven`，只确认几何。原始回放和精确报告 SHA256 `b1153fb4ce54a61ee688195e384a0b8c9ee21e03d00f45fd81bbf79266e87e13` / `fddb862e2cdc7d5d18e69cc0c8893d967a37b278667b71d27897691256ca8d13`；精确报告复跑字节相同。
- **独立奇帧身份验证支持修正方向。** 固定原生几何结果后，16 个原始奇帧对上共 1,045 个跨端去重的纹理/XYZ 对应（同一处可出现在不同相机对），不按被测位姿选点；整组 P95 **0.823→0.693 mm**，逐帧对单独拟合的样本内参照为 0.215 mm。纹理未参与 P2 候选的求解。剩余局部误差仍明显，不能把该数字当物理精度或牙面校正量。两次 `odd-identity-r{1,2}.json` SHA256 `92977e1cae1f661e52f57238824c535cc471734927465c86cb3c8c64f7c3e79d`。
- **1535 时序与几何分开。** 排除目标扩大区后，32 个端点→中段的原始纹理/XYZ 对没有一对满足两折局部对位合同，不能从零匹配推断离开。同病例固定台扫独立定位 468/488/504，完整留出射线 P95 分别约 0.112、0.451–0.455、0.094 mm。468 标记牙尖在 488 的全部投影出双目视场，最近余量 0.205–0.224 mm；504 标记区仍有 276–288/18,999 个点名义可见。两个相机端点的冠区并不完全相同。这只支持标记区域在中途大部分离开；不能把整个牙面标为已离开，更不能从留出残差推导物理误差上界。台扫和直接见证分别复跑字节相同，SHA256 `6c5aacacdfe7a7f9c016f7997ebc200988f4cbddcc2a4b46ab17c89414d23afd` / `29c2e0a25b55b8640b6f2c0a45ecc7fe250d96318eb1117d435ce5eb5d46673e`。
- **独立备用牙模 2607291521 未通过。** 预封存 328–335 ↔ 370–377，病例标定 SHA256 `6c1c612d258afa259d307172d4d45fd090fe9e962db4e663b7593a37667983a2`。排除目标冠心后，两条上下文路线都支持中段 360/362/364 的目标斑块名义出界；整偶帧拟合集覆盖 75.52%/96.57% 和 75.34%/96.64%。同 50 帧、同标定从默认 34/50（返回 0/8）到离线 4096 的 50/50，均无输入/保留法向；两次都不能产出可信边。4096 原分窗 0/6、预封存精确窗 0/2，正例排名 1，原整奇帧覆盖 **83.59%/62.64%**、方向差 1.428°/0.616 mm。前窗偶帧本地网只有三条相邻边，无第二条复核路线；后窗 6/6，但分组跨窗预测相差约 1.31 mm，未导出新跨窗位姿。`prototype/alternate-case-2607291521/` 中精确原生报告重复 SHA256 `cf557181aa672f6fc2f5aecb08fd45a16c7b0b8f644d4c023bb682dbE72353af`。
- **1550 扩展扫描未找到可封存离开样本。** 只读每 8 个源帧中的 `0.exr`、`2.png`，285 帧中用外观粗召回筛查 1,881 条非邻居候选；35 对通过偶帧身份拟合及交叉检查。其中 1584↔1616、32↔64、1504↔1536 三对在拟合集两向最小覆盖均过 75%，但未发现肯定离开：32↔64 的 15 个中间偶帧中 14 个有同一组原始三视图身份见证；另外两对的联系点虽时有不足，原图仍反复显示同一局部轮廓。没有把缺匹配当离开，也没有打开奇帧。最初脚本将 NumPy 整数送入 JSON 失败，改为标准整数并先完成序列化再新建报告；已有草稿不参与。筛查和路线上两次报告各字节相同，SHA256 `c23584ff8f8f8dff8fd29c2e4413e2883fb1c400d37b74ecb4df6f34c3bb7ff4` / `19f4c1a53e43b8943ca96537fd8f4beb91a5548da75d965bc8a5e5551b51e85f`。
- **默认精配准同样通过 1535 新正例的几何。** 2000 取样原配置不带额外初值、不改门槛，连续 50/50 接受并逐帧点数对账，输入/存储法向仍为零。原分窗 2/6 几何通过，精确 1/1 的整奇帧覆盖 **83.23%/94.02%**，匹配 P95 0.332/0.313 mm、0.880°/0.106 mm、六方向，仍为 `departure_unproven`。不能将这个成功归因于 4096 默认化。默认精确报告 SHA256 `d3de198cab076c0f2bbfea8adadd4e1e4a4bbae4af3fc05e5d0cbde5384d0329`。
- **同配置负例新回放。** 以 4096 同一离线配置连续重跑 1535 502–557（相似异牙，54/56 提交）和 260901 24–79（无回环，56/56），两组均 0 输入/保留法向，几何各 **0/10**；不因扫描复跑改变旧控制口径。两个报告 SHA256 `38fcd9291a063edf9c7f34bf2a12c51b9e9a60dbfa4224a61b1035c15226342b` / `aed19eab20021869c5eb77820c62f75c4586be3244b5b87aac5dd25c836a34bf`。
- **先锁两端共同牙尖，再检查中段。** 在固定台扫坐标中只用 468/504 的端点建立最多 0.15 mm 的双向互惠 XYZ 对，应保存两侧点而不是取平均。四组端点分折有 5,484–6,002 对；每组用两个独立像素折的中段位姿评分。只有已探索的 488 在八个组合下均完全名义出双目视场，最小余量为 **0.205 mm**；三个新探针 484/486/490 仍有部分点在视场内，支持逐步离开、回到视野的过程，未独立复现完全出界。共同样本只用于时序诊断，原全奇帧几何分母不变。病例标定与归档 `calibParams4号机11071025.yml` 字节相同，内附 `H0_no_scan_head → H1_installed_scan_head` 光学合同，但未给出支撑 0.205 mm 判定的综合物理误差界。封存及复跑 SHA256 分别 `6493ed5ddfb694b3214a7ce6167124c170123076383b121b2eee793e565c0ba5` / `9d52f07bdfd7326b77589034b40744d762f34e00b92b9c50c72d4cdf52df4d2d`。
- **不依赖台扫的时序试验仍无法判定。** 对新 1535 窗只开封存的 12 张偶帧 XYZ。原位姿与两种仅用于离线灵敏度的端点修正组合共 96 组，均无可靠的遮挡前景；三种组合分别出现 26/32、26/32、28/32 个名义目标匹配，但中段位姿和身份独立性均未验证，不能作运行时否决或放行。排除目标扩大区后，两折独立 XYZ 验证的端点→中段估计 **0/32** 通过。持续可见的 1535 614/654↔634 控制此前在 16/16 组合均有正的目标支持，说明判据能识别已知持续可见，但缺证时仍必须返回未知。`prototype/1535-alternate-positive-chronology/report.json` SHA256 `f5321d965103f44f86198af5062b09f27f3b15f74d8aaaf4a2d2acd892fcf4a7`。
- **验收状态。** Release `TrackingV3ContractTest --group graph-optimization` 和 `--group all` 退出 0。几何正例、两类负例已实测；还需用本病例证明运行时可从独立邻面/局部观测估计中段，且其测量误差小到能够区分确实离开与持续可见。不能用固定台扫或新回环解作为运行时判据；不生成可入图因子，不写回，不进 P3。

### 2026-11-24 · RTLC/P2 1535 中段独立定姿与孔径反例

- **短步、跳步均不能独立定位中段。** 对已封存 1535 窗只读取偶帧 `0.exr`，排除目标冠，用不同拟合区和不共边路线分别从前后端走到登记中段。按原生轨迹或独立身份提案初始化，短步均仅 7/21，跳步均仅 2/14 个唯一边通过；没有一条完整路线满足局部门槛。封存之后才与独立台扫位姿比较；对 488，原生初值的条件路径在原标记牙冠上相差 **0.290–0.527 mm P95**，已超过 0.205 mm 名义最小出界余量。这是两种估计的差，不能当作物理误差界。`prototype/1535-alt-even-observer-chain/{paths-sealed,post-seal-bench}.json` 均复跑字节一致，SHA256 分别 `1b2e219ecd8b7a6b6275f38e798d640e827f75a001a47d3078c4b0b2b5ff6973` / `f8dd8154c27f4379b137d1c21778f0b20c27d08db668551c433b45981532b921`。
- **固定参照反例的限制。** 八组端点/中段分折，分别将全区或最靠边单点强制移回同一双目孔径；共 64 次已记录求解均收敛并逐点满足约束。三帧可动的全区试验里，即使选择最有利的一次，至少一帧的未裁留出 P95 仍增加 **7.235 mm**；单点重入只需至少一帧增加 **0.102 mm**。最靠边的点名义上离左目右缘 0.205–0.218 mm（固定几何下等价 7.91–8.42 px）。有限反例支持全区重入与固定参照不相容，不能证明边缘点在真实设备中出界。与病例标定同哈希归档的 H1 真值状态为 `not_evaluated`，未找到与装头状态绑定的相对位姿、孔径、源点及参照综合物理误差界。`1535-488-aperture-audit/reentry-r1.json` SHA256 `c5e4f1494b370570f6e49895c6563cf29cdadeee8d79e81fb7831144febf1a7d`，本次未复跑该项。
- **新增九个偶帧探针没有复现完全名义出界。** 470/474/478/480/482/492/494/498/502 的两折台扫定位全部通过固定留出，最差对折支持 98.22%（0.45 mm 内）。各帧均至少有一部分封存共同牙尖落在名义双目视野，488 仍是唯一完全名义出界的已测探针。原扩展画布误把宽高当边界终点；修正为 `[-40,0,424,400]` 后重新运行，两折位姿与名义统计逐项不变，九帧在扩展画布中也都仍有可见点。`prototype/1535-mid-aperture-timecourse/{early,late}-corrected.json` SHA256 分别 `85899dca0fbaee76d17c62a09267ed617ace6c2b6afe55a28daebbbaeed5aff4` / `de82b5672d03a7c67aad3663d463a0cc85a0bda4d0ffebfeca60f1dda6c43fc6`。九个探针只作离线时序诊断，不参与全奇帧几何评分或运行时判定。
- **光流/纹理的双边 XYZ 路线同样断开。** 在原 `prototype/1535-raw-neighbor-chain/report.json` 中复核 25 个偶帧的 `0.exr` 和 `2.png`：47 个局部帧对只用目标外的固定上带，两块不相交的训练像素和第三块验证像素；八个端点到中段的探针均没有合格完整 LK 或独立 SIFT 路线。486↔490 局部边能过两种方法，但绕开了 488；486↔488、488↔490、488↔492 均失败。该诊断无需台扫、原生位姿或闭环变换，但依赖原纹理和双边均有深度；不作为运行时可用证据。报告 SHA256 `e01d3627f346a6b7d862669de96f11d676522f723ee0b309246e3b1c3dc74730`。
- **488 的名义出界对本病例扩展画布不敏感。** 在两端四组共同点、两折封存中段位姿上重算精确的双目凸视域距离；名义域逐项复核原结果，扩展只放宽左侧边界，而最靠边仍是另一侧，八组完全名义出界及 **0.205–0.218 mm** 最小余量均不变。假定位姿和孔径总扰动不超过 0.50 mm 时，仍有 98.68%–98.88% 的封存观测点位于扰动带外；该假设没有实测依据，不能排除少数边缘点。`prototype/1535-mid-aperture-timecourse/488-expanded-canvas.json` SHA256 `9c6309d53aa290ec02e58fad88a4ae0fc3129512e3cbaef0bd20a377af5162d9`。
- **多个邻面联合估计也未能独立定位 488。** 每侧端点各用两组不同的时序观察帧和互斥 24 px 空间训练折，在每组内联合测量局部位姿；先以目标外约束求解，再逐视角评分整块另一折。25 个偶帧只读 `0.exr`，目标排除带用未改原生位姿投出；原生位姿与恒等各作独立初值，无位姿先验、台扫、回环解或输入法向。八组全部未达到独立定位要求；488 最多只有一个单独观察帧合格，预登记要求两个。468 四组均与邻面网络断开，最终捕获半径内最强链接只有 54 个对应，低于 80 门槛。504 三组虽连通，消去其他视角后仅 4–5 个方向可观测；两组 488 聚合覆盖 84.38%/78.90% 和 83.32%/78.36%，不能代替单视角和可观测方向。不同组/初值投到两端原标记区域的差异最大 8.051/5.545 mm P95，远大于名义出界余量。近断开时直接计算舒尔补会丢精度；改成等价的平方根投影，仅重算秩，位姿和留出指标不变。`prototype/1535-joint-observer/report-v2-r{1,2}.json` 两次字节一致，SHA256 `c6308b74db970b862febc04116e67dd2669b8f36e8f6efba6913213659eb73a1`。
- **不要求 488 有深度的 XYZ→图像估计通过像素复核，仍缺三维证据。** 对 484/486/488/490/492/494 六个偶帧的目标外固定区域，用邻帧 XYZ 和 488 原图像素分两折估计，第三折复核。488 的深度、台扫、原生位姿及回环变换都不参加拟合。同病例 492→494 对照的 LK 留出 47/47 像素在 4 px 内，另有 45/45 个独立 XYZ 点在 0.45 mm 内，P95 0.139–0.148 mm；只能印证该对照符合名义像素合同。主试验 486→488、490→488 的留出像素均在 4 px 内，每条却仅有 4 个同时具备有效 XYZ 的留出点，P95 分别 0.431–0.546 / 1.048–1.536 mm。经独立 486↔490 的局部测量比较，两侧在留出邻面上的 P95 差为 **0.454–1.067 mm**，超过 0.205 mm 名义余量。不能使用通过像素重投影的弱三维解补断链，也未证明产品路径有同等图像输入合同。`prototype/1535-488-context-pnp/report{,-repeat}.json` 字节一致，SHA256 `c9ff3b60df16a28271001a5ea8918f29b89e2af11c2f85acea55d3bf1c0c2c73`。
- **不用位姿的同牙直接可见见证。** 封存 17 个偶帧的 `0.exr` 和 `2.png`；要求前端窗、后端窗与探针的 SIFT 关键点双向闭合，两端像素均在固定冠区内，三视角均有原始 XYZ。只比较点间三维距离，不拟合位姿或使用台扫、原生轨迹、回环边。规定至少两组不共享端点源帧的三视角证据；474、478、498、502 达标，已知可见对照 3/4 达标，466 仅有一组合格。488 在 16 种端点组合中虽共有 47 个不受冠区筛选的图像闭合特征，却没有有效的标记冠共同点。直接证据支持部分前后探针仍可看见同一牙尖；方法漏检已知可见点，不能用 488 的未检出反推离开。`prototype/1535-positive-presence/report-r{1,2}.json` 字节一致，SHA256 `5472bbe84480f97fde2e5a7bcb62fc08dfd527cb4c81513870b2758eda162cc5`。
- **归档核对与分流。** 1535 的 2,696 个编号帧目录没有 `SourceImg/L0.bmp`、`R0.bmp` 成对原图。488 与另五个偶帧的 `texture/<ID>.bmp` 解码后和 `2.png` 逐像素相同；当前 DSSI 的保存代码也从同一 `colorMat` 写两份，`3.png` 则是质量图。未找到 488 的独立第二视角，未接触设备。已有 `D:/Data/output2607291521_castModel_01/Upper` 具备 655 帧成对原图及该病例自己的 `calibParams.yml`（SHA256 `6c1c612d258afa259d307172d4d45fd090fe9e962db4e663b7593a37667983a2`），可先复核独立双目时序测量；其 328–377 窗原几何仍失败。`D:/Data/output2608171015_realTeeth/Upper` 有 528 帧成对原图，病例根目录与 Upper 标定同哈希 `85b4e92c68870414317f12da7282612ff60dee3a001fadc90a18174199cc7b97`，可在查清该病例光学合同后预先封存新候选。2607291530 虽有 761 帧成对原图，病例标定未绑定，不合并使用 1521 标定。两项归档计数不是标定精度或正例证据。
- **阶段决定。** 1535 的整奇帧几何、相似异牙和无回环对照不变。短步/跳步、邻面联合估计和单目图像补深均未给出 488 的独立合格三维位姿；固定参照和新的直接可见见证只能补离线标注。`TrackingV3ContractTest --group graph-optimization` 退出 0。继续 `departure_unproven`，不生成可入图因子，不写回，不进 P3。下一步在有原始左右目和配套标定的已有病例上先复核独立深度测量，再用偶帧预先封存新正例和对照，保留原几何门槛及整奇帧留出。

### 2026-11-24 · RTLC/P2 已有双目归档的独立深度与时序

- **1521 的病例像素与左右目约定。** 328/360/362/364/376 五个偶帧独立核对：保持病例 `R_L/R_R` 的装头 y 反射，从原始左右目按其 `KK/Dist/R/P` 校正，不再做额外翻转。归档颜色左绿通道与校正结果的相关性 0.9976–0.9981，归档 XYZ 用 `P_L` 自投影 P95 0.085–0.099 px；右绿通道在 `P_R(XYZ)` 处与左绿相关性 0.898–0.936。以上核对了流、索引及坐标约定；不是实物精度或独立视差真值。
- **独立恢复同帧视差：单张颜色不稳，分开的历史投影曝光可用。** 用 328/332/358/360/362/364/372/376 八个偶帧，先封存仅从原始左右目匹配的结果，再打开哈希绑定的八张归档 `0.exr` 比较。匹配用固定像素网格和整条极线、左右一致性与次峰检查，未裁剪到归档深度预测附近，不读法向。两组不重叠的曝光分别覆盖归档网格有效点 **68.7%–86.5% / 49.9%–56.1%**；与归档比较的轴向 P95 **0.088–0.207 / 0.091–0.220 mm**，两组在 1,219–1,573 个共有格点上差 **0.107–0.224 mm P95**。只用单张颜色时仅 8.9%–13.2% 覆盖，轴向 P95 29.129–39.227 mm。初次运行在接触病例前被随机纹理夹具的亚像素断言挡住；改用已知 0.25 px 峰值的解析夹具并验证无效行后通过，匹配与验收规则未改。两轮匹配/对账分别字节一致：`prototype/2607291521-depth-measurement/{matches,compare}-r1.json` SHA256 `2cd366acbd3b6925a485efff71fbacd71b99ea1580cd20b7d25e2cdd0c4df0cd` / `c609ae6644bd4c6b9f6bdf84e5e38ad89e744dfab9d4f367cf1aeb51f6de88db`。独立的是曝光或估计方法，光学装置和标定相同，不是物理误差界；投影编码不作为产品输入门槛。
- **只用颜色图双目做跨时段定姿未通过。** 固定 376 端点与 358/360/362/364 中段，目标冠排除，训练和评分的像素邻域互不相交。两端同时可从独立左右目三角化的对应仅 0/0/0/3，严格隔离后为 0/0/0/1，四帧均不可用于时序。相邻 376→374 对照两折留出 23/23、11/11 在 0.45 mm 内；脱离拟合后用哈希绑定的归档 XYZ 比较为 21/21、11/11，P95 0.165/0.151 mm。对照支持局部使用，不能覆盖缺少支撑的中段。 `prototype/2607291521-stereo-temporal/{fit,score}.json` 对应双跑字节相同，SHA256 `de434ea764e6c4cb337e2f4d32fb9155f5c5faec6b2f72291bb4ca764c0e538c` / `40e0710298aef75225ee56129a22673d16218a107c8e2c08704f4501342b6565`。
- **2608171015 均匀抽取的独立入场核对。** 对固定偶帧 0/134/264/398/530 使用同一 1521 匹配规则和 260817 自有标定。归档 XYZ 自投影 P95 0.165–0.324 px。两组曝光只覆盖归档 **9.3%–42.4% / 3.2%–36.0%** 的网格，但对应点 P95 分别 **0.143–0.181 / 0.142–0.211 mm**。这是固定时间网格的入场点检，未选用新候选奇帧，也未验证估计能跨时间跟踪。色图双目不足不能外推为所有结构光测量不足，曝光可恢复局部深度也不能代替整窗覆盖或直接推断离开。 `prototype/2608171015-stereo-intake/{matches,compare}-r1.json` SHA256 `dc4eb5a35783acae4b28e38fb4084760e10b366afcc06414b0ee5f253decef17` / `5392432e39d88f3eb337d46c3518bab69b65516cb6a8d1eb11f4bf17226b5ce7`。
- **1521 的主动曝光改善对照，四个中段仍不足。** 保留同一组纯图像跨帧身份对应和目标外训练范围，在每个对应像素上用两组分开的原始投影曝光重求深度；两帧内分组结果都须相差不超过 0.25 mm，跨验证折的任一左右目像素邻域不重叠。358/360/362/364 最终仅 **3/0/4/6** 条匹配，均未定姿；较弱曝光组在独立性筛选前也只有 6/2/15/13，四帧均不足以分成两个各至少 8 条的支持折。376→328 和 376→374 对照分别得到 27/48 条独立对应，四个分组拟合均通过，目标中心最大差 0.048/0.068 mm。376→328 的归档 XYZ 留出全组 P95 0.138–0.200 mm；374 对照中有一条异常使两组完整留出 P95 1.216–1.242 mm，需与覆盖和匹配内残差同时报告。无物理误差上界，无中段离开判定。初次因 NumPy 整数不能序列化而未出报告，转为内建整数后复跑未改规则。`prototype/2607291521-active-temporal/{fit,score}.json` 均字节复现，SHA256 `793f58c319111734f2db6a5f46145a15df9b891c70cce06b7ba20b8f31b12ce4` / `967da841ae7316099c0dbbac7add48772ca24839eb0a3d73592f1f9080f0bb98`。
- **2608171015 在接触奇帧前封存新回访窗。** 预定的 33 组候选窗口只有 **10–17 ↔ 206–213** 通过两个独立偶帧拟合路线的固定整窗筛查，双向并集覆盖 **84.02%/86.20%**、**83.98%/86.39%**；固定分母逐相机两向均超过 91%。16 对端点偶帧中有 9 对在两折验证及整云筛查均通过。同一椭圆窄沟冠在两端可辨；84/100 和 160/162 看到其他冠区，166 两目照见软组织和暗背景、无可辨牙冠且仍有 8,397 个有效 XYZ 点。166 实际存在，不能与后面 167–171 的缺帧混为一谈。证据支持离线回访标签，未区分物理出界和遮挡，也未验证运行时判据。封存了两端窗、奇帧分母、标注多边形、实际左右目文件哈希和缺帧 127、167–171；封存和偶帧筛查两次字节一致。`prototype/260817-real-teeth-scout/{sealed-reserve-label,windows-r1}.json` SHA256 `5da571abc25e167fe3743b3609f9e893c089eb8a29527efbbc283d1953328afa` / `e45d0d94a4d4d23a36f7f16bdd12958f9d418cd2dabac74968217bfbb8e46759`。
- **1521 两条互不共边的局部路线到不了 364。** 预定相邻路线 376→374→372→370→368→366→364 有 3/6 条边同时通过独立双目及归档 XYZ 留出；跳步路线 376→370→364 首边通过，末边两折只有 2/3 条配对，没有位姿。目标外固定左侧邻面估计，接受轨迹、台扫、奇帧、法向均不参与。`prototype/2607291521-stereo-route/{fit,score}.json` 双跑字节一致，SHA256 `7287267c7e1c28f313a00f10c471a286f9021168513b1f7c6f56f762721b6958` / `5ea10a4f96652bc63968e4d7a9f500e88f4f0679d9932f072c335209a2c7ddc3`。不重复调 1521 路线。
- **260817 默认原生回放先失跟，返回窗未进入验边。** 只读封存范围中实际存在的 198 张 `0.exr`，缺失六个原源 ID 不填、不改号。198/198 送入，逐帧有效 XYZ 数一致，63 个接受/世界位姿（62 个非起扫读回），输入和留存法向皆零。接受 10–63、65–73，74 先触发 LargeJump（已有 1,658 个对应、残差 0.408 mm），后续接受为空；第一次归档缺帧 127 发生在失跟之后。回返 206–213 **0/8**；随后的 ReLOC 报旧 TSDF 有序图像布局不适用于本输入，不能把后续恢复失败当第一次位姿拒绝的原因。默认回放退出 0，`--revisit-submaps` 退出 0、仅接受前缀 9 个子图/0/14 几何通过；**不包含新回访候选**。原生报告/前缀报告 SHA256 `993c589a0c318d03c9a3085c614dab24f3352049655b3f21b6f40d8d8c40296d` / `ae407a1f4ec90b4c577d2844645cf46d28810f6606c9e3a7f1f9da842182d462`。审计脚本初次直接索引拒绝帧未写的 `commitOrdinal`，改按 P1 合同接受字段缺失或为 null 后，重审同一原生报告通过；没有重跑工具来覆盖失败。
- **相邻偶帧 72→74 存在可重复的局部几何。** 两个原始纹理/XYZ 空间折，各自另一折 37/41、32/34 在 0.25 mm 内；目标邻面中心位移 0.963/0.965 mm，整帧覆盖 83.41%/89.64%、83.18%/89.44%。第一折的全体原始特征残差 P95 达 5.176 mm，说明有少量错对应；不能将此两帧观测当 73→74 精确真值或仅凭位移归因。两次 `prototype/260817-real-teeth-scout/first-loss-r{1,2}.json` 字节相同，SHA256 `f960a958465852a5fcc72baf834abf93945065474db2219ec43b0e164fd5d7ad`。
- **4096 点对照改善跟踪长度，未恢复返回窗。** 同 EXE/DLL 和源清单仅改 `trackingV3.fineAligner.maxSourcePoints: 2000→4096`；没有位姿初值、阈值或默认行为变化。198/198 送入，无输入和留存法向，128 次提交/世界位姿，127 个非起扫源 ID 读回，接受区间 10–87、105–126、128–155。74 改为正常提交，88–104 的失跟之后 105 再度提交；156 仍因 LargeJump 拒绝（3,473 个最终对应、0.311 mm），此后无提交，返回窗 **0/8**。复核逐帧有效点数及提交指纹，两配置独立 XYZ 对账文件字节一致。`--revisit-submaps` 仅接受前缀 17 个子图/0/106 几何通过，不含封存回访。原生报告/前缀验边 SHA256 `f093009cdda1c5c4a7f275ff132d84a931cee3705e1d0e1139afbb30506882b1` / `b89d51e03378222d8ea2864564c27a3bed05cf24e2dbaa9e07a62a826eb1d054`，两条命令退出 0。
- **保留真实缺帧和不明确的时间边界。** 现存归档的 0.exr 文件写入时间差，126→128 为 0.144 s，166→172 为 15.749 s；其他相邻 ID 的中位数 0.079 s。不知道采集是否停止，不能用文件时间或不含 166 的历史图位姿补证；166 的真实不同视野仍独立于缺帧存在。归档核对报告复跑字节一致，`prototype/260817-archive-chronology/report.json` SHA256 `7456aa27bad46f1ef8d2e2a5142e8f695ba0e4d2d8c52f5dff2187f6e051d797`。
- **阶段决定。** P2 几何和时序须由同一合格回访同时满足。1535 尚缺独立时序，1521 的中段定位以及整奇帧几何均未通过，260817 原生没有返回观测。下一步在 260817 对 156 位姿拒绝与后续恢复分开取证，并保留封存的原窗、丢帧和判据；不拼接从返回窗独立起扫的轨迹。`TrackingV3ContractTest --group graph-optimization` 退出 0。P2 未放行，无可入图因子，无地图写回、不进 P3。

## 2026-11-24 · RTLC/P2：260817 位姿拒绝与恢复分开追踪

固定 2608171015 的原 198 帧清单、病例标定、4096 对照配置和原验边窗口。先在 Sample 增加按源 ID 可选的精配准诊断，再与未插桩的原生回放对拍。保留逐帧提交和读回的原合同；不注入位姿、不改门槛。另核对首次拒绝前后与远端返回窗的独立观测。

- **独立偶帧复核。** 只用 150–162 七个偶帧的 `0.exr` 与已提交偶帧上下文，154→156 的独立空间折整云覆盖 64.5%–65.0% / 72.9%–74.7%，候选跨折点误差 P95 可达 0.560 mm，不能据约 1.5–1.9 mm 的条件位移断言真实跨帧运动。合用 150/152/154 查询 156 虽有 4/4 组达到六个方向，但反向覆盖只有 58.4%–61.0%，独立观察不足；156→158 共视率在两向分别低于 1.3%/0.8%，是另一个后续退化。对应 `prototype/260817-loss-xyz/v2-r{1,2}.json` 字节相同，SHA256 `ea60a8066a03560da45ebba362b8b81b2c55349e18c302c6ae35c1baab53874c`。独立相机纹理/XYZ 复查 154→156 也只有一折可拟合，训练内点 8、另一折 6/7 在 0.45 mm 内；152→156、156→158 同样未过。两次报告同 SHA256 `2208a07ab01224942ae260c7a5090c3259f1b0e1fc2d2f606415d6849943f971`（`prototype/260817-even-loss-pairs/fit-r2.json`）。
- **区分恢复的候选与采纳。** ReLOC 的 mapMesh 由专用旧 TSDF 对已提交场景重放并抽取；该后端先要求有序布局、再要求输入法向。此处失败在构建帧网格和 FCGF 之前。现有 Sample 一次性局部先验仅支持已提交锚之后的 1–2 步，不能拿回访端点当作失跟前的近邻位姿；也不能把外部初值标为已经验过的 FineAlignment。普通连续跟踪对 gap≥8 且相对最近提交超过 8 mm 或 0.15 rad 有陈旧锚拒绝；检索锚不等于最近提交锚。

- **Sample 源 ID 追踪完成并与基线对拍。** `SlamSample --sparse-replay <manifest> <config> <fresh-report> --trace 153,154,155,156,157,158,159,160,166,172,205,206,207,208,209,210,211,212,213`。只在报告追加 `sourceTrace`：精配准初值、精配准输出、调用次序、参考/先验、残差/支持，及流水线最终选择的候选相对上次提交步长、拒绝原因、恢复阶段和提交结果。精配准的返回位姿可以退回初值，须与流水线选中的候选分开看。报告去掉该字段后与原 4096 报告逐键、逐帧完全相同：198/198 送入，128 次提交和世界位姿，127 个非起扫源 ID 读回，送入及留存法向皆零，206–213 提交 0/8。缺失源 ID 167 的追踪请求恰按预期退出 2、无报告。正常回放退出 0；`native-support4096/source-trace/trace-r1.json` SHA256 `7b384dbb1a39ae07c11f34d3a59f132e2e59c0bbd22442fc6c1705cbbf963be2`，对拍结果在同目录 `trace-summary.txt`。
- **156 的大步来自被选中的内部 ICP 候选。** 实际锚为 155；先验为 SurfaceCentroid，参考为 ProjectiveMapAssociation。精配准结果退回初值、零轮有效更新，相对锚 0.418 mm；流水线选中的另一内部 ICP 候选为 8.211 mm / 0.0900 rad，候选步长并非初值步长。先验/候选都没有成为提交位姿；primary、pre-ReLOC、最终均为 LargeJump，155→156 的 gap=1 排除了 gap≥8 的陈旧锚分支，且未调用 ReLOC。157 骤降至 14,687 个有效点后先报 HighResidual。回访窗 206–213 则全部在 ReLOC 的 MapMesh 阶段失败，八帧均零恢复候选；206 的 `projectionSuccess=0` 且 FCGF raw stage 为 `notRun`。独立偶帧观测不足以把任一 156 候选认证成真实位姿。
- **盲召回对照。** 固定 32 个已提交历史锚点、覆盖全部 27 个失跟后偶帧查询；按整云 PCA 的 24 个刚体轴向和点到点支持排序，仅精化前四历史帧，不读奇帧、法向或回访标签。两次 14.672/14.547 s 字节相同。封存后才对照身份：206/208/210/212 对正确 10–17 历史块最好的历史锚点粗排分别 13/21/18/14，均在前四截断前被淘汰；被精化错窗覆盖最高只有 57.58%/54.33%/60.25%/51.83%（各查询最高双向最小覆盖），不能提供可靠恢复初值。非标注的 200→38 两向 83.75%/82.33% 且身份未知，不能把拟合集覆盖直接当作接受证据。独立封存几何在揭盲后推算返回帧相对 155 的距离 44.9–50.2 mm、旋转 0.490–0.554 rad，仅用于解释旧连续跟踪的陈旧锚限制，不是原生校验结果或物理误差界。无提交。路径 `prototype/260817-blind-xyz-pca/{plan,hypotheses-r1,hypotheses-r2,score}.json`，提案/评分 SHA256 `255784b09252f0aeeca727a5cd379ed1437ec3b79b212df818bb2a7424944d97` / `cdf844e1b5df650d45d25d29052aff4afbb6f70d799de71a2991e18e7d0dfe7c`。
- **阶段决定。** Release `SlamSample`、`TrackingV3ContractTest` 构建，`TrackingV3ContractTest --group all` 和 `git diff --check` 均退出 0。停止调整整云 PCA 排名或放宽连续跟踪限制。下一次先测刚体不变局部 XYZ 距离特征，封存召回后对照独立全奇帧、相似异牙和无回环，再决定是否接真实精配准和校验；检索锚与实际最后提交锚分开，评估不接写回。P2 无可入图因子，不进入 P3，未改默认/发布行为或部署 DSSI。

## 2026-11-24 · RTLC/P2：局部距离盲召回与原生验边隔离

保持 260817 原来的 32 个历史偶帧、27 个失跟后偶帧、封存 4+4 奇帧分母与真实缺帧。以局部刚体不变距离测盲召回；查候选与原生验边的坐标换算和帧归属，使用现有两类已标注负例。仅 Sample 可传入已封存候选，原 RT 对照、精配准和放行判据保留，拒绝以未提交帧或独立起扫轨迹冒充原世界姿态。

- **局部刚体不变召回。** 同前 32 个已提交历史锚点与全部 27 个失跟后偶帧，只用 `0.exr` 的局部多尺度距离和协方差特征值、不构造法向；用三角边长一致性提议和点到点精化。两次 23.453/24.375 s，候选字节一致。封存后揭盲，206/208/210/212 的正确历史块 10–17 均第 1（此前整帧 PCA 粗排 13/21/18/14），拟合集双向较低覆盖 71.50%/89.50%/88.17%/89.50%。206 的固定首候选不改选。200→38 等只有拟合支持，未经独立身份验证。生成报告 `prototype/260817-blind-xyz-local/hypotheses-r1.json` SHA256 `9a9aa7c69a282ffe73e5e2c0a262b3dc2079794a10c6af1916581ce47893c441`；独立排序审计 `score-r1.json` SHA256 `dc8ed19f92409816715f6771e3d0d82fb777fcbbf305005bad73c282865f52de`。耗时仅是离线探针，不是产品时延。
- **正确召回不等于可恢复位姿。** 两端各自用独立偶帧折求局部变换，6/6 对合格。固定四个盲提案换算到同一坐标后，最大相差 11.526°／目标中心 1.397 mm、原 206 观测位移差 P95 2.442 mm，超过原 3°／0.35 mm 一致性阈值；206 盲提案对两条独立归档纹理/XYZ 几何路线约差 10.4°–10.6°／1.02–1.06 mm。去掉 206 也仍有 0.615 mm 的同目标分歧。两个预封存偶帧锚对各奇帧仅用 2.png 像素做独立 PnP；16 对中较弱分折最多 7 个对应、低于 8，八个原奇帧的独立局部位姿仍未知。未开奇帧 XYZ，未替换 4+4 分母。`score-{gauge,pnp,transport}-r1.json` 和各自复跑字节一致；位姿对照 `score-transport-r1.json` SHA256 `f1aa340531480882aa5415ce750aa98c19d3c9e776d4e2e969af6f66e1cc7aee`。这些差值表示测法不一致，不是实际动态误差或物理误差界。
- **局部后缀能跟踪。** 原病例标定和 4096 配置，从最早存活的缺帧后源 172 独立起扫，固定 172–212 的 21 个偶帧全提交，20 个非起扫源 ID 读回，输入和留存法向皆零，206/208/210/212 均提交。独立 gauge 的 `prototype/260817-return-local-suffix/local-even-report.json` SHA256 `f17d8ca2ff84dcf8ac6dc944d05e26affb7b1ca88a30f2e16acc42f8a5978ac7`；原连续回放仍保持 206–213 0/8。未将该后缀与旧地图拼接或用于奇帧独立定姿。
- **原生验边接入封存候选。** `SlamSample --revisit-submaps <frozen-scan.json> <fresh-report.json> [proposals.json]`。新增文件绑定冻结清单 SHA256，限定 1 MiB／512 行、偶数源 ID、每查询排名 1–4、去重和合法刚体。候选从生产者的两相机坐标转到各自已提交子图，初值只给双向精配；旧预测 RT 仍单独给原留出基线与时序。两源必须是真实提交且都属于拟合集；回访当前帧缺席时明确拒绝，不能用候选生成原世界位姿。新版默认命令与旧报告字节一致，SHA256 `b89d51e03378222d8ea2864564c27a3bed05cf24e2dbaa9e07a62a826eb1d054`；9 个非法清单退出 8 且无报告。Release 两目标构建和 `TrackingV3ContractTest --group all` 退出 0；新增合同覆盖非首帧相机坐标换算、保持原基线、误用留出帧和缺提交拒绝。
- **同方法负控与原生缺位姿拒绝。** 同一局部距离方法和预算，只从各病例冻结拟合集的历史成员生成候选。1535 两端相似异牙的查询 552/554/556 对标注历史块排 2/3/2，整批原生几何 **0/10**；260901 无回环的查询 72/74/76/78 对固定首块排 1/2/1/1，整批 **0/15**。两个类别主要由方向分歧、整留出不足和弱方向拒绝。260817 的 15 个合乎导出拟合分工的盲提案全部 `missing_accepted_observation`，已提交前缀仍 128，候选不产生测量。目录 `prototype/local-xyz-native-proposals`；三份 `{distinct,one-way,current-missing}-native-r1.json` SHA256 `f7ba55b0e3d5ff590b065d913caabc1de733d7d44ec57ee9e461e38fa707cad8` / `a6b21f7af3287a95bf050a5477c4241e9322c43b96637e3893a83bc7692540fb` / `6eb8174924b4db39a754007c5b98da0d24d98289796a400bf93f8f54e5d0a8a3`。拟合提案各复跑字节一致；这些是预登记对照的拒绝结果，不代表总体误接率。

- **1535 正向对拍。** 已冻结的 462–469 ↔ 504–511 同一次无输入法向已提交局部 RT，候选只看八个拟合偶帧。四个不同初值经 Sample 均通过同一对短子图的固定整奇帧几何（覆盖 83.99% / 93.32%–93.79%，匹配 P95 0.366–0.380 / 0.314–0.330 mm）。它们重复测量同一批观测，不能当四条独立边；中段 484–491 仍是 `departure_unproven`。固定输入 `1535-alternate-even-freeze/native-support4096/frozen-exact-view.json`；`prototype/local-xyz-native-proposals/plan-comparator.json` 与同目录 `comparator-{fit,proposals,native}-r{1,2}.json`。候选与原生报告两次各字节一致，SHA256 `a57e1d0d9054dd5a175253a3d476eedbc74be5f17fe7bd2dcb71d1bd7dab5d20` / `35a880ef2bd2e51850c5ba0f7177689b60473fee61d686aa5f5140ea96d8ee85`。
- **下一步与阶段决定。** 先为同一 260817 窗预封存跨窗多相机联合测量，用不共享拟合观察的偶帧比较位姿稳定性；奇帧仍固定全窗且需独立支持，否则保持待证。有合格初值后才在隔离的 Sample 恢复诊断里验证连续 confirmed 观察、缺提交处理和旧坐标续接；不把另起后缀拼入原轨迹、不放宽验证阈值。1535 时序与 260817 原生重访均未达到 P2 放行，不生成因子，不进 P3、不写回，不部署 DSSI。`git diff --check` 退出 0。

## 2026-11-24 · RTLC/P2：260817 不共帧偶帧测量与离开见证

在封存的 10–17 ↔ 206–213 窗分别用不共享拟合相机的两组偶帧测量，原整奇帧分母和产品门槛保留。并尝试在早于持续失跟的 84 用两条不共中间帧的原始观测路线验证名义视域；末段丢帧及 166 的观测不用于积分时序。实验离线、不提供运行时位姿或开放产品行为。

- **偶帧联合点到点拟合。** A：10/14 ↔ 206/210；B：12/16 ↔ 208/212。两组拟合帧不重合，但 B 的盲初值用历史 14，同侧坐标基准也共享观测，不能当成完全独立。两组对方整窗的双向体素覆盖 A→B **85.47%/84.66%**、B→A **87.19%/86.94%**，P95 为 0.422/0.411 和 0.340/0.314 mm；两组位姿仍差 **4.177°/0.557 mm**，超过原 **3°/0.35 mm**。固定 0.50 mm 半径再追加最多 40 步，B 在 18 步收敛，A 到上限仍未收敛，差为 **3.656°/0.495 mm**，仍拒。`prototype/260817-even-multiview/{score,continue-score}-r1.json` 各与复跑字节一致，SHA256 `fb2a821afabb5a3480cc1a6c26401c451f7d45167a49ed93fb869233a44ea268` / `cf0469b48a455a46a7be9518c4a18580cd53bb9afa02b118ec6d9695700849fb`。
- **全奇帧局部定姿只完成 6/8。** 两组锚不共偶帧，只读奇帧 `2.png` 与偶帧 XYZ。返回侧四帧均通过，早端 15/17 缺逐视图 75% 支持。封存的分步光流补到 17 的四组求解，只有 1/4 通过全部逐视图门槛；15 为 0/4。没有读取奇帧 XYZ 或重算分母，不报告整奇帧几何通过。`prototype/260817-odd-multianchor/{report,chain}-r1.json` 各与复跑字节一致，SHA256 `d0afa0e9e8d9c8632c2896325344fa87a44a490d107b78db8a18c273270922ee` / `76a9e2d94f02a6191e12f2323a249f66a839cd46f0a15f6d9a593c817718c89c`。
- **原生局部位姿和两折纹理/XYZ 对照。** 两侧分别归一到源 10、206，不作跨会话拼接。原生与两折的全帧点位移差 P95 最大为早端 **0.638 mm**、孤立后缀 **0.934 mm**；纹理两折内部最大 **0.074/0.070 mm**。这是方法差异，不能直接归因为原生误差；后缀 21/21 提交不足以证明局部几何。`prototype/260817-even-multiview/local-gauge-check-r1.json` 复跑字节一致，SHA256 `8552e326a7d76ea7e16eb7c13ed3aca3654d6e0a4082566e38c29c045e126316`。
- **失跟前 84 离开见证不足。** 不共中间相机的两条固定偶帧路径各通过 **10/18、11/18** 局部边，未获得独立中段位姿，未计算 84 出界。166 的实采不同视野仍只支持离线标注，缺物理孔径误差和运行时时序证据。`prototype/260817-preloss-departure/report-r1.json` 复跑字节一致，SHA256 `8ea9d834cd83ed19737605509b4cebcfac400853f8d13c4f8ce15192030961b7`。
- **阶段决定。** 停止增加同一 ICP 的迭代预算。只在目标局部平面有充分支持时，预封存双向点到面测量复核偶帧；另查本病例 `SourceImg` 是否能独立补 15/17 的定姿。保留全部原奇帧、双向门槛、两类负例和连续回放 128/198、返窗 0/8。只有可靠位姿通过原整奇帧后，才在隔离的 Sample 验证历史真锚下的恢复候选、单独的下一原源 ID 确认，以及账本与地图积分；不能让离线变换直接触发 ReLOC 成功。无可入图因子，P2 未放行。

## 2026-11-24 · RTLC/P2：局部平面稳定偶帧跨段测量，独立奇帧与时序仍待证

- **260817 偶帧测量从不一致变为一致。** 原 A、B、盲初值、同侧坐标基准及验边门槛不动。只给点到面拟合在单帧目标 XYZ 上估计局部平面：0.25 mm 体素，16 个近邻且须满足距离、平面性和两个切向尺度；不读源法向或奇帧、不用跨帧混合平面。逐相机约 **55.69%–68.77%** 的候选点有足够支持。四个单独正反拟合在对方整偶帧均通过双向覆盖、P95、分布和六方向；最低双向覆盖 **84.66%**，匹配 P95 **0.296–0.357 mm**。在源 206 的全体有效点上，四解最大差 **0.612°/0.067 mm**（质心），点位移 P95 最高 **0.099 mm**；相同观测的点到点续跑为 **3.656°/0.495 mm**。两个正向拟合达到上限，未满足停止容差；A/B 拟合帧不重叠，同侧基准与部分初值仍有共享信息。未更改原生验边或出具整奇帧得分。两次拟合及两次评分各字节一致；`prototype/260817-even-planes/{fit,score}-r1.json` SHA256 `a98915e9688813c8729ac4dda475e2e279ced2b77359fca22edd317bb7f44273` / `d75ea2a0b2701e0ac28da0763e447b8460c63b3e5f6f12d9525ae7d76d30f32d`。
- **260901 固定无回环对照继续拒绝。** 24–31 ↔ 72–79 的偶帧用同一个局部平面内核、封存候选与原门槛，局部基准缺同窗独立路线，使用冻结的同次原生窗内位姿。对方整偶帧 **0/4**；所有方向的覆盖 52.01%–61.02%，两组反向解各只有五个信息方向，解之间最大差 5.026°/0.650 mm。新内核在 1535 原相似异牙对照没有严格同口径结果：后一窗只有 552/554/556 三个偶帧拟合成员，550 属另一窗留出，551 被拒。未重划、未取代之前原生 **0/10** 的异牙拒绝记录，不能把它归给新内核。两次对照拟合及评分各字节一致；`prototype/p2-control-even-planes/one-way-{fit,score}-r1.json` SHA256 `5c380c79da381c4cfeb17b6916a24083f4a54733e219a2ff8a25fe5c990d99de` / `ae8d74d74c881e234e0c7203956c838686e8a8620392d248dd40d19aaf0c4cbe`。
- **260817 原始双目未补齐 15/17。** 只读本病例配套标定与 `SourceImg` 中原始左右曝光，用不共曝光组重建并交叉核对 680 个纹理地标；未读取任何 EXR、归档纹理图、原生 RT 或跨窗变换。固定偶帧视角 10/14/12/16 给 15 的两组深度一致点为 **5/13/0/16**，给 17 为 **9/8/1/26**；少于原每视图 8 点的分折未过。17 的 A 组两曝光拟合间 P95 差仅 **0.049 mm**、转角 0.428°，但缺独立视角支持，不能发放 17 位姿。奇帧仍保持原 4+4，全几何未评分。初跑有导入路径和 NumPy 标量 JSON 序列化错误，只修正实验工具；两次有效报告 `prototype/260817-odd-sourceimg/report-r{1,2}.json` 字节一致，SHA256 `b7a8562f1ca98dc2536e7efa149ae55677f4c09645fa4790ee4dc65e546d651b`。
- **失跟前两路均未接通。** 固定测试两路第一个共同失败区内的 22→26、30→34 和 28→32、32→36。原生相对 RT 仅作初值；用两组独立空间样本分别拟合和交叉评分，只读审计过的七张偶帧 XYZ。四边 **0/4**，整云两向较小覆盖即使取各边最优解也仅 **50.73%/59.96%/31.31%/59.64%**，异折更低。未用不同源 ID 或门槛补链，84 未定位。两次 `prototype/260817-preloss-plane-bridge/report-r{1,2}.json` 字节一致，SHA256 `a63436088634907b20ba9eb6dc4c8bfdb3aabc9fde396749fe32d9341379a445`。
- **1535 时序核查。** `SubmapRevisitVerifier.cpp` 的 `checkChronology` 在 Sample 验边当前只能从未知改为持续可见；精确三窗没有纳入中间 470–483、492–503，本身不能满足时间连续。原同次完整 50 帧的另一几何通过候选 462–469 ↔ 502–509 为 3/4 中窗可见，仍未知；470–477 ↔ 502–509 对自己见证点为 3/3 持续可见。488 名义出界余量 0.205 mm 仍无实证综合误差界，1535 没有成对原始左右曝光，标定记为 `truth_validation_status: not_evaluated`。缺乏正证明不可解释为离开；如要证明 488 的完整封存点集出界，必须独立把定姿、点位、装头视域等联合误差严格限在 0.205 mm 内，并另证冠区采样覆盖才能推广到实体牙冠。
- **远端投影引导补齐 15/17 的局部定姿。** 保留 10/14 和 12/16 两组，各自仅用近端纹理测量给远端真实偶帧 XYZ 投影初值；匹配取自原远端图和目标奇帧图，并过双向光流、局部纹理唯一性和整折交叉评分。两组不共偶帧，单组内远端初值依赖近端，且共享病例标定、坐标基准和目标图。两个奇帧各 4/4 求解、6/6 组间对照通过；最弱逐视图支持 **87.77%/80.36%**，固定地标的最大 P95 位移差 **0.118/0.189 mm**、转角 **0.258°/0.448°**。未读取奇帧 XYZ，和上一份直接多锚报告相加获得完整八帧局部定姿，仍需对封存全部奇帧做独立几何评分，不代表原生提交或物理时序。两次 `prototype/260817-odd-projective/report-r{1,2}.json` 字节一致，SHA256 `aa02cac5c99c2739cf47df6c60913e432a531b694eb20b8aa1693a84d520735e`。
- **260817 原 4+4 奇帧整窗留出 8/8 通过。** 先封存两套窗内定姿、四个独立正反偶帧变换及各自原盲初值，后读原 11/13/15/17 ↔ 207/209/211/213 的 `0.exr`。八个相机所有 **385,434 ↔ 441,950** 个有限正深度原点进入固定 0.45 mm 体素化。两套窗内定姿各与四个跨窗变换全交叉评分，不删帧、不根据留出选解、不读法向。后窗→早窗覆盖 **88.76%–89.40%**、匹配 P95 **0.355–0.384 mm**；早窗→后窗覆盖 **87.38%–88.47%**、P95 **0.327–0.354 mm**。合并、逐相机串接、各独立相机指标全部过原门槛；单相机最少覆盖 **87.73%**。两次退出 0 且报告字节一致。`prototype/260817-whole-odd/{plan,matrices-r1,score-r1}.json` SHA256 `10ff5e0db7bc95725b1b46f1bbf05f852a67d9869e0ed25061cc5a851f36546c` / `a2824d90f3e314222adef3734d54b43b540024fb2db6517ac8a8a00c968531ed` / `be3f212b7fd6404005af948af19b28cb117c162c15c6d0e7269d442a5a41e5cb`。
- **阶段决定。** 260817 已具备原奇帧留出支持的离线跨段测量，原连续回放仍为 **128/198** 提交，返回窗 **0/8**（均 `ComputeFailed`），84 已提交但没有独立中段定姿，166 有原始观测但未提交。下一步仅在隔离 Sample 比对同一清单及已提交历史锚指纹：封存变换仅为候选初值，由原生参考构建、精配准、验证给出结果，下一原源 ID 独立确认；分别对拍原提交前缀、账本状态、融合及显示。不能把候选标成已通过 ReLOC，或用另起的后缀补原轨迹。原生时序仍需独立的离开见证及误差余量；相似异牙、无回环对照口径保留。P2 未放行；无可入图因子、没有地图写回、未进 P3。仅新增离线实验和规划记录；未修改产品代码。Release `TrackingV3ContractTest --group all` 与 `git diff --check` 均退出 0。
- **原生续接前置校验。** 锁定 206 之前原 190 个提交输入源 ID 和 128 个有接受位姿的账本、几何及位姿指纹；历史检索锚 10 是真实提交 1，最后连续接受 155 是提交 128。固定首个 A/forward 测量只为候选初值，距 155 的位姿 **47.364 mm/29.872°**。它用到后到的 210，不能证明实时因果恢复；先前只用 206 及更早帧的盲召回候选另列为对照。207 仅在未来 Sample 诊断时按原回放作为 206 后的独立观测；预检不读它的 XYZ 或其离线姿态，也不把旧留出得分作为接受结果。两次 `prototype/260817-native-recovery-preflight/preflight-r{1,2}.json` 字节一致，SHA256 `8a2b9743fe01516378390924d51dc990159ccbef2e499e5f7543252404f577a2`；同目录 `recipe.md` 固定了参考、精配准、验证、下一帧和账本对拍。不运行续接，不改变原接受序列。

## 2026-11-24 · RTLC/P2：260817 原生只读恢复探针

- **当前帧可给出不看未来的精确初值。** 固定原盲召回 rank 1，仅用 206 与原提交 10 的 `0.exr` 做一次局部点到面拟合；只在历史视图中邻域充分支持时估计法向，不读源法向、奇帧、14 或后到的 210。单列原提交 5 的源 14 检查：整帧双向覆盖从 **68.93%/74.35%** 到 **85.66%/92.54%**，匹配 P95 从 **0.462/0.456** 到 **0.393/0.360 mm**。六方向有支持，最后 0.5 mm 阶段未收敛。封存后与含 210 的离线对照相差 **0.413°/0.034 mm**（206 全点质心），全点位移 P95 **0.059 mm**。14 在原检索池，且该检查共用当前 206，不能替代新观测。`prototype/260817-causal-206-planes/{fit,score}-r1.json` SHA256 `fc9d842817661571c3c458efced5e9797aede293a6e2507dfdd352b4e38f3acd` / `96a7cea8e063f9377c6c74603553389155f2c2a27fe9a5f187444a72b43e6127`，两对份均复跑字节一致。
- **Sample 独立探针。** `SlamSample --sparse-replay ... --recovery-probe <bound-spec.json>` 在原输入按源 ID 到达时，用真实提交 10 建仅探针可见的参考点图，调用原生 `buildReference`、`alignCandidates` 与 `SurfacePoseValidator::decide`。只暂存真实 ICP 且通过校验的候选；随后只有原下一个源 ID 且输入指纹匹配才用它作初值，重新从独立原观测拟合。未发布或积分候选，不伪造已接受的 ReLOC。普通路径和探针共享输入字节，普通路径不接收探针状态。未向产品 API 添加入口，未改变验证门槛。
- **原 198 帧回放三个初值均完成 ICP，但 206 未进入 207 确认。** A/forward 离线初值、当前帧因果精化初值、原 rank 1 分别 **8/4/15** 轮，均 **3384** 对应、重叠 **84.98%**，残差 **0.06467/0.06466/0.16622 mm**，均由 native internal ICP 点到点计算。相对历史 10 平移约 **17.81/17.85/13.75 mm**，相对最近提交 155 约 **47.68/47.76/49.09 mm**；分别按真实历史锚和最近提交校验皆为 `ReferenceInsufficient`。配置在 ≥8 源 ID 的陈旧参考路径限制 8 mm；将历史点图标成 grounded 也不能消去后续通用陈旧位姿门槛。原此帧和之后 7 帧仍无提交。错误锚指纹在 ICP 前被拒；在 206 提前拒绝下，原 207 的错误指纹分支不可达。
- **确认和失败分支单独做短前缀合同。** 用同病例 10–17 原始前缀，真实提交 10/12 固定，13 初值取既有回放，只验证探针代码路径。13 和真实下一帧 14 各完成 native ICP 并通过本地校验（3371/3373 对应），结果 `confirmed_diagnostic_pair`；故意改 14 指纹时得到 `confirmation_identity_mismatch`，不给 14 试验位姿。两份报告的普通字段与 8/8 前缀关闭组全等，探针前后快照相等。这是连续可见近距合同，不是重访。入口另外拒绝跳过下一 ID 的清单（退出 2，不生成报告）。`prototype/260817-native-recovery-probe/prefix-branch-test/{confirm,reject}.json`，SHA256 `c0ba807bc01f848420843c389a29c2bd45af93b7029449d1fb91c20710181811` / `3b8b5365a58b51159321040f7a9c7373f2edee26ee4264de7eb7c9095cfbe8d9`。
- **无探针写入。** 独立脚本比对五个原全段运行：关闭组与旧冻结报告字节一致，所有探针普通回放字段全等，190 个源前缀、128 条几何/位姿指纹全等（账本摘要 `15415840968136964299`）。候选前后均 128 个提交、下个序号 129、最后源 155、点图与 CUDA 积分各 128 次；发布尝试计数 190、回调数 0，不代表 DSSI 显示实测。两次 `prototype/260817-native-recovery-probe/verification-r{1,2}.json` 字节一致，SHA256 `94756e0d83dab4b4aea794d310738dfbff6608404310aaa22a4090f5a629068d`。Release 两目标构建通过，`TrackingV3ContractTest --group all` 和 `git diff --check` 退出 0。
- **阶段决定。** 原相邻跟踪的陈旧位姿校验不能作为长间隔回访的几何接受规则。下一步单独验证长间隔候选：用已提交的历史几何交叉验身份与约束，不把历史锚改成上一帧，不松动普通连续校验；只有新源 207 自身几何和正常连续验证均通过才考虑后续提交合同。必须保留异牙、无回环对照及独立离开时序。P2 未放行，无入图因子、未进入 P3。

## 2026-11-24 · RTLC/P2：长间隔候选的固定姿态交叉检查

- **本轮范围与退出条件。** `SlamSample/TrackingV3SparseReplay.cpp` 新增只读探针分支，`RevisitSubmaps` 和 `SubmapRevisitVerifier` 复用原有采样、覆盖、分布及方向检查。使用原实测历史提交 10 配准 206，仅评分不参与精配准的历史提交 14；不改锚点和普通校验。通过后只读下一原源 207，用当前实测 206 位姿作初值，仍向不可变的历史配准参考重新拟合，检查连续步长与独立历史支持。记录异牙、无回环和坏指纹对照，并逐帧对拍普通轨迹与计数。代码只编入 Sample 和合同测试，无接受或地图写入、无时序放行、无 P3 和 DSSI 改动。
- **固定测量与阈值。** 探针在原清单绑定独立历史源 ID、提交序号及 XYZ/位姿指纹。原始 packed XYZ 进固定 0.45 mm 体素；两向各需 0.50 mm 半径内至少 80 匹配、75% 覆盖、匹配 P95 ≤0.45 mm、RMS 跨度 ≥1.5/1.0 mm。方向检查从单个目标观测的 0.25 mm 体素以原邻域支撑条件估法向，只检查实测变换的六个方向，不更新变换。诊断与整窗奇帧门槛各自保留，不能相互替代。
- **206 / 207 原生只读实测。** 260817 的因果种子（只用原始帧 10 与 206 的 XYZ）通过。206 对真实历史 10 做原生点到点 ICP（4 轮，3384 对应，残差 0.06466 mm），配准请求保留真实最近提交 155；普通锚点校验和最近提交校验均仍为 `ReferenceInsufficient`。206 对历史留出 14 的覆盖 **85.74%/92.71%**、匹配 P95 **0.387/0.327 mm**、两向均六方向。实际下一帧 207 初值逐元素等于 206 的实测位姿，不用离线 207 转换；仍对固定历史 10 独立原生 ICP（15 轮，3393 对应，残差 0.07533 mm），相对暂存 206 的相机中心移动 **0.326 mm**，普通短步校验接受。207 对留出 14 的覆盖 **86.70%/92.15%**、匹配 P95 **0.398/0.404 mm**、两向均六方向。探针为 `confirmed_diagnostic_pair`；206、207 在普通回放均未提交。原普通报告与既有冻结组全等：198 入、128 提交、输入和保有源法向均为零。两阶段调用前后提交指纹、点图/CUDA 各 128 次、回调次数 0 不变。产物 `dist/rtlc-p2/prototype/260817-native-long-gap/causal/report.json` SHA256 `8484aeef95d8f74484e15172837951423d9a046f5b2fb4821bb56fe22454028b`。
- **独立数值复核。** 不重拟合 206，另算已提交历史 14、16，最小整帧覆盖 81.64%。用 206 实测位姿作为唯一初值，离线单视图有支撑平面独立拟合 207→10，再以 14、16 检查，最小覆盖 83.25%；两帧对两历史观测均有六方向。这是公式和数据分路检查；207 的离线位姿未进 Sample。 `prototype/260817-native-pose-held-history/{fit,score}-r{1,2}.json` 各自字节全等，SHA256 `48c83996a216883fa601c73a53e7e81ccca79c97fa5375a64af48e17b7165f44` / `16dbd2a749aa0c536c5cfdb9222908b8f0823a8826efcac40e9533ccdd268b6b`。
- **两类真实负例，四个探针均拒绝。** 1535 552→508 留出 507，原封存初值经原生 ICP 后覆盖 **53.07%/36.99%**，以和正例相同的单视图平面方法精化初值后为 **57.07%/40.04%**。无回环 260901 72→30 留出 29，两臂分别 **58.12%/60.49%** 和 **54.44%/54.53%**。四臂均有 >3300 个原生 ICP 对应，普通最近提交的短步校验通过，仍被固定独立几何检查拒绝，未调用下一帧确认；普通跟踪仍为 54/56、56/56，两组候选与下一帧都正常提交。平面初值仅用各自当前与历史锚的原 XYZ，不接触留出/未来或源法向。保留原异牙/无回环整窗验边成绩；此处是两个原窗口各一个探针候选、各两个预定义初值。
- **同一 Release 二进制的独立对拍。** `SlamSample.exe` SHA256 `b4eac1c8b7dbedcd9bd31e19a7eedd0b3a6d82d80edfd6d725efb1db94f718f2`。所有三个关闭组与各自旧冻结普通报告字节一致；验证器比较整份普通 JSON、正例 190 个源前缀、128 个已提交的序号/姿态/XYZ 指纹（序列 `15415840968136964299`）、探针调用前后地图与发布计数，以及三病例输入和保有法向均为零。每种验证均输出两份字节一致报告：`prototype/260817-native-long-gap/positive-verification-r{1,2}.json` SHA256 `9c5f59e6925b60c6cac462ea2a550047d65670796d37b0184cb7cad274950253`，`replay-control-verification-r{1,2}.json` 原始种子 `203d45baf54159193e1cc30dd874732de9e81ef136d63721e4b23d8debfd37a9`，`causal-control-verification-r{1,2}.json` 同法精化种子 `6b321fc23e7a2a2d008939a613d34cdec78177cbbe884ed6357739cc73b82834`。同目录两个 run receipt 保留原命令、清单、原始报告；并发控制臂只验结果，不作时延比较。
- **离开时序继续待证。** 84、166 齐备归档左右原图且封存抽样哈希匹配。84 是原提交 75，但独立轨迹两路仍未接通；166 是实际组织观测，原账本及旧轨迹无该源，不能用看不见牙冠或写文件时差证明离开。1535 的 488 仍缺独立物理误差界；另一个名义出界余量较大的 2386/2387 属 2370–2377 ↔ 2402–2409，原窗反向覆盖不足（67.39%）。目前无一个正例同时满足现有时序、几何及运行时合同。
- **构建与合同。** 初次构建发现当前 `SurfaceTensor` 无 `isContiguous()`，改用所属 packed 帧的二维 float32 XYZ 布局。Release Sample、TrackingV3ContractTest 均构建通过；全量合同包括新增的同牙、错位和仅单平面方向不足三种断言，`--group all` 退出 0。
- **下一道提交合同只允许写隔离副本。** 当前 `ReferenceOnlyProvisional` 会先提交账本，而恢复图和输出投影追账会改用 `Full` 积分，不能用它暂存尚未确认的 206。现有协调器只提供单帧提交和按原序号重试，没有撤销已经成功的投影。下一步先在普通回放之外保留两个自有不可变观测和实测位姿；只有确认后才在账本副本依次尝试 206→129、207→130，并用专用地图/输出桩记录积分次序。注入第二帧失败时检查同序号重试不重复已完成投影；隔离副本不接原调度器和发布器，未完整通过就丢弃。通过仍不能代替真实离开时序或放行 P3。
- **正在收尾的同版回放。** 串行会话 `91528` 已完成正例、两类负例及三个关闭组；收尾检查时 `SlamSample.exe` PID 43892 正在运行错误历史指纹对照，同会话还排了错误 207 指纹和原 rank 1 对照。先观察原会话及 `prototype/260817-native-long-gap/run-receipt.json`，不要重复启动。以上三臂不计为已通过。

## 2026-11-24 · RTLC/P2：无源法向恢复帧的隔离提交合同

- **领取范围。** 在 `SlamSample/TrackingV3SparseReplay.cpp` 与 `tests/TrackingV3AcceptedFrameStoreContract.cpp` 验证真实候选/确认帧的自有柄、序号和私有点图追账。只有上一轮两个真实观测确认完成，才从原前缀复制账本；原生接受序列、投影、调度和发布不得改变。比较正常提交与 207 MotionHistory 失败后重试，检查两支最终指纹一致且不重复积分。不同步物理离开、不创建可入图事实、不进入 P3 或 DSSI。
- **真实隔离提交完成。** 在 260817 同一清单中，两支都只在副本提交源 **206→129、207→130**，输出投影依次处理原 128 帧和这 2 帧。故障支在 207 已积分跟踪点图、尚未写运动历史时注入 `ComputeFailed`，提交头为 129、待重试 130、隔离输出游标仍为 128。用原序号重试只补运动历史；两支最终序列指纹均为 `5992832012618094825`，各积分 206/207 一次，隔离尾部点图保留 231,405 点。两支的故障计数按预期有别；这是私有点图及投影合同，无产品 TSDF 或可发布地图。原账本前后保持 128 头、指纹 `15415840968136964299`，跟踪/CUDA 积分和发布计数及原调度器快照不变，未调用宿主。`prototype/260817-isolated-commit/{off,causal,rank1}/` 有命令和报告；同一 Release 的 SHA256 为 `6edd7701eb64feb0b09c45b3f33819b82dd5c324ebb5c44673f628f875b49876`，`independent-verification-r{1,2}.json` 字节一致，SHA256 `14816fc56aeaf7c4a7281bec931d30533cf63452db813e8a3dcf8e99803256f7`。
- **未确认不得启动副本。** 原 rank 1 初值在同版重跑，被历史留出 P95 **0.459 mm**（门槛 0.45 mm）拒绝，未试 207。上一轮旧版的两个错误指纹臂均有退出 0 的报告，其中错历史在配准前拒绝，错下一帧在确认前拒绝。新版的错 207 指纹臂原进程已不在、无完整产物，保留该目录；用同一二进制在单独 `bad-next-resume/` 补完。只有 207 指纹变化；206 的测量逐项等于正例，207 未拟合，隔离提交 `not_run`，全部普通字段与同版关闭组相等。`bad-next-resume/verification.json` SHA256 `f2d760f93e860e6f85519d85eb01c7ac4245b439a4b1be8d30720128b7b92bc9`。当前 Release `TrackingV3ContractTest --group all` 退出 0。

## 2026-11-24 · RTLC/P2：无源法向起段位姿与离开时序分歧

- **两套轨迹的投影不一致。** 固定 260817 原已标注的源 10/14 两个完整冠区（17,370/16,058 个有效 XYZ 点）及本病例双目标定。现有无源法向 V3 前缀 18–154 的 60 个已提交偶帧无一让两块冠区名义上同时出任一单眼。旧归档优化前/后位姿仅作比较：84 帧即使外扩校正画布 64 px，两眼各自的整块最小出界余量仍为 **14.458/15.107 mm**（分别取两版本的较小余量）。64 px 是敏感性检查，不是物理上界；不能从旧位姿或 V3 投影单独判定是否离开。报告 `prototype/260817-prefix-aperture/{survey,archive-survey}-r{1,2}.json` 各对字节一致，SHA256 `d1f490e9b9ee442b4baaa88f441014a66ab92967b011aa3aa6a6ba57063be298` / `6178465519865a6088999d16afdb181ded0e8e5b16961beac78eeed32f6ba68d`。
- **先封存独立局部测量，再对拍轨迹。** 从 71 个观察的 `2.png` 和同源 `0.exr` 测 144 条有界短连边；不读源法向、候选返回帧或两套轨迹初值，也不打开原奇帧留出的 11/13/15/17。两端同相位像素棋盘的初版只有 11 条通过，两路未出起点。改为两端各自去重并分配互不复用的对应像素，保留 0.25 mm、双折 ≥75%、支持数和跨度；105 条通过。两个选路仍断，偶帧路线能到 22 但 22→24 只有 7/8 个训练内点、已算的另一折覆盖 63.64%，奇帧路线首个 16→19 的一折次方向跨度 0.982 mm，低于 1.0 mm。26、34、54、74、84 没有两路可复核位姿。对两套轨迹都可比的 **94 条**，旧优化前/后分别 **77/73** 条双折合格，V3 **2** 条；82→84 有反例，只有 V3 合格。测量是局部同点支持，不能拼成绝对位姿、把旧轨迹当真值或改写原提交。`bridge-v2-r{1,2}.json` 和 `score-bridge-r{1,2}.json` 各对字节一致，SHA256 `77863bf9027d6bf73ee1d996026f05557bb58e95421050eebcf9f351c3222766` / `538ff49edcaac31a6b6e03d0957724e0979b86a995c98b88fc2fbe9273c620db`。
- **源 12 Sample 同输入三臂。** 从独立的源 10/12 匹配第一折给初值，第二折 61 对只评分；在单次初值臂用原已提交 11 只换坐标，未用它的点训练初值。原 10–17 清单、同配置三臂均 8/8 提交、无输入或保留法向；剔除探针字段后的普通报告均与原短前缀全等。初值被原生 ICP 实际使用（3 轮、3,410 对应、残差 0.251 mm），其候选在 0.25 mm 内有 **54/61**、中位 0.080 mm，却被原先分支取代，提交只有 **1/61**、中位 0.629 mm。用同一初值在私有点图只配真实历史 10，原生点到点 ICP（6 轮、3,316 对应）在同一留出也有 **54/61**、中位 0.057 mm。可用初值和可用几何候选已经存在，单独给初值未改善最终提交。现有择优代码在拟合分数相差不足 1.15 倍时看相对上一个提交的连续性；这次 1.072 倍、1.793/1.305 mm 两步的记录与该分支相符，仍需候选级校验/择优原因才能唯一定位。三个实测命令见 `source12/*/receipt.json`；`source12-verification{,-r2}.json` 字节一致，SHA256 `8e382bf06b5bd8abe17f07193eda9fc278c0a1567ed2f6da3b36d084ecb2ed2d`。验证脚本初次因带连字符模块名不能直接导入失败，改按原路径加载后通过，未重跑三个 Sample 臂。
- **阶段决定。** P2 仍未放行。下一步先在 Sample 给普通候选补足验证与择优原因，用隔离的几何支持比较纠正起段偏差，再以可审计的子图内位姿复核同窗离开、返回和原全奇帧留出。保留 1535 的已通过整窗及两类真实负例；488 的 0.205 mm 物理余量未验真，另窗 2386/2387 尚缺同窗几何（四个独立台扫供体位姿均未通过，`prototype/1535-short-left-donor-pnp/donor-bench-r1.json`）。260817 普通长回放仍 128/198、返回窗 0/8；没有可入图因子或地图写回，未进入 P3。此次接手新增离线诊断和规划记录，未改变产品配置、依赖或 DSSI。

## 2026-11-24 · RTLC/P2：实测源 12 的候选校验与择优

- **领取范围。** 在 `CandidateSelector`、`TrackingAttemptOrchestrationWorkflow`、内部 `BasicTrackingPipelineOptions` 和 `SlamSample/TrackingV3SparseReplay.cpp` 增加 `--trace` 观察口，记录主候选和替代初值候选的校验事实、择优分支和胜者。只用已封存的 260817 源 10–17、配置和源 12 初值；比较关闭追踪、开启追踪和带初值的追踪。退出条件是同版 Release 构建及合同通过、普通报告与冻结前缀全等、固定独立折复核胜负对应的位姿。先实测是哪道决策丢弃好候选；本次观察口不改选择规则、实际提交、验边门槛或对照。没有时序证据不入图，不启动 P3 或 DSSI。
- **两候选校验均通过，实测由连续性分支取舍。** 260817 源 12，几何初值所在主候选（kind 0）与原原生位姿所在替代候选（kind 10）均得到有效的 `Accepted`，择优返回 `continuity` 并选 kind 10，其校验位姿与提交逐元素相等。两边同为 projective 参考、3,410 对应、重叠 0.84995；残差 0.251/0.269 mm，相对实际源 11 移动 1.793/1.305 mm。固定 10→12 第二折两者分别 **54/61、1/61**（<0.25 mm）；普通无初值也走连续性，两个候选分别 **1/61、0/61**。没有候选因前置校验被删，也没有证据支持简单取消连续性或偏好长步。
- **回放和合同。** Release 同次构建 Sample 与 `TrackingV3ContractTest`，`--group all` 退出 0。关闭、追踪、带一次初值的追踪三组各 8/8 提交，输入和保有源法向均零；全部普通字段与冻结前缀相等，关闭报告文件本身也字节全等。命令、工件及输入身份见 `prototype/260817-prefix-aperture/source12-selection/*/receipt.json`。两份验证报告 `verification-r{1,2}.json` 字节一致，SHA256 `def552a946cfe72031d7a3f01fc8405910b79ca49b2f99db65ead7502df245f5`。验证脚本首次把一折的两列数组个数当作点对数，改为检查两列各 61 项后复核；没有重跑 Sample。仍只有诊断位姿差异，不改变原图或验边。
- **预封存另一个选择视角。** 保持真实原生候选不变。试用既有独立测量 10→18 两折分别定位源 18，仅用 12↔18 的纹理/XYZ 对应比较两个候选。一律去掉源 12 与全部原 10↔12 匹配、源 18 与两折 10↔18 匹配的邻域重复（9×9 采样补丁不得交叠，沿用 10 像素清退）。每套定位均需唯一候选满足 <0.25 mm、至少 8 对、覆盖 ≥75%、两轴支持 1.5/1.0 mm，且选同一个才能选；否则保留未知。完成决定后才评分原 61 对，保留原整奇帧和两类负例。源 18 后到，若有效也只支持短段封存后的局部择优；不能用作源 12 即时先验，不能补证离开。
- **源 18 单独无法稳健择优。** 33 对去复用剩 10 对；主/替代候选两折分别 **9/10 对 0/10** 和 **7/10 对 0/10**。第二折未达门槛，输出未知；`third-view-r{1,2}.json` 字节一致，SHA256 `0710871760ccc5d5268bdaae224075d316bfcd69a2e88400cae4d1d8945a02a4`。不删除失败分母或改规则。
- **封存补充视角。** 沿用现有原始纹理/XYZ 匹配及同一 10 像素清退、支持和双折门槛。先用冻结的 10→14、10→14→16 两条路径各自算两套局部位置，再分别在 12→14、12→16 上找独立对应；保持所有合格像素对和固定输出分母。源 12 保留原 10→12 双折全体像素，且先登记的 14 号评分支持不能在 16 号中复用。源 14、16 排除用于定姿路径的相应视角邻域。同一个候选必须在两个额外视角、每个视角的两套定位都唯一通过，才记为这次短段几何选择的通过例。两条路径共用 10→14，故不把它们视为独立的物理定姿链；仍不写任何已接受位姿或 factor。
- **后清退方式未通过。** 源 14 的两折主候选均 **8/8**，但第二轴仅 **0.916 mm**；源 16 两折均 **4/5**，数量不足。原提交候选四折均 0 个支持。两次测量、两次评分各字节一致：`additional-measured-r{1,2}.json` SHA256 `e8506747ce5c5fc252529c569fe09a3435a2ab47f2f41c9c7312fcf950bfdf9c`；`additional-votes-r{1,2}.json` SHA256 `019b8aa0e84dcd9d594c08b73374816a20c94d7316af9cd8aa0728e27fc57703`。下一个隔离对照在特征检索和去重**之前**屏蔽相同的保留邻域，避免先选择受禁特征挤掉其他合法点；其余匹配方法、两条路径、选择门槛和最终留出固定。当两个视角仍不能唯一同选时保留未知。
- **预屏蔽增加有效观测。** 源 14 两折主候选均 **12/13**、两个轴均够，原候选 0/13；源 16 两折主候选均 **7/11**，原候选 0/11，仍不足。保留 14+16 预封存组合的未知结论。在同样屏蔽和门槛下补测不同定姿路径的 18，使用已封存的 10→18 双折，另屏蔽 14、16 已用于选择的源 12 邻域。14 和 18 必须各自两折都唯一选同一个，16 若出现相反较强证据也拒绝；两者仍共享源 10 锚和标定。不改变此前的未知报告与结果；新证据也只适用于该段的离线局部择优。
- **补上源 18，仍无两个合格视角。** 预屏蔽后源 18 保有 11 个完整评分对，两折主候选 **8/11、7/11**（均 <75%），原提交候选均 **0/11**。14、16 分数未变，原 61 对评分仍 **54/61 对 1/61**；全体证据在方向上相符，不能通过预封存的两视角判据。产物均在 `prototype/260817-prefix-aperture/source12-selection/`：各两次同方案实测一致，三视角测量 `masked-three-measured-r1.json` SHA256 `d5191a48030193c92cd486654a9e77feb69b0291b314b32cd017ffdf09345f32`，评分 `masked-three-votes-r1.json` SHA256 `333eddc91735423fd0b0648a8d7e92fe7c75ff707d8177fa87e851623653004a`。选择只用 12→各见证视角，未用原 10→12 第二折的残差或候选位姿筛选原始匹配。
- **下一段同属 P2。** 已排除候选未通过普通校验这一解释；不要放宽现有连续性规则或继续从原配对中删点。下一步在另行封存的单视图 XYZ 面片上评估这两个固定原生候选，预先登记同一可见区域、点和几何方向数，用非拟合区域的双向距离检查。沿用本病例标定；只在目标局部支持充分时为点到面估法向。真实同牙、原相似异牙、无回环和持续可见对照按各自事实分开检查。取得独立支持后才在隔离 Sample 试选择与提交；原接受序列与整奇帧留出保留，用结果复核同一窗的子图位姿和离开时序。
- **当前放行。** 源 84 的独立离开和源 488 的物理误差界仍待证；260817 普通长回放与本次轨迹观测无关，既有证据仍为 128/198、返窗 0/8。没有新可入图因子，P2 不放行、不进 P3。只启用 Sample 显式追踪下的诊断；未改产品规则、默认配置、依赖或 DSSI。

## 2026-11-24 · RTLC/P2：用未参与配准的 XYZ 复核源 12

- **领取范围。** 先在 `dist/rtlc-p2/prototype/260817-prefix-aperture/source12-selection/geometry/` 封存 12、14、16、18 的独立评分点，后打开原生的两条已校验候选；不拟合、不移位、不读原奇帧。根据实际 4096 设置与原生 ICP 规则，源 12 从行优先 packed 序列中排除 `ceil(120353/4096)=30` 步长的点，并对拍报告的 3410 对应/0.849950 覆盖对应 4012 个抽样点。四相机另排除原位姿匹配和旧择优使用过的 10 像素邻域。同一见证视角的两折与两候选均用相同分母；用病例左右投影先固定公共名义视野（留 8 像素、不以距离或 Z 一致性删点），分别报告公共视野全域和预先标注牙冠；查找仍使用对端全体合格 XYZ，避免人为裁切边界。沿用 0.45 mm 体素、0.50 mm 空间距离、80 匹配、75%、匹配 P95 ≤0.45 mm、1.5/1.0 mm 两轴跨度及有支撑目标点到面六方向。源 14 与 18 各两折、双向、两种区域均必须只有同一个原生候选通过；16 仅作额外一致性检查。未过门槛就保留未知。此处只是局部面片证据，不改原整窗、时序、放行门槛或产品规则；若通过再复核原真实对照和隔离 Sample 提交。
- **面片结果可重复，单一方法的两视角门槛未过。** 四个原始 `0.exr` 按预读清单哈希核对；源 12 留下 74,495 个与已知 ICP 抽样及已用纹理邻域分离的原始点。源 18 两折、双向全域/冠区各项均只通过主候选，全域双向覆盖 95.6%–98.3%，冠区 94.0%–98.7%，六方向均在；原提交在该区域至少一个方向不合格。源 14 主候选第二折冠区反向的第一轴为 1.469 mm（要求 1.5），源 16 两候选全部通过，所以不能单靠邻近距离识别同一处。两份封存 `sealed.json` SHA256 `63db3b0b8189fc20ed9297cb84d675a64f62531e72da9bef4108150969a266ae`，点集 `points.npz` SHA256 `a7626f6663b5b7ac1e858c97e666c7c1b88b360ebdc2f7b6ad87eb9818750e7b`，评分 `scores.json` SHA256 `2ee751f2b257edd9ed99317b99fdd3fb8ff5483a378ceffc5bd32ffb050ec5e3`，各自字节一致。
- **另列混合见证试验，不追认原门槛。** 源 14 的原纹理两折均 12/13、源 18 的新 XYZ 面片均达到各自的完整门槛，且后者封存时排除了前者及原 61 对的 10 像素邻域。两观察共享源 10 坐标锚和标定，没有共同的见证相机；此组合是在探索结果后提出，只支持单例的回放反事实。按同样分工预登记真实对照：1535 异牙 552→508 采用纹理 506 / XYZ 507，260901 单向 72→30 采用纹理 28 / XYZ 29。沿用两种已冻结原生候选/试验收据，见证相机独立于候选配准；仅用实际原图的定姿验证，不把缺少匹配当证明。保留 1535 614–621 ↔ 654–661 的持续可见结果。若有反例达到两种支持则不接入择优；即使这两例均拒绝，也不作产品放行。
- **真实对照没有获准假设。** 四个见证相机的两折各自定姿通过，异牙纹理保留 3 对、单向保留 5 对；两类两初值各折 0 个距离内支持。XYZ 两向公共视野覆盖分别在 47.47%–61.01% 和 61.86%–69.94%，未过 75%。614–621 ↔ 654–661 封存结果仍是几何通过、`continuous_support`，不能当返回。两份 `geometry/controls-r{1,2}.json` 字节一致，SHA256 `e4c44c5f51e086850c4451aa40209a9cd3d60b33108f4b211f0ac59e155a77bf`。未知证据不等同于普遍无误报。
- **接续隔离回放前置。** 仅为 `SlamSample` 编译一次择优实验钩子；原产品库和合同程序不编译该行为。触发需原一次初值清单已校验、原源 ID 和真锚、常规连续性本来要改用替代、两个候选均校验且两条候选矩阵与封存记录全等。外部记录只校验身份，保留原生主候选，走原生提交而不注入位姿。不使用此后验结论改产品规则。比较关闭、匹配和错候选三个臂；要求关闭和错臂普通结果等于旧冻结，匹配臂校验实际读回的源 12 位姿、序号、XYZ、法向为空及后续原接受序列，再对拍原 61 对。测试仅为反事实局部连续性，不把后到视角当运行时输入，不推进 P3 或 DSSI。

## 2026-11-24 · RTLC/P2：源 12 隔离择优的真实提交检查

- **首轮失败证据。** Release 两目标构建与 `TrackingV3ContractTest --group all` 均退出 0。三组 260817 源 10–17 均提交 8 帧，输入和帧存储无源法向；关闭报告与冻结追踪逐字节相同，错绑定剥离实验诊断字段后完全相同。精确绑定报告保留 kind 0，读回却仍是替代矩阵；最终尝试由 10 变成 11，原固定 61 对仍只有 1 对在 0.25 mm 内。四个原生精配准结果全等于关闭组；kind 1/11 的输出分别等于 0/10。保留失败的 `prototype/260817-prefix-aperture/source12-selection/replay/verification.json`。
- **仅修隔离重试的候选选择。** `RecoveryAttemptWorkflow` 的原生 TSDF 重试会重新择优并覆盖首次选择。只在 `SlamSample` 试验开关已明确启用的情况下，对 TSDF 重试方的两个已校验候选重复原绑定检查，且须先通过首次比较；触发仍限原连续性裁决、原真锚、原源 ID 和两套全等矩阵。改动限 `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp` 与 `SlamSample/TrackingV3SparseReplay.cpp`，重试及外层择优照常执行。以同封存输入三组复跑，必须核对真实提交归属、两次比较、原 61 对和后续接受序列。产品门槛、整窗负例、物理离开和 P2 游标不变。
- **修正后的三组复跑通过。** 同版 Release 构建、`TrackingV3ContractTest --group all` 及三个 Sample 回放均退出 0。关闭报告与旧冻结逐字节全等；错绑仅将替代矩阵一个平移元素改 0.125 mm，报 `native_candidates_differ`，去掉选择诊断字段后与旧冻结完全相同。精确组首次与重试分别保留已校验的 kind 0/1，外围择优最终提交 kind 0；源 12 以原序号 3 读回完全相同的主候选矩阵，XYZ 指纹仍为 `8693221261697997148`。三组源 10–17 均按原序号提交 8/8，非起扫读回 7/7，所有输入和保留帧均无源法向，私有点图和 CUDA TSDF 各积分 8 帧。观测及存储指纹相同。
- **只证实局部反事实。** 原 10→12 固定 61 对未参与择优；按实际读回位姿重算，距离小于 0.25 mm 的点由 **1/61 升至 54/61**，P95 由 0.769 降至 0.498 mm。10、11 的位姿保持原样，12–17 的位姿随之改变；后续帧身份和序号一致，不代表其位姿更准确。两种几何见证用于事后封存这个个例，没有作为运行时观测。命令、输入和工件哈希、校验和位姿读回见 `prototype/260817-prefix-aperture/source12-selection/replay-retry/{closed,matched,wrong_alternate}/receipt.json` 与同目录 `verification.json`（SHA256 `452a57cd29a6476ed57851d762cc16f0a1a95a46de7cf45dba505c01be6c1cd4`）。生成项目中只有 `SlamSample` 定义这项行为的编译开关。
- **继续条件。** 若复核短段传播，只用未参与择优的留出检查 13–17，保持原整窗和负例。普通 260817 长回放仍为 128/198、返窗 0/8；源 84 的独立离开、1535 源 488 的物理误差界和端到端预算仍待证。必须在同一窗口同时证实独立跨段几何与实际离开后返回才可入图。P2 未放行，不启动 P3 或 DSSI。

## 2026-11-24 · RTLC/P2：源 12 反事实在原奇帧留出上的传播

- **预登记。** 只比较上一轮冻结的关闭与匹配读回，不重跑跟踪、不改位姿或门槛。在 11/13/15/17 的六个固定组合先封存仅由原左图与 XYZ 建立的两折配对，排除各帧已知 packed 精配准抽样中心；这些源观测未用于源 12 的候选择优。按已有 0.25 mm、75% 与分布合同认证配对，所有合格边和不合格边均报告；11 固定，两端均为 13–17 的边单列，避免把共同偏移误认为局部改善。14/16 曾用于择优见证，不用它们充当独立局部测量。另保持 4+4 原奇帧全部正深度点、四套偶帧独立跨段变换、两个后窗局部姿态池和所有原门槛，仅换前窗到固定 10 号锚的原生读回。另在源相机系一次体素化，对两臂逐相机使用完全相同的评分点和分母。两个检查都只诊断早窗；返窗仍是离线定姿，不充当原生接受或离开证据。两类负例保留原口径，不生成可入图因子。

- **局部结果有正有负。** 六对中五对的两折独立身份与相对拟合通过，11→17 第二方向支撑不足，仍报告原样本。用实际读回位姿评分：13→17 的两折相加从 0/58 变为 33/58（<0.25 mm），但 13→15 从 39/89 降到 0/89，P95 由 0.483/0.321 变成 1.107/0.703 mm；11→13 的 P95 由 0.626/0.634 变成 0.906/0.913 mm。五对中没有一对在任一原生臂双折都过 75%。不是用类似纹理重新定两臂位姿，也不把原图对应当台扫真值。
- **整窗提高，但普通早窗也够用。** 保留原 385,434/441,950 个有限正深度点与八种组合；整窗双向覆盖从 **86.47%–87.27%** 到 **89.25%–90.33%**，匹配内 P95 范围 0.372–0.406→0.323–0.377 mm。固定相机系体素后分母完全相同（4,204/4,711），双向覆盖由 93.06%–93.72% 到 93.67%–95.37%；原逐相机与整窗两臂均全部过门槛。整窗重叠不能替代同窗局部位姿证据，也不能把离线返窗姿态记作原生接续。两轮封存与评分各字节一致：`prototype/260817-prefix-aperture/source12-selection/propagation-{seal,score}-r1.json` SHA256 `4cac83e9901b938d3e239f7092285a2a4af32d9defda280c28a71d6b27243d3b` / `22c78fc67e4e145dfbae327f497a426f7380847167590511f34b0b2dd52664c6`。不将源 12 特例推广，也不依赖它解锁返窗。
- **预登记返窗后半段因果检查。** 原长回放前缀不变，使用已确认的 206/207 隔离副本读回，以 207 的已提交矩阵为一次初值。从原序列的 208 到 213，逐帧只对原提交 10 的有支撑局部目标平面拟合，复用 207 的既定配置；固定历史原提交 14、16 各自作独立整帧检查。两向的完整 0.45 mm 体素分母、0.50 mm 匹配半径、80 对应、75%、匹配内 P95 和空间分布门槛不变，并记录有支撑方向与相邻运动。只有该帧得到有效测量且两历史留出均通过，才用它初始化下一个实际源 ID；首个拒绝后不跳帧、不看后续位姿。不读源法向、旧后缀 RT 或已知答案作初值，不写地图。这是筛查能否沿用同一因果参考做原生接续；仍须 Sample 正式续接合同和独立离开证据才可放行。

- **纯 XYZ 因果几何六帧均通过。** 原隔离副本 207 的序号 130 读回作种子，保持关闭组 128 条接受事实不变。208–213 逐帧拟合均有六方向，历史 14、16 的最小双向覆盖 **77.89%**，各自两向也均有六方向；相邻实测 0.467–1.524 mm、0.226–0.499°。两份 `prototype/260817-native-pose-held-history/follow-return-r{1,2}.json` 字节相同，SHA256 `3115b24a901dada4cd608f731928bd96f773fd27f5ba01c18ac5b292130d7e44`。匹配仅在目标局部有支撑时估法向；这不是原生短步校验或真实提交。
- **领取原生只读验证。** 仅改 `SlamSample/TrackingV3SparseReplay.cpp` 的显式恢复探针。沿原 198 帧和一次因果初值观察到 206/207，经原隔离提交检查后，再接实际原源 208–213；每帧要求身份和输入 XYZ 指纹全等，原生 ICP 从探针上一个实测位姿起步，沿用上一步原生短步校验与历史 14 的固定验边，另加只读历史 16 验边。任一失败停止，不取离线跟随位姿。对拍普通报告与原关闭冻结，比较隔离前后账本、地图、发布游标与无源法向，另用错误后续指纹验证拒绝不出下一帧初值。此步不把 208–213 写入任何接受存储或积分，不改变产品规则、回环时序、P2 游标。

## 2026-11-24 · RTLC/P2：返窗原生点到点只读复核

- **原生拒绝发生在独立留出。** 260817 的源 206/207 候选、独立确认与隔离副本读回均和上一版逐字段相等。源 208 从副本实际读回的 207 起步，向历史 10 做原生点到点 ICP，15 轮、3,411 对应、残差 0.125 mm，通过普通相邻步校验。但固定历史 14 的完整双向覆盖为 84.50%/89.81%，匹配内 P95 为 **0.462/0.436 mm**，正向超出 0.45 mm；检测在此前停下，历史 16 和 209–213 均未评估，方向数也未测。不能用离线六帧通过替代原生结果。
- **三臂与合同。** Release 构建两目标、`TrackingV3ContractTest --group all` 和关闭/正确绑定/错误 208 指纹三组均退出 0。错误指纹在配准前停止；所有普通字段与旧关闭冻结逐项相等（关闭文件字节全等）。三组均提交 128/198、非起扫读回 127、返窗 0/8，输入与存储皆无法向。探针同一帧的账本、融合与发布计数、调度前后相等；普通回放每遇一个拒绝源仍正常记风险事件与发布尝试。对拍脚本先后修正拒绝行可能没有 retained 字段，以及两个不同帧边界的正常计数差；未重跑回放。命令和产物在 `dist/rtlc-p2/prototype/260817-native-return-tail/{off,bound,wrong_208}/receipt.json`；`verification-r{1,2}.json` 字节一致，SHA256 `ff0e57f7fb4a64cb991e132f7de2e20fbc4e4a38a48461a8b5f3eb843dd93131`。
- **仅领取同阶段的目标局部平面复核。** 只在显式 Sample 只读尾窗构造一个新历史 10 私有参考：沿用验边器的单帧局部目标平面估计，排除不支持面法向的中心；绝不补写输入帧或帧存储。保留 206/207 原生路径、相邻步校验、历史 14/16 的固定分母与原门槛。强制确认实际使用点到面，失败即停；不使用离线拟合的尾帧位姿，不接产品或回环图。对同一原 198 帧再比较关闭、正常绑定与错误指纹；这只能验证返窗几何，离开时序、可入图因子和产品放行仍待证。

## 2026-11-24 · RTLC/P2：返窗原生目标平面及中段断口

- **原生目标平面通过，只读。** 核对同版 `SlamSample` 的关闭、绑定、错 208 指纹三份回放收据及一致性报告。参考只从真实已提交源 10 的单帧 XYZ 估出 2,552/3,711 个有局部支持的目标平面。206/207 沿原路径，208–213 每帧从上一个探针实测位姿起步，均实际用点到面、无点到点回退且通过普通短步校验；真实历史 14 和 16 的整帧双向覆盖最小 **77.56%**、匹配内 P95 最大 **0.430 mm**，每次两向均观测六个方向。208 对 14 正向 P95 为 **0.384 mm**，上一轮点到点为 0.462 mm。错 208 指纹在配准前停。三组普通回放仍 **128/198**，返回窗 **0/8**，输入和留存均无源法向，探针没有写原账本、地图或发布状态。`prototype/260817-native-return-tail-planes/{off,bound,wrong_208}/receipt.json` 保存命令和报告；两份 `verification-r{1,2}.json` 字节一致，SHA256 `90a213b194b0b24786f9b1f4c6e944b32c3bc21cc14bc45535f6ff2112cd79cb`，回放二进制 SHA256 `2129c5f54924924c32483488d02b9f8de019cbeb4603e0615a7e0710d428df35` 与现存工件一致。
- **原纹理与 XYZ 短连仍断。** 既有两折契约在 18–34 补相邻及三步跨奇偶组合，有 16 个新合格局部测量；从源 10 可达的端点由 22 到 23，源 84 所在分量仍从 31 起，两者不通。没有独立的中段位姿或物理误差余量。`prototype/260817-prefix-aperture/cross-parity-gap/result-r{1,2}.json` 两份 SHA256 均为 `65b5cabe22bcba9f3c1b05f707fb6cccb74b72d4cb8708cb21f5155a3bd64372`。
- **阶段决定。** 当前工件 `TrackingV3ContractTest --group all` 退出 0。260817 的返窗前两帧隔离提交和尾部六帧只读几何均可复查，仍不能代替连续原生回放和实际离开证据。优先检查 23 至 31 断口能否从已有双目和 XYZ 取得不同于原双深度纹理匹配的测量，保留原门槛和整窗对照；物理误差界和预算待证。仍无可入图因子，P2 未放行，不进 P3。

### 260817 双目单侧深度未补齐中段断口

- **固定对照与分折。** 封存三个原局部真对照 20↔21、26↔27、32↔33、两个断口的 5/7 个候选。各目用病例原 `L0/R0` 和同病例校正，复用既有 SIFT/LK 与 9 像素去复用。每方向仅供体需要有支持的 XYZ；只用拟合折的供体 XYZ 和目标像素求 PnP，另一折用目标原 XYZ 与固定像素分别打分。检验两目、正反和双折位姿一致性。不读源法向、普通轨迹、原奇帧放行留出或返窗位姿。这是已有双目病例的局部诊断，不将双目归档或投影编码加回入口门槛。
- **两断口和对照均未通过。** 两次退出 0，早断口 0/5、晚断口 0/7，均没有合格三维位姿候选。三个已知相邻对照有四个单独的拟合/留出臂通过，但整对 **0/3**，对照的全目最大 P95 位姿分歧为 **0.684–2.849 mm**（同一组原点上的位移）。例如 20→21 左目的一折 57/59 通过 0.25 mm 留出，另一折仅 14/57；不能从单臂或大部分像素重投影通过推出独立定位。无合格的中段姿态，不串接轨迹。方案、命令（`python -B measure.py report-r{1,2}.json`，绝对路径或实验目录下执行）、实际 BMP/XYZ 哈希和结果在 `dist/rtlc-p2/prototype/260817-gap-stereo-pnp/`；两报告 SHA256 同为 `bf661ebcd40365ea056d88cac4ec4e1369238eefc69e85f4350b835e64e70fd1`。
- **保持阶段边界。** 该 PnP 路线连对照都未验证，不能给 84 或 488 证实离开；不要用它替代原两类负例或循环放宽门槛。可继续验证真实返窗八帧在私有账本内的提交次序、验边和拒绝副作用；产品放行仍需要同一窗口的独立离开见证、原生观察和固定对照。

### 260817 返窗八帧隔离写入试验

- **领取范围。** 只修改 `SlamSample/TrackingV3SparseReplay.cpp` 的显式探针。保留 206/207 既有隔离合同及 208–213 的原生点到面只读路径；只有原 8 帧按源 ID、XYZ 指纹和固定留出全部确认，才用这些不可变观测与实测位姿，在原 128 条记录的独立副本追加 129–136。两臂只差源 211 运动历史一次故障，比较重试和后续投影各一次；错 211 输入指纹的第三臂须停在测量前、整窗副本不启动。并以同版关闭臂核对普通账本、CUDA 积分、发布及调度。任何结果都不作物理离开、正式验边、入图或产品恢复证据。
- **归档侧检查。** 260817 的病例根和 `Upper` 都有同一病例标定；`pose_vis` 内的配对及位姿是旧优化输出，不含采集事件。已知本机 DSSI 日志目录没有 260817 当天的日志；病例顶层未找到逐源到达时间或暂停记录。未把归档写入间隔误记成实际扫描间隔，166–172 的采集状态仍待证。1535 本病例标定仍标记 `truth_validation_status: not_evaluated`。
- **八帧隔离提交实测通过。** 同版关闭、正确绑定和错误 211 指纹三组均退出 0。正确绑定组普通候选、206/207 原两帧隔离结果和 208–213 六帧原生只读复核与上一版逐字段全等。新试验在私有副本恰好追加 **206–213 → 129–136**；点图和输出投影各接收这八帧一次。故障组在源 211 已积分跟踪点图、尚未提交运动历史时停在 **pending 134 / committed 133 / output 128**，原序号重试后继续 212/213，输出游标到 136。两成功臂的八帧 XYZ、实测位姿、提交及独立重算序列指纹均相同，最终序列指纹 `6672761950730959852`。错误指纹组与正确组直到 210 的尾窗测量全等，211 在任何拟合前停止，整窗副本保持 `not_run`。
- **主会话与复现。** 关闭报告与原冻结字节全等，三组普通字段逐项全等，均为 **128/198**、返窗 **0/8**，输入/留存无源法向，原 CUDA 积分 128 次；隔离操作前后普通账本、地图和发布游标、调度状态全等。这里只验证 Sample 的私有点图和投影，不涉及 TSDF 换版或宿主输出。`dist/rtlc-p2/prototype/260817-native-return-window/` 保留 `run_verify.py`、预检、三组命令/报告和独立审计；两份 `verification-r{1,2}.json` 字节相同，SHA256 `fb672ba27baaaeffbb3d176e82e84d310d00fa20d1e40a5dc1dfb5dd8bbb0efc`，Sample SHA256 `782f98ddeb19951174f23fcd52b97cac707ac6e1303afd10da6221bd27a578f2`。Release 两目标构建、`TrackingV3ContractTest --group all` 和 `git diff --check` 退出 0。并行回放不作延时依据。
- **阶段决定。** 不将按同一历史 10 配准出的尾窗位姿当作独立跨子图验边，也不把隔离副本当原生恢复。下一步在同一 P2 验证返窗局部位姿只用返窗本身的相邻几何建立，历史锚仅定位整体坐标；仍用与跨段拟合不共原始帧的整窗留出，对比已有原生、离线和隔离序列。实际离开仍需可核实的同一窗口证据：260817 的 84 缺独立中段位姿，166 缺可核实的采集边界；1535 的 488 缺支撑名义 0.205 mm 余量的独立误差界。保留相似异牙、无回环和持续可见对照，无可入图因子，P2 未放行，不进 P3。

## 2026-11-24 · RTLC/P2：返窗相邻 XYZ 定姿与独立整窗留出

- **局部位姿不看历史。** 在 260817 只读取 206/208/210/212 的 `0.exr` 和本病例标定。三个相邻偶帧对均从恒等分别做正、反拟合，只在有足够邻域支撑的单帧目标 XYZ 估平面。三个相邻对原几何门槛均过，六个方向解都有六方向支撑；同对正反最多差 **0.187°/0.019 mm**（整帧质心）。以 206 为原点累乘，正反链最高 P95 点位移差 **0.050 mm**。封存局部链之后才用原 rank 1 历史候选初始化跨段刚体拟合；局部位姿固定，历史不参与任何单帧定姿。
- **返窗独立几何通过。** 两条局部链各复用原 A/B 偶帧拆分和两个拟合方向；8 个跨段结果在对方整偶帧全部通过原覆盖、残差、分布和方向检查，同链跨段四解最多差 **0.592°/0.037 mm**。换用从各自正反链传递的两套封存奇帧纹理定姿，最后才打开原 **11/13/15/17 ↔ 207/209/211/213** 全部 XYZ（两侧 **385,434 / 441,950** 个有限正深度点）。整窗 **16/16** 组合通过，不挑选解；双向覆盖 **87.60%–89.05%**，最大匹配内 P95 **0.380 mm**；整窗、逐相机串接和每相机分母均保留。原 **0.50 mm / 75% / 0.45 mm**、空间分布及种子退化门槛不变。正反测量虽分别求解，仍共享返窗帧；两个奇帧定位池共享光学和部分偶帧，不能当成 16 次独立采集。
- **原生对照及负例。** 同 Release Sample 和病例标定，从源 206 独立起扫，四个偶帧的冻结输入指纹与原长回放一致，**4/4** 提交、**3** 个非起扫源位姿读回，输入及留存法向均为零。归一到各自源 206 后，Sample 与两条纯局部几何链相比，原测点的 P95 位移差最高 **0.746 mm**、质心差最高 **0.705 mm**（源 208），超过原 0.35 mm 一致性门槛；此前逐帧对历史源 10 测量的隔离副本相差最高 **0.070 mm P95**，这只是数值交叉核对，不用来补主轨迹。260901 固定无回环 **24–31 ↔ 72–79** 的两条相邻定姿均可计算；原封存候选换坐标后，对方整偶帧 **0/8** 过门槛，任一整窗方向覆盖不超过 **61.37%**。1535 的相似异牙仍保留原生 **0/10**；固定窗缺第二个完整偶帧组，未宣称新方法也验了同构异牙。持续可见对照原样保留。
- **复跑与边界。** `dist/rtlc-p2/prototype/260817-return-adjacent/` 下有 `plan.md`、`inputs.json`、命令脚本和原生收据。从仓库执行 `python -B <目录>/measure.py local {1,2} <输入清单 SHA256>`，再依次执行 `seal {1,2} <输入清单 SHA256> --previous <local SHA256>`、`score {1,2} <输入清单 SHA256> --previous <seal SHA256>`。`run_native.py` 和 `audit.py {1,2}` 保存原生及负例对照。各命令均退出 0，四组复制结果分别字节全等；输入清单 `555268c4802764fda77bbd7e2756529155ef40844fc20ebe44e20579eaefe681`，`local/seal/score/audit` 分别为 `6f76461f77a07be2f5e129c24ff53318fccfe6d95b5d64143ff92984ce54e50b`、`2a63dddc2df3a2db4c97317374c7f020b4cbb7f211051e260962f5509713e87b`、`0f63dcb6be182a5790092f86c5edaa7b4912b703afebe9f4659e3a4f7397e985`、`43ace116076f45d7105f5cea2125957f0eaa75d7e19737005115365174b63253`。同一已构建 `TrackingV3ContractTest --group all` 退出 0；没有 C++ 或默认配置改动。并行诊断不用于时延验收。
- **下一步条件。** 只在 Sample 隔离路径，用返窗相邻的单帧支持平面复核原生测量，比对这次已封存的独立奇帧结果及对照，不按历史重复定姿，也不拼接独立起扫。原长回放仍 **128/198**，返窗 **0/8**。同一合格返窗还缺可独立复查的离开时序：260817 的 84 缺中段位姿、166 缺采集边界；1535 的 488 缺 0.205 mm 内的综合物理误差界。保持待证，无可入图因子、P2 未放行，不进入 P3。

## 2026-11-24 · RTLC/P2：Sample 相邻验边与早段断口

- **原生途径复现相邻测量。** 核对 `dist/rtlc-p2/prototype/260817-native-adjacent/` 的输入印记与同版 Release 工件。显式 Sample 探针只看 206/208/210/212 的无源法向 packed XYZ，以相邻单帧的有效局部目标平面从恒等分别拟合正反方向；不读历史、奇帧或已提交位姿。六次均实际使用点到面，按原覆盖、残差、分布和六方向门槛通过。两条原生链相同测点最大 P95 差 **0.079 mm**，同方向的离线链对照差不超过 **0.043 mm P95**。短测两份报告字节全等；错源 210 指纹时不测任何一对。
- **原整窗留出与对照。** 相邻链封存后沿用原跨窗候选及 A/B 偶帧分折，最后才打开原 4+4 奇帧的 **385,434 / 441,950** 个有限正深度点。原门槛下 **16/16** 全部通过，整窗双向覆盖 **87.60%–88.97%**，匹配内 P95 最大 **0.378 mm**。260901 固定无回环窗用同样的原生相邻定姿在对方整偶帧 **0/8**，最高覆盖 **61.50%**。保留 1535 原生异牙 **0/10**：原固定窗仅有三个可用的后窗偶帧，未改分折，也未宣称新方法已同构复核。持续可见对照不变。
- **普通回放和检查。** 核对关闭、相邻探针及原恢复探针的三份 198 帧报告，普通字段与原冻结逐字段全等，均为 **128/198**、返窗 **0/8**。原恢复探针输出与它的上一版全等；相邻探针的短测和长测除绑定哈希外全等。当前 `TrackingV3ContractTest --group all` 和 `git diff --check` 退出 0。另核对仅对 `TrackingV3SparseReplay.cpp` 启用 MSVC ASan 的两个短测收据：正确绑定完成三对，错误绑定不拟合，没有报告 ASan 错误；这不是全库 ASan、UBSan 或数值复现检查。
- **早段桥不成立。** 预登记的两路 23→25→27→29→31 和 23→24→26→28→30→31 不共享内部相机，均未贯通。23↔25、28↔30、29↔31 的几何支持不足；可评分最弱方向覆盖 **52.30%**，29→31 这一方向未得到有效点到面解。邻近 18→20→22 对照通过，正反链点位移 P95 差 **0.082 mm**。据此仍不能独立定位源 84，也不能把断口当成牙面离开。
- **复查与放行。** 从仓库运行 `python -B dist/rtlc-p2/prototype/260817-native-adjacent/verify.py audit 0ae8618d25fb2c0e96e992d90aaff0d0dc60a1352ed4ec2b357166ab99da1c9f`，退出 0；`verification.json` SHA256 `d7ad5921adadc545ee436ae92ba4bfa7f07da74ed6c52aad26913733f6831757`，成对 `score-r{1,2}.json` 为 `eb519a26f842d9f7080137f42103f3d1e31551f9280a70ec3c29efd86d0baed8`，`gap-result.json` 为 `65fdcdedc0090bd91121b2604bfdc2b1c47bdec461b8f5ff9c940fb8132df3d4`。此回放不作延时验收。本次核对没有改 C++，不产入图因子；P2 仍需同一真实返窗的独立离开证据与原生观察，P3 未开始。

- **补测登记（P2）。** 原生偶数路线已到 28，且 30↔31 通过，28↔30 是唯一失败段。以同一正式工件预封存两条未测短路 **28→29→30** 与 **28→31→30**，分别用真实源 29 或 31 作唯一中间相机；后一路按真实采集顺序只测相对位姿，再按同一坐标约定逆向组合。已有 30↔31 用来确认短窗测量可复现。仅用原 0.exr 与同病例标定，不读已接受位姿。原逐对门槛不变；只有双路通过时才比较原源 30 整云 3°/0.35 mm 的闭合，不从任一短路推断源 84 位姿或实际离开。
- **补测结果。** 同版 Sample 两次分别只读取 28/29/30 和 30/31；对应报告各字节全等，输入及留存法向均为零。28↔29 两向全分母覆盖 **87.67%–90.96%**，两向六方向通过；29↔30 的匹配内 P95 **0.368–0.441 mm**，但两组双向覆盖只有 **64.86%–67.81%**，拒绝。30↔31 的两向位姿与原通过控制逐字段相等。第二条短路的 28↔31 超过探针只接受相邻或隔一源的规则，拟合前以退出码 2 拒绝，因此该条未测，未放宽规则重试。只回测实际支持的相邻臂；`gap-followup/inputs.json` SHA256 `81ac0269f6ec0d239b909eba25ab1867fe85424629db95a934c86582ca96ffbe`，`finish.py audit <输入哈希>` 退出 0，`supported-audit.json` SHA256 `8eb8d1d4b58418eb2c32e403cecdf09d074c1e3ed33a5d17414817f53dacfa49`。
- **下一次验证条件。** 不再按同样方式逐对重试失配边。可先封存断点两侧各自可定姿的多视角局部窗口，用不参加拟合的相机和原全分母门槛检查是否有可靠的共同几何；即使桥接成功，也须单独验证目标实际离开、原生返窗观察和负例。没有新回环因子，P2 保持执行中，P3 未开始。

## 2026-11-24 · RTLC/P2：29–30 断口的双子图交叉核验

- **预登记。** 只在 `dist/rtlc-p2/prototype/260817-gap-multiview/` 做实验。断点左侧固定 26–29，右侧 30–33。A 用 26/28 ↔ 30/32（局部原点 28、30），B 用 27/29 ↔ 31/33（原点 29、31）。各自只用同侧两帧的双向原生测量定姿，恒等初始化跨段双向拟合，每个相机目标平面单独从支持充分的 XYZ 估计。各组位姿封存后，用 28↔29 和 30↔31 的同侧原生测量换坐标；后者只用于交叉评分，不进入跨段拟合。对方完整相机、整窗和逐帧沿用 0.50 mm / 75% / 0.45 mm 以及原空间分布、六方向和 3°/0.35 mm 一致性门槛。无可用解照实保留，不重分窗，不读世界位姿和原返窗留出，不改代码、配置或产品游标。
- **封存的拟合结果及单向评分预登记。** A 的 30↔32 点到面可计算，最弱方向覆盖 **70.34%–70.44%**，原门槛拒绝，A 不产跨段解。B 的两次局部定姿及两向跨段拟合完整，均六方向支撑，拟合收据已封存。主试验保留 A 拒绝。另仅作单向诊断：用右侧原生相邻 30↔31↔32 给待评分的源 32 定姿，左侧保留既定 26↔28；严格用未进 B 跨段拟合的 26/28 与 30/32 全分母评分，不重拟 B。30↔31 原来就用于换坐标；源 31 现在也用于同侧定姿，虽无跨段数据泄漏，但与 B 拟合共享一个相机，不作完全独立的 A 估计，只能回答固定 B 跨段结果能否推广到四个未拟合相机。
- **多视角拟合未在留出相机成立。** 31↔32 两向原生测量通过，保留源 26/28/30/32 的全部 **99,067 / 82,628 / 51,213 / 68,031** 个有限正深度原测点，再按原体素方法评分。B 正反拟合集点到面 P95 为 **0.126 / 0.155 mm**；四组固定结果在未参与跨段拟合的整窗上，双向覆盖仅 **47.25%–57.90%**（对应初值 26.16%–27.54%），单相机最高 **64.84%**，源 32 仅 **37.74%–38.34%**。四组的固定姿态信息矩阵两向仍都有六方向，但覆盖 **0/4** 通过；不能以方向数或拟合残差替代独立几何。A 未生成跨段测量，双折试验没有可用桥，不能外推为确定无重叠，更不能用来判定源 84 的离开。
- **复现与下一次条件。** 用原 Release 二进制逐一核对 **14** 份 Sample 收据，均退出 0，输入和留存源法向均为零；A/B 拟合、主评分和单向诊断各两次字节全等。命令从 `dist/rtlc-p2/prototype/260817-gap-multiview/` 的 `measure_gap.py {prepare,fit,score}` 和 `score_fixed_b.py {prepare,score}` 运行；配套输入清单 SHA256 `00409aaf5b000fbd3898d50498c8293955491bc00b6f2260b47c4463bbe4838f` / `04fec4e0ddc3edc92ba856588c1cd93a1b3d9a647c53625ae52568fada7d141e`，主评分 `6edde517e4421bcc5a140a4a72bd0968a8630c3c17f1988a19ae583b2458c92b`，单向评分 `65f2271cc4e5a84dbde8382ad4d0146c18e56d4e0095977ee8e170155a70c34b`。独立收据审计、`TrackingV3ContractTest --group all` 和 `git diff --check` 退出 0；未改 C++ 或产品默认值。这条短连不继续更换拟合初值或留出；优先回到已具备 50/50 原生提交和整窗几何通过的 1535，用已有同病例材料核对是否存在能独立支持离开的物理见证。现有标定仍未做真值验证，原独立位姿方法也未能定位 488；若无新证据，保持待证，改预登记有独立时序见证的其他已有真实窗。260817 原连续回放仍 128/198、返窗 0/8，未生成回环因子，P2 未放行，不进 P3。

## 2026-11-24 · RTLC/P2：1535 标定证据溯源与 260822 备选窗

- **本轮范围。** 核对 1535 源 488 物理余量对应的标定、量规档案和采集日志归属；同机名、同标定文件副本或回放日志都不单独提供该病例的时序真值。只读项目和数据归档。备选预登记 `2608221347_realTeeth_exp600` 与 `2608221350_realTeeth_exp800` 各自的 Upper。分别用病例根标定和同一已有偶帧外观/XYZ 粗召回程序，固定步长 4、间隔至少 28 与原几何打分，互不交叉使用帧。只读偶数的 0.exr、2.png；保持奇帧留出，召回结果只决定后续核对的候选，缺匹配不能作离开见证。
- **1535 同标定误差界待证。** 病例根、Upper、标定归档及两个 DSSI 显示回归夹具的 YAML SHA256 都是 `186d60dbef314073c320be0deb609988972527d0014b25b0e37720a3d22b9f55`，均为 `truth_validation_status: not_evaluated`。标定库所查 29 份命名含 calib 的 YAML 只有前述归档一份字节相同。305 帧的旧 6 mm 台阶量规确有物理读数，最大台阶误差 0.02262 mm，但其运行标定 SHA256 为 `755bb6a963a3f07001131d3ab823347456a57ab936ead4b3bee56d929a3e8db7`，且该测量不覆盖牙扫相机定姿和物理孔径，不能给 488 误差界。在所查本机两处可用日志目录的 126 份日志中，仅五份用 `LocalScanner` 引用 1550；没有绑定到 1535 当次采集的记录。488 有原 XYZ 与单张归档纹理，没有成对原曝光，原默认回放仍为 **50/50** 无输入和留存法向，精确几何报告哈希不变。固定台扫姿态下原和扩展画布的最小名义余量均为 **0.20506 mm**；不能当作物理余量已验。审计 `audit_1535.py {1,2}` 两次退出 0，报告 SHA256 同为 `6cd5ea9d39fd9d2c5ea66fe06666a1f4264953b88c6a41bc8df0496e1b0ce905`。
- **260822 偶帧筛查复现，预登记中段正见证。** exp600 查 **1,607** 个远距候选，两个纹理/XYZ 分折有结果 **7** 个，最好完整双向最小覆盖 **55.48%**；exp800 查 **452** 个，有结果 **1** 个，为 **128↔156**，最好结果 **72.25%**。相邻对照分别 **6/12、3/4** 有双折量测。各自有原始双目曝光 **459、164** 帧，病例根标定与本机 260804 档案字节一致；档案的 H0 拟合也未给 H1 物理真值。两组均无达到 75% 的偶帧粗测，不先选正例。另锁定 exp800 的 128/156 两端和 **130–154 全部 13 个偶帧**、相邻 120/122/124 对照，只用两端一致的原纹理/XYZ 特征逐帧找三视角同点。该检查可以确认实际共见；不足的帧记未知，不能据此判离开。所有原奇帧来自保留集，不打开、不重分窗。
- **三次重检测连相邻对照都不足；预登记备选测法。** 双向 SIFT 三视角复核中，相邻源 122 仅保留 **11/46** 个封存身份，13 个中段偶帧为 0–10/25，所有帧均达不到两折共同支持。原结论保留为未知。为区分特征重检测低召回和实际缺证，复用既有正反 LK 及局部深度支持条件，从原封存两端的同一批像素各自直接跟踪到原中段，要求两端在中段相差不超过 1 px，原两折空间、比例及 0.25 mm 门槛不改。无顺序位姿、不换同点、无结果择优，两臂分别保存；只用实际共见作正证。

## 2026-11-24 · RTLC/P2 260822 直接光流交叉复核

- **锁定输入与复跑。** 在 `dist/rtlc-p2/prototype/260822-archive-screen/` 分别执行 `python -B check_flow.py 1` 和 `python -B check_flow.py 2`，均退出 0，`flow-score-r{1,2}.json` 逐字节一致，SHA256 `09f3f001a290bde572de2cca634b645b62680b461dd115bc22ef786abc3366ca`。用原封存两端像素直接做正反 LK；18 张原 `2.png` 的图幅与旧光流内核边界一致，并验证 `0.exr`、纹理、封存清单和病例标定哈希。只读偶帧 XYZ 和纹理，未读源法向、奇帧或引入轨迹初值。
- **相邻对照未通过，候选 13 帧仍未知。** 120/124 对源 122 的两端各跟踪到 **19、22** 个点，同位置 **10** 个，深度支持和去重后仅 **5/46**，两折均不足。128/156 的 25 个封存点在中间 13 个偶帧只于源 152、154 分别留下 **2、1** 个有支持的位置，其余为 0。所有原分折门槛保留；没有正向共见证据，也不能由缺匹配判离开。不再用已失败的可见对照解释该段。
- **阶段决定。** exp600、exp800 仍只保留偶帧筛查；最佳覆盖 **55.48% / 72.25%**，奇帧保持未读。1535 的几何通过窗继续等待独立离开见证；260817 已有整窗几何但普通返窗仍无提交、时序未知。下一次优先用能核实同一牙区离开与返回的已有采集记录或同病例独立视域测量锁定原源 ID，再按原门槛检验；不要求新采或固定编码/点密度。没有可入图因子，P2 未放行，不进入 P3。仅生成离线报告并更新计划，没有修改 C++、默认参数或部署 DSSI。

## 2026-11-24 · RTLC/P2 260921 已有采集档案的受控筛查

- **范围与预封存。** 只读已有 `output2609210804_gp_5step_24/Upper` 和病例标定。历史自动候选表最大源号间隔 53↔301 只用于提案；封存 50–57 ↔ 298–305、相邻 50–57 ↔ 58–65，按固定间隔读取中段偶帧原始左右曝光。复用既有整窗偶帧双折、完整分母和 75% 门槛，保留奇帧与已通过的 1535、既有负例。只写 `dist/rtlc-p2/prototype/26092124-capture-chronology/` 及规划；不使用旧位姿作量测，不运行 DSSI，不改产品代码。先检查能否形成有独立支持的正例；相邻对照或候选不足时不打开奇帧。
- **先分清采集与回放。** 260805 首扫 0–64、下颌、续扫 65–204 出自既有 DSSI 本地自动复现的切段；没有核实原始采集发生同样切换，也没有在当前该病例根或 Upper 找到配套 YAML。只保留宿主历史线索，不用作 P2 离开证据。未启动 DSSI。
- **260921 原档与首个提案。** 根及 Upper 标定 SHA256 同为 `e8055001e7d9556045e65f86ec35249b2aba34d826d83eae10b098ab9eaf7eb1`，仍为 `truth_validation_status: not_evaluated`。固定的 27 个偶帧均有原双目曝光、XYZ 和纹理；用 `P_L` 对栅格复核的 P95 **0.120–0.204 px**，不代表物理精度。50–57 ↔ 298–305 的 **16** 个偶帧对无双折解，最优也只有 4 个互选对应；原图不能确认同一牙。相邻 50–57 ↔ 58–65 有 **3/16** 双折解，单对最好的两向最小覆盖 **70.15%**，两个整窗路线都没过。间隔缺源 246，不能作离开证据。`capture-r1.json` / `geometry-r1.json` SHA256 `833458fea692593832d8d17a7b055c1b7f743f507e7d0b2ea950c4f8f4e4fa8b` / `6fd8d8f12a1d998f371ddfd34cd47f0cd505eb9b296ce74a2f0dfa492e3f13e5`。
- **原图提案独立核对。** 100、244 都有相似前牙内侧及黄褐色边缘，132、148、164 的原左右曝光可见后牙咬合面。仅据此提案，固定 96–103 ↔ 238–245，两臂锚 98↔240、100↔244；全跨度原编号无缺。偶帧 **0/16** 得到双折几何，100↔244 仅 3 对互选，其余各对最多 7 个，均不足拟合。后窗 238/240/242 主要为另一观察方向，不能将源 244 的相似局部推广到整窗或确认为同一牙。原始取景是实采场景变化的线索，不能给这组候选的离开后返回签发标签。`anterior/{capture,geometry}-r1.json` SHA256 `4b68bc6aa2227da40cb4cca76f620d3ab16b5ac2e73af43312befdbaf5d12ce9` / `1d74f4d5771bbbca48b7215615a0b09bce0f5bcb1633adc09860835dd24ac15c`。
- **复现及游标。** 在实验目录及 `anterior/` 分别用 `python -B screen.py capture {1,2}`、`python -B screen.py geometry {1,2}`；各运行退出 0，对应报告与图幅两次字节一致。没有打开奇帧或将这些档案送入 V3。保留两份失败窗及原相邻对照，不改范围或门槛追分。1535 跨段几何保持通过、源 488 独立离开见证待证；260817 原普通返窗仍无提交。未来优先寻找已有材料能核实完整同牙回扫窗的原始帧段或采集记录；旧算法提案、单幅相似或人为切段都不能放行。无可入图因子，P2 未放行，不进 P3。仅新增离线生成物和规划记录。

## 2026-11-24 · RTLC/P2 保留全部提交的精确原生分窗

- **领取范围与退出条件。** 同一默认 50 帧提交的现有三窗报告中，保留了两端 462–469/504–511 和中间 484–491，但省略 26 个真实中间提交；即使全通过可见检查也无法判定连续。完整默认布局又把返回端点移到 502–509。本轮只改诊断专用 `RevisitSubmaps`、`TrackingV3RevisitReplay` 和合同测试：冻结清单可声明显式子图起始源 ID，仍按原完整接受序列、原位姿、交替整帧分折和体素建子图；不改几何、时序规则或产品默认。对 1535 预封存窗口起点 462、470、478、484、492、500、504，逐个核对 50 个原源 ID/提交序号和两端拟合/留出不变，保留既有无回环、异牙及持续可见对照。可区分缺上下文与有完整观测仍待证；失跟、低匹配和几何接受均不证明离开，不生成入图因子。
- **完整回放与对账通过。** Release 构建 `SlamSample TrackingV3ContractTest` 和 `TrackingV3ContractTest --group all` 均退出 0。`native-default/complete-timeline/frozen-full-window.json` 绑定原 50 帧回放和原逐帧 XYZ 审计，清单 SHA256 `5152212f547188958dd585512a98fe1ce2318e770e7d8d80271167eb5cc144c2`。`SlamSample --revisit-submaps` 复跑两次均退出 0，报告逐字节一致，SHA256 `81d2e688e01861b2bebf66f5edebf9a26420b887459cf9c182c42450c9b30835`。7 窗唯一归属覆盖源 **462–511** 和提交序号 **1–50**，50 帧无输入及留存法向；分窗锚与相对位姿回组世界位姿的最大矩阵元素差 `1.29e-5`。首窗、末窗和 484–491 与旧精确报告的帧、局部位姿和拟合/留出逐项相同。缺首窗或重复起点的清单均退出 8，不写报告。独立对账 `verification.json` SHA256 `990767c983c4c93f0dc4fbda2d45b7e9ce39e62079a6f1220d464a9be09e113a`。
- **时序缺口定位到 484–491。** 固定 462–469 ↔ 504–511 的整帧留出覆盖 **1,737/2,087（83.23%）/1,823/1,939（94.02%）**，P95 **0.332/0.313 mm**；候选除窗 ID 和时序计数外与旧报告一致。5 个完整中窗有 **4/5** 获共同可见支持，唯一未获支持的是与旧三窗逐项相同的 484–491；先前少上下文和现在有完整提交但无法判明离开仍是不同情形。持续可见对照 1535 550–680 的 7 个几何通过边仍均为 `continuous_support`（614↔654 为 4/4），1535 异牙及 260901 无回环仍各 **0/10**；三个报告逐字节等于各自原 `fit-footprint` 报告。正例仍 `departure_unproven`，无可入图因子。
- **预封存下一项诊断。** 唯一未决中窗 484–491 里已有固定台扫偶帧留出结果；选全部尚未做同方法台扫定姿的中窗奇帧 **485、487、489、491**，另保留已知仍入名义视野的 498 作原法对照。只有中窗帧作新诊断，两端原帧及奇帧几何留出不动。复用同病例固定台扫、标定、共同牙尖样本、两折独立射线及相同像素/空间评分规则；先检验定位再报告各折名义出界余量。没有物理误差界就保留待证，样本内拟合和名义出界均不作运行时证据。只写生成目录和实测记录，不改产品。
- **定姿复跑与名义孔径。** `prototype/1535-mid-aperture-unmeasured/probe.py --out <新报告>` 只读 5 帧 `0.exr`，不用原生 RT 作初值；两次均退出 0、报告逐字节一致（SHA256 `e20fee797f26a251847afe496372393434a18c18a84e6b7f47015c8940b546a1`）。487、489 两折在另一整折的射线支持率最低 **98.56%/99.16%**；四组固定牙尖样本 × 两折定姿均全出名义视野，最小半空间余量 **0.10123/0.11027 mm**，扩展画布结果相同。加上 488 已有的 **0.20506 mm**，名义全出界从单帧扩为连续三个源 ID。485、491 仍有部分点名义入界；498 与旧对照逐项一致。这些是同标定和固定参考下的观测，不能把分折一致性当成真实误差上界。
- **原采邻帧短步及反证。** 预封存 `prototype/1535-short-step-missing-middle/plan.json`，仅取原 0.exr、2.png，无原生 RT、台扫、源法向或端窗留出输入。原三折 LK 独立 XYZ 核对中，486、490 → 487、489 的四条短步正反都过；488 接向 486、487、489、490 的四条全部拒绝。486↔490 与 492↔494 对照正反过。然后固定两个台扫锚和全部短步的正反、拟合折、共同牙尖折，**不择优**地投到目标帧：487 有 **16/64** 种、489 有 **32/64** 种仍有点入名义视野，最差有符号余量 **−0.022/−0.491 mm**；相对直接台扫定姿的最大位移差 P95 为 **0.714/0.950 mm**。486、490 的部分入镜对照均 **32/32** 保留。短步及传递报告各复跑两次、退出 0、对应报告字节一致，SHA256 分别 `ef39948ab95d866f1624b498bbbf08b44925cbc5ed6895e5cd900d5dddc1a3aa` / `51b149dbac52603bbbc04a78022df84f27d6ab62e307bba0a00ae416daeb4c42`。不能据此判定实际仍可见；独立估计不足以复现出界。
- **工具范围及决定。** 本轮分别运行完整 Release 合同及现有分窗合同的独立 MSVC AddressSanitizer 检查，均退出 0；本轮未做 UBSan。核对工件 SHA256：Sample `68d3c85dc40bd053a4c5f0a1ac0e6bda2e5eef08b341eca3dfc5517799917396`，合同 `ecb54ed0ca5a748cea8609a4556c2a04a8f52f388a55061ceb72bad6fa2d3e19`，Slam `6f07cc4fc26ff99ca4d93a31df11a1f3c08793bd10aefc613b75eb65da06d264`。1535 这个原生候选仍是 `departure_unproven`；其可复核的几何用于对照，不凭小孔径余量入图。下轮优先用已有 1535 2370–2418 的离开场景，检查并复验原固定留出中的反向覆盖缺口；或使用已有档案的独立场景标注筛出同窗满足几何和时序的候选。原门槛、全部留出与三个对照保持，P2 未放行，不进 P3、不部署。

## 2026-11-24 · RTLC/P2 1535 短重访的覆盖缺口归因

- **范围与预登记。** 保留源 2370–2377 ↔ 2402–2409、44 个原无输入法向提交、原生候选及 0.45 mm 体素奇帧分母。先独立复原原生整窗样本数、0.50 mm 内对应数及匹配 P95；不利用任何留出重新拟合。再固定源分母，将同一批目标奇帧只读为 0.25 mm 体素和未缩减 XYZ，量化体素可解释部分。对余下未匹配点，用每张目标原始栅格的名义视域、正深度和同射线深度分开汇报：出界、无有效观测、可能遮挡或深度分歧。借 1535 主用标定的扩展左目画布与实际原 XYZ 包络，核对出界余量；这些是固定姿态下的诊断，不用于宣称物理误差。用已有两折台扫偶帧位姿交叉复核、另用完整 462–469 ↔ 504–511 做同病例几何通过对照。目标：判断该优先补采样、局部定姿，还是要另选实际共同可见更充分的观测；不改既定 75% 门槛、不改产品、不生成入图因子。
- **全分母反向缺口归因。** 固定原候选和奇帧分母，独立还原原生 **1,541/1,699（90.70%）/1,827/2,711（67.39%）**、P95 **0.312/0.436 mm**。目标体素改为 0.25 mm 的只读对照反向为 **1,863/2,711**；乐观地并入同一四帧全部原始目标 XYZ 后也只有 **1,917/2,711（70.71%）**，离 75% 仍差 **117** 点。余下 **794** 个无原始近点的样本中，**511** 个在所有四个扩展左目视野之外，且按该次对准和原观测包络计，出界余量大于原 **0.50 mm** 匹配半径；另有 69 个仅在名义原栅格之外，46 个有前景深度支持的潜在遮挡，106 个和已测深度分歧，62 个未归因。这不证明设备物理孔径或时序。完整 462–469 ↔ 504–511 同病例通过对照也精确复现，反向 1,823/1,939，扩展视野之外且远于 0.50 mm 的反向样本为 0。
- **另一套定位复核同一问题。** 已封存的两折台扫偶帧位姿及全部偶帧 0.exr，分别是 **1,564/2,399、1,557/2,391**；乐观原始目标并集为 **66.69%/66.67%**。分别 **657、655** 个早窗样本离所有返回视野大于匹配半径；固定两组名义姿态下，即使其余样本都能找到原始测量，反向都只有约 **72.61%**。两折同用一个台扫与标定，此诊断不能替代原奇帧验收、不能证明任意相机姿态都达不到门槛，但说明低覆盖的主要来源不能只靠在固定窗提高点密度解决。`coverage.py` 首次复算用通用矩阵逆，台扫 P95 差 7.1e−6 mm 被检查拦截；改用既有刚体转置公式后原计数和 P95 均复现。`prototype/1535-short-coverage-cause/report-r{1,2}.json` 各退出 0、字节一致，SHA256 `89f643e8e5c8662b7b127deba1370e46a7478013f1052fd743c086d3e41bc514`。
- **预登记相邻真观测的作用。** 只用原接受序列中最靠后的两个新增偶帧 2410、2412、原两端的八个偶帧及同病例标定。固定早窗分母、原跨窗初值和原四个返回偶帧，分别检查两个辅助偶帧能补多少真实共同面。原生已提交位姿与两折固定台扫配准分别报告；台扫初值只由 2406、2408 同侧台扫锚与原局部位姿传递，按训练折成本选择，另一折验定姿，不按跨窗分数选择。补充观察不足则停止为原窗反复改配准；观察足够仅说明可以预封存一个新的真实返窗，不改变原奇帧验边或视域待证项。

- **相邻真观测复跑。** `python -B dist/rtlc-p2/prototype/1535-short-coverage-cause/adjacent.py <新报告>` 各用原窗八个偶帧及已提交的 2410、2412，只读这十帧 `0.exr`，核对冻结接受序列、同病例标定和源哈希。台扫两折定姿按同侧锚初始化后，只凭训练折挑选，另一折射线支持通过；2410、2412 的双折点位移 P95 分别为 **0.0033/0.0129 mm**，各自留出第一交点 P95 不超过 **0.105/0.131 mm**。这核对固定参考内的定姿与射线，不给出物理误差界。
- **结果与分流。** 在原生位姿下，两帧对原本无近点的早窗偶帧样本各补 **104/133**，交集 **80**。把原体素近点、原始返回点及辅助原始点全部计入的乐观并集为 **1,918/2,606（73.60%）**；两折固定台扫分别 **1,757/2,399（73.24%）**、**1,752/2,391（73.27%）**。离 75% 分别还差 **37/43/42** 点。用原体素规则重新生成目标的实际覆盖更低，为 **70.64%/71.78%/71.60%**。两次均退出 0，`adjacent-r{1,2}.json` 字节一致，SHA256 `44f05c99bab68bdc715b72a39cc06c19ec99e54ffee7dc5d6fca3448c643329c`。
- **阶段决定。** 辅助两视角确实补到共同面，在三个固定对准下仍不足以为这个短窗重选候选。保留原奇帧正式结果，不再在该固定窗调配准。转查已有连续归档中共同视野更充分、并有独立离开或返回证据的场景，再按原法封存新窗和对照。未改 C++、产品参数或阶段游标，无可入图因子。

## 2026-11-24 · RTLC/P2：260828 上颌归档的时序与偶帧筛查

- **归档与时序。** `D:/Data/output2608281432_realTeeth/Upper` 有 320 个源目录（28–364，缺 29–34、300–310），320/320 有命名成对的 L0/R0 原曝光；根目录和 Upper 的 `calibParams.yml` SHA256 都为 `3c708ab385420ca162c218909e3748f2a3b1a27504dde933c6b122065e0a4d85`。先从 28 每 8 源 ID 展开缩略图，计划 43 帧，实际读 41 帧的原左右目第一曝光及 `2.png`；此步不读 EXR、旧 RT 或重建产物。`exposure-inventory.json` SHA256 `675f646e63264157543c384d25b8e3353ac71245f9e998c60223c75ed3b4146d`。44/252 看见形状相似的后牙咬合面，100/196 看见相似的有色沉积前牙组；前牙候选中段 148/156/164 显示后牙和软组织，足以筛方向，仍不是牙位与实际退出的最终标注。
- **偶帧粗筛。** 在读 XYZ 前固定 40–47 ↔ 248–255、96–103 ↔ 192–199、80–87 ↔ 208–215 三个候选和 40–47 ↔ 48–55 持续可见对照。只读 28 个端点偶帧的 `0.exr` 与配套纹理，核对实际源 ID、读数及哈希，按病例 P_L 回投的最大单帧 P95 为 **0.3314 px**。复用已有完整偶帧体素和逐相机分母、两条定姿路线及 0.50 mm / 75% 门槛；三候选和持续可见对照均未达双路全窗几何，奇帧未打开。两次捕获 JSON 和两次几何 JSON 各字节一致，SHA256 分别为 `257c261bbebf3274d0873b20701d4a5d937a31df55fe4436dd09475d0f69c340`、`37c1bbcf975dbc60aa70fa882200bf437c6c92001b7b3ee3d9328d2289fe2d7a`。
- **可区分的线索。** 96–103 ↔ 192–199 有 **7/16** 对通过两折配对，**3/16** 的两折双向整帧覆盖超过 75%，其中 100↔198 最弱方向 **89.10%**。但 96↔192 缺合格桥，唯一齐全的 100↔196 路线全窗 **82.49%/59.75%**。持续可见对照有 11/16 对通过两折匹配，但两条路线也缺桥或局部定姿；证据不能把其他失败解释为不存在真返回。
- **再登记一个偶帧窗。** 原结果和奇帧留出都冻结。最强的实测单对落到原返回窗后部；只检验后移 4 源 ID 的 **96–103 ↔ 196–203**，新的未测视角恰为 200/202。使用完全相同的捕获封存与偶帧几何评分，保留原对照与门槛，不因结果不足再逐帧滑窗。这一组即便达门槛也只是候选，后续须同原生提交及独立整窗留出核验。
- **后移窗结果。** 96–103 ↔ 196–203 两条预定跨窗桥均有解，但两条路线分别缺后窗 **200/202**、**196/202** 的局部定姿；不能计算全窗分数，未继续滑窗。`refocus/{capture,geometry}-r{1,2}.json` 各两份字节一致，SHA256 `95185f49d7289da764bd814f2b1cb53377f1ba22dcfc2c93d54014c0adf26bdd` / `d6a7e186571cd406e6673c73b4ec38f95797edd72139482624cbef9b15ced688`。
- **原生窗内测量预登记。** 只用 96/98/100/102、196/198/200/202 和持续观察对照 40/42/44/46。以同一 Release Sample 的 `xyz_adjacent_plane_probe`，从恒等分别测同侧相邻偶帧的正反位姿，目标法向只从有支撑局部 XYZ 算。核对源哈希、SlamSample / Slam / 配置摘要和输入/留存法向计数。用原样重复两次并对同短回放的关闭探针对照。只在两侧及对照均完整、正反走同窗的整帧位移差满足原 3°/0.35 mm 门槛时，用原封存的 96↔196（折 0）、100↔200（折 1）跨窗桥评分；只替换窗内定位，不重估跨窗桥或读原奇帧。
- **原生相邻探针复核。** `native.py {prepare,off,r1,r2}` 和 `native_audit.py <新报告>` 绑定同版 Release 工件、配置及 12 张实际偶帧 `0.exr`，均退出 0。早窗与持续可见对照三个相邻对各两向通过，原生正反链点位移最大 P95 **0.059/0.058 mm**。后窗三个相邻对没有一对双向通过；五向未得到可用解（迭代 0，但有 **1,942–2,772** 个受支持目标点），另一向 202→200 有点到面解但同对独立覆盖拒绝。三组短回放分别提交 **4/4、3/4、4/4**，开启探针前后所有普通字段相同，输入及留存法向均为零。未评分跨窗、不推断物理离开。两份审计字节相同，SHA256 `5d2e8d094ce48bb058bd9b6730df0ebfaf19c9530a9d14a8bbd3ad63f861bc86`，封存索引 SHA256 `7fc5a355e96eaff6d39bd93a442fbebeb37ee64a73139770889644ac2e0c35ca`。
- **原连续回放预登记。** 单次连续送入 **96–203** 的 108 个真实 `0.exr`，同一已验证工件、病例原标定、Sample off 4096 配置；不给外部位姿初值、不加探针，不改产品。只报全部源 ID、接受与世界位姿、失跟区间、入口/留存法向和原始文件绑定。正式回放中奇帧按真实时序进入 V3；不打开奇帧做跨窗拟合、选择候选或量几何门槛。目标只区分隔一源的局部探针失败与原连续轨迹能否提交固定早窗 96–103 和返回窗 196–203。
- **原连续回放结果。** `SlamSample` 退出 0；108/108 输入仅源 `0.exr`，**48/108** 提交和世界位姿，**47** 个非起扫源 ID、XYZ/UV 指纹及留存读回通过。入口和 48 个留存均无源法向。提交区间为 **96–126、172–177、179–185、200–203**，失跟区间 **127–171、178、186–199**。早窗 **8/8**，返窗仅 **4/8**。127 的细配有 3,338 对、残差 0.48 mm，仍被姿态校验拒绝；日志在 129 起显示后续恢复的 `mapMesh` 因旧 TSDF 要求有序图像布局拒绝，特征未开始。这不等于 127 的首次失败由恢复导致，也不等于 200 的接受已证世界位姿正确。首版封存驱动在 Sample 正常退出后误查了不存在的留存汇总字段；保留同一原报告，用逐行法向、计数和指纹审计通过，没有重新回放。`continuous/input-seal.json` / `continuous/audit.json` SHA256 `8c385e15fdb7d4954a7570ffadeed8f3c4e4b08c23c42345910c8b5794f85d7f` / `29d83e3d4e3603c33f5095ff8eb3208d690ac1218649220e332613ffd27b4faa`。同版 `TrackingV3ContractTest --group graph-optimization` 退出 0。
- **已提交后缀的位姿核验预登记。** 只比较已提交且已用于前一轮偶帧测量的固定 100↔200。原生变换从同次 `worldFromFrame` 相消，不重拟；独立变换是预封存的两折原始局部 XYZ / 纹理测量。用两帧完整 XYZ 按同一体素分母报双向覆盖、匹配 P95、角度和点位移差，确认回到可测同牙表面的前端提交是否也给出与该独立测量相容的位姿。该单对诊断不替代整窗验边，不用新奇帧或更换候选。
- **位姿分歧实测。** 原始 100↔200 整帧在提交 RT 下双向覆盖 **26.25%/20.83%**（200→100/反向）；两个冻结测量为 **77.45%/74.34%**、**76.52%/72.21%**。两折相差 **2.763°**、相同 200 原始点的位移差 P95 **0.313 mm**；原生相对位姿对两折分别相差 **20.525°/18.777°**，点位移差 P95 **5.432/5.422 mm**（质心差 **4.372/4.386 mm**）。这表明返窗有提交并不代表正确对齐；它仍是单偶帧对的诊断，两个测量都未在双向到 75%，不作绝对位姿真值、跨窗验边或离开结论。`continuous/return-pose-r{1,2}.json` 各退出 0、字节一致，SHA256 `0f0247d13dbeb8f47b96383f398e75ddf487efe6ae50f584623401650bc431e5`；原连续回放报告 SHA256 `805c17dff7cde870db63179fcfb3fe0847e6102684beb5f60418641f3a16a170`。
- **下一次范围。** 不再调 1535 固定短窗，也不缩 260828 返窗为后四个已提交。优先在这个有不同中段实际画面的归档中，固定原 126–129 拒绝区和 196–203 返窗，分清首次普通拒绝、后续旧参考拒绝及源 200 的位姿选择。若明确需要返窗恢复，复用已有隔离 Sample 的历史 XYZ 参考、独立校验和下一真实帧确认；候选只给初值，保留固定未参与测量的整奇帧、同窗时序和原两类负例。P2 未放行、无可入图因子；没有改 C++、产品默认、部署或进入 P3。

## 2026-11-24 · RTLC/P2：260828 首次拒绝与返窗位姿追踪

- **领取范围。** 保留原 96–203 连续回放、两端 96–103 / 196–203 全窗、奇帧留出和原对照。同版 Sample 只用 `--trace` 追加源 125–130、171/172、185/186、195–203 的流水线及精配候选事实；移除该字段后必须与原 108 帧报告逐值相同，否则不归因。首个 127 决策和 200 再提交分别核对普通候选、上一个已提交源和 ReLOC 阶段。无产品配置或算法改动。
- **首次失跟的独立量测预登记。** 只用不在两端几何留出的源 125–129 的原 `0.exr`、配套纹理和同病例标定。固定 125↔126 连续通过对照、126↔127/128/129 上一提交对照、127↔128、128↔129 原相邻。只用真实纹理互选和按格分折的 XYZ 刚体量测，不读 V3 位姿来拟合或筛匹配；固定结果再用同一整帧体素、同一原门槛报告覆盖、相容度和 P95。只有独立局部变换两折相符时再与原生追踪的初值、输出、裁决及真实点比较。局部量测不当世界位姿真值或离开证据。
- **基础追踪与独立局部对拍。** 19 个固定源的追踪报告 SHA256 `b81cb68a03619904999752e3536a974ce53b9c50e113450be12e077c23d394ce`；移除 `sourceTrace` 后与原报告逐项相同。127 的 fine 诊断输出退回约 **0.797 mm** 的初值（有效迭代 0），流水线实际校验的是另一内部 ICP 候选，相对真实上一提交 126 跳 **9.514 mm / 5.055°**，`LargeJump` 拒绝；128 跳 **19.314 mm** 也拒绝，均还未调用 ReLOC。129 还是 `LargeJump`，后续 ReLOC 才于 `mapMesh` 拒绝 packed 布局。200 则以普通点图 ICP 在上一提交 185 的基准上走 **4.432 mm / 2.961°**，两候选并列、未尝试 ReLOC，不能归因于择优把另一个正确候选丢掉。独立局部测量两报字节一致，SHA256 `90c06ddfea6867d2ef9f17ee92fd3439e74b50a0ef823912bb03bb158c9a935b`。126↔127 两折步长 **2.556/2.271 mm**，最弱整帧覆盖 **84.58%**，两折点位移差 P95 **0.071 mm**；127↔128、128↔129 及 125↔126 对照也各两折达原整帧覆盖。126 直跨至 128 最弱约 **73.8%**，至 129 没有两折合格解；图像持续好不等于从陈旧锚直接找得到。
- **初值与恢复的隔离反事实预登记。** A：只截原 **96–130** 输入做独立 Sample 回放，核对截至 126 的每帧与原冻结全等，固定 126↔127 的折 0 给原生一次候选初值；折 1 及整 XYZ 仅评价同帧输出。不允许注入位姿直接提交、不改校验或强制择优。B：复用原 **96–203** 和原所有提交，先用 100↔196 已封存折 0（两向原整帧均超过 77%）作为历史 100 的单个因果候选；源 102 是固定独立历史评分，196 的候选绝不使用 197 或后续。只有原生实配及源 102 全分母门槛通过才让真实原源 197 做下一次独立原生确认。只读使用 `xyz_recovery_probe`，不追加提交、不写新可见地图；普通报告必须逐项等于原冻结。保留整个返窗和原奇帧几何，197 只作为因果确认输入、仍不参与候选拟合。
- **短前缀和历史探针结果。** 同版三个 Sample 进程均退出 0，输入/留存无源法向。关闭组 127–130 **0/4**，只提供 127 的一次初值后 **4/4**；截至 126 的全部帧逐字段相同。127 的原生 ICP 实际迭代 15 次，未直接提交输入初值，实际选 **1.416 mm** 步长、残差 **0.284 mm**（原拒绝拟合统计 **0.484 mm**），ReLOC 未用。历史探针 196 的 15 次 ICP 产生 **0.117 mm** 拟合残差，但独立历史 102 固定全分母只有 **71.73%/76.17%**，第一向不达 75%，拒绝 196、不测 197。前后普通回放字段、44 个提交、积分计数和发布游标不变。`interventions/` 的关闭、127、196 报告 SHA256 分别 `9f021b70c48598885ec603f3452c30675883ffc3f6e48a0c00b1379451f7797c`、`565567b97d2f20e05602123f4a280437aad78bb0a71b1c2cd90b61ea9643830d`、`39300f03d32f369103c03b1d0672d00a64b082e2b75949bc4ee06749614a9fb0`。
- **传播实验预登记。** 在同一完整冻结清单 96–203 重放一次，把只绑定 126/127 的同一物理初值用于 127；绑定变化限完整清单哈希。无新增干预、无调门槛或强制择优。比较至 126、127–130 已复现前缀、随后失跟和两个原端窗的接受及读回，所有后续世界位姿只由原生流程写出。短步准确性用前述独立折固定几何量测；196 的覆盖缺口只用固定历史 100/102 与原 196 偶帧检查，分别评初值与实配位姿、原本历史相对位姿与已封存的原生相邻独立正反位姿。不更换历史评分帧或奇帧分母。
- **固定几何核验。** `intervention_audit.py` 两次通过并逐字节相同（SHA256 `26c3c29c6d83a996a857bbddc144364030237b0b14bdad31423a04caa1670f3e`）。127 的补救提交在固定全帧 **83.80%/88.88%**，与两折未用于原生优选的实测同点位移差 P95 **0.340/0.346 mm**；128→127 约 **0.982 mm**，129→128 约 **1.199 mm** 且整帧只 **68.87%/72.03%**，不能把接受视为整体误差消失。196 对历史 102 在原生相对位姿下初值覆盖 **71.51%/75.99%**，原生实配 **71.73%/76.17%**；换成已封存的两个相邻 XYZ 定姿，实配最弱方向仅 **73.43% / 73.21%**。两套相对位姿和原历史相对位姿差约 0.47 mm P95，单独这一项不能解释低覆盖；不重选历史评分帧。
- **见证先不借纹理的相邻测量。** 仅原 125–130 连续 `0.exr`，用此前确认的 Release `xyz_adjacent_plane_probe`，关闭短臂用于实际 packed 指纹和普通报告对拍；探针只在有支撑的单目标局部估法向，从恒等测正反，不读全局位姿或 RGB。要求原逐对双向覆盖、信息方向和整帧正反一致性，逐对与已封存独立实测比较。其目标是判断能否将只在 127 的外部诊断初值换成可推广、纯 XYZ 的局部观测，不在该命令放行正式入图或重放奇帧端窗。
- **全程传播和纯 XYZ 路线。** 同一 127 初值放回相同 96–203 清单，普通输出到 126 与原回放逐项相同，到 130 与短前缀实验逐项相同。真实无源法向提交由 **48/108 → 92/108**，91 个非起扫位姿读回通过；拒绝剩 135、179、186–199，返窗仍 **4/8**。全长报告及审计 SHA256 `8d1a7eb097cd93935d53d03ed687cd61d34d8c08aa04ea041ae55d3e97e9afb2` / `96be6f1ff129fcdc073cd6137c1c1a16e214a0bf03dcba65fd3e074cc75bf1bc`。125–130 的五个相邻纯 XYZ 原生正反均通过，最低双向覆盖 **83.12%**；两方向四个已独立核对的步长在全部测点与纹理 XYZ 两折相比，最大位移差 P95 **0.191 mm**。只读探针两次字节一致，且普通短回放与关闭组全等。`local-xyz/scores.json` SHA256 `016836790a85cc003dd1602cf069973929c62c345c2995c3d72e80355d632f57`。
- **领取 Sample 因果初值实现。** 仅在已有 Sample 的显式 prior 清单入口增加真实相邻 XYZ 测量模式。用当前输入和上一条已提交且源 ID 相邻的观测，复用原生点到面/同对几何检查；两次各自从恒等起步，须都通过原覆盖及信息方向，正反点位移一致满足现有 3°/0.35 mm 约束。通过只产生候选初值，原 ICP、候选比较、姿态校验和提交不改。绑定运行文件和 packed 几何指纹，失配或不满足相邻不生成候选。实验只用 126→127 与 126–130 两个已登记序列，和同源、同构建关闭组对拍；不得借原纹理、参考答案或后到帧制造初值。保留两端奇帧，后续再判断是否能消除 186 阶段的中断。
  - **接手核对。** Sample 同时已有一次初值、只读相邻探针和单独绑定的择优反事实；新模式只在 Sample 复用相邻测量，保持三个旧入口各自的语义。固定清单只允许当前源与最新已提交且相邻的源验证 packed 指纹后实测；缺提交、错指纹或验边失败均不影响普通流水线。源码改动限 TrackingV3SparseReplay.cpp，验证面包括清单失配与已存在的两条相关回放路径。

- **全程传播预登记。** 短前缀的单步臂已由 31/35 增至 35/35，127 的普通 ICP 有 15 次实迭代。接下来固定原 96–203 连续清单和同一 Release 工件，只启用已经登记的 126→127 单步模式，与全程关闭组同输入对拍；不在后段添加初值。比较至 126 原提交、至 130 短回放、全程源 ID/读回及 186–199 和原返窗。另以只读相邻探针看非端窗源 184–188，和同小窗关闭组对拍，先确认 185→186 是否有完整双向 XYZ 解。两个端窗、奇帧留出、负例及 P2 证据门槛均保持。

## 2026-11-24 · RTLC/P2：Sample 因果 XYZ 初值

- **实现。** 增加显式 prior 清单 `kind: xyz_adjacent_plane_prior`。与只读探针共用清单和点到面测量；前一源须是最新提交且源 ID 相邻，两帧的实际 packed 几何、无源法向、清单/配置/病例标定均核对。正反各自从恒等开始，须通过同对整帧覆盖和可观测方向；3° 及两端整帧点位移 P95 0.35 mm 门槛都通过才给候选。普通参考、ICP、择优、校验和提交仍由原流水线决定；其它候选保留。所有改动仅在 Sample 回放代码。
- **同构建短回放。** Release SlamSample / TrackingV3ContractTest 构建和 `TrackingV3ContractTest --group all` 退出 0。固定 260828 源 96–130 的关闭组与原记录字节相同；只给 127 或在 127–130 全给，均由 31/35 到 35/35（34 个非起扫位姿按原 ID 读回且无源法向）；至 126 普通字段全等。初值由当帧 XYZ 产生，正常 ICP 在 127 迭代 15 次，读回位姿与初值不同。127 的最终整帧 83.10%/88.36%，对两折独立量测同点位移 P95 0.418/0.425 mm，不能当高精度定姿。连续臂 128 / 129 的两折误差为 0.159–0.165 / 0.137–0.169 mm，仅给 127 的对照是 0.981 / 1.209–1.211 mm。连续臂两次报告字节相同。
- **失配与旧入口。** 错当前 packed 指纹和源 128 的最新提交仍为 126 均未测量，移除新字段后与关闭报告逐值相同；错病例标定摘要退出 2 且不写报告。旧相邻只读探针和外部一次初值报告分别与冻结输出逐值相同。短回放证据在 `causal-prior/release-check`，汇总 SHA256 `a0d1bb8e02d3895d054ee902d8d17f3a5795e90c63c0270e56defce971c82313`；`matched-fold-steps.json` 为两臂独立测量对拍。
- **单初值全程反例。** 96–203 同构建关闭组保持原 48/108，早窗 8/8、返窗 4/8。纯 XYZ 只给 127 时得到 84/108，83 个非起扫位姿读回；拒绝 135、162、182–203，返窗 **0/8**。早窗仍 8/8，同一测量及至 130 的普通字段与短回放相同。只读 184–188 四对正反都通过同对覆盖与方向检查，185↔186 最弱 76.82%；只能说明局部几何可测，不能越过该长回放实际从 182 起的失跟。汇总 `causal-prior/full-check/summary.json` SHA256 `6663e42294e956de8dcce7b547d93b0b3bad7da636a27d40dda7e77dbdc28de5`。
- **连续初值全程预登记。** 已封存的 127–130 连续初值在 128/129 明显改善独立步长；在同一完整清单和同一 Release 直接复用此清单（仅换清单摘要）。复用同构建全长关闭组，不增加其它干预；对拍前缀、完整接受区间、两个原端窗及 181–188 决策。观察到接受率变化也不能替代返窗独立几何、同牙/离开证据或负例。P2 尚无可入图因子。

- **后段只读量测与内存检查。** 184–188 四对另按正反循环复算，最大 P95 为 0.044 mm、最大角度 0.298°。185↔186 测得平移 0.547 mm、两侧 P95 0.044/0.036 mm；无后段提交或图边受此探针影响。证据 `full-check/late-agreement.json` SHA256 `73623b4d638b0e4c477fb04775a85f0ce630e2981b6bba078f697f73c50e395e`。复用 MSVC 只给改动的 Sample 翻译单元加 ASan，正例、错指纹、非相邻各退出 0 无 ASan 诊断。首轮逐值全报告断言因隔离工件选择 CPU、Release 选 CUDA，以及报告浮点末位而失败；保留原报告，只对已定位的 TSDF 后端计数和两个报告浮点字段分开核对（最大差 2.98e−8），其余逐值一致，包括初值、决策、位姿和源 ID 读回。此检查只覆盖 Sample 单元，不是 GPU 迁移或性能验收。`asan-check/audit.json` SHA256 `d9a289f366a6b42374592569c76e11b4916d3307632af5737abab53d99b9b4b2`。
- **连续初值全程结果。** 同一 CUDA 构建只在源 127–130 臂启用（四次局部测量及全部至 130 帧结果与短回放逐值相同），96–203 提交 **61/108**，非起扫读回 **60**，早窗 **8/8**、原返窗 **0/8**。拒绝 **142–146、162–203**。142 在连续臂的原生候选为 `LargeJump`（残差 0.347 mm），同帧单初值臂接受（0.303 mm）；162 在两初值臂都是 `LargeJump`（0.421/0.432 mm），当时参考均为 `ProjectiveMapAssociation`。单初值臂此后恢复 163–181，连续臂未再次提交。两臂在原返窗都退化，不能把短段精度改善扩大为整程收益。汇总 `causal-prior/full-span-check/summary.json` SHA256 `f56b51b8fce3f75911e7f9d3395cfcacc22312b0b5b6b249464fc61ab520b6ca`。
- **P2 决策。** 因果初值模式留作显式 Sample 试验。下一次固定共用断点 161→162 和连续臂早断点 141→142；先量真实相邻 XYZ 并用独立定姿对拍，再在同次前缀查图点参考、普通候选位姿和拒绝，不从 186 向前补本应已提交的锚。保留完整两端窗、留出及相似异牙、无回环和持续可见对照。回环离开及独立验边仍待证，未生成可入图因子，不进入 P3。

## 2026-11-24 · RTLC/P2：260828 共用 LargeJump 断点

- **预登记。** 冻结 96–163 的连续前缀和原 Release 工件（仅更新清单摘要），分别对拍原 127 单初值臂和 127–130 连续臂；到截断处的原普通逐帧字段与各自全长报告必须相同。只追踪 140–143、160–163 的普通参考、初值、精配输出、实际校验候选的步长和理由。独立先验量测固定 140↔141、141↔142、142↔143、160↔161、161↔162、162↔163：两折纹理对应搭配本病例 0.exr XYZ，算法不读任何跟踪位姿；另用两个窗内只读原生纯 XYZ 探针与各自关闭组对拍。使用原 75% 整体覆盖、可观测方向及 3°/0.35 mm 一致性检查。端窗 96–103 与 196–203 以及两类负例不参与任何新拟合。目标是区分真实大步、参考/初值偏差与内部择优；不修改产品逻辑或校验阈值。
- **前缀与第一次独立复核。** 两臂到 163 的逐帧字段及初值证据与原全长相同。两臂在 162 都仍以已提交 161 为锚，点图实际被校验的 InternalIcp 步长 **9.474 / 9.295 mm**，普通精配最终诊断却是退回 **0.778 mm** 的预测，未尝试 ReLOC。连续臂 142 同样是被校验的 **7.092 mm** 与回退的 **0.547 mm** 相异。旧择优比较里的 validation 矩阵也随拒绝退回初值，不能当作实际 InternalIcp 矩阵。独立两折在 141↔142 整帧最弱 **80.40%**、同点折间 P95 **0.163 mm**；短窗纯 XYZ 三个相邻对均正反可测，短窗普通 4/4 提交但 142 对独立两折仍约 **0.94 / 0.95 mm**。大步窗 160–163 的只读点到面每向均有 **2640–3443** 支撑目标，但从恒等零迭代退出；160↔161 的独立两折最弱 **82.13%**、折间 P95 **0.165 mm**，表明身份初值失败并不等价于两帧无共同面。161↔162、162↔163 的互选纹理留出不足，两份量测字节一致，SHA256 见报告。
- **第二步预登记。** Sample 的显式 --trace 仅增加比较尝试的真实 alignment 矩阵，保留不同含义的原 validation 字段。用相同清单前缀重放两臂；去掉新字段必须与旧前缀逐值相同，原始矩阵的位姿步长须与选中步长交叉核对。与此同时，针对同一固定大步窗及 141↔142 参考，复用 reciprocal LK 的原像素闭合、NCC 和有效 XYZ 支持，不读 V3 位姿；训练与留出按 12 像素格两折，采用固定 0.25 mm、至少 8 个留出匹配及整帧 75% 门槛。只在相邻对与对照都通过时用其评估 162，结果不接入产品。

- **校正追踪口径。** 直接审计已生成的两臂报告：各只删除 16 个新加的 `alignmentWorldFromFrame` 后与旧报告逐值相同。162 两臂的实际比较 alignment 与 validation 矩阵对 161 都只走约 0.778 mm；连续臂 142 对 141 都只走 0.547 mm，因此上一条把 9.474/9.295/7.092 mm 称为“被校验的位姿步长”不准确。该汇总取自精配准回退前的 `competingCandidateStepFromLastAccepted*`。精配准大更新分支可以用原初值作返回矩阵，同时保留回退前估计的更新量；校验的一般 `LargeJump` 看 `poseUpdate*`，不同于到上一提交的步长，也不同于跨帧图优化的门槛。第一轮矩阵核对退出 1，两个报告保留，不重跑。要区分具体标量门槛，直接记录已有选中候选校验更新量。
- **LK 补测。** `lk-r1.json` 与 `lk-r2.json` 字节相等，SHA256 `9a3dae29c50184b0f852eecd8a63735f1ab602cd93a05dd62d610f6df97f768d`，六对均有通过的双折。161↔162 两折整帧最小覆盖 **86.29%**，全点折间 P95 **0.156 mm**；平移 **10.576/9.167 mm**，旋转 **5.311°/4.432°**。与恒等起步的零迭代结合说明该对有共同观测，零迭代本身不足以据此判断失配。142 的单初值臂虽有提交，仍须把局部姿态与独立量测对拍。
- **161–163 隔离验证预登记。** 使用上述同一 Release、配置及已有病例标定，连续读取 161–163 的原 `0.exr`，161 正常起扫。A 为普通回放；B 仅在 162 成为当前帧时，以当时唯一最新已提交的 161 及原 packed 指纹校验绑定，复用 Sample `xyz_one_shot_prior` 给 LK 折 0 初值，不提供几何匹配分数；163 不给初值。用未参与提案的折 1 位姿、整帧双向原分母、位姿在全 XYZ 上的同点误差及自然下一帧单独评分。保留 75% 覆盖与 3°/0.35 mm 比较门槛；记录前缀相等、是否真实 ICP、实际提交和读回。此试验只能分辨局部初值、参考和校验，不能替代完整回访。保留原端窗、奇帧和负例；不改产品逻辑或阈值。
- **163 自然续接未通过。** 关闭组只提交 161（1/3）；提案组提交 161、162（2/3），对同一份折 0 初值的正常 InternalIcp 主/替选各迭代 12 次，162 普通 ProjectiveMapAssociation 校验通过，未触发 ReLOC，且读回矩阵不同于提案。162 全分母双向覆盖 **88.82%/86.93%**，与独立折 1 的全 XYZ 同点位移 P95 **0.269 mm**、角差 **1.915°**，均过既定比较门槛。自然后继 163 仍在已提交 162 上以 `LargeJump` 拒绝；独立 162↔163 两折最弱覆盖 **86.54%**、全点折间 P95 **0.138 mm**，仍是有共同面的真实大步。两组起扫逐值相同，四次均退出 0，组内报告字节相同，输入、留存都无源法向。仅说明 162 的初值可避免该次局部断口，不能外推到完整轨迹。命令为在仓库根运行 `python -B <causal-prior>/breakpoint_isolate.py`；`breakpoint-162/isolated-161-163/summary.json` SHA256 `9c89659516f1a0c05d9beb3dd9dc968b3de97b5ced5af87d44c698b68ccd9392`。
- **门槛复核预登记。** Sample 的显式 `--trace` 再增加 `selectedCandidateUpdateFromInitial`，取实际进入校验的选中 AlignmentResult 所携标量。旧字段保留。只用已锁定的两臂前缀及 161–163 关闭/提案组复核；除新增字段外须与原报告逐值相同。不为追踪重建产品位姿或改变阈值。
- **续帧预测的只读对照预登记。** 在第二次 163 光流初值试验前，检查能否避免依赖第二次纹理定姿。只用提案臂真实提交的 161 和 162，假设连续一步全 SE(3) 相对运动不变，对 163 预测一次；与提案臂 163 实际普通初值按同一方式评分。不用 163 拟合预测，不给 V3 写入位姿。评分用 162↔163 两份已冻结的 LK/XYZ 位姿及现有整帧分母和门槛，两个结果都保留。

## 2026-11-25 · RTLC/P2：260828 真实大步后的续帧预测

- **门槛核实。** 重新构建两个 Release 目标后，两臂前缀和隔离关闭/提案四次均退出 0，清除单个新增字段后各自与旧报告逐值同一。162 两臂选中候选携带更新量 **8.204/8.377 mm**，连续臂 142 为 **8.722 mm**；都超过实际校验的 **8 mm**，但仍返回初值矩阵。局部提案后 162 自初值更新 **1.763 mm**、真实提交距 161 **12.181 mm**；163 的已提交间隔仅一帧，却再次由 **9.320 mm** 更新量触发该门槛。这与未满足 8 帧间隔的陈旧锚规则无关。四报告和审计经 `breakpoint_validator_trace.py` 独立归档，`validator-update-trace/summary.json` SHA256 `250b38612094d6863bf0cdcb785912937d09f7fa6a196ded4a6bcba1c1aacdb3`；`TrackingV3ContractTest --group all` 退出 0。
- **只读对照。** 163 的普通初值全分母双向覆盖 **61.85%/65.55%**，对两个独立折的全点 P95 **1.537/1.548 mm**；仅从 161、162 原生提交外推一次，覆盖 **85.28%/84.87%**，P95 **0.558/0.561 mm**。按原 3°/0.35 mm 折间角度/质心检查合格，P95 是另一项量测，未到 162 提交的精度。审计在 `isolated-161-163/continuation-prediction.json`，SHA256 `cbb63af20784686d03979901d0a329db1fd114a6be9d61019e8bebdedd2377e1`。现有运动先验的常速预测从已提交历史来，但 >8 mm 不记入常速历史，不能直接通过现有默认参数得到这一个预测。
- **Sample 接入预登记。** 复用 162 试验的初值绑定，加一个显式、只限下一源的位姿外推对照。自 161/162 求一次步长，仅可用原生 161/162 相邻提交生成；使用相同 161–163 真实输入、基线、几何/校验配置，不为 163 读纹理或给拟合回答。只在原生 163 经过 ICP 后提交、原读回和整帧及两折门槛通过时，才说该局部可续接。固定 162 前缀一致，另用坏 163 几何指纹验证拒绝后完全回到单初值对照。放行仍按原全程及返窗规则。
- **隔离续帧通过。** 同构建单提案组 2/3；只从已提交 161、162 的位姿外推 163 后 3/3。163 普通 InternalIcp 主/替选各迭代 **15** 次，自初值更新 **2.551 mm**，提交后按原 ID 读回不同于初值的位姿。全分母覆盖 **87.26%/85.78%**；对两独立折的全点 P95 **0.235/0.249 mm**，折间角度和质心判据均通过。163 不参与预测，只供原 ICP 和事后独立评估。源 163 指纹错时精确回到单提案对照；首个提案源指纹错时两次干预均拒绝，旧关闭报告逐值不变。两次成功报告字节一致；两 Release 构建及合同全组退出 0。 `breakpoint_committed_step.py` 写入 `committed-step-161-163/summary.json`，SHA256 `f540ec0ef8e53ca814d4228b04de6cbf94e6a52dbe842596ee646ecab23c1019`。
- **完整连续对照预登记。** 复用原 96–203 清单、同配置及既有因果 127 局部 XYZ 初值。三臂固定为 127 单独、127＋162 折 0、127＋162 折 0＋一次提交历史外推到 163；组装通过 Sample 显式早段 prior 绑定，禁止两个生效范围重叠。162 初值绑定 A 臂同次轨迹的真实 161，将 163 留出与任何返窗数据隔离。验证至 161 的原始字段相同，B/C 至 162 相同；分别记录两折局部几何、实际原生提交、是否自然继续及原返窗 8 帧接受序列。保留端窗 96–103 ↔ 196–203、奇帧留出及既有负例，未预登记的后段不加提案。局部成功或返窗提交数提高都不足以放行 P2。
- **全程初跑与位姿合同故障。** Python 首次仅因输入路径类型不正确退出，未启动 Sample。改正后同一 CUDA 构建三组 Sample 均退出 0，重叠绑定退出 2 且无报告；原字段基线逐值复现，三组至 161、后两组至 162 相同。原报告分别提交 84/108、82/108、87/108，原返窗均 0/8；但第三组外推矩阵及 163、164 读回的末元素为 0.9999999404，旧严格 SE(3) 审计在评分前拒绝，不能给该组几何背书。保留全部原报告。在 Sample 构造外推候选后明确固定齐次末行，其他计算、真实数据和验收门槛不变，再用同一新构建复跑三臂。首轮 ASan 编译、链接和执行退出 0，实际 CPU 后端拒绝 162，未覆盖外推成功分支；不把它充作 CUDA 臂的验证。
- **全程复跑通过合同，未建立返窗。** 清单原 108 个源依次读入，三臂输入和留存均无源法向，全部读回位姿齐次末行为 `[0,0,0,1]`。只给 127：**84/108、83 个非起扫位姿读回**；再给 162：**82/108、81 个读回**；另由两提交外推 163：**87/108、86 个读回**。三臂返窗 **0/8**。前两组与首轮各字节不变，三组至 161、后两组至 162 的轨迹仍逐值相同。全长 162 对折 1 的 P95 **0.276 mm**；B 的 163 虽接受但覆盖最弱 **74.59%**、两折 P95 **1.169/1.146 mm**；C 的 163 普通 ICP 迭代 15 次、更新 **1.436 mm** 后提交，覆盖 **85.56%/84.41%**、两折 P95 **0.351/0.365 mm**、角度和质心过原判据。这里只验证相邻位姿，不证明跨段几何。C 在 182 拒绝、183–184 恢复，185–203 连续无提交。重叠绑定退出 2，无报告。`breakpoint_full_retreat.py` 在原输入上复核退出 0，`continuous-96-203-affine/summary.json` SHA256 `5aa8769e5331e6990728133f93857c197c590eae21cbd0b61ff79ffd93fad603`；Release 两目标和 `TrackingV3ContractTest --group all` 通过。
- **内存检查范围。** 修复后 ASan 串行运行仍是 CPU，不能和上面的 CUDA 大步组对拍。另在真实 126–128 上显式使用同一 CPU 配置，正常工件和仅给 `TrackingV3SparseReplay.cpp` 加 MSVC ASan 的工件都走到 128；成功和坏指纹状态、实际决定、读回位姿及指纹逐值一致，两个 ASan 臂均退出 0 且无诊断。`asan_continuation_cpu.py` 的 `asan-committed-step-affine/cpu-path/summary.json` SHA256 `9bb10e76797b3d5a50b6efb287a8436ad24761fa1fe700a8567253d25d4995e2`。未覆盖 CUDA 和其它翻译单元；当前已装工具未找到 UBSan。该对照只验证 Sample 诊断路径，不是算法后端迁移验收。
- **末次实测断点及后续只读检查。** 现已提交 184，185 在其上以 **8.469 mm** 更新量触发 8 mm 门槛，汇总竞争候选步长 **8.943 mm**；既有 184↔185 的双向 XYZ 相对平移 **1.778 mm**，两向循环 P95 **0.023/0.021 mm**。之前的 185↔186 可信量测不能跨过 185 拒绝。先仅用原 181–185 固定邻对做独立 LK/XYZ 两折，核验恢复轨迹的 181、183、184 局部相对位置，185 不写入任何初值或新位姿。陆续拒绝不证明离开，也不凭多一个已提交锚给返窗铺位姿。两端窗口、负例和原门槛保持。
- **重新接受并不等于恢复了局部位姿。** 181–185 四对固定 LK/XYZ 双折均通过，报告复跑字节相同。C 臂 181→183 以 182 的两段独立测量作桥，两套结果相对原提交的全点位移 P95 **3.401/3.423 mm**，原提交双向覆盖 **49.15%/55.86%**。183→184 虽有 **79.32%/77.46%** 的覆盖，仍与两折差 **1.383/1.393 mm P95**，角度和质心都失败。相反，184↔185 的原只读纯 XYZ 与新独立 LK 分折只差 **0.100/0.109 mm P95**。说明 185 相邻面可测，但 184 作为当前轨迹锚已没有足够的独立位姿支持。命令为 `python -B <causal-prior>/breakpoint_late_readback.py`，`late-anchor-181-185/summary.json` SHA256 `5d4d89af21b7c45ed73fcd8db7120b0f83f75f9bd4539d9b7a6b474bb3554db0`。下一轮先在 181→182→183 比较原生拒绝及首次恢复的参考和位姿，不从 184 强接 185 或返窗；放行仍需同窗真实提交、独立跨段几何、离开后返回证据和对照拒绝。没有可入图因子，P2 未放行。

## 2026-11-25 · RTLC/P2：260828 恢复前后定位

- **只读追踪预登记。** 用原 C 臂 Release、96–203 原顺序清单及原绑定完整回放，现有跟踪记录仅补上源 181、182、183 的 `--trace`。移除三条后须逐值复现原报告，包括接受序列、读回、原轨迹和全部已存追踪。用已封存的 181–185 双折对拍初值、实际校验矩阵和已提交矩阵，另按同一独立量测流程固定 178↔179、179↔180、180↔181，检查 182 拒绝前的局部锚。无新增提案，算法入口与留存均无输入法向，不改变阈值、地图、端窗和对照。只有定位到最早有独立证据的分歧之后，才决定哪种反事实能区分初值与地图参考。
- **拒绝前已有漂移，183 不是 ReLOC 恢复。** `recovery-181-183/trace/report.json` SHA256 `b05d16687d0b7e2eaceae6e210b9f43d345628564fa2a14067fc5829e0491219`，Sample 退出 0，去掉新增三条追踪后逐值等于 C 臂封存报告。连续读取 108 个原源，接受及世界位姿读回均为 87（非起扫 86），入口和留存均无源法向，196–203 仍 0/8。181–183 都用普通点图投影参考；182 以相同的真实提交 181 为锚，校验用的回退位姿仅走 **0.383 mm**，携带的回退前更新 **8.686 mm** 触发 8 mm 校验，无 ReLOC。183 普通主尝试更新 **7.108 mm** 后被提交，其相对 181 的独立双折 P95 **3.401/3.423 mm**，比初值的 **3.204/3.217 mm** 还大。新封存的三个相邻对均双折合格，独立整帧最弱覆盖 **84.91%**；V3 的相对读回却在 178→179、179→180、180→181 依次有约 **1.24、1.43、1.52 mm** 的同点 P95 分歧。以 178 为共同锚，到 181 的累计 P95 约 **3.97 mm**，到 183 约 **7.06 mm**；这不证明 178 本身正确。命令 `python -B <causal-prior>/breakpoint_pre_recovery_audit.py`，`pre-recovery-178-183/summary.json` SHA256 `02f35f5f624e8d9786e1a6fef807c9c709738ca8e0fc72729f72273c38450310`。现有证据排除“182 首次拒绝才开始漂移”，不能从 181 或 184 的旧提交向后接返窗。
- **上游边界预登记。** 仅补量测同一 C 臂在最后一处已核对局部步长 162→163 之后的全部相邻对 163↔164 至 177↔178。保留相同 LK/XYZ 双折、整帧和 3°/0.35 mm 门槛，先锁量测再读取位姿，报告第一处可证分歧、未知的边与累计误差；随后只围绕该边用不参与验证的折提出初值或纯 XYZ 参考对照。无重新划窗、补提交或改门槛，196–203 原返窗仍留出。
- **首个已核对的分歧在 163→164。** 预定 15 对独立量测全合格，两次输出字节相同；C 臂逐对仅 165→166、166→167 合格。164 两份独立量测同点 P95 只差 **0.016 mm**，普通质心初值相差 **0.971/0.965 mm**；15 次普通精配将它降至 **0.572/0.573 mm**，仍有 **0.402/0.405 mm** 的质心分歧，超过 0.35 mm 门槛。其全帧覆盖仍 **91.70%/96.18%**，说明高覆盖可以伴随已经提交的位姿偏差。165 恶化至 **1.197/1.215 mm P95**。命令 `python -B <causal-prior>/breakpoint_drift_onset.py`，`drift-onset-163-178/summary.json` SHA256 `d9b047aee16eeb50df0532f8b8250eb51ca3fc651e6643ea431dd9e9bb96a467`。
- **164 初值与参考的对照预登记。** 固定原 C 臂 96–203、127/162/163 的原干预及核对过的源 163 提交。以只读 163–166 邻对探针检查单帧目标几何能否由恒等起步产生可信测量，评分用已封存纹理双折。全程 A 不增提案；B 只在 164 将折 0 当一次初值交给原生点图精配，保留折 1；C 如纯 XYZ 163↔164 双向通过原位姿/覆盖检查，另以其正向测量作同样初值并用两折独立评分。记录 164 初值和读回、165/166 普通后继、原八帧返窗；不把拟合初值算作提交。要求对拍同次 Release，至 163 的已读记录、原先验、读回及追踪逐值相同；坏绑定回到 A、重叠绑定拒绝。校验、地图实现、奇帧留出和端窗不变。即便局部通过，仍须同窗的离开、跨段独立几何及对照才能放行 P2。
- **恒等起点的纯 XYZ 对照。** Sample 关闭和只读探针均退出 0，扣除探针字段后轨迹逐值相同。163↔164 正反分别有 **3443/3425** 个支持目标平面，却都零迭代，未产生可用纯 XYZ 初值，因此不跑 C 臂。相同探针在 164↔165、165↔166 双向过门，结果对封存双折最大同点 P95 分别 **0.124、0.086 mm**；不能把 163↔164 零迭代解释为无共同面。仅在 Sample 加一个可选的后续一次初值绑定，禁止与原绑定重叠，保持产品入口和默认行为；同构建只对拍 A/B 和坏绑定。命令 `python -B <causal-prior>/breakpoint_164_local_probe.py`，`local-163-166/summary.json` SHA256 `39a55f49c9fe2a4aa11c61a8ffe4a79a5570ddea0452a5a88048bad80abf207e`。
- **只换 164 初值，局部通过但长程未通过。** 重建两个 Release 目标后，同版 A 逐值复现 C 臂；A/B 至 163 的帧、轨迹、读回和追踪全等，原两项先验结果一致。B 给 164 折 0，原生 ICP 走 **15** 次后读回不同于初值的正式提交。未参与初值的折 1 P95 **0.573→0.139 mm**，角差 **2.997→1.018°**，质心差 **0.405→0.032 mm**，整帧覆盖 **93.86%/95.61%**。165 的独立 P95 反而约 **1.31/1.33 mm**，166 局部通过但不能消除累计误差。A/B 提交 **87/108、91/108**；B 少提交 179，多提交 182 和 200–203，返窗 **4/8**。输入与留存均无源法向。坏锚只改变诊断字段与绑定摘要；重叠绑定退出 2，未写报告。命令 `python -B <causal-prior>/breakpoint_164_same_map.py`，`same-map-164/summary.json` SHA256 `98b4c13d43f5cb22f5caf38cc75d80467b909116ebe34cb358dcaac7b32fa26d`。
- **返窗接受为反例。** 仍用已封存的 100↔200 偶帧双折与原体素分母重新评分，不重拟任何位姿，未打开奇帧。B 的 196–199 都在原锚 184 上失跟，ReLOC 未成功；200 无 ReLOC 就在旧锚上被普通跟踪接受。读回的相对位姿整帧覆盖仅 **7.58%/6.34%**，两份既有独立测量的同点分歧 P95 **7.008/7.029 mm**，比无先验组原来约 **5.42 mm** 更差。两份偶帧独立测量本来就没有同时达到 75% 全分母门槛，所以此处是位姿分歧反例，不能确认跨窗几何或认定真值。保持原 96–103 ↔ 196–203 完整分窗，不能因新提交四帧而放行。命令 `python -B <causal-prior>/breakpoint_164_return_audit.py`，`same-map-164/return-pose-audit.json` SHA256 `a060bd1b6837356c0ae83fe3929bd14c18f35cb0e2cce0d565570a53ef55f410`。
- **合同与检查范围。** Release 两目标与 `TrackingV3ContractTest --group all` 退出 0。仅对 `TrackingV3SparseReplay.cpp` 加 MSVC ASan 并用真实 126–128 CPU 短窗，正常和坏锚各与同配置 Release 对拍：绑定状态、原提交、决策和位姿矩阵相同，两个 ASan 臂均退出 0 且无地址诊断。首次要求全文相同的审计失败，后续保留差异：除不足 `1e-10 px` 的重投影和小于 `1e-6` 的初值步长舍入外，`selectedCandidateUpdateFromInitial` 在两构建间不同；普通 Release 重跑该字段一致。故 ASan 只覆盖该诊断绑定的 CPU 读回和拒绝路径，不当作跨构建全追踪一致、CUDA 或 UBSan 证据。命令 `python -B <causal-prior>/asan_following_prior.py audit`，`asan-following-prior/binding-audit/summary.json` SHA256 `3ecc1e3b43baff3cf47b52533ddc5ca157b50adb775454dca5b6f4144c4c9e59`。
- **下一步。** 单次初值能修复 164，尚无穿过丢失区的可信定位。先对原 196–203 返窗的早侧偶帧验证只读历史目标参考：复用原 96–103 历史观测和封存偶帧初值，固定一个有支撑的历史目标、另一个历史相机和下一偶帧作独立检验。证据不足就保留未知，不用 184 或 200 的已偏提交强接、不打开奇帧选号。只有真实完整返窗、独立几何、离开证据及原负例同时成立，才生成可入图因子。P2 继续。

## 2026-11-25 · RTLC/P2：260828 原返窗前半的历史参考

- **盲验范围。** 只用已有 96↔196、96↔198 的两个封存偶帧初值，按已有单视图平面规则分别向历史 96 拟合原 196、198。两个当前源互不参与对方拟合；历史 100 的 XYZ 和 100↔196、100↔198 直接量测只在拟合封存后用于交叉核对。历史 96→100 固定走早窗已封存的原生正反两条路径；用全部原 0.45 mm 体素分母及原门槛，另报两折两路对 196→198 的一致性。不开原返窗奇帧、不使用源 184 或 200 位姿、不改算法阈值。只有两帧跨历史的固定校验成功才进入下一帧原生隔离确认；输出仍只是诊断，不等于完整原返窗、时序或可入图因子。
- **两个原始偶帧可以分别对上另一历史视图。** 源 96 的 **4224** 个候选中有 **3361** 个局部目标平面满足规则，四次拟合各六方向，两轮拟合报告字节一致。196 对拟合源 96 的整帧覆盖仅 **58.38%/60.94%**，但未参与拟合的 100 在早窗原生正反两路下最弱 **76.83%**，和 100 的直接测量最大 P95 **0.127 mm**。198 对 100 最弱 **89.17%**、最大同点 P95 **0.200 mm**。由两帧独立拟合得到的 196→198 与 100 的两份间接步长相符，直接整帧覆盖 **74.42%/73.80%**，仍不能判连续步长已过整帧门槛。命令 `python -B <archive-screen>/historical-return.py fit {1,2}` 与 `check` 均退出 0；`historical-return/score.json` SHA256 `03882e6aaf1c6250065c987d63535079f2dc71624291a501dece1c3225b835db`。该步未打开奇帧。
- **原生探针预登记。** 用原 96–203 连续清单和无先验普通回放，选定表中 196 的较早编号折 0，平面精化结果仅作一次初值。用真实提交 96 构造私有点图；到达 196 时仍绑定真实最新提交及指纹，用历史提交 100 全分母作几何检查。通过才从 196 实测位姿起步读原下一帧 197，沿原普通短步校验及同一历史留出验证，只作恢复确认，不用于跨窗初值或独立整奇帧评分。保留早先 196→100/留出 102 被拒的比较，另在拟合封存后从同一 102 复查 196 的初值和原生候选，不能替换该反例。关闭组与探针组使用同一 Release，普通轨迹及源读回必须与原冻结逐值一致，探针前后账本和地图计数相同。无隔离提交、无调阈值、不选后四帧作为返窗。

## 2026-11-25 · RTLC/P2：260828 历史参考原生复验

- **复现原无先验回放。** `python -B <archive-screen>/historical-native.py`：同一 Release、同病例标定、原连续 96–203，两臂均退出 0。关闭组报告与原冻结逐字节一致；探针组去掉 `recoveryProbe` 逐值相同。两臂均按源 ID 读入并送入 V3 共 108 帧，最终接受、提交、世界位姿各 48（非起扫读回 47），入口/留存源法向各 0，普通返窗仍只读回 200–203。源 196 到达前最新提交为 185（序号 44），探针前后序列指纹、提交数与下一序号、点图/TSDF 与发布计数一致。未执行隔离提交。`historical-return/native-readonly/pair-audit.json` SHA256 `f2425bf34aea46347fae02417315c4701a3c248ed135f51313f0f9e69d8897ae`，`probe/report.json` SHA256 `693c2ee8395c4f403fd064438bb5ece467674df012c698b16128569d536ef379`。
- **196 在独立覆盖门槛被拒。** 历史提交 96 / 100 分别作拟合参考和留出。原生纯点到点精配有 15 次有效迭代、3022 对、残差 0.327 mm；100 原提交位姿下整帧双向覆盖仅 **64.50%/62.55%**，未达到 75%，因此没有调用 197 确认。旧 100 拟合/102 留出反例保持 **71.73%/76.17%**，同样未确认。新探针不能作为回访或提交。
- **分别固定初值、精配结果和历史姿态。** 用同一批 0.45 mm 体素重评分，不开独立奇帧。原提交的 96→100 与两条已封存局部路径相差 **2.022/1.998 mm P95**，两路径彼此仅 **0.043 mm**；96→102 的对应差异为 **1.723/1.676 mm P95**，两路径相差 **0.059 mm**。同一个 196 初值对 100 的覆盖从原读回坐标 **54.54%/53.45%** 到独立局部路径 **76.83%–77.31%**；固定原生候选后为 **64.50%/62.55%** 对 **78.07%–78.30%**，后者两路径各达原全帧几何门槛，但不能替代原生验边。点到点精配也把 196 的全点位姿移动了 **0.970 mm P95**；在两条独立路径上，100 匹配 P95 接近 0.45 mm，劣于封存初值。102 即使用两条独立历史路径，初值正向均 **71.88%**，精配后仍只有 **71.14%/71.37%**；保留该未过门的视角。命令 `python -B <archive-screen>/historical-native-score.py` 和 `historical-native-gauge.py` 均退出 0。`fixed-pose-cross-check.json` SHA256 `83d7fc141d7d1c788701af961af5b0a7bd425474a96d1b2d851211e1477c6e20`，`history-gauge-audit.json` SHA256 `b8ec4256d81040892e846ef4650a5d45568ae96b713739323220c31db6815a92`。
- **双历史视图对照预登记。** 同一固定 96↔196/198 两折初值和目标平面规则，对照原 96 单视图与 `96+98`；仅按已封存的 96↔98 正反局部测量放置帧 98，两个方向都报告。196、198 各自拟合，不互借；拟合封存后才读 100、102 的原 XYZ，分别在两条独立历史路径下用同一全分母和门槛复评，另外保留 100 的两个直接量测。保留普通提交和独立奇帧、原 96–103 ↔ 196–203 窗、离开证据、异牙和无回环对照。只有两个留出都成立才考虑让独立历史子图局部位姿进只读原生探针。P2 仍无因子，不进入 P3。
- **增加源 98 的目标支持仍未补齐 196。** `python -B <archive-screen>/historical-dual-target.py fit 1`、`fit 2`、`score` 均退出 0，两份拟合字节相同（SHA256 `565fea88a08cff5f5f29dcbcfdeec9ed9132f6a62c37d550027213a358d89bf2`）。98 有 3134/3996 个局部目标平面，八个组合均有六个拟合方向。196 的 100 留出最弱 **76.68%–76.75%**，102 最弱 **71.59%–71.66%**，均未补齐 102；198 在原单视图和新增两条路线对 100、102 都通过固定检查。两张留出均未参与拟合，无独立奇帧打开、无新增原生确认。`historical-return/dual-target/score.json` SHA256 `ff3a521a7d7453cdc29ddf251e81d2b6e5dd16d87a39e1ceffe54055731fb7b7`。
- **下一步条件。** 不再换初值或反复添加拟合视图。固定已封存的位姿，用同病例标定和原 0.45 mm 体素分母复核 196↔102，区分确定有共视、名义出界和视内无匹配；拿不出可复核的误差界就保留未知。用 196↔100 和 198↔102 作同法对照。保留单视图反例，整窗仍须原 96–103 ↔ 196–203 的原生观测、独立奇帧几何、离开后返回与异牙/无回环对照同时成立才可放行。P2 继续。

## 2026-11-25 · RTLC/P2：260828 固定位姿的裁切与共视诊断

- **固定输入与复现。** `python -B <archive-screen>/historical-covisibility.py 1`、`2` 均退出 0，两份报告逐字节一致（SHA256 `31785b4bb48702e1389a862aaede6970c080f964eb44c6815354b0bb384cbc40`）。只解码 100、102、196、198 的 `0.exr`，绑定原标定及源哈希；左右名义校正裁切为 424×400，左投影回原像素 P95 为 **0.245–0.270 px**。按 96 单视图/两条 96+98 路线、两折初值和两条已封存的历史路径，共 12 组固定位姿。三对双向旧分母与命中数逐组复现，未重拟或更改门槛。当前标定的 `truth_validation_status` 仍是 `not_evaluated`，以下只认名义边界，不认物理遮挡或离开。
- **196↔102 的主要缺口名义出界。** 196→102 保留原 **1355** 体素，0.50 mm 内体素覆盖 **71.59%–72.10%**；让所有目标原始点参与近点查询仍只有 **74.24%–74.46%**。12 组中始终没有原始近点的 **344** 个体素里，**299** 个每组都落在名义裁切外，**45** 个始终在视内；裁切外组取最靠近边界的固定姿态后，越界余量中位 **1.064 mm**。反向保留 **1158** 体素，持续无原始近点 **275** 个，其中 **234** 个始终名义出界，**38** 个始终在视内。视内有缺测和 Z 顺序分歧，不能从投影缺口推断遮挡或精确物理共视。相同算法的对照最弱方向：196↔100 **76.68%**，198↔102 **88.66%**。点云和位姿仍缺可复核的物理误差界。
- **互补视角有实测收益，原单对失败保留。** 196 侧同一分母中，100 覆盖了 102 所缺的 **68–73** 个体素，双历史视图并集 **76.83%–77.27%**；102 侧加入已独立测量的 198，诊断并集 **93.01%–93.09%**。此处只说明短段多视图有价值，两份当前侧位姿仍各自来自跨历史诊断，不能据此制造当前子图或入图边。整窗、奇帧和负例门槛保持原样，停止用重配准逼单帧 102 过门。
- **返窗内连通性试验预登记。** 原恒等起始的原生支持平面测量没有一对双向通过。沿用已经复核过的双向 LK、棋盘分折和 XYZ 整体评分，只测原返窗偶帧 196/198/200/202 的全部六对，另外测原早窗 96→98→100→102 的相邻三对作同法对照。绑定原 0.exr、2.png、同病例标定和算法脚本摘要；不使用原生 RT 或任何跨窗变换、不解码奇帧。保留各向完整分母、覆盖 75%、原分折空间分布与 3°/0.35 mm 一致性；没有连通的独立证据就不建返窗子图。无产品改动、无可入图因子，不进入 P3。
- **返窗内六对没有合格边。** `python -B <archive-screen>/return-even-edges.py` 退出 0，两份测量字节相同（SHA256 `fab31c74e0df2782ccb284240b0730f5d57e531ff8197d17a6536b5c6f599bd0`）。早窗 96↔98、98↔100、100↔102 **3/3** 通过，最小覆盖 **86.97%**，两折同点差最大 **0.046 mm P95**。返窗 **0/6**：196↔198 的覆盖 **73.61%–74.32%**，一折还缺次方向跨度；198↔200 有 35 个支持配对、两折双向覆盖 **76.43%–78.00%**，但折 1 次方向跨度 **0.957 mm**，未达 1 mm。其余四对最多 3 个支持，202 尚无法独立定位。没有使用奇帧、历史跨窗变换或任何产品提交位姿；`historical-return/local-even/summary.json` SHA256 `9b0fd15ba446d1ab42c2b003a4a58067d2da271906d861a4314f12fdcec0cc94`。
- **下一步条件。** 保留 LK 的弱折作为提案而非测量，先在原同侧 198↔200 检查受支持目标平面能否由独立空间留出确认；对 202，只核对仍未通过的原生 202→200 候选与同侧独立观测能否区分配准起点和共视不足。无独立证据就留断点；不重选视角、不开原奇帧或借原 200 旧锚。只有原四个偶帧可建立同侧局部支持，才继续原完整返窗和整奇帧检查。没有独立离开与正负例证据，P2 仍不能放行。

## 2026-11-25 · RTLC/P2：260828 返窗同侧的分折平面与带初值光流

- **198↔200 预登记。** 两个封存 LK 矩阵只作初值；用折 0 将两个原相机的 0.45 mm 体素中心放到同一相机坐标，以固定 1.35 mm 三维棋盘一次分组，各体素原点跟随其体素分组。拟合和留出双方点集不共用。两折初值、两组空间保留侧及两个独立测量方向均须报告，不选优。采用原单相机受支持目标平面规则，法向只在拟合侧生成；封存后用对侧空间留出和原完整分母各自复核，维持 0.50 mm / 75% / .45 mm、空间覆盖、六方向及 3° / 0.35 mm 一致性。98↔100 使用同法作早窗对照。不把空间留出当成独立病例或跨窗证据。
- **200↔202 预登记。** 不借错误旧锚或其他历史视图；只比较无初值与原封存的、已被拒的原生 202→200 矩阵。先固定原分母复评全体素、原始点及名义裁切，然后只用该矩阵给 200→202 图像光流投影起点；反向起点从目标实际 XYZ 独立投影。沿用同一图像预处理、双向回差/纹理阈值和各 12 px 折的独立 XYZ 检查，报告所有方向和失败原因。98↔100 再作同法对照。原候选不当作独立证据，不读取源法向、原奇帧或新选窗口，不更改验收门槛，无可入图因子。

- **198↔200 独立空间留出未通过。** 两个 LK 矩阵只作初值；按预登记的 1.35 mm 空间棋盘分开拟合和留出，两侧点集均不共用，只在拟合的目标侧从有支持的局部 XYZ 估法向。两初值 × 两空间组 × 两测量方向的 **8/8** 拟合均有六个方向、通过整帧门槛，覆盖 **75.95%–78.37%**，跨拟合全点位移 P95 最大 **0.128 mm**；但独立空间留出 **0/8**，每组至少一向不通过，最弱覆盖 **70.63%**。98↔100 同法对照 **8/8**，留出最弱 **83.68%**。198↔200 只保留作候选，未成为可靠的返窗局部边。
- **200↔202 带初值光流未通过。** 封存的原生 202→200 拒绝候选在原分母上复现两向体素覆盖 **66.03%/69.13%**；把目标全部原始 XYZ 放进近点查询也只有 **69.21%/70.52%**。该候选仅给投影搜索初值，双向光流支持从 **0 到 15**；只有一折能用 9 对拟合，其独立留出为 **5/6**，整帧覆盖 **59.31%/64.79%**，另折 6 对无法独立拟合，两折均未过门。98↔100 对照有无投影初值都保留 **256** 对且通过。在固定拒绝候选下，正向 339 个无原始近点的体素中有 **313** 个名义出界；候选姿态未通过，标定的物理误差界也待证，不能据此判定物理离开或无共视。
- **复现与范围。** `<archive-screen>` 为 `dist/rtlc-p2/prototype/260828-archive-screen`。命令为 `python -B <archive-screen>/local-split-planes.py fit {1,2}`、`score`，以及 `python -B <archive-screen>/return-projected-flow.py {1,2}`。在 `historical-return/local-even/` 中，`spatial/fit-r{1,2}.json` 字节一致，SHA256 `f57b0a16c01a0b7656dec0ea3f84ac70b9886dd889c73347b2f37da7b68815e8`；`spatial/score.json` SHA256 `a939dfda8ef428eae605e78b692c52b6841a5633bd8ec8ae888748b3322a12c1`；`projected-flow/report-r{1,2}.json` 字节一致，SHA256 `5f260ccbc5d8c4216a9d3da96d4c12b9c4e55e7352d579e6573a158489fd034c`。两份评分均禁止发出因子，未读源法向、未打开原奇帧；没有新增原生提交、C++ 或产品改动。
- **下一步条件。** 保留 260828 的 96–103 ↔ 196–203 原窗为困难反例；独立返窗子图仍未连通，不继续调同一对或缩窗。回到已有整窗几何的同一原源窗口核对独立离开后返回：1535 的 462–469 ↔ 504–511 已有 **50/50** 原生提交和 **83.23%/94.02%** 整奇帧覆盖；487/488 现存为处理后的归档，缺原始双目曝光，488 的 **0.205 mm** 仅是名义出界余量。260817 的 10–17 ↔ 206–213 有 **16/16** 独立整奇帧组合与 8 帧隔离提交；普通回放 **128/198、返窗 0/8**。166 的原双目拍到了不同场景，但缺 167–171，记录的 **15.749 s** 是文件写入间隔。优先查已有采集记录或同次中段独立观测；缺可核对的时序标注或物理误差界仍标待证。原奇帧留出、覆盖门槛、相似异牙、无回环和持续可见对照保持不变。当前无可入图因子，P2 未放行。

## 2026-11-25 · RTLC/P2：原始文件头与 260817 实采缺口核对

- **预登记与边界。** 固定 1535 的 462–469 ↔ 504–511 与 260817 的 10–17 ↔ 206–213，不改原生轨迹、原奇帧留出或两类负例。先检查实际归档文件头是否有设备时间、序号或会话记录：1535 固定取 466/468/486/487/488/489/490/504/506 的 `0.exr` 和 `2.png`；260817 固定取 10/14/82/84/100、160–166、172–178、206/210 的 `0.exr`、`2.png` 和两眼第 0/9/17 张 BMP；不读源法向或改文件。只认有来源定义、可绑定本病例和原源 ID 的采集字段；普通文件系统时间、图片编码字段和旧优化账本不算。
- **独立缺口试验预登记。** 只在 260817 同一次原档案核对确有照到的 160–166、172–178 源帧。重点是固定 164/165/166 ↔ 172/173/174 缺口两侧的重叠；以 160↔162、162↔164、164↔166、172↔174、174↔176、176↔178 作同法邻帧对照。先审核左/右原曝光内容及独立像素对应；对可测组合，同病例标定下用双向像素闭合、独立两折及原始 XYZ 复核，维持原 0.50 mm / 75% / 0.45 mm、空间分布和 3° / 0.35 mm 一致性，保留所有对照及失败。结果至多是缺口两侧共观测的见证，不能为缺失源 167–171 填帧或还原会话状态，不能替代整窗或运行时验边。没有测量支持记未知。

- **文件头实测。** `metadata-r{1,2}.json` 两次字节一致（SHA256 `6d32be8789f2c09d80a110b5d49edffdf559cc6e26d539458703c347e80fdd88`）。两病例共 30 个 `0.exr` 只有同一组 8 个 OpenEXR 图像属性；30 个 `2.png` 只有 `IHDR/IDAT/IEND`，无文本、EXIF 或尾部；260817 的 126 个固定 BMP 同一 40 字节 DIB，保留字和栅格末端扩展均为空。检查的 186 个文件没有可核实的设备时间、源序号或采集会话字段。沿用原 P2 源审计校验 `0.exr` 摘要及病例标定摘要；固定已标注原图也对拍封存摘要。此结论只覆盖这些文件。
- **缺口的 0 号原曝光。** `stereo-r{1,2}.json` 两次字节一致（SHA256 `4edb1acc6c9c2bcb381700748533a1d577f574951f319d0489b1e7a72cb97c08`）。两眼原曝光 `raw-gap.png` 显示 163–166 的可辨牙冠逐步退到画面边缘，172–178 又拍到牙冠；166 仍有 **8,397** 个有效 XYZ，不能把它算作缺帧。固定 **9** 个跨缺口帧对每眼每向最多 **6** 个支持匹配，未得到可评分的空间折。六个同侧对照亦 **0/6**，其中 174↔176 八组整帧覆盖均过门、最弱 **88.79%**，但只有 **4/8** 折通过独立像素/XYZ 留出，两眼位姿同点 P95 分歧 **0.527 mm**。投影条纹在 0 号片上清楚可见，跨时对应可能受固定条纹干扰。试验不能证明无重叠，也不能验证 167–171 的采集状态；未用奇帧留出或源法向。首两次仅在读图前因原留出 ID 的双层数组未展平退出，改断言后未动任何帧、分组或验收规则。
- **被动曝光复核预登记。** 该病例已有双目入场方案将第 16 张定义为 `passive_green_16`，与有条纹的第 0 张分开。对同样 14 个中段源和 15 个帧对只替换至原 L16/R16；同一 XYZ、像素预处理、双目校正、匹配/分折和整帧门槛，不调参、不选对、不读取端点奇帧。并列保留第 0 张结果，先问被动曝光能否复现原同侧对照，再报告跨缺口见证。文件路径、摘要均现场绑定；即使两侧几何成立，也不把它当作设备时序或一条跨子图因子。

- **被动曝光实测。** 两份 `passive-seal-r{1,2}.json` 字节一致（SHA256 `df43cad93ae23b27b8a4754ef37b06108e0f016870f8c196b4c59edfaa24fc4e`），28 张 L16/R16 的 BMP 头也无保留字段或栅格后扩展。`passive-r{1,2}.json` 字节一致（SHA256 `8d6cef42f860be1e47238aab88ad68be1f98c05f3062be24ccaef27734c314cc`）；对照审计确认两臂的 XYZ 摘要、帧对及配准内核相同。固定跨缺口 **0/9**，单目单向最多 **5** 个支持点，无独立可拟合折。同侧完整对照仍为 **0/6**；174↔176 的八组整帧覆盖仍全部通过（最弱 **88.30%**），但原像素/XYZ 留出仅 **3/8**，两眼最大同点分歧 **0.446 mm P95**，仍超 0.35 mm。更清楚的图像没有补出缺口的可靠几何；因同侧控制不足，不将失败解释为物理不重叠。
- **可直接观察的证据。** `raw-gap-passive.png`（SHA256 `fafd78c23d7a42900b2ad487b7459508eb5e733a9ce3a25319032ac6f1a03bb2`）中双目可见 160–163 的牙冠逐渐退至边缘，165、166 都只见组织边缘与暗背景，没有可辨牙冠；172–178 又可见牙冠。这是缺口前的真实可见性变化，166 的 8,397 个有效 XYZ 不算漏采。它不验证这几帧牙冠的完整解剖身份、物理孔径、遮挡原因或 167–171 期间的设备状态；不能把 172 当作新的正式返窗起点。原始图像仅用于档案见证；产品输入与此前相同。
- **复现与决策。** 在 `dist/rtlc-p2/prototype/260817-archive-gap-witness/` 固定执行 `python -B metadata.py metadata-r{1,2}.json`、`python -B measure-l0.py stereo-r{1,2}.json <文件头报告 SHA256>`、`python -B passive.py seal passive-seal-r{1,2}.json`、`python -B passive.py score passive-r{1,2}.json <被动曝光清单 SHA256>`；完成的两组运行均退出 0 并逐字节相同。不再调 164–174 或重复查同批文件头。1535 的原窗仍缺有误差界的同窗独立离开证据，260817 原普通回放返窗仍 0/8。后续先筛已有同一原生序列、中段可直接辨认离开的候选，在查看新几何留出前封存源窗，用原整窗门槛和正负例验证。不改原窗口、奇帧留出和产品行为；无可入图因子，P2 未放行。

## 2026-11-25 · RTLC/P2：260817 下颌按图像时序选窗

- **前轮分流。** 260817 上颌已核对缺口两侧实拍和采集文件头，确认了真实的可见性变化，但普通返窗 0/8，采集连续性未证；1535 原窗保持 50/50 提交及整窗几何通过，中段仍缺独立离开。两例及原负例都保留，不重拟。
- **入场与预登记。** 独立候选为同病例 `D:/Data/output2608171015_realTeeth/Lower`：源 0–444 的 445 个编号连续，均有 `0.exr`、`2.png` 与原双目第 16 张。标定用病例根 `calibParams.yml`，先用固定源 0、144、288、432 的左目原像素投影核对是否适用，不用上颌位姿。只看源 0/12/…/444 的原纹理与双目被动曝光挑可辨牙区，再在原图上锁定同一冠的两端和至少一段可辨不同牙区的中段；原几何未选之前不读端点奇帧、不拟合位姿。随后才用原标定和不带源法向的 `SlamSample` 顺序回放；可见性标注、原生提交与独立整窗几何分开验。两端一旦封存，不按接受率或留出结果换帧，不改原 75% 及正负例条件。

- **封存两组图像候选。** 首选下颌 **94–101 ↔ 224–231**：两眼和归档纹理中，两相邻窄冠呈同一斜接触边及锥形轮廓；中段 144/156/168/180 原画面以带明显圆形修复体的宽后牙及相邻后牙为主，前端窄冠组不在该观察里。备选 **44–51 ↔ 110–117**：Y 形深沟裂及相邻弧形沟裂在两端可辨；中段 90/94/96/98 显示狭长牙冠，Y 形冠未能辨认。首选有更清晰的中段换牙见证，备选只作第二候选。两组不取相似度最高的缩窗；双目图像只用于标签，不能给 V3 提交或误差界。
- **原生回放与几何预登记。** 两组共用同一条 36→231 的原始连续序列；36 是图像总览首先显示两个可辨牙冠的固定步长探针，起扫不是返回窗，不按回放结果改。先用 P1 冻结默认配置、当前同一 Release；若有失跟，再用只改 `trackingV3.fineAligner.maxSourcePoints=4096` 的已验证离线对照，均不注入初值、跳帧或改阈值。各组先以互不共原始帧的偶组提案，复用独立纹理/XYZ 刚体分折；报告全部固定偶帧、几何与一致性。打开奇帧评分前需封存同侧局部位姿和跨段拟合；若原生端未提交或偶组失败，保持奇帧在几何验边中不可见。相似异牙、无回环、持续可见对照维持原窗，既有 1535 正负例未变。

- **第一轮实测。** 260817 下颌四个固定入场帧的原像素投影 P95 **0.259–0.319 px**；只验证本病例标定与左目栅格一致，不充当物理误差界。两组源窗、原图哈希和留出 ID 封存于 `prototype/260817-lower-archive/case-seal.json`（SHA256 `5756621278cdca327acfa261e51c4eab18b84309169a870ec26c8a0d1cecf1eb`）。默认原生回放 **86/196**、起扫后 **85** 个世界位姿读回，只接受 36–121；首选前后为 **8/8、0/8**，Y 形组为 **8/8、8/8**。入口与留存源法向数量均 0，逐帧源 ID、XYZ 点数与提交指纹审计通过。原报告 SHA256 `3d01e5838dc8224dbdbb3e674804399724f9d801d52dcdd98ef02689543528be`。
- **偶帧单视图筛查。** 独立两折完整门槛的两组跨窗均 **0/16**，同侧成对通过数为首选 **3/12**、Y 形组 **10/12**，两次字节相同（`even-r{1,2}.json` SHA256 `58c6dd65f60a18e53af231ab9b0d4ea245b722ef46463730b1ee7664c2eea6db`）。首选 96↔226 有两组覆盖约 **86%** 的初值但不满足独立特征门槛；Y 形组虽有跨折同点 P95 约 0.05–0.15 mm 的可测候选，固定完整单相机分母最好的弱向仍 **66.69%**。初值弱与全帧覆盖不足是两项各自计量的原因。
- **Y 形组多视图预登记。** 保留 44–51 ↔ 110–117 不重选。每侧四个固定偶帧独立按相邻两步的正、反测量定局部位姿，仅从目标原 XYZ 支持充分的邻域估平面；恒等分别起步，不使用世界位姿。按索引 0/2 和 1/3 分两个不共原始帧的偶组。各组用原偶帧表中本组两侧候选最强训练内点数的有限解仅作初值（按源 ID 及空间折打平，评分留出不参与）；两组的跨窗正反独立用本组支持平面精配。冻结拟合后报告对方完整两帧、四帧整窗、逐视角及完整原始目标点能补的覆盖。保留 0.50 mm/75%/0.45 mm、原空间举证、六方向和 3°/0.35 mm；始终保留失败，不开两组的原奇帧。内点数、相邻定姿和分数均不能替代离开证据。

- **4096 同输入对照结束。** 只改离线配置的 `fineAligner.maxSourcePoints`，`SlamSample` 退出 0。仍接受 **86/196**（36–121），起扫后 **85** 个世界位姿按源 ID 读回；首选两端 **8/8、0/8**、Y 形窗 **8/8、8/8**。入口/留存源法向均为 0，源点数、接受序列和提交指纹审计通过。此改动没有补回任何源帧；不能据此推断两臂逐帧位姿相同。`support4096/audit-summary.json` SHA256 `2da555a4b6a0e7c7363ef76492a1ba61f0160a76a44e3989aa1550316209def7`。
- **固定 Y 形窗多视图未通过。** 首次拟合在校验旧诊断脚本哈希时退出 1，未读几何；对照旧拟合报告证实引用少抄一个十六进制字符，只纠正字面量。随后在 `prototype/260817-lower-archive` 执行 `python -B multi.py fit multi-fit-r{1,2}.json`（分别取 1、2）及 `python -B multi.py score multi-score-r{1,2}.json <拟合 SHA256>`，四次均退出 0，拟合与评分分别字节一致。窗内 **4/6** 个相邻偶帧对过完整门槛；46↔48、48↔50 正反都仅有五方向。两个互不共原始帧的组、两条窗内链的八个跨窗解也都仅有五方向；28 个解间比较仅 **16/28** 通过。整窗较弱方向 **55.54%–58.12%**，对方不共帧偶组 **54.02%–60.04%**；同八个固定位姿用全部原始目标点，较弱方向也仅 **57.59%–59.92%**。这是固定解及分母下的对照，不是任意可能位姿的覆盖上界。拟合和评分报告 SHA256 分别 `39d9352ee41d6602aed165a7b4894ddef94ed9bccbf6ee6ea3777ceb8de30c02`、`4b77e9c11e95f5102f69c0dfa28cc5106fbc5a6b10de03313d25eadcf56d416b`。
- **阶段决定。** 260817 下颌两个原窗均不打开几何奇帧：首选缺普通回放返窗提交且没有独立跨段测量，Y 形窗虽两端同次提交但覆盖和方向不足。保留窗口、原接受序列、75% 门槛及相似异牙、无回环、持续可见对照。停止在 Y 形窗继续换拟合；从还未验证的已有校准归档优先锁定同一牙区有独立离开见证、且两端视野相近的窗口。无可入图因子，P2 未放行。

## 2026-11-25 · RTLC/P2：260921 另一份实采归档的入场筛查

- **预登记。** `D:/Data/output2609210804_gp_5step_28/Upper` 是同时间命名的另一份现有归档；单独核对它的原采观测、源 ID 和病例标定，不借用 `_24` 的原位姿或标注。固定读偶帧 0:12:300 及 306 的原 `2.png` 与同病例 `SourceImg/L12.bmp`、`R12.bmp`；0/96/192/288 四个固定偶帧另核对 `0.exr` 与左整流栅格投影。只凭原图筛选两端可辨且视野相近的牙冠、中段可辨其他区域；缺图、相似外观或旧回环日志都不能证明重访。若有候选，先明确原始源窗、独立中段见证及奇帧留出再做几何。只写 `dist/rtlc-p2/prototype/26092128-capture-intake/` 和规划，保留既有正负对照和 75% 门槛。不开奇帧，不读源法向，不引入投影编码门槛。
- **入场实测与相邻原图预登记。** 源 ID **0–306 连续**，根与 `Upper` 标定字节相同（SHA256 `e8055001e7d9556045e65f86ec35249b2aba34d826d83eae10b098ab9eaf7eb1`，物理真值未评估）。四个探针的左整流自投影 P95 **0.152–0.270 px**。首次尝试套用标定中记录的旋转，造成装载后宽高颠倒，退出 1；原始双目预览固定使用归档的图像方向，未与 XYZ 叠加。随后 `python -B intake.py coarse {r1,r2}` 两次退出 0，原图收据字节相同，SHA256 `e80a1723c4cd3ecce26419017603be8595fe61f721a2a2700be059b9b54703db`。粗图 48 与 132 都看见表面有明显斑纹的窄冠，中段 72/84/96/108 拍到大磨牙；72 与 216 都有带暗点的后牙，但是否同冠未核实。细查前先锁 44–51 ↔ 128–135 及 68–75 ↔ 212–219，只看两端固定偶帧原图，前者用 72/84/96 作中段见证，后者查 132/192/204。再用 80–87 ↔ 88–95 作为同次持续可见对照候选。此次只查视野和标注，不看跨窗几何分数。
- **原图复核与试验预登记。** 细查双跑收据字节相同，SHA256 `5761190b59bb7b1bb1d055da99bcfb89ad7dca1be1a337304dd6827c3bc1f050`。44–50 与 128–134 的两眼均可辨有同样深色斑块及相邻龈缘形状的窄冠；后窗裁不到完整切缘。72/84/96 两眼实拍多尖后牙，无该斑纹冠，这是同一连续归档的离线离开见证，不声明物理孔径或运行时判定已验证。68–74 的暗点宽冠在 216 只露部分，212/214 多是软组织，保留第二组作部分视野困难候选。80–94 稳定看到相连的两颗宽冠，作为持续可见对照。先封存原三组窗口的全部原奇帧 ID 和偶帧原图/XYZ 哈希。同一 Release 使用原 P1 配置回放 40–219 全部源 `0.exr`，无初值、不跳帧；该回放读取原奇帧只用于正常提交及源合同核对，与仅用偶帧的几何筛查隔离。几何复用已封存的双空间折和整偶帧/对方偶组分母，不参看原生世界位姿，不变更 75% 或方向门槛。只有原生两端提交与偶组判据门槛满足后，才对固定奇帧做独立几何验证。
- **原生与偶帧实测。** 初次封装调用误把独立图片脚本当可导入模块，参数检查提前退出；改为调用独立的图像收据，未改先前的图、回放或验边内核。封存 `case-seal.json` SHA256 `c909080da13cc5fc8dad30a6f07fae5f999cafe12b8f372812db6ff342b0f2cf`。`python -B trial.py native default <seal>` 退出 0，**15/180** 提交、**14** 个非起扫世界位姿读回，仅提交 40–54；原图前牙两端 **8/8、0/8**。入口与留存源法向均为 0，源编号、XYZ 点数、接受存储和指纹核验通过；`default/audit-summary.json` SHA256 `1e96f9990af3d98c942bfaf0d46215d09298b07584d6272aea3db495c25eb2d1`。独立偶帧两轮 `trial.py even {r1,r2} <seal>` 退出 0，报告字节一致（`6076d2cf65673c4dd256371714df4cfa031075b55498111a25b527de6ae54920`）。三窗分别 **0/16**；前牙 48↔130 两折整帧较弱覆盖 **75.44% / 74.97%**，仍未满足完整门槛，预定两个整窗路线没有合格初值。持续可见对照的旧纹理方法也不通过，不能从失败判无共同面。未用奇帧评分。
- **首断点只读预登记。** 固定原长回放 40–219，将其与同二进制、同配置的 40–58 `--trace` 前缀逐行对账，删去新增观察字段后须与原前缀逐值相同。查实际选中候选、初值、校验更新和拒绝顺序；后期 ReLOC 失败与首丢帧分记。独立几何仅读 52–56 的原 XYZ，封存 52↔53、53↔54 正向相邻对照、54↔55、55↔56 以及 54↔56；从恒等各自正反使用支持充分的目标平面，保持原双向整帧、六方向和一致性门槛。入口 `Normals` 为零；无原生注入，不读取两个端窗几何奇帧，不使用旧图信息定姿。仅当有完整独立证据时才为本断点归因。
- **首断点实测。** `break_trace.py` 启动的 `SlamSample` 退出 0；初轮 Python 审计误认为跟踪明细在 `frames` 内联，退出 1。保留原报告，由 `break_audit.py` 按独立 `sourceTrace` 表核验：40–58 的所有原帧字段与长回放逐值相同，入口和留存源法向为零。`break_planes.py seal` 及 r1/r2 均退出 0；独立几何报告分别同字节（SHA256 `df1444b4fe7b26fd532bc13dd612d4759738b3fba80789f13e0b94d2e6ae0efa`）。54↔55 和 55↔56 两向各有六方向，整帧最弱覆盖 **86.92% / 86.03%**，同点正反 P95 **0.054 / 0.021 mm**。直接跳过 55 做 54↔56 则不合格，正反覆盖下界约 50.75% / 74.86%，相差 **16.15°**；不判定存在合法 54→56 跳接。
- **定位与下一步。** 55 自 54 的独立相邻原点步长 **1.088–1.299 mm**，V3 带入校验的实际选中更新量 **8.852 mm** 触发 `LargeJump`；四个精配准回退后都返回普通初值矩阵，初值与独立测量的同点 P95 为 **1.627–1.630 mm**。56 在陈旧的 54 上再次拒绝，实际更新量 **20.228 mm**，不能当作物理移动。57/58 后续 ReLOC 在构造 legacy TSDF 恢复地图时因 packed XYZ 没有该后端要求的有序栅格而退出，发生在首断点之后。更早已提交的 52↔53、53↔54 相对位姿对正反独立测量的同点 P95 分别 **1.129–1.130 / 1.175–1.197 mm**，两套独立测量自身差异各低于 0.03 mm。因此下一步先在早窗允许的偶帧及 52/54 上定位最早可测分歧，再决定是否在 Sample 实验中修复参考或初值。不能把补入 55 或增加接受数当成跨窗通过。保留原生前缀、原前牙返窗、奇帧及正负例。`first-break-trace/summary.json` SHA256 `11f953b5baa44331065478cae6b368cab0106775c4f3aceb25d90db4ab571b40`；`TrackingV3ContractTest --group all` 退出 0。P2 继续，无可入图因子；未修改产品算法、配置或 DSSI。

## 2026-11-25 · RTLC/P2：260921 失跟前位姿分歧与局部参考反证

- **固定首轮。** 只读取源偶帧 40/42/44/46/48/50/52/54 的本病例 XYZ，绑定原输入和 44–51 封存窗。逐对测所有同侧相邻偶帧与隔一个偶帧的短桥，沿用上一轮支持平面（恒等双向起步、固定整帧分母、75% 双向覆盖、空间跨度、六方向及 3°/0.35 mm 正反一致性）。拟合收据复跑一致后，才与默认报告的已提交 RT 比较；报告整帧同点 P95、质心、角度。只在独立正反过门且均与默认相对位姿相差超过 0.35 mm 同点 P95 时标为可测分歧；短桥不一致或未过门标未知。已有双空间折独立纹理/XYZ 测量仅作第二方法，不给支持平面拟合初值。并用同一配置对固定 40–54 做只读 Trace，验证全部原提交逐值相等后，核对最早可测分歧处实际参考、初值和精配准结果。仅用于定位与选择下一次 Sample 对照，不打开原奇帧几何，不调整运行阈值，不改产品行为。
- **早段实测。** `predrift_planes.py` 封存后拟合两次退出 0，报告字节一致（SHA256 `2e10ef62d618e9eb8249349182a4413e3ecf02bee80b14d517fb27301d65234d`）；13 对中 5 对过支持平面完整门槛且均偏离默认。44↔46 两份旧独立纹理折相对原提交的同点 P95 **2.992/3.004 mm**；平面的弱向覆盖一支只有 **73.99%**，不把该平面解升格。46↔48 的独立几何两支弱向覆盖 **81.92%/81.84%**、相互同点 P95 **0.028 mm**；与原提交却差 **2.571/2.589 mm**，旧纹理折也差 **2.508–2.510 mm**。44↔48 的四帧间隔短桥补证约 **1.39–1.41 mm** 的偏差。进到 48 时普通地图初值已偏 **2.56–2.58 mm**，实际 10 次 ICP 后提交仍偏，两臂相同。40↔42、42↔44 的平面测量未过整帧门槛；不能声称实际漂移由 44 或 46 才开始。40–54 Trace 的 15 个普通原始提交逐值复现，摘要 SHA256 `5c92604c5e5f14bfaad12380cb132d51ad200227a4f81cbda2fa497589dd32d4`。比对 `predrift-comparison.json` SHA256 `a3e9e270ecc139a7b685fe7bf5a062eb617e45088de9492677b780a868e67f40`；未读固定端窗奇帧几何。
- **因果参考对照预登记。** 以 **52↔54** 复核相同现象，选择该对因为源 53、55 均不在原端窗奇帧、并可在已有 Sample 探针中保留真正的最新提交 53、独立参考 52 与下一源 55。冻结 40–55 原输入、原默认配置与前缀。A 为已有普通地图/初值；B 使用 52 一张真实提交构建只读点图，给相同初值；C 使用同一点图，把已封存 52↔54 正向局部量测只作初值；D 用同一新初值、保留正常地图和正常提交。用未提供初值的反向量测与已冻结的两条 52↔53↔54 组成链核对最终位姿，同时按整帧分母评分；普通启动、阈值不变。B/C 走 Sample 只读精配探针，确认其账本和原提交不变；D 只在源 54 允许初值，查 55 是否自然续接，仍用独立 54↔55 复核。报告参考路径的实际差异，不把正向初值或一对通过当跨窗测量或放行依据。
- **四臂结果。** `predrift_reference.py seal/run` 中三项 Sample 都退出 0，40–53 前缀逐值相等，B/C 普通 40–55 原提交、候选前后和确认前后账本均相同。未用来构造初值的反向解与两条 53 短链同点 P95 **0.041 mm** 内。默认 A 的最终 54 对三者 P95 **2.240–2.260 mm**，整帧双向覆盖 **60.01%/62.56%**。B 保持相同初值，换 52 单帧参考仍为 **2.202–2.226 mm**、**61.85%/64.57%**。C 与 D 同一局部初值，最终分别为 **0.189–0.224 mm**（**78.00%/80.87%**）和 **0.254–0.291 mm**（**78.47%/81.17%**），覆盖和匹配残差门槛均过；D 普通 ICP 15 次后真实提交 54。单帧参考两臂的影子确认未过；D 的 55 虽正常提交，校验更新仅由原 **8.852 mm** 降至 **7.711 mm**，与独立量测仍差 **1.413–1.449 mm P95**，整帧只有 **72.26%/73.09%**，不能称续接成功。本对照固定初值后才比较所用参考路径，未证明参考地图总无偏差。`predrift-reference-control` 的输入封存 `da9ab4eeff821458d16d7cd5469c8542fbe3063e51aa1ce7979d1bc5eaefabd0`，评分 `summary.json` SHA256 `6a97d793054f60c5ac6d19c256dbd3b2210254fdb00619207a90c50a543c4f83`。
- **连续因果对照预登记。** 不再手给 55 的位姿。用同构建、同配置和原 40–56 前缀，既有 `xyz_adjacent_plane_prior` 只绑定连续源 52–56。在每个当前源到达时，只用最新已提交的原上一源与当前 packed XYZ 做正反支持平面，按既有门限选初值，随后走真实精配准和正常提交。与原 40–52 逐值对账，再对 52↔53、53↔54、54↔55、55↔56 逐对比已封存独立测量，保留全分母、0.50 mm/75%/0.45 mm 及 0.35 mm 同点核对。没有独立量测支持的提交数不计改善；没有用已封存端窗奇帧做诊断额外输入。
- **连续因果对照结果。** `adjacent_series.py` 和 `adjacent_series_score.py` 通过，40–52 原帧字段逐值相同；40–56 **17/17** 提交，入口和留存源法向均为零。53–56 逐个以真实上一提交作锚，进原 ICP，四个读回均不同于初值，且与已封存的正反独立量测相符。四对同点 P95 分别为 **0.154–0.161、0.124–0.140、0.227–0.262、0.078–0.082 mm**，固定双向整帧覆盖最低 **86.35%**。只证明 52→56 的四个相邻步骤可靠，不能回溯修正 52 前的偏差，或证明返窗提交、整窗几何和入图条件已达成。复跑入口在 `dist/rtlc-p2/prototype/26092128-capture-intake/`，`adjacent-52-56/summary.json` SHA256 `0aef14011438d5847fde2e07fecbbb187678d4925970f100cbb50c45f36394dc`。[同病例封存窗](#2026-11-25--rtlcp2260921-另一份实采归档的入场筛查)继续保留。上一轮 `TrackingV3ContractTest --group all` 退出 0。

- **绑定位姿初值停止后的续接预登记。** 使用默认臂未改的完整 40–219 清单、标定、配置和同一 Release，保留同一组 52–56 源指纹并仅重绑清单 SHA；57 以后不给初值。新增 Trace 只读记录提交、实际初值、精配准和拒绝。先核对 40–52 与原默认、40–56 与短回放的所有帧字段，其次用无源法向审计检查全段入口、留存、接受序列和读回，记录首个拒绝和原返窗提交。若 56 后有新增提交，首先独立量测 56→57 并将后续首个断点与可信相邻结果分开看；只有同点 P95 ≤0.35 mm 与固定双向整帧几何都过门的读回才计作验证。保持同次所有原始帧、两端 44–51 ↔ 128–135、封存奇帧、75% 门槛和正负对照；长段只是回放，不用返窗留出几何选试验。
- **长回放与第一个无先验步实测。** `adjacent_propagation.py` 和 `audit_v3_no_normal_replay.py --first 40 --last 219` 均退出 0。40–52 原默认及 40–56 短回放的原帧字段逐值相等，先验尝试账本也相同；57 后没有初值干预。**81/180** 实际提交，80 个非起扫世界位姿读回，入口和留存源法向均 0。连续提交到 87，88–115 未提交，116–117 恢复，118–147 再失跟。88 相对最后已提交的 87 以 **9.626 mm** 触发 `LargeJump`；90 起的 legacy 恢复入口拒绝另记。原前牙两端仍 **8/8、0/8**。56→57 独立 XYZ 正反拟合两次字节一致（`geometry-r{1,2}.json` SHA256 `ca9af7dbfc081dc444063cc4b709ba5ec7f5601fa182561aa99e8676c23f0eea`）。57 的普通初值差 **0.678–0.680 mm P95**，实际 ICP 后提交差 **0.322–0.329 mm P95**、双向整帧覆盖 **99.33%/97.02%**，是已验的一步自然续接。其余增量提交先记数量，不推定准确。`adjacent-52-56-long/report.json` SHA256 `6b2e4d0a18921348a48523012ea01699acb2e15d540656e25eacaad6b6630b64`，`audit.json` SHA256 `4fcffc59af54b2dd2410fdd8c9c1d85a08b69371b55fb8f3f9aace3e18abbaba`，`56-57-score.json` SHA256 `f3b88c07aecebfff8fcfc84c91e45412943acd8c024ac6eedf0af54e1669473c`。
- **偏差再出现的定位预登记。** 固定主窗和控制窗的全部封存奇帧。第一批只测连续 **57↔58 到 66↔67**，即第一个已验无先验步之后、同病例另一封存窗 68–75 之前可读的全部相邻对，不按原生残差抽样。每对仅从恒等独立正反启动受支持局部平面；固定输入与拟合报告后再读长回放原 81 提交，并按原 0.35 mm、整帧 75%、六方向及空间门槛分为符合、分歧、不能判。查到最早可测分歧之后仍保留全部十对和原初值、精配准输出，用同病例原纹理空间留出作为分歧复核。88 的直接前一源为已封存控制奇帧 87，仅可看已有原生 Trace，不能打开 87 去凑独立量测，也不把 86↔88 短桥当作直接替代。未验证的部分仍待证。
- **十个相邻对实测。** `adjacent_post_release.py` 的封存、双次拟合及评分均退出 0；拟合双跑字节一致（SHA256 `4434dd0912fdd10dbdcbbe9f82893e8621c2aa94991ddb2e642197576301c334`）。十对正反都通过固定独立几何，较弱整帧覆盖最低 **80.52%**、各方向均有六方向支持。长回放十个相邻读回均对两次独立量测相差超过 0.35 mm。最早是 **57→58**，普通初值差 **1.122–1.136 mm P95**，实际 15 次精配准的读回差 **0.671–0.688 mm**（较弱覆盖仍 **91.03%**）；58→59 差 **0.760 mm**；59→60 差 **2.135–2.138 mm**，读回弱向覆盖降至 **47.68%**。因此额外已提交的轨迹不能直接作为子图局部位姿，也不能用 ICP 自报残差或覆盖单判。证据 `adjacent-52-56-long/post-release-score.json` SHA256 `9b01b2f5e35874b419fe3e64f8d1d51573c51df5d889e6fd597e3277d827df31`。
- **纹理交叉复核预登记。** 固定正对照 56→57、首次分歧 57→58、后一对 58→59；只读四个允许源的原 `2.png` 与 `0.exr`。沿已有原像素 SIFT 对应、互为最佳与两个互斥空间折，在各自训练折计算三维刚体，对方折和全帧保持原门槛。分别绑定原输入与代码哈希；不用 V3 RT 或支持平面解作初值，再比较已冻结的读回。两折未过门则留作未验证，不换纹理阈值和受保护奇帧。
- **纹理交叉复核结果。** `adjacent_post_texture.py` 封存、两次拟合和评分均退出 0。三个同源相邻对的双折均合格，匹配点分别 148/110/100；两份拟合字节相同（SHA256 `290ec4cc6b4db64e638c25b9793a04983fbfa43995d619ad0682cb400be25ed9`）。57→58 两折读回差 **0.825–0.864 mm P95**，纹理与两份独立支持平面相差约 **0.18–0.20 mm**；58→59 两折读回亦差 **0.724–0.738 mm**。56→57 原先通过平面复核，但纹理两折读回为 **0.349/0.355 mm**，其中一折略超过 0.35 mm；不称同时通过两种方法。`adjacent-52-56-long/texture-score.json` SHA256 `aebbd16651a8f44eb43f7b8784d19387d9b8e8325a25c6d3d2cf7afd715cfdfe`。
- **针对首次重复分歧的因果对照预登记。** 既有 Sample 绑定合同容纳最多 8 个源；保留限制。只以同一连续源 40–60 比较既有 52–56 臂与绑定 52–59 的臂，40–56 的全部读回及先验账本须保持一致。57–59 每步只在当前到达时用真实上一提交和 packed XYZ 给初值，60 用普通路径。用此前锁定的正反 XYZ 量测和双纹理折核对 57–59 是否真实改善，60 只用已封存正反几何。检查初值与真实精配准提交是否各自通过，避免把普通 ICP 从好初值拉偏计为成功。原封存奇帧、跨窗条件和产品行为不变。
- **延长三步的结果。** `adjacent_52_59.py`、内含的 `SlamSample --sparse-replay` 与 P1 审计均退出 0。两臂 40–60 都为 **21/21**，40–56 的原帧字段和先验账本逐值相同，入口和留存均无源法向。新臂 57/58/59 均使用实际上一提交生成初值；原 ICP 分别进行 6/5/11 次、读回均不同于初值。58 和 59 从两种量测均分歧，变为与已封存的两份纯 XYZ 和两份纹理量测都相符；57 也同时满足两种量测。三步的同点 P95 最大 **0.195 mm**，双向整帧覆盖最低 **89.38%**。60 未给新初值，仍以 **2.131–2.149 mm P95** 的普通初值启动；真实提交比对原独立 XYZ 仍差 **0.836–0.855 mm**，虽好于 52–56 臂的 **2.135–2.138 mm**，但未通过。因此准确的上一提交能改善后继结果，不能保证普通预测和 ICP 持续准确。`adjacent-52-59/summary.json` SHA256 `ddfcca2b7fca5042231bb0f13ac1703420b4838736bb08c5475300281a7e382b`。
- **P2 决定。** 52–59 初值臂仅运行到源 60；全长可对账的仍是只绑定 52–56 的 **81/180** 臂，原返窗 **0/8**。不再用逐个源 ID 延长绑定来替代验证。下一次优先在 Sample 内比较由当前几何支持触发的因果候选与普通候选，保留真实已提交锚、无后见帧及独立评分；同时检验无充分支持时是否正确放弃。主窗 **44–51 ↔ 128–135** 及全部原奇帧和负对照保持封存。几何与原生返窗未同时达到，无可入图因子，不进入 P3；本轮没有修改算法源文件、产品默认配置或 DSSI。

## 2026-11-25 · RTLC/P2：由当前观测触发的 Sample 局部初值

- **预登记。** 目标是在固定实采全段中验证无需按源 ID 选择的局部初值能否恢复正确短段位姿、并使原返窗可达。只改 `SlamSample/TrackingV3SparseReplay.cpp` 的显式回放选项，保留既有逐源绑定诊断及其 8 源限制。回放选项绑定清单、配置与本病例标定的 SHA256，无指定帧 ID、无外部 RT。每个实际请求只可使用当前无源法向的 XYZ 和已提交的真正上一源；遇跳帧、失跟旧锚、无有效目标局部平面、方向不足、双向整帧不满足原门槛或正反分歧，保留原候选。拟合仅给初值，不能替代普通 ICP、接受账本、跨段验边或生成因子；当前不改库、默认参数或 DSSI。
- **验证口径。** 同 Release 比较关闭和自动初值，先核对旧冻结工件的关闭臂帧字段。主例仍为 260921 `_28/Upper` 40–219，使用原封存的相邻 XYZ/纹理量测，不用受保护奇帧做调参或跨段拟合；普通回放可以照常读原帧。比较 1535 462–511 既有几何正例和相似异牙 502–557，以及 260901 24–79 无回环对照；检验实际失败的几何门和缺上一提交的回退，不凭总提交数或同帧测量判定成功。对原 44–51 ↔ 128–135，只有同次真实提交且独立偶组筛查过门才打开原奇帧验边。固定原 75% 整窗、六方向和时序条件。构建 `SlamSample` 与 `TrackingV3ContractTest`，检查关闭/旧绑定是否不变，保存 CLI 合同、帧审计、保护例和拒绝原因。

- **实现及边界合同。** `xyz_causal_plane_prior` 只在 `--sparse-replay` 显式提供先验 JSON 时安装；复用原点到面双向同对固定验算，检查双方均有六方向并过整帧和循环门槛，只给普通精配准候选。旧 2–8 源绑定、普通回放不变。Release 双目标和 `TrackingV3ContractTest --group all` 均退出 0；构建重新编译了工作树原已有改动的 `RecoveryAttemptWorkflow.cpp`，当前 A/B 使用同一新链接库。冻结旧工件在 `prototype/sample-causal-prior/baseline-binaries`；新 `SlamSample.exe` / `Slam.dll` SHA256 为 `496fc4673322bdfd3518176399103870541d5e36e72498009462e04b16422d7e` / `4a7f4abac7afeb6389885189d40cf7c829529133c89e2145b319843714fed977`。旧绑定 40–56 的 17 条原报告帧行和 4 次先验尝试逐值一致。用原 52/54/55 做缺源合同：54 在 52 旧锚上没有测量或先验，55 找到真实提交的 54 后可按几何给初值；错误配置 SHA 或带帧 ID 的自动配置均退出 2，不写报告。首次 Python 封存预检误从回放报告取标定哈希，在调用 Sample 前退出 1；改从原逐源审计读 SHA，原回放与数据未动。

- **260921 全段实测。** 同输入 40–219，关闭臂 **15/180** 与原冻结 180 行逐值相同；自动臂 **49/180**，提交源 **40–87、166**，起扫之外 48 个世界位姿读回，源 ID 和留存指纹审计通过，入口和留存源法向均为零。47 次初值来自当时真正上一提交；130 次因上一源未提交而没有量测，另两次未过同对检查。其中 87→88 虽本地残差约 **0.036–0.037 mm**，整帧较弱方向仅 **67.25%–67.30%**，按固定 75% 拒给新初值；88 随后普通提交被 **9.406 mm** 更新以 `LargeJump` 拒绝。原前牙两端 **8/8、0/8**，不打开原奇帧跨窗评分。两臂报告 SHA256 `d591a9e77ad9c36363f329959334d70ea3e718c427e1f4eb828d37ccd16511e8` / `b889709e10ea0f035c77263d3553c10120a7c78ba8316e3f83009b330ede8a49`。

- **独立几何和首个反例。** 在 20 个原已封存、有合格正反独立量测的相邻或短桥上，关闭臂 **7 个分歧、13 个未提交**，自动臂 **19 个符合、1 个分歧**。46→48 同点差从 **2.571–2.589** 降为 **0.029–0.049 mm P95**，57→58 同时通过两份 XYZ 和两折纹理。保留首个反例 44→48：差从 **1.393–1.413** 恶化至 **5.646–5.731 mm P95**，不能据后续短段通过信任整个早端子图。`prototype/sample-causal-prior/260921-fixed-geometry.json` SHA256 `8d9f70025b8388ee3441a54b5a3ad6b2ea5ff5256f210b03c0f09d7cb1730b2f`。下一项只用已封存的 44→46 原纹理两折及两次原生回放报告，把早段错误分解为先验自身与地图精配准的影响。不另读封存奇帧，不调自动门槛。

- **早段路线交叉复核预登记。** 44→46 的自动先验两步合成与原两折纹理差 **0.194–0.198 mm P95**，两步真实提交合成差 **0.179–0.212 mm**；关闭提交差 **2.992–3.004 mm**。45 只看已有回放账本，未读几何。46→48 也通过原独立量测，而 44→48 的直接平面双向解与这条路线相冲突。固定原 44/46/48 原图和双折，对照各自独立纹理两步合成、直接两份平面解、关闭/自动读回和原两个直接纹理拟合作为参照。按原 44↔48 空间折互换核对匹配残差，同时按原双向整帧覆盖评分；保留原反例，不能用局部纹理取代整帧门槛，也不把两解一致误认成独立真值。`44-46-seed-decomposition.json` SHA256 `ddb4781afc87601e4b628bc856989dda9c2e7be6385d5abc915981e2e0d23136`。

## 2026-11-25 · RTLC/P2：Sample 初值对照和 260921 的首断点

- **收齐同构建对照。** 在 `dist/rtlc-p2/prototype/sample-causal-prior/` 核实六个已存在的原生回放 `invocation.json` 均为退出 0，报告哈希与回放收据相符，入口及留存源法向均为零；没有重跑。用同一个 EXE/DLL 执行 `python -B revisit.py`，六次 `--revisit-submaps` 也均退出 0。1535 关闭/自动均提交 **50/50**，七个子图同源；固定 462–469 ↔ 504–511 的整奇帧覆盖为 **83.23%/94.02%** 与 **81.79%/94.10%**，均有六方向、几何通过且 `departure_unproven`。相似异牙关闭/自动分别 **54/56、56/56** 提交，自动补入 542/551 导致末两个子图边界不同，两臂各 **0/10**，不作逐边一一对拍。260901 无回环两臂 **56/56**、子图同源、各 **0/10**。六份报告均为 `geometry_only_no_revisit_factors`。额外的 Sample 单编译单元 ASan 检查两例未报错，但源 55 的提交与 Release 不同；不把它当作整库检查或位姿证据。
- **44↔48 未重拟的交叉复核。** `python -B route_44_48.py 44-48-route-r{1,2}.json` 分两次均退出 0，结果逐字节相同，SHA256 `3642f9fb15a4f0ff8443513c25247b7f3674830784cb639c035a3f8cf93223dc`。直接平面两方向的完整体素覆盖 **90.68%/86.11–86.63%**，但固定 37/39 个纹理对应在 0.25 mm 内均为 **0/37、0/39**；直接纹理两折交叉为 **32/39、35/37**，44→46→48 两条纹理合成也为 **35/37、32/39**，其整帧较弱覆盖仅 **62.09–62.16%**。关闭原生读回也是 **0/37、0/39**；自动读回变为 **26/37、21/39**、整帧较弱覆盖 **60.25%**，仍未通过。跨对纹理可能复用原特征，不能作为物理真值；两种独立信号明确冲突。保留原反例，但不把直接平面解当成可信真值来归因自动初值，也不把纹理吻合当整帧通过。未读任何端点奇帧。
- **88 诊断预登记。** 仍只在 P2，定位自动臂的首个失跟源 **88**。使用封存的持续可见对照内偶帧 **82/84/86/88/90/92**，不打开其奇帧或原前牙返窗留出。固定 **82↔84、84↔86、82↔86** 做相邻和短跳控制，**84↔88、86↔88** 测跨断点，**88↔90、90↔92** 仅作事后对照，不能生成 88 的初值。以原独立纹理双折和 XYZ 支持平面正反两条路线评分；保留整帧分母、0.50 mm/75%、空间跨度、方向和一致性。若 88 的可复核初值可用，再冻结同一估计比较 86 单帧与 82/84/86 已提交的多视角支持，逐一报告贡献、是否仍存在分歧；不读未来帧定姿、不改变 P2 验边门槛。本轮仅写生成诊断和记录，无发布、无因子、不进入 P3。
- **88 固定一跳和两跳。** `first_loss_88.py` 两次退出 0，`first-loss-88-r{1,2}.json` 逐字节一致（SHA256 `95ee4c947dd30d7b772371cb352e9348596156a73684846e8ce5a1f5f8c43cd5`）。**86↔88** 双向六方向、同点正反 **0.024 mm P95**，与两个独立纹理折最大差 **0.292 mm P95**；但整帧较弱覆盖仍 **63.99%–64.10%**。**84↔88** 两方向同点差 **5.493 mm P95**，纹理仅一折有解，不能给 88 一个可靠的两锚初值。**84↔86** 的两份平面与纹理最大差 **0.179 mm P95**，与自动实际提交却差 **0.518–0.530 mm P95**，早于首次拒绝。**90↔92** 事后对照两方法过原门槛，未参与初值。按预登记多视角试验没有可信双锚初值，不做原生补位。
- **固定视域归因预登记。** 只读取上一项已封存的 **84↔86、86↔88、90↔92** 偶帧和两方向平面/两折纹理的四个现成解，绝不改拟合。保持原双向 0.50 mm 体素分母。对每个未覆盖的原体素依次检查完整原始目标 XYZ 能否补回、未补体素在对方校正左目栅格是否名义出界、名义在界内时落点是否有有效 XYZ。报告各解、共同出界数量及出界像素余量；不重新定义覆盖，不当作物理误差界或运行时离开证据。比较 90↔92 全门槛通过的事后对照，检验源 88 是视域变化还是错误位姿主导的可分量证据。
- **固定视域实测。** `fixed_visibility_88.py` 两次退出 0，报告 SHA256 同为 `37b384c9699d97f2f3db0157f05363570326e4a16ae0f190c58222bdc902ec21`。**88→86** 固定 **1,933** 个源体素，四解仅有 **1,232–1,239** 个原体素近点；加入全部原始目标 XYZ 仅补 **20–23** 个，仍只有 **64.77%–65.18%**。四个解都不匹配的 **658** 个体素里，**439** 个均名义出界（**397** 个各解均超过 8 px）；反向 **166/278** 一致出界。**86→84** 有 **289/385** 一致出界；过门对照 **92→90** 也有 **181/317** 一致出界，但其原覆盖已过 75%。源 88 的低覆盖有明显裁切分量，仍有其他有效性/几何缺口；不能用裁切分量重定义 P2 验边分母或作为离开证明。
- **失跟前位姿归因预登记。** 只用自动臂的原报告和 84↔86 四个既有局部测量，在共同源 **86** 的完整 XYZ 上比较 84→85→86 四条冻结组合：两次相对初值、初值加提交、提交加初值、两次提交。相对变换均以当时真实上一源提交作锚。若可从原 trace 唯一核对实际精配准输出和选择分支，记录其状态；缺 trace 时不推断。只使用 85 的已有先验/提交数值，继续封存 85 原几何。不生成或注入候选，不调整阈值。用该结果选下一次 Sample 试验的单一责任边界。
- **失跟前位姿归因实测。** `seed_drift_84_86.py seed-provenance-84-86-r{1,2}.json` 分两次退出 0，逐字节相同，SHA256 `8b98dc502ab7cca3ab7aa0d03aa825e21c877533912507a1fce2cdc0d2106377`。两次相对初值合成与四个局部测量相差 **0.017–0.169 mm P95**，两次 XYZ 初值经普通 ICP 和原校验的候选合成为 **0.160–0.281 mm**；两次真实提交是 **0.483–0.530 mm**。逐个源读回证明，85、86 使用真实上一源作锚，原 trace 的两个候选都过校验，提交矩阵逐值等于 `continuity` 选中的替代候选，且 XYZ 先验分支的实际 ICP 残差分别 **0.204、0.198 mm**，替代候选为 **0.221、0.222 mm**。单靠较低残差不能保证正确；本处有两种独立测量交叉支持。冻结合成只归因，不等于新的连续回放结果。
- **下一次条件。** 先在 Sample 保持自动因果输入、原生 40–84 前缀和普通 ICP/校验，用候选矩阵绑定做 85 后的选择反事实；如果前缀或候选对账不全，保留原选择。随后用独立 84↔86 测量检验真实提交是否改善，同时固定原奇帧，核对首拒是否仍为 88。当前既有一次性选择试验不能和自动先验合用，需留在离线 Sample 边界，不得把固定源诊断推广为算法或产品规则。只有受支持候选、更短轨迹和完整原返窗逐步复核后，才再看子图几何与离开门；不调 75% 整窗门槛、不发因子、不进入 P3。
- **首个选择反事实预登记。** 只改 `SlamSample/TrackingV3SparseReplay.cpp`，复用已有 Sample 编译门控和 `--selection-replay`；另用因果绑定 kind，不改旧一次性输入。绑定同原清单、配置、标定和因果先验；指定 85，核对当时真正的 84 提交矩阵、当前确实提供的 XYZ 先验和原两条已校验候选矩阵。动作仅是在原选择理由为 `continuity` 时保留普通校验通过的 XYZ 分支；失败自动走正常候选。只改 85，86 及其后无覆盖。A/B 用同一新 EXE/DLL 和原 40–219；帧 40–84 的所有提交行必须等于封存，核对源 85 的真实读回和 84↔86 独立评分、首拒和完整返窗。另改一个正确格式的候选矩阵作为故意不匹配对照，输出应回到 A；错误绑定 SHA 应在送帧前失败。有旧一次性/选择合同就按冻结输入回归。保留生成报告，不改产品库、默认配置、ReLOC 或 P2 验边。
- **构建与旧合同实测。** `cmake --build dist/build/x64 --config Release --target SlamSample TrackingV3ContractTest` 和 `TrackingV3ContractTest --group all` 均退出 0。新 EXE/DLL SHA256 为 `ab7e57e83bef7bc1544810ba0dfc40ca55b624c7474f662944fa7b71e980bab1` / `7d2f2fbf4a6f6a2ffffe3bec0fd6d7536f19db7f8ad72d88b1d4164fddbb2dc0`；构建也重编了工作树原已有改动的 `RecoveryAttemptWorkflow.cpp`，选择对照共用这组新工件。260817 旧一次性源 12 fixture 复跑退出 0、8/8 提交、输入/留存源法向为零，选择读回与八条原帧行全等；报告 SHA256 `1ffa2976f4880d6e783d770699d6cd3372daabcbabf2848ea90b3438c1b15878`。新因果绑定错误 SHA 退出 2 且无结果；同构建关闭臂退出 0，260921 全 180 帧行与旧冻结自动先验报告逐值相等。
- **源 85 的真实提交反事实。** `selection_replay.py` 全部运行正常结束。对照／精确／错矩阵三臂均输入同一无源法向 180 帧，40–84 帧行逐值全等，三个独立源 ID／留存审计均通过。精确臂仅源 85 保留两个实际同矩阵的校验分支 0 和 1，读回等于绑定 XYZ 候选；错矩阵臂判 `native_candidates_differ`，未保留，完整 180 帧行和 trace 等于对照。真实 84→86 读回的同点 P95 从相对原两条 XYZ 和两折纹理的 **0.483–0.530 mm** 降为 **0.216–0.246 mm**。`selection_score.py` 两次评分字节一致，SHA256 `f2dafaabc4391f995f34fa05262416c10cedf51d9f583ea5fa9f24dcb7a5a355`。三臂提交 **49/50/49**、非起扫位姿 **48/49/48**，都在 88 首拒，前牙返窗 **0/8**；精确臂另提交远处的 209，未独立验证该提交，无回环意义。精确臂报告 SHA256 `128179e64e3487fc148978492c9d4c5bb6ef20ba78f11b0f3cfd0888bbde004b`。验证的是一次选择对局部轨迹的因果影响，此固定绑定不是自动规则。
- **源 88 候选归因预登记。** 不再改 85 或逐帧强制分支。固定三臂报告、两条 86↔88 XYZ 与两折纹理；只用原源 88 的已封存完整 XYZ 和本臂 86 的发布坐标。逐条评分 88 的原 trace 初值和实际细化结果，记录与原独立共视量测的分歧以及原拒绝原因；未提交候选不能替代真实世界位姿或降低未来验收。86→88 的原整帧较弱覆盖仍不足，只作缺口分解。
- **源 88 原生候选实测与交接。** `selection_trace_88.py` 两次退出 0 且报告字节全等，SHA256 `c8bddc74cf7e44202d4e30be6373f3eb80f7ee340d8657a3300843735ceccd1e`。两个有效实验臂的 87→88 均因整帧支持不足没提供 XYZ 初值，原拒绝仍为 `LargeJump`（实际校验更新 **9.406/9.197 mm**）。关闭臂残差较低的 ICP 候选距四份独立共视测量 **0.708–0.965 mm P95**；改 85 后降为 **0.263–0.530 mm**，仍有两折纹理超 0.35 mm。留在普通初值的分支也仍偏 **1.823–2.041 mm**（关闭）或 **1.830–2.012 mm**（精确）。不能把低残差候选等同于正确位置，也不能把失跟仅归因于校验。下一次停止按源 ID 覆盖候选，先以 88 的同一固定视域证据，在早已提交的局部参考上检查是否存在可独立验证的因果新初值，并复用 90↔92 控制；若需要多视角须先验证历史局部位姿和双向支持，不能跨缺口用后续真实姿态为前端定姿。1535 仍缺运行时离开证据、260921 仍无完整原生返窗；没有可入图因子、P2 未放行。

## 2026-11-25 · RTLC/P2：260921 首拒前局部参考的覆盖边界

- **预登记。** 用同病例标定和已有封存的偶源 **82/84/86/88/90/92**；不读任一原奇帧，不查看原前牙返窗。先按两条 XYZ 和两折纹理在原料上核对已提交的 82→84、84→86 位姿（每份同点 P95 ≤0.35 mm，且原角度/质心门槛）。在 **86↔88** 原四个固定解下，逐个比较单帧 86、两帧 84/86 和三帧 82/84/86 是否能覆盖源 88 的原 **1,933** 个体素。前向用逐源去重的匹配并集，反向逐相机计数并附全体体素比率；同时报告用完整原始点取最近邻的固定姿态补点对照。再让历史相对位姿分别取两条独立平面和两折独立纹理的冻结组合，以区分参考位姿与参考视野；诊断组合不写入回放，不作为真值。90↔92 只校验复现既有覆盖与方向，任何 88 的参考和初值都不用它。四个固定解先复现 86 单帧覆盖，再看附加参考；若仍达不到前向 75% 就停止在这三帧的参考上试拟合。即使达标，也要先过独立留出才考虑 Sample 初值。保持原子图验边门槛、原生提交和真/假对照，不发因子。
- **实测。** `recent_reference_88.py recent-reference-88-r{1,2}.json` 分别退出 0，逐字节相同，SHA256 `fbfeb3eb364e98560da698590a9f5c963634fcdcd4df68ce884cdede51887d80`。两组原生读回里只有改过一次源 85 的实验臂，其 **82→84、84→86** 两段均与四份局部量测相符；关闭臂 84→86 没过。合格实验臂 **82/84/86** 在四个固定解下只能覆盖 **1,349–1,354/1,933（69.79%–70.05%）**，并入原始点也只有 **1,361–1,366（70.41%–70.67%）**；反向按三相机原分母为 **3,272–3,284/4,297（76.15%–76.43%）**。换为四条独立测量组合后，最好的前向补点结果是 **1,364/1,933（70.56%）**。单帧 86 和事后 90↔92 双向分母及命中数复现前轮。停止拟合三偶帧诊断；这排除了在这些固定解下仅靠 82/84/86 补齐源 88。尚不能推出最近原生提交 87 的作用，或所有历史和位姿均无解。
- **最近已提交参考预登记。** 不重复帧 87 的几何拟合，只从原生回放读原 86→87 的两条估计、87 的实际提交和 87→88 的两份未过整帧门槛的候选。把后二者分别经原 87 提交与测量位姿转到 86；用已经冻结的 86↔88 两条 XYZ 和两折纹理在同一源 88 原 XYZ 上评分。已提交与仅估计的挂载分开报告，保留方向与样本数；只用原偶帧 88 评分。只有至少一组真实先行参考与独立共视测量一致，才用只读原生回放检查 87 的互补覆盖；无支持不得给出初值、绕过原校验或打开 P2 的原奇帧几何。
- **最近已提交参考的否证。** 核对 `last_committed_87.py` 及两份既有同哈希结果 `last-committed-87-r{1,2}.json`（SHA256 `959724ad6a779015d96712bb39c1ede380c377ea943192527e2ccfdf2185c82e`）。两臂原生帧 86、87 均实际提交并通过留存核对；88 在两臂均未提交。用 87 的读回挂载，88 的正反候选相互只差 **0.019 mm P95**，但与 86↔88 四份冻结量测相比，对照臂为 **0.360–0.644 mm**；源 85 选择反事实臂仍有两个固定比较约 **0.372 mm**，超过原 **0.35 mm**。四组只挂到 86→87 量测的组合均相符（**0.020–0.269 mm**），只说明这些相邻量测可互相预测，不能替代原生提交。按预登记停止在源 88 追加这一帧的参考或覆盖源 ID，不打开帧 87 原数据及原返窗奇帧，不给初值或输出新因子。

## 2026-11-25 · RTLC/P2：261021 已有标定归档的同牙返回筛查

- **预登记。** 元数据记录显示 `D:/Data/output2610211843_graycode` 的三个现有 Upper 归档 `output-35-10`、`output-45-38`、`output-55-45` 分别有 196、190、183 个源目录和病例自带标定。分别从原源 0 按步长 6 取存在的偶源，查看原归档纹理及同一索引的左右目曝光；不假设曝光用途或已对齐，也不把这些子目录拼成一次扫描。只在固定偶源 0、80、160（缺源就记录）核对 `0.exr` 在本病例 `P_L` 下的名义投影；此步不拟合牙面、不读奇源、法向或旧位姿。先从两侧原图选出可指认的同冠端点和中段不同牙区；没有独立时序成因的缺帧或缺匹配不算离开。若符合，先封存具体原源 ID、常规连续区和现有负例，再用原整窗门槛验几何；无明确标签就记待证。特定投影编码不参与放行。
- **入场实测。** `prototype/261021-archive-intake/scout.py r{1,2}` 两次退出 0，三组报告和图幅逐字节一致（报告 SHA256 `2c606854158241a42a82633606e2fb59b9900e4cfe31c76812c3affa8dddcda6`）。同病例标定的 8 个有效固定样本名义左投影 P95 **0.035–0.579 px**，只核对数据格式。抽样各 **33/32/31** 张原纹理及同索引左右图。归档纹理持续显示同一平坦样本标记；第一组左目可见同一标记随距离改变，后两组左目大幅过曝；三个归档都没有可辨认的同牙离开和返回序列。第一组原源还缺 59 帧，缺失不作离开证据。未送入 V3，不把这些光学档案列为 P2 正负例。

## 2026-11-25 · RTLC/P2：1535 按历史双层线索检查新的实扫窗

- **预登记。** 从旧 G0–G3 稠密诊断的 17631 历史双层线索选源，早段固定 **336–343、348–355** 两个备选，在晚段固定 **1752–1759**，常规同牙控制为 612↔648。既有无输入法向长回放从 522 起扫，不能覆盖早窗且晚窗未提交；旧 0–2032 接受序列仅定位实采源范围。先以本病例标定读取这些固定窗口的原偶帧 `0.exr`、`2.png`，复用双向纹理对应及局部刚体粗测，不读奇帧、源法向或旧位姿。查看 700、1050、1400 的原纹理用于同窗中段标注。原始像素粗测只筛是否值得从真实起扫源建立新的连续无输入法向回放；不作为最终验边，不动原 75% 整窗留出、相似异牙和无回环对照。旧层线索是标签提示，不能用旧法向或位姿替代验收。
- **首历史时段实测。** `prototype/1535-17631-intake/screen.py r{1,2}` 两次退出 0，报告 SHA256 均为 `40a15f140220737bddb5f29b2f5b58234a0546436b17dfe17d46f62ef5420aca`。九个各自窗内的连续偶帧对有 **53–116** 个刚体内点，持续可见控制 612↔648 有 **23** 个内点且单帧整云双向覆盖过 75%。两个早窗与晚窗共 **32** 对只有 **0–5** 个互相匹配，均不能建立独立跨窗初值。原图的共视牙面范围也明显不同；旧 1.25 mm 邻域的双层线索不能直接用来选这两组整窗。保留原窗作为反证，不据此断言局部牙面不是同一处。
- **第二历史时段预登记。** 只用旧双层记录中早段另一个独立时段 1021–1042，固定候选 **1024–1031、1036–1043** 对相同 **1752–1759**，中段图固定 **1202、1386、1568**。除源 ID 外复用上述程序和持续可见对照；原首轮结果原样留存。仍先查原偶帧能否测得同一区域和足够共视，不从后续几何留出选窗或运行 P3。
- **第二时段实测。** `second_epoch.py r{1,2}` 均退出 0、报告 SHA256 `b71b9e8272a2f896a373a66726476028f7f2bf9b8d74934c80c7f1fe20417373` 相同。32 个跨窗偶帧对均只有 **0–4** 个互相匹配，九个窗内连续对为 **50–100** 个刚体内点。原图两端看到不同视野，未能独立绑定同一冠的整窗。两轮持续可见对照均为 **496/562、455/455**（88.26%/100%），输入未读法向或旧位姿。停止按 17631 局部旧层挑回环正例，不启动 1,760 帧长回放；不因此否定旧局部线索，也不将其计为相似异牙真值。

## 2026-11-25 · RTLC/P2：1535 独立中跨度原图候选

- **预登记。** 先前同病例外观候选按至少 36 个源 ID 排序，前六个均为 36–48 的近段（包含持续可见及已查窗）。本次只在实际存在的源 0–2695 中，按 8 的固定步长看偶帧，候选间隔 **80–512**；用现有 RootSIFT 近邻票，各 24×24 源 ID 块至多两对，最多原样核对 120 对。只在对应的偶帧读 `0.exr`、`2.png`；用原同病例标定和双向独立身份点对兼全视野覆盖筛提案。已封存的难例、持续可见和两类负例不改。候选只有在原图中先辨认同冠及中段另一区域后才封存连续窗口并跑 V3；不得靠未知或无对应证明离开。最终仍须同次无源法向提交、原整奇帧留出和时序各自通过。此次中等跨度是检索范围，超出范围只记未测。
- **实测。** `prototype/1535-midspan-intake/retrieve.py r{1,2}` 两次退出 0、报告逐字节一致，SHA256 `23928307c8dc34431f64e928e30f9c917a45400d974a43873dd53404a274b94a`。337 张输入原纹理产生 9,020 对有票候选，复核前 120 对；10 对有 ≥18 个去重刚体支持，较弱单帧全视野覆盖最高 **58.23%**（640↔720，58 个支持点，双向 61.72%/58.23%）。单帧结果不是多视图覆盖上界。640–720 的 11 个偶源原图样本和排名第二 536–640 的 8 个样本均可从首段到末段反复辨认同一斑点及冠缘，没看到另一区域的离开证据；其余候选不能据低匹配判定离开。两份原图小图 SHA256 分别为 `03d4fa5d6865fef8d9e4852e5dd44153acc6a22e3d9bf2f4c6bc0e23cfeb5ac1`、`e3861d02cb03f435d40ca2025aa0e1e3fb6b05d6953b2d9cd9e7d6c64bc9ada6`。未读奇帧、源法向或旧位姿，没有创建新的正例窗。
- **对照原生失跟而不重跑。** 原 522–2013 的同次无输入法向报告中，640–720 共送入 **81**，提交 **57**；700–720 连续 **21** 帧未提交。但原图样本显示 704、712、720 仍有同一冠面，因而这次失跟不能为该段补作离开标签。没有把欠覆盖的单帧匹配、失跟或旧稠密结果导入图。原 P2 精确整窗、异牙与无回环对照保持；后续优先补能在同一回放上独立标注离开与返回、并能冻结足够共视的现有正例。P2 未放行，无可入图因子，物理误差及端到端预算仍待证。未修改 C++、产品配置或 DSSI。
- **合同复核。** 现有 Release 的 `TrackingV3ContractTest.exe --group graph-optimization` 退出 0，`git diff --check` 通过。合同结果不替代上述实际无源法向回放正例。

## 2026-11-25 · RTLC/P2：1535 用冻结长轨迹筛查返扫

- **预登记。** 仅在 G0–G3 的原 0–2032 冻结清单内检索，使用其中已接受偶源按 8 步抽样；由实采 `0.exr` 中位视点和旧诊断位姿估计端点的粗略共视。从两端中心相距 ≤5 mm、旋转差 ≤25° 且间隔 ≥40 的组合里，优先选中间有连续三组样本把两端中位视点同时投出名义左目孔径 ≥1.5 mm 的提案。按 40–119、120–255、256–639、640–1600 分组，每组最多检查 20 对并按源 ID 去重；原 468↔504、614↔658、528↔2008 只作检索对照。旧位姿及孔径只供排序；即使离开余量较大也须由原图辨认同牙、复核中间实际扫到另区。只在选出的偶帧独立验双向纹理/XYZ 粗对应及全帧覆盖，封存适用的固定窗口后才开始原生无源法向回放、锁定原提交并验完整奇帧。原 P2 75% 门槛、全部留出、异牙与无回环对照不变；检索失败不代表没有回环，旧法向与旧位姿不用于验收。
- **实测。** `prototype/1535-frozen-path-scout/scout.py r{1,2}` 均退出 0，报告 SHA256 相同：`5bf35c8e35dde1c60e50aaeac797c853113699806f47656e1f13ca6823dff8c2`。229 个偶源入选；四个跨度层分别有 0/4/1/0 对满足旧位姿筛查，源块去重后为 0/2/1/0 对，三对原真几何分别只有 **10、11、6** 个刚体内点，都不足以封存同牙正例。已知长返回 528↔2008 的旧中位视点相差约 1.36 mm、名义中段出界 42.39 mm，但旧端点视角差 **79.14°**，仍被检索条件筛掉。持续可见控制 614↔658 名义余量为 **−3.88 mm**。旧位姿适合作诊断提案，不能据它判定未命中是没有实际重访。停止在这一旧轨迹筛法扩阈值。

## 2026-11-25 · RTLC/P2：261013 实拍回扫的视角复查

- **预登记。** 同病例原图已标明 112–119 和 224–231 的两颗有斑纹前牙是同一组，160–175 实拍后磨牙；原窗及其几何失败完整保留。此次只从同一归档的早段 **80–128**、返回段 **208–280** 固定按 4 步读取偶源 `0.exr`、`2.png`，重点核对原窗之外的视角；标定使用病例根文件，原始源 ID 不重编号。按同一双向纹理粗对应和正深度整云 0.45 mm 体素报告双向覆盖、小窗内定位证据。比较旧正例偶源对及早段、返段连续对；不读奇源、不从旧 RT 选点，不把当前单帧筛分裁成 P2 放行。只有原图独立确认同一前牙、足够整窗共视，才冻结新完整窗口和留出。若此前已看过某个奇源，记录用途和范围，不能重新当盲数据。
- **筛查及冻结。** `prototype/261013-view-revisit/scout.py r{1,2}` 两次退出 0 且逐字节一致，SHA256 `c8d7983ef57083be9e81de8fb147940c66f901322a79b5528589cedbb6cba3ec`。247 对中 31 对有足够原XYZ刚体点；最强 116↔220 与既有试验窗有交叠，保留作开发对照。选排名第二、两端均在原固定窗外的 **84↔236**：37 个内点，完整单帧覆盖 **1,343/1,481、1,297/1,393（90.68%/93.11%）**。两端原图可辨认同一光滑冠面和相邻牙尖裂纹，原 160、164、168、172 连续实拍为另一颗有暗斑的后磨牙和舌侧。标注只到牙区临床外观和原序列，不当作精确物理孔径界。按固定 8 源 ID 整块冻结 **80–87 ↔ 232–239**、中段 160–175 与完整回放 **80–239**，在任何新的留出评分前固定。不改既有 112–119 ↔ 224–231 或其失败结果。
- **原生验收预登记。** 用现有离线 4096 配置、无初值注入、同病例真实标定，逐源只送档案 `0.exr`。逐源校验提交指纹、读回世界位姿和 0 输入/留存法向；若两端都提交，用同次报告和完整时间轴明确划出两段。先测自动几何候选，再给 84↔236 的固定原纹理初值作对照；纹理只提供初值，独立几何只用偶帧局部目标支持及两个整组奇源留出。原双向覆盖、方向和残差门槛不动。若没有返窗提交，先记录前端断点；若有但验边拒绝，用固定候选分开解释召回、子图位姿和视野，不能再按新奇源挑窗。任何结果都不直接生成入图因子。

- **原生 80–239 实测。** 已启动的 Release `SlamSample --sparse-replay` 正常退出 0；`audit_v3_no_normal_replay.py --first 80 --last 239` 退出 0。160/160 原源 ID 连续输入，留存 XYZ 数与逐源独立正深度计数逐项相同，入口和留存源法向均为 0。**99/160** 提交（80–178），非起扫世界位姿及读回 **98/98**，点图和 CUDA 位置积分各 99 帧。两端窗分别 **8/8、0/8**，179–180 因 `LargeJump` 拒绝（最后对应 3473/3363，残差 0.306/0.526 mm）；181–239 的 59 次 feature ReLOC 在 legacy `mapMesh` 入口拒绝 packed 帧，和首个断点分开记。较早从 112 起扫的 4096 报告中 179、180 均提交，但其历史和构建不视作本次受控消融。返窗没有原生站点，不调用跨窗精验，不开启原奇帧的独立几何评分。证据在 `prototype/261013-view-revisit/native-4096/`，`report.json` SHA256 `09a11730d2eb4e95aa7a249195b823531835e6b2158671080b1461055379f268`，`p1-audit.json` SHA256 `72b9ec56c1475babe2745ef9cbdec44cb1740387432fe60e161fe78434ee0bc5`，`seal.json` SHA256 `79ab679c40451eb773034065e3766e057c724a9d9850dbcfde88651bd8911201`。
- **首断点对照预登记。** 保持完整 **80–239** 输入、Release、病例标定和 4096 配置，用已有 Sample 一次性初值合同，将早先的 **178→180** 纯 XYZ 测量只绑定到本次已提交 178 的相机及指纹。复核该初值的来源帧、原偶帧和 178→180 独立纹理报告；178→179 和 179→180 的既有纹理检查较弱，不增加第二个初值。179 保持普通拒绝，180 仍须通过正常参考精配准、位姿校验、提交和 XYZ 读回；181 后走原路径。不放宽门槛。基线和试验的 80–179 帧记录须逐值相等；固定 176–184 局部 Trace，只核对首个恢复与后续实际断点。若完整返窗仍无提交或局部读回不可靠，保持 P2 待证；不能以给定初值或新提交数代替精确整窗留出与离开证据。

- **180 单次初值对照。** `one_shot_180.py` 的 Sample 与 P1 审计均退出 0。80–179 的全部帧字段逐值不变，160/160 点数对账，入口和留存源法向均为 0。实际提交从 **99/160** 到 **153/160**，新增长段 **180–233**；152 个非起扫位姿读回，点图与 CUDA 位置积分均 153 帧。第 179 帧保持原拒绝，Trace 显示被选择候选的更新为 **8.436 mm**；第 180 帧使用 178/序号 99 的已提交锚，精配 15 次后以 **3,363** 对应、**0.183 mm** 残差正常提交，和初值不同，未用 ReLOC。固定原纹理 30 个身份对应的 P95 **0.463→0.361 mm**，同点对独立刚体 **0.405→0.297 mm**，读回双向整帧几何覆盖 **97.13%/82.35%**。首个普通续接 180→181 同点 **0.284 mm P95**、覆盖 **98.05%/99.48%**；181→182、182→183、183→184 同点仍 **0.518/0.392/0.761 mm**，不能宣称后段位姿都可靠。局部评估初版将双向覆盖的变换用反，保留原文件，仅引用修正了方向并重算的 `local-witness-direction-checked.json`（SHA256 `83bc9c4a948d810a33ad808ac9ff7f54ba86a7c9fbf97e2fe410aab525b52954`）。
- **新的断点。** 返窗从 **0/8** 到 **2/8**（232、233），234–235 仍为 `LargeJump`（末次对应数 3336/3389），236–239 为 `RelocFailed`。完整原定窗尚未确认，`verify_frozen_windows.py` 明确跳过精验，没有打开预封存的整窗奇帧。生成目录 `prototype/261013-view-revisit/one-shot-180/`：`input-seal.json`、`report.json`、`p1-audit.json` SHA256 分别为 `16e4feb2aafea4991eccf337e17500b29824da2d2181415c14d0015fd35b14bd`、`c362b163d4ce7c9527e7581e621fd62d96024d49f6707f4653f86a6ac97bf43b`、`e1037e4b9c713ed6dc11a6b03bb2f8dbefd1f90cf4ccbac7dda3a5705ceba196`。
- **返窗首拒取证预登记。** 固定偶源 **230、232、234、236、238**，只测 **230↔232、232↔234、234↔236、236↔238、232↔236**。前一对是已有两次提交的同侧近邻，最后一对用于检验跨 234 的独立短链闭合；不读 233、235、237、239。先从恒等初值用纯 XYZ 支持平面分别正反拟合并封存，再用原像素纹理三维刚体作独立同点核对；报告原整帧覆盖和六方向，不拿旧回放 RT 给拟合初值。若返窗偶源之间有充分支持，只能说明局部几何是否可测，不能把未提交帧或独立变换当作原生子图，也不增加另一个手动绑定初值。

- **偶帧首拒实测。** `return_even.py fit/score` 各复跑两次均退出 0、分别逐字节一致。232↔234 的两份支持平面解与 32 个独立纹理刚体点相差 **0.024–0.025 mm P95**，六方向、正反循环 **0.165° / 0.030 mm**；但固定 0.45 mm 整帧体素、0.50 mm 半径的四向覆盖只有 **71.96%–74.47%**，低于原 75%。未验证下一帧 233→234 的实际支持，不能由两帧跳步断言 234 对普通跟踪不可恢复。234↔236 正反差 **18.679° / 4.878 mm**，232→234→236 与独立直达差 **6.828 mm P95**（反向 **4.216 mm**）。已提交的 230→232 相对位姿与 44 个独立纹理对应的刚体相差 **1.321 mm P95**（原纹理单对拟合 **0.160 mm**）；独立平面本身也与纹理差 **0.660–0.682 mm**。因此第 232 帧有官方读回，但还不能将它当作可靠的局部锚。236 起的 legacy ReLOC 日志仍为 `mapMesh` 不支持 packed 布局。偶帧拟合/见证 SHA256 分别为 `6a4929ee141593e9befc534b621a7774e1eafc403cea964e69b97aeb49834769`、`b1698387d590da7901ba165bfeb33665c3805a66bdf0c06600f59e10744e55c5`。未读任何预封存奇帧，原先窗口和负例保持。
- **P2 决定。** 无源法向的首断点有可复核的局部续接，但第二次失跟和返窗内已提交位姿偏差仍存在，原 **80–87 ↔ 232–239** 整窗没有原生验边结果。下一步优先用已提交的 80–87 历史窗逐个对 232/234/236/238 的当前 XYZ 做只读候选比较，与原连续跟踪和预封存纹理初值分别对照；先确认候选是否能在相似异牙、无回环控制下给出可区分的同牙支持，再考虑用当前帧和随后真实观测测恢复。拒绝把后来的 236 用作早一帧的先验，不再逐源追加初值。保留奇帧、原门槛、真实提交和离开条件；几何独立留出及运行时回环证据缺失，无可入图因子，不进入 P3。端到端预算待证。当前 Release `TrackingV3ContractTest.exe --group graph-optimization` 退出 0；产品源码、默认配置和 DSSI 未改。

## 2026-11-25 · RTLC/P2：261013 历史子图的因果候选与独立检查

- **预登记。** 同一 80–239 无源法向序列，固定查询 **232、234、236、238** 和标注历史 **80–87**。用实际提交的 80–175、180–211 按原连续八帧组参加检索；选窗条件仍是与查询窗间隔 (>16) 个源 ID。每组只用前三个拟合偶源作召回和精化，最后一个拟合偶源作只评分的历史观测（正窗为 **86**）。保留原两端八个奇帧。相似异牙与无回环用原 1535 **552/554/556** 及 260901 **72/74/76/78** 和原历史窗，沿用同样的前组筛选及末偶帧留出。
- **方法与退出条件。** 复用冻结的局部距离描述、粗排、前四不同历史窗和点到点精化；另用支持充分的单个历史目标平面做固定的点到面精化。候选排名不读纹理、历史世界 RT、末偶帧或之后的源。每个候选锁定后才把固定变换用原历史提交 RT 转到留出的相机，报告两向整帧覆盖、残差及方向；比较原生已有相对位姿和封存 84↔236 纹理初值，后者仅作对照。用固定独立观测核对同牙以及两类负例，不据单帧排序或匹配率发因子；只有独立支持且能区分对照才考虑下一项只读原生接续。不得用奇帧或后到帧给当前先验；不改变前端阈值、整窗分母或产品行为。

- **召回实测。** 对照两个现存 `history-fit-r{1,2}.json` 和 `history-donor-r{1,2}.json`：各组逐字节全等，SHA256 分别为 `4ca19093e300c627eda83d4ef8b49f9e1a0b24cf0d75fbba2ac7fae4b14e3a19`、`f61aaa1a2950616dca81ca5c738aae406dc53981bfe00b9afc6b3e8adb0083c4`，拟合副本和评分脚本与报告哈希一致。最初两份 `history-score` 输出为空，保留原文件；成功版只修正 NumPy 布尔值写入 JSON 并允许绑定原拟合脚本哈希，未重排或重拟。拟合每个窗只读前三偶帧，末偶帧仅评分；候选和对照的收据均为偶源，未打开整窗奇帧。
- **正例与对照。** 236 把预封存 80–87 排第 1；用 80 生成候选后，到未拟合的 86 按原提交 RT 评分，点到点双向覆盖 **92.03%/90.88%**，点到面 **87.15%/83.73%**，两者双向六方向。236 未原生提交；走原 80→84 提交位姿后，两个候选对独立原图的 43 个同点分别差 **0.678、1.352 mm P95**。232、234 的第一名分别是 96–103 和 88–95，部分末偶帧几何通过但不是预封存 80–87；这些邻窗未标注身份，不计真边或错牙；238 没有候选过检查。232 已有原生读回，到原 86 的覆盖只有 **12.01%/10.65%**。相似异牙 **0/20**、无回环 **0/26** 固定候选/精化组合通过此次末偶帧检查，较弱方向最大 **64.11% / 50.67%**，不替代原生整窗负例。
- **236 分歧归因预登记。** 固定两个 236→80 已封存候选，不换排序、窗口、标定或精验门槛。只从实际早窗提交的 **80、82、84** 的正深度 XYZ，按两组不共像素的固定采样、正反两个拟合方向，从恒等分别定 80↔84 直达与经 82 的局部桥；拟合不读取纹理、236、86 或原世界 RT。先封存这些桥，后用同侧双向原图三维对应与全帧几何复核局部桥，再固定它们评原 236 候选在 84 的同点差异。对照原 80→84 读回，全报支撑、方向及位移，不能靠挑一条桥宣称准确；只用于区分历史局部位姿与跨段拟合误差。保留 86 原评分、原整窗奇帧、正负例和同次连续账本，不因此写回位姿或进入 P3。
- **历史位姿分歧实测。** `python -B <261013-view-revisit>/history_bridge.py fit {1,2}`、`score {1,2}` 均退出 0，分组报告逐字节一致，SHA256 `bc807683549cb88d62206291a482e653b7985a4c17cee5d0987fdf5461677077` / `64b4924e559700300cae269a4ec899fbce6095a2614e066764b3713272838ae7`。12 组单侧拟合六方向齐全，对方像素折覆盖最低 **83.06%**；直达 80↔84 对 114 个局部纹理同点的差 **0.167–0.174 mm P95**，经 82 的单步 82↔84 差 **0.370–0.382 mm**，不能将每条局部步都视为同精度。八条固定转换与 80→84 原读回在全点上差 **0.789–0.816 mm P95**。对 84↔236 原纹理 43 个同点的位移差，固定点到点候选由 **0.678** 降到 **0.306–0.321 mm P95**（直接对应残差 **0.336–0.346 mm**）；点到面由 **1.352** 降到 **0.457–0.484 mm P95**。同一扫描的历史局部姿态解释了部分偏差，点到面仍有未解释误差，不换成更有利的 86 或补录 236 实际读回。
- **236 原生只读预登记。** 现有 `--recovery-probe` 不和初值覆盖并用。沿原无额外初值 80–239 连续清单、同 Release 和病例标定，关闭臂须精确复现 **99/160**；用该轨迹实际提交的 80/序号 1 拟合、86/序号 7 只评分、178/序号 99 为最后提交。已封存秩 1 点到点结果只给 `80From236` 初值，由原生 ICP 重新测量，使用 **86 原读回**和原固定验边门槛；不向探针传离线局部桥。仅 236 原生测量通过才由它给实际下一源 237 初值并作独立确认，不让 237 反向改动 236 或重新排候选。普通回放输出、前后账本和投影计数必须不变；禁用隔离写入，保留原整窗奇帧用于正式独立几何评估。探针即使通过也只是两帧诊断，不算原生提交、整窗验边、时序放行或因子。
- **邻窗身份复核预登记。** 并行查固定排名第 1 的 **232→98（评分相机 102）** 与 **234→92（评分相机 94）**。只读这些偶源与预登记身份锚 84 的原图与对应 XYZ；直核候选与原图三维同点，比对经 84 的独立对应链，窗口和每条候选不重拟。若直接支持不足、跨相机链不一致或空间分布弱，仍保持身份待证；若同牙局部位姿与候选一致，只记作下一轮恢复优先级证据。原 80–87/232–239、完整奇帧留出、门槛和所有对照不变。
- **邻窗实测。** `python -B <261013-view-revisit>/history_neighbor.py {1,2}` 均退出 0，报告逐字节一致（SHA256 `1275fa504ad375b51d1d7c3e1231ae1a45d13df0a756ccbcf002ba3a76702eb6`）。232 到 98/102 分别有 **47/33** 个有空间分布的原图三维内点，两视图链同点差 **0.055 mm P95**；80–87 的 84 与 232 的共同点较窄，不扩大正窗。180 单次初值臂的 232→98 原生读回差 **5.715 mm P95**。已封存的点到点提案虽过 102 末偶帧覆盖，对两个独立纹理测量仍差 **1.116/1.102 mm P95**（后者用局部光学 98→102）；目标点到面较接近 **0.350/0.357 mm**。234→92/94 的跨段纹理支持仅 **9/7** 个同点，经 92 到 84 的独立链差 **0.546 mm P95**；即使该窗部分几何通过，身份和定位仍待证，不能用它填入原窗。
- **原生精配精度核对。** 对 236 原生探针输出的所有有效 ICP 位姿保留原列和选择结果；用相同的原序号 80 坐标反解并经原 80→84 与八条已封存历史局部路径各评分一次。同一原图 43 对同点既不决定原生精配也不选解。不开 237 原文件做额外拟合，即使 237 确认可见仍单独记录其留出与普通输入；原轨迹和可入图状态不变。
- **原生探针实测。** `python -B <261013-view-revisit>/native_236.py` 的关闭和探针臂均退出 0，匹配全部 **160** 个原 `0.exr` 的文件哈希。关闭报告逐字节复现原报告，两臂除 `recoveryProbe` 外完全一致：**99/160** 实际原生提交，非起扫读回 **98**，返窗 **0/8**，输入和留存源法向均 **0**，CUDA 位置积分 **99**。候选和确认前后的正式账本、参考点图、TSDF、发布计数均一致。236 原生点到点 **15** 次迭代、**3,419** 对、残差 **0.167 mm**；用原 86 留出得到 **92.32%/90.96%** 覆盖、双向六方向，两个普通连续校验仍拒绝。用该实测结果初始化的 237 通过相邻短步校验，但同一独立留出双向覆盖 **72.62%/59.08%**、匹配 P95 **0.461/0.466 mm**，原门槛拒绝，状态 `confirmation_rejected`，无源位姿提升或隔离写入。`history-native-236/pair-audit.json` SHA256 `813bd94e2cf6db34db3603cbc95decf2bc2e765e78cd1a8ce9d5ace9527a7645`；探针报告 SHA256 `1ae91e38a3b4a21f5bf77f5ff593b44c5aee311e52b6a760e5b911d53aac59de`。
- **冻结见证与阶段决定。** `native_236_witness.py {1,2}` 均退出 0、逐字节相同（SHA256 `299d95951de8a1dc791a9a1ac9704ff06f2f63e193809b1e560104d5362f5945`）。236 原生候选在八条已封存局部路径下与 43 个纹理同点的位移差 **0.245–0.256 mm P95**，用实际历史 80→84 读回则为 **0.744 mm**。`TrackingV3ContractTest.exe --group graph-optimization` 退出 0；未改产品代码、默认选项或宿主。保留 237 的实际拒绝，不更换确认帧、历史留出或门槛来获得通过。下一步用不共点的同段偶帧核对短子图内部位姿与视角覆盖，再用未参与选择的整窗几何复核。原窗 **80–87 ↔ 232–239** 仍缺同次可信完整返窗、运行时独立验边及证据闭合，保留 1535 相似异牙、260901 无回环和持续可见对照。无可入图因子；P2 未放行，不进入 P3。端到端预算仍待证。

## 2026-11-25 · RTLC/P2：261013 确认帧的固定视角核对

- **预登记。** 先按实际 `0.45 mm` 体素和 `0.50 mm` 匹配距离，逐方向复现探针 236/237 对 86 的原分母、命中和 P95。237 已用于上一轮固定确认，本次允许打开它的 `0.exr` 只做失败归因，不估任何新位姿、不用其结果选择候选或调门槛；其他读取限 80、84、86、236 已用偶源。固定 237 的原始初值及被拒的原生候选，作为对比，再用此前封存的 80→84 八条局部路径逐一变换同一候选，保留 86 仍是正式留出。各方向仍用原整帧分母，另查全部原始目标点的乐观近点覆盖、同病例名义左右孔径、视内 2 px 局部深度是否缺测及前后顺序；只报条件距离，不把它当作物理遮挡或实际离开证据。按相同 86 体素计数 236 对 237 漏配的补充，标明双帧并集不替代下一帧独立确认。保留原正负例、原窗和账本，无因子。
- **固定视角实测。** `python -B <261013-view-revisit>/confirmation_covisibility.py {1,2}` 均退出 0，两份报告逐字节一致（SHA256 `89ed1a114ea3ae7e106b06e6ed456bb43f46b2eb551c1678a97bb542556207cf`）。原生两对各向样本、命中精确复现，匹配 P95 差小于 `1e-5 mm`。237 有 **47,754** 个有限正深度点，236 有 **122,260**；病例左自投影 P95 **0.160–0.254 px**，物理标定仍 `not_evaluated`。在固定 237 原生候选下，用全部对方原始点只得到 **77.04%/63.82%**。反向 **496** 个原始漏配里，**385** 个投到双目名义孔径内且左栅格 2 像素无深度，**15** 个仅 1–2 个深度，名义出界 **33** 个；其余 **63** 个附近深度在投影深度的同一侧，相差大于 0.50 mm。236 对 237 原漏配在同一 86 分母上可补 **441** 个体素，但 236 是首测量，不能给 237 代评分。237 从初值到原生精配已移动 **0.538 mm P95**，两向覆盖确实提高，故不能仅凭固定姿势把所有缺口归因于传感器。改用已封存局部路径下的 84 作描述性对照，反向体素仍仅 **70.90%–71.03%**；84 不代 86。没有物理误差界，不推断精确遮挡或离开。
- **86 历史位姿对照预登记。** 为区分历史局部位姿偏差与 237 视内深度缺口，复用既有两折 80↔84 封存变换；从恒等以同样的两组不共像素采样，正反各测 **80↔86** 与 **84↔86**。目标平面仍只由单帧 XYZ 的充足邻域支撑。历史定位的拟合阶段只读 **80、84、86** 的 `0.exr`，不读 236/237、纹理或世界 RT。先封存全部直达和经 84 的变换，后用另一像素折及历史原图三维对应验证，再用同一原生 236/237 候选及 **86 原整帧分母** 报各条路，不选最优。从未用 86 给返回候选拟合；这里用 86 的像素建立历史局部位姿，仅解释原生失败，不把重新定位后读过的 86/237 计为新盲验或真边。保留所有原判。
- **86 位姿对照实测。** `holdout86_gauge.py fit/score {1,2}` 均退出 0，各组逐字节一致（SHA256 `4c782888aabcc239627fceb947a936ecf41cc187a540e2bb84dee70328715df9` / `ffb83eab3d670ce763e1814ccd3206f0d92976ec14f71b39dba77f58e748831e`）。八份历史测量均六方向；不共像素折的整帧最低覆盖 **76.57%**、最大匹配 P95 **0.370 mm**。对历史 80↔86 的 **69** 个原图三维同点，原读回位移差 **1.659 mm P95**，所有局部路径差 **0.125–0.155 mm**。原 236 候选在重测后的 86 坐标下，两向最低覆盖仍在 **85.92%** 以上；原 237 候选提高到 **75.02%–75.41% / 65.72%–65.94%**，反向全部原始点最高也仅 **70.31%**，仍有 **301–307** 个体素落在视内无邻近深度。历史局部偏差能解释一部分损失，剩余深度支持不足；不能据此断言精确物理遮挡，也不能用 236 的几何补过 237。停止重跑 237 的初值或确认探针，原拒绝保持。
- **返窗偶帧视角预登记。** 下一项只对同一 261013 原返窗的 **232↔234、234↔236、236↔238** 复核原先已冻结正、反两个纯 XYZ 局部变换，另列已冻结原图三维解作对比。保留原体素分母和两向阈值，查是否有任何固定变换即使用全部原始对方点也无法支撑后半返窗；报告名义孔径与深度缺口，不按分数重拟或挑变换。新增读取仅原四个偶帧，不再读 237 或其他奇帧。本检查不提供返回位姿给原生，不把纹理初值或跨帧并集作为放行证据。
- **偶帧实测与决定。** `return_even_covisibility.py {1,2}` 均退出 0、输出逐字节一致（SHA256 `ee6f0589595caadf5d0be6de97239b2c0521125c0eb6a06365dace2bebc884df`）。两份原 XYZ 位姿的体素计数和先前逐项相同。232↔234 的原体素较弱方向 **71.96%–72.24%**，放入全部目标点作对照可达 **75.23%–75.50%**；234↔236 与 236↔238 连同原纹理对照，即使对方提供全部 XYZ，较弱方向最高也只有 **69.94% / 61.95%**。这些是所有预封存解的结果，并非对未知最优位姿或物理视场的上界。未打开新奇帧，未重跑或改动正式回放，未改算法和默认行为。下一次不再逐帧换初值；只有未参加原拟合的同段观测能独立连接后半返窗，才继续用原完整窗口做跨窗验边。否则保留 261013 为同牙候选与恢复难例，优先利用 1535 已通过整窗几何的原生同窗补独立离开后返回证据，或查已有病例中预先有明确时序和共同视野的序列。原门槛、同次接受序列、相似异牙、无回环及持续可见对照不动。无可入图因子，P2 继续，P3 与端到端预算仍待证。

## 2026-11-25 · RTLC/P2 260715 原图时序与原生整窗复核

- **先看原图再封存。** `D:/Data/output260715_sharp_mach6_01/Upper` 是实拍牙模。固定 **648–655 ↔ 776–783**，中段原图 **688、692、696、700、704、708** 见牙模底座和垫面、无可辨目标冠缘，随后重新见到同一局部冠缘；早于 **718–720** 的失跟。保留 [原图](../../dist/rtlc-p2/prototype/archive-chronology-first/260715-direct-witness.png) 和 [选窗清单](../../dist/rtlc-p2/prototype/archive-chronology-first/candidate-labels.json)。人工时序见证不进入算法。并行筛查的 1535 **2240–2247 ↔ 2560–2567**，两端偶帧跨窗纹理/XYZ 核对 **0/16** 达到身份支持，未读奇帧。[偶帧报告](../../dist/rtlc-p2/prototype/archive-chronology-first/even-screen-r1.json)
- **冻结原生输入。** Sample 以既有离线 4096 配置 `--sparse-replay` 连续送源 **648–783**，退出 0；136 帧读入、**133** 帧实际提交，132 个非起扫世界位姿按源 ID 读回，两端各 **8/8**。源 718–720 读入未提交；入口与留存均无源法向。报告 SHA256 `40af47739ffc8634e783ced8a7a43e04380c4c0aacb4e05a8bf05ca1fcadc50f`，命令、配置/标定与 EXE/DLL 哈希见 [运行回执](../../dist/rtlc-p2/prototype/archive-chronology-first/native-260715/run-receipt.json) 与 [源 ID 审计](../../dist/rtlc-p2/prototype/archive-chronology-first/native-260715/p1-audit.json)。17 个短窗保留原提交；前后窗各 4 个原奇帧作完整留出。
- **召回和验边分开计。** 原位姿检索中正确原窗排 **6**，超出验边 top-K；纯 XYZ 局部距离提案精化后按历史窗去重，**776/778/780/782** 四个偶查询的正确历史窗均第 **1**。固定纹理初值臂整窗双向覆盖 **1,628/2,582（63.05%） / 1,550/1,953（79.37%）**；前三个纯 XYZ 提案 **1,628/2,582（63.05%） / 1,552/1,953（79.47%）**，782 方向退化。整窗 75% 门槛与其他规则不动。能导出诊断位姿的候选时序仍为 `departure_unproven`，没有可入图因子。对应两次报告字节一致；[验边汇总](../../dist/rtlc-p2/prototype/archive-chronology-first/native-260715/frozen-revisit/verification.json) SHA256 `13c6df6119c71bd67564e3671baea293255cbe889256a2371acd3e48bbbc6937`；[XYZ 逐候选](../../dist/rtlc-p2/prototype/archive-chronology-first/native-260715/frozen-revisit/local-xyz-native-r1.json) **0/14**。
- **固定位姿归因与决定。** 以全部对侧原始 XYZ 替换目标体素中心，保留原分母，弱向仅 **1,658/2,582（64.21%）**。用同侧偶帧纹理三维对应复核原生相对位姿，后窗同点差 **0.389–0.863 mm P95**，早窗 **0.105–0.226 mm**；不能单归因于共视或定姿。两份 [固定报告](../../dist/rtlc-p2/prototype/archive-chronology-first/native-260715/frozen-revisit/fixed-full-raw-r1.json) 字节一致，SHA256 `baaa0cbfe730f606dd5c193a425ff2622efe0410cb6f348ceaf29a2dbfa25f93`。前轮 `TrackingV3ContractTest --group graph-optimization` 退出 0；本次交接只核对与补录现有结果，未重跑或改产品。保留相似异牙和 260901 无回环各 **0/10**、614↔658 持续可见对照。
- **下一阶段条件。** 优先补 1535 **462–469 ↔ 504–511** 几何通过窗的独立时序，须绑定原病例与原源 ID。260715 只有有了新的同侧独立观测，才能在原留出、原分母上复核局部位姿误差与共视；不换初值或放宽门槛。P2 未放行，不进入 P3。[接手文档](2026-11-25-tracking-v3-p2-handoff.md)
- 2026-12-06：核对 db2bafa、工作区和 Release 路径；保留历史未提交改动。CodeGraph 未覆盖当前回环/Viewer 工作树，以实际文件确认触发及索引路径。
- 2026-12-06 续测：根据积压日志，后台验边启动前追近原始帧尾，常规窗口积压两个即保留最新；待验恢复窗按序保留。封存改为先按哈希累计体素，再按原词典序取质心，维持原取样及累加顺序。补两窗积压、两个恢复窗不互相丢弃的合约。
- 2026-12-06 加速版：在线双向拟合并行、短路无效诊断，Release 三项合约成功。压力第三轮和模拟实时首次分别 0.637 / 0.640 s；模拟实时 549 帧、59.98 FPS。折返 T3 三次、双停顿 T4 两次；SDK 批末重融 168/168 帧。保留未到闭合区的轮次及 T2 无正例的状态。
- 2026-12-06 末组补测：核对加速版五项二进制/配置 SHA256，四轮压力中两轮首次在线发布 0.637 / 0.624 s；第四轮 525/666 提交、跳过 5 窗、复核 39 条边。第二轮模拟实时送完 666 帧，仅接收 109 帧，未到闭合区。补录全部结果及放行条件，见 [Phase 3 报告](2026-12-06-online-loop-phase3/report.md)。
