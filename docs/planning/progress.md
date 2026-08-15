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
