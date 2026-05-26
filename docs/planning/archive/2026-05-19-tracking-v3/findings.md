# B 层内部一致性验证发现

## 已知背景

- DirectImpl `angleDiffThr` 透传此前已验证生效。
- 已有 pair 诊断字段：`diagGroup1`、`diagGroup2`、`diagRankInGroupPair`、`diagSelectedInGroupPair`、`diagDistance`。
- 已有实验策略：`no-cap`、`cap80`、`bandTopK-d70`。

## 待确认

- 新增 C++ 诊断是否在当前 Release `SlamSample.exe` 中稳定出现。
- 多轮统计是否能输出 `finalError`、`ICP successRate`、`relocFailure` 方差/标准差。

## 2026-04-29 工具检查

- `tools/summarize_slam_logs.ps1` 已补齐按策略聚合的 sample stddev / variance：`FinalError`、`IcpSuccessRate`、`RelocFailure`。
- 汇总脚本已展示 `PairErrPerWeight`、`ValidGroupPairs`、long-range bucket、over80 bucket、graph degree 字段。
- 修复 PowerShell 零值过滤问题：`0 -ne ''` 会把 0 当成空字符串过滤，导致 `DroppedSelected=0` 聚合为空。
- `tools/generate_experiment_report.ps1` 已增加 `All Samples By Config`，用于展示 valid / borderline / invalid 分布和稳定性统计。

## 2026-04-29 Smoke 验证

- `cmake --build dist/build/x64 --config Release --target SlamSample` 成功，`SlamSample.exe` 时间戳更新到 2026-04-29 17:18:45。
- no-cap smoke 生成 `log_2026-04-29_17-19-02.log`，包含 quality bucket、group-pair coverage、constraint graph、constraint graph degree、PoseDeltaDiagnostics、ICP_SUMMARY。
- smoke 汇总显示有效约束图连通：`GraphComponents=1`，`GraphLargestPct=100`，`ValidGroupCoverage=100`。
- smoke 的 long-range 指标可被脚本解析：`LongRangeValid=144`，`LongRangeValidWeight=34192`，`LongRangeValidGroupPairs=86`。

## 2026-04-29 B 层 3x3 实验

- 实验目录：`D:\code\slam-group\dist\experiments\20260429_172418`。
- 9 次运行均 `exit=0`。
- 三种策略均保持有效约束图连通：`validGroupCoverage=100%`、`components=1`、`largestComponentPct=100%`。
- 全样本 pair 质量：`cap80` 的 `AvgValidPairs=1531`、`AvgValidWeight=1028670.67`、`AvgLongRangeValidWeight=54789.33` 高于 `no-cap`，但 `AvgPairErrPerWeight=0.0009310` 略高于 `no-cap=0.0008817`。
- `bandTopK=d70_all_d80_k5` 删除 pair 更多，但第 3 轮 `finalError=0.0017528914`、`errPerWeight=0.0017653429` 明显偏高，当前不能作为更稳策略。
- 稳定性：三种策略 valid 样本都只有 1 个；`no-cap` 和 `cap80` 各有 1 次 invalid，主要由 `ICP successRate < 85%` 触发；`bandTopK` 无 invalid 但 finalError 方差更大。
- B 层当前结论：`cap80` 可继续进入 A 层 reference PLY 验证；`bandTopK-d70` 暂不应推进为默认策略。

## 遇到的错误

| 错误 | 尝试次数 | 解决方案 |
|------|---------:|----------|
| `-Cases no-cap,cap80,bandTopK-d70` 被 `powershell -File` 当成单个字符串 | 1 | runner 已增加逗号字符串拆分；文档推荐命令改为 `-Cases @('no-cap','cap80','bandTopK-d70')` |
| 嵌套 `powershell -File` 传多个 log 路径时，第二个路径误绑定到 `-Format` / `-IncludeClass` | 1 | 将 runner/report 内部调用改成同进程 `& $script -Path $logs` |

## 2026-04-29 内部算法提升 smoke

- 新增 `TeethScanGrouperDiagnostics`，当前 smoke 显示 `GrouperFinalGroups=59~62`，平均组大小约 7-8 帧，分裂几乎全部由 `centerDiff` 触发。
- 这澄清了口径：`components=1` 是约束图连通分量，不是 group 数量；当前真实 group 数约 60。
- `cap80 + graph protect` 已实现。当前 smoke 中 `GraphProtectBeforeComponents=1`、`AfterComponents=1`，所以未触发补边，`GraphProtectRestored=0`。
- `cap80-longrange` 已实现并跑通，smoke 中 `LongRangeReserveRestored=46`。
- `quality-v1` 已实现并跑通，smoke 中 `LongRangeReserveRestored=36`，`DroppedSelected=274`。
- 本轮只是 1 轮 smoke，不作为策略优劣结论；下一步需要多轮稳定性或 reference PLY 验证。

## 2026-04-30 无 reference PLY 内部质量实验

- 实验目录：`D:\code\slam-group\dist\experiments-internal-quality\20260430_111421`。
- 12 次运行均 `exit=0`。
- 所有策略均保持 `ValidGroupCoverage=100%`、`GraphComponents=1`、`GraphLargestPct=100%`。
- `quality-v1`：3/3 valid，`AvgPairErrPerWeight=0.0008544`，`AvgFinalError=0.0008269`，`StdDevFinalError=0.0000126`，是本轮内部误差效率最好的策略。
- `quality-v1` 的代价是约束量下降：`AvgValidWeight=1020963.67`、`AvgValidGroupPairs=436.67`，低于 `no-cap` 和 `cap80`。
- `cap80`：`AvgValidPairs=1627`、`AvgValidWeight=1094560.67`、`AvgValidGroupPairs=478.33`、`AvgICP=91.30`、`AvgRelocFailure=5`，约束量和 tracking 指标较强，但 3 次中有 1 次 borderline。
- `cap80-longrange` 当前不优先推进：long-range reserve 能补回 pair，但没有改善 `errPerWeight / finalError / relocFailure`。
- 下一步建议做 `quality-v2`：保留 `quality-v1` 的低误差优势，同时加 `validWeight / validGroupPairs / low-degree group` 保底。

## 2026-04-30 quality-v2 反证

- 实验目录：`D:\code\slam-group\dist\experiments-quality-v2\20260430_114357`。
- `quality-v2` 设计为 `quality-v1` 的保守增强版：中距离 top8 放宽到 top10，`>80mm` 保留 rank0，启用 long-range reserve。
- 结果不达预期：`quality-v2` 为 0 valid / 2 borderline / 1 invalid。
- `quality-v2` 的 `AvgPairErrPerWeight=0.0011102`、`AvgFinalError=0.0010825`、`AvgRelocFailure=19.00`，均差于 `quality-v1`。
- `quality-v1` 仍是当前最好的内部质量候选：2 valid / 1 borderline / 0 invalid，`AvgPairErrPerWeight=0.0009086`，`AvgFinalError=0.0008817`，`AvgRelocFailure=8.67`。
- 结论：暂停 `quality-v2`，下一步如继续内部优化，应基于 `quality-v1` 做更小心的 `quality-v1-guard`，而不是继续放宽 topK。

## 2026-04-30 quality-v1-guard / bridge

- `quality-v1-guard` 实验目录：`D:\code\slam-group\dist\experiments-quality-guard\20260430_120847`。
- `quality-v1-guard` 3/3 valid，但 `AvgPairErrPerWeight=0.0009616`、`AvgFinalError=0.0009344`，不如同批 `quality-v1`。
- `quality-v1-guard` 的关键反证是 `restoredPairs=0`，且候选 degree 出现 `min=59, avg=59` 这类近似全覆盖结果，说明“候选图低度数”不是当前有效问题。
- `quality-v1-bridge` 实验目录：`D:\code\slam-group\dist\experiments-quality-bridge\20260430_124227`。
- `quality-v1-bridge` 删除全部 `>80mm` pair，日志中 `d80_inf selected=0`，同时 `GraphComponents=1`、`GraphLargestPct=100%`、`ValidGroupCoverage=100%`。
- `quality-v1-bridge` 3/3 valid，`AvgPairErrPerWeight=0.0008780`、`AvgFinalError=0.0008570`、`AvgICP=90.69`，均优于同批 `quality-v1` 的 `0.0009035 / 0.0008810 / 89.97`。
- 当前内部质量候选优先级：`quality-v1-bridge` > `quality-v1` > `quality-v1-guard` / `quality-v2`。
- 该结论仍只代表内部约束质量改善，不能替代 reference PLY 外部精度对比。

## 2026-04-30 quality-v1-bridge 扩展反证

- 实验目录：`D:\code\slam-group\dist\experiments-quality-bridge-extended\20260430_132905`。
- 共运行 `no-cap / cap80 / quality-v1 / quality-v1-bridge` 各 5 轮，20 次均 `exit=0`。
- 扩展验证推翻了 3 轮小样本的乐观排序：`quality-v1-bridge` 为 2 valid / 2 borderline / 1 invalid。
- `quality-v1-bridge` 的 `AvgPairErrPerWeight=0.0011944`、`AvgFinalError=0.0011660`、`StdDevFinalError=0.0002478`，均差于 `quality-v1` 的 `0.0009097 / 0.0008820 / 0.0000899`。
- `quality-v1-bridge` 删除全部 `>80mm` pair 后约束图仍连通，但有效约束量下降：`AvgValidWeight=981768.80`、`AvgValidGroupPairs=427.80`，低于 `quality-v1`。
- 当前修正结论：`quality-v1` 仍是最稳的内部质量候选；`quality-v1-bridge` 暂停默认化，只保留为反证和后续 long-range 选择性保留设计依据。
- 后续重点应从候选图连通转为有效约束图质量：valid degree、low-validWeight group、group-pair errPerWeight、long-range 降权或选择性保留。

## 2026-04-30 有效约束图质量诊断

- 已新增 `PairDiagnostics effective group quality`、`PairDiagnostics effective group-pair quality`、`PairDiagnostics worst group-pairs by errPerWeight`。
- smoke 目录：`D:\code\slam-group\dist\experiments-effective-graph-smoke\20260430_140754`，确认新增日志出现且汇总脚本可解析。
- 新诊断对照目录：`D:\code\slam-group\dist\experiments-effective-graph-quality\20260430_140945`。
- 3x4 对照中所有策略仍保持有效图连通，说明“图是否连通”不足以解释稳定性差异。
- `no-cap` 为 0 valid / 1 borderline / 2 invalid，且 `AvgEffectiveGroupPairErrAvg=0.0021540` 最高，支持“坏 group-pair 内部误差会拖垮稳定性”的判断。
- `quality-v1-bridge` 本轮 3/3 valid，但不覆盖此前 5 轮扩展反证；它只能说明新诊断能解释局部批次差异。
- worst group-pair 日志显示坏约束常见特征是低 valid、低 weight、高 errPerWeight。下一步应做低权重高误差 group-pair 降权/剔除，而不是继续单纯按距离 hard delete。

## 2026-04-30 runtime quality filter 初步验证

- 已实现 `SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_v1`，runner case 为 `quality-v1-runtime-filter`。
- 策略基于 `quality-v1`，首轮学习 lowWeight + highErr group-pair，后续迭代跳过这些 group-pair，并使用 `minGroupDegree=2` 做保护。
- smoke 目录：`D:\code\slam-group\dist\experiments-runtime-filter-smoke\20260430_150617`。
- smoke 中 runtime filter 学到 11 个 blocked group-pair，累计跳过 454 个 pair，从 borderline 改为 valid。
- 3 轮对照目录：`D:\code\slam-group\dist\experiments-runtime-filter-quality\20260430_150958`。
- 3 轮对照中 `quality-v1-runtime-filter` 为 2 valid / 1 borderline / 0 invalid，优于 `quality-v1` 的 1 valid / 2 borderline / 0 invalid。
- `AvgPairErrPerWeight` 从 `0.0012549` 降到 `0.0008710`，`AvgFinalError` 从 `0.0011813` 降到 `0.0008548`，`StdDevFinalError` 从 `0.0002855` 降到 `0.0000466`。
- 风险：当前只有 3 轮，且 `AvgRelocFailure` 没有改善；该策略只能进入扩展验证，不能默认化。

## 2026-04-30 runtime filter 5 轮扩展

- 实验目录：`D:\code\slam-group\dist\experiments-runtime-filter-extended\20260430_152212`。
- 共运行 `quality-v1 / quality-v1-runtime-filter` 各 5 轮，10 次均 `exit=0`。
- `quality-v1-runtime-filter` 从 `quality-v1` 的 2 valid / 2 borderline / 1 invalid 改善到 4 valid / 1 borderline / 0 invalid。
- `AvgFinalError` 从 `0.0010971` 降到 `0.0009475`，`StdDevFinalError` 从 `0.0004575` 降到 `0.0001608`。
- `AvgICP` 从 `87.80` 提升到 `90.26`，`AvgRelocFailure` 从 `12.80` 降到 `4.40`。
- `AvgPairErrPerWeight` 只小幅下降：`0.0011235 -> 0.0010825`，且第 4 轮 runtime filter 的 pair err 明显劣于同轮 baseline。
- 当前判断：`quality-v1-runtime-filter` 是当前最强内部稳定性候选，但不能默认化；下一步应进入 `no-cap / cap80 / quality-v1 / quality-v1-runtime-filter` 的 5 轮大矩阵验证。

## 2026-05-05 runtime filter 大矩阵反证

- 原始矩阵目录：`D:\code\slam-group\dist\experiments-runtime-filter-matrix\20260430_155548`。
- 补跑目录：`D:\code\slam-group\dist\experiments-runtime-filter-matrix-remainder\20260505_163326`。
- 合并汇总目录：`D:\code\slam-group\dist\experiments-runtime-filter-matrix-combined\20260505_163326`。
- 4 策略 5 轮合并后，`quality-v1-runtime-filter` 为 1 valid / 4 borderline / 0 invalid，差于 `quality-v1` 和 `cap80` 的 4 valid / 1 borderline / 0 invalid。
- runtime filter 的 `AvgValidWeight=954371.40`、`AvgValidGroupPairs=394.60`，明显低于 `quality-v1` 的 `1053239.40 / 464.60`。
- runtime filter 虽然 `AvgPairErrPerWeight=0.0009448`、`AvgFinalError=0.0009251` 略低，但 `AvgICP=87.57`、`AvgRelocFailure=13.60` 明显变差。
- 结论修正：lowWeight + highErr 方向有诊断价值，但当前 hard delete 版本过强，不能默认化。
- 下一步应改为 runtime downweight 或更保守 hard delete，例如 `maxBlockedGroupPairs=8/16`、`minGroupDegree=4`。

## 2026-05-05 runtime downweight 验证

- 已实现 runtime downweight：lowWeight + highErr group-pair 后续迭代降权，不再整组跳过。
- smoke 目录：`D:\code\slam-group\dist\experiments-runtime-downweight-smoke\20260505_164437`，确认 `learned / active / applied` 日志出现。
- downweight32 3 轮目录：`D:\code\slam-group\dist\experiments-runtime-downweight-quality\20260505_164804`。
- downweight32 降低 `AvgPairErrPerWeight` 和 `AvgFinalError`，但出现 1 次 invalid，`AvgRelocFailure` 高于 `quality-v1`，不能默认化。
- downweight8 3 轮目录：`D:\code\slam-group\dist\experiments-runtime-downweight8-quality\20260505_165831`。
- downweight8 3 轮没有 invalid，`AvgICP` 与 `AvgRelocFailure` 优于同批 `quality-v1`，但 `AvgPairErrPerWeight` 与 `AvgFinalError` 变差，因此需要矩阵验证。
- downweight8 4 策略 5 轮矩阵目录：`D:\code\slam-group\dist\experiments-runtime-downweight8-matrix\20260505_170741`。
- 矩阵中 `quality-v1-runtime-downweight8` 与 `quality-v1` 同为 3 valid / 1 borderline / 1 invalid。
- downweight8 相比 `quality-v1` 降低 `AvgPairErrPerWeight`：`0.0009752 -> 0.0008610`，降低 `AvgFinalError`：`0.0009518 -> 0.0008361`。
- downweight8 的风险是 `AvgICP=87.96` 低于 `quality-v1=88.53`，`AvgRelocFailure=12.40` 高于 `quality-v1=11.00`。
- 当前结论：runtime downweight 比 hard delete 更合理，但 downweight8 尚未同步改善 tracking 稳定性，不能默认化。
- 后续不应继续简单调常数，应做持续性判定、分级降权、权重恢复机制和 long-range 单独策略。

## 2026-05-05 stable8 与 long-range aware 反证

- 已关闭 `SlamSample` 默认 VTK 显示、参数打印和 PLY 输出；runner 默认设置 `SLAM_SAMPLE_ENABLE_VTK=0`、`SLAM_SAMPLE_PRINT_PARAMS=0`、`SLAM_SAMPLE_EXPORT_MESH=0`，单次实验约 `68~71s`。
- `stable8` 持续性证据机制已生效：首轮先等待证据，后续才对最多 8 个 group-pair 降权。
- `stable8` 5 轮矩阵目录：`D:\code\slam-group\dist\experiments-runtime-downweight-stable8-matrix\20260505_175741`。
- `stable8` 相比 `quality-v1` 降低 `AvgPairErrPerWeight`：`0.0011391 -> 0.0010684`，降低 `AvgFinalError`：`0.0011075 -> 0.0010446`。
- 但 `stable8` 为 `2 valid / 2 borderline / 1 invalid`，`AvgICP=87.264`、`AvgRelocFailure=14.2`，不如 `cap80`，不能默认化。
- 已实现 `low_weight_high_err_downweight_longrange_aware_v1`，对平均距离 `>80mm` 的 group-pair 做降权保护。
- `stable8LR` 3 轮目录：`D:\code\slam-group\dist\experiments-runtime-downweight-lrprotect-quality\20260505_182806`。
- `stable8LR` 降低内部误差：`AvgPairErrPerWeight=0.0009536`、`AvgFinalError=0.0009238`，优于同批 `quality-v1`。
- 但 `stable8LR` 出现 `1 invalid`，`AvgICP=86.84`、`AvgRelocFailure=14.00`，且 `AvgValidWeight / AvgValidGroupPairs / AvgLongRangeValidWeight` 偏低。
- 当前结论：long-range aware 有诊断价值，但当前实现仍不能证明内部稳定性提升；下一步应做角色感知策略，而不是继续简单调降权数量或阈值。

## 2026-05-06 role-aware downweight 验证

- 已实现 role-aware 诊断：按 `local_support <=60mm`、`mid_range 60~80mm`、`long_range >80mm` 汇总有效权重、误差和 bridge group-pair。
- 已实现 `low_weight_high_err_downweight_role_aware_v1`，只允许 local support group-pair 进入持续性降权候选，保护 mid/long 和 graph bridge。
- smoke 目录：`D:\code\slam-group\dist\experiments-runtime-downweight-roleaware-smoke\20260506_112730`。
- smoke 中 `protectedByRole=37`，`protectedByBridge=0`，说明角色保护触发，但当前有效约束图没有真正 bridge edge。
- smoke 单次内部误差很低：`FinalError=0.0008011`、`PairErrPerWeight=0.0008257`，但 `ICP=86.75%`、`RelocFailure=18`，分类为 borderline。
- 3 轮对照目录：`D:\code\slam-group\dist\experiments-runtime-downweight-roleaware-quality\20260506_112936`。
- `role-aware8` 相比 `quality-v1` 降低 `AvgPairErrPerWeight`：`0.0010847 -> 0.0008661`，降低 `AvgFinalError`：`0.0010346 -> 0.0008335`。
- 但 `role-aware8` 分类仍为 `1 valid / 2 borderline / 0 invalid`，`AvgICP=87.69`、`AvgRelocFailure=12.00`，不如 `cap80` 和本批 `stable8LR`。
- role 统计显示 local support 占绝大多数有效权重，mid/long 权重很小；因此“保护 long-range/bridge”不是当前稳定性主矛盾。
- 当前结论：role-aware 诊断保留，role-aware8 策略不能默认化；继续做 downweight 变体的收益有限，下一步应考虑恢复机制或把质量门槛前移到 pair 生成阶段。

## 2026-05-06 recovery downweight 反证

- 已实现 `low_weight_high_err_downweight_recovery_v1`，目标是让已降权 group-pair 在后续证据消失时恢复。
- 第一版 smoke 目录：`D:\code\slam-group\dist\experiments-runtime-downweight-recovery-smoke\20260506_114806`。
- 第一版问题：`recoveredGroupPairs=0`，因为质量学习只在早期诊断轮运行，后续没有继续更新证据。
- 修正后让 recovery 策略每轮重新计算质量证据，并修正总降权集合上限，避免 `downweightedGroupPairs` 超过 8。
- 修正后 smoke 目录：`D:\code\slam-group\dist\experiments-runtime-downweight-recovery-smoke3\20260506_115246`。
- 修正后 `recoveredGroupPairs=1` 多次出现，恢复机制真实生效，`downweightedGroupPairs` 保持在 3~4。
- 但该 run 直接 invalid：`ICP=42.21%`、`RelocFailure=182`，虽然 `FinalError=0.0008229` 仍低。
- 当前结论：每轮动态改变降权集合会显著破坏 tracking 稳定性；recovery 版本暂停，不进入矩阵验证。
- 后续应把质量策略前移到 pair 生成阶段，而不是继续在 solver 迭代过程中动态调权。

## 2026-05-06 weight-floor-v1 静态前移反证

- 已实现 `SLAM_PAIR_QUALITY_POLICY=distance_weight_floor_v1`，保留 `<=80mm` 的 local/mid 主约束，对 `>80mm` 仅用 long-range reserve 做保底。
- smoke 目录：`D:\code\slam-group\dist\experiments-weight-floor-smoke\20260506_115836`，单次结果 invalid：`ICP=84.23%`、`RelocFailure=25`。
- 3 轮对照目录：`D:\code\slam-group\dist\experiments-weight-floor-quality\20260506_120041`。
- 对照结果：`cap80` 为 `0 valid / 3 borderline / 0 invalid`，`weight-floor-v1` 为 `1 valid / 1 borderline / 1 invalid`。
- `weight-floor-v1` 的 `AvgValidWeight=1010258.33` 略高于 `cap80=1001824.00`，但 `AvgPairErrPerWeight=0.0010394`、`AvgFinalError=0.0009562` 均差于 `cap80`。
- 当前结论：静态 pair 生成前移策略没有给出稳定收益，不能默认化。
- 已扩展 `tools/summarize_slam_logs.ps1`，解析逐帧 `ICP_METRIC`，新增失败帧范围、最大连续失败、失败 overlap 等字段，后续应转向 tracking/reloc 失败段诊断。

## 2026-05-06 当前阶段收束

- 当前“无 reference PLY，仅基于内部指标降低优化器误差”的阶段先收束。
- 已验证的 pair/runtime/downweight 变体很多，反复出现同一结论：能降低 `PairErrPerWeight / FinalError` 的策略，不能直接证明最终几何更准，也不能稳定改善 `ICP successRate / relocFailure`。
- `ICP successRate / relocFailure` 是单独的大阶段，后续需要 tracking/reloc 失败段诊断，本对话当前阶段不继续解决它。
- 下一阶段建议进入 reference PLY 外部几何验证。
- 首批候选建议：`cap80`、`quality-v1`、`quality-v1-runtime-downweight8`、`quality-v1-runtime-downweight-stable8-lrprotect`。
- 更保守的首批 smoke：只跑 `cap80` 与 `quality-v1`。
- 只有当某策略在多个高精度 reference PLY 上同时降低 `RMSE / p95 / p99`，且没有明显增加 invalid/borderline 风险，才可以宣称具备几何精度收益。

## 2026-05-06 downweight8 Open3D 复验

- 复验目录：`D:\code\slam-group\dist\experiments-reference-ply-open3d-downweight8-repeat\20260506_191845`。
- 本轮按用户指示收敛为 3 轮：`cap80 / quality-v1-runtime-downweight8` 各 3 次，每次保存 `AftOptFront.ply`，再对 4 个 teeth-only reference 做 Open3D 面片距离。
- 日志稳定性：`cap80=3 valid / 0 borderline / 0 invalid`，`downweight8=2 valid / 1 borderline / 0 invalid`。
- Open3D accepted RMS：`cap80=0.0852`，`downweight8=0.1003`。
- Open3D accepted `(90-10)/2`：`cap80=0.1116`，`downweight8=0.1289`。
- 4 个 reference 的 accepted RMS 均支持 `cap80`。
- 当前修正结论：`downweight8` 在 24.10 中出现过外部精度优势，但本轮没有稳定复现，不能默认化；`cap80` 仍是更稳的工程 baseline，后续若继续研究 downweight8，应先解释其批次波动来源。

## 2026-05-06 pair 策略 JSON 参数化

- 已新增 `realTimeReg.pairStrategy` 配置入口，支持 `cap80 / quality-v1 / downweight8 / stable8LR / custom`。
- `SlamInterface::Init()` 会在初始化 manager 前读取 JSON pair strategy，并展开到当前底层 `SLAM_PAIR_*` 策略开关。
- 如果 JSON 不包含 `pairStrategy`，仍保留旧环境变量 fallback。
- `SlamSample/algPara.json` 当前默认设置为 `preset=cap80`，并通过 CMake post-build 复制到 `dist/bin/Release/algPara.json`。
- `tools/run_slam_experiments.ps1` 已改为每个 case 生成 `algPara.case.json` 并作为配置文件传入 `SlamSample.exe`。
- `cap80` 验收日志：`log_jsonCap80Full_2026-05-06_20-37-43.log`，已看到 JSON preset 应用、`SLAM_PAIR_DISTANCE_CAP=80`、`distance-cap applied: cap=80`、`d80_inf selected=0`。
- `downweight8` 验收目录：`D:\code\slam-group\dist\experiments-json-pair-strategy-smoke\20260506_203914`，已看到 JSON preset 应用、`distance_rank_v1`、`downweightedGroupPairs=8`、`runtime quality downweight applied`。

## 2026-05-07 tracking / ReLOC 失败段诊断

- 已新建阶段文档：`docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md`。
- 本阶段确认不回到 grouping / pair / downweight 阈值微调，继续以 `cap80` 作为工程 baseline。
- 已补齐 frame-level 诊断日志：
  - `ICP_METRIC` 现为每帧全量输出。
  - 新增 `reason / initSource / roughResidual / initToFinalT / initToFinalRDeg / globalStepT / globalStepRDeg / largeJump`。
  - 新增统一 `RELOC_METRIC / RELOC_CANDIDATE`。
- `tools/summarize_slam_logs.ps1` 已兼容新的 `ICP_METRIC` 顺序，并能解析 ICP / ReLOC 失败原因摘要。
- 已完成 500 帧无 Pause 实验：
  - 目录：`D:\code\slam-group\dist\experiments-tracking-reloc-diagnostics\20260507_111610`
  - 日志：`D:\code\slam-group\dist\experiments-tracking-reloc-diagnostics\20260507_111610\01_cap80\log_60000_2026-05-07_11-16-10.log`
  - 说明：由于 `SlamSample` 默认 `step=2`，本轮使用 `StartIdx=0, EndIdx=998` 以保证真实输入 500 帧。
- attempt 级结果（`ICP_SUMMARY`）：
  - `attempted=495`
  - `success=436`
  - `failure=59`
  - `successRate=88.08%`
  - `relocTriggered=11`
  - `relocSuccess=1`
  - `relocFailure=10`
- 按 `frameId` 去重后的最终 frame 级结果：
  - `success=436`
  - `failure=48`
  - `successRate=90.08%`
  - 最长连续失败段：`276-278`
  - 所有失败段最终都恢复。
- frame 级 ICP 失败原因：
  - `ret7_no_correspondence=29 (60.42%)`
  - `ret7_low_overlap=13 (27.08%)`
  - `ret7_other=6 (12.50%)`
- frame 级 ICP 失败辅助特征：
  - `particle` 初值占失败帧 `81.25%`
  - `largeJump=true` 占失败帧 `70.83%`
  - 低 overlap 占失败帧 `87.50%`
  - `corrCount=0` 占失败帧 `60.42%`
- 当前 ICP 主判断：
  - 粒子粗跟踪初值异常是主要根因之一，证据较强。
  - 但问题不应被简化成“只修粒子滤波”，因为失败同时和低 overlap / 无对应点强绑定。
- ReLOC 侧结论：
  - 11 次触发中只有 1 次成功。
  - 10 次失败全部落在 `fine_regist`。
  - 所有 ReLOC 触发都只有 `1` 个候选。
  - 失败样本平均 `selectedDelta=110.08mm`，其中 `8/10 > 40mm`，`6/10 > 100mm`。
- 当前 ReLOC 主判断：
  - 主要问题不是“根本没触发”，也不是“Hough/RANSAC 完全没候选”，而是“只有一个候选，且多数几何上不可信，最终死在 fine ICP”。
- 下一步修复方向应优先围绕：
  - particle 初值质量
  - fine ICP 前的 overlap / jump fail-fast
  - ReLOC 候选合理性与 top-k 候选输出
- 当前不建议回到：
  - pair 数量 / grouping 阈值
  - 新 downweight 变体

## 2026-05-07 TrackInitGuard 修复实验

- 曾实现可选 `SLAM_TRACK_INIT_GUARD=1`，用于在 fine ICP 前做初值 overlap 预检；该实验代码已按反证结果撤销，不进入当前实现。
- `INIT_GUARD` 和由 guard 直接 fail-fast 的路径已移除；不继续围绕 guard 阈值做短期微调。
- `RELOC_CANDIDATE_DETAIL` 保留，用于输出 top-k 候选明细；本轮实际仍为 `candidateCount=1`。
- 实验目录：`D:\code\slam-group\dist\experiments-track-init-guard\20260507_121355`。
- 500 帧无 Pause 实验结果：attempt 级 ICP successRate 从 baseline `88.08%` 变为 `85.16%`，frame 级最终失败为 `50`，没有优于 baseline 的 `48`。
- ReLOC 触发从 `11` 增到 `23`，成功从 `1` 增到 `4`，失败也从 `10` 增到 `19`。
- TrackInitGuard 证明低 overlap / 少对应点可以被 fine ICP 前低成本识别，但直接 fail-fast 会增加 ReLOC 压力，不能默认启用。
- 修正下一步：不保留 TrackInitGuard 代码路径，仅把 overlap / corr 预检思想作为后续 ReLOC 候选评分特征；优先解决 ReLOC 候选数量和候选可信度排序。

## 2026-05-07 tracking ICP / ReLOC 分阶段判断

- 诊断上可以先拆 tracking ICP 和 ReLOC：tracking ICP 优先看 `initSource=particle` 且 `reloc=false` 的普通跟踪路径，ReLOC 作为第二阶段单独看候选质量。
- 当前更适合先关注 tracking ICP，因为 baseline 最终失败 frame 中 `particle` 初值占 `39/48 = 81.25%`，低 overlap 占 `42/48 = 87.50%`，`corrCount=0` 占 `29/48 = 60.42%`，`largeJump=true` 占 `34/48 = 70.83%`。
- 进一步按 tracking-only 口径过滤后，`initSource=particle && reloc=false` 有 `473` 个 frame，其中成功 `434`、失败 `39`；失败原因是 `ret7_no_correspondence:23`、`ret7_low_overlap:11`、`ret7_other:5`。
- 这支持“particle 粗跟踪初值质量是 tracking ICP 首要嫌疑点”，但不能简化为唯一根因；直接失败形态仍然是低重叠 / 无对应点 / 大跳变。
- ReLOC 仍然是第二阶段独立瓶颈：baseline `11` 次触发只成功 `1` 次，且 `candidateCount=1` 是 `11/11`。

## 2026-05-12 激进 tracking 重构可行性评估

### 现状事实

- `docs/plans/2026-04-15-standalone-tracking-refactor-plan.md` 已明确：当前 tracking 核心不应作为长期骨架，首个交付应是 standalone tracking runner 和独立的 `tracking_v3` 模块树。
- `docs/2026-05-06-tracking-overview.md` 已确认现有主链路是 `raycast referFrame -> 粗配准 -> point-to-plane ICP -> ReLOC`，本质是 `map-to-frame tracking`，不是纯 frame-to-frame。
- `docs/2026-05-06-tracking-refactor-thoughts.md` 已明确：LK/KLT 可以作为 motion prior，但不应替代 raycast/map reference，也不应承担 ReLOC/resume。
- `docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md` 已确认：当前更大的问题在 tracking 初值与 ReLOC 候选质量，而不是 grouping/pair 或 downweight 阈值。
- `docs/2026-05-06-history-cache-design.md` 说明历史帧缓存不能简单删掉，否则会把代价转移到 pause/re-fusion；正确方向是把历史帧记录改成单 owner 结构并减少深拷贝压力。
- `src/` 目录已经有清晰的 tracking / ReLOC / worker / registration / data structure 分区，可作为新边界的落点，不必从零建仓库。
- 当前代码中 `FusionAlgoManagerTeeth::HistoricalFrameRecord` 已存在，包含 `RangeImage`、`pointForRefusion`、`finderExtra`；`record_track_result()` 已优先尝试从 `ptrScanData` alias 出 `PointImage`，失败时才 deep copy，说明历史帧缓存重构已部分落地，后续应复核语义并纳入 tracking_v3 边界。

### 核心判断

- 激进重构是可行的，而且从现有文档看，这条路线已经被前序评估主动选择，不是临时幻想。
- 但“激进”应理解为架构替换，而不是把旧系统整体推翻后立即重写全部算法。
- 最稳妥的重构顺序是：先把 tracking 的状态、输入、参考帧、回退、度量拆开，再逐步替换算法实现。
- 旧架构里应保留的是 map reference、ICP 几何精配准、ReLOC 能力、历史帧缓存这类概念；应废弃的是 `TeethSlam` 内部把 orchestration、状态机、回调、缓存、恢复混在一起的巨型主链路。
- 由于当前失败主要在初值与候选质量，重构优先级应放在 `ReferenceProvider` / `MotionPrior` / `PoseValidator` / `RecoveryManager` 的边界上，而不是继续在 `pair/grouping` 上做微调。

### 风险

- 第一大风险是范围失控：一旦同时重写 runner、tracking core、map port、recovery、metrics 和算法本体，两个月会被拉爆。
- 第二大风险是错误地把“更干净”当作“更强”，导致代码结构变好但 benchmark 未必改善。
- 第三大风险是把 LK / 新粗配准误当作核心解法，结果把系统从 map-to-frame 拉回 frame-to-frame。
- 第四大风险是 historical frame / pause / re-fusion 语义不稳，导致重构后性能或暂停体验回退。
- 第五大风险是没有统一的 per-frame 诊断口径，后续算法替换无法证明收益。

### 建议方案

- 以 standalone runner 为入口，保留旧系统作为对照 harness 和数据/日志兼容层。
- 第一阶段只做“骨架替换 + 诊断统一 + 最小可跑闭环”，不追求算法超越。
- 第二阶段把现有 particle / raycast / ICP / ReLOC 包进新边界，确保可替换但不强求新算法落地。
- 第三阶段再做真正的算法替换和稳定性提升，避免把架构替换和算法竞赛同时开战。

### 待确认问题

- 两个月内是否允许新增一个独立 runner target 和一套新目录树，而不是继续塞进 `TeethSLAM`。
- 产出物是否要求与现有 benchmark 兼容到同一日志/汇总口径，还是允许先有一套新口径。
- 重构优先目标是“可维护性优先”还是“可观察性优先”，两者都要但排序会影响第一阶段切分。
- 是否接受第一阶段只做到“能跑、能记、能对比”，而不追求比旧版更快。

## 2026-05-12 激进重构约束调整

- `raycast` 实现不再视为不可动；真正必须保留的是 map-to-frame / map reference 约束。后续应把 raycast 放到 `ReferenceProvider` 下，允许替换为 local surfel、mesh patch、projective map association 或 cached reference。
- 对外 API 保持不变，`start()` / `stop()` / `pause()` / `resume()` 等接口应由 facade 映射到内部 pipeline 和 lifecycle state machine。
- 当前 worker/manager 形态应作为重构对象评估；更合适的方向是 pipeline + bounded queue + explicit state machine。可评估 TBB flow graph，但第一阶段不应被复杂并发框架拖住。
- 第一阶段虽然只做逐帧 tracking，但必须预留 `OptimizationScheduler`，同时覆盖扫描结束后一次性优化和扫描过程中持续触发两种模式。
- 粒子滤波的替代方向优先是 OpenCV LK motion prior；KLT 只作为稀疏特征跟踪范式或历史称呼，ParticleTrack 作为 fallback 和对照，不再作为唯一初值源。
- 尽量使用开源库替换主线自研模块：OpenCV 负责 LK / PnP，Eigen 负责线性代数，TBB 负责并行，PCL/Open3D/libpointmatcher/g2o/GTSAM/Ceres 等需先确认本机可用性再纳入实现计划。
- ReLOC 内部默认冻结；只允许改触发入口、adapter、日志和结果接入，避免进入离职同事留下的不可维护内部算法。
- 参数读取仍走主线现有方法；计划中明确需要在 CMake include path 中加入 `D:\code\ThirdPartyLibraries\json-3.12.0\single_include\nlohmann`。
- 后续进入实现前，必须先做概要设计，并用 Mermaid 画出 API、pipeline、tracking flow、optimization trigger 的模块流转关系。

## 2026-05-12 Tracking V3 概要设计草图

- 已新增 `docs/planning/2026-05-12-tracking-v3-overview-design.md`。
- 原主链路问题被拆成两类：
  - `TeethSLAM::track_and_fusion_thread_function()` 内部直接承载 reference、prior、fine align、validator、ReLOC、state commit 和 callback。
  - worker/manager 之间通过 success/fail callback、`record_track_result()`、`PoseFusionWorker`、`RealtimeRegistWorker` 和 `force_global_optimization()` 形成隐式触发链。
- 新设计把数据流拆为：
  - `FrameIngressStage`
  - `PreprocessStage`
  - `ReferenceProvider`
  - `MotionPriorEstimator`
  - `FineAligner`
  - `PoseValidator`
  - `ReLOCAdapter`
  - `StateCommitStage`
  - `OptimizationScheduler`
- `OptimizationScheduler` 已作为第一阶段必留接口写入草图；它接收 frame accepted、tracking risk、loop cue、path error、frame threshold、stop/finish 等事件，后续分发到 `ContinuousOptimizationBackend` 或 `BatchEndOptimizationBackend`。
- ReLOC 设计边界进一步明确：只改 adapter、触发策略、输入输出和日志，不改 LRF / Hough / RANSAC / 候选生成内部。
- 第一阶段建议让 LK prior 先输出诊断和候选，ParticleTrack fallback 保证可跑，避免 LK 首版质量不稳拖垮闭环。

## 2026-05-13 Tracking V3 模块接口细化

- 已继续扩展 `docs/planning/2026-05-12-tracking-v3-overview-design.md`，补充 `TrackingV3/` 建议目录结构、模块依赖图、单帧 sequence diagram、API lifecycle state machine、接口草案、OptimizationScheduler 事件流、旧逻辑迁移表和 runner/CMake 草图。
- 源码核对后的事实：
  - `SlamInterface::Start/Pause/Finish/Stop` 已是宿主可见生命周期入口，重构时应保持入口不变，只把内部派发改到 `TrackingFacade` / `ScanLifecycleStateMachine`。
  - `FusionAlgoManagerTeeth::ini()` 当前负责创建 `FusionTrackWorker`、`AddFrameWorker`、`PoseFusionWorker`，并绑定 success/fail callback 与 force optimization callback，说明它是现有 callback hub。
  - `TeethSLAM::track_and_fusion_thread_function()` 同时处理 frame 消费、队列清理、类型转换、raycast、ReLOC gate、ParticleTrack、fine ICP、pose gate、history/map state 和 callback，是必须拆解的主链路。
  - `PoseFusionWorker::add_frames_from_buffer()` 一边喂 `RealtimeRegistWorker::add_frame()`，一边调用 `record_track_result()`；这块应拆为 `FrameHistory` commit 和 `OptimizationScheduler` 事件。
  - `RealtimeRegistWorker` 当前通过 `need_update()` / pending delta / `apply_optimization_update()` 支撑扫描过程中的持续优化，适合作为未来 `ContinuousOptimizationBackend` 的旧实现参考。
  - `TeethSLAM::global_optimization()` 是 batch/direct 优化和 re-fusion 的重路径，适合作为未来 `BatchEndOptimizationBackend` 的参考入口，而不是第一阶段深改对象。
- CMake 现状已具备 OpenCV、Eigen、TBB 依赖基础；用户要求的 `D:\code\ThirdPartyLibraries\json-3.12.0\single_include\nlohmann` 应在后续 CMake 实现阶段补入 include path。
- 当前进一步判断：第一阶段设计重点不是马上替换算法，而是先统一 `TrackingTypes`、reason code、metrics schema、stage 接口和 scheduler 事件。否则 LK/raycast 替换会继续落回旧式隐式状态链。

## 2026-05-13 VSCode Mermaid 预览问题

- 用户在 VSCode Markdown Preview 中看到 Mermaid 图显示为代码块。检查 `docs/planning/2026-05-12-tracking-v3-overview-design.md` 后确认 Mermaid 围栏语法是标准 `mermaid`，不是文档围栏写错。
- 截图顶部显示 VSCode 当前处于 Restricted Mode；同时本机没有可直接使用的 `mmdc`，两次尝试 `npx @mermaid-js/mermaid-cli` 均超时，不能在本轮可靠生成静态 SVG。
- 根因判断：这是 VSCode 预览环境未渲染 Mermaid，而不是 Markdown 文件结构错误。已在概要设计文档顶部增加 VSCode 预览说明：先 Trust workspace；若仍不渲染，安装 `Markdown Preview Mermaid Support`。

## 2026-05-13 CUDA / 返回码 / 日志复审

### 现状事实

- `src/Parameters/Tracking/TrackParameter.h` 已有 `use_cuda = false`，注释为“跟踪融合是否使用GPU”。
- `src/Parameters/ParamsJson.cpp` 已读取 `use_cuda`，说明配置入口存在。
- 当前 `CMakeLists.txt` 已 `find_package(OpenCV 4.5.3 REQUIRED)`、`Eigen3`、`TBB`、`OpenMesh`、`VTK`，但未发现 `find_package(CUDAToolkit)`、`enable_language(CUDA)` 或 `.cu` 源文件。
- `src/Utils/RetVal.h` 当前是 `enum RetVal : uint32_t`，`RetVal_OK=0`，异常值是正向枚举；同时 registration / ReLOC 等旧模块里存在不少 raw `return -1/-2/-3/-4`。
- 当前日志方法大量使用 `LogInfo` / `LogWarn` / `LogError`，`SlamSample` 初始化日志时默认可设置到 `spdlog::level::info`。

### 核心判断

- 概要设计仍然合理，pipeline + lifecycle state machine 比当前 worker/manager 更适合 CUDA 化；但前提是 GPU 数据驻留、stream/context 和显存错误成为显式接口。
- CUDA 不应成为第一阶段闭环 blocker。第一阶段可以只实现 CPU backend，但必须预留 `ComputeBackend`、`CudaBackend`、`GpuResourceManager`、`DeviceFrameCache` 和 CPU fallback。
- LK 优先级应高于 KLT。后续文档若保留 KLT 字样，只作为稀疏特征跟踪范式或历史称呼；实现任务应命名为 `LkMotionPrior`。
- 新负数返回码不应直接改旧 `RetVal`。正确做法是在 Tracking V3 内新增 `TrackingStatusCode : int32_t` 和 `TrackingResult<T>`，通过 adapter 映射旧 `RetVal` 与旧 raw negative int。
- 日志不需要重构。继续沿用旧日志方法，但默认 info 只输出 session、frame summary、OptimizationScheduler、ReLOC adapter 和 backend fallback 级别的信息；细粒度候选/迭代日志进入 debug/trace。

### 设计更新

- `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md` 已新增 CUDA/GPU 架构约束、统一返回码表、旧日志复用策略和第一阶段任务更新。
- `docs/planning/2026-05-12-tracking-v3-overview-design.md` 已新增 CUDA/GPU 复审图、`FrameBundle` CPU/GPU view、`TrackingStatusCode`、`TrackingResult<T>`、`ComputeBackend` 接口草案、日志策略、旧逻辑迁移表补充和第一批实现任务重排。

### 风险补充

- 如果 CUDA 边界后补，每个 stage 可能重复 host/device 拷贝，性能收益会被抵消。
- 如果旧 `RetVal` 与新负数状态码直接混用，错误分支可能被反转或吞掉。
- 如果默认 info 日志继续逐点/逐候选/逐迭代输出，benchmark 日志会被污染，实时性能也会受影响。

## 2026-05-13 架构评审吸收结果

### 评审结论

- 外部评审报告 `docs/planning/2026-05-13-tracking-v3-architecture-review.md` 的总体结论是“基本通过，但有强制前提”。
- 可直接采纳的前提包括：CUDA 数据驻留边界第一阶段落地、LK 优先于 KLT、统一返回码与旧日志复用策略第一阶段落地。
- 评审没有推翻“激进重构 + pipeline + lifecycle state machine”的主方向，也没有要求回到保守修补旧 tracking。

### 已同步到设计的内容

- `OptimizationScheduler` 第一阶段只保留接口、参数模式和事件日志，不设计也不实现优化算法，不触发 `ContinuousOptimization` 或 `BatchEndOptimization` backend。
- 优化模式明确为 `00/01/10/11`：
  - `00`：扫描中增量优化关闭，stop/end 收尾优化关闭，`stop()` 立刻停止。
  - `01`：扫描中增量优化关闭，`stop()` 触发一次全量全局优化，用户等待。
  - `10`：扫描中后台增量优化开启，`stop()` 只允许当前优化计算结束，不调用所有帧优化，剩余未优化帧快速对齐到已优化帧。
  - `11`：扫描中后台增量优化开启，`stop()` 对未处理帧做尾部优化，用户等待，但等待时间应明显少于 `01`。
- `FrameCountThreshold` 第一阶段完全不触发，只作为后续增量优化的 TODO 触发来源之一；路径误差过大、疑似回环、连续低 overlap、stop/finish 也只保留事件字段和接口语义。
- `ReLOCAdapter` 增加已知风险说明：冻结内部能降低维护风险，但不会解决 `candidateCount=1` 和候选质量差的问题；第二阶段需要评估 top-k 候选导出、候选质量评分或替代 ReLOC 方案。
- 第一阶段交付物中明确加入 `docs/planning/TrackingLogSchema.md`，用于约束 info/warn/error/debug/trace 边界和禁止默认刷屏。
- 第一批实现任务中明确加入 `FrameResidency`、`ComputeContext`、`ComputeBackend`、`CpuBackend`、`CudaBackend` 占位，以及 `RetVal` / raw negative int 到 `TrackingStatusCode` 的 adapter。

### 已确认决策

- `stop()` 行为由优化模式参数决定，不再固定成“立刻停止”或“必须 batch 优化”。
- 当前阶段只做 tracking，不纠结优化触发策略；优化算法设计延后。
- 第二阶段允许为 ReLOC 增加“只读式 top-k 候选导出”，不改 LRF / Hough / RANSAC 主算法，只扩展输出和日志。

## 2026-05-13 Tracking V3 实施方向复核

- 回看 `docs/planning/2026-05-12-tracking-v3-overview-design.md` 后，当前实现没有发现实质偏离：
  - `src/TrackingV3` 仍是独立骨架，未挂接 `SlamInterface` 或旧 `TeethSLAM` 主链路。
  - `ReferenceProvider`、`MotionPriorEstimator`、`FineAligner`、`PoseValidator` 当前均为空实现或空 provider，不包装旧 raycast / ParticleTrack / ICP。
  - `OptimizationScheduler` 只保存 `00/01/10/11` 模式并记录 accepted/risk/finish/stop 事件，`pollRequest()` 仍返回空请求，不触发任何 batch / continuous optimization。
  - CUDA 边界已以 `FrameResidency`、`ComputeContext`、`ComputeBackend`、`CpuBackend`、`CudaBackend` 和 CPU fallback 形式进入接口，不写 GPU 算法。
  - 新增 `ReLOCAdapter` 阶段只定义 request/result/log 边界和空 adapter，不包含或调用 `src/ReLoc/*`，符合 ReLOC 内部冻结约束。
- 当前实现比概要设计第 10 节更保守：先定义空接口和契约，再在后续阶段包装旧 raycast / ICP / ReLOC。这与第一阶段“骨架替换 + 诊断统一 + 最小闭环前置”的边界一致。

## 2026-05-14 SlamSample 带数据验收

- 数据路径：`D:\Data\output260128_CastModel_bareEquip_01\Upper\`，运行范围 `0..1110`，步长沿用 `SlamSample` 内部 `2`。
- 首次直接运行 `dist\bin\Release\SlamSample.exe` 失败，退出码 `-1073741515`；根因为运行时 DLL 搜索路径不足，直接依赖包括 `opencv_world453.dll`、`tbb12.dll`、`OpenMeshCore.dll`、`Log.dll` 和 VTK DLL。
- 参考原始项目做法，当前 `CMakeLists.txt` 仍保留 `VS_DEBUGGER_ENVIRONMENT`，并新增 post-build runtime DLL copy；优先从 `AIDITE_SLAM_THIRDPARTY` 复制 OpenCV / TBB / OpenMesh / Log / VTK DLL，若存在 `D:\code\slam\dist\bin\Release`，也作为 legacy fallback。
- 修复后无需手动扩展 `PATH`，短数据 smoke 可直接启动并退出码为 `0`。
- 完整数据运行目录：`D:\code\slam-refactor\dist\tracking-v3-data-check\20260514_000000`。
- 完整数据运行退出码为 `0`，当时旧导出命名生成 `AftOptFront.ply`、`Paused.ply`、`PausedBfOpt.ply` 和日志；后续导出命名已改为 `FinalFusionFront.ply`、`PauseAfterOptimizationFront.ply`、`PauseBeforeOptimizationFront.ply`。
- 旧名 `AftOptFront.ply` 对应当前融合前台结果：`8,316,018` bytes，`160,257` vertices，`306,828` faces，超过用户要求的 `5 MB` 文件大小门槛。
- 当前输出的原始轴对齐包围盒为 `69.800 x 57.000 x 44.000 mm`，PCA 包围盒为 `69.293 x 55.872 x 36.132 mm`；按用户澄清的“至少达到一整个牙弓尺度”口径，`40 x 40 x 5 mm` 是下限，因此包围盒尺寸项通过。
- 对比 `D:\code\slam\dist\bin\Release\AftOptFront.ply`，原始项目输出的同口径包围盒为 `69.800 x 55.200 x 43.448 mm`，PCA 包围盒为 `70.001 x 54.529 x 36.874 mm`。当前 `slam-refactor` 输出与原始项目基本一致，说明本轮 Tracking V3 骨架没有引入明显几何尺度回退。
- 完整运行日志 `ICP_SUMMARY`：`attempted=554`、`success=501`、`failure=53`、`successRate=90.43%`、`relocTriggered=5`、`relocSuccess=1`、`relocFailure=4`。
- `AftOptFront.ply` 命名不准确，因为当前 `Finish()` 在 DirectImpl 模式下记录 `skip auto optimization`，并未执行二次/全局优化；更准确的验收产物命名是 `FinalFusionFront.ply`。
- 前台/后台场在内部仍需保留：后台场用于 pause/global optimization/refusion 的双缓冲和结果切换；但 `SlamSample` 默认验收不应把空后台场作为必有产物，后续只在后台场非空时导出 `FinalFusionBack.ply`。

## 2026-05-14 Tracking V3 数据模型与 Octree 替代复核

### 设计缺口

- 现有概要设计把逐帧输入写成 `FrameBundle`，并在字段中直接写了 `current PointImage`。这会把旧 `PointImage -> RangeImage` 转换噩梦带进 V3 核心，属于需要立即修正的设计缺口。
- 当前代码里的 `src/TrackingV3/FrameBundle.h` 仍只是 contract runner 占位：`CpuFrameView` 内保存 `const void* pointImage`，没有表达 positions / normals / colors / weights / labels / validity 等 attribute，也没有真正解决后续 CPU / CUDA 数据驻留。
- 旧 `PointImage` 是有序输入帧和重建/融合历史缓存类型；旧 `RangeImage` 是 registration / optimization 友好的类型，`src/Registration/Abstraction/RegistrationPipeline.h` 明确只支持 `RangeImage`。旧转换函数 `PointImage_convert_to_RangeImage` / `RangeImage_convert_to_PointImage` 只能保留在 legacy adapter 边界。

### 修正方向

- Tracking V3 canonical per-frame 数据模型改为 `SurfaceFrame` / `SurfaceView` / `SurfaceTensor` / `SurfaceStorage`。
- `SurfaceFrame` 负责 frame id、timestamp、camera metadata、pose slot 和 attribute storage；`SurfaceView` 是 stage 用的非拥有视图；`SurfaceTensor` 描述 shape / stride / dtype / residency；`SurfaceStorage` 负责 CPU / CUDA 内存所有权。
- 旧 `PointImage` 输入通过 `LegacyPointImageSurfaceAdapter` 转成 `SurfaceFrame`；旧 `RangeImage` 只通过 `LegacyRangeImageSurfaceAdapter` 出现在优化 adapter 边界，不再成为 tracking pipeline 的必经中间类型。
- Open3D 的 tensor / attribute-map 模型可作为设计参考和后续 adapter/backend，但不应成为 V3 核心 ownership 类型，避免把核心数据生命周期绑死在第三方库 ABI 和 Windows/CUDA 包形态上。

### Open3D 依赖状态

- 本机 `D:\code\ThirdPartyLibraries` 下当前没有 `Open3D` 目录；已有 `PCL 1.14.1`、`VTK-9.3.0`、`opencv453`、`Eigen3`、`oneapi-tbb-2022.0.0` 等。
- 当前 `CMakeLists.txt` 只配置了 OpenCV、Eigen3、TBB、OpenMesh、VTK，未配置 PCL 或 Open3D。
- 如果后续实现 `Open3DVoxelBlockGridBackend`，依赖应作为独立小任务添加：在 `D:\code\ThirdPartyLibraries\Open3D` 放置 C++ SDK / build install，设置 `Open3D_DIR`，再 `find_package(Open3D REQUIRED)` 并按 target 粒度链接。不要在 `SurfaceFrame` / `SurfaceMap` 数据模型未落稳时提前把 CMake 接死。

### `src/Octree` 事实角色

- `src/Octree` 不是单帧点云容器。它是当前 TSDF / 稀疏体素地图基础设施，和 `src/Fusion/FusionTsdf.hpp`、`src/Fusion/FusionAttach.hpp`、`src/Utils/RealtimeMarchingCubes.h` 共同承担融合、raycast、TSDF 插值、噪声删除和 mesh 导出。
- `LeafTSDFTeeth` 持有 `_TSDF`、`_weight`、`_color`、`_colorWeight`、`_AIFlag`、`_scanTime`，以及 lock / update / valid / teeth / nonRigid 等 leaf flags，并保存 marching-cubes runtime id / triangular id。
- `FusionTsdf<LeafTSDFTeeth>` 内部拥有 `Octree<T>`，用 `PointImage` 与 pose 融合单帧或批量重融合；`FusionAttach` 直接消费 `Octree` 做 raycast 和 TSDF 查询；`RealtimeMarchingCubes` 直接消费 `Octree` 生成分块 mesh。

### Octree 替代决策

- 旧 `Octree<LeafTSDFTeeth>` 的替代对象不是 `SurfaceFrame`，而是 `SurfaceMap` / `VolumetricSurfaceMap`。
- 第一阶段应新增 `SurfaceMapBackend` 边界，并先用 `LegacyOctreeTsdfBackend` 包住旧 `FusionTsdf` / `Octree`，保证旧融合和 raycast 可被 V3 调用但不泄漏旧类型。
- 后续替代方向是 `Open3DVoxelBlockGridBackend` 或自研 `CudaTsdfBackend`；Open3D 的 `VoxelBlockGrid` 比 `PointCloud` 更接近旧 Octree 的职责，因为它对应持久 TSDF / voxel block map。
- 因此需要暂停原阶段 87 的 runner sequence 扩展，先补 `SurfaceFrame` / `SurfaceMap` 数据模型与 `Octree` adapter 策略，再继续真实数据 ingress 和多帧 runner。

## 2026-05-14 source summary 结构化入口

- `TrackingMetricsSink` 已补 `publishFrameSourceSummary()`，`NullTrackingMetricsSink` 记录最后一次 source summary，并保持默认 info 仍不刷屏。
- `TrackingV3ContractRunner` 在 run 结束、失败退出和空序列失败时都会发布一次 `FrameSourceSummary`，因此 source 摘要不再只停留在 runner CLI 输出里。
- 规划技能文档里旧 `.claude` 的 `session-catchup.py` 路径在这台机器不存在；实际可用路径在 `C:\Users\lenovo\.agents\skills\planning-with-files\skills\planning-with-files-zht\scripts\session-catchup.py`。

## 2026-05-14 facade summary 接入点

- `TrackingFacade::snapshotSummary()` 现在是 run/session 级 summary 的共享读取入口；contract runner 不再自己从 session、scheduler、metrics sink、publisher 逐项拼 summary。
- `TrackingFacade::publishFrameSourceSummary()` 现在是 source summary 的共享发布入口；contract runner 不再直接触碰内部 `NullTrackingMetricsSink`。
- 未来 `SlamSample` 或 public API 内部接 Tracking V3 时，应优先消费 `TrackingFacade::snapshotSummary()`，而不是依赖 `TrackingV3ContractRunner`。
- 同一 CMake build tree 下不要并行构建多个 MSBuild target；本轮出现过 `ZERO_CHECK.lastbuildstate` 文件锁，串行重跑后正常。

## 2026-05-15 source-driven runtime entry

- `SourceDrivenTrackingRuntime` 已成为 Tracking V3 source-driven run loop 的可复用入口：它接收 `TrackingFacade`、`SurfaceFrameSource` 和 `ComputeContext`，内部负责 lifecycle init/start/stop、逐帧 `facade.processFrame()`、source diagnostics 和 `FrameSourceSummary` 发布。
- `TrackingV3ContractRunner` 现在只是 contract adapter：构造 `SyntheticSurfaceFrameSource`，调用 runtime，再把 `SourceDrivenTrackingRuntimeSummary` 转成既有 `TrackingV3ContractRunSummary` / CLI 字段。
- 未来 `SlamSample` 或 scanner replay 接入 Tracking V3 时，不应依赖 `TrackingV3ContractRunner`；应直接构造 scanner-oriented `SurfaceFrameSource` 并调用 `SourceDrivenTrackingRuntime`。
- 空 source 的统一口径是先进入 runtime、记录一次 exhausted，再返回 `InvalidInput`；这让 source 诊断符合真实 source 驱动行为。默认 20 帧和显式 3 帧 CLI smoke 字段保持不变。

## 2026-05-15 SlamSample V3 20 帧真实数据 smoke

- `SlamSample` 已增加 `v3-smoke` / `v3-smoke20` end mode，并在旧 `SlamInterface` 主链路初始化前进入 Tracking V3 smoke 入口；这避免把旧链路伪装成 V3，同时仍复用 SlamSample 的真实数据目录和日志环境。
- `v3-smoke20` 会读取 20 帧真实 `0.exr / 1.exr / 2.png / 3.png`，构造成 `SurfaceFrame`，并挂载 `positions / normals / colors / validity / labels` tensor；旧 `PointImage` / `RangeImage` 没有进入 V3 核心。
- 为了让真实入口 smoke 不再停在 `NotImplemented` 空 pipeline，`SourceDrivenTrackingRuntime` 增加了接受自定义 `TrackingPipeline&` 的 overload；默认 contract runner 行为不变，SlamSample 使用 smoke accept pipeline 写入 V3 history / scheduler / metrics / publisher。
- 当前 smoke 产物 `TrackingV3SmokePointCloud.ply` 是 source-frame identity 点云，作用是证明真实帧 ingress、V3 runtime、history/scheduler 和 PLY 输出打通；它不是最终 LK/ICP pose 融合，也不应被包装成“已完成 tracking 算法”。
- 真实运行结果：`D:\code\slam-refactor\dist\tracking-v3-smoke20\20260515_000001\TrackingV3SmokePointCloud.ply`，`43,071,548` bytes，`1,595,233` vertices，`0` faces，PCA bbox `114.052 x 23.412 x 23.406 mm`；runtime summary 为 `processedFrames=20`、`historySize=20`、`schedulerEvents=21`、`frameStatus=0`。
- 同样 `0..38` 的 20 个起始连续帧，用旧链路探针得到 `FinalFusionFront.ply` 只有 `550,108` bytes、PCA bbox `18.576 x 16.589 x 8.578 mm`。因此此前完整数据验收用的 `>5 MB / 40 x 40 x 5 mm` 下限不适合直接套到“起始连续 20 帧”上；要测完整牙弓尺度，需要全程或跨全程采样策略。
- 阶段 103 的硬问题已经明确：把 smoke accept pipeline 替换为真正的 V3 pose provider / map backend。下一步不应继续扩展 source 诊断，而应接入最小 pose 链和 `SurfaceMapBackend`，否则点云只能保持 source-frame identity。

## 2026-05-15 Stage 103 V3 pose/map 边界

- `PointCloudSurfaceMap` 现在是第一版 V3 自有 map backend：它消费 `SurfaceFrame` tensor 和显式 `frameToMapPose`，输出可导出的 point-map snapshot。它不是 `Octree` / TSDF 替代终局，只是让 map 更新边界先进入真实入口；旧 `LegacyOctreeTsdfBackend` 仍保持冻结 adapter 占位。
- V3 核心契约已经开始携带 pose：`TrackingDecision`、prior candidate、initializer result、alignment request/result 和 `TrackingFrameRecord` 都有 `Eigen::Matrix4f` pose 与 `poseValid`。这修正了此前 pipeline 只能记录 accepted/risk、却没有位姿数据可交给 map/history 的缺口。
- `SlamSample v3-smoke20` 的输出已从 `TrackingV3SmokePointCloud.ply` 改为 `TrackingV3PointCloudSurfaceMap.ply`，来源也从手工遍历 source frames 改为 `PointCloudSurfaceMap::integrate()`。日志字段改为 `TRACKING_V3_SURFACE_MAP_*`，明确 `poseMode=surface-centroid-translation`。
- 当前 `surface-centroid-translation` 只是诊断 pose provider：它把每帧有效点 centroid 平移到首帧 centroid，目的是证明 V3 pose/map/history/scheduler/publisher 闭环，不代表 LK、Particle 或 ICP 已接入。不能把该结果包装成最终连续 tracking/fusion。
- 验收输出路径：`D:\code\slam-refactor\dist\tracking-v3-smoke20\20260515_000002\TrackingV3PointCloudSurfaceMap.ply`。点云统计为 `43,071,548` bytes、`1,595,233` vertices、`0` faces、PCA bbox `92.431 x 81.330 x 17.086 mm`，run summary 为 `processedFrames=20`、`historySize=20`、`schedulerEvents=21`、`mapFrames=20`。
- 下一主线应直接接真实 pose 链：LK 先做诊断候选，Particle/ICP adapter 保证能跑；不要继续扩展 source 诊断或 point-map 小工具。

## 2026-05-15 Stage 104 sequential surface pose

- `surface-centroid-translation` 已从 `SlamSample v3-smoke20` 主路径移除；新的 `SequentialSurfacePoseProvider` 位于 `src/TrackingV3/Pose/`，是可复用 V3 边界，不再是 sample 内部局部 helper。
- 当前 pose 链顺序：首帧 identity；相邻帧先用 OpenCV LK 追踪 2D 特征，再从 tracked pixel 读取前后帧 3D 点并用 SVD 估计 `current -> previous` 刚体；LK 不足时用 ordered 3D rigid fallback；最后才用 centroid fallback。
- 合成 contract test 已证明 LK + 3D 刚体估计能恢复已知平移。真实 20 帧 smoke 中 19 个非首帧没有再退回 centroid：`poseLk=9`、`poseOrdered=10`、`poseCentroid=0`、`poseFailed=0`。
- 这一步比 Stage 103 更接近连续 tracking：V3 history、scheduler、point map 和 PLY 输出都使用逐帧递推 pose，而不是把每帧 centroid 对齐到第一帧。
- 仍然不是最终连续 tracking/fusion：当前还没有 `ReferenceProvider` 生成 map-to-frame reference，也没有 `FineAligner`/ICP 对 initial pose 做几何精修；`PointCloudSurfaceMap` 仍是点云聚合 backend，不是 TSDF/mesh 融合 backend。
- 下一主线应接 `SurfacePoseProvider -> PoseInitializer/FineAligner/PoseValidator` 的真实 pipeline 组合，优先实现最小 point-to-plane/projective ICP fine aligner 或 legacy ICP adapter 边界，再把 `PointCloudSurfaceMap` 升级为 `SurfaceMapBackend` 接口调用点。

## 2026-05-15 Stage 105 BasicTrackingPipeline 真实组合

- `SlamSample v3-smoke20` 已不再使用 sample-local `TrackingV3SurfaceMapPipeline`；主路径改为正式 `BasicTrackingPipeline` 组合。
- 本阶段新增最小 concrete stages：`PassThroughPreprocessStage`、`StaticFrameQualityEvaluator`、`SurfaceMapReferenceProvider`、`SequentialMotionPriorEstimator`、`HighestConfidencePoseInitializer`、`PriorPoseFineAligner`、`SurfacePoseValidator`。
- 数据流现在是 `SurfaceFrame -> Preprocess -> Quality -> Reference -> MotionPrior -> PoseInitializer -> FineAligner -> PoseValidator -> HistoryStateCommitStage -> PointCloudSurfaceMap::integrate -> Metrics/Publisher/Scheduler`。
- `SequentialSurfacePoseProvider` 已通过 `SequentialMotionPriorEstimator` 进入 `MotionPriorEstimator` 边界；initializer 选择最高 confidence 候选，fine aligner 当前只作为 pass-through 边界把初值传到 alignment result，validator 做最小接受裁决。
- `BasicTrackingPipeline` 现在可选持有 `SurfaceMap*`，accepted commit 后追加 `MapUpdate` 阶段；默认空 pipeline 组件不传 map，contract runner 原兼容口径保持。
- 真实 20 帧 smoke 结果与 Stage 104 保持一致：`processedFrames=20`、`historySize=20`、`schedulerEvents=21`、`mapFrames=20`、`mapVertices=1,595,233`、PCA bbox `101.716 x 73.651 x 33.953 mm`、`poseLk=9`、`poseOrdered=10`、`poseCentroid=0`、`poseFailed=0`。
- 这一步打通的是“真实输入 + V3 runtime + 正式 pipeline stage 组合 + sequential pose + point-map 输出”，仍不是最终连续 tracking/fusion：`PriorPoseFineAligner` 还没有执行 ICP/GICP，`PointCloudSurfaceMap` 仍是点聚合，不是 TSDF/mesh fusion。
- 下一主线应直接实现真正 `FineAligner`：先选 point-to-plane/projective ICP 或旧 ICP adapter，输出 residual、overlap、correspondenceCount、iterationCount 和 stable flag，再让 `SurfacePoseValidator` 的门槛从占位接受变成几何质量裁决。

## 2026-05-15 Stage 106 PriorPoseFineAligner ICP 精修

- `PriorPoseFineAligner` 已不再是 pass-through：首帧或空 `PointCloudSurfaceMap` reference 时走 bootstrap 透传；map 有参考点后执行 V3-native CPU 点云 ICP 精修。
- 这版实现不回退到旧 `PointImage -> RangeImage -> registration` 链路，也不触碰 ReLOC 内部；输入只使用 `SurfaceFrame.positions/validity`、`ReferenceResult.surfaceMap` 和 `PointCloudSurfaceMap` 的只读 map 点。
- 当前 ICP 是 point-to-point 最近邻 + 残差分位裁剪 + SVD 刚体 delta，输出 `residual / overlap / correspondenceCount / iterationCount / confidence / stable`。它是 Stage 106 的最小几何闭环，不是最终 point-to-plane / projective TSDF ICP。
- `ReferenceResult` 增加 typed `SurfaceMap*` 是必要边界修正：继续只靠 `void* referenceView` 会让 fine aligner 对 reference 类型做不安全猜测，后续接 `LegacyOctreeTsdfBackend` / `Open3DVoxelBlockGridBackend` 也不利于分派。
- 真实 20 帧 `v3-smoke20` 中，`alignFrames=20`、`alignBootstrap=1`、`alignIcp=19`、`alignFailed=0`，说明当前起始 20 帧除了第一帧外都进入了 fine aligner 几何精修。
- Stage 106 输出点云：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage106_icp\TrackingV3PointCloudSurfaceMap.ply`，`43,071,548` bytes，`1,595,233` vertices，PCA bbox `98.216 x 73.247 x 31.872 mm`。
- 需要继续警惕：当前 map backend 仍是点云聚合，nearest-neighbor ICP 没有空间索引，20 帧 smoke 足够快，但全程或更大 map 会需要 voxel/hash/kd-tree 或替换为 TSDF/projective association；`SurfacePoseValidator` 门槛也仍偏宽，下一阶段应把几何质量裁决从“可跑”升级为“可拒绝坏位姿”。

## 2026-05-15 Stage 107 V3 输入帧单帧清洗

- Stage 106 的 ICP 是 V3-native CPU point-to-point ICP：最近邻对应、分位裁剪、SVD 刚体 delta，不是 PCL/Open3D/libpointmatcher 成熟库搬运，也不是旧 `IcpBaseOnCam` adapter。
- 用户指出 Stage 106 点云每帧有大量脏数据后，复核旧输入路径发现：旧 `SlamInterface::InputFrameMat()` 在读入 `PointImage` 后立即调用 `ptImg->delete_island(_commonParam->frameIslandRange, _commonParam->frameIslandDist, _commonParam->frameIslandThre)`；默认配置来自 `SlamSample/algPara.json` 的 `frameIslandRange=3`、`frameIslandDist=0.3`、`frameIslandThre=2000`。
- 另一个看似相关的旧接口 `delete_single_frame_point_teeth()` 当前只是转到 `TeethSLAM::delete_single_frame_through_distoIso()`，而该函数主体基本为空，只 `enable_vFlag()` 后返回 `RetVal_OK`。因此本次不能接这个接口，否则不会清掉任何点。
- 本阶段新增 `SurfaceFrameIslandFilter`，把 `PointImage::delete_island` 的有序帧邻域连通分量清洗规则迁到 V3 的 `positions + validity` 上：不引入 `PointImage` / `RangeImage` 到 V3 核心，只在 `SurfaceFrame` 构造前更新 validity mask。
- 真实 `v3-smoke20` 输出目录：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage107_input_clean`。清洗统计为 `rawValid=1,595,233`、`filteredValid=1,560,994`、`removedPoints=34,239`、`components=474`、`removedComponents=447`。
- Stage 107 输出点云：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage107_input_clean\TrackingV3PointCloudSurfaceMap.ply`，`42,147,095` bytes，`1,560,994` vertices，PCA bbox `20.825 x 16.410 x 15.061 mm`。该 20 帧是起始连续局部段，不能用完整牙弓 `40 x 40 x 5 mm` 下限判断；bbox 缩小反而说明此前 Stage 106 的大 bbox 主要由脏点拉大。

## 2026-05-15 Stage 108/109 validator 与 map nearest index

- `SurfacePoseValidator` 已从宽松接受升级为几何质量裁决：默认检查 `frameQuality.validRatio`、`alignment.stable`、`confidence`、`overlap`、`correspondenceCount`、`residual` 和 ICP 相对初值的 pose update；第一帧 bootstrap 在 map 为空时允许通过。
- 真实 20 帧验证显示：如果把 ICP 相对初值修正量硬阈值设为 `12mm`，会拒绝 1 帧并造成 `historySize=19 / mapFrames=19`。该拒绝不代表 ICP 几何质量差，因为 residual/overlap/corr 仍然健康；当前默认阈值放宽为 `30mm / 0.75rad`，保留极端发散裁决但不阻断正常 20 帧 smoke。
- `PointCloudSurfaceMap` 已增加 voxel nearest index，但不能直接把全量 map 点全部塞进索引。全量索引会导致 20 帧 smoke 中 `nearestCandidates=11,603,699,263`，虽然功能正确但查询成本过高。
- 当前 Stage 109 采用“全量点云导出 + 有界采样索引”的折中：导出和 map vertices 仍保留 `1,560,994` 点，nearest index 默认最多约 `60k` 个采样 map 点；最终 smoke 为 `indexedVertices=57,815`、`voxels=738`、`nearestCandidates=941,234,350`、`avgCandidatesPerQuery=18,761.648`。
- Stage 109 后真实 `v3-smoke20` 输出目录：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage109_validator_index_sampled`。运行退出码 0，`processedFrames=20`、`historySize=20`、`mapFrames=20`、`accepted=20`、`rejected=0`、`alignIcp=19`。
- Stage 109 输出点云：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage109_validator_index_sampled\TrackingV3PointCloudSurfaceMap.ply`，`42,147,095` bytes，`1,560,994` vertices，PCA bbox `20.919 x 16.280 x 15.021 mm`。
- 这一步仍不是成熟 ICP：ICP 仍是 V3-native 最小 CPU point-to-point。Stage 110 应进入 point-to-plane / GICP 或成熟库 adapter 评估与替换，避免继续在自写 point-to-point ICP 上堆过多策略。

## 2026-05-15 Stage 110 40 帧 V3/旧链路对照

- `v3-smoke` 非 20 帧路径曾在 `0..78 step=2` 和 `0..38 step=2` 上崩溃，退出码 `-1073741819`。同段 `v3-smoke20` 成功，根因不是 40 帧 ICP 规模，而是 `LoadTrackingV3SmokeFrames()` 在 `maxFrames=0` 时未预留有限 replay 范围容量，导致已挂载非拥有 tensor 的 `TrackingV3SmokeFrame` 在 vector 扩容后可能留下悬空指针。
- 修正后 `v3-smoke 0..78 step=2` 成功：输出目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\stage110_compare_v3_0_78_after_reserve_fix`，`processedFrames=40`、`accepted=40`、`alignIcp=39`、`vertices=3,673,987`、PCA bbox `25.487 x 20.203 x 18.837 mm`。
- 同段旧链路 `finish 0..78 step=2` 输出目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\stage110_compare_legacy_0_78`，`FinalFusionFront.ply` 为 `17,144` vertices、`32,044` faces、PCA bbox `28.232 x 23.520 x 13.216 mm`；旧链路前 3 帧因初始点数不足被拒绝，`ICP_SUMMARY attempted=36 success=29 failure=7 successRate=80.56%`。
- 修正结论：PCA bbox 只能证明尺度没有数量级崩溃，不能证明 tracking/fusion 正确。若 V3 PLY 肉眼仍是多帧堆叠的 raw point layer，而旧链路能形成融合牙面，即使 bbox 接近也应判 V3 当前结果不合格。后续真实数据 smoke 默认必须附带旧链路同段 PLY PCA bbox / vertices / 视觉层状程度对照。

## 2026-05-15 Stage 111 当前“千层饼”错误诊断

- 新增诊断输出，不改变 tracking 裁决算法：`TrackingV3IdentityPointCloud.ply`、`TrackingV3InitialPosePointCloud.ply`、`TrackingV3RefinedPosePointCloud.ply`、`TrackingV3PoseDiagnostics.csv`。
- 40 帧诊断目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage111_pose_diagnostics_identity_0_78`。
- 诊断结果：identity 点云 `3,673,987` vertices，PCA bbox `31.430 x 17.060 x 16.248 mm`；initial/prior pose 点云 `25.540 x 20.186 x 18.156 mm`；refined/final 点云 `25.487 x 20.203 x 18.837 mm`。
- pose path 诊断显示位姿本身有较大移动：initial path PCA bbox `72.501 x 36.541 x 17.186 mm`、累计平移 `267.224 mm`；refined path PCA bbox `73.693 x 40.104 x 19.160 mm`、累计平移 `251.292 mm`。
- ICP 相对 prior 的修正不小但不是唯一根因：`avgUpdateTranslation=6.354 mm`、`maxUpdateTranslation=14.091 mm`、`avgUpdateRotation=0.066 rad`、`maxUpdateRotation=0.162 rad`。CSV 中最大修正出现在 frame 33、5、34 等。
- 当前错误判断：V3 的“千层饼”不是单纯由 point-to-point ICP 把已展开扫描拉塌造成；identity、initial、refined 都是 raw point-map 层状输出。根本缺口是 `PointCloudSurfaceMap` 只做逐帧点累积，没有旧链路 TSDF/voxel 融合、去重、权重融合和 surface extraction，因此无法生成旧链路那种连续单层牙面。
- 下一步不应只替换 ICP；应先把 V3 `MapUpdate` 从 raw point accumulation 推到真正 fusion backend。可选路径：先接 `LegacyOctreeTsdfBackend` adapter 保持旧融合能力可比，或实现最小 voxel/TSDF 融合 backend 后再评估 point-to-plane/GICP。

## 2026-05-15 当前错误补记

- 40 帧 smoke 的异常不是“ICP 把几何压扁”这一类问题，证据是 identity、initial、refined、final 四个点云的 vertices 完全一致，且 refined 相对 initial 只做了有限位姿修正。
- `TrackingV3PoseDiagnostics.csv` 说明 pose 链本身确实有移动和修正：`initialStepAvg=6.681mm`、`refinedStepAvg=6.282mm`、`initToRefinedAvg=6.354mm`、`residualAvg=0.184`、`overlapAvg=0.848`。
- `PointCloudSurfaceMap::integrate()` 当前只是在 pose 变换后把点追加进 `vertices_`，并没有任何“融合后只保留表面”的地图行为，所以输出像 raw layer cake 是当前实现自然结果，不是 V3 已经完成连续融合后的正常外观。
- `LegacyOctreeTsdfBackend` 还只是 `NotImplemented` 边界，说明 Stage 112 的正确方向不是继续围着现有 point-map 解释现象，而是把 map backend 真正接到 TSDF/voxel 融合能力上。

## 2026-05-15 Stage 112 pose path 尺度修正

- 用户纠正成立：同段旧链路 40 帧只重建约两颗牙，两颗牙尺度不到 20mm，因此 `refined path PCA 73.693 x 40.104 x 19.160mm` 和累计平移 `251.292mm` 不是“有移动所以正确”的证据，反而说明 V3 pose path 明显过漂。
- 复查 `TrackingV3PoseDiagnostics.csv` 后确认：`priorSource=1`（LK）25 帧的 `avgRefinedStep=2.30mm`、`maxRefinedStep=5.58mm`；`priorSource=3`（SurfaceCorrespondence / ordered fallback）14 帧的 `avgRefinedStep=13.84mm`、`maxRefinedStep=40.52mm`，且这些最大跳变集中在 frame 3/4/5/29/33/34。
- 根因不是“pose 完全没动”，而是 ordered fallback 把相同 `(x,y)` 像素当作相邻帧同一物理点。在手持扫描有视角/遮挡变化时，这个假设不成立；它会给 ICP 一个大跳初值，而 raw point-map nearest ICP 又可能用看似健康的 residual/overlap 接受错误位置。
- Stage 112 不能直接只接 TSDF backend。若先把错误 pose 喂进 TSDF，会把错误路径固化进融合体；因此 Stage 112 的先手应是让 ordered fallback 默认退出主 prior 路径，并给相邻帧 motion prior 加尺度上限，再继续推进真实 fusion backend。
- 第一轮修正后 `poseOrdered=0`，initial path 降为 `36.398 x 24.447 x 4.834mm`、累计平移 `95.555mm`、最大步长 `7.864mm`，证明 ordered fallback 是初值大漂移来源；但 refined path 被 raw point-map ICP 拉爆到 `119.522 x 76.136 x 19.060mm`、累计平移 `503.815mm`，且 validator 拒绝 22 帧，说明第二个问题是 ICP 大修正覆盖了更合理的 prior。
- 第二轮修正给 `PriorPoseFineAligner` 增加 initial-pose 几何支持评估和 ICP 大修正回退：若 ICP 相对 initial pose 的修正超过 `8mm / 0.35rad`，且 initial pose 本身有足够几何对应点，则接受 initial pose 而不是接受 raw point-map ICP 的大跳。
- 修正后 40 帧 smoke：`poseOrdered=0`、`poseConstantVelocity=14`、`alignInitialFallback=7`、`alignLargeUpdateReject=7`、`accepted=40`、`largeJump=0`；refined path 为 `37.761 x 24.094 x 6.614mm`、累计平移 `100.251mm`、最大步长 `7.642mm`，不再出现 40mm/80mm 级跳变。
- 当前尺度判断：V3 raw point-map bbox `29.335 x 23.543 x 17.105mm` 与旧链路同段 `FinalFusionFront.ply` 的 `28.232 x 23.520 x 13.216mm` 已处于相近物体尺度；但 V3 仍是 `3,673,987` vertices / `0` faces 的 raw 点云，不是旧链路 `17,144` vertices / `32,044` faces 的 TSDF mesh，视觉层状问题仍需要 Stage 112 后半段的 fusion backend 修正。

## 2026-05-15 Stage 112 Legacy Octree TSDF adapter

- 接入旧 `Octree` 的正确边界是 `LegacyOctreeTsdfBackend`，不是把 `PointImage` / `Octree` 提升为 V3 canonical 数据类型。V3 pipeline 仍消费 `SurfaceFrame`；旧类型只在 adapter 内部出现。
- `LegacyOctreeTsdfBackend` 可以从 `SurfaceFrame` 转成旧 `PointImage` 并调用 `FusionTsdf<LeafTSDFTeeth>::fusion_one_frame_speckle_parallel_teeth()`，再用 `RealtimeMarchingCubes<LeafTSDFTeeth>::GetShowDataFullOctreeMesh()` 输出 mesh。这说明旧 Octree 可作为第一版真实融合 backend，而不是只停留在设计占位。
- contract target 暴露了旧融合头文件的隐式依赖：`FusionTsdf.hpp` 需要 `PointImage` / `Cloud` / `RigidMatrix` 先可见，`RealtimeMarchingCubes.h` 需要 OpenMesh imported target、`_USE_MATH_DEFINES` 和 spdlog include。主库之前靠大 include/link 环境掩盖了这些边界。
- 40 帧同段下，V3 TSDF mesh 为 `62,017` vertices / `114,260` faces / PCA `29.167 x 22.320 x 16.091mm`；旧链路 `FinalFusionFront.ply` 为 `17,703` vertices / `33,237` faces / PCA `28.847 x 23.009 x 13.212mm`。PCA 尺度接近，但 V3 mesh 面数显著更高。
- V3 当前融合了 40/40 帧，而旧链路同段前 3 帧因初始点数不足被拒绝、ICP attempted=36。这会造成 mesh 密度和局部体素更新差异；后续不能只比较 vertices/faces 数量，需要结合视觉层状程度、accepted frame set、fusion 参数和 pose path 判断。
- Stage 112 的结论是：真实 TSDF mesh 输出已经接上，但这还不是最终连续 tracking/fusion 验收完成。下一步应围绕 V3 TSDF mesh 的视觉质量、旧链路差异来源和更成熟 ICP/reference provider 继续收敛。

## 2026-05-15 Stage 113/114 TSDF 验收与融合准入

- Stage 113 诊断确认：V3 TSDF mesh 不是单纯“分辨率更高”。Stage 112 V3 的 triangle edge 分布与旧链路几乎一致，但 vertices/faces/area 明显更高，且局部厚度更大，说明重复/层状 surface 仍在。
- 旧链路同段会先拒绝初始低点数帧，并通过 `_isNeed` / `get_space_contribution` / `find_points_of_inconsistent_depth()` 等路径决定是否进入 TSDF；V3 Stage 112 则把 40/40 个 accepted tracking 帧全部送入 TSDF，这是明确差异。
- Stage 114 新增 `FusionEligibilityPolicy`，把 tracking accepted 与 TSDF fusion eligible 拆开：point-map/reference 继续接收所有 accepted 帧，legacy Octree TSDF 只接收满足低点数、initial-only、alignment 几何质量等门槛的帧。
- 第一版曾默认使用“到上一个已融合 pose 的最大步长 5mm”作为硬门控，真实 40 帧只融合 6/40，PCA 被压到 `14.717 x 13.352 x 6.946mm`。这是错误门控：连续跳过会让到 last fused pose 的距离累计，掩盖 tracking 问题。默认已关闭该门控，只保留可诊断选项。
- 修正后 V3 40 帧 smoke：`fusion eligible=31 / skipped=9 / insufficientPoints=4 / initialOnly=5`；TSDF mesh 为 `48,384` vertices / `89,364` faces / PCA `29.117 x 22.594 x 12.164mm`。
- Fresh legacy 同段：`FinalFusionFront.ply` 为 `17,400` vertices / `32,671` faces / PCA `28.762 x 23.141 x 13.188mm`，`ICP_SUMMARY attempted=37 success=32 failure=5 successRate=86.49%`。
- 面片统计显示 V3 仍偏厚/重复：V3 area `1166.276`，legacy area `443.988`，edge P50/P90/P99 基本一致（V3 `0.206/0.285/0.316mm`，legacy `0.205/0.286/0.314mm`）。因此 Stage 114 有改善但未达连续融合验收。
- 下一步不应靠继续调 fusion gate 掩盖问题；应把旧链路帧间 inconsistent-depth 清理迁入 `LegacyOctreeTsdfBackend` adapter，或替换为成熟 map-to-frame reference / ICP 之前先把进入 TSDF 的单帧清理语义补齐。

## 2026-05-16 Stage 115 Legacy cleanup 迁移结论

- 旧链路进入 TSDF 前不只是 `find_points_of_inconsistent_depth()`：实际顺序是先用 `fusion.viewBox` 做 `deletePointsOfOutDepth()`，再进入 `_rawDataQueue` 的 9 帧 inconsistent-depth 投票清理。V3 adapter 必须迁移这两层语义，否则进入旧 Octree 的单帧数据和旧链路不可比。
- Stage 115 已把上述清理放进 `LegacyOctreeTsdfBackend` adapter。旧 `RawDataQueue` / `PointImage` 没有泄漏到 V3 核心数据模型，仍符合概要设计中“旧类型只在 adapter/backend 边界出现”的约束。
- 同段 40 帧真实 smoke 中，本轮真正起作用的是 `viewBox` 深度过滤：`depthRangeRejected=1,135,657`。帧间 consistency 队列已启动且 `consistencyReady=23`，但该段 `consistencyVotes=0 / consistencyRemoved=0`，说明当前剩余厚面问题不能归因于这段数据里被旧投票规则能抓到的 inconsistent-depth 点。
- V3 TSDF mesh 从 Stage 114 的 `48,384 / 89,364 faces / area 1166.276` 改善到 Stage 115 的 `36,392 / 66,614 faces / area 871.071`，但同段 legacy 为 `17,795 / 33,369 faces / area 453.587`。edge 分布几乎一致，V3 仍是重复/厚 surface，而不是单纯分辨率差。
- 下一步不应继续盲调 `FusionEligibilityPolicy`。优先比较旧链路剩余融合语义：`currFusionData->get_isNeed()`、`get_space_contribution()`、`isRayCastDelete/reduce_weight_of_volume_through_raycast()`、以及旧 reference/raycast 对 ICP 的影响；并行评估成熟 point-to-plane/GICP 或 TSDF/projective reference provider 替换当前 V3-native point-to-point ICP。

## 2026-05-16 Stage 116 fusion admission / reference 診斷

- 已在 V3 adapter 內補充 `spaceContribution` 診斷，並在 `SlamSample v3-smoke` 輸出 `TRACKING_V3_FUSION_FRAMESET_SUMMARY`，這只是 adapter / summary 邊界，不把 `PointImage`、`RangeImage` 推進 V3 core。
- 舊鏈路同段 40 幀 fresh compare 實際融合幀為 `4-10,12-35,37-40`，共 36 幀；V3 Stage 116 實際 TSDF eligible frames 為 `4,6-10,12-16,18-31,35-40`，共 31 幀。因此 V3 mesh 面積約為 legacy 1.92 倍，不是因為 V3 融合幀更多。
- 目前同段沒有證據支持 `isRayCastDelete` 是差異主因：`SlamInterface::InputFrameMat()` 預設 `set_fusion_param(false, true, 300, 30)`，現有路徑未看到本段把 `isRayCastDelete` 置為 true；所以不能把 raycast delete 當作默認修復。
- V3 Stage 116 `spaceContributionChecks=31`、`spaceContributionTotal=325843`、`spaceContributionAvg=10511`、`spaceContributionBelowThreshold=11/31`。這說明很多 V3 eligible frame 在融合前仍在創建新 TSDF 空間，而不是穩定更新同一薄表面。
- 舊鏈路成功 ICP 的累計 `globalStepT` 約 `52.515mm`、最大成功步長 `3.817mm`；V3 refined path 40 幀累計 `100.251mm`、最大步長 `7.642mm`，eligible frame 序列累計約 `88.634mm`、最大跨 eligible 步長 `12.573mm`。Stage 112 雖然已消除 40mm/80mm 大跳，但 V3 pose path 仍約為 legacy 的 1.7-1.9 倍。
- 當前主因判斷：剩餘厚面更像是 V3 pose/reference/fine-aligner 問題，而不是 TSDF adapter 少了某個清洗步驟。尤其是 `TrackingFusionSurfaceMap::buildReference()` 仍返回 `PointCloudSurfaceMap` reference，fine aligner 仍在 raw point-map 上做最小 point-to-point ICP；這偏離了概要設計中「可替換 map-to-frame reference」的方向。
- 下一步應直接把 reference / aligner 推向 TSDF/projective 或 point-to-plane/GICP 候選。raycast 可以作為候選 reference provider，但不能被預設成唯一正解；核心數據仍保持 `SurfaceFrame` / `SurfaceMap`，舊類型只能留在 adapter/backend 內。

## 2026-05-16 Stage 117/118 map-to-frame reference 候选结论

- `SurfaceCorrespondenceMap` 已把 `PriorPoseFineAligner` 从具体 `PointCloudSurfaceMap` 解耦出来；fine aligner 只依赖 map-to-frame correspondence 接口，不再 `dynamic_cast` 到 raw point-map 类型。
- point-to-plane ICP 已作为候选进入 `PriorPoseFineAligner`，但真实 40 帧段上强制使用 point-to-plane 会回归；当前只能在 residual 明显优于 point-to-point 时采用，否则回落 point-to-point。Stage 117b 中 `alignPointToPlaneCandidate=39`、`alignPointToPlane=0`、`alignPointToPointFallback=39`。
- `TrackingFusionSurfaceMap` 已能从 TSDF backend 提取 mesh reference cache，并以 `ReferenceSource::MeshPatch` 暴露候选 reference。这不是 raycast，也不把 `PointImage` / `RangeImage` 推进 V3 core；旧类型仍只在 `LegacyOctreeTsdfBackend` adapter 内。
- 真实 40 帧 smoke 证明 mesh patch reference 不能直接默认启用：过早启用时只融合 1 帧或 7-10 帧，TSDF bbox 被压到约 `12-16mm` 主尺度，明显低于旧链路两颗牙段。根因是 mesh reference 覆盖不足或滞后时会导致大量 `alignInitialFallback`，继而触发 fusion eligibility 的 initial-only 跳过。
- 当前默认策略修正为：mesh patch reference cache 可构建和记录，但 `meshPatchReferenceEnabled=false`，主链路继续使用非 raycast 的 projective point-map reference。Stage 118d 中 `meshPatch=0`、`pointMapFallback=40`、`meshRefresh=27`、`lastMeshFrames=30`、`lastMeshVertices=36130`，V3 保持 `40/40 accepted`、`31/40 TSDF eligible`，没有比 Stage 116 回退。
- 结论：reference 插拔边界已经建立，但“能改善连续融合”的实际 registration/reference 算法仍未完成。下一步不应把不稳定 mesh patch 强行默认化，应接入 PCL/GICP 或更稳健的 projective / mesh patch ICP adapter，并以同段 legacy 对照作为非回归门槛。

## 2026-05-16 Stage 118 PCL/GICP 候选反证

- 已接入 `D:\code\ThirdPartyLibraries\PCL 1.14.1`，并在 V3 aligner 内新增 PCL `GeneralizedIterativeClosestPoint` 候选；新边界通过 `SurfacePointSetMap` 暴露点集 snapshot，不把 `PointImage` / `RangeImage` 推入 V3 core。
- 第一轮允许 PCL/GICP 按 residual 自动采用时，40 帧 smoke 中 `alignPclGicp=36/39`，但 V3 refined path 从 Stage 118d 的 `100.251mm` 累计平移增到 `117.706mm`，fusion eligible 从 `31/40` 降到 `29/40`，TSDF mesh 变为 `39,100` vertices / `71,628` faces / PCA `29.798 x 17.317 x 14.842mm`，比诊断前更差。
- 关键反证：成熟库 GICP 的局部 residual 更低，不等于牙弓连续融合更好；本段会把 pose path 拉长并压窄 PCA Y 方向，因此不能默认采用。
- 当前策略修正为：`PriorPoseFineAlignerOptions::enablePclGicp` 默认关闭；`SlamSample v3-smoke` 仅把 PCL/GICP 作为诊断候选评估，`adoptPclGicp=false`，日志记录 `alignPclGicpCandidate / alignPclGicp / alignPclGicpFallback / alignPclGicpFailed`。
- 修正后 40 帧 V3 smoke `stage118f_pcl_gicp_diagnostic_0_78`：`alignPclGicpCandidate=39`、`alignPclGicp=0`、`alignPclGicpFallback=39`、`accepted=40`、`fusion eligible=31`、TSDF `36,384` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.454mm`，回到 Stage 118d 非回归结果。
- 同段 legacy compare `stage118f_compare_legacy_0_78`：`FinalFusionFront.ply` 为 `16,803` vertices / `31,551` faces / PCA `28.792 x 22.018 x 13.205mm`，`ICP_SUMMARY successRate=83.78%`。V3 仍明显 faces 约 2x、Y 向偏窄，连续融合验收未通过。
- Stage 118g 将 PCL/GICP 候选从 residual-only 选择升级为“先诊断、再按风险门槛采用”：候选需要同时满足 residual 改善、相对 initial 的 pose update 不越界、相对内部 ICP 的 update 增长不越界、overlap/corr 不回归。默认 `SlamSample v3-smoke` 仍 `adoptPclGicp=false`，所以 40 帧 smoke 中 `alignPclGicpRejectDisabled=39`，没有改变主链路位姿。
- 新的 `TrackingV3PoseDiagnostics.csv` 已能逐帧对比 internal ICP 与 PCL/GICP 的 residual / overlap / corr / pose update。示例第 2 帧中 PCL/GICP residual ratio 为 `0.676`，但 update translation 比内部 ICP 多 `0.685mm`；这类证据解释了为什么“residual 更低”不能直接等同于连续融合更好。
- Stage 118g V3 40 帧 smoke：TSDF `36,392` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.453mm`；同段 fresh legacy：`17,418` vertices / `32,725` faces / PCA `28.813 x 23.087 x 13.213mm`，`ICP_SUMMARY successRate=86.11%`。结论不变：PCL/GICP 目前只可作为诊断候选，Stage 118 仍未找到可默认启用的 registration/reference 改善。

## 2026-05-16 架构回看：方向未完全偏离，但实施顺序已偏

- 概要设计的大方向仍然成立：当前代码已经落地 `SurfaceFrame` / `SurfaceStorage`、`SurfaceMap` / `LegacyOctreeTsdfBackend`、pipeline/stage 边界、`TrackingStatusCode`、CUDA backend 占位、ReLOC adapter、OptimizationScheduler 事件记录等第一阶段核心骨架；旧 `PointImage` / `RangeImage` 仍主要被限制在 adapter/backend 内。
- 当前实施的偏移不在“是否应该激进重构”，而在 Stage 117/118 之后过早围绕 point-to-plane、mesh patch、PCL/GICP 做候选实验，却没有先把 reference request 语义补齐。概要设计要求 `ReferenceRequest` 描述 current predicted pose、last accepted pose、prior candidates、guide context；当前 `src/TrackingV3/Reference/ReferenceTypes.h` 只有 `frameId`、`predictedPoseValid` 和 `source`，没有实际 pose/context 字段。
- `BasicTrackingPipeline` 目前在 motion prior 之前构造 reference，并硬编码 `predictedPoseValid=false`、`ReferenceSource::ProjectiveMapAssociation`。这使 reference provider 实际无法按 prior pose 或 last accepted pose 生成 map-to-frame reference，和概要设计中“reference / prior / initializer 共同驱动 alignment”的闭环不一致。
- `SurfaceMapReferenceProvider` 只是把 frameId/source 转发到 `SurfaceMap::buildReference()`；`TrackingFusionSurfaceMap` 默认在 mesh patch 未启用或不可用时回落 `referenceMap_`，而当前 reference map 仍是 raw point-map。这解释了为什么连续融合问题继续表现为 pose path 偏长、V3 TSDF faces 约 2x、PCA Y 偏窄：主链路 reference 仍不够接近稳定 TSDF/projective surface reference。
- `SequentialMotionPriorEstimator` 目前主要把 `SequentialSurfacePoseProvider` 的结果包装成一个 prior candidate，职责上混合了 pose provider 与 motion prior。它可以作为 smoke 临时桥，但不是概要设计里明确的 `LkMotionPrior + Particle fallback + ConstantVelocity` 候选集合。
- 结论：V3 不是空中楼阁，已落地的边界有价值；但 Stage 118 的继续方向应暂停“再接一个 registration 候选”，先进入 Stage 119 的 reference-grounding 回正：让 reference request 携带 predicted pose / last accepted pose / prior/context，让 BasicTrackingPipeline 至少能用 prior 或历史 pose 驱动 reference，再决定 TSDF/projective/mesh patch/GICP 哪个候选可以进入默认链路。

## 2026-05-16 Stage 119 reference request 回正

- 已补齐 `ReferenceRequest` / `SurfaceMapReferenceRequest` 的 pose/context 字段：`frame`、`predictedPose`、`predictedPoseValid`、`predictedPoseSource`、`predictedPoseConfidence`、`lastAcceptedPose`、`lastAcceptedPoseValid`、`lastAcceptedFrameId`、`guideFrameAvailable`。
- `BasicTrackingPipeline` 已从“先 reference、后 motion prior”改为“先 motion prior、用最佳 usable prior 构造 predicted pose，再 build reference”。accepted commit 后会保存 `lastAcceptedPose`，下一帧 reference request 可以拿到历史 accepted pose。
- `SurfaceMapReferenceProvider` 已把这些字段转发到 `SurfaceMapReferenceRequest`；这一步是接口和数据流回正，还不是 TSDF/projective reference 算法完成。当前 `PointCloudSurfaceMap` / `TrackingFusionSurfaceMap` 仍未真正使用 predicted pose 做投影域对应。
- contract test 已覆盖两层：一是 `SurfaceMapReferenceProvider` 会完整转发 pose/context；二是 `BasicTrackingPipeline` 首帧 reference request 带 predicted pose、无 last accepted pose，第二次 process 时带上一帧 accepted pose。
- 下一步不应继续新增 GICP/ICP 变体，应进入 Stage 120：让 reference provider 真正消费 `predictedPose` / `lastAcceptedPose` 建立 map-to-frame 对应或 TSDF/projective reference，并保留 raw point-map 仅作 bootstrap/fallback。

## 2026-05-16 Stage 120 pose-aware point-map reference quality

- `PointCloudSurfaceMap::buildReference()` 已在 request 携带 `frame + predictedPose` 时对当前帧采样，将点按 predicted pose 变换到 map 坐标，再用 point-map nearest index 统计 pose-aware `validCount / overlap`。没有 pose 或 frame 时仍保留旧的全图 fallback 口径。
- 这一步让 raw point-map reference 至少开始消费 predicted pose/context，避免 reference quality 永远等于“map 里有多少点”。但它仍然不是最终 reference provider：对应关系仍来自 raw point-map nearest index，不是 TSDF raycast、projective map association 或 mesh/TSDF surface patch。
- 40 帧真实 V3 smoke `stage120_pose_aware_pointmap_reference_0_78` 退出码 0，关键结果与 Stage 118g 基本一致：`accepted=40`、`fusion eligible=31`、refined path 累计 `100.251mm`、TSDF `36,394` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.453mm`。
- 结论：Stage 120 第一小步没有造成回退，也没有解决连续融合验收。下一步必须继续把 reference 从 raw point-map fallback 推到真正 pose-aware projective / TSDF / mesh surface reference，而不是继续堆 registration 候选。

## 2026-05-16 Stage 120 TSDF/mesh reference candidate gate

- `TrackingFusionSurfaceMap` 已把 TSDF mesh reference 从“开关式启用”改成 pose-aware candidate：只有 request 携带 `frame + predictedPose` 时才允许评估 mesh reference，并记录 `meshCandidate / meshRejectMissingPose / meshRejectQuality / meshRejectPointMapBetter / meshAdoptionDisabled`。
- 真实 40 帧反证明确：即使 mesh reference 使用 predicted pose 计算质量，只要默认参与 alignment，仍会造成回归。第一版宽松门槛 `meshMinOverlap=0.20 / maxDrop=0.35` 时 `meshPatch=24`、`fusion eligible=20`、TSDF `30,035 / 55,118 faces`、PCA `28.333 x 18.408 x 12.842mm`；收紧到 `0.80 / 0.10` 后仍 `meshPatch=22`、`fusion eligible=29`；进一步 `0.90 / 0.0` 后仍 `meshPatch=18`、refined path 累计 `108.967mm`。
- 因此默认策略改为 `adoptMeshPatchReference=false`：mesh/TSDF reference 继续按 predicted pose 评估和记录质量，但通过门槛的候选也只记 `meshAdoptionDisabled` 并回落 point-map，不再直接影响主位姿。
- 最终非回归 smoke `stage120_mesh_candidate_diagnostic_0_78`：`meshCandidate=32`、`meshPatch=0`、`pointMapFallback=40`、`meshAdoptionDisabled=19`、`meshRejectQuality=9`、`meshRejectPointMapBetter=4`；V3 回到基线附近，`accepted=40`、`fusion eligible=31`、refined path 累计 `100.251mm`、TSDF `36,391 / 66,614 faces`、PCA `28.413 x 19.090 x 12.454mm`。
- 同段 legacy fresh compare `stage120_mesh_candidate_compare_legacy_0_78`：`FinalFusionFront.ply` 为 `17,740 / 33,326 faces`、PCA `28.902 x 23.239 x 13.230mm`，`ICP_SUMMARY successRate=91.67%`。V3 仍 faces 约 2x、Y 向偏窄，连续融合仍未通过。
- 结论：TSDF/mesh reference 的接口方向没错，但 mesh nearest patch 不是可直接默认的 reference。下一步 Stage 121 应转向真正 projective/map association reference，让 reference 的空间支持与当前帧视角、predicted pose 和有序帧结构对齐，而不是继续把 mesh patch 最近邻或 GICP 当作主解。

## 2026-05-16 Stage 121 guide-frame projective reference

- Stage 121 补齐了此前 `guideFrameAvailable` 只有 bool、没有实际 frame 数据的设计缺口：`ReferenceRequest` / `SurfaceMapReferenceRequest` 现在携带 `lastAcceptedFrame`，`BasicTrackingPipeline` 在 accepted commit 后保存上一帧 `SurfaceFrame` 轻量拷贝，并在下一帧 reference request 中传出。
- `TrackingFusionSurfaceMap` 新增 guide-frame projective reference candidate：用 `lastAcceptedFrame + lastAcceptedPose` 构建局部 reference map，再用当前 `frame + predictedPose` 做 pose-aware quality 评估。这个候选仍基于 `SurfaceFrame`，旧 `PointImage` / `RangeImage` 没有进入 V3 core。
- 默认启用 guide-frame adoption 后，真实 40 帧 smoke `stage121_guide_frame_reference_adopt_0_78` 退出码 0：`guideCandidate=22`、`guideFrameReference=21`、`meshPatch=0`、`pointMapFallback=19`；说明主链路已经不再 100% 依赖 raw point-map reference。
- 这一步有弱正向信号但远未通过连续融合验收：相比 Stage 120 point-map fallback，TSDF faces `66,614 -> 65,496`、refined path cumulative `100.251mm -> 98.994mm`，但 `maxStepTranslationMm` 升到 `11.841mm`，`fusion eligible` 从 `31` 降到 `30`，TSDF PCA 仍为 `28.523 x 19.137 x 12.605mm`，与同段 legacy `28.902 x 23.239 x 13.230mm` 仍有明显 Y 向差距和 faces 约 2x 问题。
- 结论：guide-frame projective reference 比 mesh patch 更可控，可以作为 Stage 122 的主线继续推进；但必须加 adoption 风险控制，尤其是限制大 step、跟踪 `initialFallback` 和 fusion eligibility 回退，不能把“上一帧局部 reference”误认为最终 map/projective reference。

## 2026-05-16 Stage 122 guide-frame adoption 风险控制

- `TrackingFusionSurfaceMap` 已把 guide-frame adoption 从“质量通过即可采用”升级为“质量 + 风险”双门槛：predicted pose 相对上一 accepted pose 的平移/旋转步长必须在阈值内；上一帧 fusion eligibility 必须为 eligible；连续 guide-frame reference 采用次数不能超过上限。这个 gate 只约束 reference adoption，不新增 ICP/GICP 候选。
- Contract 覆盖三类风险拒绝：大 pose step、上一帧 fusion skipped、连续采用超上限。第一次测试失败的原因是 fallback point-map 为空，修正测试后保留了“拒绝后必须能回退 point-map”的语义。
- 真实 40 帧 V3 smoke `D:\code\slam-refactor\dist\tracking-v3-smoke40\stage122_guide_risk_gate_0_78` 退出码 0：`guideCandidate=21`、`guideFrameReference=9`、`guideRejectPoseStep=5`、`guideRejectFusionRisk=6`、`guideRejectConsecutive=0`、`pointMapFallback=31`。
- Stage 122 相比 Stage 121 adoption 有明确风险收敛：guide adoption `21 -> 9`，refined path cumulative `98.994mm -> 94.431mm`，max step `11.841mm -> 7.542mm`，TSDF `35,799 / 65,545 faces`，PCA `28.529 x 19.140 x 12.596mm`。
- 同段 legacy fresh compare `D:\code\slam-refactor\dist\tracking-v3-smoke40\stage122_guide_risk_gate_legacy_0_78` 退出码 0：`FinalFusionFront.ply` 为 `16,835 vertices / 31,600 faces`，PCA `28.850 x 21.928 x 13.203mm`，`ICP_SUMMARY successRate=81.08%`。
- 结论：Stage 122 没有让连续融合通过，但它把 guide-frame 局部 reference 的漂移风险压住了，属于可保留的 adoption gate。V3 仍然 faces 约 2x、PCA Y 向低于 legacy，下一步不能再调 guide 阈值，应推进真正的 map/projective reference 语义：让 reference 不只是上一帧局部 surface，而是带地图一致性的 projective association。

## 2026-05-16 Stage 123 map-projective reference 反证

- 已在 `TrackingFusionSurfaceMap` 内新增多帧 map-projective reference cache：每次 map update 后从当前 `SurfaceFrame + pose` 抽取 map-space point snapshot，history 中优先使用通过 TSDF fusion eligibility 的帧构建 reference。这个数据流仍然基于 `SurfaceFrame` / `SurfaceMap`，没有把旧 `PointImage` / `RangeImage` 推回 V3 core，也没有新增 ICP/GICP registration 候选。
- 第一版把 map-projective reference 放在 guide-frame 之前默认采用，40 帧 smoke `stage123_map_projective_reference_0_78` 退出码 0，但出现明确回归：`mapProjectiveReference=19`，refined path cumulative `100.611mm`，fusion eligible `23/40`，TSDF `28,876 / 52,841 faces`，PCA `27.701 x 17.107 x 12.293mm`。Y 向比 Stage 122 更窄。
- 第二版改为先保留 Stage 122 guide-frame 风险门槛，guide 不采用时再尝试 map-projective；`stage123_map_projective_after_guide_0_78` 仍回归：`mapProjectiveReference=11`，fusion eligible `23/40`，TSDF `28,783 / 52,655 faces`，PCA `27.654 x 17.115 x 12.325mm`。
- 最终安全策略改为 `adoptMapProjectiveReference=false`：map-projective 保留候选构建、quality 评估和摘要字段，但默认只诊断不进入 alignment。非回归 smoke `stage123_map_projective_diagnostic_0_78` 退出码 0：`mapProjectiveCandidate=12`、`mapProjectiveReference=0`、`mapProjectiveAdoptionDisabled=5`、`guideFrameReference=9`、`pointMapFallback=31`，refined path cumulative `94.431mm`、TSDF `35,802 / 65,545 faces`、PCA `28.530 x 19.140 x 12.596mm`，回到 Stage 122 水平。
- 同段 legacy fresh compare `stage123_map_projective_diagnostic_legacy_0_78` 退出码 0：`FinalFusionFront.ply` 为 `17,708 / 33,214 faces`，PCA `28.911 x 23.193 x 13.195mm`，`ICP_SUMMARY successRate=86.11%`。V3 仍未通过连续融合：faces 约 2x，PCA Y 明显低于 legacy。
- 结论：多帧 map-projective reference 的接口和诊断有价值，但“局部 pose-aware overlap 高”仍不足以作为默认采用条件；它会把后续 fusion eligibility 压窄并造成 Y 向回归。下一步应该有选择性回看旧链路 `rayCast/reference/fusion admission` 的原理，提取 map-to-frame reference 的稳定性语义和采用门槛，而不是继续盲目启用新的 reference candidate。

## 2026-05-16 Stage 124 旧链路 reference / raycast / fusion admission 原理回看

- 用户补充原则已固化：当 V3 在同类问题上频繁失败时，可以回看旧链路原理并有选择性借鉴；借鉴的是算法语义和门槛，不是把旧 worker/manager、`PointImage` 或 `RangeImage` 重新变成 V3 core。
- 旧链路的 reference 本质不是 raw point-map 最近邻，也不是多帧点云快照。`TeethSLAM::rayCast()` 会基于当前 view pose 从 TSDF 体中沿每个像素射线找正负零交叉，输出当前视角下的 `referFrame`。这更接近“view-pose TSDF raycast reference”，而不是 V3 当前 `PointCloudSurfaceMap::buildReference()` 的 map-space nearest 查询。
- `_projectGuid` 的作用不是替代地图 reference，而是给 raycast 限定每个像素附近的深度搜索窗口：有 guide 时 `raycast_teeth()` 在该像素 guide 深度前后 `guildDis * timestep` 内搜索；无 guide 才退到 `viewBox` 全深度。V3 的 guide-frame / map-projective 候选目前把 guide 当成 reference 点集本身，缺少“guide 只约束 ray marching search window”的语义。
- 旧链路有硬 reference validity gate：`referFrame.count_vaildNum() < _icpLimitNum` 时直接进入特征拼接 / ReLOC 路径，不让少量 reference 点继续误导 ICP。V3 现在主要依赖 overlap / validCount 的局部门槛，但没有把 TSDF raycast valid count 作为主 reference 是否可用的硬 gate。
- 融合 admission 与 tracking accept 是两套语义。旧链路在 tracking success 后更新 `_rtRecord`、`_projectGuid`、`_framePre`、`_theLastFrame`；但是否真正融合进 TSDF 由 `FusionDataTeeth::_isNeed` 决定，并且 `_isNeed=false` 的帧可能只在非 resume 模式下通过 `get_space_contribution()` 复活。
- 旧链路记录全局优化 / RangeImage 历史时只记录 `_isNeed=true` 且实际进 TSDF 的帧。V3 Stage 114 之后已有 fusion eligibility gate，但 reference/history 仍混用了 point-map accepted history 和 TSDF fusion history；下一步 reference 要明确区分“tracking history”和“fusion/raycast history”。
- 旧链路 fusion 前的清洗顺序是：先 `deletePointsOfOutDepth()`，可选 range/volume/scan-range 过滤，再做帧间 inconsistent-depth 删除和 raycast weight reduce，最后才 `fusion_one_frame_speckle_parallel_teeth()`。V3 已把深度范围和一致性过滤迁进 `LegacyOctreeTsdfBackend` adapter，但 reference 侧尚未使用 TSDF raycast 输出。
- 当前 Stage 124 结论：V3 接下来不应继续堆 ICP/GICP 或点云 reference 候选，而应先把旧链路的“当前视角 TSDF raycast reference + guide search window + reference valid hard gate + fusion-history gating”抽成 adapter 诊断候选。该候选可以借用旧 `PointImage` / `FusionAttach::raycast_teeth()`，但只能藏在 `LegacyOctreeTsdfBackend` 或独立 `TsdfRaycastReferenceProvider` adapter 内，V3 pipeline 对外仍只看 `SurfaceMapReferenceResult` / `ReferenceQuality`。

## 2026-05-16 Stage 126 固定目录 legacy pose 对比

- 固定输出目录已收敛为 `dist/tracking-v3-smoke40/current_v3` 与 `dist/tracking-v3-smoke40/legacy_compare`；后续 smoke 应清空并复用这两个目录，不再创建 stage/datetime 目录。
- 旧链路 `30..70 step=2` fresh compare 已生成 `FinalFusionFront.ply`，并通过 `LEGACY_FRAME_POSE` 记录 accepted pose；本轮旧链路只记录 19 个 accepted pose，frame 20/21 tracking 失败。
- `PoseComparison_30_70.csv` 显示 V3 refined pose count 为 21，legacy accepted pose count 为 19；V3 refined path 为 `50.394mm`，legacy logged accepted path 为 `26.874mm`；19 个共同帧平均平移差 `6.832mm`，最大平移差 `15.574mm`。
- 当前 `current_v3` 点云未融合的问题不能再解释为 PLY 导出口径差异。证据表明 V3 后半段 pose/reference 链路已经明显偏离 legacy，下一步应优先查 V3 reference 采用、TSDF raycast quality/guide window 与 pose validator 的耦合，而不是继续调整 mesh 输出名称或点云统计。

## 2026-05-17 Stage 126 reference diagnostics

- `legacy_compare` 应视为同段参考答案，不应在每次 V3 诊断增强后重复运行；除非旧链路代码、数据段、配置或对比口径变化，否则复用固定目录即可。
- `TrackingV3ReferenceDiagnostics.csv` 已把每帧 reference 决策拆开：本轮 `30..70 step=2` 中最终 reference 为 `guideFrame=6 / pointMap=15`，TSDF raycast 为 `candidate=12 / adopted=0`。
- TSDF raycast 未进入主链路的逐帧原因已可解释：`qualityRejected=4`、`pointMapBetter=5`、`adoptionDisabled=2`、`candidateFailed=1`。这说明下一步不应盲目打开 `adoptTsdfRaycastReference`，而应先修正 raycast guide search window / quality gate 与 point-map 对比口径。
- 用户确认的现象应表述为“`current_v3` 肉眼明显没有融合”；与 legacy 的 pose/mesh 数值差异是我们为定位该现象采集的证据，不能把两者混成用户原话。

## 2026-05-17 Stage 129 pose / reference CSV 对齐

- 本轮只读对齐固定目录下的三份诊断：`current_v3/TrackingV3ReferenceDiagnostics.csv` 21 行、`current_v3/TrackingV3PoseDiagnostics.csv` 21 行、`legacy_compare/PoseComparison_30_70.csv` 19 行。
- 当前固定目录的 `PoseComparison_30_70.csv` 以当前文件为准：legacy accepted pose 覆盖 frameId `1-17,20-21`，缺少 frameId `18-19`；这与早先进度里“20/21 缺失”的描述不一致，后续分析以当前 CSV 为准。
- 第一处非零差异在 frame 2：legacy pose 已移动 `2.096mm`，但 V3 refined pose 仍停在原点；此时 V3 选中 `guideFrame`，TSDF raycast 有 `valid=1580 / overlap=0.731`，但被 `pointMapBetter` 拦住，point-map / guide quality 为 `valid=2158 / overlap=0.999`。
- 第一处实质分叉在 frame 3：translation delta 从 `2.096mm` 跳到 `7.055mm`。V3 refined pose 为 `(0.745, 4.186, 0.356)`，legacy pose 为 `(-0.820, -2.611, -0.702)`，Y 方向已经相反；V3 选中 `pointMap`，TSDF raycast 仍被 `pointMapBetter` 拦住，guide 被 `riskRejected`。
- frame 4-6 仍处在早期分叉带：delta 维持 `5.883-6.933mm`；frame 5 选中 `guideFrame`，TSDF raycast 通过质量门槛但 `adoptionDisabled`，说明“TSDF 候选可用但未采用”和“point-map/guide 高 overlap”同时存在。
- frame 7-12 delta 回落到 `1.648-4.823mm`，但 reference 仍主要是 `pointMap` 或局部 `guideFrame`，TSDF raycast 多数 `notEvaluated` 或 `pointMapBetter`，没有进入 view-pose TSDF reference 主链路。
- 第二次扩大从 frame 13/14 开始：frame 13 delta 回到 `5.031mm`，frame 14 跳到 `10.260mm`，随后 frame 15-17 继续扩大到 `11.144 / 13.032 / 13.925mm`。frame 14 的 V3 overlap 降到 `0.678`、corr 降到 `375`，但仍 accepted；frame 14 选中 `guideFrame`，TSDF raycast 为 `adoptionDisabled`。
- frame 18/19 没有 legacy comparison，且在 V3 fusion eligibility 中被跳过；这两帧 V3 residual 分别为 `1.235 / 0.939`，frame 18 overlap 只有 `0.739`，reference 为 `pointMap`，TSDF raycast 为 `qualityRejected`，map-projective 为 `pointMapBetter`。
- V3 fusion eligibility 当前为 `eligibleFrames=1;3-17;20-21`、`skippedFrames=2;18-19`。因此 Stage 129 不能把“pose 分叉”完全归因于 fusion skipped：早期实质分叉 frame 3 仍是 fusion eligible。
- 当前根因假设应分两段看：早期 frame 2/3 是 reference/pose 初始化方向已经偏离；后期 frame 13/14 是低 corr / 低 overlap 下继续 accepted，并且局部 guide / point-map reference 没有把位姿拉回 TSDF view-pose reference。下一步 Stage 130 应优先检查 TSDF raycast guide/search-window 语义和 `pointMapBetter` 对比口径，而不是新增 registration 候选。

## 2026-05-17 Stage 130 TSDF raycast guide/search-window 语义

- 已只读检查 `TrackingFusionSurfaceMap::buildReference()`、`LegacyOctreeTsdfBackend::buildReference()`、`FusionAttach::raycast_teeth()`、`TeethSLAM::rayCast()`、`get_projectguid_thread()` 和旧 tracking 主循环中的 `_projectGuid` 更新位置；本阶段不改 C++ 算法代码。
- 旧链路语义确认：`TeethSLAM::rayCast()` 将 `_projectGuid` 作为 `FusionAttach::raycast_teeth()` 的 guide 输入，输出写入新的 `_dataForTrack._referFrame`。在 `FusionAttach` 内，`ifGuide=true` 时每个像素用 `guideFrame[pixel].norm()` 设置 `timeBegin/timeEnd = Dis +/- guildDis * timestep`；`ifGuide=false` 时才用 `viewBox` 做全深度 ray marching。因此 `_projectGuid` 是每像素深度搜索窗口，不是最终 reference 点集。
- 旧 `_projectGuid` 的来源也不是 raw 上一帧本身：tracking 成功后调用 `get_projectguid_thread(_rtTwoFrame, *pCurrentFrameCloud, referFrame, _projectGuid)`，把当次 TSDF raycast 产生的 `referFrame` 投影到当前帧像素网格，供下一次 raycast 限定搜索窗口。
- V3 的 TSDF raycast adapter 内部没有把 guide 当最终 reference：`LegacyOctreeTsdfBackend::buildReference()` 用 `populateProjectedGuideFrame()` 构造 guide，随后把 `resultFrame` 清零并调用旧 `raycast_teeth()`；最终 snapshot 来自 `resultFrame` 的 TSDF 零交叉结果，再通过 `raycastReferenceMap.buildReference()` 转回 V3 `SurfaceMapReferenceResult`。
- 关键差异在 guide 来源：V3 `populateProjectedGuideFrame()` 当前用 `lastAcceptedFrame + lastAcceptedPose + predictedPose` 投影 raw accepted frame，旧链路则用上一轮 TSDF raycast `referFrame` 投影生成 `_projectGuid`。因此 V3 的 TSDF raycast guide 仍是“上一 accepted surface 的投影”，还不是旧链路等价的“上一 raycast reference 的投影”。
- 另一个问题在候选层，而不是 TSDF adapter 层：V3 的 `guideFrameReference` / `mapProjectiveReference` 会把上一帧或多帧 point snapshot 作为实际 alignment reference；当前固定段最终 `guideFrame=6 / pointMap=15`，说明主链路仍在使用实体 point-map/guide reference。TSDF raycast 没有被采用，是因为 quality / `pointMapBetter` / adoption gate 之后回落到这些候选。
- `pointMapBetter` 当前口径不可比：`PointCloudSurfaceMap::buildReference()` 用当前帧按 predicted pose 投到 map 后做 3mm nearest 查询。raw point-map 是累计 accepted 点云，overlap 很容易接近 `1.0`；TSDF raycast 是当前视角零交叉 reference，overlap 常在 `0.7-0.8`，但这并不等价于“比 raw point-map 差”。frame 2/3 的 TSDF raycast `valid=1580/2264` 且 overlap `0.731/0.740`，仍因 point-map overlap `0.999/1.000` 被 `pointMapBetter` 拦住，属于 Stage 131 必须修正的比较口径。
- hard gate 还没有对齐旧链路：`LegacyOctreeTsdfBackendOptions::minRaycastReferenceValidCount` 默认只有 `1`，`TrackingFusionReferenceOptions::minTsdfRaycastReferenceValidCount` 默认 `64`，而旧链路在进入 particle/ICP 前用 `referFrame.count_vaildNum() < _icpLimitNum` 触发 ReLOC/feature path。Stage 131 应把 TSDF raycast reference valid hard gate 提升为 adoption 前置条件，并避免低 valid TSDF 或高 overlap raw point-map 继续误导主链路。
- Stage 131 建议顺序：先补/修诊断以区分 TSDF raycast guide 点数、raycast valid 点数、quality overlap 和 point-map overlap；再修 `pointMapBetter` 的可比口径；最后只在受控开关下试 TSDF adoption。仍不应改 ReLOC 内部、不引入 ICP/GICP 新候选、不默认打开 `adoptTsdfRaycastReference`。

## 2026-05-17 Stage 131 raw source-valid split / point-map compare opt-in

- 已在代码侧补齐 `ReferenceQuality.sourceValidCount`，把 TSDF raw 支撑数和后续 matched valid 分开记录；`LegacyOctreeTsdfBackend::buildReference()` 现在把 raw TSDF raycast 支撑写入 `sourceValidCount`，`TrackingFusionSurfaceMap::tsdfRaycastReferencePassesQualityGate()` 先按 raw support gate 判定，再在需要时才做 point-map 对比。
- `SlamSample/SlamSample.cpp` 已把 `fusion.fusionLimitNum` 写入 `LegacyOctreeTsdfBackendOptions::minRaycastReferenceValidCount`，并把 `TrackingV3ReferenceDiagnostics.csv` 增加 `tsdfRaycastSourceValid`；当前 smoke 还显式关闭 TSDF point-map overlap compare 的缓存复用，避免未启用比较时误把 point-map 结果带回 TSDF 候选。
- 取证结果显示 raw support 与 matched valid 已经分离：frame 2 为 `tsdfRaycastValid=1580 / tsdfRaycastSourceValid=17805`，frame 3 为 `2264 / 10681`。这说明 TSDF raycast 的“可用性”不能再只看 matched valid，必须同时看 raw support。
- 本轮 `current_v3` 固定输出的 `TRACKING_V3_REFERENCE_SUMMARY` 为 `guideFrameReference=6 / pointMapFallback=15 / tsdfRaycastCandidate=12 / tsdfRaycastReference=0 / tsdfRaycastAdoptionDisabled=7`，`TRACKING_V3_FUSION_ELIGIBILITY_SUMMARY` 为 `eligible=18 / skipped=3`，`TRACKING_V3_POSE_PATH_SUMMARY kind=refined` 为 `poses=21 / cumulativeTranslationMm=50.394 / maxStepTranslationMm=5.868`。
- `TrackingV3OctreeTsdfFusionMesh.ply` 为 `19127 vertices / 34870 faces / pcaBBoxMm=25.721x15.271x9.472`；`TrackingV3PointCloudSurfaceMap.ply` 为 `2242311 vertices / 0 faces / pcaBBoxMm=25.796x20.389x10.141`。固定 `legacy_compare` 仍保留 `legacyLoggedPathMm=28.442 / commonAverageTranslationDeltaMm=6.939 / commonMaxTranslationDeltaMm=15.774`。
- 这次 smoke 说明 TSDF raycast 的 raw gate 和 compare 口径已经更可信，但 V3 主链路仍主要落在 guide / pointMap fallback，`tsdfRaycastReference` 仍为 0，因此 Stage 132 的验收条件没有通过。

## 2026-05-17 原始链路闭环复盘：我们输在哪一环

- 原始链路真正闭环的是 `TeethSLAM::rayCast()` + `get_projectguid_thread()` + `FusionAttach::raycast_teeth()`：`rayCast()` 先把 TSDF 视角参考写进 `_dataForTrack._referFrame`，而 `FusionAttach::raycast_teeth()` 里的 guide 只是 `timeBegin/timeEnd = guideDepth +/- guildDis * timestep` 的 ray marching 窗口，不是最终 reference 点集；tracking 成功后，`get_projectguid_thread(_rtTwoFrame, *pCurrentFrameCloud, referFrame, _projectGuid)` 再把这次 TSDF raycast 的 `referFrame` 投影成下一帧的 guide。
- 旧链路把 tracking accept 和 TSDF fusion admission 分开：tracking 成功后会更新 `_rtRecord`、`_framePre`、`_theLastFrame`、`_projectGuid`，但真正是否进 TSDF 由 `FusionDataTeeth::_isNeed` 决定；`FusionTrackWorker::DoFusionSuccess()` 只记录 `_isNeed=true` 的帧，而 `fusion()` 里 `_isNeed=false` 还可以在非 resume 模式下被 `get_space_contribution()` 复活。
- V3 现在缺的不是“再加一个 registration 候选”，而是把这条 feedback loop 真正复原到 adapter 层：`BasicTrackingPipeline` 传给 reference 的是 `lastAcceptedFrame / lastAcceptedPose`，`TrackingFusionSurfaceMap::buildGuideFrameReference()` 也只是用 raw accepted frame 做局部 projective reference；`TrackingFusionSurfaceMap::buildReference()` 里 TSDF raycast 还要和 guide、map-projective、point-map 竞争，且 `pointMapBetter` 用 raw point-map overlap 去压 TSDF raycast，语义上已经偏离原始闭环。
- 结论：我们主要输在“reference grounding 的反馈环没接回去”这一环，而不是单纯缺一个更强的 ICP/GICP。下一步应该是有目的地恢复 `raycast reference history -> guide window -> next raycast` 的 adapter 状态，再谈 adoption，而不是继续堆新候选。

## 2026-05-18 Stage 134 raycast feedback loop 修正结论

- 旧链路的 `_projectGuid` 还有一个关键细节：`get_projectguid_thread()` 先把当前帧 `mapCurr` 的点写入 `projectGuid`，再把上一轮 TSDF raycast `referFrame` 投影到当前像素并只填补空洞。V3 最初把 guide 清零后只写历史投影点，导致后续 `raycast_teeth(ifGuide=true)` 只有很少像素有搜索窗口。
- 修正后 `LegacyOctreeTsdfBackend` 的 raycast guide 点数恢复到完整窗口量级：本轮固定段 `raycastRefGuidePoints=6562`，而修正前同类运行只有几十级；`raycastRefGuideHistory=10 / raycastRefGuideLastAccepted=1` 说明 history path 已实际接回 adapter。
- `pointMapBetter` 偏置已被压住：本轮 `tsdfRaycastRejectPointMapBetter=0`、`tsdfRaycastRejectQuality=0`，说明 TSDF raycast 不再因为 raw point-map 高 overlap 被提前压掉。
- 但这一步没有让连续融合直接通过。V3 refined path 仍为 `50.394mm`，V3 TSDF mesh 仍为 `19128 vertices / 34870 faces / PCA 25.721 x 15.273 x 9.473mm`，固定 legacy mesh 为 `14159 vertices / PCA 28.45 x 19.37 x 10.82mm`。
- 新诊断揭示后续瓶颈：TSDF raycast 成功帧只有 frame 2/3/4，`sourceValid=16968 / 9080 / 5616`；frame 5/9/10/14 仍有 raw support 但低于 `fusionLimitNum=3000`，分别为 `2320 / 792 / 711 / 361`；frame 18-21 已为 `0`。
- 因此不能把下一步简化为“降低 `fusionLimitNum` 或默认打开 `adoptTsdfRaycastReference`”。降低硬门槛最多会让 frame 5 这种弱候选进入质量评估，后半段 raw support 已经基本耗尽，主因仍然是 pose/reference 反馈链没有把位姿拉回正确 TSDF view。
- 当前可证明的收益是诊断和语义回正：V3 adapter 已更接近旧 `referFrame -> projectGuid -> next raycast` 闭环，下一步应做受控 hard-gate/fallback 实验，并同时检查 pose 分叉对 raycast raw support 的影响。

## 2026-05-18 Stage 135 adopt500 受控反证

- 本轮在固定 `current_v3` 目录做 V3 only 受控实验，未刷新 `legacy_compare`。实验配置只用于验证，不应默认化：`adoptTsdfRaycastReference=true`、`minTsdfRaycastReferenceValidCount=500`、`legacyOctreeTsdf.minRaycastReferenceValidCount=500`、`minTsdfRaycastReferenceOverlap=0.45`、`maxTsdfRaycastReferenceOverlapDropFromPointMap=-1.0`。
- 结果证明“降低 hard gate 并打开 TSDF raycast adoption”不是当前正确方向：TSDF raycast adoption 确实从 0 增到 4，但 refined path 从 Stage 134 的 `50.394mm` 恶化到 `62.771mm`，max step 增到 `7.193mm`。
- 最新 reference 选择为 `pointMap=16 / tsdfRaycast=4 / guideFrame=1`；TSDF decision 为 `adopted=4 / lowSourceSupport=5 / notEvaluated=12`，adopted 帧为 `2,3,4,14`。frame 14 的 residual `1.648`、overlap `0.385`、corr `213`，说明弱质量 TSDF reference 进入 alignment 后会放大 pose 问题。
- TSDF mesh 也同步回归：`TrackingV3OctreeTsdfFusionMesh.ply` 为 `29,876 vertices / 54,967 faces / PCA 25.688 x 15.149 x 10.747mm`，相比 Stage 134 的 `19,128 / 34,870 / PCA 25.721 x 15.273 x 9.473mm` 更厚、更密，并没有向 fixed legacy `14,159 / 26,399 / PCA 28.448 x 19.372 x 10.818mm` 收敛。
- 结论：Stage 135 是负向实验。后续应保持默认 adoption 关闭，把重点转回 reference source arbitration / pose validator / legacy pose update 语义对齐；不能简单靠 lowering gate 或默认采用 TSDF raycast reference 解决连续融合问题。

## 2026-05-18 Stage 137 legacy world RT reference

- 用户要求把旧链路逐输入帧 world RT 作为 Tracking V3 pose grounding 的参考答案。该要求改变了 `legacy_compare` 的导出口径，因此允许刷新固定 `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`。
- 已确认旧链路的参考 pose 应取自 tracking / ReLOC 成功后写入 `_volumeFront->_rtRecord` 的 world RT；这也是随后传给 fusion worker 的 `ReturnDataFusionTeeth::_currentFramRT`。因此该 RT 比中间 `_rtTwoFrame` 更适合作为 V3 对齐参考答案。
- 新导出 `LegacyWorldPoseDiagnostics.csv` 按输入帧列出 `frameId`、`sourceIndex`、完整 `tx/ty/tz + r00..r22 + m00..m33`、`rtRecordIndex`、逐步长和累计路径；`LegacyFramePoseDiagnostics.csv` 保持 accepted-only 兼容口径。
- 本轮 `30..70 step=2` legacy fresh run 输入 21 帧，记录 20 个 accepted world RT，frameId `13` / sourceIndex `54` 没有 accepted world pose；`LegacyWorldPoseSummary.json` 给出 `cumulativeTranslationMm=28.898`、`maxStepTranslationMm=4.229`。这说明 legacy 参考答案应按 `hasWorldPose=1` 的帧使用，不能把 failed input frame 强行当作有 RT 的参考帧。
- 本轮 legacy mesh `FinalFusionFront.ply` 为 `14,414 vertices / 26,895 faces / PCA 28.503 x 19.308 x 10.716mm`。与旧固定结果略有数值漂移，但仍是连续融合参考输出；后续 V3 pose comparison 应优先对齐 `LegacyWorldPoseDiagnostics.csv` 而不是只依赖旧的 `PoseComparison_30_70.csv`。

## 2026-05-18 Stage 138 V3 vs legacy world RT full compare

- 这次对照先把“标准答案”数学上验了一遍：`LegacyWorldPoseDiagnostics.csv` 里的 accepted world RT 全部满足刚体矩阵性质，`max ||R R^T - I||_inf ≈ 1.0e-9`、`max |det(R)-1| ≈ 9.7e-10`，累计路径也能按 CSV 逐步长复算到 `28.89811905988959mm`；缺失帧仍只有 `frameId=13 / sourceIndex=54`。
- 为了能做完整 RT 对照，`TrackingV3PoseDiagnostics.csv` 已补出 `initialR00..initialR22` 与 `refinedR00..refinedR22`，并生成 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\V3VsLegacyWorldPoseComparison_30_70.csv`。
- 全部 20 个 legacy accepted world pose 对比后，V3 refined pose 的平均平移差为 `7.604206mm`，平均旋转差为 `8.931822deg`；最大平移差出现在 `frameId=19`，为 `15.621239mm`，最大旋转差出现在 `frameId=21`，为 `24.963556deg`。
- 如果只看更像 V3 accepted 的前段共 16 帧（`frame 1-17` 排除 `13`），平均平移差仍有 `6.065844mm`，说明问题不是最后几帧才冒出来，而是 frame 2/3 就已经开始偏。
- 第一处非零差异仍然是 `frameId=2`：legacy 已经移动 `2.096mm`，但 V3 refined 仍停在原点；`frameId=3` 则出现首个实质分叉，V3 从 `guideFrame` / `pointMap` 路径开始把 Y 方向拉到和 legacy 相反的方向。
- 当前高误差尾段对应的 V3 reference 仍主要落在 `pointMap` fallback，`tsdfRaycastDecision` 不是 `pointMapBetter` 就是 `lowSourceSupport`。这说明现在的主要问题已经不是“legacy RT 是否能当参考”，而是 V3 的 early pose / reference arbitration 没有把完整 RT 链路接回去。

## 2026-05-18 Stage 139 grounded PCL/GICP fallback

- 根因一：`PriorPoseFineAlignerOptions::fallbackToInitialPoseOnLargeUpdate=true` 时，内部 ICP 更新量超过 `maxPoseUpdateTranslationMm=8` 后会在 initial pose 几何支持足够时返回 `pose=initialPose`、`poseUpdate=0`、`stable=true`。这直接解释了 Stage 138 的 frame 2：legacy 已移动约 `2.096mm`，而 V3 refined 仍停在原点。
- 根因二：`SequentialSurfacePoseProvider` 原先在 motion prior estimate 阶段就更新 previous-frame 状态，而不是等 pipeline commit 后用 accepted refined pose 更新。这会让后续 prior 历史基于未精配准的 initial pose，放大 early pose/reference 分叉。
- 已修正：motion prior / pose provider 增加 `notifyFrameAccepted(frame, pose)` commit hook，`BasicTrackingPipeline` 只在 accepted commit 后通知 prior；`PriorPoseFineAligner` 不再默认 large-update initial fallback。
- PCL/GICP 不是作为新算法“碰运气”全局启用，而是作为已有诊断候选的受控 fallback：只有内部 ICP 自身越过 large-update 边界、PCL/GICP 候选通过 residual / update / overlap / corr gate，且当前 reference 声明支持 large-update recovery 时才可采用。raw point-map fallback 不允许触发这条 recovery，以免后段漂移被 GICP 接上。
- 为此 `ReferenceResult` 新增 `supportsLargeUpdateRecovery`，`TrackingFusionSurfaceMap` 只在 mesh / TSDF raycast / guide-frame / map-projective 这类 grounded reference 被实际选中时置 true；point-map fallback 保持 false。`AlignmentRequest` 同步携带 last accepted pose，后续仍可继续收紧局部步长语义。
- 最新标准配置 smoke（`SlamSample/algPara.json`，未刷新 legacy）显示 early pose 明显改善：frame 2 的 V3 refined pose `(-0.720,-1.353,-1.249)` 与 legacy `(-0.84,-1.46,-1.25)` 平移差约 `0.16mm`、旋转差约 `0.16deg`；frame 3 平移差约 `1.68mm`，已经不再是 Stage 138 的反向 Y 大分叉。
- 但 Stage 139 尚未完成：frame 14 后 guide/point-map reference 仍无法把姿态拉回 legacy，frame 18-21 对 legacy 的平移差扩大到约 `22.30 / 29.18 / 28.72 / 28.51mm`。最新 run 为 `accepted=18 / rejected=3`，refined path `51.049mm`，仍显著高于 legacy `28.898mm`。
- 最新点云已写入固定 `current_v3`：`TrackingV3PointCloudSurfaceMap.ply` 为 `1,904,469` vertices / PCA `26.167 x 19.057 x 9.618mm`；`TrackingV3OctreeTsdfFusionMesh.ply` 为 `16,480` vertices / `30,592` faces / PCA `27.195 x 15.833 x 10.487mm`。这比 collapse 版本更可看，但还不是连续融合达标证据。
- 下一步不应回退到全局采用 PCL/GICP，也不应默认打开 TSDF adoption；应继续查 frame 14-18 的 reference grounding：guide/map-projective 因 pose-step gate 被拒后，raw point-map fallback 继续给出高 overlap，导致后段 path 被拉长。

## 2026-05-19 Stage 139 0..400 扩展段 smoke

- 按用户要求把真实数据段扩大为 `startIdx=0 / endIdx=400 / step=2`，共输入 201 帧；当前 `SlamSample` 默认 `pauseIdx=1060`，大于本轮输入帧数，因此没有触发 Pause。本轮没有修改 C++ 算法代码。
- 由于数据段变化，允许刷新固定 `legacy_compare`。legacy 旧链路输出 `FinalFusionFront.ply`：`106,118 vertices / 202,666 faces / PCA 69.724 x 54.299 x 29.838mm`；`LegacyWorldPoseDiagnostics.csv` 为 `rows=201 / poses=176 / missing=25 / cumulativeTranslationMm=330.688 / maxStepTranslationMm=8.069`。
- 同段 V3 输出 `TrackingV3OctreeTsdfFusionMesh.ply`：`53,384 vertices / 99,444 faces / PCA 38.253 x 25.295 x 18.471mm`；runtime 为 `processed=201 / historySize=45 / accepted=45 / rejected=156`，TSDF fusion 为 `eligible=40 / integrated=40`。
- 扩展段反证了“40 帧接近即可说明长段已达标”：V3 长段只保住约 45 个 accepted frame，TSDF 只融合 40 帧；legacy 同段有 176 个 accepted world RT，最终 mesh 尺寸也明显更完整。
- V3 长段主因仍是 reference grounding / pose validation 链路：`pointMapFallback=181 / guideFrameReference=20 / tsdfRaycastReference=0`；TSDF raycast 为 `candidate=159`，但 `lowSourceSupport=143 / qualityRejected=12 / pointMapBetter=4`。guide 候选大量被 `riskRejected=112`，说明后续要查的是长段 reference/history 如何恢复，而不是全局打开 GICP 或 TSDF adoption。

## 2026-05-19 Stage 139 0..400 逐帧对齐表

- `TrackingV3PoseDiagnostics.csv` 必须同时输出 refined pose 与 `frameSummaryAccepted`，否则会把被 validator/ReLOC 拒绝的临时 refined pose 误当作已提交轨迹。0..400 中 V3 refined rows 有 201，但真正 accepted/committed 只有 45。
- 最新对齐表 `V3VsLegacyWorldPoseAlignment_0_400.csv` 显示 common legacy world RT + V3 refined rows 为 `176`，其中 common accepted rows 只有 `38`；这说明当前差距不是“缺少点云导出”，而是 V3 history/reference 无法长期提交正确 pose。
- 首个相对平移误差 `>5mm` 的断点是 frame `6` / source `10`，此时 V3 已经 rejected、reference 为 `pointMap`、TSDF raycast `lowSourceSupport`、guide `riskRejected`。后续 `>10mm`、`>20mm`、`>30mm`、`>40mm`、`>50mm` 断点分别在 frame `20`、`31`、`123`、`176`、`197`，均不是 accepted row。
- 长段中 reference arbitration 的主形态是：TSDF raycast candidate 经常存在但 `sourceValid` 不足，guide 因上一帧 fusion eligibility / risk context 被拒，最终落回 raw point-map；raw point-map overlap 经常很高，但这些 frame 大多没有被 committed，不能形成旧链路那种连续 world RT。
- 当前最值得优先修改的 C++ 边界不是新增 ICP/GICP 候选，而是让 reference/validator 对“未提交临时 pose”和“可作为后续 grounded reference 的 accepted pose”做更明确区分，并改进 guide/map-projective 在长段被 fusion-risk gate 长期关闭后的恢复策略。

## 2026-05-19 Stage 139 reference-aware validator / map-projective rescue 反证

- 已让 `ValidationInput` 携带完整 `ReferenceResult`，使 `SurfacePoseValidator` 能区分 grounded reference 与 raw point-map fallback。新增的 ungrounded reference pose-update gate 默认关闭，只能通过 JSON 显式启用。
- 反证一：把 ungrounded gate 以 `maxUngroundedReferencePoseUpdateMm=2.5 / rad=0.20` 默认启用会过早打断 history，0..400 只剩 `accepted=6 / TSDF integrated=3 / mesh=4,900 vertices`，因此不能默认开启。
- 已新增 `allowMapProjectiveReferenceRescue` 受控开关：只有 guide 没有被采用时，才允许已通过质量门槛的 map-projective reference 接管，避免重现全局 map-projective 优先的负向实验。
- 反证二：`allowMapProjectiveReferenceRescue=true` 的 0..400 受控实验得到 `accepted=113 / TSDF integrated=107 / mapProjectiveReference=57 / pointMapFallback=45`，TSDF mesh 为 `109,334 vertices / 204,443 faces / PCA 52.196 x 25.214 x 22.627mm`；覆盖和稳定性均不如标准默认 run 的 `accepted=155 / integrated=148 / 144,669 vertices`，不能默认化。
- 当前固定 `current_v3` 已恢复为标准默认配置输出，并重新生成 `V3VsLegacyWorldPoseAlignment_0_400.csv` / `V3VsLegacyWorldPoseBreakpoints_0_400.md`。标准 run 仍为 `commonRows=176 / commonAcceptedRows=137 / avgRel=17.606mm / acceptedAvgRel=15.825mm / maxRel=42.725mm`，说明主要问题仍是 reference/pose 语义没有真正贴近 legacy world RT，而不是缺少可选 rescue 开关。
