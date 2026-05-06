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
