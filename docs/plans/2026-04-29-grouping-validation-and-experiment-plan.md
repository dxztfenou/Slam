# Grouping / Pair Selection 验证体系与实验计划

日期：2026-04-29

## 1. 背景

`2026-04-21-grouping-optimization-design.md` 已经记录了 DirectImpl grouping 参数透传、pair 诊断、`cap80`、`bandTopK=d70_all_d80_k5` 等实验过程。该文档已经较长，因此本文件单独沉淀“如何验证优化是否真的达成目标”。

核心判断：

- pair 不是越少越好。
- pair 也不是越多越好。
- 目标是让有效、独立、几何条件好的约束更多，让无效、重复、低重叠或错误约束更少。
- 最终是否提升精度，必须通过几何结果和稳定性共同验证。

## 2. 总体验证目标

分组与点对算法优化的目标定义为：

> 在不破坏全局约束图覆盖和 tracking 稳定性的前提下，提高有效约束质量，并最终让重建结果更接近高精度参考模型。

验收时不能只看 selected pair 数，也不能只看 solver `finalError`。

必须同时关注：

- 约束有效性：selected pair 中有多少变成 valid pair。
- 约束质量：valid weight、errPerWeight、valid group-pair 覆盖。
- 约束图结构：是否覆盖全局闭环，是否只集中在局部。
- 位姿变化合理性：pose delta 是否平滑，是否有异常大跳变。
- 运行稳定性：ICP/ReLOC 是否恶化，多轮运行方差是否变大。
- 几何精度：SLAM 输出 PLY 到高精度 reference PLY 的误差是否下降。

## 3. 三层验证框架

### A. 有高精度参考点云：真实精度验证

用户提供 4 个高精度设备采集的 reference PLY。例如：

```text
D:\Data\台扫模型260121_同一石膏模型旋转4次\台1\4475_4475-UpperJaw.ply
```

验证方式：

- 每个策略输出 `AftOptFront.ply`。
- 将 SLAM 输出与每个 reference PLY 做刚性 ICP 对齐。
- 统计 source-to-reference 和 reference-to-source 最近邻距离。
- 对比 mean、median、RMSE、p95、p99、max。
- 4 个 reference 下排名应基本一致，不能只在单个 reference 上变好。

当前已实现：

- `tools/compare_ply_to_reference.py`
- `tools/run_slam_experiments.ps1` 可在每轮实验后自动生成 `ply_compare.csv`
- `tools/generate_experiment_report.ps1` 可聚合 PLY 对比结果到 `report.md`

### B. 没有参考点云：内部一致性验证

该层必须纳入开发计划。它不是替代真实精度验证，而是在进入 A 层前筛掉明显不可靠的策略。

#### B1. group-pair 有效约束图

目标：

- 看约束是否覆盖关键闭环，而不是只集中在局部。
- 检查有效约束图是否连通。
- 检查是否存在 active group 没有任何有效约束。

当前已实现日志：

```text
PairDiagnostics group-pair coverage: selectedToValidGroupPairPct=..., validGroupCoverage=..., activeGroups=..., validConstraintGroups=..., isolatedActiveGroups=...
PairDiagnostics constraint graph: validEdges=..., components=..., largestComponentGroups=..., largestComponentPct=...
```

当前可用指标：

- `validGroupCoverage`
- `activeGroups`
- `validConstraintGroups`
- `isolatedActiveGroups`
- `validEdges`
- `components`
- `largestComponentPct`

后续应继续增强：

- 按距离桶统计有效边：例如 `0-40 / 40-60 / 60-80 / >80`。
- 统计 long-range valid edges 和 long-range valid weight。
- 统计每个 group 的 degree 分布，避免有效约束只集中在少数组。
- 如有 group 顺序语义，统计跨远距离 group index 的有效边，用于近似闭环覆盖。

#### B2. pair 质量统计

目标：

- 判断新增 pair 是否真的贡献 solver。
- 判断过滤策略是否误删高质量约束。

当前已实现或已有日志：

- `selectedPairs`
- `validPairs`
- `validRatio`
- `validWeight`
- `errPerWeight`
- `validGroupPairs`
- `noValidGroupPairs`
- valid / invalid distance distribution
- invalid-heavy group-pairs
- weight-heavy group-pairs
- dry-run droppedSelected / droppedValid / droppedValidWeight

后续应继续增强：

- 按 group-pair 输出或导出 top contributors。
- 按距离桶统计 validWeight 和 errPerWeight。
- 对每个策略输出 “validWeight per selectedPair”。
- 在汇总脚本里增加 pair 质量的均值、标准差、变异系数。

#### B3. 位姿调整合理性

目标：

- 判断全局优化是否只做合理平滑，还是出现异常局部拉飞。

当前已实现日志：

```text
TeethSLAM::global_optimization: PoseDeltaDiagnostics translationMm[...], rotationDeg[...], thresholds[...]
```

当前可用指标：

- translation delta：min / avg / p50 / p95 / p99 / max
- rotation delta：min / avg / p50 / p95 / p99 / max
- `trans>1mm / 5mm / 10mm`
- `rot>1deg / 5deg`

验收方向：

- p95/p99 不应异常升高。
- `trans>10mm` 或 `rot>5deg` 的帧数应非常少。
- 如果几何误差下降但 pose delta 出现大量大跳变，需要人工检查 mesh。

#### B4. 多轮稳定性统计

目标：

- 判断策略不是偶然好，也不是更容易触发 ReLOC/ICP 波动。

当前已实现：

- `tools/summarize_slam_logs.ps1`
- 支持 `-IncludeClass valid`
- 支持 `-SummaryByConfig`
- `tools/generate_experiment_report.ps1` 会输出 accepted samples by config。

当前可用指标：

- `finalError`
- `ICP successRate`
- `relocFailure`
- `RefusionMs`
- `PoseTransP95`
- `PoseRotP95`
- `ValidGroupCoverage`
- `GraphLargestPct`

后续应继续增强：

- 对每个策略输出标准差和方差。
- 输出 invalid / borderline 比例。
- 输出 finalError、PLY RMSE、ICP successRate 的稳定性排名。
- accepted 样本默认只用 `valid`，必要时单独列出 `borderline` 观察。

### C. 自动化工具与报告

当前已实现：

1. 自动实验 runner：

```text
tools/run_slam_experiments.ps1
```

能力：

- 依次运行 `no-cap / cap80 / bandTopK-d70`。
- 支持 `-Repeat`。
- 支持 `-ReferencePly`。
- 每轮归档 `log_*.log`、`AftOptFront.ply`、`AftOptBack.ply`、`Paused.ply`、`PausedBfOpt.ply`。
- 自动生成 `runs.csv`、`log_summary.md`、`log_summary.csv`、`log_summary_by_config_valid.md`、`report.md`。

2. 日志汇总脚本：

```text
tools/summarize_slam_logs.ps1
```

能力：

- 自动识别 `no-cap`、`cap80`、`cap70`、`bandTopK=...`。
- 自动标记 `valid / borderline / invalid`。
- 支持 class 过滤。
- 支持按策略聚合。
- 已解析新增内部诊断字段。

3. PLY 对比工具：

```text
tools/compare_ply_to_reference.py
```

能力：

- 读取 ASCII / binary PLY 顶点。
- 刚性 ICP 对齐。
- 最近邻误差统计。
- 支持多个 reference PLY。

4. Markdown 报告生成：

```text
tools/generate_experiment_report.ps1
```

能力：

- 生成 `report.md`。
- 包含 run inventory、日志汇总、accepted 样本聚合、PLY reference comparison、interpretation checklist。

## 4. 当前策略状态

| 策略 | 状态 | 当前结论 |
|------|------|----------|
| `no-cap` | baseline | 用于对照，不是最终策略 |
| `cap80` | off-by-default 实验开关 | 能低风险删除远距离低价值 pair，但未证明提升精度 |
| `cap70` | 压力测试 | 删除更多 pair，但有效约束损失变明显，暂不推进 |
| `bandTopK=d70_all_d80_k5` | off-by-default 实验开关 | 能删除更多冗余 pair，未证明 finalError 或 PLY 精度优于 baseline |
| 全局 top-k | 暂停 | dry-run 显示误伤大量 valid pair |
| 更激进 bandTopK | 暂停 | dry-run 显示 valid/weight 损失不可忽略 |

## 5. 推荐实验矩阵

固定策略：

```text
no-cap
cap80
bandTopK-d70
```

推荐运行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\run_slam_experiments.ps1 `
  -Build `
  -Repeat 3 `
  -Cases @('no-cap','cap80','bandTopK-d70') `
  -ReferencePly "ref1.ply" "ref2.ply" "ref3.ply" "ref4.ply"
```

如只先使用一个 reference：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\run_slam_experiments.ps1 `
  -Build `
  -Repeat 3 `
  -Cases @('no-cap','cap80','bandTopK-d70') `
  -ReferencePly "D:\Data\台扫模型260121_同一石膏模型旋转4次\台1\4475_4475-UpperJaw.ply"
```

## 6. 验收标准

一个策略只有同时满足以下条件，才可以说“可能提升优化精度”：

1. PLY 到 4 个高精度 reference 的 RMSE / p95 / p99 下降。
2. 下降在多个 reference 上一致，不是单个 reference 偶然变好。
3. `valid` 样本内结论成立，不能依赖 `invalid` 或强 `borderline` 样本。
4. `ICP successRate` 不下降，`relocFailure` 不明显升高。
5. `validWeight` 不明显下降，`validGroupCoverage` 不下降。
6. 有效约束图保持连通，`components=1`，`largestComponentPct` 接近 `100%`。
7. pose delta p95/p99 不异常升高，大跳变帧数不增加。

如果只满足 pair 数减少，但 PLY 误差没有下降，则只能称为：

```text
计算成本下降 / 无效约束减少 / 潜在降噪
```

不能称为：

```text
优化精度提升
```

## 7. 后续开发计划

### Phase V1：内部一致性补强

状态：部分完成。

已完成：

- group-pair coverage 日志。
- constraint graph 连通性日志。
- pose delta 分布日志。
- 日志汇总脚本解析新增字段。

待完成：

- 距离桶级别的 valid edges / validWeight / errPerWeight。
- long-range valid constraints 统计。
- 按策略聚合时输出标准差 / 方差 / invalid rate。

### Phase V2：高精度 reference 批量实验

状态：工具已就绪，等待完整 4 个 reference PLY 路径。

待执行：

- `no-cap / cap80 / bandTopK-d70` 各至少 3 轮。
- 每轮归档 PLY 和日志。
- 生成 `report.md`。
- 对 `valid` 样本做策略排名。

### Phase V3：人工 mesh 审核

状态：未开始。

触发条件：

- 自动 PLY 指标显示某策略可能更优。
- 或某策略 PLY 指标更好但 pose delta / tracking 稳定性可疑。

审核内容：

- 错层。
- 双层/厚壳。
- 闭环区域断裂。
- 局部拉伸或压缩。
- 前后牙弓一致性。

### Phase V4：策略固化

状态：未开始。

进入条件：

- 高精度 reference 指标稳定更优。
- 内部一致性指标不退化。
- 多轮稳定性不过度波动。

固化前要求：

- 环境变量开关迁移为正式配置参数。
- 默认仍应保守关闭，除非实验报告证明收益明确。
- 保留回退路径。

## 8. 2026-04-29 B 层首次执行结果

实验目录：

```text
D:\code\slam-group\dist\experiments\20260429_172418
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Build -Repeat 3 -Cases @('no-cap','cap80','bandTopK-d70')
```

说明：

- 共运行 9 次：`no-cap / cap80 / bandTopK-d70` 各 3 次。
- 9 次 `SlamSample.exe` 均 `exit=0`。
- 本轮没有启用高精度 reference PLY，因此结论只覆盖 B 层内部一致性，不能声称真实几何精度提升。
- 报告文件：`D:\code\slam-group\dist\experiments\20260429_172418\report.md`。

### B1. group-pair 有效约束图

本轮三种策略都没有破坏有效约束图：

| 策略 | AvgValidGroupCoverage | AvgGraphLargestPct | AvgGraphDegreeAvg | AvgGraphDegreeP95 |
|------|----------------------:|-------------------:|------------------:|------------------:|
| `no-cap` | 100 | 100 | 14.93 | 23.67 |
| `cap80` | 100 | 100 | 15.64 | 25.67 |
| `bandTopK=d70_all_d80_k5` | 100 | 100 | 15.11 | 23.33 |

当前结论：

- `components=1`、`largestComponentPct=100%`、`validGroupCoverage=100%` 在 9 次运行中都成立。
- 仅从约束图覆盖看，`cap80` 和 `bandTopK-d70` 没有把图删断。
- `cap80` 的平均 degree 略高，说明去掉 `>80mm` pair 后，剩余有效约束仍覆盖全图。

### B2. pair 质量统计

全样本聚合结果：

| 策略 | AvgKeptSelected | AvgDroppedSelected | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgLongRangeValidWeight |
|------|----------------:|-------------------:|--------------:|---------------:|--------------------:|------------------:|------------------------:|
| `no-cap` | 6656.33 | 0 | 1406.00 | 986265.67 | 0.0008817 | 441.67 | 42741.33 |
| `cap80` | 6746.00 | 181.33 | 1531.00 | 1028670.67 | 0.0009310 | 453.67 | 54789.33 |
| `bandTopK=d70_all_d80_k5` | 6494.67 | 323.33 | 1463.00 | 1015250.67 | 0.0011871 | 440.00 | 44006.67 |

当前结论：

- `cap80` 在本轮保留了更高的 `validPairs / validWeight / validGroupPairs / long-range validWeight`，但 `errPerWeight` 比 `no-cap` 略高。
- `bandTopK-d70` 删除 pair 更多，但其中一轮 `errPerWeight=0.0017653`、`finalError=0.0017529` 明显偏高，说明当前证据不足以证明它更稳。
- `no-cap` 的 `>80mm` 有效约束贡献很小：平均 `AvgOver80Valid=4`、`AvgOver80ValidWeight=190.67`。这支持继续把 `cap80` 作为低风险实验策略，但还不支持默认启用。

### B3. 多轮稳定性统计

全样本聚合结果：

| 策略 | Valid | Borderline | Invalid | AvgFinalError | StdDevFinalError | AvgIcpSuccessRate | StdDevIcpSuccessRate | AvgRelocFailure | StdDevRelocFailure |
|------|------:|-----------:|--------:|--------------:|-----------------:|------------------:|---------------------:|----------------:|-------------------:|
| `no-cap` | 1 | 1 | 1 | 0.0008623 | 0.0000391 | 87.66 | 2.93 | 14.00 | 7.81 |
| `cap80` | 1 | 1 | 1 | 0.0009038 | 0.0000395 | 87.64 | 2.49 | 13.67 | 8.02 |
| `bandTopK=d70_all_d80_k5` | 1 | 2 | 0 | 0.0011649 | 0.0005093 | 88.48 | 1.89 | 11.00 | 5.00 |

当前结论：

- `bandTopK-d70` 没有 invalid，但 `finalError` 方差明显更大，主要由第 3 轮高误差拉高。
- `no-cap` 和 `cap80` 的 `finalError` 标准差接近，但二者各有 1 次 invalid，invalid 原因主要是 `ICP successRate < 85%`。
- 单看内部指标，`cap80` 不是明显退化；但它也没有在 `finalError` 上优于 `no-cap`。

### B 层结论

本轮验证达成了三个目的：

- 约束图覆盖：已验证 `cap80` 和 `bandTopK-d70` 没有导致有效 group-pair 图断开。
- pair 质量：`cap80` 删除 `>80mm` pair 后仍保留较强有效约束；`bandTopK-d70` 有明显波动，需要谨慎。
- 稳定性：当前 3 轮样本太少，且每个策略 valid 样本都只有 1 个，不能据此做默认策略决策。

下一步建议：

- 不继续做短期阈值微调。
- 优先进入 A 层 reference PLY 验证，至少使用用户提供的 4 个高精度 PLY 跑 `no-cap / cap80 / bandTopK-d70` 各 3 轮。
- 若 A 层显示 `cap80` 几何误差稳定更低，再考虑把 `cap80` 从实验开关推进到正式配置候选。
- 若 A 层不支持精度提升，则保留 `cap80` 作为成本/噪声控制实验项，而不是精度优化结论。

## 9. 内部算法提升路线

本节记录后续内部算法方向，避免继续停留在短期阈值微调。

### 9.1 先澄清 group 数量口径

当前容易混淆两个指标：

- `TeethScanGrouper` 生成的分组数量：由 `centerDiffThr / angleDiffThr / adjMeanDisThr / adjPairNumThr` 直接切分帧序列。
- `PairDiagnostics activeGroups`：pair 诊断里参与当前约束统计的 active group 数。

后续必须在日志里同时输出：

- DirectImpl 输入帧数。
- `TeethScanGrouper` 初始分组数、组大小 min / avg / p95 / max。
- 分裂原因统计：pairNum、meanDis、centerDiff、angleDiff。
- `OnePerGroupPair` 使用的 group 数、active group 数。
- `PairDiagnostics constraint graph components`，强调它是连通分量数量，不是分组数量。

### 9.2 `cap80 + group graph protect`

目标：

- 保留 `cap80` 删除远距离低价值 pair 的收益。
- 但过滤后如果候选 group-pair 图出现断裂风险，则从被删除的 pair 中补回能连接不同连通分量的最短 pair。

实现原则：

- 第一阶段保护的是“候选 group-pair 图”，不是 solver 之后的真实 valid graph。
- 真实 valid graph 仍需要通过 `PairDiagnostics group-pair coverage / constraint graph` 做事后验证。
- 保护逻辑默认只在启用 pair 筛选策略时生效，避免影响 `no-cap` baseline。

### 9.3 long-range 保底策略

目标：

- 不把所有远距离 pair 都视为噪声。
- 对可能承担闭环连接价值的 long-range pair 保留少量代表。

建议策略：

- 默认 `>80mm` 仍可删除。
- 若某个 long-range pair 能连接低 degree group 或不同候选连通分量，则允许补回。
- 可增加实验开关：每个 group 最多保留少量 long-range 候选，避免远距离约束被一刀切删光。

### 9.4 质量感知筛选

不再继续简单调 `70 / 80 / 90` 阈值，而是逐步引入质量代理指标：

- 距离 bucket。
- group-pair 内 rank。
- group candidate degree。
- 历史/诊断层面的 validRatio、validWeight、errPerWeight。

短期实现以实验开关为主，长期方向是让 pair 选择从“纯距离过滤”升级为“带图保护的质量感知选择”。

## 10. 2026-04-29 内部算法提升实现记录

实验目录：

```text
D:\code\slam-group\dist\experiments-internal-next\20260429_183257
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 1 -Cases @('no-cap','cap80','cap80-longrange','quality-v1') -OutputRoot 'dist\experiments-internal-next'
```

### 10.1 group 数量口径诊断

已新增日志：

```text
TeethScanGrouperDiagnostics: frameSize=..., validChainFrames=..., pregroupedGroups=..., finalGroups=..., groupSize[min=..., avg=..., p95=..., max=...], params[...], splits[pairNum=..., meanDis=..., centerDiff=..., angleDiff=...]
```

本轮 smoke 结果：

| 策略 | GrouperFinalGroups | GrouperAvgGroupSize | GrouperSplitCenterDiff |
|------|-------------------:|--------------------:|-----------------------:|
| `no-cap` | 59 | 7.39 | 58 |
| `cap80` | 62 | 7.52 | 61 |
| `cap80-longrange` | 62 | 7.79 | 61 |
| `quality=distance_rank_v1` | 61 | 7.57 | 60 |

当前解释：

- 当前 DirectImpl 路径在 `centerDiffThr=30`、`angleDiffThr=60` 下，`TeethScanGrouper` 实际产生约 59-62 个 group。
- 分裂原因几乎全部来自 `centerDiff`，不是 `angleDiff`。
- `components=1` 仍然表示“约束图只有一个连通分量”，不是“只有一个 group”。
- 之前提到的 8-9 个分组需要重新核对其参数、路径和口径，不能与当前 `PairDiagnostics activeGroups / TeethScanGrouper finalGroups` 混用。

### 10.2 `cap80 + group graph protect`

已实现：

- `OnePerGroupPair` 改为先生成 raw pair，再应用筛选策略。
- 启用筛选时默认开启候选 group-pair 图保护。
- 如果筛选后候选图出现多个连通分量，会从被删除的 pair 中按距离补回能连接不同分量的 pair。

新增日志：

```text
OnePerGroupPair::update graph-protect: before[activeGroups=..., edges=..., components=..., largestComponentPct=..., isolatedActiveGroups=...], after[...], restoredPairs=...
```

本轮 smoke 中：

- `cap80`：`GraphProtectBeforeComponents=1`、`GraphProtectAfterComponents=1`、`GraphProtectRestored=0`。
- 说明当前数据下 `cap80` 没有把候选图删断，所以保护逻辑没有补边。

### 10.3 long-range 保底策略

已实现实验开关：

```text
SLAM_PAIR_LONG_RANGE_RESERVE=1
SLAM_PAIR_LONG_RANGE_THRESHOLD=80
SLAM_PAIR_LONG_RANGE_PER_GROUP=1
```

runner 新增 case：

```text
cap80-longrange
```

本轮 smoke 中：

- `cap80-longrange`：`LongRangeReserveRestored=46`。
- `quality=distance_rank_v1`：`LongRangeReserveRestored=36`。

这说明保底逻辑已经能把部分 `>80mm` long-range 候选补回，但是否提升精度仍需多轮和 reference PLY 验证。

### 10.4 质量感知筛选入口

已实现实验开关：

```text
SLAM_PAIR_QUALITY_POLICY=distance_rank_v1
```

runner 新增 case：

```text
quality-v1
```

当前 `distance_rank_v1` 是第一版质量代理策略：

- `distance <= 60mm`：保留。
- `60mm < distance <= 80mm`：按 group-pair 内 rank 保留前 8。
- `distance > 80mm`：只保留每个 group-pair 内 rank 最靠前的代表，再配合 long-range reserve。

本轮 smoke 只证明该策略可运行，不能证明更优。

### 10.5 本轮内部 smoke 初步观察

| 策略 | Class | ValidPairs | ValidWeight | PairErrPerWeight | FinalError | ICP successRate | RelocFailure |
|------|-------|-----------:|------------:|-----------------:|-----------:|----------------:|-------------:|
| `no-cap` | borderline | 1318 | 932570 | 0.0008977 | 0.0008665 | 85.27 | 16 |
| `cap80` | valid | 1629 | 1112226 | 0.0008313 | 0.0007998 | 89.51 | 8 |
| `cap80-longrange` | valid | 1800 | 1164989 | 0.0009082 | 0.0008839 | 92.41 | 1 |
| `quality=distance_rank_v1` | valid | 1612 | 1107871 | 0.0008386 | 0.0008181 | 88.77 | 9 |

注意：

- 这只是 1 轮 smoke，不能作为策略优劣结论。
- 当前可以确认的是：新增内部策略可运行、约束图仍连通、group 数量口径更清楚。
- 下一步若不进入 reference PLY，可对 `no-cap / cap80 / cap80-longrange / quality-v1` 做至少 3 轮内部稳定性对比。

## 11. 2026-04-30 无 reference PLY 内部质量实验

实验目录：

```text
D:\code\slam-group\dist\experiments-internal-quality\20260430_111421
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Build -Repeat 3 -Cases @('no-cap','cap80','cap80-longrange','quality-v1') -OutputRoot 'dist\experiments-internal-quality'
```

说明：

- 共运行 12 次，4 个策略各 3 次。
- 12 次 `SlamSample.exe` 均 `exit=0`。
- 本轮仍不使用 reference PLY，因此只评价内部约束质量和运行稳定性。

### 11.1 约束图覆盖

本轮所有策略均保持：

```text
ValidGroupCoverage=100%
GraphComponents=1
GraphLargestPct=100%
```

结论：

- 所有策略都没有把有效 group-pair 图删断。
- `GraphProtectBeforeComponents=1`、`GraphProtectAfterComponents=1`，说明当前数据下 cap/quality 筛选后候选图本身仍连通，graph protect 未触发补边。
- 这并不说明 graph protect 没有价值，只说明当前阈值下还没有遇到候选图断裂场景。

### 11.2 all-sample 内部指标

| 策略 | Valid/Borderline/Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure |
|------|--------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|
| `no-cap` | 3 / 0 / 0 | 1546.67 | 1041723.00 | 0.0008819 | 465.33 | 0.0008575 | 0.0000620 | 90.03 | 6.00 |
| `cap80` | 2 / 1 / 0 | 1627.00 | 1094560.67 | 0.0008975 | 478.33 | 0.0008757 | 0.0001010 | 91.30 | 5.00 |
| `cap80-longrange` | 2 / 1 / 0 | 1546.67 | 1043723.00 | 0.0009705 | 454.33 | 0.0009409 | 0.0001434 | 89.23 | 8.67 |
| `quality=distance_rank_v1` | 3 / 0 / 0 | 1496.00 | 1020963.67 | 0.0008544 | 436.67 | 0.0008269 | 0.0000126 | 89.45 | 8.00 |

### 11.3 当前判断

`quality-v1` 的正向信号：

- `AvgPairErrPerWeight` 最低，说明单位权重误差更低。
- `AvgFinalError` 最低。
- `StdDevFinalError` 最低，说明 solver final error 在本轮更稳定。
- 3 次均为 valid，没有 borderline / invalid。

`quality-v1` 的代价：

- `AvgValidPairs`、`AvgValidWeight`、`AvgValidGroupPairs` 均低于 `no-cap` 和 `cap80`。
- `AvgICP` 略低于 `no-cap`。
- `AvgRelocFailure` 高于 `no-cap`。

`cap80` 的正向信号：

- `AvgValidPairs / AvgValidWeight / AvgValidGroupPairs` 最高。
- `AvgICP` 最高，`AvgRelocFailure` 最低。

`cap80` 的问题：

- 3 次中有 1 次 borderline。
- `AvgPairErrPerWeight` 和 `AvgFinalError` 没有优于 `no-cap`。

`cap80-longrange` 当前不推荐继续优先推进：

- long-range reserve 确实能补回 pair，但本轮没有带来更好的 `errPerWeight / finalError / relocFailure`。
- 它更像一个保护机制，而不是当前数据上的质量提升策略。

### 11.4 对“无 reference PLY 内部提升 pair 质量”的结论

该想法成立，但需要更精确定义“提升”：

- 如果目标是“约束量更强”，`cap80` 当前更像候选。
- 如果目标是“单位权重误差更低、solver finalError 更稳定”，`quality-v1` 当前更像候选。
- 如果目标是“最终几何精度提升”，仍不能仅靠内部指标证明。

因此，在没有 reference PLY 的阶段，建议把目标定义为：

```text
在约束图不断裂、validWeight / validGroupPairs 不过度下降、tracking 不恶化的前提下，降低 errPerWeight 与 finalError 方差。
```

### 11.5 下一步内部算法方向

建议开发 `quality-v2`，不是继续调固定阈值。

`quality-v2` 应吸收本轮结果：

- 保留 `quality-v1` 的低 `errPerWeight` 优点。
- 增加 `validWeight / validGroupPairs` 保底，避免约束量下降过多。
- 对低 degree group 保留更多候选。
- long-range reserve 只作为图保护或低 degree group 的保底，而不是普遍补回。
- 评分目标从“删 pair”改成“低误差、高覆盖、低波动”的平衡。

建议下一轮实验矩阵：

```text
no-cap
cap80
quality-v1
quality-v2
```

## 12. 2026-04-30 quality-v2 实施与反证结果

实验目录：

```text
D:\code\slam-group\dist\experiments-quality-v2\20260430_114357
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 3 -Cases @('no-cap','cap80','quality-v1','quality-v2') -OutputRoot 'dist\experiments-quality-v2'
```

### 12.1 实现内容

`quality-v2` 被设计为 `quality-v1` 的保守增强版：

- `distance <= 60mm`：保留。
- `60mm < distance <= 80mm`：从 group-pair 内 top8 放宽到 top10。
- `distance > 80mm`：保留 rank0 代表。
- 启用 long-range reserve。
- 预留 low-degree group 补回入口：`SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE=16`。

### 12.2 实验结果

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | AvgICP | AvgRelocFailure |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-------:|----------------:|
| `no-cap` | 1 / 1 / 1 | 1500.33 | 1047746.00 | 0.0012313 | 462.33 | 0.0012333 | 87.06 | 12.67 |
| `cap80` | 1 / 0 / 2 | 1450.33 | 996525.00 | 0.0008936 | 445.00 | 0.0008848 | 83.46 | 24.33 |
| `quality-v1` | 2 / 1 / 0 | 1463.00 | 981607.00 | 0.0009086 | 430.00 | 0.0008817 | 89.26 | 8.67 |
| `quality-v2` | 0 / 2 / 1 | 1368.33 | 968998.67 | 0.0011102 | 420.00 | 0.0010825 | 86.46 | 19.00 |

### 12.3 当前结论

`quality-v2` 没有达成设计目标：

- 没有提升 `validWeight / validGroupPairs`。
- `AvgPairErrPerWeight` 高于 `quality-v1`。
- `AvgFinalError` 高于 `quality-v1`。
- 稳定性更差，3 次没有 valid 样本。

因此：

- `quality-v2` 暂停，不作为下一阶段候选。
- `quality-v1` 仍是当前“无 reference PLY 内部点对质量提升”的最佳候选。
- 后续不应继续在 v2 这条 “top10 + reserve” 规则上加码。

### 12.4 下一步修正方向

下一版策略不应再简单放宽 topK。更合理的方向是：

- 以 `quality-v1` 为 baseline，而不是以 `cap80` 或 `quality-v2` 为 baseline。
- 只针对 `quality-v1` 中被删除但可能有价值的 group-pair 做补回。
- 补回条件应绑定内部诊断目标，例如：
  - 低 `validGroupPairs` 区间。
  - 低 degree group。
  - long-range 只在连接关键 group 或补图时保留。
- 每次补回都要检查是否恶化 `errPerWeight` 和 `finalError` 方差。

短期推荐：

```text
继续使用 quality-v1 作为当前内部质量候选；
暂停 quality-v2；
下一步如继续内部优化，应开发 quality-v1-guard，而不是继续放宽 topK。
```

## 13. 2026-04-30 quality-v1-guard 与 quality-v1-bridge

本节继续围绕“无 reference PLY 时先提升内部 pair/constraint 质量”的目标展开。注意：这里的结论只能说明内部约束质量与稳定性变化，不能直接证明最终几何精度提升。

### 13.1 quality-v1-guard：低候选邻接度保护

实验目录：

```text
D:\code\slam-group\dist\experiments-quality-guard\20260430_120847
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 3 -Cases @('no-cap','quality-v1','quality-v1-guard') -OutputRoot 'dist\experiments-quality-guard'
```

`quality-v1-guard` 设计为：

- 先按 `quality-v1` 策略筛选。
- 统计过滤后的候选 group 邻接覆盖。
- 如果某些 group 的候选邻接度低于阈值，则从被删除 pair 中补回距离较近或 long-range rank0 的 pair。

实验发现：

- `quality-v1-guard` 3 次均 valid，但 `AvgPairErrPerWeight=0.0009616`、`AvgFinalError=0.0009344`，不如同批 `quality-v1`。
- 更关键的是，日志显示 `quality-policy low-degree reserve restoredPairs=0`。
- `degreeBefore[min=59, avg=59, p95=59, max=59, lowGroups=0]` 这类日志说明：当前候选层的 group 邻接几乎是全覆盖，低候选邻接度保护没有实际触发。

结论：

- `quality-v1-guard` 不是有效的下一步默认候选。
- 问题不在于代码没有运行，而是“候选图低度数”这个保护口径太粗，无法识别真正的有效约束质量问题。
- 后续应避免只看候选图连通/候选图 degree，而要关注有效约束质量、距离 bucket、validWeight、errPerWeight。

### 13.2 quality-v1-bridge：删除 >80mm，仅保留必要桥接

实验目录：

```text
D:\code\slam-group\dist\experiments-quality-bridge\20260430_124227
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 3 -Cases @('no-cap','quality-v1','quality-v1-bridge') -OutputRoot 'dist\experiments-quality-bridge'
```

`quality-v1-bridge` 设计为：

- `distance <= 60mm`：保留。
- `60mm < distance <= 80mm`：按 group-pair 内 rank 保留前 8。
- `distance > 80mm`：默认删除。
- 如果删除后候选 group graph 断裂，再由 graph protect 补回必要桥接 pair。

### 13.3 quality-v1-bridge 实验结果

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|
| `no-cap` | 0 / 2 / 1 | 1201.67 | 890876.33 | 0.0015371 | 367.00 | 0.0015240 | 0.0006858 | 85.13 | 22.33 |
| `quality-v1` | 2 / 1 / 0 | 1660.00 | 1114075.67 | 0.0009035 | 500.33 | 0.0008810 | 0.0000362 | 89.97 | 6.00 |
| `quality-v1-bridge` | 3 / 0 / 0 | 1616.67 | 1073048.00 | 0.0008780 | 483.33 | 0.0008570 | 0.0000851 | 90.69 | 6.00 |

关键日志现象：

- `quality-v1-bridge` 中 `PairDiagnostics quality bucket d80_inf: selected=0`，说明 `>80mm` pair 已被删除。
- `GraphComponents=1`、`GraphLargestPct=100%`、`ValidGroupCoverage=100%` 仍保持。
- `GraphProtectRestored=0`，说明当前数据下删除 `>80mm` 后候选图仍未断裂，不需要补回桥接 pair。

当前判断：

- `quality-v1-bridge` 比同批 `quality-v1` 有更好的 `AvgPairErrPerWeight`、`AvgFinalError`、`AvgICP`，并且 3 次全部 valid。
- 它的代价是 `AvgValidPairs / AvgValidWeight / AvgValidGroupPairs` 略低于 `quality-v1`，但没有出现约束图断裂。
- 在无 reference PLY 阶段，`quality-v1-bridge` 是当前最值得继续验证的内部质量候选。

### 13.4 下一步建议

优先级建议：

- 保留 `quality-v1` 作为基线候选。
- 暂停 `quality-v2` 与 `quality-v1-guard`。
- 将 `quality-v1-bridge` 作为下一轮内部验证主候选。
- 下一轮不要继续手工微调 70/80/90 阈值，而是扩大样本或增加更细的内部质量诊断。

下一轮可以做：

```text
no-cap
quality-v1
quality-v1-bridge
```

如果有更多时间，可增加：

```text
cap80
```

判断标准仍然是：

```text
约束图不断裂；
validWeight / validGroupPairs 不过度下降；
errPerWeight 与 finalError 更低或更稳；
ICP successRate 和 relocFailure 不恶化。
```

## 14. 2026-04-30 quality-v1-bridge 扩展验证

上一节的 3 轮实验显示 `quality-v1-bridge` 有正向信号。为避免被小样本误导，本节继续扩大到 5 轮，并加入 `cap80` 对照。

实验目录：

```text
D:\code\slam-group\dist\experiments-quality-bridge-extended\20260430_132905
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 5 -Cases @('no-cap','cap80','quality-v1','quality-v1-bridge') -OutputRoot 'dist\experiments-quality-bridge-extended'
```

说明：

- 共 20 次运行，全部 `exit=0`。
- 本轮仍不使用 reference PLY，只评价内部约束质量和稳定性。

### 14.1 all-sample 聚合结果

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|
| `no-cap` | 2 / 3 / 0 | 1494.60 | 1017105.40 | 0.0010786 | 461.60 | 0.0010282 | 0.0002247 | 88.85 | 10.20 |
| `cap80` | 3 / 1 / 1 | 1532.40 | 1048409.60 | 0.0009760 | 459.00 | 0.0009553 | 0.0002299 | 88.11 | 13.40 |
| `quality-v1` | 2 / 3 / 0 | 1513.60 | 1046870.60 | 0.0009097 | 466.40 | 0.0008820 | 0.0000899 | 88.42 | 13.00 |
| `quality-v1-bridge` | 2 / 2 / 1 | 1419.40 | 981768.80 | 0.0011944 | 427.80 | 0.0011660 | 0.0002478 | 87.99 | 11.80 |

### 14.2 关键反证

`quality-v1-bridge` 在 3 轮实验中的正向信号没有在 5 轮扩展实验中稳定复现：

- `quality-v1-bridge` 出现 1 次 invalid，主要由 `ICP successRate=82.87%` 触发。
- `AvgValidPairs / AvgValidWeight / AvgValidGroupPairs` 均低于 `quality-v1`。
- `AvgPairErrPerWeight=0.0011944`、`AvgFinalError=0.0011660`，均差于 `quality-v1`。
- `StdDevFinalError=0.0002478`，波动也高于 `quality-v1`。
- 虽然它删除了全部 `>80mm` pair，且约束图仍保持 `GraphComponents=1 / GraphLargestPct=100%`，但内部误差和 tracking 稳定性没有同步改善。

因此：

- `quality-v1-bridge` 不能直接作为默认策略。
- “删除全部 `>80mm` pair”过于激进，虽然短样本可能改善误差，但长一点的随机/线程波动下会暴露有效约束量不足的问题。
- 当前更稳妥的内部候选仍是 `quality-v1`，它在 5 轮中没有 invalid，且 `AvgPairErrPerWeight / AvgFinalError / StdDevFinalError` 最优。

### 14.3 对 long-range pair 的修正认识

本轮推翻了一个过强假设：

```text
>80mm pair 大多不是必要桥，因此可以全删。
```

更准确的说法应改为：

```text
>80mm pair 的平均质量较差，不能无脑保留；
但全部删除也可能削弱有效约束量，导致部分轮次 tracking / optimization 稳定性变差。
```

下一步不应继续简单做：

```text
全部保留 >80mm rank0
或
全部删除 >80mm
```

而应转向：

- 统计有效约束图上的 group valid degree，而不是候选图 degree。
- 识别 low-validWeight / low-validGroupPairs 的 group 或 group-pair。
- 对 `>80mm` pair 做质量感知的选择性保留，而不是固定距离 hard delete。
- 研究降权机制，让远距离 pair 可以提供弱闭环信息，但不主导优化误差。

### 14.4 当前策略排序

截至本轮扩展验证，内部指标下的优先级调整为：

```text
quality-v1：当前最稳内部质量候选，继续保留。
cap80：约束量较强，但存在 invalid，需谨慎。
quality-v1-bridge：有短样本正向信号，但扩展验证不稳定，暂停默认化。
quality-v2 / quality-v1-guard：已反证，暂停。
```

后续开发优先级：

```text
先补“有效约束图质量诊断”；
再做 long-range 选择性保留或降权；
不要继续做单纯阈值微调。
```

## 15. 2026-04-30 有效约束图质量诊断

基于上一节结论，本节先补诊断，而不是继续开发新筛选策略。原因是候选图连通性过粗，无法解释“图没断但优化仍不稳”的情况。

### 15.1 新增日志

在 `ElementBasedRegistration` 的 `PairDiagnostics` 中新增：

```text
PairDiagnostics effective group quality
PairDiagnostics effective group-pair quality
PairDiagnostics worst group-pairs by errPerWeight
```

新增指标含义：

- `EffectiveLowDegreeGroups`：有效约束 degree 小于 2 的 active group 数量。
- `EffectiveLowWeightGroups`：有效权重低于平均 group weight 25% 的 group 数量。
- `EffectiveHighErrGroups`：group errPerWeight 高于平均值 2 倍的 group 数量。
- `EffectiveLowWeightGroupPairs`：有效权重低于平均 group-pair weight 25% 的 group-pair 数量。
- `EffectiveHighErrGroupPairs`：group-pair errPerWeight 高于平均值 2 倍的 group-pair 数量。
- `worst group-pairs`：按 `errPerWeight` 输出最差的 5 个 group-pair，辅助定位坏约束来源。

### 15.2 smoke 验证

实验目录：

```text
D:\code\slam-group\dist\experiments-effective-graph-smoke\20260430_140754
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 1 -Cases @('quality-v1') -OutputRoot 'dist\experiments-effective-graph-smoke'
```

验证结果：

- Release `SlamSample` 编译成功。
- 新增三类日志均出现。
- `tools/summarize_slam_logs.ps1` 已能解析并输出新增字段。
- smoke 中 `quality-v1` 示例：
  - `EffectiveLowDegreeGroups=0`
  - `EffectiveLowWeightGroups=14`
  - `EffectiveHighErrGroups=1`
  - `EffectiveLowWeightGroupPairs=206`
  - `EffectiveHighErrGroupPairs=29`

### 15.3 3x4 对照实验

实验目录：

```text
D:\code\slam-group\dist\experiments-effective-graph-quality\20260430_140945
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 3 -Cases @('no-cap','cap80','quality-v1','quality-v1-bridge') -OutputRoot 'dist\experiments-effective-graph-quality'
```

all-sample 聚合结果：

| 策略 | Valid / Borderline / Invalid | AvgPairErrPerWeight | AvgFinalError | AvgICP | AvgRelocFailure | AvgEffectiveLowWeightGroups | AvgEffectiveHighErrGroups | AvgEffectiveLowWeightGroupPairs | AvgEffectiveHighErrGroupPairs | AvgEffectiveGroupPairErrAvg |
|------|------------------------------|--------------------:|--------------:|-------:|----------------:|----------------------------:|--------------------------:|--------------------------------:|------------------------------:|-----------------------------:|
| `no-cap` | 0 / 1 / 2 | 0.0010366 | 0.0009992 | 82.24 | 27.67 | 11.67 | 0.33 | 169.00 | 21.67 | 0.0021540 |
| `cap80` | 1 / 2 / 0 | 0.0009580 | 0.0009359 | 88.11 | 13.33 | 12.67 | 1.67 | 188.33 | 30.67 | 0.0013543 |
| `quality-v1` | 1 / 2 / 0 | 0.0011667 | 0.0011345 | 88.38 | 13.00 | 14.00 | 3.00 | 195.67 | 26.33 | 0.0019069 |
| `quality-v1-bridge` | 3 / 0 / 0 | 0.0009732 | 0.0009492 | 89.29 | 7.67 | 13.67 | 1.33 | 196.00 | 25.67 | 0.0014640 |

### 15.4 本轮解释

本轮只用于验证新诊断能力，不覆盖第 14 节的 5 轮扩展结论。

观察：

- 所有策略仍保持 `ValidGroupCoverage=100%`、`GraphLargestPct=100%`，说明“图连通”无法解释策略差异。
- `no-cap` 出现 2 次 invalid，`AvgEffectiveGroupPairErrAvg=0.0021540` 最高，说明坏 group-pair 的内部误差确实更重。
- `quality-v1` 本轮 `EffectiveHighErrGroups=3.00` 最高，对应 2 次 borderline，说明它虽然长期更稳，但仍会出现局部高误差 group。
- `quality-v1-bridge` 本轮 3/3 valid，但这与第 14 节 5 轮扩展反证存在波动差异，因此不能恢复为默认候选。
- 新增 `worst group-pairs` 日志显示，坏约束常见特征是 `valid` 数少、`weight` 很低、但 `errPerWeight` 很高。这支持下一步做“低权重高误差 group-pair 降权/剔除”，而不是继续单纯按距离删 pair。

### 15.5 下一步

下一步应基于有效约束质量，而不是候选距离，设计新策略：

```text
quality-v1 作为 baseline；
首轮计算 group-pair validWeight / errPerWeight；
对 lowWeight + highErr 的 group-pair 降权或剔除；
对 lowWeight 但低误差的 group-pair 谨慎保留；
对 long-range pair 使用选择性保留或降权，不做全删。
```

这一步仍属于内部优化验证，不能替代 reference PLY 外部精度评估。

## 16. 2026-04-30 lowWeight + highErr 运行时过滤

本节基于第 15 节新增的有效约束质量诊断，尝试第一版质量感知过滤策略。

### 16.1 实现内容

新增实验开关：

```text
SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_v1
```

runner 新增 case：

```text
quality-v1-runtime-filter
```

策略逻辑：

- 基线仍是 `quality-v1`。
- 第一次 `gen_mat()` 后统计有效 group-pair 的 `validWeight` 和 `errPerWeight`。
- 候选坏边条件：
  - `validWeight <= avgGroupPairWeight * 0.25`
  - `errPerWeight >= avgGroupPairErrPerWeight * 2.0`
- 使用 `SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE=2` 做 degree 保护，避免把 group 的有效邻接删得太薄。
- 使用 `SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS=32` 限制最多过滤的 group-pair 数量。
- 后续迭代跳过这些被标记的 group-pair。

这不是固定距离阈值策略，而是使用运行时真实约束质量做过滤。

### 16.2 smoke 验证

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-filter-smoke\20260430_150617
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 1 -Cases @('quality-v1','quality-v1-runtime-filter') -OutputRoot 'dist\experiments-runtime-filter-smoke'
```

smoke 结果：

| 策略 | Class | PairErrPerWeight | FinalError | ICP | RelocFailure | RuntimeBlocked | RuntimeSkipped |
|------|-------|-----------------:|-----------:|----:|-------------:|---------------:|---------------:|
| `quality-v1` | borderline | 0.0013868 | 0.0013345 | 86.52 | 19 | - | 0 |
| `quality-v1-runtime-filter` | valid | 0.0009595 | 0.0009383 | 90.53 | 7 | 11 | 454 |

smoke 说明：

- runtime filter 确实生效，日志出现 `runtime quality filter learned/applied`。
- 本轮过滤后从 borderline 变为 valid。
- 但这仍只是 1 轮，不作为结论。

### 16.3 3 轮 quality-v1 对照

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-filter-quality\20260430_150958
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 3 -Cases @('quality-v1','quality-v1-runtime-filter') -OutputRoot 'dist\experiments-runtime-filter-quality'
```

聚合结果：

| 策略 | Valid / Borderline / Invalid | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure | AvgRuntimeBlocked | AvgRuntimeSkipped |
|------|------------------------------|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|------------------:|------------------:|
| `quality-v1` | 1 / 2 / 0 | 1031268.33 | 0.0012549 | 433.33 | 0.0011813 | 0.0002855 | 88.96 | 9.00 | - | 0 |
| `quality-v1-runtime-filter` | 2 / 1 / 0 | 1021739.67 | 0.0008710 | 435.67 | 0.0008548 | 0.0000466 | 89.43 | 9.67 | 15.00 | 753.33 |

### 16.4 当前判断

正向信号：

- `AvgPairErrPerWeight` 从 `0.0012549` 降到 `0.0008710`。
- `AvgFinalError` 从 `0.0011813` 降到 `0.0008548`。
- `StdDevFinalError` 明显降低，说明 solver final error 更稳定。
- `Valid / Borderline / Invalid` 从 `1 / 2 / 0` 改善到 `2 / 1 / 0`。
- `AvgValidGroupPairs` 没有下降，略有提升。

代价与风险：

- `AvgValidWeight` 略低。
- `AvgRelocFailure` 没有改善，略高于 baseline。
- 当前只有 3 轮，还不能默认化。
- runtime filter 是跨迭代策略，首轮识别坏 group-pair，后续迭代过滤；需要更多轮确认不会引入偶发不稳定。

当前结论：

```text
quality-v1-runtime-filter 是当前最有价值的新候选；
但只能进入扩展验证，不能直接默认化。
```

### 16.5 下一步

下一步优先做 5 轮或更多轮扩展验证：

```text
quality-v1
quality-v1-runtime-filter
```

如果结果仍稳定，再加入：

```text
cap80
quality-v1-bridge
```

暂不建议继续调 `0.25 / 2.0 / 32`，除非扩展验证显示策略过强或过弱。

## 17. 2026-04-30 runtime filter 5 轮扩展验证

本节继续验证第 16 节的 `quality-v1-runtime-filter`，目标是确认 3 轮正向信号是否能在更长轮次中复现。

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-filter-extended\20260430_152212
```

执行命令：

```powershell
& .\tools\run_slam_experiments.ps1 -Repeat 5 -Cases @('quality-v1','quality-v1-runtime-filter') -OutputRoot 'dist\experiments-runtime-filter-extended'
```

说明：

- 共 10 次运行，全部 `exit=0`。
- 仍不使用 reference PLY，只评价内部约束质量和稳定性。

### 17.1 all-sample 聚合结果

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure | AvgRuntimeBlocked | AvgRuntimeSkipped |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|------------------:|------------------:|
| `quality-v1` | 2 / 2 / 1 | 1441.20 | 998183.40 | 0.0011235 | 425.40 | 0.0010971 | 0.0004575 | 87.80 | 12.80 | - | 0 |
| `quality-v1-runtime-filter` | 4 / 1 / 0 | 1565.80 | 1072228.00 | 0.0010825 | 461.20 | 0.0009475 | 0.0001608 | 90.26 | 4.40 | 18.00 | 1085.20 |

### 17.2 复现的正向信号

`quality-v1-runtime-filter` 在 5 轮扩展中保留了主要正向信号：

- `Valid / Borderline / Invalid` 从 `2 / 2 / 1` 改善到 `4 / 1 / 0`。
- `AvgFinalError` 从 `0.0010971` 降到 `0.0009475`。
- `StdDevFinalError` 从 `0.0004575` 降到 `0.0001608`。
- `AvgICP` 从 `87.80` 提升到 `90.26`。
- `AvgRelocFailure` 从 `12.80` 降到 `4.40`。
- `AvgValidWeight` 和 `AvgValidGroupPairs` 也没有下降，反而更高。

这说明 lowWeight + highErr 的运行时过滤不是只在单轮偶然有效，它确实有改善内部稳定性的迹象。

### 17.3 风险与限制

本轮仍有需要谨慎的地方：

- `AvgPairErrPerWeight` 只小幅下降，`0.0011235 -> 0.0010825`，不像 `FinalError / ICP / RelocFailure` 那样明显。
- 第 4 轮中 runtime filter 的 `PairErrPerWeight=0.0017829`，高于同轮 `quality-v1=0.0008437`，说明过滤策略仍可能在局部轮次放大 pair 误差。
- `RuntimeFilterSkippedPairs` 平均达到 `1085.20`，过滤量不小，需要确认没有过度依赖某些线程/初始状态下的首轮判断。
- 该策略是跨迭代策略：首轮学习，后续过滤。它比静态 pair 筛选更复杂，后续默认化前需要更大矩阵验证。

### 17.4 当前结论

当前排序需要更新：

```text
quality-v1-runtime-filter：当前最强内部稳定性候选，进入更大矩阵验证。
quality-v1：仍作为基线保留。
quality-v1-bridge：短样本有效但扩展不稳，暂停默认化。
quality-v2 / quality-v1-guard：已反证，暂停。
```

注意：

```text
这仍只能证明内部约束质量/稳定性改善；
不能直接证明最终几何精度提升。
```

### 17.5 下一步

下一步建议做更大矩阵验证，而不是马上默认化：

```text
no-cap
cap80
quality-v1
quality-v1-runtime-filter
```

每个策略至少 5 轮。判断目标：

- `quality-v1-runtime-filter` 是否继续保持无 invalid。
- `AvgFinalError / StdDevFinalError / ICP / RelocFailure` 是否继续优于 `quality-v1`。
- `AvgPairErrPerWeight` 是否能更稳定地下降，而不是只靠部分轮次拉均值。
- `RuntimeFilterSkippedPairs` 是否与异常轮次相关，是否需要降低 `maxBlockedGroupPairs` 或加强 degree 保护。

## 18. 2026-05-05 runtime filter 4 策略大矩阵验证

第 17 节建议继续做 4 策略大矩阵。本次执行时外层命令在最后一轮超时，中断点在第 5 轮 `quality-v1` 附近。已完成的 18 个日志保留，并在 2026-05-05 单独补跑缺失的 `quality-v1 / quality-v1-runtime-filter` 各 1 轮，随后合并汇总。

原始矩阵目录：

```text
D:\code\slam-group\dist\experiments-runtime-filter-matrix\20260430_155548
```

补跑目录：

```text
D:\code\slam-group\dist\experiments-runtime-filter-matrix-remainder\20260505_163326
```

合并汇总目录：

```text
D:\code\slam-group\dist\experiments-runtime-filter-matrix-combined\20260505_163326
```

### 18.1 all-sample 聚合结果

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure | AvgRuntimeSkipped |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|------------------:|
| `no-cap` | 2 / 3 / 0 | 1445.20 | 997013.80 | 0.0009515 | 440.80 | 0.0009237 | 0.0001234 | 88.25 | 10.00 | - |
| `cap80` | 4 / 1 / 0 | 1609.80 | 1086537.80 | 0.0009843 | 486.80 | 0.0009564 | 0.0001966 | 89.38 | 7.80 | - |
| `quality-v1` | 4 / 1 / 0 | 1538.80 | 1053239.40 | 0.0009720 | 464.60 | 0.0009467 | 0.0000869 | 90.01 | 6.80 | - |
| `quality-v1-runtime-filter` | 1 / 4 / 0 | 1342.60 | 954371.40 | 0.0009448 | 394.60 | 0.0009251 | 0.0001499 | 87.57 | 13.60 | 767.20 |

### 18.2 结论反转

本轮大矩阵不支持把 `quality-v1-runtime-filter` 默认化：

- `quality-v1-runtime-filter` 只有 `1 / 4 / 0`，明显差于 `quality-v1` 和 `cap80` 的 `4 / 1 / 0`。
- 虽然 `AvgPairErrPerWeight` 和 `AvgFinalError` 略低，但 `AvgICP=87.57`、`AvgRelocFailure=13.60` 明显差于 `quality-v1`。
- `AvgValidWeight=954371.40`、`AvgValidGroupPairs=394.60` 明显低于其他策略，说明硬过滤削弱了有效约束量。
- `AvgRuntimeSkippedPairs=767.20`，过滤量偏大。它降低了部分坏约束误差，但也删掉了太多仍有支撑价值的 group-pair。

因此，第 17 节的判断需要修正：

```text
quality-v1-runtime-filter 不是当前最强候选；
它证明了 lowWeight + highErr 方向有信息价值，
但当前 hard delete 实现过强，不能默认化。
```

### 18.3 当前策略排序

基于 4 策略 5 轮矩阵，当前内部指标下的候选排序调整为：

```text
quality-v1：当前最稳内部候选，继续作为 baseline。
cap80：约束量强，稳定性接近 quality-v1，可作为对照候选。
runtime-filter hard delete：暂停默认化，作为反证和下一版设计依据。
quality-v1-bridge / quality-v2 / quality-v1-guard：继续暂停。
```

### 18.4 下一步修正方向

本轮说明“识别 lowWeight + highErr group-pair”有价值，但“直接跳过整个 group-pair”过于激进。下一步不应继续沿用当前 hard delete，而应改为更保守的质量调节：

- 降低过滤强度，例如 `maxBlockedGroupPairs=8/16`，而不是 32。
- 提高 degree 保护，例如 `minGroupDegree=4`，避免有效图被削薄。
- 从 hard delete 改为降权，让坏 group-pair 提供弱约束而不是完全消失。
- 将过滤条件限定为多轮/多次迭代持续 highErr 的 group-pair，避免首轮误判。

优先建议：

```text
保留 quality-v1 作为 baseline；
实现 runtime downweight v1，而不是继续 hard delete；
如果仍做 hard delete，先只验证 maxBlockedGroupPairs=8/16 的保守版本。
```

## 19. 2026-05-05 runtime downweight 验证

第 18 节说明 hard delete 会削弱有效约束量。本节实现并验证 runtime downweight：仍使用 lowWeight + highErr 识别可疑 group-pair，但后续迭代不删除这些 group-pair，而是降低其对应点权重。

实现入口：

```text
SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_downweight_v1
SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF=0.35
```

runner 新增：

```text
quality-v1-runtime-downweight
quality-v1-runtime-downweight8
```

其中：

- `quality-v1-runtime-downweight`：最多降权 32 个 group-pair，`minGroupDegree=2`。
- `quality-v1-runtime-downweight8`：最多降权 8 个 group-pair，`minGroupDegree=4`，用于验证更保守的安全边界。

新增日志与汇总字段：

```text
PairDiagnostics runtime quality downweight learned
PairDiagnostics runtime quality downweight active
PairDiagnostics runtime quality downweight applied
RuntimeDownweightGroupPairs
RuntimeDownweightAppliedPairs
RuntimeDownweightCoef
```

### 19.1 downweight32 smoke 与 3 轮验证

smoke 目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-smoke\20260505_164437
```

3 轮目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-quality\20260505_164804
```

3 轮 all-sample 结果：

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure | AvgDownweightedGroupPairs | AvgAppliedPairs |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|--------------------------:|----------------:|
| `quality-v1` | 0 / 3 / 0 | 1395.67 | 988034.67 | 0.0010422 | 427.67 | 0.0010008 | 0.0001553 | 87.34 | 13.00 | - | 0 |
| `quality-v1-runtime-downweight` | 1 / 1 / 1 | 1389.67 | 980759.90 | 0.0010089 | 429.67 | 0.0009837 | 0.0001192 | 87.33 | 14.33 | 16.00 | 1139.00 |

结论：

- downweight32 能实际生效，日志显示 learned / active / applied，parser 也能解析。
- 它降低了 `AvgPairErrPerWeight` 与 `AvgFinalError`，说明 lowWeight + highErr 信号确实有误差价值。
- 但出现 1 次 invalid，`AvgRelocFailure` 也高于 `quality-v1`，说明最多影响 32 个 group-pair 仍然偏激进。

因此：

```text
quality-v1-runtime-downweight 不能默认化；
继续验证更保守的 downweight8。
```

### 19.2 downweight8 3 轮验证

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight8-quality\20260505_165831
```

3 轮 all-sample 结果：

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure | AvgDownweightedGroupPairs | AvgAppliedPairs |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|--------------------------:|----------------:|
| `quality-v1` | 1 / 2 / 0 | 1459.00 | 1005784.00 | 0.0008574 | 445.33 | 0.0008387 | 0.0000154 | 88.07 | 14.33 | - | 0 |
| `quality-v1-runtime-downweight8` | 2 / 1 / 0 | 1465.00 | 973318.85 | 0.0010076 | 438.00 | 0.0009891 | 0.0002238 | 89.36 | 5.67 | 8.00 | 602.00 |

结论：

- downweight8 没有 invalid，且 `AvgICP` 与 `AvgRelocFailure` 明显优于同批 `quality-v1`。
- 但 `AvgPairErrPerWeight` 与 `AvgFinalError` 反而更差，因此不能只凭 tracking 指标默认化。
- downweight8 值得进入 4 策略 5 轮矩阵，但判断标准必须同时看内部误差和 tracking 稳定性。

### 19.3 downweight8 4 策略 5 轮矩阵

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight8-matrix\20260505_170741
```

汇总 CSV：

```text
D:\code\slam-group\dist\experiments-runtime-downweight8-matrix\20260505_170741\summary_by_config.csv
```

all-sample 聚合结果：

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | StdDevFinalError | AvgICP | AvgRelocFailure | AvgDownweightedGroupPairs | AvgAppliedPairs |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-----------------:|-------:|----------------:|--------------------------:|----------------:|
| `no-cap` | 2 / 3 / 0 | 1349.80 | 923712.60 | 0.0009193 | 413.80 | 0.0008920 | 0.0000480 | 87.77 | 13.00 | - | 0 |
| `cap80` | 2 / 1 / 2 | 1339.60 | 942859.40 | 0.0009494 | 388.00 | 0.0009271 | 0.0000935 | 87.08 | 15.80 | - | 0 |
| `quality-v1` | 3 / 1 / 1 | 1520.20 | 1058581.20 | 0.0009752 | 469.80 | 0.0009518 | 0.0001698 | 88.53 | 11.00 | - | 0 |
| `quality-v1-runtime-downweight8` | 3 / 1 / 1 | 1479.00 | 1015878.39 | 0.0008610 | 439.80 | 0.0008361 | 0.0000487 | 87.96 | 12.40 | 8.00 | 764.40 |

### 19.4 当前结论

downweight8 的正向信号：

- 相比 `quality-v1`，`AvgPairErrPerWeight` 从 `0.0009752` 降到 `0.0008610`。
- 相比 `quality-v1`，`AvgFinalError` 从 `0.0009518` 降到 `0.0008361`，`StdDevFinalError` 也明显降低。
- 相比 hard delete runtime filter，downweight8 保留了更多有效约束，不再出现大规模 skipped pairs。
- 有效图仍保持 `ValidGroupCoverage=100%`、`GraphLargestPct=100%`。

downweight8 的风险：

- `Valid / Borderline / Invalid` 与 `quality-v1` 同为 `3 / 1 / 1`，没有改善稳定分类。
- `AvgICP=87.96` 低于 `quality-v1=88.53`。
- `AvgRelocFailure=12.40` 高于 `quality-v1=11.00`。
- `AvgValidWeight`、`AvgValidGroupPairs` 低于 `quality-v1`，说明即便是降权，也会削弱一部分约束支撑。

当前判断：

```text
runtime downweight 方向比 hard delete 更合理；
downweight8 有降低内部 solver 误差的信号；
但它尚未同步改善 ICP/reloc 稳定性，不能默认化。
```

这仍然只是内部一致性结论，不能宣称最终几何精度提升。几何精度必须等待 reference PLY 对比。

### 19.5 下一步

不建议继续做简单参数微调。下一步应从“首轮一次性判断坏 group-pair”升级为更稳健的质量证据：

- 持续性判定：只有连续多次迭代都是 lowWeight + highErr 的 group-pair 才降权。
- 分级降权：根据 errPerWeight 超阈程度动态给 `0.7 / 0.5 / 0.35`，而不是固定 `0.35`。
- 恢复机制：如果被降权 group-pair 后续 errPerWeight 回落，应逐步恢复权重。
- long-range 单独策略：远距离闭环 pair 不应只按低 weight 判坏，需要单独看是否提供跨区约束价值。
- 与外部 reference PLY 汇合：一旦有高精度 PLY，必须把内部指标和几何误差同时纳入报告。

## 20. 2026-05-05 stable evidence 与 long-range aware 验证

### 20.1 实验加速改造

为支持多轮内部验证，`SlamSample` 已增加运行时开关，runner 默认关闭无关输出：

```text
SLAM_SAMPLE_PRINT_PARAMS=0
SLAM_SAMPLE_ENABLE_VTK=0
SLAM_SAMPLE_EXPORT_MESH=0
```

如果 runner 传入 `-ReferencePly`，会自动重新开启最终 mesh 导出，以支持外部 PLY 误差对比。

实际效果：

- smoke 目录：`D:\code\slam-group\dist\experiments-no-display-smoke\20260505_174414`
- 日志确认：`printParams=false, vtkDisplay=false, exportMesh=false`
- 默认不再弹 VTK 窗口，也不再生成/复制 PLY。
- 单次运行时间约 `68~71s`，低于此前约 `80~90s`。

### 20.2 stable8 验证

新增策略：

```text
SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_downweight_stable_v1
SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS=2
```

含义：只有同一 group-pair 连续满足 lowWeight + highErr 证据后，才进入降权集合，避免首轮一次性误判。

smoke 目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-stable8-smoke\20260505_174824
```

日志显示第一轮 `waitingForEvidence=23`、`downweightedGroupPairs=0`，后续才进入 `downweightedGroupPairs=8`，说明持续性证据机制实际生效。

3 轮对照目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-stable8-quality\20260505_175010
```

4 策略 5 轮矩阵目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-stable8-matrix\20260505_175741
```

5 轮 all-sample 聚合结果：

| 策略 | Valid / Borderline / Invalid | AvgPairErrPerWeight | AvgFinalError | AvgICP | AvgRelocFailure | AvgRuntimeDownweightGroupPairs | AvgAppliedPairs |
|------|------------------------------|--------------------:|--------------:|-------:|----------------:|-------------------------------:|----------------:|
| `cap80` | 4 / 1 / 0 | 0.0010854 | 0.0010412 | 89.106 | 8.6 | - | 0 |
| `no-cap` | 2 / 2 / 1 | 0.0008880 | 0.0008591 | 87.398 | 14.2 | - | 0 |
| `quality-v1` | 1 / 4 / 0 | 0.0011391 | 0.0011075 | 87.812 | 12.0 | - | 0 |
| `quality-v1-runtime-downweight-stable8` | 2 / 2 / 1 | 0.0010684 | 0.0010446 | 87.264 | 14.2 | 7.6 | 550.6 |

结论：

```text
stable8 能降低 quality-v1 的 PairErrPerWeight / FinalError；
但没有改善 valid/borderline/invalid 分类，也没有改善 ICP/reloc；
不能默认化。
```

该结果再次说明：内部 solver error 下降不等于整体 tracking 稳定性提升，更不能直接等价为最终几何精度提升。

### 20.3 long-range aware stable8 验证

基于 20.2 的风险，新增 long-range aware 版本：

```text
SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_downweight_longrange_aware_v1
SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD=80
```

含义：仍使用持续性 lowWeight + highErr 证据，但平均距离 `>80mm` 的 group-pair 不进入降权集合，避免误伤长程闭环/跨区约束。

smoke 目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-lrprotect-smoke\20260505_182612
```

日志确认：

- 第一轮 `protectedByLongRange=2`，等待证据。
- 后续 `protectedByLongRange=3`，`downweightedGroupPairs=8`。
- 无 VTK/PLY 输出，单次约 `69s`。

3 轮对照目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-lrprotect-quality\20260505_182806
```

all-sample 聚合结果：

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgLongRangeValidWeight | AvgFinalError | AvgICP | AvgRelocFailure | AvgProtectedLongRange | AvgAppliedPairs |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|------------------------:|--------------:|-------:|----------------:|---------------------:|----------------:|
| `cap80` | 2 / 1 / 0 | 1547.00 | 1088152.33 | 0.0010103 | 454.00 | 47573.67 | 0.0009928 | 89.29 | 7.67 | - | 0 |
| `quality-v1` | 2 / 1 / 0 | 1448.67 | 976189.33 | 0.0011090 | 432.33 | 46616.00 | 0.0010527 | 88.60 | 10.00 | - | 0 |
| `stable8` | 1 / 2 / 0 | 1488.67 | 1022363.33 | 0.0015499 | 476.33 | 52672.67 | 0.0015234 | 88.10 | 11.67 | 0.00 | 363.00 |
| `stable8LR` | 2 / 0 / 1 | 1383.00 | 917931.67 | 0.0009536 | 411.00 | 37949.67 | 0.0009238 | 86.84 | 14.00 | 1.33 | 443.33 |

结论：

- `stable8LR` 的确保护了一部分 long-range group-pair，并降低了 `AvgPairErrPerWeight` 与 `AvgFinalError`。
- 但它仍出现 1 次 invalid，且 `AvgICP=86.84`、`AvgRelocFailure=14.00`，明显差于 `cap80` 和 `quality-v1`。
- `stable8LR` 的 `AvgValidWeight`、`AvgValidGroupPairs`、`AvgLongRangeValidWeight` 都偏低，说明仅保护 `>80mm` 候选不足以保住有效约束支撑。

当前判断：

```text
long-range aware 方向有诊断价值；
当前 stable8LR 实现不能默认化；
下一步不应继续简单扩大/缩小 downweight 数量，而应做“角色感知”的约束策略。
```

### 20.4 下一步修正方向

后续内部提升应从“统一坏 pair 降权”转为“按约束角色处理”：

- local support pair：更适合用 lowWeight + highErr 做降权或剔除。
- bridge / long-range pair：不能只按 lowWeight 判坏，应结合是否连接低覆盖区域、是否改善有效图冗余、是否稳定提供跨区约束。
- 恢复机制：被降权 group-pair 如果后续 errPerWeight 回落，应逐步恢复，避免早期误判长期生效。
- 分级权重：避免固定 `0.35`，改为按证据强度给连续权重。
- 质量指标必须继续同时看 `PairErrPerWeight / FinalError / ICP / relocFailure / validWeight / validGroupPairs / longRangeValidWeight`，不能只看单一误差。

## 21. 2026-05-06 role-aware downweight 验证

### 21.1 设计目的

第 20 节的 `stable8LR` 说明：只保护 `>80mm` long-range pair 仍不足以改善 tracking 稳定性。因此新增 role-aware 版本：

```text
SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_downweight_role_aware_v1
SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD=60
SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS=2
```

策略含义：

- 仍基于 `quality-v1`。
- 仍要求 lowWeight + highErr 持续出现。
- 只允许平均距离 `<=60mm` 的 local support group-pair 被降权。
- 保护 mid-range、long-range 和有效约束图 bridge edge。

新增诊断日志：

```text
PairDiagnostics role quality local_support
PairDiagnostics role quality mid_range
PairDiagnostics role quality long_range
protectedByBridge
protectedByRole
```

### 21.2 smoke

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-roleaware-smoke\20260506_112730
```

确认结果：

- `role quality` 日志出现。
- `protectedByRole=37`，说明 mid/long 角色保护实际触发。
- `protectedByBridge=0`，说明本样本有效约束图中没有真正的 graph bridge edge。
- `downweightedGroupPairs=8`，累计 `RuntimeDownweightAppliedPairs=525`。
- 单次结果：`FinalError=0.0008011` 很低，但 `ICP=86.75%`、`RelocFailure=18`，分类为 borderline。

### 21.3 3 轮对照

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-roleaware-quality\20260506_112936
```

all-sample 聚合结果：

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | AvgICP | AvgRelocFailure | AvgRoleLocalWeight | AvgRoleMidWeight | AvgRoleLongWeight | AvgProtectedRole | AvgAppliedPairs |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-------:|----------------:|-------------------:|-----------------:|------------------:|----------------:|----------------:|
| `cap80` | 2 / 1 / 0 | 1526.00 | 1045564.33 | 0.0008499 | 458.33 | 0.0008262 | 88.84 | 9.67 | 1024717.67 | 20846.67 | 0.00 | - | 0 |
| `quality-v1` | 1 / 2 / 0 | 1475.33 | 1013130.00 | 0.0010847 | 450.00 | 0.0010346 | 88.14 | 11.67 | 1000081.67 | 13027.67 | 20.67 | - | 0 |
| `role-aware8` | 1 / 2 / 0 | 1464.33 | 1024258.00 | 0.0008661 | 453.00 | 0.0008335 | 87.69 | 12.00 | 1010130.67 | 14079.33 | 48.00 | 29.00 | 473.67 |
| `stable8LR` | 2 / 1 / 0 | 1635.33 | 1099056.00 | 0.0011107 | 493.67 | 0.0010700 | 89.85 | 7.67 | 1083526.67 | 15500.67 | 28.67 | 0.00 | 374.67 |

### 21.4 结论

role-aware 的正向信号：

- 相比 `quality-v1`，`AvgPairErrPerWeight` 从 `0.0010847` 降到 `0.0008661`。
- 相比 `quality-v1`，`AvgFinalError` 从 `0.0010346` 降到 `0.0008335`。
- `protectedByRole=29`，说明策略确实避免了 mid/long group-pair 被当成普通坏约束处理。

role-aware 的反证：

- 分类仍为 `1 valid / 2 borderline / 0 invalid`，没有优于 `quality-v1`。
- `AvgICP=87.69`、`AvgRelocFailure=12.00`，不如 `cap80` 和本批 `stable8LR`。
- `bridgeGroupPairs` 基本为 0，说明当前有效约束图不是“少数桥边维持连通”的结构；它高度冗余，bridge 保护不是当前主要矛盾。
- role 统计显示 local support 占绝大多数有效权重，mid/long 权重非常小；当前 long-range 更多是弱补充，不是稳定性的直接主支撑。

当前判断：

```text
role-aware 诊断有价值；
role-aware8 策略不能默认化；
继续通过 downweight 降低内部 solver error 的收益已接近边界，且反复无法同步改善 ICP/reloc。
```

### 21.5 下一步

下一步不应继续只做 runtime downweight 变体，而应转向两个方向：

- 恢复机制：被降权 group-pair 后续质量回落正常时恢复权重，避免早期误判在后续迭代持续影响 tracking。
- 约束质量门槛前移：在生成 pair 阶段增加“稳定有效权重保底”，优先保留能提供稳定 validWeight 的 group-pair，而不是运行时再降权。

## 22. 2026-05-06 recovery downweight smoke 反证

### 22.1 设计目的

前几轮 downweight 方案的共同问题是：一旦 group-pair 被学习为 lowWeight + highErr，后续会持续降权。为验证“早期误判长期生效”是否是 tracking 变差原因，新增 recovery 版本：

```text
SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_downweight_recovery_v1
```

设计意图：

- 每次迭代都重新计算 group-pair 质量证据。
- 如果已降权 group-pair 不再满足当前 lowWeight + highErr 证据，则从降权集合中恢复。
- 总降权集合仍限制在 `maxDownweightedGroupPairs=8`。

### 22.2 实现修正

第一版 smoke：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-recovery-smoke\20260506_114806
```

发现问题：

- `recoveredGroupPairs=0`，说明恢复没有真正发生。
- 原因是质量学习只在早期诊断轮运行，后续迭代没有继续更新证据。

随后将 recovery 策略下的诊断/学习扩展到每次迭代，并修正总降权集合上限：

```text
downweightedGroupPairs <= maxDownweightedGroupPairs
```

### 22.3 修正后 smoke

实验目录：

```text
D:\code\slam-group\dist\experiments-runtime-downweight-recovery-smoke3\20260506_115246
```

日志确认：

- `recoveredGroupPairs=1` 多次出现，恢复机制真实生效。
- `downweightedGroupPairs` 保持在 `3~4`，不再超过上限。

但结果直接 invalid：

| 指标 | 数值 |
|------|-----:|
| `FinalError` | 0.0008229 |
| `PairErrPerWeight` | 0.0008576 |
| `ICP` | 42.21 |
| `RelocFailure` | 182 |
| `Class` | invalid |

### 22.4 结论

```text
recovery 机制本身可以实现；
但“每轮动态改变降权集合”会让约束系统更不稳定；
当前 recovery 版本不能扩大验证，暂停。
```

该反证进一步说明：继续在 runtime solver 内部动态调权，容易降低内部误差但破坏 tracking 稳定性。下一步更应把质量门槛前移到 pair 生成阶段，减少 solver 迭代中的动态策略变化。

## 23. 2026-05-06 pair 生成前移的静态策略反证

### 23.1 设计目的

在上一阶段多次证明 runtime downweight 不稳定后，尝试把质量门槛前移到 pair 生成阶段：

```text
SLAM_PAIR_QUALITY_POLICY=distance_weight_floor_v1
```

策略意图很简单：

- 保留 `<=80mm` 的 local/mid 主约束。
- 对 `>80mm` 仅使用 long-range reserve 做极小保底。
- 避免 solver 迭代中动态降权。

### 23.2 smoke 与 3 轮对照

smoke 目录：

```text
D:\code\slam-group\dist\experiments-weight-floor-smoke\20260506_115836
```

3 轮对照目录：

```text
D:\code\slam-group\dist\experiments-weight-floor-quality\20260506_120041
```

3 轮 all-sample 聚合结果：

| 策略 | Valid / Borderline / Invalid | AvgValidPairs | AvgValidWeight | AvgPairErrPerWeight | AvgValidGroupPairs | AvgFinalError | AvgICP | AvgRelocFailure |
|------|------------------------------|--------------:|---------------:|--------------------:|------------------:|--------------:|-------:|----------------:|
| `cap80` | 0 / 3 / 0 | 1410.00 | 1001824.00 | 0.0009429 | 418.00 | 0.0009100 | 87.82 | 14.00 |
| `weight-floor-v1` | 1 / 1 / 1 | 1421.00 | 1010258.33 | 0.0010394 | 448.33 | 0.0009562 | 88.00 | 14.00 |

### 23.3 结论

- `weight-floor-v1` 的单次 smoke 曾直接 invalid，3 轮对照也没有稳定优于 `cap80`。
- 它的 `AvgPairErrPerWeight` 和 `AvgFinalError` 都高于 `cap80`。
- 它的 `IcpMetric` 失败段表明，tracking 崩溃并不是被单一 pair 选择规则稳定抹平的。
- 当前更稳妥的判断是：pair 生成前移的静态策略本身也没有给出足够收益，不能继续扩大验证。

### 23.4 下一步

下一步应转向：

- ICP 失败段诊断：按 frameId 统计失败集中区间、连续失败长度、失败时 overlap / residual。
- reloc 失败原因拆分：区分 feature_align、raycast、refer frame 太小、fine_regist 等失败路径。
- 如果要继续改 pair 策略，只能基于这些 tracking 失败诊断去做约束保底，而不是继续单纯调策略名字。

## 24. 2026-05-06 当前阶段收束与外部 PLY 验证计划

### 24.1 阶段判断

当前“无 reference PLY，仅基于内部指标降低优化器误差”的阶段先收束。

已经验证过的方向包括：

- 静态 pair 选择：`cap80`、`quality-v1`、`quality-v1-bridge`、`quality-v2`、`quality-v1-guard`、`weight-floor-v1`。
- runtime hard delete：`quality-v1-runtime-filter`。
- runtime downweight：`downweight32`、`downweight8`、`stable8`。
- long-range aware：`stable8LR`。
- role-aware：`role-aware8`。
- recovery：`recovery8`。

共同结论：

```text
部分策略可以降低 PairErrPerWeight / FinalError；
但这些内部 solver 指标不能证明最终几何精度提升；
继续扩展 pair/downweight 变体的边际收益已经很低。
```

`ICP successRate / relocFailure` 确实是大问题，但它属于 tracking/reloc 稳定性阶段，不在当前“优化器误差更低”阶段继续解决。

### 24.2 当前可保留的内部候选

后续做 reference PLY 外部验证时，不再纳入所有已反证策略。建议只保留少量代表性候选：

```text
cap80
quality-v1
quality-v1-runtime-downweight8
quality-v1-runtime-downweight-stable8-lrprotect
```

解释：

- `cap80`：约束量与 tracking 稳定性相对稳，是强约束对照。
- `quality-v1`：静态质量感知 baseline。
- `downweight8`：曾多次出现降低内部 solver error 的信号。
- `stable8LR`：代表 long-range aware 的保守 runtime downweight 方向。

如果要更保守，首批可以只跑：

```text
cap80
quality-v1
```

### 24.3 下一阶段：reference PLY 外部几何验证

下一阶段目标：

```text
用 4 个高精度参考 PLY 验证输出 mesh 的几何误差，而不是继续只看优化器内部误差。
```

runner 已支持：

- 无 reference PLY 时默认 `SLAM_SAMPLE_EXPORT_MESH=0`，避免无用点云输出。
- 提供 `-ReferencePly` 时自动启用 mesh 导出。
- 自动调用 `tools\compare_ply_to_reference.py` 生成 `ply_compare.csv`。
- 报告中已有 `PLY Reference Comparison` 章节。

外部验证重点指标：

- source-to-reference：`mean / rmse / p95 / p99`
- reference-to-source：`mean / rmse / p95`
- 多个参考 PLY 上的策略排名一致性
- 仅对 valid 或可接受样本做主要精度结论，borderline/invalid 样本单独标注稳定性风险

### 24.4 当前执行建议

等 4 个 reference PLY 路径齐全后，执行小矩阵：

```powershell
.\tools\run_slam_experiments.ps1 `
  -Repeat 3 `
  -Cases cap80,quality-v1,quality-v1-runtime-downweight8,quality-v1-runtime-downweight-stable8-lrprotect `
  -ReferencePly @(
    "D:\Data\台扫模型260121_同一石膏模型旋转4次\台1\4475_4475-UpperJaw.ply",
    "<reference-2>.ply",
    "<reference-3>.ply",
    "<reference-4>.ply"
  ) `
  -OutputRoot dist\experiments-reference-ply
```

若运行时间或文件体积需要控制，先跑：

```powershell
.\tools\run_slam_experiments.ps1 `
  -Repeat 2 `
  -Cases cap80,quality-v1 `
  -ReferencePly @(
    "D:\Data\台扫模型260121_同一石膏模型旋转4次\台1\4475_4475-UpperJaw.ply",
    "<reference-2>.ply",
    "<reference-3>.ply",
    "<reference-4>.ply"
  ) `
  -OutputRoot dist\experiments-reference-ply-smoke
```

最终判断标准：

```text
只有当某策略在多个 reference PLY 上同时降低 RMSE / p95 / p99，
并且没有明显增加 invalid/borderline 风险，
才可以说它具备几何精度收益。
```

### 24.5 当前执行状态

截至 2026-05-06，当前分支的工作重心先从“继续发明新的内部 pair/downweight 变体”切换到“用外部 reference PLY 验证几何精度”。

当前阶段保留以下判断：

- 不继续在本阶段解决 `ICP successRate / relocFailure`，它是后续 tracking/reloc 稳定性大阶段。
- 不把 `PairErrPerWeight / FinalError` 的下降直接等同于几何精度提升。
- 不再做短期阈值微调或盲目扩大策略组合。
- 等 4 个高精度 reference PLY 路径齐全后，再运行外部几何验证矩阵。

当前分支已有 runner / 汇总脚本 / PLY 对比工具链的基础能力；下一步不是继续改策略，而是先让 reference PLY 对比结果给出外部证据。

### 24.6 2026-05-06 reference PLY 对比工具链落地

用户已提供 4 个高精度台扫 reference PLY：

```text
D:\Data\台扫模型260121_同一石膏模型旋转4次\ref-y-flip\ref-1.ply
D:\Data\台扫模型260121_同一石膏模型旋转4次\ref-y-flip\ref-2.ply
D:\Data\台扫模型260121_同一石膏模型旋转4次\ref-y-flip\ref-3.ply
D:\Data\台扫模型260121_同一石膏模型旋转4次\ref-y-flip\ref-4.ply
```

已升级 `tools\compare_ply_to_reference.py`：

- 支持 binary/ascii PLY vertex 读取。
- 支持 source 与 reference 坐标系不统一：PCA 多初值 + trimmed ICP 自动配准。
- 默认使用刚体配准，避免把真实几何尺度误差用 scale 掩盖。
- 可选 `--allow-scale` / `--allow-reflection` 仅作为诊断，不作为默认精度结论。
- 默认启用 `2.0-sigma` 粗大误差剔除，用于最终距离统计；同时保留 raw RMSE 与 sigma 保留比例，便于追溯。
- 增加点数有效阈值检查：source/reference 总点数、fit/eval 抽样点数、sigma 剔除后保留点数不足时直接报错。
- 支持 `--reference-dir`，可直接读取目录下全部 `*.ply` reference。
- 输出 `source_to_ref` 与 `ref_to_source` 双向最近邻距离统计：`mean / median / rmse / p95 / p99 / max`。
- 输出 0.10 / 0.20 / 0.50 / 1.00 mm 阈值内比例。
- 输出 `transform_scale / transform_det / icp_rmse / icp_inlier_fraction`，用于判断配准是否可信。
- 支持 `--transform-json` 保存每个 reference 的变换，支持 `--aligned-output-dir` 导出配准后的 source PLY 供人工检查。
- 支持 `--output` 直接写 UTF-8 文件，避免 Windows PowerShell 重定向导致中文路径乱码。

已升级 `tools\run_slam_experiments.ps1`：

- 只要提供 `-ReferencePly`，自动设置 `SLAM_SAMPLE_EXPORT_MESH=1`，重新开启 `AftOptFront.ply` 输出。
- 也支持 `-ReferencePlyDir`，自动使用目录下的 4 个 reference PLY。
- 无 reference PLY 时仍默认关闭 mesh 输出，避免无用 I/O 干扰内部日志实验。
- 增加 PLY 对比参数：`-PlyVoxel`、`-PlySamplePoints`、`-PlyEvalPoints`、`-PlyTrimFraction`、`-PlySigma`、`-PlySigmaIterations`、各类 `-PlyMin*Points`、`-PlyAllowScale`、`-PlyAllowReflection`。
- 对 `-ReferencePly` 做逗号分隔兼容，避免 4 个路径被误当成一个字符串。
- Python 对比失败时抛出错误，不再静默生成空 `ply_compare.csv`。

已升级 `tools\generate_experiment_report.ps1`：

- `PLY Reference Comparison` 增加 `AlignMode / AvgScale / AvgIcpInlier / within0.20mm` 等字段。
- 报告可直接用于比较不同策略在 4 个 reference PLY 上的外部几何误差排序。

工具链 smoke：

```text
D:\code\slam-group\dist\experiments-reference-ply-dev-smoke\20260506_150439
```

本次 smoke 只用于验证工具链，不用于判断策略优劣，因为该单次 `cap80` 运行日志分类为 `invalid`。但它已确认：

- `SlamSample` 在 `-ReferencePly` 场景下会重新导出 `AftOptFront.ply`。
- 4 个 reference PLY 均能完成刚体自动配准。
- `ply_compare.csv`、`ply_transform.json` 和报告中的 `PLY Reference Comparison` 均可生成。

`2.0-sigma` 与 reference 目录端到端 smoke：

```text
D:\code\slam-group\dist\experiments-reference-ply-sigma-smoke\20260506_152249
```

该 smoke 已确认：

- `-ReferencePlyDir` 能自动找到 4 个 reference PLY。
- `2.0-sigma` 后的主误差字段、raw RMSE、sigma keep fraction 均进入 `ply_compare.csv` 和 `report.md`。
- 点数阈值检查已参与执行。
- 本次 `cap80` 日志分类为 `borderline`，仍只作为工具链验证，不作为策略精度结论。

后续正式实验仍按 24.4 的候选矩阵执行，并只在多 reference、多轮、有效样本上做精度结论。

### 24.7 2026-05-06 reference PLY 首轮 4 策略矩阵

实验目录：

```text
D:\code\slam-group\dist\experiments-reference-ply-matrix\20260506_161619
```

执行策略：

```text
cap80
quality-v1
quality-v1-runtime-downweight8
quality-v1-runtime-downweight-stable8-lrprotect
```

执行口径：

- 每个策略 3 轮。
- 每轮输出 `AftOptFront.ply`。
- 每个输出点云与 4 个 reference PLY 做刚体配准。
- 最终距离统计默认使用 `2.0-sigma` 粗差剔除。
- 保留 raw RMSE、sigma keep fraction、双向距离统计。

#### 24.7.1 外部几何误差：全样本平均

全样本表示每个策略 3 轮 × 4 个 reference PLY，共 12 个 PLY comparison 样本。

| 策略 | S2R raw RMSE | S2R 2σ RMSE | S2R 2σ P95 | S2R 2σ P99 | R2S 2σ RMSE | R2S 2σ P95 | ICP RMSE |
|---|---:|---:|---:|---:|---:|---:|---:|
| `stable8LR` | 0.9462 | 0.5888 | 1.0411 | 1.1820 | 0.5012 | 0.8826 | 0.5083 |
| `downweight8` | 0.9839 | 0.5909 | 1.0484 | 1.1948 | 0.5029 | 0.8885 | 0.5119 |
| `quality-v1` | 0.9608 | 0.5944 | 1.0517 | 1.1944 | 0.5087 | 0.8981 | 0.5130 |
| `cap80` | 1.0074 | 0.6351 | 1.1180 | 1.2646 | 0.5746 | 1.0306 | 0.5514 |

外部误差初步排序：

```text
stable8LR ≈ downweight8 > quality-v1 > cap80
```

相对 `cap80`：

- `stable8LR` 的 S2R 2σ RMSE 下降约 7.3%。
- `downweight8` 的 S2R 2σ RMSE 下降约 7.0%。
- `quality-v1` 的 S2R 2σ RMSE 下降约 6.4%。

#### 24.7.2 SLAM 内部稳定性

| 策略 | valid / borderline / invalid | Avg ICP | Avg relocFailure | Avg FinalError | Avg PairErrPerWeight |
|---|---:|---:|---:|---:|---:|
| `cap80` | 1 / 1 / 1 | 86.97 | 13.33 | 0.0008502 | 0.0008715 |
| `quality-v1` | 2 / 0 / 1 | 87.90 | 13.33 | 0.0009055 | 0.0009374 |
| `downweight8` | 2 / 1 / 0 | 91.39 | 3.67 | 0.0008285 | 0.0008531 |
| `stable8LR` | 1 / 2 / 0 | 87.54 | 13.33 | 0.0008945 | 0.0009296 |

稳定性初步判断：

- `downweight8` 是本轮最均衡候选：外部几何误差接近最优，同时没有 invalid，ICP / relocFailure 也最好。
- `stable8LR` 外部几何误差最低，但 valid 样本只有 1 轮，其余 2 轮 borderline；不能只因 RMSE 最低就默认化。
- `quality-v1` 外部误差有改善，但出现 1 次 invalid。
- `cap80` 作为强约束对照，本轮外部误差和稳定性都不是最优。

#### 24.7.3 valid-only 参考口径

只看内部分类为 valid 的样本：

| 策略 | valid PLY comparisons | S2R 2σ RMSE | S2R 2σ P95 | R2S 2σ RMSE | R2S 2σ P95 |
|---|---:|---:|---:|---:|---:|
| `stable8LR` | 4 | 0.5612 | 0.9909 | 0.4553 | 0.7892 |
| `cap80` | 4 | 0.5930 | 1.0486 | 0.4949 | 0.8620 |
| `downweight8` | 8 | 0.6002 | 1.0652 | 0.5142 | 0.9129 |
| `quality-v1` | 8 | 0.6089 | 1.0787 | 0.5264 | 0.9366 |

注意：`stable8LR` 的 valid-only 样本只有 1 轮 × 4 refs，因此这个口径下的领先不能单独作为默认化依据。

#### 24.7.4 当前结论

这次 reference PLY 首轮矩阵第一次给出了外部几何指标上的正向证据：

```text
质量感知 pair/downweight 策略确实可能降低外部几何误差；
其中 downweight8 是当前最值得继续推进的候选；
stable8LR 是外部误差最低但稳定性证据不足的候选。
```

下一步不建议继续发明新策略，而应围绕这两个候选做复核：

- 扩大 `cap80 / downweight8 / stable8LR` 到更多轮数，确认排序能否复现。
- 对 `stable8LR` 重点看 borderline 的原因，避免外部 RMSE 好但运行稳定性不足。
- 如果只推进一个工程候选，优先考虑 `downweight8`，因为它在本轮同时改善外部误差、ICP、relocFailure，且没有 invalid。

### 24.8 2026-05-06 teeth-only reference PLY 重算

用户将 `ref-1.ply` 到 `ref-4.ply` 替换为“去除牙龈等部位、只保留关键牙齿”的新版 reference PLY。原全量 reference 已保留为：

```text
ref-1-all.ply
ref-2-all.ply
ref-3-all.ply
ref-4-all.ply
```

新版 teeth-only reference 点数：

| Reference | Vertex count |
|---|---:|
| `ref-1.ply` | 29444 |
| `ref-2.ply` | 28092 |
| `ref-3.ply` | 26245 |
| `ref-4.ply` | 24274 |

重算目录：

```text
D:\code\slam-group\dist\experiments-reference-ply-teethonly-recompare\20260506_170936
```

重算方式：

- 复用 `D:\code\slam-group\dist\experiments-reference-ply-matrix\20260506_161619` 下已保存的 12 个 `AftOptFront.ply`。
- 不重新运行 SlamSample。
- 每个输出点云重新对比 `ref-1.ply` 到 `ref-4.ply`。
- 使用刚体配准、`2.0-sigma` 粗差剔除。
- 因 teeth-only reference 与口扫输出范围不同，配准阶段改用 `trim-fraction=0.6`。

#### 24.8.1 指标口径变化

teeth-only reference 下，`source -> ref` 不再适合作为主精度指标：

```text
口扫输出 AftOptFront.ply 仍包含牙龈/非牙齿区域；
reference 只包含牙齿；
因此 source->ref 会把额外组织点当作误差，RMSE 可达约 3.6mm。
```

本轮主指标改为：

```text
ref -> source
```

含义是：高精度牙齿 reference 表面到口扫重建结果的最近邻距离，更接近“牙齿关键区域精度”。

#### 24.8.2 teeth-only ref：全样本平均

全样本表示每个策略 3 轮 × 4 个 reference PLY，共 12 个 PLY comparison 样本。

| 策略 | R2S raw RMSE | R2S 2σ RMSE | R2S 2σ Mean | R2S 2σ P95 | R2S 2σ P99 | R2S keep | S2R 2σ RMSE |
|---|---:|---:|---:|---:|---:|---:|---:|
| `cap80` | 0.5762 | 0.5279 | 0.4957 | 0.7934 | 0.8587 | 0.9589 | 3.6293 |
| `stable8LR` | 0.5715 | 0.5417 | 0.5094 | 0.8089 | 0.8730 | 0.9608 | 3.5992 |
| `downweight8` | 0.5720 | 0.5422 | 0.5098 | 0.8065 | 0.8723 | 0.9600 | 3.6494 |
| `quality-v1` | 0.5805 | 0.5509 | 0.5169 | 0.8258 | 0.8907 | 0.9601 | 3.6189 |

teeth-only ref 下的全样本外部误差排序：

```text
cap80 > stable8LR ≈ downweight8 > quality-v1
```

这与全量 reference 下的排序不同，说明 reference 裁剪范围会改变评价结论。

#### 24.8.3 valid-only 与 accepted 口径

valid-only：

| 策略 | valid PLY comparisons | R2S 2σ RMSE | R2S 2σ P95 |
|---|---:|---:|---:|
| `stable8LR` | 4 | 0.5410 | 0.8134 |
| `downweight8` | 8 | 0.5413 | 0.8042 |
| `cap80` | 4 | 0.5473 | 0.8185 |
| `quality-v1` | 8 | 0.5627 | 0.8442 |

accepted，即 valid + borderline：

| 策略 | accepted PLY comparisons | R2S 2σ RMSE | R2S 2σ P95 |
|---|---:|---:|---:|
| `cap80` | 8 | 0.5313 | 0.7958 |
| `stable8LR` | 12 | 0.5417 | 0.8089 |
| `downweight8` | 12 | 0.5422 | 0.8065 |
| `quality-v1` | 8 | 0.5627 | 0.8442 |

#### 24.8.4 当前修正结论（已被 24.10 再修正）

teeth-only reference 下，基于旧的点到点脚本曾得到：

- `cap80` 在全样本和 accepted 口径下的牙齿区域 R2S RMSE 最低。
- `downweight8` 与 `stable8LR` 仍没有 invalid，稳定性上优于 `cap80`，但 teeth-only R2S 几何误差没有优于 `cap80`。
- `quality-v1` 在 teeth-only ref 下不是优先候选。

该结论后续被 24.10 的 Open3D 面片距离重算修正。原因是：

```text
旧脚本使用点到点最近邻 + 粗配准；
对牙齿-only reference 这种裁剪后开放边界 mesh，不适合作为最终精度评估口径。
```

下一步若继续做外部验证，应先明确评价目标：

- 牙齿-only 精度优先：以 `R2S` 为主，重点比较 `cap80` 与 `downweight8`。
- 全口扫输出整体精度优先：继续使用全量 ref，并同时看 `S2R / R2S`。
- 工程默认策略优先：需要在 `cap80` 的牙齿精度优势与 `downweight8` 的稳定性优势之间做取舍。

### 24.9 2026-05-06 对齐第三方软件偏差统计口径

用户用专业第三方软件对 `03_cap80 / ref-1.ply` 做了手工评估，截图指标约为：

| 指标 | 第三方软件 |
|---|---:|
| RMS | 0.091 mm |
| Abs Avg | 0.046 mm |
| Avg | -0.023 mm |
| Median | -0.005 mm |
| 10 Percentile | -0.082 mm |
| 90 Percentile | 0.032 mm |
| `(90-10)/2` | 0.057 mm |

这与早期脚本的 `0.5mm` 级结果差异很大。原因已基本定位：

```text
旧脚本主要是点到点最近邻 + 粗配准；
第三方软件更接近面片到面片 / 点到三角面片距离 + 精配准 + 低精度数据排除。
```

已新增 Open3D 面片距离脚本：

```text
tools\compare_mesh_to_reference_open3d.py
```

该脚本支持：

- 读取 PLY face 三角面片。
- 先做 PCA/ICP 粗配准，再用 Open3D point-to-point / point-to-plane ICP 精配准。
- 使用 `RaycastingScene` 计算点到三角面距离。
- 输出 signed / unsigned 两套指标。
- 输出第三方软件常见统计项：`Min / Max / Median / Avg / Abs Avg / RMS / Std Dev / Var / Avg(+) / Avg(-) / 10 Percentile / 90 Percentile / (90-10)/2`。
- 支持 `--central-interval-percent`，用于探索第三方软件“百分比区间 / 排除低精度数据”口径。

在 `03_cap80 + ref-1.ply` 上，Open3D 面片距离 + point-to-point 精配准得到：

| 指标 | Open3D 面片距离 |
|---|---:|
| RMS | 0.096 mm |
| Abs Avg | 0.079 mm |
| Avg | -0.015 mm |
| Median | -0.014 mm |
| 10 Percentile | -0.140 mm |
| 90 Percentile | 0.112 mm |
| `(90-10)/2` | 0.126 mm |

RMS 已经接近第三方软件：

```text
第三方软件 RMS 0.091 mm
Open3D RMS 0.096 mm
```

但 `(90-10)/2` 仍偏大。进一步测试发现，如果对 signed distance 再取中心 50% 区间：

| 指标 | Open3D central 50% |
|---|---:|
| RMS | 0.043 mm |
| Abs Avg | 0.036 mm |
| 10 Percentile | -0.074 mm |
| 90 Percentile | 0.035 mm |
| `(90-10)/2` | 0.054 mm |

这与第三方软件的 `(90-10)/2=0.057mm` 非常接近。当前判断：

```text
第三方软件中的“排除低精度数据 / 百分比区间 80”并不等价于我们脚本里简单的 2σ；
它很可能还排除了边界、低质量区域或只对核心稳定区间统计 percentile。
```

后续若要让自动报告完全贴近第三方软件，需要继续对齐：

- signed distance 的符号定义：按 reference normal、target normal，还是最近三角面 normal。
- “排除低精度数据”的具体规则：边界、孔洞、低质量区域、非重叠区域。
- “百分比区间 80”的真实算法：是否先裁掉部分数据，再显示 10/90 percentile。
- 是否使用第三方软件导出的 `cast_model` 清理版，而不是原始 `AftOptFront.ply`。

### 24.10 2026-05-06 Open3D 面片距离重算策略矩阵

由于 24.9 已确认旧的点到点脚本会显著高估误差，本节用 Open3D 面片距离脚本重新审视此前 4 策略结论。

重算目录：

```text
D:\code\slam-group\dist\experiments-reference-ply-open3d-recompare\20260506_184351
```

重算方式：

- 复用 `20260506_161619` 矩阵下已保存的 12 个 `AftOptFront.ply`。
- 不重新运行 SlamSample。
- 使用 teeth-only `ref-1.ply` 到 `ref-4.ply`。
- 每个策略 3 轮 × 4 refs，共 12 个 mesh comparison 样本。
- 使用 Open3D 面片距离：粗配准 + point-to-point fine ICP + triangle surface distance。
- 主指标采用 signed `RMS`、`AbsAvg`、`(90-10)/2`。

#### 24.10.1 Open3D 全样本平均

| 策略 | RMS | AbsAvg | Avg | Median | P10 | P90 | `(90-10)/2` | Central80 `(90-10)/2` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `downweight8` | 0.0764 | 0.0644 | -0.0058 | -0.0123 | -0.1036 | 0.1041 | 0.1039 | 0.0798 |
| `quality-v1` | 0.0867 | 0.0726 | -0.0076 | -0.0082 | -0.1199 | 0.1057 | 0.1128 | 0.0863 |
| `stable8LR` | 0.0933 | 0.0772 | -0.0021 | 0.0023 | -0.1220 | 0.1136 | 0.1178 | 0.0890 |
| `cap80` | 0.0963 | 0.0793 | -0.0072 | -0.0033 | -0.1348 | 0.1120 | 0.1234 | 0.0914 |

Open3D 面片距离下的全样本排序：

```text
downweight8 > quality-v1 > stable8LR > cap80
```

这与 24.8 旧脚本下 “teeth-only ref 更支持 cap80” 的结论相反。当前应以后者为准：

```text
24.8 的 cap80 优势是旧点到点脚本导致的误判；
Open3D 面片距离更接近第三方软件，当前更可信。
```

#### 24.10.2 分 reference 排序

每个 reference 上，`downweight8` 的 RMS 都是最低：

| Ref | 最低 RMS 策略 | RMS |
|---|---|---:|
| `ref-1.ply` | `downweight8` | 0.0731 |
| `ref-2.ply` | `downweight8` | 0.0736 |
| `ref-3.ply` | `downweight8` | 0.0775 |
| `ref-4.ply` | `downweight8` | 0.0817 |

#### 24.10.3 valid-only 与 accepted 口径

valid-only：

| 策略 | valid mesh comparisons | RMS | AbsAvg | `(90-10)/2` | Central80 `(90-10)/2` |
|---|---:|---:|---:|---:|---:|
| `downweight8` | 8 | 0.0742 | 0.0628 | 0.1005 | 0.0769 |
| `quality-v1` | 8 | 0.0824 | 0.0698 | 0.1085 | 0.0853 |
| `stable8LR` | 4 | 0.0874 | 0.0733 | 0.1133 | 0.0875 |
| `cap80` | 4 | 0.0938 | 0.0784 | 0.1204 | 0.0917 |

accepted（valid + borderline）：

| 策略 | accepted mesh comparisons | RMS | AbsAvg | `(90-10)/2` | Central80 `(90-10)/2` |
|---|---:|---:|---:|---:|---:|
| `downweight8` | 12 | 0.0764 | 0.0644 | 0.1039 | 0.0798 |
| `quality-v1` | 8 | 0.0824 | 0.0698 | 0.1085 | 0.0853 |
| `cap80` | 8 | 0.0914 | 0.0764 | 0.1187 | 0.0893 |
| `stable8LR` | 12 | 0.0933 | 0.0772 | 0.1178 | 0.0890 |

#### 24.10.4 当前最终判断

基于更接近第三方软件的 Open3D 面片距离口径，当前结论应更新为：

```text
downweight8 是当前最优候选。
```

理由：

- 外部精度：RMS、AbsAvg、`(90-10)/2` 全样本均为最优。
- 分 reference：4 个 reference 上 RMS 均为最优。
- 稳定性：`2 valid / 1 borderline / 0 invalid`，没有 invalid。
- tracking：AvgICP 91.39，AvgRelocFailure 3.67，是本轮最好。

`cap80` 的角色从“牙齿-only 精度候选”修正为：

```text
强约束对照 baseline；
但在 Open3D 面片距离和稳定性上都不是最优。
```

后续如果要继续推进工程默认策略，应优先围绕 `downweight8` 做复验，而不是继续在 `cap80` 与 `stable8LR` 之间摇摆。

### 24.11 2026-05-06 downweight8 复验矩阵

为验证 24.10 的 `downweight8` 优势是否稳定复现，本节按更严格但收敛的口径复验：

```text
cap80
quality-v1-runtime-downweight8
```

实验目录：

```text
D:\code\slam-group\dist\experiments-reference-ply-open3d-downweight8-repeat\20260506_191845
```

执行口径：

- 原计划 8 轮，后按当前验证需要收敛为 3 轮。
- 每轮保存 `AftOptFront.ply`，共 2 策略 × 3 轮 = 6 个输出 mesh。
- 每个 mesh 对 teeth-only `ref-1.ply` 到 `ref-4.ply` 做 Open3D 面片距离，共 24 个 comparison。
- 本次主指标继续使用 reference-to-source signed surface distance，因为 source-to-reference 会被口扫输出中非牙齿区域放大。
- 旧点到点 `ply_compare.csv` 仅作为历史工具链产物，不作为本节结论依据。

日志稳定性：

| 策略 | Valid / Borderline / Invalid | AvgFinalError | AvgICP | AvgRelocFailure |
|---|---:|---:|---:|---:|
| `cap80` | 3 / 0 / 0 | 0.0009247 | 90.20 | 6.67 |
| `downweight8` | 2 / 1 / 0 | 0.0010619 | 87.77 | 10.67 |

Open3D accepted（valid + borderline）结果：

| 策略 | Runs | Comparisons | RMS | AbsAvg | `(90-10)/2` | Central80 `(90-10)/2` |
|---|---:|---:|---:|---:|---:|---:|
| `cap80` | 3 | 12 | 0.0852 | 0.0716 | 0.1116 | 0.0859 |
| `downweight8` | 3 | 12 | 0.1003 | 0.0833 | 0.1289 | 0.0961 |

Open3D valid-only 结果：

| 策略 | Runs | Comparisons | RMS | AbsAvg | `(90-10)/2` | Central80 `(90-10)/2` |
|---|---:|---:|---:|---:|---:|---:|
| `cap80` | 3 | 12 | 0.0852 | 0.0716 | 0.1116 | 0.0859 |
| `downweight8` | 2 | 8 | 0.1036 | 0.0855 | 0.1314 | 0.0977 |

分 reference accepted 结果也全部支持 `cap80`：

| Ref | `cap80` RMS | `downweight8` RMS |
|---|---:|---:|
| `ref-1.ply` | 0.0838 | 0.1031 |
| `ref-2.ply` | 0.0829 | 0.0968 |
| `ref-3.ply` | 0.0845 | 0.0986 |
| `ref-4.ply` | 0.0895 | 0.1029 |

#### 24.11.1 修正判断

本次复验没有支持 `downweight8` 优势稳定复现，反而显示：

```text
cap80 在本次 3 轮复验中同时赢得日志稳定性和 Open3D 外部几何指标。
```

因此，24.10 的“downweight8 是当前最优候选”应降级为：

```text
downweight8 曾在一批样本上表现最优，但收益存在批次波动，不能默认化；
cap80 仍是当前更稳的工程 baseline，也是下一轮对照必须保留的策略。
```

下一步如果继续推进，不应直接把 `downweight8` 合入默认策略。更稳妥的方向是：

- 固定 `cap80` 作为基线。
- 继续保留 `downweight8` 作为候选，但必须找出它“何时好、何时变差”的触发条件。
- 对比每轮 pose / group-pair 质量 / Open3D 误差，定位 downweight8 是否在某些扫描轨迹或 tracking 边界条件下削弱了关键约束。

### 24.12 2026-05-06 pair 策略 JSON 参数化

为避免继续依赖实验环境变量，本节将 pair 策略入口迁移到 `algPara.json`：

```json
"realTimeReg": {
  "pairStrategy": {
    "preset": "cap80"
  }
}
```

当前支持的主要 preset：

| preset | 含义 |
|---|---|
| `no-cap` | 不启用额外 pair 策略，使用默认行为 |
| `cap80` | 设置 `SLAM_PAIR_DISTANCE_CAP=80`，删除 `>80mm` selected pair |
| `quality-v1` | 启用 `distance_rank_v1` 与 long-range reserve |
| `downweight8` | 启用 `quality-v1 + low_weight_high_err_downweight_v1`，最多降权 8 个 group-pair |
| `stable8LR` | 启用 long-range aware stable downweight |
| `custom` | 使用显式字段，如 `qualityPolicy`、`runtimeQualityFilter`、`distanceCap` 等 |

实现方式：

- `GlobalRegistPar.h` 新增 `PairStrategyOption`。
- `ParamsJson.cpp` 从 `realTimeReg.pairStrategy` 解析 preset 和显式字段。
- `SlamInterface::Init()` 在 manager 初始化前应用 pair strategy。
- 当前底层 `OnePerGroupPair / ElementBasedRegistration` 仍复用既有 `SLAM_PAIR_*` 读取逻辑，因此 JSON 配置会先展开为这些底层开关。
- 如果 JSON 中没有 `pairStrategy`，则保留原环境变量 fallback，兼容旧实验。

runner 也已迁移：

- `tools/run_slam_experiments.ps1` 会为每个 case 生成 `algPara.case.json`。
- `SlamSample.exe` 运行时接收该临时配置文件路径。
- 因此实验切换也走 JSON，而不是只靠外部环境变量。

验收证据：

`cap80` smoke：

```text
D:\code\slam-group\log_jsonCap80Full_2026-05-06_20-37-43.log
```

关键日志：

```text
PairStrategyConfig: applied from JSON preset='cap80' ...
OnePerGroupPair::update: enabling selected-pair distance cap from SLAM_PAIR_DISTANCE_CAP=80
OnePerGroupPair::update distance-cap applied: cap=80
PairDiagnostics quality bucket d80_inf: selected=0
```

`downweight8` smoke：

```text
D:\code\slam-group\dist\experiments-json-pair-strategy-smoke\20260506_203914
```

关键日志：

```text
PairStrategyConfig: applied from JSON preset='downweight8' ...
OnePerGroupPair::update: enabling quality-aware policy from SLAM_PAIR_QUALITY_POLICY=distance_rank_v1
PairDiagnostics runtime quality downweight learned: ... downweightedGroupPairs=8 ... coef=0.35
PairDiagnostics runtime quality downweight applied: ... appliedPairs=30 ... coef=0.35
```

当前验收结论：

```text
pair 策略已经可以从 algPara.json / runner 生成的 algPara.case.json 参数化切换，
并且 cap80 与 downweight8 均已通过日志验证底层生效。
```
