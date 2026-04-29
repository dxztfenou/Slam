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
