# 分组优化方案设计 — DirectImpl 路径事实校准与方案库

**日期**: 2026-04-21（2026-04-28 二次修订）
**对象**: `TeethScanOptDirectImpl` 全局优化路径
**目标**: 在当前真实运行路径上验证并提升分组质量、约束质量与优化稳定性

---

## 0. 与 backup 原文的关系

`2026-04-21-grouping-optimization-design-backup.md` 的价值在于：它保留了较完整的候选方案库，包括降低角度阈值、累积角度分组、等间距分组、关键帧机制、多尺度分组、距离约束补充分组等方向。

但 backup 原文的一些事实基础已经过时或与当前源码不符，因此不能直接作为当前执行依据：

- `364` 帧仅 `3` 组，是历史现象，不是当前 DirectImpl 路径的最新观测。
- “只有 `angleDiffThr` 生效”已经不成立，当前日志中 `centerDiffThr` 和 `angleDiffThr` 都会触发分裂。
- DirectImpl 路径的参数入口不是 `algPara.json`，而是 `ConfigureTeethScanOptDirectImpl(...)` 运行时接口链路。
- `OnePerGroupPair` 不是“相邻组 + 中间帧代表”，当前实现会遍历所有组对，并按 frame center 距离贪心生成一对一跨组 frame pair。
- “分组越多，精度只升不降”过于乐观。过细分组可能带来噪声 pair、约束失衡、求解不稳定和耗时上升。

因此，本文件采用的原则是：

1. 当前事实、接口入口、配对逻辑以新版源码和最新日志为准。
2. backup 中仍可行的方案不删除，而是重新放入分阶段方案库。
3. 对原文中过度确定的收益预估改成实验假设，用日志指标验证。

---

## 1. 当前事实校准

### 1.1 当前运行路径

DirectImpl 全局优化路径为：

```text
SlamInterface::ConfigureTeethScanOptDirectImpl(...)
  -> FusionAlgoManagerTeeth::configure_teeth_scan_opt_direct_impl(...)
  -> TeethSLAM::configure_teeth_scan_opt_direct_impl(...)
  -> TeethScanOptDirectImpl / TeethScanOpt 参数
  -> TeethScanGrouper::group_by_pos(...)
  -> OnePerGroupPair::update(...)
  -> SparseSolver
```

`algPara.json` 中的 grouping 配置不能直接覆盖当前 DirectImpl 参数实验。若运行时阈值与 JSON 不一致，应优先检查 DirectImpl 接口实参和配置日志。

### 1.2 已验证的参数透传状态

`angleDiffThr` 运行时透传链路已经打通并验证。

最新验证日志：

- 日志文件：`D:\code\slam-group\log_2026-04-28_20-02-59.log`
- 测试参数：`centerDiffThr=30.0`，`angleDiffThr=30.0`
- 配置日志已出现：
  - `SlamSample: ConfigureTeethScanOptDirectImpl(... centerDiffThr=30, angleDiffThr=30 ...)`
  - `Configured TeethScanOptDirectImpl: ... centerDiffThr=30, angleDiffThr=30 ...`
- split 日志已出现：
  - `centerDiff ... > 30`
  - `angleDiff ... > 30`
- 未再出现旧阈值 `> 90` / `> 60`

本次运行的观测基线：

| 参数 | 结果 |
|------|------|
| 优化输入 | `441` frames |
| `OnePerGroupPair::update` 分组数 | `gInfo.size()=58` |
| split 总数 | `59` |
| center split | `52` |
| angle split | `7` |

说明：`30/30` 已明显增加分组数，但它是否提升最终优化质量还需要看 pair 分布、有效约束、位姿修正分布和耗时。

### 1.3 当前 `TeethScanGrouper` 分裂逻辑

源码位置：

- `src/Registration/Abstraction/Groupers/TeethScanGrouper.cpp`

当前 `group_by_pos(...)` 的分裂条件包括：

| 条件 | 比较对象 | 说明 |
|------|----------|------|
| `pairNum < adjPairNumThr` | 当前帧 vs 上一有效帧 | 相邻帧点对数过少则分裂 |
| `meanDis > adjMeanDisThr` | 当前帧 vs 上一有效帧 | 相邻帧平均法向距离过大则分裂 |
| `centerDiff > centerDiffThr` | 当前候选帧 vs 当前组内任一历史帧 | 组内空间跨度过大则分裂 |
| `angleDiff > angleDiffThr` | 当前候选帧 vs 当前组内任一历史帧 | 组内视角跨度过大则分裂 |

注意：`centerDiffThr` 和 `angleDiffThr` 并不是只比较相邻帧，而是将当前候选帧与当前组内已有帧逐一比较。因此降低阈值会约束每个组内部的最大空间/视角跨度。

### 1.4 当前 `OnePerGroupPair` 配对逻辑

源码位置：

- `src/Registration/Abstraction/RunningPairs/OnePerGroupPair.cpp`

当前逻辑：

- 遍历所有组对：`for g1 in [1..N), for g2 in [0..g1)`
- 对每个组对枚举两组内所有 frame center 距离
- 按距离从小到大贪心选择一对一 frame pair
- 每次 `update()` 清空并重建 pair 集合

因此：

- 分组数增加通常会增加跨组约束机会。
- 约束数量不是简单的 `groupNum - 1`。
- 当分组数过多时，所有组对配对可能引入远距离或低质量 pair，需要后续评估 pair 质量和数量上限。

---

## 2. 对 backup 方案的重新评估

### 2.1 更靠谱的部分

新版事实校准更靠谱，尤其是：

- 当前 DirectImpl 参数入口；
- `angleDiffThr` 透传能力；
- `centerDiffThr` 和 `angleDiffThr` 的真实 split 行为；
- `OnePerGroupPair` 的真实配对方式；
- 对“分组越多越好”的风险修正。

### 2.2 backup 中应保留的部分

backup 原文虽然事实基线旧了，但以下方案仍然可行：

- 降低 `angleDiffThr`；
- 调整 `centerDiffThr` / `adjMeanDisThr` / `adjPairNumThr`；
- 累积角度分组；
- 等间距分组；
- 关键帧机制；
- 多尺度 grouping。

这些方案不应删除，而应按风险和依赖关系重排。

---

## 3. 当前阶段判断

### Phase 0：接口打通

状态：已完成。

已将 `angleDiffThr` 加入 DirectImpl 配置链路，并在运行日志中验证生效。

### Phase 1：参数链路真实性验证

状态：已完成。

`centerDiffThr=30` 与 `angleDiffThr=30` 均已在 split 日志中体现。

### Phase 2：小范围 grouping 调优

状态：当前应进入。

先做小范围参数扫描，确认分组数量、pair 质量、求解稳定性和耗时之间的真实关系，再决定是否进入结构性改造。

### Phase 3：结构性改造

状态：候选，不应过早实施。

只有当参数扫描证明现有分裂条件和配对策略仍无法满足精度/稳定性目标时，再进入累积角度、等间距、关键帧、多尺度或 pair 策略改造。

---

## 4. 方案库

### 方案 A：阈值参数扫描（P1，优先）

这是 backup 中“降低 `angleDiffThr`”和“利用距离约束补充分组”的合并版。

当前不应再通过 `algPara.json` 验证，而应通过 `ConfigureTeethScanOptDirectImpl(...)` 传参。

最小 2x2 实验：

| 实验 | `centerDiffThr` | `angleDiffThr` | 目的 |
|------|-----------------|----------------|------|
| A1 | `90` | `60` | 当前默认/旧基线 |
| A2 | `30` | `60` | 单独观察 center 阈值影响 |
| A3 | `90` | `30` | 单独观察 angle 阈值影响 |
| A4 | `30` | `30` | 当前已验证配置，观察组合效果 |

建议记录指标：

- 输入/参与优化 frame 数；
- `gInfo.size()`；
- 每组帧数分布；
- split 总数以及各原因数量；
- `OnePerGroupPair` 初始 pair 数；
- 有效 pair 数；
- SparseSolver 迭代次数和最终误差；
- 每帧位姿修正量分布；
- 删除帧数量；
- 全局优化耗时；
- back-field re-fusion 耗时。

风险：

- 阈值过低可能导致组过多、每组过小、pair 噪声增加。
- 当前所有组对配对会放大组数变化带来的 pair 数量变化。

### 方案 B：累积角度分组（P2，保留）

核心思想：除了限制组内任意两帧的最大视角跨度，还可以追踪扫描过程中的累积旋转量，到达阈值后主动分裂。

适用场景：

- 参数扫描后仍发现长连续扫描段没有被合理切开；
- 当前 `angleDiffThr` 的“组内任意帧跨度”逻辑不能很好表达沿牙弓缓慢运动的累计路径长度；
- 需要更稳定地控制每组覆盖的运动量。

实现要点：

- 使用相邻帧视角变化累加，或使用当前组 anchor 到当前帧的相对旋转；
- 分裂后重置累计量或更新 anchor；
- `acos(dot)` 前应将 dot clamp 到 `[-1, 1]`；
- 需要和现有 `angleDiffThr` 区分命名，例如 `cumulativeAngleThr`。

风险：

- 累积噪声可能导致过早分裂；
- 与现有组内跨度阈值可能重复，需要明确优先级；
- 需要新增配置、日志和实验项。

### 方案 C：等间距分组（P2，保留为基线/调试模式）

核心思想：按固定帧数分组，例如每 `N=30` 帧一组。

适用场景：

- 作为 ablation baseline，判断“更多且均匀的组”本身是否改善优化；
- 当前运动特征阈值过于敏感或过于依赖数据质量时，用作对照实验；
- 快速验证 pair/solver 对分组数量的响应。

不建议直接作为默认生产策略，因为它不理解扫描运动、重叠度和质量变化。

风险：

- 可能在真实运动突变处跨组；
- 不适应不同扫描速度；
- 会掩盖现有运动/距离阈值的诊断价值。

### 方案 D：pair 质量与配额控制（P2，新增补充）

由于当前 `OnePerGroupPair` 遍历所有组对，分组数增加后，pair 数和远距离 group-pair 的影响都可能上升。若 2x2 实验显示组数增加但优化质量没有改善，应优先检查 pair 质量，而不是继续盲目细分。

可选改造：

- 记录每个组对生成的 pair 数；
- 记录 pair 的 center distance 分布；
- 对过远组对设置距离上限；
- 对每个组对设置 top-k pair 上限；
- 按空间距离或重叠质量筛选 pair；
- 将低质量 pair 的过滤原因写入日志。

风险：

- 过强的 pair 过滤会削弱闭环/跨区域约束；
- 需要与 solver 收敛指标一起评估。

### 方案 E：关键帧机制（P3，长期）

核心思想：从全量 frame 中选出代表性关键帧参与主要优化，再将位姿修正传播或插值回非关键帧。

可选关键帧策略：

- 均匀采样；
- 平移/旋转超过阈值；
- 重叠度下降；
- pair 质量下降；
- frame 质量或表面覆盖变化。

风险：

- 当前 DirectImpl 路径是全量 frame 优化，关键帧机制会改变优化问题本身；
- 插值/传播策略可能引入新的位姿误差；
- 需要较完整的回归评估。

### 方案 F：多尺度 grouping（P3，长期）

核心思想：先粗分组，再在组内细分，形成多层级约束。

可能流程：

1. 粗层：较大的 `centerDiffThr` / `angleDiffThr` 获得区域级组；
2. 细层：较小阈值或等间距获得局部子组；
3. 优化：先局部、再区域、最后全局，或将多层约束一起进入 solver。

风险：

- 需要修改 grouping、pair 构造和 solver 调度；
- 工程复杂度高；
- 若 Phase 2 参数扫描已经足够，不应进入该方案。

---

## 5. 推荐执行路线

### 当前立即执行：P1 参数扫描

先完成 `90/60`、`30/60`、`90/30`、`30/30` 四组实验。

目标不是直接证明某个阈值最好，而是分离两个问题：

1. `centerDiffThr` 和 `angleDiffThr` 分别如何影响分组数量和 split 分布；
2. 分组数增加后，pair 数量、pair 质量、solver 收敛和最终位姿修正是否同步改善。

### 若 P1 结果良好

继续细化阈值，例如：

| `centerDiffThr` | `angleDiffThr` |
|-----------------|----------------|
| `45` | `30` |
| `60` | `30` |
| `30` | `45` |
| `45` | `45` |

### 若 P1 组数增加但质量不提升

优先进入方案 D，检查 pair 质量和配额控制。

### 若 P1 仍无法获得合理组分布

再进入方案 B 或方案 C：

- B 用于真实运动驱动分组；
- C 用于建立均匀分组对照基线。

### 若仍无法满足精度目标

再考虑方案 E / F。关键帧和多尺度是长期结构改造，不应和阈值扫描混在同一阶段推进。

---

## 6. 下一步计划

1. 补充或确认日志中能输出每组帧数分布、pair 总数、有效 pair 数和 solver 收敛摘要。
2. 运行 `90/60`、`30/60`、`90/30`、`30/30` 四组实验。
3. 汇总每组实验的：
   - frame 数；
   - group 数；
   - group size 分布；
   - split 原因统计；
   - pair 数与有效 pair 数；
   - solver 迭代/误差；
   - 位姿修正分布；
   - 优化与 re-fusion 耗时。
4. 根据结果决定：
   - 继续阈值细扫；
   - 进入 pair 质量控制；
   - 实现累积角度或等间距分组对照；
   - 暂不进入关键帧/多尺度结构改造。

---

## 7. 初轮 2x2 实验结果（2026-04-28）

本轮实验通过环境变量覆盖 DirectImpl 阈值，未修改 exe 调用参数：

- `SLAM_DIRECT_CENTER_DIFF_THR`
- `SLAM_DIRECT_ANGLE_DIFF_THR`

同时在 `OnePerGroupPair` 中补充了 pair 统计日志：

- `groupSize[min, avg, max]`
- `groupPairs`
- `candidateFramePairs`
- `selectedPairs`
- `selectedDistance[min, avg, p95, max]`

### 7.1 结果表

| 配置 | 日志 | 优化帧数 | 组数 | 组大小 min/avg/max | split(center/angle) | groupPairs | candidatePairs | selectedPairs | validPairs/ratio | pairDist avg/p95/max | finalError | poseChanged | reFusion |
|------|------|----------|------|--------------------|---------------------|------------|----------------|---------------|------------------|----------------------|------------|-------------|----------|
| `90/60` | `log_2026-04-28_20-26-40.log` | `459` | `11` | `2 / 41.73 / 163` | `1 / 8` | `55` | `86232` | `1149` | `205 / 17.84%` | `37.34 / 73.18 / 98.80` | `0.001734394` | `296 / 459` | `2794 ms` |
| `30/60` | `log_2026-04-28_20-28-39.log` | `453` | `60` | `1 / 7.55 / 41` | `59 / 0` | `1770` | `99014` | `6773` | `518 / 7.65%` | `44.46 / 74.25 / 98.51` | `0.0008239078` | `442 / 453` | `2826 ms` |
| `90/30` | `log_2026-04-28_20-31-16.log` | `466` | `21` | `5 / 22.19 / 88` | `0 / 20` | `210` | `99090` | `2496` | `302 / 12.10%` | `37.14 / 71.17 / 93.40` | `0.0009235754` | `378 / 466` | `3220 ms` |
| `30/30` | `log_2026-04-28_20-36-22.log` | `458` | `61` | `1 / 7.51 / 38` | `57 / 5` | `1830` | `101729` | `7386` | `522 / 7.07%` | `45.32 / 75.99 / 96.53` | `0.0008438398` | `448 / 458` | `3095 ms` |

说明：曾有一次 `30/30` 异常运行只进入 `258` 帧且 ICP success rate 约 `42%`，该样本不作为 2x2 对比依据。本表使用重跑后的 `log_2026-04-28_20-36-22.log`。

### 7.2 初步判断

1. `centerDiffThr=30` 对分组数和 pair 数的提升最明显。
   - `90/60 -> 30/60`：组数 `11 -> 60`，selectedPairs `1149 -> 6773`，finalError `0.001734394 -> 0.0008239078`。

2. `angleDiffThr=30` 单独也有效，但提升幅度小于 center 阈值。
   - `90/60 -> 90/30`：组数 `11 -> 21`，selectedPairs `1149 -> 2496`，finalError `0.001734394 -> 0.0009235754`。

3. `30/30` 的 pair 数最多，但 finalError 没有明显优于 `30/60`。
   - `30/60`：selectedPairs `6773`，finalError `0.0008239078`。
   - `30/30`：selectedPairs `7386`，finalError `0.0008438398`。
   - 这说明更多 pairs 不必然继续改善误差，后续应关注 pair 质量与配额。

4. pair 距离分布显示 `30/60` 和 `30/30` 的平均 pair 距离更大。
   - `90/60` avg `37.34`
   - `30/60` avg `44.46`
   - `30/30` avg `45.32`
   - 这支持后续进入 pair 质量分析，而不是只追求更高 group/pair 数。

5. selected pair 增长不等于有效约束等比例增长。
   - `90/60 -> 30/60`：selectedPairs `1149 -> 6773`，约 `5.89x`；validPairs `205 -> 518`，约 `2.53x`；valid ratio `17.84% -> 7.65%`。
   - `30/60 -> 30/30`：selectedPairs `6773 -> 7386`，增加 `613`；validPairs `518 -> 522`，只增加 `4`；valid ratio `7.65% -> 7.07%`。
   - 这说明新增 pair 中有大量没有变成有效约束，或者有效性/权重不足以继续改善 finalError。

### 7.3 下一步

短期建议：

1. 以 `30/60` 作为当前候选基线，因为它在本轮中误差最低、pair 数显著增加，且不额外引入过多 angle split。
2. 暂时搁置进一步阈值细扫，例如 `45/60`、`60/60`、`30/45`、`45/45`。原因是本轮已经证明阈值能显著影响 group/pair 数，继续小步调参的边际信息有限，当前更值得把精力放到 pair 质量和结构性方案上。
3. 优先补 pair 质量诊断：按 group-pair 统计 selected pair 数和 pair distance 分布，定位远距离 pair 是否影响优化。
4. 下一阶段优先考虑 pair 配额/距离过滤实验；如果 pair 质量控制仍不能解释或改善结果，再进入累积角度、等间距分组、关键帧或多尺度方案。

---

## 8. Pair 质量与配额控制论证

### 8.1 为什么从 pair 数量转向 pair 质量

此前关注 pair 数量是必要的，因为旧基线 `90/60` 只有 `11` 组、`1149` 个 selectedPairs，约束明显偏少。2x2 实验证明降低阈值确实能显著增加 group/pair 数，并改善 finalError。

但当前阶段的事实已经变了：`30/60` 已经把 selectedPairs 提升到 `6773`，finalError 降到 `0.0008239078`；继续到 `30/30` 虽然 selectedPairs 增加到 `7386`，finalError 却没有继续改善。这意味着当前瓶颈不再是“有没有足够 pair”，而是“新增 pair 是否形成了高质量、均衡、对 solver 有贡献的约束”。

源码链路也支持这个判断：

- `OnePerGroupPair` 会遍历所有 group-pair，并在每个 group-pair 内按 center distance 贪心选择一组不重复 frame pair。
- `PairInfo` 只保存 `site1`、`site2` 和对应点类型，不保存 pair distance、group-pair id、候选排名或预估重叠度。
- `ElementBasedRegistration` 会通过 `next_buf(&pInfo, -1)` 一次取出全部 selected pairs，再计算对应点。
- 只有生成了足够对应点并通过 active、groupCut、filter 等条件的 pair，才会使 `buffer.valid=true`。
- 最终误差按 `buffer.err / buffer.weight` 汇总，实际贡献取决于有效对应点数量、权重和矩阵条件，而不是 selectedPairs 总数。

因此后续优化目标应从“增加 selectedPairs”调整为“提高有效 pair 的比例、覆盖分布和约束质量”。

### 8.2 当前证据

| 配置 | selectedPairs | validPairs | valid ratio | finalError |
|------|---------------|------------|-------------|------------|
| `90/60` | `1149` | `205` | `17.84%` | `0.001734394` |
| `30/60` | `6773` | `518` | `7.65%` | `0.0008239078` |
| `90/30` | `2496` | `302` | `12.10%` | `0.0009235754` |
| `30/30` | `7386` | `522` | `7.07%` | `0.0008438398` |

关键观察：

- `30/60` 相比 `90/60` 明显改善，说明增加分组和 pair 数是有效方向。
- `30/30` 相比 `30/60` 多出 `613` 个 selectedPairs，但第一轮 validPairs 只多 `4`，说明新增 pair 的边际有效性很低。
- `30/60` 和 `30/30` 的 selectedDistance avg/p95 更高，说明更多 group-pair 被纳入后，远距离 pair 占比可能上升。
- 如果远距离 pair 最终大多无效，它们主要增加计算成本；如果部分远距离 pair 有效但重叠差/误差大，则可能给 solver 引入噪声约束。

### 8.3 需要先补的观测量

在真正过滤 pair 之前，应先补充诊断日志，避免把有价值的闭环约束误删。

建议新增观测：

- selectedPairs 与 validPairs 的对应关系：按 group-pair 统计 selected/valid/validRatio。
- valid 与 invalid 的距离分布：分别记录 distance min/avg/p95/max。
- 每个 valid pair 的对应点数量和 weight 分布：用于判断“有效但很弱”的 pair。
- 每个 group-pair 对 solver 的贡献：至少记录 valid pair 数、总 weight、平均 err。
- group-pair 的空间距离或 group center distance：判断远距离 group-pair 是否主要贡献无效 pair。
- 排名前后的边际收益：例如按 center distance 排名的前 K 个 pair 与后续 pair 的 validRatio 差异。

### 8.4 可验证假设

当前不急于实现过滤，先用日志验证以下假设：

- 假设 H1：`30/30` 新增的 pair 主要来自远距离或低重叠 group-pair，validRatio 很低。
- 假设 H2：某些 group-pair 贡献大量 selectedPairs，但 validPairs 很少，属于计算成本型噪声。
- 假设 H3：少量远距离 group-pair 可能提供闭环约束，不能简单用全局 distance cap 一刀切。
- 假设 H4：每个 group-pair 内贪心选择过多 frame pair 后，后续 pair 的边际收益快速下降。
- 假设 H5：finalError 对 pair 数量已经进入平台期，继续改善要靠 pair 分布和权重，而不是更细阈值。

### 8.5 实验阶梯

Tier 0：诊断优先，不改变行为。

- 在 `OnePerGroupPair` 中保留 pair distance、group-pair id、组大小和 pair 排名统计。
- 在 `ElementBasedRegistration` 中汇总 selected -> valid 的转化，记录 validRatio、weight、err、对应点数量。
- 目标是回答：哪些 group-pair 贡献了真正有效的约束。

Tier 1：过滤 dry-run，只打日志不改变 pair。

- 模拟 distance cap，例如 `60/70/80/90`，统计如果启用会保留/删除多少 selectedPairs 和 validPairs。
- 模拟 per group-pair top-k，例如 `k=1/2/3/5`，统计会损失多少 validPairs。
- 目标是先评估风险，尤其保护少量高价值远距离闭环 pair。

Tier 2：实际 distance cap 实验。

- 只在 dry-run 显示远距离 pair 大量无效时启用。
- 优先用可配置参数控制，并输出过滤原因。
- 对比 `30/60` 基线的 finalError、validPairs、耗时和 poseChanged。

Tier 3：实际 per group-pair 配额实验。

- 对每个 group-pair 限制最多保留 top-k 个 pair。
- 目标是降低冗余 pair 和计算成本，同时保留 group-pair 覆盖。
- 重点观察 validPairs 是否基本不变、finalError 是否稳定、calculate cost 是否下降。

Tier 4：组合策略。

- 仅当单独 distance cap 或 top-k 不够时，再组合使用。
- 候选策略：近距离 group-pair 允许更多 top-k，远距离 group-pair 只保留最优 top-k 或需要更严格的重叠/对应点门槛。
- 组合策略必须通过 dry-run 先证明不会破坏有效闭环。

### 8.6 推荐下一步

当前推荐进入 Tier 0，而不是继续短期阈值微调，也不是立即修改 pair 行为。

最小实现目标：

1. 在 pair 构造阶段为每个 selected pair 保留诊断信息：`site1/site2`、`g1/g2`、center distance、group-pair 内排名。
2. 在对应点生成后汇总每个 group-pair 的 `selectedPairs`、`validPairs`、validRatio、valid distance 分布、weight 和 err。
3. 使用 `30/60` 作为候选基线重跑一次，确认哪些 group-pair 产生有效约束。
4. 再用 `30/30` 重跑一次，重点看新增 group-pair/pair 是否主要无效。
5. 若诊断证明新增 pair 边际收益低，再进入 Tier 1 dry-run 配额/距离过滤。

---

## 9. Tier 0 诊断实现与结果（2026-04-29）

本轮只增加诊断，不改变 pair 选择和 solver 行为。

新增诊断链路：

- `PairInfo` 增加诊断字段：`diagGroup1`、`diagGroup2`、`diagRankInGroupPair`、`diagSelectedInGroupPair`、`diagDistance`。
- `OnePerGroupPair` 在生成 selected pair 时写入 group-pair id、组内选择排名和 center distance。
- `ElementBasedRegistration` 在对应点生成阶段记录每个 selected pair 是否真正产生约束、对应点数量、weight 和 err。
- 新增日志：`PairDiagnostics summary`、`PairDiagnostics distance`、`PairDiagnostics group-pair summary`、`invalid-heavy group-pairs`、`weight-heavy group-pairs`。

注意：本节 `validPairs` 是 per selected pair 的严格诊断口径；7.1 表中的旧 `validPairs` 来自原先 buffer/block 统计，二者不能直接混用。

### 9.1 运行结果

| 配置 | 日志 | 优化帧数 | 组数 | groupPairs | candidatePairs | selectedPairs | validPairs/ratio | groupPairs(valid/noValid) | distance avg selected/valid/invalid | distance p95 valid/invalid | finalError | reFusion |
|------|------|----------|------|------------|----------------|---------------|------------------|---------------------------|--------------------------------------|----------------------------|------------|----------|
| `30/60` | `log_2026-04-29_09-24-23.log` | `431` | `55` | `1485` | `88928` | `5768` | `1245 / 21.58%` | `393 / 1092` | `44.08 / 26.79 / 48.83` | `59.64 / 75.21` | `0.0008903462` | `2498 ms` |
| `30/30` | `log_2026-04-29_09-21-35.log` | `442` | `61` | `1830` | `94624` | `6940` | `1436 / 20.69%` | `466 / 1364` | `44.59 / 27.37 / 49.09` | `62.34 / 76.79` | `0.0009319843` | `2511 ms` |

补充：`log_2026-04-29_09-19-26.log` 是一次 `30/60` 异常 run，优化帧数 `427`、finalError `0.0160534619`，不作为本轮主要对比依据。该异常更像运行时 tracking/reloc 波动，因为同一代码随后重跑 `30/60` 恢复到 `0.0008903462`。

### 9.2 诊断结论

1. 新增 pair 的边际收益仍然有限。
   - `30/60 -> 30/30`：selectedPairs `5768 -> 6940`，增加 `1172`。
   - validPairs `1245 -> 1436`，增加 `191`。
   - finalError `0.0008903462 -> 0.0009319843`，没有改善。

2. valid pair 明显集中在更近距离。
   - `30/60`：valid avg `26.79`，invalid avg `48.83`；valid p95 `59.64`，invalid p95 `75.21`。
   - `30/30`：valid avg `27.37`，invalid avg `49.09`；valid p95 `62.34`，invalid p95 `76.79`。
   - 这强烈支持下一步做 distance cap dry-run，而不是立即修改真实 pair 行为。

3. 大量 group-pair 没有有效贡献。
   - `30/60`：`1485` 个 selected group-pairs 中，`1092` 个没有 valid pair。
   - `30/30`：`1830` 个 selected group-pairs 中，`1364` 个没有 valid pair。
   - 这说明当前遍历所有 group-pair 的策略带来了大量计算型噪声。

4. 仍不能简单“一刀切”删除远距离 pair。
   - `30/30` 的 weight-heavy group-pairs 中仍出现 validDistAvg 约 `44.59` 的高权重有效 group-pair。
   - 因此真实过滤前必须先做 dry-run，估算不同 distance cap 会误删多少 valid/高权重 pair。

### 9.3 下一步

进入 Tier 1 dry-run，不改变行为，只在日志中模拟过滤效果。

建议先实现两类 dry-run：

1. Distance cap dry-run：模拟 `60 / 70 / 80 / 90`，统计每个 cap 会保留/删除多少 selectedPairs、validPairs、valid weight、valid group-pairs。
2. Per group-pair top-k dry-run：模拟 `k=1 / 2 / 3 / 5`，统计每个 k 会保留/删除多少 selectedPairs、validPairs、valid weight、valid group-pairs。
3. 组合 dry-run：只在前两者结果明确后，再模拟“近距离放宽、远距离收紧”的组合策略。

进入真实过滤的门槛：

- 删除大量 invalid pair；
- validPairs 和 valid weight 损失很小；
- valid group-pair 覆盖不明显下降；
- 不误删少量远距离高权重 group-pair。

---

## 10. Tier 1 dry-run 结果（2026-04-29）

本轮只模拟过滤，不改变实际 selected pair。目标是判断 distance cap 和 per group-pair top-k 哪个更值得进入真实实验。

### 10.1 Distance cap dry-run

| 配置 | 日志 | selectedPairs | validPairs | validWeight | cap | droppedSelected | droppedValid | droppedValidWeight | droppedOnlyValidGroupPairs |
|------|------|---------------|------------|-------------|-----|-----------------|--------------|--------------------|----------------------------|
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `993683` | `60` | `1760` | `107` | `28156` | `20` |
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `993683` | `70` | `673` | `30` | `5437` | `8` |
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `993683` | `80` | `160` | `6` | `425` | `3` |
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `993683` | `90` | `13` | `1` | `15` | `1` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `1032291` | `60` | `1646` | `79` | `19476` | `21` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `1032291` | `70` | `637` | `21` | `3299` | `10` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `1032291` | `80` | `181` | `5` | `168` | `4` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `1032291` | `90` | `20` | `1` | `16` | `1` |

结论：

- `distanceCap=80` 是当前最稳妥的真实实验入口。它能删除约 `160-181` 个 selected pair，但只损失 `5-6` 个 valid pair，valid weight 损失低到 `168-425`。
- `distanceCap=70` 仍有实验价值，但更像压力测试。它删除的 selected pair 明显更多，同时会损失 `21-30` 个 valid pair 和 `3299-5437` valid weight。
- `distanceCap=60` 过于激进，直接损失 `79-107` 个 valid pair，不应作为优先真实方案。
- `distanceCap=90` 太保守，几乎不改变行为，只适合当作 sanity check。

### 10.2 Top-k dry-run

| 配置 | 日志 | selectedPairs | validPairs | topK | droppedSelected | droppedValid | droppedValidWeight | droppedOnlyValidGroupPairs |
|------|------|---------------|------------|------|-----------------|--------------|--------------------|----------------------------|
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `1` | `5483` | `1124` | `709464` | `37` |
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `2` | `4208` | `828` | `503016` | `14` |
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `3` | `3218` | `608` | `372027` | `7` |
| `30/60` | `log_2026-04-29_09-30-27.log` | `7079` | `1505` | `5` | `1808` | `304` | `175149` | `1` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `1` | `5296` | `1069` | `715068` | `28` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `2` | `4120` | `802` | `501775` | `16` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `3` | `3217` | `600` | `364441` | `8` |
| `30/30` | `log_2026-04-29_09-32-28.log` | `6892` | `1459` | `5` | `1810` | `310` | `176812` | `1` |

结论：

- 单独 top-k 不适合作为下一步真实行为。即使 `topK=5`，也会损失约 `304-310` 个 valid pair 和约 `17.5万` valid weight。
- top-k 仍可作为后续组合策略的一部分，但需要先区分近距离/远距离 group-pair，不能全局一刀切。

### 10.3 Tier 1 结论

下一步进入 Tier 2，但只启用 `distanceCap=80` 的真实过滤实验，并且必须通过运行时开关控制。`distanceCap=70` 暂列为第二优先级压力测试；top-k 暂不进入真实行为。

---

## 11. Tier 2 distance cap 实验（2026-04-29）

实现方式：

- 新增环境变量 `SLAM_PAIR_DISTANCE_CAP`。
- 不设置该变量时，`OnePerGroupPair` 保持原行为。
- 设置为正数时，只在 `OnePerGroupPair` 已经完成贪心 selected pair 后，删除 `diagDistance > cap` 的 pair。
- 该实现刻意匹配 Tier 1 dry-run 口径，避免先过滤候选 pair 导致贪心选择路径变化。

### 11.1 真实运行记录

| 配置 | 日志 | 优化帧数 | groupPairs | rawSelectedPairs | keptSelectedPairs | droppedSelectedPairs | validPairs/ratio | validWeight | finalError | poseChanged | reFusion |
|------|------|----------|------------|------------------|-------------------|----------------------|------------------|-------------|------------|-------------|----------|
| `30/60 + cap80` | `log_2026-04-29_09-38-12.log` | `442` | `1540` | `6428` | `6280` | `148` | `1317 / 20.97%` | `940949` | `0.0008171495` | `433 / 442` | `3071 ms` |
| `30/60 no cap` | `log_2026-04-29_09-40-35.log` | `469` | `1830` | `7483` | `7483` | `0` | `1623 / 21.69%` | `1097513` | `0.0008153968` | `459 / 469` | `2910 ms` |
| `30/60 + cap70` | `log_2026-04-29_09-44-49.log` | `472` | `1770` | `7494` | `6786` | `708` | `1587 / 23.39%` | `1073412` | `0.0008590146` | `462 / 472` | `2885 ms` |
| `30/60 + cap80` | `log_2026-04-29_09-46-47.log` | `441` | `1540` | `6016` | `5886` | `130` | `1266 / 21.51%` | `881814` | `0.0008931889` | `431 / 441` | `2866 ms` |
| `30/60 no cap` | `log_2026-04-29_09-54-22.log` | `447` | `1653` | `6753` | `6753` | `0` | `1466 / 21.71%` | `995292` | `0.0008167486` | `437 / 447` | `2853 ms` |
| `30/60 + cap80` | `log_2026-04-29_09-56-30.log` | `473` | `1540` | `6665` | `6502` | `163` | `1435 / 22.07%` | `971896` | `0.0008813356` | `463 / 473` | `2847 ms` |
| `30/60 no cap` | `log_2026-04-29_10-02-05.log` | `476` | `1830` | `7524` | `7524` | `0` | `1726 / 22.94%` | `1168075` | `0.0009522704` | `468 / 476` | `3019 ms` |
| `30/60 + cap80` | `log_2026-04-29_10-05-13.log` | `462` | `1540` | `6614` | `6452` | `162` | `1402 / 21.73%` | `906778` | `0.0008027800` | `453 / 462` | `2787 ms` |

补充异常样本：

| 配置 | 日志 | 现象 | 判断 |
|------|------|------|------|
| `30/60 no cap` | `log_2026-04-29_09-48-53.log` | 早期和中段大量 `ReLOC failed at fine_regist`，`ICP_SUMMARY successRate=81.54%`，finalError `0.0088629609` | 不作为 pair 策略对照，只用于说明当前 SlamSample 运行波动会污染实验 |
| `30/60 + cap80` | `log_2026-04-29_10-03-23.log` | `ICP_SUMMARY successRate=76.07%`，`relocFailure=48`，优化帧数只有 `407`；finalError `0.0010045003` 虽未跳到 `1e-2`，但 tracking 状态明显异常 | 不作为 cap80 对照样本；后续只用于定位运行波动来源 |

注意：这些运行不是严格同轨对照。实际进入优化的帧数不同（`441-476`），分组数也不同（`1540-1830` group-pairs），所以不能只凭 finalError 判定 cap80 或 cap70 绝对优劣。

### 11.2 有效运行判定

当前 SlamSample 运行存在明显波动，因此后续日志先分层，再比较 pair 策略：

- 有效样本：finalError 保持在 `1e-3` 以内或附近，`ICP_SUMMARY successRate >= 85%`，没有长段连续 ReLOC 失败。
- 边界样本：finalError 正常，但 `ICP_SUMMARY successRate` 接近下限或 `relocFailure` 偏高。可以保留观察，但不单独作为结论依据。
- 异常样本：finalError 跳到 `1e-2` 量级，或 `ICP_SUMMARY successRate < 85%`，或日志出现长段 ReLOC/track failure。只记录现象，不参与 cap/no-cap 优劣判断。

按这个口径，`log_2026-04-29_09-48-53.log` 和 `log_2026-04-29_10-03-23.log` 是异常样本；`log_2026-04-29_09-54-22.log` finalError 正常，但 `ICP_SUMMARY successRate=87.02%`、`relocFailure=11`，暂按边界有效样本处理；`log_2026-04-29_09-56-30.log`、`log_2026-04-29_10-02-05.log`、`log_2026-04-29_10-05-13.log` 属于有效样本。

### 11.3 首轮判断

- `cap80` 已被证明能按开关生效：日志出现 `SLAM_PAIR_DISTANCE_CAP=80` 和 `distance-cap applied`，实际删除约 `130-163` 个 selected pair。
- `cap80` 没有引发明显优化崩坏。四轮有效 finalError 分别为 `0.0008171495`、`0.0008931889`、`0.0008813356` 和 `0.0008027800`，都处在此前正常 `30/60` 运行的同量级区间。
- `cap80` 的主要价值目前不是显著降低 finalError，而是以极低有效约束损失删除一批远距离低价值 pair。
- `cap70` 会更强地删除 pair：本轮删掉 `708` 个 selected pair，valid ratio 从常见 `~21%` 提升到 `23.39%`，但 finalError `0.0008590146` 没有明显优于 cap80/no-cap 正常样本。因此它目前只保留为压力测试，不应作为默认候选。
- 由于运行帧数、ReLOC 状态和 ICP success rate 波动明显，下一步不应马上固化任何过滤策略，而应先建立“有效运行判定”和更稳定的对照方式。

### 11.4 下一步

优先级如下：

1. 不再继续盲目堆叠 `cap80`/no-cap 重复运行。现有样本已经足够说明 `cap80` 低风险但收益不决定性。
2. `cap80` 保持为 off-by-default 实验开关；`cap70` 暂不继续推进，除非需要做更强过滤压力测试。
3. 暂不做全局 top-k 真实过滤。全局 top-k 已在 dry-run 中证明会误伤大量 valid pair。
4. 下一步进入组合策略 dry-run：近距离 group-pair 保留全部，远距离 group-pair 才施加 top-k 或 cap，重点看能否在不损失 valid weight 的前提下继续减少 selected pair。
5. 如果后续要把 distance cap 给产品路径使用，应从环境变量迁移到 DirectImpl 配置接口或 alg 参数结构，并保留关闭开关。

---

## 12. Tier 4 组合策略 dry-run（2026-04-29）

### 12.1 实现方式

本轮只新增诊断日志，不改变实际 selected pair：

- `bandTopK=d70_all_d80_k5`：`distance <= 70` 保留全部，`70 < distance <= 80` 每个 group-pair 只保留前 `5` 个，`distance > 80` 删除。
- `bandTopK=d60_all_d80_k5`：`distance <= 60` 保留全部，`60 < distance <= 80` 每个 group-pair 只保留前 `5` 个，`distance > 80` 删除。
- `bandTopK=d50_all_d70_k5_d80_k3`：`distance <= 50` 保留全部，`50 < distance <= 70` 保留前 `5` 个，`70 < distance <= 80` 保留前 `3` 个，`distance > 80` 删除。

设计动机：全局 top-k 会误伤大量近距离有效 pair，因此先保护近距离约束，只压缩远距离 group-pair 内部的冗余 pair。

### 12.2 dry-run 结果

第一轮日志：`log_2026-04-29_10-11-16.log`，配置 `30/60 no cap`，有效运行，`ICP_SUMMARY successRate=88.59%`，finalError `0.0009288487`。

使用 iter 1 诊断口径：selectedPairs `7202`，validPairs `1587`，validWeight `1096142`。

| 策略 | keptSelected | droppedSelected | keptValid | droppedValid | keptValidWeight | droppedValidWeight | droppedOnlyValidGroupPairs |
|------|--------------|-----------------|-----------|--------------|-----------------|--------------------|----------------------------|
| `distanceCap=80` | `7053` | `149` | `1583` | `4` | `1096055` | `87` | `3` |
| `bandTopK=d70_all_d80_k5` | `6888` | `314` | `1578` | `9` | `1095059` | `1083` | `3` |
| `bandTopK=d60_all_d80_k5` | `6605` | `597` | `1560` | `27` | `1089471` | `6671` | `4` |
| `bandTopK=d50_all_d70_k5_d80_k3` | `6179` | `1023` | `1525` | `62` | `1077174` | `18968` | `5` |

第二轮日志：`log_2026-04-29_10-13-48.log`，配置 `30/60 no cap`，有效运行，`ICP_SUMMARY successRate=89.07%`，finalError `0.0008155943`。

使用 iter 1 诊断口径：selectedPairs `7230`，validPairs `1577`，validWeight `1076867`。

| 策略 | keptSelected | droppedSelected | keptValid | droppedValid | keptValidWeight | droppedValidWeight | droppedOnlyValidGroupPairs |
|------|--------------|-----------------|-----------|--------------|-----------------|--------------------|----------------------------|
| `distanceCap=80` | `7063` | `167` | `1571` | `6` | `1076385` | `482` | `2` |
| `bandTopK=d70_all_d80_k5` | `6914` | `316` | `1564` | `13` | `1075109` | `1758` | `2` |
| `bandTopK=d60_all_d80_k5` | `6655` | `575` | `1551` | `26` | `1072082` | `4785` | `3` |
| `bandTopK=d50_all_d70_k5_d80_k3` | `6256` | `974` | `1524` | `53` | `1061838` | `15029` | `4` |

### 12.3 初步判断

- `bandTopK=d70_all_d80_k5` 是目前最值得继续验证的组合方案。两轮中它相比 `distanceCap=80` 多删除约 `149-165` 个 selected pair，只额外损失 `5-7` 个 valid pair 和约 `996-1276` valid weight。
- `bandTopK=d60_all_d80_k5` 开始明显误伤有效约束，额外损失 `23` 个 valid pair 和约 `6584` valid weight，暂不进入真实行为。
- `bandTopK=d50_all_d70_k5_d80_k3` 过于激进，删除 selected pair 很多，但 valid/weight 损失已经不可忽略。
- 下一步可以把 `bandTopK=d70_all_d80_k5` 实现为 off-by-default 环境变量控制的真实过滤开关，先跑 1-2 轮实际行为验证 finalError 和 tracking 是否稳定。

---

## 13. Tier 4 组合策略真实实验（2026-04-29）

### 13.1 实现方式

新增环境变量 `SLAM_PAIR_BAND_TOPK_POLICY`，默认不设置时保持原行为。当前支持：

- `d70_all_d80_k5`
- `d60_all_d80_k5`
- `d50_all_d70_k5_d80_k3`

当前只推荐实验 `d70_all_d80_k5`。若同时设置 `SLAM_PAIR_DISTANCE_CAP` 和 `SLAM_PAIR_BAND_TOPK_POLICY`，两个过滤会叠加；为了对照清晰，实验时应一次只打开一种过滤策略。

### 13.2 真实运行记录

| 配置 | 日志 | 优化帧数 | groupPairs | rawSelectedPairs | keptSelectedPairs | droppedSelectedPairs | validPairs/ratio | validWeight | finalError | ICP successRate | relocFailure | 判断 |
|------|------|----------|------------|------------------|-------------------|----------------------|------------------|-------------|------------|-----------------|--------------|------|
| `30/60 + bandTopK=d70_all_d80_k5` | `log_2026-04-29_10-17-30.log` | `443` | `1540` | `6538` | `6240` | `298` | `1381 / 22.13%` | `958468` | `0.0009650834` | `86.24%` | `17` | 边界有效：finalError 正常，但 tracking 偏弱 |
| `30/60 + bandTopK=d70_all_d80_k5` | `log_2026-04-29_10-19-27.log` | `462` | `1770` | `7280` | `6961` | `319` | `1596 / 22.93%` | `1103612` | `0.0010539296` | `89.44%` | `7` | 有效样本 |

### 13.3 当前判断

- `bandTopK=d70_all_d80_k5` 的真实过滤链路已打通，日志出现 `band-topk applied`，实际删除约 `298-319` 个 selected pair。
- 该策略相对 `cap80` 能多删一批远距离 group-pair 内的冗余 pair，validRatio 维持在 `22%` 左右，没有出现 solver 崩坏。
- 但 finalError 没有明显优于 no-cap 或 cap80 的正常样本，第一轮还伴随 tracking 偏弱。因此它目前只能作为“可继续验证的实验开关”，不应默认启用。
- 下一步若继续推进，应优先解决运行波动/样本可比性问题，或增加自动日志汇总脚本，再做更多重复实验；不建议继续扩大过滤强度。

---

## 14. 日志自动汇总工具（2026-04-29）

为避免继续手工摘日志，新增本地工具：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\summarize_slam_logs.ps1 -Path ".\log_2026-04-29_*.log"
```

脚本输出 Markdown 表格，字段包括：

- `Config`：自动识别 `no-cap`、`cap80`、`cap70`、`bandTopK=...`。
- `Class`：按当前实验口径标记 `valid`、`borderline`、`invalid`。
- `Frames`、`GroupPairs`、`RawSelected`、`KeptSelected`、`DroppedSelected`。
- `ValidPairs`、`ValidRatio`、`ValidWeight`、`FinalError`。
- `IcpSuccessRate`、`RelocFailure`。

判定规则：

- `invalid`：`finalError >= 0.01`，或 `ICP successRate < 85%`。
- `borderline`：`ICP successRate < 88%`，或 `relocFailure >= 10`。
- `valid`：未触发上述条件。

注意：脚本按“最后一次 pair update / 最后一次 optimizer iter”的口径取值，因此个别 `selectedPairs`、`droppedSelectedPairs` 会与前面手工表中使用首轮诊断口径的数字略有差异。后续新实验统一以该脚本输出为准。

当前自动汇总后的阶段判断：

- `cap80`：有效样本中 finalError 仍与 no-cap 同量级，不能证明提升精度；但可稳定删除约 `160` 个远距离 selected pair。
- `bandTopK=d70_all_d80_k5`：能删除约 `300+` 个 selected pair，validRatio 略升；但 finalError 仍未优于 no-cap/cap80 正常样本，暂不默认启用。
- 当前最主要的不确定性仍是 SlamSample tracking/ReLOC 波动，不是 pair 过滤开关本身。

---

## 15. 高精度 PLY 基准验证工具（2026-04-29）

为进入真实精度验证，新增工具链和内部诊断。

### 15.1 PLY 对比工具

脚本：

```text
tools/compare_ply_to_reference.py
```

功能：

- 读取 SLAM 输出 PLY 和一个或多个高精度 reference PLY。
- 使用刚性 ICP 将 SLAM 输出对齐到 reference。
- 输出 source-to-reference 与 reference-to-source 最近邻距离统计。
- 指标包括 mean、median、RMSE、p95、p99、max，以及 ICP fitting RMSE。

示例：

```powershell
python .\tools\compare_ply_to_reference.py `
  --source ".\AftOptFront.ply" `
  --reference "D:\Data\台扫模型260121_同一石膏模型旋转4次\台1\4475_4475-UpperJaw.ply" `
  --format markdown
```

轻量自测结果：当前 `AftOptFront.ply` 对 `4475_4475-UpperJaw.ply` 可完成对齐与统计，低采样测试得到 source-to-reference RMSE 约 `1.33 mm`，p95 约 `2.38 mm`。该数值只用于证明工具链跑通，不能作为最终精度结论。

如果提供 4 个 reference PLY，可以一次传入：

```powershell
python .\tools\compare_ply_to_reference.py `
  --source ".\AftOptFront.ply" `
  --reference "ref1.ply" "ref2.ply" "ref3.ply" "ref4.ply" `
  --format csv
```

### 15.2 自动实验 runner

脚本：

```text
tools/run_slam_experiments.ps1
```

功能：

- 自动运行固定策略组合：`no-cap`、`cap80`、`bandTopK-d70`。
- 每轮运行后归档 `log_*.log`、`AftOptFront.ply`、`AftOptBack.ply`、`Paused.ply`、`PausedBfOpt.ply`。
- 自动生成 `runs.csv`、`log_summary.md`、`log_summary.csv`、`log_summary_by_config_valid.md`、`report.md`。
- 如果传入 reference PLY，会对每轮 `AftOptFront.ply` 自动执行高精度 PLY 对比，输出 `ply_compare.csv`。

示例：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\run_slam_experiments.ps1 `
  -Build `
  -Repeat 3 `
  -Cases no-cap,cap80,bandTopK-d70 `
  -ReferencePly "D:\Data\台扫模型260121_同一石膏模型旋转4次\台1\4475_4475-UpperJaw.ply"
```

输出目录：

```text
dist/experiments/<timestamp>/
  runs.csv
  log_summary.md
  log_summary.csv
  log_summary_by_config_valid.md
  report.md
  01_no-cap/
    console.log
    log_*.log
    AftOptFront.ply
    AftOptBack.ply
    ply_compare.csv
  01_cap80/
  01_bandTopK-d70/
  ...
```

### 15.3 日志汇总增强

`tools/summarize_slam_logs.ps1` 已支持两类新能力：

1. 过滤样本：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\summarize_slam_logs.ps1 `
  -Path ".\log_2026-04-29_*.log" `
  -IncludeClass valid
```

2. 按策略聚合：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\summarize_slam_logs.ps1 `
  -Path ".\log_2026-04-29_*.log" `
  -IncludeClass valid `
  -SummaryByConfig
```

聚合表会输出每个策略的样本数、平均 selected/valid/finalError/ICP successRate/relocFailure，以及新增内部诊断字段。

### 15.4 SLAM 内部诊断增强

新增日志：

1. 位姿调整分布：

```text
TeethSLAM::global_optimization: PoseDeltaDiagnostics translationMm[...], rotationDeg[...], thresholds[...]
```

用途：

- 看优化是否只做小范围平滑，还是出现少数异常大位姿跳变。
- 记录 translation / rotation 的 p50、p95、p99、max。
- 记录 `trans>1mm/5mm/10mm` 和 `rot>1deg/5deg` 的帧数。

2. group-pair 覆盖：

```text
PairDiagnostics group-pair coverage: selectedToValidGroupPairPct=..., validGroupCoverage=..., activeGroups=..., validConstraintGroups=..., isolatedActiveGroups=...
```

用途：

- 看 selected group-pair 中有多少真正产生有效约束。
- 看所有 active groups 是否都被有效约束覆盖。
- 检测是否存在没有任何有效约束的孤立组。

3. 有效约束图连通性：

```text
PairDiagnostics constraint graph: validEdges=..., components=..., largestComponentGroups=..., largestComponentPct=...
```

用途：

- 验证优化图是否连通。
- 如果 `components > 1` 或 `largestComponentPct` 明显小于 100%，说明 pair 策略可能破坏了全局约束图。

验证样本：`log_2026-04-29_11-55-01.log` 已确认上述三类日志均出现；本轮 no-cap 样本中有效约束图 `components=1`、`largestComponentPct=100%`，但 tracking 为 borderline。

### 15.5 Markdown 报告生成

新增：

```text
tools/generate_experiment_report.ps1
```

runner 会自动调用它生成 `report.md`。也可手动执行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\generate_experiment_report.ps1 `
  -ExperimentDir ".\dist\experiments\<timestamp>"
```

报告包含：

- Run Inventory：每轮运行的 case、耗时、日志路径。
- Log Summary：逐样本日志指标。
- Accepted Samples By Config：按策略聚合后的 accepted 样本对比。
- PLY Reference Comparison：高精度 PLY 对比聚合结果。
- Interpretation Checklist：判断“精度提升”必须满足的条件。

### 15.6 后续验收口径

有高精度 reference 后，pair 策略是否“提升优化精度”应优先看：

- `AftOptFront.ply` 到 4 个 reference 的 RMSE / p95 / p99 是否下降。
- 四个 reference 下的排名是否一致，而不是只在单个 reference 上变好。
- `log_summary.csv` 中样本必须是 `valid` 或至少不是明显 `invalid`。
- 若几何误差下降但 `ICP successRate`、`relocFailure` 明显变差，应判定为不稳定，不直接接受。
- 若几何误差不下降，但 pair 数减少、validWeight 损失很小，则只能算计算/降噪收益，不能宣称精度提升。

---

## 16. 验证体系独立文档

本文件已较长，后续关于“如何判断 grouping / pair 策略是否真的提升精度”的验证体系、实验矩阵、内部一致性指标、PLY reference 对比和报告生成流程，单独沉淀到：

```text
docs/plans/2026-04-29-grouping-validation-and-experiment-plan.md
```

后续实验优先更新该验证计划文档，避免本设计文档继续膨胀。
