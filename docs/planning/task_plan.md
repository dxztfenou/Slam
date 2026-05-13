# 粒子粗配准（ParticleTrack）调参与优化计划

日期：2026-05-09

## 背景

两篇诊断文档已确认：

1. ICP 失败首要根因是粒子粗配准初值不准（81.25% 失败帧来自 `particle` 初值）。
2. 当前粗配准参数 `particleCube=(7,7,3)`、`particleDis=(2,2,0.1)` 硬编码在 `TeethSLAM::ini()` 中，不可通过 JSON 配置。
3. 失败帧集中出现在 276-296 区间，但具体场景特征（快移/平滑/反光/低重叠）尚未逐帧确认。
4. 用户希望先优化/调参现有粒子粗配准，不直接替换算法。
5. 用户需要帮忙搭建 A/B 对比实验环境。

## 目标

1. 将粒子粗配准关键参数提为 JSON 可配置项。
2. 增加粗配准质量诊断日志，使失败帧场景可追溯。
3. 明确可调参数列表、合理范围、优化方向。
4. 搭建 A/B 对比实验环境，量化参数调整效果。

## 阶段

| 阶段 | 状态 | 内容 |
|---|---|---|
| 1 | complete | 参数提取：将硬编码粒子参数提为 JSON 可配置 |
| 2 | complete | 诊断增强：在 ParticleTrack 输出 roughResidual、粒子覆盖率、最优粒子 ID 等指标 |
| 3 | complete | 受控计时实验：idle 机器上 baseline+dense × 01/03/04 × 14 轮 |
| 4 | complete | 调参实验：设计参数矩阵并运行 A/B 对比 |
| 5 | complete | 结果评估：对比 ICP successRate、roughResidual、tracking failure rate |
| 6 | complete | 第三项验证：用 Open3D 面片距离检查最终 `AftOptFront.ply` 几何精度是否随 particle-dense 改善 |
| 7 | complete | Pareto 报告：受控计时汇总 t6-controlled-timing-summary.csv，dense +0.899ms/+4.59% successRate |

## 当前已落地的实验 case

`tools/run_slam_experiments.ps1` 已支持以下粒子粗配准 A/B case：

| case | particleCubeDistribution | particleDis | particleTrackPtAfterSample | 用途 |
|---|---|---|---:|---|
| `particle-baseline` | `[7,7,3]` | `[2.0,2.0,0.1]` | 1500 | 当前默认基线 |
| `particle-wide` | `[9,9,3]` | `[3.0,3.0,0.15]` | 1500 | 扩大搜索范围，验证快移/大跳变失败 |
| `particle-dense` | `[9,9,3]` | `[1.0,1.0,0.05]` | 2000 | 提高搜索精度，验证弱几何/平滑区域错配 |

推荐命令：

```powershell
pwsh -File tools/run_slam_experiments.ps1 -Repeat 1 -Cases "particle-baseline,particle-wide,particle-dense" -OutputRoot "dist/experiments-particle-track" -StartIdx 0 -EndIdx 500 -Build
```

## 2026-05-09 执行计划：500 帧三组 A/B 实验

### 实验隔离方式

本轮不使用 git worktree。原因：三组实验只改变 `track` 下的 JSON 参数，不改变 C++ 代码；使用 worktree 会引入额外构建、路径和日志管理成本。

采用方式：

```text
同一份已编译 SlamSample.exe
  + 基础配置 SlamSample/algPara.json
  + run_slam_experiments.ps1 为每个 case 生成独立 algPara.case.json
  + 每个 case 独立输出 console.log / log_*.log / report 记录
```

### 实验命令

```powershell
pwsh -File tools/run_slam_experiments.ps1 `
  -Repeat 1 `
  -Cases "particle-baseline,particle-wide,particle-dense" `
  -OutputRoot "dist/experiments-particle-track" `
  -StartIdx 0 `
  -EndIdx 500 `
  -Build
```

### 观察指标

1. 运行稳定性：三组 `ExitCode` 是否均为 0。
2. ICP 总体：`IcpSuccessRate`、`IcpMetricSuccessCount`、`IcpMetricFailureCount`。
3. 失败原因：`ret7_no_correspondence`、`ret7_low_overlap`、失败段是否仍集中在 `276-296`。
4. 粒子粗配准：`PARTICLE_TRACK_METRIC` 的 residual 分布、selectedParticles、resampleParticles。
5. 成本影响：三组 `DurationSeconds` 与日志中每帧耗时是否显著变化。

### 判定逻辑

- 若 `particle-wide` 明显降低低重叠/无对应点失败，说明当前主要问题是搜索范围不足。
- 若 `particle-dense` 改善 residual 但耗时上升明显，说明精细度有帮助但需要进一步优化粒子数量。
- 若两者都无改善，则下一步优先分析失败帧场景特征，并考虑运动先验或两阶段 coarse-to-fine 粒子策略。

## 2026-05-09 第二轮执行计划：dense 收益拆分

### 目标

在确认 `particle-dense` 优于 baseline 后，继续拆分收益来源，判断最小有效改动组合。

### 对照矩阵

| case | cube | dis | samplePoints | 目的 |
|---|---|---|---:|---|
| `particle-baseline` | `[7,7,3]` | `[2,2,0.1]` | 1500 | 基线 |
| `particle-dense-1500` | `[9,9,3]` | `[1,1,0.05]` | 1500 | 看 dense 是否主要来自粒子间距 |
| `particle-dense-7cube` | `[7,7,3]` | `[1,1,0.05]` | 1500 | 看 cube 扩大是否必要 |
| `particle-dense` | `[9,9,3]` | `[1,1,0.05]` | 2000 | 当前最优候选 |

### 当前阶段性判断

- 若 `particle-dense-1500` 与 `particle-dense-7cube` 接近，则 cube 扩大收益有限。
- 若 `particle-dense` 继续明显优于前两者，则 samplePoints=2000 是强正向因素。
- 若后续 `particle-dense-7cube-2000` 接近 `particle-dense`，则优先保留更小 cube 的方案作为默认候选。

## 2026-05-11 第三轮执行计划：跨数据集验证

### 目标

把单数据集结论推广到多数据集，验证 `particle-dense` 是否稳定优于 `particle-dense-7cube-2000`。

### 数据集

- `output260128_CastModel_bareEquip_01`
- `output260128_CastModel_bareEquip_03`
- `output260128_CastModel_bareEquip_04`

### 对照组

| case | cube | dis | samplePoints |
|---|---|---|---:|
| `particle-dense` | `[9,9,3]` | `[1,1,0.05]` | 2000 |
| `particle-dense-7cube-2000` | `[7,7,3]` | `[1,1,0.05]` | 2000 |

### 当前阶段性判断（更新）

- 若 `particle-dense` 在多个数据集上持续优于 `particle-dense-7cube-2000`，则 `[9,9,3]` 不是偶然收益，而是默认候选的必要组成部分。
- 若优势在多个数据集上都稳定存在，则 1000 帧验证可以后置，不需要立即扩帧。

## 2026-05-11 第四轮执行计划：dense 稳定性验证

### 目标

验证 `particle-dense` 作为默认候选参数时，在不同数据集上的波动范围是否可接受。

### 实验设置

- case：仅 `particle-dense`
- 数据集：`01 / 03 / 04`
- 帧数：`500`
- 重复次数：`3`

### 判定目标

- 若单数据集 `successRate std <= 1%` 且 `relocFailure` 基本为 0，则可视为稳定；
- 若某个数据集出现明显退化或 ReLOC 失败，则优先分析该数据集的失败段，再决定是否需要 1000 帧扩展验证。

## 2026-05-11 第五轮计划：referFrame 局部质量机制

### 目标

从参数实验转入机制改进：针对 `04` 中后段 currentFrame 有效几何突变、overlap 断裂的问题，设计并验证 referFrame 局部质量预警。

### 分阶段实施

| 阶段 | 行为 | 目标 |
|---|---|---|
| 1 | 只加 `REFER_QUALITY_METRIC` 诊断 | 验证指标能否提前标记 `04` 的失败/脆弱区间 |
| 2 | qualityWeak 时提前标记 re-reference | 不改变 ICP gate，只改变参考帧更新策略 |
| 3 | ret7 + qualityWeak 时立即 ReLOC | 减少连续失败簇，不等待 fail count 超阈值 |

### 推荐优先实现

先实现阶段 1，不改变行为。若诊断无法解释 `04`，不要进入阶段 2。

### 阶段 1 实施结论

阶段 1 已完成：`REFER_QUALITY_METRIC` 已加入 `record_icp_frame_metrics()`，仅输出诊断，不改变 tracking 行为。

验证结果：

- 构建通过：`cmake --build "dist/build" --config Release --target SlamSample`。
- 04 片段实验通过：`dist/experiments-refer-quality-04/20260511_164458`，`particle-dense` exit=0。
- frame `100` 失败时被标记为 `qualityWeak=true`，且 `currValidRatioToRecent=0.1850`、`overlapFix=0`、`overlapMove=0`。
- frame `101/102` 仍成功但也被标记为 `qualityWeak=true`，说明该指标能捕获“尚未失败但局部质量已经脆弱”的状态。

当前进入阶段 2 的前置条件基本成立，但触发策略必须保守：不应单帧 `qualityWeak` 立即改变行为，建议先统计完整 `04` 第 3 轮的覆盖率/误报率，再实现连续弱质量或 `ret7 + qualityWeak` 触发。

### 阶段 2 推荐执行顺序

基于 `04` 片段统计，当前不建议先做“成功帧 qualityWeak 立即 re-reference”。推荐顺序改为：

1. **阶段 2A：失败后补救**
   - 触发：fine ICP 返回 ret7，并且 `qualityWeak=true` 或 `overlapFix/overlapMove≈0`。
   - 行为：立即尝试 ReLOC / re-reference，不等待 `_icpFailTime` 累积到阈值。
   - 理由：当前样本 4/4 失败帧都满足，且不会影响成功帧。

2. **阶段 2B：成功帧预警**
   - 触发：连续 2 帧或 5 帧内 3 帧满足 `qualityWeak && overlapFix < 0.08`。
   - 行为：先只记录 `action=mark`，不默认 re-reference。
   - 理由：当前样本成功触发率低，但还未证明能稳定减少后续失败。

### 复核后的当前状态

该方向先暂停并回退 C++ 实现。

原因：`REFER_QUALITY_METRIC` 对解释失败有帮助，但作为继续工程化的实时机制收益一般；成功帧也会被标弱，直接触发行为风险偏高，而保守触发又主要退化成失败后补救。考虑到现有 `ICP_METRIC` 已能提供 `corrCount / overlapFix / overlapMove / referValid / currValid`，后续可直接基于现有指标做离线分析或失败后补救，不必保留新增诊断链路。

当前状态：

- `REFER_QUALITY_METRIC` C++ 代码已回退；
- 文档保留实验和论证结论；
- 第二阶段 re-reference / ReLOC 触发不再继续实现；
- 后续优先回到更直接的 `ret7_no_correspondence` 失败后补救或 ReLOC 阈值分析。

## 前序文档

- `docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md`
- `docs/2026-05-06-tracking-refactor-thoughts.md`
- `docs/tracking_overview.md`


## 2026-05-12：粒子 timing 与 successRate 帕累托分析

### 任务状态

| # | 任务 | 状态 | 说明 |
|---|------|------|------|
| T1 | Case 定义核查（baseline/dense/wide） | **done** | 仅 baseline+dense 已实现；3 个中间 case 缺失 |
| T2 | Case 配置实现 | **done** | pareto_analysis.ps1 完成（168 行） |
| T3 | 现有历史数据汇总 | **done** | extract_timing.ps1 运行 13 个 experiment dirs → existing_timing_data.csv（30 行） |
| T4 | Idle-machine 受控计时实验 | **done** | 已完成 14 轮 × 2 case × 3 数据集的受控顺序运行 |
| T5 | 多轮 Pareto 矩阵 | **done** | 最终矩阵仅使用已定义的 `particle-baseline` / `particle-dense`；中间 case 未定义，未纳入最终结论 |
| T6 | Timing 提取验证 | **done** | `t6-controlled-timing-summary.csv` 生成 8 行 clean summary |
| T7 | 最终帕累托报告 | **done** | `t6-controlled-analysis.txt` 为权威最终分析；`preliminary_pareto.md` 仅保留为历史参考 |
| T8 | 规划文档同步更新 | **done** | findings.md / progress.md / task_plan.md 均已更新 |

### Final verification 修复状态

- F2（数据完整性）：原失败来自历史/初步产物中的 `Dataset=unknown` 与 baseline 非零 delta；最终受控 summary 仅含 `01/03/04/ALL`，baseline delta 为空。
- F3（可复现性）：最终矩阵有意约束为 2 个已定义 case（`particle-baseline` / `particle-dense`）；`particle-wide` 已因严重劣化排除，3 个中间 case 未定义且不伪造补测。
- F4（范围忠实度）：`preliminary_pareto.md` 已标记为 historical/superseded；最终结论仅基于 `t6-controlled-*`，不混入 dataset 02、mesh 精度或历史 preliminary rows。

### 最终结论（基于受控计时数据）

> `particle-dense`：总体约 **+0.899ms/帧**，换取 **+4.59% successRate** 提升，效率约 **5.106 %/ms**。  
> 权威产物：`.sisyphus/evidence/particle-efficiency-tradeoff/t6-controlled-timing-summary.csv` 与 `t6-controlled-analysis.txt`。

## 2026-05-12：后续参数测试计划（默认 dense、旧 baseline 与新候选）

### 测试目标

1. 复验当前默认参数 `particle-dense` 相对旧默认 `particle-baseline` 的稳定收益。
2. 单独统计 ReLOC 维度，避免把 ICP successRate 误判为 ReLOC successRate。
3. 在有必要时探索少量新参数，寻找“成功率接近 dense、耗时低于 dense”的折衷点。

### 必测对照组

| case | particleCubeDistribution | particleDis | particleTrackPtAfterSample | 目的 |
|---|---:|---:|---:|---|
| `particle-baseline` | `[7,7,3]` | `[2.0,2.0,0.1]` | 1500 | 旧默认 / 低耗时基线 |
| `particle-dense` | `[9,9,3]` | `[1.0,1.0,0.05]` | 2000 | 当前默认 / 成功率优先候选 |

### 候选探索组（按顺序启用，不一次性扩大矩阵）

| case | particleCubeDistribution | particleDis | particleTrackPtAfterSample | 假设 |
|---|---:|---:|---:|---|
| `particle-dense-1500` | `[9,9,3]` | `[1.0,1.0,0.05]` | 1500 | 保留密粒子，降低采样点数，尝试降耗时 |
| `particle-dense-7cube-2000` | `[7,7,3]` | `[1.0,1.0,0.05]` | 2000 | 保留密间距和 2000 点，缩小搜索 cube 降低粒子数 |
| `particle-mid` | `[9,9,3]` | `[1.5,1.5,0.075]` | 1800 | 在 baseline 与 dense 之间寻找折衷点 |

> 注意：上述探索组若要执行，需先补齐 `tools/run_slam_experiments.ps1::Get-CaseParticleTrackConfig` 中对应 case，避免 `$null` 配置导致无效实验。

### 指标与验收标准

- Tracking：`IcpSuccessRate / Success / Failure / avgTrackMs / p95TrackMs`。
- ReLOC：`ReLOC attempt count / ReLOC success count / ReLOC failure count / ReLOC successRate / triggered frame ids`。
- 判定规则：
  - 默认候选必须保持相对 baseline 的 successRate 明显优势。
  - 若新候选 successRate 与 dense 差距 `<= 1%`，且 `AvgTrackMs` 至少降低 `0.3ms/帧`，可作为低耗时候选。
  - ReLOC 结论必须基于 attempt/success/failure 三项统计；只有 `RelocFailure` 不足以证明 ReLOC 成功率提升。
  - 仍排除异常 `02` 数据集，主矩阵使用 `01 / 03 / 04`。

### 推荐执行顺序

1. 先执行 `particle-baseline` vs `particle-dense`，确认当前默认变更未退化。
2. 若 dense 仍稳定领先，再加入 `particle-dense-1500` 与 `particle-dense-7cube-2000`。
3. 只有当两者都不能达到低耗时折衷目标时，再加入 `particle-mid`。
4. 每一轮都单独输出 tracking 与 ReLOC summary，不把 ReLOC 结论混入 ICP successRate。

### 执行清单版

- **第 1 步**：只跑 `particle-baseline,particle-dense`，数据集 `01/03/04`，顺序执行。
- **第 2 步**：生成 tracking summary：`IcpSuccessRate / Failure / avgTrackMs / p95TrackMs`。
- **第 3 步**：生成 ReLOC summary：`attempt / success / failure / successRate / triggered frame ids`。
- **第 4 步**：若 dense 未退化，再加入 `particle-dense-1500,particle-dense-7cube-2000`。
- **第 5 步**：仅当前两个探索组都不满足低耗时折衷标准时，加入 `particle-mid`。
- **停止条件**：找到 successRate 距 dense `<= 1%` 且 AvgTrackMs 低于 dense `>= 0.3ms/帧` 的候选，或确认 dense 仍是最优默认。
