# Tracking / ReLOC 失败段诊断

日期：2026-05-07

## 1. 阶段边界

本文件只处理 tracking / ReLOC 失败段诊断，不回到前一阶段继续做：

- grouping / pair 策略改造
- downweight 策略默认化
- 短期阈值微调

前序阶段结论继续有效，详见：

- `docs/plans/2026-04-29-grouping-validation-and-experiment-plan.md`
- `findings.md`

当前工程 baseline 仍按 `cap80` 处理。

## 2. 本轮补充的诊断能力

为满足 frame-level 失败段诊断，本轮先补日志，再跑实验。

### 2.1 ICP 诊断增强

`src/Core/TeethSlam.cpp` 中的 `ICP_METRIC` 现已对每个进入 fine ICP 的 frame 全量输出：

- `frameId`
- `success`
- `reason`
- `initSource`
- `icpRet`
- `stable`
- `reloc`
- `residual`
- `roughResidual`
- `corrCount`
- `overlapFix / overlapMove`
- `fineMs / roughMs / trackMs`
- `stepT / stepRDeg`
- `initToFinalT / initToFinalRDeg`
- `globalStepT / globalStepRDeg`
- `largeJump`

其中新增的关键字段是：

- `reason`：当前按 `ret7_no_correspondence / ret7_low_overlap / ret7_other / ...` 分类。
- `initSource`：当前可区分 `particle / reloc_particle / resume_identity`。
- `roughResidual`：粒子粗跟踪最优残差。
- `initToFinal*`：初值到 fine ICP 输出位姿的差异。
- `largeJump`：是否出现大跳变。

### 2.2 ReLOC 诊断增强

新增统一的 `RELOC_METRIC` / `RELOC_CANDIDATE`：

- `candidateCount`
- `selectedCandidate`
- `selectedDelta`
- `reason`
- `roughResidual / fineResidual`（适用时）

这样可以把 ReLOC 失败从零散的 warn 日志整理成统一统计口径。

### 2.3 汇总脚本兼容

`tools/summarize_slam_logs.ps1` 已兼容新的 `ICP_METRIC` 顺序，并能解析：

- `IcpFailureReasonSummary`
- `IcpFailureInitSourceSummary`
- `RelocMetricTriggered / Success / Failure`
- `RelocFailureReasonSummary`

## 3. 500 帧无 Pause 实验

实验目录：

```text
D:\code\slam-group\dist\experiments-tracking-reloc-diagnostics\20260507_111610
```

关键日志：

```text
D:\code\slam-group\dist\experiments-tracking-reloc-diagnostics\20260507_111610\01_cap80\log_60000_2026-05-07_11-16-10.log
```

执行口径：

- case：`cap80`
- `Pause()`：未调用
- 输入索引：`0..998`
- `SlamSample` 内部 `step=2`
- 实际输入帧数：`500`
- 结束方式：`Finish(60000)`

说明：

- 如果直接传 `EndIdx=499`，由于 sample 默认 `step=2`，只会喂约 250 帧。
- 本轮显式将 `EndIdx` 扩到 `998`，确保真实输入 500 帧。

## 4. 结果口径

本轮同时保留两套统计口径：

### 4.1 attempt 级

来自日志尾部 `ICP_SUMMARY`，会把同一 frame 内的“初始 ICP 失败 + ReLOC 后再做一次 fine ICP”都计入。

| 指标 | 数值 |
|---|---:|
| ICP attempted | 495 |
| ICP success | 436 |
| ICP failure | 59 |
| ICP successRate | 88.08% |
| ReLOC triggered | 11 |
| ReLOC success | 1 |
| ReLOC failure | 10 |
| ReLOC successRate | 9.09% |

### 4.2 frame 级最终结果

同一 `frameId` 若出现多条 `ICP_METRIC`，按最后一条视为该 frame 的最终 tracking 结果。

| 指标 | 数值 |
|---|---:|
| 去重后有 ICP 结果的 frame | 484 |
| 最终成功 frame | 436 |
| 最终失败 frame | 48 |
| 最终 frame successRate | 90.08% |
| 最长连续失败段 | `276-278`（3 帧） |
| 恢复的失败段 | 39 |
| 未恢复失败段 | 0 |

说明：

- attempt 级结果以原始 `ICP_SUMMARY` 为准，等价于所有 `ICP_METRIC` 记录行。
- frame 级结果更适合看“失败段”和“失败后恢复”。
- attempt 级结果更适合看“ReLOC 是否让一次失败 frame 内部又多尝试了一次 ICP”。

## 5. ICP 失败段

frame 级失败段如下：

```text
5-6, 9, 12-13, 35, 38, 91, 96, 100, 103, 105, 114, 130, 143, 176-177, 179, 188, 201, 248, 261-262, 276-278, 280, 282, 284, 286, 289, 291, 293, 296, 304-305, 317, 323, 325, 358, 408, 410, 414-415, 425-426, 446, 490
```

恢复情况：

- 全部失败段最终都恢复。
- 最长恢复前失败段是 `276-278`，随后直到 `298` 才重新回到成功状态。
- `425-426` 在 `427` 通过 ReLOC 成功恢复。

## 6. ReLOC 失败段

本轮 ReLOC 实际触发失败 frame：

```text
263, 278, 280, 282, 284, 286, 289, 291, 293, 296
```

ReLOC 成功 frame：

```text
427
```

当前最长连续 ReLOC 失败段按触发帧计只有 1 帧，因为这些触发帧之间都夹着若干普通 tracking 帧；但它们集中出现在 `278~296` 这一整段 tracking 不稳定区间内。

## 7. ICP 失败原因占比

按 frame 级最终失败统计：

| 原因 | 数量 | 占比 |
|---|---:|---:|
| `ret7_no_correspondence` | 29 | 60.42% |
| `ret7_low_overlap` | 13 | 27.08% |
| `ret7_other` | 6 | 12.50% |

辅助统计：

| 诊断项 | 数量 | 占失败帧比 |
|---|---:|---:|
| `largeJump=true` | 34 | 70.83% |
| `overlapFix<0.02` 或 `overlapMove<0.02` | 42 | 87.50% |
| `corrCount=0` | 29 | 60.42% |
| `initToFinalT > 20mm` | 10 | 20.83% |
| `initToFinalRDeg > 10deg` | 12 | 25.00% |

初值来源分布：

| 初值来源 | 数量 | 占比 |
|---|---:|---:|
| `particle` | 39 | 81.25% |
| `reloc_particle` | 9 | 18.75% |

### ICP 侧当前判断

当前主矛盾不是 solver 最终误差，而是：

```text
粒子粗跟踪给出的初值经常让 fine ICP 直接落入“低重叠 / 无对应点 / ret7”。
```

依据：

- 最终失败 frame 中 `81.25%` 来自 `particle` 初值，而不是 ReLOC 初值。
- 最终失败 frame 中 `87.50%` 已经出现低重叠现象。
- 最终失败 frame 中 `60.42%` 直接没有有效对应点。
- 最终失败 frame 中 `70.83%` 出现大跳变。

因此“粒子滤波初值是否不合理”当前结论是：

```text
是主要根因之一，而且证据强；但不能只盯粒子滤波，因为失败也明显和 overlap / correspondence 建立失败绑定在一起。
```

更准确地说，当前 ICP 失败的首要表现是：

- 初值偏离后，fine ICP 建不出足够对应点；
- 或 overlap 极低，即使 residual 不一定很大，也会被 ret7 / unstable 路径拒绝。

## 8. ReLOC 失败原因占比

按 `RELOC_METRIC` 统计：

| 原因 | 数量 | 占比 |
|---|---:|---:|
| `fine_regist` | 10 | 100.00% |

本轮没有出现以下已预留分类：

- `feature_align_and_check`
- `raycast`
- `refer_too_small`

### ReLOC 候选特征

本轮所有 ReLOC 触发都只有 1 个候选：

| 指标 | 数值 |
|---|---:|
| `candidateCount=1` 的触发次数 | 11 / 11 |
| 失败样本平均 `selectedDelta` | 110.08 mm |
| 失败样本 `selectedDelta > 40mm` | 8 / 10 |
| 失败样本 `selectedDelta > 100mm` | 6 / 10 |

个别反例也值得记住：

- `frameId=263` 的 `selectedDelta=3.889mm`，看起来候选并不远，但仍在 fine ICP 阶段失败。
- 说明 ReLOC 失败不全是“候选离得远”，也有一部分是“候选看起来接近，但 raycast / refer / fine ICP 局部几何条件仍不足”。

### ReLOC 侧当前判断

当前 ReLOC 主矛盾不是“根本没触发”，也不是“触发后完全没候选”，而是：

```text
触发后几乎总是只有 1 个候选；多数失败候选离当前位姿非常远，最终全部死在 fine_regist。
```

所以当前更像是：

- 候选集不足
- 候选排序/几何可信度不足
- fine ICP 前缺少更强的候选合理性门槛

而不是单纯的：

- Hough / RANSAC 完全没有返回结果

## 9. 主要根因判断

### 9.1 第一根因：particle 初值失真后，fine ICP 低重叠 / 无对应点

优先级最高。

因为：

- frame 级失败中 `particle` 初值占 `81.25%`
- 失败原因以 `ret7_no_correspondence + ret7_low_overlap` 为主，占 `87.50%`
- 大跳变比例高

这说明当前最需要优先修的不是 pair/grouping，而是：

- particle 粗跟踪初值质量
- 初值异常时的 fail-fast / fallback
- fine ICP 前的重叠与跳变门槛

### 9.2 第二根因：ReLOC 候选过少且经常几何上不可信

优先级第二。

因为：

- 所有触发都只有 `1` 个候选
- 多数失败样本 `selectedDelta` 很大
- 失败统一落在 `fine_regist`

这说明当前 ReLOC 不是“多候选中选错一点点”，而更像是“只给了一个常常不靠谱的候选，后续 ICP 只能硬撞失败”。

### 9.3 次级问题：ReLOC 触发门槛与失败段长度并不完全匹配

当前 `relocThreshold=2`，需要 `icpFailTime > 2` 才会进入 feature align。

这带来两个现象：

- 很多 1~2 帧短失败段会自行恢复，因此当前门槛并非一定错误。
- 但在 `276~296` 这一段，已经出现多次重复失败，ReLOC 虽被触发，却没有真正止损。

所以门槛不是当前第一修复点，但后续可能需要结合“失败类型”而不是只看“连续失败次数”来触发。

## 10. 下一步修复建议

按优先级建议：

1. 先修 particle 初值诊断与保护，不先动 grouping / pair。
2. 在 fine ICP 前增加更明确的初值异常门槛：
   - 例如基于 `roughResidual`、`initToFinalT/RDeg`、`overlapFix/Move`、`corrCount` 做 fail-fast。
3. 给 ReLOC 增加候选合理性筛查，而不是把唯一候选直接送入 fine ICP：
   - `selectedDelta`
   - raycast 后 refer 有效点
   - coarse overlap
4. 让 ReLOC 至少输出 top-k 候选及 score，而不是长期停留在 `candidateCount=1`。
5. 对 `frameId=263` 这类“候选看起来近但仍失败”的样本单独复盘：
   - 看 refer frame 质量
   - 看 raycast 后几何覆盖
   - 看 fine ICP 对应点与 overlap 门槛是否过于脆弱

当前不建议直接做的事：

- 不继续回到 pair 数量 / grouping 阈值调参
- 不继续发明新的 downweight 变体
- 不把 ReLOC 问题简单归咎为“只要更早触发就好”

## 11. 当前结论

本阶段第一轮 500 帧诊断已经足以支持以下判断：

```text
当前 tracking / ReLOC 的阶段性主问题，主要不在 grouping/pair，而在 tracking 初值与 ReLOC 候选质量。
```

更具体地说：

- ICP 失败主要表现为低重叠和无对应点。
- 这些失败多数发生在 particle 初值路径。
- ReLOC 触发后通常只有一个候选，而且多数失败候选离当前位姿很远。
- ReLOC 失败主要不是前置候选空缺，而是候选送入 fine ICP 后仍不成立。

因此下一轮开发应围绕：

- particle 初值质量
- ReLOC 候选合理性
- ICP 前置几何门槛

继续展开，而不是回到上一阶段的 pair/grouping 优化。

## 12. 第一轮修复实验：TrackInitGuard

本轮新增一个可选实验开关：

```text
SLAM_TRACK_INIT_GUARD=1
SLAM_TRACK_INIT_GUARD_MIN_OVERLAP=0.02
SLAM_TRACK_INIT_GUARD_MIN_CORR=64
SLAM_TRACK_INIT_GUARD_RESIDUAL_GATE=5.0
```

代码行为：

- 默认不启用，不改变当前 `cap80` baseline。
- 启用后，在 fine ICP 前用粒子初值做一次投影 overlap 预检。
- 预检输出 `INIT_GUARD`，并在拦截时把 `ICP_METRIC reason` 标记为 `init_guard_low_overlap / init_guard_too_few_correspondences / init_guard_no_correspondence` 等。
- ReLOC refinement 也复用该预检，因此 ReLOC 候选若几何覆盖明显不足，会在进入 fine ICP 前被标出。
- 新增 `RELOC_CANDIDATE_DETAIL`，输出 top-5 候选的 `candidateIndex / selected / deltaToGlobal / T`。本轮实际仍然只有单候选。

实验目录：

```text
D:\code\slam-group\dist\experiments-track-init-guard\20260507_121355
```

关键日志：

```text
D:\code\slam-group\dist\experiments-track-init-guard\20260507_121355\01_cap80\log_60000_2026-05-07_12-13-55.log
```

执行口径：

- case：`cap80`
- `Pause()`：未调用
- 输入索引：`0..998`
- `SlamSample` 内部 `step=2`
- 实际输入帧数：`500`

### 12.1 结果对照

| 指标 | baseline `cap80` | `cap80 + TrackInitGuard` |
|---|---:|---:|
| attempt ICP successRate | `88.08%` | `85.16%` |
| frame 级最终成功 | `436` | `419` |
| frame 级最终失败 | `48` | `50` |
| frame 级最长失败段 | `276-278` | `278-280 / 410-412` |
| ReLOC triggered | `11` | `23` |
| ReLOC success | `1` | `4` |
| ReLOC failure | `10` | `19` |

说明：

- TrackInitGuard 确实把大量坏初值提前识别出来。
- 但直接把这些 frame 视为失败，会让 `_icpFailTime` 更快累积，从而显著增加 ReLOC 压力。
- ReLOC 成功次数从 `1` 增到 `4`，说明“更早进入 ReLOC”有一定恢复价值。
- 但 ReLOC 失败也从 `10` 增到 `19`，说明候选质量仍是瓶颈；仅靠初值 fail-fast 不能修复主问题。

### 12.2 TrackInitGuard 失败分类

按 frame 级最终结果统计：

| 原因 | 数量 |
|---|---:|
| `init_guard_low_overlap` | 26 |
| `init_guard_too_few_correspondences` | 8 |
| `ret7_no_correspondence` | 12 |
| `ret7_other` | 3 |
| `ret7_low_overlap` | 1 |

初值来源：

| 初值来源 | 数量 |
|---|---:|
| `particle` | 37 |
| `reloc_particle` | 13 |

失败段：

```text
5, 8-9, 11, 13-14, 38-39, 91, 100, 105, 114, 143, 167-168, 174-175, 177-179, 188, 201, 248, 261, 278-280, 285, 287, 290, 292, 311-312, 318, 323, 325, 329-330, 358, 364, 376, 408, 410-412, 417, 422, 425, 468, 490
```

### 12.3 ReLOC 结果

| 指标 | 数值 |
|---|---:|
| triggered | 23 |
| success | 4 |
| failure | 19 |
| candidateCount=1 | 23 / 23 |
| failed avg selectedDelta | `104.442mm` |

成功 frame：

```text
10, 328, 331, 428
```

失败 frame：

```text
179, 280, 282, 285, 287, 290, 292, 313, 315, 318, 320, 323, 325, 412, 414, 417, 420, 422, 425
```

失败原因：

| 原因 | 数量 |
|---|---:|
| `fine_regist` | 13 |
| `init_guard_low_overlap` | 5 |
| `init_guard_too_few_correspondences` | 1 |

### 12.4 修正判断

TrackInitGuard 的诊断价值成立，但不应默认启用。

当前更准确的结论是：

- 粒子初值确实经常进入低 overlap / 少对应点状态。
- 这些状态可以在 fine ICP 前被低成本识别。
- 直接 fail-fast 会增加 ReLOC 触发和失败压力，不能单独作为修复。
- ReLOC 仍然长期只有 `candidateCount=1`，且失败候选 `selectedDelta` 仍很大。

所以下一步应转向：

1. 不保留 TrackInitGuard 作为当前代码路径；仅把 overlap / corr 预检思想留作后续 ReLOC 候选评分特征。
2. 让 ReLOC 输出和评估更多候选，而不是只把唯一候选送进 fine ICP。
3. 对 ReLOC 候选做几何可信度排序：优先使用 init guard overlap、selectedDelta、raycast referValid、roughResidual。
4. 只有当 ReLOC 候选质量改善后，再考虑是否把 fail-fast 从诊断工具推进为生产保护。

### 12.5 撤销状态

按本轮反证结果，`SLAM_TRACK_INIT_GUARD` 不进入当前实现。

已撤销内容：

- C++ 中的 `SLAM_TRACK_INIT_GUARD*` 环境变量入口。
- fine ICP 前的 `INIT_GUARD` 初值 overlap 预检。
- 由 guard 直接返回失败的 fail-fast 路径。
- `init_guard_*` 作为当前运行时失败原因的注入路径。

保留内容：

- 本节实验数据与结论，作为“不要继续调 TrackInitGuard 阈值”的反证。
- `ICP_METRIC / RELOC_METRIC / RELOC_CANDIDATE / RELOC_CANDIDATE_DETAIL` 这类诊断日志。

撤销后的阶段判断：

- TrackInitGuard 能识别一部分坏初值，但直接拒绝坏初值没有改善 500 帧总体 tracking。
- 它把 ReLOC 触发从 `11` 推到 `23`，失败从 `10` 推到 `19`，说明主瓶颈已经转移到 ReLOC 候选质量。
- 下一步不要继续围绕 guard 阈值做微调，应直接做 ReLOC top-k 候选生成、候选可信度排序和几何验证。

## 13. 分阶段推进建议

tracking ICP 和 ReLOC 可以分阶段做，且当前更适合先盯 tracking ICP。

原因很直接：

- tracking ICP 的失败已经能从日志里稳定地拆成低重叠、无对应点、大跳变三类。
- 这些失败大多发生在 `initSource=particle` 路径上。
- ReLOC 目前仍然长期只给出 `candidateCount=1`，更像第二层问题，而不是 tracking ICP 的前置条件。

按 tracking-only 口径过滤：

| 口径 | 数值 |
|---|---:|
| `initSource=particle && reloc=false` frame | 473 |
| success | 434 |
| failure | 39 |
| successRate | 91.75% |

tracking-only 失败原因：

| 原因 | 数量 |
|---|---:|
| `ret7_no_correspondence` | 23 |
| `ret7_low_overlap` | 11 |
| `ret7_other` | 5 |

tracking-only 辅助特征：

| 诊断项 | 数量 |
|---|---:|
| 低 overlap | 34 |
| `corrCount=0` | 23 |
| `largeJump=true` | 25 |

因此后续建议按下面顺序推进：

1. 先只盯 tracking ICP，单独看 `initSource=particle`、`reloc=false` 的失败段。
2. 用 `roughResidual`、`overlapFix/Move`、`corrCount`、`initToFinalT/RDeg` 判断初值是否已经失真。
3. ReLOC 先保持诊断态，不回头动 grouping / pair / downweight。
4. 等 tracking ICP 的初值质量边界收清，再做 ReLOC 候选排序和 top-k 输出。

简化结论：

```text
当前卡点更像是 particle 粗跟踪初值不够好；ReLOC 是第二阶段的独立瓶颈，不该和 tracking ICP 混成一个问题。
```
