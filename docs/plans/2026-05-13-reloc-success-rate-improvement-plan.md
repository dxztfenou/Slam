# ReLOC 成功率改进方案

> **For Claude:** REQUIRED SUB-SKILL: Use `executing-plans` to implement this plan task-by-task.  
> **硬约束：禁止修改 `src/ReLoc/` 下任何代码文件。** 本计划只允许改 ReLOC 模块外部的接口封装、调用逻辑、日志与离线分析工具。

**日期：** 2026-05-13  
**目标：** 在不触碰 `src/ReLoc/` 内部实现的前提下，定位并提升 yiguanshi 高频 ReLOC 数据集上的 ReLOC attempt successRate。  
**评估口径：** 只使用 `RELOC_METRIC triggered/success/failure/successRate`；不得用总体 ICP successRate 替代 ReLOC successRate。  
**主数据集：** `D:\Data\output260327_ yiguanshi\Upper\`（共 1445 帧，ReLOC 评估应优先尽量逐帧输入全量数据）  
**基线实验目录：** `D:\code\slam\dist\experiments-particle-track-yiguanshi\20260512_172736`

---

## 0. 背景结论

粒子参数实验已经说明：

1. dense 粒子参数能提升 tracking ICP successRate，也会影响进入 ReLOC 的频率。
2. 但 ReLOC 一旦触发后的 successRate 基本维持在 `3%~6%`。
3. 高频 ReLOC 数据集上，失败原因主要是 `fine_regist`，其次是 `refer_too_small`。
4. ReLOC 当前每次实际只有 `candidateCount=1`，没有候选竞争，也缺少候选内部质量分数。
5. `reloc_particle` fine ICP 失败时 `overlapFix/overlapMove` 极低，说明很多候选不在 fine ICP 收敛域。

当前判断：ReLOC 成功率瓶颈不是继续调 ParticleTrack 粒子参数，而是 ReLOC 候选可用性、候选进入 fine ICP 前的 overlap 预检、触发时机，以及外部调用侧的候选筛选/拒绝策略。

---

## 1. 代码边界与禁止事项

### 1.1 禁止修改

以下路径下文件全部禁止修改：

```text
src/ReLoc/ReLOC.h
src/ReLoc/ReLOC.cpp
src/ReLoc/ReLOC_Hough.h
src/ReLoc/ReLOC_Hough.cpp
src/ReLoc/ReLOC_LRF.h
src/ReLoc/ReLOC_LRF.cpp
src/ReLoc/ReLOC_RANSAC.h
src/ReLoc/ReLOC_RANSAC.cpp
src/ReLoc/ReLOC_utils.h
src/ReLoc/ReLOC_utils.cpp
```

原因：本轮目标是验证“外部调用策略是否能提升 ReLOC 成功率”，不是改 ReLOC 算法内核。这样可以隔离变量，避免把 Hough/LRF/RANSAC 内部改动与调用侧策略混在一起。

### 1.2 允许修改

允许修改的范围：

| 类型 | 允许文件/位置 | 用途 |
|---|---|---|
| 调用逻辑 | `src/Core/TeethSlam.cpp/.h` | ReLOC 触发、候选选择、raycast/fine_regist 前后日志、外部 precheck |
| 参数入口 | `src/Parameters/**`、`SlamSample/algPara.json` | 增加 ReLOC diagnostics / gate 参数 |
| 实验工具 | `tools/run_slam_experiments.ps1`、`tools/summarize_slam_logs.ps1` | 新增 ReLOC 统计字段与实验 case |
| 文档 | `docs/plans/**`、`docs/planning/**` | 计划、发现、进度 |

### 1.3 第一原则

每一步必须能回答一个具体问题：

```text
这个变化是否提高了 ReLOC attempt successRate？
如果没有提高，它是否减少了无效 ReLOC attempt 或解释了失败原因？
```

---

## 2. 当前 ReLOC 调用链

```text
fine ICP failure
  → TeethSLAM::trackFailedOperator(...)
      gate:
        passFailGate = isMust || forceResumeReLoc || icpFailTime > ReLOC_threshold
        passPointGate = currentFrame.validPoints > 10000
      → TeethSLAM::feature_align_updata_dataForTrack(...)
          → feature_align_and_check(...)
              → feature_align(...)
                  → get_frame_meshdata(current frame)
                  → get_fulljaw_meshdata(map/full jaw)
                  → ReLOC::Preprocessing(cMeshes)
                  → ReLOC::ReLOC::Align(cMeshes)
                      → PrepareRegistration
                        - FLARE / FlatPoints3DDetector
                        - LRFDescriptor
                        - LRFMatcher
                        - Hough voting
                        - RANSAC
                      → Align(idx_trg, idx_ref)
                  → ConvertVTKTransformsToRigidMatrices(...)
              → 选 deltaToGlobal 最小的候选
          → raycast(currentFrame, featureAlignResult, referFrame)
          → if referFrame.valid < _icpLimitNum: reason=refer_too_small
          → ParticleTrack rough with new referFrame
          → fine_regist(... initSource="reloc_particle", usedReLoc=true)
          → success / reason=fine_regist
```

---

## 3. yiguanshi 基线失败分类

| Case | Attempts | Success | Failure | SuccessRate | Success frames | Failure reason |
|---|---:|---:|---:|---:|---|---|
| particle-baseline | 66 | 3 | 63 | 4.545% | 133, 184, 237 | fine_regist:58, refer_too_small:5 |
| particle-dense | 57 | 3 | 54 | 5.263% | 130, 181, 238 | fine_regist:51, refer_too_small:3 |
| particle-dense-1500 | 54 | 3 | 51 | 5.556% | 128, 180, 237 | fine_regist:45, refer_too_small:6 |
| particle-dense-7cube-2000 | 68 | 2 | 66 | 2.941% | 127, 180 | fine_regist:59, refer_too_small:7 |
| particle-mid | 58 | 3 | 55 | 5.172% | 127, 181, 238 | fine_regist:50, refer_too_small:5 |

候选与 overlap 观察：

| Case | candidateCount | selectedDelta avg/min/max | reloc_particle 失败 avg corrCount | avg overlapFix | avg overlapMove |
|---|---|---|---:|---:|---:|
| particle-baseline | always 1 | 81.124 / 7.134 / 171.765 mm | 1117.7 | 0.0066 | 0.0221 |
| particle-dense | always 1 | 79.111 / 5.839 / 174.605 mm | 1171.6 | 0.0069 | 0.0257 |
| particle-dense-1500 | always 1 | 85.313 / 6.088 / 179.985 mm | 1919.1 | 0.0113 | 0.0432 |
| particle-dense-7cube-2000 | always 1 | 94.855 / 8.466 / 178.805 mm | 1482.8 | 0.0087 | 0.0581 |
| particle-mid | always 1 | 78.293 / 3.915 / 182.830 mm | 1111.4 | 0.0066 | 0.0207 |

解释：当前 ReLOC 大多不是“生成多个候选后选错”，而是“唯一候选经常不可用”。fine ICP 失败时 overlap 极低，说明 ReLOC 候选位姿与当前帧/地图的可见几何不匹配。

---

## 4. 根因假设排序

### H1：候选生成外部输出只有 1 个，缺少候选竞争与候选质量观测

证据：所有 case 的 `candidateCount unique [1]`。  
风险：唯一候选错误时，外部没有替代候选，只能进入 raycast + ParticleTrack + fine ICP 硬试。

### H2：候选 pose 的 current/map overlap 太低，fine ICP 不在收敛域

证据：`reloc_particle` 失败时 `overlapFix≈0.006~0.011`，`overlapMove≈0.02~0.06`，大量 `fineResidual=1000000`。  
风险：直接放宽 fine_regist 阈值可能导致错误融合。

### H3：当前候选选择标准 `deltaToGlobal` 不可靠

证据：tracking 已失败时 `_dataForTrack._globalPos` 本身可能不可信；当前没有 Hough score、RANSAC consensus、match count、candidate pre-overlap 等质量分。  
风险：即使未来 `candidateCount>1`，仅按 deltaToGlobal 选也可能选错。

### H4：触发时机偏晚，且缺少“可恢复性 gate”

证据：ReLOC attempt 多发生在连续 ICP failure 段内部，失败后仍持续失败；成功点常在失败簇尾部或局部恢复点。  
风险：当前会在不可恢复帧上反复尝试，降低 successRate 并浪费时间。

### H5：`refer_too_small` 是候选可见性失败的次要分支

证据：每 case 3~7 次；发生在候选 raycast 后 referFrame 有效点数小于 `_icpLimitNum`。  
风险：如果不在 fine_regist 前记录 refer/curr/overlap 预估，就只能看到最终失败原因。

---

## 5. 分阶段改进方案

### 阶段 A：先补齐诊断，不改变算法行为

**目标：** 保持 ReLOC 行为不变，只让日志足够判断 H1~H5。

**允许修改文件：**

- `src/Core/TeethSlam.cpp`
- `src/Core/TeethSlam.h`（如需新增小型统计结构）
- `tools/summarize_slam_logs.ps1`

**禁止修改：** `src/ReLoc/**`

**新增/补强日志：**

1. `RELOC_ATTEMPT`
   - `attemptId`
   - `frameId`
   - `icpFailTime`
   - `relocThreshold`
   - `framePoints`
   - `meshBlockCount`
   - `isMust`
   - `forceResumeReLoc`
2. `RELOC_FEATURE_RESULT`
   - `frameId`
   - `candidateCount`
   - `featureAlignSuccess`
   - `fullJawMeshPoints`
   - `currentMeshPoints`
3. `RELOC_RAYCAST_RESULT`
   - `frameId`
   - `raycastRet`
   - `referValidNew`
   - `referValidOld`
   - `currValid`
   - `selectedDelta`
4. `RELOC_FINE_INPUT`
   - `frameId`
   - `candidateCount`
   - `selectedDelta`
   - `roughResidual`
   - `referValid`
   - `currValid`
5. `RELOC_FINE_RESULT`
   - `frameId`
   - `icpRet`
   - `isStable`
   - `fineResidual`
   - `corrCount`
   - `overlapFix`
   - `overlapMove`
   - `reason`

**验收标准：**

- `tools/summarize_slam_logs.ps1` 能输出：
  - ReLOC attempts/success/failure/successRate
  - failure reason counts
  - candidateCount 分布
  - selectedDelta p50/p95/max
  - fine_regist 前 referValid/currValid 分布
  - fine_regist 失败 corrCount/overlapFix/overlapMove 分布
- yiguanshi 单轮实验能复现当前 `3%~6%` successRate 区间，证明日志补丁没有改变行为。

---

### 阶段 B：增加外部 dry-run / precheck，仍不改变成功路径

**目标：** 在不改变 ReLOC 内部实现的前提下，判断“候选是否值得进入 fine_regist”。先只记录，不拒绝。

**允许修改文件：**

- `src/Core/TeethSlam.cpp`
- `tools/summarize_slam_logs.ps1`

**方案：**

在 `featureAlignResult` raycast 得到 `dataForTrack._referFrame` 后、ParticleTrack/fine_regist 前，增加轻量级外部质量估计：

1. `referValidNew / currValid`
2. `referValidNew / _icpLimitNum`
3. 可选：复用/封装现有 ICP 可观测指标，只做 dry-run 统计，不改变 `_groudIcpResult` 与 `_rtTwoFrame`。
4. 如果 dry-run 成本过高，先只记录 raycast referValid 与 selectedDelta。

**输出日志：**

```text
RELOC_PRECHECK frameId=... candidateCount=... selectedDelta=... referValid=... currValid=... passReferGate=... mode=observe
```

**验收标准：**

- 能将失败 attempt 分成：
  - raycast 后 refer 太小
  - refer 不小但 fine overlap 极低
  - residual gate 拒绝
  - anchor guard 拒绝
- 不能改变 `RELOC_METRIC` success/failure 结果。

---

### 阶段 C：外部 ReLOC attempt gate，减少明显无效 attempt

**目标：** 先提高 ReLOC successRate 的分母质量，减少确定不可恢复帧上的无效 attempt。

**注意：** 这一步可能减少 attempts，不一定立即增加 success 绝对数。验收时要同时看：

- ReLOC successRate
- ReLOC success count
- ICP failure cluster 是否变长
- 总体 tracking 是否恶化

**建议 gate：**

1. `framePoints` gate：保留现有 `>10000`，但输出分布后再决定是否调高。
2. `icpFailTime` gate：对 yiguanshi 做对比：
   - 当前阈值
   - 提前 1 帧触发
   - 推迟 1~2 帧触发
3. `selectedDelta` observe-to-gate：
   - 先统计成功 attempt 的 selectedDelta 范围。
   - 如果成功集中在低 delta，可试验拒绝极端 delta，例如 `selectedDelta > 150mm` 的候选。
4. `referValidNew` gate：
   - 当前 `< _icpLimitNum` 直接 `refer_too_small`。
   - 试验更高阈值，例如 `< _icpLimitNum + 500/1000` 时跳过 fine_regist，仅记为 `precheck_refer_weak`。

**配置化建议：**

在 JSON 中加入可关闭参数，默认保持历史行为：

```json
"relocDiagnostics": true,
"relocPrecheckMode": "observe",
"relocSelectedDeltaMax": -1,
"relocReferValidExtraMin": 0,
"relocTriggerFailOffset": 0
```

**验收标准：**

- 至少跑 yiguanshi：`particle-baseline` 与 `particle-dense`。
- 输出必须包含 attempt/success/failure/successRate。
- 如果 successRate 上升但 success count 下降，需要标记为“分母过滤收益”，不能称为真正恢复能力提升。

---

### 阶段 D：外部候选重试策略，不改 ReLOC 内核

**目标：** 在 ReLOC 内部仍只返回现有 transforms 的前提下，尝试外部多初始化策略，扩大 fine ICP 收敛机会。

**前提：** 阶段 A/B 证明 `candidateCount` 有时大于 1，或可以通过外部扰动生成多个初始化。

**可选策略：**

1. 如果 `featureAlignSet.size() > 1`：
   - 不只选 delta 最小候选。
   - 对 top-K 候选逐个 raycast + precheck。
   - 只对 precheck 最好的候选进入 ParticleTrack/fine_regist。
2. 如果 `candidateCount` 仍永远为 1：
   - 不改 `src/ReLoc`。
   - 在外部对唯一 `featureAlignResult` 加小范围 yaw/translation perturbation，生成少量外部候选。
   - 每个候选先 raycast/precheck，最多 1 个进入 fine_regist。

**风险：** 外部扰动可能增加耗时，也可能引入错误候选。必须先作为实验 case，不直接默认开启。

**验收标准：**

- ReLOC success count 增加，而不是仅过滤分母。
- 成功后的 ICP/Fusion 不出现明显错误几何或异常 residual。

---

## 6. 推荐第一轮最小实验矩阵

### Round 1：诊断增强，无行为变化

| Case | 行为 | 目的 |
|---|---|---|
| reloc-diag-baseline | 不改 ReLOC 行为，只加日志 | 验证日志字段完整性 |
| reloc-diag-dense | 不改 ReLOC 行为，只加日志 | 与当前最佳 particle case 对齐 |

命令建议：

```powershell
pwsh -File tools/run_slam_experiments.ps1 `
  -Repeat 1 `
  -Cases "particle-baseline,particle-dense" `
  -OutputRoot "dist/experiments-reloc-diagnostics-yiguanshi" `
  -StartIdx 0 `
  -EndIdx 1445 `
  -Build
```

说明：此前 500 帧实验已经足够暴露 100~250 附近的高频 ReLOC 段；但 yiguanshi 数据集总计 1445 帧。阶段 A 之后的正式 ReLOC 评估应优先逐帧输入 `0..1444` 全量帧，以免只优化早期失败簇而漏掉后续扫描区间。

### 阶段 A 已实施诊断字段

阶段 A 外部诊断补丁只修改 ReLOC 调用侧与日志汇总脚本，不修改 `src/ReLoc/**`。新增日志族：

| 日志 | 位置 | 用途 |
|---|---|---|
| `RELOC_ATTEMPT` | `src/Core/TeethSlam.cpp` | 记录 attemptId、frameId、旧 refer/projectGuid/前帧有效点、picId、globalBeforeT |
| `RELOC_FEATURE_RESULT` | `src/Core/TeethSlam.cpp` | 记录 feature_align 是否成功、candidateCount、selectedCandidate、selectedDelta |
| `RELOC_RAYCAST_RESULT` | `src/Core/TeethSlam.cpp` | 记录候选 pose 下 raycastRet、referValidNew、referValidOld、currValid |
| `RELOC_FINE_INPUT` | `src/Core/TeethSlam.cpp` | 记录进入 fine_regist 前 referValid/currValid、roughResidual、deletedFrameNum、icpLimitNum；refer 太小时记录 skipped |
| `RELOC_FINE_ICP_RESULT` | `src/Core/TeethSlam.cpp` | 记录 fine_regist 原始结果、isStable、fineResidual、corrCount、overlapFix、overlapMove |
| `RELOC_FINE_RESULT` | `src/Core/TeethSlam.cpp` | 记录 residual/anchor gate 后最终 ReLOC fine 结果与 reason |

`tools/summarize_slam_logs.ps1` 已扩展解析：

- `RelocCandidateCountSummary`
- `RelocSelectedDeltaP50/P95/Max`
- `RelocFineInputReferValidAvg`
- `RelocFineInputCurrValidAvg`
- `RelocFineFailureCorrCountAvg`
- `RelocFineFailureOverlapFixAvg`
- `RelocFineFailureOverlapMoveAvg`
- `RelocAttemptCount`
- `RelocFeatureResultCount`
- `RelocRaycastResultCount`
- `RelocFineInputCount`
- `RelocFineResultCount`

### 阶段 B/C 已实施外部 precheck 与默认关闭 gate

阶段 B/C 补丁仍然不修改 `src/ReLoc/**`。新增配置项位于 `track` 节点，默认保持历史行为：

```json
"relocPrecheckMode": 0,
"relocSelectedDeltaMax": -1.0,
"relocReferValidExtraMin": 0,
"relocTriggerFailOffset": 0
```

含义：

| 参数 | 默认 | 含义 |
|---|---:|---|
| `relocPrecheckMode` | `0` | `0=off` 历史行为；`1=observe` 只记录；`2=gate` 启用外部拒绝 |
| `relocSelectedDeltaMax` | `-1.0` | 候选平移距离上限，`<=0` 不启用 |
| `relocReferValidExtraMin` | `0` | 在 `_icpLimitNum` 基础上增加 referValid 门槛 |
| `relocTriggerFailOffset` | `0` | ReLOC 触发阈值偏移，负数更早，正数更晚 |

新增 `RELOC_PRECHECK` 日志：

```text
RELOC_PRECHECK attemptId=<n> frameId=<id> mode=<0/1/2> action=<continue/skip> reason=<pass/selected_delta/refer_weak/refer_too_small> ...
```

`tools/summarize_slam_logs.ps1` 已增加：

- `RelocPrecheckCount`
- `RelocPrecheckModeSummary`
- `RelocPrecheckActionSummary`
- `RelocPrecheckReasonSummary`
- `RelocPrecheckPassDeltaGate`
- `RelocPrecheckPassReferGate`

`tools/run_slam_experiments.ps1` 已增加阶段 B/C 实验 case：

- `reloc-precheck-observe-dense`
- `reloc-gate-delta150-dense`
- `reloc-gate-refer-extra500-dense`
- `reloc-trigger-earlier-dense`
- `reloc-trigger-later-dense`

阶段 D 暂缓：当前正式进入 D 之前，必须先比较 B/C 在 1445 帧 yiguanshi 上的 `success count`、`successRate`、连续失败段和最终几何风险；否则外部扰动候选会引入不可控错误融合风险。

### 2026-05-13 纠正：转向外部候选扩展主线

阶段 B/C 的 `selectedDelta` gate 未提升 success count，说明单纯过滤 attempt 不是 ReLOC 恢复能力提升。纠正后主线改为：在不修改 `src/ReLoc/**` 的前提下，对唯一 `featureAlignResult` 做外部 trial pose 扩展。

新增配置：

```json
"relocExternalTrialMode": 0
```

含义：

| 值 | 行为 |
|---:|---|
| `0` | 不扩展，历史行为 |
| `1` | small9：原始候选 + yaw ±4/±8 度 + x/y ±2mm，逐个 raycast，选择 referValid 最大的候选进入现有 ParticleTrack + fine_regist |

新增日志：

- `RELOC_TRIAL`：记录每个 trial 的扰动来源、yaw、translation、raycastRet、referValid、currValid。
- `RELOC_TRIAL_BEST`：记录选中的 trial、trialCount、selectedReferValid。

新增实验 case：

- `reloc-expand-raycast-small9-dense`

对比要求：必须与 `particle-dense` 在 yiguanshi 1445 帧上比较：

- ReLOC triggered
- ReLOC success
- ReLOC failure
- ReLOC successRate
- failure reason summary
- success frame ids
- max consecutive ICP failures

### Round 2：precheck observe

| Case | 参数 | 目的 |
|---|---|---|
| reloc-precheck-observe-baseline | `relocPrecheckMode=observe` | 判断 precheck 与最终失败的相关性 |
| reloc-precheck-observe-dense | `relocPrecheckMode=observe` | 判断 dense 下是否同样成立 |

### Round 3：precheck gate 小步试验

| Case | 参数 | 目的 |
|---|---|---|
| reloc-gate-delta150 | `selectedDelta <= 150mm` | 拒绝极端候选 |
| reloc-gate-refer-extra500 | `referValid >= _icpLimitNum + 500` | 减少弱 refer 进入 fine ICP |
| reloc-gate-combined | delta + referValid | 判断是否能提升 successRate 且不降低 success count |

### Round 4：触发时机试验

| Case | 参数 | 目的 |
|---|---|---|
| reloc-trigger-earlier | `relocTriggerFailOffset=-1` | 更早尝试是否提高 success count |
| reloc-trigger-later | `relocTriggerFailOffset=+1/+2` | 跳过不可恢复帧是否提高 successRate |

---

## 7. 成功判定

### 必须报告

每个实验 case 必须报告：

```text
RelocMetricTriggered
RelocMetricSuccess
RelocMetricFailure
RelocMetricSuccessRate
RelocFailureReasonSummary
RelocMetricTriggeredFrames
Reloc success frame ids
Reloc failure frame ids
```

同时报告：

```text
IcpMetricSuccessCount / FailureCount
IcpSuccessRate
IcpMetricMaxConsecutiveFailures
reloc_particle failure overlapFix/overlapMove/corrCount
```

### 不能接受的“假提升”

以下情况不能称为 ReLOC 恢复能力提升：

1. successRate 上升，但 success count 从 3 降到 1 或 0。
2. successRate 上升，但 ICP 连续失败段显著变长。
3. successRate 上升，但最终 mesh 明显出现错误融合/肿瘤。
4. 只提升总体 ICP successRate，但 ReLOC attempt successRate 不变。

### 可接受的阶段性收益

1. **诊断收益：** 能明确失败属于候选不足、overlap 太低、refer 太小、gate 误杀中的哪一类。
2. **过滤收益：** successRate 上升，success count 不下降，耗时下降或无效 attempt 减少。
3. **恢复收益：** success count 增加，successRate 上升或不下降，失败簇被更早打断。

---

## 8. 推荐的第一步算法实验

第一步不要改 `src/ReLoc` 内核，也不要直接放宽 fine ICP residual gate。

推荐顺序：

1. **先做阶段 A/B：日志 + precheck observe。** 目标是证明：成功 attempt 与失败 attempt 在 `selectedDelta / referValid / corrCount / overlapFix / overlapMove` 上是否可分。
2. 如果可分，再做 **阶段 C：外部 gate**。优先试 `selectedDelta` 与 `referValid`，因为成本最低、风险最小。
3. 如果 gate 只能提高分母质量但不增加 success count，再做 **阶段 D：外部多初始化/扰动候选**。这一步才是真正尝试提高恢复能力。

本轮最小补丁建议：

```text
Patch 1: 仅增强 ReLOC 外部日志 + summarize 脚本。
Patch 2: 增加 relocPrecheckMode=observe，不改变行为。
Patch 3: 增加可配置 gate，但默认 off，用 yiguanshi 跑 A/B。
```

---

## 9. 执行检查清单

- [ ] 确认没有修改 `src/ReLoc/**`。
- [ ] 新增日志默认不改变 ReLOC 行为。
- [ ] `tools/summarize_slam_logs.ps1` 能解析新增日志。
- [ ] yiguanshi baseline 复现当前 ReLOC successRate 约 `3%~6%`。
- [ ] 每个实验报告 attempt/success/failure/successRate。
- [ ] 如果引入 gate，明确区分“分母过滤收益”和“恢复能力收益”。
- [ ] 若后续需要改 ReLOC 内部实现，必须另起计划并重新获得确认。
