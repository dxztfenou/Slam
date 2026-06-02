# 粒子粗配准调参 — 发现记录

## 2026-05-20 CastModel Equip2 对比测试发现

- `SlamSample.cpp` 支持命令行参数：`<data_path> <startIdx> <endIdx> <configPath> <endMode> <logTag> <finishTimeoutMs>`。
- 当前 `SlamSample.cpp` 的 `pauseIdx = 0`，不会触发 pause/global optimization 路径。
- 当前运行参数中的第三个参数实际是结束帧 `endIdx`，不是帧数量；循环为 `i <= endIdx`。
- 实验脚本 `tools/run_slam_experiments.ps1` 可复用运行、复制日志和调用 `tools/summarize_slam_logs.ps1`，但 case 维度主要面向配置实验；本轮 DLL 对比更适合用独立临时运行目录直接调用 `SlamSample.exe`。
- 指定标定文件中的 `Q` 为 4x4 OpenCV matrix，数据为 `[1,0,0,-245.13906097412109; 0,1,0,-237.98874473571777; 0,0,0,3102.2716627440504; 0,0,-0.054772726358957143,30.084802103119124]`。
- 当前 DLL 的日志包含 `ICP_SUMMARY`、`ICP_METRIC`、`RELOC_METRIC`，可直接用标准口径统计。
- 此前 DLL 的日志没有 `ICP_SUMMARY`、`ICP_METRIC`、`RELOC_METRIC` 字段；本轮此前 DLL 指标退化统计：ICP success 以 `Recorded frame fused into TSDF volume (isNeed=true)` 近似，ICP failure 以 `fine_regist rejected by RetVal` 近似；ReLOC failure 以 `ReLOC failed` 统计，ReLOC success 需要从 stdout 中的 `ICP check pass, update the refer frame!!!` 统计。
- 因日志字段不同，此前 DLL 的成功率与当前 DLL 的 `ICP_SUMMARY/RELOC_METRIC` 不是完全同口径，只适合作为近似对比。
- 2026-05-20 复核：此前把 previous 的 ReLOC success 统计为 0 是错误的，因为旧 DLL 的 ReLOC 成功日志是 `printf` 输出到 stdout，不在 spdlog 文件里。重新解析 stdout 后，`Equip2_02` 的 previous ReLOC success 为 4。

### 最终 common-ABI + 标定 Q 指标

| DLL | 数据集 | ICP attempted | ICP success | ICP failure | ICP successRate | ReLOC triggered | ReLOC success | ReLOC failure | ReLOC successRate |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| current | Equip2_01 | 544 | 329 | 215 | 60.48% | 113 | 0 | 113 | 0.00% |
| previous | Equip2_01 | 558 | 316 | 242 | 56.63% | 123 | 0 | 123 | 0.00% |
| current | Equip2_02 | 646 | 352 | 294 | 54.49% | 158 | 4 | 154 | 2.53% |
| previous | Equip2_02 | 591 | 318 | 273 | 53.81% | 151 | 4 | 147 | 2.65% |

### 差异

| 数据集 | ICP successRate 差值 current-previous | ReLOC successRate 差值 current-previous |
|---|---:|---:|
| Equip2_01 | +3.85 pp | +0.00 pp |
| Equip2_02 | +0.68 pp | -0.12 pp |

修正后 CSV：`dist\experiments-equip2-dll-compare\20260520_140424\commonabi_calib_summary_v3_reloc_fixed.csv`。


## 2026-05-16 ReLOC 外层并行提速实验结论

### 测试规则更新

- `output260327_ yiguanshi/Upper` 上的 ReLOC/Tracking 性能结论必须跑完整 `0..1444` 共 1445 帧；只要全量不崩溃，不能用 650 帧、500 帧或其他 smoke/probe 代替最终结论。
- `SlamSample.cpp` 的 pause 路径会触发一次全局优化，性能比较时必须关闭；当前要求保持 `pauseIdx = 0`，除非任务明确测试 pause/resume。
- ReLOC 耗时结论以 `RELOC_TIMING` 分段字段为准，不再使用 `RELOC_ATTEMPT -> RELOC_METRIC` 或 `RELOC_ATTEMPT -> RELOC_TRIAL_BEST` 的日志时间戳粗估作为最终口径。

### 1445 帧全量复测结果

数据集：`D:\Data\output260327_ yiguanshi\Upper`  
范围：`0..1444`  
pause：关闭，`PauseTest/global_optimization` 日志计数均为 0  
构建：`SLAM_RELOC_MULTI_CANDIDATE=ON` Release

| 方案 | ReLOC 平均总耗时 | feature | multiCandidate | raycast/trial | rough | fine | ReLOC successRate |
|---|---:|---:|---:|---:|---:|---:|---:|
| baseline | 89.482 ms | 45.371 ms | 0.003 ms | 28.563 ms | 5.341 ms | 9.805 ms | 2.28% |
| SMALL9 串行 | 273.545 ms | 69.253 ms | 0.003 ms | 186.858 ms | 5.438 ms | 12.000 ms | 6.54% |
| multi-candidate 串行 | 230.157 ms | 61.267 ms | 59.868 ms | 92.400 ms | 5.689 ms | 9.334 ms | 5.49% |
| multi-candidate 外层 raycast 并行 | 241.845 ms | 64.220 ms | 63.341 ms | 96.804 ms | 6.006 ms | 10.294 ms | 5.81% |
| SMALL9 外层 trial 并行 | 288.315 ms | 76.674 ms | 0.003 ms | 192.804 ms | 6.298 ms | 12.715 ms | 未纳入最终 full exit 表，但日志到达末帧 |

### 关键结论

1. baseline 全量精确计时约 `89.5 ms`，与此前“baseline 约 90ms”的印象一致。
2. multi-candidate 串行约 `230.2 ms`，比 baseline 慢，但成功率高于 baseline。
3. SMALL9 串行约 `273.5 ms`，比 multi-candidate 更慢，主要因为 9 个 trial raycast 的 `raycast/trial` 阶段达到 `186.9 ms`。
4. multi-candidate 外层 raycast 并行没有提速，反而从 `230.157 ms` 变为 `241.845 ms`，慢约 `5.08%`。
5. SMALL9 外层 trial 并行也没有提速，反而从 `273.545 ms` 变为 `288.315 ms`，慢约 `5.40%`。
6. 根因不是 TBB 本身“垃圾”，而是 `raycast()` 内部已经使用 TBB 像素级并行；外层再并行候选/trial 会形成嵌套并行，带来线程调度、内存带宽、缓存和 TSDF octree 读竞争开销。
7. 因此，不建议默认开启 `relocRaycastParallelEnable`。当前外层并行方案可作为实验开关保留，但不能作为提速方案结论。

### 后续可行方向

1. 优先做“减少完整 raycast 次数”，而不是继续把完整 raycast 外层并行。
2. SMALL9 推荐改为稀疏预筛：9 个 trial 先做轻量/低分辨率/稀疏评分，选 Top1 或 Top2 后再做完整 raycast。
3. multi-candidate 可测试 `relocCandidateSparseScoreEnable=true` 路径，验证候选稀疏评分是否能减少完整 candidate raycast，同时不降低 `RELOC_METRIC` 成功率。
4. 若将来仍要做候选级并行，必须让内层 `raycast()` 支持串行或受限并行模式，避免“外层并行 × 内层全核并行”的嵌套竞争。

## 2026-05-14 ReLOC multi-candidate 耗时拆解发现

### 测试上下文

- 数据集：`D:\Data\output260327_ yiguanshi\Upper\`
- 范围：`0..1445`
- 输入步长：`step=1`
- 重复次数：3
- 结果目录：`dist/experiments-reloc-runtime-0-1445-step1-repeat3/20260514_145248`
- 三组 case：
  - `particle-dense`
  - `reloc-multicandidate-dense`
  - `reloc-expand-raycast-small9-dense`

### ReLOC 过程级耗时

使用 `RELOC_ATTEMPT -> RELOC_METRIC` 的日志时间戳估算单次 ReLOC 过程耗时。

| 方案 | 触发样本数 | 平均总耗时 | 相对 baseline |
|---|---:|---:|---:|
| baseline `particle-dense` | 1171 | 92.85 ms | 1.00x |
| `reloc-multicandidate-dense` | 603 | 222.16 ms | 2.39x |
| `reloc-expand-raycast-small9-dense` | 777 | 255.30 ms | 2.75x |

### success/failure 拆分

| 方案 | 结果 | 次数 | 平均总耗时 |
|---|---|---:|---:|
| baseline | success | 28 | 121.5 ms |
| baseline | failure | 1143 | 92.2 ms |
| multi-candidate-3 | success | 28 | 265.7 ms |
| multi-candidate-3 | failure | 575 | 220.0 ms |
| small9 | success | 22 | 272.6 ms |
| small9 | failure | 755 | 254.8 ms |

### multi-candidate-3 阶段拆分

| 阶段 | 事件区间 | 平均耗时 | 占总耗时 |
|---|---|---:|---:|
| S1 feature align | `RELOC_ATTEMPT -> RELOC_FEATURE_RESULT` | 55.2 ms | 24.8% |
| S2 Hough/RANSAC setup | `RELOC_FEATURE_RESULT -> first RELOC_CANDIDATE_RAYCAST` | 80.1 ms | 36.0% |
| S3 candidate raycast | `first RELOC_CANDIDATE_RAYCAST -> RELOC_CANDIDATE_RAYCAST_BEST` | 44.0 ms | 19.8% |
| S4 post-select/trial/final raycast | `RELOC_CANDIDATE_RAYCAST_BEST -> RELOC_RAYCAST_RESULT` | 25.5 ms | 11.5% |
| S5 raycast result to metric | `RELOC_RAYCAST_RESULT -> RELOC_METRIC` | 17.7 ms | 8.0% |
| Fine ICP only | `RELOC_FINE_INPUT -> RELOC_FINE_RESULT` | 10.7 ms | 4.8% |

### 关键发现

1. `multi-candidate-3` 的最大瓶颈是 S2，平均 `80.1 ms`，占总耗时 `36%`。
2. S3 candidate raycast 平均 `44.0 ms`，占总耗时 `19.8%`，且三轮高度稳定：`43.4/44.0/44.4 ms`。
3. fine ICP 本身不是瓶颈：baseline 约 `10.2 ms`，multi-candidate 约 `10.7 ms`。
4. `small9` 更慢，主要因为 9 次外部 trial/raycast 串行，平均 ReLOC 过程 `255.3 ms`。
5. `Hough top-1` 可理解为 Hough 投票空间最高峰；`Hough top-k` 是前 k 个局部峰值，本实验 k=3。top-k 后每个峰值会进入 per-candidate RANSAC 和后续评分。

### 优先优化点

1. P1：并行化 top-k 候选的 per-candidate RANSAC，目标降低 S2。
2. P2：并行化 3 个 candidate raycast，目标降低 S3。
3. P0：增加 `RELOC_TIMING` 内部计时日志，避免继续依赖日志时间戳反推。

### 当前不能确定的点

- S2 中 `80.1 ms` 是否全部来自 per-candidate RANSAC，还是包含额外候选准备/状态复制。需要 P0 进一步拆分。
- raycast 是否可安全并行取决于 `select_reloc_candidate_by_raycast(...)` 使用的共享成员状态；实施前需审查。
- RANSAC 内部是否有共享随机源/缓存尚未确认；实施前需审查。

## 当前参数状态

### 原先硬编码在 TeethSLAM::ini() 中的关键参数

位置：`src/Core/TeethSlam.cpp:167-171`

```cpp
Eigen::Vector3i particleCube = Eigen::Vector3i(7, 7, 3);
Eigen::Vector3f particleDis = Eigen::Vector3f(2, 2, 0.1);
```

含义：

| 参数 | 当前值 | 含义 |
|---|---|---|
| `particleCube` | `(7, 7, 3)` | 粒子网格大小（X×Y×Z），实际为 7×7×3=147 个位移粒子 |
| `particleDis` | `(2, 2, 0.1)` | 每个粒子之间的位移间隔（mm），X/Y=2mm, Z=0.1mm |

### 2026-05-09 已配置化的参数

以下参数已从硬编码链路打通到 `SlamSample/algPara.json` 的 `track` 节点：

| JSON 字段 | 默认值 | 说明 |
|---|---|---|
| `particleTrackPtAfterSample` | `1500` | 粒子粗配准采样点数 |
| `particleCubeDistribution` | `[7,7,3]` | 粒子搜索网格 |
| `particleDis` | `[2.0,2.0,0.1]` | 粒子间距 |
| `particleEllipsoid` | `false` | 是否椭球播撒 |
| `particleTrackCorrDelRate` | `0.5` | 粗配准对应点删除比例 |
| `particleTrackDiagnostics` | `true` | 是否输出 `PARTICLE_TRACK_METRIC` |

对应代码路径：

- `src/Parameters/Tracking/TrackParameter.h/.cpp`
- `src/Parameters/ParamsJson.cpp`
- `src/Core/TeethSlam.h/.cpp`
- `src/Tracking/ParticleTrack.h`
- `src/Tracking/ParticalTrack.cpp`

### 已在 JSON 中的参数

位置：`src/Parameters/Tracking/TrackParameter.h`

| 参数 | 字段名 | 当前默认值 | 含义 |
|---|---|---|---|
| `icpParticleSize` | algPara.json | 控制粒子间距 | 但实际只传给 `reset_particleSize()`，不影响初始分布 |
| `particleTrackPtAfterSample` | 1500 | 粒子滤波采样后目标点数 |
| `particleCubeDistribution` | 需确认 | 粒子分布 |
| `particleEllipsoid` | false | 是否椭球播撒 |
| `particleTrackCorrDelRate` | 0.8 | 对应点删除比例 |

> 注：当前实现已将 `particleDis` 和 `particleTrackDiagnostics` 补入 JSON，且将默认 `particleTrackCorrDelRate` 对齐为历史粗配准硬编码值 `0.5`。

## 新增诊断日志

当 `particleTrackDiagnostics=true` 时，每次粗配准输出：

```text
PARTICLE_TRACK_METRIC frame=<id> status=<success/no_selected_particle/no_best_particle> initialParticles=<n> selectedParticles=<n> resampleParticles=<n> bestParticleId=<id> residual=<value> particleCube=(x, y, z) particleDis=(x, y, z) corrRatio=<value> corrDeleteRatio=<value> samplePoints=<n> secondFlow=<n> ellipsoid=<0/1>
```

该日志用于将 ICP 失败帧和粒子粗配准输入/输出状态关联起来。

### 粒子生成逻辑

`ParticleTrack::generate_partical()` (ParticalTrack.cpp:87-174):

1. 计算 `particleCube` 的半宽 `xHalf=3, yHalf=3, zHalf=1`。
2. 在 `[−xHalf, +xHalf] × [−yHalf, +yHalf] × [−zHalf, +zHalf]` 范围内，每个网格点放一个粒子。
3. 每个粒子位移 = `gridIndex * particleDis`。
4. 额外增加绕 Z 轴旋转粒子（18 个：3×3 平移 × 2 旋转方向），旋转角度 = 15°。
5. 总粒子数 = 147 + 18 = 165 个。

### 粗配准执行流程

`ParticleTrack::partical_track_teeth()` (ParticalTrack.cpp:629+):

1. `data_prepare()`：采样当前帧点云到 `_cloudMoveSample`（最多 `_pointNumAfterSample` 个点）。
2. 第一轮：TBB 并行对所有粒子执行 `count_one_particle()`（1 次迭代）。
3. 按 residual 排序，取前 `_patricleSecondFlow=8` 个粒子。
4. 第二轮：对 top-8 粒子继续迭代 `_interNum=4` 次。
5. 取 residual 最小的粒子作为 `_icpIniPosition` 输出。

## 诊断文档关键数据

来自 `docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md`:

- ICP 失败帧 48 个（successRate 90.08%）。
- 失败原因：`ret7_no_correspondence` 60.42%，`ret7_low_overlap` 27.08%。
- `largeJump=true` 占失败帧 70.83%。
- `overlapFix<0.02 或 overlapMove<0.02` 占 87.50%。
- 初值来源：`particle` 81.25%，`reloc_particle` 18.75%。

核心结论：**粒子初值偏移后，fine ICP 建不出足够对应点或 overlap 极低，被 ret7/stable 路径拒绝**。

## 粒子粗配准可调参数清单

### A 类：粒子分布参数（直接影响搜索范围和精度）

| 参数 | 当前值 | 可调范围建议 | 影响 |
|---|---|---|---|
| `particleCube` | `(7,7,3)` | `(5,5,1)` 到 `(13,13,5)` | 搜索网格大小。越大搜索越广但计算越重 |
| `particleDis` | `(2,2,0.1)` | `(0.5,0.5,0.02)` 到 `(4,4,0.3)` | 粒子间距。越大覆盖越远但精度越低 |
| Z轴旋转角度 | `15°` 硬编码 | `5°` 到 `30°` | 旋转搜索范围 |
| Z轴旋转粒子数 | 18 个 | 可增减 | 旋转覆盖密度 |
| `_patricleSecondFlow` | 8 | 4 到 16 | 第二轮精细化粒子数 |

### B 类：对应关系参数（影响 residual 质量和筛选）

| 参数 | 当前值 | 可调范围建议 | 影响 |
|---|---|---|---|
| `_interDis` | = `icpDis(1)` = 200mm | 50mm 到 300mm | 找对应点距离阈值 |
| `_corrDeleteRata` | `0.5` | 0.3 到 0.8 | 粗拼接时对应点删除比例 |
| `_corrRata` | = `IcpRataRay(0)` | 0.1 到 0.5 | 对应点占比阈值 |
| `_pointNumAfterSample` | 1500 | 500 到 3000 | 采样后点数 |
| `_badDisThreshold` | `1e6`（未启用） | 可设为 5-20mm | 提前剪枝差粒子 |

### C 类：迭代策略参数

| 参数 | 当前值 | 可调范围建议 | 影响 |
|---|---|---|---|
| `_interNum` | 4 | 2 到 8 | 第二轮每粒子迭代次数 |
| 第一轮迭代 | 1 | 1 到 3 | 第一轮粗筛精度 |

### D 类：补充粒子

| 参数 | 当前值 | 说明 |
|---|---|---|
| `_particleSetSupplementary` | 已实现但条件 `particleCube<13` 时才触发 | 当前 7<13 会触发，生成 13×13×1 的补充粒子 |
| `_particleSetOriSwarm` | 稀疏粒子集 `13×13, dis=(4,4,1)` | 当前未在 `partical_track_teeth` 中使用 |

## 优化方向初步判断

### 方向 1：扩大搜索范围（防快移/大角度）

- 增大 `particleCube` 到 `(9,9,3)` 或 `(11,11,3)`。
- 增大 `particleDis` 到 `(3,3,0.15)`。
- 增大旋转角度到 `20°`。
- 风险：计算量增加，可能引入更多干扰粒子。

### 方向 2：提高搜索精度（防平滑区域错配）

- 减小 `particleDis` 到 `(1,1,0.05)`，保持或增大 `particleCube`。
- 增加 `_patricleSecondFlow` 到 12-16。
- 增加 `_interNum` 到 6。
- 风险：计算量增加，但不一定解决初值偏移问题。

### 方向 3：启用坏粒子提前剪枝

- 设置 `_badDisThreshold` 为合理值（如 10-20mm）。
- 在第一轮迭代后立即淘汰残差过大的粒子。
- 减少第二轮无效计算。

### 方向 4：利用 `_particleSetOriSwarm` 做粗筛

- 当前 `_particleSetOriSwarm` 已生成但未使用。
- 可在第一轮前先用稀疏大范围粒子做超粗筛。
- 取 top-3 后再用精细粒子做局部优化。

### 方向 5：利用运动连续性缩小搜索范围

- 用上一帧 `_rtTwoFrame` 预测当前帧运动。
- 将预测位姿作为粒子中心，而非直接在 identity 附近搜索。
- 减小搜索范围但提高精度。

### 方向 6：区分场景自适应调参

- 平滑区域：增大搜索范围。
- 快速移动：增大搜索范围。
- 正常场景：保持当前参数。
- 需要：先完成失败帧场景分类。

## 待确认

- 失败帧 276-296 区间的具体场景特征需要逐帧日志分析。
- 参数做成 JSON 可配置后，A/B 实验环境需要搭建。

## 2026-05-09 500 帧三组 A/B 实验结果

实验目录：`dist/experiments-particle-track/20260509_151259`

实验命令：

```powershell
pwsh -File tools/run_slam_experiments.ps1 -Repeat 1 -Cases "particle-baseline,particle-wide,particle-dense" -OutputRoot "dist/experiments-particle-track" -StartIdx 0 -EndIdx 500 -Build
```

三组均 `ExitCode=0`。`-Build` 阶段输出过一次 `Error: could not load cache`，但实验脚本继续运行，三组 SlamSample 均正常完成；本次结果来自已存在的 `dist/bin/Release/SlamSample.exe`。

### 关键结果

| case | duration(s) | ICP successRate | failure attempts | unique failure frames | max consecutive unique fail | RelocFailure | particle residual p50/p95 | no_best_particle | avg selected/resample |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `particle-baseline` | 21 | 91.50% | 21 | 21 | 2 | 0 | 0.02581 / 0.11561 | 4 | 26.3 / 236.4 |
| `particle-wide` | 20 | 29.29% | 198 | 117 | 4 | 83 | 0.06304 / 1000000.00000 | 54 | 75.7 / 680.9 |
| `particle-dense` | 20 | 97.17% | 7 | 7 | 1 | 0 | 0.02238 / 0.06070 | 2 | 13.4 / 120.7 |

### 失败原因对比

| case | 失败原因 | 初值来源 |
|---|---|---|
| `particle-baseline` | `ret7_no_correspondence:19`, `ret7_low_overlap:2` | `particle:21` |
| `particle-wide` | `ret7_no_correspondence:155`, `ret7_low_overlap:33`, `ret7_other:10` | `particle:117`, `reloc_particle:81` |
| `particle-dense` | `ret7_no_correspondence:6`, `ret7_other:1` | `particle:7` |

### 失败帧段

- `particle-baseline`：`6, 9, 11, 31, 91, 94, 100, 105, 109, 114, 135, 139, 153, 168, 174-175, 177-178, 188, 201, 248`
- `particle-wide`：失败几乎贯穿中后段，117 个 unique failure frames；从 `120` 后基本进入高频失败/重定位失败状态。
- `particle-dense`：`11, 41, 91, 105, 114, 165, 201`

### 本轮结论

1. `particle-dense` 是本轮最优：成功率从 baseline 的 `91.50%` 提升到 `97.17%`，失败 attempts 从 `21` 降到 `7`，最长连续失败从 `2` 降到 `1`。
2. `particle-wide` 明显反证：盲目扩大搜索范围会显著破坏 tracking，成功率降到 `29.29%`，并触发 `83` 次 ReLOC failure。
3. 当前数据不支持“主要问题是搜索范围不足”；更支持“粒子间距过粗，粗配准搜索精度不足”。
4. `particle-dense` 的运行时没有明显变差：本轮 duration 20s，和 baseline 21s 接近；但该结论还需要多轮重复验证，避免单轮抖动。
5. 后续优先方向应从“大范围粒子”转为“更密粒子 / 局部精细搜索 / motion prior 缩小中心偏差”。

### 下一步建议

1. 对 `particle-dense` 做 3-5 轮重复实验，确认稳定性。
2. 追加 `particle-dense-1500`（`[9,9,3] + [1,1,0.05] + 1500`）与 `particle-dense-7cube`（`[7,7,3] + [1,1,0.05] + 1500/2000`），区分“点数提升”和“粒子间距变密”的贡献。
3. 不建议继续扩大到 `particle-wide` 方向，除非后续引入 motion prior 或两阶段 coarse-to-fine 防止大范围误选。

## 2026-05-09 dense 方向对照实验

实验目录：`dist/experiments-particle-track-contrast/20260509_211355`

实验命令：

```powershell
pwsh -File tools/run_slam_experiments.ps1 -Repeat 1 -Cases "particle-baseline,particle-dense-1500,particle-dense-7cube,particle-dense" -OutputRoot "dist/experiments-particle-track-contrast" -StartIdx 0 -EndIdx 500
```

### 实验目的

拆分 `particle-dense` 的收益来源：

- 收益主要来自 `particleDis` 变密？
- 还是来自 `particleCube` 从 `[7,7,3]` 扩大到 `[9,9,3]`？
- 或者来自 `particleTrackPtAfterSample` 从 `1500` 提升到 `2000`？

### 四组对比

| case | particleCubeDistribution | particleDis | samplePoints |
|---|---|---|---:|
| `particle-baseline` | `[7,7,3]` | `[2.0,2.0,0.1]` | 1500 |
| `particle-dense-1500` | `[9,9,3]` | `[1.0,1.0,0.05]` | 1500 |
| `particle-dense-7cube` | `[7,7,3]` | `[1.0,1.0,0.05]` | 1500 |
| `particle-dense` | `[9,9,3]` | `[1.0,1.0,0.05]` | 2000 |

### 关键结果

| case | ICP successRate | failure attempts | unique failure frames | RelocFailure | particle residual p50/p95 | no_best_particle | avg selected/resample |
|---|---:|---:|---:|---:|---:|---:|---:|
| `particle-baseline` | 92.34% | 19 | 17 | 2 | 0.02753 / 0.21345 | 6 | 22.3 / 200.9 |
| `particle-dense-1500` | 93.98% | 15 | 15 | 0 | 0.02724 / 0.12047 | 2 | 18.7 / 168.3 |
| `particle-dense-7cube` | 93.93% | 15 | 15 | 0 | 0.02551 / 0.10009 | 2 | 20.7 / 186.4 |
| `particle-dense` | 97.57% | 6 | 6 | 0 | 0.02227 / 0.05329 | 2 | 15.9 / 143.3 |

### 本轮增量结论

1. **单独把粒子间距变密就已经有效。**
   - 无论是 `particle-dense-1500` 还是 `particle-dense-7cube`，都比 baseline 更好。
   - 这说明收益的主来源不是扩大 `particleCube`，而是 `particleDis` 从 `[2,2,0.1]` 变为 `[1,1,0.05]`。

2. **`[9,9,3]` 对比 `[7,7,3]` 的贡献不明显。**
   - `particle-dense-1500` 与 `particle-dense-7cube` 几乎持平：`93.98%` vs `93.93%`。
   - 当前数据不支持“必须把 cube 扩到 9 才有效”。

3. **`samplePoints` 从 1500 提升到 2000 的贡献非常明显。**
   - `particle-dense`（2000 点）从 `93.9x%` 进一步提升到 `97.57%`。
   - failure attempts 从 `15` 下降到 `6`，是本轮最强正向信号。

4. **当前最优组合是：更密粒子 + 更高采样点数。**
   - 推荐优先候选：`particleCubeDistribution=[9,9,3]`、`particleDis=[1,1,0.05]`、`particleTrackPtAfterSample=2000`。

5. **如果要追求“最小改动”，下一候选应优先测试 `[7,7,3] + [1,1,0.05] + 2000`。**
   - 因为本轮显示 cube 从 7 扩到 9 的收益很弱，而 samplePoints 的收益更强。
   - 这意味着可能存在一个更便宜的近似最优点：不扩大 cube，只提高粒子密度和采样点数。

### 更新后的下一步建议

1. 追加 `particle-dense-7cube-2000` 对照，验证“保留 7cube，仅提高粒子密度和采样点数”是否已足够逼近最优。
2. 对 `particle-dense` 与 `particle-dense-7cube-2000` 各做 3-5 轮重复实验，确认结果不是单轮偶然。
3. 若 7cube-2000 接近 dense，则优先选择更小搜索空间的方案，降低误选风险。

## 2026-05-11 跨数据集验证：dense vs dense-7cube-2000

### 目的

验证第二轮得到的判断是否能跨数据集成立：

- 是否确实需要 `particleCubeDistribution=[9,9,3]`
- 还是 `particleCubeDistribution=[7,7,3] + particleDis=[1,1,0.05] + samplePoints=2000` 就足够

### 使用的数据集

- `D:\Data\output260128_CastModel_bareEquip_01\Upper\`
- `D:\Data\output260128_CastModel_bareEquip_03\Upper\`
- `D:\Data\output260128_CastModel_bareEquip_04\Upper\`

说明：`...02` 本轮 500 帧实验在 1 秒内结束，表现异常，疑似数据结构/可用帧与其他组不一致，本轮不纳入结论。

### 对照组

| case | cube | dis | samplePoints |
|---|---|---|---:|
| `particle-dense` | `[9,9,3]` | `[1,1,0.05]` | 2000 |
| `particle-dense-7cube-2000` | `[7,7,3]` | `[1,1,0.05]` | 2000 |

### 结果汇总

| dataset | dense successRate | dense-7cube-2000 successRate | delta | dense failure attempts | 7cube-2000 failure attempts |
|---|---:|---:|---:|---:|---:|
| `01` | 97.17% | 92.31% | +4.86% | 7 | 19 |
| `03` | 96.81% | 93.63% | +3.18% | 8 | 16 |
| `04` | 94.38% | 87.20% | +7.18% | 14 | 32 |

平均 successRate 提升：`+5.07%`

### 观察

1. `particle-dense` 在 01 / 03 / 04 三个数据集上全部优于 `particle-dense-7cube-2000`。
2. 优势不是边缘收益，而是稳定的 `+3.18% ~ +7.18%` successRate 提升。
3. 失败 attempts 在三个数据集上都显著更低：
   - 01: `7 vs 19`
   - 03: `8 vs 16`
   - 04: `14 vs 32`
4. `particle-dense-7cube-2000` 更容易出现 `ret7_low_overlap`，说明减小 cube 会带来明显的搜索覆盖不足。
5. 因此，前一轮“cube 扩大收益有限”的判断，在跨数据集条件下需要修正：

```text
在单一数据集上 cube 扩大贡献不显著，
但跨数据集后，[9,9,3] 相比 [7,7,3] 的收益是稳定且明显的。
```

### 更新后的结论

1. 当前默认候选参数应优先选择：

```text
particleCubeDistribution = [9, 9, 3]
particleDis = [1.0, 1.0, 0.05]
particleTrackPtAfterSample = 2000
```

2. `particle-dense-7cube-2000` 不再是“近似最优”的有力候选，只能算成本更低但效果明显退化的备选。
3. 目前没有足够理由继续回退到 7cube。

### 是否需要扩大到 1000 帧

当前建议：**暂不急着扩大到 1000 帧。**

原因：

1. 01 / 03 / 04 三个独立 500 帧数据集已经给出一致方向；
2. `particle-dense` 对 `particle-dense-7cube-2000` 的优势不小，信号强；
3. 在 1000 帧之前，更值得先处理 `...02` 数据集异常结束问题，确认它是否是数据问题还是路径/帧组织问题。

若后续需要做默认参数定版，再执行：

- `01/03/04` 各 1000 帧一轮，或
- `01/03/04` 各 500 帧 3 轮重复

用于确认长期稳定性和随机扰动下的波动范围。

## 2026-05-11 稳定性实验：particle-dense 500 帧 × 3 轮

### 实验设置

- 数据集：`01 / 03 / 04`
- 参数：`particle-dense = [9,9,3] + [1,1,0.05] + 2000`
- 每个数据集运行 `500` 帧，重复 `3` 轮

实验目录：

- `dist/experiments-particle-dense-stability-01/20260511_135406`
- `dist/experiments-particle-dense-stability-03/20260511_135406`
- `dist/experiments-particle-dense-stability-04/20260511_135406`

### 数据集 01

| round | successRate | failure | relocFailure | duration |
|---|---:|---:|---:|---:|
| 1 | 96.76% | 30 | 0 | 23s |
| 2 | 97.17% | 7 | 0 | 22s |
| 3 | 97.17% | 7 | 0 | 22s |

汇总：`avg=97.03%`，`min=96.76%`，`max=97.17%`，`std=0.19`。

### 数据集 03

| round | successRate | failure | relocFailure | duration |
|---|---:|---:|---:|---:|
| 1 | 95.18% | 30 | 0 | 22s |
| 2 | 94.38% | 22 | 0 | 22s |
| 3 | 97.20% | 30 | 0 | 21s |

汇总：`avg=95.59%`，`min=94.38%`，`max=97.20%`，`std=1.19`。

### 数据集 04

| round | successRate | failure | relocFailure | duration |
|---|---:|---:|---:|---:|
| 1 | 95.18% | 30 | 0 | 22s |
| 2 | 94.38% | 22 | 0 | 22s |
| 3 | 90.84% | 30 | 2 | 21s |

汇总：`avg=93.47%`，`min=90.84%`，`max=95.18%`，`std=1.89`。

### 本轮稳定性结论

1. `particle-dense` 在数据集 `01` 上已经表现出较强稳定性，3 轮 successRate 波动很小。
2. 在 `03` 和 `04` 上，successRate 仍保持在 `90%+`，但波动显著高于 `01`，说明该参数组已具备跨数据集可用性，但还没达到“几乎无波动”的程度。
3. `04` 的第 3 轮出现 `relocFailure=2`，提示该参数虽然是当前最佳候选，但在更难场景下仍有一定不稳定边界。
4. 因此，当前可以把 `particle-dense` 视为**默认候选参数**，但若要定版为强默认值，仍建议在后续补一轮更长序列或补场景原因分析。

### 对是否扩大到 1000 帧的更新判断

当前判断：**可以先不立刻扩大到 1000 帧，但已经接近需要 1000 帧确认的阶段。**

推荐顺序：

1. 先分析 `04` 第 3 轮为何退化；
2. 如果退化原因无法从现有 500 帧日志直接解释，再对 `04` 跑 1000 帧；
3. 若要最终定版，则至少补一组 `1000` 帧长序列验证。

## 2026-05-11 调试：dataset 04 第 3 轮为何退化

调试对象：

- 数据集：`output260128_CastModel_bareEquip_04`
- 轮次：`dist/experiments-particle-dense-stability-04/20260511_135406/03_particle-dense`
- 参数：`particle-dense = [9,9,3] + [1,1,0.05] + 2000`

### 现象

该轮 successRate 下降到 `90.84%`，并出现 `relocFailure=2`，明显差于同数据集前两轮。

失败段：

```text
61, 96, 100, 108, 122, 137, 148, 157, 163, 168, 171, 183, 207, 225, 230-231, 236, 239-243, 246-247, 249-251
```

可见失败并不是从一开始就崩，而是从中后段逐步增多，末段出现连续失败簇。

### 聚合证据

- 总失败 attempts：`30`
- 失败原因：`ret7_no_correspondence:25`，`ret7_low_overlap:5`
- `corrCount=0`：`25 / 30`
- `overlapFix < 0.02`：`30 / 30`
- `largeJump=true`：`17 / 30`
- `initToFinalT > 5mm`：`15 / 30`
- `initToFinalRDeg > 5°`：`15 / 30`
- 失败帧粗配准 residual 平均值：`0.112134`
- 失败帧粗配准 residual p95：`0.304379`

### 关键观察

1. `PARTICLE_TRACK_METRIC` 在失败帧上通常仍然是 `status=success`，而不是 `no_best_particle`。
   - 说明不是“粒子完全找不到候选”，而是“粒子给出的最优候选看起来收敛了，但送进 fine ICP 后没有建立出有效对应点”。

2. 大多数失败帧的 `corrCount=0` 且 `overlapFix=0` / `overlapMove=0`。
   - 这说明 fine ICP 失败的直接表现仍然是：**进入了完全无对应点区域**。

3. 部分失败帧的 `initToFinalT` / `initToFinalRDeg` 很小，但仍然 `corrCount=0`。
   - 例如 frame `61 / 96 / 122 / 137 / 171` 一类帧，并不一定伴随大 jump。
   - 这说明并不是所有失败都来自“位姿跳太远”；还有一类失败更像是**局部几何/可见区域退化导致 overlap 突然断掉**。

4. 后段连续失败簇（如 `239-243`, `249-251`）更值得警惕。
   - 单点失败可能是偶发几何退化；连续失败更像是参考帧质量下降、局部可见区域变化、或进入不利扫描姿态后，粒子初值与可见部分不再匹配。

### Root Cause 判断

当前证据支持的 root cause 不是“代码 bug”或“参数完全错误”，而是：

```text
在 dataset 04 的中后段，tracking 进入了对 overlap 更敏感的扫描区间。
ParticleTrack 虽然还能给出一个低 residual 的局部候选，
但该候选对 fine ICP 来说已经落在无有效对应点 / 极低重叠区域，
于是出现 ret7_no_correspondence，并在后段演化成连续失败簇。
```

更具体地说：

- **主导失败模式**：不是 `no_best_particle`，而是“粗配准成功但 fine ICP 建不出 correspondence”；
- **主导退化因素**：中后段 overlap 断裂，而不是单纯的搜索空间不足；
- **次级因素**：其中约一半失败帧伴随 `largeJump`，说明有一部分失败仍然含有位姿偏移放大问题。

### 对后续动作的影响

1. 这轮调试不支持“再继续扩大 particleCube”作为首选动作。
   - 因为当前主症状不是粒子完全失效，而是 overlap 断裂后 fine ICP 没有对应点。

2. 更值得优先追加的方向：
   - 参考帧质量 / 可见区域质量评估；
   - 失败簇前后的 referFrame 与 currentFrame 可视区域分析；
   - 失败时是否需要更保守地触发 re-reference / re-raycast / motion prior。

3. 若只从“是否要跑 1000 帧”决策：
   - 当前 500 帧已经足够解释 why 退化；
   - **1000 帧不是必须先做的下一步**；
   - 下一步更有信息量的是分析 `04` 后段失败簇附近的参考帧质量与 overlap 变化。

## 2026-05-11 代码层补充：referFrame / overlap gate 机制

### referFrame 的生成与替换路径

代码位置：`src/Core/TeethSlam.cpp`

#### 常规 tracking 路径

- tracking 主循环直接使用 `const PointImage& referFrame = _dataForTrack._referFrame;`
- 粗配准调用：

```cpp
_particleTrackRough->partical_track_teeth(referFrame, *pCurrentFrameCloud, _icpIniPosition, frameId)
```

- fine ICP 调用：

```cpp
fine_regist(referFrame, thisFrame, ..., "particle", ...)
```

说明：**tracking 阶段不会临时构造新的 referFrame，而是直接复用 `_dataForTrack._referFrame`。**

#### referFrame 的 raycast 生成

代码位置：`TeethSLAM::rayCast(...)`，约 `2125-2161`

关键逻辑：

```cpp
_dataForTrack._referFrame.setZero();
_fusionAttach->raycast_teeth(..., _dataForTrack._referFrame, ...);
_dataForTrack._referFrame.to_ori_coor();
```

说明：

1. referFrame 是通过 raycast 从当前 map/volume 直接生成的；
2. 生成前会先 `setZero()`，因此新的 referFrame 会完全覆盖旧内容；
3. 如果 raycast 得到的 referFrame 质量不好，tracking 后续仍会直接使用它，除非走到 ReLOC 回退路径。

#### ReLOC 路径的 referFrame 替换与回退

代码位置：`feature_align_updata_dataForTrack(...)`，约 `2218-2255`

关键逻辑：

```cpp
PointImage temp_refer = dataForTrack._referFrame;
dataForTrack._referFrame.setZero();
RetVal relocRaycastResult = raycast(currentFrameCloud, featureAlignResult, dataForTrack._referFrame, false);

if (dataForTrack._referFrame.count_vaildNum() < _icpLimitNum) {
    dataForTrack._referFrame = temp_refer;
    return false;
}
```

说明：

1. ReLOC 成功后会尝试用 featureAlignResult 重新 raycast 一张 referFrame；
2. 若新的 referFrame 点数太少，会回退到旧 referFrame；
3. 这说明系统内部已经承认：**referFrame 的质量/规模本身就是 tracking 成败的关键因素。**

### fine ICP 的失败 gate 机制

代码位置：`src/Tracking/IcpBaseOnCam.cpp`

#### final gate 入口

`realTime_icp_and_check_teeth(...)` 的流程是：

```cpp
realTime_icp_teeth(...)
-> check_overlap_rate_and_Stable_after_icp_teeth(...)
```

说明：前半段求出位姿，后半段才判断这次位姿是否可接受。

#### overlap / corr gate

`check_overlap_rate_and_Stable_after_icp_teeth(...)` 里，核心拒绝逻辑包括：

1. 若 `_residual > _disAvgThread`，要求更高的当前帧 overlap；
2. 否则按 `_IcpRataRay(0/1)` 计算固定帧/浮动帧最小 correspondence 阈值；
3. 当：

```cpp
(_correspondNum <= _corrPoint[1] || _correspondNum <= _corrPoint[2]) && _correspondNum < 1000
```

时，直接：

```cpp
_residual = 1e6;
return RetVal_MULTIPLY_REGIONS;
```

4. 随后还会做稳定性判定（eigen ratio + overlap gate）；不满足也会返回 `RetVal_MULTIPLY_REGIONS`。

### 与 dataset 04 第 3 轮退化的对应关系

把代码和日志放在一起看，结论更清楚：

1. 失败帧里大多数 `PARTICLE_TRACK_METRIC status=success`，说明 ParticleTrack 找到了一个局部解；
2. 但 fine ICP 后续在 `check_overlap_rate_and_Stable_after_icp_teeth()` 里发现：
   - `corrCount=0` 或极低
   - `overlapFix/overlapMove` 极低
   - 最终触发 `RetVal_MULTIPLY_REGIONS`
3. 因此 dataset 04 的中后段退化，代码层面最符合的机制是：

```text
raycast 生成的 referFrame 在某些中后段扫描姿态下，
对当前帧的可见几何重叠已经不足；
ParticleTrack 仍能在该 referFrame 上找到一个局部低 residual 候选，
但 fine ICP 的 correspondence / overlap gate 会把它拒绝掉。
```

### 进一步收敛的判断

当前更像是：

- **主矛盾：referFrame 与 currentFrame 的几何可见重叠退化**
- **次矛盾：粗配准在 overlap 已脆弱时仍会偶发 jump，放大失败**

因此，下一步若继续深挖，最有价值的方向不是单纯改粒子参数，而是：

1. 为 referFrame 增加质量评分 / 老化机制；
2. 分析失败簇前后 referFrame 的 `count_vaildNum`、视角和覆盖范围；
3. 在 overlap 已脆弱的区间，更早触发 re-reference / re-raycast / motion prior。

## 2026-05-11 失败簇前后 referFrame 质量变化

分析对象仍为：

- `dist/experiments-particle-dense-stability-04/20260511_135406/03_particle-dense`

### 观察窗口

1. 失败簇前：`220-224`
2. 失败入口：`225`
3. 中后段连续失败簇：`239-243`
4. 恢复段：`244-251`

### 指标对比

| 窗口 | referValid | currValid avg(min-max) | overlapFix avg(min-max) | overlapMove avg(min-max) | roughResidual avg(min-max) | corrCount avg(min-max) | success/fail |
|---|---:|---:|---:|---:|---:|---:|---:|
| `220-224` | 169600 | 112507 (87595-143384) | 0.2076 (0.1587-0.2513) | 0.3134 (0.2972-0.3317) | 0.027158 (0.020188-0.041531) | 35207.6 (26918-42618) | 5 / 0 |
| `225` | 169600 | 74256 | 0.0000 | 0.0000 | 0.087003 | 0 | 0 / 1 |
| `239-243` | 169600 | 49427.8 (23620-116818) | 0.0617 (0.0033-0.1549) | 0.1851 (0.0238-0.3724) | 0.059867 (0.016756-0.153482) | 10460.6 (562-26265) | 3 / 2 |
| `244-251` | 169600 | 87343.4 (39394-132500) | 0.1651 (0.0316-0.2916) | 0.3182 (0.1358-0.8033) | 0.047118 (0.031965-0.118449) | 27990.8 (5351-49450) | 8 / 0 |

### 这组数据说明什么

#### 1. referFrame 本身没有明显“点数退化”

最关键的观察是：

```text
referValid 始终固定为 169600
```

这说明在 `04` 第 3 轮后段失败时，**referFrame 不是因为点数太少而坏掉**。它并没有出现 `count_vaildNum` 级别的明显退化。

因此，当前不支持“referFrame 变小 / refer_too_small 是主因”这个假设。

#### 2. 真正剧烈变化的是 currentFrame 的有效点数和与 referFrame 的重叠

从 `220-224` 到 `225`：

- `currValid` 从均值 `112507` 掉到 `74256`
- `overlapFix/overlapMove` 从 `0.20+/0.31+` 直接掉到 `0/0`
- `corrCount` 从 `35207.6` 直接掉到 `0`
- `roughResidual` 从 `0.027` 抬升到 `0.087`

这说明失败入口更像是：

```text
当前帧可用几何/可见区域突然变差，
导致它和 referFrame 的有效重叠瞬间断裂。
```

#### 3. 中后段连续失败簇仍然不是 referFrame 点数问题，而是“重叠不稳定”问题

在 `239-243`：

- `referValid` 仍固定 `169600`
- `currValid` 明显偏低，最低只有 `23620`
- `overlapFix` 最低到 `0.0033`
- `corrCount` 最低仅 `562`

说明这里是：

```text
referFrame 存在且规模稳定，
但 currentFrame 的有效区域过少/过偏，
导致二者重叠落到 fine ICP gate 以下。
```

#### 4. 恢复段再次证明问题是“重叠关系可恢复”，而不是 referFrame 永久失效

在 `244-251`：

- `referValid` 仍没变
- `currValid` 回升到均值 `87343`
- `overlapFix / overlapMove` 回升
- `corrCount` 回到 `27990+`
- 连续 8 帧全部成功

这进一步说明：

```text
问题不是 referFrame 已经永久坏掉，
而是某些中后段 currentFrame 与 referFrame 的几何关系临时进入了低重叠区，
随后又恢复。
```

### 更新后的 root cause

把代码和这组前后窗口数据结合起来，当前最收敛的判断是：

```text
dataset 04 第 3 轮退化的主因不是 referFrame 点数退化，
而是 currentFrame 在中后段若干区间的有效几何显著下降，
使它与固定 referFrame 的 overlap 突然断裂，
从而触发 fine ICP 的 correspondence / overlap gate 拒绝。
```

### 对后续工作的启发

1. 如果继续查 referFrame，不应只看 `referValid`，而应看：
   - referFrame 的空间分布是否偏旧 / 偏离当前扫描区域；
   - referFrame 与 currentFrame 的视角一致性；
   - 是否需要按局部可见性而不是全局点数来判 referFrame 质量。

2. 下一步最有价值的策略方向可能是：
   - 增加 **局部 overlap / 可见性质量评分**；
   - 当 `currValid` 急剧下降且 roughResidual 抬升时，更早触发 referFrame 更新；
   - 让 re-reference 的条件更依赖“当前帧可见区域变化”，而不是只依赖 fail count。

## 2026-05-11 设计方案：referFrame 局部质量 / 更新触发机制

### 设计目标

基于 `04` 数据组的证据，当前要解决的问题不是 referFrame 点数不足，而是：

```text
referFrame 全局有效点数稳定，
但 currentFrame 的局部可见几何变化后，二者 overlap 会短时断裂。
```

因此，新机制目标是：

1. 在 fine ICP 完全失败前，识别“当前帧可见性变差 + overlap 变脆弱”的状态；
2. 避免只依赖 `_icpFailTime > ReLOC_threshold` 才触发 ReLOC / re-reference；
3. 不直接放宽 fine ICP gate，避免错误位姿被接受；
4. 优先做轻量诊断与保守触发，不引入大范围结构重构。

### 方案 A：失败后质量驱动 re-reference（保守补救）

触发点：fine ICP 失败后。

逻辑：

```text
若 ICP 失败原因是 ret7_no_correspondence / ret7_low_overlap，
并且满足：
  corrCount == 0 或 overlapFix < 0.02
  currValid 明显低于近期成功帧均值
  ParticleTrack status=success
则不只是累加 fail count，
而是立即进入一次 re-reference / raycast / ReLOC 尝试。
```

优点：实现简单，风险低；不改变成功帧行为；直接针对 `04` 的失败模式。

缺点：仍然是失败后补救；对连续失败簇的第一帧没有预防能力。

### 方案 B：成功帧上的局部质量预警（推荐）

触发点：fine ICP 成功后，也记录质量趋势。

维护最近 `N=5~10` 个成功帧统计：

```text
avgCurrValid
avgOverlapFix
avgOverlapMove
avgRoughResidual
```

每帧计算：

```text
currValidDrop = currValid / avgCurrValid
overlapWeak = overlapFix < 0.08 或 overlapMove < 0.15
roughWorse = roughResidual > avgRoughResidual * 2.0
```

若成功帧已经出现：

```text
currValidDrop < 0.65
且 overlapWeak
且 roughWorse 或 largeJump
```

则标记 `referFrameLocalQualityWeak=true`，下一帧或当前帧后触发一次更保守的 referFrame 更新策略。

优点：可以在完全 `corrCount=0` 前提前预警；和 `04` 的窗口数据吻合；不放宽 ICP gate，只改变“何时更新/重参考”。

缺点：需要维护近期统计；阈值需要实验校准。

### 方案 C：局部可见性分桶评分（长期方案）

将 referFrame / currentFrame 按图像区域或 3D 空间网格分桶，计算局部覆盖：

```text
bucketCoverageFix
bucketCoverageMove
bucketOverlapEstimate
```

当当前帧有效点集中在与 referFrame 覆盖弱相关的区域时，提前触发 re-reference。

优点：最贴合“局部 overlap 断裂”本质；比全局 `referValid/currValid` 更准确。

缺点：实现和验证成本更高；需要设计空间分桶、统计口径、可视化/日志。

### 推荐路线

推荐先实现 **方案 B + 方案 A 的组合**：

```text
第一阶段：只加诊断，不改变行为
  - 记录最近成功帧窗口统计
  - 输出 REFER_QUALITY_METRIC
  - 复盘 04 的失败簇，验证指标是否提前预警

第二阶段：保守启用触发
  - 对连续出现 qualityWeak 的帧，提前触发 re-reference / re-raycast
  - 对 ret7_no_correspondence 且 qualityWeak 的失败帧，立即走 ReLOC，而不是等 fail count 超阈值
```

不建议第一步直接做方案 C，也不建议先改 `check_overlap_rate_and_Stable_after_icp_teeth()` 的阈值。

### 建议新增日志

```text
REFER_QUALITY_METRIC frame=<id>
  referValid=<n>
  currValid=<n>
  currValidRatioToRecent=<r>
  overlapFix=<r>
  overlapMove=<r>
  roughResidual=<r>
  roughResidualRatioToRecent=<r>
  largeJump=<0/1>
  qualityWeak=<0/1>
  action=<none/mark/re_reference/reloc>
```

### 初始阈值建议

| 指标 | 初始阈值 | 依据 |
|---|---:|---|
| `currValidRatioToRecent` | `< 0.65` | `225` 从 `112507` 降到 `74256`，约 `0.66`；`239-243` 更低 |
| `overlapFix` | `< 0.08` | 成功稳定段约 `0.16~0.25`，脆弱段可降至 `0.003~0.08` |
| `overlapMove` | `< 0.15` | 成功稳定段约 `0.30+`，失败入口可为 `0` |
| `roughResidualRatioToRecent` | `> 2.0` | `225` 从约 `0.027` 抬到 `0.087` |

### 成功标准

1. 不降低 `particle-dense` 在 `01/03/04` 上的正常成功率；
2. dataset `04` 第 3 轮中，`REFER_QUALITY_METRIC qualityWeak=true` 应至少提前覆盖 `225`、`239-243` 这类失败/脆弱区间；
3. 启用行为后，`04` 的 `ret7_no_correspondence` 和连续失败簇应减少；
4. 不允许通过放宽 overlap gate 来“假成功”。

## 2026-05-11 实施验证：REFER_QUALITY_METRIC 第一阶段

### 实现位置

已在 `src/Core/TeethSlam.cpp` 的 `record_icp_frame_metrics()` 中统一挂接 `record_refer_quality_metric()`。

这样做的原因是该函数已经拿到完整上下文：

- `referValid`
- `currValid`
- `corrCount` 派生出的 `overlapFix / overlapMove`
- `roughResidual`
- `largeJump`
- 当前帧 fine ICP 是否成功

因此第一阶段诊断不需要改 `ParticleTrack`、`IcpBaseOnCam` 或 raycast 路径，也不影响 tracking 行为。

### 当前日志字段

```text
REFER_QUALITY_METRIC frame=<id>
  referValid=<n>
  currValid=<n>
  currValidRatioToRecent=<r>
  overlapFix=<r>
  overlapMove=<r>
  roughResidual=<r>
  roughResidualRatioToRecent=<r>
  largeJump=<bool>
  qualityWeak=<bool>
  action=<none/diagnose_only>
  recentWindow=<n>
  avgCurrValid=<n>
  avgOverlapFix=<r>
  avgOverlapMove=<r>
  avgRoughResidual=<r>
```

`action=diagnose_only` 是刻意设计：第一阶段只证明指标有效，不触发 re-reference / ReLOC。

### 验证命令与结果

构建验证：

```powershell
cmake --build "dist/build" --config Release --target SlamSample
```

结果：`Slam.dll` 与 `SlamSample.exe` 生成成功。

04 片段验证：

```powershell
pwsh -File "tools/run_slam_experiments.ps1" \
  -Repeat 1 \
  -Cases "particle-dense" \
  -OutputRoot "dist/experiments-refer-quality-04" \
  -DataPath "D:/Data/output260128_CastModel_bareEquip_04/Upper" \
  -StartIdx 0 \
  -EndIdx 252
```

结果目录：`dist/experiments-refer-quality-04/20260511_164458`，进程 `ExitCode=0`，日志中已出现 `REFER_QUALITY_METRIC`。

### 关键样本

frame `100`：fine ICP 失败，诊断明确标弱。

```text
currValidRatioToRecent=0.1850
overlapFix=0.0000
overlapMove=0.0000
roughResidualRatioToRecent=1.4191
qualityWeak=true
```

frame `101`：fine ICP 成功，但局部质量已经偏弱。

```text
currValidRatioToRecent=0.5489
overlapFix=0.0985
overlapMove=0.2811
qualityWeak=true
```

frame `102`：fine ICP 成功，但仍处于低 current visibility 区间。

```text
currValidRatioToRecent=0.6324
overlapFix=0.0904
overlapMove=0.2407
qualityWeak=true
```

### 当前结论

第一阶段诊断已经证明一件事：

```text
qualityWeak 不只会在失败帧上触发，
也会在“ICP 仍成功但 currentFrame 有效几何已经明显低于近期成功帧”的帧上触发。
```

这正是后续 re-reference / ReLOC 提前触发机制需要的信号：它能区分“当前仍成功但局部质量已经脆弱”的状态，而不是等 `corrCount=0` 后才补救。

但它还没有证明阈值可以直接定版。原因是早期 frame `4` 也出现了 `overlapFix=0 / overlapMove=0 / qualityWeak=true`，说明当前阈值可能会标出一部分启动早期或短暂异常帧。

### 下一步判断

可以进入第二阶段设计，但应保持保守：

1. 不要一帧 `qualityWeak=true` 就立即强制 re-reference；
2. 优先使用连续 `qualityWeak` 或 `ret7 + qualityWeak` 作为触发；
3. 触发行为仍不应放宽 fine ICP gate；
4. 在启用行为前，需要对 `04` 第 3 轮完整失败簇统计 `qualityWeak` 的覆盖率和误报率。

## 2026-05-11 触发规则统计：qualityWeak 覆盖率与误报率

### 统计对象

- 日志：`dist/experiments-refer-quality-04/20260511_164458/01_particle-dense/log_2026-05-11_16-44-58.log`
- 数据：`output260128_CastModel_bareEquip_04`
- 范围：`0~252` 输入，日志中有 `125` 个带 `ICP_METRIC + REFER_QUALITY_METRIC` 的帧

### 总体覆盖

| 指标 | 数值 |
|---|---:|
| ICP metric 帧数 | 125 |
| ICP 成功帧 | 121 |
| ICP 失败帧 | 4 |
| `qualityWeak=true` 总数 | 26 |
| 失败帧被 `qualityWeak` 覆盖 | 4 / 4 |
| 失败覆盖率 | 100% |
| 成功帧被 `qualityWeak` 标记 | 22 / 121 |
| 成功弱标记率 | 18.18% |

4 个失败帧如下：

| frame | reason | currValidRatioToRecent | overlapFix | overlapMove | roughResidualRatioToRecent | qualityWeak |
|---:|---|---:|---:|---:|---:|---|
| 61 | ret7_no_correspondence | 0.68 | 0.00 | 0.00 | 0.74 | true |
| 96 | ret7_no_correspondence | 0.77 | 0.00 | 0.00 | 1.53 | true |
| 100 | ret7_no_correspondence | 0.18 | 0.00 | 0.00 | 1.42 | true |
| 122 | ret7_no_correspondence | 0.39 | 0.00 | 0.00 | 3.09 | true |

解释：`qualityWeak` 当前作为诊断信号是有效的。它没有漏掉这次 04 片段里的失败帧。

### 候选触发规则对比

| 规则 | 标记帧数 | 覆盖失败帧 | 失败覆盖率 | 标记成功帧 | 成功标记率 | 适合用途 |
|---|---:|---:|---:|---:|---:|---|
| `qualityWeak` | 26 | 4 | 100% | 22 | 18.18% | 诊断，不适合直接改行为 |
| `overlapFix < 0.02 or overlapMove < 0.02` | 5 | 4 | 100% | 1 | 0.83% | 失败后强信号 |
| `qualityWeak && currValidRatioToRecent < 0.65` | 19 | 2 | 50% | 17 | 14.05% | 不适合单独使用，会漏失败 |
| `qualityWeak && overlapFix < 0.08` | 14 | 4 | 100% | 10 | 8.26% | 较好的低重叠诊断规则 |
| `currValidRatioToRecent < 0.65 && overlapFix < 0.08` | 12 | 2 | 50% | 10 | 8.26% | 不适合单独使用，会漏失败 |
| `ret7 + qualityWeak` | 4 | 4 | 100% | 0 | 0% | 推荐第二阶段第一步 |
| `ret7 + hardOverlapZero` | 4 | 4 | 100% | 0 | 0% | 推荐第二阶段第一步 |

### 对成功帧预警的统计

如果只在成功帧上做提前动作，需要非常保守：

| 规则 | 标记成功帧 | 成功触发率 | 帧号 |
|---|---:|---:|---|
| 连续 2 帧 `qualityWeak && overlapFix < 0.08` | 2 | 1.65% | 66, 109 |
| 5 帧内 3 帧 `qualityWeak && overlapFix < 0.08` | 1 | 0.83% | 109 |

这说明：成功帧提前预警确实可以做到低频，但当前样本还不能证明它会直接减少后续失败。它更适合作为下一轮实验开关，而不是马上默认启用。

### 当前建议

第二阶段建议分两小步：

1. **先实现失败后保守补救**：当 fine ICP 返回 ret7 且满足 `qualityWeak=true` 或 `overlapFix/overlapMove≈0` 时，不再只等 `_icpFailTime` 累积，而是立即尝试 ReLOC / re-reference。
2. **暂不默认启用成功帧提前 re-reference**：先继续记录连续弱质量事件，等完整 04 第 3 轮或更多数据证明它能减少连续失败簇，再把“连续 weak”作为行为开关。

这个顺序的风险最低：不会放宽 ICP 成功标准，也不会对成功帧引入过多行为扰动。

### 2026-05-11 复核后处理：方案先回退

复核结论：`REFER_QUALITY_METRIC` 作为离线分析信号是有解释力的，但作为继续工程化的实时机制，当前收益一般。

主要原因：

1. `qualityWeak` 对失败帧覆盖很好，但对成功帧也有一定标记率，说明它不是一个足够干净的行为触发信号；
2. 更保守的触发规则虽然能降低误触发，但收益主要集中在“失败后补救”，对提前避免失败的证明不足；
3. 现有 `ICP_METRIC` 已经记录 `corrCount / overlapFix / overlapMove / referValid / currValid`，离线分析仍可继续完成，不一定需要新增一条实时日志和状态窗口；
4. 若继续实现 re-reference / ReLOC 触发，还会引入新的时序风险，需要更多实验才能证明收益。

因此当前决定：

```text
先回退 REFER_QUALITY_METRIC C++ 实现，
保留文档中的实验和论证，
不进入第二阶段触发逻辑。
```

已回退内容：

- `record_refer_quality_metric()`
- `ReferQualityStats` 滚动窗口
- `average_values()` / `push_recent_value()` 辅助函数
- `REFER_QUALITY_METRIC` 日志输出

保留内容：

- `PARTICLE_TRACK_METRIC`
- `ICP_METRIC`
- 粒子参数 JSON 配置化
- A/B 实验脚本与已有实验结论

后续如果还要处理 04 类失败，优先方向应回到更直接的策略：基于现有 `ICP_METRIC` 的 ret7/no correspondence 失败后补救，或分析 ReLOC 触发阈值，而不是继续扩大 refer quality 诊断体系。

## 2026-05-11 第三项验证：particle-dense 是否提升最终 mesh 精度

### 目的

前面的实验已经证明 `particle-dense` 能明显提升 tracking 阶段 ICP successRate，但这还不能直接等同于最终重建质量提升。本轮补充第三项测试：

```text
检查 particle-dense 的 ICP 成功率提升，是否也能反映到最终 AftOptFront.ply 的几何精度 / 完整度指标上。
```

按用户要求，本轮继续不考虑 `02` 数据集；由于当前电脑较忙，也暂不做每帧耗时测试，避免环境负载干扰 timing 结论。

### 旧精度对比工具链搜索结果

已确认仓库内已有此前搭建的 mesh 精度对比工具链：

| 工具 | 用途 | 当前判断 |
|---|---|---|
| `tools/compare_ply_to_reference.py` | 点到点最近邻 + PCA/ICP 对齐 | 可用，但此前已证明会高估 teeth-only reference 的误差，不作为本轮主口径 |
| `tools/compare_mesh_to_reference_open3d.py` | Open3D 三角面片距离 + fine ICP + signed/unsigned 指标 | 本轮主口径，更接近第三方软件 RMS 结果 |
| `tools/run_slam_experiments.ps1` | 可在提供 `-ReferencePly` 时导出 `AftOptFront.ply` 并调用旧点到点脚本 | 可用于导出 mesh，但本轮 Open3D 对比单独执行 |
| `tools/generate_experiment_report.ps1` | 汇总旧 `ply_compare.csv` 报告 | 不直接用于 Open3D 本轮结果 |

参考模型目录仍存在：

```text
D:\Data\台扫模型260121_同一石膏模型旋转4次\ref-y-flip
```

目录内有 `ref-1.ply` 到 `ref-4.ply`，同时保留 `ref-*-all.ply`。Open3D 脚本默认会排除 `-all`，使用 teeth-only reference。

### 本轮评价指标

由于 reference 是 teeth-only，而 `AftOptFront.ply` 仍包含口扫输出中的非牙齿区域，因此主指标仍采用：

```text
reference -> source (R2S)
```

含义：高精度牙齿 reference 表面到 SLAM 重建 mesh 的面片距离。

主指标：

- `ref_to_source_signed_rms`
- `ref_to_source_signed_abs_avg`
- `ref_to_source_signed_p90_p10_half`
- `ref_to_source_central_interval_p90_p10_half`

辅助指标：

- `source_to_ref_signed_rms`：会受非牙齿区域影响，只作为完整性/额外区域参考，不作为主精度结论。
- `fine_icp_rmse`：用于确认对齐过程是否异常。

### 实验设置

实验目录：

```text
D:\code\slam\dist\experiments-particle-mesh-quality-open3d\20260511_184017
```

数据集：

- `D:\Data\output260128_CastModel_bareEquip_01\Upper\`
- `D:\Data\output260128_CastModel_bareEquip_03\Upper\`
- `D:\Data\output260128_CastModel_bareEquip_04\Upper\`

对照组：

| case | cube | dis | samplePoints |
|---|---|---|---:|
| `particle-baseline` | `[7,7,3]` | `[2.0,2.0,0.1]` | 1500 |
| `particle-dense` | `[9,9,3]` | `[1.0,1.0,0.05]` | 2000 |

每个数据集 × 每个 case 运行 500 帧，导出 `AftOptFront.ply`，再与 4 个 teeth-only reference PLY 做 Open3D 面片距离对比。

生成的汇总文件：

```text
mesh_compare_open3d_all.csv
mesh_compare_open3d_summary.csv
mesh_compare_open3d_deltas.csv
mesh_compare_open3d_overall.csv
```

### Open3D 面片距离结果

每行是 4 个 reference 的平均值。

| dataset | case | comparisons | R2S RMS | R2S AbsAvg | R2S `(90-10)/2` | R2S Central80 `(90-10)/2` | S2R RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `01` | `particle-baseline` | 4 | 0.188866 | 0.158777 | 0.261350 | 0.200906 | 2.955312 |
| `01` | `particle-dense` | 4 | 0.185467 | 0.155384 | 0.256732 | 0.193644 | 2.972386 |
| `03` | `particle-baseline` | 4 | 0.812162 | 0.385708 | 0.420166 | 0.167089 | 2.536520 |
| `03` | `particle-dense` | 4 | 0.712497 | 0.345287 | 0.338788 | 0.154330 | 2.387819 |
| `04` | `particle-baseline` | 4 | 0.083463 | 0.058654 | 0.090320 | 0.055501 | 2.263068 |
| `04` | `particle-dense` | 4 | 0.085728 | 0.061948 | 0.084792 | 0.056571 | 2.272943 |

`particle-dense - particle-baseline` 差值：

| dataset | R2S RMS delta | R2S RMS delta% | AbsAvg delta | `(90-10)/2` delta | Central80 delta | S2R RMS delta |
|---|---:|---:|---:|---:|---:|---:|
| `01` | -0.003399 | -1.80% | -0.003393 | -0.004618 | -0.007262 | +0.017074 |
| `03` | -0.099665 | -12.27% | -0.040421 | -0.081378 | -0.012759 | -0.148701 |
| `04` | +0.002265 | +2.71% | +0.003294 | -0.005528 | +0.001070 | +0.009875 |

三数据集简单平均：

| case | R2S RMS | R2S AbsAvg | R2S `(90-10)/2` | R2S Central80 `(90-10)/2` | S2R RMS |
|---|---:|---:|---:|---:|---:|
| `particle-baseline` | 0.361497 | 0.201046 | 0.257279 | 0.141165 | 2.584967 |
| `particle-dense` | 0.327897 | 0.187540 | 0.226771 | 0.134848 | 2.544383 |

### 当前结论

1. **mesh 精度结论是正向但不如 ICP successRate 那么强。**
   - `particle-dense` 在三数据集平均 R2S RMS 上从 `0.361497` 降到 `0.327897`，约 `-9.3%`。
   - R2S AbsAvg、`(90-10)/2`、Central80 指标也整体下降。

2. **收益主要来自 dataset 03。**
   - `03` 的 R2S RMS 下降 `0.099665mm`，约 `-12.27%`，同时 AbsAvg 和分位区间也明显改善。
   - `01` 也有小幅改善。
   - `04` 的 R2S RMS / AbsAvg 略差，但 `(90-10)/2` 略好，属于混合结果。

3. **不能仅凭本轮就说 particle-dense 已稳定提升最终精度。**
   - 本轮每个 dataset 只有 1 次 mesh 导出；而此前 stability 实验已经显示 `03/04` 存在轮间波动。
   - `04` 的最终 mesh 指标没有一致支持 dense，说明 successRate 提升不必然等价于所有场景 mesh 精度提升。

4. **但本轮没有发现 dense 会系统性伤害 mesh 质量。**
   - 三数据集平均主指标仍支持 dense。
   - `04` 的劣化幅度很小，且部分分位指标反而略好。

### 对参数定版的影响

当前更稳妥的表述是：

```text
particle-dense 已证明能显著提升 tracking 阶段 ICP successRate；
最终 mesh Open3D 面片距离指标整体也偏正向，尤其 dataset 03 改善明显，
但 mesh 精度收益尚未达到“多轮稳定复现”的定版证据强度。
```

因此，`particle-dense` 仍是当前默认候选，但如果要正式固化为默认参数，建议再补：

1. `01/03/04` 至少各 2~3 轮 mesh 导出 + Open3D 对比，确认 mesh 指标排序能复现；
2. 针对 `04` 单独复核：看 dense 的 successRate 提升是否被后段低 overlap 场景抵消；
3. 在机器空闲时再做耗时回归分析，避免当前系统负载影响结论。


## 初步结论：dense 的 timing 与 successRate 权衡（2026-05-12）

> **说明**：以下结论来自现有历史实验数据（未经精细 idle-machine 计时测试），作为初步参考。正式结论需补充受控计时实验。

### 背景

当前 Get-CaseParticleTrackConfig 仅实现了两类 case：
- particle-baseline：cube=[7,7,3]，dis=[2,2,0.1]，samplePoints=1500
- particle-dense：**cube=[9,9,3]，dis=[1,1,0.05]，samplePoints=2000**

其余 case（particle-dense-1500、particle-dense-7cube、particle-dense-7cube-2000）在 
un_slam_experiments.ps1 的 $supportedCases 列表中声明，但在 Get-CaseParticleTrackConfig 中没有对应分支，实际执行会 fallthrough 到空操作。

### 数据来源

实验 xperiments-particle-mesh-quality-open3d/20260511_184017（01/03/04 三个数据集，各 500 帧）为目前最干净的配对对照数据。

### timing 与 successRate 权衡（配对实验）

| 数据集 | baseline SR | baseline AvgTrack | dense SR | dense AvgTrack | ΔSR | ΔTrack | gain/ms |
|--------|------------|-------------------|----------|----------------|-----|--------|---------|
| 01 | 93.15% | 18.729ms | 96.76% | 19.303ms | **+3.61%** | **+0.574ms** | 6.29%/ms |
| 03 | 92.03% | 14.876ms | 95.62% | 15.718ms | **+3.59%** | **+0.842ms** | 4.26%/ms |
| 04 | 88.00% | 15.933ms | 92.00% | 16.718ms | **+4.00%** | **+0.785ms** | 5.10%/ms |

平均值：**dense 每帧多耗时约 +0.73ms，换取 +3.73% successRate**。

### P95 指标（重要发现）

| 数据集 | baseline P95Track | dense P95Track | ΔP95Track |
|--------|-------------------|----------------|-----------|
| 01 | 25.539ms | 24.889ms | **-0.650ms** |
| 03 | 21.673ms | 22.265ms | +0.592ms |
| 04 | 22.092ms | 21.608ms | **-0.484ms** |

> 注：dense 的 P95Track 在数据集 01 和 04 上实际上**低于** baseline。这说明 dense 虽然 avg略高，但长尾表现更好——因为 dense 减少了 ICP 失败，而失败帧的 track 耗时远超均值。

### Pareto 分析（初步）

在 27 个有效数据点中，**仅 1 例被 baseline 主导**：
- 数据集 03，实验 20260511_135406：dense SR=90.84%，Track=20.492ms；baseline SR=92.03%，Track=14.876ms → **DOMINATED**
- 其余 26 例 dense 均为 **frontier**（非主导），说明 dense 在绝大多数条件下都值得

### 初步建议

> **dense 方案：约 +0.7ms/帧 的平均耗时代价，换取稳定 +3~4% successRate 提升；P95 长尾反而可能更好。**

此结论仅基于现有历史数据。精确耗时对比需在用户空闲机器上补充受控计时实验。

### 现有 case 定义缺失警告

| case | 状态 |
|------|------|
| particle-baseline | 已实现 |
| particle-dense | 已实现 |
| particle-dense-1500 | **未实现**（fallthrough） |
| particle-dense-7cube | **未实现**（fallthrough） |
| particle-dense-7cube-2000 | **未实现**（fallthrough） |
| particle-wide | 已实现（但 successRate 严重退化，不推荐） |

建议：如需中间 case 验证，先补全对应 switch 分支。
## 2026-05-12 受控计时最终结论：particle-dense 值得作为默认候选

本轮最终以 `01 / 03 / 04` 三个数据集为准，继续排除异常的 `02` 数据集。实验采用受控顺序运行方式：`particle-baseline` 与 `particle-dense` 两个已定义 case，各数据集各 14 轮，共 `84` 条原始 timing 数据。最终结论不再使用历史混合数据或 `preliminary_pareto.md`，权威产物为：

- `.sisyphus/evidence/particle-efficiency-tradeoff/t6-controlled-timing-summary.csv`
- `.sisyphus/evidence/particle-efficiency-tradeoff/t6-controlled-analysis.txt`

### 参数对比

| case | particleCubeDistribution | particleDis | particleTrackPtAfterSample | 定位 |
|---|---:|---:|---:|---|
| `particle-baseline` | `[7,7,3]` | `[2.0,2.0,0.1]` | 1500 | 当前基线 |
| `particle-dense` | `[9,9,3]` | `[1.0,1.0,0.05]` | 2000 | 推荐默认候选 |

### 受控 timing 汇总

| 数据集 | baseline successRate | dense successRate | baseline AvgTrackMs | dense AvgTrackMs | 耗时增量 | successRate 提升 | 收益效率 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `01` | 91.844% | 97.021% | 18.483ms | 19.281ms | +0.798ms | +5.178% | 6.488 %/ms |
| `03` | 92.548% | 96.520% | 15.137ms | 16.107ms | +0.970ms | +3.972% | 4.094 %/ms |
| `04` | 88.642% | 93.264% | 15.926ms | 16.854ms | +0.929ms | +4.621% | 4.977 %/ms |
| **总体** | **91.011%** | **95.602%** | **16.515ms** | **17.414ms** | **+0.899ms/帧** | **+4.590%** | **5.106 %/ms** |

### 结论

1. **`particle-dense` 是当前最优默认候选。**
   - 在 `01 / 03 / 04` 三个数据集上，dense 的 successRate 均稳定高于 baseline。
   - 总体 successRate 从 `91.011%` 提升到 `95.602%`，提升 `+4.590%`。

2. **耗时成本可接受。**
   - `AvgTrackMs` 总体从 `16.515ms` 增至 `17.414ms`，平均每帧增加约 `+0.899ms`。
   - 换算收益效率为 `5.106 %/ms`，即每增加 1ms tracking 平均耗时，换来约 5.1 个百分点的 ICP successRate 提升。

3. **p95 长尾没有显著恶化。**
   - 总体 `p95TrackMs` 从 `22.838ms` 到 `22.931ms`，仅增加 `+0.093ms`。
   - 说明 dense 的主要代价体现在平均 tracking 耗时，尾部耗时没有明显被拉长。

4. **最终推荐方案：**
   - 若当前目标是提升 tracking 稳定性和降低 ICP 失败，建议采用：
     - `particleCubeDistribution = [9,9,3]`
     - `particleDis = [1.0,1.0,0.05]`
     - `particleTrackPtAfterSample = 2000`
   - 若后续对实时帧率极端敏感，可再单独设计低成本候选；但本轮受控数据中，baseline 没有在成功率-耗时折衷上优于 dense。

### 注意事项

- 3 个中间候选（`particle-dense-1500`、`particle-dense-7cube`、`particle-dense-7cube-2000`）在当前 runner 的 case 配置中未完整定义，未纳入最终受控矩阵；不以这些 case 推导最终结论。
- `particle-wide` 早期实验表现明显劣化，已排除。
- `preliminary_pareto.md`、`existing_timing_data.csv` 等历史产物仅保留作探索记录，不作为最终推荐依据。

## 2026-05-12 后续测试计划：区分 tracking 收益与 ReLOC 收益

当前已经确认 `particle-dense` 能提升 ICP tracking successRate，但还不能直接证明 ReLOC successRate 也提升。下一轮测试必须把 tracking 与 ReLOC 分开统计。

### 核心对照

| case | 参数 | 用途 |
|---|---|---|
| `particle-baseline` | `[7,7,3] + [2.0,2.0,0.1] + 1500` | 旧默认 / 低耗时基线 |
| `particle-dense` | `[9,9,3] + [1.0,1.0,0.05] + 2000` | 当前默认 / 成功率优先候选 |

### 新参数探索顺序

1. `particle-dense-1500 = [9,9,3] + [1.0,1.0,0.05] + 1500`  
   目的：看是否能保留大部分 dense 成功率，同时降低采样点数带来的耗时。
2. `particle-dense-7cube-2000 = [7,7,3] + [1.0,1.0,0.05] + 2000`  
   目的：看是否可以保留密间距和 2000 点，同时用更小 cube 降低搜索成本。
3. `particle-mid = [9,9,3] + [1.5,1.5,0.075] + 1800`  
   目的：在 baseline 与 dense 之间补一个中间折衷点，只在前两个探索组不够理想时启用。

### ReLOC 必须新增的统计

下一轮不能只看 `RelocFailure`，至少要输出：

```text
ReLOC attempt count
ReLOC success count
ReLOC failure count
ReLOC successRate = success / attempt
ReLOC triggered frame ids
ReLOC 前后连续 ICP failure 是否被打断
```

只有当 `particle-dense` 或新候选在 ReLOC attempt 相近的情况下提高 ReLOC successRate，或显著减少进入 ReLOC 后的连续失败，才可以说它提升了 ReLOC 表现。否则只能说它通过提升 tracking successRate 间接降低了 ReLOC 压力。

### 判定规则

- 默认参数复验：`particle-dense` 仍需在 `01 / 03 / 04` 上稳定优于 baseline。
- 低耗时候选：新候选如果 successRate 距 dense `<= 1%`，且 `AvgTrackMs` 比 dense 降低 `>= 0.3ms/帧`，可作为低耗时折衷方案。
- ReLOC 结论：必须基于 attempt/success/failure 三项，不把 ICP successRate 当作 ReLOC successRate。
- 继续排除异常 `02` 数据集。
