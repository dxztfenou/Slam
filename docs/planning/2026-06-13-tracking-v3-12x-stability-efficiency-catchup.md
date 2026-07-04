# Tracking V3 12 组稳定性与效率追赶复盘

日期：2026-06-13

## 基线

本轮基于主 worktree 当前提交后的 12 组 V3-vs-legacy 矩阵产物复盘：

```text
dist/tracking-v3-current-12x-stability-efficiency/
```

运行命令来源：

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-current-12x-stability-efficiency --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip01_upper bareEquip02_lower bareEquip03_upper bareEquip04_upper --ranges 000_300 201_500 301_600 --prune-extra-ply
```

当前结论：

- 严格 adjacent close：3/12。
- 宽松 close：7/12。
- V3/legacy 平均耗时比约 6.87x，单组范围约 5.87x..7.81x。
- 旧结论中的 16x 已不是当前矩阵状态，但 V3 仍明显慢，且失败段会放大重复尝试成本。

## 12 组状态

| 优先级 | 数据组 | strict | wide | V3/legacy valid | V3-only missing | direct mean mm/deg | adjacent p95 mm/deg | adjacent max mm/deg | ratio | 主要判断 |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | bareEquip02_lower 000_300 | N | N | 92/191 | 106 | 5.225/0.574 | 1.638/1.332 | 3.179/7.783 | 7.12 | 覆盖崩溃，V3 后段 recovery 断链 |
| 2 | bareEquip04_upper 301_600 | N | Y | 180/242 | 78 | 0.418/0.720 | 0.457/0.465 | 2.890/1.640 | 7.36 | 尾段 coverage 失败，legacy 仍可 particle+ICP 接住 |
| 3 | bareEquip01_upper 201_500 | N | N | 277/289 | 17 | 5.138/3.887 | 0.608/0.560 | 2.002/2.374 | 7.81 | direct 持续偏移，adjacent 大体稳定，疑似早期 branch/anchor 差异 |
| 4 | bareEquip01_upper 301_600 | N | N | 275/284 | 20 | 4.811/4.809 | 0.713/0.601 | 3.004/2.864 | 7.63 | 同 bareEquip01 系列，先查系统性参考/起始锚 |
| 5 | bareEquip01_upper 000_300 | N | N | 269/274 | 22 | 5.277/1.912 | 0.427/0.348 | 1.150/2.318 | 7.43 | 同 bareEquip01 系列，direct 偏移比 missing 更突出 |
| 6 | bareEquip04_upper 000_300 | N | N | 286/276 | 2 | 1.170/0.542 | 0.456/0.341 | 5.890/3.427 | 6.60 | 覆盖好但有 isolated adjacent outlier |
| 7 | bareEquip03_upper 000_300 | N | Y | 275/287 | 21 | 0.833/0.469 | 0.789/0.551 | 3.271/1.825 | 5.87 | 局部 outlier，整体可作为弱通过对照 |
| 8 | bareEquip04_upper 201_500 | N | Y | 263/262 | 13 | 0.348/0.417 | 0.396/0.275 | 2.059/1.266 | 6.32 | near pass，单个 adjacent translation hit |
| 9 | bareEquip02_lower 301_600 | N | Y | 276/275 | 11 | 0.177/0.145 | 0.382/0.274 | 2.070/2.451 | 6.87 | near pass，单个 adjacent hit |
| 10 | bareEquip03_upper 201_500 | Y | Y | 282/278 | 7 | 0.284/0.213 | 0.669/0.492 | 1.416/1.061 | 6.07 | 严格通过，对照组 |
| 11 | bareEquip03_upper 301_600 | Y | Y | 271/268 | 5 | 0.281/0.188 | 0.295/0.355 | 1.230/1.159 | 6.59 | 严格通过，对照组 |
| 12 | bareEquip02_lower 201_500 | Y | Y | 276/269 | 3 | 0.138/0.110 | 0.334/0.273 | 1.238/0.841 | 6.72 | 严格通过，对照组 |

排序原则：先看 V3-only missing 和 adjacent relative，再看 direct 累计偏移，最后看耗时比。`bareEquip01` 虽然耗时最高，但它的 adjacent p95 并不坏，优先级应排在大段 coverage 失败之后。

## 稳定性根因分类

### A. Recovery 覆盖断链

影响：

- `bareEquip02_lower 000_300`
- `bareEquip04_upper 301_600`

证据：

- `02 000_300`：V3 valid 92，legacy valid 191，legacy-only valid 106；V3 rejected reason 主要是 `9` (`RelocFailed`)，reloc attempted 798 次，accepted 0 次。
- `04 301_600`：V3 valid 180，legacy valid 242，legacy-only valid 78；V3 rejected reason 主要是 `9`，reloc attempted 497 次，accepted 0 次。
- V3 当前有 `ReLOCAdapter` 边界，但默认 `NullReLOCAdapter` 返回 `NotImplemented`。pipeline 在 sustained legacy ICP failure 或 recoverable decision 后会调用它，失败后可能把状态推成 `RelocFailed`。
- legacy 不是单纯靠 ReLOC 成功活下来：
  - `02 000_300` legacy 有大量普通 `initSource=particle success=true`，也有少量 `reloc_particle success=true`。
  - `04 301_600` legacy tail 主要是普通 `particle+ICP` success，`RELOC_METRIC success=true` 为 0。

判断：

V3 的问题不是缺少一个更宽阈值，而是 recovery 状态机没有等价表达 legacy 的两种恢复方式：

```text
1. 多次普通 particle 粗配准 + ICP 失败后，下一帧仍允许重新用 map/raycast reference 接住；
2. 必要时才进入 feature-align/ReLOC，再 raycast，再 reloc_particle ICP。
```

### B. bareEquip01 系列 direct 持续偏移

影响：

- `bareEquip01_upper 000_300`
- `bareEquip01_upper 201_500`
- `bareEquip01_upper 301_600`

证据：

- 三组 direct mean 都在 4.8..5.3mm，rotation mean 1.9..4.8deg。
- adjacent p95 只有 0.43..0.71mm / 0.35..0.60deg，说明多数相邻增量并没有持续崩。
- first adjacent hit 存在，但不足以解释全段 direct 偏移。

判断：

这更像 early anchor / branch split / 初始参考选择差异，而不是每帧 ICP 精度崩溃。处理顺序应在 coverage recovery 之后，重点查：

- V3 与 legacy 的 first valid sourceIndex 是否一致；
- 第一段 accepted pose 的 reference source、orderedReferencePose、coarse pose 和 refined pose；
- TSDF raycast reference 的 native/ordered pose 组合是否与 legacy `raycast + particle + ICP` 的世界坐标约定完全一致。

### C. near-pass isolated adjacent outlier

影响：

- `bareEquip02_lower 301_600`
- `bareEquip03_upper 000_300`
- `bareEquip04_upper 000_300`
- `bareEquip04_upper 201_500`

判断：

这些不应优先通过调阈值追赶。应等 A/B 两类结构问题修完后，看 outlier 是否自然消失；否则再用 top adjacent pair 做局部原因分析。

## 效率根因分类

### 1. 失败段重复尝试放大

最明显：

| 数据组 | ratio | align/processed | pose/processed | raycast req | legacy ICP used/failed | valid |
|---|---:|---:|---:|---:|---:|---:|
| bareEquip02_lower 000_300 | 7.12 | 900/301 | 513/301 | 568 | 93/197 | 92 |
| bareEquip04_upper 301_600 | 7.36 | 686/300 | 423/300 | 460 | 188/151 | 180 |

这类慢是稳定性失败的副作用：同一帧经历 primary、TSDF retry、particle retry、legacy ICP reference rescue、reloc trigger，最后仍然没有 world pose。先修 recovery/restart，可以同时降低这部分耗时。

### 2. 基础成功路径仍有 6x 级固定成本

严格通过组也慢：

- `02 201_500` ratio 6.72。
- `03 201_500` ratio 6.07。
- `03 301_600` ratio 6.59。

说明即使稳定性接近 legacy，V3 基础路径仍过重。

主要结构嫌疑：

- V3 同时维护 `PointCloudSurfaceMap` 和 TSDF map；成功路径已经以 TSDF raycast + legacy coarse/fine align 为主，但 point-map 仍无界增长。
- `PointCloudSurfaceMap::integrate()` 每帧把有效点 append 到 `vertices_ / colors_ / normals_`，12 组中常见 20M..33M map vertices。
- `TrackingFusionSurfaceMap::buildReference()` 在 TSDF、mesh、map-projective、point-map 之间做多候选比较，当前策略在很多 near-pass 组也仍有 319..382 次 raycast/reference 请求。

效率追赶不能先做微优化，应先做结构裁剪：

```text
成功主路径：TSDF raycast reference -> coarse reference-particle -> one fine ICP -> fusion
诊断/兜底路径：point-map/projective reference 只在明确需要时启用，且必须有界
```

## 追赶计划

## 2026-06-13 典型组实验更新

典型组只跑 `bareEquip02_lower 000_300`，没有扩到 4 组。

### Native PointImage 输入对齐

输出：

```text
dist/tracking-v3-s5-native-pointimage-02-000/
```

结果：

- V3/legacy valid：91/106，common valid：82。
- V3 time：126.125s，legacy time：23.406s，ratio：5.39x。
- direct mean/p95/max：4.461/4.699/5.332mm，0.427/0.707/1.641deg。
- adjacent relative mean/p95/max：0.271/1.551/2.761mm，0.233/1.317/1.810deg。

判断：

- 这是有效结构修复。V3 legacy particle/ICP adapter 不再从 tensor 反建不同点集，而是优先复用原生 legacy `PointImage`。
- frame 64/65 一类点数差异基本消失，moving valid 已和 legacy 接近。
- 剩余差距不再是 moving frame 输入点集不等价，转向 reference/raycast lifecycle、recovery 和 direct branch 偏置。

### TSDF retry 才允许 raycast rescue

失败实验：

```text
dist/tracking-v3-s6-explicit-raycast-rescue-02-000/
```

把低 overlap raycast 直接替代 primary reference 后，V3 valid 掉到 17，common valid 只有 14；该方向已回退，不应保留为默认参考选择。

受控实验：

```text
dist/tracking-v3-s7-tsdf-retry-raycast-rescue-02-000/
```

结果：

- V3/legacy valid：91/188，common valid：82。
- V3 time：144.187s，legacy time：23.297s，ratio：6.19x。
- direct mean/p95/max：5.426/5.916/6.159mm，0.843/1.000/1.495deg。
- adjacent relative mean/p95/max：0.135/0.446/0.776mm，0.159/0.363/1.415deg。
- first adjacent hit：无。
- TSDF retry accepted 主要救回 frame 107；这和 legacy 在 107/108 附近重新接上的行为方向一致。

判断：

- raycast rescue 只能作为 retry hypothesis，不能替代 primary reference。
- `s7` 改善 adjacent 稳定性，消除了该典型组的 adjacent threshold hit，但 direct 偏置变大，耗时也上升。
- 效率根因更明确：`s7` 相比 `s5` reference requests 从 376 增到 504，alignment attempts 从 624 增到 733，而真正救回的 retry 很少。后续不应继续加重试，应裁剪 pointMap/internal ICP 失败分支和重复 raycast/reference 构建。

### Stage S1：修 recovery/restart 状态机

目标：

- `bareEquip02_lower 000_300` valid 从 92 向 legacy 191 靠近；
- `bareEquip04_upper 301_600` valid 从 180 向 legacy 242 靠近；
- 不牺牲已严格通过的 `02 201_500`、`03 201_500`、`03 301_600`。

实现方向：

1. 把 `NullReLOCAdapter` 的 `NotImplemented` 从“改变轨迹结果的失败”降级为“没有真实 ReLOC 能力”。如果当前帧已经有 accepted candidate，不能因为空 adapter 失败而丢掉 accepted pose。
2. 增加 V3-owned `LegacyReLOCAdapter`，只借用 legacy ReLOC 算法原则：
   - current SurfaceFrame -> legacy PointImage；
   - TSDF/raycast map reference -> legacy PointImage；
   - feature_align 产生候选；
   - 在候选 pose 上重新 raycast；
   - 用 legacy ICP 以 `reloc_particle` 方式 refine；
   - 通过 adapter 返回 `ReLOCResult`，不把 `TeethSLAM` worker/manager 状态搬进 V3 core。
3. 在进入真实 ReLOC 之前，加入“legacy-style restart candidate”：
   - 用最新 TSDF raycast reference 重新跑 reference-particle coarse；
   - 只接纳通过同一套 fine ICP/validator 的结果；
   - 不放宽正常 tracking 阈值，不把它写成 dataset-specific gate。

验证集合：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-s1-recovery --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower bareEquip04_upper --ranges 000_300 301_600 --prune-extra-ply
```

### Stage S2：查 bareEquip01 early anchor / branch split

目标：

- direct mean 从 5mm 级降到 1mm 级以内；
- adjacent relative 不退化；
- valid pose 不下降。

方法：

1. 对 `bareEquip01_upper 000_300 / 201_500 / 301_600` 导出首段 accepted 帧的逐帧诊断表。
2. 对比 legacy 首个 accepted world pose、V3 首个 accepted world pose、第一帧 TSDF reference pose、coarse pose、refined pose。
3. 若是起始 frame/sourceIndex 不一致导致的直接比较偏移，修对齐/报告逻辑；若是 reference pose 组合错误，修 pose composition；若是早期 coarse 走到另一分支，修 coarse/reference 选择而不是补 validator。

验证集合：

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-s2-bare01-anchor --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip01_upper --ranges 000_300 201_500 301_600 --prune-extra-ply
```

### Stage S3：削基础路径固定成本

前置条件：

- S1/S2 后至少严格 close 达到 6/12 以上；
- 不能以减少尝试次数为代价重新制造 missing pose。

结构改动方向：

1. 让 `PointCloudSurfaceMap` 从默认主 reference map 退为 bounded diagnostic/fallback map：
   - hard cap 或滑窗；
   - 只有 projective fallback 被请求时才构建/索引；
   - 默认 successful TSDF path 不必持续 append 30M 点。
2. 合并重复 reference/fine-align attempt：
   - 若 TSDF raycast + coarse + fine 已 accepted，不再做 legacy ICP reference rescue 诊断；
   - `diagnoseLegacyIcpReferenceForRelocTrigger` 只在 failure/recovery window 打开。
3. 给每帧输出 stage timing 汇总，但不加 per-point spam。

验证集合：

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-s3-efficiency --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower bareEquip03_upper --ranges 201_500 301_600 --prune-extra-ply
```

验收目标：

- strict close 组不减少；
- 平均 ratio 先从 6.87x 降到 4x 以内；
- 成功组 align/processed 接近 1.1x，不再长期 1.2x..1.7x；
- map vertices 不再达到 20M..33M 的默认规模。

## 下一步最小集合

不要马上重跑 12 组。下一步只跑：

```text
bareEquip02_lower 000_300
bareEquip04_upper 301_600
bareEquip02_lower 201_500
bareEquip03_upper 201_500
```

前两组验证 recovery 覆盖，后两组作为严格通过回归保护。只有这 4 组达标后，再回到完整 12 组矩阵。
