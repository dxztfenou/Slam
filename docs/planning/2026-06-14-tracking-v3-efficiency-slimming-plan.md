# Tracking V3 Efficiency Slimming Plan

日期：2026-06-14

## 目标

把 Tracking V3 从当前典型 `5x..7x` legacy 的运行时间，逐步追到
`<=1.5x legacy`，同时不明显牺牲世界位姿稳定性和有效 pose 覆盖。

当前阶段只跑一个典型组：

```text
bareEquip02_lower 000_300
D:\Data\output260128_CastModel_bareEquip_02\Lower
```

不扩到 4 组，不跑完整 12 组，直到单组证明结构方向有效。

## 当前证据

上一轮完整矩阵记录：

- 严格 adjacent close：`3/12`。
- 宽松 close：`7/12`。
- V3/legacy 平均耗时比约 `6.87x`。

典型组近期结果：

| 实验 | V3 time | legacy time | ratio | V3 valid | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---|
| `s5` native PointImage | `126.125s` | `23.406s` | `5.39x` | `91` | `4.461mm / 0.427deg` | `2.761mm / 1.810deg` | 保留，解决输入点集不等价 |
| `s7` TSDF retry raycast rescue | `144.187s` | `23.297s` | `6.19x` | `91` | `5.426mm / 0.843deg` | `0.776mm / 1.415deg` | 不保留默认行为，太慢且 direct 变差 |

`s5` 运行摘要显示：

- `reference requested=376`
- `pointMapFallback=195`
- `alignFrames=624`
- `nearestQueries=4,824,667`
- `nearestCandidates=345,723,776`
- `mapVertices=7,810,381`

这说明速度瓶颈不是单个 ICP 参数，而是 V3 默认路径还在维护和使用
legacy 正常路径没有的无界 `PointCloudSurfaceMap` 参考。

## 结构原则

legacy 正常 tracking 路径更简单：

```text
raycast referFrame -> particle rough registration -> fine ICP -> fusion
```

V3 当前有效的主线应收敛为：

```text
TSDF/raycast reference -> reference-particle coarse -> one fine ICP -> TSDF fusion
```

`PointCloudSurfaceMap`、map-projective、guide、diagnostic retry 都应是有界
fallback 或诊断路径，不应在成功主路径无界增长。

## Stage 230 第一刀

实现：

1. 保留 native `PointImage` reuse 和 retained-frame 生命周期修复。
2. 撤掉 retry-only 低 overlap TSDF raycast rescue 默认行为。
3. 测试 full point-map reference removal，仅作为实验，不默认保留。

预期：

- `mapVertices` 接近 `0`，或至少不再随 accepted frames 无界 append。
- point-map `nearestQueries / nearestCandidates` 大幅下降。
- 若 TSDF/raycast/coarse 主路径足够健康，V3 time 应明显下降。

失败标准：

- V3 valid 明显低于 `s5` 的 `91`；
- adjacent relative max 明显恶化；
- direct RT 由稳定偏移变成大段 branch split；
- 日志显示 TSDF/raycast 主路径大量缺 reference context，说明 point-map 仍承担必要 continuity，需要改为滑窗/延迟构建，而不是直接关闭。

## Stage 230 结果

full point-map removal 被拒绝：

| 输出 | V3 valid | legacy valid | ratio | adjacent | 结论 |
|---|---:|---:|---:|---|---|
| `dist/tracking-v3-stage230-pointmap-slim-02-000` | `90` | `102` | `4.38x` | 有 early rotation hit | 初看可行，但 reference 请求涨到 `717` |
| `dist/tracking-v3-stage230-pointmap-no-tsdf-retry-02-000` | `97` | `101` | `4.97x` | 无 adjacent hit | 仍依赖 TSDF retry，且结果不稳定 |
| `dist/tracking-v3-stage230-pointmap-off-final-02-000` | `21` | `99` | `4.17x` | common 太少 | coverage 崩溃，必须回退 |

结论：

- 直接关闭 point-map 不是可保留方案。它能砍掉 nearest search，但会让
  TSDF/raycast reference 在后段失去 continuity，触发更多重复 raycast
  和 missing pose。
- 正确的下一步不是继续关开关，而是把 point-map 改成有界/sliding/lazy
  reference：保留 continuity 所需的近邻参考，但不能无界 append 到
  `7M..30M+` 点。
- 当前代码只保留撤掉 retry-raycast-rescue 默认行为、native `PointImage`
  复用、Null ReLOC availability 等已验证修复。

## Stage 231：point-map 退为局部滑窗

用户明确边界：可以借鉴 legacy 的 `raycast referFrame -> 粗配准 -> ICP`
思路，但不要把 `PointImage` 完整复制回 V3 核心。因此本阶段不继续扩大
legacy `PointImage` 依赖，而是沿 V3 自己的数据模型裁剪默认成本。

实现：

1. `TrackingFusionReferenceOptions` 默认把 reference `PointCloudSurfaceMap`
   从无界全局点图改为局部滑窗：
   - `maxPointMapRetainedFrames=8`
   - `maxPointMapRetainedPoints=800000`
   - spatial index 继续限制为 `30000` 点、每 voxel 最多 `8` 点
2. `SlamSample/algPara.json` 显式写出同一组 point-map 结构参数，避免不同
   入口使用隐式默认。
3. 增加合同测试：默认 `TrackingFusionSurfaceMap` 的 reference point-map
   集成 9 个单点帧后只保留最近 8 个点，旧帧不会再参与 projective
   reference。

判断：

- 这不是关闭 point-map，而是把它降级成 bounded local continuity cache。
- 全局参考仍应由 TSDF/raycast 表达；point-map 不再承担“第二张全局地图”的
  职责。
- 这条线不引入 `PointImage` 到 V3 core，只使用 `SurfaceFrame` /
  `PointCloudSurfaceMap` 的既有接口。

待验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage231-pointmap-window-02-000 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 000_300 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | RT 结论 |
|---|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 000_300` | 84 | legacy `0xC0000005` | 155.344 | 7.812 | 不可用 | legacy 自崩，不作为干净对比 |
| `bareEquip02_lower 201_500` | 276 | 276 | 108.016 | 23.453 | 4.61x | strict adjacent close |

`02 201_500` 指标：

- common valid：`269`
- direct mean/p95/max：`0.427/0.710/1.269mm`，
  `0.278/0.457/0.879deg`
- adjacent relative mean/p95/max：`0.139/0.481/1.108mm`，
  `0.113/0.361/0.738deg`
- no direct threshold hit；no adjacent relative threshold hit
- point-map vertices：`728029`
- nearest queries：`221563`
- nearest candidates：`5003385`
- avg candidates/query：`22.582`

判断：

- point-map 滑窗是可保留的结构性瘦身：clean strict-close 组仍保持严格
  adjacent close，耗时比从旧矩阵约 `6.72x` 降到本次 `4.61x`。
- 它没有解决 recovery 覆盖问题。`02 000_300` 的 V3 coverage 仍差，且
  legacy 自崩，不应把该组当作 efficiency 结论。
- 滑窗后 point-map 不再是主要耗时来源。下一层根因是 V3 默认路径仍有大量
  raycast/reference 请求和 legacy ICP adapter 成本；成功组日志为
  `raycastRefRequests=324`、`alignFrames=351`、`alignLegacyIcp=275`。

## Stage 232：native legacy ICP no-copy 负例

尝试：

- 在 `PriorPoseFineAligner` 的 legacy ICP adapter 内，直接引用已有 native
  legacy `PointImage` snapshot，避免 fixed/moving frame 的深拷贝。

结果：

```text
dist/tracking-v3-stage232-native-legacy-icp-nocopy-02-201
```

- `bareEquip02_lower 201_500` V3 valid 从 Stage 231 的 `276/300` 掉到
  `123/300`。
- V3 time 从 `108.016s` 退到 `139.125s`。
- common valid 只有 `118`，虽然 common 区间 RT 很小，但 coverage 已经失败。

结论：

- 该 no-copy 实验已撤回。
- legacy ICP adapter 仍隐含输入快照隔离假设；直接引用 native snapshot 会让
  后续 reference/acceptance 状态退化。
- 这进一步说明不能把 `PointImage` 当成 V3 core 数据模型来共享和传递。短期
  使用 legacy adapter 时，必须让它停留在边界内并保留输入隔离。

## Stage 233：skip projective guide 负例

尝试：

- 在已启用 legacy ICP reference adoption 的情况下，跳过
  `refinePoseWithOrderedProjectiveGuide()`，验证 projective guide 是否只是
  诊断/重复成本。

结果：

```text
dist/tracking-v3-stage233-skip-projective-diagnostic-02-201
```

- V3 time 从 Stage 231 的 `108.016s` 降到 `98.984s`，但轨迹质量崩溃。
- V3 valid 降到 `252`，legacy valid `273`。
- direct mean/p95 退化到 `11.349/15.007mm`、
  `7.291/7.838deg`。
- first adjacent hit：`17->18 @src 218`，
  `13.302mm / 10.108deg`。

结论：

- projective guide 不是可直接删除的诊断路径；它仍影响 candidate/state
  选择。
- 下一步不能继续用关闭/放宽局部路径的方式碰运气，必须先补聚合计时，
  判断 `raycast/reference`、`legacy ICP adapter`、内部 point-to-plane、TSDF
  integration 到底谁占主成本。

## Stage 234：PointImage 边界收紧

用户再次强调：不喜欢 `PointImage` 结构。legacy 思路可以借鉴，但不能把
`PointImage` 完整复制进 V3 core。

本阶段边界：

- `BasicTrackingPipeline` / retained accepted frame 只允许保存
  `SurfaceTensor` 快照和 `SurfaceFrame` 描述，不保存 `PointImage` 副本。
- `request.lastAcceptedFrame` 和 `alignmentRequest.lastAcceptedFrame` 指向的
  retained frame 必须是 V3 的 tensor snapshot；它的
  `legacyPointImageFrame` 明确为空。
- `PointImage` 只能出现在 legacy adapter 边界：
  legacy ICP、legacy particle、legacy octree/raycast backend 在调用 legacy
  函数前临时构造或消费它，不把它变成 V3 pipeline / map / pose provider 的
  持久状态。
- 后续效率追赶优先从 `SurfaceFrame/SurfaceTensor` 层做结构优化：减少重复
  reference/raycast/alignment 请求、缓存 V3 native ordered reference、避免
  无界 point-map，而不是继续扩大 native `PointImage` reuse。

## 验证命令

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage230-pointmap-slim-02-000 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 000_300 --prune-extra-ply
```

验收先看：

- V3/legacy elapsed ratio；
- V3/legacy valid world poses；
- direct RT mean/p95/max；
- adjacent relative RT mean/p95/max；
- `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY` 的 `alignFrames`；
- `TRACKING_V3_REFERENCE_SUMMARY` 的 `requested / pointMapFallback`；
- `TRACKING_V3_SURFACE_MAP_INDEX_SUMMARY` 的 nearest query/candidate；
- `TRACKING_V3_SURFACE_MAP_POINT_CLOUD_SUMMARY` 的 vertices。

## Stage 238：入口 SurfaceTensor 化

用户再次强调：可以借鉴 legacy 的 raycast/reference/particle/ICP 思路，
但不要把 `PointImage` 完整复制成 V3 的核心数据结构。本阶段做边界收缩，
不再让 V3 输入帧生命周期持有 legacy `PointImage` snapshot。

实现：

1. 新增 `SurfaceSourceKind::SurfaceTensor`，用于表示已经进入 V3 的真实
   ordered tensor 输入帧。
2. `SlamSample` 的 `TrackingV3SmokeFrame` 不再保存
   `std::shared_ptr<PointImage>`，也不再在读取数据时构造
   `BuildTrackingV3LegacyPointImageSnapshot()`。
3. `SlamInterface` 的 `TrackingV3OwnedFrame` 同步取消入口层
   `PointImage` snapshot。
4. V3 输入 `SurfaceFrameDescriptor` 保留 positions/normals/colors/validity
   tensors，`legacyPointImageFrame=nullptr`。
5. `PointImage` 仍只允许在 legacy adapter 边界出现：legacy particle、
   legacy ICP、legacy TSDF/raycast backend 调用 legacy 代码前临时构造或
   消费它。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage238-surface-tensor-input-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 268 | 274 | 108.282 | 23.328 | 4.64x | `0.319mm / 0.218deg` | `0.908mm / 1.180deg` | strict adjacent close |

输出目录：

```text
dist\tracking-v3-stage238-surface-tensor-input-02-201
```

RT 细节：

- common valid：`261`
- direct mean/p95/max：
  `0.319/0.565/0.839mm`，`0.218/0.363/0.725deg`
- adjacent relative mean/p95/max：
  `0.130/0.349/0.908mm`，`0.095/0.312/1.180deg`
- no direct threshold hit；no adjacent relative threshold hit
- V3-only missing 仍存在，coverage 没有追平 legacy。

计时结论：

- V3/legacy ratio 仍约 `4.64x`，入口 `PointImage` snapshot 不是主瓶颈。
- `TRACKING_V3_SMOKE_TIMING`：
  `loadFramesSec=9.174`，`runtimeRunSec=98.736`，
  `totalSec=108.024`。
- `TRACKING_V3_REFERENCE_SUMMARY`：
  `refTotalSec=20.400`，其中 `refTsdfRaycastSec=20.191`；
  `integrateTotalSec=17.817`，其中 `integrateFusionMapSec=14.000`。
- `TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY`：
  `alignTotalSec=29.316`，其中 `alignLegacyProjectiveSec=14.482`，
  `alignLegacyIcpSec=7.572`，`alignInitialGeometrySec=5.018`。
- `TRACKING_V3_COARSE_ALIGNER_SUMMARY`：
  `totalSec=10.743`，其中 `buildPointImageSec=2.791`，
  `particleTrackSec=7.051`。

判断：

- 入口层 `SurfaceTensor` 化是正确的架构边界收缩，RT 没有崩，保持
  strict adjacent close。
- 它不是效率主修复。下一步要追 `<=1.5x legacy`，不能靠继续复用或扩散
  `PointImage`，而要做 V3-native ordered reference/coarse path：
  - 同一帧内 raycast/reference/coarse/fine 共享一次 ordered reference 表达；
  - 减少每帧多次 reference/raycast/alignment 请求；
  - 用 `SurfaceTensor` / ordered reference view 表达 particle/coarse 所需的
    ordered 点、法线、validity；
  - `PointImage` 仅作为 legacy adapter 的临时兼容格式，逐步退出成功主路径。

## Stage 239：显式 TSDF retry 去重

Stage 238 之后统计典型段 CSV：

- pose diagnostics rows：`374`
- reference diagnostics rows：`332`
- `frameSummaryTsdfRetryAttempted=31`，accepted `0`
- `frameSummaryParticlePriorRetryAttempted=87`，accepted `3`

其中 TSDF retry 的主要重复模式是：主尝试已经显式请求
`ReferenceSource::TsdfRaycast`，TSDF quality/source gate 失败后 fallback 到
point-map；随后 `maybeRunTsdfReferenceRetry()` 又用同一组 prior 重新请求
TSDF。典型段里这 31 次没有一次被采纳。

实现：

- `BasicTrackingPipeline` 增加 attempt-level 去重：
  如果当前 attempt 的 reference 已经是 TSDF，或 provenance 显示
  `requestedSource=TsdfRaycast`，则不再触发同源 TSDF retry。
- 这不是阈值调整，也不关闭 TSDF 主路径；它只避免同一 frame、同一 prior
  下重复构建同一个 TSDF/raycast reference。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage239-dedup-tsdf-retry-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 271 | 274 | 105.766 | 23.265 | 4.55x | `0.256mm / 0.223deg` | `0.643mm / 0.684deg` | strict adjacent close |

RT 细节：

- common valid：`262`
- direct mean/p95/max：
  `0.256/0.399/0.754mm`，`0.223/0.395/0.583deg`
- adjacent relative mean/p95/max：
  `0.118/0.335/0.643mm`，`0.107/0.314/0.684deg`
- no direct threshold hit；no adjacent relative threshold hit

去重效果：

- reference requested：`332 -> 323`
- pointMapFallback：`24 -> 12`
- pose diagnostics rows / align attempts：`374 -> 353`
- TSDF retry attempted：`31 -> 3`，accepted 仍为 `0`
- V3 runtime：`108.282s -> 105.766s`

判断：

- 该改动可保留：它消除重复工作，RT 没有退化，coverage 还略好。
- 它只是小幅瘦身，不是效率根因修复。当前主要耗时仍是：
  `refTsdfRaycastSec=19.642`、`alignTotalSec=27.681`、
  `integrateTotalSec=18.001`、`coarse totalSec=10.746`。
- particle-prior retry 在该组仍有 `76` 次且 `0` 次采纳，但它可能承担困难段
  的 recovery，不能只凭 clean row 直接删除。下一步应先把它和
  raycast-coarse 的关系结构化：同一帧如果已经使用 raycast coarse particle，
  应复用该 coarse result 或把 particle prior 前置为 reference build 输入，
  而不是再跑一套独立 retry。

## Stage 240 负例：不能整体跳过 direct particle retry

目标不是关闭粒子粗配准，而是避免同一帧里两套粒子路径重复竞争：

```text
当前主路径：TSDF/raycast reference -> reference-particle coarse -> fine align
重复路径：  previous-frame particle prior -> TSDF/raycast reference -> coarse/fine
```

Stage 239 后典型组证据：

- `frameSummaryParticlePriorRetryAttempted=76`
- `frameSummaryParticlePriorRetryAccepted=0`
- 其中 `73` 次发生在 primary attempt 已经使用 coarse alignment、
  `priorSource=ParticleFallback`、reference 为 TSDF/raycast 后，最终因为
  `LegacyFailure` 进入 recoverable 分支。

尝试原则：

- 如果当前 attempt 已经选中了 reference-based coarse alignment，且 selected
  prior source 是 `ParticleFallback`，则跳过 direct particle-prior retry。
- 不改变粒子参数，不调 validator 阈值，不删除 reference-particle coarse。
- 对还没有 reference-particle coarse 的帧，direct particle-prior retry 仍保留。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage240-dedup-particle-retry-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 121 | 270 | 105.031 | 23.516 | 4.47x | `0.199mm / 0.149deg` | `0.764mm / 0.577deg` | 拒绝，coverage 崩溃 |

负例证据：

- common valid 只有 `114`，V3 在 `frameId=138..300` 形成长 missing block。
- RT 只在短 common 区间很好，不能代表 tracking 追平。
- pose diagnostics rows 反而涨到 `499`，accepted 只有 `123`。
- particle retry attempts 仍为 `121`，说明简单跳过一个条件会改变后续 cadence，
  造成更多 recoverable/retry 状态，而不是稳定省掉工作。

结论：

- 该行为改动已回退。
- direct particle-prior retry 虽然在 Stage 239 clean row 中最终 `0` 次成为
  winner，但不能整体删除。它可能承担 motion-prior transient state 维护或
  recovery cadence 作用。
- 下一步不应继续“关掉 retry”，而应拆分：
  1. 保留 particle prior estimate / transient maintenance；
  2. 对已经证明不会成为 winner 的场景，跳过后续昂贵的 reference build、
     coarse align、fine align；
  3. 或把 particle prior estimate 前置为 reference build 的输入，避免一帧内
     两套 reference/alignment attempt。

原保留条件如下，本实验未满足：

- `bareEquip02_lower 201_500` 仍 strict adjacent close；
- V3 valid 不明显低于 Stage 239 的 `271/300`；
- direct mean/p95 不明显恶化；
- particle retry attempts 明显下降；
- V3/legacy ratio 应低于 Stage 239 的 `4.55x`。

## Stage 241 负例：只保留 prior 维护仍不够

Stage 240 说明 direct particle-prior retry 不能整体删除。代码原因在
`SequentialSurfacePoseProvider::recordEstimateResult()`：

```text
advanceTransientStateOnEstimate && result.poseValid
  -> advanceTransientFrame(frame, result.frameToMapPose)
```

也就是说，即使 particle-prior retry 没有成为最终 winner，它仍可能推进
motion-prior 的 transient frame，改变后续 LK/particle/constant-velocity
cadence。

尝试切法：

1. `runParticlePriorAttempt()` 仍调用 `motionPrior_.estimate(forceParticleFallback)`。
2. 如果当前 final attempt 已经选中了
   `CoarseAlignmentSource::ReferenceParticle` 且 prior source 是
   `ParticleFallback`，则在 particle prior estimate 成功后停止，不再构建
   新 reference、不再跑 coarse align / fine align / validator。
3. 如果当前 attempt 没有 reference-particle coarse，则保持原有完整
   particle-prior retry 行为。

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 120 | 271 | 108.266 | 23.547 | 4.60x | `2.030mm / 1.475deg` | `0.926mm / 0.705deg` | 拒绝，coverage/direct 回退 |

负例证据：

- common valid 只有 `115`，V3 同样在后半段形成长 missing block。
- particle-prior estimate 保留后，pose rows 仍涨到 `512`，accepted 只有
  `122`。
- reference requests `337`，pointMapFallback `162`，说明后续 cadence 仍被
  扰乱，并没有得到有效提速。

结论：

- 该行为改动已回退。
- direct particle-prior retry 不能通过跳过下游 reference/align 来省成本；
  它的下游 attempt 也会影响 reference/raycast backend 的状态或后续 cadence。
- 下一阶段不再“跳过路径”，改为保留路径并优化内部复用，例如：
  - fine aligner 内部 projective/legacy ICP 共享同一帧的临时 ordered/legacy
    conversion；
  - 同一 attempt 内复用 fixed/moving ordered point buffers；
  - 保持 `PointImage` 只在 adapter 栈内临时存在，不进入 V3 core 生命周期。

原预期如下，本实验未满足：

- 保留 Stage 239 的 coverage；
- particle-prior estimate 仍能维护 transient state；
- reference rows / align rows 继续下降；
- runtime 低于 Stage 239；
- RT 不显著退化。

## Stage 242：projective ordered view 复用

Stage 233 已证明不能直接跳过 projective guide。Stage 242 的切法不是关掉
路径，也不是调阈值，而是保留 projective 参与 candidate/state 的方式，同时
减少它内部的重复 `SurfaceTensor` 访问。

实现：

1. 在 `refinePoseWithOrderedProjectiveGuide()` 内一次性构建
   `OrderedProjectiveSample`，保存当前帧按 stride 采样后的点和法向。
2. 一次性构建 `OrderedReferencePixel`，保存 reference ordered frame 的点、
   已归一化法向和 validity。
3. 每次 ICP iteration 只做当前 pose 下的投影和邻域搜索，不再反复读取当前
   tensor 采样、不再反复读取和归一化同一 reference pixel。
4. 不新增 `PointImage` 缓存，不把 `PointImage` 放进 V3 pipeline /
   aligner request / retained frame。`PointImage` 仍只在 legacy ICP / particle
   adapter 调用前临时生成或消费。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage242-projective-cache-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 271 | 270 | 102.391 | 23.515 | 4.35x | `0.254mm / 0.171deg` | `0.763mm / 1.020deg` | strict adjacent close |

RT 细节：

- common valid：`258`
- direct mean/p95/max：
  `0.254/0.506/0.772mm`，`0.171/0.355/1.007deg`
- adjacent relative mean/p95/max：
  `0.131/0.369/0.763mm`，`0.079/0.280/1.020deg`
- no direct threshold hit；no adjacent relative threshold hit

耗时变化：

- Stage 239 V3/legacy：`105.766s / 23.265s = 4.55x`
- Stage 242 V3/legacy：`102.391s / 23.515s = 4.35x`
- fine align total：`27.681s -> 23.612s`
- projective guide：`14.268s -> 10.296s`

结论：

- 该改动可保留：它没有改变阈值、没有删除路径、没有把 `PointImage` 引入
  V3 core，且在典型组上保持 strict adjacent close。
- 它仍不是最终效率根因修复。Stage 242 后主要成本仍是
  `refTsdfRaycastSec=20.030`、`integrateTotalSec=17.948`、
  coarse particle `totalSec=10.409`、legacy ICP `7.746`。
- 下一步应继续沿同一原则做结构性复用：优先看 TSDF raycast reference 和
  fusion integration 的重复计算/同步成本，其次看 legacy coarse particle
  是否能以 V3-native ordered reference/coarse path 替换，而不是缓存或传播
  `PointImage`。

## Stage 244 负例：不能把 TSDF raycast reference 当纯函数缓存

尝试：

- 在 `BasicTrackingPipeline::process()` 内增加一个仅限单帧生命周期的显式
  TSDF raycast `ReferenceResult` cache。
- 只复用满足以下条件的成功 reference：当前 frame 相同、`lastAcceptedFrame`
  指针和 ID 相同、`allowReferenceRescue` 相同、显式请求
  `ReferenceSource::TsdfRaycast`，且 result 也确实采用 TSDF raycast。
- 不缓存 point-map fallback、不缓存 map-projective 选择结果、不新增任何
  `PointImage` 持久状态。

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 264 | 274 | 101.885 | 约 23.5 | 约 4.34x | `0.726mm / 0.433deg` | `0.988mm / 0.871deg` | 拒绝，coverage/direct 回退 |

细节：

- common valid：`257`。
- direct mean/p95/max：
  `0.726/0.909/1.967mm`，`0.433/0.557/2.112deg`。
- adjacent relative mean/p95/max：
  `0.152/0.441/0.988mm`，`0.127/0.362/0.871deg`。
- no adjacent threshold hit，但 V3 valid 从 Stage 242 的 `271` 掉到 `264`，
  direct RT 明显变差。
- reference requested：`324 -> 302`，`refTsdfRaycastSec`：
  `20.030s -> 18.761s`，但 V3 total 只从约 `102.391s` 到 `101.885s`。

结论：

- 该行为改动已回退。
- `LegacyOctreeTsdfBackend::buildReference()` 不是纯查询函数。它会更新
  `pendingRaycastReferenceGuideFrame` / `lastRaycastReferenceGuideFrame`，
  后续 `integrate()` 又会根据 accepted reference 更新 raycast guide
  history。跳过一次 build 虽然减少了 reference request，但也改变了 guide
  cadence，导致 coverage/direct 回退。
- 下一步不能继续“缓存返回值”。正确方向是把 TSDF/raycast reference 拆成
  两层：
  1. 纯几何结果：raycast ordered reference、native adapter view、quality；
  2. 状态推进：pending/last guide history 的显式提交点。
- 只有当 guide-history 更新从 `buildReference()` 内部副作用移到明确的
  `commitReferenceUsage()` / `integrate()` 阶段后，才可以安全做同帧复用。
  这仍然不需要把 `PointImage` 复制进 V3 core；legacy `PointImage` 继续只在
  TSDF/raycast adapter 边界临时存在。

## Stage 245：legacy ICP 成功时延迟 projective guide

Stage 233 曾经证明不能直接关闭 projective guide。重新读
`PriorPoseFineAligner::align()` 后发现一个更窄的结构问题：

```text
enableLegacyIcpReferenceAlignment=true
adoptLegacyIcpReferenceAlignment=true
-> 最终无条件采用 legacy ICP reference alignment
-> 但代码仍先运行 projective guide candidate
```

因此 Stage 245 不是删除 projective，而是让它 lazy：

1. 如果 `adoptLegacyIcpReferenceAlignment=true` 且 legacy ICP reference
   alignment 成功，直接采用 legacy ICP，不再提前运行 projective guide。
2. 如果 legacy ICP 失败，仍运行 projective guide，保留失败诊断和后续定位
   信息。
3. 如果没有采用 legacy ICP reference alignment，保持原来的
   projective-vs-competing arbitration。
4. 不改变阈值，不改变 validator，不扩大 `PointImage` 生命周期。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage245-lazy-projective-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 274 | 269 | 92.578 | 23.515 | 3.94x | `0.361mm / 0.245deg` | `1.066mm / 0.998deg` | 可保留，strict adjacent close |

RT 细节：

- common valid：`259`。
- direct mean/p95/max：
  `0.361/0.577/1.217mm`，`0.245/0.366/1.222deg`。
- adjacent relative mean/p95/max：
  `0.153/0.430/1.066mm`，`0.091/0.312/0.998deg`。
- no direct threshold hit；no relative threshold hit；no adjacent threshold hit。

耗时变化：

- Stage 242：`102.391s / 23.515s = 4.35x`。
- Stage 245：`92.578s / 23.515s = 3.94x`。
- align total：`23.612s -> 14.061s`。
- projective guide：`10.296s -> 0.900s`。
- legacy projective candidate：`341 -> 58`。
- legacy ICP：`270 -> 270`，说明成功主路径仍是 legacy-style
  raycast reference + particle rough + ICP。

结论：

- 该改动可保留。它是结构性剪枝：legacy ICP 已经成功且被配置为最终采用时，
  不再跑不会参与最终 pose 的 projective guide。
- 它没有复现 Stage 233 的 full-disable 轨迹崩溃，因为 legacy ICP 失败时
  projective 仍会运行；非 legacy-ICP-adoption 路径也保持原 arbitration。
- 下一步继续追效率时，优先看剩余固定大项：
  `refTsdfRaycastSec≈19.9s`、`integrateTotalSec≈18.3s`、
  coarse particle `≈10.1s`、legacy ICP `≈7.5s`。其中 TSDF/raycast 的
  正确切法不是缓存整个 `ReferenceResult`，而是拆出 reference geometry 与
  guide-history commit；coarse/ICP 的方向是逐步把成功主路径改成
  V3-native ordered reference，而不是把 `PointImage` 扩散进 V3 core。

## Stage 246 计划：延迟 initial geometry

Stage 245 后 `bareEquip02_lower 201_500` 的 fine-align 汇总仍显示：

```text
alignTotalSec=14.061
alignInitialGeometrySec=4.808
alignLegacyIcpSec=7.513
alignLegacyProjectiveSec=0.900
```

`initialGeometry` 是对当前帧采样点和 selected surface map 做一次几何评估。
在 legacy ICP adoption 成功的主路径上，它不参与最终 pose；它主要用于
large-update fallback/rejection 时给 initial pose 补 residual/overlap/corr
指标。默认配置 `fallbackToInitialPoseOnLargeUpdate=false`，但 large-update
拒绝分支仍需要这些指标。

实现计划：

1. 保留 `sourcePoints` 收集和 internal competing path 的输入。
2. 把 `evaluatePoseGeometry(...)` 从 align 开头改为 lazy lambda。
3. 只有在 large-update fallback/rejection 分支、或未来明确需要 initial
   geometry 的分支中调用该 lambda。
4. 不改 validator 阈值，不改 legacy ICP / particle / raycast 行为，不扩大
   `PointImage` 生命周期。

验收：

- `TrackingV3ContractTest` 通过。
- `bareEquip02_lower 201_500` 仍 strict adjacent close。
- `alignInitialGeometrySec` 明显下降。
- V3/legacy ratio 应低于 Stage 245 的 `3.94x`。

## Stage 246 结果：可保留的小型结构剪枝

实现：

1. `PriorPoseFineAligner::align()` 保留当前帧 `sourcePoints` 收集。
2. `evaluatePoseGeometry(...)` 改为 lazy lambda，只在 large-update
   fallback/rejection 分支真正需要 initial-pose residual / overlap /
   correspondence 指标时执行。
3. 不改变 validator 阈值，不改变 legacy ICP / particle / raycast 行为，
   不扩大 `PointImage` 生命周期。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage246-lazy-initial-geometry-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage246-lazy-initial-geometry-rerun-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

第一次运行：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 263 | 274 | 89.641 | 23.328 | 3.84x | `0.569mm / 0.325deg` | `1.089mm / 1.108deg` | strict adjacent close，但 coverage 低于 Stage 245 |

复跑：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max | 判断 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 266 | 268 | 88.547 | 23.422 | 3.78x | `0.196mm / 0.239deg` | `0.470mm / 0.572deg` | strict adjacent close |

复跑 RT 细节：

- common valid：`258`
- direct mean/p95/max：
  `0.196/0.605/0.971mm`，`0.239/0.439/0.733deg`
- adjacent relative mean/p95/max：
  `0.122/0.332/0.470mm`，`0.097/0.301/0.572deg`
- no direct threshold hit；no relative threshold hit；no adjacent threshold hit

耗时变化：

- Stage 245：`92.578s / 23.515s = 3.94x`
- Stage 246 rerun：`88.547s / 23.422s = 3.78x`
- `alignInitialGeometrySec`：约 `4.808s -> 0.030s`
- `alignTotalSec`：约 `14.061s -> 9.712s`

结论：

- Stage 246 可保留。它是明确的数据流剪枝：successful legacy ICP main path
  不再预跑不会参与最终 pose 的 initial-geometry map query。
- 该改动没有把 `PointImage` 推进 V3 core；`PointImage` 仍只允许在 legacy
  adapter / backend 内临时构造或消费。
- 该改动不是效率根因修复。复跑后主要耗时仍是
  `refTsdfRaycastSec=20.026s`、`integrateTotalSec=17.785s`、
  coarse particle `10.458s`、legacy ICP `7.829s`。
- 下一步应转向更大的结构切分：把 raycast reference 的纯几何构建与
  guide-history commit 语义分开，并把 coarse/fine 的成功主路径逐步改成
  V3-native ordered reference view。不要继续扩大 `PointImage` 的持有范围。

## Stage 247 负例：不能直接关闭 legacy ICP adoption

目的：

- 分离“粗配准是否够用”和“精配准是否仍依赖 legacy ICP”。
- 临时配置只关闭 legacy ICP reference evaluation/adoption 和相关 ReLOC
  诊断，不改 particle coarse、reference、validator 阈值。
- 这不是调参候选，而是确认成功主路径责任边界。

临时配置：

```text
dist\tracking-v3-stage247-fine-ownership-ablation\algPara_no_legacy_icp_adoption.json
```

验证命令：

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config dist\tracking-v3-stage247-fine-ownership-ablation\algPara_no_legacy_icp_adoption.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage247-no-legacy-icp-adoption-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | common | 判断 |
|---|---:|---:|---:|---:|---:|---:|---|
| `bareEquip02_lower 201_500` | 119 | 276 | 147.359 | 23.390 | 6.30x | 115 | 拒绝，coverage 崩溃且更慢 |

细节：

- V3 missing：`134..300` 形成长 missing block。
- common RT 虽然没有 threshold hit，但 common 只剩 `115`，不能代表成功。
- `alignLegacyIcp=0` 后，`alignCompetingSec=64.626s`，
  `alignPclGicpFallback=141`，`alignLargeUpdateReject=135`。
- reference requests 从 Stage 246 的 `329` 涨到 `375`，
  point-map fallback 从 `11` 涨到 `156`。
- V3 total 从 Stage 246 rerun 的 `88.547s` 退到 `147.359s`。

结论：

- 当前典型组不是“raycast/reference-particle coarse 已经够好，只需要省掉
  fine ICP”。legacy ICP reference alignment 目前是必要的成功主路径。
- 关闭 legacy ICP 后 V3 不仅 coverage 崩，反而更慢，因为它掉入内部
  competing/PCL fallback 和 point-map fallback。
- 因此下一步不能直接删除 legacy ICP，也不能通过再加阈值避免失败路径。
  正确方向是实现同等语义的 V3-native ordered fine ICP：输入应是
  raycast ordered reference view + current ordered `SurfaceTensor` +
  coarse pose，输出 residual / corrCount / stable / pose update，并逐步替换
  `IcpBaseOnCam`。
- `PointImage` 仍只允许作为 legacy adapter 临时格式；不要把它作为 V3
  coarse/fine 的共享缓存或持久状态。

## Stage 248 计划：V3-native ordered fine ICP

目标：

- 追赶 `legacy <= 1.5x` 的下一刀不再来自 retry/阈值开关，而是替换当前
  `legacyIcpSec≈7.5..7.8s` 以及避免失败时掉入
  `alignCompetingSec/PCL/point-map` 慢路径。
- 借鉴 legacy `IcpBaseOnCam` 的算法原则，但不复制 `PointImage` 结构：
  使用 V3 `SurfaceTensor` ordered current frame 和 raycast ordered reference
  frame。

legacy ICP 真正提供的语义：

1. 将 moving/current 点按 coarse pose 投影到 fixed/raycast reference 的相机
   平面。
2. 在 ordered reference 像素上找对应，优先用命中像素；四邻域有效时可做
   有序插值。
3. 使用 point-to-plane residual，并按 residual percentile 裁剪外点。
4. 用小量 SE(3) 法方程迭代求解。
5. 输出 residual、corrCount、overlap/stable、pose update，供 validator /
   ReLOC gate 使用。

Stage 248 第一版实现切片：

1. 在 `PriorPoseFineAligner` 内新增 native ordered ICP candidate，输入：
   - `AlignmentRequest::frame`
   - `request.reference.orderedReferenceFrame`
   - `request.reference.orderedReferencePose`
   - `request.initialPose`，通常来自 reference-particle coarse。
2. 不新增 `PointImage` 缓存，不把 `PointImage` 放入 request、retained frame
   或 map state。
3. 复用现有 `IcpCorrespondence`、`trimCorrespondences()`、
   `estimatePointToPlaneDelta()`、`rmsPlaneResidual()`，避免复制 legacy
   solver。
4. 新增配置：
   - `fineAligner.enableOrderedReferenceIcp`
   - `fineAligner.adoptOrderedReferenceIcp`
5. 第一阶段默认可诊断；只有当典型组证明 coverage/RT 不退化时，才允许用它
   替代 legacy ICP adoption。

验收顺序：

1. Build + contract：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
```

2. 典型组：

```powershell
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage248-ordered-reference-icp-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

3. 保留条件：

- 不低于 Stage 246 rerun 的稳定度门槛：无 adjacent threshold hit。
- V3 valid 不出现 Stage 247 这类长 missing block。
- 如果仅诊断不 adoption，则至少证明 native ordered ICP 的 residual/corr 与
  legacy ICP 同阶，作为替换基础。
- 如果 adoption 开启，则 V3/legacy ratio 应低于 Stage 246 的 `3.78x`，且
  direct/adjacent RT 不显著退化。

失败处理：

- 若 native ordered ICP corr/residual 明显弱于 legacy ICP，先定位差距：
  projection pixel convention、四邻域插值、depth discontinuity gate、normal
  direction gate、residual trimming、stable/corr gate。
- 不用阈值补洞；只有当算法语义对齐后再考虑 adoption。

## Stage 248 结果：native ordered ICP 可保留，但不是终点

实现：

1. `PriorPoseFineAligner` 新增 `enableOrderedReferenceIcp` /
   `adoptOrderedReferenceIcp`。
2. native ordered ICP 使用：
   - current ordered `SurfaceTensor`；
   - selected raycast ordered reference `SurfaceFrame`；
   - `orderedReferencePose.inverse() * initialPose` 作为
     current-to-reference 初值。
3. 对应关系为 ordered camera projection：优先直接像素，四邻域有效时可双线性
   插值，否则按小半径邻域找最小 residual 对应。
4. 不缓存、不传递、不持久化 `PointImage`。legacy `PointImage` 仍只存在于
   legacy ICP / particle / raycast adapter 边界。
5. native candidate 记录独立诊断列：residual、overlap、corr、
   fixed/moving valid、initial step、pose update、failure code。

关键负例：

| 实验 | V3 valid | legacy valid | ratio | 结论 |
|---|---:|---:|---:|---|
| diagnostic-only | 262 | 274 | `100.000s / 23.625s = 4.23x` | 可诊断但额外耗时 |
| naive adoption | 124 | 277 | `108.046s / 23.391s = 4.62x` | 拒绝，`142..300` missing block |
| adoption + forced legacy rescue | 273 | 274 | `88.657s / 23.375s = 3.79x` | coverage 恢复，但 native full-image 扫描不够快 |

naive adoption 的根因：

- pipeline 和 validator 仍把 `legacyIcpUsed` 当作“raycast reference +
  particle coarse + fine ICP 主路径”的身份信号。
- native ordered ICP 在 primary path 成功后，legacy ICP rescue 被短路；
  低 overlap native candidate 失败时不能真正回到 legacy adapter。
- 修复方式不是让 native 冒充 `PointImage`，而是把 ordered-reference fine
  ICP 的身份显式接入 pipeline：`legacyIcpUsed || orderedReferenceIcpUsed`。
- 当 `allowLegacyIcpReferenceRescue=true` 时，aligner 强制走 legacy ICP，
  不允许 native adoption 再次短路 rescue。

最终保留实验：

```text
dist\tracking-v3-stage248-ordered-reference-icp-adopt-budget-02-201
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max |
|---|---:|---:|---:|---:|---:|---:|---:|
| `bareEquip02_lower 201_500` | 268 | 274 | 83.593 | 23.454 | 3.56x | `0.307mm / 0.213deg` | `0.762mm / 0.882deg` |

细节：

- common valid：`258`
- direct mean/p95/max：
  `0.307/0.684/1.200mm`，`0.213/0.455/0.748deg`
- adjacent relative mean/p95/max：
  `0.172/0.464/0.762mm`，`0.064/0.310/0.882deg`
- no direct threshold hit；no relative threshold hit；no adjacent threshold hit
- `alignTotalSec=5.535`
- `alignOrderedReferenceIcpSec=1.123`
- `alignLegacyIcpSec=3.507`
- `alignCompetingSec=0.649`
- native ordered ICP accepted `156` frames；legacy ICP accepted `113` frames

结论：

- Stage 248 是正确方向：替换 legacy ICP 的算法语义，而不是复制
  `PointImage` 数据结构。
- 采样预算是必要的结构剪枝：ordered current samples 现在遵守既有
  `maxSourcePoints`，不再每次全图扫描。
- 它还没有解决总耗时根因。相对 Stage 246 rerun，ratio 从约 `3.78x`
  到 `3.56x`，只是一小步。
- 下一步不要再围绕 ICP 阈值试错。剩余大头应转向：
  TSDF raycast reference construction、TSDF integration、legacy
  reference-particle coarse registration。

## Stage 249 计划：提速根因拆账，而不是继续调阈值

Stage 248 后典型行已经说明 fine ICP 不是主瓶颈：

```text
bareEquip02_lower 201_500
V3 elapsed=83.593s, legacy elapsed=23.454s, ratio=3.56x
runtimeRunSec=74.197s
alignTotalSec=5.535
refTsdfRaycastSec=19.931
integrateTotalSec=17.782
coarseParticleTotalSec=10.500
```

可见大项加起来仍解释不了全部 runtime，说明还存在未拆账成本，最可能是：

- `MotionPriorEstimator` 中 LK / previous-frame particle fallback；
- accepted 后 retained `SurfaceFrame` 的 tensor snapshot 拷贝；
- state commit / map update / result publish 的 per-frame 固定成本；
- `LegacyOctreeTsdfBackend` 内部 `buildPointImage` / raycast / guide-history
  更新 / fusion 分项混在一个计时桶里。

本阶段行动顺序：

1. 先补齐计时：pipeline stage、motion prior、retained snapshot、map update，
   以及 legacy TSDF backend 内的 point-image build / raycast / guide /
   integration 细分。
2. 单变量试验，不做阈值调参：
   - `lazy coarse`：有 ordered raycast reference 且 best prior 可用时，先用
     best prior + native ordered ICP 走一遍 validator；只有失败才运行
     reference-particle coarse。
   - `particle de-dup`：如果发现 previous-frame particle fallback 是未计时
     大项，拆出 state maintenance 语义，避免和 reference-particle coarse
     做两套完整粒子搜索。
   - `retained snapshot slimming`：保留 lifetime 修复，但只复制后续
     reference/raycast/coarse/fine 必需的 ordered tensors。
3. 只保留通过典型行验证的改动。验收标准：
   - `bareEquip02_lower 201_500` 无 adjacent threshold hit；
   - V3 valid 不出现长 missing block；
   - ratio 朝 `<=1.5x legacy` 明确下降；
   - `PointImage` 仍只在 legacy adapter/backend 边界临时出现，不进入 V3
     retained frame、map state 或 request 缓存。

## Stage 249 更新：coarse 已从主瓶颈降级

本轮补齐了 pipeline/TSDF timing，并确认 fallback policy 与显式 JSON 的优先级：
fallback policy 只提供默认值，`trackingV3.motionPrior.*` 显式字段可以覆盖它。

典型行 `bareEquip02_lower 201_500`：

| 实验 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | adjacent hit | 结论 |
|---|---:|---:|---:|---:|---:|---|---|
| timing baseline | 269 | 276 | 89.922 | 24.000 | 3.75x | no | 发现 `motionPriorSec=21.219` |
| no motion-prior particle | 268 | 272 | 69.859 | 23.828 | 2.93x | no | motion prior particle 可按默认关闭继续观察 |
| naive primary coarse defer | 291 | 274 | 62.609 | 23.562 | 2.66x | yes, `43->44` | 拒绝；miss 后重入不能跳 coarse |
| contiguous-only primary coarse defer | 291 | 274 | 61.672 | 23.500 | 2.62x | no | 可保留为实验，但暂不升默认 |

关键结论：

- `PointImage::ini()` 不清零，adapter build 后未写入像素会被
  `count_vaildNum()` 当成有效点。已在
  `LegacyPointImageTensorBuilder` 和 `LegacyOctreeTsdfBackend` 内部
  `setZero()`，没有把 `PointImage` 推进 V3 core。
- primary coarse 可以从 routine 连续帧中移除，但不能从 re-entry 中移除。
  规则应是状态机语义：只有上一帧连续 accepted 时才允许 defer coarse；
  missing/recoverable 后的下一帧必须 coarse。
- 经过这一步，coarse 不再是主瓶颈。新大头是：
  `referenceSec ~= 19.5s`、`mapUpdateSec ~= 20.8s`。

下一步：

1. 不再继续调 particle/coarse 阈值。
2. 研究 `LegacyOctreeTsdfBackend` 中 raycast/reference-map 构建与 integrate
   的重复工作，优先避免每帧重建只供 reference 查询使用的 point-map/index。
3. 仍然保持 `SurfaceFrame` / `SurfaceTensor` 为 V3 core 表达；
   legacy `PointImage` 只能作为 backend/adapter 内的临时输入输出。

## Stage 249 更新：PointImage 只留在 legacy adapter

用户再次强调：不喜欢 `PointImage` 结构。当前执行边界已经收紧为：

- `PriorPoseFineAligner` 不再直接 include / 构造 `PointImage`，也不直接持有
  `IcpBaseOnCam`。
- 新增 `LegacyIcpReferenceAligner`，把 legacy ICP reference path 里的
  `PointImage` 构造、native legacy reference view 消费、`IcpBaseOnCam`
  调用全部包在 adapter 内。
- V3 core 继续使用 `SurfaceFrame` / `SurfaceTensor` / ordered reference
  context；adapter 只返回 pose、residual、overlap、corrCount、stable、
  pose update 等指标。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage249-legacy-icp-adapter-boundary-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

| 组 | V3 valid | legacy valid | V3 sec | legacy sec | ratio | direct mean | adjacent max |
|---|---:|---:|---:|---:|---:|---:|---:|
| `bareEquip02_lower 201_500` | 272 | 273 | 88.704 | 23.421 | 3.79x | `0.266mm / 0.183deg` | `0.858mm / 0.899deg` |

细节：

- common valid：`261`
- direct mean/p95/max：
  `0.266/0.568/1.037mm`，`0.183/0.394/0.815deg`
- adjacent relative mean/p95/max：
  `0.175/0.406/0.858mm`，`0.112/0.417/0.899deg`
- no direct threshold hit；no relative threshold hit；no adjacent threshold hit
- `motionPriorSec=21.318`
- `referenceSec=20.583`
- `mapUpdateSec=19.054`
- `coarseSec=11.441`
- `fineSec=5.818`

结论：

- adapter 隔离没有带来 RT 回退，但也没有解决效率根因。
- fine align 已经不是主耗时；继续在 ICP 层添加保护/调阈值不会追上
  legacy。
- 下一步应集中在 reference/map-update 结构：让 TSDF raycast ordered
  reference 成为可共享的一等 V3 表达，避免每帧重建 reference point-map /
  spatial index；同时审计 motion prior 的 particle fallback 是否还在重复
  legacy reference-particle coarse 的工作。

补充负例：

- 将默认 `trackingV3.motionPrior.enableLegacyParticleFallback` 改成 `false`
  后同组 coverage 崩溃：V3/legacy valid `24/268`，common `18`，V3 missing
  从 frame `40..300` 形成长块。
- 该负例运行 V3 total 只有 `43.936s`，但这是因为后段几乎不再成功跟踪：
  `poseParticle=0`，`poseFailed=276`，`pointMapFallback=253`，
  `tsdfRaycastRejectQuality=250`。
- 结论：previous-frame particle fallback 当前仍承担 recovery cadence /
  transient state 维护，不能作为默认直接关闭。正确方向是拆分职责：
  保留轻量状态推进和必要 re-entry，消除与 reference-particle coarse
  重复的昂贵粒子搜索、reference build 和 fine align。
