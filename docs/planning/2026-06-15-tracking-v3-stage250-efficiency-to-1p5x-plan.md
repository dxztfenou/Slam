# Tracking V3 Stage 250 Efficiency Plan

日期：2026-06-15

## 目标

把典型行 `bareEquip02_lower 201_500` 的 Tracking V3 端到端耗时逐步压到
legacy 的 `1.5x` 以内，同时不显著降低稳定性：

- legacy 当前参考耗时约 `23.4s`；
- `1.5x` 端到端预算约 `35s`；
- 当前 V3 端到端约 `88.7s`，需要减少约 `53s`；
- V3 `loadFramesSec` 约 `9.3s`，因此 runtime 部分最终需要接近
  `25..26s`。

稳定性验收先用单典型行：

- V3 valid 不出现长 missing block；
- common valid 不明显低于当前 `261`；
- adjacent relative 无 `2mm / 2deg` threshold hit；
- direct RT 不出现持续 branch split；
- `PointImage` 仍只在 legacy adapter/backend 边界出现。

## 当前证据

当前安全基线：

```text
dist\tracking-v3-stage249-legacy-icp-adapter-boundary-02-201
```

`bareEquip02_lower 201_500`：

- V3/legacy valid：`272/273`
- V3/legacy elapsed：`88.704s / 23.421s = 3.79x`
- direct mean/p95/max：
  `0.266/0.568/1.037mm`，`0.183/0.394/0.815deg`
- adjacent relative mean/p95/max：
  `0.175/0.406/0.858mm`，`0.112/0.417/0.899deg`

V3 runtime split：

```text
motionPriorSec=21.318
referenceSec=20.583
mapUpdateSec=19.054
coarseSec=11.441
fineSec=5.818
loadFramesSec=9.346
```

结论：

- fine align 已经不是主瓶颈。
- 不能直接关闭 `motionPrior.enableLegacyParticleFallback`，它会导致 V3
  `24/300` valid 和 `40..300` 长 missing block。
- 可以优先吃掉已验证的连续帧 coarse 重复成本；后续必须攻
  `referenceSec + mapUpdateSec`。

## Stage 250 执行顺序

### 250A：推广连续帧 coarse defer 为当前典型配置候选

代码里已有保护：只有上一帧连续 accepted
(`lastAcceptedFrameId + 1 == currentFrameId`)、有 usable prior、且 reference 是
TSDF raycast ordered reference 时，才跳过 primary coarse。miss/re-entry 后仍强制
coarse。

这不是阈值调参，而是状态机语义：routine tracking 不重复跑
reference-particle coarse；re-entry 仍保留 coarse。

预期：

- coarse calls 从 `~350` 降到几十次；
- coarseSec 从 `~11s` 降到 `~1s`；
- 端到端 ratio 接近 Stage 249 实验里的 `~2.6x`；
- 不出现 adjacent threshold hit。

### 250B：reference/map-update 结构拆分

若 250A 通过，下一刀不再碰 ICP 阈值，而是拆
`LegacyOctreeTsdfBackend::buildReference()` 与 `integrate()` 的重复工作：

- `raycastReferenceMapSec` 当前约 `9.8s`，主要用于把 raycast frame 转成
  temporary point-map + spatial index 评估 quality；
- 直接跳过该 point-map quality 曾导致后段 missing block，因此不能简单关闭；
- 正确方向是保留 ordered raycast reference 作为 V3-native 一等表达，同时把
  point-map quality 降成 lazy/fallback：只有 ordered/native fine path 不足以判定
  或需要 point-map fallback 时才构建 spatial index。

### 250C：motion-prior particle 职责拆分

previous-frame particle fallback 不能直接删除，但当前 `motionPriorSec` 仍约
`21s`。后续应拆成：

- 轻量 transient/state maintenance；
- 只有 re-entry 或 LK/constant-velocity 明确失效时才进入昂贵 particle search；
- 避免与 reference-particle coarse 在同一帧重复搜索。

## 本轮验证命令

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage250-contiguous-coarse-defer-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
git diff --check
```

## 保留/回退标准

保留 250A：

- no adjacent threshold hit；
- V3 valid 不出现长 missing block；
- direct mean/p95 不明显劣于 Stage 249 adapter-boundary baseline；
- V3/legacy ratio 明确下降。

回退 250A：

- 出现 adjacent threshold hit；
- coverage 类似 no-motion-particle 负例那样塌缩；
- direct RT 变成明显持续 branch split；
- 运行日志显示 re-entry 后仍错误跳过 coarse。

## 250A 结果

已将 `SlamSample/algPara.json` 的
`trackingV3.pipeline.deferPrimaryCoarseAlignment` 设为 `true`，使用已有的
连续 accepted 帧保护规则。

验证：

```text
dist\tracking-v3-stage250-contiguous-coarse-defer-02-201
```

`bareEquip02_lower 201_500`：

| 指标 | 数值 |
|---|---:|
| V3/legacy valid | `289 / 268` |
| common valid | `266` |
| V3/legacy elapsed | `75.750s / 23.563s = 3.22x` |
| direct mean/p95/max | `0.421/0.982/1.553mm`, `0.437/1.043/1.397deg` |
| adjacent relative mean/p95/max | `0.208/0.544/1.118mm`, `0.130/0.480/1.266deg` |
| threshold hit | none |

耗时拆分：

```text
coarseCalls=32
coarseSec=0.860
motionPriorSec=20.077
referenceSec=19.231
mapUpdateSec=19.705
fineSec=5.399
loadFramesSec=9.322
```

判断：

- 250A 可保留为当前典型配置候选：coarse 从主瓶颈降为小项，coverage 提升，
  adjacent relative 仍安全。
- direct mean/p95 高于 Stage 249 adapter-boundary baseline，但绝对值仍低，
  没有持续 branch split；后续扩到更多组前不能称为全局默认完成。
- 距离 `1.5x` 仍很远。下一刀必须处理
  `referenceSec + mapUpdateSec ~= 39s`，尤其是
  `raycastReferenceMapSec ~= 9.4s` 和 TSDF integration / guide update。

## 250B 负例：不能直接关闭 raycast reference-map quality

在 250A 基础上临时设置：

```json
"legacyOctreeTsdf": {
  "enableRaycastReferenceMapQuality": false
}
```

验证输出：

```text
dist\tracking-v3-stage250-rqskip-with-coarse-defer-02-201
```

`bareEquip02_lower 201_500`：

| 指标 | 数值 |
|---|---:|
| V3/legacy valid | `283 / 273` |
| common valid | `264` |
| V3/legacy elapsed | `66.843s / 23.532s = 2.84x` |
| direct mean/p95/max | `0.345/0.691/2.881mm`, `0.296/0.497/2.340deg` |
| adjacent first hit | `164->165`, sourceIndex `365`, `2.733mm / 2.317deg` |
| raycastReferenceMapSkipped | `305` |
| raycastReferenceMapSec | `0` |

判断：

- 这证明 reference-map quality 约有 `9s` 可省，但全关会把弱 reference
  放进主链路，出现 adjacent threshold hit。
- 正确方向不是删掉质量判断，而是让 ordered raycast reference 成为
  V3-native 一等表达，并把 point-map/spatial-index quality 降成
  lazy/fallback：只有 native ordered 证据不足、需要 point-map fallback 或
  re-entry 风险判断时才构建。

## 250C：routine motion-prior particle gate

本轮把 legacy particle fallback 的请求语义拆开：

- 连续 accepted 的 routine frame，在 `deferPrimaryCoarseAlignment=true` 时，
  初始 motion prior 不再跑 previous-frame particle fallback；
- miss/re-entry 和显式 forced particle retry 仍允许 particle fallback；
- 同时把 motion-prior 内部的 legacy particle 实现抽到
  `LegacyParticlePoseAdapter`，`SequentialSurfacePoseProvider` 不再直接包含
  `PointImage` / `ParticleTrack` / `LegacyPointImageTensorBuilder`。

验证：

```text
dist\tracking-v3-stage250-routine-motion-particle-gate-02-201
```

`bareEquip02_lower 201_500`：

| 指标 | 数值 |
|---|---:|
| V3/legacy valid | `291 / 273` |
| common valid | `270` |
| V3/legacy elapsed | `63.078s / 23.813s = 2.65x` |
| direct mean/p95/max | `0.782/1.420/1.623mm`, `0.901/1.168/1.647deg` |
| adjacent relative mean/p95/max | `0.242/0.679/1.711mm`, `0.126/0.453/1.508deg` |
| threshold hit | none |

耗时拆分：

```text
motionPriorSec=5.009
referenceSec=20.154
coarseSec=0.910
fineSec=6.223
mapUpdateSec=20.206
refTsdfRaycastSec=20.025
integrateTotalSec=20.205
integrateReferenceMapSec=2.204
integrateFusionMapSec=16.044
```

判断：

- 这次 full routine particle gate 初看是正向，但后续复跑
  `dist\tracking-v3-stage250-current-candidate-02-201` 暴露出 adjacent hit：
  `10->11` / sourceIndex `211`，`1.845mm / 2.035deg`。
- 对比 frame `9..12` 诊断后，结论是不能把 routine particle fallback
  全禁掉。large-LK-step particle arbitration 仍是稳定性保护；可以省的是
  LK 低置信/失败后的 routine particle search。
- 因此 full gate 不作为最终候选，保留为中间证据。

## 250D 负例：source-support-only raycast quality

在 250C 基础上再次尝试关闭 raycast reference-map quality，但修正上一个
负例里错误的“同像素 ordered overlap”代理：不再用当前帧同像素距离估算
overlap，而只用 raycast source valid count，并给 TSDF reference `overlap=1.0`。

验证输出：

```text
dist\tracking-v3-stage250-raycast-source-quality-02-201
```

`bareEquip02_lower 201_500`：

| 指标 | 数值 |
|---|---:|
| V3/legacy valid | `291 / 275` |
| common valid | `274` |
| V3/legacy elapsed | `52.188s / 24.015s = 2.17x` |
| direct mean/p95/max | `0.552/0.882/2.933mm`, `0.464/0.745/3.083deg` |
| adjacent first hit | `202->203`, sourceIndex `403`, `2.883mm / 3.471deg` |
| referenceSec | `9.100s` |
| raycastReferenceMapSec | `0.000s` |
| raycastReferenceMapSkipped | `307` |

判断：

- source-support-only quality 能继续省掉约 `11s`，但 adjacent relative
  破阈值，不能保留。
- 这说明 raycast reference-map quality 不只是慢的诊断项，它在部分帧仍承担
  风险过滤/比较职责。
- 下一步不能再做“全关 quality”的大开关。正确方向应更窄：
  - 缓存/复用 raycast reference-map 或 spatial index；
  - 或只在高风险帧构建完整 quality，低风险帧使用已验证的轻量证据；
  - 或把 ordered ICP 的稳定性信号前移为 reference adoption gate。

## 250E：particle fallback 职责拆分候选

最终保留的 motion-prior 结构切分如下：

- `allowLargeStepParticleFallback=true`：LK 给出可用但 step 超过
  `largeLkStepParticleFallbackThresholdMm` 时，仍允许 legacy particle
  arbitration。这对应 legacy 的粗配准稳定性作用。
- `allowLowConfidenceParticleFallback=false` 仅用于连续 accepted 的 routine
  frame：LK 低置信/失败后不再立即跑昂贵 particle search，而是走
  constant velocity / 后续显式 retry。
- miss/re-entry、forced particle retry 仍允许完整 particle fallback。

验证输出：

```text
dist\tracking-v3-stage250-particle-split-02-201
```

`bareEquip02_lower 201_500`：

| 指标 | 数值 |
|---|---:|
| V3/legacy valid | `289 / 276` |
| common valid | `273` |
| V3/legacy elapsed | `69.343s / 23.719s = 2.92x` |
| direct mean/p95/max | `0.488/0.887/1.165mm`, `0.368/0.566/0.823deg` |
| adjacent relative mean/p95/max | `0.229/0.631/1.170mm`, `0.092/0.375/0.868deg` |
| threshold hit | none |

耗时拆分：

```text
motionPriorSec=12.563
referenceSec=19.900
coarseSec=1.076
fineSec=5.352
mapUpdateSec=18.489
poseParticle=115
```

判断：

- 250E 比 250A 仍省约 `7.5s` motion-prior 成本，同时恢复 adjacent
  稳定性；它比 full gate 慢，但更符合“精度/稳定性优先”。
- 当前主要瓶颈仍是 TSDF reference/update：`referenceSec + mapUpdateSec`
  约 `38.4s`，其中 `raycastReferenceMapSec=10.701s`、
  `integrateFusionMapSec=14.777s`。
- 下一阶段应围绕完整 quality 的复用/缓存和 TSDF integration 复用设计，不再
  继续削 particle 稳定性保护。

## 250F：reference-map quality 查询瘦身

用户边界再次确认：可以借鉴 legacy 的 raycast-reference 思路，但不要把
`PointImage` 复制成 V3 core 结构。`PointImage` 继续只允许存在于
`Legacy*Adapter` / `LegacyOctreeTsdfBackend` 这类 legacy 互操作边界；V3
pipeline、pose provider、reference provider 仍以 `SurfaceFrame` /
`SurfaceTensor` / ordered reference snapshot 为核心。

本轮不再全关 `enableRaycastReferenceMapQuality`。前两个负例已经说明，完整
reference-map quality 在部分帧仍承担风险过滤职责：

- 全关 quality 的负例会在 `164->165` 附近触发 adjacent hit；
- source-support-only quality 会在 `202->203` 附近触发 adjacent hit；
- 因此不能用“连续帧”或“source valid 很多”替代完整质量判断。

结构性切口改为优化同一质量问题的查询实现：

- `PointCloudSurfaceMap::buildReference()` 做 reference quality 时，只需要知道
  每个采样点在 `3mm` 内是否存在参考点；
- 旧实现复用了 `findNearest()`，每个采样点都会构造并排序局部体素搜索列表，
  这对 quality 判定来说过重；
- 新实现增加 `hasNeighborWithin()`，仍复用同一空间索引和同一距离条件，但
  只做存在性查询，找到任一邻点即返回；
- 这不改变阈值、不改变 reference adoption 语义，也不扩大 `PointImage`
  使用范围。

验证命令沿用单典型行：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage250-quality-neighbor-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
git diff --check
```

验证结果：

```text
dist\tracking-v3-stage250-quality-neighbor-02-201
```

`bareEquip02_lower 201_500`：

| 指标 | 数值 |
|---|---:|
| V3/legacy valid | `289 / 270` |
| common valid | `267` |
| V3/legacy elapsed | `61.219s / 23.469s = 2.61x` |
| direct mean/p95/max | `0.611/1.115/1.529mm`, `0.598/0.819/1.420deg` |
| adjacent relative mean/p95/max | `0.220/0.652/0.993mm`, `0.133/0.469/0.984deg` |
| threshold hit | none |

耗时拆分：

```text
pipelineTotalSec=51.516
motionPriorSec=12.550
referenceSec=11.495
coarseSec=1.013
fineSec=5.911
mapUpdateSec=19.773
refTsdfRaycastSec=11.480
raycastReferenceMapSec=1.228
integrateFusionMapSec=15.677
```

判断：

- `raycastReferenceMapSec` 从 250E 的约 `10.701s` 降到 `1.228s`，说明
  “quality 只做存在性查询”是有效结构切口。
- adjacent relative 仍低于 `2mm / 2deg`，没有出现 250B/250D 那类
  quality 全关后的分歧。
- direct mean/p95 高于 250E，暂时只能作为典型行候选，不应直接宣称全局默认。
- 距离 `<=1.5x` 仍有差距，剩余首要瓶颈转移到 `mapUpdateSec≈19.8s`，
  尤其是 TSDF integration / guide update。下一步应继续处理 map update
  结构复用，而不是再削 reference quality。

## 250G：backend 内部复用 raycast native guide

250F 后继续看 map update。`LegacyOctreeTsdfBackend::integrate()` 在 accepted
frame 后会用 `orderedReferenceFrame` 更新下一帧 raycast guide。旧路径即使
`orderedReferenceFrame` 正是 backend 刚生成的 raycast reference，也会从
`SurfaceTensor` 再构建一次 legacy frame，再做 guide projection。

改动：

- 只在 `LegacyOctreeTsdfBackend` 内部判断
  `request.orderedReferenceFrame == &impl_->raycastReferenceFrame.frame`；
- 命中时直接复制 backend 已持有的 `raycastReferenceNativeFrame` 作为 guide
  projection 的 source frame；
- 未命中时保持原来的 `buildPointImage()` 路径；
- 不把 `PointImage` 指针挂到 V3 pipeline 或 reference provider 外层状态。

验证：

```text
dist\tracking-v3-stage250-guide-native-reuse-02-201
```

`bareEquip02_lower 201_500`：

| 指标 | 数值 |
|---|---:|
| V3/legacy valid | `291 / 275` |
| common valid | `272` |
| V3/legacy elapsed | `60.016s / 23.469s = 2.56x` |
| direct mean/p95/max | `0.533/0.823/1.323mm`, `0.489/0.770/1.940deg` |
| adjacent relative mean/p95/max | `0.237/0.750/1.217mm`, `0.127/0.528/1.502deg` |
| threshold hit | none |

耗时拆分：

```text
pipelineTotalSec=50.299
motionPriorSec=12.253
referenceSec=11.227
coarseSec=0.818
fineSec=5.553
mapUpdateSec=19.650
refTsdfRaycastSec=11.220
raycastReferenceMapSec=1.227
integrateGuideUpdateSec=3.301
integrateFusionMapSec=15.560
```

判断：

- 这是小幅正向优化，可保留；它主要消除 backend 内部一次重复 legacy-frame
  rebuild，收益约 `1.2s` 端到端。
- 但 `mapUpdateSec` 仍约 `19.65s`，说明根瓶颈已经不是 guide-frame rebuild，
  而是 legacy TSDF integration 的整体结构：point-image build、consistency
  filter、space contribution、fusion、guide update 组合。
- 下一步若继续追 `<=1.5x`，需要从 TSDF 后端结构入手：V3-native TSDF /
  incremental reference surface / GPU-friendly residency，而不是再在 legacy
  TSDF wrapper 里叠小判断。
