# Tracking V3 Stage 255 Map-Reference Coarse Proposal Plan

日期：2026-06-15

## 结论先行

不要把 `PointImage` 变成 Tracking V3 的结构方向。legacy 的有效思想是：

- 先用 map-to-frame 的 raycast/reference 形成全局约束；
- 在普通 ICP 进入局部极小或连续失败时，让 particle/reloc 级粗配准接管；
- 再用 ICP 做精配准和稳定提交。

V3 需要借鉴的是这个粗配准状态机，而不是复制 legacy `PointImage` /
`RangeImage` 数据结构。`PointImage` 只能留在 legacy adapter/backend 的私有实现里。

## Stage 254 回退原因

Stage 254A 的 backend-local `PointImage` template cache 已撤回。它在
`bareEquip02_lower 201_500` 上只把 `raycastTemplateBuildSec` 从约
`2.894s` 降到约 `2.046s`，但端到端仍约 `2.18x` legacy。收益太小，
且会把后续优化注意力拉回 `PointImage` 复用。

后续不再沿 `PointImage` cache 做局部优化。

## Stage 255A 观察：关闭 primary coarse defer

为了验证 legacy-like map-reference coarse 是否是正确结构，做了一次配置级
实验：

```text
dist\tracking-v3-stage255-primary-coarse-config.json
trackingV3.pipeline.deferPrimaryCoarseAlignment=false
```

输出：

```text
dist\tracking-v3-stage255-primary-coarse-02-201
bareEquip02_lower 201_500
```

结果：

- V3/legacy elapsed：`69.890s / 23.844s = 2.93x`
- V3/legacy valid：`269 / 273`
- common valid：`262`
- direct mean/p95/max：`0.404 / 0.770 / 1.140mm`，
  `0.273 / 0.487 / 0.840deg`
- adjacent relative mean/p95/max：`0.217 / 0.586 / 1.010mm`，
  `0.132 / 0.404 / 0.743deg`
- 无 adjacent `2mm / 2deg` threshold hit

runtime split：

```text
runtimeRunSec=60.099
motionPriorSec=13.568
referenceSec=12.096
coarseSec=12.539
fineSec=6.338
mapUpdateSec=14.777
coarseCalls=360
coarseSuccess=351
coarseBuildPointImageSec=3.445
coarseParticleTrackSec=8.037
```

判断：

- 精度方向成立：primary map-reference coarse 消除了 Stage 254 回退后的
  `109->110 @ sourceIndex 310` adjacent outlier。
- 直接启用每帧 coarse 不可接受：运行时间从 `2.25x` 变成 `2.93x`，valid
  还从 `293` 降到 `269`。
- 结论不是“每帧照搬 legacy particle”，而是 V3 缺少一个事件驱动的
  map-reference coarse proposal 状态。

## 当前根因

Stage 254 回退后的默认路径：

```text
dist\tracking-v3-stage254-cache-reverted-02-201
V3/legacy elapsed = 52.844s / 23.531s = 2.25x
V3 valid = 293
adjacent hit = 109->110 @ sourceIndex 310 = 5.065mm / 3.334deg
```

legacy 在同一段的行为：

- frame 107..109 普通 particle+ICP 多次 no-correspondence / largeJump；
- frame 109 触发 `reloc_particle`，ICP success，`corrCount=99105`；
- frame 110 继续 `initSource=particle`，ICP success，
  `roughResidual=0.168524`，`residual=0.012378`，
  `corrCount=85679`，`stepT=4.887mm`；
- frame 111 继续 `initSource=particle`，ICP success，
  `corrCount=29143`，`stepT=4.631mm`。

V3 默认路径在 frame 109..111：

- 仍使用 TSDF raycast reference；
- coarse 被 `deferPrimaryCoarseAlignment=true` 跳过；
- ordered-reference ICP 以约 `800` 个对应接受了小步局部解；
- 没有进入粒子粗配准/reloc 同级状态。

所以差距不是某个阈值，而是状态机结构差异：

```text
legacy:   map reference -> particle/reloc coarse -> ICP -> accept
V3 now:   sequential prior -> sparse ordered ICP -> accept local basin
V3 need:  sequential fast path + event-driven map-reference coarse proposal
```

## 正确修复路径

1. 保留 `deferPrimaryCoarseAlignment=true`，不要每帧跑 coarse。
2. 在 V3 pipeline 中引入事件驱动的 map-reference coarse proposal：
   - 输入是 `SurfaceFrame`、`ReferenceResult`、当前 accepted state；
   - 输出仍是 `CoarseAlignmentResult` / `PoseAttempt`；
   - 不让 `PointImage` 暴露到 pipeline、metrics、state、reference provider。
3. 触发条件应来自结构信号，而不是数据集阈值：
   - primary attempt 已 accepted，但使用的是 sparse ordered-reference local
     basin；
   - 或连续 legacy ICP / ordered ICP 在同一 reference 上失败；
   - 或 motion prior 与 map-reference proposal 出现明显 basin 分歧。
4. 事件触发后跑一次 map-reference coarse attempt，与 primary attempt 做同一套
   fine alignment + validation + `candidateBeatsCurrent` 仲裁。
5. 对效率目标，后续再把 legacy coarse adapter 替换为 V3-native
   `SurfaceTensor` coarse backend；不要继续缓存或传播 `PointImage`。

## 验收

先只看 `bareEquip02_lower 201_500`：

- 不低于默认路径 valid：目标 `>=293`，至少不能低于 legacy；
- adjacent relative 无 `2mm / 2deg` hit；
- elapsed 不允许退化到每帧 coarse 的 `2.93x`；
- `coarseCalls` 应明显低于 `360`，只在事件处触发；
- RT plot 必须输出并保留。

## Stage 255B 实现与结果

实现：

- 新增 pipeline 选项：
  `trackingV3.pipeline.validateAcceptedLocalBasinWithCoarseAlignment=true`。
- 保持 `deferPrimaryCoarseAlignment=true`，不改成每帧 coarse。
- primary attempt 已 accepted 但 ordered-reference ICP 对初始化的 pose update
  大于 initial step 时，补跑一次 map-reference coarse alternative。
- alternative 仍走现有 `CoarseAlignmentResult`、`PoseInitializerResult`、
  fine alignment、validation 和 `candidateBeatsCurrent` 仲裁。
- `PointImage` 没有进入 pipeline/state/metrics；legacy coarse adapter 内部仍是
  legacy 边界，后续要替换为 V3-native `SurfaceTensor` coarse backend。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage255-event-coarse-probe-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

结果：

- V3/legacy elapsed：`55.312s / 23.594s = 2.34x`
- V3/legacy valid：`292 / 277`
- common valid：`275`
- direct mean/p95/max：`0.330 / 0.632 / 1.242mm`，
  `0.252 / 0.479 / 1.143deg`
- adjacent relative mean/p95/max：`0.217 / 0.591 / 1.389mm`，
  `0.116 / 0.400 / 1.178deg`
- 无 adjacent `2mm / 2deg` threshold hit

runtime split：

```text
runtimeRunSec=45.571
motionPriorSec=8.132
referenceSec=11.120
coarseSec=3.703
fineSec=6.409
mapUpdateSec=15.412
coarseCalls=120
coarseSuccess=115
```

判断：

- 相比 Stage 254 回退后的默认路径，adjacent outlier 消失，direct/relative
  精度明显改善。
- 相比每帧 coarse，`coarseCalls` 从 `360` 降到 `120`，runtime 从 `2.93x`
  降到 `2.34x`。
- 相比默认路径，runtime 从 `2.25x` 增加到 `2.34x`，因此这版是稳定性修复，
  不是效率终点。
- 下一步效率追赶必须转向：
  - 减少同步 `mapUpdateSec ~= 15s`；
  - 降低 `referenceSec ~= 11s` 的 TSDF raycast 代价；
  - 减少 `motionPriorSec ~= 8s` 的 sequential particle 依赖；
  - 最终用 V3-native coarse backend 替换 legacy `PointImage` adapter。

通过后再刷新 12 组贴近 legacy 计数。
