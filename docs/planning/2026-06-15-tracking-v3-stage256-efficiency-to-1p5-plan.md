# Tracking V3 Stage 256 Efficiency To 1.5x Plan

日期：2026-06-15

## 目标

在不显著降低稳定度的前提下，把典型行 V3 运行时间压到 legacy 的
`<=1.5x`。当前只用本项目 `SlamSample`，先继续单典型行：

```text
bareEquip02_lower 201_500
```

Stage 255B 当前证据：

```text
dist\tracking-v3-stage255-event-coarse-probe-02-201
V3/legacy elapsed = 55.312s / 23.594s = 2.34x
V3/legacy valid = 292 / 277
direct mean/p95/max = 0.330 / 0.632 / 1.242mm
adjacent mean/p95/max = 0.217 / 0.591 / 1.389mm
no adjacent 2mm / 2deg hit
```

主要耗时：

```text
runtimeRunSec=45.571
mapUpdateSec=15.412
referenceSec=11.120
motionPriorSec=8.132
fineSec=6.409
coarseSec=3.703
```

距离 `1.5x` 仍差约 `20s`。继续靠小 cache 或阈值试错不够。

## 原则

- 不再沿 `PointImage` cache 方向优化。`PointImage` 只能留在 legacy
  adapter/backend 私有实现里。
- 保持 adjacent relative RT 为第一稳定性信号。
- 先减少同步阻塞，再考虑底层算法替换。
- 每次只跑一个典型行，避免无意义扩大矩阵成本。
- 产物保留 CSV、summary、RT plot 和必要的
  `TrackingV3OctreeTsdfFusionMesh.ply`；不保留巨大诊断点云。

## 瓶颈拆分

### 1. `mapUpdateSec ~= 15s`

`TrackingFusionSurfaceMap` 已经分成：

- `referenceMap_`：tracking reference 用 point-cloud map，同步更新约 `2s`；
- `fusionMap_`：最终 TSDF mesh，用 legacy octree TSDF，同步更新约 `11s`。

这说明第一刀应减少同步 full TSDF fusion，而不是继续优化 reference
point map。

### 2. `referenceSec ~= 11s`

当前主 reference 仍大量使用 TSDF raycast。Stage 254 的 template cache 只带来
小收益，且方向上拉回 `PointImage`，已经撤回。后续要做的是：

- guide/reference reuse 的结构化生命周期；
- 或 V3-native raycast/reference backend；
- 不能把 `PointImage` 当 V3 核心缓存。

### 3. `motionPriorSec ~= 8s`

sequential motion prior 里 legacy particle fallback 仍是稳定性支撑。后续方向是
V3-native LK/SurfaceTensor coarse backend，先保守保留。

## Stage 256A：同步 fusion map 减载

先做一个小但结构正确的切口：

- tracking reference map 仍每个 accepted frame 同步更新；
- full TSDF fusion map 只对更少的 fusion-eligible frames 同步更新；
- skipped frames 仍可进入 reference/projective history，不影响 tracking
  reference；
- Finish mesh 可能稍少帧，先以稳定性和端到端速度评估。

这不是为某一组调阈值，而是把 Tracking V3 的“tracking map”和“final fusion
map”职责分开：tracking 需要高频参考，final mesh 不应阻塞每帧跟踪。

第一版采用已有 `FusionEligibilityPolicy::routineFusionFrameStride` 做结构性
cadence 验证。若有效，再升级为真正的 async/batch flush。

## 验收

在 `bareEquip02_lower 201_500`：

- V3/legacy elapsed 明显低于 Stage 255B `2.34x`；
- 目标逐步逼近 `<=1.5x`；
- valid 不显著低于 `292`；
- adjacent relative 无 `2mm / 2deg` hit；
- direct p95 仍在毫米级；
- `mapUpdateSec` 和 `integrateFusionMapSec` 明显下降；
- `TrackingV3OctreeTsdfFusionMesh.ply` 仍存在。

若 cadence 减载造成 adjacent outlier 或明显 missing block，回退该方向，
转向 async/batch flush，而不是继续堆阈值。

## Stage 256A 结果：拒绝单纯 stride=4

临时配置：

```text
dist\tracking-v3-stage256-fusion-stride4-config.json
trackingV3.fusionEligibility.routineFusionFrameStride=4
```

输出：

```text
dist\tracking-v3-stage256-fusion-stride4-02-201
```

结果：

- V3/legacy elapsed：`54.187s / 23.531s = 2.30x`
- V3/legacy valid：`291 / 271`
- common valid：`269`
- direct mean/p95/max：`1.031 / 1.798 / 2.193mm`，
  `0.805 / 1.140 / 1.668deg`
- adjacent relative mean/p95/max：`0.263 / 0.816 / 1.372mm`，
  `0.172 / 0.553 / 1.179deg`
- 无 adjacent `2mm / 2deg` threshold hit

runtime split：

```text
runtimeRunSec=44.557
mapUpdateSec=13.612
referenceSec=11.193
motionPriorSec=8.295
fineSec=6.859
coarseSec=3.797
integrateFusionMapSec=9.477
integratedFrames=101
routineStride=4
```

判断：

- 同步 full TSDF fusion 成本确实下降：
  `integrateFusionMapSec` 从 Stage 255B 的 `11.295s` 降到 `9.477s`。
- 但端到端只从 `2.34x` 降到 `2.30x`，远不到 `1.5x`。
- direct RT 明显变差，说明当前 TSDF fusion map 仍同时承担 raycast
  reference 基线；单纯降低 fusion cadence 会影响参考质量。
- Stage 256A 不保留到主配置。

## Stage 256B 方向

下一步不能继续只调 fusion cadence。更合理的结构切口是：

- 保持最终 fusion map cadence 不作为 tracking reference 的唯一来源；
- 降低每帧 TSDF raycast reference 构造频率；
- 用 point-map / guide / map-projective 作为快速路径；
- 只在局部 basin 风险、recoverable rejection、或粗配准 proposal 需要时
  请求 TSDF raycast。

也就是说，效率主线从“少 fusion”转为“少同步 raycast reference”，但仍保留
legacy raycast 思想作为救援和粗配准 anchor。

## Stage 256B 结果：拒绝 point-map/projective primary

临时配置：

```text
dist\tracking-v3-stage256-projective-primary-config.json
```

输出：

```text
dist\tracking-v3-stage256-projective-primary-02-201
```

结果：

- V3/legacy elapsed：`85.297s / 23.594s = 3.62x`
- direct mean：`6.113mm / 4.369deg`
- first adjacent hit：`12->13 @ sourceIndex 213 = 2.426mm / 2.088deg`
- `referenceSec=24.326`
- `fineSec=25.880`

判断：

- point-map / projective primary 不能直接替代 TSDF raycast reference。
- 它不只是精度不够，运行时间也反而变差，因为错误参考会触发更多 fine /
  recovery 竞争。
- 该方向不保留到主配置。后续不能再把“少同步 raycast”理解成“把 raycast
  主参考删掉”，而应拆分 raycast geometry、guide-history commit、final TSDF
  fusion 这几个职责。

## Stage 256C 结果：拒绝 coarse probe 窄化

实验修改：

```cpp
poseUpdateTranslation > max(1.0, initialStepTranslation)
poseUpdateRotation > max(0.02, initialStepRotation)
```

输出：

```text
dist\tracking-v3-stage256-coarse-probe-narrow-02-201
```

结果：

- V3/legacy elapsed 约：`54.266s / 23.5s = ~2.31x`
- V3 valid：`290`
- direct max：`12.150mm / 7.404deg`
- first adjacent hit：`17->18 @ sourceIndex 218 = 11.919mm / 7.254deg`
- `coarseCalls=85`
- `coarseSec=2.505`

判断：

- 窄化 probe 虽然少跑了 coarse，但漏掉关键 local-basin takeover。
- 该实验已撤回到 Stage 255B 的条件：

```cpp
poseUpdateTranslation > initialStepTranslation
poseUpdateRotation > initialStepRotation
```

- Stage 255B 仍是当前保留基线：它是稳定性/root-cause 修复，不是效率终点。

## 当前边界

- 不把 `PointImage` 当作 V3 结构、缓存、状态或优化主线。
- `PointImage` 只能留在 legacy adapter/backend 私有实现里，用来调用仍未替换
  的 legacy ICP / particle / TSDF 接口。
- 正确追赶路线是替换算法原则对应的 V3-native 数据流：
  `SurfaceTensor` ordered current/reference、V3-native coarse proposal、
  ordered fine ICP、raycast geometry/guide commit/final fusion 职责拆分。

## 下一步

Stage 256A/B/C 都说明：继续用局部 cadence、删 reference、缩 probe 条件的方式
不会到 `<=1.5x`。下一刀应转为结构性拆分：

1. 把 tracking reference 所需的 raycast geometry 与 final TSDF fusion 同步
   integration 解耦，避免每帧 tracking 被 full fusion 阻塞。
2. 保留稳定需要的 map-reference coarse proposal，但逐步用
   `SurfaceTensor`/ordered-reference 实现替换 legacy particle 粗配准内部。
3. 修 ordered-reference ICP 的失败原因，目标是最终减少 legacy ICP fallback，
   而不是靠更多 validator/threshold 包裹它。

## Stage 257A 结果：拒绝 current-frame guide 直接提交

结构假设：

- 不再在 TSDF backend `integrate()` 中把 accepted raycast reference 投影到
  当前帧作为下一次 raycast guide；
- 改为直接提交当前 accepted input frame 的 legacy backend-local
  `PointImage` 作为 raycast guide history；
- 目标是降低 `integrateGuideUpdateSec`，并把 guide-history commit 从 full TSDF
  fusion/reference 投影里拆出来。

输出：

```text
dist\tracking-v3-stage257-current-guide-commit-02-201
```

结果：

- V3/legacy valid：`220 / 272`
- common valid：`202`
- V3 missing tail：`231..256, 258..300`
- first adjacent hit：`27->28 @ sourceIndex 228 = 1.575mm / 3.100deg`
- `integrateFusionMapSec` 降到 `5.446s`
- `integrateGuideUpdateSec` 降到 `1.525s`
- 但 `raycastRefValid` 从稳定基线约 `79763` 掉到 `11633`
- `raycastRefOverlap` 从约 `0.996` 掉到 `0.213`
- `alignFailed` 从 `30` 增到 `144`，`coarseCalls` 从 `114` 增到 `218`

判断：

- 这条路虽然降低了 guide update 成本，但破坏了 raycast reference 质量；
  后续 coarse/fine 竞争变多，总 runtime 反而变差。
- 已回退代码。不能用当前 input frame guide 直接替代 legacy 的
  raycast/reference-guide 投影链。
- 正确方向应是优化投影链本身，或用 V3-native ordered raycast guide 数据结构
  等价替换，而不是改变 guide 的几何语义。

## Stage 257B 结果：拒绝 guide projection 微优化作为追赶方向

实验修改：

- 只在 `LegacyOctreeTsdfBackend::projectGuideFrameFromSource()` 内做
  backend-local 微优化：
  - `currentTemplate` 按值传入后 move 到 `guideFrame`；
  - `R * point + t` 替代 4x4 homogeneous transform；
  - `squaredNorm()` 替代 `norm()` 判空。

输出：

```text
dist\tracking-v3-stage257-guide-projection-move-02-201
```

结果：

- V3/legacy wall elapsed：`56.672s / 23.516s = 2.41x`
- V3/legacy valid：`290 / 273`
- common valid：`270`
- direct mean/p95/max：`0.663/1.028/1.295mm`，
  `0.414/0.624/0.992deg`
- adjacent mean/p95/max：`0.229/0.602/1.267mm`，
  `0.136/0.442/0.898deg`
- no adjacent `2mm / 2deg` hit
- backend timing：
  `integrateGuideUpdateSec=5.460`，
  `raycastTemplateBuildSec=3.474`，
  `raycastCallSec=1.849`

判断：

- 这不是有效效率优化：wall time 比 Stage 255B 记载的 `2.36x` 没有下降，
  `integrateGuideUpdateSec` 也没有改善。
- 它没有改变 `PointImage` 边界，但仍属于围绕 legacy backend 内部结构的小修小补，
  不应成为下一阶段主线。
- 代码已回退到原 projection 语义。

回退后复验：

```text
dist\tracking-v3-stage257-revert-guide-projection-move-02-201
```

- V3/legacy wall elapsed：`56.219s / 23.547s = 2.39x`
- V3/legacy valid：`291 / 271`
- common valid：`270`
- direct mean/p95/max：`0.548/0.935/2.593mm`，
  `0.409/0.627/1.864deg`
- adjacent mean/p95/max：`0.226/0.586/2.255mm`，
  `0.119/0.426/1.550deg`
- first adjacent hit：
  `202->203 @ sourceIndex 403 = 2.255mm / 1.550deg`
- `integrateGuideUpdateSec=4.831`，
  `raycastRefValid=79642`，
  `raycastRefOverlap=0.996`

关键解释：

- 这个 hit 不应被解读成 guide projection 微优化的“修复效果”。同一位置 legacy
  在两次独立运行中的行为不同：
  - 微优化那次 legacy frame 203 `ICP_METRIC success=false`
    (`ret7_no_correspondence`)，因此 frame 203 不进入 common valid；
  - 回退复验那次 legacy frame 203 `ICP_METRIC success=true`，
    `initSource=particle`，`roughResidual=0.066154`，
    `residual=0.044834`，`corrCount=5235`，未 ReLOC。
- V3 frame 203 本次是 `priorSource=constantVelocity` 进入 legacy ICP，
  `legacyIcpUsed=1`，`residual=0.045112`，`corr=4658`，
  `refinedStep=1.058mm`。两边都是低可观测、小 correspondence 的局部分支，
  差异来自 coarse/prior 初始化和 reference 可观测性，不是最终 validator 阈值。

下一步路线：

- 不继续围绕 `PointImage` projection/cache 做微调。
- 把 frame 203 这类低可观测帧纳入结构性修复对象：
  当 TSDF raycast reference 有效点极少、ordered ICP 候选 correspondence 很低、
  且将落入 legacy ICP fallback 时，V3 需要一个 V3-native map-reference coarse
  proposal 作为 ICP 初值竞争项。
- 这个 proposal 应基于 `SurfaceTensor`/ordered reference/raycast snapshot，
  不把 `PointImage` 提升为 V3 pipeline、state、metrics 或 optimization 主结构。

## Stage 258 结果：保留低可观测 legacy-ICP coarse probe

实现：

- 新增 `BasicTrackingPipelineOptions::validateLowObservableLegacyIcpWithCoarseAlignment`。
- 触发条件不是帧号或数据集特例，而是一次 primary attempt 已 accepted 但满足：
  - reference 是 TSDF raycast ordered reference；
  - primary coarse 被 defer，当前 attempt 未使用 coarse；
  - initializer 不是 direct particle fallback；
  - fine 阶段已落入 legacy ICP；
  - ordered-reference ICP correspondence 很低；
  - raycast reference 对输入 source valid 的覆盖比极低。
- 触发后复用现有 `kAttemptKindAcceptedCoarseProbe=4` 路径，让 coarse proposal
  进入已有 initializer/fine/validator/arbitration，不新增 validator 阈值层。
- `PointImage` 仍只留在 legacy coarse/backend 私有边界；pipeline 条件只看
  `ReferenceQuality` 和 `AlignmentResult`。

合同测试：

- 添加低可观测 legacy ICP 合同：primary accepted、legacy ICP 接管、ordered corr
  低、raycast 覆盖低时，pipeline 会补跑 coarse probe，并在候选更好时采用
  `finalAttemptKind=4`。

验证：

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage258-low-observable-coarse-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

`git diff --check` 只有既有 CRLF 提示：

- `src/Fusion/FusionAttach.hpp`
- `src/Tracking/IcpBaseOnCam.cpp`

结果：

- 输出：`dist\tracking-v3-stage258-low-observable-coarse-02-201`
- V3/legacy wall elapsed：`56.625s / 23.656s = 2.39x`
- V3/legacy valid：`290 / 276`
- common valid：`273`
- direct mean/p95/max：`0.626/1.077/1.494mm`，
  `0.452/0.695/1.450deg`
- relative mean/p95/max：`0.248/0.785/1.496mm`，
  `0.157/0.578/1.172deg`
- adjacent mean/p95/max：`0.228/0.648/1.496mm`，
  `0.142/0.487/0.939deg`
- no adjacent `2mm / 2deg` hit
- `sourceIndex 403` 从回退复验的
  `202->203 = 2.255mm / 1.550deg` 降到
  `1.082mm / 0.547deg`
- `coarseCalls=133`，相对回退复验 `127` 只多 6 次
- runtime split：
  `motionPriorSec=8.515`，`referenceSec=11.211`，
  `coarseSec=4.313`，`fineSec=6.575`，`mapUpdateSec=15.400`

判断：

- 这是正确方向上的稳定性修复：它基于 legacy 行为差异找到的粗配准缺口，
  并通过 V3 arbitration 接入，不是给某一帧加阈值补丁。
- 它不是效率突破：V3 仍约 `2.39x` legacy，主要耗时仍在
  `mapUpdateSec/referenceSec/motionPriorSec/fineSec`。
- 下一步效率追赶不应再在 coarse probe 上扩触发面；应转向：
  - 减少 synchronous map update/reference 的阻塞；
  - 修 ordered-reference ICP，让 legacy ICP fallback 逐步退场；
  - 用 V3-native coarse backend 替代 legacy particle internals，而不是优化
    `PointImage` 细节。
