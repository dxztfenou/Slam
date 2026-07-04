# Tracking V3 Stage 251 Fusion Cadence Plan

日期：2026-06-15

## 当前预算

典型行：

```text
dist\tracking-v3-stage250-guide-native-reuse-02-201
bareEquip02_lower 201_500
```

当前结果：

- V3/legacy elapsed：`60.016s / 23.469s = 2.56x`
- V3/legacy valid：`291 / 275`
- common valid：`272`
- adjacent relative max：`1.217mm / 1.502deg`
- 无 adjacent `2mm / 2deg` threshold hit

V3 runtime split：

```text
loadFramesSec=9.310
runtimeRunSec=50.300
motionPriorSec=12.253
referenceSec=11.227
coarseSec=0.818
fineSec=5.553
mapUpdateSec=19.650
```

要达到 end-to-end `<=1.5x legacy`，以当前 legacy `23.469s` 计，预算约
`35.2s`。这意味着仅靠 reference quality / guide rebuild 级别的小优化已经
不够；必须减少同步 TSDF map update 的工作量，同时保持 tracking 参考的稳定。

## 结论

Stage 250F/250G 已经把 raycast reference-map quality 从约 `10.7s` 降到
`1.2s`，继续在 reference quality 上做文章收益有限。

剩余最大项是 legacy TSDF integration：

```text
mapUpdateSec=19.650
integratePointImageBuildSec=3.266
integrateConsistencySec=6.032
integrateSpaceContributionSec=0.664
integrateFusionSec=1.739
integrateGuideUpdateSec=3.301
```

这不是阈值问题，而是 V3 当前把 tracking reference 更新和 TSDF fusion
integration 绑在同一帧频上。legacy 很快的一个重要原因是旧链路的跟踪、
raycast、fusion 调度耦合更紧；V3 现在用更清晰的 pipeline，但每个 accepted
frame 都同步推进两套 map 工作，成本被放大。

## Stage 251A：解耦 routine TSDF fusion cadence

新增一个结构选项：

```json
"trackingV3": {
  "fusionEligibility": {
    "routineFusionFrameStride": 2
  }
}
```

语义：

- 默认 `1`，保持现有行为。
- `>1` 时，非 bootstrap、非 large-update-recovery 的 eligible routine frame
  只按 frameId cadence 进入完整 TSDF fusion map integration。
- 被 cadence 跳过的 accepted frame 仍然：
  - 进入 lightweight/reference point-map；
  - 记录 projective/provisional reference history；
  - 对 legacy TSDF backend 走 `ReferenceOnlyProvisional` guide update，用于
    下一帧 raycast guide continuity；
  - 不进入 `fusion_one_frame_speckle_parallel_teeth()` / consistency queue /
    TSDF volume update。

这不是调 ICP 阈值，也不是删质量判断；它是把 tracking reference cadence 和
TSDF fusion cadence 拆开。第一步只在单典型行验证 `stride=2`。

## 保留标准

保留 `routineFusionFrameStride=2`：

- V3 valid 不明显低于 Stage 250G；
- common valid 不明显低于 Stage 250G；
- adjacent relative 无 `2mm / 2deg` threshold hit；
- direct RT 不出现持续 branch split；
- V3/legacy elapsed ratio 明显下降；
- `PointImage` 不进入 V3 core，只在 legacy adapter/backend 边界。

回退：

- 出现 adjacent threshold hit；
- TSDF raycast reference 明显退化成大块 point-map fallback / missing；
- V3 missing block 变长；
- direct RT 变成持续漂移。

## 验证命令

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage251-fusion-stride2-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
git diff --check
```

## Stage 251A 复验结果

输出：

```text
dist\tracking-v3-stage251-fusion-stride2-02-201
bareEquip02_lower 201_500
```

结果：

- V3/legacy elapsed：`55.218s / 23.750s = 2.32x`
- V3/legacy valid：`290 / 273`
- common valid：`270`
- direct mean/p95/max：`0.571 / 0.970 / 1.218mm`，
  `0.375 / 0.575 / 1.401deg`
- adjacent relative mean/p95/max：`0.229 / 0.718 / 1.755mm`，
  `0.135 / 0.444 / 1.653deg`
- 无 adjacent `2mm / 2deg` threshold hit

runtime split：

```text
runtimeRunSec=43.831
motionPriorSec=12.424
referenceSec=10.397
coarseSec=0.891
fineSec=5.285
mapUpdateSec=13.917
integrateFusionMapSec=10.049
routineCadence=114
eligible=120
skipped=170
integrated=157
```

判断：

- `routineFusionFrameStride=2` 是正收益，主要把 `mapUpdateSec` 从
  Stage 250G 的 `19.650s` 降到 `13.917s`。
- 但总耗时仍是 legacy 的 `2.32x`，离 `<=1.5x` 还有明显距离。
- adjacent max 从 Stage 250G 的 `1.217mm / 1.502deg` 上升到
  `1.755mm / 1.653deg`，已经接近保留阈值；不能继续简单提高 stride。
- 下一步不应继续压 TSDF cadence，而应处理 motion-prior 重复工作：
  当前 `poseParticle=111`、`poseTrackingOnly=59`，说明 tracking-only
  prior 链也在重复调用 legacy particle。这个链路应保持 V3-native
  lightweight 语义，不能通过缓存或传播 `PointImage` 来降成本。

## Stage 251B：tracking-only prior 链禁止 legacy particle

结构修复：

- 主 prior 链仍保留必要的 legacy particle fallback，用于粗配准救援。
- tracking-only prior 链只作为轻量独立链，允许 LK / ordered rigid /
  constant velocity / centroid，不再调用 legacy particle。
- 这样减少重复粗配准调用，不调整 ICP 阈值，也不新增 `PointImage`
  缓存。`PointImage` 仍只能留在 legacy adapter/backend 内部。

保留标准：

- 典型行没有 adjacent threshold hit；
- V3 missing 不出现新长段；
- elapsed ratio 必须低于 Stage 251A；
- 如果 motion prior 降低但稳定性明显恶化，则回退。

## Stage 251B 复验结果

输出：

```text
dist\tracking-v3-stage251b-tracking-only-no-particle-02-201
bareEquip02_lower 201_500
```

结果：

- V3/legacy elapsed：`51.328s / 23.719s = 2.16x`
- V3/legacy valid：`290 / 276`
- common valid：`272`
- direct mean/p95/max：`0.553 / 0.918 / 1.257mm`，
  `0.423 / 0.646 / 1.435deg`
- adjacent relative mean/p95/max：`0.228 / 0.576 / 1.407mm`，
  `0.156 / 0.484 / 1.062deg`
- 无 adjacent `2mm / 2deg` threshold hit
- PLY 保留状态：只保留
  `TrackingV3OctreeTsdfFusionMesh.ply`

runtime split：

```text
runtimeRunSec=40.154
motionPriorSec=8.449
referenceSec=10.367
coarseSec=1.047
fineSec=5.569
mapUpdateSec=13.800
poseParticle=110
poseTrackingOnly=131
poseConstantVelocity=119
```

判断：

- tracking-only 禁止 legacy particle 是正向结构修复：相比 Stage 251A，
  end-to-end 从 `2.32x` 降到 `2.16x`，`motionPriorSec` 从 `12.424s`
  降到 `8.449s`。
- adjacent max 从 `1.755mm / 1.653deg` 降到
  `1.407mm / 1.062deg`，稳定性没有被牺牲。
- `poseParticle` 计数没有明显下降，说明主链仍在频繁使用 legacy particle；
  本次收益主要来自去掉 tracking-only 分支中的重复估计和减少 competing
  candidate 成本。
- 仍未接近 `<=1.5x`。下一步根因是主链 rough prior：
  V3 仍然大量依赖 legacy particle，而 legacy 的粗配准/ICP 调度并不是把
  particle 当每帧常规主 prior。应改为更明确的 V3-native rough prior
  和异常时 fallback，而不是增加 `PointImage` 缓存。
