# Tracking V3 Stage 254 Backend Template Cache Plan

日期：2026-06-15

## 背景

当前保留基线仍为 Stage 251B：

```text
dist\tracking-v3-stage251b-tracking-only-no-particle-02-201
bareEquip02_lower 201_500
```

关键 runtime：

```text
runtimeRunSec=40.154
referenceSec=10.367
mapUpdateSec=13.800
raycastTemplateBuildSec=2.894
integratePointImageBuildSec=1.392
```

Stage 252A 和 Stage 253A 已拒绝：

- 不应在 pipeline 层切换 `TsdfRaycast` -> `Cached/guide`，会增加候选竞争。
- 不应直接禁用 legacy fine ICP，当前 ordered-reference ICP 还不能独立承压。

## Stage 254A：backend-local raycast template cache（已撤回）

结构实验：

- `LegacyOctreeTsdfBackend` 在内部缓存最近一次成功构造的 current
  `PointImage`，使用 `frameId + frameToMapPose` 做命中条件。
- `buildReference()` 构造 raycast template 时，如果请求的 last accepted
  frame 和 pose 命中缓存，则直接复制 backend 内部缓存，不再从
  `SurfaceTensor` 重新构造 legacy frame。
- 缓存只存在于 `LegacyOctreeTsdfBackend` 内部，不进入 Tracking V3 core、
  pipeline、reference provider、surface frame 生命周期，也不改变轨迹选择。

方向修正：

- 即使缓存只在 `LegacyOctreeTsdfBackend` 内部，它仍然会把后续优化注意力
  拉回 legacy `PointImage` 表达。
- 用户已明确：可以借鉴 legacy 的 raycast/reference 思路，但不要把
  `PointImage` 结构完整复制进 V3 方向。
- Stage 254A 运行后总体收益很小，因此代码层已撤回该 cache，不作为
  追赶 `<=1.5x` 的后续路径。
- 后续必须围绕 V3 自身的 `SurfaceFrame` / `SurfaceTensor` / 轻量 reference
  boundary 设计，不把 `PointImage` 变成 V3 core、pipeline、state 或 metrics
  的设计中心。

## 原保留标准

- no adjacent `2mm / 2deg` threshold hit；
- V3 valid/missing 不明显变差；
- RT 与 Stage 251B 接近；
- `raycastTemplateCacheHits` 明显大于 0；
- `raycastTemplateBuildSec` 与 `referenceSec` 下降；
- 如果缓存复制成本抵消收益、收益过小、或方向上继续绑定
  `PointImage`，则回退。

## 验证命令

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage254-template-cache-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
git diff --check
```

## Stage 254A 复验结果：小收益但不保留

输出：

```text
dist\tracking-v3-stage254-template-cache-02-201
bareEquip02_lower 201_500
```

结果：

- V3/legacy elapsed：`51.188s / 23.454s = 2.18x`
- V3/legacy valid：`293 / 271`
- common valid：`270`
- direct mean/p95/max：`0.618 / 1.038 / 1.342mm`，
  `0.522 / 0.744 / 1.301deg`
- adjacent relative mean/p95/max：`0.223 / 0.609 / 0.985mm`，
  `0.124 / 0.406 / 1.051deg`
- 无 adjacent `2mm / 2deg` threshold hit
- PLY 保留状态：只保留
  `TrackingV3OctreeTsdfFusionMesh.ply`

历史实验 runtime split：

```text
runtimeRunSec=41.356
motionPriorSec=8.138
referenceSec=9.743
coarseSec=0.908
fineSec=6.023
mapUpdateSec=15.751
loadFramesSec=9.335
raycastTemplateBuildSec=2.046
pointImageCacheStores=293
raycastTemplateCacheHits=305
```

判断：

- cache 命中有效：`raycastTemplateCacheHits=305`，
  `raycastTemplateBuildSec` 从 Stage 251B 的 `2.894s` 降到 `2.046s`，
  `referenceSec` 从 `10.367s` 降到 `9.743s`。
- 稳定性未下降，adjacent max 优于 Stage 251B。
- 总体收益很小：V3 elapsed 从 `51.328s` 到 `51.188s`，离 `<=1.5x`
  仍很远。原因是本轮多 accepted/integrated 几帧，`mapUpdateSec` 和
  `fineSec` 的波动抵消了 reference 缓存收益。
- 不保留该 cache。它虽然没有进入 V3 core，但收益不足以抵消方向成本：
  继续沿 `PointImage` cache 做局部优化，会偏离重构目标。

## 下一步

当前剩余成本已经很明确：

```text
loadFramesSec ~= 9.3
runtimeRunSec ~= 41.4
mapUpdateSec ~= 15.8
motionPriorSec ~= 8.1
referenceSec ~= 9.7
fineSec ~= 6.0
```

继续靠局部缓存或禁用 fallback 无法接近 `<=1.5x`。下一阶段应考虑更大的结构
切口：

- 将 tracking reference 所需的轻量状态与最终 TSDF fusion 输出解耦；
- full TSDF integration 不再阻塞每个 tracking frame；
- `SlamSample` 的 end-to-end 仍要在 Finish 前拿到可用 mesh，但可以让
  fusion 与后续 tracking 并行或批量 flush；
- 保持 adjacent relative RT 作为第一稳定性信号。
