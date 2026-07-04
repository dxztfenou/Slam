# Tracking V3 Stage 252 Reference Cadence Plan

日期：2026-06-15

## 当前状态

最新保留典型行：

```text
dist\tracking-v3-stage251b-tracking-only-no-particle-02-201
bareEquip02_lower 201_500
```

结果：

- V3/legacy elapsed：`51.328s / 23.719s = 2.16x`
- V3/legacy valid：`290 / 276`
- common valid：`272`
- adjacent relative max：`1.407mm / 1.062deg`
- 无 adjacent `2mm / 2deg` threshold hit

V3 runtime split：

```text
runtimeRunSec=40.154
motionPriorSec=8.449
referenceSec=10.367
coarseSec=1.047
fineSec=5.569
mapUpdateSec=13.800
```

要达到 end-to-end `<=1.5x legacy`，以本次 legacy `23.719s` 计，预算约
`35.6s`。当前仍需减少约 `15.7s`。

## 根因判断

Stage 251 已经证明：

- 单纯继续加 `routineFusionFrameStride` 风险变高，Stage 251A 的 adjacent
  max 已接近 `2mm / 2deg`。
- tracking-only 链重复 legacy particle 已清理，`motionPriorSec` 从
  `12.424s` 降到 `8.449s`。
- 剩余大头是 TSDF raycast reference 与 backend integration：
  `referenceSec=10.367s`，其中 `refTsdfRaycastSec=10.363s`；
  `mapUpdateSec=13.800s`，其中 `integrateFusionMapSec=9.957s`。

当前 V3 的问题不是“校验不够”，而是每个连续 accepted routine frame 都显式
请求 `TsdfRaycast` reference。这样绕开了 `TrackingFusionSurfaceMap` 里已有的
`Cached` / guide-frame candidate 机制，导致 TSDF raycast 每帧重建。legacy 的
原则更接近“维护 raycast/reference 状态并按需要刷新”，而不是在每个 routine
帧都完整重建参考。

## Stage 252A：routine TsdfRaycast reference cadence

新增 pipeline 选项：

```json
"trackingV3": {
  "pipeline": {
    "routineTsdfRaycastReferenceStride": 2
  }
}
```

语义：

- 默认 `1`，保持现有每帧 `TsdfRaycast` 行为。
- `>1` 时，连续 accepted 的 routine 帧按 frameId cadence 刷新
  `TsdfRaycast` reference。
- 非刷新 routine 帧请求 `ReferenceSource::Cached`，让
  `TrackingFusionSurfaceMap` 优先使用已有 guide-frame / map-projective /
  point-map fallback 机制。
- 非连续帧、首次 accepted 后的恢复帧、刷新帧仍走 `TsdfRaycast`。
- 若 Cached/guide 路径失败，现有 recoverable retry / rescue 逻辑仍可尝试
  `TsdfRaycast`。

这不是 ICP 阈值调参，也不是把 `PointImage` 扩散到 V3 core。`PointImage`
仍只能在 legacy adapter/backend 内部存在。

## 保留标准

保留 `routineTsdfRaycastReferenceStride=2` 需要同时满足：

- elapsed ratio 低于 Stage 251B；
- no adjacent `2mm / 2deg` threshold hit；
- V3 missing 不出现新的长段；
- direct RT 不出现持续 branch split；
- `refTsdfRaycastSec` 明显下降；
- guide/cache reference 采用后，fine alignment 不出现大规模失败回退。

回退条件：

- adjacent threshold hit；
- V3 missing block 明显变长；
- Cached/guide reference 大量退化为低质量 point-map fallback；
- direct RT 累计漂移显著放大。

## 验证命令

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config SlamSample\algPara.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage252-reference-stride2-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
git diff --check
```

## Stage 252A 复验结果：拒绝

输出：

```text
dist\tracking-v3-stage252-reference-stride2-02-201
bareEquip02_lower 201_500
```

结果：

- V3/legacy elapsed：`68.797s / 23.531s = 2.92x`
- V3/legacy valid：`291 / 275`
- common valid：`273`
- direct mean/p95/max：`0.518 / 0.999 / 2.023mm`，
  `0.306 / 0.690 / 2.140deg`
- adjacent relative mean/p95/max：`0.297 / 0.796 / 1.798mm`，
  `0.244 / 0.884 / 2.122deg`
- 出现 adjacent threshold hit：
  `202->203 @ sourceIndex 403 = 1.112mm / 2.122deg`

runtime split：

```text
runtimeRunSec=59.052
motionPriorSec=9.140
referenceSec=20.123
coarseSec=2.101
fineSec=10.998
mapUpdateSec=15.879
guideFrameReference=126
refTsdfRaycastSec=12.719
refMeshRefreshSec=5.325
alignLegacyIcpSec=7.227
```

判断：

- 该方案确实激活了 guide/cache 路径，但不是可保留方向：它使
  `guideFrameReference=126`，同时触发更多 competing attempts、coarse、
  legacy ICP fallback 和 mesh refresh。
- `referenceSec` 从 Stage 251B 的 `10.367s` 恶化到 `20.123s`，
  `fineSec` 从 `5.569s` 恶化到 `10.998s`。
- 稳定性也下降，出现 adjacent rotation threshold hit。
- 代码和 `algPara.json` 中的 `routineTsdfRaycastReferenceStride` 实验开关已
  撤回，只保留本负结果记录。

后续结论：

- 不能在 pipeline 层直接把 routine 帧从 `TsdfRaycast` 改成
  `Cached/guide`。这样会破坏已有候选排序，引入更多竞争路径，反而更慢。
- 下一步应从 backend 内部降低 raycast/integration 成本，或减少主链
  legacy particle/legacy ICP 常规化，而不是让 reference provider 多走一套
  guide/cache 竞争。
