# Tracking V3 Stage 253 Native Fine ICP Cut Plan

日期：2026-06-15

## 背景

当前保留基线仍是 Stage 251B：

```text
dist\tracking-v3-stage251b-tracking-only-no-particle-02-201
bareEquip02_lower 201_500
```

关键指标：

- V3/legacy elapsed：`51.328s / 23.719s = 2.16x`
- adjacent relative max：`1.407mm / 1.062deg`
- `fineSec=5.569`
- `alignLegacyIcpSec=3.996`
- `alignLegacyIcpCandidate=199`
- `alignLegacyIcp=165`

Stage 252A 已拒绝：pipeline-level reference source cadence 使 guide/cache
参与竞争，但造成更多 retry、legacy ICP fallback、mesh refresh 和 adjacent hit。

## 根因判断

Stage 251B 之后，fine aligner 仍把 legacy `IcpBaseOnCam` 当常规 fallback。
这带来两个问题：

- 成本：`legacyIcpSec` 接近 `4s`，是 `fineSec` 的主要部分。
- 结构：V3 已有 ordered-reference ICP，但失败后大量回到 legacy ICP，
  说明 V3-native fine path 尚未真正接管主链。

因此 Stage 253 先做消融，而不是调阈值：

- 临时关闭 `enableLegacyIcpReferenceAlignment` 和
  `adoptLegacyIcpReferenceAlignment`。
- 保留 ordered-reference ICP、TSDF raycast reference、particle rough prior、
  PCL GICP 诊断配置不变。
- 只跑 `bareEquip02_lower 201_500`。

## 保留标准

保留方向需要：

- elapsed ratio 明显低于 Stage 251B；
- no adjacent `2mm / 2deg` threshold hit；
- V3 valid 不明显下降；
- missing 不出现新长段；
- 如果 fine alignment 失败变多，必须回退，不把问题转嫁给更多 recovery。

若通过，后续再把 legacy ICP 从“常规 fallback”改成更窄的 recovery/rescue
接口；若失败，说明当前 V3-native ordered ICP 还不能单独承压，下一步应修
ordered ICP 的失败原因，而不是继续依赖 legacy `PointImage` 路径。

## 验证命令

```powershell
Copy-Item SlamSample\algPara.json dist\tracking-v3-stage253-no-legacy-icp-config.json -Force
# 将临时 config 中 trackingV3.fineAligner.enableLegacyIcpReferenceAlignment
# 和 adoptLegacyIcpReferenceAlignment 改为 false。
python tools\run_slam_sample_dataset_matrix.py --exe dist\bin\Release\SlamSample.exe --v3-config dist\tracking-v3-stage253-no-legacy-icp-config.json --legacy-config SlamSample\algPara.json --output-root dist\tracking-v3-stage253-no-legacy-icp-02-201 --timeout-sec 600 --finish-timeout-ms 600000 --mode-set both --datasets bareEquip02_lower --ranges 201_500 --prune-extra-ply
```

## Stage 253A 复验结果：拒绝

输出：

```text
dist\tracking-v3-stage253-no-legacy-icp-02-201
bareEquip02_lower 201_500
```

结果：

- V3/legacy elapsed：`86.812s / 23.438s = 3.70x`
- V3/legacy valid：`294 / 274`
- common valid：`273`
- direct mean/p95/max：`1.753 / 4.097 / 4.753mm`，
  `1.241 / 2.529 / 3.549deg`
- adjacent relative mean/p95/max：`0.371 / 1.214 / 3.610mm`，
  `0.271 / 1.187 / 3.159deg`
- first adjacent hit：
  `10->11 @ sourceIndex 211 = 3.610mm / 3.159deg`

runtime split：

```text
runtimeRunSec=77.075
motionPriorSec=8.115
referenceSec=11.251
coarseSec=0.756
fineSec=40.089
mapUpdateSec=16.064
orderedReferenceIcpAttempted=377
orderedReferenceIcpUsed=157
orderedReferenceIcpFailed=220
legacyIcpAttempted=0
pclGicpAttempted=220
pclGicpUsed=0
```

判断：

- 关闭 legacy fine ICP 不是可保留提速方向。它没有让 V3-native ordered ICP
  接管主链，反而让 220 个 ordered ICP 失败转向 PCL GICP 竞争/回退，导致
  `fineSec` 从 Stage 251B 的 `5.569s` 恶化到 `40.089s`。
- 稳定性明显恶化，早期 `10->11` 就出现 adjacent hit，并造成 direct RT
  长段偏移。
- 结论：legacy ICP 目前仍是 ordered ICP 失败后的稳定器。下一步不是直接删
  legacy ICP，而是修 ordered-reference ICP 失败原因；或者先转向 backend
  内部的 `integrateConsistencySec` / `integrateGuideUpdateSec` 成本。
