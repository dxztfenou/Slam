# Tracking V3 Stage 187: tracking/fusion 语义拆分复核

日期：2026-06-10

## 结论

本阶段有效的结构性修复不是继续调 overlap / residual 阈值，而是把 legacy 已经隐含存在的两件事拆开：

- tracking pose 可以先被接受，用来推进 `lastAccepted`、motion prior、raycast guide；
- TSDF fusion 是否接纳该帧由 `FusionEligibilityPolicy` 另行判断。

`bareEquip01_upper 201..500` 的原始大块 missing/漂移根因是 V3 把这两件事绑死：frame 19 的 legacy ICP 候选 residual 约 `0.023mm`、corr 约 `9286`，虽然 overlap 约 `0.071`，但已经足以续上 tracking；旧 V3 因 low-overlap 拒绝它，导致 reference/guide 停在旧帧。Stage 187 允许稳定 legacy ICP pose 通过 tracking validator，同时低质量帧仍可被 fusion eligibility 拒绝，仅更新 provisional guide。

## 已验证改动

- `SurfacePoseValidator`：稳定 legacy ICP tracking pose 只绕过 low-overlap tracking 拒绝；仍保留 confidence、stability、correspondence、residual、large update、frame quality 等门。
- `TrackingFusionSurfaceMap`：tracking accepted 但 fusion ineligible 时，保存 provisional projective reference，并在 legacy octree TSDF backend 上执行 `ReferenceOnlyProvisional` guide 更新。
- `LegacyOctreeTsdfBackend`：`ReferenceOnlyProvisional` 不增加 TSDF integrated frame count，只根据 ordered raycast reference 更新下一帧 raycast guide。
- `TrackingV3ContractTest`：新增合同覆盖上述两点。

## 验证命令

```powershell
cmake --build dist\build\x64 --config Release --target TrackingV3ContractTest SlamSample
dist\bin\Release\TrackingV3ContractTest.exe
git diff --check
```

真实数据复核输出根目录：

```text
D:\code\slam-refactor\dist\tracking-v3-stage187-tracking-guide-split-201-500
```

运行方式：

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --exe D:\code\slam-refactor\dist\bin\Release\SlamSample.exe `
  --v3-config D:\code\slam-refactor\SlamSample\algPara.json `
  --legacy-config D:\code\slam-refactor\SlamSample\algPara.json `
  --output-root dist\tracking-v3-stage187-tracking-guide-split-201-500 `
  --datasets bareEquip01_upper bareEquip02_lower bareEquip03_upper bareEquip04_upper `
  --ranges 201_500 `
  --prune-extra-ply `
  --timeout-sec 600 `
  --finish-timeout-ms 600000
```

## 201..500 复核结果

| 数据集 | V3 valid | Legacy valid | Common | Direct mean | Direct p95 | Adjacent relative mean | Adjacent relative max | 结论 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| bareEquip01_upper | 298/300 | 289/300 | 287 | 0.951mm / 0.632deg | 1.498mm / 0.983deg | 0.157mm / 0.055deg | 1.365mm / 0.884deg | 已通过 2mm/2deg adjacent 门 |
| bareEquip02_lower | 298/300 | 271/300 | 270 | 0.803mm / 0.547deg | 1.199mm / 0.767deg | 0.192mm / 0.077deg | 3.462mm / 2.502deg | 均值已贴近，frame 131->132 仍有 adjacent outlier |
| bareEquip03_upper | 300/300 | 277/300 | 277 | 0.624mm / 0.371deg | 0.937mm / 0.574deg | 0.301mm / 0.162deg | 8.836mm / 8.106deg | 均值已贴近，frame 68->70 与 legacy ReLOC 分歧 |
| bareEquip04_upper | 299/300 | 269/300 | 268 | 0.466mm / 0.396deg | 0.897mm / 0.723deg | 0.239mm / 0.143deg | 6.267mm / 4.805deg | 均值已贴近，frame 296->298 与 legacy ReLOC 分歧 |

## 剩余差距排序

1. `bareEquip03_upper 201..500` frame `68..70`
   - legacy：frame 66/67/68 连续 ICP fail 后 `icpFailTime=3 > relocThreshold=2`，frame 68 触发 `RELOC_METRIC success=true`，随后 frame 69/70 接受 `particle` 大步。
   - V3：普通 tracking pose 仍被接受，因此没有进入 ReLOC；轨迹更平滑，但相对 legacy 出现 8mm/8deg 级 adjacent outlier。

2. `bareEquip04_upper 201..500` frame `296..298`
   - legacy：frame 294/295/296 连续 ICP fail，frame 296 触发 `reloc_particle`，frame 297/298 继续大步。
   - V3：普通路径保持小步，未触发 ReLOC，导致 adjacent outlier。

3. `bareEquip02_lower 201..500` frame `131->132`
   - legacy：frame 130 ICP fail 后，frame 131 接受低 corr/低 overlap 但 residual 合格的大步，frame 132 回到高 corr。
   - V3：已保持有效，但 131/132 的步幅分配与 legacy 不一致。

## 下一步正确路径

不要继续添加 validator 门或调阈值。下一步应做结构接入：

1. 为 V3 增加 legacy-style ReLOC trigger state，至少记录“按 legacy ICP 语义连续失败”的计数，而不是只看最终 V3 validator 是否 accepted。
2. 把 ReLOC 作为并行候选进入 `BasicTrackingPipeline` 仲裁：当 legacy-style fail gate 达到条件时，请求 `ReLOCAdapter`，并与普通 accepted pose 比较。
3. 实现真正的 ReLOC adapter 前，先写合同测试：accepted 普通 pose 也可以因 legacy-style sustained ICP failure 触发 ReLOC 候选；只有 ReLOC residual/corr 合格才覆盖最终 pose。
4. 实现 adapter 时只碰 `TrackingV3/Recovery` 边界和必要的 legacy adapter，不把 `TeethSlam` worker/manager 状态重新引入 V3 core。
