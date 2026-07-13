# Tracking V3 r59 rescue-pending lightweight evidence

Updated: 2026-07-11 16:21:49 +08:00

## 结论

- r58/r59 的核心结构修复有效：legacy/particle rescue 不再允许单帧直接污染 V3 主 lastAccepted，而是进入 pending recovery，下一帧确认后才推进主链。
- 这解释了 r54 与 r57 的差异：r57 在 199-202 附近接受 particle/recovery 分支并污染后续主链，218 后掉尾；r58/r59 恢复 01 连续链。
- r59 在 bareEquip01_upper 000_300 上达到 0.747x legacy no-feed，且 V3 world pose 301/301，优于 legacy 279/301。
- r59 在 bareEquip02_lower 000_300 上将 V3 长尾重复恢复从约 24s 降到 7.708s source-neutral，但相对 r53 legacy no-feed 仍为 1.265x，未达 0.8x；完整性也仍低于 legacy。
- 当前 legacy 02 用 r60 同机重跑在 132-136 附近 access violation，不能作为新分母；02 比值暂沿用 r53 no-mesh 完整 legacy 参考。

## 数据摘要

| case | V3 source-neutral s | legacy no-feed s | ratio | V3 poses | legacy poses | V3 pipeline s | coarse | fine | lost frames | lightweight skipped | legacy ref |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| bareEquip01_upper | 5.089 | 6.813 | 0.747x | 301/301 | 279/301 | 4.941 | 13 | 315 | 3 | 0 | r60_current |
| bareEquip02_lower | 7.708 | 6.094 | 1.265x | 99/301 | 196/301 | 7.567 | 69 | 232 | 207 | 159 | r53_reference |

## 证据路径

- r59 V3 01: `dist/tracking-v3-r59-rescue-pending-lightweight-no-mesh/bareEquip01_upper/000_300/v3/run.log`
- r59 V3 02: `dist/tracking-v3-r59-rescue-pending-lightweight-no-mesh/bareEquip02_lower/000_300/v3/run.log`
- r60 legacy 01: `dist/tracking-v3-r60-current-legacy-no-mesh/bareEquip01_upper/000_300/legacy/run.log`
- r53 legacy 02: `dist/tracking-v3-r53-no-mesh-timing-current/bareEquip02_lower/000_300/legacy/log_r53__legacy_nomesh_2026-07-11_15-36-06.log`

## 后续方向

- 02 的剩余问题不是 mesh extraction，也不是 feed sleep，而是 102 后长 lost tail 的不可恢复段：即使 r59 降频后仍有 lostRecoveryFrames=207。
- 下一轮应从“判定不可恢复长尾后终止重恢复工作/切为更便宜的空转记录”入手，而不是继续增减 stride 或阈值。
- 如果需要质量确认，应导出 r59 01/02 V3 mesh 与对应 legacy mesh，让肉眼判断 02 的 99/301 是否仍可接受；否则性能目标不能只看 02 的耗时下降。

## R61 terminal lightweight 负收益实验

- 目的：验证在持续不可恢复 lost tail 后完全停止周期性 reacquisition，是否能进一步压低 bareEquip02_lower 102 后长尾耗时。
- 结果：无效，已从代码撤回，仅保留文档记录。R61 01 source-neutral=7.413s、ratio=1.088x，慢于 r59 01 的 5.089s；R61 02 source-neutral=7.916s、ratio=1.299x，也慢于 r59 02 的 7.708s。
- 结论：terminal skip 会减少部分周期性尝试，但没有减少主耗时，且对 01 引入额外 coarse/fine 波动；不应保留为代码开关或默认路径。后续应继续分析 02 的 102 后为什么无法重新获得有效 overlap/pose，而不是继续增加降频门限。

## R64 long-lost lightweight legacy ICP 抑制

- 目的：验证 r59/r63 证明的 long-lost lightweight 阶段无效 legacy ICP fallback 是否可以在请求级抑制，而不影响第一次完整 recovery escalation 与正常 tracking。
- 实现：
  - `AlignmentRequest::suppressLegacyIcpReferenceAlignment`
  - `BasicTrackingPipelineOptions::suppressLegacyIcpInLostRecoveryLightweightReacquisition=true`
  - `BasicTrackingPipelineRuntimeSummary::lostRecoveryLightweightLegacyIcpSuppressedCount`
- focused 02 结果：
  - 输出：`dist/tracking-v3-r64-lost-lightweight-suppress-legacy-icp-no-mesh/bareEquip02_lower/000_300`
  - V3 source-neutral `5.655s`，same-run legacy no-feed `6.440s`，ratio `0.878x`。
  - V3 pipeline `5.536s`，较 r59 `7.567s` 下降约 `2.031s`。
  - `lostRecoveryLightweightLegacyIcpSuppressed=76`。
  - legacy ICP 从 r59 的大量无效尾段尝试降到 `candidate=22 / used=4 / failed=18 / sec=0.341`。
  - V3 valid `101/301`，有效区间仍为 `0..100`，因此这是降耗成功，不是恢复成功。
- control 04 结果：
  - 输出：`dist/tracking-v3-r64-lost-lightweight-suppress-legacy-icp-control-no-mesh/bareEquip04_upper/000_300`
  - V3 source-neutral `8.128s`，legacy no-feed `7.404s`，ratio `1.098x`。
  - V3 valid `269/301`，legacy `277/301`。
  - `lostRecoveryLightweightLegacyIcpSuppressed=34`。
- 结论：
  - r64 应保留为结构性无效 fallback 抑制；它把 02 从 r59 `1.265x` 降到 same-run `0.878x`，即使按 r53 legacy `6.094s` 作分母也约 `0.928x`。
  - 不应把 r64 描述为 02 的完整替代成功，因为 02 的 missing tail 没有恢复。
  - 下一步必须分析 lost anchor 后 reference/motion prior 为什么不能重新抓回，而不是继续用 legacy ICP 或 ReLOC 尝试次数堆成本。

## R65 ReLOC missing surface-map skip 失败撤回

- 发现：r64 02 在 101 后的 ReLOC 日志反复 `stage=input status=-2`，因为当前 service-backed pipeline 没有给 `LegacyFeatureReLOCAdapter` 传 mesh-capable `SurfaceMap`。
- 尝试：给 ReLOC adapter 增加 surface-map 能力声明，并在缺少 surface map 时跳过 ReLOC。
- 结果：不提速，反而变慢。
  - 02：r65 source-neutral `6.286s`，慢于 r64 `5.655s`；valid 仍 `101/301`。
  - 04：r65 source-neutral `14.300s`，慢于 r64 `8.128s`。
- 结论：ReLOC 空输入是诊断噪声，不是耗时主因。该代码改动已撤回；后续如需修 ReLOC，应给它真实 recovery map，而不是跳过。

## R66 skip-primary lightweight reacquisition 失败撤回

- 目的：验证 long-lost lightweight reacquisition 阶段能否跳过 primary reference / primary coarse / primary fine，只保留 cadence recovery retry。
- 结果：明确负收益，已撤回代码。
  - 02：r66 source-neutral `34.790s`，慢于 r64 `5.655s`；pipeline `34.604s`，慢于 r64 `5.536s`；valid 仍 `101/301`。
  - 04：r66 source-neutral `16.871s`，慢于 r64 `8.128s`；pipeline `16.676s`，慢于 r64 `8.010s`；valid 仍 `269/301`。
- 根因：r66 破坏了 r64 的降频机制。r64 是 `allowed=38 / skipped=159`；r66 变成 `allowed=197 / skipped=0`，把 long-lost tail 放大成近乎每帧强制 particle/tsdf retry。
- 结论：不要继续“跳过 primary 后强制 recovery retry”这条线。r64 的 request 级 legacy ICP 抑制保留；真正的下一步应是补 recovery map/reference 状态，而不是增加 retry 次数或改 stride。

## R67/R68 ReLOC mesh-service 分支结论

- R67 尝试给 `LegacyFeatureReLOCAdapter` 传 `TrackingReferenceMapService`，缺 `surfaceMap_` 时用 `extractFinalMesh()` 补 ReLOC map mesh。
- 该分支明确失败：
  - `bareEquip02_lower 000_300` V3 `returnCode=3221225477`，无 V3 CSV / timing summary。
  - `bareEquip04_upper 000_300` V3 同样 `returnCode=3221225477`。
  - 两组 legacy same-run 正常结束，故问题限定在 V3 r67 的 ReLOC map 输入改动。
- 已撤回 R67：
  - 删除 `ReLOCRequest::trackingMapService`。
  - 删除 `LegacyFeatureReLOCAdapter` 的 `TrackingReferenceMapService` 依赖和 `extractFinalMesh()` fallback。
  - 删除 pipeline 的 `relocRequest.trackingMapService` 赋值。
- R68 post-revert 复测：
  - 输出：`dist/tracking-v3-r68-post-r67-revert-keychecks-no-mesh`
  - 02：V3 source-neutral `5.729s`，legacy no-feed `6.434s`，ratio `0.891x`，V3 valid `101/301`。
  - 04：V3 source-neutral `8.723s`，legacy no-feed `7.030s`，ratio `1.241x`，V3 valid `291/301`。
- 结论：
  - r64 仍是当前保留降耗边界。
  - 不要把 `extractFinalMesh()` 放回 ReLOC / recovery hot path；真实修复必须是独立 recovery map snapshot 或 cached mesh-capable map，而不是 final mesh 输出层复用。
  - 后续速度优化应回到 fine-attempt 去重和 long-lost state/recovery reference 设计，而不是继续 ReLOC 输入临时桥接。

## R69-R71 accepted-prior-hypothesis 负例

- 依据：r68 04 的 pose CSV 有 `79` 条 extra fine attempt，其中 alternate-prior hypothesis `38` 条，真正成为最终结果的只有 `7` 条。
- R69 只关 `arbitrateAcceptedUngroundedReference=false`：没有真正减少 fine 重复，04 fineCalls 仍 `382`。
- R70/R71 临时代码进一步收窄 alternate-prior hypothesis 后仍失败：
  - R71 02：source-neutral `6.021s`，慢于 r68 `5.729s`；V3 valid 从 `101/301` 降为 `99/301`。
  - R71 04：source-neutral `8.761s`，基本等于/略慢于 r68 `8.723s`；extra attempts 仍 `78`。
- 代码已撤回。不要继续在 accepted-ungrounded arbitration 上消耗；下一步应查 04 上 `particlePriorRetryAttempted=53`、`particlePriorRetryAccepted=0` 的结构性浪费，以及 pending recovery confirmation 为何在完整行上反复补 fine 但不产生净收益。
