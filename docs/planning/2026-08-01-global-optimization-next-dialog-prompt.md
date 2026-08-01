# 新对话提示词：Tracking V3 全局优化继续实施

你正在继续 `D:\code\slam-refactor` 中 Tracking V3 的全局优化工作。请把下面内容当作当前任务边界和上下文，先读取指定文档与当前工作区，再开始任何代码修改。不要从旧计划的历史阶段重新发散。

## 当前目标

围绕 GO-4 长路径方案，把已经完成的 shadow pose graph 诊断能力推进到可实施的后续阶段。近期目标不是立刻发布 optimized mesh，而是先修复最新数据上的前端 graph-visible world pose 可达性，建立可解释的 surface revisit loop edge，再完成 SE(3) validation，最后才进入 versioned diagnostic refusion。

## 必读文档

1. `docs/planning/2026-07-29-go4-new-data-validation-runbook.md`：当前主 runbook，包含 2026-08-01 可实施性审计、G0-G3 gate、LP1-LP6 长路径和执行命令。
2. `docs/planning/2026-07-31-go4-mvp-shadow-version-closeout-and-next-plan.md`：GO-4 MVP shadow version 收尾和当前实现边界。
3. `docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md`：原始全局优化方案和 loop closure / pose graph 设计原则。
4. `docs/planning/task_plan.md`：当前阶段状态。
5. `docs/planning/progress.md`：最近实验、失败原因、运行产物和验证证据。
6. `docs/planning/findings.md`：活动发现和历史结论。

## 当前已确认事实

- 最新优先数据：`D:\Data\output2607301352_castModel_01\Upper`。
- 同配置 smoke 两次稳定为 `34/121` visible world poses；missing source 为 `5;21;35;37-120`。
- `37-40` 局部缺口按用户决定暂缓单独修，但 `37-120` 长缺口仍是 LP1 和 GO-4A 的硬阻断。
- texture RT 在 source `35..45` 附近连续，数据本身不能解释为 source 37 后真实断跟踪。
- `ReferenceOnlyProvisional` 已不再写入 tracking/reference map；serial raycast 和 provisional 生命周期已有合同验证。
- 当前 shadow 能生成 `OptimizedPoseOverlay`、before/after RT delta 和 edge diagnostics，但不发布 optimized mesh。
- `InternalPoseGraph` 即使求解成功，当前仍以 `refusionGate=Se3BackendNotValidated`、`refusionReady=false` 收口；这不是可以绕过的成功态。
- `trackingV3.globalOptimization.mode` 已支持 JSON 配置：`off`、`batchEnd`、`continuous`、`continuousAndBatchEnd`；默认必须保持 `off`。

## 近期执行入口

优先完成 LP1.1 / LP1.2，不要直接进入 loop cue 或 refusion：

1. 读取并汇总以下归档 CSV 的 source `35..50`：
   - `dist/tracking-v3-smoke40/current_v3/TrackingV3PoseDiagnostics_latest_2607301352_0_120_provskip_r1.csv`
   - `dist/tracking-v3-smoke40/current_v3/TrackingV3PoseDiagnostics_latest_2607301352_0_120_provskip_r2.csv`
   - `dist/tracking-v3-smoke40/current_v3/TrackingV3ReferenceDiagnostics_latest_2607301352_0_120_provskip_r1.csv`
   - `dist/tracking-v3-smoke40/current_v3/TrackingV3WorldPoseDiagnostics_latest_2607301352_0_120_provskip_r1.csv`
2. 对每个 source 明确：normal accepted、pending recovery start、pending confirmed、abandoned pending、candidate invalid、reference insufficient、validator rejected。
3. 重点比较：`frameSummaryStatePromotionDeferred`、`currentFrameConfirmsPendingRecovery`、`frameSummaryRecoveryNoWorkReasonName`、selected candidate status/pose-valid/source、reference valid count、reference overlap、residual、correspondenceCount。
4. 对照 legacy 同段日志，确认 legacy 是 raycast/reference frame + particle rough + normal ICP，还是实际 ReLOC。只借鉴算法原理，不搬回旧 worker/manager ownership。
5. 根因明确后只打开一个 code owner；最小修改后至少用最新数据复跑两次，再决定是否扩展到 `0..260`。

## Gate 规则

- G0：同一数据、同一 config、同一 input mode 两次复跑的 visible count、missing ranges、provisional-confirmed count 和 graph nodes 必须一致。
- G1：`graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`fallbackUsed=false`、`externalSolverInputReady=true`、used surface edge > 0、changed poses > 0，且 delta 不 excessive。
- G2：只有完成显式 SE(3) backend validation，日志/合同明确 `validationPassed`，并且 `refusionGate=Ready`，才能开始 versioned diagnostic refusion。
- G3：只有 diagnostic mesh 证明裂缝改善且无退化、版本隔离/回滚/DSSI Release 验证通过，才讨论产品 publish。

## 硬约束

- 不放宽 validator、ReLOC gate 或 GO/pose-graph 权重来制造覆盖率。
- 不把 ReLOC continuation 当成 loop closure；loop edge 必须有非相邻 surface overlap 和 ICP/几何验证。
- 不把 invalid fallback 或未确认 provisional pose 发布为 accepted / graph node。
- 不修改 ReLOC internals，不回写 `AcceptedFrameStore`、motion prior、live TSDF 或前端 tracking truth。
- 不在没有 usable surface revisit edge、没有稳定 graph-visible nodes 或 `Se3BackendNotValidated` 时生成/发布 optimized mesh。
- 不新建 GO-3V/GO-3W 字母阶段；按 runbook 的 LP1-LP6 和 G0-G3 推进。
- 每次 smoke 使用唯一 tag，并立即归档 CSV、overlay、edge diagnostics、stdout 和 runtime log，避免标准文件被覆盖。
- 代码修改前先更新 `docs/planning/progress.md`，写清 target、non-target、touched files、exit criteria；代码修改后运行最小相关 build/contract test。
- 不提交或推送，除非用户明确要求。

## 需要输出的工作方式

先给出当前读取到的事实和一个单 owner 的下一步，然后实施。每轮结束时报告：修改文件、验证命令、关键数据结果、当前 gate、是否仍 blocked。若根因不明确，继续做诊断，不要猜测性调阈值。
