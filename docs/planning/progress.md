# Tracking V3 进度

最近瘦身：2026-07-18

重新聚焦前的完整进度已归档：

- docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md

摘要归档：

- docs/planning/archive/2026-07-17-progress-refocus-summary.md
- docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md

本活跃文件应保持简短。详细实验日志放到 dated plan files 或 archive notes；
这里仅记录当前状态、已接受证据、已拒绝路径和下一步决策。

## 当前目标

继续 `2026-07-13` Tracking V3 架构主干替换。完成审计已经重新打开；
此前 Phase 1~6 或 stage complete 标签不是最终证明。

当前唯一剩余工作队列：

- docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md

## 当前架构发现

- `SlamInterface` 已 RAII 持有 V3 runtime 指针，且未发现全局
  `SlamInterface*` registry；但仍必须持续用源码证明 runtime/session 是唯一生产 owner。
- `TrackingSession` 持有 `pipeline_`、`AcceptedFrameStore` 和
  `AcceptedFrameCommitCoordinator`。
- `FrameHandle` / `FrameStorage` 与 `retainSurfaceFrame()` 已阻止 retained
  deep-copy fallback；retained frames 要求 owner-backed payload。
- `AcceptedFrameStore` 和 `AcceptedFrameCommitCoordinator` 已实现 critical
  projection barrier 与 degraded replay path。
- 最大确认缺口仍在 `BasicTrackingPipeline::process()`：它还保留生产 workflow
  编排碎片，必须继续按剩余队列移动真实 owner，而不是做局部 helper 拆分。
- Phase 4/5 仍为 audit-open：adapter arbitration 和 CUDA typed resident
  backend boundary 必须有源码证据。

## 2026-07-18 用户反馈后的硬复盘

用户指出：此前消耗了大量时间执行 Phase 1~6，但现在看不到明显架构改善。
这个判断成立，必须作为后续执行约束。

本次复盘结论：

- 不能再把“Phase 1~6 做过了”当作完成事实。
- 不能再把“又跑了一次 build/contract”当作主要产出。
- 不能再靠局部 helper/workflow 抽取制造进度感。
- 不能继续让 `BasicTrackingPipeline::process()` 以大函数或薄包装形式保留主干所有权。
- 后续每一步必须能回答：它移走了哪个真实 owner？删除了哪条重复生产路径？闭合了哪个 projection/backend/public API contract？

落盘结果：

- `docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md` 是后续唯一剩余工作队列。
- `docs/planning/task_plan.md` 只作为活跃计划入口和历史证据索引，不作为完成判断来源。
- 本文件已归档瘦身；旧长记录摘要见
  `docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md`。

## 当前硬停止点

先处理当前未闭环的 accepted-frame transaction-accounting 迁移。
在该切片稳定或精确回退前，不做新的 Phase 3/4/5 实现。

必须只检查这些文件：

- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.h`
- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.cpp`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.h`
- `CMakeLists.txt`

处理前必须先在本文件追加本次具体目标、非目标、触碰文件和退出边界。
