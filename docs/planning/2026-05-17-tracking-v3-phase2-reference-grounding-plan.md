# Tracking V3 Phase 2-0 Reference Grounding Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use `superpowers:subagent-driven-development` or `superpowers:executing-plans` only when this plan moves from planning into implementation. For Phase 2-0, keep planning and diagnostics under `docs/planning/`, list intended file changes before edits, and update `docs/planning/progress.md` after each stage.

**Goal:** 将 Tracking V3 第二阶段前置工作收束到 reference / pose 链路回正，先定位并修正 reference grounding 语义，再评估是否允许 TSDF raycast reference 受控采用。

**Architecture:** Phase 2-0 不重开 Tracking V3 总体架构。继续保持 public API 语义稳定，V3 core 仍以 `SurfaceFrame` / `SurfaceMap` / pipeline / adapter 边界为中心；旧 `PointImage` / `RangeImage` / raycast 只能留在 legacy adapter 或 backend 内部。

**Tech Stack:** C++17、CMake、MSVC、现有 `SlamSample` smoke 入口、现有 V3 CSV 诊断、`LegacyOctreeTsdfBackend`、固定输出目录 `dist/tracking-v3-smoke40/current_v3` 与 `dist/tracking-v3-smoke40/legacy_compare`。

---

## 1. Phase 2-0 目标

Phase 2-0 的目标不是继续堆 registration 候选，也不是直接把 `adoptTsdfRaycastReference` 打开后看结果，而是先把 reference grounding 的语义、证据和修正顺序写清楚：

- 对齐 `TrackingV3ReferenceDiagnostics.csv`、`TrackingV3PoseDiagnostics.csv`、`PoseComparison_30_70.csv`，找出 V3 pose 从 legacy accepted pose 分叉的起点和附近 reference 决策。
- 确认 TSDF raycast 的 guide / search-window 语义是否被 V3 正确继承：guide 应约束 ray marching 搜索窗口，而不是替代 TSDF reference 点集。
- 校正 TSDF raycast reference 的 valid hard gate、quality 口径和 point-map 对比口径，让诊断先可信。
- 在默认不全局采用 TSDF raycast reference 的前提下，只做受控实验，观察 pose path、reference source、fusion eligibility、TSDF mesh 和肉眼连续性是否同步改善。

## 2. 第一阶段收口结论

第一阶段边界已经在 Stage 127 收尾完成，严格范围是“骨架替换 + 诊断统一 + 最小可跑逐帧闭环”，不是让 `current_v3` 肉眼连续融合最终达标。

第一阶段已完成：

- public API 语义保持稳定。
- Tracking V3 pipeline / session / facade / lifecycle / history / metrics / scheduler 边界已落地。
- `TrackingStatusCode` / `TrackingResult<T>` / 旧返回码 adapter / `TrackingLogSchema.md` 已落地。
- CPU / CUDA backend、FrameResidency、ComputeContext、GpuResourceManager、DeviceFrameCache 占位已落地。
- ReLOC 仅通过 adapter 边界接入，内部冻结。
- `LegacyOctreeTsdfBackend` 已把旧 Octree / TSDF 包在 V3 map backend 内，旧 `PointImage` / `RangeImage` 未进入 V3 core。
- 真实数据 smoke 已能走 V3 runtime、history、scheduler、TSDF backend 和离线诊断。

留到第二阶段前置的问题：

- `30..70 step=2` 固定段中 V3 能跑通 runtime/history/scheduler/TSDF backend，但 `current_v3` 肉眼仍明显没有连续融合。
- V3 accepted=21，fusion eligible=18，refined path 约 `50.394mm`；legacy fixed-dir accepted pose 约 19 帧，logged path 约 `26~28mm`。
- `TrackingV3ReferenceDiagnostics.csv` 显示最终 reference 仍主要是 `guideFrame=6 / pointMap=15`。
- TSDF raycast candidate=12，但 adopted=0；未采用原因包括 `qualityRejected=4`、`pointMapBetter=5`、`adoptionDisabled=2`、`candidateFailed=1`。
- 当前主问题应表述为 reference / pose 链路未 grounding，不再归入第一阶段骨架未完成。

## 3. Phase 2-0 边界和禁止事项

必须遵守：

- 不把 `PointImage` / `RangeImage` 推回 V3 core；它们只能在 legacy adapter / backend 内部出现。
- 不修改 ReLOC 内部；本阶段只允许 reference / pose / diagnostics / adapter 边界相关改动。
- 不默认重跑 `legacy_compare`。除非数据段、legacy 代码、配置或对比口径变化，否则固定目录里的 legacy 结果就是当前参考答案。
- 不引入新的 ICP / GICP / registration 候选碰运气。
- 不盲目打开 `adoptTsdfRaycastReference` 作为默认行为。
- 不创建新的 stage/datetime 输出目录；后续 smoke 复用固定输出目录并在运行前清空目标输出。
- 不把“让 `current_v3` 肉眼连续融合通过”塞回第一阶段验收。

允许做：

- 只读分析现有 CSV / log / PLY 指标。
- 为定位 pose 分叉补充必要的 CSV 字段，但改动前必须列出文件清单。
- 在 `LegacyOctreeTsdfBackend` 或独立 adapter 内检查和修正 TSDF raycast reference 语义。
- 做 V3 only 受控实验，复用 legacy reference 结果做对照。

## 4. 固定输出目录和复用规则

固定输出目录：

- V3: `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`
- legacy reference: `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`

复用规则：

- `legacy_compare` 只作为同段参考答案复用。
- 只有以下任一条件变化时才刷新 legacy：数据段变化、legacy 代码变化、运行配置变化、对比口径或导出字段变化。
- 普通 V3 reference / pose 诊断增强不触发 legacy rerun。
- V3 rerun 只清空并复用 `current_v3`，保持输出路径稳定，避免生成 artifact 污染和结果口径漂移。

## 5. 验收标准

Stage 128 文档验收：

- 本文件存在于 `docs/planning/2026-05-17-tracking-v3-phase2-reference-grounding-plan.md`。
- `docs/planning/progress.md` 记录 Stage 128 执行、已读文件、git 状态和不改 C++ 算法代码的边界。
- `docs/planning/task_plan.md` 将 Stage 128 从 `pending` 更新为 `complete`。
- 文档级校验至少运行 `git diff --check`。

Phase 2-0 整体验收：

- 能逐帧说明 V3 pose 相对 legacy accepted pose 的分叉起点，并绑定当帧及邻近帧 reference 选择、quality、fusion eligibility。
- 能说明 TSDF raycast guide/search-window 语义是否正确：guide 是 ray marching 搜索窗口约束，不是最终 reference 点集。
- TSDF raycast reference 的 valid hard gate、quality 指标、point-map 对比指标有清晰口径，且能解释 `qualityRejected / pointMapBetter / adoptionDisabled / candidateFailed`。
- V3 only 受控实验在不刷新 legacy 的前提下，至少同时改善 pose path、reference source 分布、fusion eligibility、TSDF mesh 指标和肉眼连续性，才允许讨论默认 adoption。

## 6. 后续阶段拆分

### Stage 129: Pose / Reference CSV 对齐

**Files:**

- Read: `dist/tracking-v3-smoke40/current_v3/TrackingV3ReferenceDiagnostics.csv`
- Read: `dist/tracking-v3-smoke40/current_v3/TrackingV3PoseDiagnostics.csv`
- Read: `dist/tracking-v3-smoke40/current_v3/PoseComparison_30_70.csv`
- Modify only if needed: `docs/planning/findings.md`
- Modify: `docs/planning/progress.md`

- [ ] 逐帧合并 reference、pose、comparison 三类 CSV。
- [ ] 标出 V3 refined path 开始明显偏离 legacy accepted path 的首帧。
- [ ] 对该帧前后 3-5 帧记录 selected reference、TSDF raycast decision、point-map quality、guide quality、fusion eligibility。
- [ ] 只写诊断结论，不改主链路。

### Stage 130: TSDF Raycast Guide 语义检查

**Files:**

- Read: `src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`
- Read: `src/TrackingV3/Map/TrackingFusionSurfaceMap.h`
- Read: `src/Core/TeethSlam.cpp`
- Read: TSDF / raycast backend implementation files found by `rg "raycast_teeth|projectGuid|guildDis|buildReference"`
- Modify only if needed: `docs/planning/findings.md`
- Modify: `docs/planning/progress.md`

- [ ] 确认 V3 传给 TSDF raycast 的 guide 输入来自哪一类 frame/context。
- [ ] 对照旧链路确认 `_projectGuid` 等价物是否只是每像素深度 search window。
- [ ] 写清楚当前 V3 是否把 guide 错当 reference 点集。
- [ ] 不改 ReLOC，不新增 registration 候选。

### Stage 131: TSDF Raycast Reference Gate 修正

**Files:**

- Modify only after a separate file-list notice: likely `src/TrackingV3/Map/TrackingFusionSurfaceMap.*` and/or `LegacyOctreeTsdfBackend` implementation files.
- Modify: `SlamSample/SlamSample.cpp` only if CSV / summary fields need同步。
- Modify: `docs/planning/TrackingLogSchema.md` only if fields change.
- Modify: `docs/planning/progress.md`

- [ ] 将 reference valid hard gate 从可选质量项提升为 TSDF raycast 是否可用的前置条件。
- [ ] 让 quality / overlap 与 point-map fallback 使用可比口径，避免 raw point-map 因点数优势无意义胜出。
- [ ] 保持默认不全局启用 TSDF raycast adoption。
- [ ] 加受控实验开关或配置，使实验路径和默认路径可区分。

### Stage 132: V3 Only 受控验收

**Files:**

- Run output: `dist/tracking-v3-smoke40/current_v3`
- Reuse output: `dist/tracking-v3-smoke40/legacy_compare`
- Modify: `docs/planning/findings.md`
- Modify: `docs/planning/progress.md`
- Modify: `docs/planning/task_plan.md` when Stage 132 completes.

- [ ] 清空并复用 `current_v3`，不刷新 `legacy_compare`。
- [ ] 运行 V3 only smoke，收集 runtime summary、reference summary、pose CSV、reference CSV、TSDF mesh 指标。
- [ ] 与固定 legacy reference 对比 pose path、mesh PCA / faces、fusion eligibility 和肉眼连续性。
- [ ] 只有多项指标同时改善时，才进入默认 adoption 讨论。

### Stage 133: 原始链路闭环复盘

**Files:**

- Read: `src/Core/TeethSlam.cpp`
- Read: `src/Fusion/FusionAttach.hpp`
- Read: `src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`
- Read: `src/TrackingV3/Map/TrackingFusionSurfaceMap.h`
- Read: `src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp`
- Read: `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- Modify only if needed: `docs/planning/findings.md`
- Modify: `docs/planning/progress.md`
- Modify: `docs/planning/task_plan.md`

- [ ] 复盘 legacy 的 `referFrame -> projectGuid -> next raycast` feedback loop，确认 guide 的真实语义是 ray marching search window。
- [ ] 确认 tracking accept 与 TSDF fusion admission 在旧链路里本来就是分离语义。
- [ ] 对照 V3 现状指出缺环：`lastAcceptedFrame` / point-map fallback 取代了 raycast history feedback。
- [ ] 只输出闭环差距，不新增 registration 候选。

### Stage 134: Raycast Feedback Loop Recovery

**Files:**

- Likely: `src/TrackingV3/Map/LegacyOctreeTsdfBackend.*`
- Likely: `src/TrackingV3/Map/TrackingFusionSurfaceMap.*`
- Likely: `src/TrackingV3/Reference/ReferenceTypes.h`
- Likely: `SlamSample/SlamSample.cpp`
- Modify: `docs/planning/findings.md`
- Modify: `docs/planning/progress.md`
- Modify: `docs/planning/task_plan.md`

- [ ] 引入显式 raycast-reference history / guide-window state，而不是继续让 raw accepted frame 冒充 raycast history。
- [ ] 让 TSDF raycast 与 point-map / guide 的比较口径可比，不再用 raw point-map 累计点数压制 raycast。
- [ ] 保持默认 adoption 关闭，仅做受控 smoke。
