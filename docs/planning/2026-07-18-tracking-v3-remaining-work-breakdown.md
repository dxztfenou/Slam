# Tracking V3 剩余工作拆解与执行队列

日期：2026-07-18

本文是 Tracking V3 架构主干重构剩余工作的控制清单。后续实现必须从本文队列出发；如果计划变化，先改本文，再改代码。本文取代对话中的零散“下一小步”记录，但不取代 `2026-07-13` 架构复审文档的六阶段方案。

## 0. 本轮对话的原始目标复核

本对话最初要做的不是局部 helper 拆分，也不是围绕某个 RT 结果继续调参；目标是按 `2026-07-13` 架构复审提出的六阶段方案，替换 Tracking V3 的内部主干所有权：

1. `TrackingV3Runtime` / `TrackingSession` 成为真实且唯一的运行时所有者。
2. `SlamInterface` 以 RAII 方式直接拥有 V3 runtime，删除全局 `SlamInterface*` 状态表和重复 lifecycle bool。
3. `SlamSample` 与 `SlamInterface` 共用 `TrackingV3ConfigLoader` 和 `TrackingV3SessionFactory`。
4. `FrameHandle` / `FrameStorage` 统一逐帧 immutable 所有权；输入最多复制一次；删除多处 `retainSurfaceFrame` 深拷贝。
5. 建立唯一 `AcceptedFrameStore`，由 commit ordinal 驱动 tracking、recovery、output、motion-history projections。
6. critical projection 完成后才能对外发布 accepted；失败进入 `Degraded` 并允许重放，不能暴露半提交状态。
7. 用 `TrackingModeStateMachine + AttemptPlanner + AttemptExecutor + CandidateSelector` 替换 `BasicTrackingPipeline::process()` 的生产 workflow 所有权。
8. 拆除 `PriorPoseFineAligner`、`SequentialSurfacePoseProvider`、`LegacyFeatureReLOCAdapter` 内部不属于自身的候选仲裁职责。
9. 让真实 CUDA resident map backend 接入 typed projection/backend contract，删除 `CudaTsdfSurfaceState*` 旁路。

当前偏离点也必须明确：近期工作虽然做了若干 workflow ownership 切片，但过多停留在“从 `process()` 里迁移局部代码”和反复验证，缺少按九个原始目标逐项收敛的全局队列。后续以本文队列纠偏。

## 1. 不可违反的执行规则

- 每个有意义的代码步骤之前，先更新 `docs/planning/progress.md`，写清本次目标切片、非目标和预期退出边界。
- 如果当前源码状态不清楚，先看相关 diff；不得凭对话记忆继续改代码。
- 不新增阈值试错、数据集特例 gate、phase-era `enable/adopt/suppress/probe` 开关或产品环境变量逻辑。
- 不把 `PointImage` / `RangeImage` 放回 V3 core；它们只能存在于 legacy adapter/backend 内部。
- ReLOC internals 冻结；允许调整的只有 adapter facts、trigger workflow、result integration 和 logging。
- ownership-only 重构不跑完整 V3/legacy 行为矩阵。
- 每完成一个可编译 C++ 切面，运行：
  `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
- 只有当切片触及 contract surface 时，才运行对应 contract tests；不要把“再验证一次”当成主要工作。
- 不 commit，除非用户明确要求。
- 只看本仓库和内置 `SlamSample`；不看下游项目。
- 保留现有 dirty worktree，不回退非本任务修改。

## 2. 当前立即阻塞项：事务 accounting 迁移未闭环

最新被打断的实现尝试把 accepted-frame transaction accounting 从 `BasicTrackingPipeline::process(...)` 迁移到 `AcceptedFrameTransactionWorkflow`。这个切片尚未完成复核；在它闭环之前，不允许开始新的 feature/refactor 工作。

必须只检查这些文件：

- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.h`
- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.cpp`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.h`
- `CMakeLists.txt`

处理顺序：

1. 判断当前 partial migration 是否自洽。
2. 如果自洽，完成这个 exact slice；如果不自洽，只回退该未完成切片，不碰其他 dirty work。
3. 构建 `SlamSample`。
4. 如果构建通过，运行一次 `TrackingV3ContractTest` target 和 executable。
5. 把结果写入 `docs/planning/progress.md`。

退出边界：

- `AcceptedFrameTransactionWorkflow` 拥有 transaction accounting：retained snapshot 计数/耗时、map/update 计数/耗时、state commit 耗时、accepted-state advance 产生的 motion-prior stage statuses、primary-coarse accepted bucket counters。
- `BasicTrackingPipeline::process()` 只保留 transaction request 构造和 publication 所需的 transaction result facts。
- 不改变 commit 决策、critical projection barrier、degraded replay、scheduler/publication 调用顺序。

## 3. Phase 1 收口：Runtime / Session / Config / Frame Ownership

目标：证明 `TrackingV3Runtime` / `TrackingSession` 是真实唯一运行时所有者，`SlamInterface` 只是 RAII public API shell。

剩余任务：

1. 源码审计 `SlamInterface.cpp` 的 runtime 内部访问。
   - 要求：没有 `_trackingV3Runtime->mutex`、`facade`、`session` 或 component graph 直接访问。
2. 审计 lifecycle 重复状态。
   - 要求：生命周期真相只存在于 runtime/session state machine，不存在 interface mirror bool。
3. 审计 `SlamSample` 和 `SlamInterface` 的配置装配。
   - 要求：二者共用 `TrackingV3ConfigLoader` 和 `TrackingV3SessionFactory`；没有第二套生产 JSON decoder。
4. 审计 frame input ownership。
   - 要求：host input 最多复制一次进入 runtime-owned immutable `FrameStorage` / `FrameHandle`；生产路径没有 `retainSurfaceFrame` 深拷贝 fallback。
5. 删除或隔离任何仍在 production composition 中的 Null graph 组件。
6. 补齐或确认 contract coverage：
   - lifecycle semantics
   - config parity
   - frame lifetime
   - public API semantics

退出边界：

- `SlamInterface` public API 真实语义兼容，不引入成功 no-op。
- runtime/session 拥有 state、lifecycle、frame payload 和 output snapshots。
- `SlamSample` 与 `SlamInterface` 的生产 V3 装配路径一致。

## 4. Phase 2 收口：AcceptedFrameStore / Projection Barrier

目标：`AcceptedFrameStore` 是唯一 accepted-frame truth，commit ordinal 驱动所有 projections。

剩余任务：

1. 审计所有 accepted-frame publication path。
   - 要求：critical projections 成功后才对外可见。
2. 审计 `AcceptedFrameCommitCoordinator::commitOwned(...)`。
   - 要求：它是生产 accepted-frame transaction boundary。
3. 审计 tracking / recovery / output / motion-history projection cursors。
   - 要求：全部按 accepted-store ordinal 推进，而不是 ad-hoc frame id 或 side journal。
4. 审计 degraded replay。
   - 要求：critical projection failure 产生 degraded unpublished record；显式 replay 成功后才可见。
5. 删除剩余旧 journal/cache ownership：
   - reference-service final mesh journal
   - native recovery surface-map cache ownership
   - duplicate accepted-frame history path
6. 补齐或确认 contract coverage：
   - projection failure -> degraded unpublished record
   - replay -> externally visible accepted record
   - projection cursor ordinal ordering
   - output/recovery/motion-history projections consume store records

退出边界：

- tracking、recovery、output、motion history 不可能看到半提交 accepted frame。

## 5. Phase 3 完成：替换 `BasicTrackingPipeline::process()` 的所有权

目标：`BasicTrackingPipeline::process()` 不再是隐藏的生产 owner；生产 workflow 由 `TrackingModeStateMachine`、`AttemptPlanner`、`AttemptExecutor`、`CandidateSelector` 等显式组件拥有。

### 3A. 先稳定当前 transaction 切片

1. 解决当前 partial transaction-accounting migration。
2. 确认 `AcceptedFrameTransactionWorkflow` 拥有 transaction accounting。
3. 确认 `process()` 只保留 transaction request 和 publication 所需 facts。
4. 构建并运行直接相关 contracts。

### 3B. 迁移 scheduler 与 rejected-state transitions

1. accepted/rejected scheduler event construction 归入 `TrackingFrameSchedulerWorkflow`。
2. rejected-frame state transition 归入 workflow owner：
   - `recordRejectedFrame`
   - `abandonPendingRecovery`
3. 保持 accepted/rejected 决策、risk reasons 和 stage-status 顺序不变。
4. 运行相关 pipeline/recovery contracts。

### 3C. 迁移 final outcome assembly

1. 用前序 workflows 产出的 workflow-result object 替代 `process()` 内的大型 `TrackingFinalFramePublicationInput` 构造。
2. `TrackingFramePublicationWorkflow` 是唯一 frame summary / publish-record / stage-log publisher。
3. publication 必须保持在 commit/projection barrier 之后。
4. 运行 metrics/publish/pipeline contracts。

### 3D. 迁移 post-selected-attempt facts

把下列 facts 从 `process()` 中移出：

- reference facts
- coarse facts
- initializer facts
- alignment facts
- validation facts
- retry telemetry

要求：

- 保留 `TrackingFrameSummary` 当前需要的字段。
- 不改变 selection policy。
- 不引入新阈值或本地数据集规则。

### 3E. 完成 attempt orchestration 替换

1. `TrackingModeStateMachine` 拥有 mode transitions：
   - bootstrap
   - continuous
   - pending recovery confirmation
   - lost recovery
2. `AttemptPlanner` 拥有 attempt sequence generation。
3. `AttemptExecutor` 只拥有 per-attempt materialization。
4. `CandidateSelector` 是唯一 final candidate selector。
5. 删除 `process()` 中编码 workflow policy 的 local lambdas。
6. 将 `BasicTrackingPipeline::process()` 缩成薄 orchestrator，或替换为新的 workflow entry point。

退出边界：

- `process()` 不再包含 candidate policy、ReLOC trigger policy、accepted transaction policy、publication policy 或 recovery-mode policy。

## 6. Phase 4 完成：Adapter Arbitration Boundary

目标：算法 adapters 只返回 candidate facts；workflow-level selection 拥有仲裁。

剩余任务：

1. `SequentialSurfacePoseProvider`
   - 返回显式 motion-prior candidates。
   - 不在内部选择最终 workflow owner。
   - 必要时保留 legacy-particle fallback 为 candidate fact。
2. `PriorPoseFineAligner`
   - 返回所有 fine-alignment candidate facts 和 typed sources。
   - 移除属于 `CandidateSelector` 的内部最终仲裁。
   - legacy ICP / ordered ICP / PCL GICP 行为保留在 candidate facts 后面。
3. `LegacyFeatureReLOCAdapter`
   - ReLOC internals 冻结。
   - 只发布 feature/coarse/fine candidate facts。
   - 由 `ReLOCRecoveryWorkflow` / `CandidateSelector` 推导 accepted ReLOC outcome。
4. 更新 diagnostics，明确区分 final committed pose history 和 per-attempt pose diagnostics。
5. 补齐或确认 contract coverage：
   - adapter 在适用场景返回多个 candidates。
   - wrapper failure 不隐藏可用 candidate。
   - workflow selector 拥有 winner。
   - ReLOC adapter facts 不直接 publish accepted state。

退出边界：

- 没有 adapter 内部执行 workflow-level candidate arbitration。

## 7. Phase 5 完成：Typed Map Projections / CUDA Resident Backend

目标：真实 CUDA resident map backend 通过 typed projection/backend contract 接入；`CudaTsdfSurfaceState*` 不再是生产旁路。

剩余任务：

1. 定义或补齐 `TrackingResidentMapBackend` contract：
   - accepted-frame integration
   - tracking reference query
   - guide/reference projection
   - output fusion projection
   - residency metadata
   - CPU fallback boundary
2. 生产 tracking reference service 接入 typed backend contract。
3. CUDA resident TSDF/raycast 实现移到 typed backend 后面。
4. 删除生产 call path 对 `CudaTsdfSurfaceState*` 的直接 side-channel access。
5. CPU fallback 作为 backend implementation，而不是另一条 product logic path。
6. backend projections 保持 `FrameHandle` / `FrameStorage` identity。
7. 补齐或确认 contract coverage：
   - backend selection
   - CPU fallback
   - resident map update/query
   - output projection
   - no direct `CudaTsdfSurfaceState` bypass

退出边界：

- tracking/map/output 路径只消费 typed backend contracts，不直接消费 CUDA internals。

## 8. Phase 6 完成：Observability / Contracts / Final Audit

目标：证明架构闭环，而不是只证明能编译。

剩余任务：

1. Observability cleanup
   - logs 结构化、低噪声。
   - 更新 `TrackingLogSchema.md`。
   - 区分 attempt diagnostics 和 committed-pose history。
2. Contract consolidation
   - lifecycle
   - public API semantics
   - config parity
   - frame lifetime
   - accepted-frame store/projection barrier
   - workflow ownership
   - adapter arbitration
   - resident backend contract
3. Static source audits
   - V3 core 无 `PointImage` / `RangeImage`。
   - 无 global `SlamInterface*` registry。
   - 无重复 lifecycle bool。
   - 无 Null production graph。
   - 本轮 campaign 未新增 phase-era feature switches。
4. Build gates
   - `SlamSample`
   - `TrackingV3ContractTest`
   - `SlamInterfacePublicApiContract`
5. 只有 tracking/map 行为变化时才做行为验证：
   - 使用 repo-local `SlamSample`。
   - 使用 `slam-refactor-rt-arbitration-analysis` 工作流。
   - 使用 source-neutral/no-feed timing。
   - 性能跑前先确认机器负载。
   - 同数据 V3/legacy 对照。
   - mesh 视觉质量优先于严格相邻 RT 单项判定。

退出边界：

- Phase 1-5 均有源码证据。
- contracts 覆盖 ownership 和 public API semantics。
- 行为验证只用于真正影响 tracking/map 输出的改动。

## 9. 明确非目标

- 不调参数追局部 RT parity。
- 不新增数据集特例阈值。
- 不把 `PointImage` / `RangeImage` 作为 V3 core 类型。
- 不看下游项目。
- 不 commit。
- 不把大范围验证当成架构进展。
- 迁移完成后不长期保留新旧两套生产路径。
- 不为了贴近 legacy 的局部 RT 数值添加特殊规则。

## 10. 推荐后续执行顺序

1. 先闭环当前 transaction-accounting 切片；只完成或只回退这一个未完成切片。
2. 按 Phase 3 顺序继续：
   - transaction accounting
   - scheduler/rejected-state transitions
   - final outcome assembly
   - post-selected-attempt fact ownership
   - attempt orchestration replacement
3. 回头重审 Phase 1 / Phase 2 的收口证据。
4. 执行 Phase 4 adapter arbitration cleanup。
5. 执行 Phase 5 typed CUDA resident backend cleanup。
6. 执行 Phase 6 observability/contracts/final audit。

## 11. 每步落盘模板

每次开始代码步骤前，在 `docs/planning/progress.md` 写入：

```markdown
## YYYY-MM-DD 队列项：<Phase / 子项>

目标：
- ...

非目标：
- 不改阈值 / 不跑完整矩阵 / 不动 ReLOC internals / ...

将触碰文件：
- ...

退出边界：
- ...
```

每次完成后追加：

```markdown
结果：
- 修改了 ...
- 保留了 ...

验证：
- <命令> -> <结果>

未完成项：
- ...
```
