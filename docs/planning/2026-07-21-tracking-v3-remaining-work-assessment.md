# Tracking V3 架构规划对照与未完成事项评估

日期：2026-07-21

评估基线：

- HEAD：`afdaa4fb913c50ef0b9725dc54c838fa2131d753`
- 对照文档：
  - `docs/planning/2026-07-13-tracking-v3-r143-architecture-review-for-dage.md`
  - `docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`
- 只依据当前源码 owner、contract 和已提交行为证据；不以 Phase 标签、build 通过或类名存在
  作为完成依据。

## 1. 总结结论

Tracking V3 已经完成了大量主干替换，但还不能评价为“架构规划全部完成”。更准确的状态是：

1. **默认 GPU 与 tracking-core 效率目标已经完成。** 当前默认 GPU 12 行 mean `0.615x`、
   aggregate `0.600x`、`11/12 <=0.8x`，不再需要 CUDA 微优化或速度矩阵。
2. **runtime、accepted-store 和 workflow 的骨架已经从占位变成 production 代码。** 全局 V3
   registry 已删除，`SlamInterface` 直接拥有 `TrackingV3Runtime`；`TrackingSession` 已拥有
   pipeline 和 `AcceptedFrameStore`；显式 workflow 已接入生产 `process()`。
3. **最核心的 ownership 迁移仍未闭合。** component graph 仍由 `TrackingV3Runtime` 和
   `SlamSample` 分别手工组装；frame payload 仍依赖 raw tensor view、`ownerToken` 和多处
   `retainSurfaceFrame()`；pipeline/motion prior 仍保留 accepted/recovery 状态副本。
4. **算法 adapter 仍是聚合器。** `SequentialSurfacePoseProvider`、`PriorPoseFineAligner`、
   `LegacyFeatureReLOCAdapter` 仍拥有多算法组合或内部仲裁，尚未达到“adapter 只返回 facts，
   workflow selector 决策”。
5. **CUDA tracking reference 已通过 typed backend 接入，但整个 production pipeline 还不是
   typed GPU pipeline。** pipeline `ComputeContext` 仍声明 `HostOnly/Cpu`，frame storage 没有
   device residency owner，CUDA output fusion capability 仍为 false，final mesh 仍走 CPU legacy
   projection。
6. **7 月 18 日“封箱”应解释为当时 workflow 切片和 smoke 已封箱，不等于 7 月 13 日九个
   原始架构目标全部闭合。** 后续不新增 Phase 7，但必须继续完成已有 ownership 清单。

## 2. 已完成或已显著收敛的事项

### 2.1 Runtime public ownership

已完成：

- `SlamInterface` 通过 `std::unique_ptr<TrackingV3Runtime>` 直接拥有 V3 runtime。
- 7 月 13 日指出的 `gSlamInterfaceV3States` 和 `SlamInterfaceTrackingV3Session` 全局表/局部
  session 已从当前源码消失。
- `SlamInterface` 的 V3 public API 已通过 runtime 调用 start/pause/finish/stop/input/output。
- `TrackingV3ConfigLoader` 已同时用于 `SlamInterface` 和 `SlamSample`。

源码：

- `src/Interface/SlamInterface.h`
- `src/Interface/SlamInterface.cpp`
- `src/TrackingV3/Runtime/TrackingV3Runtime.*`
- `src/TrackingV3/Runtime/TrackingV3Config.*`

### 2.2 Session-owned pipeline 与 accepted store

已完成：

- `TrackingSession` 拥有 `std::unique_ptr<TrackingPipeline>`。
- `TrackingSession` 拥有唯一实例的 `AcceptedFrameStore` 和
  `AcceptedFrameCommitCoordinator`。
- `AcceptedFrameStore` 已有单调 `commitOrdinal`、Prepared/Committed/Degraded、tracking/
  motion/recovery/output projection cursor。
- `commitOwned()`、pending continuation、degraded replay 已进入 production contract。
- `RecoveryMapProjection` 和 `OutputFusionProjection` 已从 store 按 ordinal catch-up。

源码：

- `src/TrackingV3/TrackingSession.*`
- `src/TrackingV3/Commit/AcceptedFrameStore.*`
- `src/TrackingV3/Commit/AcceptedFrameCommitCoordinator.*`
- `src/TrackingV3/Commit/AcceptedFrameMapProjections.*`

### 2.3 Pipeline workflow 主干

已完成或显著收敛：

- `BasicTrackingPipeline::process()` 已从复审时约 2600 行降到当前文件总长 645 行。
- `TrackingModeStateMachine`、`AttemptPlanner`、`AttemptExecutor`、`CandidateSelector` 已进入
  production path。
- initial/recovery/ReLOC/transaction/post-commit/rejected/scheduler/publication 已有显式 workflow。
- accepted-frame transaction accounting 已迁移到 `AcceptedFrameTransactionWorkflow`。

源码：

- `src/TrackingV3/Pipeline/BasicTrackingPipeline.*`
- `src/TrackingV3/Workflow/*`

### 2.4 CUDA resident tracking reference 与默认 session contract

已完成：

- 新 build 默认 `SLAM_ENABLE_CUDA=ON`，CPU-only build 必须显式 OFF。
- 默认 JSON 启用 CUDA resident TSDF/reference，GPU 可用时 session 全程选择 GPU。
- CPU fallback 只允许在 session 启动阶段发生；GPU session 运行期 resident reference failure
  不再静默落 CPU。
- `TrackingResidentMapBackend` 已覆盖 accepted integration、tracking reference query、residency
  metadata 和 fallback capability。
- 当前默认 GPU tracking-core 已达到用户效率门槛。

源码与证据：

- `src/TrackingV3/Reference/TrackingResidentMapBackend.h`
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.*`
- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.*`
- `docs/planning/2026-07-21-tracking-v3-cuda-gpu-execution-summary.md`

### 2.5 Observability 与 contract 拆分

已完成或显著收敛：

- `TrackingLogSchema.md` 已存在，run-level、frame summary 和离线 diagnostics 有明确边界。
- product 默认使用 `StreamingTrackingMetricsSink` / `StreamingResultPublisher`；collecting sink
  主要用于诊断和测试。
- 原先单个约 9931 行的 `TrackingV3ContractTest.cpp` 已拆为多个 contract source；当前 main
  仅约 56 行。
- `SlamInterfacePublicApiContract` 已成为独立 executable target。

## 3. 当前完成度矩阵

| 原规划项 | 当前状态 | 当前事实 | 剩余退出边界 |
|---|---|---|---|
| Runtime 由 `SlamInterface` RAII 拥有 | **基本完成** | global registry 已删除，interface 持有 `unique_ptr<TrackingV3Runtime>` | 删除 V3/legacy 共用层残留的镜像状态歧义 |
| `TrackingSession` 是唯一 composition root | **部分完成** | session 拥有 pipeline/store；算法组件仍由 runtime/SlamSample 外部构造后注入 | component graph 只在统一 factory 构造一次 |
| lifecycle command effect | **未完成** | state machine 有状态；`finish()` 仍只记录 Finishing 后返回原状态 | runtime 实现 stop input、drain、flush/cancel、timeout effect |
| SlamSample/Interface 统一配置与装配 | **部分完成** | 共用 config loader/factory 名称；两边仍手工构造完整 graph | replay/product 只提供 source/sink，不重复拼算法对象 |
| immutable `FrameHandle` 单次 ownership | **部分完成** | `FrameHandle` 已进入 store；`SurfaceTensor` 仍为 external pointer view | typed host/device payload owner，输入最多复制一次 |
| 删除重复 retained frame copy | **未完成** | provider、map、transaction/post-commit 仍调用 `retainSurfaceFrame()` | accepted/prior/map 全部共享同一 immutable handle |
| `AcceptedFrameStore` 唯一 accepted truth | **部分完成** | store/ordinal/barrier 已有；mode state、prior 仍保存 accepted/anchor/frame 状态 | 删除平行 accepted history 和 frame caches |
| critical projection barrier/replay | **基本完成但需审计** | tracking+motion 为 critical，failure 可 degraded/replay | fault injection 证明 publish 永不越过 degraded record |
| recovery/output projection cursor | **基本完成** | projection 可按 committed store catch-up | 所有 output/recovery owner 只消费 store，不保留私有历史 |
| `process()` 薄 orchestrator | **部分完成** | workflows 已迁出，但 process 仍约 400 行主体并直接拼 ReLOC/post-commit facts | process 不再拥有 policy/state/大型结果 assembly |
| planner/executor/selector 唯一仲裁 | **部分完成** | 对象已 active；adapter/AttemptExecutor 内仍有候选选择 | adapters 只返回 typed candidate facts，selector 唯一选 winner |
| Motion prior adapter 边界 | **未完成** | provider 仍约 1776 行并组合 LK/CV/centroid/particle/state | estimator 拆分，accepted snapshot 从 store 输入 |
| Fine aligner adapter 边界 | **未完成** | `PriorPoseFineAligner.cpp` 约 4746 行并组合多种 ICP/GICP | 独立 refiners 返回 candidates，不内部最终仲裁 |
| Validator 算法无关 | **未完成** | options 仍含 `maxPclGicp...`、`acceptStableLegacyIcp...` | 只消费 grounding/support/residual/poseDelta 等语义 evidence |
| ReLOC thin adapter | **未完成** | adapter 仍约 654 行并包含 mesh/coarse/fine/accept 逻辑 | 冻结 internals，adapter 只输出 feature pose facts |
| typed CUDA tracking backend | **部分完成** | resident backend 已服务 integration/reference | pipeline context/residency 与实际 GPU identity 一致 |
| typed device frame/resource owner | **部分完成** | P2-3 已把 production `CudaTsdfSurfaceState` ownership 收敛到 `CudaResidentTrackingMapBackend`；FrameStorage 仍无 device buffers | 后续再处理 RAII execution context、stream/buffer/volume、typed device view |
| GPU output fusion projection | **P2-1 已明确边界** | CUDA backend `outputFusionProjection=false`；final mesh 继续走 CPU legacy output contract | CUDA output fusion 仍非目标/未实现；后续如要 GPU final output 必须另开 owner |
| 删除两代 map manager | **未完成** | `TrackingFusionSurfaceMap` 与 `TrackingReferenceSurfaceMapService` 都仍构造 | active path 只保留 projection/backend owners |
| public API semantic table | **部分完成** | GlobalOptimization 明确 unsupported；输出已有 runtime route | Pause/Finish/drain/output/load-save 语义逐项闭合 |
| error/result 模型 | **未完成** | `TrackingResult<T>` 仍默认可读 `value`，大量 `failure.value=...` | 系统 error 不携带业务 value；rejection 使用领域结果 |
| stable metrics + typed trace | **部分完成** | streaming sink/diagnostic trace 已有 | 缩小 `TrackingFrameSummary`，清理 phase-era 算法字段 |
| contract suite 可独立执行 | **部分完成** | source 已拆分，但主要仍由单个 `TrackingV3ContractTest` executable 串行运行 | lifecycle/storage/commit/backend 等可定向 target/filter |
| Tracking V3 CMake 模块边界 | **未完成** | 只有 CUDA kernels 独立 target；core/legacy adapters 仍复制源列表 | 建 core/legacy/cuda targets，tests 链接而非复制 source |
| Optimization backend | **有意延期** | scheduler 记录 event，`pollRequest()` 和 GlobalOptimization 明确 unsupported | 只有重新打开 optimization 产品目标时才实现，不属于当前 tracking 收口 |

## 4. P0 未完成事项

### P0-1：闭合 Runtime / Session / Config / Lifecycle owner

问题：

- `TrackingV3SessionFactory` 当前只根据一组已构造好的 references 创建
  `BasicTrackingPipeline`，不是完整 component graph factory。
- `TrackingV3Runtime` 与 `SlamSample::RunTrackingV3Smoke` 仍分别手工构造 maps、prior、aligner、
  validator、ReLOC、metrics 和 pipeline input。
- `TrackingFacade` 同时拥有 `DefaultTrackingPipelineComponents`，production 又注入外部 sink/
  scheduler，仍有两个“默认 graph”概念。
- `ScanLifecycleStateMachine::finish()` 立即进入 Finishing 后返回原状态；没有 drain/flush/cancel
  effect。`TrackingV3Runtime::finish()` 随后直接读取 point-map snapshot。
- `SlamInterface` 仍保留 `_isRunning` 兼容状态；V3 branch 多数绕过它，但 public shell 仍存在
  双状态语义风险。

退出边界：

1. 一个 shared factory 构造 immutable production component graph。
2. SlamSample 只提供 replay source、diagnostic sink/output policy。
3. TrackingSession/runtime 是扫描状态唯一 owner；facade 不再附带第二套默认 components。
4. lifecycle command 明确定义并执行 input/drain/flush/cancel effect。
5. product/replay 输出相同 config digest 与 component graph digest，来源是同一对象而非字符串约定。

### P0-2：完成 typed FrameStorage 和删除重复深拷贝

问题：

- `FrameStorage` 当前仍保存 `SurfaceFrameDescriptor + shared_ptr<const void> payloadOwner`。
- `SurfaceTensor` 仍是 `const void* data_` external view。
- `SurfaceSource` 仍含 `sourceFrame/legacyFrame/legacyPointImageFrame/ownerToken` 多重表达。
- `retainSurfaceFrame()` 仍出现在 `SequentialSurfacePoseProvider`、`TrackingFusionSurfaceMap`、
  `AcceptedFrameTransactionWorkflow` 和 `AcceptedFramePostCommitWorkflow`。
- `AcceptedFrameDraft` 先保存 `RetainedSurfaceFrame`，record 又同时保存 `FrameHandle`，说明
  ownership contract 尚未统一。

退出边界：

1. `FrameStorage` typed owning host payload；可选 typed device payload/residency。
2. `SurfaceTensor` 只作为由 handle 保证 lifetime 的 view。
3. input 边界最多复制一次；history/prior/map/output 共享同一 immutable handle。
4. legacy `PointImage`/`RangeImage` 仍只在 adapter/backend 临时构造。

### P0-3：让 AcceptedFrameStore 成为唯一 accepted/recovery 真相

问题：

- store/commit barrier 已存在，但 `TrackingModeStateMachine` 仍保存 accepted frame/pose、pending
  recovery、episode 和多组 counters。
- motion prior provider 仍保存 previous/tracking-only frame state。
- `TrackingFusionSurfaceMap` 仍保存 projective reference history、guide-frame state、async/deferred
  fusion queues；`TrackingReferenceSurfaceMapService` 另有 tracking map state。
- output/recovery projection 虽按 ordinal catch-up，但仍需证明所有生产 output 都只消费 store。

退出边界：

1. committed frame/pose/history 只存在于 store。
2. mode state 只保存 mode/episode，不复制 accepted payload。
3. prior、reference、recovery、output 从 committed snapshot/cursor 获取事实。
4. critical projection failure 后 host callback、scheduler、metrics 不得发布 accepted。
5. fault injection 覆盖 map failure、motion-history failure、replay 和 in-flight stop。

### P0-4：完成 workflow 与 adapter arbitration 边界

问题：

- `process()` 已大幅缩小，但仍直接构造 ReLOC options/context、transaction request、post-commit
  request 和 final publication facts。
- `AttemptExecutor` 内仍调用 `CandidateSelector`；算法 adapter 本身又包含候选选择和 fallback。
- prior/fine/validator/ReLOC 的结构仍与 7 月 13 日 P0-5 描述基本一致。

退出边界：

1. planner 只输出 bounded `AttemptSpec` 数据。
2. executor 只运行 adapter 并返回 candidates/evidence。
3. selector 是唯一 winner owner；validator 只理解算法无关 evidence。
4. ReLOC adapter 不做 mesh/coarse/fine 最终接收；只发布冻结 internals 的候选 facts。
5. `BasicTrackingPipeline::process()` 只做薄 orchestration，不保存业务状态。

### P0-5：完成 typed CUDA production identity 与 projection contract

已完成的部分不能倒退：默认 GPU、resident tracking integration/reference、启动期 CPU fallback、
GPU session 运行期 failure 不落 CPU。

剩余问题：

- `TrackingV3Runtime` 和 SlamSample pipeline context 仍设置
  `requestedResidency=HostOnly`、`preferredBackend=Cpu`、`allowCpuFallback=true`；它与实际 GPU
  resident reference session identity 不一致。
- `CudaTsdfSurfaceState` 仍由 runtime 直接 concrete-own；没有统一 typed execution context、stream、
  event、device frame buffer owner。
- `TrackingFusionSurfaceMap` 仍保留 raw `TrackingResidentMapBackend*` 路由和另一套 CUDA/map logic。
- CUDA backend `outputFusionProjection=false`；final output projection 仍是 legacy CPU TSDF。

2026-07-23 P2 status overlay：第一条 runtime/SlamSample context mismatch 已过期；
当前 `TrackingV3ComponentGraph::sessionComputeContext()` 按 `gpuSessionSelected_`
生成 GPU session 的 `DevicePreferred` / `Cuda` / no frame-level CPU fallback context，
`TrackingV3Runtime` 与 `SlamSample` 都使用该 session context。P2-3 已将 production
`CudaTsdfSurfaceState` ownership 收敛到 `CudaResidentTrackingMapBackend`；更完整的
typed CUDA RAII execution context、`TrackingFusionSurfaceMap` raw resident backend route，
以及 CUDA output fusion unsupported 仍是独立后续 owner。
2026-07-23 P2-4 residual overlay：当前 P2 只收口 CUDA resident backend/capability
边界；更完整的 typed device RAII context/stream/buffer/view 与 raw resident backend
route / two-map-manager cleanup 均不再作为 P2 必须项推进。后续若继续，必须进入
P3/backlog 并重新打开单 owner boundary；不要用这些 residual 继续延长 P2。

退出边界：

1. session/backend/context/residency identity 一致，日志不再出现 GPU map + CPU context 的双重语义。
2. frame/map CUDA 资源由 typed RAII backend owner 管理。
3. tracking/recovery/output projection 明确各自 backend capability 和 applied ordinal。
4. 不新增帧级 CPU fallback；CPU 仍只是 session 启动失败时的整段 fallback。
5. 删除 production 中未被 active pipeline 消费的 `TrackingFusionSurfaceMap` 或明确迁移其唯一职责。

## 5. P1 未完成事项

### P1-1：公共 API 语义与 output owner

- `GlobalOptimization()` 明确返回 unsupported 已完成，保持现状。
- `Pause()` 尚无资源同步 effect。
- `Finish()` 尚无真实 drain/flush effect。
- `OutputPointClouds()` 读取 point map；`GetFusionData(isMesh=true)` 读取 output fusion projection；
  两者的产品语义和 freshness contract 未统一。
- load/save mesh cache、resume pose、realtime mesh 与 committed/output ordinal 的关系需写入 semantic
  table 和 contract。

### P1-2：错误模型

- `TrackingResult<T>` 仍默认构造 `T value{}`。
- `TrackingSession`、`TrackingFacade`、CUDA cache、coarse/fine aligners 等仍广泛写
  `failure.value`。
- 需要区分：领域 rejection、可重试 degraded projection、系统 error。
- 这项是共享 contract 改动，必须分批迁移调用方，不能只改模板后让旧代码继续读取 value。

### P1-3：Metrics/trace 收口

- streaming sink 已替换旧 Null collecting production sink，属于已完成进展。
- `TrackingFrameSummary` 仍含大量 legacy ICP、particle、PCL GICP、TSDF retry 等具体字段。
- 稳定 summary 应只保留 committed decision 公共字段；算法细节留在 typed diagnostic trace。
- 更新 `TrackingLogSchema.md`，补齐 `TRACKING_V3_SESSION_BACKEND` 和当前 CUDA resident summary。

### P1-4：Contract/CMake 收口

- contract source 已拆分，不应再按旧文档把它描述为单个 9931 行文件。
- 仍需让 lifecycle/frame-storage/commit/backend/public API 可独立定向运行。
- CMake 仍由主 target 和 contract target分别维护大段 source list；应建立
  `TrackingV3Core`、`TrackingV3LegacyAdapters`、`TrackingV3Cuda` 边界。
- fault injection 重点：frame lifetime、projection failure/replay、CUDA OOM/startup fallback、finish
  timeout、stop during in-flight frame、output ordinal。

## 6. 建议执行顺序

后续不新建 Phase 7，按已有目标完成以下队列：

1. **统一 production/replay composition 和 lifecycle effect**
   - 先删除重复装配和状态 owner，不改 pose 决策。
2. **完成 typed FrameStorage**
   - 删除多处 retained deep copy，给后续 CPU/CUDA residency 一个真实 owner。
3. **关闭 AcceptedFrameStore 平行状态**
   - mode/prior/map/output 只消费 committed store facts。
4. **把 `process()` 收成薄 orchestrator并拆 adapter 仲裁**
   - 不新增算法、阈值或 fallback。
5. **统一 typed backend/context/projection identity**
   - 保留已验证的默认 GPU 行为，不再做效率微优化。
6. **公共 API、error、metrics、tests/CMake 收口**
   - 在 ownership 稳定后统一 contract，避免重复迁移。

每个代码切片只跑最小 build/contract。只有真实 tracking/map 行为改变时才允许行为验证；实验失败
记录并跳过，不补跑。当前默认 GPU 速度矩阵不得重复执行。

## 7. 明确不属于本清单的事项

- 不继续追更低 CUDA ratio；`0.615x` 已通过。
- 不在本清单处理 `bareEquip02_lower 000_300` lost-recovery 行为异常；它是独立 tracking 专题。
- 不处理两个视觉覆盖问题。
- 不调 threshold、不加 dataset gate、不加产品环境变量。
- 不修改 ReLOC internals。
- 不把 `PointImage` / `RangeImage` 放回 V3 core。
- Optimization backend 继续保持显式 unsupported，除非用户重新打开该产品目标。
- 不看下游项目。

## 8. 后续对话入口

新对话先读取：

1. `AGENTS.md`
2. 本文档
3. `docs/planning/2026-07-13-tracking-v3-r143-architecture-review-for-dage.md`
4. `docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`
5. `docs/planning/2026-07-21-tracking-v3-cuda-gpu-execution-summary.md`

推荐下一代码专题从 **P0-1 统一 production/replay composition 与 lifecycle effect** 开始。开始前先
在 `progress.md` 写清 owner、删除的重复路径、触碰文件和退出边界；不能把工作降级成 helper
拆分，也不能用全矩阵验证代替 architecture contract。
