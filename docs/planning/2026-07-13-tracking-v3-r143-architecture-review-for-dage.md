# Tracking V3 架构复审：给大哥的结论与大改建议

日期：2026-07-13

评审基线：

- 当前 HEAD：`bb8521d feat(tracking-v3): 拆分原生参考缓存降低回放成本`
- 当前真实入口：`SlamInterface` 和仓库内置 `SlamSample`
- 对照蓝图：
  - `docs/2026-05-06-tracking-overview.md`
  - `docs/2026-05-06-tracking-refactor-thoughts.md`
  - `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-12-aggressive-tracking-refactor-plan.md`
  - `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-12-tracking-v3-overview-design.md`
  - `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-13-tracking-v3-architecture-review.md`
  - `docs/planning/2026-07-09-tracking-v3-table-flip-root-redesign.md`
- 评审方式：静态架构与代码证据审查。本轮没有改 C++、没有跑数据、没有做参数实验。

## 1. 结论先行

上一次 review 的结论确实流于表面。它把问题归结为“再拆几个类”，但没有指出当前架构最根本的事实：

> Tracking V3 已经建立了很多正确命名的接口，却没有把状态所有权、生命周期控制权和提交权真正迁移到这些接口背后的对象中。

因此当前状态不能评价为“基本符合概要设计，只需行为不变地清理”。更准确的结论是：

1. **算法边界的方向基本符合蓝图**：`ReferenceProvider`、`MotionPriorEstimator`、`FineAligner`、`PoseValidator`、`ReLOCAdapter`、`OptimizationScheduler` 等名字和第一层接口已经存在。
2. **运行时架构明显偏离蓝图**：真正的 session、生命周期、数据所有权、commit、CUDA 驻留和 host publish 没有落在蓝图指定的对象中。
3. **旧架构没有被替换，只是被横向摊开**：旧 `TeethSLAM` 的大编排函数，变成了 `BasicTrackingPipeline`、`PriorPoseFineAligner`、`SequentialSurfacePoseProvider`、`TrackingFusionSurfaceMap`、`TrackingReferenceSurfaceMapService` 几个新的大对象。
4. **5 月蓝图不是被证明无用**：它对 map-to-frame、规范 surface 数据、显式 pipeline、ReLOC adapter、CUDA 驻留和 lifecycle 的判断仍然正确。真正被证明不够的是：蓝图只画了接口，没有把“谁拥有数据、谁能改变状态、一次 accepted frame 如何原子生效”定义到可执行程度。
5. **7 月 table-flip 设计也有一处边界错误**：它要求一个 `TrackingReferenceMapService` 同时做 accepted-frame update、reference acquire 和 final mesh extract。这个接口天然会长成新的 manager；当前 670 行 service 正是该问题的结果。
6. **下一步不应是行为不变地继续拆类**。应保留当前可工作的行为基线，但按新的所有权模型替换内部主链。目标是删除旧控制结构，而不是给旧控制结构加 facade。

严重度判断：当前功能可以继续作为基线跑，但架构不适合继续增加 recovery、CUDA 或候选策略。继续在现状上加功能，会稳定地产生更多 bool、门限、旁路缓存和状态副本。

## 2. 蓝图是否已经失效

### 2.1 仍然有效，而且已经被两个月实践反复证明的部分

| 蓝图原则 | 当前判断 | 证据 |
|---|---|---|
| 保留 map-to-frame，不退回纯 frame-to-frame | 有效 | 实际稳定性仍依赖 TSDF/reference map；此前删除或弱化 map reference 多次导致 coverage/RT 问题 |
| `PointImage` / `RangeImage` 只在 adapter 边界 | 有效 | V3 core 已主要使用 `SurfaceFrame`/`SurfaceTensor`，不应倒退 |
| `ReferenceProvider`、prior、aligner 可替换 | 有效 | 实践中确实需要 legacy ICP、ordered ICP、particle、LK、CUDA reference 分别比较 |
| ReLOC 内部冻结，只改入口和结果接入 | 基本有效 | 当前恢复问题需要更好的触发与集成，但没有证据要求重写 LRF/Hough/RANSAC |
| CUDA 必须围绕驻留数据设计 | 非常有效 | 当前 CUDA 旁路接入和 host/device 边界割裂，正好证明该约束没有被落实的代价 |
| 日志与指标必须标准化 | 有效 | 性能误判、送帧等待和 recovery 断连都依赖统一日志才被看清 |
| pipeline + lifecycle 替代 worker/manager sprawl | 有效 | 当前最大问题仍是状态分散和编排膨胀，而不是接口数量不足 |

### 2.2 蓝图本身不够严密、需要废弃或重写的部分

#### 蓝图缺陷 A：把“有 stage 接口”误当成“模块化已经成立”

5 月蓝图定义了 `TrackingSession` 调各 stage，却没有规定 stage 必须是无状态计算、状态只能由 session aggregate 拥有，也没有规定同一状态不能同时出现在 pipeline、prior、map service 和 facade 中。

结果是当前每个接口都存在，但每个实现内部又拥有自己的策略、历史和 fallback 状态。

新约束必须升级为：

> 算法 stage 可以拥有缓存，但不能拥有扫描业务状态；accepted/rejected、anchor、recovery episode、map projection cursor 只能由 session 域对象拥有。

#### 蓝图缺陷 B：`TrackingResult<T>` 允许“失败但 value 仍然有效”

概要设计中的 `TrackingResult<T>` 默认构造 `T value{}`，当前实现继续允许调用方在 failure 中写 `failure.value`（`src/TrackingV3/TrackingResult.h:35-59`）。代码中这种写法已经广泛存在。

这使调用方可以一边忽略 `result.code`，一边继续消费 `result.value`。失败、候选拒绝、可恢复业务结果和真正的系统错误被混在一个类型里。

新约束：

- “候选不通过”是成功返回的领域结果，不是系统 failure。
- 系统 failure 不携带可继续执行的业务 value。
- C++17 下可使用 `std::variant<T, TrackingError>` 或私有构造的 `Outcome<T>`，禁止默认可读 value。

#### 蓝图缺陷 C：`ComputeBackend::prepareFrame/releaseFrame` 太弱

原接口只表达一个 frame 是否 host/device available，无法表达：

- device memory pool 和 stream 生命周期；
- resident TSDF/map 的所有权；
- frame buffer、reference buffer 和 map buffer 的依赖；
- 异步任务完成事件；
- compact readback 与完全 host fallback 的区别。

所以真实 CUDA 后来绕过 `ComputeBackend`，另建了 `CudaTsdfSurfaceState`。这不是 CUDA 不适合蓝图，而是蓝图的 backend contract 只够占位，不够执行。

#### 蓝图缺陷 D：生命周期图只有状态名，没有 command effect

蓝图描述了 `Running -> Finishing -> Running`，但没有定义：谁停止接收帧、谁 drain、谁 flush、timeout 后哪些资源仍有效、stop 是否幂等、callback 何时禁止。

当前 state machine 因此只记录状态，实际资源操作仍在 `SlamInterface` 外围执行。

#### 蓝图缺陷 E：7 月“一个 reference map service”边界过大

`2026-07-09-tracking-v3-table-flip-root-redesign.md:177-220` 将 update、reference 和 final mesh 放在同一接口中。短期它切掉了重复 hot path，方向有价值；长期它把 tracking reference projection 和 output fusion projection 绑定在一个对象里。

修正后的边界应该是：

```text
AcceptedFrameStore (single source of truth)
  -> TrackingMapProjection (serves reference)
  -> RecoveryMapProjection (optional bounded/replay projection)
  -> OutputFusionProjection (serves final mesh)
```

这些 projection 可以共享 backend 资源，但不能共享业务职责。

## 3. 蓝图符合度矩阵

| 设计项 | 表面实现 | 真实实现状态 | 评审 |
|---|---|---|---|
| `TrackingFacade` | 已有类 | production 每帧仍注入外部 pipeline；host callback 在 facade 外执行 | 形式存在，控制权未迁移 |
| `TrackingSession` | 已有类 | 只有 ingress 和计数器；真实 session 是 `SlamInterface.cpp` 的局部 struct | 严重偏离 |
| 生命周期状态机 | 已有状态和 transition log | `initialized/running/paused/_isRunning` 仍并存；finish 不 drain | 严重偏离 |
| `SurfaceStorage` owner | 已有 `SurfaceStorage` | 只存 `SurfaceTensor` 裸指针 descriptor，不拥有 tensor memory | 不符合 |
| pipeline stages | 接口齐全 | `BasicTrackingPipeline::process()` 约 2600 行，仍包揽 workflow/state/commit | 部分符合 |
| Motion prior 可替换 | 接口存在 | `SequentialSurfacePoseProvider` 同时做 LK/CV/centroid/particle/fallback/state | 部分符合 |
| Fine aligner 可替换 | 接口存在 | 一个 aligner 内含 ordered ICP、legacy projective、legacy ICP、particle reference、GICP 竞争 | 名义可替换，实质策略混合 |
| Pose validator 统一 gate | 已有 validator | validator 包含 PCL GICP 和 legacy ICP 特例；pipeline 也继续裁决 | 未真正统一 |
| ReLOC adapter | 已有 adapter | adapter 自己做 mesh、feature ReLOC、raycast、coarse、fine 和 residual accept | 不是薄 adapter |
| OptimizationScheduler | 已有占位 | 只追加 event vector，`pollRequest()` 永远空；2026-07-17 Phase 6 已把 public API 成功空操作改为显式 unsupported/failure | 与第一阶段占位一致，但未接入真实 backend |
| CUDA backend | 有占位和 CUDA 类 | `ComputeBackend` 只在测试使用；真实 CUDA 通过裸指针旁路 | 严重偏离 |
| Result publisher | 有接口 | production 使用 `NullResultPublisher`；callback 由 `SlamInterface` 手工调用 | 形式存在 |
| Metrics sink | 有接口 | production 的 `NullTrackingMetricsSink` 无界保存每帧大结构，interface 再读取最后一项 | 职责和命名错误 |
| 公共 API 语义稳定 | API 签名未改 | Pause/部分输出路径仍需继续收敛；V3 `GlobalOptimization()` 已不再成功空操作，而是在 backend 未安装时显式失败 | 只保持签名还不够，必须继续补真实语义 |

## 4. 当前真实架构：状态仍然分裂

```mermaid
flowchart TD
    Host[Host API] --> SI[SlamInterface]
    SI --> Registry[Global map keyed by SlamInterface pointer]
    Registry --> RuntimeStruct[SlamInterfaceTrackingV3Session]

    RuntimeStruct --> Facade[TrackingFacade]
    Facade --> Lifecycle[Lifecycle transition ledger]
    Facade --> NullComponents[Default null components and pose history]

    RuntimeStruct --> ExternalPipeline[Externally wired BasicTrackingPipeline]
    ExternalPipeline --> PipelineState[accepted pose / anchors / recovery state]
    ExternalPipeline --> PriorState[prior internal history]
    ExternalPipeline --> History[facade default InMemoryFrameHistory]
    ExternalPipeline --> MapService[reference service]
    MapService --> FinalJournal[second retained frame journal]
    MapService --> TrackingMap[tracking map]
    MapService --> RecoveryMap[recovery map]

    SI --> HostCallbacks[tracking and mesh callbacks]
    SI --> ExtraFlags[initialized / running / paused / isRunning]
```

这个图说明：当前不是一个 session 拥有一份状态，而是一个 interface-local runtime struct 把多个半独立状态对象拼起来。

## 5. P0：必须大改的设计问题

### P0-1：`TrackingSession` 和 lifecycle 是空壳，真实 session 藏在 `SlamInterface.cpp`

证据：

- `TrackingSession` 只拥有 `FrameIngressStage`、`processedFrameCount_` 和 `lastFrameId_`（`src/TrackingV3/TrackingSession.h:10-27`）。
- 真正的 composition root 是 `SlamInterfaceTrackingV3Session`，它直接拥有约 30 个算法、map、option 和状态成员（`src/Interface/SlamInterface.cpp:1967-2066`）。
- V3 状态没有由 `SlamInterface` 成员 RAII 拥有，而是存放在全局 `unordered_map<SlamInterface*, shared_ptr<...>>`（`src/Interface/SlamInterface.cpp:2439-2470`）。
- `facade.lifecycleState()` 之外又维护 `initialized/running/paused`，外层还有 `_isRunning`（`src/Interface/SlamInterface.cpp:1999-2008,2592-2623,2666-2683`）。
- `ScanLifecycleStateMachine::finish()` 立即记录 `Finishing` 后返回原状态，不执行 drain/flush/cancel（`src/TrackingV3/Lifecycle/ScanLifecycleStateMachine.cpp:47-57`）。

风险：

- 真实资源生命周期无法由 state machine 保证。
- 新增异步 map/CUDA work 后，Stop/Finish 很容易和后台资源销毁竞态。
- 全局 raw-pointer key registry 让对象身份、析构和多实例测试都变复杂。
- facade 可以独立构造出一套 Null pipeline，production 又从外部传入另一套 pipeline，存在两个“默认系统”。

大改方案：

1. `SlamInterface` 通过 pImpl 或私有 `unique_ptr<TrackingV3Runtime>` 直接拥有 V3 runtime；删除全局 registry。
2. `TrackingV3Runtime` 是唯一 API adapter，拥有真实 `LifecycleController` 和真实 `TrackingSession`。
3. `TrackingSession` 是唯一 composition root；构造后不能逐帧替换 pipeline。
4. lifecycle command 必须执行 effect：`startAccepting`、`pauseInput`、`drain`、`flush`、`cancel`、`destroy`，然后才能完成状态转换。
5. 删除 `initialized/running/paused` 镜像 bool，所有查询来自一个 state machine snapshot。

### P0-2：`SurfaceStorage` 没有所有权，RAII 契约与蓝图相反

证据：

- 蓝图明确写了 `SurfaceStorage` 是 attribute tensor owner（概要设计 `:152,170,191`）。
- 当前 `SurfaceTensor` 只有 `const void* data_`（`src/TrackingV3/Surface/SurfaceTensor.h:26-50`）。
- `SurfaceStorage` 只是 `map<key, SurfaceTensor>`，没有 owner（`src/TrackingV3/Surface/SurfaceStorage.h:11-24`）。
- Interface 必须另建 `TrackingV3OwnedFrame`，clone 3 个 `cv::Mat`、维护 validity/color vectors，再把裸指针挂入 `SurfaceFrame`（`src/Interface/SlamInterface.cpp:1498-1506,1541-1554,1592-1633`）。
- 为跨帧保存数据，`retainSurfaceFrame()` 再次深拷贝所有 tensor 到 `vector<unsigned char>`（`src/TrackingV3/Surface/RetainedSurfaceFrame.cpp:88-143`）。
- accepted frame 在 pipeline、prior、reference journal 等路径会多次调用 retain/copy。

风险：

- `SurfaceFrame` 看起来可复制，实际复制的是悬空风险很高的外部指针。
- RAII 依赖隐藏在 `ownerToken` 和外部 shared object 中，编译器无法验证。
- 每个模块为了保证生命周期各自深拷贝，直接制造结构性内存带宽和 allocator 成本。
- device frame 不能自然成为同一 storage 的另一 residency，只能旁路再建缓存。

大改方案：

```cpp
class FrameStorage {
public:
    HostSurfaceBuffers host;
    std::optional<DeviceSurfaceBuffers> device;
    FrameDescriptor descriptor;
};

using FrameHandle = std::shared_ptr<const FrameStorage>;

class SurfaceFrame {
public:
    explicit SurfaceFrame(FrameHandle storage);
    SurfaceView hostView() const;
    DeviceSurfaceView deviceView() const;
private:
    FrameHandle storage_;
};
```

要求：

- 输入边界最多复制一次；后续 history、prior、map journal 共享同一个 immutable `FrameHandle`。
- `SurfaceTensor` 只作为 view，不再冒充 storage。
- 禁止 `shared_ptr<const void>`、`ownerToken`、`sourceFrame/legacyFrame` 三份裸指针表达同一所有权。
- legacy `PointImage` 仍只在 adapter 内临时构造，不进入 `FrameStorage`。

### P0-3：没有单一 accepted-frame 真相源，也没有一致的 commit 语义

证据：

- `FrameHistory` 只保存 `frameId/pose/poseValid`，不保存 frame handle 或 commit ordinal（`src/TrackingV3/Optimization/OptimizationTypes.h:12-16`）。
- final mesh 所需完整帧另存在 reference service 的 `FinalMeshJournalEntry`（`src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.h:76-109`）。
- pipeline 另存 last accepted、reference anchor、pending recovery frame 和多组计数（`src/TrackingV3/Pipeline/BasicTrackingPipeline.h:255-284`）。
- prior provider 再存 previous/tracking-only frame、pose、centroid 和相对运动（`src/TrackingV3/Pose/SequentialSurfacePoseProvider.h:187-203`）。
- commit 顺序是先 append history，再 update map，再改 pipeline state，再 notify prior/scheduler/metrics/publisher（`src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp:2531-2724`）。
- map update 失败后，history 已经 append；后续 pipeline accepted state 和 prior 仍可能继续更新。
- journal retain 失败被静默忽略（`src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp:117-133`）。

风险：

- history 认为 frame 已提交，而 map 没有该 frame。
- motion prior、reference anchor 和 output mesh 可能处在不同 accepted ordinal。
- recovery 需要通过 frameId、计数和多个 cache 猜测一致性。
- finish mesh replay、optimization 和 tracking map 无法共享一个可靠历史。

大改方案：建立唯一 `AcceptedFrameStore`。

```text
AcceptedFrameRecord
  commitOrdinal
  frameId
  immutable FrameHandle
  acceptedPose
  decisionEvidence
  recoveryEpisodeId
  timestamp
```

提交模型：

1. tracking engine 只产生无副作用的 `FrameDecision`。
2. `CommitCoordinator` 验证 decision 和当前 session revision。
3. store 先预留一个 `Prepared` record 和单调 `commitOrdinal`，但不推进对外可见的 committed head。
4. tracking map 和 motion history 是 critical projection，必须同步消费该 ordinal。
5. critical projection 全部成功后，record 才变为 `Committed`，随后才能更新下一帧 snapshot 并向 host publish accepted。
6. critical projection 失败时 record 变为 `Degraded`，session 停止接收下一帧；从 store 重放成功后再恢复，不能把半提交位姿暴露出去。
7. recovery/output map 可以按显式策略异步追赶，但必须报告各自的 applied ordinal。
8. metrics/publisher 是 commit 后 side effect，不参与业务真相。

这不是为了引入复杂 event sourcing，而是把当前已经存在的多个 journal 合并成一个可重放的事实表。

### P0-4：`BasicTrackingPipeline` 仍是旧主链，只是换了类名

证据：

- `process()` 从 `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp:293` 到 `:2932`，约 2600 行。
- 一个函数内定义 primary、particle retry、pending recovery confirmation、TSDF retry、native legacy TSDF retry、lost recovery escalation、ReLOC、commit 等多个局部 workflow lambda（`:1790-2390`）。
- options 有 30 多个互相组合的开关和阈值（`src/TrackingV3/Pipeline/BasicTrackingPipeline.h:31-66`）。
- runtime summary 仅 header 就占 `:68-210`，大量字段围绕某次 phase 的 attempt 组合。
- pipeline 自己拥有 recovery episode 和 accepted/anchor state（`:255-284`）。

风险：

- 每个新恢复策略最便宜的实现方式仍是“再加一个 bool + lambda + summary 字段”。
- option 组合不是有限状态机，无法穷举验证。
- 当前所谓 coarse/fine/recovery stage 的调用顺序仍由巨型函数硬编码。

大改方案：不要把 2600 行平均拆成 10 个 helper。应替换为四个明确对象：

```text
TrackingModeStateMachine
  Bootstrap / Continuous / Recovering / Relocalizing / Degraded

AttemptPlanner
  input: mode + committed state snapshot + frame evidence
  output: bounded vector<AttemptSpec>

AttemptExecutor
  input: AttemptSpec
  output: PoseCandidate + CandidateEvidence

CandidateSelector + PoseValidator
  input: candidates
  output: one side-effect-free FrameDecision
```

`AttemptSpec` 是数据，不是 bool 组合。计划必须有最大 attempt 数和清楚的 parent/reason。pipeline 只剩十几行 orchestration，不拥有 recovery 状态。

### P0-5：prior、fine、validator、ReLOC 的接口边界只是名义上的

#### `SequentialSurfacePoseProvider`

它同时实现 LK、ordered rigid、legacy particle、constant velocity、centroid fallback、transient state 和 accepted state（`src/TrackingV3/Pose/SequentialSurfacePoseProvider.h:14-49,114-203`）。

应拆为无状态/小状态候选源：

- `LkPriorEstimator`
- `ConstantVelocityPriorEstimator`
- `LegacyParticlePriorAdapter`
- `PriorCandidateSetBuilder`

accepted history 从 `AcceptedFrameStore` snapshot 输入，不由 estimator 私藏另一份。

#### `PriorPoseFineAligner`

一个 options struct 同时含 internal ICP、ordered reference ICP、legacy projective、legacy ICP、legacy particle reference 和 PCL GICP 参数（`src/TrackingV3/Align/PriorPoseFineAligner.h:14-108`）。实现文件 4453 行。

这不是一个 fine aligner，而是第二个 candidate arbiter。应拆为独立 `PoseRefiner` 实现；是否运行、选择谁，由 `AttemptPlanner/CandidateSelector` 决定。

#### `SurfacePoseValidator`

validator 直接包含 `maxPclGicpRecovery...` 和 `acceptStableLegacyIcpTrackingPose`（`src/TrackingV3/Validate/SurfacePoseValidator.h:24-36`）。这会让每接入一个算法就在 validator 加特例。

validator 应只理解语义证据：

- `referenceGrounding`
- `trackingMode`
- `support/correspondence`
- `residual/overlap/confidence`
- `poseDelta`
- `continuityGap`

删除以 `legacy`、`PCL`、具体算法命名的 accept exception。

#### `LegacyFeatureReLOCAdapter`

当前 adapter 不只调用 feature ReLOC；它还提 mesh、构造 frame mesh、raycast、particle coarse、legacy ICP fine，并用 `maxFineResidualMm` 最终接收（`src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:359-540`）。

应拆为：

- `LegacyFeatureRelocalizerAdapter`：只调用冻结的 legacy ReLOC，输出 pose candidates。
- `RecoveryAttemptPlanner`：决定 reference/coarse/fine 组合。
- 通用 `CandidateSelector/PoseValidator`：最终裁决。

这样才叫冻结 ReLOC 内部，而不是把一条新的 legacy recovery 主链塞进 adapter。

### P0-6：CUDA 架构没有进入 production pipeline，真实 CUDA 是旁路

证据：

- `ComputeBackend` 处理的只是 `BackendFrameView` bool，没有 `SurfaceFrame` buffer 或 map owner（`src/TrackingV3/Backend/ComputeBackend.h:34-68`）。
- production 源码没有调用 `prepareFrameWithCpuFallback()`、`CpuBackend::prepareFrame()` 或 `CudaBackend::prepareFrame()`；调用只存在于 contract test。
- `GpuResourceManager` 只有 Null 实现；`CudaDeviceFrameCache` 也没有进入 production composition。
- `SlamInterfaceTrackingV3Session` 强制 `HostOnly/Cpu`（`src/Interface/SlamInterface.cpp:2068-2070`）。
- `SlamSample` 也把 pipeline context 设置为 `HostOnly/Cpu`（`SlamSample/SlamSample.cpp:4658-4661`）。
- 真正的 CUDA TSDF 通过 `CudaTsdfSurfaceState*` 直接传给 reference service（`SlamSample/SlamSample.cpp:4336-4339,4502-4509`）。
- CUDA integrate 的返回状态被丢弃（`src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp:329-336`）。

风险：

- pipeline 日志说 CPU context，但 map reference 可能在 CUDA，backend identity 不可信。
- CUDA integration 失败时，service 可能仍按“resident primary”跳过 CPU tracking map。
- host/device buffer ownership 不统一，继续 CUDA 转换只会增加旁路对象。
- `backendKind` 是按配置和指针推测，不是按实际成功执行决定。

大改方案：

1. 删除当前只改 bool 的 `CudaBackend` 占位实现。
2. 引入真实 RAII `CudaExecutionContext`：device、stream、event、memory pool。
3. `FrameStorage` 拥有或引用 typed `DeviceSurfaceBuffers`，不使用 `void*` 作为跨模块协议。
4. `CudaTrackingMapBackend` 自己拥有 resident TSDF，并实现 integrate/reference capability。
5. CPU fallback 发生在 backend factory 或 projection 层，成功后切换整个 projection，不在一次调用中混用半套 CUDA/CPU 状态。
6. CUDA 状态失败必须进入 session `Degraded` 或明确回退，不能 `(void)` 丢弃。

### P0-7：SlamSample 和 SlamInterface 各自维护一套 composition/config，验证结果可能不代表产品路径

证据：

- 两边分别实现 `LoadTrackingV3FallbackPolicy`、reference、motion prior、fine aligner、pipeline 等 JSON 解析（`SlamSample/SlamSample.cpp:385-2081`；`src/Interface/SlamInterface.cpp:351-1456`）。
- 两边分别手工构造完整 component graph（`SlamSample/SlamSample.cpp:4307-4665`；`src/Interface/SlamInterface.cpp:1967-2066`）。
- CUDA 只在 SlamSample composition 中接入，Interface composition 没有对应成员。
- pose validator 在 Interface 中还有硬编码参数（`src/Interface/SlamInterface.cpp:2426-2435`）。

风险：

- SlamSample 跑通/提速不能证明 DLL/API 路径使用同一策略。
- 一个新配置可能只在一边生效。
- 日志字段相似会掩盖 composition 差异。

大改方案：

```text
TrackingV3ConfigLoader (parse once)
  -> immutable TrackingV3Config
  -> TrackingV3SessionFactory
       -> createProductSession(host adapters)
       -> createReplaySession(replay source/publisher)
```

SlamSample 和 SlamInterface 只能提供不同的 frame source / result sink，不能各自拼算法对象。

## 6. P1：需要随主架构一并清理的问题

### P1-1：reference service 与 `TrackingFusionSurfaceMap` 是两代 manager 同时存在

- `TrackingReferenceSurfaceMapService` 同时拥有 point map、tracking map、final map、CUDA route、eligibility、journal、native recovery cache、final mesh（`src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.h:30-109`）。
- `TrackingFusionSurfaceMap` 仍有 2600 行、多个 reference candidate、异步 fusion queue、guide 状态和 CUDA 指针（`src/TrackingV3/Map/TrackingFusionSurfaceMap.h:229-471`）。
- 在当前 SlamSample active composition 中，`surfaceMap` 被构造和打印 diagnostics，但没有传给 pipeline；真正 pipeline 使用 reference service（`SlamSample/SlamSample.cpp:4320-4339,4650-4656`）。
- Interface 中 `surfaceMap` 也主要被用于取 options/summary，而不是 active map update。

建议：

- 不要把 service 再拆成三个 helper 后保留 facade。
- 建立 projection 架构后，从 active composition 直接删除 `TrackingFusionSurfaceMap`。
- `TrackingReferenceSurfaceMapService` 最终也删除；其有价值的 CPU legacy/CUDA backend 逻辑迁入对应 projection backend。

### P1-2：公共 API 只保持了签名，没有完整保持语义

- 复审时 V3 `GlobalOptimization()` 记录成功空操作后返回 true；2026-07-17 Phase 6 已改为在优化后端未安装时记录 `status=unsupported reason=OptimizationBackendNotInstalled` 并返回 `false`，对应 public API contract 为 `SlamInterfacePublicApiContract`。
- `Pause()` 只改状态，不执行蓝图中描述的 pause optimization 或资源同步（`:2666-2683`）。
- V3 `Finish()` 使用 point-map snapshot 回调（`:2693-2729`），但 production service 配置 `updatePointMapInHotPath=false`（`:2182-2193`）。
- `OutputPointClouds()` 同样读取 point map（`:3327-3341`），因此可能和实际 TSDF final mesh 不一致甚至为空。

建议：

- 明确一张 public API semantic table，并由 `TrackingV3Runtime` 实现。
- 尚未实现的 optimization 不能“成功空操作”；如果为了宿主兼容必须返回 true，至少要有 capability/status callback，并在下一阶段补真实 backend。
- 所有 mesh/point output 必须来自明确的 output projection，而不是随手挑一个 map。

### P1-3：错误模型允许部分失败继续提交，结果状态也可能漏报

- `BasicTrackingPipeline` 在 metrics/publisher 之前就固定了 `pipelineStatus`（`src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp:2742`），后面新增的 metrics/publisher failure 不会进入最终 result（`:2899-2925`）。
- stage log publish 状态直接丢弃（`:2916-2919`）。
- reference service 丢弃 CUDA integrate 状态。
- Interface 不先检查 `frameResult` 就读取 `frameResult.value.decision`（`src/Interface/SlamInterface.cpp:3023-3027`）。

建议：把“业务 rejection”“系统 error”“projection degraded”分成三个不同通道，不再依赖 first-failure accumulator。

### P1-4：metrics 数据结构已经成为 phase 历史垃圾场

- `TrackingFrameSummary` 包含 legacy ICP、PCL GICP、particle retry、TSDF retry、primary arbiter 等大量具体算法字段（`src/TrackingV3/Metrics/TrackingMetricsTypes.h:53-164`）。
- `NullTrackingMetricsSink` 实际无界保存全部 frame summary（`src/TrackingV3/Metrics/NullTrackingMetricsSink.cpp:5-9`）。
- Interface 通过读取这个“Null sink”的最后一条来拼 host log（`src/Interface/SlamInterface.cpp:3067-3124`）。

建议：

- 稳定 `FrameDecisionSummary` 只保留公共字段。
- 算法明细使用 `std::variant<ReferenceTrace, PriorTrace, AlignmentTrace, RecoveryTrace>`。
- product sink 直接流式写日志/observer；测试 sink 才保存 vector。
- 如需内存诊断，使用有界 ring buffer。

### P1-5：测试覆盖广，但测试架构不可维护

`tests/TrackingV3ContractTest.cpp` 当前约 9931 行，只有一个 `main()`（`:2235`），包含约 2262 个裸 `assert`，没有测试框架分组。

问题：

- 任一 assert 失败难以快速定位所属 contract。
- 无法独立跑 lifecycle、ownership、commit、CUDA fallback 等 suite。
- 由于所有组件在一个进程顺序执行，状态污染不容易识别。

建议至少拆成：

- `TrackingLifecycleContractTest`
- `FrameStorageLifetimeTest`
- `AttemptPlannerStateTest`
- `CommitProjectionConsistencyTest`
- `ReferenceBackendContractTest`
- `CudaFallbackContractTest`
- `PublicApiSemanticTest`

需要补 fault injection：history append failure、map integrate failure、CUDA OOM、publisher failure、finish timeout、stop during in-flight frame。

### P1-6：CMake 没有形成 Tracking V3 独立模块边界

Tracking V3 的所有源文件直接塞进主 `SOURCE_FILES`，contract test 又手工复制一份源文件列表（`CMakeLists.txt:389-572,794-850`）。

建议建立：

- `TrackingV3Core` object/static target
- `TrackingV3LegacyAdapters` target
- `TrackingV3Cuda` target
- `TrackingV3Tests` 链接上述 target

这会让 legacy adapter、CUDA 可选依赖和 core 的依赖方向在链接层可见。

## 7. 推荐目标架构

```mermaid
flowchart TD
    Host[SlamInterface or SlamSample] --> Runtime[TrackingV3Runtime]
    Runtime --> Lifecycle[LifecycleController]
    Runtime --> Session[TrackingSession]

    Session --> Config[Immutable TrackingV3Config]
    Session --> FrameFactory[FrameFactory]
    FrameFactory --> FrameHandle[Immutable FrameHandle]

    Session --> Engine[TrackingEngine: side-effect free]
    Engine --> Mode[TrackingModeStateMachine snapshot]
    Engine --> Planner[AttemptPlanner]
    Planner --> Executor[AttemptExecutor]
    Executor --> Ref[ReferenceProvider]
    Executor --> Priors[Prior estimators]
    Executor --> Refiners[Pose refiners]
    Executor --> Reloc[Legacy feature ReLOC adapter]
    Executor --> Selector[CandidateSelector and PoseValidator]
    Selector --> Decision[FrameDecision]

    Decision --> Commit[CommitCoordinator]
    Commit --> Store[AcceptedFrameStore]
    Store --> TrackingProjection[Tracking map projection]
    Store --> RecoveryProjection[Recovery projection]
    Store --> OutputProjection[Output fusion projection]
    Store --> PriorProjection[Motion history projection]

    TrackingProjection --> CpuMap[CPU legacy map backend]
    TrackingProjection --> CudaMap[CUDA resident map backend]
    CudaMap --> CudaContext[CudaExecutionContext RAII]

    Commit --> Publisher[Host ResultPublisher]
    Commit --> Metrics[Streaming MetricsSink]
```

### 7.1 核心所有权规则

1. `TrackingV3Runtime` 拥有 session，`SlamInterface` 不再通过全局表间接拥有。
2. `TrackingSession` 拥有所有扫描期状态；stage 不拥有 accepted truth。
3. `FrameHandle` 是 immutable shared ownership；每帧 host payload 最多复制一次。
4. `AcceptedFrameStore` 是唯一 committed history。
5. map/prior/output 都是 projection，必须暴露 `appliedCommitOrdinal`。
6. `TrackingEngine` 在 commit 前无业务副作用。
7. CUDA stream、buffer、volume 全部由 typed RAII owner 管理。
8. metrics/publisher 不反向参与 pose 决策。

### 7.2 策略配置不再使用 bool 矩阵

当前 `enable/adopt/retry/suppress/probe` bool 会组合出大量未验证状态。建议改为有限策略：

```cpp
enum class TrackingPolicy {
    ContinuousNative,
    ContinuousWithLegacyConfirm,
};

enum class RecoveryPolicy {
    BoundedMapRecovery,
    FeatureRelocalization,
};

struct AttemptBudget {
    int maxContinuousAttempts;
    int maxRecoveryAttempts;
    std::chrono::milliseconds deadline;
};
```

低层算法参数仍可配置，但 workflow 组合必须由少数 profile 决定，并在 startup validation 中拒绝非法组合。

## 8. 应删除、应保留、应改成配置的清单

### 直接删除或退出 active path

- 全局 `gSlamInterfaceV3States` registry。
- `SlamInterfaceTrackingV3Session` 中 `initialized/running/paused` 镜像状态。
- production 的 `DefaultTrackingPipelineComponents` Null graph。
- active composition 中未参与 pipeline 的 `TrackingFusionSurfaceMap`。
- pipeline 对 `surfaceMap_ / trackingMapService_ / recoverySurfaceMap_` 三路 nullable 兼容入口。
- `CudaBackend` 的 bool-only 占位实现和未接入的 Null GPU manager 体系，待真实 backend contract 替换。
- `SurfaceSource` 中重复表达同一对象的 `sourceFrame/legacyFrame/legacyPointImageFrame/ownerToken`。
- validator 中以 `legacy`、`PCL` 具体算法命名的特殊接收规则。
- metrics 中 phase-era attempt 专属字段；保留到离线 trace schema，不留在稳定 frame summary。
- SlamSample / SlamInterface 重复 config loader 和重复 component wiring。

### 保留但重写实现

- `SurfaceFrame` / `SurfaceView` 的领域名称和 attribute schema。
- `ReferenceProvider`、prior、refiner、validator 的算法接口概念。
- `LegacyOctreeTsdfBackend` 作为 CPU legacy adapter。
- legacy ReLOC internals 和薄 adapter。
- `TrackingStatusCode` 错误域，但替换 `TrackingResult<T>` 的 partial-value 语义。
- 现有 Log API 和当前 benchmark 字段兼容输出。
- R143“recovery reference 不强迫 final mesh 全量 flush”的行为结论。

### 只允许配置领域策略，不开放实验细节

可以配置：

- CPU/CUDA backend policy 和是否允许整套 projection fallback。
- continuous/recovery policy profile。
- attempt budget/deadline。
- 算法本身稳定的参数（ICP iteration、distance、LK feature budget）。
- output mesh cadence。

不应继续开放：

- `skipLegacyIcpInParticlePriorRetry` 这类“某 attempt 内跳过某算法”的交叉 bool。
- `probe...`、`confirm...`、`adopt...` 的 phase-era 组合开关。
- 只为某个数据行或某次 RT 特例存在的 threshold。

## 9. 实施顺序：不是小拆分，而是替换主干

### Phase 1：真实 session + 统一 config + 单次 frame ownership

目标：先改 ownership，不改 pose 决策。

- 建 `TrackingV3Runtime/TrackingSessionFactory/TrackingV3Config`。
- SlamSample 和 SlamInterface 共用 factory。
- `SurfaceFrame` 改为拥有 `FrameHandle`。
- 删除 global registry 和重复 lifecycle bool。
- current pipeline 暂作为 session 内 legacy engine adapter 运行。

验收：

- build/contract tests 通过。
- public Start/Pause/Finish/Stop 状态表一致。
- 每帧只创建一个 host payload；accepted 路径不再多次深拷贝 tensor。
- SlamSample 与 Interface 输出同一 config digest/component graph digest。

### Phase 2：建立 `AcceptedFrameStore` 和 projection cursor

目标：先解决状态真相，不急着拆算法。

- 合并 pose history、final mesh journal 和 retained accepted frame。
- tracking/recovery/output map 从 store 按 ordinal 消费。
- 为 projection failure 建 degraded/replay 语义。
- motion prior 从 committed store snapshot 读取。

验收：

- 每个 output 报告 consumed ordinal。
- fault injection 下不会出现 history 已提交而 map 状态无记录且无告警。
- final mesh 可从 store 完整重放。

### Phase 3：替换 `BasicTrackingPipeline::process()`

目标：用 mode/planner/executor/selector 删除巨型 workflow。

- 先对现有 primary/recovery 路径建立 `AttemptSpec` 等价映射。
- planner 输出有界 attempt list。
- executor 运行现有 adapter。
- selector/validator 输出纯 `FrameDecision`。
- 切换后删除原 process 内局部 lambda 和 recovery member state。

验收：

- planner 的每个 mode 可单测穷举。
- 每帧最大 attempt 数可证明。
- 不再有 enable/adopt/suppress bool 组合控制流程。

### Phase 4：拆算法聚合器和 ReLOC workflow

- 拆 `SequentialSurfacePoseProvider`。
- 拆 `PriorPoseFineAligner`。
- validator 改为算法无关 evidence policy。
- ReLOC adapter 只输出 feature pose candidates。

验收：

- 每个 estimator/refiner 单独注册、单独计时。
- 引入新算法不修改 validator/pipeline source。
- legacy type 只出现在 legacy adapter target。

### Phase 5：重建 map backend/CUDA 驻留

- 拆 tracking/recovery/output projections。
- 建真实 `CudaExecutionContext` 和 `CudaTrackingMapBackend`。
- 删除 `TrackingReferenceSurfaceMapService` 与 `TrackingFusionSurfaceMap` active path。
- CPU fallback 以 projection 为粒度切换。

验收：

- CUDA active 时 pipeline/context/backend identity 一致。
- CUDA error 不被吞掉。
- resident TSDF 没有逐帧全量 host round-trip。
- 继续使用统一 no-feed timing 和视觉 mesh gate验证速度/质量。

### Phase 6：observability 与测试收口

- stable summary + typed trace。
- product streaming sink + test collecting sink。
- 拆 9931 行 contract test。
- 删除 phase-era stats/options/dead components。

## 10. 对 R143 的重新评价

R143 解决了一个真实问题：native recovery reference 不应为了拿参考而强迫 final mesh journal 全量 flush。这个行为结论应保留。

但不应把 R143 当前的对象结构当作长期架构：

- dedicated recovery cache 应成为 `RecoveryMapProjection`；
- full accepted journal 应成为 session-owned `AcceptedFrameStore`；
- final mesh flush 应属于 `OutputFusionProjection`；
- current `TrackingReferenceSurfaceMapService` 只是迁移期兼容实现，最终应删除。

所以结论不是回退 R143，也不是继续在 R143 service 上拆 helper，而是把它证明有效的行为迁移到正确 ownership 模型中。

## 11. 给大哥的拍板建议

大哥，这次建议不要批准“只做行为不变的小型架构清理”。那会把 2600 行函数拆成若干类，却保留同样的状态分裂和 bool 工作流。

建议批准一个明确的 Tracking V3 主干替换阶段：

1. 先让 `TrackingSession` 真正拥有 runtime、frame 和 accepted history。
2. 用唯一 `AcceptedFrameStore` 统一 tracking map、recovery map 和 final mesh 的输入真相。
3. 用 `TrackingModeStateMachine + AttemptPlanner + AttemptExecutor + CandidateSelector` 替换 `BasicTrackingPipeline::process()`。
4. 把 prior/fine/ReLOC 中的候选竞争全部移回 planner/selector，算法实现只做计算。
5. 最后让真实 CUDA map backend 接到 projection contract，而不是继续增加 `CudaTsdfSurfaceState*` 旁路。

这会是一次真正的内部大改，但仍然遵守最初边界：public API 不变、legacy 只作 adapter/对照、`PointImage/RangeImage` 不回 V3 core、ReLOC internals 不乱动。

最终判断：

> 5 月蓝图的方向没有失败；失败的是我们用“接口骨架已经存在”过早宣布架构完成。现在需要补上蓝图缺失的所有权、提交和 projection 设计，并删除两个月实验留下的兼容控制层。
