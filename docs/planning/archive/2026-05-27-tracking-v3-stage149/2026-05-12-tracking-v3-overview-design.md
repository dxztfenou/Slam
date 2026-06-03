# Tracking V3 概要设计草图

> 本文是 `2026-05-12-aggressive-tracking-refactor-plan.md` 的概要设计草图。目标是先把原主链路拆清楚，再画出新 tracking pipeline 的模块数据流。本文不进入实现代码。

> VSCode 预览说明：本文使用 Mermaid 绘图语法。若 VSCode Preview 中图表显示为代码块，通常是当前窗口处于 Restricted Mode，或未安装/启用 Mermaid Markdown 预览扩展。先点击 VSCode 顶部的 `Trust this window`，如果仍不渲染，再安装 `Markdown Preview Mermaid Support` 后重新打开 Preview。Markdown 源码本身已使用标准的 Mermaid 代码围栏。

> 2026-05-13 复审结论：概要设计方向仍然合理，但必须把 CUDA 数据驻留、LK 优先级、统一返回码和旧日志复用提升为第一阶段接口约束。否则后续 GPU 化、算法替换和 benchmark 诊断都会重新污染主链路。

> 2026-05-14 数据模型修正：原文把逐帧输入写成 `FrameBundle` / `PointImage`，这是设计缺口。Tracking V3 的规范数据模型改为 `SurfaceFrame` / `SurfaceView` / `SurfaceTensor` / `SurfaceStorage`；旧 `PointImage`、`RangeImage` 只能在 adapter 边界出现。持久地图单独定义为 `SurfaceMap` / `VolumetricSurfaceMap`，旧 `Octree<LeafTSDFTeeth>` 先作为 `LegacyOctreeTsdfBackend` 被包住，不能继续作为 V3 核心类型。

## 1. 原项目主链路问题

当前主 tracking 逻辑集中在 `src/Core/TeethSlam.cpp` 的 `track_and_fusion_thread_function()`，并且直接调用 `rayCast()`、`ParticleTrack`、`fine_regist()`、`feature_align_updata_dataForTrack()`、历史状态更新和 callback。

### 原链路简化图

```mermaid
flowchart TD
    Input["SlamBuffer ptrScanData"] --> Cast["dynamic_cast FusionData / ReturnData"]
    Cast --> State["Read and mutate TeethSLAM state"]
    State --> Ref["rayCast into _dataForTrack._referFrame"]
    Ref --> RelocGate{"refer valid enough?"}
    RelocGate -->|no| RelocPath["feature_align_updata_dataForTrack"]
    RelocGate -->|yes| Particle["ParticleTrack rough init"]
    RelocPath --> RelocParticle["ParticleTrack after ReLOC"]
    Particle --> Fine["fine_regist: IcpBaseOnCam"]
    RelocParticle --> Fine
    Fine --> Gates["Residual / jump / resume / anchor gates"]
    Gates -->|accept| Commit["push _rtRecord, update projectGuid, framePre"]
    Gates -->|reject| Fail["icpFailTime++, trackFailedOperator"]
    Fail --> RelocPath
    Commit --> Callback["success callback to fusion workers"]
    Fail --> CallbackFail["fail callback"]
```

### 原 worker/manager 协作图

```mermaid
flowchart TD
    API["SlamInterface"] --> Manager["FusionAlgoManagerTeeth"]
    Manager --> Slam["TeethSLAM"]
    Slam --> SuccessCb["success callback"]
    Slam --> FailCb["fail callback"]
    SuccessCb --> AddFrameWorker["AddFrameWorker"]
    AddFrameWorker --> FusionTrackWorker["FusionTrackWorker"]
    FusionTrackWorker --> History["record_track_result"]
    FusionTrackWorker --> PoseFusionWorker["PoseFusionWorker"]
    PoseFusionWorker --> RealtimeReg["RealtimeRegistWorker"]
    RealtimeReg --> ContinuousReg["ContinuousRegistration"]
    PoseFusionWorker --> ForceOpt["force_global_optimization"]
    Manager --> BatchOpt["global_optimization"]
    BatchOpt --> Slam
```

### 主要耦合点

1. `TeethSLAM` 同时拥有 frame 消费、reference 生成、粗跟踪、精跟踪、ReLOC 触发、状态提交和诊断日志。
2. reference 质量只在局部用 valid count 等指标间接判断，没有独立 `ReferenceQuality`。
3. 粗跟踪只有 `ParticleTrack` 一条主路径，LK / constant velocity / prior fusion 没有统一候选模型。
4. pose accept/reject 由 residual、jump、resume、anchor 等分散逻辑组成，缺少统一 `PoseValidator`。
5. ReLOC 内部不可轻易维护，但当前入口和 tracking 主链路强耦合。
6. 持续全局优化和最终全局优化分散在 `PoseFusionWorker`、`RealtimeRegistWorker`、`TeethSLAM::global_optimization()` 等路径中，触发语义不集中。

## 2. 新设计目标

1. 对外 API 不变。
2. tracking 内部改为显式 pipeline。
3. `raycast` 变成 `ReferenceProvider` 的一个实现，不再是不可替换核心。
4. LK 作为主要 motion prior 方向，ParticleTrack 作为 fallback。KLT 只保留为稀疏特征跟踪范式或旧称，不作为高于 LK 的独立优先级。
5. ReLOC 内部冻结，只保留 adapter 和触发入口。
6. 第一阶段只实现逐帧 tracking，但预留 `OptimizationScheduler`。

## 3. 新 Tracking Pipeline 数据流

```mermaid
flowchart TD
    Ingress["FrameIngressStage: ptrScanData to SurfaceFrame"] --> Preprocess["PreprocessStage: masks, depth, normals, weights"]
    Preprocess --> FrameQuality["FrameQualityEvaluator"]
    Preprocess --> ReferenceRequest["ReferenceRequest"]
    Preprocess --> PriorRequest["PriorRequest"]

    ReferenceRequest --> ReferenceProvider["ReferenceProvider"]
    ReferenceProvider --> RefResult["ReferenceResult + ReferenceQuality"]

    PriorRequest --> LK["LkMotionPrior: OpenCV calcOpticalFlowPyrLK"]
    PriorRequest --> CV["ConstantVelocityPrior"]
    PriorRequest --> ParticleFallback["ParticlePrior fallback"]
    LK --> PriorSet["MotionPriorCandidate set"]
    CV --> PriorSet
    ParticleFallback --> PriorSet

    RefResult --> Initializer["PoseInitializer"]
    PriorSet --> Initializer
    FrameQuality --> Initializer
    Initializer --> InitPose["Selected init pose + candidate scores"]

    InitPose --> FineAligner["FineAligner: ICP first, GICP later"]
    RefResult --> FineAligner
    Preprocess --> FineAligner
    FineAligner --> AlignResult["AlignmentResult"]

    AlignResult --> Validator["PoseValidator"]
    RefResult --> Validator
    PriorSet --> Validator
    FrameQuality --> Validator
    Validator --> Decision{"TrackingDecision"}

    Decision -->|accept| Commit["StateCommitStage"]
    Decision -->|reject recoverable| RelocAdapter["ReLOCAdapter trigger only"]
    Decision -->|reject skip| Drop["Drop or fail frame"]

    RelocAdapter --> LegacyReloc["Legacy ReLOC module"]
    LegacyReloc --> RelocResult["RelocResult"]
    RelocResult --> Validator

    Commit --> History["FrameHistory"]
    Commit --> MapUpdate["MapUpdateStage"]
    Commit --> Metrics["TrackingMetricsSink"]
    History --> OptScheduler["OptimizationScheduler"]
    Metrics --> OptScheduler
```

### CUDA/GPU 架构复审

当前仓库已经在 `TrackParameter` 中保留 `use_cuda`，并通过 `ParamsJson.cpp` 读取；但当前 `CMakeLists.txt` 只发现 OpenCV、Eigen、TBB、OpenMesh、VTK，没有 CUDA target、CUDAToolkit 或 `.cu` 源文件。因此本设计不能假设 CUDA 已经可编译，也不能把 CUDA 当成最后阶段再补的优化项。

结论：pipeline 方案仍然合理，前提是把 CPU/GPU 边界放进 stage contract。GPU 资源不应泄漏到 `SlamInterface` 或高层生命周期状态机里，而应集中在 `ComputeBackend` 和资源管理层。

```mermaid
flowchart LR
    SurfaceFrame["SurfaceFrame logical frame"] --> Storage["SurfaceStorage"]
    Storage --> CpuView["Cpu SurfaceView"]
    Storage --> GpuView["optional CUDA SurfaceView"]
    BackendSelect{"ComputeBackend"}
    CpuView --> BackendSelect
    GpuView --> BackendSelect
    BackendSelect -->|CPU| CpuBackend["CpuBackend"]
    BackendSelect -->|CUDA| CudaBackend["CudaBackend"]
    CudaBackend --> Stream["CudaStreamContext"]
    CudaBackend --> DeviceCache["DeviceFrameCache"]
    CudaBackend --> GpuMemory["GpuResourceManager"]
    DeviceCache --> Stages["Reference / LK / Align stages"]
    CpuBackend --> Stages
    GpuMemory --> Fallback{"allocation or device failure"}
    Fallback -->|recoverable| CpuBackend
    Fallback -->|not recoverable| Status["TrackingStatusCode::DeviceMemory or DeviceUnavailable"]
```

设计要求：

- `SurfaceFrame` 是单帧逻辑实体，不直接把 CUDA 类型暴露给 public API。
- `SurfaceStorage` 管理 attribute tensor 的 CPU / CUDA 驻留；`SurfaceView` 只表达非拥有视图，显存所有权由 `GpuResourceManager` 或 `DeviceFrameCache` 管。
- 每个 stage 明确输入输出驻留位置：host-only、device-preferred、device-required、host-output。
- 第一阶段可以只实现 CPU backend，但接口必须能表达 CUDA backend，否则后续 GPU 化会破坏 pipeline 边界。
- OpenCV CUDA 能否用于 LK、raycast 替代或 ICP acceleration，需要在实现前单独确认本机 OpenCV 4.5.3 是否带 CUDA 模块。

## 4. 核心数据对象

### `SurfaceFrame`

`SurfaceFrame` 是 Tracking V3 的逐帧规范数据实体。它不是 `PointImage`，也不是 `RangeImage` 的新名字；它只表达“当前帧有哪些表面属性、这些属性在哪里、这些属性如何被后续 stage 读取”。

必须包含：

- frame id
- timestamp
- camera intrinsics / sampling / image extent
- scanner source metadata
- current pose estimate / committed pose slot
- `SurfaceStorage`：当前帧所有 attribute tensor 的 owner
- `FrameResidency`：HostOnly / DeviceAvailable / DevicePreferred / DeviceRequired

### `SurfaceView`

`SurfaceView` 是非拥有视图，用于 stage 输入输出。它只描述 attribute 的指针、shape、stride、数据类型和驻留位置，不拥有内存。

第一批 attribute key：

| key | shape | 含义 |
|---|---|---|
| `positions` | `[height,width,3]` 或 `[N,3]` | 3D 点 |
| `normals` | `[height,width,3]` 或 `[N,3]` | 法向 |
| `colors` | `[height,width,3]` 或 `[N,3]` | 颜色，可选 |
| `confidence` | `[height,width]` 或 `[N]` | 点可靠性 / 权重 |
| `labels` | `[height,width]` 或 `[N]` | AI 标签 / mask |
| `validity` | `[height,width]` 或 `[N]` | 有效点 mask |
| `uv` | `[N,2]` | packed 点的原始像素位置 |

### `SurfaceTensor` / `SurfaceStorage`

`SurfaceTensor` 是轻量 attribute descriptor，描述 element type、shape、stride、device kind 和 data pointer。`SurfaceStorage` 负责这些 tensor 的生命周期，并通过 `ComputeBackend` / `DeviceFrameCache` 做 CPU / CUDA 驻留转换。

原则：

- canonical 数据模型不直接依赖 Open3D、PCL、`PointImage` 或 `RangeImage`。
- Open3D tensor point cloud 可以作为 adapter / backend 启发，但不能成为 V3 核心 ownership 模型。
- `PointImage` 输入经 `LegacyPointImageSurfaceAdapter` 转成 `SurfaceFrame`。
- `RangeImage` 只在旧全局优化 adapter 边界出现，不再作为 tracking pipeline 的中间必经类型。

### 已删除的 `FrameBundle` 临时外壳

`FrameBundle` 已在阶段 91 删除。当前 V3 逐帧契约只允许使用 `SurfaceFrame` / `SurfaceStorage` / `SurfaceView`，不再保留临时 `FrameBundle` 入口。后续若真实 scanner ingress 需要兼容旧数据，只能通过 `ScannerSurfaceFrameAdapter` / `SurfaceFrameSource` 转成 `SurfaceFrame`，不能重新引入 `PointImage` 指针式 frame 壳。

### `SurfaceMap` / `VolumetricSurfaceMap`

`SurfaceFrame` 只解决逐帧输入；旧 `src/Octree` 的替代对象是持久地图层，不是逐帧数据类型。

`SurfaceMap` 是 tracking 侧看到的地图接口：

- `integrate(const SurfaceFrame&, const Pose&)`
- `buildReference(const ReferenceRequest&)`
- `querySurface(...)` / `queryTsdf(...)`
- `extractMesh(...)`
- `snapshot()` / `rollback()`，用于 pause / optimization / refusion 边界

`VolumetricSurfaceMap` 是第一版持久地图实现方向，后端通过 `SurfaceMapBackend` 插拔。

后端策略：

| 后端 | 角色 | 第一阶段动作 |
|---|---|---|
| `LegacyOctreeTsdfBackend` | 包装 `FusionTsdf<LeafTSDFTeeth>` / `Octree<LeafTSDFTeeth>` | 作为 adapter 保留，不把 Octree 暴露给 V3 pipeline |
| `Open3DVoxelBlockGridBackend` | 基于 Open3D Tensor / `VoxelBlockGrid` 的候选替代 | 先列入依赖预研，不在数据模型未定时硬接 CMake |
| `CudaTsdfBackend` | 后续自研 CUDA TSDF / surfel map | 只保留接口可能性 |

旧 `Octree` 的事实职责包括稀疏体素索引、TSDF 值和权重、颜色、AI flag、scanTime、lock/update/valid flags、middle-node 邻接加速、raycast 查询、marching-cubes runtime id/cache。因此它不能被 `PointCloud` 或单帧 tensor 直接替代；必须被放进地图 backend 边界内逐步替换。

### `TrackingStatusCode` 与 `TrackingResult<T>`

Tracking V3 内部模块统一返回负数状态码，外部 `SlamInterface` 的 bool / public API 保持不变，由 facade 做映射。

```cpp
enum class TrackingStatusCode : int32_t {
    Ok = 0,
    ComputeFailed = -1,
    InvalidInput = -2,
    HostMemory = -3,
    DeviceMemory = -4,
    DeviceUnavailable = -5,
    Timeout = -6,
    Cancelled = -7,
    NotImplemented = -8,
    LegacyModuleFailed = -9,
};

struct TrackingError {
    TrackingStatusCode code = TrackingStatusCode::Ok;
    std::string module;
    std::string reason;
    int legacyCode = 0;
};

template <class T>
struct TrackingResult {
    TrackingStatusCode code = TrackingStatusCode::Ok;
    T value{};
    TrackingError error{};

    explicit operator bool() const noexcept {
        return code == TrackingStatusCode::Ok;
    }
};
```

旧 `RetVal` 是 `uint32_t` 正向枚举，旧 registration / ReLOC 里也存在 raw negative int。不要第一阶段全局改旧返回值；应新增 adapter，把 `RetVal_OK`、`RetVal_ILLEGAL_INPUT`、`RetVal_NOT_ENOUGH_MEMORY`、旧 `-1/-2/-3/-4` 等映射到 Tracking V3 状态码。

### `ReferenceRequest`

描述本帧需要怎样的地图参考：

- current predicted pose
- last accepted pose
- prior candidates
- guide frame availability
- mode: normal / resume / after ReLOC / after optimization

### `ReferenceResult`

由 `ReferenceProvider` 输出：

- reference frame 或 map association view
- source: tsdf raycast / surfel / mesh patch / cached
- quality: valid count, overlap estimate, hole ratio, normal consistency, initial residual
- diagnostic reason

### `MotionPriorCandidate`

由 LK、constant velocity、Particle fallback 等输出：

- pose
- source
- confidence
- inlier ratio
- reprojection error
- forward-backward error
- rough residual
- failure reason

### `AlignmentResult`

由 fine aligner 输出：

- final pose delta
- residual
- overlap
- corr count
- ICP ret
- iteration count
- timing
- stable flag

### `TrackingDecision`

统一裁决结果：

- accepted / rejected / needs ReLOC / dropped
- final pose
- rejection reason
- selected prior source
- selected reference source
- metrics snapshot

### `OptimizationEvent`

传给 `OptimizationScheduler`：

- frame accepted
- tracking risk detected
- possible loop cue
- path error too large
- frame count threshold reached
- stop / finish requested

## 5. ReferenceProvider 插拔关系

```mermaid
classDiagram
    class ReferenceProvider {
        <<interface>>
        +buildReference(request) ReferenceResult
    }

    class TsdfRaycastReferenceProvider {
        +buildReference(request) ReferenceResult
    }

    class LocalSurfelReferenceProvider {
        +buildReference(request) ReferenceResult
    }

    class MeshPatchReferenceProvider {
        +buildReference(request) ReferenceResult
    }

    class CachedReferenceProvider {
        +buildReference(request) ReferenceResult
    }

    ReferenceProvider <|.. TsdfRaycastReferenceProvider
    ReferenceProvider <|.. LocalSurfelReferenceProvider
    ReferenceProvider <|.. MeshPatchReferenceProvider
    ReferenceProvider <|.. CachedReferenceProvider
```

第一阶段使用 `TsdfRaycastReferenceProvider` 包装原 `rayCast()`。替换 raycast 时，只替换 provider，不改 tracking pipeline。

## 6. MotionPriorEstimator 数据流

```mermaid
flowchart LR
    FramePair["previous/current image and depth"] --> LK["OpenCV calcOpticalFlowPyrLK"]
    LK --> LkQuality["FB error, track count, inlier ratio"]
    LkQuality -->|good| LkPose["LK pose candidate"]
    LkQuality -->|bad| Particle["ParticleTrack fallback"]
    Velocity["last poses"] --> CV["Constant velocity candidate"]
    Particle --> ParticlePose["Particle pose candidate"]
    LkPose --> CandidateSet["MotionPriorCandidate set"]
    CV --> CandidateSet
    ParticlePose --> CandidateSet
    CandidateSet --> Selector["PoseInitializer selects candidate"]
```

## 7. ReLOC 边界

ReLOC 不进入本轮重写范围。新系统只拥有一个薄 adapter：

```mermaid
flowchart TD
    Validator["PoseValidator rejects frame"] --> TriggerPolicy["ReLOCTriggerPolicy"]
    TriggerPolicy -->|request| Adapter["ReLOCAdapter"]
    Adapter --> Legacy["Legacy ReLOC internals"]
    Legacy --> Result["RelocResult: pose, success, diagnostics"]
    Result --> Validator
    TriggerPolicy -->|no request| Drop["drop or wait next frame"]
```

允许修改：
- 触发条件
- 输入数据封装
- 输出结果接入
- 日志和 metrics

不允许作为常规计划修改：
- LRF
- Hough
- RANSAC
- 候选生成内部细节

已知风险：冻结 ReLOC 内部能降低第一阶段维护风险，但也意味着当前 `candidateCount=1`、候选几何质量不足的问题不会被根治。第二阶段必须单独评估是否允许最小化触碰候选输出，例如只增加 top-k 候选导出和候选质量日志；如果仍不可维护，应把 ReLOC 重写列为后续独立项目，而不是把它混进 Tracking V3 第一阶段。

## 8. OptimizationScheduler 接口草图

第一阶段只保留优化接口、参数模式和事件字段，不实际触发优化 backend。当前阶段目标仍是逐帧 tracking 闭环；`FrameCountThreshold`、路径误差过大、疑似回环、连续低 overlap 都只作为后续增量优化触发来源的 TODO，不进入第一阶段执行路径。`FinishRequested` / `StopRequested` 只记录优化模式和期望行为，不阻塞 tracking 验证。

```mermaid
flowchart TD
    Commit["Accepted frame committed"] --> Event["OptimizationEvent"]
    Metrics["TrackingMetrics"] --> Event
    Event --> Scheduler["OptimizationScheduler"]
    Scheduler --> Trigger{"Trigger condition"}
    Trigger -->|none| Continue["continue tracking"]
    Trigger -->|future frame threshold TODO| ContinuousReq["requestContinuousOptimization interface only"]
    Trigger -->|future path error TODO| ContinuousReq
    Trigger -->|future loop cue TODO| ContinuousReq
    Trigger -->|future stop or finish mode| BatchReq["requestBatchEndOptimization interface only"]
    ContinuousReq --> ContinuousBackend["ContinuousOptimizationBackend"]
    BatchReq --> BatchBackend["BatchEndOptimizationBackend"]
    ContinuousBackend --> ApplyDelta["apply optimized pose deltas"]
    BatchBackend --> ApplyFinal["apply final optimized history"]
```

建议接口：

```cpp
class OptimizationScheduler {
public:
    TrackingStatusCode notifyFrameAccepted(const TrackingFrameRecord& frame,
                                           const TrackingDecision& decision,
                                           const TrackingMetrics& metrics);

    TrackingStatusCode notifyTrackingRisk(const TrackingRiskEvent& event);
    TrackingStatusCode notifyLoopCue(const LoopCue& cue);
    TrackingStatusCode notifyFinishRequested();
    TrackingStatusCode notifyStopRequested();
    TrackingStatusCode setOptimizationMode(OptimizationMode mode);

    TrackingResult<std::optional<OptimizationRequest>> pollRequest();

    TrackingStatusCode markOptimizationStarted(const OptimizationRequest& request);
    TrackingStatusCode markOptimizationFinished(const OptimizationResult& result);
};
```

两种 backend：

- `BatchEndOptimizationBackend`：对应主线全部扫描完毕后一次性优化。
- `ContinuousOptimizationBackend`：对应主线扫描过程中持续触发模式。

优化模式参数只定义语义，不在当前阶段设计算法：

| 模式 | 扫描中增量优化 | 停止/结束收尾优化 | `stop()` 行为 |
|---|---|---|---|
| `00` | 关闭 | 关闭 | 立刻停止，不触发优化 |
| `01` | 关闭 | 开启全量 batch | `stop()` 触发一次全局优化，用户等待 |
| `10` | 开启 | 关闭全量 batch | 扫描中后台增量优化；`stop()` 只允许当前优化计算结束，不再调用所有帧优化；剩余未优化帧快速对齐到已优化帧 |
| `11` | 开启 | 开启尾部优化 | 扫描中后台增量优化；`stop()` 对未处理帧做收尾优化，用户等待，但等待时间应明显少于 `01` |

第一阶段只需要让 `OptimizationScheduler` 能保存这个模式、记录 `finish/stop` 事件和输出日志；不调用 batch / continuous backend。

触发策略预留：

- frame count threshold
- cumulative path error
- local drift risk
- loop cue
- repeated low overlap
- stop / finish

## 9. Pipeline 与 worker/manager 的替代建议

当前 worker/manager 的问题是多对象互相回调、状态分散、触发语义不集中。建议采用：

```text
Public API facade
-> ScanLifecycleStateMachine
-> TrackingPipeline
-> OptimizationScheduler
-> ResultPublisher
```

第一阶段并发策略：

- 保留单 tracking consumer，先跑通语义。
- 用 bounded queue 接住帧输入。
- metrics 和 optimization event 走 side-channel。
- 不急着引入复杂并发图。

中期可评估：

- `oneapi::tbb::flow::graph` 作为 pipeline 调度。
- 独立 optimization worker，只消费 `OptimizationRequest`。
- ReferenceProvider 质量评估可并行化，但不要影响第一阶段闭环。

## 10. 第一阶段落地顺序

1. 先写 `tracking_v3` 概要接口和 runner，不接算法。
2. 接 `FrameIngressStage`，把 `ptrScanData` 通过 legacy adapter 转成 `SurfaceFrame`。
3. 接 `TsdfRaycastReferenceProvider`，只是包原 raycast。
4. 接 `MotionPriorEstimator`，LK 输出可先只做诊断，Particle fallback 保证可跑。
5. 接 `FineAligner`，包装原 ICP。
6. 接 `PoseValidator`，把原 residual/jump/resume/anchor gate 收口成 reason code。
7. 接 `ReLOCAdapter`，只做触发入口和结果接入。
8. 接 `OptimizationScheduler`，先记录事件，不实际优化。
9. 输出 per-frame structured metrics。

## 11. 本轮结论

原项目的问题是控制流和状态所有权混乱，不只是算法落后。新设计应先把 tracking 数据流拆成稳定接口，再替换 raycast、ParticleTrack、ICP 或全局优化 backend。

`OptimizationScheduler` 必须从第一阶段就存在，否则后面再接 continuous optimization 会重新污染 tracking 主链路。

## 12. 更细一层的模块草图

本节把上一版大图拆到“开发前概要设计”层级。这里仍然不写 C++ 实现，只明确后续代码应落在哪些模块、每个模块的输入输出是什么。

### 建议目录结构

```text
src/
  TrackingV3/
    TrackingFacade.h/.cpp
    TrackingSession.h/.cpp
    ScanLifecycleStateMachine.h/.cpp
    Surface/
      SurfaceFrame.h
      SurfaceView.h
      SurfaceTensor.h
      SurfaceStorage.h
      LegacyPointImageSurfaceAdapter.h/.cpp
      LegacyRangeImageSurfaceAdapter.h/.cpp
    Map/
      SurfaceMap.h
      SurfaceMapTypes.h
      LegacyOctreeTsdfBackend.h/.cpp
      Open3DVoxelBlockGridBackend.h/.cpp
    TrackingTypes.h
    TrackingStatusCode.h
    FrameIngressStage.h/.cpp
    PreprocessStage.h/.cpp
    FrameQualityEvaluator.h/.cpp
    Backend/
      ComputeBackend.h
      CpuBackend.h/.cpp
      CudaBackend.h/.cpp
      GpuResourceManager.h/.cpp
      DeviceFrameCache.h/.cpp
      CudaStreamContext.h
    Reference/
      ReferenceProvider.h
      TsdfRaycastReferenceProvider.h/.cpp
      CachedReferenceProvider.h/.cpp
    Prior/
      MotionPriorEstimator.h
      LkMotionPrior.h/.cpp
      ConstantVelocityPrior.h/.cpp
      ParticleMotionPriorAdapter.h/.cpp
    Align/
      FineAligner.h
      IcpFineAlignerAdapter.h/.cpp
    Validate/
      PoseValidator.h/.cpp
      TrackingRiskPolicy.h/.cpp
    Recovery/
      ReLOCAdapter.h/.cpp
      ReLOCTriggerPolicy.h/.cpp
    Optimization/
      OptimizationScheduler.h/.cpp
      OptimizationTypes.h
      BatchEndOptimizationBackend.h
      ContinuousOptimizationBackend.h
    History/
      FrameHistory.h/.cpp
    Source/
      FrameSourceDiagnostics.h
      SurfaceFrameSource.h
      SyntheticSurfaceFrameSource.h/.cpp
      ScannerSurfaceFrameSource.h/.cpp
    Metrics/
      TrackingMetricsSink.h/.cpp
      TrackingLogSchema.md
tools/
  tracking_v3_runner/
    TrackingV3Runner.cpp
```

第一阶段可以先少建文件，但接口边界应按这个方向设计。尤其是 `Reference/`、`Prior/`、`Recovery/`、`Optimization/` 不要再塞回 `TeethSLAM`。

### 模块依赖图

```mermaid
flowchart TD
    PublicAPI["SlamInterface public API"] --> Facade["TrackingFacade"]
    Facade --> Lifecycle["ScanLifecycleStateMachine"]
    Lifecycle --> Session["TrackingSession"]
    Session --> Ingress["FrameIngressStage"]
    Session --> PipelineEntry["TrackingPipeline orchestrator"]
    Session --> Scheduler["OptimizationScheduler"]
    Session --> Backend["ComputeBackend"]
    Backend --> CpuBackend["CpuBackend"]
    Backend --> CudaBackend["CudaBackend"]
    CudaBackend --> GpuResources["GpuResourceManager"]

    subgraph PipelineGroup["TrackingPipeline"]
        Preprocess["PreprocessStage"]
        Quality["FrameQualityEvaluator"]
        Ref["ReferenceProvider"]
        Prior["MotionPriorEstimator"]
        Init["PoseInitializer"]
        Align["FineAligner"]
        Validate["PoseValidator"]
        Commit["StateCommitStage"]
    end

    Ingress --> Preprocess
    PipelineEntry --> Preprocess
    Backend --> Preprocess
    Backend --> Ref
    Backend --> Prior
    Backend --> Align
    Preprocess --> Quality
    Preprocess --> Ref
    Preprocess --> Prior
    Ref --> Init
    Prior --> Init
    Quality --> Init
    Init --> Align
    Ref --> Align
    Align --> Validate
    Validate --> Commit
    Validate --> Recovery["ReLOCAdapter"]
    Recovery --> Validate
    Commit --> History["FrameHistory"]
    Commit --> Metrics["TrackingMetricsSink"]
    History --> Scheduler
    Metrics --> Scheduler
```

## 13. 单帧时序草图

```mermaid
sequenceDiagram
    participant Host as Host / scanner software
    participant API as SlamInterface
    participant Facade as TrackingFacade
    participant Session as TrackingSession
    participant Ref as ReferenceProvider
    participant Prior as MotionPriorEstimator
    participant Align as FineAligner
    participant Validator as PoseValidator
    participant Reloc as ReLOCAdapter
    participant Commit as StateCommitStage
    participant Opt as OptimizationScheduler

    Host->>API: InputFrameMat / buffer frame
    API->>Facade: enqueue frame
    Facade->>Session: processNextFrame()
    Session->>Session: FrameIngressStage builds SurfaceFrame
    Session->>Ref: buildReference(request)
    Session->>Prior: estimate(frame, history, reference quality)
    Ref-->>Session: ReferenceResult
    Prior-->>Session: MotionPriorCandidate set
    Session->>Align: align(frame, reference, selected prior)
    Align-->>Session: AlignmentResult
    Session->>Validator: decide(alignment, prior, reference, frame quality)
    alt accepted
        Validator-->>Commit: TrackingDecision accepted
        Commit->>Commit: update pose, history, map input
        Commit->>Opt: notifyFrameAccepted(record, metrics)
    else recoverable rejection
        Validator-->>Reloc: ReLOCRequest
        Reloc->>Reloc: call legacy ReLOC internals
        Reloc-->>Validator: RelocResult
        Validator-->>Commit: accepted or failed after ReLOC
        Commit->>Opt: notifyFrameAccepted or notifyTrackingRisk
    else dropped
        Validator-->>Opt: notifyTrackingRisk(reason)
    end
```

这个时序保留了现有“失败后触发 ReLOC，再回到精配准裁决”的产品语义，但把 ReLOC 变成恢复适配器，不让它继续直接污染主 tracking 控制流。

## 14. 对外 API 到生命周期状态机

当前 `SlamInterface::Start()`、`Pause()`、`Finish()`、`Stop()` 已经承担外部协议。新设计不改变这些入口，只把内部调用从 worker/manager 隐式状态迁移到显式状态机。

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Initializing: Init(json)
    Initializing --> Ready: params loaded and session created
    Ready --> Running: start()
    Running --> PauseOptimizing: pause()
    PauseOptimizing --> Paused: batch optimization committed
    Paused --> Running: start() or resume()
    Running --> Finishing: finish(timeout)
    Finishing --> Running: drained, session remains alive
    Finishing --> Running: timeout, skip finalization
    Running --> Stopping: stop()
    Paused --> Stopping: stop()
    Stopping --> Idle: release session
```

第一阶段可以保留现有 `SlamInterface` 类不动，只在内部挂接 `TrackingFacade`。但设计上要明确：`Start()` 不应该再直接散落创建多个 worker；它应该请求 state machine 进入 `Running`，由 session 负责启动 pipeline。

## 15. 关键接口草案

这些接口只是概要设计，后续实现时再落成 `.h/.cpp`。

### `TrackingFacade`

```cpp
class TrackingFacade {
public:
    TrackingStatusCode init(const FusionParIScan& params);
    TrackingStatusCode start();
    TrackingStatusCode pause();
    TrackingStatusCode finish(int timeoutMs);
    TrackingStatusCode stop();
    TrackingStatusCode enqueueFrame(ptrScanData frame);
    TrackingStatusCode requestGlobalOptimization(OptimizationMode mode, OptimizationReason reason);
};
```

职责：保持宿主协议不变，把外部调用翻译为生命周期事件和 pipeline 输入。它不拥有算法细节。外层 `SlamInterface::Start()` / `Stop()` 等仍可返回原有 bool，内部通过 `TrackingStatusCode` 记录精确失败原因。

### `TrackingSession`

```cpp
class TrackingSession {
public:
    TrackingResult<TrackingDecision> processFrame(ptrScanData frame);
    TrackingStatusCode applyOptimizationResult(const OptimizationResult& result);
    const TrackingSessionState& state() const;
};
```

职责：单帧 tracking 的编排者。它可以调用各 stage，但不直接写具体 raycast、LK、ICP、ReLOC 内部算法。

### `ReferenceProvider`

```cpp
class ReferenceProvider {
public:
    virtual ~ReferenceProvider() = default;
    virtual TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) = 0;
};
```

第一版 `TsdfRaycastReferenceProvider` 包装当前 `rayCast()` / `_fusionAttach->raycast_teeth(...)`；后续 raycast 可替换，但 `ReferenceResult` 口径不变。

### `MotionPriorEstimator`

```cpp
class MotionPriorEstimator {
public:
    virtual ~MotionPriorEstimator() = default;
    virtual TrackingResult<std::vector<MotionPriorCandidate>> estimate(const PriorRequest& request) = 0;
};
```

第一版建议组合：
- `LkMotionPrior`：OpenCV `calcOpticalFlowPyrLK` 主候选。
- `ConstantVelocityPrior`：低成本补充候选。
- `ParticleMotionPriorAdapter`：包装旧 `ParticleTrack`，仅作为 fallback 和对照。

### `ComputeBackend`

```cpp
enum class FrameResidency {
    HostOnly,
    DeviceAvailable,
    DevicePreferred,
    DeviceRequired,
};

struct ComputeContext {
    FrameResidency requestedResidency = FrameResidency::HostOnly;
    bool allowCpuFallback = true;
};

class ComputeBackend {
public:
    virtual ~ComputeBackend() = default;
    virtual TrackingStatusCode prepareFrame(SurfaceFrame& frame,
                                            const ComputeContext& context) = 0;
    virtual TrackingStatusCode releaseFrame(SurfaceFrame& frame) = 0;
    virtual bool isDeviceBackend() const = 0;
};
```

第一阶段建议只落 `CpuBackend` 和 `CudaBackend` 占位。`CudaBackend` 可以先返回 `DeviceUnavailable`，但接口必须存在，并由 `TrackParameter.use_cuda` 控制 backend 选择和 fallback 行为。

### `FineAligner`

```cpp
class FineAligner {
public:
    virtual ~FineAligner() = default;
    virtual TrackingResult<AlignmentResult> align(const AlignmentRequest& request) = 0;
};
```

第一版 `IcpFineAlignerAdapter` 包装现有 `IcpBaseOnCam::realTime_icp_and_check_teeth(...)`，把 `RetVal`、residual、overlap、corr count、耗时等统一到 `AlignmentResult`。

### `PoseValidator`

```cpp
class PoseValidator {
public:
    TrackingResult<TrackingDecision> decide(const ValidationInput& input);
};
```

它集中承接现有散落逻辑：residual gate、jump gate、resume guard、anchor guard、reference quality gate、prior quality gate。输出必须包含 reason code。

### `ReLOCAdapter`

```cpp
class ReLOCAdapter {
public:
    TrackingResult<RelocResult> tryRecover(const RelocRequest& request);
};
```

只允许接触旧 ReLOC 的入口、输入封装、输出接入和日志。`LRF / Hough / RANSAC / 候选生成内部` 继续冻结。

风险记录：这个冻结边界不解决 ReLOC 候选数量和候选质量问题。第一阶段只保证 Tracking V3 可以通过 adapter 触发、接收、记录 ReLOC 结果；第二阶段如果恢复能力仍弱，应优先评估 top-k 候选导出或替代 ReLOC 方案，而不是继续在触发阈值上打补丁。

### `OptimizationScheduler`

```cpp
class OptimizationScheduler {
public:
    TrackingStatusCode notifyFrameAccepted(const TrackingFrameRecord& frame,
                                           const TrackingDecision& decision,
                                           const TrackingMetrics& metrics);

    TrackingStatusCode notifyTrackingRisk(const TrackingRiskEvent& event);
    TrackingStatusCode notifyLoopCue(const LoopCue& cue);
    TrackingStatusCode notifyFinishRequested();
    TrackingStatusCode notifyStopRequested();
    TrackingStatusCode setOptimizationMode(OptimizationMode mode);

    TrackingResult<std::optional<OptimizationRequest>> pollRequest();
    TrackingStatusCode markStarted(const OptimizationRequest& request);
    TrackingStatusCode markFinished(const OptimizationResult& result);
};
```

第一阶段只要能记录事件、保存优化模式、保留 `BatchEndOptimization` / `ContinuousOptimization` 两类请求接口即可，不要求生成真实可执行请求，更不能调用优化 backend。

后续增量优化的触发来源包括但不限于：帧数阈值、路径误差过大、疑似回环、连续低 overlap、手动 stop/finish。`FrameCountThreshold` 只是其中一种，不应在第一阶段被特殊实现或默认开启。

### 日志策略

不重构日志框架。Tracking V3 继续使用旧项目 `LogInfo`、`LogWarn`、`LogError`、`LogDebug`、`LogTrace`，由 runner 或宿主维持默认 info 等级。

info 级只建议输出：

- session 生命周期：init/start/pause/finish/stop。
- frame source 摘要：sourceFrames、sourceExhausted、sourceFailures、sourceSynthetic、sourceLegacyPoint、sourceLegacyRange、sourceUnknown；这是每次 run 的结构化摘要，不是逐帧 info，由 `FrameSourceDiagnostics` 这类 typed value object 汇总后再通过 `frameSourceDiagnosticValues()` helper 输出。
- 每帧 summary：frameId、statusCode、priorSource、referenceSource、residual、overlap、decisionReason。
- OptimizationScheduler 触发：mode、reason、frameId、threshold、requestId。
- ReLOC adapter 尝试结果：triggerReason、candidateCount、selectedDelta、result。
- backend 切换：CPU / CUDA 选择、CUDA 不可用时 fallback。

warn 级输出 recoverable 异常，例如低 overlap、reference 不足、LK 质量不足、ReLOC 失败、CPU fallback。error 级只输出输入异常、CPU 内存、CUDA 显存、旧模块不可恢复失败。per-candidate、per-iteration、per-point 细节只能放在 debug/trace，或用采样/开关控制，避免默认 info 刷屏。

第一阶段需要单独沉淀 `docs/planning/TrackingLogSchema.md`，把字段名、info/warn/error/debug/trace 边界、采样开关和禁止刷屏规则写成实现前置约束。

## 16. OptimizationScheduler 事件流

```mermaid
flowchart TD
    Accepted["TrackingDecision accepted"] --> Metrics["TrackingMetrics snapshot"]
    Rejected["TrackingDecision rejected"] --> Risk["TrackingRiskEvent"]
    Reloc["ReLOC result"] --> Risk
    Metrics --> Scheduler["OptimizationScheduler"]
    Risk --> Scheduler
    LoopCue["Loop cue detector"] --> Scheduler
    Finish["finish or stop requested"] --> Scheduler

    Scheduler --> Decide{"scheduler policy"}
    Decide -->|no trigger| None["No request"]
    Decide -->|future frame threshold TODO| Continuous["ContinuousOptimization interface"]
    Decide -->|future path error TODO| Continuous
    Decide -->|future loop cue TODO| Continuous
    Decide -->|future repeated low overlap TODO| Continuous
    Decide -->|future finish or stop mode| Batch["BatchEndOptimization interface"]

    Continuous --> ContinuousBackend["ContinuousOptimizationBackend"]
    Batch --> BatchBackend["BatchEndOptimizationBackend"]
    ContinuousBackend --> ApplyDelta["Apply optimized pose delta to session"]
    BatchBackend --> FinalHistory["Finalize optimized frame history"]
```

建议第一阶段事件字段：

| 事件 | 来源 | 主要字段 | 第一阶段动作 |
|---|---|---|---|
| `FrameAccepted` | `StateCommitStage` | frameId、pose、priorSource、referenceSource、residual、overlap | 记录，不触发优化 |
| `FrameCountThreshold` | `OptimizationScheduler` | frameId、acceptedFrameCount、threshold | TODO：只保留字段，不触发 |
| `TrackingRisk` | `PoseValidator` | reason、frameId、corrCount、largeJump、lowOverlap | 记录，不阻塞 |
| `LoopCue` | 预留 detector | candidateFrameId、score、poseDelta | 只记日志 |
| `FinishRequested` | public API | timeout、optimizationMode | 记录期望行为，不触发优化 |
| `StopRequested` | public API | reason、optimizationMode | 记录期望行为，不触发优化 |

## 17. 旧逻辑迁移表

| 当前位置 | 当前职责 | 新模块 | 处理策略 |
|---|---|---|---|
| `SlamInterface::Start/Pause/Finish/Stop` | 对外生命周期入口 | `TrackingFacade` + `ScanLifecycleStateMachine` | 保留入口语义，内部改派发 |
| `FusionAlgoManagerTeeth::ini` | 创建 worker、绑定 callback、连接 force optimization | `TrackingFacade` wiring | 降级为兼容层或被 facade 接管 |
| `TeethSLAM::track_and_fusion_thread_function()` | frame 消费、raycast、Particle、ICP、ReLOC、commit | `TrackingSession` + pipeline stages | 拆解，不再作为长期主链路 |
| `TeethSLAM::rayCast()` | TSDF raycast reference | `TsdfRaycastReferenceProvider` | 第一阶段包装，后续可替换 |
| `ParticleTrack::partical_track_teeth()` | 粗跟踪初值 | `ParticleMotionPriorAdapter` | fallback，不再唯一主路径 |
| `IcpBaseOnCam::realTime_icp_and_check_teeth()` | 精配准与部分稳定性判断 | `IcpFineAlignerAdapter` | 包装并标准化结果 |
| `feature_align_updata_dataForTrack()` | ReLOC 触发、raycast、Particle、fine ICP | `ReLOCAdapter` + `PoseValidator` | 只保留入口调用，内部冻结 |
| `FusionAlgoManagerTeeth::record_track_result()` | 历史帧记录与 PointImage cache | `SurfaceFrameStore` / `FrameHistory` | 保留单记录思想，但通过 legacy adapter 写入规范帧记录，避免双池漂移 |
| `FusionTsdf<LeafTSDFTeeth>` / `Octree<LeafTSDFTeeth>` | TSDF 稀疏体素地图、raycast、MC 输出 | `SurfaceMapBackend` / `LegacyOctreeTsdfBackend` | 第一阶段包装为地图 backend，后续可替换为 Open3D VoxelBlockGrid 或 CUDA TSDF |
| `PoseFusionWorker::add_frames_from_buffer()` | 喂 ContinuousRegistration 并记录历史 | `OptimizationScheduler` + backend | 拆为事件、backend、history commit |
| `RealtimeRegistWorker::need_update/apply_optimization_update()` | 持续优化 pending update | `ContinuousOptimizationBackend` | 作为参考实现接入 |
| `TeethSLAM::global_optimization()` | batch direct optimization 与 re-fusion | `BatchEndOptimizationBackend` | 后续接入，不在第一阶段深改 |
| `TrackParameter.use_cuda` | 已有 GPU 开关参数 | `ComputeBackend` selection | 保留参数语义，新增 CPU/CUDA backend 显式选择 |
| `src/Utils/RetVal.h` | 旧正向返回枚举 | `TrackingStatusCode` adapter | 不直接改旧枚举，新增映射层 |
| `LogInfo` / `LogWarn` / `LogError` | 旧日志方法 | `TrackingMetricsSink` + stage logs | 继续沿用，不引入新日志框架 |

## 18. Runner 与 CMake 草图

第一阶段建议新建 standalone runner，但不改变宿主 API：

```text
SlamSample-like replay
  -> Load algPara.json with existing ParamsJson path
  -> Init public SlamInterface
  -> Start
  -> feed frames
  -> Finish
  -> optional GlobalOptimization
  -> Stop
  -> emit tracking_v3 metrics
```

CMake 计划：

```cmake
target_include_directories(Slam PRIVATE
    "D:/code/ThirdPartyLibraries/json-3.12.0/single_include/nlohmann"
)
```

注意：当前仓库已经 `find_package(OpenCV 4.5.3 REQUIRED)`、`find_package(Eigen3 REQUIRED)`、`find_package(TBB REQUIRED)`，所以 LK、PnP、Eigen 求解和未来 TBB pipeline 都有本机依赖基础。nlohmann 路径按用户要求在未来 CMake 变更中补齐，不在本概要设计阶段直接修改。

CUDA 计划：

```cmake
# 后续实现阶段再启用，概要设计阶段不直接修改 CMake。
find_package(CUDAToolkit)
# enable_language(CUDA) 或单独 CUDA target 需在确认本机 toolchain 后决定。
```

CUDA 不能成为第一阶段闭环 blocker。第一阶段以 CPU backend 跑通，同时把 `CudaBackend` 的不可用状态、显存失败状态和 CPU fallback 路径纳入接口与日志。

## 19. 第一批实现任务草案

进入代码前建议按这个顺序拆任务：

1. 建 `TrackingStatusCode` / `TrackingResult<T>`，统一负数返回码和旧 `RetVal` adapter。
2. 建 `TrackingTypes` 和 `docs/planning/TrackingLogSchema.md`，先统一 reason code、metrics 字段和日志等级边界。
3. 建 `FrameResidency` / `ComputeContext` / `ComputeBackend` / `CpuBackend` / `CudaBackend` 占位，接入 `use_cuda` 选择、`DeviceUnavailable`、`DeviceMemory` 和 CPU fallback 日志。
4. 建 `TrackingFacade` 和 `ScanLifecycleStateMachine`，只做 API 映射和状态转换测试。
5. 建 `SurfaceFrame` / `SurfaceStorage` 和 `FrameIngressStage`，把 `ptrScanData` 经 legacy adapter 转为规范逐帧 surface 数据，同时保留 CPU/GPU view 字段；`FrameBundle` 临时外壳已经删除，不再作为任何后续入口。
6. 建 `TsdfRaycastReferenceProvider` adapter，先包装旧 raycast。
7. 建 `IcpFineAlignerAdapter`，先包装旧 ICP 并统一 `AlignmentResult`。
8. 建 `PoseValidator`，迁移 residual/jump/resume/anchor gate 的判断口径。
9. 建 `MotionPriorEstimator`，先接 Particle fallback，再接 LK 诊断候选。
10. 建 `ReLOCAdapter`，只打通触发入口和结果回传。
11. 建 `OptimizationScheduler` 接口占位，接收 accepted/risk/finish/stop 事件，保存 `00/01/10/11` 优化模式并记录日志；第一阶段不触发 frame-count threshold，也不调用任何优化 backend。
12. 建 runner，对同一段数据输出旧链路与新 pipeline 的 per-frame 对比日志。

这批任务完成后，才进入算法替换：让 LK 从诊断候选升级为主候选，评估 raycast 替代 provider，接入 continuous / batch optimization backend。
