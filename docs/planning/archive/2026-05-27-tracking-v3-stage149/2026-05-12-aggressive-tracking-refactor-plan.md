# 激进 Tracking 重构可行性与两个月计划

> **For agentic workers:** 继续按 `docs/planning/task_plan.md` 推进阶段任务，并同步更新 `docs/planning/findings.md` / `docs/planning/progress.md`。进入实现前，必须先补一版概要设计和 Mermaid 模块流转图。

**Goal:** 在两个月内完成 tracking 侧的架构替换骨架，保持对外 API 不变，建立独立 runner、稳定诊断口径、可插拔 reference / prior / align / optimization 边界，并把旧主链路从“长期骨架”降级为兼容适配层。

**Architecture:** 对外继续保持 `start()` / `stop()` / `pause()` / `resume()` 等接口语义不变；内部从当前 worker/manager 堆叠转向明确的 pipeline + state machine。保留“地图参考约束”这个概念，但 `raycast` 只是第一版 `ReferenceProvider` 实现，后续允许替换为 local surfel / mesh patch / projective map association 等开源或自研实现。第一阶段只完成仪器软件传入数据后的逐帧 tracking 闭环，同时预留持续全局优化接口。pipeline 的 stage 接口必须从第一版就声明 CPU / CUDA 数据驻留边界，避免后续把 GPU 计算硬塞回旧式共享状态链。

**Tech Stack:** C++17、CMake、MSVC、Eigen、OpenCV、TBB、VTK、可选 CUDA / CUDAToolkit、主线参数读取方式、`D:\code\ThirdPartyLibraries\json-3.12.0\single_include\nlohmann`、现有 SLAM 数据格式、现有日志/汇总脚本。优先使用已在本机第三方目录或 CMake 中可用的开源库替换主线自研模块。

---

## 一、更新后的可行性结论

激进重构仍然可行，但边界要调整：

1. 不是“保留 raycast 实现”，而是“保留地图参考约束”。`raycast` 可作为第一版兼容实现，也可以被替换。
2. 对外 API 维持不变；重构主要发生在内部 orchestration、tracking core、reference、prior、optimization scheduler。
3. 当前 worker/manager 模式应评估替代方案。推荐目标是 pipeline + explicit lifecycle state machine，而不是继续堆线程对象和布尔状态。
4. 第一阶段只做逐帧 tracking，但必须预留全局优化入口，支持最终一次性优化和扫描中持续触发两种模式。
5. 粗跟踪优先规划 LK 替代 ParticleTrack；如果文档或代码中继续出现 KLT，应理解为 LK 特征跟踪范式的旧称或上层概念，优先级低于明确的 LK 实现。ParticleTrack 在过渡期只作为 fallback。
6. ReLOC 内部默认冻结，只改触发入口、适配层、日志和返回结果接入。
7. 必须考虑 CUDA 运行：`TrackParameter.use_cuda` 已存在，但当前 CMake 没有 CUDA target；新架构要先设计 `ComputeBackend`、`GpuResourceManager`、`DeviceFrameCache` 和 CPU fallback。
8. Tracking V3 内部模块返回值统一为负数状态码：`0` 正常，`-1` 计算失败，`-2` 参数或输入异常，`-3` CPU 内存，`-4` 显存，并保留继续扩展的错误域。
9. 日志方法不重构，继续使用旧项目 `LogInfo` / `LogWarn` / `LogError` / `LogDebug` / `LogTrace`；默认 info 等级，禁止 per-point / per-iteration 刷屏。
10. 逐帧数据模型改为 `SurfaceFrame` / `SurfaceView` / `SurfaceTensor` / `SurfaceStorage`。旧 `PointImage`、`RangeImage` 只能通过 adapter 出现在边界，不再作为 V3 canonical 类型。
11. 持久地图单独建 `SurfaceMap` / `VolumetricSurfaceMap` 边界。旧 `Octree<LeafTSDFTeeth>` 是 TSDF 稀疏体素地图基础设施，第一阶段只包装为 `LegacyOctreeTsdfBackend`，后续再评估 Open3D `VoxelBlockGrid` 或自研 CUDA TSDF backend。

结论：**允许激进重构，主线应从“修旧 tracking”转为“重建内部 tracking pipeline”。**

---

## 二、保留与废弃

### 必须保留

- 对外 API：`start()` / `stop()` / `pause()` / `resume()` 等调用入口和宿主集成语义。
- 地图参考约束：当前可由 TSDF raycast 提供，后续可替换实现。
- point-to-plane ICP / GICP 类几何精配准职责。
- ReLOC 能力本身，但仅通过 adapter 调用，不重写内部算法。
- 历史帧缓存和后续全局优化所需的 frame history。
- 主线参数读取方式，新增 JSON 依赖只在 CMake include path 层面补齐。
- 与现有 benchmark / 日志汇总的可比性。

### 应直接废弃或降级

- `TeethSlam` 内把 orchestration、状态机、回调、缓存、恢复揉成一条主链路的写法。
- 当前 worker/manager 彼此直接持有和互相唤醒的隐式协作方式。
- 把 `ParticleTrack` 当作唯一粗跟踪初值源。
- 只靠经验阈值调参维持稳定性的做法。
- 把 ReLOC 作为主要改造对象。
- 继续围绕 `pair/grouping` 做本阶段主线修补。

---

## 三、概要设计优先级

进入开发前先完成概要设计，至少包含三张 Mermaid 图：

1. 对外 API 到内部 pipeline 的容器图。
2. 单帧 tracking 数据流图。
3. 全局优化触发状态图。

### API 与内部 Pipeline

```mermaid
flowchart TD
    Host["Host application"] --> API["SlamInterface public API"]
    API --> Facade["Slam facade: API compatibility layer"]
    Facade --> Lifecycle["Scan lifecycle state machine"]
    Lifecycle --> Pipeline["Tracking pipeline"]
    Lifecycle --> Optimizer["Optimization scheduler"]
    Pipeline --> Publisher["Result publisher"]
    Optimizer --> Publisher
```

### 单帧 Tracking 流程

```mermaid
flowchart TD
    Frame["SurfaceFrame from scanner software adapter"] --> Preprocess["Preprocess and quality masks"]
    Preprocess --> Prior["MotionPriorEstimator: LK first, Particle fallback"]
    Preprocess --> Reference["ReferenceProvider: TSDF raycast, surfel, mesh patch, cached map"]
    Prior --> InitPose["Initial pose candidates"]
    Reference --> Align["FineAligner: ICP or GICP"]
    InitPose --> Align
    Align --> Validator["PoseValidator"]
    Validator -->|accept| History["FrameHistory and map update"]
    Validator -->|reject| RelocGate["ReLOC trigger adapter"]
    RelocGate --> LegacyReloc["Legacy ReLOC module"]
    History --> OptTrigger["Optimization trigger detector"]
```

### 全局优化触发状态

```mermaid
stateDiagram-v2
    [*] --> Scanning
    Scanning --> TrackingOnly: normal frames
    TrackingOnly --> ContinuousOptPending: path error, loop cue, frame threshold
    ContinuousOptPending --> ContinuousOptimizing
    ContinuousOptimizing --> TrackingOnly: optimized deltas applied
    TrackingOnly --> BatchOptPending: stop or finish
    BatchOptPending --> BatchOptimizing
    BatchOptimizing --> Stopped
    TrackingOnly --> RelocRequested: tracking rejected
    RelocRequested --> TrackingOnly: legacy ReLOC result accepted
    RelocRequested --> TrackingOnly: fallback or skip frame
```

---

## 四、模块边界

### Public API Compatibility Layer

职责：
- 保持宿主调用不变。
- 把 `start()` / `stop()` / `pause()` / `resume()` 映射到内部 lifecycle state machine。
- 不暴露 `tracking_v3` 内部类型给宿主。

### Tracking Pipeline

建议替代当前散乱 worker/manager：
- `FrameIngressStage`
- `PreprocessStage`
- `TrackingStage`
- `MapUpdateStage`
- `OptimizationTriggerStage`
- `PublishStage`

实现候选：
- 第一版可以使用薄 pipeline abstraction + bounded queue。
- 中期可评估 `oneapi::tbb::flow::graph`，因为项目已经依赖 TBB。
- 不建议第一阶段引入复杂 actor 框架，避免把重构风险转移到并发框架。

### ReferenceProvider

第一版：
- `TsdfRaycastReferenceProvider` 包装当前 raycast。

后续可替换方向：
- `LocalSurfelReferenceProvider`：维护局部 surfel map，按当前视角投影或邻域搜索。
- `MeshPatchReferenceProvider`：从局部 mesh patch 提供点到面或点到三角形约束。
- `ProjectiveMapAssociationProvider`：不显式生成完整 referFrame，而是在投影域直接建立 map-to-frame 对应。
- `CachedReferenceProvider`：短期复用高质量 reference，质量下降时再刷新。

原则：可以替换 raycast 方法，但不能退回纯 frame-to-frame。

### MotionPriorEstimator

目标：
- 用 LK 替代 ParticleTrack 的主要职责；KLT 只作为稀疏特征跟踪范式或旧称，不作为比 LK 更高优先级的独立路线。
- ParticleTrack 只保留为 fallback 和对照。

第一版开源库选择：
- OpenCV `calcOpticalFlowPyrLK` 做 LK 光流。
- OpenCV `solvePnPRansac` 或 Eigen SVD 做 2D-3D/3D-3D 初值估计。
- 用 forward-backward error、inlier ratio、reprojection error、pose delta 做质量门槛。

### FineAligner

第一版：
- 包装现有 point-to-plane ICP，保持行为可比。

后续开源库方向：
- 若本机已有 PCL / Open3D / libpointmatcher，可评估 GICP 或 robust ICP。
- 若没有现成库，先用 Eigen + OpenCV 构建加权 robust point-to-plane ICP，不把新库安装变成第一阶段 blocker。

### ReLOC Adapter

边界：
- 不改 ReLOC 内部模块。
- 只改触发入口、调用适配、结果接入和日志。
- 可以用新的 `PoseValidator` 决定什么时候请求 ReLOC。
- 可以记录 ReLOC 输入/输出质量，但不重写候选生成、LRF、Hough、RANSAC 内部。

已知风险：
- 当前诊断已经显示 ReLOC 经常只有 1 个候选，且失败候选几何距离偏大。第一阶段冻结 ReLOC 内部是为了避免不可维护代码失控，但它不会自然改善恢复能力。
- 第二阶段应把 top-k 候选导出、候选质量评分或 ReLOC 替代方案列为独立评估项；不要在第一阶段通过反复调整触发阈值掩盖候选质量问题。

### Optimization Scheduler

第一阶段只保留接口、参数模式和事件日志，不设计也不实现优化算法，不触发 batch 或 continuous backend。当前阶段只完成 tracking；优化相关内容作为后续阶段入口保留。

```text
OptimizationScheduler
  - notifyFrameAccepted(frame, pose, metrics)
  - notifyTrackingRisk(metrics)
  - notifyFinishRequested()
  - notifyStopRequested()
  - setOptimizationMode(mode)
  - requestBatchOptimization(reason)
  - requestContinuousOptimization(reason)
```

优化模式语义：

| 模式 | 扫描中增量优化 | stop/end 收尾优化 | `stop()` 行为 |
|---|---|---|---|
| `00` | 关闭 | 关闭 | 立刻停止 |
| `01` | 关闭 | 全量 batch | `stop()` 触发一次全局优化，用户等待 |
| `10` | 开启 | 不做全量 batch | 后台增量优化；`stop()` 只允许当前优化计算结束，剩余未优化帧快速对齐到已优化帧 |
| `11` | 开启 | 对未处理帧做尾部优化 | 后台增量优化；`stop()` 做收尾优化，用户等待，但应明显短于 `01` |

第一阶段只预留事件和字段，全部都是 TODO，不触发优化：
- 帧数超过阈值。
- 路径累计误差过大。
- 疑似回环。
- ICP / reference 质量长期下降。
- `stop()` / 扫描完毕。

两种模式：
- `BatchEndOptimization`：全部扫描完毕后一次性优化，参考主线 DirectImpl / pause 优化。
- `ContinuousOptimization`：扫描过程中持续触发，参考主线 ContinuousRegistration。

### CUDA / GPU 架构约束

当前仓库已经有 `TrackParameter.use_cuda` 参数和 JSON 读取，但 CMake 尚未发现 `find_package(CUDAToolkit)`、`enable_language(CUDA)` 或 `.cu` 源文件。结论不是否定 CUDA，而是要求 Tracking V3 从第一阶段就把 GPU 边界设计出来：

- `ComputeBackend`：运行时选择 `CpuBackend` 或 `CudaBackend`，高层 pipeline 不直接依赖 CUDA 类型。
- `GpuResourceManager`：集中管理 device buffer、stream、显存分配失败和 CPU fallback。
- `DeviceFrameCache`：避免每个 stage 反复 host/device 拷贝。
- `SurfaceFrame` / `SurfaceStorage`：作为规范逐帧 surface 数据 owner，同时可暴露 CPU `SurfaceView` 和可选 CUDA `SurfaceView`。
- stage contract：每个 stage 声明输入输出数据驻留位置和是否允许异步执行。

架构判断：pipeline + state machine 仍然合理，甚至比旧 worker/manager 更适合 CUDA；前提是 GPU 资源和数据驻留成为显式接口。如果只在旧 `TeethSLAM` 主链路里加 CUDA 分支，会继续扩大锁、状态和生命周期风险。

### 统一返回码与日志约束

Tracking V3 内部统一使用 `TrackingStatusCode : int32_t`，外部 `SlamInterface` 仍保持原有 bool / public API 语义。建议第一版状态码：

| Code | 含义 |
|---:|---|
| `0` | 正常 |
| `-1` | 计算失败 |
| `-2` | 参数或输入异常 |
| `-3` | CPU 内存不足 |
| `-4` | CUDA 显存不足 |
| `-5` | CUDA 不可用或 backend 不可用 |
| `-6` | 超时 |
| `-7` | 外部取消 |
| `-8` | 未实现 |
| `-9` | 旧模块返回异常 |

注意：旧 `src/Utils/RetVal.h` 是 `uint32_t` 正向枚举，不能直接改成负数，否则会影响旧 API 和已有逻辑。第一阶段应新增 Tracking V3 私有状态码，并写 `RetVal -> TrackingStatusCode` 与旧 raw negative `int -> TrackingStatusCode` 的 adapter。

日志策略保持旧项目方式：继续用 `LogInfo` / `LogWarn` / `LogError` / `LogDebug` / `LogTrace`，不引入新日志框架。默认 info 等级只打印 session、阶段摘要、帧级 accept/reject 汇总、OptimizationScheduler 触发、ReLOC 尝试结果；per-candidate、per-iteration、per-point 细节必须放到 debug/trace 或采样输出。

---

## 五、CMake 与参数读取

约束：
- 参数读取仍使用主线现有路径，不新建一套配置系统。
- CMake 需要把 `D:\code\ThirdPartyLibraries\json-3.12.0\single_include\nlohmann` 加入 include path。
- 现有 `src/Utils/json.hpp` 路径不作为新模块的唯一依赖来源，避免后续和主线 JSON 版本脱节。

---

## 六、两个月节奏

### 第 0-1 周：概要设计与图

目标：
- 完成概要设计文档。
- 绘制 API、pipeline、tracking flow、optimization trigger 图。
- 评审 worker/manager 替代方案。
- 完成 CUDA 数据驻留边界、统一返回码、旧日志复用策略评审。

交付：
- Mermaid 架构图。
- pipeline vs 当前 worker/manager 的取舍说明。
- 模块接口草案。
- CUDA / CPU backend 设计说明。
- `TrackingStatusCode` 与 `TrackingResult<T>` 接口约束。

### 第 1-2 周：骨架和边界

目标：
- 建立 `tracking_v3` 目录树和 standalone runner。
- 保持 public API 不变。
- 建立 lifecycle state machine 和 pipeline skeleton。
- 建立 `ComputeBackend` / `GpuResourceManager` 空接口和 CPU fallback。

交付：
- `tracking_v3` module skeleton。
- `standalone_tracking_runner`。
- `SurfaceFrame` / `SurfaceStorage` / `FrameResidency` / `ComputeContext` / `TrackingSession` / `TrackingDecision` / `TrackingMetrics`。
- `OptimizationScheduler` 接口占位：保存 `00/01/10/11` 优化模式，记录 frame/risk/finish/stop 事件，但不触发优化。
- `TrackingStatusCode` 和旧 `RetVal` adapter。
- `docs/planning/TrackingLogSchema.md`。

### 第 3-4 周：逐帧 Tracking 闭环

目标：
- 实现仪器软件传入数据后的逐帧 tracking。
- 接入现有 TSDF raycast provider 和现有 ICP wrapper。
- 接入 LK motion prior 首版，ParticleTrack fallback。

交付：
- 新 runner 跑通 replay。
- 每帧输出 reference / prior / align / validator metrics。
- ReLOC 只通过 adapter 触发，不改内部。

### 第 5-6 周：Reference 与 Optimization 预留

目标：
- 把 raycast 从固定实现升级为 `ReferenceProvider` 插拔点。
- 设计并验证替代 reference provider 的实验入口。
- 完成 continuous / batch optimization scheduler 的接口语义和参数模式设计，不要求实现优化算法。

交付：
- `TsdfRaycastReferenceProvider` 可替换。
- 至少一个替代 reference provider 的技术预研文档。
- `BatchEndOptimization` / `ContinuousOptimization` 两种模式的接口、`00/01/10/11` 参数语义与日志。

### 第 7-8 周：验证与收口

目标：
- 对比旧系统 benchmark。
- 验证 API 兼容、tracking 指标、性能和日志可诊断性。
- 固化下一阶段替换计划。

交付：
- 新旧 tracking 对比报告。
- 回归风险清单。
- 下一阶段 open-source library 评估清单。

---

## 七、关键风险

1. Raycast 替换过早，导致 map-to-frame 约束退化。
2. LK 在弱纹理、高光、低重叠牙面失效，必须有质量门槛和 fallback。
3. ReLOC 内部不可维护，任何深改都可能变成长期风险；但完全冻结也会保留候选数量少、候选质量差的恢复瓶颈。
4. pipeline 并发模型过度设计，拖慢第一阶段闭环。
5. 全局优化接口预留不足，后续 continuous optimization 接入困难；但第一阶段若过早触发优化，会干扰 tracking 验证。
6. 开源库引入过多，CMake 和 Windows 依赖成本超过算法收益。
7. CUDA 边界如果后补，会造成每个 stage 重复 host/device 拷贝，性能收益被抵消。
8. 旧 `RetVal` 与新负数返回码混用，可能让错误判断反转或被吞掉。
9. 默认 info 日志如果继续逐点/逐迭代打印，会污染 benchmark 日志并拖慢实时链路。

---

## 八、第一阶段立即任务

1. 写概要设计，并画 Mermaid API / pipeline / optimization 状态图。
2. 决定 pipeline 替代 worker/manager 的最小形态。
3. 保持 public API 不变，建立 internal facade。
4. 建立 `tracking_v3` 目录和 runner target。
5. 定义 `ReferenceProvider`，首个实现包装当前 raycast。
6. 定义 `MotionPriorEstimator`，首个目标是 OpenCV LK，ParticleTrack fallback。
7. 定义 `OptimizationScheduler`，第一阶段只保存 `00/01/10/11` 优化模式并记录事件；`FrameCountThreshold`、路径误差、回环、低 overlap、stop/finish 都只作为 TODO 触发来源，不实际触发优化。
8. 定义 `ReLOCAdapter`，只接触触发入口和结果接入。
9. 定义 `ComputeBackend` / `GpuResourceManager`，先只落 CPU backend 和 CUDA 占位，不立即写 GPU 算法。
10. 定义 `TrackingStatusCode` / `TrackingResult<T>`，明确旧 `RetVal`、旧 raw negative int、Tracking V3 状态码的映射。
11. 定义 `docs/planning/TrackingLogSchema.md`：沿用旧 `LogInfo` 等方法，info 只保留汇总和事件，细粒度诊断进入 debug/trace，并明确禁止 per-point / per-iteration / per-candidate 默认刷屏。

---

## 九、协作方式

- 架构组：概要设计、Mermaid 图、pipeline/lifecycle 边界。
- Tracking 组：LK prior、ReferenceProvider、FineAligner wrapper。
- Optimization 组：batch / continuous scheduler 接口、主线优化模式映射。
- 验证组：runner、日志 schema、benchmark 对比。

所有组共享一个原则：先证明模块边界和数据流正确，再替换算法。
