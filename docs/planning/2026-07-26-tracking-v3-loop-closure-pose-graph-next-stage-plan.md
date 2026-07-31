# Tracking V3 回环检测与全局位姿图优化下一阶段可实施方案（审查版）

日期：2026-07-26

## 目标

本文用于确定 Tracking V3 下一阶段如何引入“牙面重访检测 + 后台实时全局位姿图优化”。

核心问题：

1. `global-opt` worktree 里的全局优化原型能否直接满足牙科扫描的回环检测与实时后台优化？
2. 如何区分普通连续跟踪、断连后 ReLOC 续连和同牙不同面的 surface revisit？
3. 如何在不阻塞前端跟踪、不回写当前 tracking truth 的前提下，接入增量式鲁棒位姿图和后台重融合？

## 当前本地证据

### 分支与 worktree

- 当前主线 worktree：`D:\code\slam-refactor`
- 当前分支：`refactor`
- 当前 HEAD：`d0bbcbd fix(tracking-v3): 收口默认CUDA最终mesh输出`
- 本地存在分支：`global-opt`
- `global-opt` 被另一个 worktree 占用：`D:\code\slam-refactor-global-opt`
- `global-opt` HEAD：`70c5af4 refactor(tracking-v3): 拆分 recovery pose 与 reference 锚点`
- `refactor...global-opt = 37 0`

判断：

- `global-opt` 分支本身没有相对当前 `refactor` 的独有提交。
- 有价值的是 `D:\code\slam-refactor-global-opt` worktree 里的未提交原型，不是分支历史本身。

### `global-opt` worktree 原型内容

`D:\code\slam-refactor-global-opt` 的 dirty diff 显示：

- 修改约 21 个文件，约 `423 insertions / 18 deletions`。
- 新增/未跟踪的关键文件包括：
  - `src/TrackingV3/Optimization/OptimizationBackend.h`
  - `src/TrackingV3/Optimization/NullOptimizationBackend.*`
  - `src/TrackingV3/Optimization/TeethScanOptBatchEndBackend.*`
  - `src/TrackingV3/Surface/RetainedSurfaceFrame.*`
  - `src/TrackingV3/Publish/*`

该原型的核心动作：

1. `OptimizationScheduler` 从纯事件记录升级为能生成 pending `BatchEnd` request。
2. `TrackingFacade` 增加 `runPendingOptimization(...)` / `requestGlobalOptimization(...)`。
3. `TeethScanOptBatchEndBackend` 从 V3 accepted history 构造 legacy `RangeImage`。
4. 调用 legacy `TeethScanOpt::registration(...)` 计算每帧 pose delta 与删除帧标记。
5. 将优化后的 pose 写回 history。
6. 清空并重建 point map / TSDF map / fusion map。
7. 输出 RT diagnostics CSV 与 summary log。

关键源码位置：

- `D:\code\slam-refactor-global-opt\src\TrackingV3\Optimization\TeethScanOptBatchEndBackend.cpp`
- `D:\code\slam-refactor-global-opt\src\TrackingV3\Optimization\OptimizationScheduler.cpp`
- `D:\code\slam-refactor-global-opt\src\TrackingV3\TrackingFacade.cpp`

### 当前 `refactor` 主线状态

当前 `refactor` 中：

- `OptimizationScheduler` 仍主要是事件记录边界。
- `SlamInterface::GlobalOptimization()` 在 V3 下仍返回 unsupported / false。
- 旧的 `TrackingFrameRecord` 仍只保存 `frameId / pose / poseValid`；但当前唯一 accepted truth 的 `AcceptedFrameStore` 已保存不可变 `SurfaceFrame`、pose、metrics 和 `recoveryEpisodeId`，可作为后台 graph snapshot 的来源。
- `AcceptedFrameStore` 没有 pose correction overlay、并发读写 owner 或 epoch 发布机制；后台优化不能直接修改 store、`TrackingDecision.pose` 或 live tracking map。
- 当前最终 mesh 输出已经收口到 `TrackingV3ComponentGraph::extractFinalMesh()`，默认 CUDA 路径优先使用运行期已维护的 tracking-reference TSDF mesh，而不是导出阶段全量 replay。

关键源码位置：

- `src/Interface/SlamInterface.cpp`
- `src/TrackingV3/Optimization/OptimizationTypes.h`
- `src/TrackingV3/Optimization/OptimizationScheduler.*`
- `src/TrackingV3/Commit/AcceptedFrameStore.*`
- `src/TrackingV3/Recovery/ReLOCTypes.h`
- `src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.cpp`
- `src/TrackingV3/Runtime/TrackingV3ComponentGraph.*`

## 设计文档依据

5 月 Tracking V3 概要设计已经明确：

- 第一阶段只保留 `OptimizationScheduler` 接口、优化模式和事件日志。
- `FrameCountThreshold`、路径误差过大、疑似回环、连续低 overlap 都是后续触发源。
- `BatchEndOptimizationBackend` 对应“全部扫描完毕后一次性优化”。
- `ContinuousOptimizationBackend` 对应“扫描过程中持续触发优化”。
- 第一阶段不调用真实 optimization backend。

关键文档：

- `docs/planning/archive/2026-05-27-tracking-v3-stage149/2026-05-12-tracking-v3-overview-design.md`
- `docs/planning/2026-06-05-global-optimization-portability-survey.md`
- `docs/planning/findings.md`

## `global-opt` 原型能否满足回环检测？

结论：不能直接满足。

它是 batch-end pose optimization / refusion 原型，不是完整 loop closure SLAM。

### 它能做什么

- 在扫描结束或显式 `GlobalOptimization()` 时，对 accepted frame 序列做一次整体位姿修正。
- 复用 legacy `TeethScanOpt::registration(...)`，从现有牙扫 RangeImage 数据求每帧 delta pose。
- 删除优化器判定为无效的帧。
- 用优化后的 pose 重建 map / mesh。
- 提供 RT delta、changed frame、deleted frame、refusion frame 等诊断。

### 它缺什么

它缺少真正回环优化最关键的前端与图建模：

- 没有 `LoopCueDetector`。
- 没有非相邻 keyframe / frame 的 loop candidate 检索。
- 没有显式 loop edge。
- 没有 pose graph 节点/边模型。
- 没有 loop edge false-positive 抑制。
- 没有 robust kernel / switchable constraint 这类坏边保护。
- 没有把回环边与顺序边分权管理。

源码里出现的 `loopIndex` 只是 `FinderForRangeImageG.cpp` 内部的空间候选点搜索局部变量，不是 SLAM 语义的 loop closure。

判断：

- `global-opt` 可以作为 batch-end backend / refusion 原型参考。
- 它不能作为扫描过程中实时全局优化的核心：没有后台 snapshot/结果版本、没有非相邻 surface-revisit edge，也没有当前 tracking pose 与 global pose 的隔离。
- 不应把它当成完整回环方案。
- 更不能直接 cherry-pick 旧 worktree 的接线，因为当前主线已经迁移到 `TrackingV3Runtime + TrackingV3ComponentGraph`。

## 可实施性审查结论

当前算法方向成立，但原文还缺少可以直接拆成 C++ 任务的四个契约：数据快照、边事实、后台所有权和版本化发布。下一阶段必须先把这四个契约落地，再接真实优化器；否则会把 `AcceptedFrameStore`、实时 tracking map 和后台重融合 map 重新绑在一起。

本阶段的硬边界如下：

1. 前端提交后创建不可变图快照，后台只消费快照副本；后台不得读取 `AcceptedFrameStore`，不得持有 `TrackingV3Runtime::mutex`，不得访问 live `SurfaceMap`。
2. `SurfaceMapIntegrationRequest` 不能跨线程传递。它含有 `frame`、`orderedReferenceFrame` 和 native view 等裸指针；图快照只能复制其中的标量诊断字段，并保留有所有权的 `SurfaceFrame`。
3. 一次 ReLOC 成功先产生恢复观测和 `RecoveryEdge`。如果历史匹配 anchor 还不能被独立几何证据确定，则边保持 `PendingAttribution`，不得进入图优化。
4. `trackingPose` 是前端事实，`globalPose` 是后台派生结果。优化器只能产生 overlay；overlay 过期、异常或重融合失败时直接丢弃，前端继续使用 tracking truth。
5. 第一版允许用线性 anchor 扫描完成候选召回，先验证语义和误匹配率；只有 backlog 证明不够时再增加空间哈希或更复杂的描述子索引。

### 1. `GraphFrameSnapshot` 契约

快照由 `AcceptedFramePostCommitWorkflow` 在 `AcceptedFrameStore::commit()` 成功之后创建，由前端线程以值或 `shared_ptr<const ...>` 形式发布。建议字段如下（字段名是契约名，不要求一次性照搬为最终类名）：

```cpp
enum class PredecessorContinuity : uint8_t {
    Continuous,
    RecoveryGap,
    Unknown,
};

enum class GraphNodeAdmissionReason : uint8_t {
    FirstNode,
    FusionEligible,
    MotionDelta,
    SurfaceNovelty,
    Recovery,
    PeriodicBudget,
};

struct RecoveryProvenance {
    uint64_t episodeId = 0;
    uint64_t lostStartCommitOrdinal = 0;
    std::optional<uint64_t> lastAcceptedCommitOrdinal;
    std::optional<uint64_t> anchorCommitOrdinal;
    std::optional<int> anchorFrameId;
    std::optional<uint64_t> surfaceAnchorId;
    AttributionStatus status = AttributionStatus::Unknown;
};

struct GraphFrameSnapshot {
    GraphEpoch epoch;                 // sessionEpoch + committedOrdinal
    uint64_t commitOrdinal = 0;       // snapshot ID；admitted 时作为图节点 ID
    int frameId = -1;                 // 对外/日志帧号
    int sourceIndex = -1;             // 原始输入索引；未知时显式标记
    bool sourceIndexValid = false;
    int64_t timestampNs = 0;

    SurfaceFrame retainedFrame;       // 持有 FrameHandle，后台可安全读取
    Eigen::Matrix4f trackingPose = Eigen::Matrix4f::Identity();
    bool trackingPoseValid = false;
    TrackingDecision decision{};
    TrackingMetrics metrics{};
    uint64_t recoveryEpisodeId = 0;
    SurfaceIntegrationFact integration{}; // 仅标量，不含任何裸指针
    PredecessorContinuity predecessorContinuity = PredecessorContinuity::Unknown;
    bool graphNodeAdmitted = false;
    GraphNodeAdmissionReason admissionReason = GraphNodeAdmissionReason::PeriodicBudget;
    std::optional<RecoveryProvenance> recovery{};
};
```

其中：

- `GraphEpoch` 至少包含 `sessionEpoch` 和 `committedOrdinal`。清空、重新加载或新建 session 时递增 `sessionEpoch`，避免旧 overlay 误用于新扫描。
- `commitOrdinal` 来自 `AcceptedFrameStore`，不能用 `frameId` 代替。`frameId` 可能跳号，`commitOrdinal` 才是图内拓扑顺序。
- `retainedFrame` 必须是当前 `AcceptedFrameRecord.frame` 的值拷贝或共享所有权句柄。禁止保存 `SurfaceMapIntegrationRequest.frame` 这类非拥有指针。
- `SurfaceIntegrationFact` 只保留 integration mode、attribution、有效点数/比例、prior/reference source、residual、overlap、correspondence、稳定性和 bootstrap 标记；`orderedReferenceNativeView` 等指针字段明确排除。
- `sourceIndex` 与 `frameId` 不同的场景必须由 frame ingress 提供。当前 ingress 没有独立 source index 时，填 `frameId` 并将 `sourceIndexValid=false`；此时 source-index 间隔排除完全失效，不能用 frameId gap 或 commitOrdinal gap 代替物理扫描顺序，只能用显式的连续性事实做 temporal exclusion。
- `predecessorContinuity` 必须由前端 mode/recovery state 产生，不能由连续的 `commitOrdinal` 推断。`RecoveryGap` 表示中间存在 lost/uncommitted 区间，`Unknown` 表示证据不足。

### 2. 三类边的最小事实模型

所有边使用同一位姿约定：若节点保存的是 `T_frame_to_map`，则边的 `relativePose` 定义为 `T_i_to_j = inverse(T_i_to_map) * T_j_to_map`。每条边都必须包含：

- `source`、`target`：`commitOrdinal`，以及可选的 `frameId/surfaceAnchorId`；
- `relativePose`、`poseValid`、6x6 information matrix；
- `residual`、overlap、correspondence、normal coverage、observability；
- `provenance`（前端顺序、ReLOC、surface verifier）和 `status`（`Provisional/Accepted/Rejected/Switched/Stale`）；
- `rejectReason` 或 `switchValue`，保证坏边可以解释、隔离和复盘。

具体语义固定为：

| 事实 | source/target | 进入图的条件 | 失败时的处理 |
| --- | --- | --- | --- |
| `SequentialEdgeFact` | 上一个 graph node -> 当前 graph node | 两端 pose 有效，且当前 `predecessorContinuity=Continuous` | `RecoveryGap/Unknown` 时不生成顺序边 |
| `RecoveryEdgeFact` | ReLOC 恢复帧 -> 实际历史 anchor | ReLOC accepted，且 anchor provenance 已确定 | `PendingAttribution` 隔离，不入图 |
| `SurfaceRevisitEdgeFact` | 当前 surface patch -> 非相邻历史 surface anchor | 独立几何验证 + 多帧一致性通过 | 保留 reject reason，不产生 graph factor |

`RecoveryEdgeFact` 的 anchor provenance 不能来自 `recoveryEpisodeId`，也不能用 `lastAcceptedCommitOrdinal` 或 `coarseReferenceFrameId` 冒充实际匹配 anchor。`ReLOCRecoveryWorkflow` 先记录 `lostEpisodeStartCommitOrdinal`、断连前最后 committed ordinal/frameId 和恢复帧；随后由 anchor attribution/verifier 写入实际的 `anchorCommitOrdinal`、`anchorFrameId`、`surfaceAnchorId`、`relativePose` 和独立几何 evidence。在这些字段未齐全前，恢复结果只能作为 `RecoveryObservation/PendingAttribution` 诊断事实。

### 3. `OptimizedPoseOverlay` 契约

后台优化输出不回写 `AcceptedFrameRecord`，而是发布一个版本化 overlay：

```cpp
struct OptimizedPoseOverlay {
    GraphEpoch baseEpoch;             // 优化输入快照的 epoch
    uint64_t graphEpoch = 0;          // 后台图版本，单调递增
    OverlayStatus status = OverlayStatus::Ready;
    std::vector<PosePatch> changedPoses;
    std::vector<EdgeDiagnostic> edgeDiagnostics;
    std::string rejectReason;
};
```

`PosePatch` 至少包含 `commitOrdinal`、`frameId`、`trackingPose`、`globalPose`、`delta` 和 `poseValid`。发布规则：

- `baseEpoch.sessionEpoch` 必须等于当前 runtime session；`baseEpoch.committedOrdinal` 不能大于当前 committed ordinal，且不能跨越后台未收到的节点。
- 过期 overlay、出现 NaN/Inf、首帧 prior 丢失、关键边残差异常或重融合 sanity 失败时，状态置为 `Stale/Rejected` 并丢弃。
- 只有 output/refusion owner 可以消费 `Ready` overlay；前端 tracking、motion prior、reference provider 和 `lastAcceptedPose` 不读取 `globalPose`。
- 真正的 tracking rebase 不属于 GO-3/GO-4 的默认动作；先发布 global pose/mesh 版本，经过单独回归后再决定是否在安全 epoch 切换前端 prior。

### 4. Owner、线程和队列边界

| owner | 允许持有 | 禁止持有/调用 |
| --- | --- | --- |
| 前端 `TrackingV3Runtime + AcceptedFramePostCommitWorkflow` | tracking truth、commit、`GraphFrameSnapshot` 创建 | 不等待优化完成，不读取 overlay |
| `GraphSnapshotMailbox + OptimizationScheduler` | 有界消息队列、request 去重、worker 生命周期 | 不读取 `AcceptedFrameStore`，不保存 raw map/reference pointer |
| `LoopCueDetector + SurfaceRevisitVerifier` | anchor metadata、紧凑的 immutable surface patch、候选/验证事实 | 不修改 tracking decision，不直接改图 pose |
| `PoseGraphOptimizationBackend` | 节点、边、求解状态、overlay | 不访问 runtime mutex、live TSDF 或 ReLOC internals |
| `Output/Refusion` | 独立 map、overlay、mesh version | 不回写前端 map/store |

队列规则：

- 前端只执行一次快照复制和一次 non-blocking `tryPublish`；不得因为后台优化慢而阻塞逐帧 tracking。
- 每个 `sessionEpoch` 都有前端/调度器持有的 append-only immutable snapshot generation；连续优化 request 可以合并为“处理到最新 `GraphEpoch`”，但 snapshot/edge fact 不能静默丢弃。
- 队列达到容量时，前端记录 `optimization_backlog_overflow`，将 generation 标记为 `NeedsResync` 并继续 tracking；后台恢复前必须收到该 epoch 的完整 immutable snapshot batch，不能从 `AcceptedFrameStore` 偷读，也不能用半个图继续发布 overlay。
- `Finish()` 先停止接收新 snapshot，再由 scheduler 选择 drain 或 cancel；`Stop()` 取消未开始的 request 并保留前端已有结果。两者均不改变现有 public lifecycle 语义。

```mermaid
flowchart LR
    subgraph FE["前端 tracking / commit"]
        A["AcceptedFramePostCommitWorkflow"] --> B["GraphSnapshotBuilder"]
        B --> C["GraphSnapshotMailbox<br/>tryPublish，不等待"]
    end
    subgraph BG["后台 optimization"]
        C --> D["OptimizationScheduler<br/>去重 / 生命周期"]
        D --> E["LoopCue + SurfaceVerifier"]
        E --> F["Robust SE(3) Pose Graph"]
        F --> G["OptimizedPoseOverlay"]
    end
    subgraph OUT["后台 output / refusion"]
        G --> H{"baseEpoch 校验"}
        H -->|"通过"| I["独立 map / mesh version"]
        H -->|"过期或失败"| J["丢弃 overlay，记录原因"]
    end
    K["TrackingV3Runtime mutex"] -. "仅保护前端状态" .-> A
    F -. "禁止访问" .-> K
```

## 推荐算法路径

推荐采用“keyframe/anchor 级、增量式、鲁棒的 SE(3) pose graph”。实现上先把每个 committed accepted frame 保留为 snapshot，再按确定性 admission 规则选 solver node 和 surface anchor candidate；等真实数据证明单帧 patch 不足，再引入 submap owner。这样 GO-1 不依赖尚未验证的复杂 keyframe 规则，同时 GO-3 不会把每帧都塞进求解器。

```mermaid
flowchart LR
    subgraph FE[前端跟踪线程]
        F[输入 SurfaceFrame] --> A[Tracking / ICP / ReLOC]
        A --> D{最终事件}
        D -->|Accepted| K[Graph node admission / anchor candidate]
        D -->|Tracking risk| R[记录 risk event]
        A --> S[提交 immutable graph snapshot]
    end

    subgraph LC[后台回环前端]
        S --> I[长期 surface anchor index]
        I --> C[LoopCueDetector<br/>宽召回候选]
        C --> V[SurfaceRevisitVerifier<br/>粗配准 + 鲁棒 ICP/TSDF]
        V --> Q{证据是否足够}
        Q -->|否| X[Rejected candidate<br/>记录原因]
        Q -->|是| E[SurfaceRevisitEdge<br/>相对 SE(3) + 信息矩阵]
        A -->|ReLOC accepted| RO[RecoveryObservation]
        RO --> RA[Anchor attribution]
        RA -->|anchor known| RE[RecoveryEdge<br/>当前帧到实际历史 anchor]
        RA -->|anchor unknown| RX[PendingAttribution<br/>quarantine]
    end

    subgraph PG[后台全局优化]
        K --> O[SequentialEdge<br/>仅连续 predecessor]
        O --> G[Incremental Robust Pose Graph<br/>节点 / 边 / prior / switchable constraint]
        E --> G
        RE --> G
        G --> P[OptimizedPoseOverlay<br/>baseEpoch + changed set]
    end

    subgraph OUT[后台输出与发布]
        P --> M[独立 output/refusion map]
        M --> B{sanity / mesh / residual gate}
        B -->|通过| Y[按 epoch 原子发布 global pose / mesh]
        B -->|失败| N[丢弃本次 overlay<br/>前端继续使用 tracking truth]
    end

    Y -.安全边界 rebase.-> A
```

### 核心原则

- 前端只负责 tracking truth、accepted commit 和 immutable snapshot；后台不得直接改写当前 tracking truth。
- V3 自己负责牙扫数据语义、keyframe/anchor 选择、回环候选生成和 surface/TSDF 验证；图优化器只负责 SE(3) 因子求解。
- 后台不是每帧求解，而是由新 keyframe、疑似 surface revisit、ReLOC 稳定确认或 scheduler 预算触发，并允许合并过期请求。
- 同时保留 `trackingPose` 与 `globalPose` 两套语义；`OptimizedPoseOverlay` 只在安全 epoch 发布，不能在任意帧中途改变 prior/reference。
- `PointImage` / `RangeImage` 只能留在 legacy adapter/backend 边界内，不能回流到 V3 graph core。
- 第一阶段输出 pose/edge/rejected-loop CSV；确认回环边质量和后台 backlog 稳定后，再打开 output/refusion publish。

## 方法选择与牙科回环语义

### 推荐方法

推荐方法不是“全帧实时全局 ICP”，也不是完整 BA，而是：

**keyframe/anchor 级、增量式、鲁棒的 SE(3) pose graph + 后台有界平滑。**

图优化库只是 `PoseGraphOptimizationBackend` 的可替换实现，不改变上面的数据模型和 owner boundary。后端需要支持：

- `Pose3` / SE(3) 节点和首帧 prior；
- 相邻跟踪边、恢复边、surface-revisit 边的独立权重；
- robust kernel 或 switchable constraint，允许坏回环边被降权或隔离；
- 根据 surface ICP 的 correspondence、残差、法向覆盖和 Hessian 可观测性生成信息矩阵；
- 增量加入新节点/边，输出 `OptimizedPoseOverlay{baseEpoch, changedSet, edgeDiagnostics}`。

不把候选检索和 surface 几何验证交给通用图优化库。牙科语义由 V3 自己负责，外部库只负责图上的 SE(3) 因子求解。

### 三类边必须分开

| 边 | 生成时机 | 图中语义 |
| --- | --- | --- |
| `SequentialEdge` | 相邻 accepted/fusion-eligible keyframe | 前端连续跟踪约束，通常为强边 |
| `RecoveryEdge` | 连续 ICP 失败后 ReLOC 成功 | 当前帧连接到实际历史 anchor，带 recovery episode 和较大不确定性，不自动称为回环 |
| `SurfaceRevisitEdge` | 非相邻表面 patch 经过独立几何验证 | 任意 SE(3) 的 surface 重访约束，不要求扫描面或相机朝向相同 |

```mermaid
flowchart LR
    A[断连前最后 accepted frame] -->|source/time 顺序| L[连续 ICP 失败 / lost episode]
    L --> Q[ReLOC 后重新 accepted 的当前帧]
    H[历史 surface anchor] -->|候选匹配| Q
    Q -->|RecoveryEdge<br/>弱约束 / provisional| H
    Q -->|连续多帧独立几何确认| V[SurfaceRevisitEdge<br/>鲁棒任意 SE(3)]
    V -.同一颗牙的另一可见表面.-> H
```

首个 ReLOC 结果只能产生 `RecoveryEdge`。只有恢复后的连续多帧再次对同一历史表面产生一致的相对位姿，才将其提升为 `SurfaceRevisitEdge`。当前 `ReLOCResult` 没有稳定的历史 anchor id，必须在 workflow/adapter 边界记录 `anchorCommitOrdinal / frameId / surfaceAnchorId`，不能把 `recoveryEpisodeId` 误当成回环索引。

### 两种牙科回环场景

#### 断连后的 ReLOC 续连

- `TrackingModeStateMachine` 识别的是 lost recovery episode，不是 loop closure。
- ReLOC 可能回退几颗牙，因此 source index 的时间顺序不能被当作空间顺序。
- 只要当前 node 的 `predecessorContinuity` 是 `RecoveryGap` 或 `Unknown`，就不得把它和断连前最后一个 node 生成普通 `SequentialEdge`；应等待独立 attribution 后连接到 ReLOC 实际匹配的历史 anchor。
- 恢复边先进入隔离/弱约束状态，待后续稳定帧验证后再产生 surface-revisit edge。

#### 同一颗牙的咬合面、外侧面、内侧面

- 回环判据是可见点云的三维重合，不是“位姿面相同”或“相机朝向接近”。
- 候选召回可使用 source-index 间隔、宽松 pose/BBox、长期 surface anchor index；这些只负责召回，不能作为硬回环条件。
- 验证使用局部点云粗配准、鲁棒 point-to-plane ICP、TSDF/raycast reference 和多帧一致性。
- 对近似平面、法向单一或 correspondence 不足的 patch，使用各向异性信息矩阵降权，必要时拒绝入图。
- 不依赖完整牙齿或牙根可见性，只在当前可见 surface patch 上计算 overlap 和可观测性。

### 首版节点、anchor 与候选索引策略

为了避免 GO-1 被一个尚不存在的“完美 keyframe 策略”卡住，首版把“全量快照”和“图节点 admission”分开：

- 每个 `Committed` accepted record 都进入 `GraphFrameSnapshot` generation，保证 tracking truth、回环验证和重融合有完整输入；这不等于每帧都创建 solver node。
- 图节点 admission 的最小规则是：首帧、`FusionEligible`/surface anchor 候选、发生 recovery 的首个恢复帧、检测到配置的 motion/surface novelty、以及达到最大 keyframe gap 的帧。每个 admitted node 的 ID 仍使用 `commitOrdinal`。
- 普通 accepted frame 只挂到最近的 admitted node，作为连续 odometry/质量统计，不增加 solver variable；`RecoveryGap/Unknown` 的首个恢复帧不生成跨 lost 区间的顺序边。
- 具有 retained `SurfaceFrame` 且通过 admission 的节点才创建 `SurfaceAnchorRecord`。anchor 只保存 compact patch、frame/commit ID、tracking pose、粗质量摘要和 provenance；原始 `GraphFrameSnapshot` 由快照 owner 保留，供 verifier/refusion 使用。
- compact patch 必须拥有自己的 positions/normals/validity 存储（例如 `std::vector` 或拥有型 tensor），不得保存 `SurfaceView`、OpenCV buffer 或 map reference 的 view；否则 anchor index 一旦脱离前端线程就悬空。
- 第一版候选索引允许对 anchor metadata 做有界线性扫描；只有 `sourceIndexValid=true` 时才用 source-index 间隔排除近邻，否则只使用前端明确给出的 `predecessorContinuity` 和 node identity 做 temporal exclusion。线性扫描是刻意的可实施基线，已知上限是 `O(number of anchors)`；只有 `optimization_backlog` 或候选耗时证明不足时，才增加 voxel/hash descriptor index。
- source-index、current pose、BBox、法向直方图只能做宽召回或排序，不能作为“同面”“同姿态”或“同一颗牙”的硬判据。
- patch 下采样、anchor 保留数量、最小时间间隔、最大 keyframe gap、图节点预算和多帧 promotion 数量必须进入 JSON/实验配置，不在回环逻辑里散落硬编码；这些参数不是 tracking acceptance threshold。

### `SurfaceRevisitVerifier` 的执行契约

每个候选必须走独立于 ReLOC 选择结果的验证路径，最小步骤固定为：

1. 从两端 `SurfaceFrame` 的 positions、normals、validity 提取局部 patch；只保留有限、有效、带法向的点，并记录每端采样数。
2. 以两端 `trackingPose` 相对变换或候选粗配准结果作为初值；初值只用于加速，不作为接受条件。必要时通过现有 coarse aligner adapter 生成第二个初值。
3. 执行 robust point-to-plane ICP/等价 surface registration，输出 `relativePose`、inlier correspondence、residual、overlap 和迭代状态。验证器不得复用 ReLOC 内部的 candidate pointer 或 map pointer。
4. 用 `J^T J` 或等价 Hessian 估计 6DoF observability，并生成各向异性 6x6 information matrix。近似平面或法向单一时允许保留受限方向信息，但若关键方向不可观测则 reject 或降权，不得伪造全秩强边。
5. 将同一 `surfaceAnchorId` 的多个时间观测聚成 promotion group；使用 SE(3) 相对位姿一致性和质量统计做多帧确认。`RecoveryEdge` 只在单帧通过后生成，`SurfaceRevisitEdge` 只有 promotion group 达到配置的最小独立观测数后生成。

指标定义必须写入 CSV，不能只写一个总分：`overlap` 的分子/分母、`correspondenceCount`、inlier residual、normal coverage、observability、初值来源、最终状态和 reject reason 均要可复盘。这样“回到同一颗牙的另一面”可以凭点云重合成立，而不会被相机朝向或位姿平面规则误拒绝。

### 不同组件的边界

- `LoopCueDetector`：只负责非相邻候选召回和候选事实输出。
- `SurfaceRevisitVerifier`：只负责相对 SE(3)、overlap、residual、corr、normal coverage、observability 和 reject reason。
- `OptimizationScheduler`：只负责触发、排队、去重和生命周期，不持有 ICP 算法状态。
- `PoseGraphOptimizationBackend`：只负责节点/边优化和 pose overlay，不直接参与 tracking decision。
- `Output/Refusion`：只消费经过 epoch 校验的 overlay，不修改前端 accepted truth。

### 最小实现切片与 API 语义

建议按以下文件边界拆任务，先补契约再补算法：

| 切片 | 首要 owner | 预期新增/修改边界 | 输入 | 输出 |
| --- | --- | --- | --- | --- |
| Snapshot | `AcceptedFramePostCommitWorkflow` | `Optimization/GraphTypes.*`、commit continuation | committed record、source diagnostics | `GraphFrameSnapshot`、`SequentialEdgeFact` |
| Mailbox | `OptimizationScheduler` | `GraphSnapshotMailbox`、worker lifecycle | snapshot/edge facts、optimization request | coalesced request、backlog metrics |
| Loop frontend | `LoopCueDetector` / `SurfaceRevisitVerifier` | `Optimization/LoopClosure.*` | immutable snapshots、anchor index、ReLOC observation | cue、accepted/rejected edge facts |
| Graph backend | `PoseGraphOptimizationBackend` | backend interface + one implementation | nodes、typed edge facts、budget | `OptimizedPoseOverlay` |
| Output | `Output/Refusion` | independent map/mesh version owner | snapshot batch + ready overlay | versioned pose/mesh + sanity report |

`SlamInterface::GlobalOptimization()` 的 V3 语义应改为“提交一个异步 optimization request”：runtime/lifecycle 有效、session epoch 有效且 request 成功入队时返回 `true`；`false` 仅表示 runtime 未运行、scheduler 未安装/已停止、epoch 无效或 queue 拒绝。`true` 不表示优化或 mesh 已完成，也不在调用栈中等待求解/重融合。每个 request 都有 `requestId` 和状态 `Queued/Running/Ready/Rejected/Stale/Cancelled`，通过 metrics/CSV/log 查询 base epoch、开始/结束时间、队列原因和对应 `globalVersion`。legacy `_fusionMgr` 路径继续保留原有同步语义；V3 不复用 legacy 的同步假设。

V3 的 point-cloud/frame-RT callbacks 只能在 `Ready` overlay/refusion version 产生之后异步触发；`Finish()` 当前已有的最终 snapshot callback 仍按现有 public 语义执行，不应被误报为 global optimization 完成。`Mode00/Mode01/Mode10/Mode11` 继续沿用现有定义：`Mode10/11` 开启 continuous，`Mode01/11` 开启 batch-end；本阶段不改变 `Pause/Finish/Stop` 的公共行为。

Scheduler 对外最小操作应收敛为四类：`publishSnapshot(snapshot)`、`publishEdgeFact(fact)`、`requestOptimization(kind, targetEpoch, fullResync)`、`requestStop(mode)`。其中 `fullResync=true` 要求后台从当前完整 snapshot batch 重建图；普通 continuous request 只要求处理到最新 epoch。`pollRequest()` 不能再用 `NotImplemented` 作为正常空队列返回值，应返回“无请求”与“调度失败”两个可区分状态。

完整 ORB-SLAM / RTAB-Map / VINS、视觉词袋、Scan Context 和完整 BA 都不符合当前牙扫数据模型，不作为第一版核心。

## 推荐分阶段路线

### GO-0：文档与证据基线

目标：

- 明确 `global-opt` 原型不是完整回环方案。
- 归档可复用边界与不可复用接线。

输出：

- 本文档。
- 可选：`global-opt` dirty diff 摘要。

非目标：

- 不改 C++。
- 不引入第三方库。
- 不重开 P0/P1/P2/P3/P4。

### GO-1：Graph snapshot 与后台 scheduler owner

目标：

- 在 `TrackingV3Runtime + TrackingSession + AcceptedFrameStore` 边界建立 immutable `GraphFrameSnapshot`。
- 为 keyframe/anchor、`SequentialEdge`、`RecoveryEdge`、`SurfaceRevisitEdge` 定义 typed facts，不把裸 map 指针跨线程传给后台。
- 让 `OptimizationScheduler` 支持连续后台 request、显式 request、去重和取消，但此阶段不调用真实优化器。
- 明确 `trackingPose`、`globalPose`、`baseEpoch` 和 `OptimizedPoseOverlay` 的 owner。

关键约束：

- 不直接 cherry-pick 旧 `SlamInterfaceTrackingV3Session` 接线。
- 不让后台线程直接读取或修改 `AcceptedFrameStore`、`TrackingDecision.pose` 或 live TSDF map。
- 不把 `recoveryEpisodeId` 当作历史 surface anchor id；ReLOC 的历史匹配 provenance 必须单独记录。
- 不默认改变 `Pause()`、`Finish()` 或前端 tracking decision 语义。

依赖 owner：

- typed retained accepted frame history。
- graph snapshot 的短锁复制或 commit 后 immutable 发布。
- final mesh 输出仍走 `TrackingV3ComponentGraph::extractFinalMesh()`。

实现切片：

- `AcceptedFramePostCommitWorkflow` 在 commit continuation 的最后一步生成 snapshot；不要从 `TrackingV3Runtime` 重新读取 store，也不要复制 `SurfaceMapIntegrationRequest` 的原始指针字段。
- `GraphSnapshotBuilder` 为每个 committed record 生成 snapshot，并按 node-admission policy 选择 solver node；只有前后节点 pose 有效且 `predecessorContinuity=Continuous` 时才生成 `SequentialEdgeFact`。`RecoveryGap/Unknown` 时只记录 recovery/risk fact，不生成单位阵或伪顺序边。
- `OptimizationScheduler` 增加独立 mailbox mutex、condition variable 和 worker 状态；runtime 的现有 `mutex` 只保护前端状态。
- `GlobalOptimization()` 在这里先完成 request enqueue/状态返回；真实 backend 仍由 GO-3 提供。

输出契约：

- `graph_snapshot_<sessionEpoch>.csv`：每个 committed snapshot 一行，包含 commit/frame/source index、tracking pose validity、node admission reason、predecessor continuity、recovery episode 和 retained-surface 状态。
- `optimization_scheduler_<sessionEpoch>.csv`：request kind、目标 epoch、队列深度、coalesced/dropped/cancelled 原因和耗时。

验证：

- focused contract：快照不可变、边类型可区分、scheduler 生命周期不影响前端。
- 真实数据只检查前端 tracking 输出与后台队列 backlog，不开启 pose correction。
- 必测异常：快照复制失败、队列满、`Finish()` drain、`Stop()` cancel、重复 request 和 session epoch 变化。

### GO-2：Conservative LoopCueDetector 与 SurfaceRevisitVerifier

目标：

- 只产生候选和验证事实，不直接修改图和 pose。
- 把 ReLOC 成功记录为 `RecoveryEdge`；只有独立表面重访验证通过后才产生 `SurfaceRevisitEdge`。

第一版 candidate 条件：

- 非相邻 keyframe/anchor；只有 `sourceIndexValid=true` 时 source index 才能排除近邻伪回环，否则使用显式 node continuity，不能把 frame gap 当作空间顺序。
- 宽松 pose/BBox/surface-index 只负责召回，不作为同面或同姿态硬条件。
- 两端是 accepted/fusion-eligible 且有可复用的 immutable surface snapshot。
- 用局部点云粗配准、鲁棒 point-to-plane ICP、TSDF/raycast reference 验证任意 SE(3) 相对位姿。
- 记录 overlap、residual、correspondence、normal coverage、observability、candidate provenance 和 reject reason。
- 要求连续多帧或时间簇提供一致证据，抑制重复牙齿几何造成的单帧误匹配。

输出：

- `LoopCue`、`RecoveryEdgeFact`、`SurfaceRevisitEdgeFact`。
- CSV / log：accepted/rejected candidate、Recovery→Revisit promotion、验证残差和可观测性。

实现顺序：

1. `LoopCueDetector` 从 mailbox 收到新 anchor 后，先做 temporal exclusion 和 metadata 宽召回，输出候选 ID，不修改图。
2. `SurfaceRevisitVerifier` 读取两端 retained `SurfaceFrame` 的 positions/normals/validity，生成局部 patch，执行粗配准和 robust point-to-plane ICP；输出相对 pose、质量事实和 reject reason。
3. 对每个 recovery episode 维护 `RecoveryObservation -> AttributedRecoveryEdge -> PromotedSurfaceRevisit` 状态。第一条 accepted ReLOC 结果只能到第二态；只有同一历史 anchor 在配置的多帧窗口内重复通过几何验证，才提升到第三态。
4. 候选被拒绝或 promotion 未完成时，事实仍写 CSV/log，但不得调用 pose graph backend。

`ReLOCRecoveryWorkflow` 不修改 ReLOC 算法内部，只在 adapter/workflow 边界补充 `RecoveryObservation`：触发原因、lost episode 起点、断连前最后 committed ordinal、恢复帧和 ReLOC 诊断。历史 anchor 的最终 ID 由 verifier/index attribution 给出。

第一版验证输出至少包含：

- `loop_candidates.csv`：candidate/source/target、召回原因、时间间隔和状态；
- `surface_revisit_verification.csv`：relative pose、overlap、residual、correspondence、normal coverage、observability、promotion group；
- `recovery_edge_promotion.csv`：episode、recovery anchor attribution、promotion state、reject reason。

非目标：

- 不引入视觉词袋。
- 不做 Scan Context。
- 不调 tracking 阈值。
- 不调用 pose graph solver。

### GO-3：Incremental Robust Pose Graph shadow backend

目标：

- 对 keyframe/anchor 建立增量式 SE(3) 位姿图，在后台线程中有界运行。
- 前端继续使用 tracking truth；后台只发布 `OptimizedPoseOverlay` 和 edge diagnostics。

第一版 graph：

- 节点：GO-1 admission 后的 keyframe/anchor node；全量 committed frame 只保留在 snapshot generation，并通过 node association 提供 odometry/验证输入。每次 optimize 受 `maxGraphNodes`/`maxNewNodesPerCycle` 等预算约束，必要时再聚合成 submap。
- 边：
  - `SequentialEdge`；
  - `RecoveryEdge`；
  - `SurfaceRevisitEdge`；
  - first-frame/jaw anchor prior。
- robust kernel 或 switchable constraint：必须有，避免坏回环毁图。
- 信息矩阵反映 residual、overlap、normal coverage 和 Hessian 可观测性。
- backend 接口最少提供 `reset(GraphEpoch)`、`appendNode(snapshot)`、`appendEdge(fact)`、`optimize(OptimizationBudget)` 和 `pollOverlay()`；solver library 只能藏在该接口后面。
- 每次 optimize 必须带 `maxWallTime`、`maxNodes`、`maxEdges` 或等价预算；到达预算时在安全点返回当前 overlay，不得继续占用前端线程。
- 输出：
  - optimized pose CSV；
  - edge residual / information CSV；
  - rejected or switched edge CSV；
  - changed-frame / base-epoch summary。

非目标：

- 不做完整 BA。
- 不优化点。
- 不直接回写 `AcceptedFrameStore` 或前端 `lastAcceptedPose`。
- 不在此阶段发布重融合 mesh。

shadow 发布规则：

- GO-3 只把 overlay 写入独立 `OverlayStore` 和 CSV，不调用 `OutputFusionProjection`，不替换 `TrackingV3ComponentGraph` 的 tracking-reference map。
- 首次加入坏回环时必须能看到 robust weight/switch value 下降、edge status 变为 `Switched` 或 `Rejected`，而不是让整图直接失败。
- backend 输入中任何节点/边的 epoch 不连续，都返回 `Stale` 并要求 scheduler 重新发送完整 snapshot batch；不能对缺失节点做静默补零。

验证：

- 固定数据逐组检查回环闭合误差、顺序边残差、坏边隔离和 pose changed-set。
- 运行 shadow 模式，确认前端耗时、后台 backlog 和 tracking result 与未启用优化时一致。
- 产物固定为 `optimized_poses.csv`、`pose_graph_edges.csv`、`pose_graph_rejected_edges.csv`、`pose_overlay_summary.csv`；每行带 `sessionEpoch/baseEpoch/graphEpoch`。

### GO-4：Versioned background refusion 与安全发布

目标：

- 只有当 GO-3 的 overlay 在固定数据上稳定改善，才在独立 output/refusion map 上重融合。
- 通过 `baseEpoch`、mesh/residual sanity gate 和 changed-set 校验后，原子发布 global pose/mesh version。
- 首版只发布 global pose/mesh version，不自动 rebase 前端 reference；rebase 作为后续独立 gate，不能在任意前端帧中途切换 reference。

GO-4 前收尾判定：

- GO-3 字母子阶段到 GO-3U 截止；后续不再创建 GO-3V/GO-3W 或新的 preflight 子阶段。
- GO-4 的目的不是继续修 loop candidate 或 pose graph 小问题，而是验证能否安全消费已稳定的 `OptimizedPoseOverlay`，生成独立的 versioned global mesh。
- 打开 GO-4 implementation 前，必须满足：`graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`externalSolverInputReady=true`；no-edge 明确返回 `NoUsableSurfaceRevisitEdges` 并跳过 refusion；delta/rotation 不触发 `ExcessivePoseDelta`；changed pose 有优化前/后 RT 可审计；坏边有 rejected/switched 解释。
- 新数据到手后的统一验证入口是 `docs/planning/2026-07-29-go4-new-data-validation-runbook.md`；先按该 runbook 记录 RT 近邻、surface edge、shadow summary 和 blocked/pass 原因，再决定是否打开 GO-4 implementation。
- GO-4 第一版只能读取 immutable snapshot batch 和 global pose overlay，输出独立 `globalVersion`；不得读取 live `AcceptedFrameStore`，不得持有 tracking/runtime mutex，不得把 `SurfaceMapIntegrationRequest` 裸指针带入后台，不得回写 front-end tracking truth、motion prior、accepted truth 或 live TSDF。
- 如果上述目的打不成，优先怀疑 surface revisit 边不足或跨面 6DoF 约束不稳定、edge quality 跨数据集不一致、shadow correction 尚未证明 mesh 改善、refusion ownership 无法隔离、后台实时性不足或固定数据证据不代表真实长扫。此时结论应是 GO-4 blocked，而不是继续新增 GO-3 子阶段。

实现切片：

- `RefusionWorker` 从 immutable snapshot batch 和 `Ready` overlay 创建独立 output map；输入只允许 retained `SurfaceFrame` 和 scalar integration fact。
- `baseEpoch` 校验失败时丢弃整个 batch，不混用新旧 pose；重新从最新完整 snapshot batch 开始。
- sanity gate 至少检查：所有发布 pose 有限且有效、首帧/jaw prior 仍固定、关键顺序边和 accepted revisit edge 残差满足配置策略、mesh 顶点/面非空、mesh 覆盖未退化。
- 通过后以不可变 `globalVersion` 原子替换输出句柄；tracking map、`AcceptedFrameStore` 和 `lastAcceptedPose` 不变。

验证维度：

- 12 组数据逐组 mesh 非空。
- mesh 视觉覆盖不能退化。
- 和 legacy 的 mesh / RT / runtime 做对比。
- Recovery→Revisit promotion 和 loop edge false positive 率可解释。
- 前端 tracking pose、后台 optimized pose 和最终发布 pose 的版本关系可追溯。
- 优化后 final mesh 不回到“所有帧叠加点云”错误路径。
- 必测异常：stale overlay、单条坏回环边、refusion 中途取消、空 mesh、epoch mismatch 和 publish 后新帧继续输入。

## 关键验收指标

### 功能

- V3 `GlobalOptimization()` 不再 unsupported。
- 有 loop candidate、RecoveryEdge 和 SurfaceRevisitEdge 日志，但坏候选不会进入 pose graph。
- pose graph 输出 optimized poses。
- versioned background refusion 后发布的 `FinalFusionFront.ply` 非空且视觉正常。

### 正确性

- 优化前后相邻 RT jump 不应恶化。
- 回环闭合误差应下降。
- 被 reject 的 loop edge 有明确原因。
- 不因单个坏 loop edge 拉坏整条轨迹。

### 性能

- 回环候选和图优化在后台有界运行，不允许阻塞默认逐帧 tracking hot path。
- 后台 backlog、单次优化耗时和丢弃过期 request 的数量必须可观测。
- 输出/refusion 只能消费独立 snapshot，不得把重融合耗时带回前端 tracking。

### 架构

- `PointImage` / `RangeImage` 只留在 adapter/backend 内。
- 不重引入旧 worker/manager ownership。
- optimization backend 不直接污染 tracking decision / candidate selection。
- re-fusion 使用 V3 map ownership，不绕开当前 final mesh 机制。

## 不建议的路线

- 不直接合并 `D:\code\slam-refactor-global-opt` 的 dirty worktree。
- 不把 `Pause()` 默认强制触发全局优化。
- 不移植 ORB-SLAM3 / VINS-Fusion / RTAB-Map 完整系统。
- 不把 DBoW2 / Scan Context 当第一版牙扫回环检测核心。
- 不把 EIBA 作为第一版 backend，除非先证明牙扫数据能稳定产生跨帧特征轨。
- 不做全帧实时全局 ICP，也不把 `TeethScanOpt::registration()` 直接升级成 continuous backend。
- 不把 ReLOC accepted 直接当作 SurfaceRevisitEdge。
- 不要求回环两端扫描面、相机朝向或位姿面相同。
- 不为回环先调 tracking 阈值。
- 不改 ReLOC internals。

## 可选实现参考

以下资料只用于实现 `PoseGraphOptimizationBackend` 的因子、鲁棒核和增量更新；库是否已经安装不改变本文的算法与 owner 结论。

- GTSAM official：`https://gtsam.org/`
- GTSAM GitHub：`https://github.com/borglab/gtsam`
- g2o GitHub：`https://github.com/RainerKuemmerle/g2o`
- Ceres Solver：`https://ceres-solver.org/`
- Ceres license：`https://ceres-solver.readthedocs.io/latest/license.html`
- Open3D global optimization：`https://www.open3d.org/docs/latest/python_api/open3d.registration.global_optimization.html`
- Open3D multiway registration：`https://open3d.org/docs/latest/tutorial/pipelines/multiway_registration.html`

## 新对话建议引用 Prompt

可以在新对话直接粘贴：

```text
请基于 D:\code\slam-refactor 当前源码和以下文档继续评估 Tracking V3 下一阶段“回环检测 + 全局位姿图优化”方案：

docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md

约束：
- 先按当前源码 / git 状态核实，不只相信文档。
- 不直接合并 D:\code\slam-refactor-global-opt dirty worktree。
- global-opt 原型只能作为 batch-end backend / refusion 参考，不视为完整回环方案。
- 每次只打开一个 owner boundary。
- 不改 ReLOC internals。
- 不调 tracking 阈值。
- 不把 PointImage / RangeImage 放回 V3 core。
- 不移植完整 ORB-SLAM / RTAB-Map / VINS 系统。

请优先评估：
1. 当前 V3 如何从 AcceptedFrameStore 生成无裸指针的 immutable graph snapshot。
2. RecoveryEdge 与 SurfaceRevisitEdge 如何在 ReLOC 断连续连和同牙不同面场景中保持语义分离。
3. LoopCueDetector、SurfaceRevisitVerifier、PoseGraphOptimizationBackend 和 output/refusion 的 owner boundary 如何定义。
4. 如何在前端 tracking 不被阻塞的情况下，实现增量式鲁棒位姿图和 epoch 版本发布。
5. 按 GraphFrameSnapshot、typed edge fact、OptimizedPoseOverlay 和 baseEpoch 契约拆出 GO-1~GO-4，并明确每阶段的 CSV/log、contract test 和 stale/backlog 异常验收。
```

## 当前建议结论

最短正确路径：

1. 不直接 merge `global-opt`。
2. 先建立 immutable graph snapshot、edge taxonomy 和后台 scheduler owner。
3. 再做保守 `LoopCueDetector` 与 `SurfaceRevisitVerifier`，把 ReLOC 只记录为 `RecoveryEdge`。
4. 接入增量式鲁棒 SE(3) pose graph，先以 shadow overlay 运行，不改前端 tracking truth。
5. 最后接 versioned background refusion，并在安全 epoch 发布 global pose/mesh。

实施判定：GO-1 通过前不得开始 GO-2；GO-2 没有可解释的 `SurfaceRevisitEdgeFact` 和 false-positive 记录，不得开始 GO-3；GO-3 没有稳定的 `baseEpoch`、changed-set、坏边隔离和 backlog 证据，不得开启 GO-4。`GlobalOptimization()` 的“成功”只表示异步请求已入队，不表示本次已经完成全局优化或 mesh 发布。

Ponytail 判断：

- 先做 surface-revisit pose graph，不做完整 BA 或全帧实时 ICP。
- 先分离 RecoveryEdge 和 SurfaceRevisitEdge，不把 ReLOC 当回环。
- 先验证 edge/pose overlay 和后台 backlog，再打开重融合发布。
