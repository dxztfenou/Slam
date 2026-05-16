# Tracking V3 Log Schema

## 目标

Tracking V3 继续使用旧项目日志方法：`LogInfo`、`LogWarn`、`LogError`、`LogDebug`、`LogTrace`。本文只约束字段、等级和默认输出边界，不引入新日志框架。

默认 `info` 级日志用于会话级和帧级摘要，不能输出逐点、逐迭代、逐候选明细。细粒度诊断只能进入 `debug` / `trace`，或由后续显式采样开关控制。

## 通用字段

| 字段 | 含义 |
|---|---|
| `module` | `TrackingV3` 子模块，例如 `FrameIngress`、`ReferenceProvider`、`MotionPrior`、`FineAligner`、`PoseValidator`、`ReLOCAdapter`、`OptimizationScheduler` |
| `event` | 事件名，例如 `FrameAccepted`、`TrackingRisk`、`FinishRequested`、`StopRequested` |
| `frameId` | 源帧编号；非帧事件可为 `-1` |
| `statusCode` | `TrackingStatusCode`，`0` 正常，负数失败 |
| `reason` | 可读原因，必须与 reason code 对齐 |
| `elapsedMs` | 当前 stage 或事件耗时，允许为空 |
| `sourceKind` | frame source 类型，例如 `Synthetic`、`LegacyPointImage`、`LegacyRangeImage`、`Unknown` |

## Info

`info` 只允许输出稳定摘要：

| 事件 | 必要字段 |
|---|---|
| `SessionStarted` / `SessionStopped` | `module`、`event`、`statusCode`、`reason` |
| `FrameAccepted` | `frameId`、`statusCode`、`priorSource`、`referenceSource`、`residual`、`overlap`、`corrCount`、`decisionReason` |
| `FrameRejected` | `frameId`、`statusCode`、`riskReason`、`overlap`、`corrCount`、`decisionReason` |
| `FrameSourceSummary` | `sourceFrames`、`sourceExhausted`、`sourceFailures`、`sourceSynthetic`、`sourceLegacyPoint`、`sourceLegacyRange`、`sourceUnknown` |
| `ReLOCResult` | `frameId`、`triggerReason`、`candidateCount`、`selectedDelta`、`statusCode` |
| `OptimizationSchedulerEvent` | `event`、`mode`、`frameId`、`reason` |
| `BackendSelected` | `backend`、`requestedResidency`、`allowCpuFallback`、`statusCode` |
| `ValidationSummary` | `evaluated`、`accepted`、`rejected`、`lowConfidence`、`lowOverlap`、`lowCorr`、`highResidual`、`largeJump`、`unstable`、`lastResidual`、`lastOverlap`、`lastCorr`、`lastPoseUpdateMm`、`lastPoseUpdateRad` |
| `SurfaceMapIndexSummary` | `voxelSizeMm`、`indexedVertices`、`voxels`、`nearestQueries`、`nearestHits`、`nearestCandidates`、`avgCandidatesPerQuery` |
| `ReferenceSummary` | `requested`、`meshCandidate`、`meshPatch`、`pointMapFallback`、`meshAdoptionDisabled`、`meshRejectMissingPose`、`meshRejectQuality`、`meshRejectPointMapBetter`、`tsdfRaycastCandidate`、`tsdfRaycastReference`、`tsdfRaycastAdoptionDisabled`、`tsdfRaycastRejectMissingContext`、`tsdfRaycastRejectQuality`、`tsdfRaycastRejectPointMapBetter`、`mapProjectiveCandidate`、`mapProjectiveReference`、`mapProjectiveAdoptionDisabled`、`mapProjectiveRejectMissingContext`、`mapProjectiveRejectFusionContext`、`mapProjectiveRejectQuality`、`mapProjectiveRejectPointMapBetter`、`mapProjectiveRejectPoseStep`、`guideCandidate`、`guideFrameReference`、`guideAdoptionDisabled`、`guideRejectMissingContext`、`guideRejectQuality`、`guideRejectPointMapBetter`、`guideRejectPoseStep`、`guideRejectFusionRisk`、`guideRejectConsecutive`、`meshRefresh`、`meshRefreshSkipped`、`meshRefreshFailed`、`lastMeshFrames`、`lastMeshVertices`、`lastMeshFaces`、`lastMeshStatus`、`lastMeshValid`、`lastMeshOverlap`、`lastTsdfRaycastValid`、`lastTsdfRaycastOverlap`、`lastMapProjectiveValid`、`lastMapProjectiveOverlap`、`lastMapProjectiveFrames`、`lastMapProjectiveFusionEligibleFrames`、`lastMapProjectivePoints`、`lastMapProjectiveStepMm`、`lastMapProjectiveStepRad`、`lastGuideValid`、`lastGuideOverlap`、`lastGuideStepMm`、`lastGuideStepRad`、`lastGuideConsecutive`、`lastPointMapValid`、`lastPointMapOverlap`、`meshMinValid`、`meshMinOverlap`、`meshMaxOverlapDrop`、`tsdfRaycastMinValid`、`tsdfRaycastMinOverlap`、`tsdfRaycastMaxOverlapDrop`、`mapProjectiveMinFrames`、`mapProjectiveMaxFrames`、`mapProjectiveMinEligibleFrames`、`mapProjectiveMinValid`、`mapProjectiveMinOverlap`、`mapProjectiveMaxOverlapDrop`、`mapProjectiveMaxStepMm`、`mapProjectiveMaxStepRad`、`guideMinValid`、`guideMinOverlap`、`guideMaxOverlapDrop`、`guideMaxStepMm`、`guideMaxStepRad`、`guideRequireLastFusionEligible`、`guideMaxConsecutive` |
| `SurfaceMapRuntimeSummary` | `loadedFrames`、`processedFrames`、`accepted/rejected` 相关计数、`alignPointToPlaneCandidate`、`alignPointToPlane`、`alignPointToPointFallback`、`alignPclGicpCandidate`、`alignPclGicp`、`alignPclGicpFallback`、`alignPclGicpFailed`、`alignPclGicpRejectDisabled`、`alignPclGicpRejectResidual`、`alignPclGicpRejectPoseUpdate`、`alignPclGicpRejectUpdateGrowth`、`alignPclGicpRejectOverlap`、`alignPclGicpRejectCorr`、`alignPclGicpInternalUnavailable`、`alignLastResidual`、`alignLastOverlap`、`alignLastCorr` |

`FrameSourceSummary` 的字段顺序与取值应由 `frameSourceDiagnosticValues()` 这类 helper 统一生成，避免 source、runner、log schema 各自手写字段名。

`ValidationSummary`、`SurfaceMapIndexSummary`、`ReferenceSummary` 和 `SurfaceMapRuntimeSummary` 属于 run 级结构化摘要，只能每次 smoke / run 输出一次，不允许逐帧刷 `info`。

`ReferenceSummary` 中的 `meshPatch` 表示实际用于 alignment reference 的 mesh patch 次数；`meshCandidate` 表示 mesh / TSDF reference cache 被评估的次数。mesh reference 必须携带 `frame + predictedPose` 并通过 `meshMinValid / meshMinOverlap / meshMaxOverlapDrop` 质量门槛，否则记录到 `meshRejectMissingPose`、`meshRejectQuality` 或 `meshRejectPointMapBetter` 并回落 `pointMapFallback`。如果候选通过质量门槛但默认 adoption 关闭，记录到 `meshAdoptionDisabled` 并仍回落 point-map；这是第一阶段避免已知回归进入主链路的保护字段。`meshRefresh*` 和 `lastMesh*` 是候选 reference cache 的诊断字段，不允许作为逐帧 `info` 输出。

`tsdfRaycastCandidate / tsdfRaycastReference` 描述 Stage 125 起新增的旧 TSDF raycast reference adapter 候选。它从 `LegacyOctreeTsdfBackend` 内部用旧 `FusionAttach::raycast_teeth()` 按 `predictedPose` 从 TSDF 零交叉生成当前视角 reference，并把旧 `PointImage` 立即转换回 V3 `SurfaceMapReferenceResult`；旧类型不得越过 backend 边界。`tsdfRaycastAdoptionDisabled` 表示候选通过质量门槛但默认只诊断、不进入 alignment；`lastTsdfRaycastValid / lastTsdfRaycastOverlap` 用来观察 view-pose raycast reference 是否比 point-map fallback 更接近旧链路语义。

`mapProjectiveCandidate / mapProjectiveReference` 描述 Stage 123 起新增的地图一致性 projective reference。它从最近多个 accepted frame 的 `SurfaceFrame` 输入边界提取 map-space point snapshot，并只优先使用通过 TSDF fusion eligibility 的帧作为 reference context；因此它不是单帧 guide-frame，也不是新增 ICP/GICP registration 候选。`mapProjectiveRejectFusionContext` 表示近期没有足够 fusion-eligible 上下文，`mapProjectiveRejectPoseStep` 表示 predicted pose 相对上一 accepted pose 的步长越界，`mapProjectiveRejectQuality` 和 `mapProjectiveRejectPointMapBetter` 表示质量门槛或与 point-map fallback 对比不通过。`lastMapProjectiveFrames / lastMapProjectiveFusionEligibleFrames / lastMapProjectivePoints` 用于确认 reference 来自多帧地图上下文和 post-alignment/fusion feedback。

`guideCandidate / guideFrameReference` 描述基于 `lastAcceptedFrame + lastAcceptedPose + predictedPose` 的 guide-frame projective reference 候选。它不是旧 `PointImage` / `RangeImage` 回流，也不触碰 ReLOC；它只把上一 accepted `SurfaceFrame` 的有序 surface 作为局部 reference 上下文。`guideAdoptionDisabled` 表示候选质量通过但被配置为只诊断不采用；`guideFrameReference` 表示实际进入 alignment 的次数。Stage 122 起 guide-frame adoption 还必须通过风险门槛：`guideRejectPoseStep` 表示 predicted pose 相对上一 accepted pose 的平移或旋转步长过大；`guideRejectFusionRisk` 表示上一帧没有通过 TSDF fusion eligibility，不再把这个局部帧当作可靠 guide；`guideRejectConsecutive` 表示连续使用 guide-frame reference 超过上限，需要回到 point-map/map reference 降低局部漂移风险。`lastGuideStepMm / lastGuideStepRad / lastGuideConsecutive` 和 `guideMaxStepMm / guideMaxStepRad / guideRequireLastFusionEligible / guideMaxConsecutive` 用于 run 级诊断。guide-frame 只能作为向 map/projective reference 过渡的局部 reference，不能被解释为最终连续融合已经通过。

`SurfaceMapRuntimeSummary` 中的 `alignPclGicpCandidate` 表示 PCL/GICP 成熟库候选被评估的次数；`alignPclGicp` 表示最终采用次数；`alignPclGicpFallback` 表示评估后回退；`alignPclGicpFailed` 表示候选自身失败。`alignPclGicpReject*` 字段用于记录为什么没有采用成熟库候选：诊断禁用、residual 没有足够改善、相对 initial 的 pose update 过大、相对内部 ICP 的 update 增长过大、overlap / correspondence 回归或内部 ICP 不可用。第一阶段允许这些字段为诊断候选，不要求默认采用。

`TrackingV3PoseDiagnostics.csv` 可输出逐帧候选对比字段：`internalIcpResidual/Overlap/Corr/Update*`、`pclGicpCandidateResidual/Overlap/Corr/Update*`、`pclGicpResidualRatio`、`pclGicpExtraUpdate*` 和 `pclGicpDecision`。这些是离线 CSV 诊断，不进入默认逐帧 `info` 日志。

## Warn

`warn` 用于可恢复异常：

- CUDA backend 不可用并 fallback 到 CPU。
- LK 质量不足，转 Particle fallback。
- reference 有效点不足但仍可继续尝试。
- overlap 或 corrCount 偏低。
- alignment 的几何修正量过大，表明当前初值或局部解需要风险标记。
- ReLOC adapter 失败但 session 仍可继续。

## Error

`error` 只用于不可恢复或需要宿主感知的失败：

- 输入参数或 frame 数据非法。
- CPU 内存不足。
- CUDA 显存不足。
- 旧模块返回不可恢复错误。
- session 生命周期状态非法且无法自动恢复。

## Debug / Trace

`debug` 可以输出 stage 级诊断，例如 LK inlier ratio、ICP iteration summary、candidate score summary。

`trace` 才允许输出逐候选、逐迭代或逐点级细节。默认运行和 benchmark 不应启用此类输出。

## Frame Source 诊断边界

Frame source 只允许默认输出结构化摘要，不允许逐帧刷 `info`。当前 contract runner 已使用一行摘要字段：

| 字段 | 含义 |
|---|---|
| `sourceFrames` | source 实际产出的 frame 数量 |
| `sourceExhausted` | source 正常耗尽次数，通常一次 run 为 `1` |
| `sourceFailures` | source 在产出 frame 前失败的次数 |
| `sourceSynthetic` | `SurfaceSourceKind::Synthetic` 计数 |
| `sourceLegacyPoint` | `SurfaceSourceKind::LegacyPointImage` 计数，只能出现在 adapter/source 边界 |
| `sourceLegacyRange` | `SurfaceSourceKind::LegacyRangeImage` 计数，只能出现在 adapter/source 边界 |
| `sourceUnknown` | 未识别 source kind 计数，应保持为 `0` |

如果后续需要定位某一帧 source 输入，逐帧 source 明细应进入 `debug` 或 contract runner 的结构化输出，不进入默认 `info`。

## OptimizationScheduler 第一阶段约束

第一阶段只记录以下事件，不触发任何 batch / continuous optimization backend：

- `FrameAccepted`
- `TrackingRisk`
- `FinishRequested`
- `StopRequested`

`FrameCountThreshold`、路径误差、回环、连续低 overlap 等只保留为后续 TODO 字段，不在第一阶段生成优化请求。
