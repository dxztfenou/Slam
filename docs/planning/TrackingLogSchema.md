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
| `ValidationSummary` | `evaluated`、`accepted`、`rejected`、`lowConfidence`、`lowOverlap`、`lowCorr`、`highResidual`、`largeJump`、`staleAcceptedPoseRestart`、`ungroundedReferenceLargeUpdate`、`groundedReferenceLargeUpdate`、`pclGicpRecoveryLargeUpdate`、`lowFrameQuality`、`lowFramePoints`、`unstable`、`lastResidual`、`lastOverlap`、`lastCorr`、`lastPoseUpdateMm`、`lastPoseUpdateRad`、`lastUngroundedReferenceStepFromLastAcceptedMm`、`lastUngroundedReferenceStepFromLastAcceptedRad`、`lastUngroundedReferenceFrameGap`、`lastStaleAcceptedPoseStepFromLastAcceptedMm`、`lastStaleAcceptedPoseStepFromLastAcceptedRad`、`lastStaleAcceptedPoseFrameGap`、`lastGroundedReferencePoseUpdateMm`、`lastGroundedReferencePoseUpdateRad`、`lastPclGicpRecoveryPoseUpdateMm`、`lastPclGicpRecoveryPoseUpdateRad`、`lastFrameValidPoints`、`lastFrameValidRatio` |
| `ValidationOptions` | `minConfidence`、`minOverlap`、`minCorr`、`maxResidualMm`、`maxPoseUpdateMm`、`maxPoseUpdateRad`、`maxUngroundedReferencePoseUpdateMm`、`maxUngroundedReferencePoseUpdateRad`、`maxUngroundedReferenceStepFromLastAcceptedMm`、`maxUngroundedReferenceStepFromLastAcceptedRad`、`minUngroundedReferenceStepFromLastAcceptedFrameGap`、`maxStaleAcceptedPoseStepFromLastAcceptedMm`、`maxStaleAcceptedPoseStepFromLastAcceptedRad`、`minStaleAcceptedPoseStepFromLastAcceptedFrameGap`、`maxGroundedReferencePoseUpdateMm`、`maxGroundedReferencePoseUpdateRad`、`maxPclGicpRecoveryPoseUpdateMm`、`maxPclGicpRecoveryPoseUpdateRad`、`minFrameValidPoints`、`minFrameValidRatio`、`requireStableAlignment`、`allowBootstrapWithoutGeometry` |
| `SurfaceCameraModel` | `fx`、`fy`、`cx`、`cy`、`valid` |
| `PipelineOptions` | `retryRecoverableWithTsdfRaycastReference` |
| `MotionPriorOptions` | `maxLkFeatures`、`lkQualityLevel`、`lkMinDistancePx`、`lkWindowSizePx`、`lkMaxLevel`、`maxForwardBackwardErrorPx`、`maxRawPairDistanceMm`、`maxAcceptedResidualMm`、`enableDiagnosticLkCandidate`、`adoptDiagnosticLkCandidate`、`enableOrderedRigidFallback`、`orderedFallbackStridePx`、`maxOrderedFallbackPairs`、`minCorrespondences`、`minAcceptedConfidence`、`maxAcceptedStepTranslationMm`、`maxAcceptedStepRotationRad`、`constantVelocityFallbackConfidence`、`enableLegacyParticleFallback`、`legacyParticlePointSampleCount`、`legacyParticleInterDistanceMm`、`legacyParticleInterNum`、`legacyParticleCodeNum`、`legacyParticleCorrRatio`、`legacyParticleCorrDeleteRatio`、`legacyParticleSampleX`、`legacyParticleSampleY`、`enableTrackingOnlyPriorChain`、`advanceTransientStateOnEstimate` |
| `CoarseAlignerOptions` | `source=LegacyRaycastParticle`、`pointSampleCount`、`interDistanceMm`、`interNum`、`codeNum`、`corrRatio`、`corrDeleteRatio`、`sampleX`、`sampleY`、`residualConfidenceScaleMm` |
| `FineAlignerOptions` | `maxIterations`、`enableLegacyProjectiveGuideAlignment`、`adoptLegacyProjectiveGuideAlignment`、`legacyProjective*`、`legacyParticleReference*`、`enablePclGicp`、`adoptPclGicp*`、`pclGicpRequireGroundedReference`、`adoptGroundedLargeUpdateRecovery` |
| `SurfaceMapIndexSummary` | `voxelSizeMm`、`indexedVertices`、`voxels`、`nearestQueries`、`nearestHits`、`nearestCandidates`、`avgCandidatesPerQuery` |
| `ReferenceSummary` | `requested`、`meshCandidate`、`meshPatch`、`pointMapFallback`、`meshAdoptionDisabled`、`meshRejectMissingPose`、`meshRejectQuality`、`meshRejectPointMapBetter`、`tsdfRaycastCandidate`、`tsdfRaycastReference`、`tsdfRaycastAdoptionDisabled`、`tsdfRaycastRejectMissingContext`、`tsdfRaycastRejectLowSource`、`tsdfRaycastRejectQuality`、`tsdfRaycastRejectPointMapBetter`、`mapProjectiveCandidate`、`mapProjectiveReference`、`mapProjectiveAdoptionDisabled`、`mapProjectiveRejectMissingContext`、`mapProjectiveRejectFusionContext`、`mapProjectiveRejectQuality`、`mapProjectiveRejectPointMapBetter`、`mapProjectiveRejectPoseStep`、`guideCandidate`、`guideFrameReference`、`guideAdoptionDisabled`、`guideRejectMissingContext`、`guideRejectQuality`、`guideRejectPointMapBetter`、`guidePointMapRescue`、`guideStaleRestartBypass`、`guideStaleRestartRecovery`、`guideRejectPoseStep`、`guideRejectFusionRisk`、`guideRejectConsecutive`、`meshRefresh`、`meshRefreshSkipped`、`meshRefreshFailed`、`lastMeshFrames`、`lastMeshVertices`、`lastMeshFaces`、`lastMeshStatus`、`lastMeshValid`、`lastMeshOverlap`、`lastTsdfRaycastValid`、`lastTsdfRaycastSourceValid`、`lastTsdfRaycastOverlap`、`lastMapProjectiveValid`、`lastMapProjectiveOverlap`、`lastMapProjectiveFrames`、`lastMapProjectiveFusionEligibleFrames`、`lastMapProjectivePoints`、`lastMapProjectiveStepMm`、`lastMapProjectiveStepRad`、`lastGuideValid`、`lastGuideOverlap`、`lastGuideStepMm`、`lastGuideStepRad`、`lastGuideConsecutive`、`lastPointMapValid`、`lastPointMapOverlap`、`meshMinValid`、`meshMinOverlap`、`meshMaxOverlapDrop`、`tsdfRaycastMinValid`、`tsdfRaycastMinOverlap`、`tsdfRaycastWeakPointMapRescueMinOverlap`、`tsdfRaycastMaxOverlapDrop`、`mapProjectiveMinFrames`、`mapProjectiveMaxFrames`、`mapProjectiveMinEligibleFrames`、`mapProjectiveMinValid`、`mapProjectiveMinOverlap`、`mapProjectiveMaxOverlapDrop`、`mapProjectiveMaxStepMm`、`mapProjectiveMaxStepRad`、`guideMinValid`、`guideMinOverlap`、`guideMaxOverlapDrop`、`guideMaxStepMm`、`guideMaxStepRad`、`guideRequireLastFusionEligible`、`guideMaxConsecutive`、`guideAllowStaleRestart`、`guideStaleRestartMaxStepMm`、`guideStaleRestartMaxStepRad`、`guideStaleRestartMinFrameGap` |
| `SurfaceMapRuntimeSummary` | `loadedFrames`、`processedFrames`、`accepted/rejected` 相关计数、`poseParticle`、`poseTrackingOnly`、`poseLastParticleResidual`、`alignPointToPlaneCandidate`、`alignPointToPlane`、`alignPointToPointFallback`、`alignGroundedLargeUpdateRecovery`、`alignLegacyProjectiveCandidate`、`alignLegacyProjective`、`alignLegacyProjectiveFallback`、`alignLegacyProjectiveFailed`、`alignLegacyIcpCandidate`、`alignLegacyIcp`、`alignLegacyIcpFailed`、`alignLegacyParticleReferenceCandidate`、`alignLegacyParticleReference`、`alignLegacyParticleReferenceFailed`、`alignLegacyParticleReferenceLastResidual`、`alignPclGicpCandidate`、`alignPclGicp`、`alignPclGicpRecovery`、`alignPclGicpFallback`、`alignPclGicpFailed`、`alignPclGicpRejectDisabled`、`alignPclGicpRejectResidual`、`alignPclGicpRejectPoseUpdate`、`alignPclGicpRejectUpdateGrowth`、`alignPclGicpRejectOverlap`、`alignPclGicpRejectCorr`、`alignPclGicpInternalUnavailable`、`alignPclGicpRejectUngrounded`、`alignLastResidual`、`alignLastOverlap`、`alignLastCorr` |

`FrameSourceSummary` 的字段顺序与取值应由 `frameSourceDiagnosticValues()` 这类 helper 统一生成，避免 source、runner、log schema 各自手写字段名。

`ValidationSummary`、`ValidationOptions`、`SurfaceCameraModel`、`PipelineOptions`、`MotionPriorOptions`、`CoarseAlignerOptions`、`FineAlignerOptions`、`SurfaceMapIndexSummary`、`ReferenceSummary` 和 `SurfaceMapRuntimeSummary` 属于 run 级结构化摘要，只能每次 smoke / run 输出一次，不允许逐帧刷 `info`。`SurfaceCameraModel` 用于确认 V3 smoke 的有序/projective correspondence 与同次 legacy `SetCameraMatrix` 口径一致，避免 JSON 默认相机与 legacy runtime 相机不一致导致 projected pixel 系统性偏移。`PipelineOptions` 用于确认 recoverable validation reject 后是否允许同帧切换到 TSDF raycast reference 再试一次；该开关默认关闭，只能通过 `trackingV3.pipeline.retryRecoverableWithTsdfRaycastReference=true` 显式打开，因此默认路径、reference-provider 层 rescue 和 pipeline retry 实验仍可区分。`MotionPriorOptions` 用于确认 LK 失败时是否允许已有的 ordered-rigid fallback、显式 legacy particle fallback、或 tracking-only raw prior chain 先给出帧间粗初值，避免直接回到 identity constant-velocity prior 后让 projective fine-aligner 从错误局部初值开始；legacy particle fallback 只能作为 `MotionPriorEstimator` / pose-provider 边界内的可插拔实现，旧 `PointImage` 只允许在该 adapter 内部临时构造。`enableTrackingOnlyPriorChain` 表示额外保留一条只服务 motion prior 的 raw 连续链：它可以用上一帧未提交估计生成下一帧候选，但该 pose 不进入 accepted history、world RT、fusion 或 reference anchor；只有 pipeline 后续 fine-aligner 和 validator 接受该候选后，才会通过正常 commit 进入 accepted 链。`advanceTransientStateOnEstimate` 是旧实验开关，只应作为对照诊断使用，不应作为默认修复路径。Stage 144 起，`enableDiagnosticLkCandidate` 用于确认是否把独立 `LkMotionPriorEstimator` 挂到 `MotionPriorEstimator` 边界后作为诊断候选；`adoptDiagnosticLkCandidate=false` 时，LK 候选仍输出逐帧 diagnostics，但 `confidence=0`，不会被 `HighestConfidencePoseInitializer` 选为默认粗初值。`CoarseAlignerOptions` 描述 Stage 157 后的 reference-bound 粗配准：只有 `ReferenceResult` 携带 TSDF raycast ordered reference 与有效 reference pose 时，`LegacyRaycastParticleCoarseAligner` 才临时构造旧 `PointImage` 并调用旧 `ParticleTrack` 产生一个 initial-pose 候选；该候选进入 `PoseInitializer`，不产生第二条 fine ICP。Stage 183 起，若 coarse pose 被选为主初值，pipeline 会把同一 reference 下的非重复 motion-prior hypothesis 也送入同一 fine-align/validator 路径再仲裁，避免单一 initializer 分数过早决定局部 basin。`FineAlignerOptions` 中的 `maxIterations` 默认应继承 legacy `track.icpIterNum`，`maxCorrespondenceDistanceMm` 和 `legacyProjectiveMaxDistanceMm` 默认应继承 legacy `track.icpDis[0]`，除非 `trackingV3.fineAligner.*` 显式覆盖；这样 V3 默认 smoke 与旧 `IcpBaseOnCam` fine ICP 的迭代次数和 correspondence 半径保持同一口径。`ValidationOptions` 用于确认 tracking accept gate 是否和 fusion eligibility gate 对齐，避免坏 pose 先进入 history / point-map，再被 fusion 层滞后跳过。`minFrameValidPoints` 默认继承 `fusionEligibility.minValidPointCount`，因此 low-point bootstrap 帧不能只因为 `allowBootstrapWithoutGeometry=true` 就进入 V3 history / world RT；这与 legacy 只在 `_rtRecord` 写入后才输出 world RT 的口径对齐。Stage 148 起，`maxUngroundedReferenceStepFromLastAccepted*` 是 raw point-map / other ungrounded reference 的 stale-anchor restart guard：它在 `minUngroundedReferenceStepFromLastAcceptedFrameGap` 达到后检查最终 refined pose 相对上一 accepted pose 的步长，而不是只检查 `init->refined` 修正量；该 gate 不适用于 TSDF / guide / map-projective 等 grounded reference recovery。`maxStaleAcceptedPoseStepFromLastAccepted*` 是更通用的 stale-anchor restart guard：它在 `minStaleAcceptedPoseStepFromLastAcceptedFrameGap` 达到后检查任意 selected reference 的最终 refined pose 相对上一 accepted pose 的步长，用于避免长洞后由 TSDF 或 guide 接入明显错误的尾段。

`TRACKING_V3_MOTION_PRIOR_LK_DIAGNOSTIC_SUMMARY` 是 Stage 144 的 run 级摘要，只在 `trackingV3.motionPrior.enableDiagnosticLkCandidate=true` 时输出。字段包括 `requested`、`candidate`、`usable`、`diagnosticOnly`、`skipped`、`failed`、`lastCorr`、`lastTracked`、`lastInlier`、`lastConfidence`、`lastActualConfidence`、`lastResidual`、`lastOverlap` 和 `lastFailure`。默认诊断模式下 `usable` 应保持 `0`，除非显式设置 `adoptDiagnosticLkCandidate=true`。

`TRACKING_V3_FALLBACK_POLICY` 用于确认当前 smoke 是否处在显式 legacy-backed recovery preset 中。`legacyRaycastParticleReferenceRescue` 表示启用 deferred TSDF raycast reference rescue，并让独立 `CoarseAligner` 在 TSDF raycast ordered reference 上尝试 reference-particle 粗配准；它不启用全局 TSDF adoption，也不把 `ParticleTrack` 放回 sequential motion-prior 主路径或 `FineAligner` hidden adoption 路径。

`SurfaceMapRuntimeSummary` 中的 `frameStatus / frameCompleted` 表示最后一帧是否到达 pipeline 终态，不等于最后一帧是否 accepted 或 committed。可恢复拒帧应通过 `accepted / rejected`、`TrackingRisk` 事件、`historySize`、`mapFrames` 和 `FusionEligibilitySummary` 判断；不能把可恢复拒帧记录成整段 runtime 失败。

`FusionEligibilitySummary` 中的 `largePoseUpdateRecovery` 表示 alignment 已标记为受控大修正恢复，并且最终 pose 相对上一 TSDF fusion pose 没有超过 `maxLargePoseUpdateRecoveryStepMm`，因此允许越过普通 init-to-refined pose-update gate 进入 TSDF fusion。该字段只处理 recovery candidate 的 gate 口径，不降低 residual / overlap / correspondence / point-count 门槛。

Stage 139 起，validator 裁定出的 grounded / PCL 大修正恢复会写入 `TrackingDecision.largeUpdateRecoveryUsed`，`BasicTrackingPipeline` 以这个 decision 字段作为 `SurfaceMapIntegrationRequest.alignmentLargeUpdateRecovery` 的来源。不能只读取 `AlignmentResult.largeUpdateRecoveryUsed`，否则 validator 已接受的 grounded recovery pose 可能进入 history/world RT，却被 TSDF fusion eligibility 当成普通 large pose update 跳过，造成 reference/history 与 fusion map 断链。

`ReferenceSummary` 中的 `meshPatch` 表示实际用于 alignment reference 的 mesh patch 次数；`meshCandidate` 表示 mesh / TSDF reference cache 被评估的次数。mesh reference 必须携带 `frame + predictedPose` 并通过 `meshMinValid / meshMinOverlap / meshMaxOverlapDrop` 质量门槛，否则记录到 `meshRejectMissingPose`、`meshRejectQuality` 或 `meshRejectPointMapBetter` 并回落 `pointMapFallback`。如果候选通过质量门槛但默认 adoption 关闭，记录到 `meshAdoptionDisabled` 并仍回落 point-map；这是第一阶段避免已知回归进入主链路的保护字段。`meshRefresh*` 和 `lastMesh*` 是候选 reference cache 的诊断字段，不允许作为逐帧 `info` 输出。

`tsdfRaycastCandidate / tsdfRaycastReference` 描述 Stage 125 起新增的旧 TSDF raycast reference adapter 候选。它从 `LegacyOctreeTsdfBackend` 内部用旧 `FusionAttach::raycast_teeth()` 按 `predictedPose` 从 TSDF 零交叉生成当前视角 reference，并把旧 `PointImage` 立即转换回 V3 `SurfaceMapReferenceResult`；旧类型不得越过 backend 边界。`tsdfRaycastAdoptionDisabled` 表示候选通过质量门槛但默认只诊断、不进入 alignment；`tsdfRaycastRejectLowSource` 表示 raw TSDF raycast 支撑数低于当前 hard gate；`lastTsdfRaycastValid / lastTsdfRaycastSourceValid / lastTsdfRaycastOverlap` 分别表示质量匹配数、backend 原始 raycast 支撑数和匹配率。`TrackingV3ReferenceDiagnostics.csv` 中的 `tsdfRaycastTemplateValid / tsdfRaycastNativeValid / tsdfRaycastGuidePoint / tsdfRaycastGuideSource` 是 Stage 230 增加的只读诊断，用来区分 raycast 模板帧支撑、输出旧 `PointImage` 支撑、guide 支撑和 guide 来源，定位 V3 raycast reference 是否与 legacy raycast reference 等价；这些字段不参与 gate。`tsdfRaycastMinValid` 现在按 backend 返回的 raw source valid count 生效，避免把当前视角的 matched valid 误当成 TSDF 零交叉支持数。TSDF raw source support 只作为 hard gate；与 point-map fallback 仲裁时使用 matched `validCount / overlap`，并且 TSDF raycast adoption 前必须评估 point-map 对照，不能用负 `tsdfRaycastMaxOverlapDrop` 绕过该比较。

`allowTsdfRaycastReferenceRescue` 是 deferred rescue，不等同于 `adoptTsdfRaycastReference=true`。当 TSDF raycast 候选通过质量门槛但默认 adoption 关闭时，rescue 模式只把候选挂起；只有 mesh / mapProjective / guideFrame 都没有被采用、即将回落 pointMap fallback 时，才把 TSDF raycast 作为显式 rescue reference 采用。若其他 reference 已采用，则该候选仍计入 `tsdfRaycastAdoptionDisabled`，保持默认策略和受控实验路径可区分。Stage 139 后，rescue 模式还允许低质量 point-map 断点的窄口径：当 point-map fallback 自身 overlap 低于 `tsdfRaycastMinOverlap`，而 TSDF raycast overlap 高于 `tsdfRaycastWeakPointMapRescueMinOverlap` 且没有比 point-map 差超过 `tsdfRaycastMaxOverlapDrop` 时，TSDF raycast 可以绕过普通 fixed overlap 门槛进入 deferred rescue；这不等同于全局采用 TSDF raycast。

`retryRecoverableWithTsdfRaycastReference` 属于 pipeline 层同帧重试策略，不改变 reference provider 内的默认候选仲裁。它只在第一次 reference/alignment/validation 到达 recoverable reject 或 NeedsReloc 时触发，使用同一帧、同一 prior、同一 validator 再请求一次 `ReferenceSource::TsdfRaycast`；只有重试通过 validator 时才替换最终 decision / metrics / commit 输入。该策略用于验证“guide/pointMap 已被选中但 alignment 后失败”这一类断点，不能解释为默认全局采用 TSDF raycast，也不能绕过 validator 和 fusion eligibility。

`mapProjectiveCandidate / mapProjectiveReference` 描述 Stage 123 起新增的地图一致性 projective reference。它从最近多个 accepted frame 的 `SurfaceFrame` 输入边界提取 map-space point snapshot，并只优先使用通过 TSDF fusion eligibility 的帧作为 reference context；因此它不是单帧 guide-frame，也不是新增 ICP/GICP registration 候选。`mapProjectiveRejectFusionContext` 表示近期没有足够 fusion-eligible 上下文，`mapProjectiveRejectPoseStep` 表示 predicted pose 相对上一 accepted pose 的步长越界，`mapProjectiveRejectQuality` 和 `mapProjectiveRejectPointMapBetter` 表示质量门槛或与 point-map fallback 对比不通过。`lastMapProjectiveFrames / lastMapProjectiveFusionEligibleFrames / lastMapProjectivePoints` 用于确认 reference 来自多帧地图上下文和 post-alignment/fusion feedback。

`guideCandidate / guideFrameReference` 描述基于 `lastAcceptedFrame + lastAcceptedPose + predictedPose` 的 guide-frame projective reference 候选。它不是旧 `PointImage` / `RangeImage` 回流，也不触碰 ReLOC；它只把上一 accepted `SurfaceFrame` 的有序 surface 作为局部 reference 上下文。`guideAdoptionDisabled` 表示候选质量通过但被配置为只诊断不采用；`guideFrameReference` 表示实际进入 alignment 的次数。Stage 122 起 guide-frame adoption 还必须通过风险门槛：`guideRejectPoseStep` 表示 predicted pose 相对上一 accepted pose 的平移或旋转步长过大；`guideRejectFusionRisk` 表示上一帧没有通过 TSDF fusion eligibility，不再把这个局部帧当作可靠 guide；`guideRejectConsecutive` 表示连续使用 guide-frame reference 超过上限，需要回到 point-map/map reference 降低局部漂移风险。Stage 149 起 `guideStaleRestartBypass` 是长洞后的 bounded guide-frame restart 风险门放行次数：只有 `frameId-lastAcceptedFrameId` 达到 `guideStaleRestartMinFrameGap`，且 predicted pose 仍在 `guideStaleRestartMaxStepMm / guideStaleRestartMaxStepRad` 内，才允许绕过普通 `guideMaxStepMm / guideMaxStepRad` 风险门槛进入 guide reference 评估；`guideStaleRestartRecovery` 只统计最终实际采用 guide reference 进入 alignment 的次数。最终 pose 仍必须通过 PoseValidator 的 stale accepted-pose guard。`lastGuideStepMm / lastGuideStepRad / lastGuideConsecutive` 和 `guideMaxStepMm / guideMaxStepRad / guideRequireLastFusionEligible / guideMaxConsecutive / guideAllowStaleRestart / guideStaleRestart*` 用于 run 级诊断。guide-frame 只能作为向 map/projective reference 过渡的局部 reference，不能被解释为最终连续融合已经通过。

`SurfaceMapRuntimeSummary` 中的 `alignPclGicpCandidate` 表示 PCL/GICP 成熟库候选被评估的次数；`alignPclGicp` 表示最终采用次数；`alignPclGicpRecovery` 表示在内部 ICP 大修正被保护门槛挡住时，成熟库候选通过 residual / overlap / correspondence / last-accepted pose step 门槛后的受控恢复次数；`alignPclGicpFallback` 表示评估后回退；`alignPclGicpFailed` 表示候选自身失败。`alignPclGicpReject*` 字段用于记录为什么没有采用成熟库候选：诊断禁用、residual 没有足够改善、相对 initial 的 pose update 过大、相对内部 ICP 的 update 增长过大、overlap / correspondence 回归、内部 ICP 不可用，或 `alignPclGicpRejectUngrounded` 表示 selected reference 不是 grounded reference。Stage 145 起，`pclGicpRequireGroundedReference=true` 是默认边界：PCL/GICP 只允许在 `ReferenceResult::supportsLargeUpdateRecovery=true` 的 selected reference 上评估；point-map fallback 不运行该候选，也不能通过 PCL/GICP recovery 被采用。

`SurfaceMapRuntimeSummary` 中的 `alignLegacyProjectiveCandidate` 表示 ordered/projective fine-aligner 候选被评估；`alignLegacyProjective` 表示该候选实际成为 fine-align 输出；`alignLegacyProjectiveFallback` 表示 ordered/projective 候选内从 point-to-plane 转为 point-to-point 估计；`alignLegacyProjectiveFailed` 表示候选因相机、有序 surface、correspondence、overlap 或 residual 门槛失败。该路径优先使用 selected reference 携带的 V3 `SurfaceFrame` 有序 reference，例如 TSDF raycast backend 从旧 `PointImage` 立即转换出的 owned snapshot；没有 selected ordered reference 时才回退到上一 accepted `SurfaceFrame`。这是 `FineAligner` 内的可插拔 legacy-backed/projective 行为，不允许把 `PointImage` / `RangeImage` 变成 V3 core 数据。

`SurfaceMapRuntimeSummary` 中的 `alignLegacyIcpCandidate` 表示 legacy-backed `IcpBaseOnCam` fine-aligner 候选被评估；`alignLegacyIcp` 表示该候选实际成为 fine-align 输出；`alignLegacyIcpFailed` 表示旧 ICP 自身返回失败或稳定性检查失败。该路径只允许在 selected reference 显式携带 ordered reference frame / pose 时运行，临时 `PointImage` 只在 `FineAligner` adapter 内构造，且默认关闭，只能通过 `trackingV3.fineAligner.enableLegacyIcpReferenceAlignment=true` 显式打开。

Stage 139 后，`alignLegacyProjective*` 不再允许在没有 selected ordered reference 时隐式回退到 `lastAcceptedFrame`。guideFrame reference 若被 reference provider 选中，必须在 `ReferenceResult.orderedReferenceFrame / orderedReferencePose` 中显式携带上一 accepted ordered surface；pointMap / mapProjective fallback 没有 ordered snapshot 时，只能走它们自己的 surface-map correspondence 路径。这样 `TrackingV3ReferenceDiagnostics.csv` 的 `selectedCandidateName` 才能真实约束 `TrackingV3PoseDiagnostics.csv` 中的 aligner 行为。

`TrackingV3PoseDiagnostics.csv` 可输出逐帧候选对比字段：`legacyProjectiveAttempted/Used/FallbackUsed/Failed`、`legacyProjectiveCandidateResidual/Overlap/Corr`、`legacyProjectiveFailureCode`、`legacyParticleReferenceAttempted/Used/Failed`、`legacyParticleReferenceResidual/Update*`、`internalIcpResidual/Overlap/Corr/Update*`、`pclGicpCandidateResidual/Overlap/Corr/Update*`、`pclGicpResidualRatio`、`pclGicpExtraUpdate*`、`pclGicpRecoveryUsed`、`largeUpdateRecoveryUsed`、`pclGicpRecoveryStepFromLastAccepted*` 和 `pclGicpDecision`。`pclGicpDecision=10` 表示该帧 selected reference 未 grounded，因此 GICP 候选被跳过。`legacyProjectiveFailureCode` 当前约定：`1` 缺上下文、`2` 当前帧有序 surface/camera 无效、`3` reference 帧有序 surface/camera 无效、`4` 尺寸不一致、`5` correspondence 不足、`6` delta 求解失败、`7` quality gate 失败。`legacyParticleReference*` 表示 FineAligner 是否在 selected ordered reference 上运行旧 particle 粗初值，并不表示旧 sequential pose-provider particle fallback。Stage 181 起，`legacyIcpFixedValid / legacyIcpMovingValid / legacyIcpInitialStepMm / legacyIcpInitialStepRad` 记录 legacy ICP reference rescue 候选的输入规模和初始 current-to-reference 步长，用于区分初值错误与对应点搜索失败。该文件还输出 `initialR00..initialR22` 与 `refinedR00..refinedR22`，用于调试 fine-aligner 内部候选；它不是旧 `compare_rt_poses.py` 口径下的权威世界 RT 列表。0..400 长段起还输出 `frameSummaryEvent / frameSummaryStatus / frameSummaryAccepted / frameSummaryPriorSource / frameSummaryReferenceSource / frameSummaryDecisionReason`，用于区分临时 refined pose 与真正 committed/accepted 的 V3 frame；对齐 legacy RT 时必须优先用 `frameSummaryAccepted` 判断该 pose 是否进入 V3 history。Stage 147 起，该文件还输出 `frameSummaryPreRelocDecisionType / frameSummaryPreRelocDecisionReason`，用于保留 ReLOC 尝试前的 validator 裁定，避免 `RelocFailed` 覆盖真正的低 overlap、高 residual、large jump 或 frame quality 原因；同时输出 `frameSummaryFrameQualityStatus / frameSummaryFrameQualityReason / frameSummaryFrameValidPoints / frameSummaryFrameTotalPoints / frameSummaryFrameValidRatio` 和 `frameSummaryLastAcceptedPoseValid / frameSummaryLastAcceptedFrameId / frameSummaryLastAcceptedPriorSource / frameSummaryLastAcceptedReferenceSource`，用于定位低有效点帧和 stale-anchor 拒帧链条。Stage 181 起，该文件还输出 `frameSummaryReferenceRequestedSource / frameSummaryReferenceSelectionKind / frameSummaryReferenceAdoptionDisabled / frameSummaryReferenceRiskRejected / frameSummaryReferenceQualityRejected / frameSummaryReferenceContributingFrames / frameSummaryReferenceGroundedFrames / frameSummaryReferenceProvisionalFrames / frameSummaryReferencePointCount`，用于区分 requested、fallback、rescue reference，并把 map-projective 的 grounded/provisional 支撑信息带到 pipeline 诊断侧。这些字段都是离线 CSV 诊断，不进入默认逐帧 `info` 日志。

`TrackingV3MotionPriorDiagnostics.csv` 是 Stage 144 的 LK prior 离线诊断输出，只在 `enableDiagnosticLkCandidate=true` 时写出。字段包括 `frameId`、`requested`、`candidateValid`、`diagnosticOnly`、`usable`、`providerSource`、`confidence`、`actualConfidence`、`inlierRatio`、`residual`、`overlap`、`correspondenceCount`、`lkTrackedCount`、`lkInlierCount` 和 `failureReason`。`actualConfidence` 记录 LK 本身的评分；`confidence` 是进入候选集后的评分，因此默认 diagnostic-only 模式会被置为 `0`，防止 LK 直接成为默认 coarse prior。

`TrackingV3WorldPoseDiagnostics.csv` 是 V3 逐输入帧 world RT 导出，字段结构刻意对齐 `LegacyWorldPoseDiagnostics.csv`：`frameId`、`sourceIndex`、`sourceFolder`、`hasWorldPose`、`poseSource`、`rtRecordIndex`、`logOrdinal`、`tx/ty/tz`、`r00..r22`、`m00..m33`、`stepTranslationMm`、`cumulativeTranslationMm`。只有 `frameSummaryAccepted=1` 且 refined pose 有效的帧写 `hasWorldPose=1`；其他输入帧写 `missing`。`TrackingV3WorldPoses.txt` 额外使用旧 `compare_rt_poses.py` 可解析的文本格式：`Frame <id>:` 后跟 3x3 R 和一行 t。后续 legacy/V3 RT 直接比较应优先使用这两个 world-pose 输出，而不是从候选诊断 CSV 临时推断。

`TrackingV3ReferenceDiagnostics.csv` 可输出逐帧 reference 选择与候选质量字段：`requestedSource`、`predictedPose*`、`lastAccepted*`、`selectedCandidate`、`pointMap*`、`mesh*`、`tsdfRaycast*`、`guide*`、`mapProjective*` 和各候选 `DecisionName`。该文件用于 Stage 126/131 对齐 V3 pose 偏离、TSDF raycast raw valid/overlap、guide 风险门槛和 point-map fallback，属于离线 CSV 诊断，不进入默认逐帧 `info` 日志。`selectedCandidate=pointMap` 表示最终仍走 raw point-map fallback；`selectedCandidate=guideFrame` 表示 guide-frame projective reference 实际进入 alignment；逐帧 `guideStaleRestartRecovery=1` 表示该帧的 guide reference 是通过 Stage 149 长洞 bounded restart gate 放行，不等同于 run 级 `guideStaleRestartRecovery` 最终采用计数；`tsdfRaycastDecision=adoptionDisabled` 表示 TSDF raycast 候选质量通过但仍按当前第一阶段策略只诊断、不默认采用；`tsdfRaycastDecision=lowSourceSupport` 表示 raw TSDF raycast 支撑数没有通过 hard gate；`tsdfRaycastSourceValid` 用来区分 raw TSDF 零交叉支撑数和后续 reference quality 匹配数。

`LegacyWorldPoseDiagnostics.csv` 是 legacy 链路的逐输入帧 world RT 参考答案导出，不属于 V3 core。该文件由 `SlamSample` 在 legacy 普通运行结束后从本次 `LEGACY_FRAME_POSE` 日志解析生成，固定输出在当前运行目录；当前 reference grounding smoke 使用 `dist/tracking-v3-smoke40/legacy_compare`。字段包括：`frameId`、`sourceIndex`、`sourceFolder`、`hasWorldPose`、`poseSource`、`rtRecordIndex`、`logOrdinal`、`tx/ty/tz`、`r00..r22`、`m00..m33`、`stepTranslationMm`、`cumulativeTranslationMm`。`hasWorldPose=0` 表示该输入帧没有 legacy accepted world RT，不能把它作为 V3 pose 参考；`rtRecordIndex` 对应旧 `_rtRecord` 下标。兼容版 `LegacyFramePoseDiagnostics.csv` 继续只列 accepted pose 的 `frameId/source/tx/ty/tz/r00..r22`。下次刷新 legacy 链路时还会输出 `LegacyWorldPoses.txt`，格式与 `TrackingV3WorldPoses.txt` 一致，可被旧 `compare_rt_poses.py` 解析。

`LEGACY_FRAME_POSE` info 日志只允许逐 accepted pose 输出一次，字段必须对应 `LegacyWorldPoseDiagnostics.csv` 的 world RT 来源。它是 legacy reference capture，不允许在 V3 pipeline 内直接依赖，也不能被解释为把旧 worker/manager 或 `PointImage` / `RangeImage` 推回 V3 core。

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
