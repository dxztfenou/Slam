# Tracking V3 Log Schema

## 目标

Tracking V3 继续使用旧项目日志方法：`LogInfo`、`LogWarn`、`LogError`、`LogDebug`、`LogTrace`。本文只约束字段、等级和默认输出边界，不引入新日志框架。

默认 `info` 级日志用于会话级和帧级摘要，不能输出逐点、逐迭代、逐候选明细。细粒度诊断只能进入 `debug` / `trace`，或由后续显式采样开关控制。

Phase 6 起，`TRACKING_V3_INTERFACE_FRAME` 逐帧默认 `info` 只能输出稳定决策摘要：`frameId`、`resultCode`、`pipelineStatus`、`completed`、`accepted`、`reason`、`residual`、`overlap`、`corr`、`prior`、`reference`、`mapFrames`、`mapVertices`。旧的 phase-era 候选、ReLOC、coarse、GICP、pose-step、frame-quality 明细必须进入 `TRACKING_V3_INTERFACE_FRAME_TRACE` 的 `debug` 级输出或 `TrackingV3PoseDiagnostics.csv`，不能回到默认 `info`。

Phase 6 起，本文的权威边界是“默认输出等级 + 当前源码实际发射的 `TRACKING_V3_*` label”。新增、删除或重命名默认 label 时，必须先核对 `SlamSample/SlamSample.cpp`、`src/Interface/SlamInterface.cpp` 以及 adapter 内实际 `LogInfo/LogWarn/LogError/LogDebug` 字符串，再同步本节；下方历史字段族只解释既有运行摘要和 CSV 诊断，不允许作为重新引入 phase-era 默认字段、兼容别名或试验开关的依据。

## 当前 typed 输出所有权

`TrackingFrameSummary` 是 pipeline 到 metrics sink 的完整内部载体，不等于默认 `info` 的稳定协议。当前消费者必须按下表选择投影，不能把 failed candidate、attempt 或 projection 临时事实重新塞回默认逐帧摘要：

| 事实类别 | 当前 typed 投影 / 输出 | 允许的消费者与边界 |
|---|---|---|
| 稳定帧决策 | `TrackingFrameDecisionSummary`：`event`、`frameId`、`status`、`priorSource`、`referenceSource`、`residual`、`overlap`、`correspondenceCount`、`decisionReason` | `StreamingTrackingMetricsSink` 的默认 summary 与 `TRACKING_V3_INTERFACE_FRAME`；只表达最终帧决策，不承载候选列表。 |
| 帧级诊断 | `TrackingFrameDiagnosticTrace` 的 alignment/reference/recovery/coarse/quality 子结构 | debug/trace、focused contract 与离线 `TrackingV3PoseDiagnostics.csv`；不是默认 info 字段表。 |
| attempt 计数与时序 | `TRACKING_V3_PIPELINE_COARSE_ATTEMPT_SUMMARY`、`TRACKING_V3_PIPELINE_COARSE_ATTEMPT_TIMING` | run 级聚合。primary、TSDF retry、particle-prior retry、legacy-ICP rescue 和 provisional recovery 的细节不得并回稳定帧决策。 |
| committed pose / projection 事实 | `AcceptedFrameStore` 为 source of truth；`TrackingFrameSummary` 的 `acceptedCommitOrdinal`、map/motion-history projection ordinal/status/handle-match 字段仅作诊断投影 | `TRACKING_V3_STORE_PROJECTION_SUMMARY` 和离线 pose/world-pose diagnostics 可观察 catch-up；CSV 从不反向恢复 accepted history、map 或 volume。 |
| resident reference / session backend | `TRACKING_V3_SESSION_BACKEND` 与 `TRACKING_V3_TRACKING_MAP_SERVICE_SUMMARY` | 仅 run-start / run-end 摘要，说明 CUDA/CPU session 选择、resident update/query capability 和回退计数；不等同于 CUDA output fusion 已实现。 |

当前 `TrackingFrameDiagnosticTrace` 有意只投影 alignment/reference/recovery/coarse/quality。per-attempt retry 与 committed projection 字段仍保留在完整 `TrackingFrameSummary`、run summary 或离线 CSV 中；P1-3A 不删除、移动或伪造这些字段。若 P1-3B 要缩小 `TrackingFrameSummary`，必须先审计每个 CSV、sink 和 contract consumer，再为需要保留的事实定义明确的 typed trace 投影。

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

`info` 只允许输出稳定摘要。当前源码发射面按用途分层如下；字段顺序和字段名以相应 `LogInfo("TRACKING_V3_...")` 格式串为准，本文不再手写复制所有长字段表：

| 分层 | 当前稳定 label |
|---|---|
| Host / public API 边界 | `TRACKING_V3_INTERFACE_CONFIG`、`TRACKING_V3_INTERFACE_REFERENCE_OPTIONS`、`TRACKING_V3_INTERFACE_POINT_MAP_OPTIONS`、`TRACKING_V3_INTERFACE_PIPELINE_OPTIONS`、`TRACKING_V3_INTERFACE_COARSE_ALIGNER_OPTIONS`、`TRACKING_V3_INTERFACE_FINE_ALIGNER_OPTIONS`、`TRACKING_V3_INTERFACE_MOTION_PRIOR_OPTIONS`、`TRACKING_V3_INTERFACE_SUMMARY`、`TRACKING_V3_INTERFACE_FRAME`、`TRACKING_V3_INTERFACE_FRAME_BUILT`、`TRACKING_V3_INTERFACE_FRAME_REJECT`、`TRACKING_V3_INTERFACE_CHUNK_CALLBACK`、`TRACKING_V3_INTERFACE_OUTPUT` |
| Host debug / trace 边界 | `TRACKING_V3_INTERFACE_FRAME_TRACE` 只承载逐帧候选、ReLOC、coarse、GICP、pose-step 和 frame-quality 细节；默认运行不得把这些字段并回 `TRACKING_V3_INTERFACE_FRAME` |
| SlamSample config / options | `TRACKING_V3_CONFIG`、`TRACKING_V3_CUDA_BACKEND_SUMMARY`、`TRACKING_V3_CUDA_TSDF_STATE_SUMMARY`、`TRACKING_V3_SURFACE_CAMERA_MODEL`、`TRACKING_V3_LEGACY_OCTREE_OPTIONS`、`TRACKING_V3_TRACKING_REFERENCE_OCTREE_OPTIONS`、`TRACKING_V3_FALLBACK_POLICY`、`TRACKING_V3_POINT_MAP_OPTIONS`、`TRACKING_V3_PIPELINE_OPTIONS`、`TRACKING_V3_COARSE_ALIGNER_OPTIONS`、`TRACKING_V3_FINE_ALIGNER_OPTIONS`、`TRACKING_V3_MOTION_PRIOR_OPTIONS`、`TRACKING_V3_RELOC_ADAPTER_OPTIONS` |
| Runtime / projection summaries | `TRACKING_V3_SESSION_BACKEND`、`TRACKING_V3_SMOKE_INPUT_SOURCE`、`TRACKING_V3_MOTION_PRIOR_TIMING_SUMMARY`、`TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY`、`TRACKING_V3_COARSE_ALIGNER_SUMMARY`、`TRACKING_V3_PIPELINE_RUNTIME_SUMMARY`、`TRACKING_V3_TRACKING_MAP_SERVICE_SUMMARY`、`TRACKING_V3_STORE_PROJECTION_SUMMARY`、`TRACKING_V3_PIPELINE_COARSE_ATTEMPT_SUMMARY`、`TRACKING_V3_PIPELINE_COARSE_ATTEMPT_TIMING`、`TRACKING_V3_OUTPUT_FUSION_PROJECTION_SUMMARY` |
| Candidate / validation summaries | `TRACKING_V3_PRIMARY_COARSE_PRIOR_SUMMARY`、`TRACKING_V3_PRIMARY_COARSE_ARBITER_SUMMARY`、`TRACKING_V3_NATIVE_PRIMARY_INITIALIZER_SUMMARY`、`TRACKING_V3_PRIMARY_COARSE_PRIOR_SIGNAL_SUMMARY`、`TRACKING_V3_PRIMARY_COARSE_PRIOR_ROUTE_SUMMARY`、`TRACKING_V3_PRIMARY_COARSE_PRIOR_REFINED_SUMMARY`、`TRACKING_V3_PRIMARY_COARSE_ACCEPTED_UPDATE_SUMMARY`、`TRACKING_V3_SURFACE_MAP_VALIDATION_SUMMARY`、`TRACKING_V3_SURFACE_MAP_VALIDATION_OPTIONS`、`TRACKING_V3_SURFACE_MAP_INDEX_SUMMARY`、`TRACKING_V3_SURFACE_MAP_INPUT_CLEAN_SUMMARY`、`TRACKING_V3_REFERENCE_SUMMARY` |
| Output / diagnostics files | `TRACKING_V3_POSE_PATH_SUMMARY`、`TRACKING_V3_POSE_REFINE_SUMMARY`、`TRACKING_V3_WORLD_POSE_OUTPUTS`、`TRACKING_V3_WORLD_POSE_DIAGNOSTICS_CSV`、`TRACKING_V3_WORLD_POSE_MISSING`、`TRACKING_V3_WORLD_POSE_TEXT_DUMP`、`TRACKING_V3_POSE_DIAGNOSTICS_CSV`、`TRACKING_V3_REFERENCE_DIAGNOSTICS_CSV`、`TRACKING_V3_MOTION_PRIOR_LK_DIAGNOSTIC_SUMMARY`、`TRACKING_V3_MOTION_PRIOR_DIAGNOSTICS_CSV`、`TRACKING_V3_POSE_DIAGNOSTIC_POINT_CLOUD_EXPORT`、`TRACKING_V3_POSE_DIAGNOSTIC_POINT_CLOUD_SUMMARY`、`TRACKING_V3_SURFACE_MAP_POINT_CLOUD_SUMMARY`、`TRACKING_V3_OCTREE_TSDF_MESH_EXPORT` |
| Tracking / fusion map backend | `TRACKING_V3_FINAL_FUSION_CONSISTENCY_SKIP_SUMMARY`、`TRACKING_V3_TRACKING_REFERENCE_UPDATE_REASON_SUMMARY`、`TRACKING_V3_FINAL_FUSION_LIFECYCLE_SUMMARY`、`TRACKING_V3_FUSION_ELIGIBILITY_SUMMARY`、`TRACKING_V3_FUSION_FRAMESET_SUMMARY`、`TRACKING_V3_LEGACY_OCTREE_TSDF_SUMMARY`、`TRACKING_V3_LEGACY_OCTREE_CONSISTENCY_SKIP_SUMMARY`、`TRACKING_V3_LEGACY_OCTREE_RAYCAST_GUIDE_SUMMARY`、`TRACKING_V3_LEGACY_OCTREE_TSDF_TIMING`、`TRACKING_V3_TRACKING_REFERENCE_RAYCAST_GUIDE_SUMMARY`、`TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY`、`TRACKING_V3_CUDA_TSDF_STATE_FINAL_SUMMARY`、`TRACKING_V3_SMOKE_TIMING` |
| Failure / adapter summaries | `TRACKING_V3_RUNTIME_FAILURE_DIAG`、`TRACKING_V3_RUNTIME_FAILURE_STAGE`、`TRACKING_V3_RUNTIME_FAILURE_FRAME_SUMMARY`、`TRACKING_V3_RELOC_ADAPTER_SUMMARY` |

历史字段族说明如下。它们描述字段语义和诊断边界，不再构成完整 label 清单；若与上表当前源码 label 或实际格式串冲突，以源码为准并更新本文：

| 事件 / 字段族 | 维护边界 |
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
| `MotionPriorOptions` | `maxLkFeatures`、`lkQualityLevel`、`lkMinDistancePx`、`lkWindowSizePx`、`lkMaxLevel`、`maxForwardBackwardErrorPx`、`maxRawPairDistanceMm`、`maxAcceptedResidualMm`、`useDiagnosticLkCandidate`、`useOrderedRigidFallback`、`orderedFallbackStridePx`、`maxOrderedFallbackPairs`、`minCorrespondences`、`minAcceptedConfidence`、`maxAcceptedStepTranslationMm`、`maxAcceptedStepRotationRad`、`constantVelocityFallbackConfidence`、`useLegacyParticleFallback`、`legacyParticlePointSampleCount`、`legacyParticleInterDistanceMm`、`legacyParticleInterNum`、`legacyParticleCodeNum`、`legacyParticleCorrRatio`、`legacyParticleCorrDeleteRatio`、`legacyParticleSampleX`、`legacyParticleSampleY`、`useTrackingOnlyPriorChain` |
| `CoarseAlignerOptions` | `source=LegacyRaycastParticle`、`pointSampleCount`、`interDistanceMm`、`interNum`、`codeNum`、`corrRatio`、`corrDeleteRatio`、`sampleX`、`sampleY`、`residualConfidenceScaleMm` |
| `FineAlignerOptions` | `maxIterations`、`useLegacyProjectiveGuideAlignment`、`legacyProjective*`、`legacyParticleReference*`、`usePclGicp`、`pclGicpRequireGroundedReference` |
| `SurfaceMapIndexSummary` | `voxelSizeMm`、`indexedVertices`、`voxels`、`nearestQueries`、`nearestHits`、`nearestCandidates`、`avgCandidatesPerQuery` |
| `ReferenceSummary` | `requested`、`meshCandidate`、`meshPatch`、`pointMapFallback`、`meshRejectMissingPose`、`meshRejectQuality`、`meshRejectPointMapBetter`、`tsdfRaycastCandidate`、`tsdfRaycastReference`、`tsdfRaycastRejectMissingContext`、`tsdfRaycastRejectLowSource`、`tsdfRaycastRejectQuality`、`tsdfRaycastRejectPointMapBetter`、`mapProjectiveCandidate`、`mapProjectiveReference`、`mapProjectiveRejectMissingContext`、`mapProjectiveRejectFusionContext`、`mapProjectiveRejectQuality`、`mapProjectiveRejectPointMapBetter`、`mapProjectiveRejectPoseStep`、`guideCandidate`、`guideFrameReference`、`guideRejectMissingContext`、`guideRejectQuality`、`guideRejectPointMapBetter`、`guidePointMapRescue`、`guideStaleRestartBypass`、`guideStaleRestartRecovery`、`guideRejectPoseStep`、`guideRejectFusionRisk`、`guideRejectConsecutive`、`meshRefresh`、`meshRefreshSkipped`、`meshRefreshFailed`、`lastMeshFrames`、`lastMeshVertices`、`lastMeshFaces`、`lastMeshStatus`、`lastMeshValid`、`lastMeshOverlap`、`lastTsdfRaycastValid`、`lastTsdfRaycastSourceValid`、`lastTsdfRaycastOverlap`、`lastMapProjectiveValid`、`lastMapProjectiveOverlap`、`lastMapProjectiveFrames`、`lastMapProjectiveFusionEligibleFrames`、`lastMapProjectivePoints`、`lastMapProjectiveStepMm`、`lastMapProjectiveStepRad`、`lastGuideValid`、`lastGuideOverlap`、`lastGuideStepMm`、`lastGuideStepRad`、`lastGuideConsecutive`、`lastPointMapValid`、`lastPointMapOverlap`、`meshMinValid`、`meshMinOverlap`、`meshMaxOverlapDrop`、`tsdfRaycastMinValid`、`tsdfRaycastMinOverlap`、`tsdfRaycastWeakPointMapRescueMinOverlap`、`tsdfRaycastMaxOverlapDrop`、`mapProjectiveMinFrames`、`mapProjectiveMaxFrames`、`mapProjectiveMinEligibleFrames`、`mapProjectiveMinValid`、`mapProjectiveMinOverlap`、`mapProjectiveMaxOverlapDrop`、`mapProjectiveMaxStepMm`、`mapProjectiveMaxStepRad`、`guideMinValid`、`guideMinOverlap`、`guideMaxOverlapDrop`、`guideMaxStepMm`、`guideMaxStepRad`、`guideRequireLastFusionEligible`、`guideMaxConsecutive`、`guideAllowStaleRestart`、`guideStaleRestartMaxStepMm`、`guideStaleRestartMaxStepRad`、`guideStaleRestartMinFrameGap` |
| `SurfaceMapRuntimeSummary` | `loadedFrames`、`processedFrames`、`accepted/rejected` 相关计数、`poseParticle`、`poseTrackingOnly`、`poseLastParticleResidual`、`alignPointToPlaneCandidate`、`alignPointToPlane`、`alignPointToPointFallback`、`alignGroundedLargeUpdateRecovery`、`alignLegacyProjectiveCandidate`、`alignLegacyProjective`、`alignLegacyProjectiveFallback`、`alignLegacyProjectiveFailed`、`alignLegacyIcpCandidate`、`alignLegacyIcp`、`alignLegacyIcpFailed`、`alignLegacyParticleReferenceCandidate`、`alignLegacyParticleReference`、`alignLegacyParticleReferenceFailed`、`alignLegacyParticleReferenceLastResidual`、`alignPclGicpCandidate`、`alignPclGicp`、`alignPclGicpRecovery`、`alignPclGicpFallback`、`alignPclGicpFailed`、`alignPclGicpRejectDisabled`、`alignPclGicpRejectResidual`、`alignPclGicpRejectPoseUpdate`、`alignPclGicpRejectUpdateGrowth`、`alignPclGicpRejectOverlap`、`alignPclGicpRejectCorr`、`alignPclGicpInternalUnavailable`、`alignPclGicpRejectUngrounded`、`alignLastResidual`、`alignLastOverlap`、`alignLastCorr` |

`FrameSourceSummary` 的字段顺序与取值应由 `frameSourceDiagnosticValues()` 这类 helper 统一生成，避免 source、runner、log schema 各自手写字段名。

`TRACKING_V3_SESSION_BACKEND` 在 production runtime 和 `SlamSample` replay 使用同一字段口径：`requestedGpu`、`selectedBackend`、`startupStatus`、`compiledWithCuda`、`available`、`allocated`、`selectedDevice`、`cpuFallbackAtStartup`、`fallbackReason`。它只说明该 session 的 backend/residency 启动事实；`selectedBackend=cpu` 可以是受控 fallback，不能被写成 GPU failure 或 CUDA output-fusion 能力声明。

`SlamSample` 在 CUDA 配置无效且无法形成 session graph 时可输出 `TRACKING_V3_SESSION_BACKEND requestedGpu=true selectedBackend=none startupStatus=<code> reason=invalid_cuda_configuration` 的错误行。该行是启动失败事实，不使用正常成功行的完整字段口径，也不能作为运行期 frame-level fallback。

`TRACKING_V3_TRACKING_MAP_SERVICE_SUMMARY` 记录 reference service 的 backend、accepted/tracking-only/point-map update 计数、reference acquire 成功或 fallback 计数，以及 `residentReferenceAttempts`、`residentReferenceSuccess`、`residentReferenceFallback`、`residentReferenceValid` 与各阶段秒数。它用于判断 resident reference 是否被请求、是否成功和是否回落到 CPU/point-map；不证明 `projectOutputSurface()` 或 CUDA mesh fusion 可用。output owner 仍以 `TRACKING_V3_OUTPUT_FUSION_PROJECTION_SUMMARY` 和 public mesh extraction result 为准。

`TRACKING_V3_CUDA_TSDF_STATE_SUMMARY` 与 `TRACKING_V3_CUDA_TSDF_STATE_FINAL_SUMMARY` 是 resident TSDF state 的资源和能力摘要：allocation、resident frame upload、accepted integration、resident ordered/raycast reference output、`usedForTrackingReference`、resident reference attempts/success/fallback/valid，以及 pack/kernel/transfer seconds。`referenceOutputSupported`、`orderedReferenceOutputSupported`、`raycastReferenceOutputSupported` 只说明 tracking-reference capability；`outputFusionProjection` 仍由 backend support 和 `TRACKING_V3_OUTPUT_FUSION_PROJECTION_SUMMARY` 单独表达，当前不能被解释为 CUDA final mesh fusion 已实现。

`TRACKING_V3_STORE_PROJECTION_SUMMARY` 的 recovery/output ordinal、attempt、success、lastFrameId 与 catch-up seconds 是 committed store 到各 projection 的游标摘要。它不导出第二份 accepted history，也不允许任何 consumer 用 projection CSV 反推 session state；accepted pose/history 的唯一事实仍是 `AcceptedFrameStore`。

`ValidationSummary`、`ValidationOptions`、`SurfaceCameraModel`、`PipelineOptions`、`MotionPriorOptions`、`CoarseAlignerOptions`、`FineAlignerOptions`、`SurfaceMapIndexSummary`、`ReferenceSummary` 和 `SurfaceMapRuntimeSummary` 属于 run 级结构化摘要，只能每次 smoke / run 输出一次，不允许逐帧刷 `info`。`SurfaceCameraModel` 用于确认 V3 smoke 的有序/projective correspondence 与同次 legacy `SetCameraMatrix` 口径一致，避免 JSON 默认相机与 legacy runtime 相机不一致导致 projected pixel 系统性偏移。`PipelineOptions` 用于确认 recoverable validation reject 后是否允许同帧切换到 TSDF raycast reference 再试一次；该开关默认关闭，只能通过 `trackingV3.pipeline.retryRecoverableWithTsdfRaycastReference=true` 显式打开，因此默认路径、reference-provider 层 rescue 和 pipeline retry 实验仍可区分。`MotionPriorOptions` 用于确认 LK 失败时是否允许已有的 ordered-rigid fallback、显式 legacy particle fallback、或 tracking-only raw prior chain 先给出帧间粗初值，避免直接回到 identity constant-velocity prior 后让 projective fine-aligner 从错误局部初值开始；legacy particle fallback 只能作为 `MotionPriorEstimator` / pose-provider 边界内的可插拔实现，旧 `PointImage` 只允许在该 adapter 内部临时构造。`useTrackingOnlyPriorChain` 表示额外保留一条只服务 motion prior 的 raw 连续链：它可以用上一帧未提交估计生成下一帧候选，但该 pose 不进入 accepted history、world RT、fusion 或 reference anchor；只有 pipeline 后续 fine-aligner 和 validator 接受该候选后，才会通过正常 commit 进入 accepted 链。Stage 144 起，`useDiagnosticLkCandidate` 用于确认是否把独立 `LkMotionPriorEstimator` 挂到 `MotionPriorEstimator` 边界后作为诊断候选；`useDiagnosticLkCandidateForPrior=false` 时，LK 候选仍输出逐帧 diagnostics，但 `confidence=0`，不会被 `HighestConfidencePoseInitializer` 选为默认粗初值。`CoarseAlignerOptions` 描述 Stage 157 后的 reference-bound 粗配准：只有 `ReferenceResult` 携带 TSDF raycast ordered reference 与有效 reference pose 时，`LegacyRaycastParticleCoarseAligner` 才临时构造旧 `PointImage` 并调用旧 `ParticleTrack` 产生一个 initial-pose 候选；该候选进入 `PoseInitializer`，不产生第二条 fine ICP。Stage 183 起，若 coarse pose 被选为主初值，pipeline 会把同一 reference 下的非重复 motion-prior hypothesis 也送入同一 fine-align/validator 路径再仲裁，避免单一 initializer 分数过早决定局部 basin。`FineAlignerOptions` 中的 `maxIterations` 默认应继承 legacy `track.icpIterNum`，`maxCorrespondenceDistanceMm` 和 `legacyProjectiveMaxDistanceMm` 默认应继承 legacy `track.icpDis[0]`，除非 `trackingV3.fineAligner.*` 显式覆盖；这样 V3 默认 smoke 与旧 `IcpBaseOnCam` fine ICP 的迭代次数和 correspondence 半径保持同一口径。`ValidationOptions` 用于确认 tracking accept gate 是否和 fusion eligibility gate 对齐，避免坏 pose 先进入 history / point-map，再被 fusion 层滞后跳过。`minFrameValidPoints` 默认继承 `fusionEligibility.minValidPointCount`，因此 low-point bootstrap 帧不能只因为 `allowBootstrapWithoutGeometry=true` 就进入 V3 history / world RT；这与 legacy 只在 `_rtRecord` 写入后才输出 world RT 的口径对齐。Stage 148 起，`maxUngroundedReferenceStepFromLastAccepted*` 是 raw point-map / other ungrounded reference 的 stale-anchor restart guard：它在 `minUngroundedReferenceStepFromLastAcceptedFrameGap` 达到后检查最终 refined pose 相对上一 accepted pose 的步长，而不是只检查 `init->refined` 修正量；该 gate 不适用于 TSDF / guide / map-projective 等 grounded reference recovery。`maxStaleAcceptedPoseStepFromLastAccepted*` 是更通用的 stale-anchor restart guard：它在 `minStaleAcceptedPoseStepFromLastAcceptedFrameGap` 达到后检查任意 selected reference 的最终 refined pose 相对上一 accepted pose 的步长，用于避免长洞后由 TSDF 或 guide 接入明显错误的尾段。

`TRACKING_V3_MOTION_PRIOR_LK_DIAGNOSTIC_SUMMARY` 是 Stage 144 的 run 级摘要，只在 `trackingV3.motionPrior.useDiagnosticLkCandidate=true` 时输出。字段包括 `requested`、`candidate`、`usable`、`diagnosticOnly`、`skipped`、`failed`、`lastCorr`、`lastTracked`、`lastInlier`、`lastConfidence`、`lastActualConfidence`、`lastResidual`、`lastOverlap` 和 `lastFailure`。默认诊断模式下 `usable` 应保持 `0`，除非显式设置 `useDiagnosticLkCandidateForPrior=true`。

`TRACKING_V3_FALLBACK_POLICY` 用于确认当前 smoke 是否处在显式 legacy-backed recovery preset 中。`legacyRaycastParticleReferenceRescue` 表示启用 deferred TSDF raycast reference rescue，并让独立 `CoarseAligner` 在 TSDF raycast ordered reference 上尝试 reference-particle 粗配准；它不启用全局 TSDF selection，也不把 `ParticleTrack` 放回 sequential motion-prior 主路径或 `FineAligner` hidden selection 路径。

`SurfaceMapRuntimeSummary` 中的 `frameStatus / frameCompleted` 表示最后一帧是否到达 pipeline 终态，不等于最后一帧是否 accepted 或 committed。可恢复拒帧应通过 `accepted / rejected`、`TrackingRisk` 事件、`historySize`、`mapFrames` 和 `FusionEligibilitySummary` 判断；不能把可恢复拒帧记录成整段 runtime 失败。

`FusionEligibilitySummary` 中的 `largePoseUpdateRecovery` 表示 alignment 已标记为受控大修正恢复，并且最终 pose 相对上一 TSDF fusion pose 没有超过 `maxLargePoseUpdateRecoveryStepMm`，因此允许越过普通 init-to-refined pose-update gate 进入 TSDF fusion。该字段只处理 recovery candidate 的 gate 口径，不降低 residual / overlap / correspondence / point-count 门槛。

Stage 139 起，validator 裁定出的 grounded / PCL 大修正恢复会写入 `TrackingDecision.largeUpdateRecoveryUsed`，`BasicTrackingPipeline` 以这个 decision 字段作为 `SurfaceMapIntegrationRequest.alignmentLargeUpdateRecovery` 的来源。不能只读取 `AlignmentResult.largeUpdateRecoveryUsed`，否则 validator 已接受的 grounded recovery pose 可能进入 history/world RT，却被 TSDF fusion eligibility 当成普通 large pose update 跳过，造成 reference/history 与 fusion map 断链。

`ReferenceSummary` 中的 `meshPatch` 表示实际用于 alignment reference 的 mesh patch 次数；`meshCandidate` 表示 mesh / TSDF reference cache 被评估的次数。mesh reference 必须携带 `frame + predictedPose` 并通过 `meshMinValid / meshMinOverlap / meshMaxOverlapDrop` 质量门槛，否则记录到 `meshRejectMissingPose`、`meshRejectQuality` 或 `meshRejectPointMapBetter` 并回落 `pointMapFallback`。候选通过质量门槛但默认 selection 关闭的计数不再进入默认 `TRACKING_V3_REFERENCE_SUMMARY`，只保留在离线 reference diagnostics 和 focused contract counters 中。`meshRefresh*` 和 `lastMesh*` 是候选 reference cache 的诊断字段，不允许作为逐帧 `info` 输出。

`tsdfRaycastCandidate / tsdfRaycastReference` 描述 Stage 125 起新增的旧 TSDF raycast reference adapter 候选。它从 `LegacyOctreeTsdfBackend` 内部用旧 `FusionAttach::raycast_teeth()` 按 `predictedPose` 从 TSDF 零交叉生成当前视角 reference，并把旧 `PointImage` 立即转换回 V3 `SurfaceMapReferenceResult`；旧类型不得越过 backend 边界。候选通过质量门槛但默认只诊断、不进入 alignment 的 diagnostic-only decision 不再进入默认 `ReferenceSummary` 字段；`tsdfRaycastRejectLowSource` 表示 raw TSDF raycast 支撑数低于当前 hard gate；`lastTsdfRaycastValid / lastTsdfRaycastSourceValid / lastTsdfRaycastOverlap` 分别表示质量匹配数、backend 原始 raycast 支撑数和匹配率。`TrackingV3ReferenceDiagnostics.csv` 中的 `tsdfRaycastTemplateValid / tsdfRaycastNativeValid / tsdfRaycastGuidePoint / tsdfRaycastGuideSource` 是 Stage 230 增加的只读诊断，用来区分 raycast 模板帧支撑、输出旧 `PointImage` 支撑、guide 支撑和 guide 来源，定位 V3 raycast reference 是否与 legacy raycast reference 等价；这些字段不参与 gate。`tsdfRaycastMinValid` 现在按 backend 返回的 raw source valid count 生效，避免把当前视角的 matched valid 误当成 TSDF 零交叉支持数。TSDF raw source support 只作为 hard gate；与 point-map fallback 仲裁时使用 matched `validCount / overlap`，并且 TSDF raycast selection 前必须评估 point-map 对照，不能用负 `tsdfRaycastMaxOverlapDrop` 绕过该比较。

`allowTsdfRaycastReferenceRescue` 是 deferred rescue，不等同于 `selectTsdfRaycastReference=true`。当 TSDF raycast 候选通过质量门槛但默认 diagnostic-only、不直接采用时，rescue 模式只把候选挂起；只有 mesh / mapProjective / guideFrame 都没有被采用、即将回落 pointMap fallback 时，才把 TSDF raycast 作为显式 rescue reference 采用。若其他 reference 已采用，离线 diagnostics / focused contracts 仍会区分该 diagnostic-only decision，以保持默认策略和受控实验路径可区分。Stage 139 后，rescue 模式还允许低质量 point-map 断点的窄口径：当 point-map fallback 自身 overlap 低于 `tsdfRaycastMinOverlap`，而 TSDF raycast overlap 高于 `tsdfRaycastWeakPointMapRescueMinOverlap` 且没有比 point-map 差超过 `tsdfRaycastMaxOverlapDrop` 时，TSDF raycast 可以绕过普通 fixed overlap 门槛进入 deferred rescue；这不等同于全局采用 TSDF raycast。

`retryRecoverableWithTsdfRaycastReference` 属于 pipeline 层同帧重试策略，不改变 reference provider 内的默认候选仲裁。它只在第一次 reference/alignment/validation 到达 recoverable reject 或 NeedsReloc 时触发，使用同一帧、同一 prior、同一 validator 再请求一次 `ReferenceSource::TsdfRaycast`；只有重试通过 validator 时才替换最终 decision / metrics / commit 输入。该策略用于验证“guide/pointMap 已被选中但 alignment 后失败”这一类断点，不能解释为默认全局采用 TSDF raycast，也不能绕过 validator 和 fusion eligibility。

`mapProjectiveCandidate / mapProjectiveReference` 描述 Stage 123 起新增的地图一致性 projective reference。它从最近多个 accepted frame 的 `SurfaceFrame` 输入边界提取 map-space point snapshot，并只优先使用通过 TSDF fusion eligibility 的帧作为 reference context；因此它不是单帧 guide-frame，也不是新增 ICP/GICP registration 候选。`mapProjectiveRejectFusionContext` 表示近期没有足够 fusion-eligible 上下文，`mapProjectiveRejectPoseStep` 表示 predicted pose 相对上一 accepted pose 的步长越界，`mapProjectiveRejectQuality` 和 `mapProjectiveRejectPointMapBetter` 表示质量门槛或与 point-map fallback 对比不通过。`lastMapProjectiveFrames / lastMapProjectiveFusionEligibleFrames / lastMapProjectivePoints` 用于确认 reference 来自多帧地图上下文和 post-alignment/fusion feedback。

`guideCandidate / guideFrameReference` 描述基于 `lastAcceptedFrame + lastAcceptedPose + predictedPose` 的 guide-frame projective reference 候选。它不是旧 `PointImage` / `RangeImage` 回流，也不触碰 ReLOC；它只把上一 accepted `SurfaceFrame` 的有序 surface 作为局部 reference 上下文。候选质量通过但被配置为只诊断不采用的 diagnostic-only decision 保留在离线 diagnostics / focused contracts；`guideFrameReference` 表示实际进入 alignment 的次数。Stage 122 起 guide-frame selection 还必须通过风险门槛：`guideRejectPoseStep` 表示 predicted pose 相对上一 accepted pose 的平移或旋转步长过大；`guideRejectFusionRisk` 表示上一帧没有通过 TSDF fusion eligibility，不再把这个局部帧当作可靠 guide；`guideRejectConsecutive` 表示连续使用 guide-frame reference 超过上限，需要回到 point-map/map reference 降低局部漂移风险。Stage 149 起 `guideStaleRestartBypass` 是长洞后的 bounded guide-frame restart 风险门放行次数：只有 `frameId-lastAcceptedFrameId` 达到 `guideStaleRestartMinFrameGap`，且 predicted pose 仍在 `guideStaleRestartMaxStepMm / guideStaleRestartMaxStepRad` 内，才允许绕过普通 `guideMaxStepMm / guideMaxStepRad` 风险门槛进入 guide reference 评估；`guideStaleRestartRecovery` 只统计最终实际采用 guide reference 进入 alignment 的次数。最终 pose 仍必须通过 PoseValidator 的 stale accepted-pose guard。`lastGuideStepMm / lastGuideStepRad / lastGuideConsecutive` 和 `guideMaxStepMm / guideMaxStepRad / guideRequireLastFusionEligible / guideMaxConsecutive / guideAllowStaleRestart*` 用于 run 级诊断。guide-frame 只能作为向 map/projective reference 过渡的局部 reference，不能被解释为最终连续融合已经通过。

`SurfaceMapRuntimeSummary` 中的 `alignPclGicpCandidate` 表示 PCL/GICP 成熟库候选被评估的次数；`alignPclGicp` 表示最终采用次数；`alignPclGicpRecovery` 表示在内部 ICP 大修正被保护门槛挡住时，成熟库候选通过 residual / overlap / correspondence / last-accepted pose step 门槛后的受控恢复次数；`alignPclGicpFallback` 表示评估后回退；`alignPclGicpFailed` 表示候选自身失败。`alignPclGicpReject*` 字段用于记录为什么没有采用成熟库候选：诊断禁用、residual 没有足够改善、相对 initial 的 pose update 过大、相对内部 ICP 的 update 增长过大、overlap / correspondence 回归、内部 ICP 不可用，或 `alignPclGicpRejectUngrounded` 表示 selected reference 不是 grounded reference。Stage 145 起，`pclGicpRequireGroundedReference=true` 是默认边界：PCL/GICP 只允许在 `ReferenceResult::supportsLargeUpdateRecovery=true` 的 selected reference 上评估；point-map fallback 不运行该候选，也不能通过 PCL/GICP recovery 被采用。

`SurfaceMapRuntimeSummary` 中的 `alignLegacyProjectiveCandidate` 表示 ordered/projective fine-aligner 候选被评估；`alignLegacyProjective` 表示该候选实际成为 fine-align 输出；`alignLegacyProjectiveFallback` 表示 ordered/projective 候选内从 point-to-plane 转为 point-to-point 估计；`alignLegacyProjectiveFailed` 表示候选因相机、有序 surface、correspondence、overlap 或 residual 门槛失败。该路径优先使用 selected reference 携带的 V3 `SurfaceFrame` 有序 reference，例如 TSDF raycast backend 从旧 `PointImage` 立即转换出的 owned snapshot；没有 selected ordered reference 时才回退到上一 accepted `SurfaceFrame`。这是 `FineAligner` 内的可插拔 legacy-backed/projective 行为，不允许把 `PointImage` / `RangeImage` 变成 V3 core 数据。

`SurfaceMapRuntimeSummary` 中的 `alignLegacyIcpCandidate` 表示 legacy-backed `IcpBaseOnCam` fine-aligner 候选被评估；`alignLegacyIcp` 表示该候选实际成为 fine-align 输出；`alignLegacyIcpFailed` 表示旧 ICP 自身返回失败或稳定性检查失败。该路径只允许在 selected reference 显式携带 ordered reference frame / pose 时运行，临时 `PointImage` 只在 `FineAligner` adapter 内构造，且默认关闭，只能通过 `trackingV3.fineAligner.useLegacyIcpReferenceAlignment=true` 显式打开。

Stage 139 后，`alignLegacyProjective*` 不再允许在没有 selected ordered reference 时隐式回退到 `lastAcceptedFrame`。guideFrame reference 若被 reference provider 选中，必须在 `ReferenceResult.orderedReferenceFrame / orderedReferencePose` 中显式携带上一 accepted ordered surface；pointMap / mapProjective fallback 没有 ordered snapshot 时，只能走它们自己的 surface-map correspondence 路径。这样 `TrackingV3ReferenceDiagnostics.csv` 的 `selectedCandidateName` 才能真实约束 `TrackingV3PoseDiagnostics.csv` 中的 aligner 行为。

`TrackingV3PoseDiagnostics.csv` 可输出逐帧 candidate / attempt 对比字段：`attemptKind`、`attemptKindName`、`parentAttemptKind`、`alternatePriorHypothesis`、`frameSummaryFinalAttemptKind`、`frameSummaryTsdfRetry*`、`frameSummaryParticlePriorRetry*`、`legacyProjectiveAttempted/Used/FallbackUsed/Failed`、`legacyProjectiveCandidateResidual/Overlap/Corr`、`legacyProjectiveFailureCode`、`legacyParticleReferenceAttempted/Used/Failed`、`legacyParticleReferenceResidual/Update*`、`internalIcpResidual/Overlap/Corr/Update*`、`pclGicpCandidateResidual/Overlap/Corr/Update*`、`pclGicpResidualRatio`、`pclGicpExtraUpdate*`、`pclGicpRecoveryUsed`、`largeUpdateRecoveryUsed`、`pclGicpRecoveryStepFromLastAccepted*` 和 `pclGicpDecision`。这些字段描述 candidate/attempt 事实和重试路径，不是默认逐帧 info 的稳定 committed decision。`pclGicpDecision=10` 表示该帧 selected reference 未 grounded，因此 GICP 候选被跳过。`legacyProjectiveFailureCode` 当前约定：`1` 缺上下文、`2` 当前帧有序 surface/camera 无效、`3` reference 帧有序 surface/camera 无效、`4` 尺寸不一致、`5` correspondence 不足、`6` delta 求解失败、`7` quality gate 失败。`legacyParticleReference*` 表示 FineAligner 是否在 selected ordered reference 上运行旧 particle 粗初值，并不表示旧 sequential pose-provider particle fallback。Stage 181 起，`legacyIcpFixedValid / legacyIcpMovingValid / legacyIcpInitialStepMm / legacyIcpInitialStepRad` 记录 legacy ICP reference rescue 候选的输入规模和初始 current-to-reference 步长，用于区分初值错误与对应点搜索失败。该文件还输出 `initialR00..initialR22` 与 `refinedR00..refinedR22`，用于调试 fine-aligner 内部候选；它不是旧 `compare_rt_poses.py` 口径下的权威世界 RT 列表。0..400 长段起还输出 `frameSummaryEvent / frameSummaryStatus / frameSummaryAccepted / frameSummaryPriorSource / frameSummaryReferenceSource / frameSummaryDecisionReason`，用于区分临时 refined pose 与真正 committed/accepted 的 V3 frame；对齐 legacy RT 时必须优先用 `frameSummaryAccepted` 判断该 pose 是否进入 V3 history。Stage 147 起，该文件还输出 `frameSummaryPreRelocDecisionType / frameSummaryPreRelocDecisionReason`，用于保留 ReLOC 尝试前的 validator 裁定，避免 `RelocFailed` 覆盖真正的低 overlap、高 residual、large jump 或 frame quality 原因；同时输出 `frameSummaryFrameQualityStatus / frameSummaryFrameQualityReason / frameSummaryFrameValidPoints / frameSummaryFrameTotalPoints / frameSummaryFrameValidRatio` 和 `frameSummaryLastAcceptedPoseValid / frameSummaryLastAcceptedFrameId / frameSummaryLastAcceptedPriorSource / frameSummaryLastAcceptedReferenceSource`，用于定位低有效点帧和 stale-anchor 拒帧链条。`frameSummaryStatePromotionDeferred` 表示未落地 fallback-prior promoted pose 在 ReLOC 未接住时被延后对外 accepted、转为 recoverable reject 的离线诊断结果。Stage 181 起，该文件还输出 `frameSummaryReferenceRequestedSource / frameSummaryReferenceSelectionKind / frameSummaryReferenceDiagnosticOnly / frameSummaryReferenceRiskRejected / frameSummaryReferenceQualityRejected / frameSummaryReferenceContributingFrames / frameSummaryReferenceGroundedFrames / frameSummaryReferenceProvisionalFrames / frameSummaryReferencePointCount`，用于区分 requested、fallback、rescue reference，并把 map-projective 的 grounded/provisional 支撑信息带到 pipeline 诊断侧。这些字段都是离线 CSV 诊断，不进入默认逐帧 `info` 日志。

Stage 4 ReLOC 候选事实切面后，`TrackingV3PoseDiagnostics.csv` 的 frame summary ReLOC 字段新增 `frameSummaryRelocSelectedCandidateSource`，取值对应 `ReLOCCandidateSource`：`0=None`、`1=FeaturePose`、`2=CoarseAlignment`、`3=FineAlignment`。该字段记录 `ReLOCRecoveryWorkflow` 最终采用的候选来源，用来区分 adapter 产生的 feature/coarse/fine facts 与真正进入 accepted pose 的 workflow 选择结果。

`TrackingV3MotionPriorDiagnostics.csv` 是 Stage 144 的 LK prior 离线诊断输出，只在 `useDiagnosticLkCandidate=true` 时写出。字段包括 `frameId`、`requested`、`candidateValid`、`diagnosticOnly`、`usable`、`providerSource`、`confidence`、`actualConfidence`、`inlierRatio`、`residual`、`overlap`、`correspondenceCount`、`lkTrackedCount`、`lkInlierCount` 和 `failureReason`。`actualConfidence` 记录 LK 本身的评分；`confidence` 是进入候选集后的评分，因此默认 diagnostic-only 模式会被置为 `0`，防止 LK 直接成为默认 coarse prior。

`TrackingV3WorldPoseDiagnostics.csv` 是 V3 逐输入帧 world RT 导出，字段结构刻意对齐 `LegacyWorldPoseDiagnostics.csv`：`frameId`、`sourceIndex`、`sourceFolder`、`hasWorldPose`、`poseSource`、`rtRecordIndex`、`logOrdinal`、`tx/ty/tz`、`r00..r22`、`m00..m33`、`stepTranslationMm`、`cumulativeTranslationMm`。该文件直接从 `AcceptedFrameStore::committedRecords()` 建索引；只有存在 committed record、record decision pose 有效，且 integration mode 不是 `ReferenceOnlyProvisional` 的帧写 `hasWorldPose=1, poseSource=v3-committed`。provisional deferred record 写 `hasWorldPose=0, poseSource=v3-provisional-deferred`，其他未发布 world pose 的输入帧写 `hasWorldPose=0, poseSource=missing`。因此 `frameSummaryAccepted=1` 或 candidate refined pose 有效都不足以证明 world RT 已对外发布；对齐 legacy RT 时必须以 world-pose CSV 的 `hasWorldPose` 为准。`TrackingV3WorldPoses.txt` 额外使用旧 `compare_rt_poses.py` 可解析的文本格式：`Frame <id>:` 后跟 3x3 R 和一行 t。后续 legacy/V3 RT 直接比较应优先使用这两个 world-pose 输出，而不是从候选诊断 CSV 临时推断。

`TrackingV3ReferenceDiagnostics.csv` 可输出逐帧 reference 选择与候选质量字段：`requestedSource`、`predictedPose*`、`lastAccepted*`、`allowReferenceRescue`、`selectedCandidate`、`selectedSource`、`selectedStatus`、`pointMap*`、`mesh*`、`tsdfRaycast*`、`guide*`、`mapProjective*` 和各候选 `DecisionName`。该文件用于 Stage 126/131 对齐 V3 pose 偏离、TSDF raycast raw valid/overlap、guide 风险门槛和 point-map fallback，属于离线 CSV 诊断，不进入默认逐帧 `info` 日志。`selectedCandidate=pointMap` 表示最终仍走 raw point-map fallback；`selectedCandidate=guideFrame` 表示 guide-frame projective reference 实际进入 alignment；逐帧 `guideStaleRestartRecovery=1` 表示该帧的 guide reference 是通过 Stage 149 长洞 bounded restart gate 放行，不等同于 run 级 `guideStaleRestartRecovery` 最终采用计数；`tsdfRaycastDecision=diagnosticOnly` 表示 TSDF raycast 候选质量通过但仍按当前第一阶段策略只诊断、不默认采用；`tsdfRaycastDecision=lowSourceSupport` 表示 raw TSDF raycast 支撑数没有通过 hard gate；`tsdfRaycastSourceValid / tsdfRaycastTemplateValid / tsdfRaycastNativeValid / tsdfRaycastGuidePoint / tsdfRaycastGuideSource` 分别区分 raw TSDF 零交叉支撑数、模板帧支撑、native ordered frame 支撑、guide 支撑点数和 guide 来源；`mapProjectiveGroundedFrames / mapProjectiveProvisionalFrames` 区分 committed grounded context 与 provisional context，不能折叠成单一 map-projective frame count。

`LegacyWorldPoseDiagnostics.csv` 是 legacy 链路的逐输入帧 world RT 参考答案导出，不属于 V3 core。该文件由 `SlamSample` 在 legacy 普通运行结束后从本次 `LEGACY_FRAME_POSE` 日志解析生成，固定输出在当前运行目录；当前 reference grounding smoke 使用 `dist/tracking-v3-smoke40/legacy_compare`。字段包括：`frameId`、`sourceIndex`、`sourceFolder`、`hasWorldPose`、`poseSource`、`rtRecordIndex`、`logOrdinal`、`tx/ty/tz`、`r00..r22`、`m00..m33`、`stepTranslationMm`、`cumulativeTranslationMm`。`hasWorldPose=0` 表示该输入帧没有 legacy accepted world RT，不能把它作为 V3 pose 参考；`rtRecordIndex` 对应旧 `_rtRecord` 下标。Phase 6 起不再额外输出 accepted-only 兼容版 `LegacyFramePoseDiagnostics.csv`；legacy 对照统一使用逐输入帧 world-pose CSV 和 `LegacyWorldPoses.txt` 文本导出，后者格式与 `TrackingV3WorldPoses.txt` 一致，可被旧 `compare_rt_poses.py` 解析。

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
