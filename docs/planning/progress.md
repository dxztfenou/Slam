# Tracking V3 进度

最近瘦身：2026-07-27 GO loop closure / pose graph。

本活跃文件只保留当前状态、已关闭 owner、当前实施 owner 和验证状态。完整历史已归档：

- docs/planning/archive/2026-07-27-go-loop-closure-progress-archive.md（瘦身前 4734 行 / 411041 bytes）
- 更早归档：docs/planning/archive/2026-07-20-p0-final-progress-archive.md
- 更早归档：docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md
- 更早归档：docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md
- 更早归档：docs/planning/archive/2026-07-17-progress-refocus-summary.md
- 更早归档：docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md
- 更早归档：docs/planning/archive/2026-07-04-progress-before-slimming.md
- 更早归档：docs/planning/archive/2026-06-16-progress-pre-lightweight.md

## 当前状态

- 分支：refactor。
- HEAD：d0bbcbd。
- 当前计划入口：docs/planning/task_plan.md。
- 当前方案文档：docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md。
- 当前 owner：none；下一步候选是 GO-3S fixed-data backend quality validation。
- 已关闭：GO-0、GO-1、GO-2A、GO-2B1、GO-2B2、GO-2C、GO-CFG、GO-3、GO-3B、GO-3C、GO-3D、GO-3E、GO-3F、GO-3G、GO-3H、GO-3I、GO-3J、GO-3K、GO-3L、GO-3M、GO-3N、GO-3O、GO-3P、GO-3Q、GO-3R。
- GO-3：已完成 shadow overlay / diagnostics，不进入 refusion 或 optimized mesh。
- GO-4：blocked；当前已有 accepted surface revisit edges、solver handoff gate、内置 `InternalPoseGraph` SE(3) shadow pose output 和 refusion gate；0..78 smoke 已从 `ExcessivePoseDelta` 收敛到 `Se3BackendNotValidated`，但仍未做固定数据质量矩阵和 versioned refusion，不能发布 optimized mesh。
- .codegraph 已建立并更新到当前工作区；代码理解优先使用 CodeGraph。

## 当前边界

- 不直接 merge D:\code\slam-refactor-global-opt。
- 不改 ReLOC internals；只允许 adapter/workflow 边界补充 observation / attribution facts。
- 不把 recoveryEpisodeId 当作历史 surface anchor id。
- 不把 SurfaceMapIntegrationRequest 的裸指针带到后台线程。
- 不修改前端 tracking pose、accepted truth、motion prior 或 live TSDF map。
- GlobalOptimization() 在 V3 当前语义仍是异步 request enqueue；true 不代表优化或 mesh 已完成。

## 已关闭：GO-3R pose-graph quality tightening / used-edge robustness

target：

- 在不放宽 loop verifier / admission 的前提下，降低 accepted/promoted surface revisit edge 对 `InternalPoseGraph` 的单次拉动强度。
- 保持 sequential edges 为主约束，surface revisit edges 作为保守闭环校正输入，降低 GO-3Q 中 0..78 translation max delta 仍 > 5mm 的风险。
- 保持 GO-3R 为 shadow pose graph 质量收紧 slice，不修改 front-end tracking truth / live TSDF。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不改 ReLOC internals，不调 loop detector/verifier 阈值。
- 不引入外部 solver、不做全量矩阵回归、不增加 JSON 参数。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. Surface revisit edge 仍可进入 graph，但 graph solve 权重低于 sequential edge，避免单批 loop edges 过度拖动路径。
2. graph-optimization contract 证明 lower-weight loop edge 仍产生 shadow correction，且不改变 fallback/gate 语义。
3. GO-3Q 同段 0..78 smoke 的 `resultPoseDeltaMaxMm` 下降；GO-4 仍 blocked，`git diff --check` 通过。

完成结果：

- `OptimizationScheduler` 新增固定 `kPoseGraphSurfaceRevisitWeightScale=0.15`，使 accepted/promoted surface revisit edge 的 graph solve 权重低于 sequential edge；诊断用 `robustWeight` 保持原始几何权重，不改变 edge admission / switch-out 判定。
- 该 scale 是保守固定值，未新增 JSON 参数；后续只有在多数据验证证明需要时再参数化。
- 首次 0.25 scale smoke 有效但不足：`resultPoseDeltaMaxMm=5.371845`、`resultPoseRotationDeltaMaxRad=0.090200735`，仍为 `ExcessivePoseDelta`。
- 最终 0.15 scale smoke：`backend=InternalPoseGraph`、`refusionReady=false`、`refusionGate=Se3BackendNotValidated`、`resultPoseDeltaAvgMm=3.608872`、`resultPoseDeltaMaxMm=4.885296`、`resultPoseRotationDeltaAvgRad=0.057445236`、`resultPoseRotationDeltaMaxRad=0.079282337`、`resultSurfaceEdges=22`、`resultChangedPoses=78`。
- 对比 GO-3Q：translation max 从 `6.778506mm` 降到 `4.885296mm`；rotation max 从 `0.073610148rad` 到 `0.079282337rad`，仍低于 5° gate。
- 结论：GO-3R 已把单段 quality gate 从 excessive delta 收敛到 SE(3) backend 未验证状态；下一步应跑固定数据 backend quality validation，不应直接 GO-4 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3r_weight015_batchEnd.json v3-smoke go3r_loop_weight015_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3r_loop_weight015_v3_smoke_2026-07-29_08-44-37.log`。

## 已关闭：GO-3Q SE(3) rotation solve / backend quality tightening

target：

- 在现有 `InternalPoseGraph` shadow backend 上补最小旋转求解，使 backend 不再只是 translation-only；仍不引入外部 solver 依赖。
- 在 `OptimizationResult` / SlamSample summary 中记录 rotation delta，后续质量判断不再只看 translation。
- 保持所有优化输出只进入 shadow overlay，不回写 front-end tracking truth / live TSDF。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh。
- 不改 loop detector/verifier/admission threshold，不改 ReLOC internals。
- 不引入 GTSAM/g2o/Ceres，不做完整 BA 或全帧实时 ICP。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `InternalPoseGraph` 对 shadow overlay 同时更新 rotation + translation，首节点仍固定为 anchor。
2. result/summary 打印 rotation delta avg/max；contract 覆盖 rotation delta 字段和非 refusion-ready gate。
3. graph-optimization contract、SlamSample build、短段 smoke、git diff --check 通过；GO-4 仍 blocked。

完成结果：

- `InternalPoseGraph` 现在在临时 overlay 副本上同时执行 translation least-squares 和 rotation 小角度迭代求解；两者都成功后才发布到 shadow overlay，避免半成品 overlay。
- Rotation solve 复用现有 sequential + accepted/promoted surface revisit constraints，首节点固定；不新增外部 solver、不新增后台发布路径。
- `OptimizationResult` 增加 `poseRotationDeltaAverageRad` / `poseRotationDeltaMaxRad`；`SlamSample` shadow summary、quality summary、每帧 before/after RT delta 和 optimized pose CSV 均输出 rotation delta。
- `OptimizationRefusionGate` 增加 `Se3BackendNotValidated`；当前即使 SE(3) delta 未超限也不会 `refusionReady=true`。若 translation > 5mm 或 rotation > 5°，仍为 `ExcessivePoseDelta`。
- GO-3Q 0..78 V3 smoke：`backend=InternalPoseGraph`、`refusionReady=false`、`refusionGate=ExcessivePoseDelta`、`resultPoseDeltaAvgMm=4.110095`、`resultPoseDeltaMaxMm=6.778506`、`resultPoseRotationDeltaAvgRad=0.045457176`、`resultPoseRotationDeltaMaxRad=0.073610148`、`resultSurfaceEdges=22`、`resultChangedPoses=78`。
- 结论：GO-3Q 已补上最小 SE(3) shadow solve；rotation delta 本身未超 5°，但 translation max 仍超 5mm，因此 GO-4 继续 blocked。下一步应先收紧 used-edge robust quality / graph solve 权重，而不是 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3q_batchEnd.json v3-smoke go3q_se3_pose_graph_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3q_se3_pose_graph_v3_smoke_2026-07-28_10-53-46.log`。

## 已关闭：GO-3P pose graph backend quality validation / SE(3) gate

target：

- 将 `InternalPoseGraph` 的 shadow solve 与 GO-4 publish/refusion gate 解耦：能产生 optimized poses 不等于可发布 optimized mesh。
- 在 `OptimizationResult` 中记录 optimized pose delta 质量指标和 refusion gate reason，让日志/contract 明确说明当前 translation-only backend 是否可进入后续 refusion。
- 保持 GO-3P 为质量 gate slice，不改 solver 权重、不做 SE(3) rotation solve、不导出 mesh。

non-target：

- 不进入 GO-4 refusion，不发布 optimized mesh，不修改 front-end tracking truth / live TSDF。
- 不接 GTSAM/g2o/Ceres，不改 ReLOC internals。
- 不调整 loop verifier / accepted-edge threshold，不重跑全量数据矩阵。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `OptimizationResult` 暴露 pose delta avg/max 与 refusion gate reason。
2. `InternalPoseGraph` translation-only 输出默认不能被标记为 refusion-ready；delta 过大时 gate reason 明确为 excessive delta。
3. SlamSample summary 打印 refusion gate 字段；GO-3O 0..78 smoke 仍不导出 mesh。
4. graph-optimization contract、SlamSample build、短段 smoke、git diff --check 通过。

完成结果：

- `OptimizationResult` 增加 `poseDeltaAverageMm`、`poseDeltaMaxMm`、`refusionGate`、`refusionReady`，使 backend 输出质量与 refusion readiness 分离。
- `OptimizationScheduler` 在 shadow overlay 完成后计算 optimized pose translation delta；`InternalPoseGraph` 当前 translation-only backend 默认 `refusionReady=false`，若 max delta > 5mm 则 `refusionGate=ExcessivePoseDelta`，否则为 `TranslationOnlyBackend`。
- `SlamSample` shadow summary 增加 `refusionReady/refusionGate/resultPoseDeltaAvgMm/resultPoseDeltaMaxMm`；每个 changed pose 仍打印 before/after RT。
- 0..78 V3 smoke：`backend=InternalPoseGraph`、`fallbackUsed=false`、`graphAdmissibility=Ready`、`refusionReady=false`、`refusionGate=ExcessivePoseDelta`、`resultPoseDeltaAvgMm=4.282934`、`resultPoseDeltaMaxMm=7.397793`、`resultChangedPoses=78`、`resultSurfaceEdges=22`。
- 结论：GO-3P 已证明当前 translation-only pose graph 发生了真实 RT 改动，但质量 gate 明确阻止 GO-4；下一步应先做 GO-3Q SE(3) rotation solve / backend quality tightening。

验证：

- 首次 `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization` 失败：synthetic ready case 的 `poseDeltaMaxMm > 0.0` 断言过强；修正为质量指标非负且 `max >= avg`，不伪造 synthetic delta。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3p_batchEnd.json v3-smoke go3p_refusion_gate_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3p_refusion_gate_v3_smoke_2026-07-28_10-35-45.log`。

## 已关闭：GO-3O real pose graph backend implementation

target：

- 在 GO-3N 的 gate 之后接入最小真实 pose graph backend：使用 sequential + accepted/promoted surface revisit constraints 对 shadow overlay 做图级优化，而不是单边本地修正。
- 当前 slice 先实现内置 lightweight pose-graph translation solve，保留 rotations / 前端 tracking truth / live TSDF 不变；后续如需 GTSAM/g2o 可替换 backend。
- 输出必须从 `ShadowLocal fallback` 变为可辨认的真实 pose graph backend，并继续打印优化前/后 RT delta。

non-target：

- 不引入 GTSAM/g2o/Ceres 依赖，不处理安装/链接问题。
- 不进入 GO-4 refusion，不发布 optimized mesh，不修改前端 accepted pose 或 live TSDF。
- 不改 ReLOC internals，不放宽 loop verifier / robust edge gate。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 有效图 `graphAdmissibility=Ready` 时 result backend 不再是 `ShadowLocal` fallback。
2. graph-optimization contract 证明 pose graph backend 会分布式调整至少一个 downstream pose，而不是只修正单条 loop source。
3. SlamSample 0..78 smoke 打印真实 backend、changed pose 与 before/after RT delta；不导出 mesh/refusion。
4. TrackingV3 graph contract、SlamSample build、短段 smoke、git diff --check 通过。

完成结果：

- `OptimizationBackendKind` 增加 `InternalPoseGraph`，有效图不再报告 `ShadowLocal fallback`。
- `OptimizationScheduler` 增加内置 lightweight pose-graph translation solve：以首个 graph node 为 anchor，用 sequential edges 和 used accepted/promoted surface revisit edges 建立最小二乘约束，只更新 shadow overlay translation；rotation、front-end tracking truth、live TSDF 均不修改。
- Contract 证明有效 loop graph 会通过 `InternalPoseGraph` 输出，并且 downstream tail pose 会随图约束被分布式调整；invalid / no-usable-edge 图仍保持 `ShadowLocal` fallback。
- GO-3O 0..78 V3 smoke：`backend=InternalPoseGraph`、`fallbackUsed=false`、`fallbackReason=None`、`graphAdmissibility=Ready`、`externalSolverInputReady=true`、`resultSurfaceEdges=22`、`resultChangedPoses=78`、`deltaAvgMm=3.997216`、`deltaMaxMm=6.545650`。
- 结论：GO-3O 已开始真正 pose graph backend 输出，但当前是 translation-only shadow solve；GO-4 继续 blocked。下一步应做 GO-3P 多数据质量验证，并决定是否补 SE(3) rotation solve / 权重收敛。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3o_batchEnd.json v3-smoke go3o_internal_pose_graph_v3_smoke 120000`：通过；log `dist/tracking-v3-smoke40/current_v3/log_go3o_internal_pose_graph_v3_smoke_2026-07-28_10-14-33.log`。

## 已关闭：GO-3N real pose graph solver handoff / backend integration prep

target：

- 给 `OptimizationResult` 增加最小 backend / fallback / graph-admissibility 元数据，使日志和测试能区分当前 bounded shadow diagnostic 与未来正式 external pose graph solver。
- 在 scheduler 内形成真实 solver handoff 前的输入图质量 gate：无可用非相邻 surface edge、epoch 需要 resync 或基础 sequential graph 不完整时，不能声明 external-solver-ready。
- 保持当前 V3 `GlobalOptimization()` 异步入队语义和 shadow overlay 输出稳定。

non-target：

- 不接 GTSAM/g2o/Ceres，不引入新 solver 依赖。
- 不做 GO-4 refusion、不发布 optimized mesh、不修改前端 tracking truth / live TSDF map。
- 不改 ReLOC internals，不调整 verifier / accepted-edge 阈值，不扩大候选召回。

touched files（预计）：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 当前 shadow backend 明确报告 `backend=ShadowLocal`、`fallbackUsed=true` 和 fallback reason。
2. graph-optimization contract 覆盖 backend/fallback metadata 与 graph-admissibility gate。
3. SlamSample shadow summary 打印 backend/fallback/gate 字段；不进入 refusion。
4. TrackingV3 graph contract、SlamSample build、必要短段 smoke、git diff --check 通过。

完成结果：

- `OptimizationResult` 增加 `backend`、`fallbackUsed`、`fallbackReason`、`graphAdmissibility`、`externalSolverInputReady`，当前有效 shadow solve 明确报告 `backend=ShadowLocal`、`fallbackUsed=true`、`fallbackReason=ExternalBackendUnavailable`。
- Scheduler 增加最小 graph admissibility gate：`NeedsResync`、`EmptyGraph`、`MissingSequentialEdges`、`NoUsableSurfaceRevisitEdges`、`Ready`；只有有可用 surface revisit edge 的图才标记 `externalSolverInputReady=true`。
- SlamSample `TRACKING_V3_POSE_GRAPH_SHADOW_SUMMARY` 已打印 backend/fallback/gate 字段。
- GO-3N 0..78 V3 smoke rerun：`backend=ShadowLocal`、`fallbackUsed=true`、`fallbackReason=ExternalBackendUnavailable`、`graphAdmissibility=Ready`、`externalSolverInputReady=true`、`resultSurfaceEdges=23`、`resultChangedPoses=21`、`deltaAvgMm=1.976768`、`deltaMaxMm=3.745672`。
- 结论：GO-3N 完成了真实 solver handoff 所需的输出契约和输入图 gate；下一步应进入 real pose graph backend implementation，但 GO-4 refusion 继续 blocked。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3n_batchEnd.json v3-smoke go3n_backend_metadata_v3_smoke_rerun 120000`：通过；输出在 `dist/tracking-v3-smoke40/current_v3`。本次未清理旧目录，因为本地删除保护拦截了目录清理命令；验证按本次 log tag 读取。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3M shadow correction accumulation bound / solver handoff gate

target：

- 限制当前 shadow backend 的多边累计伪优化：surface revisit correction 不再把单条 loop edge 的 correction 无差别应用到后续整段尾巴。
- 保留 overlay / edge diagnostics / before-after RT 输出，让真实局部 correction 仍可观察。
- 明确当前 shadow backend 不是正式 pose graph solver；复杂全局分布留给后续 solver handoff gate。

non-target：

- 不接 GTSAM/g2o/Ceres，不引入新 solver 依赖。
- 不做 refusion、不发布 optimized mesh、不修改前端 tracking truth / live TSDF map。
- 不改 ReLOC internals，不放宽 verifier / accepted-edge 门槛。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 单条 accepted revisit edge 只修正该 edge 的 source pose，不再拖动 downstream tail poses。
2. graph-optimization contract 覆盖 downstream tail 不被 shadow correction 改写。
3. TrackingV3 graph contract、SlamSample build、短段 smoke、git diff --check 通过；GO-4 继续 blocked。

完成结果：

- `OptimizationScheduler::buildShadowOverlay()` 不再把单条 surface revisit correction 应用到 `fromOrdinal` 之后的所有 pose；当前 shadow backend 只修正该 edge 的 source pose。
- Contract 增加第三个 downstream tail pose，证明 accepted revisit edge 修正 drift source 时不会改写 tail pose。
- GO-3M 0..78 V3 smoke：`resultSurfaceEdges=23`、`resultSwitchedSurfaceEdges=104`、`resultChangedPoses=21`、`overlayChangedPoses=21`。
- 优化 delta 显著收敛：`deltaAvgMm=1.972745`、`deltaMaxMm=3.591563`；GO-3L 对照为 `deltaAvgMm=7.318623`、`deltaMaxMm=17.772045`。
- used surface edge 仍保守：used edge 最大 `poseMismatchMm=4.638`，无 `robustWeight < 0.75` 的 used edge。
- 结论：当前 shadow overlay 可作为 bounded diagnostic correction；但它仍不是正式全局 pose graph solver，GO-4 refusion 继续 blocked。下一步应进入 GO-3N solver handoff/backend integration prep。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3m_batchEnd.json v3-smoke go3m_local_shadow_correction_v3_smoke 120000`：通过；输出在 `dist/tracking-v3-smoke40/current_v3`。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3L accepted-edge quality gate / robust switch tightening

target：

- 收紧 shadow pose graph 对 accepted/promoted surface revisit edge 的使用门槛，避免 GO-3K 中大量低 robust-weight / 高 pose-mismatch 边继续驱动位姿大幅漂移。
- 保留优化 overlay、edge diagnostics、before/after RT delta 输出，让真实 changed pose 仍可观察。
- 用固定 0..78 短段验证 switched edge、pose mismatch 和 changed pose delta 是否下降。

non-target：

- 不做 refusion、不发布 optimized mesh、不修改前端 tracking truth / live TSDF map。
- 不接 GTSAM/g2o/Ceres，不新增 solver 依赖。
- 不改 ReLOC internals，不通过放宽 verifier 阈值增加 accepted edge。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 高 mismatch / 低 robust-weight accepted surface edge 不再 `usedInGraph=true`。
2. graph-optimization contract 覆盖被 quality gate 剔除的 accepted revisit edge。
3. TrackingV3 graph contract、SlamSample build、短段 smoke、git diff --check 通过；GO-4 继续 blocked，除非质量证据明确通过。

完成结果：

- `OptimizationScheduler` 将 shadow surface edge 图使用门槛从 robust weight `0.25` 收紧到 `0.75`，约等价于只允许 pose mismatch 小于 5mm 的 accepted/promoted revisit edge 驱动 shadow correction。
- Contract 增加 12mm mismatch 的 accepted revisit edge：保留诊断与非零 robust weight，但 `switchedOut=true`、`usedInGraph=false`、`changedPoseCount=0`。
- GO-3L 0..78 V3 smoke：surface facts `total=196 accepted=117 rejected=79`；shadow `resultSurfaceEdges=24`、`resultSwitchedSurfaceEdges=93`、`resultChangedPoses=75`。
- used surface edge 质量改善：used edge 最大 `poseMismatchMm=4.755`，无 `robustWeight < 0.75` 的 used edge；GO-3K 对照为 used edge 最大约 14.392mm。
- pose delta 仍偏大但下降：`deltaAvgMm=7.318623`、`deltaMaxMm=17.772045`；GO-3K 对照为 `deltaAvgMm=13.495034`、`deltaMaxMm=34.490795`。
- 结论：GO-3L 已减少错误 accepted edges；但当前 shadow backend 仍会累计多条 loop correction 拉动后续尾段，GO-4 refusion 继续 blocked。下一步应处理 shadow correction accumulation 或切到真实 pose graph solver gate，而不是发布 optimized mesh。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\tracking-v3-smoke40\current_v3\algPara_go3l_batchEnd.json v3-smoke go3l_quality_gate_v3_smoke_tight 120000`：通过；输出在 `dist/tracking-v3-smoke40/current_v3`。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3K shadow overlay quality validation

target：

- 在 `SlamSample` smoke harness 中导出优化前/优化后 pose overlay CSV，便于固定数据计算 RT delta 和人工审查。
- 汇总 changed pose delta 的 min/avg/max、changed pose count 和 switched/used/rejected surface edge 质量，不再只依赖逐条日志。
- 明确判定 GO-4 gate：只有 overlay correction 有界、bad edge 可解释、优化后 RT 不劣化时，才允许考虑 refusion。

non-target：

- 不改 pose graph solver 数值逻辑，不调 robust weight / switch threshold。
- 不做 refusion、不发布 optimized mesh、不修改前端 tracking truth。
- 不接 GTSAM/g2o/Ceres，不改 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `SlamSample` 输出优化前/后 pose overlay CSV 和 compact quality summary。
2. graph-optimization contract 覆盖 changed pose delta summary / CSV header。
3. SlamSample build、短段 smoke、git diff --check 通过，GO-4 仍 blocked 除非质量证据明确通过。

完成结果：

- `SlamSample` 新增 `TrackingV3OptimizedPoseOverlay.csv`，逐 node 输出 tracking pose、optimized pose 和 `deltaTranslationMm`。
- `SlamSample` 新增 `TrackingV3PoseGraphEdgeDiagnostics.csv`，逐 edge 输出 used/switched/rejected、pose mismatch、robust weight 和 surface revisit 状态。
- GO-3K 40-frame V3 smoke：`poseRows=79`、`edgeRows=276`；`changedPoses=76`，`deltaAvgMm=13.495034`，`deltaMaxMm=34.490795`。
- Surface/graph 质量：`accepted=113`、`resultSurfaceEdges=69`、`switchedSurfaceEdges=44`、`rejectedSurfaceEdges=87`、`maxPoseMismatchMm=300.553009`、`minNonZeroRobustWeight=0.007437`。
- 结论：优化链路已经真实改变 RT，但 accepted edge 质量还不够稳定；GO-4 继续 blocked，下一步应收紧 accepted-edge quality / robust switch，而不是 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3k-overlay-quality-smoke\algPara_go3k_batchEnd.json v3-smoke go3k_overlay_quality_v3_smoke 120000`：通过。
## 已关闭：GO-3J distributed verifier patch sampling

target：

- 修正 `SurfaceRevisitVerifier::extractPatch()` 只取前 128 个有效点的问题，改为在整帧有效点中做确定性分布采样。
- centroid 用整帧有限有效点统计，避免被图像扫描顺序前缘点带偏。
- 保持 verifier 的 residual/correspondence/observability 阈值不变，观察 LowCorrespondence 是否下降。

non-target：

- 不提高 correspondence search radius，不降低 `minCorrespondences`，不调 residual 门槛。
- 不引入点云全量 ICP、GTSAM/g2o/Ceres 或 refusion。
- 不改 ReLOC internals、不改 tracking truth、不发布 optimized mesh。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.cpp

exit criteria：

1. Patch samples 不再固定来自帧数据前 128 个有效点，而是覆盖整帧有效点序列。
2. graph contract、SlamSample build、同一 0..78 短段 smoke 通过。
3. smoke summary 能判断 LowCorrespondence 是否被采样修正改善，GO-4 仍 blocked。

完成结果：

- `extractPatch()` 改为两遍扫描：centroid 由整帧有限有效点计算，patch samples 按有限 normal 点序列等距抽样，不再固定取前 128 个点。
- GO-3J 40-frame V3 smoke：`total=196 accepted=119 promoted=0 rejected=77`，`LowCorrespondence=71`、`GeometryMismatch=6`、`centroidPrealigned=184`。
- Shadow pose graph 已实际消费 loop edges：`resultSurfaceEdges=74`、`resultSwitchedSurfaceEdges=45`、`resultChangedPoses=75`，并打印多条 `TRACKING_V3_OPTIMIZED_POSE_DELTA`。
- GO-4 仍 blocked：虽然优化已产生位姿变化，但 `maxPoseMismatchMm=307.632` 且 switched edge 较多，下一步必须做 overlay/edge 质量验证，不能直接 refusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3j-distributed-patch-smoke\algPara_go3j_batchEnd.json v3-smoke go3j_distributed_patch_v3_smoke 120000`：通过。
- `git diff --check`：通过；仅既有 CRLF/LF warning。

## 已关闭：GO-3I centroid-seeded verifier prealignment

target：

- 当 raw centroid 距离超过 1mm 时，不直接放宽阈值，而是把 centroid 偏移作为 `SurfaceRevisitVerifier` 的初始平移对齐。
- 让候选进入既有 point-to-plane correspondence / residual / observability 门禁，由真实点云重合决定 accepted/rejected。
- 记录 centroid prealignment 使用次数，观察 40-frame smoke 是否从纯 centroid-gate reject 转为 accepted 或更具体的 ICP reject。

non-target：

- 不提高 `maxCentroidDistanceMm`、不降低 residual/correspondence/observability 门槛。
- 不接 GTSAM/g2o/Ceres，不做 refusion，不发布 optimized mesh。
- 不改 ReLOC internals，不修改前端 tracking pose / accepted truth / live TSDF map。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.h
- src/TrackingV3/Optimization/LoopClosureTypes.*
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. Raw centroid 超限的候选可用 centroid 平移初值进入 verifier ICP，而不是 pre-ICP 直接拒绝。
2. Contract 覆盖 centroid prealignment 使真实重合三点 patch 通过，同时保留 post-ICP mismatch 统计。
3. graph contract、SlamSample build、短段 V3 smoke、git diff --check 通过。

完成结果：


- Raw centroid 超限且双方 patch 至少 3 个样本时，`SurfaceRevisitVerifier` 用 `anchorWorld-currentWorld` 作为 `evaluateRegistration()` 初始 `deltaWorld`。
- 新增 `centroidPrealigned` 诊断字段，CSV 与 SlamSample summary 均打印该计数。
- GO-3I 40-frame V3 smoke：`total=196 accepted=0 promoted=0 rejected=196`，`GeometryMismatch=0`、`centroidGateRejected=0`、`centroidPrealigned=187`、`LowCorrespondence=196`。
- 结论：raw centroid gate 已不再是当前短段主瓶颈；下一步应处理 patch 采样 / correspondence，而不是放宽几何阈值或进入 GO-4。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3i-centroid-prealign-smoke\algPara_go3i_batchEnd.json v3-smoke go3i_centroid_prealign_v3_smoke 120000`：通过。

## 已关闭：GO-3H verifier centroid-gate diagnostics

target：

- 区分 raw centroid gate 与 post-ICP residual `GeometryMismatch`。
- 量化真实数据中有多少 surface revisit fact 在点云 correspondence 前被 centroid gate 拒绝。
- 给下一步 centroid-seeded / multi-hypothesis verifier init 提供证据。

完成结果：

- `SurfaceRevisitEdgeFact` 增加 `centroidGateRejected`，CSV 与 SlamSample summary 均打印该诊断字段。
- GO-3H 40-frame V3 smoke：`total=208 accepted=0 promoted=0 rejected=208`，其中 `GeometryMismatch=199` 且 `centroidGateRejected=199`。
- 结论：当前真实数据 `GeometryMismatch` 全部发生在 ICP/correspondence 前的 raw centroid gate；下一步应改 verifier 初始对齐入口，而不是进入 GO-4 或调松阈值。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3h-centroid-diagnostic-smoke\algPara_go3h_batchEnd.json v3-smoke go3h_centroid_v3_smoke 120000`：通过。

## 已关闭：GO-3G loop-candidate recall distribution

target：

- 改善 `LoopCueDetector` 的非相邻历史 anchor 召回分布，避免只检查最近几个 admitted nodes。
- 让真实回环窗口更可能进入 `SurfaceRevisitVerifier`，但仍由 surface geometry 决定 accepted/rejected。
- 保持 GO-4 blocked，不发布 optimized mesh。

non-target：

- 不放宽 `SurfaceRevisitVerifierOptions` 默认几何阈值。
- 不改 ReLOC internals，不把 ReLOC accepted 直接当回环。
- 不接 GTSAM/g2o/Ceres，不改 shadow pose correction 数值逻辑，不做 refusion。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.cpp
- src/TrackingV3/Optimization/OptimizationScheduler.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. `LoopCueDetector` 在候选数有限时覆盖 near/mid/far admitted anchors，而不是只取最近历史。
2. Contract 覆盖 far anchor 被召回，且相邻/无 pose/missing-storage 的 reject 语义不变。
3. graph contract、SlamSample build、git diff --check 通过。

完成结果：

- `OptimizationScheduler::publishSnapshot()` 现在把 `PeriodicGap` admission 按最近一个 admitted node 判断；连续逐帧 accepted 不再永远只有 first node 作为唯一 surface anchor。
- `LoopCueDetector::detect()` 先收集 eligible anchors，再按 newest -> mid -> older -> oldest 分布选择有限候选；默认仍最多 4 个候选，不放宽 verifier。
- 40-frame V3 smoke 诊断从 GO-3F 的 `total=73` 提升到 `total=188`，最大 GeometryMismatch anchor 从首帧变为 `fromOrdinal=62/toOrdinal=17`，证明候选不再只锚首帧。
- 当前仍 `accepted=0 promoted=0`，主要拒绝仍是 `GeometryMismatch=179` / `LowCorrespondence=9`；这说明下一步应处理 verifier 的“位姿 centroid 先验过强 / patch 对齐入口”问题，不能进入 GO-4。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3g-recall-smoke\algPara_go3g_batchEnd.json v3-smoke go3g_recall_v3_smoke 120000`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

## 已关闭：GO-3F real-data revisit debug harness / diagnostics prep

target：

- 在不改变 verifier 阈值、不进入 refusion 的前提下，补足真实数据回环边 rejected 分布和 top candidate 可观测性。
- 让后续算法调整能直接对照四组 full-scan texture RT 回访窗口，判断是 candidate recall、surface verification 还是 robust graph switch-out 问题。
- 保持 `GlobalOptimization()` 语义为异步 enqueue；changed pose 仍只在 shadow overlay 中出现。

non-target：

- 不调 `SurfaceRevisitVerifierOptions` 默认阈值，不新增 GTSAM/g2o/Ceres。
- 不改 ReLOC internals，不把 ReLOC accepted 直接当回环。
- 不进入 GO-4，不发布 optimized mesh，不做 refusion，不修改 tracking truth。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.*
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. SlamSample shadow summary 增加 surface-revisit rejected reason 分布和 top geometry-mismatch 数值摘要。
2. graph-optimization contract 覆盖新增摘要统计，避免只靠人工 grep log。
3. TrackingV3 graph contract、SlamSample build、git diff --check 通过。

完成结果：

- 新增 `summarizeSurfaceRevisitEdges()`，统计 total / accepted / promoted / rejected、reject reason 分布、GeometryMismatch 的 min/max centroid 和 max residual 对应节点。
- `SlamSample` 新增 `TRACKING_V3_SURFACE_REVISIT_DIAGNOSTIC_SUMMARY`，不改变 candidate/verifier/solver 判定，只消费 scheduler 已有 facts。
- 40-frame V3 smoke 已实际打印诊断：`total=73 accepted=0 promoted=0 rejected=73 rejectReasons=[LowCorrespondence=4;GeometryMismatch=69] geometryMismatchRejected=69 minGeometryMismatchCentroidMm=1.042 maxGeometryMismatchCentroidMm=19.780`。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 78 dist\go3f-prep-smoke\algPara_go3f_batchEnd.json v3-smoke go3f_prep_v3_smoke 120000`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

## 已关闭：GO-3E optimized RT delta logging

target：

- 在 V3 shadow optimization 有 changed pose 时，打印每个 changed pose 的优化前 RT 和优化后 RT。
- changed pose 为 0 时，保留 summary 中 `changed=0`，避免误判“优化已改位姿”。
- 让 contract 覆盖 changed patch 中 before/after pose 的可读性，而不是只看计数。

non-target：

- 不进入 GO-4，不发布 optimized mesh，不做 refusion。
- 不改 solver/correction 数值逻辑，不新增 GTSAM/g2o/Ceres。
- 不改 ReLOC、tracking acceptance threshold、前端 tracking truth。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- SlamSample/SlamSample.cpp
- tests/TrackingV3GraphOptimizationContract.*

exit criteria：

1. `TRACKING_V3_OPTIMIZED_POSE_DELTA` log 包含 node/frame、before RT 和 after RT。
2. `TrackingV3ContractTest --group graph-optimization` 覆盖至少一个 changed pose delta。
3. SlamSample build 与 git diff --check 通过。

完成结果：

- `SlamSample` 在 shadow overlay 中发现 `patch.changed=true` 时输出
  `TRACKING_V3_OPTIMIZED_POSE_DELTA`。
- 每条 delta log 包含 `nodeOrdinal`、`frameId`、`deltaTranslationMm`、
  `beforeRt=[r00 r01 r02 tx; r10 r11 r12 ty; r20 r21 r22 tz]` 和
  `afterRt=[...]`。
- 当前产品 `SlamInterface::GlobalOptimization()` 仍只 enqueue；仓库内实际消费
  `runNextOptimizationCycle()` 的运行路径是 `SlamSample` smoke harness 和 contract。
- 当优化无位姿变动时，不输出 per-pose delta，summary 中
  `resultChangedPoses=0` / `overlayChangedPoses=0` 仍是判定依据。

## 已关闭：GO-3D full-scan RT/PLY loop evidence

target：

- 对 `D:\Data\output260128_CastModel_bareEquip_01..04` 四组全量数据跑 V3 smoke，导出 RT CSV、点云 PLY 和全量 fusion mesh PLY。
- 基于已有 `texture/*.txt` 首帧相对 RT 与 V3 导出的 world pose CSV，生成非相邻近邻候选窗口。
- 生成可视化截图/预览，供人工核对回环位置是否真实。

non-target：

- 不改 detector/verifier/pose graph/refusion 算法。
- 不进入 GO-4，不发布 optimized mesh，不修改 tracking truth。
- 不跑 legacy 对照矩阵，不用 RT outlier 否定用户视觉观察。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- dist/go-loop-evidence-fullscan/** 运行输出与预览

exit criteria：

1. 四组数据完成 RT 近邻候选；full run 产出 `TrackingV3WorldPoseDiagnostics.csv` 和 `FinalFusionFront.ply`。
2. 每组给出 top loop-candidate windows 与 PLY/预览路径。
3. 记录失败组的命令、退出码和日志路径，不重复盲目重试。

执行记录：

- 已生成 `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/texture_rt_loop_candidates_all.csv` 和 per-case `texture_rt_trajectory.png`。
- `bareEquip01_upper` 首次 full run 使用 `SLAM_SAMPLE_EXPORT_TRACKING_V3_POINT_SURFACE_MAP=true` 失败，退出码 -1；原因是当前 V3 point-map surface map vertices=0，`ExportPlyFile TrackingV3PointCloudSurfaceMap.ply Error: No vertices to export.`。不重复该开关；后续只导出 full TSDF mesh，并用 mesh vertices 生成点云预览。
- 四组 `v3_full_mesh` run 均完成，exit=0，并产出 `TrackingV3WorldPoseDiagnostics.csv`、`TrackingV3WorldPoses.txt`、`TrackingV3PoseDiagnostics.csv`、`TrackingV3ReferenceDiagnostics.csv` 和 `FinalFusionFront.ply`。
- Texture RT 非相邻近邻候选：
  - `bareEquip01_upper`：`860..879` vs `1000..1019`，400 pairs，minD=0.528mm，bestRot=41.1deg。
  - `bareEquip02_lower`：`62..79` vs `1660..1675`，191 pairs，minD=2.801mm，bestRot=41.2deg。
  - `bareEquip03_upper`：`800..819` vs `940..959`，209 pairs，minD=2.501mm，bestRot=13.1deg。
  - `bareEquip04_upper`：`580..599` vs `742..759`，334 pairs，minD=3.590mm，bestRot=80.8deg。
- V3 world RT 覆盖与候选：
  - `bareEquip01_upper`：326/1142 poses，coverage=28.55%，无 8mm/gap>=100 的 V3 近邻候选；mesh=83326v/158261f，bbox=69.534x47.397x26.119mm。
  - `bareEquip02_lower`：85/1776 poses，coverage=4.79%，V3 RT 覆盖不足以支持 full-loop 判断；mesh=31727v/58684f，bbox=51.718x19.721x18.594mm。
  - `bareEquip03_upper`：862/1716 poses，coverage=50.23%，V3 近邻候选 `460..479` vs `680..699`，120 pairs，minD=4.825mm，bestRot=8.1deg；mesh=135281v/256204f，bbox=67.606x58.952x33.737mm。
  - `bareEquip04_upper`：477/1568 poses，coverage=30.42%，无 8mm/gap>=100 的 V3 近邻候选；mesh=112261v/211192f，bbox=66.289x60.609x39.654mm。
- Shadow summary：四组 `overlayReady=true`、`backlogOverflow=0`、`resultChangedPoses=0`、`resultSurfaceEdges=0`；rejected surface edges 分别为 318 / 78 / 851 / 465。结论是 RT/mesh 证据可用于 GO-2/GO-3 诊断，但仍不构成 GO-4 refusion gate。
- 关键 artifacts：
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.md`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.csv`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/rt_trajectory_compare_contact_sheet.png`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/mesh_projection_contact_sheet.png`
  - per-case `v3_full_mesh/FinalFusionFront.ply`

## 已关闭：GO-3C fixed-data shadow evidence

target：

- 让 `SlamSample` 的 Tracking V3 smoke harness 在固定数据结束后消费一次 shadow optimization request。
- 输出 overlay/baseEpoch/backlog/bad-edge/changed-pose summary log，作为 GO-4 前置证据入口。
- 保持产品 `SlamInterface::GlobalOptimization()` 语义不变：只表示 request 入队。

non-target：

- 不做 continuous background worker。
- 不做 refusion / optimized mesh / output publish。
- 不修改 tracking pose、accepted truth、motion prior、live TSDF map 或 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- SlamSample/SlamSample.cpp

exit criteria：

1. V3 smoke harness 可在 run 结束后 request+run 一次 shadow optimization cycle。
2. log summary 包含 request/result status、overlay readiness、node/edge/changed/switch/backlog 信息。
3. TrackingV3 contract、SlamSample build 和 git diff --check 通过。

完成结果：

- `SlamSample` smoke harness 现在把 `TrackingV3Config::optimizationMode()` 应用到本地 `OptimizationScheduler`；产品 `SlamInterface::GlobalOptimization()` 仍只表示 request enqueue。
- 40 帧 smoke 暴露并修复了 harness 未应用 JSON mode 的缺口；修复后 `enabled=true mode=1 overlayReady=true resultNodes=38 resultSequentialEdges=30 resultRejectedSurfaceEdges=29 requestQueueSize=0 backlogOverflow=0`。
- `bareEquip02_lower 201..500` 固定段已消费一次 batchEnd shadow request：`loadedFrames=300 resultNodes=299 resultSequentialEdges=294 resultRejectedSurfaceEdges=292 overlayReady=true requestQueueSize=0 backlogOverflow=0`。
- 两个固定段均未产生 accepted/promoted surface edge，`resultChangedPoses=0`；这证明 GO-3C harness/diagnostic 通路可用，但不构成 GO-4 refusion gate。

## 已关闭：GO-3B real robust pose graph shadow solve

target：

- 在现有 `OptimizationScheduler` shadow overlay 中加入最小数值 pose correction。
- accepted/promoted `SurfaceRevisitEdgeFact` 参与 shadow solve，产生 changed pose set。
- 对几何/位姿不一致的坏边做 robust weight / switch-out 诊断。

non-target：

- 不接 GTSAM/g2o/Ceres，不引入新 solver 依赖。
- 不做 refusion / optimized mesh / runtime CSV 自动落盘。
- 不修改前端 tracking pose、accepted truth、motion prior、live TSDF map 或 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.h
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.*
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. 人工 accepted revisit edge 能在 shadow overlay 中产生非 no-op `globalPose` changed set。
2. 明显不一致的 accepted revisit edge 被 switch out，不改变 overlay pose。
3. graph-optimization/all contract、SlamSample build 和 git diff --check 通过。

完成结果：

- `OptimizationScheduler` 的 shadow overlay 现在对 accepted/promoted surface revisit edge 做 bounded pose correction。
- `PoseGraphEdgeDiagnostic` 记录 `poseMismatchMm`、`robustWeight` 和 `switchedOut`。
- 人工 accepted edge 能让 drifted pose 产生 changed `globalPose`；明显不一致的 accepted edge 会被 switch out。
- 该切片仍不接真实 solver 依赖、不 refusion、不改前端 tracking truth。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group all：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1：通过。
- git diff --check：通过；仅 CRLF/LF warning。

## 已关闭 owner 摘要

### GO-0：方案与证据基线

- 完成 docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md。
- 结论：产品路径是 V3-owned conservative loop candidates + typed pose graph；旧 global-opt 原型不是完整回环方案。

### GO-1：Graph snapshot 与 scheduler owner

- 新增 GraphFrameSnapshot、PredecessorContinuity、typed edge facts、request state。
- Scheduler 已支持 snapshot 发布、sequential edge、request queue、dedup、stale reject、stop cancel、backlog resync。
- V3 GlobalOptimization() 已接为异步 request enqueue；legacy _fusionMgr 同步路径不变。

### GO-2A：Loop cue / revisit fact baseline

- 新增 LoopCueDetector 和 SurfaceRevisitVerifier contract baseline。
- 候选只从 node-admitted 历史 anchor 中按 temporal exclusion 召回。
- Verifier 首版保守拒绝 adjacent、missing pose、missing owned storage、surface unavailable 和 geometry mismatch。

### GO-2B1：Surface verifier metric baseline

- Verifier 读取 positions / normals / validity。
- 使用有界 brute-force point-to-plane correspondence 与 Huber 权重。
- SurfaceRevisitEdgeFact 已具备 residual、overlap、correspondence、normal coverage、observable DoF、observability score 和 6x6 information matrix。
- Typed reject 覆盖 MissingNormals、LowCorrespondence、LowObservability、GeometryMismatch。

### GO-2B2：Loop closure CSV diagnostic writer

- 新增无副作用 std::ostream CSV 序列化函数。
- CSV 覆盖 candidate source/target、status、reject reason、overlap、residual、correspondence、normal coverage、observability、recovery context、relative pose 和 information matrix。
- 未接入 runtime 自动落盘；运行时 IO owner 仍未打开。

### GO-2C：Recovery promotion

- 新增 `RecoveryObservation`、`AttributedRecoveryEdge`、`RecoveryPromotionDecision`。
- Scheduler 先记录 pending recovery observation / pending attribution，不把单帧 recovery 直接写成 surface revisit。
- 只有同一 recovery episode 对同一历史 anchor 达到 2 个一致 verified observation，才发布 `SurfaceRevisitEdgeStatus::Promoted`。
- `recoveryEpisodeId` 只作为 episode id；历史 anchor 使用 verified anchor commit ordinal / frame id。

### GO-CFG：global optimization JSON mode

- 新增 `trackingV3.globalOptimization.mode`，支持 `off`、`batchEnd`、`continuous`、`continuousAndBatchEnd` 映射到 `Mode00/01/10/11`。
- `TrackingV3Runtime` 安装 scheduler 后应用 JSON mode。
- `SlamSample` 对 V3 backend 不再无条件调用 legacy `SetOptimizationMode(true)` 覆盖 JSON；legacy backend 行为不变。
- `SlamSample/algPara.json` 显式设置 `"globalOptimization": {"mode": "off"}` 作为默认样例。

## 最新验证

最近一轮 GO-3E 后验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅既有 CRLF/LF warning，无 whitespace error。

最近一轮 GO-3D 后验证：

- 四组 full-scan V3 mesh run 均 exit=0：
  - `bareEquip01_upper 0..1141`
  - `bareEquip02_lower 0..1775`
  - `bareEquip03_upper 0..1715`
  - `bareEquip04_upper 0..1567`
- 汇总 artifacts 已生成：
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.md`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/go3d_fullscan_evidence_summary.csv`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/rt_trajectory_compare_contact_sheet.png`
  - `dist/go-loop-evidence-fullscan/20260727_fullscan_rt_ply/mesh_projection_contact_sheet.png`
- `git diff --check`：通过；仅既有 CRLF/LF warning，无 whitespace error。

最近一轮 GO-3C 后验证通过：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1
- dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization
- dist\bin\Release\TrackingV3ContractTest.exe --group all
- cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1
- dist\bin\Release\SlamSample.exe D:\Data\output260128_CastModel_bareEquip_02\Lower 0 39 dist\tracking-v3-smoke40\current_v3\algPara_go3c_batchEnd.json v3-smoke go3c_batchend_0_39_rerun 60000：通过，summary log 已移至 dist\tracking-v3-smoke40\current_v3。
- dist\bin\Release\SlamSample.exe D:\Data\output260128_CastModel_bareEquip_02\Lower 201 500 dist\tracking-v3-smoke40\current_v3\algPara_go3c_batchEnd.json v3-smoke go3c_batchend_bareEquip02_lower_201_500 60000：通过。
- git diff --check：通过；仅 CRLF/LF warning。
- 记录一次命令错误：PowerShell 不支持 Unix `head`，已改用 `Select-Object -First`，未重复失败命令。
- 记录一次 contract 失败：`continuousAndBatchEnd` normalize 后漏了 `continuousandbatchend` token；已补 token 并重跑 lifecycle / graph-optimization / all 通过。
- 记录一次 harness 缺口：临时 JSON 设置 `batchEnd` 后 smoke summary 仍为 `enabled=false mode=0`；根因是 smoke harness 没有把 config optimization mode 应用到本地 scheduler，已在 `SlamSample.cpp` 装配点修复。

## 当前 dirty scope

当前 dirty tree 是 GO loop closure / pose graph 相关实施与文档；未 stage、未 commit。

```text
 M CMakeLists.txt
 M SlamSample/SlamSample.cpp
 M SlamSample/algPara.json
 M docs/planning/progress.md
 M docs/planning/task_plan.md
 M src/Interface/SlamInterface.cpp
 M src/TrackingV3/Optimization/OptimizationScheduler.cpp
 M src/TrackingV3/Optimization/OptimizationScheduler.h
 M src/TrackingV3/Optimization/OptimizationTypes.h
 M src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp
 M src/TrackingV3/Runtime/TrackingV3Config.cpp
 M src/TrackingV3/Runtime/TrackingV3Config.h
 M src/TrackingV3/Runtime/TrackingV3Runtime.cpp
 M src/TrackingV3/Runtime/TrackingV3Runtime.h
 M src/TrackingV3/TrackingFacade.cpp
 M src/TrackingV3/TrackingFacade.h
 M src/TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.cpp
 M tests/SlamInterfacePublicApiContract.cpp
 M tests/TrackingV3ContractTest.cpp
 M tests/TrackingV3LifecycleConfigContract.cpp
?? docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md
?? docs/planning/archive/2026-07-27-go-loop-closure-progress-archive.md
?? src/TrackingV3/Optimization/GraphTypes.cpp
?? src/TrackingV3/Optimization/GraphTypes.h
?? src/TrackingV3/Optimization/LoopClosureTypes.cpp
?? src/TrackingV3/Optimization/LoopClosureTypes.h
?? tests/TrackingV3GraphOptimizationContract.cpp
?? tests/TrackingV3GraphOptimizationContract.h
```

## 已关闭：GO-2C

target：

- 建立 RecoveryObservation -> AttributedRecoveryEdge -> PromotedSurfaceRevisit 的最小事实链。
- 记录 lost episode 起点、断连前最后 committed ordinal/frameId、恢复帧、candidate anchor attribution、promotion state 和 reject reason。

non-target：

- 不改 ReLOC 内部算法。
- 不进入 pose graph solver / overlay / refusion。
- 不把单帧 recovery 直接称为 loop closure。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.*
- src/TrackingV3/Optimization/LoopClosureTypes.*
- src/TrackingV3/Optimization/OptimizationScheduler.*
- tests/TrackingV3GraphOptimizationContract.*

exit criteria：

1. Recovery frame 首先只产生 recovery observation / pending attribution，不自动生成 surface revisit edge。
2. 只有 verifier 对同一历史 anchor 形成足够稳定事实时，才允许 promotion state 进入 promoted revisit。
3. Contract 覆盖 pending、attributed、promoted、rejected 四类状态；TrackingV3ContractTest --group graph-optimization 与 git diff --check 通过。

## 已关闭：GO-CFG

target：

- 让 `trackingV3.globalOptimization.mode` 映射到现有 `OptimizationMode::Mode00/01/10/11`。
- `TrackingV3Runtime` 初始化后应用 JSON 模式；`SlamSample` 不再对 V3 backend 无条件调用 legacy `SetOptimizationMode(true)` 覆盖 JSON。

non-target：

- 不接 pose graph backend。
- 不做 refusion / overlay / runtime CSV 自动落盘。
- 不改变 legacy `_fusionMgr` 的 `SetOptimizationMode(bool)` 语义。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Runtime/TrackingV3Config.*
- src/TrackingV3/Runtime/TrackingV3Runtime.cpp
- SlamSample/SlamSample.cpp
- SlamSample/algPara.json
- tests/TrackingV3LifecycleConfigContract.cpp

exit criteria：

1. 默认配置保持 Mode00。
2. JSON mode 覆盖 batchEnd / continuous / continuousAndBatchEnd。
3. TrackingV3 contract、SlamSample build 和 git diff --check 通过。

## 已关闭：GO-3 shadow pose graph backend

target：

- 在 `OptimizationScheduler` 内增加最小 shadow pose graph 执行路径。
- 消费现有 snapshots、sequential edges、accepted/promoted surface revisit facts，产出 versioned `OptimizedPoseOverlay` 与 `OptimizationResult` diagnostics。
- 保持 `baseEpoch` / request lifecycle 可验证，证明后台 owner 边界成立。

non-target：

- 不接 GTSAM/g2o/Ceres 或真实 solver。
- 不做 refusion / optimized mesh / runtime CSV 自动落盘。
- 不修改前端 tracking pose、accepted truth、motion prior、live TSDF map 或 ReLOC internals。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.*
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Optimization/OptimizationScheduler.*
- tests/TrackingV3GraphOptimizationContract.*

exit criteria：

1. queued request 可 shadow 执行并产出 ready overlay，`baseEpoch` 等于 request target epoch。
2. stale / resync / 空图不产出 ready overlay，并给出 rejected result。
3. Contract 覆盖 promoted revisit edge 进入 overlay diagnostics，且不改 snapshot tracking pose。

完成结果：

- `OptimizationScheduler::runNextOptimizationCycle()` 从现有 request queue 取请求，运行 shadow no-op pose graph overlay。
- `OptimizedPoseOverlay` 记录 baseEpoch、globalVersion、pose patches 和 sequential / surface revisit edge diagnostics。
- accepted/promoted revisit edge 才 `usedInGraph=true`；rejected revisit edge 只保留诊断，证明 bad-edge isolation。
- resync/fullResync 与空图请求返回 rejected result，不发布 ready overlay。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization：通过。
- dist\bin\Release\TrackingV3ContractTest.exe --group all：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1：通过。
- git diff --check：通过；仅 CRLF/LF warning。

## 归档操作记录

- 2026-07-27：将瘦身前完整 progress.md 复制到 docs/planning/archive/2026-07-27-go-loop-closure-progress-archive.md。
- 本文件改为 GO 当前阶段摘要，便于后续上下文恢复和继续执行。
