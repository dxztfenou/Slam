# Tracking V3 进度

最近瘦身：2026-07-20 P0-final

本活跃文件只保留当前状态、当前队列和提交卫生结果。详细历史已归档：

- `docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md`
- `docs/planning/archive/2026-07-17-progress-refocus-summary.md`
- `docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md`
- `docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`
- `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`

## 当前状态

- HEAD：`7df22d13e8c48433c1fdf32a29c7a2fe7c835bea`。
- 分支：`refactor`。
- Dirty worktree 保留；`manual_replace/` 明确排除，不回退。
- 默认 Release build 口径仍为 `SLAM_ENABLE_CUDA=OFF`；P2 使用独立
  `dist/build/x64-cuda-p2` 验证 CUDA。
- 用户已视觉验收代表 smoke 输出：
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`。

## 当前架构结论

- `TrackingV3Runtime` / `TrackingSession` 是 runtime/session owner；
  `SlamInterface` 是 RAII public API shell。
- `SlamInterface` 与 `SlamSample` 共用 `TrackingV3ConfigLoader` 和
  `TrackingV3SessionFactory`。
- `AcceptedFrameCommitCoordinator::commitOwned()` 是 accepted transaction
  boundary；critical projection gate 外部 publication；degraded records 需要
  replay 后才可见。
- `BasicTrackingPipeline::process()` 当前只保留 sequencing glue；attempt、
  transaction、scheduler、publication、recovery 等 policy owner 在 workflow 组件中。
- adapters 只输出 candidate facts；final candidate/recovery/publication 由
  workflow / selector 拥有。
- CUDA resident path 已通过 typed `TrackingResidentMapBackend` 验证可 active，
  但尚不能默认打开。

## 当前验证结论

- 默认 Release `SlamSample` build 通过。
- `TrackingV3ContractTest` target build + executable 通过。
- `SlamInterfacePublicApiContract` target build + executable 通过。
- P1C focused `bareEquip03_upper 301_600`：common `245`，direct max
  `1.136335mm / 0.755190deg`，adjacent relative max
  `0.985373mm / 0.668626deg`，无 threshold hit。
- P2 CUDA focused `bareEquip03_upper 301_600`：CUDA active，
  `usedForTrackingReference=true`；但 V3 process `29.563s` vs legacy
  `25.875s`，adjacent hit `159->160/sourceIndex=460`
  `3.702688mm / 2.412953deg`。结论：active 但非 speed win，不能默认打开。

## 当前队列

1. **P0-final commit hygiene refresh**：当前进行中。目标是基于 P2A 之后的
   dirty tree 重新列提交范围、排除项、commit split 建议和验证状态。
2. **P2 后续仅限语义/parity 缺口**：如果继续 CUDA，只处理 resident reference
   语义、TSDF zero-crossing parity 或 typed backend/projection 缺口；不要再重复
   active/fallback 证明。
3. **少量风险代表验证**：仅在用户要求更多替换就绪证据时运行，不做 full matrix，
   不调参。

## 2026-07-20 队列项：P0-final commit hygiene refresh

目标：

- 基于 P2A 之后的真实 dirty tree 重新做提交卫生审查，修正已过期的 P0 结论。
- 处理 `progress.md` 过厚问题：归档到 `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`。
- 重新列出 intended files、excluded files、commit split 建议和最小验证状态。

非目标：

- 不新增架构功能、不继续 P2 语义修复、不跑 full matrix。
- 不 stage、不 commit、不 push，除非用户重新明确要求。
- 不清理或回退 `manual_replace/`、`dist/` 或其他非本任务生成物。

将触碰文件：

- `docs/planning/progress.md`
- `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`
- `docs/planning/2026-07-20-tracking-v3-follow-up-todo.md`

退出边界：

- `progress.md` 缩回活跃摘要，不再携带整段旧执行日志。
- P0-final 以当前 dirty tree 为准给出提交分组、排除项和验证状态。
- 若发现混入无关修改，停止并列风险，不自行回退。

P0-final 结果：

- `progress.md` 已从约 855 行缩至活跃摘要；旧执行日志摘要归档到
  `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`。
- 当前 HEAD：`7df22d13e8c48433c1fdf32a29c7a2fe7c835bea`；分支：`refactor`。
- 当前 dirty tree 仍只包含 Tracking V3 source/test/docs，加上明确排除的
  `manual_replace/Slam.dll`。

建议纳入提交的 tracked files：

- Reference diagnostics / resident map contract：
  - `CMakeLists.txt`
  - `SlamSample/SlamSample.cpp`
  - `src/TrackingV3/Map/TrackingFusionSurfaceMap.h`
  - `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp`
  - `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.h`
  - `tests/TrackingV3ResidentMapContract.cpp`
- P1 pending-start public publication contract：
  - `SlamSample/SlamSample.cpp`
  - `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
  - `src/TrackingV3/Publish/CollectingResultPublisher.cpp`
  - `src/TrackingV3/Publish/CollectingResultPublisher.h`
  - `src/TrackingV3/Workflow/AttemptExecutor.cpp`
  - `src/TrackingV3/Workflow/TrackingFramePublicationWorkflow.cpp`
  - `src/TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.cpp`
  - `src/TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.h`
  - `tests/TrackingV3RecoveryPipelineContract.cpp`
  - `tests/TrackingV3WorkflowContract.cpp`
- P2A CUDA build macro contract：
  - `src/TrackingV3/Backend/CudaOrderedReferenceQuality.cu`
  - `src/TrackingV3/Backend/CudaTsdfIntegrationPrepass.cu`
  - `src/TrackingV3/Backend/CudaTsdfSurfaceState.cu`
- Planning docs:
  - `docs/planning/progress.md`

建议纳入提交的 untracked files：

- `src/TrackingV3/Reference/TrackingReferenceDiagnostics.h`
- `docs/planning/2026-07-20-tracking-v3-follow-up-todo.md`
- `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`

明确排除：

- `manual_replace/Slam.dll`：untracked 手工/临时 DLL，`2,953,216` bytes，不属于源码交付。
- `dist/` 下 build/log/PLY/CSV/PNG/analysis 生成物：本地验证证据，不进入提交。

Commit split 建议：

- 若用户要“临时备份提交”：建议一个 combined commit，原因是
  `SlamSample/SlamSample.cpp` 和 `docs/planning/progress.md` 同时横跨 reference
  diagnostics、P1 publication 和 P2 evidence，拆分需要 patch staging，临时备份收益不高。
- 若用户要“正式 review 提交”：建议拆成 3 个逻辑 commit，并使用 patch staging 拆
  `SlamSample/SlamSample.cpp` / planning docs：
  1. `feat(tracking-v3): 补齐 reference diagnostics 发布契约`
  2. `fix(tracking-v3): 延迟 pending recovery start 的对外发布`
  3. `fix(tracking-v3): 统一 CUDA backend 编译宏合同`

验证：

- `git diff --check` -> 通过；仅 CRLF 提示。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。

P0-final 结论：

- P0-final 已完成；当前提交范围可审查。
- 未 stage、未 commit、未 push。
- 下一步如果用户要求提交，应先按上述 commit 策略精确 staging，再复查
  `git diff --cached --stat` / `git diff --cached`。

## 2026-07-20 队列项：formal split commits

目标：

- 按正式 review 边界拆分提交，而不是做一个临时 combined backup commit。
- 将代码拆为 3 个逻辑提交：reference diagnostics、pending publication、CUDA macro contract。
- 将横跨全部主题的 planning/progress/archive 文档单独作为 docs 提交，避免污染任一代码提交。

非目标：

- 不新增代码行为、不继续 P2 语义修复、不跑新数据。
- 不纳入 `manual_replace/` 或 `dist/` 生成物。
- 不 push，除非用户另行明确要求。

将触碰/操作文件：

- Git index / commits
- `docs/planning/progress.md`

退出边界：

- 每个 commit 前复查 staged diff。
- 创建正式拆分 commit 后，工作树仅保留明确排除项或用户未要求处理的文件。
- 记录 commit hash 和验证结果。

结果：

- 已创建代码提交：
  - `11677c2 feat(tracking-v3): 补齐 reference diagnostics 发布契约`
  - `6414ef8 fix(tracking-v3): 延迟 pending recovery start 的对外发布`
  - `b80f993 fix(tracking-v3): 统一 CUDA backend 编译宏合同`
- 当前仅剩 planning docs 待提交，以及明确排除的 `manual_replace/Slam.dll`。

验证：

- 每个代码提交前均已复查 `git diff --cached --name-status` / `git diff --cached --stat`。
- 代码提交前 P0-final 验证已通过：
  - `git diff --check`
  - `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
  - `dist\bin\Release\TrackingV3ContractTest.exe`

未完成项：

- 第 4 个 docs 提交待创建。
- 未 push。
