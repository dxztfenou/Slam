# Tracking V3 进度

最近瘦身：2026-07-20 P0-final

本活跃文件只保留当前状态、当前队列和提交卫生结果。详细历史已归档：

- `docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md`
- `docs/planning/archive/2026-07-17-progress-refocus-summary.md`
- `docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md`
- `docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`
- `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`

## 当前状态

- HEAD：`7428b48592de39550b224a0dd000bddd485d2d79`。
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
- P2 CUDA focused `bareEquip03_upper 301_600`：CUDA active 且
  `usedForTrackingReference=true`；reference-quality contract 修复后的 r2 smoke
  无 direct/relative/adjacent threshold hit。结论：resident reference quality / RT
  parity smoke 已满足，但默认替换 readiness / speed win 仍未满足，不能默认打开。

## 当前队列

1. **提交卫生**：P1 closure 已提交；当前分支领先 `origin/refactor` 8 个提交，
   未 push；`manual_replace/` 继续排除。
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
  - `3a5e7b4 docs(tracking-v3): 记录后续收口与提交卫生`
- 当前 tracked / staged diff 干净，仅剩明确排除的 `manual_replace/`。

验证：

- 每个代码提交前均已复查 `git diff --cached --name-status` / `git diff --cached --stat`。
- 代码提交前 P0-final 验证已通过：
  - `git diff --check`
  - `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  - `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
  - `dist\bin\Release\TrackingV3ContractTest.exe`

未完成项：

- 未 push；如后续需要推送，需先重新确认仅 `manual_replace/` 被排除。

## 2026-07-20 队列项：P2 CUDA resident alternating sanity

目标：

- 在用户提示后台有其他程序运行的前提下，交替多次运行 CUDA V3 与 legacy，
  把 P2 speed sanity 从单次结果升级为负载敏感的多轮样本。
- 同时确认 CUDA resident backend 仍为 active：`compiledWithCuda=true`、
  `available=true`、`usedForTrackingReference=true`、resident reference 有成功计数。
- 记录是否仍复现 `sourceIndex=460` 附近 adjacent RT hit；若复现，后续 P2
  只能进入 resident reference 语义/parity 定位，不用速度试错解释。

非目标：

- 不改生产代码、不调阈值、不新增数据集 gate、不新增产品环境变量逻辑。
- 不把 CUDA resident backend 默认打开。
- 不跑完整 12-pair 矩阵；只针对已知 P2 focused segment。

将触碰/操作文件：

- `docs/planning/progress.md`
- `dist/tracking-v3-cuda-p2-alternating-2026-07-20/` 下生成的本地日志、CSV、分析输出

退出边界：

- 至少完成 V3 CUDA / legacy 交替样本，或记录阻塞原因。
- 给出每轮 process/runtime、CUDA active 证据、valid/common/adjacent 关键结果。
- 若速度受负载影响，只下 sanity-only 结论，不下最终 benchmark 结论。

结果：

- 运行前检测到外部后台进程：
  `D:\code\slam-framework\dist\bin\Release\SlamSample.exe`，因此本轮 timing
  只作为 sanity-only 样本，不作为最终 benchmark。
- 已先构建 CUDA P2 target：
  `cmake --build dist/build/x64-cuda-p2 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- 已执行 3 轮 V3 CUDA / legacy 交替：
  `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-cuda-p2-alternating-2026-07-20\roundN --v3-config dist\tracking-v3-cuda-p2-config-2026-07-20\algPara.cuda-v3.json --legacy-config SlamSample\algPara.json --datasets bareEquip03_upper --ranges 301_600 --timeout-sec 900 --finish-timeout-ms 600000 --legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh --prune-extra-ply`
  -> 3 轮均通过。
- 已恢复默认 Release output：
  `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。

三轮交替摘要：

| Round | V3 source-neutral runtime | Legacy no-feed runtime | Ratio | V3/Legacy valid | Adjacent max | First adjacent hit |
|---|---:|---:|---:|---:|---:|---|
| round1 | `11.943s` | `8.455s` | `1.413x` | `274/273` | `3.065818mm / 2.178476deg` | `159->160 @ sourceIndex=460` |
| round2 | `11.482s` | `9.324s` | `1.231x` | `274/265` | `3.715550mm / 2.410627deg` | `159->160 @ sourceIndex=460` |
| round3 | `11.484s` | `8.880s` | `1.293x` | `273/265` | `3.780874mm / 2.518232deg` | `159->160 @ sourceIndex=460` |

P2 交替结论：

- CUDA resident backend 确认为 active，不是 fallback：三轮日志均有
  `compiledWithCuda=true available=true usedForTrackingReference=true`，tracking map
  service 均为 `residentReferenceSuccess=300/301`。
- 速度在后台负载下不离谱，但仍不是 speed win：V3 source-neutral runtime
  平均 `11.636s`，legacy no-feed runtime 平均 `8.886s`，平均比值约 `1.31x`。
- `sourceIndex=460` adjacent hit 三轮稳定复现；后续 P2 若继续，重点应是
  resident reference 语义/parity，而不是继续证明 CUDA path active 或继续做速度试错。

未完成项：

- 未 push。
- 当前 P2 未满足默认替换 readiness / RT parity；CUDA resident backend 仍不能默认打开。

## 2026-07-20 队列项：P2 CUDA resident reference parity triage

目标：

- 对比默认 CPU/P1C 与 CUDA resident P2 在 `bareEquip03_upper 301_600`
  `frameId=159..161/sourceIndex=459..461` 的 committed world-pose、reference
  diagnostics、pose diagnostics 和 publication state。
- 判断 CUDA resident reference 是否绕开了 P1C 的 pending/publication contract，
  或只是改变 reference geometry 导致真实 accepted branch split。
- 只定位 typed backend / resident reference semantic gap；若需要代码改动，必须能回答
  闭合哪个 backend/projection contract。

非目标：

- 不改阈值、不加数据集特例、不默认打开 CUDA resident backend。
- 不重复 speed benchmark、不跑 full matrix。
- 不改 ReLOC internals，不把 `PointImage` / `RangeImage` 放入 V3 core。

将触碰/操作文件：

- 先只读 `dist/tracking-v3-p1c-pending-publication-2026-07-20/`
- 先只读 `dist/tracking-v3-cuda-p2-alternating-2026-07-20/round1/`
- 如发现明确 source gap，后续可能触碰：
  - `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp`
  - `src/TrackingV3/Backend/CudaTsdfSurfaceState.cpp`
  - `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp`
  - `tests/TrackingV3ResidentMapContract.cpp`

退出边界：

- 给出 CPU/P1C 与 CUDA P2 在 frame 159/160/161 的具体差异。
- 若无明确代码修复点，停在诊断结论，不制造 helper 拆分。

诊断结论：

- `frameId=160/sourceIndex=460` 的 public accepted 差异不是 CUDA 绕过
  publication barrier；它先改变了 resident TSDF reference 的质量语义和
  geometry，导致 pending-start 条件没有触发。
- CPU/P1C 同帧为 `hasWorldPose=0, poseSource=v3-provisional-deferred`，
  `frameSummaryStatePromotionDeferred=1`；CUDA P2 同帧为普通
  `v3-committed`。
- CPU/P1C reference quality 为 `valid=211/sourceValid=53251/overlap=0.653251`，
  primary coarse arbiter coverage `0.003962`，low-observable=true。
- CUDA P2 reference quality 为
  `valid=140435/sourceValid=169600/overlap=0.828037`，coverage `0.828037`，
  low-observable=false。
- 代码根因：`CudaResidentTrackingMapBackend::acquireReference()` 当前把 resident
  raycast output capacity / valid fill rate 当成 `ReferenceQuality`；CPU
  TSDF raycast path 的 `ReferenceQuality` 含义是当前输入帧在 predicted pose
  下相对 raycast reference 的 comparable ordered support。

## 2026-07-20 队列项：P2 CUDA resident reference quality contract

目标：

- 闭合 CUDA resident backend 的 typed reference quality contract：返回与 CPU
  TSDF raycast 一致含义的 `validCount/sourceValidCount/overlap`，即当前
  ordered 输入帧相对 resident raycast ordered reference 的 comparable support。
- 让 downstream workflow 继续消费同一个 `ReferenceQuality` contract，而不是
  针对 CUDA path 改 recovery/publication policy。

非目标：

- 不修改 `TrackingRecoveryTransitionWorkflow`、pending publication 规则或
  candidate selector。
- 不新增阈值试错、数据集特例 gate、产品环境变量或默认 CUDA 开关。
- 不改 ReLOC internals，不把 `PointImage` / `RangeImage` 放入 V3 core。

将触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp`
- 如 contract 编译需要，最小补充 `tests/TrackingV3ResidentMapContract.cpp`

退出边界：

- `CudaResidentTrackingMapBackend` 不再把 ordered output capacity/fill rate
  暴露为 workflow quality。
- 默认 Release `SlamSample` build 通过；contract surface touched 则 build/run
  `TrackingV3ContractTest`。
- CUDA P2 build 通过；若运行 focused P2 case，只把 timing 标为
  background-load sanity，不作为 benchmark。

## 2026-07-20 队列项：P2 CUDA resident reference quality contract test seam

目标：

- 将 CUDA resident reference quality 估算从 `CudaResidentTrackingMapBackend.cpp` 的匿名 helper 提成 backend-private internal seam，便于 contract test 直接断言语义。
- 补一个最小 contract：resident raycast 的 `sourceValidCount` 保留 resident support，`validCount/overlap` 来自当前输入帧与 ordered resident reference 在 reference-local 坐标下的 comparable match，而不是 resident output fill-rate。
- 闭合 P2 typed backend/reference-quality contract，不修改 recovery/publication workflow。

非目标：

- 不改 `TrackingRecoveryTransitionWorkflow`、pending publication、candidate selector 或阈值。
- 不跑速度 benchmark、不跑 full matrix、不默认打开 CUDA resident backend。
- 不把 `PointImage` / `RangeImage` 放入 V3 core，不改 ReLOC internals。

将触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp`
- `src/TrackingV3/Reference/CudaResidentReferenceQuality.h`
- `src/TrackingV3/Reference/CudaResidentReferenceQuality.cpp`
- `tests/TrackingV3ResidentMapContract.cpp`
- `CMakeLists.txt`

退出边界：

- Contract test 能在不启用 CUDA 硬件路径的情况下验证 resident quality 语义。
- 默认 Release `SlamSample` build 通过。
- `TrackingV3ContractTest` build/run 通过。
- CUDA P2 build 至少通过；若重新运行 focused case，只报告 background-load sanity。

结果：

- 完成 P2 CUDA resident reference quality contract test seam：新增 `CudaResidentReferenceQuality.{h,cpp}`，让 CUDA resident backend 的 quality 语义可被 contract 直接断言。
- `CudaResidentTrackingMapBackend::acquireReference()` 现在只调用 backend-private quality helper；不再把 resident raycast output capacity/fill-rate 直接作为 workflow `ReferenceQuality.validCount/overlap`。
- `tests/TrackingV3ResidentMapContract.cpp` 新增 contract：`sourceValidCount` 保留 resident support，`validCount/overlap` 使用当前输入帧与 resident ordered reference 在 `orderedReferencePose.inverse() * predictedPose` 下的 comparable match；invalid comparable input 回退到 resident support。
- `CMakeLists.txt` 已把新 helper 纳入主 target 和 `TrackingV3ContractTest` target。
- 同步更新 `docs/planning/2026-07-20-tracking-v3-follow-up-todo.md`：P2 不再以 `sourceIndex=460` adjacent hit 作为当前 blocker；默认 CUDA 仍不打开，速度仍不是最终 benchmark。

Focused P2 evidence（读取已有 r2 输出，未重新跑速度样本）：

- 输出根：`dist/tracking-v3-cuda-p2-quality-contract-2026-07-20-r2`。
- CUDA active：`compiledWithCuda=true available=true usedForTrackingReference=true`，resident state `integrationSuccess=296/296`，tracking map service `residentReferenceSuccess=299/300`。
- `bareEquip03_upper 301_600`：V3/legacy valid `272/265`，common `243`；direct max `1.891636mm / 1.475843deg`，relative max `1.605100mm / 1.240979deg`，adjacent max `1.605100mm / 1.048269deg`，无 direct/relative/adjacent threshold hit。
- timing 仍按 background-load sanity-only 处理：V3 source-neutral `7.882s`，legacy no-feed `8.630s`；不作为最终 benchmark。
- 重要边界：CUDA r2 的 `frameId=160/sourceIndex=460` 仍是 `hasWorldPose=1, poseSource=v3-committed`，不是 CPU/P1C 的 `v3-provisional-deferred`；当前结果说明 CUDA quality contract 已不再造成 RT outlier。若要求 CUDA 与 CPU/P1C 在 460 的 publication 形态完全一致，需要另开 workflow-policy contract 切片，不能继续伪装成 backend quality 修复。

验证：

- `git diff --check` -> 通过；仅 CRLF warning。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64-cuda-p2 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- 已再次运行 `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`，恢复默认 CPU Release 输出 -> 通过。

未完成项：

- 未 commit、未 push。
- 当前 dirty 仍包含 P2 quality contract 代码/测试/文档，以及明确排除的 `manual_replace/`。
- 不建议继续 P2F/P2G 式扩展；下一步应转 P0 commit hygiene，或如用户明确要求，再单独开 workflow-policy contract 判断 460 committed-vs-deferred 一致性。

## 2026-07-20 队列项：P0 commit hygiene - P2 CUDA resident quality contract

目标：

- 将当前 dirty 中的 P2 CUDA resident reference quality contract 作为一个单独提交边界审查并提交。
- 精确 stage 代码、contract test、CMake 和规划文档；排除手工 DLL / 生成物。
- 提交信息使用中文 Conventional Commits。

非目标：

- 不继续 P2 行为扩展、不新增 workflow-policy 修复、不跑速度 benchmark。
- 不纳入 `manual_replace/`、`dist/` 或任何生成日志/PLY/CSV。
- 不 push，除非用户另行明确要求。

将触碰/操作文件：

- Git index / commit
- `CMakeLists.txt`
- `docs/planning/2026-07-20-tracking-v3-follow-up-todo.md`
- `docs/planning/progress.md`
- `src/TrackingV3/Reference/CudaResidentReferenceQuality.cpp`
- `src/TrackingV3/Reference/CudaResidentReferenceQuality.h`
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp`
- `tests/TrackingV3ResidentMapContract.cpp`

退出边界：

- `git diff --cached --name-status` 只包含上述 intended files。
- 运行最小必要 verification：`git diff --check`、默认 Release `SlamSample` build、`TrackingV3ContractTest` build/run；CUDA P2 build 如需确认 source-list/CUDA compile surface，则运行并随后恢复默认 CPU Release 输出。
- 创建一个 P2 quality contract 提交，工作树只剩明确排除项或后续未处理项。

结果：

- Staged intended P2 quality contract files only；`manual_replace/Slam.dll` 未 staged，继续排除。
- 提交边界确认：backend-private quality helper + production CUDA resident backend 调用点 + resident map contract + CMake source-list + planning docs。

验证：

- `git diff --cached --check` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64-cuda-p2 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- 已再次运行默认 CPU Release `SlamSample` build，恢复 `dist/bin/Release/SlamSample.exe` 到默认非 CUDA build 输出 -> 通过。

提交计划：

- `fix(tracking-v3): 闭合 CUDA resident reference quality 合同`

未完成项：

- 提交后仍不 push，除非用户明确要求。

## 2026-07-20 队列项：CPU/GPU Slam.dll 下游检验包

目标：

- 分别形成默认 CPU Release 与 CUDA P2 Release 的 `Slam.dll`，用于
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release` 下游检验。
- 在下游 Release 目录保留可明确区分的命名副本，并备份原有 `Slam.dll`。
- 构建 CUDA 后恢复 `dist/bin/Release` 为默认 CPU Release 输出，避免后续默认命令误用 CUDA 产物。

非目标：

- 不修改生产代码、不改 DSSI 配置、不启动 UI 自动检验。
- 不把 CUDA resident backend 默认打开，不调整阈值或数据集 gate。
- 不 commit、不 push；保留 `manual_replace/` 和下游目录既有文件。

将触碰/操作文件：

- `docs/planning/progress.md`
- `dist/bin/Release/Slam.dll`
- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll`
- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.cpu.Release.dll`
- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.gpu.Release.dll`
- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.pre-trackingv3-*.dll`

退出边界：

- CPU 与 GPU 两个 `Slam.dll` 版本都完成 build，并复制到下游 Release 目录。
- 记录每个 DLL 的大小、时间戳和 SHA256。
- 下游 active `Slam.dll` 明确指向哪个版本；另一个版本可通过复制命名文件手动切换。

结果：

- 初次增量构建后 CPU/GPU DLL 哈希相同，判断为两个 build dir 共享
  `dist/bin/Release` 输出导致增量产物混淆；已改用 `--clean-first` 分别强制重建。
- 默认 CPU build：
  `cmake --build dist/build/x64 --config Release --target Slam --clean-first --parallel 1 -- /p:CL_MPCount=1`
  -> 通过；仅既有 ReLOC `sprintf` / `CloudWithWeight` warning。
- CUDA P2 build：
  `cmake --build dist/build/x64-cuda-p2 --config Release --target Slam --clean-first --parallel 1 -- /p:CL_MPCount=1`
  -> 通过；日志确认 nvcc 编译 `CudaOrderedReferenceQuality.cu`、
  `CudaTsdfIntegrationPrepass.cu`、`CudaTsdfSurfaceState.cu`，并带
  `AIDITE_SLAM_TRACKING_V3_WITH_CUDA=1`。
- 已再次强制重建默认 CPU `Slam`，恢复 `dist/bin/Release/Slam.dll` 为 CPU 输出。

下游 Release DLL：

- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.cpu.Release.dll`
  - size `3330048`
  - SHA256 `DF74D6249EF1EFC8EE44B6C9ACEB24C8D78905BA9F6698DE938AC541569CD672`
  - `dumpbin /dependents` 未显示 `cudart64_12.dll`
- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.gpu.Release.dll`
  - size `3461120`
  - SHA256 `F4707E11F0469F8F1FCCEDE026D2454A602BF3499E5600678BF31B37D870DFFB`
  - `dumpbin /dependents` 显示 `cudart64_12.dll`
- active `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll`
  当前等于 GPU 版，SHA256
  `F4707E11F0469F8F1FCCEDE026D2454A602BF3499E5600678BF31B37D870DFFB`。
- 原 active DLL 已备份为
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.pre-trackingv3-20260720-120557.dll`。
- 下游 Release 目录存在 `cudart64_12.dll`。

切换命令：

```powershell
Copy-Item D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.cpu.Release.dll D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll -Force
Copy-Item D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.gpu.Release.dll D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll -Force
```

补充修复：

- 用户双击 DSSI 无法启动后，检查 active `Slam.dll` direct dependencies，确认
  `pcl_registration.dll`、`pcl_search.dll`、`pcl_common.dll` 等 PCL 运行库在
  `D:\code\_worktrees\dssi-adapt-res1f\build\Release` 缺失。
- 已从 `D:\code\ThirdPartyLibraries\PCL 1.14.1` 复制运行库到下游 Release：
  - `bin\pcl_*.dll`
  - `3rdParty\FLANN\bin\*.dll`
  - `3rdParty\Qhull\bin\*.dll`
- 初次复制 FLANN 时带入旧 VC runtime 后，DSSI 启动探测仍以
  `0xC0000005` 退出；已用 `C:\Windows\System32` 的 release VC runtime
  覆盖本地 `concrt140.dll`、`msvcp140*.dll`、`vcruntime140*.dll`。
- 修复后短启动探测：
  - CPU active `Slam.dll`：进程 6 秒后仍存活，随后 `CloseMainWindow` 正常关闭。
  - GPU active `Slam.dll`：进程 6 秒后仍存活，随后 `CloseMainWindow` 正常关闭。
- 当前 active `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll`
  仍为 GPU 版，SHA256
  `F4707E11F0469F8F1FCCEDE026D2454A602BF3499E5600678BF31B37D870DFFB`。

## 2026-07-20 队列项：SlamSample 当前 12x V3/legacy 矩阵复跑

目标：

- 回到 repo-local `SlamSample`，复跑此前 12 组矩阵：4 个内置数据集 x
  `000_300` / `201_500` / `301_600`。
- 每组同时输出当前 V3 和 legacy PLY 路径，并记录 V3/legacy 耗时。
- 仅做当前效果复核，不做参数试错、不做架构代码修改。

非目标：

- 不调阈值、不新增数据集 gate、不改 `algPara.json`。
- 不切换到下游 DSSI 检验，不使用 GPU DLL 作为本轮默认。
- 不把 `dist/` 生成物纳入提交。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-20-slamsample-current-12x-matrix.md`
- 生成输出根：
  `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720`

退出边界：

- `SlamSample` Release 可运行。
- 12 组 V3/legacy 全部完成，24 个主 PLY 均存在。
- 记录每组 V3/legacy elapsed time、主要 RT 信号和 PLY 路径。

执行：

- 先构建：
  `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过；仅既有 `CloudWithWeight.h` C4172 与 `ReLOC_LRF.cpp` C4477 warning。
- 矩阵命令：
  `python tools\run_slam_sample_dataset_matrix.py --output-root dist\slamsample-dataset-matrix\current-20260720 --timeout-sec 900 --finish-timeout-ms 600000 --legacy-feed-sleep-ms 0`
  -> 通过，24/24 returnCode `0`，总耗时 `496.062s`。

结果记录：

- 详细表与 PLY 路径已写入
  `docs/planning/2026-07-20-slamsample-current-12x-matrix.md`。
- 生成汇总：
  - `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\summary.md`
  - `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\run_results.csv`
  - `D:\code\slam-refactor\dist\slamsample-dataset-matrix\current-20260720\comparison_results.csv`
- 当前 V3 export-on elapsed ratio 仍为 `1.87x` 到 `3.39x` legacy。
- V3 TSDF mesh extraction 仍是主要耗时之一，约 `2.671s` 到 `12.976s`。
- 用户完成 PLY 视觉检查后给出权威覆盖结论：前端扫描稳定性不输 legacy。
  偶发 RT 大偏差作为诊断信号保留，但不覆盖用户对牙体覆盖的视觉验收。
- 视觉胜负：
  - V3 胜：`bareEquip01_upper 000_300`（多 2 颗牙）、
    `bareEquip03_upper 201_500`（多 1 颗牙）、
    `bareEquip04_upper 000_300`（多 3 颗牙）、
    `bareEquip04_upper 201_500`（多半颗牙）。
  - V3 败：`bareEquip02_lower 000_300`（少 1 颗牙）、
    `bareEquip03_upper 000_300`（少 1 颗牙）。
  - 其余 6 组打平。
- 结论口径：12 组矩阵按视觉覆盖为 4 胜 / 2 败 / 6 平；从前端扫描稳定性看，
  当前 V3 没有输给 legacy。
- 后续若继续质量收敛，应优先看两个真实视觉败方：
  `bareEquip02_lower 000_300` 与 `bareEquip03_upper 000_300`；
  其余 RT outlier 先作为内部一致性诊断，不作为覆盖败方。

## 2026-07-20 队列项：Tracking V3 CUDA/GPU 加速回溯与默认 GPU 化验证

目标：

- 只围绕 Tracking V3 CUDA/GPU 加速路线复盘和验证，不继续处理两个视觉覆盖败方。
- 先恢复/确认历史 CUDA / no-mesh / source-neutral 速度口径，再讨论默认 GPU 化实现。
- 用 R101/R126 等历史 CSV 和当前同一 12 组矩阵对齐，避免把 CPU/export-on elapsed 慢速现象误解为历史 GPU 结论失效。

非目标：

- 不做阈值试错、不新增数据集特例 gate、不新增产品环境变量逻辑。
- 不改 ReLOC internals；只允许后续分析 adapter、trigger、result integration 和 logging。
- 不把 `PointImage` / `RangeImage` 放回 V3 core。
- 不提交、不 push、不回退现有 dirty worktree。

触碰文件：

- `docs/planning/progress.md`
- 仅生成本轮 CUDA/no-mesh/source-neutral 验证输出到 `dist/` 下的新目录。
- 如需临时 CUDA benchmark 配置，只放在本轮 `dist/` 输出目录内，不改变默认 `SlamSample/algPara.json`。

退出边界：

- 现场确认 CUDA build 产物是否真的加载 `cudart64_12.dll`。
- 复跑或最小恢复同一 12 组 no-mesh/source-neutral 口径，输出 comparable rows、aggregate ratio、mean ratio、max ratio、`<=0.8x` 行数。
- 默认 GPU 化只给设计和最小实现步骤；源码默认改动等用户再次确认后执行。

执行结果：

- 已 clean 构建 CUDA P2 `Slam`：
  `cmake --build dist/build/x64-cuda-p2 --config Release --target Slam --clean-first --parallel 1 -- /p:CL_MPCount=1`
  -> 通过；输出 `dist/bin/Release/Slam.dll` SHA256
  `78DF26A8FE965505DC9209E119FF2D11E205AB3252F92AD47B220BD9E27B3073`，
  size `3461120`，dumpbin `/dependents` 显示 `cudart64_12.dll`。
- 已重建 CUDA P2 `SlamSample`：
  `cmake --build dist/build/x64-cuda-p2 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- 已复跑 12 组 CUDA/no-mesh/source-neutral：
  `python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-cuda-default-plan-20260720-matrix12 --v3-config dist\tracking-v3-cuda-p2-config-2026-07-20\algPara.cuda-v3.json --legacy-config SlamSample\algPara.json --timeout-sec 900 --finish-timeout-ms 600000 --legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh --prune-extra-ply --no-plot`
  -> 24/24 `returnCode=0`。
- 本轮 CUDA/no-mesh 结果：12 comparable，V3 source-neutral sum `112.744s`，
  legacy no-feed sum `106.290s`，aggregate `1.061x`，mean `1.070x`，
  max `2.948x`，`<=0.8x` 为 `4/12`。
- CUDA active 证据：12/12 V3 log 均 `compiledWithCuda=true available=true`，
  final state 均 `usedForTrackingReference=true status=Ok`。
- 当前未恢复历史 R126/R101 速度优势；主要回退行是
  `bareEquip02_lower 000_300`（`2.948x`）和
  `bareEquip01_upper 000_300`（`1.593x`）。剔除这两行后 aggregate 约
  `0.823x`。按后续确认口径，这两行先归入通用 tracking 回退候选，不自动归因于
  CUDA，也不阻塞 CUDA 默认化；当前 CUDA 门槛状态是 mean `1.070x` 已通过、
  `<=0.8x` 仅 `4/12`，还差至少 2 行。
- 已新增专题计划：
  `docs/planning/2026-07-20-tracking-v3-cuda-gpu-default-plan.md`。

## 2026-07-20 队列项：细化 CUDA/GPU 后续执行方案（docs only）

目标：

- 根据用户确认的产品行为和速度口径，细化 Tracking V3 CUDA/GPU 后续方案。
- 把 CUDA 效率问题与其他 tracking 代码回退明确分流，避免把少数慢行自动归因于 CUDA。
- 给出可直接执行的 benchmark、归因、优化、默认 GPU 化和 mesh 成本评估顺序。

非目标：

- 本项只修改规划文档，不改 C++、Python runner、CMake 或运行时 JSON。
- 不运行新的 build、矩阵或 Optuna 控制脚本。
- 不暂停后台 Optuna，不执行桌面 `临时暂停.bat` / `resume.bat`。
- 不处理两个视觉覆盖问题，不做 threshold、dataset gate、ReLOC internals 或 legacy 类型回流。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-20-tracking-v3-cuda-gpu-default-plan.md`

退出边界：

- 速度门槛改为 12 行最终 ratio 的算术平均 `<=1.1x`，且至少 `6/12 <=0.8x`；
  aggregate ratio 只记录、不作为门槛。
- 每行按 `V3/legacy/V3/legacy` 交替两轮，最终行 ratio 为两次配对 ratio 的算术平均。
- 增加同一 CUDA-capable binary、同一 HEAD 的 V3 GPU/CPU A/B 归因步骤。
- 默认 GPU 语义明确为 session 启动时一次选择：有可用 GPU 则全程 GPU；无可用 GPU
  才整段 CPU；GPU session 运行中 backend/kernel 失败必须显式失败，不静默切 CPU。
- 默认新 CMake build 将 `SLAM_ENABLE_CUDA` 设为 `ON`，复用现有 JSON 字段，不新增
  backend 枚举或产品环境变量。

执行结果：

- 已细化 `docs/planning/2026-07-20-tracking-v3-cuda-gpu-default-plan.md`，加入已确认决策、
  CUDA owner 决策树、8 个最小实施步骤、暂停/恢复检查表和计划停止条件。
- 已核对现有矩阵 runner：当前 case 顺序已经是逐行 `V3 -> legacy`，但没有 repetition
  参数；后续只扩展现有 runner，不创建第二套工具。
- 已核对默认 GPU 的当前 contract 差距：
  - `CMakeLists.txt` 当前 `SLAM_ENABLE_CUDA` 默认仍为 `OFF`；
  - `SlamSample/algPara.json` 三个 V3 CUDA resident 字段当前仍为 `false`；
  - `TrackingV3Runtime` 当前忽略 `ensureAllocated()` 返回状态；
  - `TrackingReferenceSurfaceMapService` 当前在 resident reference 失败后继续 CPU map；
  - `CudaResidentTrackingMapBackend` 当前固定报告 `cpuFallbackAvailable=true`。
- 本项未修改 C++、Python、CMake 或 JSON，未执行 build/benchmark，未暂停 Optuna，
  未 commit、未 push，`manual_replace/` 继续明确排除。
- 文档验证：`git diff --check` 通过；仅有既有 `progress.md` CRLF 转 LF warning，
  无 whitespace error。

## 2026-07-20 执行项：CUDA 配对双跑 runner

目标：

- 扩展现有矩阵 runner，使同一行按 `V3-1 -> legacy-1 -> V3-2 -> legacy-2`
  执行并输出可复算的配对 ratio。
- 保持默认 `--repetitions 1` 的既有运行和目录语义。

非目标：

- 不修改 Slam/Tracking V3 C++、CMake、运行时 JSON 或算法行为。
- 不创建第二套 benchmark runner，不改变 no-mesh/source-neutral timing 定义。
- 不暂停 Optuna，不处理异常慢行或视觉覆盖问题。

触碰文件：

- `tools/run_slam_sample_dataset_matrix.py`
- `docs/planning/progress.md`

退出边界：

- CLI 支持 `--repetitions {1,2}`，默认值为 1。
- repetitions=2 时每行产生 4 个独立运行目录和 4 条 run CSV 记录，顺序正确。
- `paired_results.csv` 输出 `ratioRun1`、`ratioRun2`、`ratioMean`、`ratioSpread`；
  `ratioMean=(ratioRun1+ratioRun2)/2`。
- `python -m py_compile`、`--help`、focused 一行真实双跑和 `git diff --check` 通过。

当前实现：

- 已完成 runner 代码修改；语法检查、CLI help 和文件级 `git diff --check` 已通过。
- focused 一行真实双跑已通过：4/4 `returnCode=0`，顺序为
  `V3-1 -> legacy-1 -> V3-2 -> legacy-2`，`paired_results.csv` 的 ratio 为
  `0.536322x`、`0.618893x`、均值 `0.577608x`。

## 2026-07-20 执行项：CUDA/no-mesh/source-neutral 12x 双轮基线

目标：

- 在后台 Optuna 继续运行的条件下，建立当前 CUDA P2、no-mesh、source-neutral 的
  12 行双轮配对基线。
- 使用步骤 0 的 `ratioRun1`、`ratioRun2`、`ratioMean`、`ratioSpread` 作为后续统一口径。

非目标：

- 不暂停 Optuna，不改源码、配置或 CMake。
- 不把 process elapsed、mesh extraction 或 RT outlier 纳入 tracking-core 速度门槛。
- 不因两条明显慢行中断本轮矩阵；它们后续按 CUDA A/B 与公共 tracking bucket 分流。

触碰文件：

- 只生成 `dist/tracking-v3-cuda-paired-baseline-matrix12` 下的运行输出。
- 继续排除 `manual_replace/` 和所有非本任务 dirty 文件。

退出边界：

- 48/48 run 完成且 `returnCode=0`，12 行 paired comparable。
- 记录 mean、aggregate、max、`<=0.8x` 行数、每行 spread 和 CUDA summary。
- 如后台负载导致 spread 无法解释，再进入暂停协议；否则不暂停。

未暂停执行中断记录：

- 未暂停矩阵运行到 41/48 时已有 1 个 legacy timeout；第二个 legacy run 在已生成
  `FinalFusionFront.ply` 后再次长期不退出。
- 两个挂起均表现为日志/文件停止更新且 SlamSample 进程继续存活，不是 runner 覆盖目录。
- 因完整 paired comparable 已不可能达成，已停止本次 runner 及其
  `D:\code\slam-refactor\dist\bin\Release\SlamSample.exe` 子进程；未直接终止
  `D:\code\slam-framework` 的 Optuna SlamSample。
- 进入用户允许的暂停协议：执行桌面 `PlanA_Pause_After_Current.bat`，等待至少 8 分钟并
  验证 worker 确实停止后，使用新的 `paused` output root 重跑；完成后必须执行
  `PlanA_Start_Resume.bat` 并验证恢复。

暂停矩阵结果：

- 17:29:33 写入 pause marker，等待到 17:38:36 后确认 Plan A auto-loop、evaluate trial
  和 `slam-framework` SlamSample 均已退出。
- `dist/tracking-v3-cuda-paired-baseline-paused-matrix12` 完成 48 个 case，其中 47 个
  `returnCode=0`，`bareEquip03_upper 301_600 legacy-2` 在最后一帧 ReLOC 失败后无 timing
  marker 并于 900 秒 timeout。
- 24/24 V3 log 均确认 CUDA final active。
- 11 个 paired comparable 行：mean `1.089x`、aggregate `1.075x`、max `3.115x`、
  `<=0.8x` 为 `5/11`；尚不能作为 12 行验收。
- 将对失败行重新执行完整 `V3/legacy/V3/legacy` 四联，不把旧 V3 或 legacy 单次结果
  拼接进 retry。
- 已执行桌面 `PlanA_Start_Resume.bat`，但该脚本启动的是旧 hierarchical_v2 study，
  被 Slam.dll hash guard 拒绝；正确 v3 study 同样要求历史 `6b40169b...` DLL，而当前
  `slam-framework` DLL 为 `0506b8dc...`。用户已明确“不恢复”，因此不再修改或启动
  外部 Plan A；本仓库任务继续。

基线补跑与最终统计：

- `bareEquip03_upper 301_600` 完整四联 retry 4/4 成功，ratio 为 `1.042268x`、
  `1.002667x`，整行均值 `1.022467x`；该 retry 整行替代 timeout 行，不拼接旧单次结果。
- 最终 12 行 paired 基线：mean `1.083859x`、aggregate `1.070931x`、max `3.115065x`、
  `<=0.8x` 为 `5/12`，V3/legacy 两轮 runtime sum 为 `199.146s/185.956s`。
- 当前效率门槛只差 1 行进入 `<=0.8x`；mean `<=1.1x` 已通过。

## 2026-07-20 执行项：同 HEAD CUDA-capable binary 的 V3 GPU/CPU A/B

目标：

- 用同一个 CUDA-capable `Slam.dll` 和同一 HEAD 区分 CUDA owner 成本与公共 tracking 成本。
- 根据既有 pack/transfer/kernel/service/attempt bucket 选择一个结构性降耗 owner。

非目标：

- A/B 不作为最终 V3/legacy 门槛，不修改算法 threshold、subsample 或 dataset gate。
- 不使用 CPU build 与 CUDA build 直接比较，不改 ReLOC internals。
- 不为 A/B 增加第二个 runner 或产品配置入口。

触碰文件：

- 只在 `dist/tracking-v3-cuda-ab-config` 生成两个实验 JSON；GPU config 复用当前 P2 配置，
  CPU config 仅关闭三个现有 `trackingV3.cudaTsdfSurfaceState` 布尔字段。
- 只生成 focused A/B output 和分析表；源码保持不变，直到 owner 证据明确。

focused 行：

- 稳定通过：`bareEquip02_lower 301_600`。
- 接近门槛：`bareEquip04_upper 301_600`、`bareEquip03_upper 201_500`。
- 大异常归因：`bareEquip02_lower 000_300`。

退出边界：

- 每个 config 每行双跑，全部 `returnCode=0`。
- 提取 source-neutral runtime、CUDA pack/transfer/kernel、map service 和 attempt/recovery 数量。
- 给出 CUDA-owned 与公共 tracking-owned 分类；无法解释的 bucket 不进入代码修改。

A/B 初步结果：

- GPU/CPU 均为 18/18 `returnCode=0`；9 行两轮 source-neutral sum 的 GPU/CPU ratio
  为 `0.582x`（按每行双轮均值汇总：GPU `79.341s` / CPU `136.410s`）。
- GPU map-service sum `11.882s`，CPU 为 `60.848s`；GPU integration
  upload+kernel sum 仅 `2.674s`。
- `bareEquip02_lower 000_300` GPU/CPU 为 `0.93x`，说明该大异常不是“CUDA 比 CPU 慢”；
  它的高总耗时主要在公共 tracking 工作量，继续留在独立 tracking 回退队列。
- 正常 GPU 行剩余 map-service 约 `0.9~1.2s/行`，主要是 resident reference acquisition。
- 现有 `CudaTsdfSurfaceStateStats` 已累计 resident reference 的 pack/kernel/transfer，
  但 V3 smoke final summary 未打印这些最终值，无法继续拆分 owner。

## 2026-07-20 执行项：补齐 resident reference final timing 日志

目标：

- 在现有 `TRACKING_V3_CUDA_TSDF_STATE_FINAL_SUMMARY` 中打印已经累计的 resident
  reference attempt/success/fallback、point/valid、pack/kernel/transfer 字段。
- 用 focused CUDA run 判断剩余约 1 秒 map-service 是 pack、kernel 还是 transfer。

非目标：

- 不新增计时器、不改 CUDA kernel、reference 选择、fallback 或任何算法行为。
- 不用日志改动宣称速度改善，不增加逐帧 info 日志。

触碰文件：

- `SlamSample/SlamSample.cpp`
- `docs/planning/progress.md`

退出边界：

- CUDA P2 `SlamSample` build 通过。
- focused run 的 final summary 可解析新增字段，且 attempt/success/fallback 与 map-service
  summary 一致。
- 只根据实测最大子 bucket 决定后续优化 owner。

执行结果：

- CUDA P2 `SlamSample` build 通过；只改 final summary 格式和现有 stats 参数。
- focused `bareEquip04_upper 301_600`：map-service resident reference `0.799s`，其中
  transfer `0.493826s`、kernel `0.176416s`、pack `0.066163s`；306 attempts / 305 success /
  1 fallback 与 map-service summary 一致。
- 同一行 integration upload `0.308257s`、kernel `0.075098s`；当前最大 CUDA-owned
  子 bucket 是 transfer，但尚未证明具体哪次传输可删除。
- 下一步先回溯 R126→HEAD 和真实 device residency owner，不直接做 copy shaving。

## 2026-07-20 执行项：复用 accepted resident frame 作为 CUDA guide

目标：

- 当 resident TSDF 中最后一次成功 integration 的 frame 与下一次
  `request.guideFrame` 完全一致时，直接复用已上传的 device positions/normals/validity。
- 删除同一个 accepted frame 在 integration 后又作为 reference guide 重复 H2D 上传的路径。

历史/owner 证据：

- R126 版本已存在独立 guide upload 和 reference readback；它不是 R126→HEAD 新增回退。
- 当前正常行约 `0.8s` resident reference 中 transfer `0.494s` 为最大子 bucket。
- `CudaResidentTrackingMapBackend` 明确以 `lastAcceptedFrame` 作为 guide；
  `CudaTsdfSurfaceState::integrateAcceptedFrame` 已保存同一 frame 的 device buffers、descriptor
  和 accepted pose，但 reference 路径没有消费这些 owner 数据。
- R126 与当前 pipeline attempt 统计差异很大，属于公共 tracking 行为/统计语义变化；
  不在本 CUDA 切片中修改。

非目标：

- 不删除 reference D2H readback，不重写 GPU aligner，不新增 cache 类。
- 不改 kernel、quality contract、threshold、subsample、fallback 或 ReLOC internals。
- 只在 frame id、image layout、buffer capacity 和 accepted pose 都一致时复用；否则保持原上传。

触碰文件：

- `src/TrackingV3/Backend/CudaTsdfSurfaceState.cpp`
- `docs/planning/progress.md`

退出边界：

- CUDA P2 `TrackingV3ContractTest`、`SlamSample` build/run 通过。
- focused 正常行 `residentFrameUploadReuse` 接近 reference attempts，transfer 明显下降；
  fallback/success、valid pose 和 reference quality 不出现无法解释变化。
- 若 transfer 未下降，停止该方向，不叠加第二个微优化。

验证补充：

- 首次 candidate focused run 的 `residentFrameUploadReuse=302/303`，证明复用条件命中；
  但跨日系统负载使 combined transfer 不能与旧 probe 公平比较。
- 将在同一时段临时编译一个 `reuseResidentGuide=false` control，跑同一行后立即恢复
  candidate 并重建；control 源码状态不保留、不新增产品配置。
- 只比较相邻 control/candidate 的 transfer、map-service、source-neutral、attempt/success/
  fallback 和 valid pose；candidate 无明确收益则删除本优化。

相邻编译 A/B 结果与退出决定：

- control 与 candidate 均使用同一 CUDA P2 build dir、同一 GPU config、同一
  `bareEquip04_upper 301_600`、V3/no-mesh/source-neutral 口径，且均 `returnCode=0`。
- control：source-neutral `14.431s`，resident map-service `1.804s`，resident reference
  transfer `1.304645s`，`306/305/1` attempts/success/fallback，valid pose `272/300`，
  lost-recovery `28`。
- candidate：source-neutral `20.454s`，resident map-service `1.042s`，resident reference
  transfer `0.569483s`，`256/255/1` attempts/success/fallback，valid pose `222/300`，
  lost-recovery `77`，resident upload reuse `255`。
- candidate 确实减少了 guide H2D transfer，但改变了 reference/tracking 行为，导致更多
  bootstrap/lost-recovery 和更高总耗时；accepted-frame resident tensor 不能按当前条件视为
  guide tensor 的等价 device 表示。
- 触发本切片退出边界：删除 resident-guide 复用候选，不继续叠加 copy/cache 微优化；保留
  runner 双轮能力和 final timing 日志。输出保存在
  `dist/tracking-v3-cuda-resident-guide-adjacent-ab/{control,candidate}`。

相邻 A/B 口径复核：

- 删除候选并恢复 control 后，同一行再次运行得到 source-neutral `6.261s`、valid pose
  `274/300`、resident reference transfer `0.382245s`；此前 control 为 `14.431s` 和
  `1.304645s`。control 自身跨编译/时段波动超过候选预期收益，单次相邻编译 A/B 不能完成
  因果归因。
- 首个 control/candidate pose 数值分叉出现在 source `315`，初始 translation 差异接近
  浮点噪声，后续在 source `324` 被 tracking/recovery 放大；单次 candidate 的 `222` valid
  pose 不能脱离 control 自身波动直接认定为 tensor 语义回退。
- 将验证协议改为保存两个独立 runtime 快照，并在不重新编译的同一时段按
  `control/candidate/control/candidate` 运行；只有双轮 timing 均显示收益且 valid pose、
  lost-recovery 不超出 control 双轮波动，才重新考虑保留候选。

## 2026-07-21 执行项：resident guide 严格身份 contract 的双 runtime A/B

目标：

- 验证 accepted-frame device tensor 复用是否能在严格同一 immutable frame/tensor 身份下
  安全删除重复 guide H2D。
- 用独立 runtime 快照消除两次 build 之间的 GPU/系统状态漂移。

非目标：

- 不新增产品配置、环境变量、cache 类或数据集 gate。
- 不修改 CUDA kernel、threshold、subsample、tracking attempts 或 ReLOC internals。
- 不把该 focused A/B 当作 12 行效率门槛。

触碰文件：

- `src/TrackingV3/Backend/CudaTsdfSurfaceState.cpp`
- `docs/planning/progress.md`
- 生成 `dist/tracking-v3-cuda-resident-guide-binary-ab/runtime-{control,candidate}` 与运行输出。

contract：

- 仅在 frame id/timestamp、accepted pose、ordered layout、同一 `FrameHandle`、positions/
  normals/validity host data pointer 与 validity presence 全部一致时复用 integration device
  tensor；任一项不一致即走原 guide upload。
- integration 失败或 reset 后清除 resident identity，不允许消费旧 device tensor。

退出边界：

- 两个 runtime 分别固定 SHA256，连续按 control/candidate/control/candidate 完成四次运行。
- candidate 双轮均减少 resident transfer/map-service；valid pose、reference attempts、
  lost-recovery 不出现超出 control 双轮波动的回退。
- 任一条件失败则再次删除候选，并停止这一 CUDA copy 方向。

双 runtime A/B 结果：

- runtime-control：`Slam.dll` SHA256
  `9407E927EF2C327618A34F11AB1EE6C87255ADDC6270FCA1086EE1D320DEA0D7`。
- runtime-candidate：`Slam.dll` SHA256
  `E9AEBD760CA044CD56F8F6599E35AD9ADA1901A241F4E4132A924ADF5924239D`。
- 连续四次运行均 `returnCode=0`，顺序为 control1/candidate1/control2/candidate2。
- control：source-neutral `6.260s/6.360s`，valid pose `270/268`，lost-recovery
  `30/32`，resident transfer `0.399078s/0.371959s`，resident map-service
  `0.640s/0.596s`。
- candidate：source-neutral `6.003s/8.970s`，valid pose `273/225`，lost-recovery
  `27/74`，resident transfer `0.259685s/0.170508s`，resident map-service
  `0.505s/0.351s`，reuse `300/255`。
- candidate transfer 均值为 control 的 `0.558x`、map-service 为 `0.693x`，但 source-neutral
  均值为 control 的 `1.186x`，且第二轮行为明显超出 control 波动。
- 结论：即使增加 immutable `FrameHandle` 和 exact tensor identity，直接把 integration
  resident buffers 当作 guide input 仍不能保持稳定 tracking 行为。再次删除候选，并按退出
  边界停止 guide copy/cache 方向；不以 candidate1 单行收益覆盖 candidate2 回退。

## 2026-07-21 执行项：恢复 R126 normal-path coarse ownership contract

目标：

- 验证当前 HEAD 的主要速度回退是否来自 normal contiguous frame 每帧执行 legacy particle
  coarse，而不是 CUDA backend。
- 以 R126 已验证的三字段组合恢复 normal-path owner：routine frame defer coarse，保留 recovery
  coarse，并让 deferred normal path 使用 lightweight prior。

证据：

- R126 `bareEquip04_upper 301_600`：source-neutral `3.870s`、coarse `13` 次、lost-recovery
  `5`、valid pose `298/300`；当前 control 约 `6.26~6.36s`、coarse `128` 次、
  lost-recovery `30~32`、valid pose `268~270`。
- R126 `bareEquip03_upper 201_500`：source-neutral `4.154s`、coarse `18` 次、
  lost-recovery `7`、valid pose `299/300`；当前 paired baseline 为 `7.27~7.28s`、
  valid pose `263/300`。
- R126 真实 config 明确为 `deferPrimaryCoarseAlignment=true`、
  `suppressLkWhenPrimaryCoarseAlignment=false`、
  `useLightweightPriorWhenPrimaryCoarseDeferred=true`。当前字段改名后对应
  `deferPrimaryCoarseAlignment=true`、`skipLkWhenPrimaryCoarseAlignment=false`、
  `useLightweightPriorWhenPrimaryCoarseDeferred=true`。
- 这不是恢复 7 月 4 日已拒绝的 defer-only 候选；R126 的完整 12 行在后续 lifecycle/
  sampling 修复后已用该组合达到 `10/12 <=0.8x`。

非目标：

- 不改 threshold、subsample、dataset gate、ReLOC internals 或 CUDA 文件。
- focused A/B 不直接修改默认 JSON；只有当前 HEAD 双轮行为和速度均成立后才进入 12 行矩阵。

触碰文件：

- 生成 `dist/tracking-v3-cuda-deferred-coarse-ab-config/algPara.cuda-v3-r126-normal-path.json`。
- 生成 `dist/tracking-v3-cuda-deferred-coarse-focused-ab` 运行输出。
- `docs/planning/progress.md`。

退出边界：

- `bareEquip03_upper 201_500`、`bareEquip04_upper 301_600` 各按
  current/candidate/current/candidate 双轮运行。
- candidate 必须显著减少 coarse calls/coarseSec，source-neutral 双轮均改善；valid pose、
  lost-recovery 不得比 current 双轮更差。
- 失败则停止，不把三字段拆开继续试错；通过才进入完整 paired 12 行。

Focused 双轮结果：

- `bareEquip03_upper 201_500`：current source-neutral `7.999s/7.020s`，candidate
  `3.215s/3.207s`，candidate/current mean `0.428x`；coarse calls `151/154 -> 7/7`，
  valid pose `267/265 -> 298/298`，lost-recovery `32/34 -> 2/2`。
- `bareEquip04_upper 301_600`：current source-neutral `6.148s/5.972s`，candidate
  `2.984s/3.169s`，candidate/current mean `0.508x`；coarse calls `130/130 -> 10/12`，
  valid pose `271/272 -> 297/296`，lost-recovery `29/28 -> 3/4`。
- candidate 没有把 coarse 成本转移给 motion prior：03 motion prior 约
  `1.51/1.35s -> 0.28/0.27s`；04 约 `1.15/1.04s -> 0.34/0.39s`。
- 三字段 normal-path ownership contract 通过 focused 退出边界，进入完整 paired 12 行；
  尚未修改默认 JSON 或源代码默认值。

## 2026-07-21 执行项：R126 normal-path contract 的 CUDA paired matrix12

目标：

- 在当前 HEAD、CUDA/no-mesh/source-neutral 口径下验证三字段组合是否满足用户确认的
  mean `<=1.1x` 且至少 `6/12 <=0.8x`。

非目标：

- 不修改代码/default config，不因单个慢行改 threshold 或 recovery gate。
- 不把 mesh、process elapsed 或 RT outlier 混入效率 gate。

触碰文件：

- 只生成 `dist/tracking-v3-cuda-r126-normal-path-paired-matrix12`。
- `docs/planning/progress.md`。

退出边界：

- 48/48 run 成功，12 行 paired comparable，24 个 V3 session 全部 CUDA active。
- 报告 mean、aggregate、max、`<=0.8x` 行数和每行 ratio/spread。
- 达到门槛后停止效率优化，进入默认 GPU/session contract；未达到则按 owner bucket 归因，
  不继续配置拆分试错。

完整 paired matrix12 结果：

- 输出：`dist/tracking-v3-cuda-r126-normal-path-paired-matrix12`。
- 48/48 run `returnCode=0`，12/12 paired comparable；24/24 V3 session 均确认
  `compiledWithCuda=true available=true`、resident reference active、
  `deferPrimaryCoarseAlignment=true`。
- mean `0.633405x`，aggregate `0.6139999x`，max `2.955448x`，`<=0.8x`
  为 `11/12`；V3/legacy 两轮 source-neutral sum 为 `112.354s/182.987s`。
- 11 条非异常行 ratio 为 `0.319x~0.664x`。唯一慢行
  `bareEquip02_lower 000_300=2.955x` 与此前 GPU/CPU `0.93x` 归因一致，保留在公共
  tracking 回退清单，不作为 CUDA 效率 blocker。
- 用户确认的效率门槛已通过；停止 CUDA/normal-path 效率优化，不继续追更低 ratio。

## 2026-07-21 执行项：默认 GPU build/config 与 session backend contract

目标：

- 默认 CMake configure 生成 CUDA-capable build；检测到可用 GPU 时，Tracking V3 session
  全程选择 GPU resident backend。
- GPU session 启动后，integration/reference runtime 失败必须显式失败，不静默切 CPU。
- 无 CUDA 编译能力或启动时无可用设备时，才允许选择 CPU session fallback，并记录原因。
- 将已通过矩阵的 R126 normal-path 三字段组合写入默认 JSON。

非目标：

- 不新增环境变量、backend enum、第二套 config loader 或手动 DLL 复制产品流程。
- 不修改 threshold、ReLOC internals、PointImage/RangeImage ownership 或 mesh 路径。
- 不把 `bareEquip02_lower 000_300` 的公共 tracking 回退混进 backend contract。

预计触碰文件：

- `CMakeLists.txt`
- `SlamSample/algPara.json`
- `src/TrackingV3/Runtime/TrackingV3Runtime.*`
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.*`
- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.*`
- `tests/TrackingV3ContractTest.cpp`
- 必要的 `SlamSample/SlamSample.cpp` session summary（若现有日志不足）
- `docs/planning/progress.md`

退出边界：

- 先通过现有代码/contract 审计确定真实 fallback owner，再最小修改；不凭计划文件猜 owner。
- CUDA available + 默认 JSON 选择 GPU；CPU-only build 或 startup unavailable 选择 CPU。
- GPU session runtime backend failure 向上传播，不调用 CPU map/reference fallback。
- CUDA 默认 build 与显式 `SLAM_ENABLE_CUDA=OFF` build 的最小 contract/build 均通过。

## 2026-07-21 执行项：修正 resident backend capability contract

目标：

- 恢复 `TrackingResidentMapBackendSupport` 的 capability 语义：配置启用 CUDA TSDF 时，
  `acceptedFrameIntegration` 表示 backend 具备该能力，不依赖 session 启动分配是否已经完成。
- 保持默认 GPU session 的严格运行边界：设备可用性仍由 `ensureAllocated()` 与 runtime session
  选择判定，GPU session 运行中失败仍不得静默切换 CPU。

非目标：

- 不改变 backend 选择策略、CPU fallback 条件、CUDA kernel、tracking 参数或数据集行为。
- 不恢复 resident guide-buffer reuse 候选。

触碰文件：

- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp`
- `docs/planning/progress.md`

退出边界：

- `activeCudaResidentBackend.support().acceptedFrameIntegration` contract 恢复通过。
- `cpuFallbackAvailable=false` 与 resident-reference runtime failure 向上传播 contract 保持通过。
- CUDA P2 的 `TrackingV3ContractTest` 和 `SlamSample` 定向构建成功，contract executable 返回 0。

结果：

- `CudaResidentTrackingMapBackend::support()` 的 `acceptedFrameIntegration` 已恢复为
  `useCudaTsdfSurfaceState` capability；`cpuFallbackAvailable=false` 保持不变。
- `cmake --build dist/build/x64-cuda-p2 --config Release --target TrackingV3ContractTest SlamSample -- /m:1`
  成功。
- `dist/bin/Release/TrackingV3ContractTest.exe` 返回 0，既有 core contract 与新增
  resident-reference failure propagation contract 均通过。

## 2026-07-21 执行项：验证默认 CUDA build capability

目标：

- 用全新 build directory 且不传 `SLAM_ENABLE_CUDA` 参数，证明默认 configure 选择 CUDA。
- 证明生成的 `Slam.dll` 真实导入 CUDA runtime，而不是只依据 CMake 日志或文件名判断。

非目标：

- 本步骤不运行 12 组矩阵，不验证 CPU fallback，不手工复制 DLL。
- 不修改源码或 runtime 配置。

触碰文件：

- 仅生成 `dist/build/x64-cuda-default` 及共享 `dist/bin/Release` 构建产物。
- `docs/planning/progress.md`。

退出边界：

- 新 cache 为 `SLAM_ENABLE_CUDA:BOOL=ON`。
- `TrackingV3ContractTest`、`SlamSample` 构建并运行 contract 成功。
- `Slam.dll` 的 PE import/dumpbin 证据包含 `cudart64_12.dll`，记录 SHA256。

结果：

- 全新目录执行 `cmake -S . -B dist/build/x64-cuda-default -DCMAKE_BUILD_TYPE=Release`，
  未传 `SLAM_ENABLE_CUDA`；configure 检出 CUDA 12.8.61，cache 为
  `SLAM_ENABLE_CUDA:BOOL=ON`。
- `TrackingV3ContractTest` 与 `SlamSample` 构建成功，contract executable 返回 0。
- 默认 CUDA `dist/bin/Release/Slam.dll` SHA256 为
  `062F150BBE00CA2A4CDB57116BB639928A1FFEBB1AB62440369DD7D0CF292AAF`。
- Visual Studio `dumpbin /dependents` 明确列出 `cudart64_12.dll`；该产物不是 CPU DLL。
- `SlamSample/algPara.json` 与构建复制的 `dist/bin/Release/algPara.json` SHA256 均为
  `05B46EB98A1095F109368EF11819D54B6F2A33E8242E1FDC387EA369C0FDA8B8`。

## 2026-07-21 执行项：验证显式 CPU build 的 startup fallback

目标：

- 证明 `-DSLAM_ENABLE_CUDA=OFF` 仍是可构建、可运行的极端 fallback 产物。
- 默认 JSON 保持请求 CUDA；CPU-only binary 应在 session 启动时因 compiled capability 缺失
  选择 CPU，而不是要求第二份产品配置。

非目标：

- 不把 CPU 恢复为自动偏好，不允许 GPU session runtime failure 切 CPU。
- 不用 CPU 跑性能矩阵，不修改默认 JSON。

触碰文件：

- 仅生成 `dist/build/x64-cpu-explicit` 及共享 `dist/bin/Release` 构建产物。
- 生成 focused CPU smoke 输出。
- `docs/planning/progress.md`。

退出边界：

- cache 为 `SLAM_ENABLE_CUDA:BOOL=OFF`，contract/build 成功，DLL import 不含 `cudart`。
- 同一默认 JSON 的 focused V3 smoke 返回 0，日志包含 `selectedBackend=cpu` 和仅限启动阶段的
  fallback reason。

结果：

- `dist/build/x64-cpu-explicit/CMakeCache.txt` 为 `SLAM_ENABLE_CUDA:BOOL=OFF`；
  `TrackingV3ContractTest`、`SlamSample` 构建成功，contract executable 返回 0。
- CPU-only `Slam.dll` SHA256 为
  `099F7ABE754F9828DDD553528C58D551221B3776F4B2472633E5215CFDE2EABE`，
  `dumpbin /dependents` 不含 `cudart`。
- 默认 JSON focused smoke 输出：`dist/tracking-v3-default-backend-smoke/cpu-explicit`；
  run 返回 0，source-neutral `11.173s`，valid pose `293/300`。
- session 日志为 `requestedGpu=true selectedBackend=cpu startupStatus=-5 compiledWithCuda=false
  available=false allocated=false cpuFallbackAtStartup=true fallbackReason=cuda_startup_unavailable`。
  fallback 发生在 session 启动边界，未使用第二份 CPU 配置。

## 2026-07-21 执行项：验证默认 JSON 的 GPU session 选择

目标：

- 从默认 CUDA build 重新生成共享 `dist/bin/Release`，使用与 CPU smoke 相同的默认 JSON 和
  focused case，证明设备可用时默认选择 GPU resident session。
- 确认三个 resident 配置与 R126 normal-path 三字段均实际生效。

非目标：

- focused smoke 不承担性能 gate；不与 CPU smoke 比速度。
- 不通过手工 DLL 复制或环境变量选择 backend。

触碰文件：

- 重新生成 `dist/build/x64-cuda-default` 的构建产物。
- 生成 `dist/tracking-v3-default-backend-smoke/cuda-default`。
- `docs/planning/progress.md`。

退出边界：

- 重新确认 DLL hash/import 为 CUDA 产物。
- run 返回 0；日志为 `requestedGpu=true selectedBackend=cuda`、`allocated=true`、
  `cpuFallbackAtStartup=false`，resident reference active。

首次结果与根因：

- 默认 CUDA DLL 已恢复，SHA256 为
  `B2D686E34DE1B3189146368BF3FD1173FF76E4DBA313B1C88D486CC9A9368627`，
  `dumpbin` 包含 `cudart64_12.dll`，contract executable 返回 0。
- focused run 在 tracking 前以 `startupStatus=-2 reason=invalid_cuda_configuration` 返回；
  CUDA availability 已是 `compiledWithCuda=true available=true`，因此不是设备不可用。
- 默认 `SlamSample/algPara.json` 的 `gridDimX/Y/Z` 为 `0/0/0`，导致
  `checkedVoxelCapacity()` 返回 0；通过矩阵的 R126 config 为 `512/512/512`。

修复目标：

- 将默认 JSON 的 resident CUDA TSDF grid 恢复为 R126 已验证的 `512/512/512`，使默认
  GPU session 具有有效且已验证的 volume allocation contract。

修复非目标：

- 不把零维解释成 auto-sizing，不改变 `CudaTsdfSurfaceState` 默认值或分配算法。
- 不修改 CUDA kernel、tracking 参数、fallback 状态码或设备选择。

修复触碰文件：

- `SlamSample/algPara.json`
- `docs/planning/progress.md`

修复退出边界：

- 重新构建复制默认 JSON 后，同一 focused run 返回 0，并满足本节原 GPU session 日志边界。
- 若分配返回 `DeviceMemory`，只验证启动 CPU fallback；若返回其他错误，继续作为配置/实现
  错误处理，不允许静默切 CPU。

修复结果：

- 默认 JSON 的 `gridDimX/Y/Z` 已恢复为 `512/512/512`，构建流程复制后的 JSON 与源文件
  SHA256 均为 `6FC0F6BA2F8C3416D8E7B336CC5D5952BBF72D2026D14FBEFD4E57A18063A041`。
- 默认 CUDA `Slam.dll` SHA256 为
  `B03B89AF132F080E43EF3154CFC0821E9D82527406B9188C24D447F3D2EEECE9`。
- 同一 focused run 返回 0：source-neutral `3.275s`，valid pose `298/300`。
- session 日志为 `requestedGpu=true selectedBackend=cuda startupStatus=0 compiledWithCuda=true
  available=true allocated=true cpuFallbackAtStartup=false fallbackReason=none`；初始 state 为
  `gridDim=512x512x512`、allocated bytes `1073741824`。
- final state 为 integration `300/300` 成功、resident reference `299/300` 成功且
  `usedForTrackingReference=true`；默认 GPU 不是只完成分配但仍走 CPU reference。

## 2026-07-21 执行项：默认 JSON 的 CUDA paired matrix12

目标：

- 不传 `--v3-config`，用仓库默认 `SlamSample/algPara.json` 复跑相同 12 行，证明默认 GPU
  配置保留已通过的 no-mesh/source-neutral 效率门槛。
- 每行严格按 V3/legacy/V3/legacy 交替两轮，降低持续后台负载对单一 mode 的系统偏差。

非目标：

- 不暂停或恢复后台 Optuna，不将当前机器负载下单次 process elapsed 当 tracking-core 口径。
- 不导出 V3 final mesh，不因单个异常行继续效率调参。

触碰文件：

- 仅生成 `dist/tracking-v3-cuda-default-paired-matrix12`。
- `docs/planning/progress.md`。

退出边界：

- 48/48 run 成功，12/12 paired comparable，24/24 V3 session 均
  `selectedBackend=cuda` 且 resident reference active。
- 统计 source-neutral V3 / no-feed legacy 的 mean、aggregate、max、`<=0.8x` 行数与每行
  paired ratio；门槛为 mean `<=1.1x` 且至少 `6/12 <=0.8x`。
- 通过即停止 tracking-core 效率优化；mesh-enabled export 另立口径评估。

首次矩阵完整性检查：

- 24/24 V3 session 均 `selectedBackend=cuda` 且 final summary
  `usedForTrackingReference=true`。
- 48 个 summary 中 46 个成功；两个 legacy repetition 失败，不能据此宣称 12/12 双轮可比：
  `bareEquip02_lower 000_300 legacy run_1` 返回 `0xC0000005`，
  `bareEquip04_upper 201_500 legacy run_1` 在 `600.188s` timeout。
- 两条失败都不是 V3/CUDA session，且对应 legacy run_2 成功；仍必须重跑，不能用单轮值填补。

重跑策略：

- 只删除上述两个受影响 row 的生成目录，各自整行按 V3/legacy/V3/legacy 重跑；保留其余
  40 个成功 run。
- 不只补 legacy 单次，避免破坏用户指定的行内交替配对。
- 重跑后仍要求 48/48 成功与 12/12 双轮 comparable；再次失败则如实停止在环境/legacy
  稳定性 blocker，不调整 V3 或 CUDA 参数。

重跑与最终结果：

- 两个受影响 row 的首次目录保留为 `.failed-first-attempt`，原路径均按
  V3/legacy/V3/legacy 整行重跑成功；随后用 `--skip-existing` 重建完整汇总。
- 最终 `run_results.csv` 为 48/48 `returnCode=0`、0 timeout；`paired_results.csv` 为
  12/12 双轮 comparable。
- 24/24 V3 session 均 `selectedBackend=cuda`、`allocated=true`、
  `cpuFallbackAtStartup=false`，且 final summary `usedForTrackingReference=true`。
- source-neutral paired 结果：mean `0.615x`、aggregate `0.600x`、max `2.806x`、
  `<=0.8x` 为 `11/12`。通过用户门槛 mean `<=1.1x` 且至少 `6/12 <=0.8x`。
- 唯一慢行仍为 `bareEquip02_lower 000_300=2.806x`；其余 11 行
  `0.339x~0.685x`。按既定边界停止 tracking-core/CUDA 效率优化。

## 2026-07-21 执行项：独立评估 mesh-enabled export 成本

目标：

- 在默认 CUDA session 下单独运行 V3 12 行、启用 final TSDF mesh extraction/export，量化
  mesh service extraction、PCA summary、export 与总 process elapsed。
- 与刚通过的 no-mesh V3 run_1 source-neutral/process 数据按相同行配对，报告 mesh 阶段新增
  成本，不改写 tracking-core 结论。

非目标：

- 不与 legacy 做效率 gate，不将 mesh-enabled process ratio 混入 `0.615x` tracking-core 结果。
- 不优化 mesh、不修改 final-mesh input、ReLOC、tracking 参数或 CUDA backend。

触碰文件：

- 仅生成 `dist/tracking-v3-cuda-default-mesh-enabled-matrix12`。
- `docs/planning/progress.md`。

退出边界：

- 12/12 V3 run 成功且 12/12 选择 CUDA resident session。
- 汇总 mesh extract/export 分阶段 mean/sum/max，以及相对 no-mesh 同行的 process elapsed delta；
  只形成独立成本基线，不继续调参。

## 2026-07-21 文档项：CUDA/GPU 数小时执行总结与后续对话交接

目标：

- 基于已经存在的 CSV、日志、Git 状态总结本轮实际成果、时间浪费、剩余异常及已证伪方向。
- 给后续专题对话提供单一入口，避免重跑已经完成的矩阵或重新尝试失败方向。

非目标：

- 不运行任何新实验，不补跑失败行，不修改算法、配置、测试工具或生成产物。
- 不把 `bareEquip02_lower 000_300` 重新归入 CUDA 效率优化。

触碰文件：

- `docs/planning/2026-07-21-tracking-v3-cuda-gpu-execution-summary.md`
- `docs/planning/progress.md`

退出边界：

- 文档明确给出当前 CUDA/legacy 12 行原始 ratio、门槛结论、异常 owner、未解决原因、
  无效方向、dirty worktree 和后续对话硬边界。
- 只执行 `git diff --check`，不再启动 SlamSample、build 或矩阵脚本。

## 2026-07-21 提交前文档一致性修正：失败直接跳过

目标：

- 将 CUDA/default-GPU 计划中的实验失败规则更新为用户最新明确要求：记录并跳过，禁止补跑。

非目标：

- 不修改效率数值门槛，不运行实验，不修改代码。

触碰文件：

- `docs/planning/2026-07-20-tracking-v3-cuda-gpu-default-plan.md`
- `docs/planning/progress.md`

退出边界：

- 计划不再把 `12/12 comparable` 或失败补齐写成自动阻塞条件；失败时报告 incomplete 并停止，
  是否另行验证只由用户决定。

## 2026-07-21 文档项：对照 R143 与 remaining-work 评估未完成架构事项

目标：

- 在 CUDA/default-GPU 总结提交 `afdaa4fb913c50ef0b9725dc54c838fa2131d753` 之后，
  对照 `2026-07-13-tracking-v3-r143-architecture-review-for-dage.md` 和
  `2026-07-18-tracking-v3-remaining-work-breakdown.md`，以当前源码 owner 判断剩余事项。

非目标：

- 不运行实验、不修改 C++、不新增 phase 标签，不把“有接口/能 build”写成架构完成。
- 不重新打开 CUDA tracking-core 效率优化；不处理 dataset-specific tracking 异常。

触碰文件：

- `docs/planning/2026-07-21-tracking-v3-remaining-work-assessment.md`
- `docs/planning/progress.md`

退出边界：

- 文档给出已完成/部分完成/未完成矩阵、源码证据、优先级、非目标和下一对话入口。
- 只执行文档 `git diff --check`，不启动 build、SlamSample 或矩阵。

## 2026-07-21 队列项：P0-1A 删除 facade 默认组件 owner

目标：

- 先收口 production/replay lifecycle graph 的最小真实 ownership 切片：`TrackingFacade` 不再拥有第二套
  `DefaultTrackingPipelineComponents`。
- 让 metrics sink、result publisher、optimization scheduler 由同一条 session factory 安装路径注入；
  facade 只观察已安装 session services 并执行 lifecycle command side effects。
- 保留当前 pose 决策、tracking 参数、fallback policy、CUDA session contract 和 ReLOC internals。

非目标：

- 不在本切片重写 prior/aligner/validator/ReLOC 算法，不移动 `PointImage` / `RangeImage` 到 V3 core。
- 不跑 CUDA/no-mesh 矩阵、mesh 矩阵或异常行；不处理 `bareEquip02_lower 000_300`。
- 不新增产品环境变量、dataset gate、阈值试错或 speculative abstraction。

真实 owner：

- 生产事实：`TrackingV3Runtime` 仍手工构造完整 graph，`SlamSample::RunTrackingV3Smoke` 也手工构造同构 graph；
  `TrackingV3SessionFactory` 当前只安装 `BasicTrackingPipeline`。
- 本切片 owner 移动：metrics/publisher/scheduler 从 facade-owned default graph 改为 factory-installed session graph services。

删除的重复生产路径：

- 删除 `TrackingFacade` 内部默认 `DefaultTrackingPipelineComponents` 成员及公开 accessor，避免 facade 自带第二套默认 graph。

触碰文件：

- `src/TrackingV3/TrackingFacade.*`
- `src/TrackingV3/Runtime/TrackingV3SessionFactory.*`
- `src/TrackingV3/Runtime/TrackingV3Runtime.*`
- `SlamSample/SlamSample.cpp`
- 相关 contract 测试
- `docs/planning/progress.md`

退出边界：

- production 和 replay 仍通过同一 `TrackingV3SessionFactory::createAndInstall()` 安装 pipeline 与 session services。
- `finish/stop/publishFrameSourceSummary/setOptimizationMode/snapshotSummary` 不再读取 facade-owned default components。
- 相关 lifecycle/runtime/component contracts 通过，且默认 Release `SlamSample` build 通过。

结果：

- `TrackingFacade` 已删除 `DefaultTrackingPipelineComponents` 成员和 accessor；facade 不再自带第二套
  metrics/publisher/scheduler graph。
- `TrackingV3SessionFactory::createAndInstall()` 现在同时安装 pipeline 与 session services。
- `TrackingV3Runtime` 和 `SlamSample::RunTrackingV3Smoke` 分别拥有自己的 session services，并通过同一
  factory 注入；SlamSample 的 diagnostic tee 只作为 replay diagnostic sink。
- tests/contract runner 已改为显式安装 services，避免继续依赖 facade 默认 graph。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
  -> 工具 124s 超时，无编译错误输出；无残留 MSBuild/CL/link 进程。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `git diff --check` -> 通过，仅既有 CRLF 提示。

未完成项：

- production/replay 算法对象完整构造仍分别在 `TrackingV3Runtime` 与 `SlamSample`；下一切片继续收口。

## 2026-07-21 队列项：P0-1B lifecycle input/drain/flush/cancel effect

目标：

- 让 `Start/Pause/Finish/Stop` 不只是 `ScanLifecycleStateMachine` 状态记录，而是驱动
  `TrackingSession` 的真实 input gate、drain、flush 和 cancel effect。
- `TrackingSession/runtime` 成为扫描 lifecycle effect owner；`SlamInterface` 继续只是 public API shell。

非目标：

- 不改变 pose 决策、tracking threshold、fallback policy、CUDA session contract 或 ReLOC internals。
- 不新增后台 worker、产品环境变量、dataset gate 或异步队列抽象；当前 V3 输入仍是同步处理。
- 不跑数据矩阵；只跑 contract/build。

真实 owner：

- `TrackingFacade` 负责 command 路由；`TrackingSession` 保存 input acceptance 与 lifecycle effect 计数。
- `TrackingV3Runtime` 通过 facade/session 状态拒绝后续 frame input，不再只依赖 state machine 文本状态。

删除的重复生产路径：

- 删除 “Finish 后 state 回到 Running 就继续接收输入” 的隐式第二状态语义；Start 才重新打开输入。

触碰文件：

- `src/TrackingV3/TrackingSession.*`
- `src/TrackingV3/TrackingFacade.*`
- `src/TrackingV3/Runtime/TrackingV3Runtime.cpp`
- lifecycle/runtime contract tests
- `docs/planning/progress.md`

退出边界：

- `Start` 打开 input；`Pause` 关闭 input；`Finish` 关闭 input 并记录 drain/flush/timeout effect；
  `Stop` 关闭 input 并记录 cancel effect。
- `processFrame` 和 `TrackingV3Runtime::canAcceptFrameInput()` 都消费同一 session input gate。
- `TrackingV3ContractTest` executable 与默认 Release `SlamSample` build 通过。

结果：

- `TrackingSession` 已持有 input gate 与 lifecycle effect 计数；`TrackingFacade` 的 command 路由会驱动
  `openInput/pauseInput/finishInput/cancelInput`。
- `TrackingV3Runtime` 的输入入口已改为消费 facade/session 统一 gate；Finish 后即使 lifecycle 文本状态仍为
  Running，也不会继续接受 frame input。
- contract 覆盖了 Start 重开输入、Pause 关闭输入、Finish drain/flush/timeout、Stop cancel，以及
  source-driven runtime summary 暴露 cancel count。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。

## 2026-07-21 队列项：P0-1C production/replay component graph owner

目标：

- 将 maps、CUDA backend、reference service、prior、aligner、validator、ReLOC、metrics/publisher/scheduler
  的 production/replay algorithm component graph 统一到一个 shared graph owner。
- `TrackingV3Runtime` 和 `SlamSample::RunTrackingV3Smoke` 只请求安装同一个 graph，不再分别 new 同一批
  算法对象。

非目标：

- 不改 pose 决策、算法阈值、fallback policy、CUDA session contract 或 ReLOC internals。
- 不把 replay 改成下游项目验证，不跑 CUDA/mesh 矩阵，不新增产品环境变量或 dataset gate。
- 不隐藏 replay 诊断；SlamSample 仍可读取 graph-owned summaries 做日志输出。

真实 owner：

- `TrackingV3SessionFactory` 旁的 component graph 成为 immutable algorithm/service graph owner。
- `TrackingV3Runtime` 和 replay harness 只持有 graph，并通过 `TrackingV3SessionFactory::createAndInstall()`
  安装 graph refs 到 session/facade。

删除的重复生产路径：

- 删除 `SlamSample::RunTrackingV3Smoke` 中手工装配 point map / octree maps / CUDA backend /
  reference service / prior / aligner / validator / ReLOC / service sink 的 replay-only graph。
- 删除 `TrackingV3Runtime` 自己持有并构造同一套 algorithm objects 的 production-only graph。

触碰文件：

- `src/TrackingV3/Runtime/TrackingV3ComponentGraph.*`
- `src/TrackingV3/Runtime/TrackingV3Runtime.*`
- `src/TrackingV3/Runtime/TrackingV3SessionFactory.*`
- `SlamSample/SlamSample.cpp`
- `CMakeLists.txt`
- `docs/planning/progress.md`

退出边界：

- production/replay 均通过同一个 graph owner + `TrackingV3SessionFactory::createAndInstall()` 完成装配。
- SlamSample 只提供 replay source、diagnostic metrics tee、output policy 和日志读取，不再直接构造算法对象。
- 默认 Release `SlamSample` build 与 `TrackingV3ContractTest.exe` 通过。

结果：

- 新增 `TrackingV3ComponentGraph`，集中持有 point map、octree maps、CUDA resident backend、tracking reference
  service、reference provider、pose provider、motion prior、aligner、validator、ReLOC、pipeline service refs。
- `TrackingV3Runtime` 改为持有 `TrackingV3ComponentGraph`，并通过 `componentGraph.install()` 安装到
  `TrackingV3SessionFactory`；旧的 runtime-local MakeReference/MakePrior/MakeAligner helper 已删除。
- `SlamSample::RunTrackingV3Smoke` 改为通过 `TrackingV3ComponentGraph` 构造 replay graph；replay 只保留
  source、diagnostic metrics tee、output policy 和日志读取。
- Contract target 的 source/link 边界补齐到真实 graph 依赖，包含 ReLOC adapter/source、VTK、Log/spdlog。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

## 2026-07-21 队列项：P0-1D SlamInterface V3 dual-state owner cleanup

目标：

- 让 V3 public API shell 不再写 `_isRunning`，消除 `_isRunning` 与 V3 runtime/session lifecycle 的双状态 owner。
- 保留 legacy backend 对 `_isRunning` 的原有语义。

非目标：

- 不改 V3 pose 决策、输入处理、Finish/Stop effect 或 legacy lifecycle 行为。
- 不新增 public API 状态查询或环境变量。

真实 owner：

- V3 lifecycle truth 由 `TrackingV3Runtime` / `TrackingFacade` / `TrackingSession` 持有。
- `SlamInterface` 在 V3 分支只负责 public API 调度、common parameter 生命周期和回调桥接。

删除的重复生产路径：

- 删除 V3 Init/LoadTsdfVolume 分支对 `_isRunning` 的写入；legacy path 继续使用 `_isRunning`。

触碰文件：

- `src/Interface/SlamInterface.cpp`
- `docs/planning/progress.md`

退出边界：

- `rg "_isRunning" src/Interface/SlamInterface.cpp` 中 V3 分支不再写 `_isRunning`。
- `SlamSample` build 与 `TrackingV3ContractTest.exe` 仍通过。

结果：

- 删除 `SlamInterface::Init()` V3 分支对 `_isRunning` 的写入，V3 初始化后运行状态不再由
  public API shell 镜像保存。
- 删除 `SlamInterface::LoadTsdfVolume()` V3 分支对 `_isRunning` 的写入；V3 load/save 后续仍
  通过 `TrackingV3Runtime` 判断真实 runtime/session 状态。
- legacy path 的 `_isRunning` 读写保持不变，避免改变 legacy public API 语义。

验证：

- `rg -n "_isRunning|_trackingV3Runtime|TrackingV3" src\Interface\SlamInterface.cpp`
  -> V3 分支不再写 `_isRunning`，剩余 `_isRunning` 读写属于 legacy 分支。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。

## 2026-07-21 队列项：P0-2A FrameStorage owns tensor descriptors for immutable handles

目标：

- 让 `FrameHandle` 不再只是 `SurfaceFrameDescriptor + payloadOwner` token，而是同时持有当前帧的 `SurfaceStorage` tensor descriptors。
- 为后续删除 `AcceptedFrameStore` 中 `RetainedSurfaceFrame + FrameHandle` 双保存建立真实 owner 基础。
- 先迁移 production runtime/replay 的 V3-owned SurfaceTensor 输入，让 handle 本身可重建可消费的 `SurfaceFrame`。

非目标：

- 不删除所有 `RetainedSurfaceFrame` 调用，不重写 prior/map/mode state，不改 pose 决策或 fallback policy。
- 不改 ReLOC internals，不把 `PointImage` / `RangeImage` 放入 V3 core。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `FrameStorage` 是 immutable frame payload lifetime owner，同时保存 tensor descriptor storage。
- `SurfaceFrame` 是 handle-backed view；从 `FrameHandle` 构造时应恢复 descriptor 与 tensor storage。

删除的重复生产路径：

- 删除 production/replay V3 输入中“payload owner 在 handle，tensor descriptors 只在临时 SurfaceFrame copy”这条分裂路径。
- 本切片不删除 `RetainedSurfaceFrame` 类型本身；只先让其未来可以退化为 handle alias。

触碰文件：

- `src/TrackingV3/Surface/FrameStorage.*`
- `src/TrackingV3/Surface/SurfaceFrame.*`
- `src/TrackingV3/Runtime/TrackingV3Runtime.cpp`
- `SlamSample/SlamSample.cpp`
- focused frame-storage/contract tests as needed
- `docs/planning/progress.md`

退出边界：

- runtime 与 SlamSample 构造的 V3 `SurfaceFrame` 在 tensor 写入后 capture immutable `FrameHandle`，且从 handle 重构的 frame 保留 tensors。
- 现有 `retainSurfaceFrame()` 继续无深拷贝，只复用 handle。
- 最小 contract/build 通过：优先 `TrackingV3ContractTest` 与 Release `SlamSample` build；不跑数据矩阵。

结果：

- `FrameStorage` 现在保存 `SurfaceFrameDescriptor + payloadOwner + SurfaceStorage`，`FrameHandle` 可携带 tensor descriptors，而不只是 payload lifetime token。
- `SurfaceFrame(FrameHandle)` 会恢复 descriptor 与 tensor storage；`SurfaceFrame(descriptor, payload)` 不再提前生成空-storage handle。
- 新增 `SurfaceFrame::captureStorage(payloadOwner)`，要求 tensor storage 已绑定后才能生成 immutable handle。
- production `TrackingV3Runtime::BuildTrackingV3Frame()` 与 replay `SlamSample::BuildTrackingV3SmokeSurfaceFrame()` 均在 SurfaceTensor 全部绑定后 capture handle。
- `retainSurfaceFrame()` 收紧为必须有 payload owner 且 handle 内 storage 非空，旧的“payload handle + 临时 frame storage”路径不能再通过 retained-frame gate。
- focused contracts/test helpers 同步 capture owned frames，新增 `FrameStorage` handle-backed frame 可恢复 tensor 的断言。

验证：

- `git diff --check` -> 通过，仅 CRLF 提示。

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。

未完成项：

- `AcceptedFrameStore` 仍保留 `RetainedSurfaceFrame + FrameHandle` 双字段，后续 P0-2B 可在本切片基础上把 record 收成单一 handle-backed frame owner。
- `retainSurfaceFrame()` 调用点仍存在于 prior/map/transaction/post-commit；本切片只移走空-storage handle 路径，没有声明 P0-2 全部完成。

## 2026-07-21 队列项：P0-2B AcceptedFrameStore single handle-backed frame owner

目标：

- 删除 `AcceptedFrameStore` 中 `RetainedSurfaceFrame + FrameHandle` 双字段，让 accepted-store record 只保存一个 handle-backed `SurfaceFrame`。
- 让 transaction/store/projection/replay 都从 record.frame.handle() 取得 immutable frame identity。
- 把 `retainSurfaceFrame()` 从 accepted-store prepare/record 路径移走；需要 RetainedSurfaceFrame 的 mode/prior 边界只在 post-commit 临时转换。

非目标：

- 不删除 `RetainedSurfaceFrame` 类型，不迁移 `TrackingModeStateMachine`、motion prior 内部 retained-frame 状态。
- 不改 pose 决策、projection 顺序、fallback policy、threshold、ReLOC internals 或 CUDA contract。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `AcceptedFrameStore` 的 accepted frame truth 是 `AcceptedFrameRecord::frame`，该 `SurfaceFrame` 必须有 captured immutable `FrameHandle`。
- `FrameHandle` 仍由 `FrameStorage` 持有 descriptor、payload owner 和 tensor descriptors。

删除的重复生产路径：

- 删除 store record 同时保存 `RetainedSurfaceFrame frame` 和 `FrameHandle frameHandle` 的重复 accepted-frame owner。
- 删除 transaction 提交前为 store 专门 `retainSurfaceFrame(request.frame)` 的路径；store 直接消费已 capture 的 input frame。

触碰文件：

- `src/TrackingV3/Commit/AcceptedFrameStore.*`
- `src/TrackingV3/Commit/AcceptedFrameProjections.cpp`
- `src/TrackingV3/Commit/AcceptedFrameMapProjections.cpp`
- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.cpp`
- `src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.cpp`
- focused accepted-frame/projection contracts
- `docs/planning/progress.md`

退出边界：

- `rg "RetainedSurfaceFrame frame|frameHandle" src/TrackingV3/Commit/AcceptedFrameStore.*` 不再命中 store 双字段。
- `AcceptedFrameStore::prepare()` 拒绝没有 captured handle/storage 的 frame。
- `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

执行中：

- 当前代码 owner 已移到 `AcceptedFrameRecord::frame`，但 focused tests 仍把 `RetainedSurfaceFrame`
  直接赋给 draft，导致 `TrackingV3ContractTest` 编译失败。
- 下一步只修正 tests 的旧调用面，让 draft 使用 `RetainedSurfaceFrame::frame`
  这个 handle-backed `SurfaceFrame`；不回退 store 的 owner 迁移，不重新引入 `frameHandle`。

结果：

- `AcceptedFrameStore` record/draft 已收成单一 `SurfaceFrame` owner，store 不再保存
  `RetainedSurfaceFrame frame + FrameHandle frameHandle` 双字段。
- `AcceptedFrameStore::prepare()` 现在要求 draft frame 已 capture immutable handle、payload owner 与非空 tensor storage。
- transaction 提交前不再为 store 专门 `retainSurfaceFrame(request.frame)`；projection/replay 从
  `record.frame.handle()` 读取 immutable identity。
- 仍需要 retained-frame 的 mode/prior 边界只在 post-commit/replay 临时构造，不再作为 accepted-store
  持久 owner。

验证：

- `rg -n "RetainedSurfaceFrame frame|frameHandle" src\TrackingV3\Commit tests\TrackingV3AcceptedFrameStoreContract.cpp tests\TrackingV3ProjectionContract.cpp`
  -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
  -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- `RetainedSurfaceFrame` 仍存在于 tracking mode / motion prior / reference-map 边界；下一步只处理能删除真实重复 owner
  的边界，不做 helper 拆分或类改名。

## 2026-07-21 队列项：P0-2C remove RetainedSurfaceFrame wrapper owner

目标：

- 删除 `RetainedSurfaceFrame` 作为第二层 frame owner，让 mode state、motion prior、pose provider 与 deferred map queue
  都直接持有 handle-backed `SurfaceFrame`。
- 删除 `retainSurfaceFrame()` 生产路径；持久化前统一检查 `SurfaceFrame::handle()` 是否带 payload owner 与 storage。
- 让 `FrameStorage + SurfaceFrame` 成为 immutable frame lifetime 的唯一 V3 core owner。

非目标：

- 不改 pose 决策、LK/particle fallback、tracking threshold、fusion eligibility、ReLOC internals 或 CUDA session contract。
- 不引入 PointImage/RangeImage 到 V3 core，不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。
- 不做 helper 拆分、文件搬迁或类改名；本切片必须删除旧 owner 包装路径。

真实 owner：

- `SurfaceFrame` copy 持有 `FrameHandle`，`FrameHandle` 持有 `FrameStorage` 内的 descriptor、payload owner 与 tensor descriptors。
- `TrackingModeStateMachine`、`SequentialSurfacePoseProvider`、`TrackingFusionSurfaceMap` 的跨帧保存均应直接保存 `SurfaceFrame`。

删除的重复生产路径：

- 删除 `RetainedSurfaceFrame{SurfaceFrame frame, FrameHandle storage}` 包装类型和 `retainSurfaceFrame()` helper。
- 删除 mode/prior/provider/map 为了延长 frame lifetime 而构造 wrapper 的重复路径。

触碰文件：

- `src/TrackingV3/Surface/RetainedSurfaceFrame.*`
- `src/TrackingV3/Workflow/TrackingModeStateMachine.*`
- `src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.*`
- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.cpp`
- `src/TrackingV3/Prior/*MotionPriorEstimator*`
- `src/TrackingV3/Pose/*SurfacePoseProvider*`
- `src/TrackingV3/Map/TrackingFusionSurfaceMap.*`
- focused contracts / `CMakeLists.txt`
- `docs/planning/progress.md`

退出边界：

- `rg -n "RetainedSurfaceFrame|retainSurfaceFrame" src\TrackingV3 tests CMakeLists.txt`
  不再命中。
- `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- 删除 `RetainedSurfaceFrame` 类型与 `retainSurfaceFrame()` helper；`CMakeLists.txt` 不再编译旧 wrapper 源文件。
- `TrackingModeStateMachine` 的 accepted / pending recovery / reference anchor 跨帧状态直接保存 `SurfaceFrame`。
- `MotionPriorEstimator`、`SurfacePoseProvider`、`SequentialSurfacePoseProvider`、`Diagnostic/SequentialMotionPriorEstimator` 只接受 `SurfaceFrame` accepted 通知，删除 retained-frame 重载。
- `SequentialSurfacePoseProvider` 的 previous / tracking-only previous frame 直接保存 captured `SurfaceFrame`，用 captured handle/storage gate 替代 wrapper 生产。
- `AcceptedFramePostCommitWorkflow` replay/advance 直接推进 `record.frame` 或 stored `SurfaceFrame`，不再临时构造 wrapper。
- `TrackingFusionSurfaceMap` async/deferred fusion queue 直接保存 `SurfaceFrame`，不再保存 `RetainedSurfaceFrame`。
- accepted-store/projection contracts 改为 make/copy captured `SurfaceFrame`，并断言 handle payload owner 与 storage 非空。

验证：

- `rg -n "RetainedSurfaceFrame|retainSurfaceFrame" src\TrackingV3 tests CMakeLists.txt` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- P0-2 immutable frame ownership 的核心重复 owner 已删除；后续可继续检查是否还有 frame payload lifetime 依赖裸输入 source 或 map/projection 旁路，但不能重新引入 wrapper。

## 2026-07-21 队列项：P0-3A accepted ordinal comes from AcceptedFrameStore

目标：

- 删除 `TrackingModeStateMachine::acceptedFrameCount` 作为 accepted history/ordinal owner。
- production pipeline 的 accepted ordinal、rejected summary context、primary-coarse accepted-count buckets 改为读取 `AcceptedFrameStore::summary().committedOrdinal`。
- 保留 mode state 对 pose/recovery branch 的暂存职责，但不再让它维护 accepted history count。

非目标：

- 不迁移 pose/frame/reference-anchor 事实，不改 pending recovery 决策、ReLOC、fallback policy、threshold 或 CUDA contract。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。
- 不用 build 通过冒充完成；必须删除一个真实平行 owner 字段。

真实 owner：

- `AcceptedFrameStore` 的 `committedOrdinal` 是 accepted-frame ordinal/history size 的唯一 production owner。
- `TrackingModeStateMachine` 只保留 workflow branch state，不再统计 accepted history。

删除的重复生产路径：

- 删除 `TrackingWorkflowState::acceptedFrameCount` 和 `TrackingModeStateMachine::recordAcceptedFrame()` 计数路径。
- 删除 `BasicTrackingPipeline` 从 `modeState_.state().acceptedFrameCount` 读取 rejected/accepted summary ordinal 的路径。

触碰文件：

- `src/TrackingV3/Pipeline/BasicTrackingPipeline.*`
- `src/TrackingV3/Workflow/TrackingModeStateMachine.*`
- `src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.cpp`
- `tests/TrackingV3WorkflowContract.cpp` and focused pipeline contracts if needed
- `docs/planning/progress.md`

退出边界：

- `rg -n "acceptedFrameCount|recordAcceptedFrame" src\TrackingV3 tests` 不再命中 mode-state owner；运行时 ordinal 读取来自 commit coordinator/store。
- `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- 删除 `TrackingWorkflowState::acceptedFrameCount` 与 `TrackingModeStateMachine::recordAcceptedFrame()`；mode state 不再维护 accepted history count。
- `BasicTrackingPipeline` 保存 `AcceptedFrameCommitCoordinator*`，通过 `coordinator.store().summary().committedOrdinal` 读取 accepted ordinal。
- rejected summary context、accepted transaction bucket、final summary accepted ordinal 均改为 `acceptedFrameOrdinalBeforeFrame()`，不再读 mode state count。
- `AcceptedFrameTransactionWorkflow` 入参命名从 `acceptedFrameCountBeforeCommit` 改为 `acceptedFrameOrdinalBeforeCommit`，语义对齐 committed ordinal。
- post-commit workflow 不再调用 `modeState_.recordAcceptedFrame()`；accepted-frame 计数 truth 只来自 store。

验证：

- `rg -n "acceptedFrameCount|recordAcceptedFrame" src\TrackingV3\Workflow\TrackingModeStateMachine.h src\TrackingV3\Workflow\TrackingModeStateMachine.cpp src\TrackingV3\Pipeline\BasicTrackingPipeline.h src\TrackingV3\Pipeline\BasicTrackingPipeline.cpp src\TrackingV3\Workflow\AcceptedFrameTransactionWorkflow.h src\TrackingV3\Workflow\AcceptedFrameTransactionWorkflow.cpp tests\TrackingV3WorkflowContract.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- mode state 仍保存 accepted/pending pose/frame/reference-anchor；下一步应继续把这些 facts 改成 store snapshot/cursor 消费，而不是平行 history。

## 2026-07-21 队列项：P0-3B post-commit mode facts come from AcceptedFrameRecord

目标：

- `AcceptedFramePostCommitWorkflow::advanceAcceptedState()` 推进 accepted / pending recovery state 时，优先使用已提交的 `AcceptedFrameRecord`。
- 删除 post-commit 从 transient request/decision 重新拼 accepted frameId、pose、decision/frame 的平行事实路径。
- 让 mode state 的当前 accepted snapshot 至少在 committed path 上成为 store record 的派生 view。

非目标：

- 不删除 mode state accepted/pending 字段本身，不改 AttemptPlanner/AttemptExecutor 的 pose 决策读取方式。
- 不改 pending recovery policy、ReLOC、fallback、threshold、CUDA contract 或 lifecycle。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `AcceptedFrameRecord` 是 committed accepted frame/pose/decision/frameId 的 owner。
- `TrackingModeStateMachine` 保存的 accepted/pending facts 是 post-commit view，不再由 request 另行生产。

删除的重复生产路径：

- 删除 `advanceAcceptedState()` 中用 `request.frame.frameId()` / `request.decision.pose` / `request.frame` 组装 committed accepted state 的路径。
- transaction workflow 将 committed store record 显式交给 post-commit workflow。

触碰文件：

- `src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.*`
- `src/TrackingV3/Workflow/AcceptedFrameTransactionWorkflow.cpp`
- focused workflow/pipeline contracts if needed
- `docs/planning/progress.md`

退出边界：

- committed accepted/pending state 的 frameId/pose/frame source 来自 `AcceptedFrameRecord`。
- `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `AcceptedFrameStateAdvanceRequest` 新增 `committedRecord`，transaction workflow 在 commit 成功后把 `AcceptedFrameRecord` 显式交给 post-commit workflow。
- `advanceAcceptedState()` 现在用 committed record 派生 `stateFrame/statePose/stateDecision/stateFrameId`，accepted 与 pending recovery view 不再从 transient request/decision 重新拼 committed facts。
- motion prior notify 在 committed path 上使用 committed record 的 frame/pose；只有无 committed record 的兼容路径才回退 request frame。
- replay path 已经从 `AcceptedFrameRecord` 推进 mode state，本切片使普通 commit path 与 replay path 对齐。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- `TrackingModeStateMachine` 仍保存 accepted/reference-anchor/pending 的派生 view；下一步应继续让 reference/recovery/output 直接消费 committed store snapshot/cursor，缩小 mode state 的事实面。

## 2026-07-21 队列项：P0-3C reference request uses committed AcceptedFrameRecord

目标：

- `TrackingReferenceRequestFactory` 生成 last-accepted reference context 时，优先消费 `AcceptedFrameStore::lastCommitted()` 派生的 `AcceptedFrameRecord`。
- 让 TsdfRaycast 和非 anchor fallback 的 last accepted frame/pose/frameId 来自 committed store snapshot，而不是 mode-state accepted cache。
- 保持 projective reference anchor 逻辑不变，因为 anchor promotion 仍是本轮未迁移的 workflow policy。

非目标：

- 不删除 `TrackingModeStateMachine::accepted/referenceAnchor` 字段，不改变 reference source 选择、rescue policy、pose 决策或 thresholds。
- 不改 ReLOC internals、CUDA contract、lifecycle，不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `AcceptedFrameRecord` 是 last accepted pose/frame/frameId 的 store owner。
- `TrackingReferenceRequestFactory` 的 accepted fallback 是 store snapshot view；`referenceAnchor` 暂时仍是 mode-state policy view。

删除的重复生产路径：

- 删除 reference request 在 TsdfRaycast/fallback path 只读 `workflow.accepted` 的平行 accepted-fact 路径。

触碰文件：

- `src/TrackingV3/Workflow/TrackingReferenceRequestFactory.*`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- `tests/TrackingV3WorkflowContract.cpp`
- `docs/planning/progress.md`

退出边界：

- reference request context 可携带 committed accepted record；factory 对 last accepted 优先使用 record。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `TrackingReferenceRequestContext` 新增 `lastCommittedAcceptedRecord`。
- `BasicTrackingPipeline` 在构造 reference context 前读取 `AcceptedFrameStore::lastCommitted()`，把 committed record 交给 reference factory。
- `TrackingReferenceRequestFactory` 对 TsdfRaycast 和非 anchor fallback 的 last accepted pose/frame/frameId 优先使用 committed `AcceptedFrameRecord`。
- projective reference anchor path 保持原 mode-state anchor policy，不改变 reference source 选择。
- workflow contract 增加断言：TsdfRaycast last accepted 来自 committed record，projective anchor 仍来自 anchor。

验证：

- `rg -n "lastCommittedAcceptedRecord|setLastAcceptedFromRecord|lastCommitted\(\)" src\TrackingV3\Workflow\TrackingReferenceRequestFactory.h src\TrackingV3\Workflow\TrackingReferenceRequestFactory.cpp src\TrackingV3\Pipeline\BasicTrackingPipeline.cpp tests\TrackingV3WorkflowContract.cpp` -> 命中预期 context/factory/pipeline/test。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- ReLOC/recovery attempt 仍直接读 `modeState.state().accepted`；下一步优先让 recovery trigger/request 消费 committed store record，继续缩小 mode-state accepted 事实面。

## 2026-07-21 队列项：P0-3D ReLOC request uses committed AcceptedFrameRecord

目标：

- ReLOC trigger episode anchor 与 `ReLOCRequest.lastAcceptedPose` 优先消费 committed `AcceptedFrameRecord`。
- 删除 ReLOC workflow 在 request 构造处直接读取 `modeState.state().accepted` 作为 accepted owner 的路径。
- 保持 ReLOC adapter internals 冻结，只改 workflow request facts 来源。

非目标：

- 不改 ReLOC candidate selection、accept/reject policy、failure thresholds、fallback policy、pose 决策或 CUDA contract。
- 不删除 mode-state feature failure counters；本切片只移动 accepted facts source。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `AcceptedFrameRecord` 是 last accepted pose/frameId 的 owner。
- `ReLOCRecoveryWorkflow` 只用 mode state 维护 feature-reloc episode counters，不再用它作为 last accepted pose owner。

删除的重复生产路径：

- 删除 ReLOC request 的 last-accepted pose/frameId 只从 `modeState.state().accepted` 读取的路径。

触碰文件：

- `src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.*`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- focused contracts if compile requires updates
- `docs/planning/progress.md`

退出边界：

- ReLOC context 可携带 committed accepted record；workflow request 优先使用 record。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `ReLOCRecoveryWorkflowContext` 携带 `lastCommittedAcceptedRecord`；`BasicTrackingPipeline` 在触发 ReLOC 前从 `AcceptedFrameStore::lastCommitted()` 取 committed snapshot。
- ReLOC request 的 feature-reloc episode anchor、`lastAcceptedPose` 和 `lastAcceptedPoseValid` 优先来自 committed `AcceptedFrameRecord`；mode state 只保留 episode counter / fallback view。
- 删除 ReLOC request 构造处只从 `modeState.state().accepted` 读取 last-accepted pose/frameId 的 production 路径。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- `AttemptExecutor` / recovery transition 仍有 accepted facts 从 workflow/mode snapshot 进入 per-attempt 上下文；下一步迁移这些 accepted reads 到 committed store snapshot。

## 2026-07-22 队列项：P0-3E attempt/recovery accepted facts consume committed snapshot

目标：

- `AttemptExecutor` 的 coarse/fine/validation last-accepted facts 改为消费 committed-store snapshot 派生的 `TrackingAcceptedState`。
- `RecoveryAttemptWorkflow` 的 eligibility / selector continuity / retry reference source 使用同一 committed accepted view。
- 删除 attempt/recovery workflow 直接把 `context.workflow.accepted` 当 accepted truth 的生产路径；mode state 仍只作为尚未迁移处的 fallback view。

非目标：

- 不改 candidate selection policy、pose validator threshold、fallback policy、ReLOC internals、CUDA contract 或 reference-anchor policy。
- 不删除 mode-state pending recovery / reference anchor；不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `AcceptedFrameStore::lastCommitted()` / `AcceptedFrameRecord` 是 attempt/recovery last accepted frameId/pose/frame owner。
- `AttemptExecutionContext` 和 `RecoveryAttemptWorkflowContext` 只接收 committed snapshot view，不再从 workflow mode cache 取 accepted facts。

删除的重复生产路径：

- 删除 `AttemptExecutor` coarse request、alignment request、validation input、prior-hypothesis selector 对 `context.workflow.accepted` 的直接 accepted-truth 读取。
- 删除 `RecoveryAttemptWorkflow` eligibility/selector/retry source 对 `context.workflow.accepted` 的直接 accepted-truth 读取。

触碰文件：

- `src/TrackingV3/Workflow/AttemptExecutor.*`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.*`
- `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.*`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- focused contracts if compile requires updates
- `docs/planning/progress.md`

退出边界：

- Attempt/recovery workflow 的 last-accepted pose/frame/frameId reads 统一来自 committed accepted view。
- `rg -n "context\.workflow\.accepted|workflow\.accepted" src\TrackingV3\Workflow\AttemptExecutor.cpp src\TrackingV3\Workflow\RecoveryAttemptWorkflow.cpp` 不再命中 accepted truth path。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `BasicTrackingPipeline` 在每帧开始从 `AcceptedFrameStore::lastCommitted()` 生成 committed `TrackingAcceptedState` view；无 store record 时仅回退现有 mode snapshot 兼容测试/首帧。
- `AttemptExecutionContext`、`TrackingAttemptOrchestrationInput`、`InitialAttemptWorkflowContext` 和 `RecoveryAttemptWorkflowContext` 显式携带 accepted view；coarse request、alignment request、validation input、selector continuity 和 recovery eligibility 不再直接消费 `workflow.accepted`。
- pending-recovery confirmation 保留 provisional branch view 作为本次 attempt 的 recovery view，避免把 pending policy 错当 committed accepted truth；普通 attempt/recovery retry 使用 committed store view。
- `RecoveryAttemptWorkflow` 的 particle/TSDF retry eligibility、selector prefers 和 retry reference source 都改为 context accepted view。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 首次通过；中途一次 contract exe 暴露 pending-recovery confirmation 误用 committed view，已改为显式 per-attempt accepted view 后通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `rg -n "context\.workflow\.accepted|workflow\.accepted" src\TrackingV3\Workflow\AttemptExecutor.cpp src\TrackingV3\Workflow\RecoveryAttemptWorkflow.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- `TrackingModeStateMachine` 仍保存 accepted/pending/reference-anchor view；下一步可继续把 publication/rejected context 和 recovery transition 的 accepted facts 向 store view 收口，但 pending-recovery policy 仍需保留 branch view。

## 2026-07-22 队列项：P0-3F reference/ReLOC fallback accepted view

目标：

- `TrackingReferenceRequestFactory` 在没有 committed record 或 projective anchor 时，fallback 到显式 committed accepted view，而不是 `workflow.accepted`。
- `ReLOCRecoveryWorkflow` 的 feature-reloc anchor 和 request last-accepted fallback 使用显式 accepted view，而不是 `modeState.state().accepted`。
- 继续缩小 mode state accepted 作为 production truth 的读面。

非目标：

- 不改 projective reference anchor policy、pending-recovery branch view、ReLOC internals、reloc trigger threshold、pose/fallback policy 或 CUDA contract。
- 不删除 mode-state accepted/pending/reference-anchor 字段；不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `AcceptedFrameStore::lastCommitted()` / committed accepted view 是 reference/ReLOC fallback last-accepted facts owner。
- `TrackingModeStateMachine` 仍只保留 mode/pending/anchor policy view，不再作为 reference/ReLOC fallback accepted truth。

删除的重复生产路径：

- 删除 `TrackingReferenceRequestFactory` fallback path 对 `workflow.accepted` 的直接读取。
- 删除 `ReLOCRecoveryWorkflow` fallback path 对 `modeState.state().accepted` 的直接读取。

触碰文件：

- `src/TrackingV3/Workflow/TrackingReferenceRequestFactory.*`
- `src/TrackingV3/Workflow/ReLOCRecoveryWorkflow.*`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- focused contracts if compile requires updates
- `docs/planning/progress.md`

退出边界：

- `rg -n "workflow\.accepted" src\TrackingV3\Workflow\TrackingReferenceRequestFactory.cpp` 无 fallback 命中；`rg -n "modeState\.state\(\)\.accepted" src\TrackingV3\Workflow\ReLOCRecoveryWorkflow.cpp` 无命中。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `TrackingReferenceRequestContext` 新增 explicit accepted view；`BasicTrackingPipeline` 用 committed store view 填充，pending confirmation reference 由 `InitialAttemptWorkflow::buildReference()` 显式传入 provisional branch view。
- `TrackingReferenceRequestFactory` 的 TsdfRaycast / non-anchor fallback 不再读取 `workflow.accepted`；有 committed record 用 record，否则用 context accepted view；projective anchor policy 保持读取 `workflow.referenceAnchor`。
- `ReLOCRecoveryWorkflowContext` 新增 accepted view；feature-reloc episode anchor 和 `ReLOCRequest.lastAcceptedPose` fallback 不再读取 `modeState.state().accepted`，优先 record，否则 context accepted view。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过；中途一次 contract 暴露 pending-confirmation reference 需要 provisional branch view，已改为 explicit accepted-view 参数后通过。
- `rg -n "workflow\.accepted" src\TrackingV3\Workflow\TrackingReferenceRequestFactory.cpp; rg -n "modeState\.state\(\)\.accepted" src\TrackingV3\Workflow\ReLOCRecoveryWorkflow.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- `TrackingModeStateMachine` 仍是 accepted/pending/reference-anchor view owner；后续若继续 P0-3，需要审计 output publication 与 recovery transition 是否还能进一步只消费 store record/cursor。

## 2026-07-22 队列项：P0-3G post-commit motion-prior notify uses committed/stored frame

目标：

- `AcceptedFramePostCommitWorkflow` 的 motion-prior accepted notification 不再回读 `modeState_.state().accepted.frame`。
- notification frame 直接来自 committed record / stored current frame / current state frame，和 post-commit accepted view 同源。

非目标：

- 不改 pending-recovery policy、reference anchor promotion、motion-prior algorithm、pose decision、fallback policy、ReLOC internals 或 CUDA contract。
- 不删除 mode-state accepted 字段；不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `AcceptedFrameRecord` / post-commit stored frame 是 notification frame owner。
- `TrackingModeStateMachine` 不再作为 motion-prior notify 的 frame source。

删除的重复生产路径：

- 删除 `AcceptedFramePostCommitWorkflow` notification path 对 `modeState_.state().accepted.frame` 的回读。

触碰文件：

- `src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.cpp`
- focused contracts if compile requires updates
- `docs/planning/progress.md`

退出边界：

- `rg -n "modeState_\.state\(\)\.accepted\.frame" src\TrackingV3\Workflow\AcceptedFramePostCommitWorkflow.cpp` 无命中。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `AcceptedFramePostCommitWorkflow` 在 commit state view 移入 mode state 前，复制出本次 motion-prior notify frame。
- motion-prior accepted notification 使用 committed/stored current frame 或 current state frame，不再回读 `modeState_.state().accepted.frame`。
- pending recovery / reference anchor promotion policy 未变。

验证：

- `rg -n "modeState_\.state\(\)\.accepted\.frame" src\TrackingV3\Workflow\AcceptedFramePostCommitWorkflow.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

未完成项：

- P0-3 仍未完全完成：mode state 仍保存 accepted/pending/reference-anchor view，`TrackingModeStateMachine` 仍是 pending branch and anchor policy owner；下一轮应审计是否能以 store cursor/record 替代更多 publication/recovery-transition context，而不破坏 pending branch semantics。

## 2026-07-22 队列项：P0-3H frame-start mode decision uses committed accepted snapshot

目标：

- production `BasicTrackingPipeline::process()` 在调用 `TrackingModeStateMachine::beginFrame()` 前先读取 `AcceptedFrameStore::lastCommitted()`。
- `TrackingModeStateMachine::beginFrame(frameId, acceptedSnapshot)` 用传入的 committed accepted view 决定 Continuous / LostRecovery 与 lost-recovery anchor。
- 保留 `beginFrame(frameId)` 作为无 store 测试/兼容 fallback，不把测试用 fallback 当 production truth。

非目标：

- 不删除 mode-state accepted/pending/reference-anchor 字段，不改 pending-recovery branch view、attempt ordering、pose decision、fallback policy、ReLOC internals 或 CUDA contract。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- production frame-start accepted pose/frameId 来自 `AcceptedFrameStore::lastCommitted()` / `AcceptedFrameRecord`。
- `TrackingModeStateMachine` 只用传入 snapshot 决定 mode；无 store 的直接测试路径仍 fallback 到内部 view。

删除的重复生产路径：

- 删除 production `BasicTrackingPipeline::process()` 先调用 `modeState_.beginFrame(frameId)`、再从 store 修正 accepted facts 的路径。
- 删除 production frame-start mode decision 对 `state_.accepted` 的隐式依赖。

触碰文件：

- `src/TrackingV3/Workflow/TrackingModeStateMachine.*`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- focused contracts if compile requires updates
- `docs/planning/progress.md`

退出边界：

- `BasicTrackingPipeline::process()` 的 store snapshot fetch 位于 `beginFrame()` 前，production beginFrame 使用 committed accepted view。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

## 2026-07-22 执行项：P0-3H 半应用修复与 frame-start owner 闭合

目标：

- 修复上一轮 P0-3H broad replace 留下的 `TrackingModeStateMachine::beginFrame()` 半应用状态。
- 让 production `BasicTrackingPipeline::process()` 已取得的 committed accepted snapshot 成为 `beginFrame(frameId, acceptedSnapshot)` 的 mode-decision 输入。
- 保留 `beginFrame(frameId)` 仅作为无 store contract/test fallback，直接委托内部 accepted view。

非目标：

- 不继续扩大 accepted-store 改造范围，不删除 pending/reference-anchor policy，不改 pose decision、tracking threshold、fallback policy、ReLOC internals 或 CUDA contract。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- production frame-start accepted pose/frameId owner 是 `AcceptedFrameStore::lastCommitted()` / `AcceptedFrameRecord`。
- `TrackingModeStateMachine` 只负责用传入 accepted snapshot 和内部 pending policy 产生 frame mode。

删除的重复生产路径：

- 删除 production mode decision 对 `state_.accepted` 的隐式依赖；内部 accepted 只保留给无 store fallback 和 pending/reference-anchor policy。

触碰文件：

- `src/TrackingV3/Workflow/TrackingModeStateMachine.h`
- `src/TrackingV3/Workflow/TrackingModeStateMachine.cpp`
- `docs/planning/progress.md`

退出边界：

- `TrackingModeStateMachine::beginFrame(frameId, accepted)` 编译通过，并在 Continuous / LostRecovery 判断中只使用传入 snapshot。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- 修复 `TrackingModeStateMachine.h` 中上一轮 broad replace 留下的字面量 `` `r`n``。
- `beginFrame(frameId)` 现在只作为 fallback 委托 `beginFrame(frameId, state_.accepted)`。
- `beginFrame(frameId, accepted)` 在 snapshot、Continuous、LostRecovery 和 anchor frame 判断中使用传入 accepted snapshot。
- production `BasicTrackingPipeline::process()` 已在 `beginFrame()` 前读取 `AcceptedFrameStore::lastCommitted()` 并传入 committed accepted view。

验证：

- `Select-String -Path src\TrackingV3\Workflow\TrackingModeStateMachine.h,src\TrackingV3\Workflow\TrackingModeStateMachine.cpp -SimpleMatch '`r`n'` -> 无命中。
- `rg -n "state_\.accepted\.(poseValid|frameId).*frameId|state_\.accepted\.frameId \+ 1 < frameId" src\TrackingV3\Workflow\TrackingModeStateMachine.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

剩余边界：

- P0-3 仍保留 `TrackingModeStateMachine` 内部 accepted/pending/reference-anchor policy state；当前生产 frame-start mode decision 已由 store snapshot 驱动。
- 下一步只应处理能删除真实重复 owner 的路径，不能把 pending-recovery provisional view 误改成 committed view。

## 2026-07-22 执行项：P0-3H contract locks frame-start committed snapshot

目标：

- 在 workflow contract 中锁住 `TrackingModeStateMachine::beginFrame(frameId, acceptedSnapshot)` 使用传入 snapshot，而不是内部 stale accepted state。
- 防止 production `BasicTrackingPipeline` 已迁移到 store snapshot 的 owner 以后被回退。

非目标：

- 不改 production pose decision、pending-recovery policy、fallback policy、ReLOC internals、CUDA contract 或 lifecycle。
- 不强行删除 test-only no-store fallback，不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- production frame-start accepted facts 由 `AcceptedFrameStore::lastCommitted()` 传入 `beginFrame(frameId, acceptedSnapshot)`。
- `TrackingModeStateMachine::state().accepted` 只保留无 store fallback 和 pending/reference-anchor policy 兼容。

删除的重复生产路径：

- 用 contract 封住 `beginFrame(frameId, acceptedSnapshot)` 回读内部 accepted 的回退路径；不新增 wrapper。

触碰文件：

- `tests/TrackingV3WorkflowContract.cpp`
- `docs/planning/progress.md`

退出边界：

- contract 断言 overloaded beginFrame 的 Continuous/LostRecovery anchor 均来自传入 accepted snapshot。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `TrackingV3WorkflowContract` 增加 overloaded `beginFrame(frameId, acceptedSnapshot)` 断言。
- contract 明确验证 internal `state().accepted.frameId=10` 时，传入 committed snapshot `frameId=12` 会驱动 Continuous 和 LostRecovery anchor。
- 该 contract 锁住 P0-3H 的 owner 移动，防止后续把 production frame-start mode decision 改回内部 stale accepted。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

剩余边界：

- 当前不继续强删 test-only no-store fallback；production constructor 仍由 `TrackingV3SessionFactory` 传入 facade 的 `AcceptedFrameCommitCoordinator`。
- `TrackingModeStateMachine` 仍保留 pending/recovery/reference-anchor policy state，这是下一轮是否继续收口的真实设计边界。

## 2026-07-22 执行项：P0-3I recovery transition consumes explicit pending episode fact

目标：

- 删除 `TrackingRecoveryTransitionWorkflow` 对整包 `TrackingWorkflowState` 的依赖。
- recovery transition 只消费显式 `pendingRecoveryActive` episode fact，不能接触 accepted payload / reference-anchor view。
- 继续把 committed accepted facts 保持在 `AcceptedFrameStore::lastCommitted()` 派生的 context 中。

非目标：

- 不改 pending-recovery confirmation policy、pose decision、fallback policy、ReLOC internals、tracking threshold、CUDA contract 或 lifecycle。
- 不删除 `TrackingModeStateMachine` 内部 pending/reference-anchor policy state，不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `TrackingModeStateMachine` 仍是 pending episode owner。
- `TrackingRecoveryTransitionWorkflow` 只接收是否有 active pending episode 的事实，不拥有或读取 accepted/recovery payload。

删除的重复生产路径：

- 删除 recovery transition request 携带 `TrackingWorkflowState`，从而删除该 workflow 读取 mode-state accepted payload 的可能路径。

触碰文件：

- `src/TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.h`
- `src/TrackingV3/Workflow/TrackingRecoveryTransitionWorkflow.cpp`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- focused workflow contract if compile requires updates
- `docs/planning/progress.md`

退出边界：

- `TrackingRecoveryTransitionRequest` 不再包含 `TrackingWorkflowState& workflow`。
- recovery transition confirmation 只检查 `pendingRecoveryWasContiguous && pendingRecoveryActive`。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `TrackingRecoveryTransitionRequest` 删除整包 `TrackingWorkflowState` 字段，header 不再 include `TrackingModeStateMachine.h`。
- `BasicTrackingPipeline` 只把 `modeState_.state().pendingRecovery.has_value()` 折叠成显式 `pendingRecoveryActive` 传入 recovery transition。
- `TrackingRecoveryTransitionWorkflow` 的 confirmation 判断改为 `pendingRecoveryWasContiguous && pendingRecoveryActive`，不再能读取 accepted payload/reference-anchor view。
- `TrackingV3WorkflowContract` 增加 active/inactive pending confirmation 断言，锁住新输入语义。

验证：

- `rg -n "TrackingWorkflowState& workflow|request\.workflow|WorkflowState& workflow|TrackingModeStateMachine.h" src\TrackingV3\Workflow\TrackingRecoveryTransitionWorkflow.h src\TrackingV3\Workflow\TrackingRecoveryTransitionWorkflow.cpp src\TrackingV3\Pipeline\BasicTrackingPipeline.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

剩余边界：

- `TrackingRecoveryTransitionWorkflow` 已不再接触 accepted payload；剩余可审计面转向 attempt executor/recovery workflow 是否仍有非 provisional 的 `workflow.pendingRecovery` 或 `workflow.referenceAnchor` 读取。

## 2026-07-22 执行项：P0-3J attempt executor consumes explicit episode/count facts

目标：

- 删除 `AttemptExecutionContext` 对整包 `TrackingWorkflowState` 的依赖。
- attempt executor 只消费显式 `pendingRecoveryActive` 和 `primaryCoarseArbiterBypassAcceptCount`，不能读取 accepted payload / reference-anchor view。
- 保留 pending/recovery policy 语义，不改变 candidate selection、pose decision 或 fallback。

非目标：

- 不改 pending-recovery branch construction、reference-anchor policy、ReLOC internals、tracking threshold、CUDA contract 或 lifecycle。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `TrackingModeStateMachine` 仍是 pending episode 与 coarse-arbiter bypass count owner。
- `AttemptExecutor` 只消费这两个显式 facts；last accepted pose/frame 继续来自 committed accepted snapshot。

删除的重复生产路径：

- 删除 attempt executor 通过 `context.workflow` 读取 mode-state payload 的路径。

触碰文件：

- `src/TrackingV3/Workflow/AttemptExecutor.h`
- `src/TrackingV3/Workflow/AttemptExecutor.cpp`
- `src/TrackingV3/Workflow/InitialAttemptWorkflow.cpp`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp`
- `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`
- `tests/TrackingV3WorkflowContract.cpp`
- `docs/planning/progress.md`

退出边界：

- `AttemptExecutionContext` 不再包含 `TrackingWorkflowState& workflow`。
- `AttemptExecutor.cpp` 不再命中 `context.workflow`。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `AttemptExecutionContext` 删除整包 `TrackingWorkflowState` 字段，改为显式 `pendingRecoveryActive` 与 `primaryCoarseArbiterBypassAcceptCount`。
- `AttemptExecutor` 的 primary coarse arbiter / native initializer arbiter 不再通过 `context.workflow` 读取 mode-state payload。
- `TrackingAttemptOrchestrationWorkflow` 与 `RecoveryAttemptWorkflow` 在调用 executor 前把 mode-state episode/count 折叠成显式 facts。
- `TrackingV3WorkflowContract` 的 executor contexts 同步为显式 facts，保留 workflow 参数仅用于 reference-anchor/provisional branch 调用面。

验证：

- `rg -n "context\.workflow|const TrackingWorkflowState& workflow;|AttemptExecutionContext" src\TrackingV3\Workflow\AttemptExecutor.h src\TrackingV3\Workflow\AttemptExecutor.cpp src\TrackingV3\Workflow\TrackingAttemptOrchestrationWorkflow.cpp src\TrackingV3\Workflow\RecoveryAttemptWorkflow.cpp tests\TrackingV3WorkflowContract.cpp` -> `AttemptExecutor` 无 `context.workflow`；剩余 workflow 读取在 recovery/reference 请求侧。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

剩余边界：

- `InitialAttemptWorkflow` 仍需要 `modeState.state().pendingRecovery` 构造 provisional branch；这是 pending-recovery policy owner，不应硬删。
- `TrackingReferenceRequestFactory` 仍需要 `workflow.referenceAnchor` 处理 projective reference anchor；这是 reference-anchor policy owner，不应在 P0-3J 中硬删。

## 2026-07-22 执行项：P0-3K reference request consumes explicit reference anchor

目标：

- 删除 `TrackingReferenceRequestFactory::make()` 对整包 `TrackingWorkflowState` 的依赖。
- reference request factory 只消费显式 `referenceAnchor`，不能读取 accepted/pending payload。
- 保留 projective reference anchor policy；只收窄 handoff surface。

非目标：

- 不改 reference-anchor promotion policy、pending-recovery branch view、pose decision、fallback policy、ReLOC internals、CUDA contract 或 lifecycle。
- 不跑 CUDA/mesh/异常矩阵，不看下游，不触碰 `manual_replace/`。

真实 owner：

- `TrackingModeStateMachine` 仍是 reference-anchor policy owner。
- `TrackingReferenceRequestFactory` 只消费 explicit `TrackingAcceptedState referenceAnchor`，不拥有 workflow state。

删除的重复生产路径：

- 删除 reference request factory 通过 `workflow.referenceAnchor` 读取整包 workflow 的路径。

触碰文件：

- `src/TrackingV3/Workflow/TrackingReferenceRequestFactory.h`
- `src/TrackingV3/Workflow/TrackingReferenceRequestFactory.cpp`
- `src/TrackingV3/Workflow/InitialAttemptWorkflow.cpp`
- `src/TrackingV3/Workflow/RecoveryAttemptWorkflow.cpp`
- `tests/TrackingV3WorkflowContract.cpp`
- `docs/planning/progress.md`

退出边界：

- `TrackingReferenceRequestFactory::make()` 不再接收 `TrackingWorkflowState& workflow`。
- factory 不再命中 `workflow.referenceAnchor`。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `TrackingReferenceRequestFactory::make()` 删除整包 `TrackingWorkflowState` 参数，改由
  `TrackingReferenceRequestContext` 携带 explicit accepted/reference-anchor/committed record facts。
- TSDF raycast reference 优先使用 committed accepted record；projective/reference-anchor path
  只消费显式 `referenceAnchor`。
- 修复了 P0-3K 初版把 `referenceAnchor` 值拷贝到 request context 后导致
  `ReferenceRequest.lastAcceptedFrame` 指向局部 copy 的 lifetime 问题；调用方改传
  `TrackingAcceptedState*`。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

剩余边界：

- `InitialAttemptWorkflow` 与 `RecoveryAttemptWorkflow` 仍通过整包
  `TrackingWorkflowState` 取得 `referenceAnchor`、pending episode fact 与 coarse-bypass count。
  这是 P0-3K 后暴露出的下一处 handoff surface，不应回退 factory，也不应硬删
  `TrackingModeStateMachine` 内部 policy state。

## 2026-07-22 执行项：P0-3L recovery/initial workflows consume explicit mode facts

目标：

- 删除 `RecoveryAttemptWorkflowContext` 对整包 `TrackingWorkflowState` 的依赖。
- 将 workflow attempt execution 边界从整包 workflow 改为显式 `pendingRecoveryActive` 与
  `primaryCoarseArbiterBypassAcceptCount`。
- `InitialAttemptWorkflow::buildReference()` 只消费显式 accepted/reference-anchor facts；
  pending confirmation 仍允许使用 provisional workflow snapshot 生成 explicit facts。

非目标：

- 不改 pending-recovery policy、reference-anchor promotion policy、candidate selection、
  ReLOC internals、CUDA contract、lifecycle 或任何 tracking 阈值。
- 不跑 real-data matrix，不碰 `manual_replace/`，不 stage/commit。

真实 owner：

- `TrackingModeStateMachine` 仍是 pending/recovery/reference-anchor policy owner。
- Initial/recovery workflows 只消费由 orchestration 折叠出的 explicit facts。

退出边界：

- `RecoveryAttemptWorkflowContext` 不再包含 `TrackingWorkflowState& workflow`。
- recovery workflow 不再命中 `context.workflow`。
- `WorkflowAttemptExecution` 不再要求整包 `TrackingWorkflowState`。
- focused `TrackingV3ContractTest` 与 Release `SlamSample` build 通过。

结果：

- `RecoveryAttemptWorkflowContext` 删除整包 `TrackingWorkflowState` 字段，改为显式
  `referenceAnchor`、`pendingRecoveryActive`、`primaryCoarseArbiterBypassAcceptCount`。
- `RecoveryAttemptWorkflow` 的 attempt execution 与 reference request 构造只消费 context 中的
  explicit facts，不再读取 `context.workflow`。
- `WorkflowAttemptExecution` 删除整包 workflow 参数；`TrackingAttemptOrchestrationWorkflow` 在调用
  initial/recovery workflow 前统一从 `TrackingModeStateMachine` 折叠出 pending/count facts。
- `InitialAttemptWorkflow::buildReference()` 删除整包 workflow 参数，改收 explicit accepted 与
  reference-anchor pointer；pending confirmation 仍使用 provisional workflow snapshot 生成这两个 facts。
- `TrackingV3WorkflowContract` 的 workflow execution fixture 同步为 explicit facts。

验证：

- `rg -n "context\.workflow|const TrackingWorkflowState& workflow|TrackingWorkflowState& workflow|workflow\.pendingRecovery|workflow\.referenceAnchor|workflow\.accepted" src\TrackingV3\Workflow src\TrackingV3\Pipeline tests` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

剩余边界：

- `TrackingModeStateMachine` 仍保存 pending/reference-anchor policy state；这是当前 P0-3 的真实
  policy owner，不应在本切片硬删。
- P0-3 到此关闭。不要再新增 P0-3M/N/O 去追 `mode-state accepted payload`、
  `motion-prior previous frame state`、map/reference/output histories、lifecycle drain、adapter
  arbitration 或 CUDA typed owner；这些若要做，必须拆成独立任务并写独立退出边界。

## 2026-07-22 Ponytail closure：P0-3 stop line and next-task boundary

结论：

- P0-3 的目标是让 committed accepted/recovery 真相不再由 workflow 内部状态分叉；不是清空所有
  tracking 状态、cache、history 或 policy owner。
- 当前关闭标准已满足：committed accepted 来自 `AcceptedFrameStore` / `AcceptedFrameRecord`；
  reference、ReLOC、attempt handoff 消费 committed snapshot 或 explicit facts；critical projection
  失败不会继续发布 accepted scheduler/metrics/publication；focused contract 与 `SlamSample` build 通过。
- 后续禁止以“还有状态存在”为理由延长 P0-3。只有发现上述关闭标准回归，才允许重开 P0-3 修复。

下一项选择规则：

- 每次只选一个 owner 边界，例如 lifecycle drain、adapter arbitration、FrameStorage/CUDA typed owner、
  map manager duplication 之一。
- 任务开始前必须写 3 行：目标、非目标、退出边界。退出边界最多 3 条，且必须能用 grep/build/test
  直接验证。
- 一旦退出边界满足，任务关闭；发现的新问题进入 backlog，不自动扩大当前任务。

## 2026-07-22 执行项：P0-1A lifecycle command effect

目标：让 V3 `finish()` / `stop()` 具备可验证的 command effect：finish 停输入并 drain/flush，stop 停输入并 cancel。

非目标：不统一全部 component factory，不改 pose 决策、ReLOC、threshold、CUDA residency、map/output 算法，不跑数据矩阵。

退出边界：

- lifecycle facade/runtime contract 证明 finish/stop 会触发 `TrackingSession` effect 计数。
- runtime `finish()` / `stop()` 返回 summary 时携带同一 facade/session effect facts，不另造状态 owner。
- `TrackingV3ContractTest`、Release `SlamSample` build、`git diff --check` 通过。

结果：

- `TrackingFacade::finish()` / `stop()` 已经是 lifecycle command effect owner：finish 停输入并推进
  `drainCount/flushCount`，stop 停输入并推进 `cancelCount`。
- `TrackingV3Runtime::FinishResult` 与 `StopResult` 新增 `facadeSummary`，由
  `facade.snapshotSummary()` 填充；runtime 不再只返回自有 processed/accepted/rejected counters。
- runtime Finish/Stop summary log 补充 `acceptingInput`、`drainCount`、`flushCount`、`cancelCount`
  与 finish timeout，便于下游确认命令 effect。
- `TrackingV3LifecycleConfigContract` 增加 stop snapshot 断言，锁住 `cancelCount` 与 input closed facts。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

关闭：

- P0-1A 到此关闭。下一步若继续 P0-1，应另开 P0-1B，并只处理 shared factory / duplicate component graph
  owner，不再扩大本 lifecycle effect 切片。

## 2026-07-22 执行项：P0-5A session compute context matches selected backend

目标：GPU session 选中时，runtime/replay `ComputeContext` 声明 CUDA + device-preferred；CPU session 仍声明 CPU + host-only。

非目标：不改 CUDA RAII resource owner、output fusion projection、map manager duplication、算法阈值、ReLOC 或真实数据矩阵。

退出边界：

- `TrackingV3ComponentGraph` 成为 session compute context owner，runtime 与 SlamSample 不再各自硬编码 HostOnly/Cpu。
- contract 锁住 GPU/CPU context mapping，GPU session 不启用 frame-level CPU fallback。
- `TrackingV3ContractTest`、Release `SlamSample` build、`git diff --check` 通过。

结果：

- `TrackingV3ComponentGraph` 新增 `makeSessionComputeContext()` / `sessionComputeContext()`，由 graph 的
  selected backend 统一决定 session context。
- CPU session 保持默认 `HostOnly/Cpu/allowCpuFallback=true`；GPU session 改为
  `DevicePreferred/Cuda/allowCpuFallback=false`，避免默认 GPU session 仍声明 CPU context。
- `TrackingV3Runtime` 与 `SlamSample::RunTrackingV3Smoke` 均改为消费
  `componentGraph.sessionComputeContext()`，删除各自硬编码 HostOnly/Cpu 的重复路径。
- `TrackingV3LifecycleConfigContract` 锁住 CPU/GPU context mapping，不依赖本机 CUDA 是否可用。

验证：

- `rg -n "requestedResidency = FrameResidency::HostOnly|preferredBackend = ComputeBackendKind::Cpu|allowCpuFallback = true" src\TrackingV3\Runtime SlamSample\SlamSample.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

关闭：

- P0-5A 到此关闭。下一步若继续 P0-5，应另开 typed CUDA resource owner 或 output projection
  capability，不能把它们并入本 context identity 切片。

## 2026-07-22 执行项：P0-5B output projection capability contract

目标：让 final mesh/output fusion projection 的 backend capability 成为 `TrackingV3ComponentGraph` 可验证事实；当前 output fusion 仍是 CPU legacy TSDF。

非目标：不实现 CUDA output fusion，不新增 CUDA RAII owner，不删除 map manager duplication，不改 tracking/reference/pose 算法，不跑真实数据矩阵。

退出边界：

- `TrackingV3ComponentGraph` 暴露 output fusion projection capability，明确 final mesh backend 是 `LegacyOctreeTsdf`，且不使用 resident CUDA output projection。
- contract 锁住 output projection catch-up 到 committed ordinal，并验证 mesh/backend capability 不是 CUDA output fusion。
- `TrackingV3ContractTest`、Release `SlamSample` build、`git diff --check` 通过。

结果：

- `TrackingV3ComponentGraph` 新增 `TrackingV3OutputFusionProjectionCapability`，
  `makeOutputFusionProjectionCapability()` 与 `outputFusionProjectionCapability()`，把 final mesh backend
  明确为 `LegacyOctreeTsdf`。
- capability 明确 `residentOutputFusionProjection=false`；本切片没有接入
  `CudaResidentTrackingMapBackend::projectOutputSurface()`，也没有实现 CUDA output fusion。
- `TrackingV3ProjectionContract` 在 output projection catch-up 后断言 final mesh backend 为
  `LegacyOctreeTsdf`，保留 committed ordinal catch-up 断言。

验证：

- `rg -n "makeOutputFusionProjectionCapability|outputFusionProjectionCapability|residentOutputFusionProjection|SurfaceMapBackendKind::CudaTsdf" src\TrackingV3\Runtime tests\TrackingV3LifecycleConfigContract.cpp tests\TrackingV3ProjectionContract.cpp tests\TrackingV3CoreContract.cpp`
  -> runtime capability 只声明 legacy output；CUDA mesh 仅保留 core contract 中的 NotImplemented backend value。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 第二次通过；第一次失败在 post-build runtime DLL copy，编译已完成。
- `git diff --check` -> 通过，仅 CRLF 提示。

关闭：

- P0-5B 到此关闭。后续若要做 CUDA output fusion 或 typed CUDA resource owner，必须另开任务；不能把它们塞回本 capability contract 切片。

## 2026-07-22 文档项：P0 bounded closure plan

目标：把剩余 P0 规划落盘，防止执行中继续扩成无尽架构清理。

边界：

- 后续每次只开一个 owner 边界；新发现不自动扩大当前任务。
- P0-3 已关闭，除非 committed accepted/recovery truth 回归，否则不重开。
- 当前执行顺序是 P0-4A、P0-4B、P0-5C、P0-5D；P0-5C 可以判定为 P1/backlog 后关闭，不为未来 CUDA 愿望硬写 RAII。

结果：

- `docs/planning/task_plan.md` 新增 `2026-07-22 P0 Bounded Closure Plan`，记录 P0-4A/P0-4B/P0-5C/P0-5D 的目标、非目标与退出边界。

## 2026-07-22 执行项：P0-4A attempt executor arbitration boundary

目标：`AttemptExecutor` 只运行 adapter 并返回 candidate/evidence；winner arbitration 由 selector/orchestration owner 负责。

非目标：不改 prior/fine/validator/ReLOC internals，不调阈值，不改 CUDA、map/output、lifecycle，不跑真实数据矩阵。

退出边界：

- `AttemptExecutor` 不再直接拥有或调用 winner selection。
- focused contract 锁住 selector/orchestration 是 attempt winner owner。
- `TrackingV3ContractTest`、Release `SlamSample` build、`git diff --check` 通过。

结果：

- `AttemptExecutor` 不再持有 `CandidateSelector`，也不再调用 `.prefers()` 做 attempt winner 比较。
- prior-hypothesis materialization 保留在 `AttemptExecutor::executeAlternatePriorHypothesis()`；最终是否替换 primary attempt 由
  `TrackingAttemptOrchestrationWorkflow` / `RecoveryAttemptWorkflow` 调用 `CandidateSelector::prefers()` 决定。
- fine alignment candidate 选择改为 caller-supplied `AlignmentCandidateChooser`，executor 不再依赖 selector 对象；这不是另开 fine/validator 拆分。
- `tests/TrackingV3WorkflowContract.cpp` 增加断言：executor 只生成 prior attempt，workflow 侧 selector 比较后才替换 selected attempt。

验证：

- `rg -n "candidateSelector_|candidateSelector|\.prefers\(|selectAlignmentCandidate\(" src\TrackingV3\Workflow\AttemptExecutor.h src\TrackingV3\Workflow\AttemptExecutor.cpp` -> 无命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

关闭：

- P0-4A 到此关闭。不要继续沿此切片拆 fine/validator、prior policy 或 ReLOC；新发现必须进入 P0-4B 或 backlog 并另写退出边界。

## 2026-07-23 执行项：P0-4B ReLOC adapter final-accept boundary

目标：冻结 ReLOC internals；adapter 只发布 feature pose/status facts，最终 accept/reject 由 workflow/selector owner 决定。

非目标：不拆 ReLOC 算法，不改 mesh/coarse/fine internals，不调参数，不跑真实数据矩阵。

退出边界：

- ReLOC adapter 不发布 accepted store、scheduler 或 publication side effects。
- workflow 消费 adapter facts 并拥有最终 accept/reject handoff。
- focused grep/contract/build/check 通过；若 adapter 已无 final side effects，则以证据关闭，不补代码。

结果：

- `LegacyFeatureReLOCAdapter` / `ReLOCAdapter` 只返回 `ReLOCResult` 与 `ReLOCCandidate` facts；focused grep 未发现 accepted store、scheduler、publisher、commit side effects。
- `ReLOCRecoveryWorkflow::normalizeRelocResultForWorkflow()` 负责从 selectable fine candidates 选择 accepted ReLOC result；adapter 返回 `accepted=true` 但没有 candidates 时 workflow 会降级为 rejected。
- 现有 `TrackingV3RelocPipelineContract` 覆盖：candidate facts 可被 workflow 接受并提交；无 candidate 的 adapter accepted 声明不会发布 accepted frame。
- 本切片是证据关闭，无代码 patch；不拆 ReLOC internals。

验证：

- `rg -n "AcceptedFrame|acceptedFrames|scheduler|publish|publisher|commit\(|prepare\(|markProjection|recordAccepted|OptimizationScheduler|TrackingResultPublisher|AcceptedFrameStore" src\TrackingV3\Recovery\LegacyFeatureReLOCAdapter.cpp src\TrackingV3\Recovery\LegacyFeatureReLOCAdapter.h src\TrackingV3\Recovery\ReLOCAdapter.h src\TrackingV3\Recovery\ReLOCTypes.h src\TrackingV3\Workflow\ReLOCRecoveryWorkflow.cpp src\TrackingV3\Workflow\ReLOCRecoveryWorkflow.h` -> 仅 workflow 读取 `AcceptedFrameRecord` 作为 last committed input；adapter 侧无 side effect 命中。
- `rg -n "normalizeRelocResultForWorkflow|selectAcceptedRelocCandidate|applyAcceptedRelocCandidate|outcome.summary.accepted|pipelineResult.decision.type|relocAccepted|AcceptedWithoutCandidatesReLOCAdapter|CandidateSurfaceReLOCAdapter" src\TrackingV3\Workflow\ReLOCRecoveryWorkflow.cpp tests\TrackingV3RelocPipelineContract.cpp` -> workflow/contract 命中。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

关闭：

- P0-4B 到此关闭。不要把 ReLOC internals、参数调优或 mesh/coarse/fine 拆分塞回本切片。

## 2026-07-23 执行项：P0-5C typed CUDA resource owner decision

目标：判断具体 `CudaTsdfSurfaceState` ownership 是否造成当前 production semantic split；若只是未来 CUDA architecture debt，则记录 P1/backlog 并关闭。

非目标：不实现 CUDA output fusion，不新增 broad buffer/stream framework，不改 map/output 算法，不跑真实数据矩阵。

退出边界：

- 若当前 semantic split 存在，只做最小 owner patch。
- 若不存在，记录 P1/backlog stop-line 并关闭 P0-5C。
- focused grep/build/check evidence 记录到本文档。

结果：

- 当前 production concrete `CudaTsdfSurfaceState` 只有 `TrackingV3ComponentGraph::cudaTsdfState_` 一个 owner；`CudaResidentTrackingMapBackend` 只持有引用。
- `TrackingV3ComponentGraph::makeOutputFusionProjectionCapability()` 已把 final mesh/backend 明确为 `LegacyOctreeTsdf`，`residentOutputFusionProjection=false`；`CudaResidentTrackingMapBackend::projectOutputSurface()` 仍是 `NotImplemented`，不会成为当前 output owner。
- tests 中的额外 `CudaTsdfSurfaceState` 只在 `TrackingV3CoreContract` 本地构造验证 backend support，不是 production owner。
- 因此 P0-5C 无当前 semantic split 需要 patch；typed CUDA RAII/resource 拆分属于 P1/backlog，不能在 P0 为未来 CUDA 愿望硬写 framework。

验证：

- `rg -n "CudaTsdfSurfaceState\s+[A-Za-z_]|std::unique_ptr<\s*CudaTsdfSurfaceState|new\s+CudaTsdfSurfaceState|make_unique<\s*CudaTsdfSurfaceState|CudaTsdfSurfaceState\(" src\TrackingV3 tests -g"*.h" -g"*.cpp"` -> production 仅 `TrackingV3ComponentGraph.h:137`；tests 为本地 contract state。
- `rg -n "TrackingV3OutputFusionProjectionCapability|residentOutputFusionProjection|projectOutputSurface|SurfaceMapBackendKind::CudaTsdf" src\TrackingV3\Runtime src\TrackingV3\Reference tests\TrackingV3LifecycleConfigContract.cpp tests\TrackingV3CoreContract.cpp` -> output capability 明确 legacy；CUDA output projection NotImplemented。

关闭：

- P0-5C 到此关闭，无代码 patch。若后续要做 typed CUDA RAII/resource owner，只能作为 P1/backlog 独立任务。

补充验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

## 2026-07-23 执行项：P0-5D active map-manager duplication boundary

目标：只澄清或移除 `TrackingFusionSurfaceMap` 与 `TrackingReferenceSurfaceMapService` 的 active-path owner 重复。

非目标：不重写 TSDF 算法，不改 output fusion，不改 CUDA resident reference，不跑真实数据矩阵。

退出边界：

- active update/reference/output owner 唯一，或明确记录为 projection role 的有意拆分。
- legacy/support-only duplication 不盲删；只写 stop-line。
- focused grep/contract/build/check 通过。

结果：

- 当前 production accepted-frame map update owner 是唯一的：`AcceptedFrameTransactionWorkflow` 在 `trackingMapService_ != nullptr` 时调用 `trackingMapService_->updateAcceptedFrame()`，不会同时调用 `surfaceMap_->integrate()`；`TrackingV3ComponentGraph` 给 production pipeline 同时传 `&surfaceMap_` 与 `&trackingReferenceService_`，因此 active update 走 service。
- `TrackingReferenceSurfaceMapService` 的角色是 tracking-reference update/acquire；它消费 committed accepted update request，并可通过 resident CUDA/reference map 获取 tracking reference。
- `TrackingFusionSurfaceMap` 的角色保留为 composite/fallback surface map、final mesh extraction、resident backend support、legacy/support-only integration path；在 active production update 中不是第二个 owner。
- `RecoveryMapProjection` 与 `OutputFusionProjection` 已经把 recovery/output map consumption 绑定到 `AcceptedFrameStore` projection ordinal；这是 projection role 拆分，不是 active duplicate owner。
- 因此 P0-5D 不做删除 patch；legacy/support-only duplication 保留 stop-line，后续如要删 fallback wrapper 必须另开任务并证明 production 不再需要。

验证：

- `rg -n "trackingMapService_|surfaceMap_|AcceptedFrameTransactionWorkflow\(|TrackingV3SessionFactory::createAndInstall|trackingReferenceService" src\TrackingV3\Runtime src\TrackingV3\Pipeline src\TrackingV3\Workflow src\TrackingV3 -g"*.h" -g"*.cpp"` -> transaction 采用 service 优先、surface map fallback；ComponentGraph production 装配 service。
- `rg -n "class TrackingFusionSurfaceMap|class TrackingReferenceSurfaceMapService|setResidentMapBackend|updateAcceptedFrame|buildReference|extractMesh|projectOutputSurface|OutputFusionProjection|RecoveryMapProjection" src\TrackingV3 tests -g"*.h" -g"*.cpp"` -> active reference/output/recovery roles可追踪。

关闭：

- P0-5D 到此关闭，无代码 patch。不要在本切片删除 `TrackingFusionSurfaceMap` legacy/support path 或重写 TSDF/output fusion。

## 2026-07-23 最终验证：P0 bounded closure plan

结果：

- P0-4A、P0-4B、P0-5C、P0-5D 均已按各自退出边界关闭。
- 未开启 P0-3 回退，未跑真实数据矩阵，未做 threshold tuning，未新增 CUDA/output/ReLOC internals 扩展。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` -> 通过，仅 CRLF 提示。

## 2026-07-23 文档项：P1 bounded execution plan

目标：为新对话落盘 P1 分阶段执行计划，明确 P0 不重开、旧 P1 不继续拆、架构 P1 从有界入口开始。

非目标：不改 C++ 代码，不跑 build/contract/real-data，不 stage/commit/push，不清理 dirty worktree。

触碰文件：

- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`
- `docs/planning/task_plan.md`
- `docs/planning/progress.md`
- `docs/planning/2026-07-20-tracking-v3-follow-up-todo.md`

退出边界：

- 新 P1 plan 文档写清 source of truth、全局规则、P1-0/P1-1/P1-2/P1-3/P1-4 分阶段边界和 backlog stop-line。
- `task_plan.md` 和旧 follow-up todo 不再引导新对话回到旧 P1/P0。
- docs-only 校验 `git diff --check` 通过。

验证：

- `git diff --check` -> 通过，仅 CRLF 提示。

## 2026-07-23 执行项：P1-0 Handoff and Dirty Scope Baseline

目标：

- 记录当前分支、HEAD、dirty scope 与明确排除项，并判断能否从该工作树继续 P1-1。

非目标：

- 不重开 P0-2/P0-3/P0-4/P0-5；不改 C++、不跑行为验证、不 stage/commit/push/清理任何 dirty 内容。

触碰文件：

- `docs/planning/progress.md`

退出边界：

- `git status --short --branch`、HEAD 与 staged 状态已记录。
- 当前 dirty files 已按 owner 范围与排除项分类。
- 明确给出 P1-1 是否可开始的结论；若不可开始，停在 commit hygiene 边界。

证据：

- 分支为 `refactor...origin/refactor [ahead 1]`，HEAD 为 `3a110cd490e5`（`docs(tracking-v3): 记录 P1 有界执行计划`）；暂存区为空。
- 未暂存 tracked diff 为 64 个文件、`818` additions / `464` deletions：`CMakeLists.txt`、`SlamSample`、`Surface`（含删除 `RetainedSurfaceFrame.*`）、`Commit`、`Map`、`Pipeline`、`Pose`、`Prior`、`Runtime`、`Workflow` 与 14 个 Tracking V3 contract sources。它们混合了 FrameStorage/accepted-store/workflow/runtime owner 改动，而非一个独立的 P1 public-API slice。
- 抽查 diff 证明其中包含 P0 owner 范围：FrameStorage/`RetainedSurfaceFrame` 删除、`BasicTrackingPipeline` 从 `AcceptedFrameStore` 读取 committed accepted state、runtime/component graph lifecycle/backend facts，以及相应 contracts。`manual_replace/Slam.dll` 是唯一未跟踪文件，属于手工替换产物，明确排除。`git diff --check` 通过，仅有 CRLF 规范化提示。

结论：

- 当前 tree **不适合**继续 P1-1A。先完成一次明确的 commit hygiene：将现有 C++/CMake/contract diff 按其真实 P0/owner 边界审查、验证并由用户决定提交或保留；不得把 P1-1A 文档或后续 public API 工作混入这 64 文件的未提交 scope。
- P1-0 baseline 已完成；P1-1A 未开始。未修改 C++，未 stage、commit 或 push。

## 2026-07-23 更正：P1-0 committed P0-1 与当前 dirty scope 的关系

证据：

- 用户提示后复核确认：`2272d00`（`refactor(tracking-v3): 统一 P0-1 装配与生命周期 owner`）已在 `origin/refactor`，包含 20 个文件；`3a110cd490e5` 是其后的 P1 plan 文档提交。
- 当前工作树相对 `3a110cd490e5` 的 64 个 source/CMake/contract dirty files 不是该 P0-1 commit 的未提交副本：仅 7 个路径与 `2272d00` 重叠，另 57 个路径是提交后的独立 worktree diff。它们仍触及 FrameStorage、accepted-store 与 workflow owner，必须原样保留，不得因本更正清理或回退。

更正结论：

- 前一条把“当前 diff 触及 P0 类 owner”简称为“P0 未提交”不准确；已提交的是 P0-1，当前 dirty 是其后的跨 owner worktree scope。
- 该状态不阻塞 **P1-1A 的 docs/evidence-only semantic table**：表格以当前工作树为事实来源，不改 C++、不 stage/commit。任何 P1 代码切片或提交准备仍须先重新做 commit hygiene，不能与这 64 文件混合。

## 2026-07-23 执行项：P1-1A public API semantic table

目标：

- 以当前源码为证据，记录 `Start()`、`Pause()`、`Finish()`、`Stop()`、`OutputPointClouds()`、`GetFusionData(isMesh=true)`、`SaveTsdfVolume()` / `LoadTsdfVolume()` 与 `GlobalOptimization()` 的当前与目标语义。

非目标：

- 不改 C++、tracking/pose/map/ReLOC/CUDA/threshold；不跑 build 或 real-data matrix；不 stage/commit/push。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-public-api-semantic-table.md`

退出边界：

- 每个列出的 public API 都有 current 与 target 行。
- 所有 gap 分类到 P1-1B、P1-1C、P1-1D 或 backlog，不留下未分类的 later。
- `git diff --check` 通过。

结果：

- 新建 `2026-07-23-tracking-v3-p1-public-api-semantic-table.md`，覆盖 9 个指定 API。`Start`、`Stop` 与 `GlobalOptimization` 分别记录为已有 lifecycle 语义、已有 cancel/teardown 语义、显式 unsupported；没有为“收尾”写 C++。
- `Pause` 的 input-only boundary 与 `Finish` 的 success/output-catch-up 缺口归入 P1-1B；point-map 与 output-fusion projection 的不同 owner、`isMesh=true` 的成功点图 fallback 归入 P1-1C；save/load 的 mesh-cache compatibility 与非 true-resume 边界归入 P1-1D。
- 工具记录：首次 `rg` 在 PowerShell 中传入带 `*` 的显式文件路径失败、一次 lifecycle 文件路径缺少 `Lifecycle/` 目录；均改用目录过滤/准确路径重新读取，未改变源码或结论。

验证：

- `git diff --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-1A 已完成。P1-1B/P1-1C/P1-1D 均未打开；下一次只允许选择其中一个 owner boundary，且任何 C++ 修改前必须另写 target/non-target/touched files/最多 3 条 exit criteria。

## 2026-07-23 执行项：P1-1B Pause/Finish lifecycle effect contract

目标：

- 闭合 Tracking V3 public `Pause()` 后 `Finish()` 的可观察 command effect：暂停停止输入；finish 必须以实际 session effect 完成或以非成功状态返回，不能只改 lifecycle state 后成功。

非目标：

- 不改 tracking/pose/map/ReLOC/CUDA/threshold，不重写 worker 或 queue，不做 output fusion 算法改造、真实数据矩阵或下游验证。

触碰文件：

- `docs/planning/progress.md`
- `tests/SlamInterfacePublicApiContract.cpp`
- 仅当 public shell 或 lifecycle effect 实际不满足时：`src/Interface/SlamInterface.cpp`、`src/TrackingV3/Runtime/TrackingV3Runtime.cpp`、`src/TrackingV3/TrackingFacade.cpp`、`src/TrackingV3/TrackingSession.cpp`

退出边界：

- Contract 覆盖 `Start() -> Pause() -> Finish()`，并验证 finish 后输入关闭与 drain/flush effect facts。
- 不支持的 effect 不得以 public success 隐藏；当前同步 session 若已满足则只补 contract evidence。
- `SlamInterfacePublicApiContract`、相关 `TrackingV3ContractTest` 与 `git diff --check` 通过。

结果：

- 确认生产代码当前已有真实 effect：`TrackingFacade::pause()` 调用 `TrackingSession::pauseInput()`，`TrackingFacade::finish()` 在 `Paused` 状态下仍调用 `TrackingSession::finishInput(timeoutMs)`，因此本切片不硬改生产 C++。
- `SlamInterfacePublicApiContract` 新增 public `Start() -> Pause() -> IsPaused() -> Finish(3000) -> IsPaused()` contract，锁住 public shell 不再把 paused-finish 解释成失败或隐式 resume。
- `TrackingV3LifecycleConfigContract` 改为先 pause 再 finish，断言 lifecycle 保持 `Paused`、input 关闭、`lastFinishTimeoutMs=3000`、`drainCount=1`、`flushCount=1`，并保留 stop cancel summary 断言。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\SlamInterfacePublicApiContract.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 首次 exit 1 且无诊断输出；随后 `cmake --build dist/build/x64 --config Release --target SlamSample --verbose` -> 通过，0 warnings / 0 errors。
- `git diff --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-1B 到此关闭：本次实际交付是 public/lifecycle contract，不是业务算法改动。P1-1C output freshness owner 尚未打开。

## 2026-07-23 执行项：P1-1C output freshness and owner contract

目标：

- 闭合 public output owner：`OutputPointClouds()` 只服务 point-map snapshot；`GetFusionData(isMesh=true)` 只服务 committed-ordinal catch-up 后的 output-fusion mesh，不能成功返回 point-map fallback。

非目标：

- 不实现 CUDA output fusion，不重写 mesh/TSDF 算法，不改 save/load、tracking/pose/ReLOC/threshold，也不跑 real-data matrix。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-public-api-semantic-table.md`
- `src/TrackingV3/Runtime/TrackingV3Runtime.cpp`
- `tests/SlamInterfacePublicApiContract.cpp`

退出边界：

- `isMesh=true` 的 output-fusion extraction 不可用时返回失败且输出为空，不能成功回退 point map；loaded mesh-cache 兼容路径保留。
- public contract 覆盖空 output-fusion mesh 与 point-map output owner 的区别。
- `SlamInterfacePublicApiContract`、`TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

结果：

- 根因位于唯一 public runtime 收口 `TrackingV3Runtime::getFusionData()`：`isMesh=true` 的 output-fusion extraction 失败后会记录 `fallback_point_map`，再以 `true` 返回 point-map snapshot。所有 `SlamSample` mesh 调用均忽略返回值，因此在该收口点改正即可覆盖调用方。
- output-fusion mesh 不可用且没有可用 loaded mesh-cache 时，现在记录 `status=unavailable`、保留已清空的 `outData` 并返回 `false`；loaded mesh-cache compatibility 分支保持不变。`isMesh=false` 继续返回 point-map snapshot。
- `SlamInterfacePublicApiContract` 断言空 V3 session 的 mesh request 返回 `false` 且 vertices/colors/normals/faces 全为空；同一 session 的 non-mesh request 仍返回 `true`，锁住两个 output owner 的差异。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --parallel 1 -- /p:CL_MPCount=1` -> 编译/链接完成，但依赖 DLL post-build copy (`MSB3073`) 失败；`cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --verbose` -> 通过，0 warnings / 0 errors。
- `dist\bin\Release\SlamInterfacePublicApiContract.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --verbose` -> 通过，0 warnings / 0 errors。
- `git diff --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-1C 到此关闭：mesh request 不再成功返回 point-map fallback，output-fusion remains CPU legacy projection；没有实现 CUDA output fusion。P1-1D save/load mesh-cache and resume boundary 尚未打开。

## 2026-07-23 执行项：P1-1D Save/Load mesh-cache and resume boundary

目标：

- 明确 V3 `SaveTsdfVolume()` / `LoadTsdfVolume()` 的 mesh-cache compatibility 语义、resume-pose 语义和非 true-resume 边界；只有 public success 会虚报 resume quality 时才修正生产路径。

非目标：

- 不实现 true TSDF serializer、volume restore、CUDA persistence、output fusion 重写、下游验证或 tracking/pose/ReLOC/threshold 改动。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-public-api-semantic-table.md`
- `src/Interface/SlamInterface.h`
- `tests/SlamInterfacePublicApiContract.cpp`
- 仅当 public resume quality 被虚报时：`src/Interface/SlamInterface.cpp`、`src/TrackingV3/Runtime/TrackingV3Runtime.cpp`

退出边界：

- public contract 区分 mesh-cache compatibility、resume pose 与 true resumable volume state；不再把 cache load 误表述为 true resume。
- 若没有 true V3 map restore，public success 不得宣称续扫质量；loaded mesh cache 的显示兼容路径仍可用。
- focused public/TrackingV3 contracts、Release `SlamSample` 与 `git diff --check` 通过。

结果：

- 源码事实：Tracking V3 的 `SaveTsdfVolume()` 调用 `WriteTrackingV3MeshCache()`，文件头为 `AIDITE_TRACKING_V3_MESH_CACHE 1`，持久化内容只有 mesh 与 pose。`LoadTsdfVolume()` 仅读回该 cache、调用 `restoreLoadedMeshCache()`，并保留 resume pose；`Start()` 不恢复 point-map/volume。故这不是 true resumable TSDF volume，也不承诺续扫质量。
- `SlamInterface.h` 现在把该 V3 compatibility-only 语义写在公开 API 旁。未改 `SlamInterface.cpp` 或 `TrackingV3Runtime.cpp` 的生产行为，也没有实现伪续扫。
- `SlamInterfacePublicApiContract` 以最小手写 mesh-cache fixture 断言：load overload 返回 resume pose；`GetFusionData(isMesh=true)` 可显示 loaded mesh；`OutputPointClouds()` 仍为空，证明没有把 cache 误当作 point-map 恢复。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --verbose` -> 通过；`dist\bin\Release\SlamInterfacePublicApiContract.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --verbose` -> 通过；`dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --verbose` -> 通过。三次构建均只有既有 `src/ReLoc/ReLOC_LRF.cpp(304)` `sprintf`/`size_t` C4477 warning；ReLOC 未触碰。
- `git diff --check` 及 untracked semantic table 的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-1D evidence-close：公开 success 现已被明确限定为 mesh-cache display compatibility 与 resume pose，不是 V3 true resume；没有为“收尾”扩展成 TSDF serializer。
- P1-1A/P1-1B/P1-1C/P1-1D 均已关闭；P1-2 未打开，后续必须另写其 owner boundary。

## 2026-07-23 执行项：P1-2A TrackingResult failure-value audit

目标：

- 审计 Tracking V3 中 `failure.value` 的 writer 与 reader，将每个使用点分类为 domain rejection、degraded retry/projection result 或 system error，并选择一个最小迁移 owner。

非目标：

- 不改 `TrackingResult<T>` 模板、不改 C++ 生产/测试代码、不做 mass migration、不改 tracking/pose/ReLOC/threshold，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`

退出边界：

- 每个 Tracking V3 `failure.value` writer/reader 都有 owner 与三类语义分类。
- 选定一个最小 P1-2B migration owner，未选 owner 进入 backlog 而不扩展当前 slice。
- 文档检查 `git diff --check` 通过。

工具记录：

- 首次读取 status-code vocabulary 时误用了不存在的 `src/TrackingV3/TrackingStatus.h`；实际定义文件为 `TrackingStatusCode.h`。该失败未修改源码，后续改读正确文件，不重复该路径。
- 直接以 look-ahead 区分 `failure.value` read/write 的 `rg` 正则在默认 Rust regex 下不支持；后续改用 PowerShell 行级分类，不重复该正则。

结果：

- `TrackingResult<T>` 总是包含默认构造的 `value`；因此本次审计只统计 explicit `failure.value` 使用，而不伪称 failure 没有默认 `T`。生产 `src/TrackingV3` 中共 180 个直接使用：179 个写入/变更、1 个 `PriorPoseFineAligner` 诊断读取；`tests/` 另有 37 个 fixture writer。
- 完整的 production owner 分类、测试 fixture 清单与 backlog 已记录在 `2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`。最大 owner 为 fine-aligner（45 writes + 1 diagnostic read）和 legacy TSDF（23）；两者均未在本 slice 打开。
- 选定的首个 P1-2B owner 是 `SourceDrivenTrackingRuntime`：6 个 system-error branch 都将 run summary 写入 failure。它的直接消费者 `SlamSample`、`TrackingV3ContractRunner` 和 runtime-runner contract 由现有 typed error、facade/metrics diagnostics 替代，不需要新 diagnostics 框架或模板重写。

验证：

- 文档-only；`git diff --check` 与 untracked audit 的 `git diff --no-index --check` 待本次计划/进度收口后复跑。

关闭：

- P1-2A 已关闭：分类完成，首个 migration owner 已选定；没有改任何 C++、没有启动 P1-2B。

## 2026-07-23 执行项：P1-2B Source-driven run-result system-error boundary

目标：

- 只迁移 `SourceDrivenTrackingRuntime` 的 system-error result：失败不再写入 run summary；`SlamSample`、`TrackingV3ContractRunner` 与其 contract 只在成功时读取 summary，失败只使用 typed error 与既有 facade/metrics diagnostics。

非目标：

- 不改 `TrackingResult<T>` 模板，不迁移其他 174 个 production direct use，不改 alignment/map/CUDA/ReLOC/tracking policy，不新增 diagnostics 框架或数据集运行。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Runtime/SourceDrivenTrackingRuntime.cpp`
- `SlamSample/SlamSample.cpp`
- `src/TrackingV3/Runner/TrackingV3ContractRunner.cpp`
- `tests/TrackingV3RuntimeRunnerContract.cpp`
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`

退出边界：

- `SourceDrivenTrackingRuntime` 的 6 个 system-error branch 与 `TrackingV3ContractRunner` 的 rewrap branch 不再写 `failure.value`。
- 三个直接 consumer 不再在 failure path 解引用 run summary；contract 改断言 typed error 与现有 lifecycle facts。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

## 2026-07-23 执行项：P1-2B SourceDrivenTrackingRuntime failed-pipeline reader boundary

目标：

- 只闭合 `SourceDrivenTrackingRuntime` 对 `InvalidInput` failed pipeline result 的 reader：先判定 typed error，再更新 failure-only summary facts，绝不读取默认构造的 `TrackingPipelineResult`；保留非 `InvalidInput` domain/degraded pipeline outcome 的现有 in-band payload contract。

非目标：

- 不改 `BasicTrackingPipeline::process(nullptr)`、不改 `TrackingResult<T>` 模板，不迁移其他 failure-value owner，也不改 tracking/map/pose/CUDA/ReLOC/阈值或运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Runtime/SourceDrivenTrackingRuntime.cpp`
- `tests/TrackingV3RuntimeRunnerContract.cpp`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`

退出边界：

- runtime 的 `InvalidInput` branch 在任何 `frameResult.value` 读取之前处理，failure summary 只由 typed error 形成。
- contract 用无 payload 的 `InvalidInput` pipeline 证明 runtime 正确停止、发布 source failure 且不依赖 default result value。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

结果：

- `SourceDrivenTrackingRuntime` 现在在 `facade.processFrame()` 后优先处理 `InvalidInput`：只从 typed error 写入 `frameStatus`、固定 `frameCompleted=false`，然后 stop/publish 并返回；没有读取 `frameResult.value`。
- 非 `InvalidInput` failure 仍沿用既有 payload reader，保留 domain rejection/degraded pipeline outcome 的 `status`、`completed` 与 `lastPipelineResult`。本次没有修改 `BasicTrackingPipeline`，也没有减少或重分组其两处 `failure.value`。
- `TrackingV3RuntimeRunnerContract` 新增一个只返回 typed `InvalidInput`、不写 payload 的 pipeline。source-driven runtime 正确回传原 reason、停止 facade、处理一帧并发布一条 frame-source summary，证明不依赖 default-constructed pipeline result。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe --group lifecycle` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` 及三份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B SourceDrivenTrackingRuntime failed-pipeline reader boundary 已关闭。`BasicTrackingPipeline` input guard 现在具有一个已证明的 typed-error reader contract，但其 writer 仍是下一个独立 owner；本轮不自动打开它。

## 2026-07-23 执行项：P1-2B BasicTrackingPipeline null-input guard

目标：

- 只迁移 `BasicTrackingPipeline::process()` 的 null-frame system-error guard：直接返回 typed `InvalidInput`，不再构造 dropped `TrackingPipelineResult` 或写入 stage-status payload。

非目标：

- 不改正常 pipeline rejection/degraded projection payload、`TrackingResult<T>` 模板、source-driven runtime、tracking/map/pose/CUDA/ReLOC/阈值，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`
- `tests/TrackingV3ConcretePipelineContract.cpp`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`

退出边界：

- null-frame guard 的两处 `failure.value` 使用消失，typed `InvalidInput` code/module/reason 保持。
- contract 覆盖 null input：无 frame history/map/metrics/publisher/scheduler side effect，且不读取 failure payload。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

工具记录：

- 首次普通 `TrackingV3ContractTest` 构建在 `link.exe` 返回 1 时没有输出 linker diagnostics；随后用 `--verbose` 单次增量构建成功（0 warnings / 0 errors）。未重跑相同命令、未修改链接配置；视为瞬时构建环境现象。

结果：

- `BasicTrackingPipeline::process()` 的 null-frame guard 现在直接返回 `InvalidInput` / `BasicTrackingPipeline` / 原 reason。两处仅为制造 dropped result 与 pipeline stage status 的 `failure.value` 使用已移除。
- `TrackingV3ConcretePipelineContract` 先调用这个 guard，再断言 typed error 与 history、map、metrics、publisher、scheduler 均无 side effect；测试不读取 failure payload，随后既有正常帧 contract 仍继续执行。
- production direct `failure.value` 使用从 169 降至 167。正常 pipeline rejection 和 degraded critical-projection replay payload 未改。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --verbose --parallel 1 -- /p:CL_MPCount=1` -> 通过，0 warnings / 0 errors。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe --group commit-projection` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` 及三份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B BasicTrackingPipeline null-input guard 已关闭。P1-2 仍在进行中但没有 active owner；下一项必须回到 audit backlog，不能把正常 pipeline failure payload 作为这项的尾随清理。

## 2026-07-23 执行项：P1-2B TrackingResidentMapBackend default output-projection unsupported

目标：

- 只闭合 `TrackingResidentMapBackend::projectOutputSurface()` 默认 capability error：backend 未提供 output projection 时直接返回 typed `NotImplemented`，不再构造空 mesh payload。

非目标：

- 不实现 CUDA output fusion、不改 concrete CUDA resident backend、output projection routing、map/pose/tracking/ReLOC/阈值，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Reference/TrackingResidentMapBackend.h`
- `tests/TrackingV3ResidentMapContract.cpp`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`

退出边界：

- default `projectOutputSurface()` 不再写 `failure.value`，保留 backend `name()` 与 typed `NotImplemented` reason。
- resident-map contract 覆盖未 override 的 default output projection，失败路径不读取 mesh payload。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

结果：

- `TrackingResidentMapBackend::projectOutputSurface()` 默认实现现在直接返回 `NotImplemented` / `name()` typed error，并删除只用于 failure payload 的空 mesh 与 `<utility>` include。
- `TrackingV3ResidentMapContract` 让既有 capturing backend 显式调用 base default，断言 error code/module/reason 与无 concrete output-projection invocation；失败路径不读取 mesh value。
- production direct `failure.value` 使用从 167 降至 166。没有改 CUDA concrete backend、没有开启 resident output projection，更没有实现 CUDA output fusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe --group backend` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` 及三份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B TrackingResidentMapBackend default output-projection unsupported boundary 已关闭。P1-2 仍没有 active owner；CUDA concrete map/cache/state 继续按禁区保留，下一项必须另选非 CUDA、非 ReLOC 的独立 owner。

## 2026-07-23 执行项：P1-2B PointCloudSurfaceMap integrate input guards

目标：

- 只迁移 `PointCloudSurfaceMap::integrate()` 的 null-frame、invalid-pose、missing-positions 与 invalid-position-layout input/system-error guards：直接返回 typed error，不再把未发生 update 的空 `SurfaceMapUpdateResult` 写入 failure。

非目标：

- 不改 `buildReference()` 的 empty-map domain result、不改正常 point-map integration、`TrackingFusionSurfaceMap`、legacy TSDF/CUDA backend、tracking/pose/ReLOC/阈值，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Map/PointCloudSurfaceMap.cpp`
- `tests/TrackingV3SurfaceMapContract.cpp`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`

退出边界：

- 四个 integrate input guard 不再写 `failure.value`，typed code/module/reason 保持。
- contract 覆盖 null frame、invalid pose 与 missing positions 的错误且 point-map state 未改变，失败路径不读取 update payload。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

结果：

- `PointCloudSurfaceMap::integrate()` 的 null frame、invalid pose、missing positions 与 invalid positions layout 四个错误 return 现在直接返回 typed error，不再附带尚未发生 update 的空 result。
- `TrackingV3SurfaceMapContract` 覆盖前三类输入错误，断言 `PointCloudSurfaceMap` typed module/reason、未改变 vertices 与 integrated-frame count，随后原有正常 integration 继续通过。
- `buildReference()` 的 empty-map failure 未改：它是可供 fallback/arbitration 观察的 domain reference result，不属于本次 integrate input guard owner。production direct `failure.value` 使用从 166 降至 162。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe --group backend` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `git diff --check` 及三份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B PointCloudSurfaceMap integrate input guards 已关闭。P1-2 没有 active owner；下一项应先审计 `TrackingFusionSurfaceMap` 的 seven failure summaries 是否含 partial-update workflow fact，不能把它们当作本 owner 的尾随删除。

## 2026-07-23 执行项：P1-2B TrackingFusionSurfaceMap partial-update failure audit

目标：

- 只审计 `TrackingFusionSurfaceMap` 的七处 `failure.value`：逐条区分空 system-error payload 与携带 reference/fusion partial-update workflow fact 的 degraded result，并据此 evidence-close 或仅迁移一个确证为空的 branch。

非目标：

- 不改 fusion eligibility/cadence、TSDF/mesh/output-fusion 算法、legacy TSDF/CUDA backend、tracking/pose/ReLOC/阈值，不运行数据集，也不做跨 owner 批量迁移。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- 仅在 audit 证明某个 branch 为空时：`src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp` 与对应 focused contract。

退出边界：

- 七处 writer 与其 reader/consumer 都有明确的 system-error、domain 或 degraded partial-update 分类。
- 若没有空 payload branch，evidence-close；若有，只修改这个 branch 并保留其余 workflow facts。
- 文档或 focused contract/build 检查与 `git diff --check` 通过。

审计初步证据：

- 七处 writer 分为两组：`389/498/1444/1519/1546` 携带已成功 reference integration 的 `SurfaceMapUpdateResult` 或其 fallback；`1347/1361` 是 extract-mesh 前的 deferred/async flush error，只构造 status/backend metadata。
- 下一步只验证这两组的完整调用链与既有 contract；尚未修改 C++，不把初步判断当作关闭结论。

审计进展：

- 已确认 `389`、`498` 分别发生在 reference-map 已成功后的 dedicated tracking-reference 或 final-fusion failure；`1444`、`1519`、`1546` 则显式转发 caller 传入的 fallback reference update。这五处是 partial-update workflow facts，不能按空 system error 删除。
- `1347`、`1361` 是 extract-mesh preflight failure，当前 payload 只有 backend kind/status；下一步只审计其 public/projection consumer 是否读取这些字段。

工具记录：

- 首次把 `TrackingV3ContractTest`、其运行和 `SlamSample` 放在同一条 60 秒命令内，外层执行在 64 秒时超时，但 MSBuild 子进程仍在完成。随后检查到它已退出，再分段运行 contract 与增量 `SlamSample` build；两者成功。因此这不是编译/测试失败，后续不再把完整 build chain 合并到同一条受限命令。

结果：

- `SurfaceMap::extractMesh()` default branch 现在直接返回 `NotImplemented` / `name()` typed error；已删除仅用于写入 `failure.value` 的空 `SurfaceMapMeshResult`，并移除了只服务该 move 的 `<utility>` include。
- `TrackingV3CoreContract` 以未 override `extractMesh()` 的 `CapturingReferenceSurfaceMap` 覆盖该 default branch，只断言 `NotImplemented`、module 和 reason，不读取 mesh payload。
- production direct `failure.value` 使用从 170 降到 169；没有改 concrete map、projection 或 CUDA output fusion。

验证：

- 分段 `dist\\bin\\Release\\TrackingV3ContractTest.exe` -> 通过；增量 `cmake --build dist/build/x64 --config Release --target SlamSample` -> 通过。
- `git diff --check` 与两份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B SurfaceMap default mesh-unsupported boundary 已关闭；没有自动打开下一 owner。下一次必须另选一个 audit owner 并先写新的边界。

## 2026-07-23 P1-2 backlog：BasicTrackingPipeline input payload 的 reader 依赖

- 候选筛选发现 `BasicTrackingPipeline::process(nullptr)` 的两处 `failure.value` 写入仅是 input guard，但不宜在没有 reader boundary 的情况下删除：`SourceDrivenTrackingRuntime` 目前在检查 `frameResult.code` 前读取 `frameResult.value.status/completed` 并复制到 `lastPipelineResult`。
- 对运行时而言，非 `InvalidInput` 的 pipeline failure 可代表可观察的 domain rejection/degraded outcome；其 payload 与 source-driven system-error result 的已关闭边界不同。不能为了减少两个 direct use 破坏这一 in-band result。
- 该 reader/writer 关系已加入 P1-2 backlog：须先单独审计 `SourceDrivenTrackingRuntime` 的 failed-pipeline outcome contract，再决定 Basic input guard 是否能变为纯 typed error。本轮不重开 source-driven run-result writer boundary，也不改 Basic pipeline。

## 2026-07-23 执行项：P1-3A metrics/trace schema catch-up

目标：

- 仅更新 `TrackingLogSchema.md`，将当前 session backend、resident reference summary、attempt diagnostics 与 committed pose history 的边界映射到现有 typed metrics/trace contract。

非目标：

- 不删除字段、不改 CSV 格式、不改 logging/runtime 行为，不改 tracking/map/pose/CUDA/ReLOC 或阈值，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/TrackingLogSchema.md`
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`

退出边界：

- schema 明确 stable decision summary 与 typed diagnostic trace 的消费边界。
- 当前 `TRACKING_V3_SESSION_BACKEND`、resident reference / output capability summary、attempt 与 committed-pose history 已有文档归位。
- `git diff --check` 通过；不产生代码或 CSV compatibility 改动。

结果：

- `TrackingLogSchema.md` 现在以 `TrackingFrameDecisionSummary`、`TrackingFrameDiagnosticTrace`、run summary 和 `AcceptedFrameStore` 划分稳定决策、帧级诊断、attempt 聚合与 committed pose/projection 事实，明确 CSV 不得反向恢复 session state。
- schema 补入实际已发射但此前遗漏的 `TRACKING_V3_SESSION_BACKEND`，并记录它和 `TRACKING_V3_TRACKING_MAP_SERVICE_SUMMARY` 的字段口径：CUDA/CPU session 选择、resident update/query 和 fallback 只说明启动/参考能力，不等同于 CUDA output fusion。
- `TRACKING_V3_STORE_PROJECTION_SUMMARY` 被明确为 committed-store projection cursor 摘要；发现 `TrackingFrameDiagnosticTrace` 尚未投影 per-attempt retry 与 committed projection 字段，已作为 P1-3B consumer audit 前提记录，不在 P1-3A 改字段、CSV 或 runtime。

验证：

- `git diff --check` -> 通过，仅既有 CRLF 规范化提示。文档-only，按边界未运行 build 或数据集。

关闭：

- P1-3A schema catch-up 已关闭。P1-3B 仅可在审计 summary/CSV/sink/contract consumers 后选择一个 stable-summary shrink owner；P1-2 仍保持无已选 code owner 的 backlog 状态。

## 2026-07-23 执行项：P1-3B stable-summary consumer audit

目标：

- 只审计 `TrackingFrameSummary` 的真实 sink、publisher、CSV 与 contract consumers，确认默认产品 summary 是否已经只消费 `TrackingFrameDecisionSummary`，并为可能的字段 demotion 选择一个 owner 或 evidence-close。

非目标：

- 不删除/重命名字段、不改 CSV 格式、不改 metrics/runtime 行为，不改 tracking/map/pose/CUDA/ReLOC 或阈值，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-metrics-summary-consumer-audit.md`
- 必要时 `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`

退出边界：

- 每个直接 consumer 标为 stable summary、typed trace、offline CSV/diagnostic、test-only 或未知。
- 明确是否存在能单独 demote 的 stable-summary owner；未知 consumer 进入 backlog，不删字段。
- 文档检查 `git diff --check` 通过；不产生 C++ 或 CSV 更改。

结果：

- 新建 `2026-07-23-tracking-v3-p1-metrics-summary-consumer-audit.md`，将 direct consumers 分类为 stable projection、typed trace、replay forwarding、offline CSV/diagnostic、producer/forwarder 或 test-only。
- `StreamingTrackingMetricsSink` 已立即把 raw carrier 投影为 `TrackingFrameDecisionSummary` 与 `TrackingFrameDiagnosticTrace`，不保留 raw `TrackingFrameSummary`；`SlamSample` 的 collecting sink 只作为明确的 diagnostic tee 给 pose CSV 使用。
- committed projection、attempt/retry 和 ReLOC 字段均有 CSV 或 contract consumer，不能在没有 replacement trace/CSV mapping 的情况下删除。未发现额外 production raw consumer，因此 stable public summary 已满足 shrink 目标；未来 raw-carrier split 进入 backlog，一次只审计一个字段族。

验证：

- `git diff --check` -> 通过，仅既有 CRLF 规范化提示。文档-only，按边界未运行 build 或数据集。

关闭：

- P1-3B stable-summary shrink evidence-close：稳定 public summary 已是明确的窄投影，现有 raw fields 仍有 diagnostics/CSV/contract owner，不能硬删。P1-3A/P1-3B 均关闭；后续若要拆 raw carrier，必须新开单一字段族 owner boundary。

## 2026-07-23 执行项：P1-4A targeted contract entry points

目标：

- 只为现有 `TrackingV3ContractTest` aggregate executable 增加轻量 group filter，使 lifecycle、frame-storage、commit/projection 与 backend contract 可独立运行；保留已有独立 `SlamInterfacePublicApiContract` 作为 public API entry point。

非目标：

- 不移动 source tree、不拆 library/CMake source ownership、不改 contract 语义、不改 CUDA/default policy、tracking/map/pose/ReLOC/threshold，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `tests/TrackingV3ContractTest.cpp`
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`

退出边界：

- aggregate executable 支持文档化的 lifecycle、frame-storage、commit-projection、backend group；无参数全量行为不变。
- `SlamInterfacePublicApiContract` 继续独立运行，不把 public API contract 复制进 aggregate target。
- focused group、aggregate contract、public API contract、Release `SlamSample` 与 `git diff --check` 通过。

工具记录：

- 初次读取 P1-4 aggregate declarations 时误猜存在 `tests/TrackingV3ContractTest.h`；实际各 contract 有独立 header，aggregate main 直接 include。该只读失败未修改源码，后续改读 `TrackingV3ContractTest.cpp` 和 CMake target。

结果：

- `TrackingV3ContractTest` 保持无参数时原有全量调用顺序，并新增 `--group lifecycle|frame-storage|commit-projection|backend|all`；group 只过滤运行集合，不改变任何 contract 的断言或 CMake source list。
- `lifecycle` 覆盖 lifecycle config/workflow/runtime runner；`frame-storage` 覆盖 ingress/history/accepted store/surface adapter；`commit-projection` 覆盖 history/accepted store/fusion cadence/concrete pipeline/projection；`backend` 覆盖 backend resource/surface map/resident map/fusion cadence/reference strategy/legacy TSDF。
- public API 不复制进入 aggregate：继续使用既有独立入口 `dist\\bin\\Release\\SlamInterfacePublicApiContract.exe`。这满足 P1-4A 的 independently runnable/filterable contract 需求，未触碰 CMake ownership。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --verbose` -> 通过，0 warnings / 0 errors。
- `TrackingV3ContractTest.exe --group lifecycle`、`--group frame-storage`、`--group commit-projection`、`--group backend` 与无参数 aggregate -> 全部通过。
- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract` 及其 executable -> 通过；`cmake --build dist/build/x64 --config Release --target SlamSample` -> 通过。
- `git diff --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-4A targeted contract entry points 已关闭。P1-4B 只有在后续有明确的 duplicated source-list maintenance cost 证据时才允许打开；当前不以“结构更漂亮”为理由做 CMake source ownership split。

P1-4A 最终文档核验补记：

- 已再次运行 `git diff --check`，并对三份 untracked P1 文档分别执行 `git diff --no-index --check -- /dev/null <file>`；均无 whitespace error，仅保留既有 CRLF 规范化提示。
- `git diff --no-index` 在两端内容不同但格式正确时按 Git 约定返回 1；核验脚本已按 `>1` 才视为检查失败，不将预期 diff 误记为文档错误。
- 因此 P1-4A 的文档与验证记录完整；P1-4B 仍未打开。P1-2 保持无 active owner，除非先为 `SourceDrivenTrackingRuntime` 的 failed-pipeline reader 写新的单一边界。

结果：

- `SourceDrivenTrackingRuntime` 的 init/start/source/frame/empty-input/stop 六个 system-error branch 不再写 run summary 到 failure；失败只返回 typed `TrackingError`。这没有改 `TrackingResult<T>` 模板，也没有迁移任何其他 production owner。
- `SlamSample` 的 failure path 不再解引用 `runtimeResult.value.lastPipelineResult`，保留已有 typed error 和 `diagnosticMetricsSink` 输出；成功路径才绑定 `runtimeSummary`。`TrackingV3ContractRunner` 同样先判定 failure，再仅在成功时转换 summary。
- `TrackingV3RuntimeRunnerContract` 的三个失败场景改断言 `InvalidInput`、`SourceDrivenTrackingRuntime` typed module 与 facade `Idle` lifecycle。生产 direct `failure.value` 使用从 180 降到 173；runner 中余下两项是 rejecting-pipeline fixture，不属于本 owner。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --verbose` -> 通过；`dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --verbose` -> 通过，0 warnings / 0 errors。
- `git diff --check` 与两份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B source-driven run-result boundary 已关闭；没有自动打开下一 owner。P1-2 整体仍在进行中，下一次只能从审计 backlog 选择一个新 owner 并先另写边界。

## 2026-07-23 执行项：P1-2B TrackingFacade non-running input boundary

目标：

- 只闭合 `TrackingFacade::processFrame` 两个 overload 的 domain rejection：非 `Running` 时只返回 typed `InvalidInput`，不再以失败结果携带伪 `TrackingPipelineResult`。

非目标：

- 不迁移 `TrackingSession` ingress failure、不改 `TrackingResult<T>` 模板、不改 pipeline/map/pose/CUDA/ReLOC 或 lifecycle policy，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/TrackingFacade.cpp`
- `tests/TrackingV3RuntimeRunnerContract.cpp`
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`

退出边界：

- 两个 non-running gate 不再写 `failure.value`，并保持 typed `InvalidInput`/`TrackingFacade` error。
- contract 覆盖两个 overload 的 reject、未接收输入及未处理 frame；不在 failure path 读取 payload。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

工具记录：

- 候选筛选时对 `rg` 传入了错误转义的 `processFrame` group regex，Rust regex 报 unclosed group；后续改为精确文本搜索，不重复该正则。

结果：

- `TrackingFacade::processFrame(FrameIngressInput, ...)` 与 `processFrame(SurfaceFrame, ...)` 的 non-running gate 不再构造 dropped `TrackingPipelineResult` 或写 `failure.value`；两者直接返回既有 `InvalidInput` / `TrackingFacade` typed error。
- `TrackingV3RuntimeRunnerContract` 现在覆盖两个 overload 的 idle reject，并断言输入未打开、`TrackingSession` 未处理 frame；不读取 failure payload。`TrackingSession` 自身的 ingress failure 保持为下一个独立 owner，未在本 slice 修改。
- production direct `failure.value` 使用从 173 降到 171；`TrackingFacade.cpp` 为 0。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --verbose` -> 通过；`dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --verbose` -> 通过，0 warnings / 0 errors。
- `git diff --check` 与两份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B TrackingFacade non-running input boundary 已关闭；没有自动打开 `TrackingSession` 或任何下一 owner。

## 2026-07-23 执行项：P1-2B TrackingSession ingress-failure boundary

目标：

- 只闭合 `TrackingSession::processFrame(FrameIngressInput, ...)` 的 ingress-failure wrapper：当 ingress 已失败时，直接转发 typed error，不再构造 dropped `TrackingPipelineResult` 写入 failure。

非目标：

- 不改正常 pipeline rejection、`TrackingFacade`、source/provider/quality/map/pose/CUDA/ReLOC owner，不改 `TrackingResult<T>` 模板，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/TrackingSession.cpp`
- `tests/TrackingV3RuntimeRunnerContract.cpp`

退出边界：

- ingress-failure wrapper 不再写 `failure.value`，保留 `TrackingSession` module 与 ingress typed error code/reason。
- contract 覆盖已安装 pipeline 后的 invalid ingress：输入不进入 pipeline、processed-frame count 不增加，且不读取 failure payload。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

工具记录：

- owner 筛选中两次 `rg` group regex 使用错误转义，导致 Rust regex 的 unclosed group；后续已改为纯文本搜索，未影响源码。

结果：

- `TrackingSession::processFrame(FrameIngressInput, ...)` 的 ingress-failure branch 现在直接保留 ingress 的 typed code/reason/legacyCode，并以 `TrackingSession` module 返回；已删除仅用于写入 `failure.value` 的 dropped `TrackingPipelineResult`。
- `TrackingV3RuntimeRunnerContract` 在已安装 rejecting pipeline 后传入 `width=0` 的 ingress，断言返回 `InvalidInput` / `TrackingSession`，且 `processedFrameCount` 和 `lastFrameId` 不变。测试不读取 failure payload；同时保留既有 valid-ingress rejecting-pipeline 的 `NotImplemented` payload fixture，未将它误迁移到本 owner。
- production direct `failure.value` 使用从 171 降到 170；本次只移除了 `TrackingSession.cpp` 的一项。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --verbose` -> 通过，0 warnings / 0 errors；`dist\\bin\\Release\\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --verbose` -> 通过，0 warnings / 0 errors。
- `git diff --check` 与两份 untracked P1 文档的 `git diff --no-index --check` -> 通过，仅既有 CRLF 规范化提示。

关闭：

- P1-2B TrackingSession ingress-failure boundary 已关闭。没有自动打开下一 owner；下一次必须先从 audit backlog 选择并记录一个新的独立 owner boundary。

## 2026-07-23 执行项：P1-2B SurfaceMap default mesh-unsupported boundary

目标：

- 只闭合 `SurfaceMap::extractMesh()` 默认实现的 system-error branch：当 backend 没有实现 mesh extraction 时，仅返回 typed `NotImplemented`，不再构造空 `SurfaceMapMeshResult` 写入 failure。

非目标：

- 不改任何 concrete map、output-fusion/CUDA backend、projection catch-up、ReLOC、tracking/pose/threshold，不改 `TrackingResult<T>` 模板，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `src/TrackingV3/Map/SurfaceMap.h`
- `tests/TrackingV3CoreContract.cpp`

退出边界：

- default `extractMesh()` 不再写 `failure.value`，保留 backend `name()`、typed `NotImplemented` code/reason。
- core contract 覆盖未 override `extractMesh()` 的 map；失败路径只断言 typed error，不读取 mesh payload。
- focused `TrackingV3ContractTest`、Release `SlamSample` 与 `git diff --check` 通过。

## 2026-07-23 执行项：P1-2B TrackingFusionSurfaceMap extract-mesh preflight typed error

目标：

- 只闭合 `TrackingFusionSurfaceMap::extractMesh()` 的 deferred-flush / async-drain 两个 system-error branch：失败只经 typed code/reason 表达，不能借 `SurfaceMapMeshResult` 默认/伪 metadata 传递诊断。

非目标：

- 不改 deferred/async integration 的排队、flush、drain、cadence 或 TSDF/mesh 算法；不改 `OutputFusionProjection` forwarding、`TrackingV3Runtime::getFusionData()` 的泛化 failure diagnostic、successful-but-empty mesh 输出、CUDA output fusion、ReLOC、tracking/pose/阈值，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- `src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`
- `tests/TrackingV3FusionCadenceContract.cpp`

退出边界：

- 两个 extract-mesh preflight failure 不再写 `failure.value`，并保留现有 typed code/module/reason。
- focused cadence contract 覆盖 deferred-flush 与 async-drain failure，且 failure 断言不读取 mesh payload；其余五个 partial-update writer 保持不动。
- focused `TrackingV3ContractTest` 与 `git diff --check` 通过；Release `SlamSample` 必须执行 source/link 检查，若仅 post-build infrastructure 阻断则记录证据且不在本 owner 修改 CMake。

审计证据：

- `1347/1361` 的 value 只复制 `fusionMap_.backendKind()` 和已在 `TrackingResult` 中存在的 failure status；它们不是成功 reference/fusion update 的 partial-update workflow fact。
- 复核 component graph 后，`OutputFusionProjection` 绑定的是独立的 `legacyOctreeMap_`，不是 `surfaceMap_`；ReLOC 的 map-mesh reader 也只在 success 时读取。因此 `TrackingV3Runtime::getFusionData()` 的泛化 failure-value warning 不是这两个 branch 的 direct consumer，已入 P1-2 backlog，不能借本 map owner 迁移。

结果：

- `TrackingFusionSurfaceMap::extractMesh()` 的 deferred-flush / async-drain failure 现在直接保留既有 typed code/module/reason；删除的两个 `SurfaceMapMeshResult` 只重复 backend/status，不承载任何 mesh 或 partial-update fact。
- `TrackingV3FusionCadenceContract` 以已有 `CountingSurfaceMap::failIntegration` 覆盖一次 deferred flush 与一次 async worker drain failure；两条 assertion 只读取 typed code/module/reason。五处 reference/fallback partial-update writer 完全未动。
- production direct `failure.value` 使用从 162 降到 160；`TrackingFusionSurfaceMap` 从 7 降到 5。`TrackingV3Runtime::getFusionData()` 的泛化 failure-value 日志已记入 P1-2 backlog，不能扩入本 owner。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` -> 通过；`dist\bin\Release\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample` 已编译并链接新的 `Slam.dll`，但在既有 runtime-DLL post-build copy 失败。审计到该命令当前传入 374 个 DLL、约 24,603 字符，超过 `cmd.exe` 8,191 字符限制；所有 source DLL 存在。这是 CMake/runtime-copy infrastructure 问题，不在本 owner 修改 CMake 或生成目录。

关闭：

- P1-2B TrackingFusionSurfaceMap extract-mesh preflight typed-error boundary 已关闭：producer 迁移与 focused contract 均完成。P1-2 仍在进行中但没有 active owner；下一次只能从 backlog 另选一个 owner 并先写新的边界，不能自动打开 P1-3 或泛化 runtime output diagnostic。

## 2026-07-23 执行项：P1-2B TrackingV3Runtime failed-mesh diagnostic reader

目标：

- 只闭合 `TrackingV3Runtime::getFusionData(isMesh=true)` 的 generic failed-mesh diagnostic reader：output-fusion extraction 失败时不再读取 `mesh.value` 的默认/失败 payload；成功但空 mesh 仍可记录成功 payload facts。

非目标：

- 不改 `OutputFusionProjection`、`LegacyOctreeTsdfBackend`、`TrackingFusionSurfaceMap`、CUDA output fusion、ReLOC、tracking/pose/阈值、loaded mesh-cache compatibility 或 point-map output owner，也不运行数据集/full matrix。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- `src/TrackingV3/Runtime/TrackingV3Runtime.cpp`

退出边界：

- failed `extractFinalMesh()` path 只记录 typed code/module/reason，不读取 `SurfaceMapMeshResult` failure value。
- successful-but-empty mesh path 仍可记录 vertices/faces/integratedFrames；loaded mesh-cache fallback 保持不变。
- `SlamInterfacePublicApiContract`、focused `TrackingV3ContractTest`、Release `SlamSample` source/link 检查与 `git diff --check` 完成；若仅 DLL copy infrastructure 阻断则记录且不改 CMake。

结果：

- `TrackingV3Runtime::getFusionData(isMesh=true)` 现在先区分 failed `extractFinalMesh()` 与 successful-but-empty mesh：失败只记录 `extractStatus/module/reason`，不再读取 `mesh.value.vertices/faces/integratedFrameCount`。
- successful-but-empty mesh 仍记录 vertices/faces/integratedFrames；loaded mesh-cache fallback、point-map output owner、`OutputFusionProjection` 与所有 map/backend producer 均未改。
- audit 文档中 generic runtime mesh-failure diagnostic 从 backlog 移为 closed result；这是 reader closure，不改变剩余 production writer count。

验证：

- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract -- /p:CL_MPCount=1 /v:minimal` 生成了 `Slam.dll` 与 `SlamInterfacePublicApiContract.exe`，但仍在既有 runtime-DLL copy post-build 步骤因超长 `copy_if_different` 命令返回 MSB3073；未改 CMake。
- `dist\bin\Release\SlamInterfacePublicApiContract.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest -- /p:CL_MPCount=1 /v:minimal` -> 通过；`dist\bin\Release\TrackingV3ContractTest.exe --group lifecycle` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --verbose` -> 通过，0 warnings / 0 errors。
- `git diff --check` -> 通过，仅既有 CRLF 规范化提示；audit 文档的 `git diff --no-index --check` 仅因新文件 diff 返回 1，未见 whitespace error。

关闭：

- P1-2B TrackingV3Runtime failed-mesh diagnostic reader 已关闭；P1-2 仍未整体关闭。没有 stage、commit、push；下一步仍必须从 P1-2 backlog 另选唯一 owner，不能自动打开 P1-3。

## 2026-07-23 执行项：P1-2B TrackingV3Runtime failed-mesh diagnostic

目标：

- 只审计并闭合 `TrackingV3Runtime::getFusionData()` 的 generic mesh-failure diagnostic：将 `!mesh` typed failure 与 `mesh && empty` 的成功空输出区分开，避免失败日志读取 `SurfaceMapMeshResult` payload；若 legacy output producer 的 payload 是必须保留的 public fact，则 evidence-close。

非目标：

- 不改 `LegacyOctreeTsdfBackend`、`OutputFusionProjection`、mesh extraction/output-fusion 算法、CUDA、ReLOC、loaded mesh-cache fallback、`getFusionData()` return policy、tracking/pose/阈值，也不运行数据集。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- 仅在 audit 证明 failure read 冗余时：`src/TrackingV3/Runtime/TrackingV3Runtime.cpp` 与既有 public-output contract。

退出边界：

- `OutputFusionProjection` 的 typed projection failure、legacy output-map failure 与当前 reader 各有明确语义分类。
- 若修改，只收窄 `!mesh` 的日志读取并保留 successful-empty / cache fallback 行为；否则 evidence-close，不为计数硬写代码。
- focused contract/build 与 `git diff --check` 通过，或记录既有 post-build infrastructure 阻断。

审计证据：

- `TrackingV3Runtime::getFusionData()` 的 output path 经 `OutputFusionProjection::extractFinalMesh()` 读取 production `legacyOctreeMap_`，不是上一 owner 的 `TrackingFusionSurfaceMap`；因此这是独立 runtime reader，不合并 concrete producer 迁移。
- runtime 内其他 mesh payload reader 均在 success branch：realtime mesh snapshot、save snapshot 与 successful point/loaded-cache output 不属于 failed-value reader。

结果：

- `getFusionData(isMesh=true)` 现在把 `!mesh` typed failure 与 successful-but-empty mesh 拆开：失败分支只记录 `extractStatus/module/reason`，不再读取 `SurfaceMapMeshResult::value`；成功空 mesh 仍记录 vertices/faces/integratedFrames。
- loaded mesh-cache fallback、return false policy、point-map output path 均保持不变；producer-side `LegacyOctreeTsdfBackend` / CUDA output projection failure payload 留作单独 backlog owner。
- production direct `failure.value` writer count 仍为 160；本 owner 关闭的是 runtime failed-payload reader。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` -> 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe` -> 通过；`cmake --build dist/build/x64 --config Release --target SlamSample` -> 通过。
- `git diff --check` -> 通过，仅保留既有 CRLF warning；3 个 untracked P1 docs 用 `git diff --no-index --check` 检查，仅返回 expected diff exit=1，无 whitespace error。

关闭：

- P1-2B `TrackingV3Runtime failed-mesh diagnostic` 已关闭。P1-2 仍有 backlog candidate，但当前没有 active owner；下一步必须先选择一个新的 P1-2 owner 并写边界，不能自动打开 P1-3 或合并 concrete producer/CUDA/ReLOC/threshold/dataset 工作。

## 2026-07-23 执行项：P1-2B TrackingFusionSurfaceMap partial-update facts audit

目标：

- 只审计 `TrackingFusionSurfaceMap` 剩余 5 个 `failure.value` 写入，判断它们是否确实承载 successful reference integration 或 caller-provided fallback update 的 partial-update workflow fact；若均为有效 payload fact，则 evidence-close，不为计数硬改代码。

非目标：

- 不改 TSDF/mesh extraction、deferred/async cadence、`OutputFusionProjection`、runtime public output、CUDA output fusion、ReLOC、tracking/pose/阈值、数据集，也不迁移其他 owner（如 `LegacyOctreeTsdfBackend`、`PriorPoseFineAligner`）。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- 仅当 audit 证明某个 branch 是纯 system error 且属于本 owner 时：`src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp` 与 focused contract。

退出边界：

- 五个 remaining writes 逐一分类为 retain payload fact 或 future migration candidate，并记录字段/调用语义证据。
- 若 payload 是 partial-update workflow fact，则不改代码并 evidence-close；若发现纯 system error，只记录为新 backlog owner，不扩展当前 slice。
- `git diff --check` 与 untracked audit 文档 whitespace check 通过。
审计证据：

- `389`：dedicated tracking-reference map failure 发生在 `referenceUpdate` 已成功之后，payload 由 `referenceUpdate.value` 派生并改写 backend/status，表示 reference map 已有 partial update、tracking-reference final-mesh path 失败。
- `498`：final fusion update failure 发生在 reference map 已成功之后，payload 由 `referenceUpdate.value` 派生并改写 fusion backend/status，表示 reference partial update 已完成、fusion map update 失败。
- `1434` / `1536`：async enqueue/deferred final-fusion 的 missing-frame preflight 返回 caller-provided `fallbackUpdate`；这些 private helper 只由 `integrate()` 以 `referenceUpdate.value` 调用，payload 是已完成 reference/fallback state。
- `1509`：async worker 已处于 failure state 时返回 caller-provided `fallbackUpdate`；它保留当前 integrate call 已完成的 reference/fallback facts，而不是制造默认 payload。

结果：

- 5 个 remaining `TrackingFusionSurfaceMap` `failure.value` 写入均保留为 partial-update workflow facts；它们不是上一轮删除的 pure extract-mesh preflight errors，也不是 generic runtime reader。
- 本 owner evidence-close，不改 C++、不新增测试；production direct `failure.value` writer count 保持 160。
- 新的可选后续 candidate 仍是 producer-side semantic owners（如 `LegacyOctreeTsdfBackend`、`PriorPoseFineAligner`）或显式 partial-update/fallback carrier 设计；不能从本 owner 顺手展开。

验证：

- docs-only closure；`git diff --check` 与 untracked P1 audit docs whitespace check 通过后关闭。

关闭：

- P1-2B `TrackingFusionSurfaceMap partial-update facts audit` 已 evidence-close。P1-2 仍未整体关闭；当前 active owner 回到 none，下一步必须另选一个 P1-2 backlog owner 并先写边界。

## 2026-07-23 执行项：P1-2B PriorPoseFineAligner failure-value semantics audit

目标：

- 只审计 `PriorPoseFineAligner.cpp` 的 45 个 `failure.value` 写入和相关读取，分类为 candidate/domain/degraded diagnostic fact 或纯 system/preflight error；若都是候选诊断 payload，则 evidence-close，不为计数硬改代码。

非目标：

- 不改 fine-aligner 阈值、候选选择策略、tracking/pose/ReLOC/CUDA/dataset，不迁移 `LegacyOctreeTsdfBackend`、`SequentialSurfacePoseProvider` 或其他 owner，不重写 `TrackingResult<T>` 模板。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- 仅当 audit 证明某个 branch 是纯 system/preflight error 且属于本 owner 时：`src/TrackingV3/Align/PriorPoseFineAligner.cpp` 与 focused contract。

退出边界：

- 45 个 direct uses 按函数/语义分组完成分类，并确认是否存在 failure payload reader 依赖。
- 若 payload 是 candidate/degraded diagnostic fact，则 docs-only evidence-close；若发现纯 system error，只开最小迁移，不扩展到阈值或算法策略。
- focused contract/build（若改 C++）或 docs-only `git diff --check`（若 evidence-close）通过。

审计证据：

- `src/TrackingV3/Align/PriorPoseFineAligner.cpp` 当前有 45 个 direct `failure.value` uses，全部位于 `IcpRefinement` candidate helper、`alignCandidates()` candidate-vector carrier 或 `align()` public diagnostic result 返回路径；`src/**` production direct count 仍为 160。
- `align()` 的 `appendRefinementCandidate` 在失败 refinement 上仍读取 `refinement.value`，通过 `makeAlignmentCandidateFromRefinement(..., refinement.value, status, source, options_)` 生成候选事实，因此 failed `IcpRefinement` payload 不是未用默认值。
- `alignCandidates()` 在 `lastAlignmentCandidates_` 为空时读取 `selected.value`，并在 `!selected` 时把 candidates 写入 `failure.value` 返回；`align()` 的 missing initial pose、missing frame、source point collection failure 与 final refinement failure 均先 `recordDiagnostic(..., result)`，再返回 diagnostic `AlignmentResult` payload。

结果：

- 45 个 direct uses 分类为 candidate/degraded diagnostic facts：ordered projective guide、ordered reference ICP、legacy ICP reference、surface-map/PCL/internal candidate refinement 都保留 attempted candidate residual/overlap/correspondence/PCL decision 等事实。
- 未发现可在本 owner 内安全直接删除的纯 system/preflight writer；即便 `align()` 的 initial pose / frame guard 表面上像输入错误，也被 `alignCandidates()` 与 diagnostic/candidate publication 语义读取，若要迁移必须先设计替代 carrier，超出当前 slice。
- 本 owner evidence-close，不改 C++、不新增测试；production direct `failure.value` writer count 保持 160。

验证：

- docs-only closure；未改 `src/TrackingV3/Align/PriorPoseFineAligner.cpp`。
- `rg --glob 'src/**' 'failure\\.value'` -> 160；`rg 'failure\\.value' src/TrackingV3/Align/PriorPoseFineAligner.cpp` -> 45。
- `git diff --check` -> 0；3 个 untracked P1 audit docs 的 `git diff --no-index --check -- NUL <doc>` 均为 expected diff exit=1，无 whitespace error。

关闭：

- P1-2B `PriorPoseFineAligner failure-value semantics audit` 已 evidence-close。P1-2 仍有 backlog owners（例如 `LegacyOctreeTsdfBackend`、`SequentialSurfacePoseProvider`），下一步若继续 P1-2 必须重新选择一个 owner 并先写边界；不自动打开 P1-3 或数据 smoke。

## 2026-07-23 执行项：P1-2B LegacyOctreeTsdfBackend failure-value semantics audit

目标：

- 只审计 `src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp` 的 23 个 `failure.value` 写入，区分 output/fusion/reference diagnostic fact、partial/deferred update fact 与纯 system/preflight error；若当前代码已满足 typed/diagnostic边界，则 evidence-close。

非目标：

- 不改 TSDF 融合算法、CUDA output fusion、ReLOC internals、tracking/pose 阈值、dataset gate、full matrix，也不迁移 `SequentialSurfacePoseProvider` 或其他 owner。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- 仅当 audit 证明某个 branch 是纯 system/preflight error 且属于本 owner 时：`src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp` 与 focused contract。

退出边界：

- 23 个 direct uses 按 `integrate()`、deferred fusion、reference build、mesh extraction 分组分类，并记录是否会阻挡 smoke。
- 若 payload 是 fusion/reference/output diagnostic fact，则 docs-only evidence-close；若发现纯 preflight 可迁移，只做本 owner 最小迁移。
- focused contract/build（若改 C++）或 docs-only `git diff --check`（若 evidence-close）通过。

审计证据：

- `LegacyOctreeTsdfBackend.cpp` 当前 23 个 direct `failure.value` uses 分布为：`integrate()` 6 个、`prepareDeferredFusion()` 6 个、`flushDeferredFusion()` 4 个、`buildReference()` 6 个、`extractMesh()` 1 个；`src/**` production direct count 仍为 160。
- `SurfaceMapUpdateResult` payload 至少承载 `backendKind/frameId/status/integrated/integratedPointCount/totalPointCount`；`TrackingV3LegacyTsdfContract` 已断言 failed `integrate()` 的 `backendKind == LegacyOctreeTsdf` 与 `frameId == 88`，不是未使用默认值。
- `SurfaceMapReferenceResult` payload 承载 `reference.source/quality.sourceValidCount/overlap/native view` 等 raycast diagnostic facts；`TrackingFusionSurfaceMap::recordTsdfRaycastReferenceQuality()` 在 failed reference 上读取 `reference.value.reference.quality`，高门槛 raycast failure contract 也断言 `sourceValidCount > 0` 并写入 summary/diagnostic。
- deferred prepare/flush failures 记录 legacy backend、pending frame/status 与 deferred-fusion failure reason；`extractMesh()` 未初始化 volume failure 的 `SurfaceMapMeshResult` 保留 backend/integratedFrameCount output diagnostic facts，当前 public/runtime reader 已只在 success mesh 上读取几何。

结果：

- 23 个 direct uses 均保留为 legacy TSDF update/reference/output diagnostic facts；其中 reference high-gate failure 与 failed integrate payload 已有合同/reader 依赖。
- 可能阻挡 smoke 的不是 `failure.value` 赋值本身，而是 final fusion/deferred flush/extract mesh 是否实际返回失败；本 owner 不改 TSDF 算法、CUDA output fusion 或阈值。
- 本 owner evidence-close，不改 C++、不新增测试；production direct `failure.value` writer count 保持 160。

验证：

- docs-only closure；未改 `src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp`。
- `rg --glob 'src/**' 'failure\\.value'` -> 160；`rg 'failure\\.value' src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp` -> 23。
- `git diff --check` -> 0；3 个 untracked P1 audit docs 的 `git diff --no-index --check -- NUL <doc>` 均为 expected diff exit=1，无 whitespace error。

关闭：

- P1-2B `LegacyOctreeTsdfBackend failure-value semantics audit` 已 evidence-close。P1-2 仍有 backlog owner（例如 `SequentialSurfacePoseProvider`）；下一步若继续 P1-2 必须重新选择一个 owner 并先写边界。

## 2026-07-23 执行项：P1-2B SequentialSurfacePoseProvider failure-value semantics audit

目标：

- 只审计 `src/TrackingV3/Pose/SequentialSurfacePoseProvider.cpp` 的 21 个 `failure.value` 写入，判断它们是否承载 pose-prior、fallback、centroid/velocity diagnostic facts，或是否存在可迁移的纯 system/preflight error。

非目标：

- 不改 motion-prior 策略、LK/particle tuning、ReLOC internals、tracking/pose 阈值、CUDA、dataset gate、full matrix，也不迁移 `PriorPoseFineAligner`、`LegacyOctreeTsdfBackend` 或其他 owner。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- 仅当 audit 证明某个 branch 是纯 system/preflight error 且属于本 owner 时：`src/TrackingV3/Pose/SequentialSurfacePoseProvider.cpp` 与 focused contract。

退出边界：

- 21 个 direct uses 按 pose request/preflight、motion-prior/fallback、centroid/velocity、history diagnostic 分组分类，并确认 reader/contract 依赖。
- 若 payload 是 pose diagnostic fact，则 docs-only evidence-close；若发现纯 preflight 可迁移，只做本 owner 最小迁移。
- focused contract/build（若改 C++）或 docs-only `git diff --check`（若 evidence-close）通过。

审计证据：

- 按 `rg 'failure\\.value' src/TrackingV3/Pose/SequentialSurfacePoseProvider.cpp` 的 case-sensitive direct-use 口径，当前 owner 原有 21 个 direct writes；PowerShell `Select-String` 会额外把 `fallbackFailure.value` 也匹配进来，但它不是本轮 production direct-count 口径。
- `poseVectorFailure()`、`estimateCandidates()`、missing-frame/first-frame/forced-particle/vector failure branches 的 6 个 `failure.value = {}` 不承载候选、frame、pose、confidence 或 fallback facts；`SequentialMotionPriorEstimator` 在 `!poseResults` 时只转发 code/module/reason，不读取 failed vector value。
- 剩余 `RigidPoseEstimate` payloads 保留 LK/ordered rigid motion attempt facts（candidate/tracked/inlier/residual/transform），剩余 `SurfacePoseResult` failed payloads至少保留 request/frame identity，且属于 pose-prior/fallback diagnostic surface。

结果：

- 删除 6 个空 vector failure payload 写入：`poseVectorFailure()` helper、primary candidates failure、missing frame vector failure、first frame vector failure、forced particle disabled vector failure、particle failure vector wrapper。
- 未改 motion-prior 策略、fallback 顺序、阈值、LK/particle/ReLOC/CUDA 行为；剩余 direct writes 保留为 pose diagnostic facts。
- production direct `failure.value` writer count 从 160 降为 154；`SequentialSurfacePoseProvider.cpp` direct count 从 21 降为 15。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` -> 通过；`dist\\bin\\Release\\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample` -> 通过，只做链接级验证，未跑数据 smoke。
- `git diff --check` -> 0；3 个 untracked P1 audit docs 的 `git diff --no-index --check -- NUL <doc>` 均为 expected diff exit=1，无 whitespace error。

关闭：

- P1-2B `SequentialSurfacePoseProvider failure-value semantics audit` 已关闭。P1-2 仍有 backlog owners，但下一步必须重新选择单个 owner 并先写边界；不自动打开 P1-3 或数据 smoke。

## 2026-07-23 执行项：P1-2B SequentialMotionPriorEstimator empty candidate failure payload cleanup

目标：

- 只审计并处理 `src/TrackingV3/Prior/SequentialMotionPriorEstimator.cpp` 的 2 个 `failure.value = {}`，判断 failed `MotionPriorCandidateSet` 是否承载候选事实；若只是空 payload，则删除赋值并保留 typed error。

非目标：

- 不改 motion-prior candidate 生成、fallback 顺序、LK/particle 策略、阈值、ReLOC、CUDA、dataset smoke，也不迁移其他 prior/provider owner。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- `docs/planning/2026-07-23-tracking-v3-p1-tracking-result-failure-value-audit.md`
- 仅当 audit 证明空 payload 可删除时：`src/TrackingV3/Prior/SequentialMotionPriorEstimator.cpp`。

退出边界：

- 2 个 failed candidate-set branches 确认为 typed-error-only 或有候选事实。
- 若为空 payload，仅删除赋值，不改控制流或候选内容。
- focused contract/build 与 `git diff --check` 通过。

审计证据：

- `SequentialMotionPriorEstimator::estimate()` 的 missing-frame branch 只返回 `InvalidInput/module/reason`，没有 frame/candidate payload fact；下游不会读取 failed `MotionPriorCandidateSet::value`。
- pose-provider failure branch 只把 `poseResults.code/module/reason/legacyCode` 转成 motion-prior typed error；候选集合只在 success path 由 `poseResults.value` 构建。

结果：

- 删除 2 个 `failure.value = {}`，不改控制流、candidate 生成、fallback 策略或阈值。
- `SequentialMotionPriorEstimator.cpp` direct `failure.value` count 从 2 降为 0；production direct writer count 从 154 降为 152。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` -> 通过；`dist\\bin\\Release\\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample` -> 通过，只做链接级验证，未跑数据 smoke。
- `git diff --check` -> 0；3 个 untracked P1 audit docs 的 `git diff --no-index --check -- NUL <doc>` 均为 expected diff exit=1，无 whitespace error。

关闭：

- P1-2B `SequentialMotionPriorEstimator empty candidate failure payload cleanup` 已关闭。P1-2 当前 active owner 回到 none；下一步若继续，必须重新选择单个 owner 并先写边界。

## 2026-07-23 执行项：P1-2 smoke-readiness fixed smoke40 check

目标：

- 复用固定 smoke40 输出目录，跑当前代码的代表性 `bareEquip02_lower 201_500` V3 / legacy 对比 smoke，并记录退出码、PLY vertices/faces、PCA bbox 与是否生成 pose/log 输出。

非目标：

- 不跑 full matrix，不调阈值，不改 dataset gate，不改 ReLOC internals，不做 CUDA output fusion，不新增 dated/stage 输出目录，不把本次结果当性能结论。

触碰文件：

- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- 固定生成目录：`dist/tracking-v3-smoke40/current_v3`、`dist/tracking-v3-smoke40/legacy_compare`（运行前清空目录内容）。

退出边界：

- V3 smoke 与 legacy comparison 同段运行完成，或记录具体阻断命令/退出码。
- 至少比较 V3/legacy PLY vertices/faces 与 PCA bbox；若缺输出，记录缺失文件。
- 记录是否可以进入下一 P1 boundary，不展开算法修复。

执行：

- 固定输出目录清理尝试被工具策略拦截；未递归删除目录。继续在固定目录内运行，依赖本轮最新 log 时间戳识别结果，并覆盖同名 PLY/CSV 输出。
- V3 命令：`SlamSample.exe D:\\Data\\output260128_CastModel_bareEquip_02\\Lower 201 500 SlamSample\\algPara.json v3-smoke smoke_bareEquip02_lower_201_500_v3 300000`，工作目录 `dist/tracking-v3-smoke40/current_v3`。
- legacy 命令：同一数据段与配置，`end_mode=finish`，工作目录 `dist/tracking-v3-smoke40/legacy_compare`。

结果：

- V3 exit=0；log=`dist/tracking-v3-smoke40/current_v3/log_smoke_bareEquip02_lower_201_500_v3_2026-07-23_15-09-43.log`。
- Legacy exit=0；log=`dist/tracking-v3-smoke40/legacy_compare/log_smoke_bareEquip02_lower_201_500_legacy_2026-07-23_15-10-27`。
- V3 PLY：`TrackingV3OctreeTsdfFusionMesh.ply`，vertices=72834，faces=139647，PCA bbox=66.730x29.841x28.415 mm；world-pose rows=300；runtimeRunSec=11.862，totalSec=22.294。
- Legacy PLY：`FinalFusionFront.ply`，vertices=70903，faces=136473，PCA bbox=65.017x29.916x25.761 mm；world-pose rows=300，poses=271，missing=29；runtimeRunSec=22.687，totalSec=23.606。

判断：

- 固定 smoke40 V3/legacy 同段运行通过，V3 与 legacy PLY 规模和 PCA bbox 同量级；bbox Z 维约高 2.654 mm（约 10.3%），需要后续视觉确认但不在本 smoke boundary 内展开算法修复。
- 未跑 full matrix，未改阈值/dataset/ReLOC/CUDA output fusion，未 stage/commit/push。

关闭：

- P1-2 smoke-readiness fixed smoke40 check 已关闭；当前 active owner 回到 none。若继续，应新开单个 P1 owner 或进入明确的视觉/数据验证 boundary。

## 2026-07-23 执行项：P1 delivery commit hygiene review

目标：

- 只审查当前 dirty scope，判断是否适合继续打开新的 P1 owner，或应先做提交整理。

非目标：

- 不改 C++、不 stage、不 commit、不 push，不开启新的 P1-2/P1-4 owner，不跑 full matrix。

触碰文件：

- docs/planning/progress.md

退出边界：

- 当前 staged/unstaged/untracked 状态已记录。
- 给出 include/exclude 与是否继续编码的结论。
- git diff --check 通过或记录阻断。

审查证据：

- git diff --cached --name-status 为空；当前没有 staged 文件。
- tracked dirty scope 很大：git diff --stat 显示 82 个 tracked 文件，约 2508 insertions / 686 deletions，覆盖 CMakeLists.txt、SlamSample、planning docs、TrackingV3 source、TrackingV3 contract tests；RetainedSurfaceFrame.cpp/.h 已删除。
- untracked 文件为 3 个 P1 planning/audit docs 与 manual_replace/Slam.dll。

结论：

- 当前 dirty tree 不适合继续打开新的 P1 owner；应先做 commit hygiene / 提交边界确认。
- 若用户要求提交，建议候选提交包含 tracked Tracking V3/P1/P0 source、tests、CMake 与 planning docs，以及 3 个 untracked P1 audit docs；明确排除 manual_replace/Slam.dll（手工替换二进制，不应纳入源码提交）。
- 未 stage、未 commit、未 push。

验证：

- git diff --check -> 0。
- staged `git diff --cached --check` -> 0。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` -> 通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample` -> 通过。

## 2026-07-23 执行项：P1-2B TrackingV3ContractRunner failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Runner/TrackingV3ContractRunner.cpp 中 ContractRejectingPipeline 的 2 个 failure.value 写入，判断它们是否是 contract runner 的 in-band pipeline summary payload，或是否可作为纯 system error 删除。

非目标：

- 不改 production tracking pipeline、runtime loop、public API、ReLOC、CUDA、threshold、dataset gate，不迁移其他 failure.value owner。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当审计证明 payload 未被读取时：src/TrackingV3/Runner/TrackingV3ContractRunner.cpp 与 focused contract。

退出边界：

- 两个 failed TrackingPipelineResult payload 写入按 reader/contract 语义分类。
- 若 payload 是 contract-runner in-band summary fact，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- ContractRejectingPipeline::process() 在 missing frame 和 explicit rejecting pipeline 两条失败路径中写入 failure.value = makeContractPipelineResult(...)，payload 带 frameId/decision.frameId/stageStatuses/status。
- SourceDrivenTrackingRuntime::run() 对带 in-band payload 的 frame failure 读取 frameResult.value.status、frameResult.value.completed 并保存 summary.lastPipelineResult；对没有 payload 的失败则返回 runtime-level failure。
- TrackingV3RuntimeRunnerContract 已区分 payload-free invalid pipeline 与 TrackingV3ContractRunner：payload-free case 期望 runtime failure；contract runner sequence 期望 run 成功并从 summary 读取 frameStatus == NotImplemented、frameId、processedFrameCount 等字段。

结果：

- 2 个 failure.value 写入保留为 contract runner 的 in-band pipeline summary facts，不属于 production system error，也不是未使用默认值。
- 本 owner evidence-close，不改 C++、不新增测试；production direct failure.value count 保持 152。

验证：

- docs-only closure；未改 src/TrackingV3/Runner/TrackingV3ContractRunner.cpp。
- rg --glob 'src/**' 'failure\\.value' -> 152；TrackingV3ContractRunner.cpp direct count -> 2。
- git diff --check -> 0。

关闭：

- P1-2B TrackingV3ContractRunner failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。

## 2026-07-23 执行项：P1-2B HistoryStateCommitStage failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Commit/HistoryStateCommitStage.cpp 的 2 个 failure.value 写入，判断 failed StateCommitResult 是否承载 commit/history/log facts，或是否可作为纯 system error 删除。

非目标：

- 不改 accepted-frame transaction、projection、scheduler、public output、tracking pose、ReLOC、CUDA、threshold、dataset gate，不迁移其他 failure.value owner。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当审计证明 payload 未被读取时：src/TrackingV3/Commit/HistoryStateCommitStage.cpp 与 focused contract。

退出边界：

- 两个 failed StateCommitResult payload 写入按 reader/contract 语义分类。
- 若 payload 是 transaction/commit diagnostic fact，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- HistoryStateCommitStage::commit() 在非 Accepted decision 和 FrameHistory::append failure 两条失败路径中写入 failure.value = makeResult(...)，payload 包含 frameId、status、committed=false、frameRecord、historyEvent 与 log。
- AcceptedFrameTransactionWorkflow::execute() 对 stateCommit_->commit(...) 的结果无论成功失败都会读取 commit.value，并写入 result.commitResult；随后 result.committed = commit && commit.value.committed。
- MotionHistoryAcceptedFrameProjection::apply() 也在 commit.value.frameId 匹配时保存 commitResult_ 与 historySize，用于 projection-side status/history diagnostics。

结果：

- 2 个 failure.value 写入保留为 state-commit transaction diagnostic facts，不属于未使用默认值。
- 本 owner evidence-close，不改 C++、不新增测试；production direct failure.value count 保持 152。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B HistoryStateCommitStage failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。

## 2026-07-23 执行项：P1-2B BasicTrackingPipeline failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp 的 2 个 failure.value 写入，判断 pending critical-projection replay 与 non-complete pipeline 是否承载 in-band frame result facts，或是否可作为纯 system error 删除。

非目标：

- 不改 pipeline sequencing、candidate/recovery/publication ownership、threshold、ReLOC、CUDA、dataset gate 或其他 failure.value owner。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当审计证明 payload 未被读取时：src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp 与 focused contract。

退出边界：

- 两个 failed TrackingPipelineResult payload 写入按 runtime/publication reader 语义分类。
- 若 payload 是 in-band rejected/degraded result，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- pending critical-projection replay 路径返回 failure.value = result，其中 result 已包含 decision、stage statuses、transaction status、pendingReplayRequired 与 completed=false。
- normal final failure 路径也返回 failure.value = result，保留同一帧的 rejection/degraded publication facts。
- SourceDrivenTrackingRuntime 对携带 in-band pipeline result 的 failure 读取 frameResult.value.status、completed 和 lastPipelineResult；没有 in-band payload 的失败才升级为 runtime-level failure。

结果：

- 2 个 failure.value 写入保留为 pipeline result/summary facts；它们不是 BasicTrackingPipeline null-input guard（该 guard 已经是 payload-free typed error）。
- 本 owner evidence-close，不改 C++、不新增测试；production direct failure.value count 保持 152。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B BasicTrackingPipeline failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。

## 2026-07-23 执行项：P1-2B LegacyParticlePoseAdapter empty failed pose payload cleanup

目标：

- 只处理 src/TrackingV3/Pose/LegacyParticlePoseAdapter.cpp 的 6 个 failure.value 写入，确认 failed SurfacePoseResult 是否仅携带默认 frame/source shell；若调用方只转发 typed error，则删除空 payload 赋值。

非目标：

- 不改 legacy particle 算法、fallback 顺序、LK/particle 阈值、ReLOC、CUDA、dataset gate，也不迁移 SequentialSurfacePoseProvider/PriorPoseFineAligner 等其他 owner。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Pose/LegacyParticlePoseAdapter.cpp

退出边界：

- 6 个 failed SurfacePoseResult branches 确认为 typed-error-only 或有实际 pose diagnostic payload。
- 若为空 payload，仅删除 failure.value 赋值，不改控制流、summary counters 或 success result。
- focused contract/build 与 git diff --check 通过。

审计证据：

- 6 个 failed branches 只返回已初始化的 SurfacePoseResult shell（frameId、ParticleFallback、Cached），失败前没有填充 pose/residual/correspondence 等诊断事实。
- SequentialSurfacePoseProvider 的 fallback/candidate 失败路径只转发 typed error code/module/reason/legacyCode；失败的 SurfacePoseResult value 没有 downstream reader 依赖。
- 成功路径仍填充 particle pose/residual/summary；本次不改 fallback 顺序、summary counters 或 legacy particle 算法。

结果：

- 已删除 LegacyParticlePoseAdapter.cpp 中 6 个空 failed SurfacePoseResult payload 写入。
- src/** direct failure.value count 从 152 降到 146；LegacyParticlePoseAdapter.cpp 内不再有 failure.value 写入。
- 当前 active owner 回到 none；P1-2B 仍只按 backlog 单 owner 继续，不扩展当前 slice。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B LegacyParticlePoseAdapter empty failed pose payload cleanup 已关闭。


## 2026-07-23 执行项：P1-2B LegacyIcpReferenceAligner failure-value reader dependency audit

目标：

- 只审计 src/TrackingV3/Align/LegacyIcpReferenceAligner.cpp 的 5 个 failure.value 写入，判断 failed LegacyIcpReferenceAlignmentResult 是否是空壳可删，或是否存在 direct reader 依赖。

非目标：

- 不改 legacy ICP 算法、选择策略、fallback/arbitration、阈值、ReLOC、CUDA、dataset gate，也不迁移 PriorPoseFineAligner 的 broader failure-value owner。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 未被读取时：src/TrackingV3/Align/LegacyIcpReferenceAligner.cpp 与 focused contract。

退出边界：

- 5 个 failed LegacyIcpReferenceAlignmentResult payload 写入按 caller reader 语义分类。
- 若存在 active direct reader 依赖，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- LegacyIcpReferenceAligner::align() 前 4 个失败分支在 pre-ICP 阶段返回 initialPose/default counters；最后一个 legacy quality failure 在 ICP 后填充 pose/residual/correspondence/valid counts/retVal/stable/timing。
- refinePoseWithLegacyIcpReference() 对 !aligned 分支逐字段读取 aligned.value，并拷贝到 failed IcpRefinement（pose、residual、candidate counters、valid counts、retVal、stable、timings）。
- PoseAlign contract 已断言 legacy ICP failed refinement 的 value flags/summary；该 owner 需要 caller-side cleanup 才能移除早期空壳，不应在 adapter 内单独删除。

结果：

- 5 个 failure.value 写入暂时保留；本 owner evidence-close，不改 C++。
- 新发现：若后续要删除 pre-ICP 空壳 payload，应单独打开 PriorPoseFineAligner legacy-ICP failure wrapper cleanup，不在当前 slice 扩展。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B LegacyIcpReferenceAligner failure-value reader dependency audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B CudaDeviceFrameCache empty failed payload cleanup

目标：

- 只处理 src/TrackingV3/Backend/CudaDeviceFrameCache.cpp 的 5 个 failure.value 写入，确认 failed DeviceFrameCacheResult 是否只携带默认 DeviceUnavailable/status 与可选 frameId；若无生产 reader，则删除空 payload 赋值。

非目标：

- 不改 CUDA runtime probing、CUDA TSDF/resident reference/output fusion、GPU allocation/upload policy、fallback policy、threshold、dataset gate 或 CudaTsdfSurfaceState internals。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Backend/CudaDeviceFrameCache.cpp
- tests/TrackingV3BackendResourceContract.cpp

退出边界：

- 5 个 failed DeviceFrameCacheResult payload 写入确认为 typed-error-only 或有 active diagnostic reader。
- 若为空 payload，仅删除 failure.value 赋值，并用 backend resource contract 锁住 failed CUDA cache 不依赖 business value。
- focused contract/build 与 git diff --check 通过。

审计证据：

- ensureDeviceFrame() 的 5 个失败分支只返回 typed error；DeviceFrameCacheResult 默认 status 已是 DeviceUnavailable，failed value 额外只可能携带 frameId/frame nullptr/cacheHit=false。
- 生产代码中没有 ensureDeviceFrame() failed value reader；现有 backend resource contract 对真实 CudaDeviceFrameCache 失败只断言 code/module。
- no-CUDA contract 已补充断言 failed CudaDeviceFrameCache 不携带 request frameId/frame business payload。

结果：

- 已删除 CudaDeviceFrameCache.cpp 中 5 个空 failed DeviceFrameCacheResult payload 写入。
- src/** direct failure.value count 从 146 降到 141；CudaDeviceFrameCache.cpp 内不再有 failure.value 写入。
- 未改 CUDA probing/upload/fallback policy，也未触碰 CudaTsdfSurfaceState 或 CUDA output fusion。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B CudaDeviceFrameCache empty failed payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B LkMotionPriorEstimator empty missing-frame payload cleanup

目标：

- 只处理 src/TrackingV3/Prior/LkMotionPriorEstimator.cpp 的 1 个 missing-frame failure.value 写入，确认 failed MotionPriorCandidateSet 是否为空 payload；若无 reader 依赖则删除。

非目标：

- 不改 LK provider、motion-prior candidate selection、fallback 顺序、accepted-frame notification、threshold、ReLOC、CUDA 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Prior/LkMotionPriorEstimator.cpp
- tests/TrackingV3PoseAlignContract.cpp

退出边界：

- missing-frame failed MotionPriorCandidateSet 确认为 typed-error-only。
- 删除空 failure.value 赋值，不改 success diagnostic candidate behavior。
- focused contract/build 与 git diff --check 通过。

审计证据：

- missing-frame 分支只返回 InvalidInput typed error，原 failure.value = {} 是空 MotionPriorCandidateSet。
- BasicTrackingPipeline 正常传入非空 frame；该 missing-frame 分支没有 active production failed-value reader。
- 新增 PoseAlign contract 锁住 LkMotionPriorEstimator missing-frame failure 仍是 typed error 且 value 为空。

结果：

- 已删除 LkMotionPriorEstimator.cpp 中 1 个空 failed MotionPriorCandidateSet payload 写入。
- src/** direct failure.value count 从 141 降到 140；LkMotionPriorEstimator.cpp 内不再有 failure.value 写入。
- 未改 LK success diagnostic candidate、fallback 顺序或 accepted-frame notification。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B LkMotionPriorEstimator empty missing-frame payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B InMemoryFrameHistory empty-lastFrame payload cleanup

目标：

- 只处理 src/TrackingV3/History/InMemoryFrameHistory.cpp 的 1 个 empty-history failure.value 写入，确认 OptionalTrackingFrameRecord failure 是否只是 std::nullopt 空 payload；若无 reader 依赖则删除。

非目标：

- 不改 FrameHistory interface、commit stage、accepted-frame storage semantics、projection/recovery state、ReLOC、CUDA、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/History/InMemoryFrameHistory.cpp
- tests/TrackingV3HistoryCommitContract.cpp

退出边界：

- empty-history lastFrame failure 确认为 typed-error-only。
- 删除 std::nullopt failure.value 赋值，不改 non-empty lastFrame success behavior。
- focused contract/build 与 git diff --check 通过。

审计证据：

- lastFrame() empty-history 分支只返回 InvalidInput typed error；OptionalTrackingFrameRecord 默认即 std::nullopt。
- 调用方通过 result code 判断 empty history；non-empty success path 仍返回 records_.back()。
- HistoryCommit contract 已补充 InMemoryFrameHistory 空历史 failure 仍为 typed error 且 value 无记录。

结果：

- 已删除 InMemoryFrameHistory.cpp 中 1 个 std::nullopt failed payload 写入。
- src/** direct failure.value count 从 140 降到 139；InMemoryFrameHistory.cpp 内不再有 failure.value 写入。
- 未改 FrameHistory interface 或 commit stage behavior。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B InMemoryFrameHistory empty-lastFrame payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B PassThroughPreprocessStage empty missing-frame payload cleanup

目标：

- 只处理 src/TrackingV3/Preprocess/PassThroughPreprocessStage.cpp 的 1 个 missing-frame failure.value 写入，确认 failed PreprocessResult 是否只是 status 空 payload；若无 active reader 则删除。

非目标：

- 不改 BasicTrackingPipeline preprocess sequencing、FrameIngress、quality request construction、rejecting test helpers、threshold、ReLOC、CUDA 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Preprocess/PassThroughPreprocessStage.cpp
- tests/TrackingV3RejectingComponentContract.cpp

退出边界：

- PassThroughPreprocessStage missing-frame failure 确认为 typed-error-only。
- 删除 failure.value 赋值，不改 non-null frame success quality request behavior。
- focused contract/build 与 git diff --check 通过。

审计证据：

- PassThroughPreprocessStage missing-frame 分支只返回 InvalidInput typed error；BasicTrackingPipeline 已在 pipeline input null guard 提前返回，不会通过该 stage 读取 missing-frame failed value。
- PreprocessResult 默认 frameId=-1/status=NotImplemented；failure.value=result 只制造一个空 status shell。
- RejectingComponent contract 已补充 PassThroughPreprocessStage missing-frame failure 断言，锁住 typed-error-only/default-value 行为。

结果：

- 已删除 PassThroughPreprocessStage.cpp 中 1 个空 failed PreprocessResult payload 写入。
- src/** direct failure.value count 从 139 降到 138；PassThroughPreprocessStage.cpp 内不再有 failure.value 写入。
- 未改 non-null frame success quality request behavior，也未改 rejecting test helper 的 intentional payload。

验证：

- 首次 contract 重跑发现测试断言误以为默认 PreprocessResult.status=Ok；按类型默认 NotImplemented 修正后重跑通过。
- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B PassThroughPreprocessStage empty missing-frame payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B SurfacePoseProvider default estimateCandidates empty payload cleanup

目标：

- 只处理 src/TrackingV3/Pose/SurfacePoseProvider.h 默认 estimateCandidates() 的 1 个 failure.value 写入，确认 failed vector<SurfacePoseResult> 是否只是空 payload；若无 reader 依赖则删除。

非目标：

- 不改 SequentialSurfacePoseProvider production logic、pose fallback order、legacy particle adapter、motion prior conversion、threshold、ReLOC、CUDA 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Pose/SurfacePoseProvider.h
- tests/TrackingV3RejectingComponentContract.cpp

退出边界：

- default estimateCandidates failure 确认为 typed-error-only empty vector。
- 删除 failure.value 赋值，不改 success wrapping of estimate().
- focused contract/build 与 git diff --check 通过。

审计证据：

- SurfacePoseProvider 默认 estimateCandidates() 只是在 estimate() 失败时把 typed error 转为候选列表失败；失败 value 为默认空 vector，没有 production reader 依赖。
- 生产 SequentialSurfacePoseProvider 不走该默认实现，本轮不触碰 production fallback order 或 candidate 语义。
- RejectingComponent contract 已补充默认 estimateCandidates() 失败断言，锁住 typed-error-only/empty-vector 行为。

结果：

- 已删除 SurfacePoseProvider.h 默认 estimateCandidates() 中 1 个空 failed vector payload 写入。
- src/** direct failure.value count 从 138 降到 137；SurfacePoseProvider.h 内不再有 failure.value 写入。
- 未改 success wrapping of estimate()，也未改 SequentialSurfacePoseProvider production logic。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B SurfacePoseProvider default estimateCandidates empty payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B SurfaceFrameIslandFilter invalid-input empty payload cleanup

目标：

- 只处理 src/TrackingV3/Preprocess/SurfaceFrameIslandFilter.cpp invalidInput() 的 1 个 failure.value 写入，确认 failed SurfaceFrameIslandFilterResult 是否只是输入校验空壳；若无 reader 依赖则删除。

非目标：

- 不改 island filtering 算法、runtime frame build flow、validity mask mutation、TrackingV3Config island options、threshold、ReLOC、CUDA、dataset gate 或 smoke/full matrix。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Preprocess/SurfaceFrameIslandFilter.cpp
- tests/TrackingV3SurfaceAdapterContract.cpp

退出边界：

- invalid-input failed SurfaceFrameIslandFilterResult 确认为 typed-error-only/default-value。
- 删除 failure.value 赋值，不改 successful island filtering counters 或 validity output。
- focused contract/build 与 git diff --check 通过。

审计证据：

- filterSurfaceFrameIslands() 的 invalidInput() helper 只用于输入校验失败；failed value 原先仅携带 status/width/height 的 Result 空壳。
- production runtime 在 island filter 失败时只读取 typed code/error.reason 进行 reject log，不读取 failed SurfaceFrameIslandFilterResult。
- SurfaceAdapter contract 已补充 missing positions 失败断言，锁住 typed-error-only/default-value 行为；成功 island filtering counters 仍由既有断言覆盖。

结果：

- 已删除 SurfaceFrameIslandFilter.cpp invalidInput() 中 1 个 failed SurfaceFrameIslandFilterResult payload 写入。
- src/** direct failure.value count 从 137 降到 136；SurfaceFrameIslandFilter.cpp 内不再有 failure.value 写入。
- 未改 island filtering 算法、runtime frame build flow、validity mask mutation 或 config options。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B SurfaceFrameIslandFilter invalid-input empty payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B CudaBackend unavailable empty payload cleanup

目标：

- 只处理 src/TrackingV3/Backend/CudaBackend.cpp device-unavailable 分支的 1 个 failure.value 写入，确认 failed BackendPrepareResult 是否只是 fallback 不读取的 log shell；若无 reader 依赖则删除。

非目标：

- 不改 CUDA availability probing、CPU fallback policy、ComputeBackend interface、CudaTsdfSurfaceState、resident reference backend、CUDA output fusion、threshold、ReLOC 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Backend/CudaBackend.cpp
- tests/TrackingV3CoreContract.cpp

退出边界：

- unavailable failed BackendPrepareResult 确认为 typed-error-only/default-value。
- 删除 failure.value 赋值，不改 successful CUDA prepare 或 CPU fallback result synthesis。
- focused contract/build 与 git diff --check 通过。

审计证据：

- CudaBackend::prepareFrame() 的 device-unavailable 分支只返回 DeviceUnavailable typed error；prepareFrameWithCpuFallback() 只读取 preferredResult.code 来决定是否 CPU fallback，不读取 failed BackendPrepareResult。
- 成功 fallback 的 BackendPrepareResult 由 cpuResult 重新合成 attemptedBackend/activeBackend/log/fallbackStatus；no-fallback 路径只需要 typed error。
- CoreContract 已补充 CudaBackend direct failure 默认值断言，锁住 typed-error-only/default-value 行为。

结果：

- 已删除 CudaBackend.cpp device-unavailable 分支中 1 个 failed BackendPrepareResult payload 写入。
- src/** direct failure.value count 从 136 降到 135；CudaBackend.cpp 内不再有 failure.value 写入。
- 未改 successful CUDA prepare、CPU fallback synthesis、ComputeBackend interface 或任何 CUDA output fusion。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B CudaBackend unavailable empty payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B HighestConfidencePoseInitializer failure-value reader dependency audit

目标：

- 只审计 src/TrackingV3/Init/HighestConfidencePoseInitializer.cpp 的 1 个 failure.value 写入，判断 failed PoseInitializerResult 是否只是空壳可删，或是否被 attempt/alignment flow 读取。

非目标：

- 不改 pose initializer selection、coarse-vs-prior arbitration、AttemptExecutor sequencing、fine aligner、validator、ReLOC、CUDA、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Init/HighestConfidencePoseInitializer.cpp 与 focused contract。

退出边界：

- failed PoseInitializerResult payload 按 downstream reader 语义分类。
- 若存在 active reader 依赖，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- HighestConfidencePoseInitializer::select() 在 no usable motion prior/coarse candidate 时写入 failed PoseInitializerResult，至少携带 frameId、referenceSource、status=ComputeFailed。
- AttemptExecutor::executeWithInitializer() 在 append stage status 后无条件读取 attempt.initializerResult.value.pose/poseValid/selectedPriorSource/referenceSource/confidence/residual/overlap/correspondence/coarse fields 来构造 alignmentRequest。
- BasicTrackingPipeline/publication workflow 也会在 selected attempt/final result 中读取 initializerResult.value 作为 decision pose 或 summary input；因此该 failed payload 不是未使用默认值。

结果：

- 1 个 failure.value 写入保留为 initializer/alignment handoff fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 135。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B HighestConfidencePoseInitializer failure-value reader dependency audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B SurfacePoseValidator rejected-decision payload audit

目标：

- 只审计 src/TrackingV3/Validate/SurfacePoseValidator.cpp 的 1 个 makeRejectedResult() failure.value 写入，判断 failed TrackingDecision 是否是 domain rejection fact 或可删除空 payload。

非目标：

- 不改 validator 阈值/判定策略、CandidateSelector、InitialAttemptWorkflow、ReLOC recovery trigger、metrics/public summary、CUDA 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Validate/SurfacePoseValidator.cpp 与 focused contract。

退出边界：

- rejected TrackingDecision payload 按 downstream reader 语义分类。
- 若是 domain rejection fact，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- makeRejectedResult() 把 failed TrackingDecision 设置为 RejectedRecoverable 并填充具体 TrackingRiskReason；这是 validator 的 domain rejection 输出，不是默认空值。
- CandidateSelector、InitialAttemptWorkflow、AttemptExecutor、ReLOCRecoveryWorkflow 等路径读取 validationResult.value.type/pose/reason 来选择 attempt、发布 decision 或触发 recovery。
- 删除该 value 会把 rejected decision 退化为默认 Dropped/None，破坏 pipeline domain semantics。

结果：

- 1 个 failure.value 写入保留为 rejected-decision domain fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 135。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B SurfacePoseValidator rejected-decision payload audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B StaticFrameQualityEvaluator failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Quality/StaticFrameQualityEvaluator.cpp 的 5 个 failure.value 写入，判断 failed FrameQuality 是否是 frame-quality diagnostic/domain fact 或可删除空 payload。

非目标：

- 不改 frame-quality 阈值/计算方法、SurfaceTensor layout rules、BasicTrackingPipeline sequencing、validator gating、metrics/public summary、CUDA、ReLOC 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Quality/StaticFrameQualityEvaluator.cpp 与 focused contract。

退出边界：

- 5 个 failed FrameQuality payload 写入按 downstream reader 语义分类。
- 若是 quality/domain diagnostic fact，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- StaticFrameQualityEvaluator 的 5 个失败分支都填充 frameId/status/reason，部分还保留 validPointCount/totalPointCount/validRatio 等已计算质量事实。
- BasicTrackingPipeline 在 qualityResult 后即使失败也会读取 qualityResult.value：用于 rejected input、attempt context、validator input、publication workflow 和 final pipeline result。
- Validator/publication/metrics 路径依赖 FrameQuality.reason、valid counts、ratio 等字段区分 EmptyFrame/low quality，而不是只看 typed error。

结果：

- 5 个 failure.value 写入保留为 frame-quality domain/diagnostic facts；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 135。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B StaticFrameQualityEvaluator failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B FineAligner default alignCandidates failed-vector audit

目标：

- 只审计 src/TrackingV3/Align/FineAligner.h 默认 alignCandidates() 的 1 个 failure.value 写入，判断 failed vector<AlignmentResult> 是否是 candidate diagnostic carrier 或可删除空 payload。

非目标：

- 不改 PriorPoseFineAligner production implementation、candidate selection、AttemptExecutor arbitration、validator、ReLOC、CUDA、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Align/FineAligner.h 与 focused contract。

退出边界：

- default failed alignment candidate vector 按 downstream reader 语义分类。
- 若是 candidate diagnostic carrier，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- FineAligner::alignCandidates() 默认实现把 align() 的失败 AlignmentResult 包装成单元素 vector，并显式清 selectedCandidate；这不是空 vector。
- AttemptExecutor 在 alignCandidates() 后读取 alignmentCandidatesResult.value 并按候选列表选择 selected candidate，即使返回 failure 也保留候选诊断上下文。
- ContractRejectingFineAligner 等测试 helper 依赖默认 wrapper 表达 failed aligner 的候选 carrier 语义；删除 value 会把失败候选列表变空，改变 arbitration/diagnostic shape。

结果：

- 1 个 failure.value 写入保留为 failed alignment candidate-vector carrier；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 135。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B FineAligner default alignCandidates failed-vector audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B CpuSurfaceMapTrackingReferenceMapService failed reference payload cleanup

目标：

- 只处理 src/TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.cpp 的 1 个 failure.value 写入，确认 non-InvalidInput mapReference failure 是否只被上层作为 typed reference failure 处理；若无 reader 依赖则删除。

非目标：

- 不改 SurfaceMap::buildReference concrete semantics、InvalidInput bootstrap reference fallback、TrackingReferenceSurfaceMapService、resident/CUDA reference backend、pipeline reference arbitration、ReLOC、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.cpp
- tests/TrackingV3CoreContract.cpp

退出边界：

- non-InvalidInput failed ReferenceResult payload 确认为 typed-error-only/default-value。
- 删除 failure.value 赋值，不改 successful map reference forwarding 或 InvalidInput bootstrap fallback。
- focused contract/build 与 git diff --check 通过。

审计证据：

- CpuSurfaceMapTrackingReferenceMapService::acquireReference() 对 InvalidInput mapReference 已转换为 bootstrap success；本 owner 只处理 non-InvalidInput failure rewrap。
- Initial/Recovery attempt workflows 在 reference failure 时跳过 attempt 或返回 failure stage status；上层只消费 typed code/error，不读取 failed ReferenceResult value。
- CoreContract 已补充 failing SurfaceMap reference fixture，锁住 CPU reference service non-InvalidInput failure 为 typed-error-only/default-value。

结果：

- 已删除 CpuSurfaceMapTrackingReferenceMapService.cpp 中 1 个 failed ReferenceResult payload 写入。
- src/** direct failure.value count 从 135 降到 134；CpuSurfaceMapTrackingReferenceMapService.cpp 内不再有 failure.value 写入。
- 未改 successful map reference forwarding、InvalidInput bootstrap fallback、TrackingReferenceSurfaceMapService 或 CUDA/resident reference backend。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅保留既有 CRLF 提示）。

关闭：

- P1-2B CpuSurfaceMapTrackingReferenceMapService failed reference payload cleanup 已关闭。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B LegacyRaycastParticleCoarseAligner failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.cpp 的 failWithValue() failure.value 写入，判断 failed CoarseAlignmentResult 是否是 coarse diagnostic/handoff fact 或可删除空 payload。

非目标：

- 不改 legacy particle/raycast coarse algorithm、particle fallback policy、coarse-vs-prior arbitration、pose initializer、validator、ReLOC、CUDA、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.cpp 与 focused contract。

退出边界：

- failed CoarseAlignmentResult payload 按 downstream reader 语义分类。
- 若是 coarse diagnostic/handoff fact，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- failWithValue() 保留 frameId/status/source/referenceSource/referenceFrameId/attempted 等 coarse alignment handoff fields；部分失败发生在 already attempted 或 point-image build 阶段。
- AttemptExecutor 用 coarseResult.value 判断 coarseCandidateAvailable/poseValid 并向 initializer 传递 coarse candidate；TrackingFramePublicationWorkflow 也读取 coarseResult.value 生成 summary。
- 删除 failed value 会把 coarse failure 退化为默认 NotImplemented/None，破坏 publication summary 与 downstream handoff shape。

结果：

- 1 个 failure.value 写入保留为 coarse alignment diagnostic/handoff fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B LegacyRaycastParticleCoarseAligner failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B ScannerSurfaceFrameSource failure-value reader dependency audit

目标：

- 只审计 src/TrackingV3/Source/ScannerSurfaceFrameSource.cpp 的 1 个 failure.value 写入，判断 failed SurfaceFrameSourceOutput 是否只是空壳可删，或是否被 source-driven runtime 读取。

非目标：

- 不改 scanner surface adapters、source stepping、SourceDrivenTrackingRuntime loop semantics、facade/pipeline processing、ReLOC、CUDA、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Source/ScannerSurfaceFrameSource.cpp 与 focused contract。

退出边界：

- failed SurfaceFrameSourceOutput payload 按 source runtime reader 语义分类。
- 若存在 active reader 依赖，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- ScannerSurfaceFrameSource::nextFrame() 在 adapter failure 时先填 output.frameId=request.frameId，再把 output 写入 failure.value。
- SourceDrivenTrackingRuntime::runInternal() 在 !sourceFrame 分支直接读取 sourceFrame.value.frameId 写入 summary.frameId，然后返回 typed source failure。
- 该 payload 是 source failure summary 的 frame identity，不是未使用默认值；删除会把 runtime failure summary frameId 退化为 -1。

结果：

- 1 个 failure.value 写入保留为 source failure frame-id fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B ScannerSurfaceFrameSource failure-value reader dependency audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B SyntheticSurfaceFrameSource failure-value reader dependency audit

目标：

- 只审计 src/TrackingV3/Source/SyntheticSurfaceFrameSource.cpp 的 1 个 failure.value 写入，判断 failed SurfaceFrameSourceOutput 是否只是空壳可删，或是否被 source-driven runtime 读取。

非目标：

- 不改 synthetic frame generation、FrameIngressInput construction、SourceDrivenTrackingRuntime loop semantics、facade/pipeline processing、ReLOC、CUDA、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Source/SyntheticSurfaceFrameSource.cpp 与 focused contract。

退出边界：

- failed SurfaceFrameSourceOutput payload 按 source runtime reader 语义分类。
- 若存在 active reader 依赖，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- SyntheticSurfaceFrameSource::nextFrame() 在 ingress build failure 时先填 output.frameId=spec.frameId，再把 output 写入 failure.value。
- SourceDrivenTrackingRuntime::runInternal() 在 !sourceFrame 分支直接读取 sourceFrame.value.frameId 写入 summary.frameId，然后返回 typed source failure。
- RuntimeRunnerContract 已有 invalid synthetic runtime failure 场景依赖 source failure summary frame identity；该 payload 不是未使用默认值。

结果：

- 1 个 failure.value 写入保留为 source failure frame-id fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B SyntheticSurfaceFrameSource failure-value reader dependency audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B LegacyFeatureReLOCAdapter failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp adapter 层的 1 个 failWithValue() failure.value 写入，判断 failed ReLOCResult 是否是 recovery/log/candidate diagnostic fact 或可删除空 payload。

非目标：

- 不改 ReLOC internals、feature matching、mesh building、coarse/fine recovery strategy、ReLOC trigger integration、threshold、CUDA 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp 与 focused contract。

退出边界：

- failed ReLOCResult payload 按 downstream contract/reader 语义分类。
- 若是 recovery diagnostic fact，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- LegacyFeatureReLOCAdapter::failWithValue() 保留 frameId/status/failureStage/log/candidates、mesh counts、reference/coarse/fine diagnostics 等 recovery facts。
- TrackingV3RejectingComponentContract 已断言 rejecting ReLOC failure 的 relocResult.value.frameId/status/log.frameId/log.event/log.triggerReason/candidateCount。
- ReLOC pipeline contracts 也将 failed/rejected recovery result 作为 pipeline recovery diagnostics，而不是纯 typed system error。

结果：

- 1 个 failure.value 写入保留为 ReLOC adapter diagnostic fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B LegacyFeatureReLOCAdapter failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B PointCloudSurfaceMap empty-reference payload audit

目标：

- 只审计 src/TrackingV3/Map/PointCloudSurfaceMap.cpp buildReference() empty-map 分支的 1 个 failure.value 写入，判断 failed SurfaceMapReferenceResult 是否是 reference/fallback diagnostic fact 或可删除空 payload。

非目标：

- 不改 point-cloud integration、spatial index、reference quality sampling、TrackingFusionSurfaceMap reference arbitration、TSDF/CUDA output fusion、ReLOC、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明 failed value 无 reader 时：src/TrackingV3/Map/PointCloudSurfaceMap.cpp 与 focused contract。

退出边界：

- empty-map failed SurfaceMapReferenceResult payload 按 reference/fallback reader 语义分类。
- 若是 reference diagnostic fact，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- PointCloudSurfaceMap::buildReference() 在 empty map 时仍构造 backendKind、frameId、requested reference source、referenceView/surfaceMap、quality validCount=0/overlap=0，并以 InvalidInput 返回。
- TrackingFusionSurfaceMap 和 reference strategy paths 直接使用 point-map reference result 参与 fallback/rescue/reference quality diagnostics；该 payload 表达 empty point-map reference state。
- 早前 PointCloudSurfaceMap integrate input-guard owner 已明确此 empty-map buildReference failure 不属于 integrate guard 的 typed-error cleanup，本轮保持该分类。

结果：

- 1 个 failure.value 写入保留为 point-map empty reference diagnostic fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B PointCloudSurfaceMap empty-reference payload audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B SurfaceMapReferenceProvider missing-service payload audit

目标：

- 只审计 src/TrackingV3/Reference/SurfaceMapReferenceProvider.cpp missing service 分支的 1 个 failure.value 写入，判断 failed ReferenceResult.frameId 是否是可删空 payload 或 defensive owner fact。

非目标：

- 不改 SurfaceMapReferenceProvider constructors/ownership model、CpuSurfaceMapTrackingReferenceMapService forwarding、TrackingReferenceSurfaceMapService、resident/CUDA reference backend、pipeline reference arbitration、ReLOC、threshold 或 dataset gate。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 仅当证明有安全 public construction/test path 且无 reader 时：src/TrackingV3/Reference/SurfaceMapReferenceProvider.cpp 与 focused contract。

退出边界：

- missing-service failed ReferenceResult.frameId payload 按 reachability/reader 语义分类。
- 若无 safe public construction path 或存在 defensive ownership semantics，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- SurfaceMapReferenceProvider 两个 public constructors 都设置 service_：一个 owns CpuSurfaceMapTrackingReferenceMapService，另一个绑定外部 TrackingReferenceMapService。
- missing-service branch 目前是 defensive guard；没有 public null-service construction path 可形成 focused contract，强行为计数删除会降低 defensive error 的 request frame identity。
- 本轮已清理 CpuSurfaceMapTrackingReferenceMapService active failed-reference rewrap；SurfaceMapReferenceProvider constructor/ownership model 不在 P1-2B 本 owner 扩展。

结果：

- 1 个 failure.value 写入保留为 defensive missing-service frame-id fact；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B SurfaceMapReferenceProvider missing-service payload audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B TrackingReferenceSurfaceMapService failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp 的 3 个 failure.value 写入，判断 failed ReferenceResult 是否是 reference arbitration/fallback diagnostic fact 或可删除空 payload。

非目标：

- 不改 TrackingReferenceSurfaceMapService reference arbitration/fallback order、resident/CUDA backend、SurfaceMapReferenceProvider、CpuSurfaceMapTrackingReferenceMapService、TrackingFusionSurfaceMap、ReLOC、threshold、dataset gate 或 CUDA output fusion。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 本 owner 不改 C++。

退出边界：

- 3 个 failed ReferenceResult payload 按 reader/diagnostic 语义分类。
- 若 payload 参与 arbitration/fallback diagnostics，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- tryAcquireResidentReference() 的 primary-resident preflight failure 写入 request.frameId；该 failure 作为 resident candidate failure 返回给 acquireReference()，后者会记录 candidate decision/fallback 诊断。
- acquireReference() 的两处 final tracking-reference failure rewrap 都把 trackingReference.value.reference 写回 failure.value；finishWithDiagnostic() 会读取 result.value.source 并保存 latestReferenceDiagnostic_，因此 failed value 是 reference source/quality/provenance 的诊断载体。
- 这 3 个写入位于 active reference arbitration/fallback service，不是空 system-error payload；删除会丢失失败 reference 的 frame/source/quality/provenance 上下文。

结果：

- 3 个 failure.value 写入保留为 TrackingReferenceSurfaceMapService arbitration/fallback diagnostic facts；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B TrackingReferenceSurfaceMapService failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B CudaResidentTrackingMapBackend failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp 的 4 行 failure.value 写入（3 个 failure branch），判断 failed update/reference/output payload 是否是 CUDA resident diagnostic fact 或可删除空 payload。

非目标：

- 不改 CudaTsdfSurfaceState、CUDA allocation/upload/kernel/readback、resident reference quality helper、TrackingReferenceSurfaceMapService arbitration、CPU fallback policy、threshold、dataset gate 或 CUDA output fusion。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 本 owner 不改 C++。

退出边界：

- resident update/reference/output projection failed payload 按诊断语义分类。
- 若 payload 表达 CUDA resident backend facts，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- integrateAcceptedFrame() 的失败 payload 是 SurfaceMapUpdateResult，包含 CudaTsdf backendKind、frameId、totalPointCount、status、integrated 与 integratedPointCount，用于表达 resident map integration failure，而不是空 error shell。
- acquireReference() 的失败 payload 写入 request.frameId 与 source=TsdfRaycast；上层 reference service 用 resident candidate 失败参与 fallback/arbitration diagnostic。
- projectOutputSurface() 的失败 payload 是 SurfaceMapMeshResult，包含 backendKind=CudaTsdf 与 status=NotImplemented；这记录 concrete CUDA output projection 尚未实现，不等于允许在本 slice 做 CUDA output fusion。

结果：

- 4 行 / 3 branch failure.value 写入保留为 CudaResidentTrackingMapBackend resident update/reference/output projection diagnostic facts；本 owner evidence-close，不改 C++。
- src/** direct failure.value count 保持 134。

验证：

- docs-only closure；下一步运行 git diff --check。

关闭：

- P1-2B CudaResidentTrackingMapBackend failure-value semantics audit 已 evidence-close。当前 active owner 回到 none；下一步若继续，必须另选一个 P1-2 backlog owner 并先写边界。


## 2026-07-23 执行项：P1-2B CudaTsdfSurfaceState failure-value semantics audit

目标：

- 只审计 src/TrackingV3/Backend/CudaTsdfSurfaceState.cpp 的 14 个 failure.value 写入，判断 failed TSDF state/update/reference/output payload 是否是 CUDA resident diagnostic fact 或可删除空 payload。

非目标：

- 不改 CUDA allocation/upload/kernel/readback、CUDA output fusion、resident reference backend arbitration、CPU fallback policy、threshold、dataset gate、ReLOC 或 public API 语义。

触碰文件：

- docs/planning/progress.md
- docs/planning/task_plan.md
- 本 owner 默认不改 C++；仅当证明为 typed-error-only 空 payload 且无 reader 时才另行写入 C++ 边界。

退出边界：

- 14 个 failed payload 按 allocation/upload/integration/reference/output projection 语义分类。
- 若 payload 表达 CUDA resident state facts，则 docs-only evidence-close；不为计数硬改 C++。
- git diff --check 通过。

审计证据：

- 14 个写入都位于 CudaTsdfSurfaceState::buildGuidedRaycastReference() 的失败分支，failed value 仅从局部 result 携带 request frameId/status；真实失败传播使用 TrackingResult code/module/reason。
- 唯一生产调用者 CudaResidentTrackingMapBackend::acquireReference() 在失败时只用 residentReference.code/error 生成 ReferenceResult failure；其 value 检查依赖默认 orderedReferenceFrame=nullptr / orderedReferencePoseValid=false 即可判定失败。
- tests/src 搜索未发现对 failed CudaTsdfGuidedRaycastReferenceResult.value.frameId/status 的 reader；success path 的 ordered frame/pose/quality 仍由原 CudaResidentReferenceQuality contract 覆盖。

结果：

- 删除 14 个 CudaTsdfSurfaceState guided-reference failed value 赋值；失败语义收敛为 typed-error-only/default-value。
- 新增 TrackingV3ResidentMapContract 覆盖 disabled CudaTsdfSurfaceState failed reference 默认 value，锁定 error code/module 与默认 frame/status/ordered-reference 字段。
- src/** direct failure.value count 从 134 降到 120；CudaTsdfSurfaceState.cpp 内不再有 failure.value 写入。

验证：

- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target SlamSample：通过。
- git diff --check：通过（仅 CRLF warning）。

关闭：

- P1-2B CudaTsdfSurfaceState failure-value semantics audit 已关闭。当前 active owner 回到 none。


## 2026-07-23 执行项：P1-2 closure summary

结论：

- P1-2B backlog owners 已逐一清理或 evidence-close；剩余 120 个 production direct failure.value 写入均已有 owner 级 reader/diagnostic 语义记录，本阶段不再为计数继续拆分。
- 本轮未重开 P0、旧 P1 sourceIndex=460、threshold、dataset gate、ReLOC internals、CUDA output fusion 或 full matrix。
- 下一阶段可进入 P1-3/P1 follow-up backlog，但必须另开 owner boundary。


## 2026-07-23 执行项：P1-4B CMake source ownership split

目标：

- 只处理 CMakeLists.txt 中 TrackingV3 production source list 在 Slam 主库、TrackingV3ContractTest 和 SlamSample 之间重复维护的问题。

非目标：

- 不改 C++/CUDA/测试语义，不重构第三方依赖、install/export、runtime DLL copy、contract 分组、public API target 或 dataset/smoke runner。

触碰文件：

- CMakeLists.txt
- docs/planning/progress.md
- docs/planning/task_plan.md

退出边界：

- TrackingV3 production cpp source ownership 只维护一份，主库/contract/SlamSample 复用同一边界。
- 不引入无必要的新库层；若共享变量足以消除重复 source ownership，则不造 object/static target。
- TrackingV3ContractTest、SlamSample 和 git diff --check 通过。

审计证据：

- CMakeLists.txt 原 `SOURCE_FILES` 与 `TRACKING_V3_CONTRACT_SOURCES` 重复维护 101 个 cpp：82 个 `src/TrackingV3/*` production sources 与 19 个 legacy/data/reloc dependency sources。
- `TRACKING_V3_CONTRACT_SOURCES` 同时喂给 TrackingV3ContractTest、TrackingV3ContractRunner 和 SlamSample；SlamSample 还链接 `${PROJECT_NAME}`，因此这是实际维护成本，不是单纯风格问题。
- P1-4B 不需要新 object/static target：共享 source 变量已消除 duplicated source ownership；新增库层会触碰依赖/导出/链接行为，超出本 slice。

结果：

- 新增 `TRACKING_V3_SHARED_SOURCES` 作为 TrackingV3 production cpp 单一 source owner。
- 新增 `TRACKING_V3_LEGACY_DEPENDENCY_SOURCES` 作为 contract 所需 legacy/data/reloc cpp 单一 source owner。
- `SOURCE_FILES`、`TRACKING_V3_CONTRACT_SOURCES`、TrackingV3ContractTest、TrackingV3ContractRunner 和 SlamSample 复用同一 source boundary；literal duplicate cpp count 从 101 降到 0。

验证：

- cmake -B dist/build/x64 -S . -DCMAKE_BUILD_TYPE=Release：通过（仅既有 PCL policy warning）。
- cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1：通过。
- dist\\bin\\Release\\TrackingV3ContractTest.exe：通过。
- cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner --parallel 1 -- /p:CL_MPCount=1：通过（仅既有 ReLOC sprintf / CloudWithWeight warning）。
- cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1：通过。
- git diff --check：通过（仅 CRLF warning）。

关闭：

- P1-4B CMake source ownership split 已关闭。当前 active owner 回到 none。


## 2026-07-23 执行项：P1 closure / P2 entry audit

结论：

- P1-0/P1-1/P1-2/P1-3/P1-4 均已关闭；当前 active owner 为 none。
- `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md` 中 P1-2/P1-4 的旧 in-progress 状态已同步为 complete。
- P1 不再为 count reduction、phase label 或重复 closeout 重开；新工作必须从 P2 单 owner boundary 开始。

P2-0 entry boundary：

- target：只核对 P2 既有 CUDA resident/backend 事实、停止线和可选下一个 owner，不改代码。
- non-target：不重复 CUDA active/fallback 证明，不跑速度/full matrix，不默认开启 CUDA，不处理 `sourceIndex=460` workflow-policy，除非另开 P2 owner。
- touched files：docs/planning/progress.md、docs/planning/task_plan.md、docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md。
- exit：P1 closure 写清，P2 当前已满足/未满足项写清，下一步只允许从 typed backend/projection/workflow-policy 的单 owner 中选择。


## 2026-07-23 执行项：P2-1 output projection capability boundary

target：

- 闭合 CUDA resident tracking reference 与 final output mesh/projection 的 capability 语义边界。
- 确认 CUDA resident backend 可用于 tracking reference，但 final mesh output 仍由 output-fusion projection 的 CPU/legacy contract 提供。

non-target：

- 不实现 CUDA output fusion，不改 ReLOC internals、tracking 阈值、dataset gate、default CUDA readiness 或 `sourceIndex=460` workflow-policy。
- 不重复 CUDA active/fallback、速度 proof 或 full matrix。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md（仅在 P2-1 状态需要同步时）
- docs/planning/2026-07-21-tracking-v3-remaining-work-assessment.md（仅在当前评估状态需要同步时）

exit criteria：

1. 现有源码/contract 能证明 tracking reference capability 与 output mesh capability 没有混用。
2. 若已满足，P2-1 evidence-close；若不满足，只做最小 contract/log/doc 修正。
3. 最小验证通过；不引入 CUDA output fusion 或新 dataset gate。

审计证据：

- `TrackingV3ComponentGraph` 构造 `outputFusionProjection_(facade.acceptedFrames(), legacyOctreeMap_)`，final output projection 绑定独立 legacy octree map；同一 graph 只有 tracking/reference surface map 在 GPU session 时注入 `cudaResidentMapBackend_`。
- `makeOutputFusionProjectionCapability()` 明确 `backendKind=LegacyOctreeTsdf` 且 `residentOutputFusionProjection=false`；runtime `getFusionData()` / `snapshotMeshCacheForSave()` 均通过 `componentGraph.outputFusionProjection().extractFinalMesh()` 取最终 mesh。
- `CudaResidentTrackingMapBackend::projectOutputSurface()` 仍返回 `NotImplemented` / `SurfaceMapBackendKind::CudaTsdf` diagnostic payload；`TrackingResidentMapBackend` 默认 capability 也为 output projection unsupported。本轮未接入或实现 CUDA output fusion。

验证：

- `dist/bin/Release/TrackingV3ContractTest.exe --group commit-projection`：通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group backend`：通过（仅既有 leaf pool stdout）。
- `dist/bin/Release/TrackingV3ContractTest.exe --group lifecycle`：通过。
- `git diff --check`：通过（仅既有 CRLF warning）。

关闭：

- P2-1 output projection capability boundary 已 evidence-close；未修改 C++、未重跑 CUDA active/fallback 或速度/full matrix。当前 active owner 回到 none。


## 2026-07-23 执行项：P2-2 compute context / residency identity boundary

target：

- 闭合 GPU session compute context 与 resident backend identity 是否一致的边界。
- 核对 runtime / SlamSample composition root 是否仍把 active CUDA resident session 表示为 HostOnly/Cpu/fallback-allowed。

non-target：

- 不重复 CUDA active/fallback、速度 proof 或 full matrix；不默认开启 CUDA resident backend。
- 不改 ReLOC internals、tracking 阈值、dataset gate、output fusion 或 `sourceIndex=460` workflow-policy。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md（仅在 P2-2 状态需要同步时）
- docs/planning/2026-07-21-tracking-v3-remaining-work-assessment.md（仅在旧 assessment 状态需要同步时）
- src/TrackingV3/Runtime/TrackingV3ComponentGraph.*、src/TrackingV3/Runtime/TrackingV3Runtime.*、SlamSample/SlamSample.cpp（仅当代码证据显示仍不一致时）

exit criteria：

1. 源码/contract 能证明 GPU session context、resident backend support 与 CPU fallback 语义一致，或完成最小修正。
2. 旧 assessment 中 HostOnly/Cpu/fallback-allowed 的 stale/active 状态写清。
3. 最小 contract/build/check 通过；不引入 CUDA output fusion 或新数据集验证。

审计证据：

- `TrackingV3ComponentGraph::sessionComputeContext()` 现在返回 `makeSessionComputeContext(gpuSessionSelected_)`；GPU session 对应 `DevicePreferred` / `Cuda` / `allowCpuFallback=false`，CPU session 保持 `HostOnly` / `Cpu` / fallback allowed。
- `TrackingV3Runtime` 构造期将 `context = componentGraph.sessionComputeContext()`，`SlamSample` smoke runtime 也用同一个 `componentGraph.sessionComputeContext()` 传给 `SourceDrivenTrackingRuntime`。
- `CudaResidentTrackingMapBackend::support()` 报告 `preferredResidency=DevicePreferred`、`cpuFallbackAvailable=false`；旧 assessment 中“runtime/SlamSample 仍 HostOnly/Cpu/fallback allowed”对 active GPU session 已是 stale。

验证：

- `dist/bin/Release/TrackingV3ContractTest.exe --group lifecycle`：通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group backend`：通过（同 P2-1，本次未重跑 CUDA active/fallback 或数据集）。

关闭：

- P2-2 compute context / residency identity boundary 已 evidence-close；未修改 C++、未默认打开 CUDA。当前 active owner 回到 none。


## 2026-07-23 执行项：P2-3 CUDA resident state ownership boundary

target：

- 将 production `CudaTsdfSurfaceState` ownership 收敛到 typed `CudaResidentTrackingMapBackend`，避免 `TrackingV3ComponentGraph` 并列持有 state/backend 后再把 state reference 注入 backend。
- 保留现有 CUDA resident update/reference/output capability 语义与 stats logging。

non-target：

- 不实现 CUDA output fusion，不改 CUDA kernel/state internals、ReLOC internals、tracking 阈值、dataset gate、default CUDA readiness 或 `sourceIndex=460` workflow-policy。
- 不重写 TSDF 算法，不新增 execution-context/stream/event 抽象层；只移动 owner 边界。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- docs/planning/2026-07-21-tracking-v3-remaining-work-assessment.md
- src/TrackingV3/Reference/CudaResidentTrackingMapBackend.h
- src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp
- src/TrackingV3/Runtime/TrackingV3ComponentGraph.h
- src/TrackingV3/Runtime/TrackingV3ComponentGraph.cpp
- tests/TrackingV3CoreContract.cpp

exit criteria：

1. Production graph 不再直接持有 `CudaTsdfSurfaceState`；backend owns state and still exposes stats/options for composition logging。
2. Existing external-state test seam remains available for focused contract tests。
3. Focused contract/build/check pass；不引入 CUDA output fusion 或新 dataset run。

实现：

- `CudaResidentTrackingMapBackend` 新增 owned-state constructor，并保留 external `CudaTsdfSurfaceState&` constructor 作为 focused contract seam。
- `TrackingV3ComponentGraph` 不再直接持有 `CudaTsdfSurfaceState`；production state ownership 移到 `CudaResidentTrackingMapBackend`，graph 通过 `cudaResidentMapBackend_.cudaState()` 暴露既有 logging/config accessor。
- `TrackingV3CoreContract` 覆盖 external seam identity 与 owned backend options/support，不改变 CUDA output projection capability。

验证：

- `git diff --check`：通过（仅既有 CRLF warning）。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest`：通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group backend`：通过（仅既有 leaf pool stdout）。
- `dist/bin/Release/TrackingV3ContractTest.exe --group lifecycle`：通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group commit-projection`：通过。

关闭：

- P2-3 CUDA resident state ownership boundary 已完成；未实现 CUDA output fusion，未改 CUDA kernel/state internals、ReLOC、threshold、dataset gate 或 workflow-policy。当前 active owner 回到 none。


## 2026-07-23 执行项：P2-4 typed device/resource residual boundary

target：

- 审计 P2-1/P2-2/P2-3 后剩余的 typed device frame/resource owner 与 `TrackingFusionSurfaceMap` raw resident backend route / 两代 map manager duplication。
- 判断这些 residual 是否仍是当前 P2 必须项，或应明确转入 P3/backlog stop-line。

non-target：

- 不改 C++，不新增 CUDA RAII execution context、stream/buffer/device view，不删除 map manager，不做 CUDA output fusion。
- 不进入 P3，不改 ReLOC internals、tracking 阈值、dataset gate、default readiness、`sourceIndex=460` workflow-policy 或 full matrix。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- docs/planning/2026-07-21-tracking-v3-remaining-work-assessment.md

exit criteria：

1. 明确 P2-1/P2-2/P2-3 已覆盖的 CUDA resident backend/capability 范围。
2. 明确 typed device/resource residual 与 raw resident backend route / map-manager duplication 不是当前 P2 必须项。
3. P2 可 closed，active owner 为 none；后续若继续必须另开 P3/backlog owner。

审计结论：

- P2-1 已覆盖 output projection capability：final mesh output 保持 CPU legacy output-fusion contract，CUDA output fusion 非目标。
- P2-2 已覆盖 GPU session compute context / residency identity：runtime 与 SlamSample 不再各自表达 HostOnly/Cpu/fallback-allowed。
- P2-3 已覆盖 production CUDA resident state ownership：`CudaTsdfSurfaceState` 已收敛到 `CudaResidentTrackingMapBackend`，并保留 focused external-state test seam。
- typed device frame/resource 的剩余 RAII execution context、stream/buffer/device view，以及 `TrackingFusionSurfaceMap` raw resident backend route / 两代 map manager duplication，是下一阶段架构债务；不属于当前 P2 CUDA resident backend/capability closure 的必须项。

关闭：

- P2 到此 closed；current active owner 为 none。后续如继续，应先开启 P3/backlog 单 owner，而不是继续扩展 P2。


## 2026-07-24 执行项：P3-0 handoff / dirty scope baseline

target：

- 只审查 P2 收口后的 dirty scope 与 handoff 状态，判断是否可安全进入 P3。

non-target：

- 不改 C++，不 stage、不 commit、不 push；不处理 `manual_replace/`，不重开 P0/P1/P2。

touched files：

- docs/planning/progress.md

审查证据：

- `git status --short` 仅显示 `?? manual_replace/`。
- `git diff --stat`、`git diff --name-status`、`git diff --cached --stat` 均为空。
- 当前分支 `refactor` ahead of `origin/refactor` 9 commits；无 staged/unstaged tracked 文件。

结论：

- 当前 dirty scope 与 handoff 预期一致；`manual_replace/` 继续排除，commit hygiene 不阻塞 P3。
- P3-0 closed；current active owner 为 none，可开启 P3 的单 owner boundary。


## 2026-07-24 执行项：P3-1 typed device resource ownership boundary

target：

- 审查 typed device RAII resource / stream / buffer / typed device view 是否是当前 production semantic gap。
- 判断该项应进入当前实现，还是作为未来 CUDA infrastructure backlog evidence-close。

non-target：

- 不预铺 CUDA output fusion 框架，不重复 CUDA active/fallback 或速度 proof，不跑 full matrix。
- 不改 ReLOC internals、tracking 阈值、dataset gate、`sourceIndex=460` workflow-policy，不把 `PointImage` / `RangeImage` 放回 V3 core。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Backend/CudaTsdfSurfaceState.h
- src/TrackingV3/Backend/CudaTsdfSurfaceState.cpp
- src/TrackingV3/Backend/CudaTsdfSurfaceState.cu

exit criteria：

1. 源码证据说明当前 CUDA resident backend 的 state/resource/stream/buffer ownership 是否闭合。
2. 若无 current production semantic gap，则 P3-1 evidence-close 并转 backlog；若有缺口，只修改一个明确 owner。
3. 最小验证通过；文档-only 至少 `git diff --check`，C++ 变更才跑 focused contract。

审计证据：

- TrackingV3ComponentGraph 只构造一个 production CudaResidentTrackingMapBackend；backend 的 ownedState_ 持有 CudaTsdfSurfaceState，graph 不再并列持有 state。backend 明确禁止 copy/move；external-state constructor 仅保留给 focused contract seam。
- CudaTsdfSurfaceState 的 TSDF、weight、resident frame/reference buffer 已在 private Impl，并由 class destructor -> release() 统一释放；但 integrateAcceptedFrameCuda() 在 `CudaTsdfSurfaceState.cu` 内另有 `static thread_local DeviceBuffers buffers`，其 `counters` 只在线程退出时释放。
- CudaTsdfSurfaceState::integrateAcceptedFrame() 当前没有把该 counter pointer 经 CudaTsdfSurfaceStateDeviceInput 回存到 Impl；同一宿主线程反复创建/销毁 CUDA resident backend 时，这块 allocation 不随 session/backend 析构释放。
- TrackingReferenceSurfaceMapService::updateAcceptedFrame() / tryAcquireResidentReference() 同步调用 resident backend；TrackingFusionSurfaceMap 的 async worker 只处理 legacy fusionMap_ integration，没有把 resident CUDA state 放到异步线程。
- CudaDeviceFrameCache、GpuResourceManager、CudaBackend 目前只有 backend contract/test 入口，没有 production component-graph/runtime 调用链；全仓 Tracking V3 当前没有 cudaStream/cudaEvent/async allocation owner。
- CudaOrderedReferenceQuality.cu 与 CudaTsdfIntegrationPrepass.cu 的 TLS scratch buffer 属 legacy/support route，不由当前 production component graph 调用；不并入本 owner。
- resident state 私有 device buffers 与 SurfaceFrameDescriptor.residency=HostOnly 是两层语义：frame 仍由 host storage 拥有，backend 内部上传的 resident buffers 由 state 拥有，不构成公开 frame residency 冲突。

判定：

- 当前存在一个 production resource ownership semantic gap：integration counter buffer 的生命周期长于 CudaTsdfSurfaceState / CudaResidentTrackingMapBackend session。
- P3-1 保持 active；最小修复只把这一个 counter buffer 归入 CudaTsdfSurfaceState::Impl，经既有 call-scoped device input 传递，并由 release() 释放。

backlog stop-line：

- 只有 production composition 开始注入/消费 device frame payload，或出现跨线程/多设备/非默认 CUDA stream 的异步执行时，才另开 owner 定义 typed RAII resource、stream/context 和 device view；本次不预铺该框架。
- CudaTsdfSurfaceState 的 public default move-assignment 在未来允许已分配 state 被移动赋值时需要先改为显式 release-safe 实现或删除；当前无 production state move callsite，CudaResidentTrackingMapBackend 也不可移动，本轮不改。

验证计划：

- C++ 修改后先构建 `TrackingV3ContractTest`，再运行 `--group backend`；不跑 full matrix 或 CUDA speed/active-fallback 重复证明。

2026-07-25 实现记录：

- `CudaTsdfSurfaceStateDeviceInput` 新增 `integrationCounters`，只作为 integration kernel 的 3-int counter buffer 传入。
- `CudaTsdfSurfaceState::Impl` 现在拥有并在 `ensureAllocated()` 中分配 `integrationCounters`；分配失败沿用现有 transaction 行为 `release()` + `DeviceMemory`。
- `integrateAcceptedFrameCuda()` 不再持有 `static thread_local DeviceBuffers`；counter memset、kernel 参数和 readback 均使用 state-owned `input.integrationCounters`。
- `release()` 释放 `integrationCounters`；`residentReferenceCounters` 继续只服务 guided raycast reference output，未复用、未改动其语义。

待验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
- `dist\bin\Release\TrackingV3ContractTest.exe --group backend`
- `git diff --check`

验证结果：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group backend`：通过，仅输出既有 leaf pool stdout。
- `git diff --check`：通过，仅提示 `docs/planning/progress.md` 既有 CRLF/LF warning。

关闭：

- P3-1 已完成最小 owner 修复：integration counter buffer 现在随 `CudaTsdfSurfaceState` / `CudaResidentTrackingMapBackend` session 生命周期释放。
- 未引入 CUDA output fusion、stream/context/device-view 框架、ReLOC/threshold/dataset/workflow-policy 改动；current active owner 回到 none。


## 2026-07-25 执行项：P3-2 TrackingFusionSurfaceMap raw resident backend route / two-map-manager cleanup

target：

- 审查 `TrackingFusionSurfaceMap` 与 `TrackingReferenceSurfaceMapService` / resident backend 是否仍存在 active production ownership duplication。
- 若只是 legacy/support route，写清 stop-line 并 evidence-close；若是真实重复 owner，只迁移或删除一个明确 owner。

non-target：

- 不重构整条 map pipeline，不实现 CUDA output fusion，不调 tracking 阈值，不加 dataset gate，不改 ReLOC internals。
- 不重复 CUDA active/fallback、CUDA speed proof、full matrix 或 focused smoke；不处理 `sourceIndex=460` workflow-policy。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Map/TrackingFusionSurfaceMap.*
- src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.*
- src/TrackingV3/Reference/CudaResidentTrackingMapBackend.*
- src/TrackingV3/Runtime/TrackingV3ComponentGraph.*

exit criteria：

1. 明确 active production update/reference/output owner 是否重复。
2. legacy/support-only route 有 stop-line；真实重复 owner 则只做一个 owner 的最小迁移/删除。
3. docs-only 至少 `git diff --check`；若 C++ 改动再跑 focused contract。

审计证据：

- `TrackingV3ComponentGraph` 当前仍同时构造 `surfaceMap_` 与 `trackingReferenceService_`，并在 GPU session 下把同一个 `CudaResidentTrackingMapBackend` 传给 `trackingReferenceService_`，也调用 `surfaceMap_.setResidentMapBackend()`。
- active accepted-frame projection 不会双写：`TrackingMapAcceptedFrameProjection::apply()` 在 `trackingMapService_ != nullptr` 时只调用 `trackingMapService_->updateAcceptedFrame()`；只有 service 为空才回退到 `surfaceMap_->integrate()`。
- `AcceptedFrameTransactionWorkflow::commitWithCoordinator()` 与 legacy fallback 分支都保持同一优先级：tracking service 优先，surface map 仅为 service 缺失时的旧 fallback。
- `TrackingReferenceSurfaceMapService::updateAcceptedFrame()` 在 resident CUDA primary reference 下先调用 `residentMapBackend_->integrateAcceptedFrame()`，并跳过 CPU tracking map hot-path update；`acquireReference()` 也由该 service 负责 resident TSDF reference query。
- `TrackingFusionSurfaceMap::integrateResidentMapBackend()` 仍存在，但当前 production graph 不通过 active projection 调用它；其 active 使用面是 focused resident-map contracts、surface-map direct tests，以及 future/legacy service-null fallback。
- final mesh output 仍由 `OutputFusionProjection(facade.acceptedFrames(), legacyOctreeMap_)` 和 `TrackingV3Runtime::getFusionData()` / save mesh paths读取；`TrackingFusionSurfaceMap` 的 resident `extractMesh()` route 没有接入 production output owner。

判定：

- 当前没有 active production ownership duplication：accepted integration/reference query 的 CUDA resident owner 是 `TrackingReferenceSurfaceMapService -> CudaResidentTrackingMapBackend`。
- `TrackingFusionSurfaceMap` 的 raw resident backend route 是 legacy/support/test seam；虽然 production graph 仍设置该 pointer，但 active accepted projection 不消费它。本轮不删除该 route，避免把 P3-2 扩大成 surface-map fallback/API 删除。

stop-line：

- 只有当 `BasicTrackingPipeline` 不再需要 `SurfaceMap*` fallback，或 `TrackingFusionSurfaceMap` direct resident-map contract 被正式迁移到 `TrackingReferenceSurfaceMapService`/backend contract 后，才删除 `TrackingFusionSurfaceMap::setResidentMapBackend()` 与 `integrateResidentMapBackend()`。
- 若未来要处理两代 map manager，应单独开 owner：先删除 service-null fallback 或迁移 direct tests，再考虑 `TrackingFusionSurfaceMap` 的 reference-summary fields；不得顺手重构 map pipeline。

关闭：

- P3-2 evidence-close；未修改 C++、未运行 behavior smoke/full matrix。当前 active owner 回到 none。


## 2026-07-25 执行项：P4-0 next-owner dirty baseline

target：

- 审查 P3 提交后的 dirty scope，判断是否需要先做提交卫生，或可进入 P4/backlog 单 owner。

non-target：

- 不改 C++，不 stage、不 commit、不 push；不重开 P0/P1/P2/P3。

touched files：

- docs/planning/progress.md

审查证据：

- `git status --porcelain=v1` 为空；`git diff --stat` 与 `git diff --cached --stat` 为空。
- 当前分支：`refactor`；最新提交：`7d66dc5 refactor(tracking-v3): 收口 P3 CUDA 资源 ownership`。
- `git status --short --branch` 显示 `## refactor...origin/refactor [ahead 10]`；当前没有 tracked/untracked dirty。

结论：

- P3 已提交，当前无需先做 commit hygiene；可进入 P4/backlog 的第一个单 owner boundary。
- `manual_replace/` 当前不在 dirty scope 中；如后续重新出现，仍按既定规则排除。
- 当前 active owner 为 none；未打开新 owner 前不改 C++。


## 2026-07-25 执行项：P4-1 SlamInterface V3 lifecycle mirror audit

target：

- 审计 `SlamInterface` 是否仍把 `_isRunning` / 兼容 bool 当作 V3 lifecycle truth，或 V3 是否只委托给 `TrackingV3Runtime`。

non-target：

- 不改 lifecycle command effect、不重开 P0/P1 public API 语义；不改 ReLOC、tracking 阈值、dataset gate、CUDA output fusion 或真实数据验证。

touched files：

- docs/planning/progress.md
- src/Interface/SlamInterface.*（仅当审计发现 V3 lifecycle truth 仍被 mirror bool 驱动时）
- src/TrackingV3/Runtime/*、tests/*PublicApiContract*（仅当需要最小 contract/patch 时）

exit criteria：

1. 源码证据说明 V3 Start/Pause/Finish/Stop 是否消费 `_isRunning` / mirror bool 作为 lifecycle truth。
2. 若只是 legacy-chain 兼容状态，P4-1 evidence-close 并写 stop-line；若是 active V3 owner duplication，只做最小 owner patch。
3. docs-only 至少 `git diff --check`；C++ 变更才跑 focused public/lifecycle contract。

审计证据：

- `SlamInterface::Start()` 在 `_trackingV3Runtime` 存在时只调用 `_trackingV3Runtime->start(_commonParam)`，成功后清 `_resumePendingAfterLoad` 并返回；不会读取 `_isRunning`。
- `SlamInterface::Pause()`、`Finish()`、`Stop()` 的 V3 分支分别委托 `_trackingV3Runtime->pause()` / `finish()` / `stop()`；`Stop()` 只 reset runtime、清 `_resumePendingAfterLoad` 并释放 `_commonParam`，不会用 `_isRunning` 决定 V3 状态。
- `SlamInterface::IsPaused()` 的 V3 分支调用 `_trackingV3Runtime->isPaused()`；runtime 内部查询 `facade.lifecycleState()`。
- `_isRunning` 仅在 legacy `_fusionMgr` 分支的 start/resume/stop/load 路径中读写；V3 `LoadTsdfVolume()` 设置 `_resumePendingAfterLoad=true`，但下一次 V3 `Start()` 不按该 flag 分支，只由 runtime lifecycle 接管。

判定：

- 当前没有 active V3 lifecycle truth duplication：V3 public lifecycle truth 是 `TrackingV3Runtime -> TrackingFacade / ScanLifecycleStateMachine`。
- `_isRunning` 是 legacy-chain 兼容状态，不属于 V3 owner；本轮不删除，避免把 P4-1 扩大成 legacy lifecycle cleanup。
- `_resumePendingAfterLoad` 在 V3 mesh-cache compatibility 路径仍有标记/清理痕迹，但不驱动 V3 lifecycle command；若未来清理该字段，应单独开 save/load compatibility cleanup owner，而不是并入 lifecycle mirror audit。

关闭：

- P4-1 evidence-close；未修改 C++。当前 active owner 回到 none。


## 2026-07-25 执行项：P4-2 runtime / SlamSample component graph parity audit

target：

- 审计 `TrackingV3Runtime` 与 repo-local `SlamSample` 是否仍各自手工装配算法 graph，或是否已共享 `TrackingV3ConfigLoader` / `TrackingV3ComponentGraph` / session runtime path。

non-target：

- 不改 production/replay 行为、不重写 factory；不重开 P0 composition 任务，不改 pose 决策、ReLOC、threshold、dataset gate、CUDA output fusion 或 full matrix。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Runtime/*、SlamSample/SlamSample.cpp（仅当发现 active duplicate graph owner 且有最小修正时）

exit criteria：

1. 源码证据说明 runtime 与 SlamSample 的 config/component graph/session context 是否共享同一对象模型。
2. 若重复手工装配仍是 active owner，记录最小后续切片；若已满足当前 parity，P4-2 evidence-close。
3. docs-only 至少 `git diff --check`；C++ 变更才跑 focused contract/build。

审计证据：

- `TrackingV3Runtime` 构造 `componentGraph(facade, TrackingV3ComponentGraph::makeOptions(common, config))`，随后通过 `componentGraph.install(...)` 安装 pipeline，并使用 `componentGraph.sessionComputeContext()`。
- `SlamSample` 先用 `TrackingV3ConfigLoader::load(jsonConfig)` 读取同一 JSON config，再用 `TrackingV3ComponentGraph::makeOptions(sharedTrackingV3Config, legacyOctreeOptions)` 构造 `graphOptions`。
- `RunTrackingV3Smoke()` 构造本地 `TrackingV3ComponentGraph componentGraph(facade, graphOptions)`，再走同一个 `componentGraph.install(...)` / `TrackingV3SessionFactory::createAndInstall(...)` 路径。
- `SlamSample` 仍读取 graph 内部组件用于 replay diagnostics、CSV/PLY 输出、runtime summary 和 harness policy；这些是 repo-local replay/diagnostic surfaces，不是第二套 production algorithm construction。

判定：

- 当前 runtime 与 SlamSample 已共享 config loader、component graph options、component graph constructor、session install factory 和 compute context model；没有 active duplicate algorithm graph owner。
- `SlamSample` 与 product 分别实例化各自 session graph 是正常运行实例边界，不是 duplicate owner；差异保留在 frame source、diagnostic sink、output policy。

stop-line：

- 若未来要进一步收口，应单独开 `SlamSample diagnostic accessor cleanup`：减少 harness 对 `componentGraph` 单个组件 accessor 的日志读取，或把 replay summary 迁到统一 runtime summary；不要把它混入 production composition owner。

关闭：

- P4-2 evidence-close；未修改 C++。当前 active owner 回到 none。


## 2026-07-25 执行项：P4-3 TrackingFacade default graph ownership audit

target：

- 审计 `TrackingFacade` 是否仍拥有第二套 `DefaultTrackingPipelineComponents` / null graph，导致 production graph 与 facade default graph 并存。

non-target：

- 不改 lifecycle effect、不改 production/replay graph 行为、不删除测试 helper；不改 ReLOC、threshold、dataset gate、CUDA output fusion 或 full matrix。

touched files：

- docs/planning/progress.md
- src/TrackingV3/TrackingFacade.*、src/TrackingV3/Pipeline/DefaultTrackingPipelineComponents.*（仅当发现 active duplicate default graph owner 时）

exit criteria：

1. 源码证据说明 `TrackingFacade` 是否持有默认 pipeline components。
2. 若 default graph 只剩 test/helper seam，P4-3 evidence-close；若仍是 active production owner，只做最小 owner 删除/迁移。
3. docs-only 至少 `git diff --check`；C++ 变更才跑 focused lifecycle/runtime contract。

审计证据：

- `TrackingFacade.h` 当前成员只有 `ScanLifecycleStateMachine lifecycle_`、`TrackingSession session_`、metrics/publisher/scheduler 指针和 streaming sink/publisher 指针；没有 `DefaultTrackingPipelineComponents` 成员。
- `TrackingFacade.cpp` 的 `installPipeline()` 只转发到 `session_.installPipeline(std::move(pipeline))`；`installSessionServices()` 只保存外部传入的 services 指针，不构造默认 graph。
- 全仓 `DefaultTrackingPipelineComponents` 使用面只在自身实现和 focused lifecycle/config contract 中；runtime 与 `SlamSample` production/replay 均通过 `TrackingV3ComponentGraph::install()` 安装外部 graph。

判定：

- 当前不存在 `TrackingFacade` second default graph active owner；旧 assessment 中 “facade 仍拥有 DefaultTrackingPipelineComponents” 已过期。
- `DefaultTrackingPipelineComponents` 作为独立 helper/test seam 保留，不进入 production component graph；本轮不删除。

关闭：

- P4-3 evidence-close；未修改 C++。当前 active owner 回到 none。


## 2026-07-25 执行项：P4-4 retainSurfaceFrame production ownership audit

target：

- 审计生产路径中 `retainSurfaceFrame()` 是否仍承担重复深拷贝 owner，优先识别一个真实 active duplicate-copy owner。

non-target：

- 不重写 FrameStorage/SurfaceTensor，不引入 device payload 或 CUDA RAII framework。
- 不改 pose 决策、ReLOC internals、tracking 阈值、dataset gate、CUDA output fusion 或 full matrix。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Surface/*、src/TrackingV3/Workflow/*、src/TrackingV3/Map/*、src/TrackingV3/Pose/*（仅当发现一个可安全收口的 active owner）
- focused frame-storage / contract tests（仅当 C++ 变更需要锁定语义）

exit criteria：

1. 列出 `retainSurfaceFrame()` active production callers，并区分 adapter/test seam 与 duplicate-copy owner。
2. 若有一个明确 duplicate-copy owner，只修一个 owner；若当前调用均有语义用途，evidence-close 并写 backlog stop-line。
3. docs-only 至少 `git diff --check`；C++ 变更才跑 focused contract/build。

审计证据：

- 全仓已无 `retainSurfaceFrame()` / `RetainedSurfaceFrame.*` 实现或调用；旧评估中的“多处 retainSurfaceFrame 深拷贝”已过期。
- 当前唯一生产 input capture 在边界发生：`TrackingV3Runtime::buildOwnedSurfaceFrame()` 构造 owner-backed payload 后调用 `SurfaceFrame::captureStorage(payload)`；repo-local `SlamSample` replay 构造 `TrackingV3SmokeFramePayload` 后同样只在 `BuildTrackingV3SmokeSurfaceFrame()` 调一次 `captureStorage(frame.payload)`。
- `SurfaceFrame::captureStorage()` 只把当前 descriptor、non-owning `SurfaceStorage` view 和 `payloadOwner` 包进 `FrameStorage` / `FrameHandle`；它不复制 payload buffer。
- `AcceptedFrameStore::prepare()` 要求 draft frame 已有 immutable `FrameHandle`，并把 `SurfaceFrame` 移入 record；`AcceptedFrameStoreMapProjection::makeReplayRequest()` 从 committed record rebind frame pointer，不重新 capture/copy。
- `SequentialSurfacePoseProvider`、`TrackingFusionSurfaceMap`、`AcceptedFramePostCommitWorkflow` 仅检查 `hasCapturedFrameStorage()` 并复制 `SurfaceFrame` handle 或在缺 handle 时同步 fallback/跳过 snapshot；没有重新深拷贝 payload。

判定：

- 当前没有 active production duplicate-copy owner：frame payload ownership 已收敛为 input-boundary capture + shared immutable `FrameHandle`。
- `ScannerSurfaceFrameAdapter` / `FrameIngressStage` / synthetic sources 仍可产生未 captured 的 non-owning `SurfaceFrame`，但这些路径要么是 adapter/test seam，要么会被 store/projection/async paths 的 handle guard 拦住；不属于本轮可删除的重复 owner。

stop-line：

- 后续若继续 FrameStorage，应单独开 `typed owning host payload` owner：把 `SurfaceStorage` 从 non-owning tensor view 进一步升级为 typed host payload owner。该任务会触碰 input adapters 和 tensor schema，不能混入本轮 retain/copy 审计。
- `hasCapturedFrameStorage()` 在三个 cpp 中有重复局部 helper；这是轻微重复，不是 ownership gap。本轮不为抽 helper 修改 C++。

关闭：

- P4-4 evidence-close；未修改 C++。当前 active owner 回到 none。


## 2026-07-25 执行项：P4-5 TrackingModeStateMachine accepted/recovery payload truth audit

target：

- 审计 `TrackingModeStateMachine` 是否仍保存 committed accepted frame/pose/recovery payload，形成与 `AcceptedFrameStore` 并行的 accepted truth。

non-target：

- 不重写 `AcceptedFrameStore`、不改 recovery 策略、不改 pose 决策；不改 ReLOC、tracking 阈值、dataset gate、CUDA output fusion 或 full matrix。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Workflow/TrackingModeStateMachine.*、src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.*、src/TrackingV3/Pipeline/BasicTrackingPipeline.*（仅当发现一个可安全收口的 active duplicate owner）
- focused workflow/commit contracts（仅当 C++ 变更需要锁定语义）

exit criteria：

1. 列出 `TrackingModeStateMachine` 保存的 accepted/recovery payload，并区分 mode/episode fact 与 committed truth duplication。
2. 若存在一个明确可移走 payload owner，只修一个 owner；否则 evidence-close 并写下一步 stop-line。
3. docs-only 至少 `git diff --check`；C++ 变更才跑 focused contract/build。

审计证据：

- `TrackingWorkflowState` 仍持有 `accepted`、`referenceAnchor` 和 `pendingRecovery`；三者都包含 pose/poseValid/frameId/priorSource/referenceSource，且 accepted/pending recovery 可带 `std::optional<SurfaceFrame>` handle。
- coordinator 路径中，`BasicTrackingPipeline::process()` 每帧先读 `AcceptedFrameStore::lastCommitted()`，有 committed record 时用 record 构造 `committedAccepted`；只有没有 coordinator/record 时才 fallback 到 `modeState_.state().accepted`。
- `AcceptedFrameTransactionWorkflow::commitWithCoordinator()` 对 accepted frame 先构造 `AcceptedFrameDraft` 并由 `AcceptedFrameCommitCoordinator` / `AcceptedFrameStore` commit；`AcceptedFramePostCommitWorkflow::advanceAcceptedState()` 后续只是把 committed record/frame 摘要推进到 mode state。
- `TrackingReferenceRequestFactory` 在有 `lastCommittedAcceptedRecord` 时优先从 record 填 latest accepted；`referenceAnchor` 只在 projective anchor / fallback 语义中使用，且可以故意不同于 latest committed accepted。
- `pendingRecovery` 是待确认 recovery candidate：confirmation 分支用其 pose/source/frame 做 provisional attempt，并在确认后通知 motion prior；它不是已发布 committed history，不能直接用 `AcceptedFrameStore::lastCommitted()` 代替。

判定：

- `AcceptedFrameStore` 当前是 coordinator production 路径的 committed accepted truth；mode state 的 `accepted` 在该路径中不是下一帧 truth source，只是 legacy/no-coordinator fallback 与 mode snapshot 兼容状态。
- `referenceAnchor` 是 reference-selection anchor fact，不等同于 latest committed accepted truth；删除或强行改读 store 会改变 projective/reference fallback 语义。
- `pendingRecovery` 是跨帧 episode fact，保存的是 pending candidate 的 handle 摘要，不是第二份 committed accepted owner；当前没有一个可安全单点移走的 payload owner。

stop-line：

- 后续若继续收口，应单独开 `TrackingModeStateMachine state type split`：把 generic `TrackingAcceptedState` 拆成 committed accepted summary、reference anchor snapshot、pending recovery candidate，减少字段误用；该任务会触碰 reference request / attempt context / workflow contracts，不能混入本轮 truth audit。
- 不为 header 旧注释或类型命名单独修改 C++；当前代码行为已满足“AcceptedFrameStore 为 committed accepted truth”的 production 边界。

关闭：

- P4-5 evidence-close；未修改 C++。当前 active owner 回到 none。


## 2026-07-25 执行项：P4-6 BasicTrackingPipeline sequencing glue / workflow owner audit

target：

- 审计 `BasicTrackingPipeline::process()` 是否仍私自拥有 candidate/recovery/publication final policy，或是否已经只是 preprocess/quality/prior/ReLOC/transaction 的 sequencing glue。

non-target：

- 不调 candidate 选择、fallback、tracking 阈值、ReLOC internals、dataset gate、CUDA output fusion 或 sourceIndex=460 workflow-policy。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Pipeline/BasicTrackingPipeline.*、src/TrackingV3/Workflow/*（仅当发现一个 active final-policy owner 仍留在 pipeline 时）
- focused workflow/pipeline contracts（仅当 C++ 变更需要锁定语义）

exit criteria：

1. 列出 `process()` 内 remaining policy blocks，并映射到已有 workflow owner。
2. 若发现一个明确仍由 pipeline 直接拥有的 final policy，只移动一个 owner；若只是 sequencing glue，evidence-close。
3. docs-only 至少 `git diff --check`；C++ 变更才跑 focused contract/build。

审计证据：

- `process()` 的 attempt/retry/final selected-attempt arbitration 已由 `TrackingAttemptOrchestrationWorkflow::prepareFrame()` / `execute()` 持有；lost-recovery cadence、retry sequencing、alternate prior hypothesis、pending-recovery confirmation 选择都不在 pipeline 内直接决策。
- `process()` 的 ReLOC outcome 由 `ReLOCRecoveryWorkflow::execute()` 持有；recovery pending/start/confirm 分类由 `TrackingRecoveryTransitionWorkflow::classify()` 持有；accepted commit/projection/state-advance 由 `AcceptedFrameTransactionWorkflow` + `AcceptedFramePostCommitWorkflow` 持有。
- `process()` 的 rejected-frame scheduler/publication 由 `RejectedFrameWorkflow` 持有；final summary/publish/stage-log emission 由 `TrackingFramePublicationWorkflow::publishFinalFrameOutcome()` 持有。
- 发现一个真实留存 owner：routine motion-prior request policy（连续帧时是否跳过 LK、是否禁用 large-step/low-confidence particle fallback）仍在 `BasicTrackingPipeline::process()` 内按 options 手写。

修正：

- 把 routine motion-prior request policy 移到 `TrackingAttemptOrchestrationWorkflow::makeRoutineMotionPriorRequest()`；`BasicTrackingPipeline::process()` 只调用该 workflow factory 后执行 `motionPrior_.estimate()`。
- 新增 workflow contract 覆盖 bootstrap/default、primary-coarse handles prior、lightweight prior、non-continuous gap 四种 request 组装结果，锁定原布尔语义不变。

关闭：

- P4-6 关闭：移走一个真实 candidate-entry policy owner；pipeline 保留 stage-order glue、adapter invocation、result status wrapping。
- 未引入新文件、未改算法阈值/候选选择/ReLOC/CUDA/output fusion。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` 通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group lifecycle` 通过。
- `git diff --check` 通过，仅提示当前 dirty 文件 LF/CRLF warning。

当前 active owner：

- none。


## 2026-07-25 执行项：P4-7 adapter / fine-aligner candidate-facts arbitration audit

target：

- 审计 `PriorPoseFineAligner`、`SequentialSurfacePoseProvider`、`LegacyFeatureReLOCAdapter` 是否仍只输出 candidate facts，最终 selected alignment / accepted recovery outcome 是否由 workflow 层持有。

non-target：

- 不改 ReLOC internals、不调 tracking 阈值、不改 candidate 选择规则、不跑 dataset/full matrix；不处理 sourceIndex=460 workflow-policy。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Align/*、src/TrackingV3/Pose/*、src/TrackingV3/Recovery/*、src/TrackingV3/Workflow/*（仅当发现一个 active final-arbitration owner 仍在 adapter/provider 内）
- focused workflow/pose/reloc contracts（仅当 C++ 变更需要锁定语义）

exit criteria：

1. 列出三个组件输出的 candidate/result facts 与最终仲裁 consumer。
2. 若某组件仍直接拥有 final selected winner/accepted recovery，只移走一个 owner；否则 evidence-close。
3. docs-only 至少 `git diff --check`；C++ 变更才跑 focused contract/build。

审计证据：

- `PriorPoseFineAligner::alignCandidates()` 调用 `align()` 获取内部细配准结果后，将 `lastAlignmentCandidates_` 或 selected-derived candidate facts 返回，并显式 `clearAdapterCandidateSelection()`；adapter 返回前不保留 `selectedCandidate=true`。
- `AttemptExecutor::executeWithInitializer()` 调 `fineAligner_.alignCandidates()` 后，由 `context.chooseAlignmentCandidate` / `CandidateSelector::selectAlignmentCandidate` 选取 usable candidate，再统一设置唯一 `selectedCandidate=true` 并写入 `attempt.alignmentResult`。
- `SequentialSurfacePoseProvider::estimateCandidates()` / `SequentialMotionPriorEstimator::estimate()` 只输出 `SurfacePoseResult` / `MotionPriorCandidateSet`；最终 selected prior source 由 `PoseInitializer` / `AttemptExecutor` 消费并记录到 alignment request，不在 pose provider 内提交 accepted pose。
- `SequentialSurfacePoseProvider::notifyFrameAccepted()` 才提交 accepted frame 到 provider state；这是 post-commit notification，不是 provider 对当前 frame 的 final arbitration。
- `LegacyFeatureReLOCAdapter::tryRecover()` 生成 feature/coarse/fine `ReLOCCandidate`，最终返回 `accepted=false`、`selectedCandidateSource=None` 的 candidate-facts result；fine candidate 只用 `selectable` 标记可被 workflow 采纳。
- `ReLOCRecoveryWorkflow::normalizeRelocResultForWorkflow()` 从 adapter candidates 中选择 accepted fine candidate 并调用 `applyAcceptedRelocCandidate()`；若 adapter 直接返回 accepted 但无 candidates，workflow 会清掉 accepted/poseValid，防止 adapter 私自拥有 accepted recovery outcome。

判定：

- 当前三个被审计组件没有 active final-arbitration owner：fine alignment winner、motion prior/prior source、ReLOC accepted recovery 均由 workflow/executor 层采纳。
- `PriorPoseFineAligner` 内部的 `select*` options 和 `used*` 字段属于单次细配准算法内部候选事实/diagnostics，不是 pipeline-level final selected attempt。
- `SequentialSurfacePoseProvider` 的 tracking-only transient advancement 是 prior-chain state，不是 accepted-frame truth；accepted truth 仍通过 post-commit notify 进入 provider。

关闭：

- P4-7 evidence-close；未修改 C++。当前 active owner 回到 none。

验证：

- docs-only closure；执行 `git diff --check`。


## 2026-07-25 执行项：P4-8 next-owner dirty baseline / TrackingLogSchema observability contract audit

dirty baseline：

- 当前 branch：`refactor...origin/refactor [ahead 11]`。
- 当前 dirty scope：`docs/planning/progress.md`、`src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`、`src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`、`src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.h`、`tests/TrackingV3WorkflowContract.cpp`。
- `manual_replace/` 当前未出现在 `git status --short --branch`；继续作为显式排除项，不 stage、不 commit。
- P4-6 是已验证 C++ 改动，后续如要交付应先做 commit hygiene；用户已明确“不必为它提交，进入下一步”，因此本轮只开 docs/observability 边界，避免继续堆新 C++。

target：

- 审计 `docs/planning/TrackingLogSchema.md` 是否覆盖 reference diagnostics、attempt diagnostics 与 committed pose/world-pose history 的区别，并对齐当前 session backend / CUDA resident summary 口径。

non-target：

- 不改 C++ logging emitters、不改 runtime behavior、不跑 dataset/full matrix。
- 不重开 P1 `sourceIndex=460` workflow-policy，不重复 CUDA active/fallback/speed proof。
- 不改 tracking 阈值、ReLOC internals、dataset gate、CUDA output fusion 或 PointImage/RangeImage V3 core。

touched files：

- docs/planning/progress.md
- docs/planning/TrackingLogSchema.md（仅当发现 schema 文档落后于当前日志/CSV contract）

exit criteria：

1. 源码/文档证据说明 schema 是否区分 reference diagnostics、attempt diagnostics、committed pose/world-pose history。
2. 若 schema 缺当前字段，只补文档 contract；不改 C++ emitter。
3. 执行 `git diff --check`；不跑 C++ build。

审计证据：

- `TrackingLogSchema.md` 已有“当前 typed 输出所有权”表，明确稳定帧决策、帧级诊断、attempt run-summary、committed pose/projection 与 resident backend/session summary 的输出边界。
- `SlamSample::WriteTrackingV3PoseDiagnosticsCsv()` 当前 header 包含 `attemptKindName`、`parentAttemptKind`、`alternatePriorHypothesis`、`frameSummaryFinalAttemptKind`、`frameSummaryTsdfRetry*`、`frameSummaryParticlePriorRetry*` 与 projection ordinal/status/handle-match 字段；这些是 candidate/attempt/projection diagnostics，不是默认 info contract。
- `SlamSample::WriteTrackingV3ReferenceDiagnosticsCsv()` 当前 header 覆盖 `allowReferenceRescue`、selected candidate/source/status、TSDF raw/template/native/guide 支撑、guide stale restart，以及 map-projective grounded/provisional frame counts。
- `SlamSample::WriteTrackingV3WorldPoseDiagnosticsCsv()` 当前从 `AcceptedFrameStore::committedRecords()` 建 world-pose 输出；`ReferenceOnlyProvisional` record 写 `hasWorldPose=0, poseSource=v3-provisional-deferred`，只有非 provisional committed pose 写 `hasWorldPose=1, poseSource=v3-committed`。
- `TRACKING_V3_SESSION_BACKEND` production/runtime 与 `SlamSample` 正常路径共享字段；`SlamSample` 对 invalid CUDA config 有 `selectedBackend=none reason=invalid_cuda_configuration` 的启动失败行。
- CUDA resident state summary 当前输出 allocation、resident frame upload、integration、resident reference capability/attempt/success/fallback/valid 与耗时；这只是 tracking-reference capability，不是 CUDA output fusion。

修正：

- 补充 `TrackingLogSchema.md` 中 invalid CUDA session backend 错误行、CUDA resident TSDF state summary、candidate/attempt diagnostics、world-pose deferred publication 以及 reference diagnostics 新字段边界。
- 未修改 C++ emitter、runtime behavior、测试或配置。

关闭：

- P4-8 关闭：schema 已覆盖 reference diagnostics、attempt diagnostics、committed pose/world-pose history 与 resident backend/session summary 的区别。
- 当前 active owner 回到 none；当前 dirty tree 仍包含 P4-6 C++ 改动和 P4-8 docs 改动，未 stage、未 commit、未 push。

验证：

- `git diff --check` 通过；仅提示当前 dirty 文件 LF/CRLF warning。


## 2026-07-25 执行项：P5-1 ponytail review cleanup

target：

- 收口 `e38f33e` ponytail review 中可安全落地的状态 promotion 与 focused contract 冗余，保持 P5-1 类型边界和行为不变。

non-target：

- 不改状态转移、candidate 选择、tracking 阈值、ReLOC、CUDA、lifecycle、FrameStorage 或 public API。
- 不删除本 sprint 按用户硬约束记录的逐 owner target/non-target/touched files/exit criteria/evidence；该 docs 建议 evidence-close。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Workflow/TrackingModeStateMachine.cpp
- tests/TrackingV3WorkflowContract.cpp

exit criteria：

1. reference anchor promotion 从字段手工复制收缩为共享 snapshot 的类型化 aggregate copy。
2. contract 删除默认值重复赋值、accepted 直接赋值重复断言和复杂 opaque payload，同时保留完整 anchor promotion 与 non-promotion 保护。
3. Release `TrackingV3ContractTest` 构建及 `--group lifecycle` 通过，`git diff --check` 通过。

当前 active owner：P5-1 ponytail review cleanup。

实现与判定：

- `commitAccepted()` 使用 `TrackingReferenceAnchorState{state_.accepted}` 完成共享 snapshot aggregate copy，删除 6 个字段的手工同步；新增 snapshot 字段时不再需要维护第二份复制列表。
- focused contract 删除显式 `Identity` / `false` 默认值、accepted 直接赋值重复断言、无关 extent 和 `vector<float>` opaque payload；改用 `std::make_shared<int>(1)`，保留 anchor pose/valid/frameId/prior/reference/frame 完整 promotion 断言及 non-promotion 保护。
- `docs/planning/progress.md` 的历史 owner 记录不压缩：这些 target/non-target/touched files/exit criteria/evidence 是用户明确要求的 architecture closure 审计证据，不属于可删除的生产复杂度。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` 通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group lifecycle` 通过。
- `git diff --check` 通过；仅有当前 dirty 文件的 LF/CRLF warning。

关闭：

- P5-1 ponytail review cleanup 完成；可落地的 4 个 review finding 已关闭，docs finding 按硬约束 evidence-close。
- 当前 active owner 回到 none。


## 2026-07-26 执行项：撤销错误的叠帧点云导出

target：

- 删除本轮错误生成的 refined-pose / point-map fallback 叠帧点云产物，并撤销 `SlamSample` 中把空 point map fallback 成 refined-pose 叠帧点云的代码。

non-target：

- 不重新定义“拼接后 mesh 的点云”；后续只允许从最终融合 mesh / TSDF mesh 派生点云。
- 不改 tracking 阈值、不改 ReLOC、不改 CUDA resident backend、不做 CUDA output fusion、不跑新的 12 组矩阵。
- 不删除 `dist/build`、`dist/bin`、`dist/lib` 或其它构建产物。

touched files：

- docs/planning/progress.md
- SlamSample/SlamSample.cpp
- dist/tracking-v3-cuda-diagnostic-pointcloud-smoke1/（删除）
- dist/tracking-v3-cuda-pointmap-fallback-smoke1/（删除）
- dist/tracking-v3-cuda-pointmap-matrix12/（删除）

exit criteria：

1. `SlamSample` 不再把 empty point map fallback 为 refined-pose 叠帧点云。
2. 删除本轮生成的叠帧 PLY/log/csv/json 输出目录，仅保留正常 build/bin/lib。
3. `git diff --check` 通过；active owner 回到 none。

当前 active owner：撤销错误的叠帧点云导出。

判定：

- 前一版 `refined-surface-map-fallback` 语义错误：它导出的是按每帧 refined pose 聚合的帧点云，不是用户要求的“拼接后 mesh 的点云”。
- `TrackingV3PointCloudSurfaceMap.ply` 这个名字在默认 CUDA resident reference 路径下不应伪装成最终 mesh 点云；后续如果需要点云，应从 `TrackingV3OctreeTsdfFusionMesh.ply` / final fusion mesh 顶点派生，或明确跑 mesh 导出路径。

执行：

- 已撤销 `SlamSample` 中 `exportPointCloudSurfaceMap` 触发 retain frames 以及 empty point-map fallback 到 refined-pose diagnostic map 的代码；现在不会再把叠帧点云写成 `TrackingV3PointCloudSurfaceMap.ply`。
- 已删除本轮错误生成目录：`dist/tracking-v3-cuda-diagnostic-pointcloud-smoke1/`、`dist/tracking-v3-cuda-pointmap-fallback-smoke1/`、`dist/tracking-v3-cuda-pointmap-matrix12/`。
- 已确认 `dist/` 下不再存在 `TrackingV3PointCloudSurfaceMap.ply` 残留。

验证：

- `cmake --build dist/build/x64-cuda-default --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` 通过。
- 当前 active owner 回到 none。

## 2026-07-26 执行项：Tracking V3 final mesh 点云 12 组导出

target：

- 生成 12 组默认 CUDA V3 “拼接后 mesh 的点云”：先导出 `TrackingV3OctreeTsdfFusionMesh.ply`，再从 mesh 顶点派生 vertex-only `TrackingV3FinalMeshPointCloud.ply`。

non-target：

- 不生成 refined-pose/identity/initial 叠帧点云；不恢复 `TrackingV3PointCloudSurfaceMap.ply` fallback。
- 不调 tracking 阈值、不改 ReLOC、不做 CUDA output fusion、不改 resident backend。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Commit/AcceptedFrameMapProjections.cpp
- tests/TrackingV3ProjectionContract.cpp
- dist/tracking-v3-cuda-meshpoint-matrix12/（生成输出；不 stage/commit）

exit criteria：

1. 12 组均 return code 0、无 timeout、默认 CUDA selected、无 startup CPU fallback。
2. 12 组均存在 final mesh PLY 和从 mesh vertices 派生的 vertex-only 点云 PLY。
3. `TrackingV3ProjectionContract` / `TrackingV3ContractTest` focused build 通过，`git diff --check` 通过。

当前 active owner：Tracking V3 final mesh 点云 12 组导出。

执行与验证：

- 首轮 12 组 final mesh 导出中，11 组直接生成 `TrackingV3OctreeTsdfFusionMesh.ply` 并已派生 vertex-only `TrackingV3FinalMeshPointCloud.ply`；`bareEquip04_upper/301_600` 初次失败于 final mesh projection：`legacy TSDF integration received no valid points`。
- 修复 `OutputFusionProjection`：仅对 final output projection 中单帧 `InvalidInput / legacy TSDF integration received no valid points` 做 skip 并推进 projection cursor；不影响 recovery/reference projection，通用 projection failure 仍失败。
- `TrackingV3ContractTest.exe --group all` 通过；CUDA `SlamSample` rebuild 通过。
- rerun `bareEquip04_upper/301_600` 后 return code 0，`selectedBackend=cuda`，`cpuFallbackAtStartup=false`，final mesh vertices=57,537 faces=108,920，并已派生 vertex-only 点云。
- 12 个 `TrackingV3FinalMeshPointCloud.ply` 均存在，点云 vertex count 等于对应 final mesh vertex count，且无 face header；总 vertices=851,194。`ccviewer` / MeshLab 打开为空的根因是前一次从 binary mesh PLY 用文本行切分抽取 vertex，生成的 binary payload 已损坏；已重写为 ASCII vertex-only PLY（x/y/z + rgb），12 个 header 均为 `format ascii 1.0` 且无 `element face`。

12 组 final mesh 点云输出：

| dataset | range | mesh vertices | mesh faces | point cloud |
|---|---:|---:|---:|---|
| bareEquip01_upper | 000_300 | 85,927 | 163,735 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip01_upper/000_300/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip01_upper | 201_500 | 73,995 | 141,421 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip01_upper/201_500/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip01_upper | 301_600 | 76,629 | 146,506 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip01_upper/301_600/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip02_lower | 000_300 | 44,364 | 83,850 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip02_lower/000_300/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip02_lower | 201_500 | 72,639 | 139,385 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip02_lower/201_500/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip02_lower | 301_600 | 80,419 | 152,285 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip02_lower/301_600/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip03_upper | 000_300 | 63,212 | 119,790 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip03_upper/000_300/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip03_upper | 201_500 | 67,895 | 128,188 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip03_upper/201_500/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip03_upper | 301_600 | 78,444 | 149,272 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip03_upper/301_600/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip04_upper | 000_300 | 77,301 | 146,513 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip04_upper/000_300/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip04_upper | 201_500 | 72,832 | 138,299 | `dist/tracking-v3-cuda-meshpoint-matrix12/bareEquip04_upper/201_500/v3/TrackingV3FinalMeshPointCloud.ply` |
| bareEquip04_upper | 301_600 | 57,537 | 108,920 | `dist/tracking-v3-cuda-meshpoint-rerun-bareEquip04_301_600/bareEquip04_upper/301_600/v3/TrackingV3FinalMeshPointCloud.ply` |

关闭：

- 本轮 12 个点云均来自 final mesh vertices，不是 refined-pose / identity / initial / frame-stacked 点云。
- 当前 active owner 回到 none。
## 2026-07-26 执行项：V3 final mesh 默认 legacy-like 输出

target：

- 将 V3 final mesh 默认输出和 matrix 统计统一为 legacy-like `FinalFusionFront.ply`，目录产物只保留 12 组最终融合 mesh。

non-target：

- 不恢复任何 point cloud / point-map / refined-pose 叠帧导出。
- 不调 tracking 阈值、不改 ReLOC、不做 CUDA output fusion、不改 resident backend。
- 不 stage/commit `dist/` 生成产物。

touched files：

- docs/planning/progress.md
- SlamSample/SlamSample.cpp
- tools/run_slam_sample_dataset_matrix.py
- dist/tracking-v3-cuda-final-mesh-12-legacy-like/（保留）
- dist/tracking-v3-cuda-final-mesh-12/、dist/tracking-v3-cuda-meshpoint-matrix12/、dist/tracking-v3-cuda-meshpoint-rerun-bareEquip04_301_600/（删除）

exit criteria：

1. V3 export mesh 产物名为 `FinalFusionFront.ply`，不再默认写 `TrackingV3OctreeTsdfFusionMesh.ply`。
2. Matrix runner 对 V3 mesh 统计读取 `FinalFusionFront.ply`。
3. 删除临时 point/meshpoint 产物目录，保留 legacy-like 12 mesh 目录；build 与 `git diff --check` 通过。

当前 active owner：V3 final mesh 默认 legacy-like 输出。

执行与验证：

- `SlamSample` V3 final mesh filename 已改为 `FinalFusionFront.ply`；`TRACKING_V3_LEGACY_OCTREE_TSDF_SUMMARY` 和 `PLY_EXPORT_SUMMARY` 均使用该文件名。
- `tools/run_slam_sample_dataset_matrix.py` 的 V3 mesh stats 已改为读取 `FinalFusionFront.ply`。
- 删除临时目录：`dist/tracking-v3-cuda-final-mesh-12/`、`dist/tracking-v3-cuda-meshpoint-matrix12/`、`dist/tracking-v3-cuda-meshpoint-rerun-bareEquip04_301_600/`；只保留 `dist/tracking-v3-cuda-final-mesh-12-legacy-like/`。
- CUDA `SlamSample` rebuild 通过；单组 smoke 生成 `FinalFusionFront.ply`，return code 0，`selectedBackend=cuda`，`cpuFallbackAtStartup=false`；smoke 临时目录已删除。

关闭：

- V3 默认 mesh 输出已 legacy-like；当前 active owner 回到 none。
## 2026-07-25 执行项：P1-3C TrackingFrameSummary stable-summary / typed-trace regression audit

dirty baseline：

- 当前 branch：`refactor...origin/refactor [ahead 12]`。
- 当前 worktree clean；P4 workflow / observability closure 已提交为 `9803807 refactor(tracking-v3): 收口 P4 workflow 与观测边界`。
- `.codegraph/` 当前不存在，按仓库规则使用 `rg` / 定点读取。

target：

- 复核当前 `TrackingFrameSummary`、`TrackingFrameDecisionSummary`、`TrackingFrameDiagnosticTrace`、metrics sink、publisher、CSV writers 与 contracts 的真实 consumer，判断 P1-3A/B 是否仍成立：稳定 public summary 是否已经是窄投影，raw carrier 是否只服务 typed trace / offline diagnostics / contract。

non-target：

- 不删除/重命名字段，不改 CSV 格式，不改 runtime/logging behavior。
- 不重开 P1-2 failure-value count reduction，不改 tracking/map/pose/CUDA/ReLOC/threshold/dataset gate。
- 不跑 dataset/full matrix；除非有 C++ 变更，否则只做 docs/check。

touched files：

- docs/planning/progress.md
- docs/planning/2026-07-23-tracking-v3-p1-metrics-summary-consumer-audit.md（仅当当前源码证据让旧 audit 需要补充）
- src/TrackingV3/Metrics/*、src/TrackingV3/Publish/*、src/TrackingV3/Diagnostics/*、SlamSample/SlamSample.cpp、tests/*（只读审计；仅发现一个安全字段族 owner 时另开代码切片）

exit criteria：

1. 重新列出当前 direct consumers，并按 stable public summary / typed trace / offline CSV diagnostic / contract-only / producer-forwarder 分类。
2. 若 public stable summary 仍只消费 `TrackingFrameDecisionSummary`，P1-3C evidence-close；若发现 raw `TrackingFrameSummary` 泄漏到 public summary，只选一个字段族 owner。
3. `git diff --check` 通过；无 C++ 变更则不跑 build。

审计证据：

- `TrackingMetricsTypes.h` 当前仍把完整 `TrackingFrameSummary` 作为 pipeline 到 metrics sink 的内部载体；`frameDecisionSummary()` 只投影 event/frame/status/prior/reference/residual/overlap/correspondence/reason，`frameDiagnosticTrace()` 只投影 alignment/reference/recovery/coarse/quality 子结构。
- `StreamingTrackingMetricsSink::publishFrameSummary()` 立即把 raw carrier 投影为 `lastDecisionSummary_` 和 `lastDiagnosticTrace_`，类内不保存 `TrackingFrameSummary` 原始对象；这是当前 stable public summary / typed trace 边界。
- `CollectingTrackingMetricsSink` 保留 `std::vector<TrackingFrameSummary>`，但用途是 diagnostic/test carrier：`SlamSample` 的 `TrackingV3DiagnosticMetricsTee` 同时转发到 streaming sink 与 collecting sink，后者供 runtime failure log 和 `TrackingV3PoseDiagnostics.csv` 使用。
- `TrackingFramePublicationWorkflow`、`AcceptedFramePostCommitWorkflow`、`RejectedFrameWorkflow` 是 raw summary producer/forwarder；它们组装 final/accepted/rejected frame facts 并发布，不定义新的 public stable summary。
- contract consumer 仍是 focused diagnostics：`TrackingV3MetricsContract` 显式断言 stable projection、diagnostic trace、collecting raw carrier 与 streaming sink 的投影行为；pipeline/retry/recovery/reloc/concrete contracts 读取 raw fields 是 safety/diagnostic contract，不是 product public summary。
- `TrackingLogSchema.md` 当前已写明 `TrackingFrameSummary` 不等于默认 info 稳定协议；稳定帧决策、帧级诊断、attempt/run summary、committed projection、resident backend/session summary 分属不同输出边界。

判定：

- P1-3A/B 当前仍成立：stable public summary 没有重新读取 raw `TrackingFrameSummary`；默认稳定面是 `TrackingFrameDecisionSummary`，typed trace 是 `TrackingFrameDiagnosticTrace`。
- raw `TrackingFrameSummary` 没有新的 public stable-summary 泄漏；它仍服务 offline CSV diagnostics、runtime failure diagnostics、producer-forwarder 和 contracts。
- 不打开字段删除/CSV 迁移 owner；若后续要收缩 raw carrier，只能按单一字段族开新边界，并先定义 trace/CSV replacement。

关闭：

- P1-3C evidence-close；未修改 C++。当前 active owner 回到 none。

验证：

- `git diff --check` 通过；仅提示当前 dirty 文件 LF/CRLF warning。无 C++ 变更，不跑 build。


## 2026-07-25 执行项：P5-0 Tracking V3 architecture closure sprint dirty baseline

dirty baseline：

- 当前 branch：`refactor...origin/refactor [ahead 12]`；本轮不 push、不自动 commit。
- 当前 worktree 仅有 `docs/planning/progress.md` dirty，内容是上一项 P1-3C docs-only evidence-close；该 dirty scope 保留，后续可与实质架构 owner 一起交付或最后统一提交。
- `git diff --stat` 仅显示 `docs/planning/progress.md` 54 行新增；`git diff` 未发现 C++、测试、配置或生成物改动。
- `.codegraph/` 当前不存在，按仓库规则使用 `rg` 与定点源码读取。
- `manual_replace/` 继续作为显式排除项，不 stage、不 commit。

target：

- 建立本次连续 Tracking V3 architecture closure sprint 的入口边界，并以当前源码 / git 状态替代旧标签作为后续判断依据。
- 先按单一 owner boundary 顺序推进 P5-1 `TrackingModeStateMachine` state type split；若源码已满足边界则 evidence-close，不为收尾硬写代码。

non-target：

- 本项不改 C++、测试、运行时配置、日志协议或构建边界。
- 不重开 P0/P1/P2/P3/P4，不做 CUDA active/fallback/speed proof，不做 tracking 阈值、dataset gate、ReLOC internals、CUDA output fusion、full matrix 或下游项目分析。
- 不处理 `sourceIndex=460` workflow-policy，不把 `PointImage` / `RangeImage` 放回 V3 core。

touched files：

- `docs/planning/progress.md`

exit criteria：

1. 当前 branch、ahead 状态、dirty scope、未 stage/未 push 约束已记录。
2. P1-3C docs-only dirty 被明确保留，且 `manual_replace/`、生成物继续排除。
3. P5-1 被指定为下一个且唯一 active owner；P5-0 完成后 active owner 回到 none。

关闭：

- P5-0 dirty baseline / architecture closure entry 完成；未修改 C++。
- 当前 active owner：none；下一 owner 仅允许开启 P5-1 TrackingModeStateMachine state type split。

验证：

- 待本项写入后执行 `git diff --check`；无 C++ 变更，不跑 build。


## 2026-07-25 执行项：P5-1 TrackingModeStateMachine state type split

target：

- 审查并收口 `TrackingWorkflowState`、`TrackingModeStateMachine`、`TrackingReferenceRequestFactory`、`AttemptExecutionContext`、recovery workflow 与 post-commit workflow 中 `TrackingAcceptedState` / `generic TrackingAcceptedState` 的真实语义。
- 判断 committed accepted summary、reference anchor snapshot、pending recovery candidate 是否已经由不同类型/明确字段边界表达；只有存在实际混用且能保持行为不变时，才做这一组最小 state-type split。

non-target：

- 不改 candidate 选择、tracking 阈值、PoseValidator、ReLOC internals、CUDA、FrameStorage、lifecycle effect、output/cache 或 CMake。
- 不改变 accepted/recovery 行为、runtime/logging/CSV schema 或 public API 语义。
- 不扩展到 P5-2 及后续 owner；新发现只记 backlog。

touched files：

- docs/planning/progress.md
- 只读审查：`src/TrackingV3/Workflow/*`、`src/TrackingV3/Pipeline/*`、`src/TrackingV3/Tracking/*`、`src/TrackingV3/Reference/*`、`tests/*` 中上述符号的直接定义与调用者。
- 若确认需要代码变更，仅允许该状态类型组及其 focused contract 文件。

exit criteria：

1. 列出三类状态的定义、写入者、读取者和生命周期，确认是否存在跨语义字段复用。
2. 若边界已足够清晰，则 evidence-close 并记录 stop-line；若不清晰，只实施最小类型拆分并保持调用行为不变。
3. docs-only 执行 `git diff --check`；若有 C++ 变更，仅运行 `TrackingV3ContractTest` 目标及相关 focused contract group。

当前 active owner：P5-1 TrackingModeStateMachine state type split。

审查证据：

- `TrackingPendingRecoveryState` 原本已经是独立 pending candidate；其写入仅来自 `AcceptedFramePostCommitWorkflow::advanceAcceptedState()`，读取来自 `TrackingModeStateMachine::beginFrame()`、`provisionalRecoveryWorkflow()`、`confirmPendingRecovery()` 与 `InitialAttemptWorkflow::executePendingRecoveryConfirmation()`。
- `TrackingAcceptedState` 原本同时用于 `TrackingWorkflowState::accepted` 和 `TrackingWorkflowState::referenceAnchor`，并被 `TrackingReferenceRequestContext::referenceAnchor`、initial/recovery workflow context、AttemptExecutor、CandidateSelector、ReLOC context 作为同一语义传递；这使 committed accepted truth 与可滞后的 reference anchor 在类型上不可区分。
- `TrackingModeStateMachine::commitAccepted()` 的 anchor promotion 原本是 `state_.referenceAnchor = state_.accepted`；该赋值已改为显式字段复制，保留 anchor 可滞后语义并阻止未来把 accepted wrapper 隐式当作 anchor。

实现：

- 新增共享 `TrackingStateSnapshot`，保留 pose/frame/prior/reference/frame payload 的共同表示。
- `TrackingAcceptedState` 明确标注 committed accepted truth；新增 `TrackingReferenceAnchorState` 明确标注 stable reference context。
- `TrackingReferenceRequestContext`、`InitialAttemptWorkflow`、`RecoveryAttemptWorkflow` 的 anchor 指针改为 `const TrackingReferenceAnchorState*`；request factory 的只读字段投影接受共享 snapshot。
- 未改 candidate selector、attempt arbitration、tracking threshold、ReLOC、CUDA、lifecycle 或 runtime output。

判定：

- P5-1 state type split 完成；这是实际类型混用的最小 owner 修正，不改变现有状态转移和 reference 选择行为。
- committed accepted summary、reference anchor snapshot、pending recovery candidate 现在分别由 `TrackingAcceptedState`、`TrackingReferenceAnchorState`、`TrackingPendingRecoveryState` 表达。
- 当前 active owner 回到 none；P5-2 lifecycle effect closure 尚未开启。

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` 通过，生成 `dist/bin/Release/TrackingV3ContractTest.exe`。
- `dist/bin/Release/TrackingV3ContractTest.exe --group lifecycle` 通过；未跑 full matrix。
- 待最终检查：`git diff --check`。


## 2026-07-25 执行项：P5-1 focused contract completion for state snapshot promotion

target：

- 补齐 `TrackingModeStateMachine::commitAccepted()` 的 focused contract，锁定 `TrackingAcceptedState` 到 `TrackingReferenceAnchorState` 的完整 snapshot 复制语义。
- 同时锁定 `promoteReferenceAnchor=false` 时 anchor 保持既有值，防止未来字段增加或手工复制遗漏重新引入 accepted/anchor 混用。

non-target：

- 不改生产 C++ 行为，不改 candidate 选择、tracking 阈值、ReLOC、CUDA、lifecycle、FrameStorage 或 public API。
- 不扩展到 pending recovery 之外的状态模型，不新增测试框架，不跑 full matrix。

touched files：

- docs/planning/progress.md
- tests/TrackingV3WorkflowContract.cpp

exit criteria：

1. contract 覆盖 pose、poseValid、frameId、priorSource、referenceSource、frame payload 的 promotion 结果。
2. contract 覆盖不 promotion 时 anchor 保持旧 snapshot，且 accepted 仍更新。
3. `TrackingV3ContractTest` 目标构建通过，运行包含 workflow state 的 focused group，并通过 `git diff --check`。

当前 active owner：P5-1 focused contract completion。

实现与验证：

- `tests/TrackingV3WorkflowContract.cpp` 补充 `commitAccepted()` focused contract：promotion=true 覆盖 pose、poseValid、frameId、priorSource、referenceSource、frame payload；promotion=false 覆盖 accepted 更新且 reference anchor 保持旧值。
- 未修改生产 C++ 行为；P5-1 owner 的类型拆分实现保持不变。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` 通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group lifecycle` 通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group all` 通过；未跑 full dataset matrix。
- `git diff --check` 通过；仅有当前 dirty 文件的 LF/CRLF warning。

关闭：

- P5-1 focused contract completion 完成；当前 active owner 回到 none。
- review 中记录的 snapshot promotion 测试缺口已关闭；剩余 `TrackingStateSnapshot` 到 reference request 的窄投影属于有意保留的 projection 边界，不在本 owner 扩展。


## 2026-07-25 验证项：Tracking V3 default-CUDA random 3/12 exit smoke

target：

- 从既有 12-pair 数据清单随机抽取 3 组，验证当前默认 Tracking V3 CUDA session 能在每组 300 秒硬超时内正常退出。

non-target：

- 不做 CUDA speed proof、active/fallback matrix、legacy 对比、PLY/mesh 质量判断、阈值调整或 full 12-pair matrix。
- 不改 C++、配置或 dataset gate；关闭 VTK 和最终 TSDF mesh 导出，只验证 runtime completion/exit。

touched files：

- docs/planning/progress.md
- `dist/tracking-v3-cuda-exit-smoke3/`（ignored generated runtime evidence，不 stage/commit）

exit criteria：

1. 三组均由 12-pair 清单随机选出，并逐组使用 300 秒 process timeout。
2. 三组均记录 `selectedBackend=cuda`、`cpuFallbackAtStartup=false`、return code 0、`timedOut=false`。
3. 每组 wall time 小于 300 秒，结束后无残留 `SlamSample` 进程。

执行证据：

- 随机结果：`bareEquip03_upper 301_600`、`bareEquip04_upper 000_300`、`bareEquip01_upper 000_300`。
- 首次按常规 `dist/build/x64` 重建后，日志显示该旧 cache 仍为 `SLAM_ENABLE_CUDA=OFF`，三组发生 startup CPU fallback；这些结果随后被清理，不计入 CUDA smoke 结论。
- 使用现有默认 CUDA build `dist/build/x64-cuda-default`（`SLAM_ENABLE_CUDA=ON`）重建当前 `SlamSample`；运行日志均为 `requestedGpu=true selectedBackend=cuda compiledWithCuda=true available=true allocated=true selectedDevice=0 cpuFallbackAtStartup=false fallbackReason=none`。
- `bareEquip03_upper 301_600`：requested/pose rows `300/300`，valid/missing world poses `296/4`，return code `0`，`timedOut=false`，process elapsed `10.156s`，harness total `9.870s`。
- `bareEquip04_upper 000_300`：requested/pose rows `301/301`，valid/missing world poses `287/14`，return code `0`，`timedOut=false`，process elapsed `10.641s`，harness total `10.394s`。
- `bareEquip01_upper 000_300`：requested/pose rows `301/301`，valid/missing world poses `301/0`，return code `0`，`timedOut=false`，process elapsed `9.719s`，harness total `9.455s`。
- 三组结束后 `Get-Process SlamSample` 无结果；没有残留 runtime 进程。

关闭：

- default-CUDA random 3/12 exit smoke 通过；三组均远低于 5 分钟限制并正常退出。
- 该验证不评价 tracking 精度或 mesh 输出，不重开 CUDA 性能/回退证明；当前 active owner 保持 none。


## 2026-07-25 执行项：P5-2 lifecycle effect closure

target：

- 审查 `Pause`、`Finish`、`Stop` 在 Tracking V3 runtime/facade/interface/lifecycle state machine 中是否具有真实 input drain、flush、cancel、timeout effect，而不只是状态标签。
- 只选择一个明确 lifecycle command effect owner；优先收口 documented/contract behavior，保持 public API 语义兼容。

non-target：

- 不改 output/cache/frame-storage、TrackingModeStateMachine、tracking 阈值、ReLOC internals、CUDA、dataset gate、CMake 或 public API 形状。
- 不把 lifecycle 审查扩展为线程模型重构；新发现只记 backlog。

touched files：

- docs/planning/progress.md
- 只读审查：`src/TrackingV3/Lifecycle/*`、`src/TrackingV3/Runtime/*`、`src/TrackingV3/TrackingFacade.*`、`src/Interface/SlamInterface.*`、`SlamSample/SlamSample.cpp`、相关 lifecycle/runtime contracts。
- 若确认需要 C++ 变更，仅允许一个 lifecycle command effect owner 及其 focused contract。

exit criteria：

1. 逐项列出 Pause / Finish / Stop 的当前 state transition、input effect、flush/cancel/timeout effect 和调用者。
2. 若当前行为已满足 public contract，则 evidence-close 并记录 stop-line；否则只实施一个 command effect 的最小修正。
3. docs-only 执行 `git diff --check`；若有 C++ 变更，仅运行相关 focused contract group。

当前 active owner：P5-2 lifecycle effect closure。

审查证据：

- `SlamInterface::Pause/Finish/Stop` 的 V3 分支只委托 `TrackingV3Runtime`；V3 lifecycle truth 不依赖旧 `_isRunning` mirror。
- `TrackingFacade::pause()` 先驱动 `ScanLifecycleStateMachine::pause()`，再调用 `TrackingSession::pauseInput()`；Pause 的明确 effect 是停止输入，不做 drain、flush、output catch-up 或资源同步。
- `TrackingFacade::finish(timeoutMs)` 接受 `Running` 或 `Paused`，lifecycle 记录 `Finishing` 后回到调用前状态；随后 `TrackingSession::finishInput(timeoutMs)` 关闭输入、保存 timeout、增加 drain/flush 计数，并通知 `OptimizationScheduler::FinishRequested`。
- `TrackingFacade::stop()` 驱动 lifecycle 到 `Idle`，调用 `TrackingSession::cancelInput()` 关闭输入并增加 cancel 计数，再通知 `StopRequested`；runtime stop result 暴露同一 facade/session summary，`SlamInterface` 随后销毁 V3 runtime。
- `TrackingSession` 当前没有异步 worker/queue；其 drain/flush/cancel 是同步 session effect 计数与 input gate，不能凭空扩展成线程 drain 或 output-fusion catch-up。
- 现有 `TrackingV3LifecycleConfigContract` 已覆盖 Pause 后 Finish、输入关闭、timeout、drain/flush、Start 重开输入、Stop cancel；`SlamInterfacePublicApiContract` 已覆盖 public `Start -> Pause -> IsPaused -> Finish -> IsPaused`。
- `docs/planning/2026-07-23-tracking-v3-p1-public-api-semantic-table.md` 已明确 Pause input-only、Finish point-map drain/flush、Stop cancellation/teardown 语义；当前源码与 contract 一致。

判定：

- P5-2 evidence-close；当前 lifecycle command 已有真实且可观测的 input drain/flush/cancel/timeout effect，不是仅状态标签。
- 不修改 C++，不重写 lifecycle state machine，不增加异步队列或 output/cache owner。
- 当前 active owner 回到 none；P5-3 typed FrameStorage / retainSurfaceFrame ownership 尚未开启。

验证：

- docs-only owner；执行 `git diff --check`，不跑 C++ build。


## 2026-07-25 执行项：P5-5 error/result model residual

target：

- 审查一个明确 residual：`TrackingResult<T>::failure.value` 是否在当前 production reader/writer 中真实造成 system error 与 domain rejection 混淆。
- 只迁移一个真实 owner；若 `failure.value` 只是 typed diagnostic/domain facts 且 reader 已按 success/failure 分流，则 evidence-close。

non-target：

- 不为 count reduction 继续拆，不先改 `TrackingResult<T>` 模板，不批量删除 failure payload，不改 tracking/map/pose/CUDA/ReLOC/lifecycle/threshold。
- 不修改已关闭 P1-2 owners；新发现只记 backlog。

touched files：

- docs/planning/progress.md
- 只读审查：当前仍有 direct `failure.value` reader/writer 的一个 owner 及其 focused contract。
- 若确认需要 C++ 变更，仅允许该单一 error/result owner。

exit criteria：

1. 证明一个具体 failure.value 是否被当作 system success/error 或 domain rejection 混读。
2. 若未发现真实混淆，则 evidence-close；若发现，只迁移一个 reader/writer owner。
3. docs-only 执行 `git diff --check`；若有 C++ 变更，仅运行相关 focused contract group。

当前 active owner：P5-5 error/result model residual。

审查证据：

- `TrackingResult<T>` 的 `operator bool()` 只由 typed `code` 决定；当前 production readers 先判断 result success/failure，再读取 `failure.value` 中的 domain/diagnostic facts。
- `SurfacePoseValidator` 的 recoverable rejection 将 `TrackingDecision` 放入 failure value，供 `AttemptExecutor` 记录 decision/reason 并进入 recovery workflow；它没有被当作成功结果提交。
- `SurfaceMapReferenceProvider` / alignment / pose-prior / commit writers 的 failure values 分别保留 reference quality、candidate facts、pose estimate 或 commit diagnostics；读取者在失败分支消费，不替代 `TrackingError.code/module/reason`。
- 已关闭的 P1-2 owners 已按单一 reader/writer 清理或 evidence-close；本轮没有发现新的 production reader 把 failure value 当作 system success/error，亦没有发现 domain rejection 被统一改写为不可恢复 system error。
- `TrackingResult<T>` 模板承担统一 typed transport；先改模板会扩大所有 subsystem 的 blast radius，当前没有足够 owner 证据支持。

判定：

- P5-5 evidence-close；不为 count reduction 继续拆，不改 `TrackingResult<T>`、failure payload 或 readers。
- 当前 active owner 回到 none；P5-6 CMake/module boundary 尚未开启。

验证：

- docs-only owner；执行 `git diff --check`，不跑 C++ build。


## 2026-07-25 执行项：P5-6 CMake/module boundary

target：

- 审查当前 CMake/source-list ownership 是否仍有真实 source duplication 或 build-owner 不清晰问题，确认是否需要一个最小 module boundary 修正。

non-target：

- 不为形式拆分 `TrackingV3Core` / `Legacy` / `Cuda` target，不重复 CUDA proof，不改源码模块职责、链接行为或产物布局。
- 不混入前述 P5 owner，也不处理生成物或 `manual_replace/`。

touched files：

- docs/planning/progress.md
- 只读审查：顶层 `CMakeLists.txt` 的 `SOURCE_FILES`、`TRACKING_V3_*_SOURCES`、contract target source ownership 与当前 git diff。

exit criteria：

1. 证明 source-list duplication / build ownership 是否仍是实际维护成本。
2. 若当前 CMake 已有单一 owner，则 evidence-close；否则只修一处明确重复。
3. docs-only 执行 `git diff --check`。

当前 active owner：P5-6 CMake/module boundary。

审查证据：

- 顶层 `CMakeLists.txt` 已由 `TRACKING_V3_LEGACY_DEPENDENCY_SOURCES`、`TRACKING_V3_SHARED_SOURCES` 与 `SOURCE_FILES` 组成单一 source ownership；主库、`TrackingV3ContractTest`、`TrackingV3ContractRunner` 和 `SlamSample` 复用同一 production source boundary。
- 当前 `git diff` 没有 CMake 改动；`rg` 未发现 P1-4B 关闭后重新出现的 literal duplicate cpp ownership。CUDA `.cu` 仍只由 `TrackingV3CudaKernels` 负责，未产生新的 target ownership 缺口。
- 现有独立 contract executable 和 `--group` 入口已经提供验证边界；新增 `TrackingV3Core/Legacy/Cuda` target 只会增加链接/导出维护，没有当前行为需求。

判定：

- P5-6 evidence-close；CMake/module boundary 当前已满足 source ownership 约束，不做形式拆 target。
- 本次 architecture closure sprint 的 P5-0 至 P5-6 连续 owner 审查完成；没有新增未关闭 C++ owner。
- 当前 active owner：none。后续新发现只进入 backlog，不自动扩展本 sprint。

验证：

- docs-only owner；执行 `git diff --check`，不跑 C++ build。


## 2026-07-25 Tracking V3 architecture closure sprint 总结

- P5-0：dirty baseline / entry boundary 已记录，保留 P1-3C docs-only dirty，不 push、不自动 commit。
- P5-1：完成 committed accepted summary、reference anchor snapshot、pending recovery candidate 的类型区分；`TrackingV3ContractTest --group lifecycle` 与 Release build 通过。
- P5-2：Pause / Finish / Stop 已证实具有真实 input gate、drain/flush/cancel/timeout effect；evidence-close。
- P5-3：FrameStorage/FrameHandle 是唯一 payload owner，SurfaceStorage 是 non-owning view；未发现真实重复 copy/lifetime owner，evidence-close。
- P5-4：SurfacePoseValidator 只验证单候选，最终 arbitration 在 executor/workflow；evidence-close。
- P5-5：failure.value 当前仅承载 typed diagnostic/domain facts，未发现 system error/domain rejection 混淆；evidence-close。
- P5-6：CMake source ownership 已由共享 source lists 收口，无新的 literal duplication；evidence-close。

当前 active owner：none。

总体验证：

- `git diff --check` 通过；无新增 docs error。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` 通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group lifecycle` 通过。
- 未跑 full matrix、dataset smoke、下游项目或重复 CUDA proof；未 stage、未 commit、未 push。


## 2026-07-25 执行项：P5-4 adapter aggregation split

target：

- 只审 `SurfacePoseValidator` 这一 adapter owner，确认它是否把 candidate facts、semantic evidence 与 workflow final decision 聚合在同一职责内。
- 若存在明确混合，只把一个可复用的事实/证据切面移出，保留 workflow/selector 的最终裁定；若当前边界已足够清晰则 evidence-close。

non-target：

- 不审或修改 ReLOC internals、PriorPoseFineAligner、SequentialSurfacePoseProvider、candidate selection、tracking 阈值、CUDA、FrameStorage、lifecycle 或 output/cache。
- 不改变 validator 判定结果、failure/status 语义或 public API；新发现只记 backlog。

touched files：

- docs/planning/progress.md
- 只读审查：`src/TrackingV3/Validate/SurfacePoseValidator.*`、调用它的 `AttemptExecutor` / workflow、相关 focused contracts。
- 若确认需要 C++ 变更，仅允许 `SurfacePoseValidator` 及其一个 focused contract owner。

exit criteria：

1. 列出 validator 产生的 candidate facts、semantic evidence、decision/status 写入者和消费者。
2. 若 validator 已只验证单候选并输出 facts，则 evidence-close；否则只迁移一个明确 aggregation owner。
3. docs-only 执行 `git diff --check`；若有 C++ 变更，仅运行相关 focused contract group。

当前 active owner：P5-4 adapter aggregation split（SurfacePoseValidator）。

审查证据：

- `ValidationInput` 由 `AttemptExecutor::executeValidation()` 组装，包含单次 alignment/reference/quality/prior/last-accepted facts；`SurfacePoseValidator::decide()` 只消费这组事实并产生一个 `TrackingDecision`。
- Validator 内部按固定顺序执行输入有效性、frame quality、confidence/overlap/correspondence/residual、pose-step、grounded/ungrounded reference、stale accepted-pose 与 legacy ICP special-case checks；summary 只记录计数和最后一次事实。
- `AttemptExecutor` 负责把 validator result 写回 attempt、标记 recoverable decision、追加 stage status；`CandidateSelector` / recovery workflow 仍负责候选/attempt 之间的最终选择，validator 不提交 accepted frame、reference、ReLOC 或 map state。
- focused contracts 直接验证 validator 的单候选 decision/reason/summary facts，并分别验证 workflow/candidate selector 的 arbitration；没有发现 validator 把跨候选事实聚合成 pipeline-level winner。

判定：

- P5-4 evidence-close；`SurfacePoseValidator` 已是单候选 semantic validator，不存在可安全拆出的 adapter aggregation owner。
- 不改 validator、阈值、failure/result model 或 workflow arbitration；若未来要拆，只能针对一个新增的 validation-evidence type，而不是机械搬运现有 checks。
- 当前 active owner 回到 none；P5-5 error/result model residual 尚未开启。

验证：

- docs-only owner；执行 `git diff --check`，不跑 C++ build。


## 2026-07-25 执行项：P5-3 typed FrameStorage / retainSurfaceFrame ownership

target：

- 审查 `FrameStorage`、`SurfaceTensor` view、`SurfaceSource` ownerToken 与 `retainSurfaceFrame()` 调用点，确认当前 frame lifetime/owner 是否存在真实重复 copy 或 transient owner 泄漏。
- 只迁移一个明确重复 copy/lifetime owner；若 production composition 已有单一 owner，则 evidence-close。

non-target：

- 不预铺 device frame residency，不新增 typed device view 框架，不改 CUDA backend、tracking/map/pose、lifecycle、ReLOC、阈值、dataset gate 或 output/cache。
- 不改变 `PointImage` / `RangeImage` 边界，不批量替换所有 frame call sites。

touched files：

- docs/planning/progress.md
- 只读审查：`src/TrackingV3/Surface/*`、`src/TrackingV3/FrameStorage*`、`src/TrackingV3/FrameIngress*`、`src/TrackingV3/Commit/*`、runtime composition 与相关 frame contracts。
- 若确认需要 C++ 变更，仅允许一个真实 owner 迁移及其 focused contract。

exit criteria：

1. 列出 FrameStorage owner、view、ownerToken、retainSurfaceFrame 的 producer/consumer/lifetime 证据。
2. 若没有真实重复 copy 或 lifetime 误用，则 evidence-close；若有，只修一个 owner。
3. docs-only 执行 `git diff --check`；若有 C++ 变更，仅运行相关 focused contract group。

当前 active owner：P5-3 typed FrameStorage / retainSurfaceFrame ownership。

审查证据：

- `FrameStorage` / `FrameHandle` 已明确是 frame payload 的唯一 owner；`SurfaceStorage` 只保存 `SurfaceTensor` attribute views，不持有底层 buffer。`SurfaceFrame::captureStorage()` 以 `shared_ptr<const void>` 建立 immutable `FrameHandle`，之后复制 `SurfaceFrame` 只复制 handle，不复制 payload。
- production `TrackingV3Runtime::buildSurfaceFrame()` 在 attaching positions/normals/colors/validity/labels views 后只调用一次 `captureStorage(payload)`；`AcceptedFrameStore::prepare()` 要求 captured handle、payload owner 与非空 storage，拒绝 transient frame。
- `AcceptedFramePostCommitWorkflow`、`TrackingModeStateMachine` accepted/reference/pending 状态、`SequentialSurfacePoseProvider` transient/tracking-only history 和 map deferred request 都通过 `SurfaceFrame` value 复制共享同一 `FrameHandle`；没有第二个 payload owner，也没有 deep-copy retention path。
- `sourceOwnerToken` 只属于 ingress/source provenance；它不是 frame lifetime owner。真正 lifetime 由 `FrameHandle::payloadOwner()` 保持，已有 ingress/accepted-frame contracts 覆盖二者区别。
- `hasCapturedFrameStorage()` 在 workflow、pose provider、fusion map 中有局部重复判断，但这是相同的 guard 事实，不是重复 copy 或错误 lifetime owner；把它预先抽成跨 subsystem helper 会扩大本 owner，且当前没有行为收益。

判定：

- P5-3 evidence-close；当前 production composition 已有单一 typed payload owner 和 shared-handle retention，未发现安全的真实重复 copy/lifetime 迁移点。
- 不预铺 typed device view/residency 框架，不改 `FrameStorage`、`SurfaceTensor`、`SurfaceSource` 或 retention call sites。
- 当前 active owner 回到 none；P5-4 adapter aggregation split 尚未开启。

验证：

- docs-only owner；执行 `git diff --check`，不跑 C++ build。


## 2026-07-25 执行项：P4-9 TrackingResidentMapBackend typed contract audit

target：

- 审计 `TrackingResidentMapBackend` typed contract 是否真实承载 accepted integration、tracking reference query 和 output projection capability，并确认当前 CUDA/CPU 路由没有把 P2 已关闭的 active/fallback/speed proof 重新打开。

non-target：

- 不重复 CUDA active/fallback/speed proof，不跑 CUDA build 或 dataset。
- 不实现 CUDA output fusion，不改 final mesh owner，不改 `TrackingFusionSurfaceMap` two-map-manager 路由。
- 不改 C++、tracking 阈值、ReLOC internals、dataset gate 或 workflow-policy。

touched files：

- docs/planning/progress.md
- src/TrackingV3/Reference/TrackingResidentMapBackend.h、src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp、src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp、src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp、src/TrackingV3/Runtime/TrackingV3ComponentGraph.*（只读审计；仅发现当前 contract 真实缺口时另开代码切片）

exit criteria：

1. 列出 backend support/capability、accepted integration、tracking reference query、output projection 的当前 owner。
2. 若 contract 已清楚表达 CUDA resident reference 可用且 output fusion unsupported，P4-9 evidence-close。
3. 执行 `git diff --check`；不跑 C++ build。

审计证据：

- `.codegraph/` 当前不存在，按仓库规则使用定点读取 / `rg`。
- `TrackingResidentMapBackendSupport` 显式表达 `backendKind`、`surfaceBackendKind`、`preferredResidency`、`cpuFallbackAvailable`、`acceptedFrameIntegration`、`trackingReferenceQuery`、`guideReferenceProjection`、`outputFusionProjection`。
- `CudaResidentTrackingMapBackend::support()` 当前返回 `CudaResidentTsdf` / `CudaTsdf` / `DevicePreferred`，`cpuFallbackAvailable=false`，按 `CudaTsdfSurfaceState` options/capability 打开 accepted integration 和 ordered/raycast tracking reference query，并固定 `outputFusionProjection=false`。
- `CudaResidentTrackingMapBackend::integrateAcceptedFrame()` 是 accepted-frame resident integration owner；`acquireReference()` 构造 CUDA guided raycast reference 并返回 `ReferenceSource::TsdfRaycast`、ordered reference frame/pose 和 resident quality；`projectOutputSurface()` 明确返回 `NotImplemented`。
- `TrackingReferenceSurfaceMapService` 是 active accepted/reference query consumer：GPU session 且配置允许 resident primary 时，accepted update 会先调用 backend integration；TSDF raycast reference acquire 会优先走 backend `acquireReference()`，并记录 resident attempt/success/fallback/valid 与 reference diagnostics。
- `TrackingFusionSurfaceMap` 仅在 `support().outputFusionProjection` 为 true 时委托 resident backend 输出 mesh；当前 CUDA backend support 为 false，因此 final mesh 仍走 dedicated tracking reference map 或 legacy fusion map extraction。
- `TrackingV3ComponentGraph` 只在 `gpuSessionSelected_` 时把 CUDA resident backend 注入 surface map 和 tracking reference service；GPU session compute context 为 `DevicePreferred/Cuda/no frame-level fallback`，output projection capability 固定 `LegacyOctreeTsdf + residentOutputFusionProjection=false`。
- contract 覆盖已有：inactive/active CUDA resident support、output fusion unsupported、resident integration skip/fail/success、resident reference success/failure diagnostics、以及仅当 backend support output projection 时才委托 resident output mesh。

判定：

- 当前 typed resident backend contract 已真实承载 accepted integration 与 tracking reference query；CPU fallback 只在 session startup 层面，运行期 resident reference failure 通过 service fallback/error stats 表达，不伪装成 output fusion。
- CUDA output fusion 明确 unsupported，final mesh owner 仍是 `OutputFusionProjection(... legacyOctreeMap_)` / legacy fusion map extraction；不应把 P4-9 扩展成 CUDA output fusion 或 two-map-manager cleanup。

关闭：

- P4-9 evidence-close；未修改 C++。当前 active owner 回到 none。

验证：

- `git diff --check` 通过；仅提示当前 dirty 文件 LF/CRLF warning。


## 2026-07-26 执行项：P5-output final mesh materialization closure

target：

- 解决默认 CUDA 模式下 `FinalFusionFront.ply` 导出阶段 `meshServiceExtractSec`
  过大问题：让最终 mesh 使用运行期已物化的 CPU tracking-reference TSDF map，
  避免 `OutputFusionProjection::extractFinalMesh()` 在导出时全量 replay
  accepted-frame journal。

non-target：

- 不实现 CUDA output fusion，不调 tracking 阈值，不改 ReLOC internals，不加
  dataset gate，不改 candidate selection / pose arbitration，不把 `PointImage` /
  `RangeImage` 放回 V3 core，不跑 full matrix。

touched files：

- docs/planning/progress.md
- docs/planning/2026-07-26-tracking-v3-output-fusion-materialization-plan.md
- src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.h
- src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp
- src/TrackingV3/Runtime/TrackingV3ComponentGraph.h
- src/TrackingV3/Runtime/TrackingV3ComponentGraph.cpp
- src/TrackingV3/Runtime/TrackingV3Runtime.cpp
- SlamSample/SlamSample.cpp
- tests/TrackingV3ResidentMapContract.cpp

exit criteria：

1. 默认 CUDA service 在 resident reference primary 时仍能为 final mesh 维护
   CPU tracking-reference TSDF map。
2. V3 final mesh call sites 先读取已维护的 tracking-reference mesh，只有不可用时
   才 fallback 到 output projection replay。
3. `git diff --check`、`TrackingV3ContractTest` 和一个 focused V3 mesh smoke 通过。

当前 active owner：P5-output final mesh materialization closure。

实施记录：

- 新增方案文档：
  `docs/planning/2026-07-26-tracking-v3-output-fusion-materialization-plan.md`。
- `TrackingReferenceSurfaceMapServiceOptions` 新增
  `updateTrackingMapForFinalMesh`；默认 CUDA resident reference primary 时，只要
  config 已允许 tracking-reference final mesh，就继续在 hot path 维护 CPU
  tracking-reference TSDF map。
- `TrackingV3ComponentGraph::extractFinalMesh()` 现在先读取已维护的
  `trackingReferenceOctreeMap_`；只有该 map 未维护/不可用且允许 fallback 时，
  才调用 `OutputFusionProjection::extractFinalMesh()`。
- Runtime realtime mesh snapshot 使用 `extractFinalMesh(false)`，避免在实时回调里
  触发 output-projection replay；`GetFusionData(isMesh=true)`、save mesh cache 和
  `SlamSample` final export 使用允许 fallback 的 final mesh helper。
- `SlamSample` 新增 `TRACKING_V3_FINAL_MESH_SOURCE_SUMMARY`，记录 final mesh 是
  `trackingReferenceMap` 还是 `outputProjectionReplay`。
- `TrackingV3ResidentMapContract` 覆盖 resident CUDA primary + final mesh
  materialization 时仍更新 CPU tracking map。

验证：

- `git diff --check`：通过；仅 CRLF/LF warning。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist/bin/Release/TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64-cuda-default --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- Focused smoke（保留 PLY）：
  `dist/tracking-v3-output-fusion-materialization-smoke-keep-ply`，
  `bareEquip01_upper / 000_300`，returnCode=0，elapsedSec=`12.109`，
  `meshExtractSec=0.110`，`meshServiceExtractSec=0.109`，
  `meshExportSec=0.019`，`meshVertices=83238`，`meshFaces=158484`。
- Focused log 证据：
  `TRACKING_V3_FINAL_MESH_SOURCE_SUMMARY source=trackingReferenceMap trackingReferenceFrames=157 trackingReferenceVertices=83238 outputIntegrationAttempts=0 outputCatchUpSec=0.000`。

判定：

- P5-output final mesh materialization closure 已关闭；默认 CUDA final mesh 导出不再
  在正常路径触发 293~301 帧 output-projection replay。
- 当前 active owner 回到 none。


## 2026-07-26 执行项：GO-0 loop closure / pose graph next-stage document

target：

- 将“回环检测 + 全局位姿图优化”下一阶段方案整理成独立文档，供新对话继续评估。

non-target：

- 不改 C++，不接 optimization backend，不引入第三方库，不直接合并
  `D:\code\slam-refactor-global-opt` dirty worktree。

touched files：

- docs/planning/progress.md
- docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md

exit criteria：

1. 文档说明 `global-opt` 原型能复用和不能复用的边界。
2. 文档列出 GTSAM / g2o / Ceres / Open3D 等下一阶段候选方案与推荐顺序。
3. 文档提供新对话可直接引用的 prompt。

实施记录：

- 新增
  `docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md`。
- 明确 `global-opt` dirty 原型是 batch-end pose optimization / refusion 参考，
  不是完整 loop closure 方案。
- 推荐下一阶段按 GO-1 batch-end 接口、GO-2 conservative LoopCueDetector、
  GO-3 pose graph backend、GO-4 batch re-fusion closure 分 owner 推进。

验证：

- `git diff --check`：通过；仅 `docs/planning/progress.md` CRLF/LF warning。
- 新建文档 whitespace check：通过。

判定：

- GO-0 loop closure / pose graph next-stage document 已关闭。
- 当前 active owner 回到 none。

## 2026-07-26 执行项：GO-0 方案收敛为实时 surface-revisit pose graph

target：

- 将用户确认的下一阶段推荐方法写回
  `docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md`。

non-target：

- 不改 C++、不接优化 backend、不改变 ReLOC internals。
- 不以 GTSAM/g2o/Ceres 的安装情况作为算法方案判断条件。

结果：

- 推荐方法收敛为 keyframe/anchor 级、增量式、鲁棒 SE(3) pose graph + 后台有界平滑。
- 明确区分 `SequentialEdge`、`RecoveryEdge` 和 `SurfaceRevisitEdge`。
- 加入 ReLOC 断连续连和同牙不同面 surface overlap 的专用语义说明与 Mermaid 算法路径图。
- 阶段顺序调整为 graph snapshot/scheduler owner、LoopCue/SurfaceRevisitVerifier、shadow pose graph、versioned background refusion。

验证：

- `git diff --check`：通过；仅保留已有 CRLF/LF warning。
- 文档复核：包含 2 个 Mermaid 算法图，边类型、阶段顺序和 prompt 已对齐实时 surface-revisit pose graph 方案。

## 2026-07-26 执行项：审查并补齐实时全局优化方案的实施契约

target：

- 审查 `2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md`，使其能按现有 Tracking V3 owner boundary 拆分实现。

non-target：

- 不改 C++、不运行优化器、不调 tracking 阈值、不修改 ReLOC internals。
- 不把 GTSAM/g2o/Ceres 的安装情况作为方案判断条件。

结果：

- 增加 `GraphFrameSnapshot`、typed edge fact、`OptimizedPoseOverlay` 的字段和 epoch 版本契约。
- 明确 `SurfaceMapIntegrationRequest` 的裸指针不得跨线程，后台不能读取 `AcceptedFrameStore` 或 live `SurfaceMap`。
- 明确 ReLOC 先生成 recovery observation；历史 anchor 未完成 attribution 时保持 `PendingAttribution`，不能直接当回环。
- 增加首版 snapshot 全量保存与 keyframe/node admission 分层、lost gap 不生成伪顺序边、anchor/index 策略、verifier 的独立几何验证步骤、GO-1~GO-4 的 owner、输入/输出、阶段门和异常验收项。
- 明确 `sourceIndexValid=false` 时不使用 frame gap 推断空间顺序，并补齐 mailbox overflow 的 `NeedsResync`/完整 immutable generation 规则。
- 明确 V3 `GlobalOptimization()` 的可实施语义为异步 request enqueue，不同步等待优化或重融合。

验证：

- 文档 3 个 Mermaid 图、关键字段、阶段顺序和现有源码 owner 已复核；`git diff --check` 通过（保留已有 CRLF/LF warning）。

## 2026-07-27 执行项：制定 GO loop closure / pose graph 工作计划

target：

- 将
  `docs/planning/2026-07-26-tracking-v3-loop-closure-pose-graph-next-stage-plan.md`
  转换为当前活跃 `task_plan.md` 工作队列。

non-target：

- 不改 C++，不接 solver，不实现 LoopCueDetector，不运行数据集。
- 不以 GTSAM/g2o/Ceres 是否安装作为阶段判断条件。

touched files：

- docs/planning/task_plan.md
- docs/planning/progress.md

exit criteria：

1. `task_plan.md` 明确 GO-0 complete、GO-1 next、GO-2~GO-4 blocked。
2. GO-1 拆成最小实施队列，并列出非目标。
3. 本轮只产生文档计划变更；后续代码修改前必须另起 progress scope。

实施记录：

- 将当前目标从 Tracking V3 封箱口径切换为 GO loop closure / pose graph 下一阶段。
- 明确当前唯一可打开 owner 为 GO-1：Graph snapshot 与后台 scheduler owner。
- 记录 GO-1A~GO-1F 队列：scope baseline、graph contract types、snapshot publication、
  scheduler/mailbox、public API semantics、contract verification。

## 2026-07-27 执行项：GO-1 Graph snapshot 与 scheduler owner 实施

target：

- 建立 V3 global optimization 的最小 graph snapshot / typed edge fact /
  scheduler request 契约，使 `GlobalOptimization()` 在 V3 下能表达异步入队语义。

non-target：

- 不接 GTSAM/g2o/Ceres，不实现 pose graph solver。
- 不实现 `LoopCueDetector` / `SurfaceRevisitVerifier`，不做几何回环验证。
- 不做 refusion，不发布 optimized mesh，不修改 tracking pose、accepted truth 或 ReLOC internals。

anticipated touched files：

- docs/planning/progress.md
- src/TrackingV3/Optimization/GraphTypes.*
- src/TrackingV3/Optimization/OptimizationScheduler.*
- src/TrackingV3/Workflow/AcceptedFramePostCommitWorkflow.*
- src/TrackingV3/Runtime/TrackingV3Runtime.*
- src/Interface/SlamInterface.cpp
- tests/TrackingV3ContractTest.cpp
- tests/TrackingV3AcceptedFrameStoreContract.* 或新增 focused contract file
- CMakeLists.txt（仅当新增源文件需要纳入 target）

exit criteria：

1. Contract test 覆盖 snapshot 不跨裸指针、`RecoveryGap/Unknown` 不生成 sequential edge、
   queue overflow `NeedsResync`、stale epoch/request reject、V3 `GlobalOptimization()` 入队。
2. `OptimizationScheduler::pollRequest()` 不再把正常空队列表示为 `NotImplemented`。
3. `TrackingV3ContractTest` build/run 通过；必要时再 build `SlamSample`。

实施记录：

- GO-1A 起步：先复查 `AcceptedFramePostCommitWorkflow`、`AcceptedFrameStore`、
  `OptimizationScheduler`、`TrackingV3Runtime`、`SurfaceMapIntegrationRequest`、
  `ReLOCResult` 和 public `GlobalOptimization()` 当前契约。
- 新增 `src/TrackingV3/Optimization/GraphTypes.*`，定义 `GraphFrameSnapshot`、
  `PredecessorContinuity`、node admission、typed edge facts 和
  `OptimizedPoseOverlay` 契约。snapshot 只复制 scalar fact 并持有 retained
  `SurfaceFrame`，不保存 `SurfaceMapIntegrationRequest` 的 `frame`、
  `orderedReferenceFrame` 或 native view 指针。
- `OptimizationScheduler` 现在能接收完整 `AcceptedFrameRecord`，发布 graph snapshot，
  只在 `predecessorContinuity=Continuous` 且两端 pose 有效时生成
  `SequentialEdgeFact`；`RecoveryGap/Unknown` 不生成伪顺序边。
- `OptimizationScheduler::pollRequest()` 空队列返回 `Ok + std::nullopt`，不再用
  `NotImplemented` 表示正常空队列；request 支持 queued/running/ready/rejected/stale/
  cancelled 状态、dedup、queue full reject、stop cancel 和 backlog overflow
  `NeedsResync`。
- `TrackingFrameSchedulerWorkflow` 对 committed `AcceptedFrameRecord` 走完整 scheduler
  通知，`BasicTrackingPipeline` 在 accepted commit 成功后把 committed record 传给
  scheduler；legacy fallback 仍保留旧 frame-record 通知。
- `TrackingV3Runtime::requestGlobalOptimization()` 和
  `TrackingFacade::requestOptimization()` 已接通；V3
  `SlamInterface::GlobalOptimization()` 现在返回异步 request 是否成功入队，legacy
  `_fusionMgr` 同步路径不变。
- 新增 `tests/TrackingV3GraphOptimizationContract.*` 并接入
  `TrackingV3ContractTest --group graph-optimization`；更新 lifecycle/public API contract。
- `task_plan.md` 已更新：GO-1 complete，GO-2 next。

实际 touched files：

- CMakeLists.txt
- docs/planning/progress.md
- docs/planning/task_plan.md
- src/Interface/SlamInterface.cpp
- src/TrackingV3/Optimization/GraphTypes.*
- src/TrackingV3/Optimization/OptimizationScheduler.*
- src/TrackingV3/Optimization/OptimizationTypes.h
- src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp
- src/TrackingV3/Runtime/TrackingV3Runtime.*
- src/TrackingV3/TrackingFacade.*
- src/TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.cpp
- tests/SlamInterfacePublicApiContract.cpp
- tests/TrackingV3ContractTest.cpp
- tests/TrackingV3GraphOptimizationContract.*
- tests/TrackingV3LifecycleConfigContract.cpp

验证：

- `git diff --check`：通过；仅 CRLF/LF warning。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group lifecycle`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\SlamInterfacePublicApiContract.exe`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。

遇到的错误：

- 并行同时 build `SlamInterfacePublicApiContract` 和 `SlamSample` 时，MSBuild 报
  `CL.read.1.tlog` 被另一进程占用；改为串行重跑 `SlamSample` 后通过。
- 首次 build `GraphTypes.cpp` 时 Eigen `inverse()` 链接失败；补充 `#include <Eigen/LU>`
  后通过。

判定：

- GO-1 Graph snapshot 与 scheduler owner 已关闭。
- 当前 active owner 回到 none；下一可打开 owner 为 GO-2：
  Conservative LoopCueDetector + SurfaceRevisitVerifier。

## 2026-07-27 执行项：GO-2 Conservative LoopCueDetector + SurfaceRevisitVerifier 实施

target：

- 在 GO-1 snapshot/scheduler 基础上建立保守 loop candidate 与 surface revisit 验证事实，能产生 accepted/rejected 的 `SurfaceRevisitEdgeFact` 及可复盘原因。

non-target：

- 不接 GTSAM/g2o/Ceres，不实现 pose graph solver。
- 不做 refusion，不发布 optimized mesh，不修改 tracking pose、accepted truth 或 ReLOC internals。
- 不调 tracking acceptance threshold，不把 ReLOC recoveryEpisodeId 当作历史 surface anchor。

anticipated touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.*
- src/TrackingV3/Optimization/OptimizationScheduler.*
- src/TrackingV3/Optimization/LoopClosureTypes.*（如新增）
- tests/TrackingV3GraphOptimizationContract.*
- CMakeLists.txt（仅当新增源文件需要纳入 target）

exit criteria：

1. 非相邻候选可被 metadata cue 提出，adjacent/sequential 候选被拒绝并记录原因。
2. retained frame 缺 owned storage 时 surface verifier 拒绝，不伪造几何回环；recovery frame 仍保持 recovery 语义，只有 surface 验证通过才提升为 revisit edge。
3. `TrackingV3ContractTest --group graph-optimization` 和 `--group all` 通过，`git diff --check` 通过。

实施记录：

- GO-2 起步：只打开候选/验证事实 owner；首版不做 ICP/solver/refusion，避免把未验证几何伪装成回环边。
- 新增 `src/TrackingV3/Optimization/LoopClosureTypes.*`：
  `LoopCueDetector` 只从 node-admitted 历史 anchor 中按 commit ordinal temporal
  exclusion 做非相邻候选召回；`SurfaceRevisitVerifier` 首版只做 retained
  owned-storage 门禁和 positions centroid 粗几何残差。代码中已标明这是 GO-2A
  baseline，不是 robust ICP。
- 扩展 `SurfaceRevisitEdgeFact`，加入 `status`、`rejectReason`、
  `centroidDistanceMm`、两端 sample count 和 `recoveryContext`，使 accepted /
  rejected candidate 可复盘。
- `OptimizationScheduler::publishSnapshot()` 现在在 snapshot 发布时扫描历史
  snapshot，生成非相邻 loop cue，并保存 `surfaceRevisitEdges()` facts；不调用
  solver，不修改前端 pose。
- 扩展 `tests/TrackingV3GraphOptimizationContract.cpp`，覆盖：
  非相邻候选召回、adjacent/sequential reject、缺 owned storage reject、几何不匹配
  reject、recovery context 通过 surface 验证后才成为 revisit edge，以及 scheduler
  保存 accepted revisit fact。

实际 touched files：

- CMakeLists.txt
- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.h
- src/TrackingV3/Optimization/LoopClosureTypes.*
- src/TrackingV3/Optimization/OptimizationScheduler.*
- tests/TrackingV3GraphOptimizationContract.cpp

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

遇到的错误：

- 首次 GO-2 build 失败：测试中 `farRevisitSnapshot` 使用了尚未声明的
  `recoveryRevisitSnapshot`；改为以 `revisitSnapshot` 作为 predecessor 后通过。

判定：

- GO-2A contract baseline 已关闭。
- 完整 GO-2 尚未关闭；GO-2B 下一步应打开 robust ICP / normal coverage /
  observability 与 CSV 诊断，GO-3 仍 blocked。

## 2026-07-27 执行项：GO-2B1 Surface verifier metric baseline

target：

- 将 GO-2A 的 centroid-only verifier 升级为最小真实 surface verifier：读取 positions/normals/validity，计算 point-to-plane correspondence、robust residual、normal coverage、observability 和信息矩阵事实。

non-target：

- 不做 pose graph solver、overlay、refusion 或 optimized mesh。
- 不做 ReLOC internals，不做 recovery 多帧 promotion。
- 不新增独立 CSV writer；本轮先把 CSV 所需字段稳定在 `SurfaceRevisitEdgeFact` 和 contract 中。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.h
- src/TrackingV3/Optimization/LoopClosureTypes.*
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. Verifier 对缺 normals/points、低 correspondence、几何不匹配给出 typed reject reason。
2. Accepted revisit fact 带 residual、overlap、correspondence、normal coverage、observability 和 information matrix。
3. `TrackingV3ContractTest --group graph-optimization`、`--group all`、`SlamSample` build、`git diff --check` 通过。

实施记录：

- GO-2B1 起步：只替换 GO-2A 的 centroid-only 验证内核，不打开 solver/backend/refusion owner。
- `SurfaceRevisitVerifier` 现在读取 positions/normals/validity，提取有限点和法向；
  缺 positions、缺 normals、点数不足会返回 typed reject reason。
- verifier 使用有界 brute-force nearest correspondence 和 Huber 加权
  point-to-plane residual，保留 centroid gate 作为平移 false-positive 快速拒绝；
  这是当前最小可验 surface metric，不新增 KD-tree 或外部依赖。
- `SurfaceRevisitEdgeFact` 新增 `normalCoverage`、`observableDof`、
  `observabilityScore`、`observabilityDegenerate` 和 6x6 `informationMatrix`，
  为后续 CSV writer / graph backend 提供稳定字段。
- Contract 更新为测试带 normals 的 accepted revisit fact，断言 residual/overlap/
  correspondence/normal coverage/observability/information matrix；同时覆盖 missing
  normals reject。

实际 touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/GraphTypes.h
- src/TrackingV3/Optimization/LoopClosureTypes.*
- tests/TrackingV3GraphOptimizationContract.cpp

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

遇到的错误：

- 无代码级失败；本轮有几次误读空 app terminal，不影响仓库状态。

判定：

- GO-2B1 surface verifier metric baseline 已关闭。
- 完整 GO-2 仍未关闭；下一 owner 应为 GO-2B2 独立 CSV writer 或 GO-2C
  recovery observation / 多帧 promotion，不进入 GO-3。

## 2026-07-27 执行项：GO-2B2 Loop closure CSV diagnostic writer

target：

- 为 GO-2 loop candidate / surface revisit verification facts 增加最小 CSV writer，让 scheduler 已保存的 accepted/rejected facts 可以稳定导出和复盘。

non-target：

- 不接 pose graph solver，不发布 overlay/refusion/mesh。
- 不做 ReLOC internals 或多帧 promotion。
- 不把 CSV writer 接入产品运行时自动落盘；本轮只提供可调用 writer 和 contract，避免新增 runtime IO owner。

touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.*
- tests/TrackingV3GraphOptimizationContract.cpp

exit criteria：

1. CSV header/row 包含 candidate/source/target、status、reject reason、overlap、residual、correspondence、normal coverage、observability 和 recovery context。
2. Contract 用内存 stream 验证 accepted 与 rejected fact 都能导出，不新增文件副作用。
3. `TrackingV3ContractTest --group graph-optimization`、`--group all`、`SlamSample` build、`git diff --check` 通过。

实施记录：

- GO-2B2 起步：只做无副作用 CSV 序列化函数，不增加 runtime 自动写文件路径。
- 新增无副作用 CSV 序列化函数：`writeLoopCueCandidateCsvHeader/Row`、`writeSurfaceRevisitEdgeCsvHeader/Row`、`writeSurfaceRevisitEdgesCsv`。函数只写入调用方传入的 `std::ostream`，不打开文件，不新增 runtime 自动落盘路径。
- CSV candidate row 包含 current/anchor commit/frame、anchorSnapshotIndex、commitOrdinalGap、recoveryContext 和 provenance。
- CSV surface revisit row 包含 source/target、surfaceAnchorId、status、rejectReason、relativePoseValid、overlap、residual、correspondence、centroidDistance、sample count、normalCoverage、observableDof、observabilityScore、degenerate flag、recoveryContext、relative pose 4x4 和 information matrix 6x6。
- Contract 使用 `std::ostringstream` 验证 candidate CSV、accepted revisit CSV 和 rejected revisit CSV，覆盖 `Accepted`、`Rejected`、`MissingNormals`、`normalCoverage`、`information55` 等关键列/值。

实际 touched files：

- docs/planning/progress.md
- docs/planning/task_plan.md
- src/TrackingV3/Optimization/LoopClosureTypes.*
- tests/TrackingV3GraphOptimizationContract.cpp

验证：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group graph-optimization`：通过。
- `dist\bin\Release\TrackingV3ContractTest.exe --group all`：通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`：通过。
- `git diff --check`：通过；仅 CRLF/LF warning。

遇到的错误：

- 无代码级失败；本轮多次误读空 app terminal，未修改仓库状态。

判定：

- GO-2B2 independent CSV writer 已关闭。
- GO-2B contract-level surface verifier + CSV facts 已关闭；完整 GO-2 仍需 GO-2C recovery observation / 多帧 promotion 后再判断是否进入 GO-3。
