# Tracking V3 进度

最近瘦身：2026-07-20 P0-final

本活跃文件只保留当前状态、当前队列和提交卫生结果。详细历史已归档：

- `docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md`
- `docs/planning/archive/2026-07-17-progress-refocus-summary.md`
- `docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md`
- `docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`
- `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`

## 当前状态

- HEAD：`3a5e7b4e813871ea91f3ccbd70f4ddd8244db2e5`。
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

1. **P0/formal split**：已完成本地正式拆分提交；当前分支领先
   `origin/refactor` 4 个提交，未 push；`manual_replace/` 继续排除。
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
