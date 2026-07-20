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
