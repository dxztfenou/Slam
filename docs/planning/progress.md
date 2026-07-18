# Tracking V3 进度

最近瘦身：2026-07-18

本活跃文件只保留当前状态、下一步和本次会话日志。详细历史已归档：

- `docs/planning/archive/2026-07-17-progress-before-refocus-slimming.md`
- `docs/planning/archive/2026-07-17-progress-refocus-summary.md`
- `docs/planning/archive/2026-07-18-progress-pre-transaction-accounting-refocus.md`
- `docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`

## 当前封箱状态

- HEAD：`c7886a358726da7b262524d38bcc9fb20522e474`。
- Dirty worktree 保留；`manual_replace/` 明确排除，不回退。
- Phase 1-6 不再作为继续拆分的活动阶段；当前状态是
  `source_evidenced + representative smoke accepted`。
- 旧 `accepted-frame transaction-accounting immediate blocker` 已闭合；
  不应再作为下一轮入口。
- 用户已审查并验收 V3 PLY：
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3OctreeTsdfFusionMesh.ply`。

## 当前架构结论

- `SlamInterface` RAII 拥有 V3 runtime；未发现全局
  `SlamInterface*` registry。
- `SlamInterface` 与 `SlamSample` 共用 `TrackingV3ConfigLoader` 和
  `TrackingV3SessionFactory`。
- runtime / sample 输入使用 owner-backed frame；retained-frame fallback
  deep-copy 已移除/拒绝。
- `AcceptedFrameCommitCoordinator::commitOwned()` 是 accepted transaction
  boundary；critical projections gate publication；degraded records 需要显式
  replay 后才对外可见。
- `TrackingModeStateMachine`、`AttemptPlanner`、`AttemptExecutor`、
  `CandidateSelector`、attempt orchestration、transaction、scheduler、
  publication、rejected-frame workflows 承担生产 policy owner；
  `BasicTrackingPipeline::process()` 只保留 sequencing glue。
- motion / fine / ReLOC adapters 输出 candidate facts；workflow selector /
  recovery workflow 拥有最终 winner 和 accepted recovery outcome。
- `TrackingResidentMapBackend` / `CudaResidentTrackingMapBackend` 是 resident
  CUDA update/reference/output contract；生产 service/map/runtime 路径不直接
  消费 `CudaTsdfSurfaceState` internals。

## 当前验证结论

- `SlamSample` Release build 通过。
- `TrackingV3ContractTest` target build + executable 通过。
- `SlamInterfacePublicApiContract` target build + executable 通过。
- 单点 smoke：`bareEquip02_lower 201_500`。
  - V3 world poses `296/300`，legacy `273/300`，common `272`。
  - Direct RT mean/p95/max：`0.758570 / 1.409388 / 1.769339 mm`，
    `0.515587 / 0.850219 / 1.763566 deg`。
  - Adjacent source-index relative RT mean/p95/max：
    `0.218949 / 0.669257 / 1.746371 mm`，
    `0.106912 / 0.484560 / 2.033429 deg`。
  - 唯一 threshold hit 是 `97->98 sourceIndex=298` 的小旋转越界；
    translation `0.891882 mm`，不是新 branch split。
  - V3 TSDF mesh `72381` vertices / `138941` faces；用户视觉审查通过。

## 下一步

不要继续发明 Phase 3F/3G/3H 或 Phase 7。后续只做两类工作：

1. **交付封箱**
   - 保持 planning docs 与当前源码事实一致。
   - 准备 commit 范围审查；仅在用户明确要求时 commit。
2. **聚焦风险验证**
   - 如需更多行为证据，只跑旧 12-pair 中 3 个历史风险代表：
     `bareEquip04_upper 301_600`、`bareEquip03_upper 301_600`、
     `bareEquip03_upper 201_500`。
   - 目的只是确认没有放大旧风险；不调参、不新增 gate、不跑全矩阵。

## 2026-07-18 队列项：control-doc sealing

目标：

- 把当前 control docs 从“transaction blocker / Phase 继续拆分”状态封箱到
  “source-evidenced + representative smoke accepted”状态。
- 把过厚 `progress.md` 归档摘要化，避免下一轮再次被旧阻塞项误导。
- 保留 dirty worktree，不改算法代码，不跑新数据。

非目标：

- 不新增 C++ 改动，不做阈值/数据集 gate，不跑完整矩阵。
- 不 commit，除非用户明确要求。
- 不修改生成物或 `manual_replace/`。

预计触碰文件：

- `docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`
- `docs/planning/progress.md`
- `docs/planning/task_plan.md`
- `docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`

退出边界：

- 活跃 docs 不再把 transaction-accounting blocker 作为当前入口。
- `progress.md` 保持短文件；详细结论在 archive note。
- `task_plan.md` 与 remaining-work breakdown 指向下一步：交付封箱或聚焦风险验证。

结果：

- 新增归档摘要 `docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`，记录 Phase 1-6 source evidence、build/contract gates、代表性 smoke 和用户 PLY 验收。
- 将 `docs/planning/progress.md` 从过厚会话日志压缩为当前封箱状态、架构结论、验证结论和下一步。
- 更新 `docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`：旧 transaction-accounting immediate blocker 改为已闭合；推荐后续顺序改为交付封箱 / dirty 范围审查 / 三个风险代表验证。
- 更新 `docs/planning/task_plan.md`：当前目标改为 `source_evidenced + representative smoke accepted`，明确不再继续 Phase 3F/3G/3H 或新增 Phase 7。

验证：

- `git diff --check -- docs/planning/progress.md docs/planning/task_plan.md docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md` -> 通过；仅提示 `docs/planning/task_plan.md` 下次 Git 触碰时 CRLF 会转 LF。

未完成项：

- 尚未做 commit 范围审查。
- 未做三个历史风险代表验证；该验证仅在用户需要更多替换就绪证据时执行。

## 2026-07-18 队列项：commit range audit

目标：

- 基于 `git status` / `git diff --stat` / `git diff --name-status` 审查当前 dirty worktree，划分本任务应包含与明确排除的文件。
- 判断是否适合一个临时备份提交，或是否应拆成代码主干、tests/contracts、planning docs 等逻辑块。
- 只给出范围审查和建议；不 stage、不 commit。

非目标：

- 不改源码，不跑数据，不做 full matrix。
- 不包含生成物、`manual_replace/` 或未确认的外部二进制。
- 不重跑已通过的 build/contract，除非后续进入正式提交准备。

预计触碰文件：

- `docs/planning/progress.md`

退出边界：

- 列出 intended include / exclude。
- 给出建议 commit 边界和中文 Conventional Commit 草案。
- 将真实审查结果写回本文件。

结果：

- 当前没有 staged changes；本步没有执行 `git add` 或 commit。
- Dirty worktree 中应纳入本任务的 tracked files：
  - build wiring：`CMakeLists.txt`
  - interface/runtime/backend：`src/Interface/SlamInterface.cpp`、`src/TrackingV3/Runtime/*`、`src/TrackingV3/Reference/*`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`
  - workflow/pipeline ownership：`src/TrackingV3/Pipeline/*`、`src/TrackingV3/Workflow/*`
  - adapter arbitration boundary：`src/TrackingV3/Align/*`、`src/TrackingV3/Pose/SequentialSurfacePoseProvider.cpp`、`src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp`
  - contracts：`tests/TrackingV3CoreContract.cpp`、`tests/TrackingV3PoseAlignContract.cpp`、`tests/TrackingV3RelocPipelineContract.cpp`、`tests/TrackingV3ResidentMapContract.cpp`
  - planning docs：`docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`、`docs/planning/progress.md`、`docs/planning/task_plan.md`
- 应纳入本任务的 untracked files：
  - `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.cpp`
  - `src/TrackingV3/Workflow/TrackingAttemptOrchestrationWorkflow.h`
  - `docs/planning/archive/2026-07-18-architecture-closure-and-smoke-acceptance.md`
- 明确排除：
  - `manual_replace/Slam.dll`：untracked binary，`2953216` bytes，属于手工替换/外部二进制，不属于源码交付范围。
  - `dist/` 下 smoke/log/PLY/CSV/PNG 生成物：未出现在 `git status --short`，继续保持不纳入。
- 建议 commit 边界：
  - 若只是临时备份：建议单一 commit，包含上述 intended source/tests/docs，排除 `manual_replace/`。
  - 若做正式 review：仍可单一 commit，因为源码、contracts、docs 都是同一个 Tracking V3 architecture closure；只有在用户要求更细 review 时再拆为 `refactor` + `docs`。
- 建议中文 Conventional Commit 草案：

```text
refactor(tracking-v3): 收口架构主干所有权

将 Tracking V3 的 attempt orchestration、accepted transaction、scheduler、publication、adapter arbitration 和 resident backend contract 收口到显式 workflow/backend owner。

同步 contracts 与规划文档，记录 Phase 1-6 source-evidenced 状态和代表性 smoke 验收结果。
```

验证：

- `git status --short; git diff --stat; git diff --name-status; git ls-files --others --exclude-standard` -> 已用于审查 dirty / untracked 范围。
- `git diff --check` -> 通过；仅提示若干文件下次 Git 触碰时 CRLF 会转 LF。
- `git diff --cached --stat` -> 空；确认没有 staged changes。

未完成项：

- 未 stage、未 commit。
- 若用户要求正式提交，下一步应按本范围执行精确 staging，并在 commit 前复查 `git diff --cached`。

## 2026-07-18 队列项：commit and push

目标：

- 按上一节 commit range audit 的 intended include / exclude 执行精确 staging、提交并推送 `refactor` 分支。
- 提交前复查 staged diff，并运行最小必要 verification。
- 推送后确认远端分支包含新提交。

非目标：

- 不纳入 `manual_replace/Slam.dll`。
- 不纳入 `dist/` 生成物。
- 不拆分额外提交，除非 staging 发现范围混杂。

预计触碰文件：

- 本节只更新 `docs/planning/progress.md`，随后与已审定源码/tests/docs 一起提交。

退出边界：

- `git diff --cached --name-status` 不包含排除文件。
- commit 成功并获得 hash。
- `git push origin refactor` 成功；如远端拒绝，记录原因并停止。

结果：

- 按 commit range audit 精确 staging；未使用 `git add .`。
- staged files 不包含 `manual_replace/` 或 `dist/`。
- `manual_replace/Slam.dll` 仍为 untracked 且明确排除。

提交前验证：

- `git diff --cached --check` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `cmake --build dist/build/x64 --config Release --target SlamInterfacePublicApiContract --parallel 1 -- /p:CL_MPCount=1` -> 通过。
- `dist\\bin\\Release\\TrackingV3ContractTest.exe` -> 通过。
- `dist\\bin\\Release\\SlamInterfacePublicApiContract.exe` -> 通过。
