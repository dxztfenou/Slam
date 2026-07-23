# Tracking V3 后续代办文档

日期：2026-07-20

## 目的

本文记录 Tracking V3 架构主干封箱后的后续代办。它不是新的 Phase 3F/3G/3H，也不重新拆分 Phase 1-6；后续工作只能围绕当前源码、`docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md` 和已生成证据收敛。

## 控制入口

- 规划入口：`docs/planning/task_plan.md`
- 剩余工作队列：`docs/planning/2026-07-18-tracking-v3-remaining-work-breakdown.md`
- 当前进度：`docs/planning/progress.md`
- 当前发现：`docs/planning/findings.md`
- 架构复审：`docs/planning/2026-07-13-tracking-v3-r143-architecture-review-for-dage.md`
- Table-flip redesign：`docs/planning/2026-07-09-tracking-v3-table-flip-root-redesign.md`

执行规则：

- 每个有意义的代码步骤前，先在 `docs/planning/progress.md` 写清目标、非目标、触碰文件和退出边界。
- 不用“Phase 1-6 已完成”“build 通过”“contract 通过”单独作为完成证据。
- 每步必须回答：移走哪个真实 owner、删除哪条重复生产路径、闭合哪个 projection/backend/public API contract。
- 不新增阈值试错、数据集特例 gate、phase-era 开关或产品环境变量逻辑。
- 不把 `PointImage` / `RangeImage` 放回 V3 core；只允许在 legacy adapter/backend 内部存在。
- ReLOC internals 冻结；只允许 adapter、trigger、result integration 和 logging 表面调整。
- 只看本仓库和 repo-local `SlamSample`；不看下游项目，除非用户重新打开下游验证。

## 当前已知状态

- 当前 HEAD：`3a5e7b4e813871ea91f3ccbd70f4ddd8244db2e5`。
- 当前分支：`refactor`。
- 当前 `progress.md` 已在 P0-final 中摘要归档并缩回活跃状态文件；详细日志见 `docs/planning/archive/2026-07-20-p0-final-progress-archive.md`。
- 用户已视觉验收代表 smoke 输出：`dist/tracking-v3-smoke40/current_v3/TrackingV3OctreeTsdfFusionMesh.ply`。
- 架构主干当前口径是 `source_evidenced + representative smoke accepted`，后续不再把 Phase 标签扩成新阶段。
- `bareEquip03_upper 301_600` 的 `sourceIndex=460/frameId=160` public accepted false-positive 已通过 P1A/P1B/P1C 闭合：460 仍可作为内部 AcceptedFrameStore transaction/provisional reference record，但对外 world-pose diagnostics 现在写为 `hasWorldPose=0, poseSource=v3-provisional-deferred`，不再作为普通 `v3-committed` pose 参与 RT 对比；461 作为 `provisionalRecoveryConfirmation` 正常发布。
- Reference diagnostics publication contract 已修复，`TrackingV3ReferenceDiagnostics.csv` 不再 header-only；该修复是观测契约闭合，不是行为修复。
- P2 CUDA resident backend 真验证已完成：独立 CUDA build 下 resident backend 能 active，`usedForTrackingReference=true`；后续 reference-quality contract 修复后，focused `bareEquip03_upper 301_600` 不再有 adjacent RT hit，但速度仍只作为 background-load sanity，默认 CUDA 仍不打开。

## 当前 dirty 范围

当前 dirty worktree 需要保留，后续 commit 前必须重新审查，不得按对话记忆直接 stage。

当前 dirty 中预计属于本轮 P2 CUDA resident reference quality contract：

- `CMakeLists.txt`
- `docs/planning/2026-07-20-tracking-v3-follow-up-todo.md`
- `docs/planning/progress.md`
- `src/TrackingV3/Reference/CudaResidentReferenceQuality.cpp`
- `src/TrackingV3/Reference/CudaResidentReferenceQuality.h`
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.cpp`
- `tests/TrackingV3ResidentMapContract.cpp`

明确排除：

- `manual_replace/`：untracked，临时/手工替换目录，不进入本任务提交。
- `dist/`、日志、PLY、CSV、build 输出：生成物，不进入提交，除非用户指定保留某个证据文件。

当前分支已比 `origin/refactor` ahead 4；本轮未 commit、未 push。

## P0：交付与提交卫生

目标：在继续任何代码前，先把当前 dirty 范围变成可审查、可提交、可排除的状态。

行动：

1. 重新运行 `git status --short`、`git diff --stat`、必要时查看 `git diff`。
2. 把 intended files 和 excluded files 明确写进 `progress.md`。
3. 对文档或代码做最小验证：
   - 文档-only：`git diff --check`
   - C++ source/test touched：`cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
   - contract surface touched：再 build/run `TrackingV3ContractTest`
4. 只有用户明确要求时才 commit；commit message 使用中文 Conventional Commits。

退出边界：

- 能清楚列出哪些文件进入提交、哪些文件排除、为什么排除。
- 没有生成物、manual replacement 或无关 dirty 被误纳入。

## P1：闭合 `sourceIndex=460` accepted false-positive

状态：已按 public accepted publication contract 闭合；不要继续拆 P1D/P1E，除非后续风险代表验证证明同类 public false-positive 复现。

闭合证据：

- P1A 移走错误 owner：recoverable primary 后，`SurfaceCentroid` tracking-only continuity prior 不再能绕过 recovery workflow 成为 accepted alternate。
- P1B 接入 existing pending recovery ownership：连续 `primaryReference + ParticleFallback + coarse + TsdfRaycast + orderedReferenceIcp` 且 ordered ICP 大幅改写位姿时，先进入 pending recovery。
- P1C 闭合 publication contract：pending-start summary 输出 `statePromotionDeferred=1`，publisher record `committed=false`，world-pose diagnostics 对 `ReferenceOnlyProvisional` record 写 `hasWorldPose=0, poseSource=v3-provisional-deferred`。
- Focused `bareEquip03_upper 301_600` P1C 结果：V3 valid `270/300`，legacy valid `265/300`，common `245`；direct max `1.136335mm / 0.755190deg`，relative max `1.092589mm / 0.711327deg`，adjacent relative max `0.985373mm / 0.668626deg`，无 direct/relative/adjacent threshold hit。

后续只允许：

1. Commit 前做 dirty scope review，确认 P1A/P1B/P1C 文件与 reference-diagnostics/CUDA-doc 文件是否同一提交。
2. 若用户要求更多替换就绪证据，按 P3 少量风险代表验证。
3. 若类似 false-positive 在新代表中复现，先归类为 candidate ownership、pending confirmation 或 publication contract，再决定是否开新切片。

非目标：

- 不新增 `bareEquip03_upper` 特例。
- 不改 ReLOC internals。
- 不用新阈值硬压 `sourceIndex=460`。
- 不跑 full matrix。

退出边界：

- P1 不再作为当前 blocking item；当前 blocking item 转为 P0 commit hygiene 或 P2 CUDA resident backend 真验证。

## P2：CUDA resident backend 真验证

目标：把“CUDA path 是否在运行”与普通 speed sanity 分开验证。

当前事实：

- 默认 `dist/build/x64/CMakeCache.txt` 仍为 `SLAM_ENABLE_CUDA:BOOL=OFF`，默认 `SlamSample/algPara.json` 仍保持 `cudaTsdfSurfaceState.useCudaTsdfSurfaceState=false`。
- 独立 build `dist/build/x64-cuda-p2` 已验证 `SLAM_ENABLE_CUDA=ON` 可配置、构建、运行。
- P2A 修复了 CUDA build macro contract：三个 `.cu` 文件现在使用 `AIDITE_SLAM_TRACKING_V3_WITH_CUDA`，不再被旧的 `AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA` 宏挡住真实实现。
- 临时 evidence config `dist/tracking-v3-cuda-p2-config-2026-07-20/algPara.cuda-v3.json` 打开 CUDA resident state 并设置 `gridDim=512x512x512`；默认配置未修改。
- Focused `bareEquip03_upper 301_600` 结果：CUDA backend `compiledWithCuda=true available=true`，resident state `integrationSuccess=296/296`，tracking map service `residentReferenceSuccess=300/301`，final `usedForTrackingReference=true`。
- Timing sanity：V3 process `29.563s` vs legacy process `25.875s`，V3 source-neutral runtime `12.262s` vs legacy no-feed runtime `8.922s`；该结果受后台负载影响，只能说明 CUDA path 不离谱但不是速度 win。
- RT sanity：common `246`，direct max `3.334239mm / 2.094644deg`，adjacent relative max `3.702688mm / 2.412953deg`，first adjacent hit `159->160/sourceIndex=460`。
- Alternating sanity：在用户提示后台有其他 SLAM 程序运行后，已用
  `bareEquip03_upper 301_600` 交替跑 3 轮 V3 CUDA / legacy no-feed。三轮均确认
  `compiledWithCuda=true available=true usedForTrackingReference=true`，tracking map
  service 均为 `residentReferenceSuccess=300/301`。V3 source-neutral runtime 平均
  `11.636s`，legacy no-feed runtime 平均 `8.886s`，平均 `1.31x`；该结论仍是
  background-load sanity，不是最终 benchmark。三轮均稳定复现
  `159->160/sourceIndex=460` adjacent hit，adjacent max 范围为
  `3.065818..3.780874mm / 2.178476..2.518232deg`。
- Reference-quality contract 修复：`CudaResidentTrackingMapBackend` 不再把 resident
  output fill-rate 暴露成 workflow `ReferenceQuality.validCount/overlap`；它保留
  resident support 为 `sourceValidCount`，用当前输入帧与 resident ordered
  reference 的 reference-local comparable match 作为 `validCount/overlap`。
- Focused r2 结果：`bareEquip03_upper 301_600` V3/legacy valid `272/265`，
  common `243`；direct max `1.891636mm / 1.475843deg`，relative max
  `1.605100mm / 1.240979deg`，adjacent max
  `1.605100mm / 1.048269deg`，无 direct/relative/adjacent threshold hit。
  CUDA 仍 active：`compiledWithCuda=true available=true usedForTrackingReference=true`，
  resident state `integrationSuccess=296/296`，tracking map service
  `residentReferenceSuccess=299/300`。
- Contract seam 已补：`tests/TrackingV3ResidentMapContract.cpp` 直接断言 resident
  quality 不再等同于 resident fill-rate，并覆盖
  `orderedReferencePose.inverse() * predictedPose` 的坐标语义。

行动：

1. 不要把 CUDA resident backend 默认打开。
2. 若继续 P2，不再重复 CUDA active/fallback 或速度证明；只允许处理新的 typed backend contract 缺口，或明确另开 workflow-policy 切片判断 CUDA 下 `sourceIndex=460` 是否也必须 deferred。
3. 只允许改 typed backend / projection / resident reference semantics；不得用阈值、数据集特例或产品环境变量掩盖。
4. 保留默认 CPU Release 验证口径；CUDA build 继续使用独立 `dist/build/x64-cuda-p2` 或后续明确命名的 CUDA build dir。

非目标：

- 不把 CUDA build 验证和 `sourceIndex=460` 行为修复混在一个切片。
- 不新增产品环境变量逻辑。
- 不用背景负载下的 timing 作为最终 benchmark。

退出边界：

- 当前验证已明确：CUDA resident backend 是 active，不是 fallback。
- 当前已满足：focused `bareEquip03_upper 301_600` 的 resident reference quality / RT parity smoke。
- 当前仍未满足：默认替换 readiness / speed win。
- 若要求 CUDA 与 CPU/P1C 在 `sourceIndex=460` 的 deferred publication 形态完全一致，必须作为 workflow-policy contract 单独开切片，不能伪装成 CUDA backend quality 修复。

## P3：少量风险代表验证

目标：如果用户需要更多替换就绪证据，只跑少量历史风险代表，不做 full matrix 和调参。

推荐代表：

- `bareEquip04_upper 301_600`
- `bareEquip03_upper 301_600`
- `bareEquip03_upper 201_500`

执行原则：

- 只用 repo-local `SlamSample`。
- V3/legacy 同数据、同范围、同输出根对照。
- 跑前确认机器负载；背景 `SlamSample` 存在时只报告 sanity-only。
- 不在验证过程中改阈值、配置 gate 或 candidate policy。
- 若暴露回归，只定位 root cause，不立即调参。

退出边界：

- 每个代表给出 V3/legacy valid/missing、direct/adjacent 关键结论、mesh vertices/faces、是否有 true adjacent hit。
- 不把单一 metric 解释成“全局通过”；视觉 mesh 和 accepted publication 质量优先。

## P4：架构审计只保留真实缺口

目标：避免再次把 Phase 标签无限展开。Phase 1-6 后续只作为审计清单，不作为新的连续开发阶段。

保留审计项：

- `TrackingV3Runtime` / `TrackingSession` 是否仍为唯一 runtime owner。
- `SlamInterface` 是否仍只 RAII 持有 runtime，不重建 lifecycle truth。
- `SlamSample` 与 `SlamInterface` 是否仍共享 `TrackingV3ConfigLoader` / `TrackingV3SessionFactory`。
- `FrameHandle` / `FrameStorage` 是否仍维持 immutable ownership，生产输入最多复制一次。
- `AcceptedFrameStore` 是否仍是唯一 accepted truth，critical projection 是否仍 gate 外部 publication。
- `BasicTrackingPipeline::process()` 是否仍只是薄 sequencing glue，candidate/recovery/publication owner 是否在 workflow 组件中。
- `PriorPoseFineAligner`、`SequentialSurfacePoseProvider`、`LegacyFeatureReLOCAdapter` 是否仍只输出 candidate facts，不私自拥有最终仲裁。
- `TrackingResidentMapBackend` typed contract 是否真实承载 CUDA/CPU resident map update/query/output。
- `TrackingLogSchema.md` 是否覆盖 reference diagnostics、attempt diagnostics 与 committed pose history 的区别。

退出边界：

- 审计只产生“源码证据 / 缺口 / 最小切片”，不产生新 Phase 名称。

## 推荐后续顺序

1. 先完成 dirty scope review 和 commit hygiene。
2. 旧 P1 `sourceIndex=460` accepted false-positive 已关闭；继续代码时改读
   `docs/planning/2026-07-23-tracking-v3-p1-bounded-execution-plan.md`，从
   P1-0 dirty scope baseline 和 P1-1 public API/output owner 开始。
3. CUDA active 验证已完成；若继续 CUDA，只做 P2 语义/parity 缺口，不再重复 active/fallback 证明。
4. 风险代表验证只在用户要求更多证据时运行。
5. 若要正式交付，先更新 `progress.md`、确认 `git diff --check`，再按用户指令 commit。

## 常用命令

```powershell
git status --short
git diff --stat
git diff --check
cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1
cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1
dist\bin\Release\TrackingV3ContractTest.exe
```

Focused risk run template:

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-risk-followup-YYYYMMDD --datasets bareEquip04_upper bareEquip03_upper --ranges 301_600 201_500 --timeout-sec 900 --finish-timeout-ms 600000 --no-plot
```

注意：实际执行时按目标缩小 datasets/ranges，不默认跑全组合。
