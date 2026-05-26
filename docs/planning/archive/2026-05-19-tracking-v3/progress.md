# B 层内部一致性验证进度

## 2026-04-29

- 创建本次验证的轻量计划文件，目标锁定在 group-pair 约束图、pair 质量、稳定性统计。
- 补齐 `tools/summarize_slam_logs.ps1` 的方差/标准差、long-range、over80、graph degree 输出。
- 补齐 `tools/generate_experiment_report.ps1` 的全样本按策略聚合章节。
- 用现有 `log_2026-04-29_*.log` 自检汇总脚本，确认 Markdown/CSV 可正常生成。
- 编译 Release `SlamSample` 成功，并运行 no-cap smoke。
- smoke 日志 `log_2026-04-29_17-19-02.log` 已确认包含 B 层新增诊断，汇总脚本能解析关键字段。
- 首次启动 3x3 实验时发现 `-Cases` 参数绑定问题，改用 PowerShell 数组形式后成功。
- 完成 3 轮 × 3 策略实验，实验目录为 `D:\code\slam-group\dist\experiments\20260429_172418`。
- 修复多 log 路径传递给汇总脚本的后处理问题，并重新生成 `log_summary*.md/csv` 与 `report.md`。
- 更新验证文档，新增“2026-04-29 B 层首次执行结果”。
- 增强 `tools/run_slam_experiments.ps1`：现在同时接受逗号分隔字符串和 PowerShell 数组形式的 `-Cases`。
- 用 `-Repeat 0 -Cases 'no-cap,cap80,bandTopK-d70'` 验证 runner 参数解析不再失败。
- 记录下一阶段内部算法提升路线：group 数量口径、cap80 图保护、long-range 保底、质量感知筛选。
- 新增 `TeethScanGrouperDiagnostics`，输出 finalGroups、组大小分布、分裂原因统计。
- 改造 `OnePerGroupPair` 为 raw pair 生成后再筛选，并实现候选 group graph protect。
- 新增长距离保底实验开关与 `cap80-longrange` runner case。
- 新增 `SLAM_PAIR_QUALITY_POLICY=distance_rank_v1` 与 `quality-v1` runner case。
- 编译 Release `SlamSample` 成功。
- 完成 `no-cap / cap80 / cap80-longrange / quality-v1` 各 1 轮 smoke，实验目录为 `D:\code\slam-group\dist\experiments-internal-next\20260429_183257`。

## 2026-04-30

- 按无 reference PLY 内部质量提升目标，运行 `no-cap / cap80 / cap80-longrange / quality-v1` 各 3 轮。
- 实验目录：`D:\code\slam-group\dist\experiments-internal-quality\20260430_111421`。
- 12 次运行全部 `exit=0`，报告生成成功。
- 更新验证文档，新增“2026-04-30 无 reference PLY 内部质量实验”。
- 实现 `quality-v2` 并完成 smoke。第一版过激，随后改为 `quality-v1` 的保守增强版。
- 运行 `no-cap / cap80 / quality-v1 / quality-v2` 各 3 轮，实验目录为 `D:\code\slam-group\dist\experiments-quality-v2\20260430_114357`。
- 记录反证结论：`quality-v2` 不达预期，暂停；`quality-v1` 仍是当前内部质量候选。
- 实现 `quality-v1-guard` 并运行 `no-cap / quality-v1 / quality-v1-guard` 各 3 轮，实验目录为 `D:\code\slam-group\dist\experiments-quality-guard\20260430_120847`。
- 记录反证结论：`quality-v1-guard` 的低候选邻接度保护没有触发，候选图 degree 口径过粗，不适合作为默认候选。
- 实现 `quality-v1-bridge` 并运行 `no-cap / quality-v1 / quality-v1-bridge` 各 3 轮，实验目录为 `D:\code\slam-group\dist\experiments-quality-bridge\20260430_124227`。
- 记录正向结论：`quality-v1-bridge` 删除 `>80mm` pair 后仍保持约束图连通，3/3 valid，内部误差与 tracking 稳定性优于同批 `quality-v1`。
- 扩大验证 `no-cap / cap80 / quality-v1 / quality-v1-bridge` 各 5 轮，实验目录为 `D:\code\slam-group\dist\experiments-quality-bridge-extended\20260430_132905`。
- 记录反证结论：`quality-v1-bridge` 在 5 轮中出现 1 次 invalid，内部误差与稳定性不如 `quality-v1`，不能默认化。
- 新增有效约束图质量诊断日志：effective group quality、effective group-pair quality、worst group-pairs by errPerWeight。
- 扩展 `tools/summarize_slam_logs.ps1`，解析并聚合 EffectiveLowWeightGroups、EffectiveHighErrGroups、EffectiveLowWeightGroupPairs、EffectiveHighErrGroupPairs 等字段。
- 完成 `quality-v1` smoke，实验目录为 `D:\code\slam-group\dist\experiments-effective-graph-smoke\20260430_140754`。
- 完成 `no-cap / cap80 / quality-v1 / quality-v1-bridge` 各 3 轮新诊断对照，实验目录为 `D:\code\slam-group\dist\experiments-effective-graph-quality\20260430_140945`。
- 实现 `SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_v1`，基于首轮有效 group-pair 的 lowWeight + highErr 诊断，在后续迭代过滤坏 group-pair。
- runner 新增 `quality-v1-runtime-filter`。
- 完成 runtime filter smoke，实验目录为 `D:\code\slam-group\dist\experiments-runtime-filter-smoke\20260430_150617`。
- 完成 `quality-v1 / quality-v1-runtime-filter` 各 3 轮对照，实验目录为 `D:\code\slam-group\dist\experiments-runtime-filter-quality\20260430_150958`。
- 完成 `quality-v1 / quality-v1-runtime-filter` 各 5 轮扩展验证，实验目录为 `D:\code\slam-group\dist\experiments-runtime-filter-extended\20260430_152212`。
- 记录扩展结论：runtime filter 从 `2/2/1` 提升到 `4/1/0`，FinalError/ICP/relocFailure 明显改善，但仍有局部轮次 PairErrPerWeight 变差，不能直接默认化。
- 继续执行 `no-cap / cap80 / quality-v1 / quality-v1-runtime-filter` 5 轮大矩阵。原始矩阵因外层超时停在最后一轮，目录为 `D:\code\slam-group\dist\experiments-runtime-filter-matrix\20260430_155548`。
- 2026-05-05 补跑缺失的 `quality-v1 / quality-v1-runtime-filter`，目录为 `D:\code\slam-group\dist\experiments-runtime-filter-matrix-remainder\20260505_163326`。
- 合并汇总目录为 `D:\code\slam-group\dist\experiments-runtime-filter-matrix-combined\20260505_163326`。
- 记录反证结论：runtime filter hard delete 在 4 策略大矩阵中为 `1/4/0`，差于 `quality-v1` 和 `cap80` 的 `4/1/0`，不能默认化。

## 2026-05-05

- 实现 `SLAM_PAIR_RUNTIME_QUALITY_FILTER=low_weight_high_err_downweight_v1`，对 lowWeight + highErr group-pair 做运行时降权而不是 hard delete。
- 新增 runner case：`quality-v1-runtime-downweight` 与 `quality-v1-runtime-downweight8`。
- 扩展 `tools/summarize_slam_logs.ps1`，解析 `RuntimeDownweightGroupPairs`、`RuntimeDownweightAppliedPairs`、`RuntimeDownweightCoef`，并区分 `runtimeDownweight8`。
- 编译 Release `SlamSample` 成功。
- 完成 downweight smoke，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-smoke\20260505_164437`，确认 learned/active/applied 日志出现。
- 完成 downweight32 3 轮对照，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-quality\20260505_164804`，结论为有降误差信号但出现 1 次 invalid，不能默认化。
- 完成 downweight8 3 轮对照，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight8-quality\20260505_165831`，结论为 tracking 指标较好但内部误差未同步改善，进入矩阵验证。
- 完成 `no-cap / cap80 / quality-v1 / quality-v1-runtime-downweight8` 5 轮矩阵，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight8-matrix\20260505_170741`。
- 记录矩阵结论：downweight8 降低 `AvgPairErrPerWeight` 与 `AvgFinalError`，但未改善 valid/borderline/invalid 分类，ICP/reloc 也未优于 `quality-v1`，暂不默认化。
- 修改 `SlamSample` 和 runner，默认关闭参数打印、VTK 显示和 PLY 输出；无 reference PLY 时不再生成无用点云文件。
- 完成 no-display smoke，目录为 `D:\code\slam-group\dist\experiments-no-display-smoke\20260505_174414`，确认 `printParams=false, vtkDisplay=false, exportMesh=false`。
- 实现 stable evidence 版 runtime downweight：`low_weight_high_err_downweight_stable_v1`，新增 `quality-v1-runtime-downweight-stable8`。
- 完成 stable8 smoke、3 轮对照和 4 策略 5 轮矩阵，矩阵目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-stable8-matrix\20260505_175741`。
- 记录 stable8 结论：能降低内部误差，但未改善分类、ICP、reloc，不能默认化。
- 实现 long-range aware stable downweight：`low_weight_high_err_downweight_longrange_aware_v1`，新增 `quality-v1-runtime-downweight-stable8-lrprotect`。
- 完成 LR protect smoke，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-lrprotect-smoke\20260505_182612`，确认 `protectedByLongRange` 日志出现。
- 完成 `cap80 / quality-v1 / stable8 / stable8LR` 各 3 轮对照，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-lrprotect-quality\20260505_182806`。
- 记录 LR protect 结论：内部误差下降但出现 1 次 invalid，ICP/reloc 和有效约束量不稳，不能默认化。
- 实现 role-aware 诊断，按 local/mid/long range 输出有效权重、errPerWeight 和 graph bridge group-pair。
- 实现 `low_weight_high_err_downweight_role_aware_v1`，只允许 local support group-pair 进入持续性降权候选。
- 新增 runner case：`quality-v1-runtime-downweight-roleaware8`。
- 扩展汇总脚本，解析 role quality 字段和 `protectedByBridge / protectedByRole`。
- 编译 Release `SlamSample` 成功。
- 完成 role-aware smoke，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-roleaware-smoke\20260506_112730`。
- 完成 `cap80 / quality-v1 / stable8LR / role-aware8` 各 3 轮对照，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-roleaware-quality\20260506_112936`。
- 记录 role-aware 结论：能降低内部误差，但未改善分类和 tracking 稳定性，不能默认化。
- 实现 `low_weight_high_err_downweight_recovery_v1`，支持已降权 group-pair 在后续证据消失时恢复。
- 完成 recovery 第一版 smoke，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-recovery-smoke\20260506_114806`，发现恢复没有触发。
- 修正 recovery：策略启用时每轮重新计算质量证据，并限制总降权集合不超过 `maxDownweightedGroupPairs`。
- 完成修正后 smoke，目录为 `D:\code\slam-group\dist\experiments-runtime-downweight-recovery-smoke3\20260506_115246`。
- 记录 recovery 反证：恢复机制真实生效，但 run 直接 invalid，说明每轮动态改变降权集合会破坏 tracking 稳定性，暂停矩阵验证。
- 实现 `distance_weight_floor_v1` 静态 pair 生成策略，新增 runner case：`weight-floor-v1`。
- 完成 weight-floor smoke，目录为 `D:\code\slam-group\dist\experiments-weight-floor-smoke\20260506_115836`，单次 invalid。
- 完成 `cap80 / weight-floor-v1` 各 3 轮对照，目录为 `D:\code\slam-group\dist\experiments-weight-floor-quality\20260506_120041`。
- 记录 weight-floor 反证：没有稳定优于 `cap80`，不能默认化。
- 扩展 `tools/summarize_slam_logs.ps1`，解析逐帧 `ICP_METRIC` 的失败数量、失败帧范围、最大连续失败、失败 overlap 等字段。
- 记录当前阶段收束：无 reference PLY 的内部优化器误差阶段先停止扩展 pair/runtime/downweight 变体。
- 明确 `ICP successRate / relocFailure` 属于后续 tracking/reloc 稳定性大阶段，本阶段不继续解决。
- 明确下一阶段转入 reference PLY 外部几何验证，候选策略限制为 `cap80 / quality-v1 / quality-v1-runtime-downweight8 / stable8LR`，保守 smoke 可只跑 `cap80 / quality-v1`。
- 补充当前执行状态：本阶段不再继续短期阈值微调或盲目扩展 pair/downweight 变体，等待 4 个 reference PLY 齐全后用外部几何误差验证是否真的提升精度。
- 用户提供 `D:\Data\台扫模型260121_同一石膏模型旋转4次\ref-y-flip` 下 4 个 reference PLY。
- 升级 `tools\compare_ply_to_reference.py`：支持坐标系不统一的 PCA 多初值 trimmed ICP、双向距离统计、transform JSON、aligned source PLY 导出、UTF-8 文件输出。
- 升级 runner：提供 `-ReferencePly` 时自动重新开启 mesh 输出，并增加 PLY 对比参数；修复 reference 路径逗号绑定和 Python 对比失败不报错问题。
- 升级报告：`PLY Reference Comparison` 增加配准模式、scale、ICP inlier、0.20mm 内比例等字段。
- 完成 reference PLY 工具链 smoke，目录为 `D:\code\slam-group\dist\experiments-reference-ply-dev-smoke\20260506_150439`；该 smoke 的 `cap80` 日志为 invalid，仅证明工具链可用，不作为策略精度结论。
- 增加默认 `2.0-sigma` 粗大误差剔除、raw RMSE 保留、sigma keep fraction、点数有效阈值检查，并支持 `--reference-dir` / `-ReferencePlyDir` 自动读取 4 个参考 PLY。
- 完成 `2.0-sigma + ReferencePlyDir` 端到端 smoke，目录为 `D:\code\slam-group\dist\experiments-reference-ply-sigma-smoke\20260506_152249`；该 run 为 borderline，仅证明工具链可用。
- 完成 reference PLY 首轮 4 策略 3 轮矩阵，目录为 `D:\code\slam-group\dist\experiments-reference-ply-matrix\20260506_161619`。
- 外部几何误差全样本平均排序：`stable8LR` S2R 2σ RMSE 0.5888，`downweight8` 0.5909，`quality-v1` 0.5944，`cap80` 0.6351。
- 稳定性排序更偏向 `downweight8`：`2 valid / 1 borderline / 0 invalid`，AvgICP 91.39，AvgRelocFailure 3.67；`stable8LR` 为 `1 valid / 2 borderline / 0 invalid`。
- 当前候选结论：`downweight8` 是最均衡工程候选；`stable8LR` 外部误差最低但稳定性证据不足。
- 用户替换 `ref-1.ply` 到 `ref-4.ply` 为 teeth-only reference，原全量 reference 保留为 `ref-*-all.ply`。
- 复用已保存的 12 个 `AftOptFront.ply`，不重新跑 SlamSample，完成 teeth-only reference 重算，目录为 `D:\code\slam-group\dist\experiments-reference-ply-teethonly-recompare\20260506_170936`。
- teeth-only reference 下主指标改为 `ref -> source`，因为 `source -> ref` 会被口扫输出中的牙龈/非牙齿点拉大。
- teeth-only 全样本 R2S 2σ RMSE 排序：`cap80=0.5279`、`stable8LR=0.5417`、`downweight8=0.5422`、`quality-v1=0.5509`。
- 当前修正结论：牙齿-only 精度更支持 `cap80`，但 `downweight8` 仍是稳定性最好的折中候选。
- 针对第三方软件结果差异，新增 `tools\compare_mesh_to_reference_open3d.py`，改为 PLY face 面片距离 + Open3D 精配准，并输出 `RMS / Abs Avg / 10 Percentile / 90 Percentile / (90-10)/2` 等专业软件指标。
- 在 `03_cap80 + ref-1.ply` 上，Open3D 面片距离 RMS 约 0.096mm，已接近第三方软件 0.091mm；但 `(90-10)/2` 仍约 0.126mm。
- 进一步测试 central 50% signed interval 时 `(90-10)/2` 约 0.054mm，接近第三方软件 0.057mm，说明第三方软件的“排除低精度数据 / 百分比区间”仍有额外筛选口径需要对齐。
- 用 Open3D 面片距离重算 4 策略 × 3 轮 × 4 refs，目录为 `D:\code\slam-group\dist\experiments-reference-ply-open3d-recompare\20260506_184351`。
- Open3D 全样本 RMS 排序：`downweight8=0.0764`、`quality-v1=0.0867`、`stable8LR=0.0933`、`cap80=0.0963`。
- Open3D 全样本 `(90-10)/2` 排序：`downweight8=0.1039`、`quality-v1=0.1128`、`stable8LR=0.1178`、`cap80=0.1234`。
- 修正此前 teeth-only 旧脚本结论：`cap80` 优势来自点到点最近邻口径误判；更接近第三方软件的 Open3D 面片距离支持 `downweight8` 为当前最优候选。
- 执行 `cap80 / quality-v1-runtime-downweight8` 3 轮复验矩阵，目录为 `D:\code\slam-group\dist\experiments-reference-ply-open3d-downweight8-repeat\20260506_191845`。
- 复验中 `cap80` 为 `3 valid / 0 borderline / 0 invalid`，`downweight8` 为 `2 valid / 1 borderline / 0 invalid`。
- Open3D accepted RMS：`cap80=0.0852`，`downweight8=0.1003`；`(90-10)/2`：`cap80=0.1116`，`downweight8=0.1289`。
- 修正当前候选判断：`downweight8` 的外部精度收益没有稳定复现，不能默认化；`cap80` 仍是更稳的工程 baseline。
- 实现 pair 策略从 `algPara.json` 参数化读取：新增 `realTimeReg.pairStrategy`，支持 `cap80 / quality-v1 / downweight8 / stable8LR / custom`。
- 更新 runner：每个 case 生成 `algPara.case.json` 并传给 `SlamSample.exe`，实验切换也改为走 JSON。
- 验证 `cap80`：`log_jsonCap80Full_2026-05-06_20-37-43.log` 中出现 `PairStrategyConfig: applied from JSON preset='cap80'` 和 `distance-cap applied: cap=80`。
- 验证 `downweight8`：`dist\experiments-json-pair-strategy-smoke\20260506_203914` 中出现 `PairStrategyConfig: applied from JSON preset='downweight8'`、`downweightedGroupPairs=8` 和 `runtime quality downweight applied`。

## 2026-05-07

- 新建 tracking / ReLOC 失败段诊断阶段文档：`docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md`。
- 明确本阶段边界：不回到 grouping / pair / downweight 阈值微调，继续以 `cap80` 作为工程 baseline。
- 补齐 frame-level 诊断日志：`ICP_METRIC` 全量输出、`RELOC_METRIC / RELOC_CANDIDATE` 统一口径、`tools/summarize_slam_logs.ps1` 兼容新字段。
- 完成 500 帧无 Pause 实验，目录为 `D:\code\slam-group\dist\experiments-tracking-reloc-diagnostics\20260507_111610`。
- 记录 attempt 级结果：`ICP attempted=495 / success=436 / failure=59 / successRate=88.08%`，`relocTriggered=11 / success=1 / failure=10`。
- 记录 frame 级结果：`success=436 / failure=48`，最长连续失败段为 `276-278`，所有失败段最终恢复。
- 记录 ICP 失败原因占比：`ret7_no_correspondence=60.42%`，`ret7_low_overlap=27.08%`，`ret7_other=12.50%`。
- 记录 ICP 主判断：粒子粗跟踪初值异常是主要根因之一，但问题同时绑定低 overlap / 无对应点，不应只盯粒子滤波。
- 记录 ReLOC 主判断：失败主要来自候选仅 1 个且多数几何不可信，最终死在 `fine_regist`。
- 下一步优先修复方向：particle 初值质量、fine ICP 前 fail-fast、ReLOC 候选合理性与 top-k 输出。
- 实现可选 `SLAM_TRACK_INIT_GUARD=1`，默认关闭；启用后在 fine ICP 前基于初值投影 overlap 做预检，并输出 `INIT_GUARD`。
- 新增 `RELOC_CANDIDATE_DETAIL`，输出候选 index、是否选中、与当前跟踪位姿差异和候选平移。
- 编译 Release `SlamSample` 成功。
- 完成 `cap80 + TrackInitGuard` 500 帧无 Pause 实验，目录为 `D:\code\slam-group\dist\experiments-track-init-guard\20260507_121355`。
- 记录反证结论：TrackInitGuard 诊断有效，但直接 fail-fast 未改善总体 tracking；frame 级最终失败为 `50`，略差于 baseline `48`。
- ReLOC 触发从 `11` 增至 `23`，成功从 `1` 增至 `4`，失败也增至 `19`；说明早触发 ReLOC 有恢复信号，但候选质量仍是主瓶颈。
- 当前修正路线：不保留 TrackInitGuard 代码路径，下一步优先做 ReLOC 多候选输出与候选可信度排序。
- 按用户指示撤销 TrackInitGuard 代码路径：移除 `SLAM_TRACK_INIT_GUARD` / `INIT_GUARD` / fail-fast 逻辑，仅保留已有 tracking / reloc 诊断日志。
- 结论同步固化：TrackInitGuard 不能默认启用，也不继续做阈值微调；后续只把 overlap / corr 预检思路作为 ReLOC 候选评分特征参考。
- 更新阶段判断：tracking ICP 和 ReLOC 可以分阶段推进；当前先聚焦 `initSource=particle && reloc=false` 的 tracking ICP。
- 记录 tracking-only 口径：`473` 个 particle tracking frame 中 `434` 成功、`39` 失败；失败原因为 `ret7_no_correspondence:23 / ret7_low_overlap:11 / ret7_other:5`。
- 当前证据支持 particle 粗跟踪初值是首要嫌疑点，但直接失败形态仍是低 overlap / 无对应点 / 大跳变；ReLOC 候选质量留到第二阶段处理。
- 定位 `planning-with-files-zh` skill：其 `SKILL.md` 将 `task_plan.md / findings.md / progress.md` 和 hooks 硬编码在项目根目录，未发现 per-repo 输出目录配置。
- 按仓库约定将规划文件迁移到 `docs/planning/`，并新增 `docs/planning/README.md` 说明不要再创建根目录规划文件。
- 调整 `.gitignore`，移除 `docs/` 与 `/docs` 忽略规则，使 `docs` 下文档可被 Git 跟踪。

## 2026-05-12

- 按用户要求确认并加载 `superpowers:using-superpowers`、`superpowers:writing-plans` 和 `planning-with-files-zht`。
- 恢复 `docs/planning/task_plan.md`、`docs/planning/findings.md`、`docs/planning/progress.md` 上下文，并运行 session catchup；未发现未同步输出。
- 检查工作树状态，开始时无未提交变更。
- 确认仓库根目录没有本地 `AGENTS.md` 文件，本轮使用用户消息中提供的 AGENTS 指令。
- 阅读 tracking 激进重构核心文档：`docs/plans/2026-04-15-standalone-tracking-refactor-plan.md`、`docs/2026-05-06-tracking-overview.md`、`docs/2026-05-06-tracking-refactor-thoughts.md`、`docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md`。
- 补充阅读 `docs/REQUIREMENTS.md`、`docs/2026-05-06-history-cache-design.md`、`docs/host-validation/host-validation-plan-summary.md`，并检查当前 `src/`、`tools/`、`CMakeLists.txt` 文件结构。
- 在 `docs/planning/task_plan.md` 追加“激进 tracking 重构可行性评估”新阶段。
- 在 `docs/planning/findings.md` 追加本轮可行性评估的事实、判断、风险、建议方案和待确认问题。
- 核对代码关键落点：`TeethSLAM::track_and_fusion_thread_function()` 仍承载 raycast、particle、fine ICP、ReLOC 主编排；`FusionAlgoManagerTeeth::HistoricalFrameRecord` 已部分实现历史帧单记录缓存；`CMakeLists.txt` 当前已有 `Slam` shared library 与 `SlamSample`，尚无 standalone tracking runner。
- 新增 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`，沉淀可行性结论、两个月计划、风险、第一阶段任务与协作方式。
- 收尾核查：`git status --short` 显示仅 `docs/planning/findings.md`、`docs/planning/progress.md`、`docs/planning/task_plan.md` 修改，另新增 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`；本轮没有改 C++ 实现代码。
- 用户进一步调整计划约束：raycast 实现可替换、外部 API 不变、worker/manager 需评估 pipeline 替代、第一阶段预留持续全局优化接口、LK 替代粒子滤波、尽量使用开源库、ReLOC 内部冻结、参数读取沿用主线并加入 nlohmann include path、先概要设计画图再开发。
- 已重写 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`，将上述约束纳入主计划，并嵌入 Mermaid API / tracking flow / optimization trigger 图。
- 已同步更新 `docs/planning/task_plan.md` 与 `docs/planning/findings.md`，记录约束调整和下一步概要设计阶段。
- 按用户要求查看原项目主链路：重点阅读 `TeethSLAM::track_and_fusion_thread_function()`、`rayCast()`、`fine_regist()`、`feature_align_updata_dataForTrack()`、`FusionTrackWorker`、`PoseFusionWorker`、`RealtimeRegistWorker` 与 `global_optimization()` 相关调用。
- 新增 `docs/planning/2026-05-12-tracking-v3-overview-design.md`，绘制原链路简图、原 worker/manager 协作图、新 tracking pipeline 数据流、ReferenceProvider 类图、MotionPrior 数据流、ReLOC adapter、OptimizationScheduler 流程图。
- 已在 `task_plan.md` 将概要设计阶段标记为 complete，并新增下一步：细化 `tracking_v3` 目录结构、接口文件清单和 runner 骨架任务。

## 2026-05-13

- 继续使用 `superpowers:writing-plans`、`planning-with-files-zht` 和 `mermaid-diagrams`，恢复 `docs/planning/task_plan.md`、`findings.md`、`progress.md` 上下文，并运行 session catchup。
- 重新核对工作树状态，确认当前仍只有规划文档变更和两份新增规划文档，未改 C++ 实现代码。
- 继续阅读现有概要设计和激进重构计划，确认下一阶段是细化 `tracking_v3` 目录结构、接口文件清单和 runner 骨架任务。
- 通过源码搜索和片段阅读再次核对关键源点：`SlamInterface::Start/Pause/Finish/Stop`、`FusionAlgoManagerTeeth::ini/fusion_start/fusion_pause/record_track_result/global_optimization`、`TeethSLAM::track_and_fusion_thread_function/rayCast/fine_regist/feature_align_updata_dataForTrack`、`PoseFusionWorker::add_frames_from_buffer/fusion_scan_backField_waitSwitch/force_global_optimization`、`RealtimeRegistWorker::need_update/apply_optimization_update`。
- 扩展 `docs/planning/2026-05-12-tracking-v3-overview-design.md`：新增建议目录结构、模块依赖图、单帧 sequence diagram、API lifecycle 状态机、关键接口草案、OptimizationScheduler 事件流、旧逻辑迁移表、runner/CMake 草图和第一批实现任务草案。
- 修正模块依赖 Mermaid 图中的 `TrackingPipeline` 节点/子图命名冲突，避免后续渲染歧义。
- 更新 `docs/planning/findings.md`，记录本轮源码核对事实和进一步判断。
- 更新 `docs/planning/task_plan.md`，将阶段 44 标记为 complete；随后将 VSCode 预览反馈记录为阶段 45，并把等待概要设计评审调整为阶段 46。
- 处理用户反馈的 VSCode 预览问题：检查 Mermaid 围栏语法正确；确认 VSCode 截图处于 Restricted Mode，且本机无可用 `mmdc`，两次 `npx @mermaid-js/mermaid-cli` 均超时。
- 在 `docs/planning/2026-05-12-tracking-v3-overview-design.md` 顶部增加 VSCode Mermaid 预览说明，提示 Trust workspace 或安装 `Markdown Preview Mermaid Support`。
- 继续处理用户新增约束：CUDA 必须纳入架构、LK 优先级高于 KLT、接口返回值统一为负数状态码、旧日志方法照搬且默认 info。
- 核对源码事实：`TrackParameter.use_cuda` 和 JSON 读取已存在；当前 CMake 未发现 CUDA/CUDAToolkit/.cu；旧 `RetVal` 是 `uint32_t` 正向枚举；旧模块中有 raw `return -1/-2/-3/-4`；日志当前依赖 `LogInfo` / `LogWarn` / `LogError`。
- 更新 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`：新增 CUDA/GPU 架构约束、`TrackingStatusCode` 负数返回码表、旧日志复用策略、两个月节奏和第一阶段任务调整。
- 更新 `docs/planning/2026-05-12-tracking-v3-overview-design.md`：新增 CUDA/GPU 复审图、`FrameBundle` CPU/GPU view、`TrackingStatusCode` / `TrackingResult<T>`、`ComputeBackend` 接口草案、日志策略、旧逻辑迁移表和 runner/CMake CUDA 占位说明。
- 更新 `docs/planning/findings.md`，记录 CUDA、返回码、日志复审事实和判断。
- 更新 `docs/planning/task_plan.md`，将阶段 46/47 标记完成，并新增阶段 48 等待概要设计评审。
- 收到并阅读外部架构评审报告 `docs/planning/2026-05-13-tracking-v3-architecture-review.md`。
- 按 `superpowers:receiving-code-review` 方式评估评审意见，采纳与当前仓库事实一致的项：CUDA 边界第一阶段落地、LK 命名优先、返回码 adapter、日志 schema、OptimizationScheduler 边界、ReLOC 冻结风险说明。
- 更新 `docs/planning/2026-05-12-tracking-v3-overview-design.md`：补充 ReLOC 冻结的已知风险、`OptimizationScheduler` 的 `FrameCountThreshold / FinishRequested / StopRequested` 第一阶段触发语义、`TrackingLogSchema.md` 交付物和第一批实现任务顺序。
- 更新 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`：同步 ReLOC 风险、OptimizationScheduler 边界、`FrameResidency / ComputeContext`、`TrackingLogSchema.md` 与关键风险清单。
- 更新 `docs/planning/findings.md` 和 `docs/planning/task_plan.md`，记录评审吸收结果和当时待用户确认问题。
- 用户澄清三项需求：`stop()` 行为由 `00/01/10/11` 优化模式决定；第一阶段完全不触发 `FrameCountThreshold` 或任何优化，只保留接口 TODO；第二阶段允许 ReLOC 做只读式 top-k 候选导出。
- 修正 `docs/planning/2026-05-12-tracking-v3-overview-design.md`：把 OptimizationScheduler 从“第一阶段最小触发实现”改为“接口占位 + 模式语义 + 事件日志”，明确不调用 batch / continuous backend。
- 修正 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`：新增 `00/01/10/11` 模式表，删除第一阶段 frame-count/finish/stop 触发实现要求。
- 更新 `docs/planning/findings.md` 与 `docs/planning/task_plan.md`：待确认问题改为已确认决策，下一步仍是 tracking_v3 实现计划和代码骨架，优化算法设计延后。
- 本轮开始进入 Tracking V3 第一阶段实现；已按要求重新读取 `AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、激进重构计划、概要设计和架构评审报告，并确认工作树开始时干净。
- 加载并使用 `superpowers:using-superpowers`、`superpowers:test-driven-development`、`superpowers:verification-before-completion` 与 `planning-with-files-zht`；规划文件仍只维护在 `docs/planning/` 下。
- 按 TDD 先新增 `tests/TrackingV3ContractTest.cpp` 和 CMake 测试 target；首次运行 `cmake -B dist/build/x64 -S . -DCMAKE_BUILD_TYPE=Release -DSLAM_BUILD_CONTRACT_TESTS=ON` 按预期失败，原因是 `src/TrackingV3/RetValAdapter.h` 等契约文件尚不存在。
- 新增 `src/TrackingV3/TrackingStatusCode.h`，定义 `TrackingStatusCode : int32_t`，保持 `0` 为正常、负数为失败，并包含 `ComputeFailed / InvalidInput / HostMemory / DeviceMemory / DeviceUnavailable / Timeout / Cancelled / NotImplemented / LegacyModuleFailed`。
- 新增 `src/TrackingV3/TrackingResult.h`，提供 `TrackingError`、`TrackingResult<T>::success()`、`TrackingResult<T>::failure()` 和 bool 判定。
- 新增 `src/TrackingV3/RetValAdapter.h`，将旧 `RetVal` 与旧 raw negative int 映射到 `TrackingStatusCode`；没有修改旧 `src/Utils/RetVal.h`。
- 新增 `src/TrackingV3/TrackingTypes.h` 草案，包含 `FrameResidency`、`ComputeContext`、`ComputeBackendKind`、motion prior / reference / risk / optimization mode 与 accepted/risk/finish/stop 事件类型；`OptimizationMode` 只保存 `00/01/10/11` 语义，不触发优化。
- 新增 `docs/planning/TrackingLogSchema.md`，明确继续使用旧日志方法，默认 info 只输出 session、frame summary、ReLOC、OptimizationScheduler 和 backend fallback 摘要，禁止 per-point / per-iteration / per-candidate 默认刷屏。
- 修改 `CMakeLists.txt`，把 Tracking V3 header 纳入工程源列表，并新增轻量 `TrackingV3ContractTest` target；未接入旧 tracking 主链路，未改变 public API。
- 验证结果：重新配置 CMake 成功；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；执行 `dist/bin/Release/TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功，保留旧代码中的两个既有 warning。
- 更新 `docs/planning/task_plan.md`：阶段 51 标记为 complete，新增阶段 52，下一步进入 `ComputeBackend`、`CpuBackend`、`CudaBackend` 占位与 fallback 日志边界。
- 继续执行阶段 52：按 TDD 先扩展 `tests/TrackingV3ContractTest.cpp`，要求 `CpuBackend` 接受 host frame，`CudaBackend` 默认返回 `DeviceUnavailable`，允许 fallback 时切到 CPU 并产生 warn 级 `CpuFallback` 事件，不允许 fallback 时保留失败状态。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Backend/ComputeBackend.h` 尚不存在。
- 新增 `src/TrackingV3/Backend/ComputeBackend.h/.cpp`、`CpuBackend.h/.cpp`、`CudaBackend.h/.cpp`。`CudaBackend` 当前只做占位，默认设备不可用；`prepareFrameWithCpuFallback()` 在 `DeviceUnavailable / DeviceMemory` 且允许 fallback 时回落 CPU，并返回结构化 backend log record。
- 修改 `CMakeLists.txt`，把 backend 源文件纳入 `Slam` 和 `TrackingV3ContractTest`；测试 target 最初缺少 backend `.cpp` 导致 linker unresolved，已修正为显式编译 backend 源文件。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 52 标记为 complete，新增阶段 53，下一步实现 `OptimizationScheduler` 空实现，只记录事件和模式，不生成优化请求。
- 继续执行阶段 53：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `OptimizationScheduler` 默认 `Mode00`，支持切换 `Mode11`，记录 `FrameAccepted / TrackingRisk / FinishRequested / StopRequested`，且 `pollRequest()` 返回空请求。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Optimization/OptimizationScheduler.h` 尚不存在。
- 新增 `src/TrackingV3/Optimization/OptimizationTypes.h`、`OptimizationScheduler.h/.cpp`。当前 scheduler 只保存 `00/01/10/11` 模式和事件记录，不调用 batch / continuous backend，也不实现 FrameCountThreshold、路径误差、回环或低 overlap 触发。
- 修改 `CMakeLists.txt`，把 scheduler 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 53 标记为 complete，新增阶段 54，下一步实现 `ScanLifecycleStateMachine` 最小状态转换契约，不触碰 public API。
- 继续执行阶段 54：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `ScanLifecycleStateMachine` 支持 `init -> Ready`、`start -> Running`、`pause -> Paused`、`start` 从 Paused 恢复、`finish(timeout)` 回到 Running、`stop` 回 Idle；非法 `pause` from Idle 返回 `InvalidInput`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Lifecycle/ScanLifecycleStateMachine.h` 尚不存在。
- 新增 `src/TrackingV3/Lifecycle/ScanLifecycleStateMachine.h/.cpp`，只实现内部生命周期转换和 transition 记录，不修改 `SlamInterface` 对外 API。
- 修改 `CMakeLists.txt`，把 lifecycle 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 54 标记为 complete，新增阶段 55，下一步实现 `TrackingFacade` 内部薄壳，不挂接现有 public API。
- 继续执行阶段 55：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingFacade` 默认处于 Idle / Mode00，能通过 `init/start/pause/finish/stop` 驱动内部 lifecycle，并在 `finish/stop` 时通知 scheduler 记录事件但不生成优化请求。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/TrackingFacade.h` 尚不存在。
- 新增 `src/TrackingV3/TrackingFacade.h/.cpp`，当前只封装 `ScanLifecycleStateMachine` 和 `OptimizationScheduler`，不挂接现有 `SlamInterface`，不改变 public API。
- 修改 `CMakeLists.txt`，把 facade 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 55 标记为 complete，新增阶段 56，下一步实现 `FrameBundle` 最小数据外壳，只声明 CPU/GPU view 与 residency，不接入旧 `ptrScanData`。
- 继续执行阶段 56：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `FrameBundle` 默认 `HostOnly`、无 CPU/GPU view；设置 CPU view 后保持 host residency；设置 GPU view 后变为 `DeviceAvailable`；清除 GPU view 后回到 host。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/FrameBundle.h` 尚不存在。
- 新增 `src/TrackingV3/FrameBundle.h`，定义 `CpuFrameView`、`GpuFrameView` 和 `FrameBundle`，只保存逻辑 frame id、timestamp、source owner token、CPU/GPU view 与 `FrameResidency`，不暴露 CUDA 类型，不接入旧 `ptrScanData`。
- 修改 `CMakeLists.txt`，把 `FrameBundle.h` 纳入工程源列表。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 56 标记为 complete，新增阶段 57，下一步实现 `FrameIngressStage` 最小入口，从 CPU view 构建 `FrameBundle`，暂不依赖旧扫描数据类型。
- 继续执行阶段 57：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `FrameIngressStage` 从合法 CPU view 输入生成 `FrameBundle`，保留 frameId、timestamp、source owner token、width/height 和 `HostOnly` residency；非法 CPU 指针返回 `InvalidInput`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/FrameIngressStage.h` 尚不存在。
- 新增 `src/TrackingV3/FrameIngressStage.h/.cpp`，只提供 `FrameIngressInput` 到 `FrameBundle` 的最小入口，暂不依赖旧 `ptrScanData` 类型。
- 修改 `CMakeLists.txt`，把 `FrameIngressStage` 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 57 标记为 complete，新增阶段 58，下一步实现 `TrackingSession` 最小骨架，只串接 `FrameIngressStage`，暂不接 reference / prior / ICP。
- 继续执行阶段 58：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingSession` 能通过 `FrameIngressStage` 处理合法 ingress input，并记录 processed count / last frame id；非法输入不增加计数。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/TrackingSession.h` 尚不存在。
- 新增 `src/TrackingV3/TrackingSession.h/.cpp`，当前只串接 `FrameIngressStage`，不接 reference / prior / align / ReLOC。
- 修改 `CMakeLists.txt`，把 `TrackingSession` 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 58 标记为 complete，新增阶段 59，下一步实现 `ReferenceProvider` 抽象和空 provider，只定义 request/result/quality，不包装旧 raycast。
- 继续执行阶段 59：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `ReferenceRequest / ReferenceQuality / ReferenceResult` 字段存在，`NullReferenceProvider` 返回 `NotImplemented`，避免误接旧 raycast。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Reference/NullReferenceProvider.h` 尚不存在。
- 新增 `src/TrackingV3/Reference/ReferenceTypes.h`、`ReferenceProvider.h`、`NullReferenceProvider.h/.cpp`。当前只定义 request/result/quality 和空 provider，不包装 `TeethSLAM::rayCast()`。
- 修改 `CMakeLists.txt`，把 reference provider 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 59 标记为 complete，新增阶段 60，下一步实现 `MotionPriorEstimator` 抽象和空 estimator，只定义 LK / Particle fallback 候选接口，不接 OpenCV 或旧 ParticleTrack。
- 继续执行阶段 60：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `MotionPriorCandidate` 能表达 `Lk` 候选和可用性，`NullMotionPriorEstimator` 返回 `NotImplemented` 且候选集合为空。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Prior/NullMotionPriorEstimator.h` 尚不存在。
- 新增 `src/TrackingV3/Prior/MotionPriorTypes.h`、`MotionPriorEstimator.h`、`NullMotionPriorEstimator.h/.cpp`。当前只定义 LK / constant velocity / Particle fallback 的候选接口，不接 OpenCV `calcOpticalFlowPyrLK`，不接旧 `ParticleTrack`。
- 修改 `CMakeLists.txt`，把 prior estimator 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 60 标记为 complete，新增阶段 61，下一步实现 `FineAligner` 抽象和空 aligner，只定义 alignment request/result，不包装旧 ICP。
- 继续执行阶段 61：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `AlignmentRequest / AlignmentResult` 字段存在，`NullFineAligner` 返回 `NotImplemented`，避免误接旧 `IcpBaseOnCam`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Align/NullFineAligner.h` 尚不存在。
- 新增 `src/TrackingV3/Align/AlignmentTypes.h`、`FineAligner.h`、`NullFineAligner.h/.cpp`。当前只定义 alignment request/result 和空 aligner，不包装旧 ICP。
- 修改 `CMakeLists.txt`，把 aligner 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 61 标记为 complete，新增阶段 62，下一步实现 `PoseValidator` 抽象和空 validator，暂不迁移旧 residual/jump/resume/anchor gate。
- 继续执行阶段 62：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `ValidationInput` 汇入 `AlignmentResult`、`ReferenceQuality` 和 `MotionPriorCandidateSet`，`NullPoseValidator` 返回 `NotImplemented`，并输出 dropped decision；暂不迁移旧 residual/jump/resume/anchor gate。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Validate/NullPoseValidator.h` 尚不存在。
- 新增 `src/TrackingV3/Validate/ValidationTypes.h`、`PoseValidator.h`、`NullPoseValidator.h/.cpp`。当前只定义 validation input 和 validator 抽象；空 validator 返回 `NotImplemented`，不做任何旧 gate 判断。
- 调整 `src/TrackingV3/TrackingTypes.h` / `src/TrackingV3/Optimization/OptimizationTypes.h`：将 `TrackingDecision` 提升为通用 tracking 类型，避免 `PoseValidator` 依赖 Optimization 模块定义。
- 修改 `CMakeLists.txt`，把 validate 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 62 标记为 complete，新增阶段 63，下一步实现 `ReLOCAdapter` 抽象和空 adapter；第一阶段只做触发入口、结果类型和日志边界，不触碰 ReLOC 内部。
- 按用户要求回看 `docs/planning/2026-05-12-tracking-v3-overview-design.md`，并结合当前 `src/TrackingV3` 搜索结果核对实施方向：当前实现仍是独立 TrackingV3 骨架，未挂接 `SlamInterface`，未包装旧 raycast / ICP / Particle / ReLOC；`OptimizationScheduler` 仍只记录事件并返回空请求；CUDA 只存在于接口和 fallback 边界；因此没有发现实质偏离概要设计。
- 继续执行阶段 63：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `ReLOCRequest / ReLOCResult / ReLOCLogRecord` 字段存在，`NullReLOCAdapter` 返回 `NotImplemented`，且日志边界能记录 `triggerReason / candidateCount / selectedDelta / statusCode`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Recovery/NullReLOCAdapter.h` 尚不存在。
- 新增 `src/TrackingV3/Recovery/ReLOCTypes.h`、`ReLOCAdapter.h`、`NullReLOCAdapter.h/.cpp`。当前只定义触发入口、结果类型和日志边界；空 adapter 返回 `NotImplemented`，不包含或调用旧 `src/ReLoc/*`。
- 修改 `CMakeLists.txt`，把 recovery 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 63 标记为 complete，新增阶段 64，下一步实现 `StateCommitStage` 抽象和空 commit；只定义 accepted decision 到 frame record/history 事件的边界，不改旧 map/history。
- 继续执行阶段 64：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `NullStateCommitStage` 对 accepted decision 只生成 frame record / history event / log record 边界并返回 `NotImplemented`，不写旧 map/history；非 accepted decision 进入 commit 边界时返回 `InvalidInput`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Commit/NullStateCommitStage.h` 尚不存在。
- 新增 `src/TrackingV3/Commit/StateCommitTypes.h`、`StateCommitStage.h`、`NullStateCommitStage.h/.cpp`。当前只定义 accepted decision 到 `TrackingFrameRecord`、history event 和 commit log 的边界；空 stage 不调用 `record_track_result()`，不修改旧 map/history。
- 修改 `CMakeLists.txt`，把 commit stage 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示规划文件 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 64 标记为 complete，新增阶段 65，下一步实现 `TrackingMetricsSink` 抽象和空 sink，约束 frame summary / stage log 边界并遵守 `TrackingLogSchema.md`。
- 继续执行阶段 65：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingFrameSummary` 和 `TrackingStageLogRecord` 覆盖 `TrackingLogSchema.md` 的 frame summary / stage log 边界；`NullTrackingMetricsSink` 可以接收记录但不实际发出 info 日志。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Metrics/NullTrackingMetricsSink.h` 尚不存在。
- 新增 `src/TrackingV3/Metrics/TrackingMetricsTypes.h`、`TrackingMetricsSink.h`、`NullTrackingMetricsSink.h/.cpp`。当前只定义 metrics sink 边界和 no-op sink 计数，不调用旧 `LogInfo` / `LogWarn` 等方法，不新增默认 info 输出。
- 修改 `CMakeLists.txt`，把 metrics sink 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 65 标记为 complete，新增阶段 66，下一步实现 `FrameQualityEvaluator` 抽象和空 evaluator，只定义 frame quality request/result，不接旧 mask/depth/normal 预处理。
- 继续执行阶段 66：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `FrameQualityRequest` / `FrameQuality` 字段存在，`NullFrameQualityEvaluator` 返回 `NotImplemented`，并标记 `NotEvaluated`，不接旧 mask/depth/normal 预处理。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Quality/NullFrameQualityEvaluator.h` 尚不存在。
- 新增 `src/TrackingV3/Quality/FrameQualityTypes.h`、`FrameQualityEvaluator.h`、`NullFrameQualityEvaluator.h/.cpp`。当前只定义 frame quality 边界和空 evaluator，不读取旧 `PointImage`、mask、depth 或 normal。
- 修改 `CMakeLists.txt`，把 quality evaluator 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 66 标记为 complete，新增阶段 67，下一步实现 `PreprocessStage` 抽象和空 stage，只定义 `FrameBundle` 到 preprocess result / frame quality request 的边界，不接旧预处理逻辑。
- 继续执行阶段 67：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `PreprocessInput / PreprocessResult` 字段存在，`NullPreprocessStage` 对有效 frame 返回 `NotImplemented` 并生成 frame quality request 边界，对缺失 frame 返回 `InvalidInput`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Preprocess/NullPreprocessStage.h` 尚不存在。
- 新增 `src/TrackingV3/Preprocess/PreprocessTypes.h`、`PreprocessStage.h`、`NullPreprocessStage.h/.cpp`。当前只定义 `FrameBundle` 到 preprocess result / frame quality request 的边界，不生成 mask/depth/normal view，不接旧预处理逻辑。
- 修改 `CMakeLists.txt`，把 preprocess stage 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 67 标记为 complete，新增阶段 68，下一步实现 `PoseInitializer` 抽象和空 initializer，定义 reference / prior / frame quality 到 selected init pose 的边界，不接旧 Particle 或 ICP。
- 继续执行阶段 68：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `PoseInitializerInput / PoseInitializerResult` 能表达 reference、prior candidate、frame quality 到 selected init pose 的边界；`NullPoseInitializer` 返回 `NotImplemented` 且不选择真实位姿。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Init/NullPoseInitializer.h` 尚不存在。
- 新增 `src/TrackingV3/Init/PoseInitializerTypes.h`、`PoseInitializer.h`、`NullPoseInitializer.h/.cpp`。当前只定义初值选择边界，不调用 LK、Particle、ICP 或旧位姿逻辑。
- 修改 `CMakeLists.txt`，把 pose initializer 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 68 标记为 complete，新增阶段 69，下一步实现 `TrackingPipeline` 抽象和空 pipeline，定义单帧 pipeline 输入/输出和 stage 状态边界，不接具体算法。
- 继续执行阶段 69：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingPipelineInput / TrackingPipelineResult` 能表达单帧 pipeline 输入、输出 decision 和每个 stage status；`NullTrackingPipeline` 对有效 frame 返回 `NotImplemented`，对缺失 frame 返回 `InvalidInput`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Pipeline/NullTrackingPipeline.h` 尚不存在。
- 新增 `src/TrackingV3/Pipeline/TrackingPipelineTypes.h`、`TrackingPipeline.h`、`NullTrackingPipeline.h/.cpp`。当前只定义 pipeline 抽象和空 pipeline，不串接任何真实 stage 或旧算法。
- 修改 `CMakeLists.txt`，把 pipeline 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 69 标记为 complete，新增阶段 70，下一步为 `TrackingSession` 增加 pipeline 调用入口，串接 ingress 到 pipeline 边界，默认仍不接真实算法。
- 继续执行阶段 70：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingSession::processFrame()` 先通过 ingress 构建 `FrameBundle`，再把 frame 交给调用方注入的 `TrackingPipeline`；当前使用 `NullTrackingPipeline` 返回 `NotImplemented`，但 session 记录 processed count 和 last frame id。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingSession` 尚无 `processFrame` 成员。
- 修改 `src/TrackingV3/TrackingSession.h/.cpp`，新增 `processFrame(const FrameIngressInput&, TrackingPipeline&, const ComputeContext&)`，只串接 ingress 到外部提供的 pipeline，不实例化真实算法。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 70 标记为 complete，新增阶段 71，下一步为 `TrackingFacade` 增加内部 frame processing 入口，只在 Running 状态转发到 session/pipeline，不改变 public API。
- 继续执行阶段 71：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingFacade::processFrame()` 在非 Running 状态返回 `InvalidInput`，在 Running 状态只转发到 session/pipeline；当前使用 `NullTrackingPipeline` 返回 `NotImplemented`，不改变 `SlamInterface` public API。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingFacade` 尚无 `processFrame` / `session()` 成员。
- 修改 `src/TrackingV3/TrackingFacade.h/.cpp`，增加内部 frame processing 入口、`TrackingSession` 成员和只读 `session()` 访问器；入口只在 `ScanLifecycleState::Running` 时转发。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 71 标记为 complete，新增阶段 72，下一步实现 `GpuResourceManager` / `DeviceFrameCache` 空边界，只定义资源请求和缓存记录，不启用 CUDA 编译或 GPU 算法。
- 继续执行阶段 72：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `GpuResourceManager` 和 `DeviceFrameCache` 能表达资源请求和 device frame cache 请求；空实现返回 `DeviceUnavailable`，不包含 CUDA 头文件或 `.cu`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Backend/NullDeviceFrameCache.h` / `NullGpuResourceManager.h` 尚不存在。
- 新增 `src/TrackingV3/Backend/GpuResourceTypes.h`、`GpuResourceManager.h`、`NullGpuResourceManager.h/.cpp`、`DeviceFrameCache.h`、`NullDeviceFrameCache.h/.cpp`。当前只定义 GPU 资源和设备帧缓存边界，空实现返回 `DeviceUnavailable`。
- 修改 `CMakeLists.txt`，把 GPU 资源和 device cache 源文件纳入 `Slam` 和 `TrackingV3ContractTest`；未启用 `CUDAToolkit`、CUDA language 或 `.cu` 源。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 72 标记为 complete，新增阶段 73，下一步实现 `FrameHistory` 抽象和空 history，定义 V3 frame record append/query 边界，不改旧 history/map。
- 继续执行阶段 73：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `FrameHistory` 能表达 append / lastFrame / size 边界；`NullFrameHistory` 返回 `NotImplemented`，不写旧 history/map。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/History/NullFrameHistory.h` 尚不存在。
- 新增 `src/TrackingV3/History/FrameHistoryTypes.h`、`FrameHistory.h`、`NullFrameHistory.h/.cpp`。当前只定义 V3 frame record history 边界和空实现，不接 `FusionAlgoManagerTeeth::record_track_result()` 或旧 frame cache。
- 修改 `CMakeLists.txt`，把 history 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 73 标记为 complete，新增阶段 74，下一步实现 `InMemoryFrameHistory` 最小实现，仅保存 V3 frame record 供骨架闭环测试，不复用旧 history/map。
- 继续执行阶段 74：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `InMemoryFrameHistory` 支持 append、size 和 lastFrame，且只保存 V3 `TrackingFrameRecord`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/History/InMemoryFrameHistory.h` 尚不存在。
- 新增 `src/TrackingV3/History/InMemoryFrameHistory.h/.cpp`，提供最小内存记录，不依赖旧 `FusionAlgoManagerTeeth::HistoricalFrameRecord`。
- 修改 `CMakeLists.txt`，把 `InMemoryFrameHistory` 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 74 标记为 complete，新增阶段 75，下一步实现 history-backed `StateCommitStage`，accepted decision 写入 V3 `FrameHistory`，不触碰旧 map/history。
- 继续执行阶段 75：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `HistoryStateCommitStage` 对 accepted decision 生成 `TrackingFrameRecord` 并写入 V3 `FrameHistory`，返回 `CommitAccepted`；不调用旧 history/map。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Commit/HistoryStateCommitStage.h` 尚不存在。
- 新增 `src/TrackingV3/Commit/HistoryStateCommitStage.h/.cpp`，通过 `FrameHistory` 抽象写入 accepted frame record；非 accepted decision 返回 `InvalidInput`，history append 失败时返回对应状态。
- 修改 `CMakeLists.txt`，把 history-backed commit stage 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 75 标记为 complete，新增阶段 76，下一步实现 `ResultPublisher` 抽象和空 publisher，定义 tracking result 发布边界，不接旧 success/fail callback。
- 继续执行阶段 76：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `ResultPublisher` 能表达 tracking result 发布记录；`NullResultPublisher` 接收记录但不触发旧 success/fail callback。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Publish/NullResultPublisher.h` 尚不存在。
- 新增 `src/TrackingV3/Publish/ResultPublisherTypes.h`、`ResultPublisher.h`、`NullResultPublisher.h/.cpp`。当前只定义发布边界和 no-op publisher 计数，不接旧 callback。
- 修改 `CMakeLists.txt`，把 result publisher 源文件纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 76 标记为 complete，新增阶段 77，下一步补齐 `OptimizationScheduler` started/finished 事件记录，仍只记录事件，不生成或执行优化请求。
- 继续执行阶段 77：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `OptimizationScheduler::markOptimizationStarted()` / `markOptimizationFinished()` 只记录 `OptimizationStarted` / `OptimizationFinished` 事件，且 `pollRequest()` 仍返回空请求。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `OptimizationResult` 尚未定义。
- 新增 `OptimizationEventType::OptimizationStarted` / `OptimizationFinished`，新增 `OptimizationResult`，并在 `OptimizationScheduler` 中实现 started/finished 事件记录；不生成 batch / continuous 请求，不调用优化 backend。
- 首次 GREEN 编译失败：`OptimizationTypes.h` 使用 `TrackingStatusCode` 但未包含 `TrackingStatusCode.h`，导致 MSVC 报 `TrackingStatusCode` 不是类或命名空间名称。
- 修复：在 `src/TrackingV3/Optimization/OptimizationTypes.h` 显式包含 `TrackingV3/TrackingStatusCode.h`。
- 验证结果：重新配置 CMake 成功；`TrackingV3ContractTest` 构建成功并执行退出码为 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示规划文件 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 77 标记为 complete，新增阶段 78，下一步检查当前 `SlamSample` 是否可进行带数据点云验收；若能定位数据路径和输出点云，则核对点云文件大小与包围盒。
- 继续执行阶段 78：检查 `SlamSample` 输出路径和历史数据路径，确认可使用 `D:\Data\output260128_CastModel_bareEquip_01\Upper\`、`SLAM_SAMPLE_EXPORT_MESH=1` 和旧导出名 `AftOptFront.ply` 做带数据验收。
- 首次直接从 `dist\bin\Release` 运行完整数据失败，退出码 `-1073741515`；使用 `dumpbin /DEPENDENTS` 确认缺少运行时 DLL 搜索路径，直接依赖包括 OpenCV、TBB、OpenMesh、Log 和 VTK。
- 参考原始项目和用户提示，修改 `CMakeLists.txt`：新增 post-build runtime DLL copy，优先从 `AIDITE_SLAM_THIRDPARTY` 复制必要 DLL，并在存在 `D:\code\slam\dist\bin\Release` 时作为 legacy fallback；同时保留原有 `VS_DEBUGGER_ENVIRONMENT`。
- 第一次 runtime DLL glob 构建通过但出现大量 CMake dev warning，原因是 `AIDITE_SLAM_THIRDPARTY` 的 Windows 反斜杠路径被写入 `VerifyGlobs.cmake`；随后用 `file(TO_CMAKE_PATH ...)` 规范化 `THIRDPARTY` 路径，警告消失。
- 验证结果：`cmake -B dist/build/x64 -S . -DCMAKE_BUILD_TYPE=Release -DSLAM_BUILD_CONTRACT_TESTS=ON` 成功；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功，并执行 runtime DLL copy；不手动扩展 `PATH` 的短数据 smoke 退出码为 0；`TrackingV3ContractTest` 构建和执行退出码为 0；`git diff --check` 退出码为 0，仅提示规划文件 LF/CRLF。
- 完整数据验收结果：运行目录 `dist\tracking-v3-data-check\20260514_000000`，`SlamSample` 退出码为 0，当时旧导出命名生成 `AftOptFront.ply`、`Paused.ply`、`PausedBfOpt.ply` 和日志。
- 旧名 `AftOptFront.ply` 对应当前融合前台结果，文件大小 `8,316,018` bytes，超过 `5 MB`；点数 `160,257`，面片 `306,828`。
- 包围盒检查结论修正：此前误把 `40 x 40 x 5 mm` 当成接近目标或上限；按用户澄清，该口径是牙弓尺度下限。当前原始轴对齐包围盒为 `69.800 x 57.000 x 44.000 mm`，PCA 包围盒为 `69.293 x 55.872 x 36.132 mm`，尺寸项通过。对比原始项目 `D:\code\slam\dist\bin\Release\AftOptFront.ply`，其同口径包围盒为 `69.800 x 55.200 x 43.448 mm`，PCA 为 `70.001 x 54.529 x 36.874 mm`，说明当前输出与原始项目基本一致，未见 Tracking V3 骨架引入尺度回退。
- 更新 `docs/planning/findings.md` 记录带数据验收、DLL 依赖处理和包围盒结论；更新 `docs/planning/task_plan.md`：阶段 78 标记为 complete，新增阶段 79，下一步实现最小 `BasicTrackingPipeline` 组合骨架。
- 继续插队修正 `SlamSample` PLY 产物命名：RED 静态契约检查确认 `FinalFusionFront.ply`、`FinalFusionBack.ply`、`PauseBeforeOptimizationFront.ply`、`PauseAfterOptimizationFront.ply` 均尚未出现。
- 修改 `SlamSample/SlamSample.cpp`：最终前台融合结果改导出为 `FinalFusionFront.ply`，暂停前/暂停后导出改为 `PauseBeforeOptimizationFront.ply` / `PauseAfterOptimizationFront.ply`；后台场仅在非空时导出 `FinalFusionBack.ply`，避免空后台场造成误导性错误日志。
- 修改 `tools/run_slam_experiments.ps1`：实验 runner 改为收集 `FinalFusionFront.ply` 并以它作为 reference PLY 对比 source，同时清理旧命名产物避免 stale 文件混入。
- GREEN 静态契约验证通过：`SlamSample` / runner 均包含新命名，除 runner 的 legacy stale 清理列表外不再主动引用旧 `AftOptFront.ply` / `AftOptBack.ply` / `Paused*.ply`。
- 验证结果：`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`TrackingV3ContractTest` 构建并执行退出码为 0。
- 短数据导出 smoke：`D:\Data\output260128_CastModel_bareEquip_01\Upper\` 范围 `0..40`，输出目录 `dist\tracking-v3-output-name-smoke\20260514_rename`，`SlamSample` 退出码为 0，生成 `FinalFusionFront.ply`（550,725 bytes）和日志；未生成旧名 `AftOptFront.ply`，后台场为空时未生成 `FinalFusionBack.ply`。
- 继续插队补充 `SlamSample` PLY 导出日志：RED 静态检查 `PLY_EXPORT_SUMMARY / pcaBBoxMm / ComputePca` 不存在，确认当前缺少点数和 PCA 包围盒日志。
- 修改 `SlamSample/SlamSample.cpp`：在 `ExportPlyFile()` 成功写出后计算 PCA 轴向包围盒，并通过 `LogInfo` 输出 `PLY_EXPORT_SUMMARY file={} vertices={} faces={} pcaBBoxMm={:.3f}x{:.3f}x{:.3f}`。
- 验证结果：`rg` 静态契约检查通过；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`TrackingV3ContractTest` 构建并执行退出码为 0；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 短数据导出 smoke：`D:\Data\output260128_CastModel_bareEquip_01\Upper\` 范围 `0..40`，输出目录 `dist\tracking-v3-output-metrics-smoke\20260514_plymetrics`，`SlamSample` 退出码为 0，日志出现 `PLY_EXPORT_SUMMARY file=FinalFusionFront.ply vertices=10679 faces=20204 pcaBBoxMm=18.604x16.634x8.580`。
- 按用户要求更新根部 `AGENTS.md`：明确旧 tracking 链路后续主要作为对比 baseline 和回归参考；Tracking V3 已通过激进重构评审，内部实现不再默认追求最小补丁，而应在不破坏 public API 的前提下大胆替换不合理的 worker/manager/state ownership 结构。
- 继续执行阶段 82：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `BasicTrackingPipeline` 通过注入的 stage 接口串接 preprocess / quality / reference / prior / initializer / align / validator，并在 accepted 路径写入 V3 history、记录 `OptimizationScheduler` 事件、发布 metrics / result publisher 边界。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Pipeline/BasicTrackingPipeline.h` 尚不存在。
- 新增 `src/TrackingV3/Pipeline/BasicTrackingPipeline.h/.cpp`，只组合现有接口和空实现边界，不调用旧 raycast、ParticleTrack、ICP、ReLOC 内部或旧 map/history；非 accepted 决策只记录 tracking risk，accepted 决策只通过 V3 `StateCommitStage` 和 `OptimizationScheduler` 闭合事件。
- 修改 `src/TrackingV3/Pipeline/TrackingPipelineTypes.h`，补充 `OptimizationScheduler` 和 `ResultPublisher` stage status；修改 `CMakeLists.txt`，把 `BasicTrackingPipeline` 纳入 `Slam` 与 `TrackingV3ContractTest`。
- 验证结果：`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 82 标记为 complete，新增阶段 83，下一步实现 Tracking V3 默认组件装配容器，集中拥有空 stage、`BasicTrackingPipeline`、V3 history / scheduler / metrics / publisher，仍不挂接旧算法。
- 继续执行阶段 83：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `DefaultTrackingPipelineComponents` 集中拥有空 preprocess / quality / reference / prior / initializer / align / validator / ReLOC、V3 `InMemoryFrameHistory`、history-backed commit、metrics、publisher、scheduler 和 `BasicTrackingPipeline`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h` 尚不存在。
- 新增 `src/TrackingV3/Pipeline/DefaultTrackingPipelineComponents.h/.cpp`，提供默认空组件 owner、`pipeline()` 入口和 history / scheduler / metrics / publisher 访问器；构造时可设置 `OptimizationMode`，但仍不生成优化请求、不接旧算法。
- 修改 `CMakeLists.txt`，把默认组件装配容器纳入 `Slam` 和 `TrackingV3ContractTest`。
- 验证结果：`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 继续执行阶段 84：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingFacade` 提供默认组件处理入口 `processFrame(input, context)`，非 Running 状态返回 `InvalidInput`，Running 状态直接走默认空 pipeline。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingFacade::processFrame` 尚不接受 `FrameIngressInput + ComputeContext` 两参数。
- 修改 `src/TrackingV3/TrackingFacade.h/.cpp`：新增默认 pipeline 入口和 `defaultComponents()` 访问器；把 facade 的 scheduler 统一收敛到 `DefaultTrackingPipelineComponents` 内部 scheduler，避免 lifecycle 事件和 pipeline frame 事件落到两个 scheduler。
- 验证结果：`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 继续执行阶段 85：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingV3ContractRunner` 只合成 contract CPU 帧，驱动 `TrackingFacade` 默认空 pipeline，并返回 lifecycle、frame status、scheduler、metrics、publisher 的结构化计数；不读取真实扫描数据、不接 `SlamInterface` 或旧算法。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Runner/TrackingV3ContractRunner.h` 尚不存在。
- 新增 `src/TrackingV3/Runner/TrackingV3ContractRunner.h/.cpp`：内部执行 `init -> start -> processFrame(default pipeline) -> stop`，使用合成 CPU token 和 `FrameIngressInput`，默认空 pipeline 返回 `NotImplemented`，但 runner 自身返回结构化 summary；scheduler 记录 `TrackingRisk` 和 `StopRequested`，history 不写入 accepted frame。
- 修改 `CMakeLists.txt`，把 contract runner 源文件纳入 `Slam` 和 `TrackingV3ContractTest`；未新增可执行 runner target，未读取真实数据。
- 验证结果：`TrackingV3ContractTest` 构建成功并执行退出码为 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 85 标记为 complete，新增阶段 86，下一步实现 Tracking V3 contract runner 可执行入口，仍只跑合成 contract 帧，不读取真实扫描数据、不接旧算法。
- 继续执行阶段 86：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求新增 `TrackingV3ContractRunnerCli` 可被测试直接调用，解析 `--frame-id / --timestamp-ns / --width / --height / --mode`，输出 contract runner 结构化摘要，并明确 `realData=false`、`legacyAlgorithm=false`。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Runner/TrackingV3ContractRunnerCli.h` 尚不存在。
- 新增 `src/TrackingV3/Runner/TrackingV3ContractRunnerCli.h/.cpp`：实现最小 CLI helper，默认只跑一个合成 contract 帧；输出 frameId、mode、init/start/frame/stop status、scheduler event 计数、metrics / publisher 计数和 no-real-data/no-legacy 标记；无数据路径参数，不读取真实扫描数据。
- 新增 `tools/tracking_v3_contract_runner/TrackingV3ContractRunnerMain.cpp`：薄 `main()` 仅调用 CLI helper。
- 修改 `CMakeLists.txt`：把 runner CLI 纳入 `Slam`、`TrackingV3ContractTest`，新增独立可执行 target `TrackingV3ContractRunner`，并复用 `TRACKING_V3_CONTRACT_SOURCES` 避免 contract test 与 runner target 源清单继续漂移。
- 验证结果：`TrackingV3ContractTest` 构建成功并执行退出码为 0；`TrackingV3ContractRunner` 构建成功；`dist\bin\Release\TrackingV3ContractRunner.exe --frame-id 86 --timestamp-ns 86000000 --width 18 --height 10 --mode 11` 退出码为 0，输出 `frameStatus=-8`、`events=2`、`trackingRiskEvents=1`、`stopEvents=1`、`acceptedEvents=0`、`realData=false`、`legacyAlgorithm=false`；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 86 标记为 complete，新增阶段 87，下一步扩展 contract runner 支持多合成帧 sequence，仍不读取真实扫描数据、不接旧算法。

## 2026-05-14 数据模型暂停复核

- 按用户指出的问题暂停原阶段 87，没有继续扩展 contract runner sequence。
- 已重新读取 `AGENTS.md`、`docs/planning/task_plan.md`、`findings.md`、`progress.md`、`2026-05-12-aggressive-tracking-refactor-plan.md`、`2026-05-12-tracking-v3-overview-design.md` 和 `2026-05-13-tracking-v3-architecture-review.md`。
- 已确认并使用 `superpowers:using-superpowers`、`superpowers:brainstorming`、`superpowers:writing-plans` 与 `planning-with-files-zht`；本轮只做设计/规划修正，不改 C++ 行为。
- 复核当前实现：`src/TrackingV3/FrameBundle.h` 仍以 `const void* pointImage` 作为 contract runner 占位，不能作为真实 scan-data ingress 的最终数据模型。
- 复核旧类型：`PointImage` 是有序输入帧/融合历史类型，`RangeImage` 是 registration/optimization 类型；旧 `PointImage <-> RangeImage` 转换只能保留在 legacy adapter 边界，不能成为 V3 主线。
- 复核 `src/Octree`：旧 `Octree<LeafTSDFTeeth>` 是 TSDF 稀疏体素地图基础设施，参与融合、raycast、TSDF 查询和 marching-cubes 输出，不是单帧点云类型。
- 更新 `docs/planning/2026-05-12-tracking-v3-overview-design.md`：新增 `SurfaceFrame` / `SurfaceView` / `SurfaceTensor` / `SurfaceStorage`、`SurfaceMap` / `VolumetricSurfaceMap`、`LegacyOctreeTsdfBackend` 和 `Open3DVoxelBlockGridBackend` 设计边界。
- 更新 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`：补充逐帧数据模型和持久地图边界，明确旧 `PointImage` / `RangeImage` / `Octree` 只通过 adapter/backend 出现。
- 更新 `docs/planning/findings.md`：记录 Open3D 本机依赖状态、旧 Octree 角色和替代决策。
- 更新 `docs/planning/task_plan.md`：阶段 87 改为数据模型与 Octree 替代设计，原 runner sequence 扩展顺延为阶段 88。
- 校验结果：`rg` 未再发现 `ptrScanData to FrameBundle` 或 `FrameBundle from scanner` 这类旧设计入口表述；`git diff --check` 退出码为 0，仅保留工作区 LF/CRLF 提示。
- 更新 `docs/planning/task_plan.md`：阶段 87 标记为 complete；下一步阶段 88 是继续 contract runner 多合成帧 sequence，或先按阶段 87 结论实现 `SurfaceFrame` / `SurfaceMap` 最小契约。
- 继续执行时先调整阶段顺序：阶段 88 改为最小 `SurfaceFrame` / `SurfaceStorage` / `SurfaceMap` 契约实现，原多合成帧 runner sequence 顺延为阶段 89。
- 继续执行阶段 88：按 TDD 扩展 `tests/TrackingV3ContractTest.cpp`，要求 `SurfaceFrame` 承载 typed surface attributes，legacy `PointImage` / `RangeImage` 只通过 adapter 生成空 `SurfaceFrame` 边界，`NullSurfaceMap` / `LegacyOctreeTsdfBackend` 只暴露持久地图接口。
- RED 验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，原因是 `TrackingV3/Map/LegacyOctreeTsdfBackend.h` 尚不存在。
- 新增 `src/TrackingV3/Surface/*`：`SurfaceTensor` / `SurfaceStorage` / `SurfaceView` / `SurfaceFrame`，以 typed attribute 方式表达 positions、validity 等 surface 数据；旧 `PointImage` / `RangeImage` 只通过 `LegacyPointImageSurfaceAdapter` / `LegacyRangeImageSurfaceAdapter` 作为 type-erased 边界进入。
- 新增 `src/TrackingV3/Map/*`：`SurfaceMap` 抽象、`NullSurfaceMap` 和 type-erased `LegacyOctreeTsdfBackend`；当前不包含旧 `Octree` 头、不接 Open3D，也不执行融合或 raycast，只把持久地图边界先钉住。
- 修改 `CMakeLists.txt`，把 `Surface` / `Map` 源文件纳入 `Slam`、`TrackingV3ContractTest` 和 `TrackingV3ContractRunner`。
- 验证结果：`TrackingV3ContractTest` 构建成功并执行退出码为 0；`TrackingV3ContractRunner` 构建成功，CLI smoke 输出 `frameStatus=-8`、`realData=false`、`legacyAlgorithm=false`；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 88 标记为 complete；下一步阶段 89 继续多合成帧 sequence，仍不读取真实扫描数据、不接旧算法。
- 继续执行阶段 89：按用户纠正，contract runner smoke 不再默认单帧；扫描设备验收语义应默认多帧，后续 smoke 默认使用 20 帧。
- 修改 Tracking V3 contract runner：移除公开 `runOneFrame` 路径，只保留 `runSequence(...)`；CLI 始终构造 synthetic sequence 后调用 sequence runner，`--frames` 默认值改为 `20`，显式 `--frames N` 仅作为帧数覆盖，不再形成单帧/多帧两条实现路径。
- 扩展 `tests/TrackingV3ContractTest.cpp`：Release 下取消 `NDEBUG` 后再包含 `cassert`，确保 contract test 断言实际执行；新增 3 帧 sequence、无效帧 sequence、默认 20 帧 CLI smoke 和显式 3 帧 CLI smoke 的计数断言。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功。
- 默认 20 帧 CLI smoke：`dist\bin\Release\TrackingV3ContractRunner.exe --frame-id 86 --timestamp-ns 86000000 --width 18 --height 10 --mode 11` 退出码为 0，输出 `frameId=105`、`processedFrames=20`、`lastFrameId=105`、`events=21`、`trackingRiskEvents=20`、`stopEvents=1`、`frameSummaries=20`、`publishes=20`、`realData=false`、`legacyAlgorithm=false`。
- 显式 3 帧 CLI smoke：`dist\bin\Release\TrackingV3ContractRunner.exe --frame-id 120 --timestamp-ns 120000000 --width 12 --height 9 --frames 3 --mode 10` 退出码为 0，输出 `frameId=122`、`processedFrames=3`、`lastFrameId=122`、`events=4`、`trackingRiskEvents=3`、`stopEvents=1`、`frameSummaries=3`、`publishes=3`。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 89 标记为 complete；新增阶段 90，下一步将 `FrameIngressStage` 从临时 `FrameBundle` 输入逐步迁移到 `SurfaceFrame` 契约，仍保持合成/adapter 边界，不接真实扫描数据、不接旧算法。
- 继续执行阶段 90：目标是把 `FrameIngressStage` 及其下游 session / pipeline / preprocess / device-cache 边界从临时 `FrameBundle` 迁移到 `SurfaceFrame`，仍只做 synthetic / adapter contract，不读取真实扫描数据、不接旧算法。
- RED 测试：先扩展 `tests/TrackingV3ContractTest.cpp`，要求 `FrameIngressInput.surfaceSource/sourceKind`、`FrameIngressStage::buildSurfaceFrame(...)`、`SurfaceSource.sourceFrame/ownerToken` 和 `TrackingPipelineInput` 的 `SurfaceFrame*` 输入契约存在；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，错误为 `surfaceSource` / `sourceKind` / `buildSurfaceFrame` 尚不存在。
- 实现：`FrameIngressStage` 现在输出 `SurfaceFrame`；`TrackingSession::processIngress()` 返回 `SurfaceFrame`；`TrackingPipelineInput`、`PreprocessInput`、`DeviceFrameCacheRequest/Result` 改为持有 `const SurfaceFrame*`；`NullTrackingPipeline`、`BasicTrackingPipeline`、`NullPreprocessStage` 和 `NullDeviceFrameCache` 改用 `SurfaceFrame::frameId()` / `residency()`。
- 实现：`FrameIngressInput` 不再使用 `cpuPointImage` 命名，改为 `surfaceSource` + `sourceKind`；contract runner 用 `SurfaceSourceKind::Synthetic` 构造多帧 synthetic surface 输入。旧 `LegacyPointImageSurfaceAdapter` / `LegacyRangeImageSurfaceAdapter` 仍只在 adapter 边界设置 legacy source。
- 验证中首次运行 `TrackingV3ContractTest.exe` 失败在 `pipelineResult.value.frameId == 31`，原因是新增测试误把 pipeline 输入指向额外的 frameId=32 surface 样例；修正为 pipeline 使用主 ingress 产物 `ingressResult`，额外样例只验证新字段契约。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`rg "cpuPointImage|buildFrame\(|FrameBundle" src\TrackingV3 tests\TrackingV3ContractTest.cpp -n` 只剩 `FrameBundle.h` 自身和 contract test 中的旧类直测，生产链路不再使用 `FrameBundle`。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 20 帧 CLI smoke 仍输出 `processedFrames=20`、`lastFrameId=105`、`events=21`；显式 3 帧 CLI smoke 仍输出 `processedFrames=3`、`lastFrameId=122`、`events=4`。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 90 标记为 complete；新增阶段 91，下一步清理 `FrameBundle` 残留临时外壳，避免后续入口重新退回旧命名数据壳。
- 继续执行阶段 91：目标是清理 `FrameBundle` 残留临时外壳，确认 V3 生产链路只以 `SurfaceFrame` 作为逐帧契约。
- RED 静态契约检查：`rg -n "FrameBundle" CMakeLists.txt src tests tools` 按预期失败，残留只在 `CMakeLists.txt`、`tests/TrackingV3ContractTest.cpp` 和 `src/TrackingV3/FrameBundle.h`。
- 实现：删除 `src/TrackingV3/FrameBundle.h`；从 `tests/TrackingV3ContractTest.cpp` 移除 `FrameBundle` 直测和 include，只保留 synthetic `SurfaceFrame` ingress 测试；从 `CMakeLists.txt` 移除临时头文件清单项。
- GREEN 静态契约验证：同一 `FrameBundle` 检查转为 0 残留；`rg "cpuPointImage|buildFrame\(|CpuFrameView|GpuFrameView|pointImage" src\TrackingV3 tests\TrackingV3ContractTest.cpp -n` 只剩 legacy adapter 名称里的 `PointImage`，未发现旧临时 frame 壳回流。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 20 帧 CLI smoke 输出 `frameId=105`、`processedFrames=20`、`lastFrameId=105`、`events=21`、`trackingRiskEvents=20`、`stopEvents=1`、`frameSummaries=20`、`publishes=20`。
- 验证结果：显式 3 帧 CLI smoke 输出 `frameId=122`、`processedFrames=3`、`lastFrameId=122`、`events=4`、`trackingRiskEvents=3`、`stopEvents=1`、`frameSummaries=3`、`publishes=3`。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF。
- 更新 `docs/planning/task_plan.md`：阶段 91 标记为 complete；新增阶段 92，下一步实现 Tracking V3 真实输入 adapter 边界草案，仍不挂接 `SlamInterface` 或旧 tracking 算法。
- 继续执行阶段 92：目标是建立真实 scanner 输入的中性 adapter 边界，只接收 type-erased scanner frame / owner token / source kind，输出 `SurfaceFrame`，不挂接 `SlamInterface` 或旧 tracking 算法。
- RED 测试：扩展 `tests/TrackingV3ContractTest.cpp`，要求 `ScannerSurfaceFrameAdapter` 支持 `LegacyPointImage` / `LegacyRangeImage` source kind，保留 `sourceFrame`、`legacyFrame`、`ownerToken`，并拒绝 `Synthetic`；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，错误为 `TrackingV3/Surface/ScannerSurfaceFrameAdapter.h` 不存在。
- 实现：新增 `src/TrackingV3/Surface/ScannerSurfaceFrameAdapter.h/.cpp`；adapter 名称避开旧 `PointImage` / `RangeImage` 类型名，只通过 `SurfaceSourceKind` 标识边界来源；内部只构造 `SurfaceFrameDescriptor`，不包含旧扫描类型头、不调用旧 tracking 算法。
- 首次 GREEN 构建暴露 CMake 源清单问题：`TrackingV3ContractTest` 链接失败，原因是 `TRACKING_V3_CONTRACT_SOURCES` 未包含 `ScannerSurfaceFrameAdapter.cpp`；已同步补入 contract test / runner 共用源清单。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 20 帧 CLI smoke 仍输出 `frameId=105`、`processedFrames=20`、`lastFrameId=105`、`events=21`、`trackingRiskEvents=20`、`stopEvents=1`、`frameSummaries=20`、`publishes=20`。
- 验证结果：显式 3 帧 CLI smoke 仍输出 `frameId=122`、`processedFrames=3`、`lastFrameId=122`、`events=4`、`trackingRiskEvents=3`、`stopEvents=1`、`frameSummaries=3`、`publishes=3`。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF；`rg FrameBundle` 仍为 0 残留。
- 更新 `docs/planning/task_plan.md`：阶段 92 标记为 complete；新增阶段 93，下一步抽出 Tracking V3 帧源接口草案，统一 synthetic sequence 与 scanner adapter 输入，避免 runner 继续手写 ingress 输入。
- 继续执行阶段 93：目标是抽出 `SurfaceFrameSource`，让 runner 只消费 `SurfaceFrame`，synthetic sequence 与 scanner adapter 输入统一走 frame source 边界。
- RED 测试：扩展 `tests/TrackingV3ContractTest.cpp`，要求 `SyntheticSurfaceFrameSource` / `ScannerSurfaceFrameSource` 存在，`TrackingFacade` 支持直接处理 `SurfaceFrame`，`TrackingV3ContractRunner::run(source, context)` 可消费 source；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 按预期失败，错误为 `TrackingV3/Source/ScannerSurfaceFrameSource.h` 不存在。
- 实现：新增 `src/TrackingV3/Source/SurfaceFrameSource.h`、`SyntheticSurfaceFrameSource.h/.cpp`、`ScannerSurfaceFrameSource.h/.cpp`；source 输出 `SurfaceFrameSourceOutput { optional<SurfaceFrame>, frameId }`，用空 optional 表示 source exhausted。
- 实现：`SyntheticSurfaceFrameSource` 是唯一保留 `FrameIngressInput` 构造的位置；`TrackingV3ContractRunner` 改为从 `SyntheticSurfaceFrameSource` 生成合成序列，不再在 runner 内部手写 ingress 输入。
- 实现：`ScannerSurfaceFrameSource` 复用 `ScannerSurfaceFrameAdapter`，因此 scanner 输入和 synthetic 输入都在进入 facade 前统一成 `SurfaceFrame`。
- 实现：`TrackingSession` / `TrackingFacade` 增加 `processFrame(const SurfaceFrame&, ...)` overload；直接处理 source 产出的 `SurfaceFrame` 时仍更新 session counters，并继续走默认空 pipeline。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 20 帧 CLI smoke 仍输出 `frameId=105`、`processedFrames=20`、`lastFrameId=105`、`events=21`、`trackingRiskEvents=20`、`stopEvents=1`、`frameSummaries=20`、`publishes=20`。
- 验证结果：显式 3 帧 CLI smoke 仍输出 `frameId=122`、`processedFrames=3`、`lastFrameId=122`、`events=4`、`trackingRiskEvents=3`、`stopEvents=1`、`frameSummaries=3`、`publishes=3`。
- 静态检查：`rg "FrameIngressInput" src\TrackingV3\Runner src\TrackingV3\Source tests\TrackingV3ContractTest.cpp` 显示 runner 已无直接 `FrameIngressInput`；该类型只留在低层 ingress contract test 和 `SyntheticSurfaceFrameSource` 内部。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF；`rg FrameBundle` 仍为 0 残留。
- 更新 `docs/planning/task_plan.md`：阶段 93 标记为 complete；新增阶段 94，下一步丰富 contract runner 的 frame source 诊断摘要，记录 source kind / exhausted / failure frame 等结构化计数，但不增加默认 info 刷屏。
- 继续执行阶段 94：目标是在 contract runner summary 中补充 frame source 诊断摘要，记录 source kind、source exhausted、source failure frame 等结构化计数，不新增默认 info 刷屏日志。
- 修改 `TrackingV3ContractRunSummary`：新增 `sourceFrameCount`、`sourceExhaustedCount`、`sourceFailureCount`、`syntheticSourceCount`、`legacyPointSourceCount`、`legacyRangeSourceCount`、`unknownSourceCount`。
- 修改 `TrackingV3ContractRunner`：消费 `SurfaceFrameSource` 时按 `SurfaceFrame::source().kind` 累计 source kind；source exhausted 以空 optional 计数；source failure 会记录失败 frame id 和 failure count。
- 修改 `TrackingV3ContractRunnerCli`：输出结构化 source 摘要字段 `sourceFrames/sourceExhausted/sourceFailures/sourceSynthetic/sourceLegacyPoint/sourceLegacyRange/sourceUnknown`，仍是一行 summary，不增加逐帧 info。
- 扩展 `tests/TrackingV3ContractTest.cpp`：验证 synthetic run、scanner source run、invalid scanner source run 的 source 计数；验证 CLI 默认 20 帧和显式 3 帧输出中的 source 摘要字段。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 20 帧 CLI smoke 输出 `sourceFrames=20`、`sourceExhausted=1`、`sourceFailures=0`、`sourceSynthetic=20`，并保持 `processedFrames=20`、`events=21`。
- 验证结果：显式 3 帧 CLI smoke 输出 `sourceFrames=3`、`sourceExhausted=1`、`sourceSynthetic=3`，并保持 `processedFrames=3`、`events=4`。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区 LF/CRLF；`rg FrameBundle` 仍为 0 残留；runner 源码仍不直接使用 `FrameIngressInput`。
- 更新 `docs/planning/task_plan.md`：阶段 94 标记为 complete；新增阶段 95，下一步把 frame source 诊断字段同步到 `TrackingLogSchema.md` 和概要设计。
- 继续执行阶段 95：将 frame source 摘要字段同步到 `docs/planning/TrackingLogSchema.md` 和 `docs/planning/2026-05-12-tracking-v3-overview-design.md`，明确 `sourceFrames/sourceExhausted/sourceFailures/sourceSynthetic/sourceLegacyPoint/sourceLegacyRange/sourceUnknown` 是每次 run 的结构化摘要，不是逐帧 info 日志。
- 同步清理概要设计里的过期 `FrameBundle` 临时外壳表述：当前代码已在阶段 91 删除 `FrameBundle`，后续真实 scanner ingress 只能通过 `ScannerSurfaceFrameAdapter` / `SurfaceFrameSource` 转成 `SurfaceFrame`，不能重新引入 `PointImage` 指针式 frame 壳。
- 更新 `docs/planning/task_plan.md`：阶段 95 标记为 complete；新增阶段 96，下一步把 contract runner 的 frame source 诊断从零散计数字段收敛为 typed `FrameSourceDiagnostics` 契约，同时保持 CLI 输出字段兼容。
- 继续执行阶段 96：按 TDD 先修改 `tests/TrackingV3ContractTest.cpp`，要求 `TrackingV3ContractRunSummary` 暴露 typed `sourceDiagnostics`，并支持 `countFor(SurfaceSourceKind)`；RED 构建按预期失败，错误为 `sourceDiagnostics` 不是 `TrackingV3ContractRunSummary` 成员。
- 实现：新增 `FrameSourceDiagnostics`，集中保存 `frameCount`、`exhaustedCount`、`failureCount`、`syntheticCount`、`legacyPointCount`、`legacyRangeCount`、`unknownCount`，并提供 `recordFrame()`、`recordExhausted()`、`recordFailure()` 和 `countFor()`；`TrackingV3ContractRunSummary` 改为只持有 `sourceDiagnostics`，runner 内部不再直接累加零散 source 字段。
- 保持 CLI 兼容：`TrackingV3ContractRunnerCli` 仍输出 `sourceFrames/sourceExhausted/sourceFailures/sourceSynthetic/sourceLegacyPoint/sourceLegacyRange/sourceUnknown`，但输出来源改为 `sourceDiagnostics`。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功。
- 验证结果：默认 20 帧 CLI smoke 输出 `sourceFrames=20`、`sourceExhausted=1`、`sourceFailures=0`、`sourceSynthetic=20`，并保持 `processedFrames=20`、`events=21`；显式 3 帧 CLI smoke 输出 `sourceFrames=3`、`sourceExhausted=1`、`sourceSynthetic=3`，并保持 `processedFrames=3`、`events=4`。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`rg` 未再发现 `sourceFrameCount/sourceExhaustedCount/sourceFailureCount/syntheticSourceCount/legacyPointSourceCount/legacyRangeSourceCount/unknownSourceCount` 这些旧散字段名。
- 更新 `docs/planning/task_plan.md`：阶段 96 标记为 complete；新增阶段 97，下一步把 `FrameSourceDiagnostics` 继续外提为可复用的 source metric/value 对象，便于后续 source、runner 和日志层共用同一 typed 诊断口径。
- 继续执行阶段 97：把 `FrameSourceDiagnostics` 从 `TrackingV3/Runner/` 进一步外提到 `TrackingV3/Source/`，让 source 层、runner 层和日志层共享同一个 typed value object；测试通过显式 include `TrackingV3/Source/FrameSourceDiagnostics.h` 约束外提结果。
- 实现：新增 `src/TrackingV3/Source/FrameSourceDiagnostics.h`，把 `FrameSourceDiagnostics` 从 runner 头文件中移出，集中提供 `recordFrame()`、`recordExhausted()`、`recordFailure()`、`countFor()`；`TrackingV3ContractRunner.h` 只保留对该 header 的引用，summary 仍持有 `sourceDiagnostics`。
- 修改 `CMakeLists.txt`，把 `src/TrackingV3/Source/FrameSourceDiagnostics.h` 纳入 Tracking V3 头文件清单，避免 IDE / source list 再指向 runner 专属位置。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功。
- 验证结果：默认 20 帧与显式 3 帧 CLI smoke 继续输出原有 `sourceFrames/sourceExhausted/sourceFailures/sourceSynthetic/sourceLegacyPoint/sourceLegacyRange/sourceUnknown` 字段，数值保持不变。
- 额外验证：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 仅剩工作区既有 LF/CRLF 警告；`rg` 已确认 `FrameSourceDiagnostics` 只在 `Source/` 头文件、runner summary 和测试中出现。
- 继续执行阶段 98：让 `SurfaceFrameSource` / runner / log schema 共享同一个 source diagnostics 取值 helper，减少后续各层对 `FrameSourceDiagnostics` 字段名的重复依赖；`FrameSourceDiagnostics` 已提供 `frameSourceDiagnosticValues()`、`frameSourceDiagnosticValue()` 和字段名 helper。
- 实现：`TrackingV3ContractRunnerCli` 改为直接消费 `frameSourceDiagnosticValues(summary.sourceDiagnostics)` 输出，CLI 字段顺序与 `TrackingLogSchema.md` 保持一致。
- 文档同步：`TrackingLogSchema.md` 现在明确 `FrameSourceSummary` 的字段顺序和取值应由 `frameSourceDiagnosticValues()` helper 统一生成，`TrackingV3` 概要设计也改为引用该 helper。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功。
- 验证结果：默认 20 帧与显式 3 帧 CLI smoke 继续输出原有 source 摘要字段，数值保持不变；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 仅剩工作区既有 LF/CRLF 警告。
- 更新 `docs/planning/task_plan.md`：阶段 98 标记为 complete；新增阶段 99，下一步将 source diagnostics helper 接入 runner summary 输出以外的结构化记录入口，为后续 `TrackingMetricsSink` 记录 `FrameSourceSummary` 做准备。
- 2026-05-14：按用户最新风格要求更新根部 `AGENTS.md`，明确 Tracking V3 激进重构不把严格 TDD 当作硬性约束；后续实现以最小可用验证为准，不因固定 red/green 流程拖慢主线。
- 继续执行阶段 99：不再扩展 source diagnostics 命名/小工具，直接把 `FrameSourceSummary` 接入 `TrackingMetricsSink` 的结构化入口；规划技能文档中旧 `.claude` session-catchup 路径不存在，已使用实际 `C:\Users\lenovo\.agents\skills\planning-with-files\skills\planning-with-files-zht\scripts\session-catchup.py` 恢复检查，脚本无额外输出。
- 实现：新增 `TrackingMetricsEvent::FrameSourceSummary` 和 `TrackingFrameSourceSummary`，其中 `values()` 复用 `frameSourceDiagnosticValues()` 的统一字段顺序；`TrackingMetricsSink` 新增 `publishFrameSourceSummary()`；`NullTrackingMetricsSink` 记录 source summary 次数和最后一次 summary，但仍不发默认 info 日志。
- 实现：`TrackingV3ContractRunner` 在成功结束、source failure、非法 frame、空 source 退出时各发布一次 source summary；`TrackingV3ContractRunSummary` 增加 `frameSourceSummaryCount`，CLI 增加 `sourceSummaries=1`，用于确认结构化记录入口已被触发。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功。
- 验证结果：默认 20 帧 CLI smoke 输出 `sourceFrames=20`、`sourceExhausted=1`、`sourceSummaries=1`；显式 3 帧 CLI smoke 输出 `sourceFrames=3`、`sourceExhausted=1`、`sourceSummaries=1`；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 验证结果：新增空序列 contract test 断言通过，`runSequence({})` 仍返回 `InvalidInput`，但会发布一次空 `FrameSourceSummary`，其 `frameSourceSummaryCount=1`。
- 验证结果：`git diff --check` 对本次 C++ 变更文件通过，无空白错误。
- 更新 `docs/planning/task_plan.md`：阶段 99 标记为 complete；新增阶段 100，下一步将 Tracking V3 run/session 级 summary 继续靠近真实入口，梳理 contract runner、facade、SlamSample 之间的最小接入点，不再扩展诊断小工具。
- 继续执行阶段 100：将 run/session 级 summary 从 contract runner 私有拼装推进到 `TrackingFacade` 入口层，避免未来 `SlamSample` 为了拿 summary 直接依赖 runner 或内部组件。
- 实现：新增 `TrackingFacadeSummary` 和 `TrackingFacade::snapshotSummary()`，统一汇总 lifecycle、optimization mode、session frame count、last frame id、history size、scheduler event count、metrics summary count、source summary count 和 publish count。
- 实现：新增 `TrackingFacade::publishFrameSourceSummary()`，`TrackingV3ContractRunner` 不再直接访问 `defaultComponents().metricsSink()` 发布 source summary；runner 的 `snapshotSummary()` 改为从 `facade_.snapshotSummary()` 填充 run counts。
- 验证结果：静态检查确认 `TrackingV3ContractRunner.cpp` 不再直接读取 `facade_.session()` / `facade_.scheduler()` / `facade_.defaultComponents()` 的 summary 计数字段，只保留 facade 入口调用。
- 验证中遇到一次 MSBuild 并行文件锁：同时构建多个 target 时 `ZERO_CHECK.lastbuildstate` 被占用；改为串行构建后通过。后续同一 build tree 下的 CMake/MSBuild 目标应串行执行。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功。
- 验证结果：默认 20 帧 CLI smoke 仍输出 `processedFrames=20`、`sourceSummaries=1`；显式 3 帧 CLI smoke 仍输出 `processedFrames=3`、`sourceSummaries=1`；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 更新 `docs/planning/task_plan.md`：阶段 100 标记为 complete；新增阶段 101，下一步把 source-driven run loop 从 contract runner 抽到可复用 Tracking V3 runtime entry，供 contract runner 和未来 SlamSample 接入共用，仍不挂接旧算法。
- 继续执行阶段 101：新增 `src/TrackingV3/Runtime/SourceDrivenTrackingRuntime.h/.cpp`，把 init/start/source loop/stop/source summary 发布从 `TrackingV3ContractRunner` 抽到可复用 runtime entry。
- 实现：`SourceDrivenTrackingRuntimeSummary` 直接携带 lifecycle 状态、末帧状态、typed `FrameSourceDiagnostics` 和 `TrackingFacadeSummary`；contract runner 只负责把 contract frame spec 转成 `SyntheticSurfaceFrameSource`，再把 runtime summary 转成既有 CLI summary。
- 实现：`TrackingV3ContractRunner.cpp` 不再直接执行 source loop，也不再直接读取 `facade_.session()` / `facade_.scheduler()` / `facade_.defaultComponents()`；runtime 通过 `TrackingFacade::processFrame()`、`publishFrameSourceSummary()` 和 `snapshotSummary()` 完成共享入口。
- 实现：空 `runSequence({})` 现在也经过 source-driven runtime，source 立即 exhausted 后返回 `InvalidInput`，因此 `sourceExhausted=1`；默认 20 帧和显式 3 帧 CLI 输出保持兼容。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码为 0。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 20 帧 CLI smoke 输出 `processedFrames=20`、`sourceFrames=20`、`sourceExhausted=1`、`sourceSummaries=1`、`events=21`。
- 验证结果：显式 3 帧 CLI smoke 输出 `processedFrames=3`、`sourceFrames=3`、`sourceExhausted=1`、`sourceSummaries=1`、`events=4`。
- 验证结果：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`git diff --check` 退出码为 0，仅提示工作区既有 LF/CRLF 转换警告。
- 更新 `docs/planning/task_plan.md`：阶段 101 标记为 complete；新增阶段 102，下一步继续推进 runtime 到真实入口的主线接入准备，未来 SlamSample / scanner replay 应优先调用 `SourceDrivenTrackingRuntime`，不再依赖 contract runner。
- 继续执行阶段 102：在 `SlamSample` 增加 `v3-smoke` / `v3-smoke20` end mode，先于旧 `SlamInterface` 主链路执行；该入口读取真实扫描目录中的 `0.exr / 1.exr / 2.png / 3.png`，构造 `SurfaceFrame`，并直接调用 `SourceDrivenTrackingRuntime`。
- 实现：`SlamSample` 内新增真实帧 smoke source，把 depth / normal / color / mask 挂成 `positions / normals / colors / validity / labels` tensor；source kind 记为 `LegacyPointImage` 边界来源，但不把旧 `PointImage` 或 `RangeImage` 带入 V3 核心。
- 实现：`SourceDrivenTrackingRuntime` 增加可选 `TrackingPipeline&` overload；默认 contract runner 仍走原空 pipeline，`SlamSample v3-smoke20` 走 smoke accept pipeline，把 20 帧记录为 accepted，写入 `InMemoryFrameHistory`、`OptimizationScheduler`、metrics 和 publisher。
- 实现：`SlamSample` 输出 `TrackingV3SmokePointCloud.ply`，日志补 `TRACKING_V3_SMOKE_RUNTIME_SUMMARY` 和 `TRACKING_V3_SMOKE_POINT_CLOUD_SUMMARY`；当前点云明确标注 `poseMode=source-frame-identity`，这是真实数据 ingress/runtime/map-history smoke，不是最终 LK/ICP tracking 融合。
- 验证结果：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 38 ... v3-smoke20 tracking_v3_smoke20_accept 60000` 退出码 0。
- 验证结果：V3 smoke 输出目录 `D:\code\slam-refactor\dist\tracking-v3-smoke20\20260515_000001`，PLY 文件 `TrackingV3SmokePointCloud.ply` 大小 `43,071,548` bytes，`vertices=1,595,233`、`faces=0`、PCA bbox `114.052 x 23.412 x 23.406 mm`；runtime summary 为 `loadedFrames=20 processedFrames=20 sourceFrames=20 sourceExhausted=1 sourceFailures=0 frameStatus=0 frameCompleted=true historySize=20 schedulerEvents=21`。
- 对照探针：旧 `SlamSample finish` 在同样 `0..38` 的 20 帧上可输出 `FinalFusionFront.ply`，但只有 `550,108` bytes、`10,659` vertices、`20,154` faces、PCA bbox `18.576 x 16.589 x 8.578 mm`；说明 20 个起始连续帧本身不是完整牙弓验收口径，不应拿此前完整数据的 `>5 MB / 40 x 40 x 5 mm` 作为这段 20 帧连续 smoke 的硬门槛。
- 回归验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功，`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`TrackingV3ContractRunner.exe` 默认 20 帧仍保持旧空 pipeline 口径，输出 `frameStatus=-8`、`processedFrames=20`、`sourceFrames=20`、`events=21`。
- 最终检查：再次执行 `cmake --build dist/build/x64 --config Release --target SlamSample` 成功；再次构建并运行 `TrackingV3ContractTest` 成功；`git diff --check` 退出码 0，仅剩工作区既有 LF/CRLF 提示。
- 更新 `docs/planning/task_plan.md`：阶段 102 标记为 complete；新增阶段 103，下一步把 smoke accept 替换为真正的最小 pose provider / map backend 组合，让 20 帧经过 V3 pose/map 边界形成连续融合结果。
- 继续执行阶段 103：新增 `PointCloudSurfaceMap`，作为 V3 自有 `SurfaceMap` backend，按 `SurfaceFrame` 的 `positions / normals / colors / validity` tensor 和显式 `frameToMapPose` 积累 map 点云；`LegacyOctreeTsdfBackend` 仍保持 adapter 占位，不触碰旧 `Octree` 内部。
- 扩展 V3 pose 契约：`TrackingDecision`、`MotionPriorCandidate`、`PoseInitializerResult`、`AlignmentRequest/Result`、`TrackingFrameRecord` 均携带 `Eigen::Matrix4f` pose 与 `poseValid`，`HistoryStateCommitStage` 会把 accepted decision 的 pose 写入 V3 history。
- `SlamSample v3-smoke20` 已替换原 `TrackingV3SmokeAcceptPipeline`：现在使用 `TrackingV3SurfaceMapPipeline`，通过 `surface-centroid-translation` 诊断 pose provider 生成最小位姿，再调用 `PointCloudSurfaceMap::integrate()`，最后导出 `TrackingV3PointCloudSurfaceMap.ply`。这一步不再手工拼 `source-frame-identity` 点云，但仍不是 LK/ICP 真 tracking。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功，`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功，默认 runner 仍保持空 pipeline 兼容输出。
- 真实 20 帧运行：工作目录 `D:\code\slam-refactor\dist\tracking-v3-smoke20\20260515_000002`，命令为 `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 38 ... v3-smoke20 tracking_v3_surface_map_smoke20 60000`，退出码 0。
- 真实 20 帧输出：`D:\code\slam-refactor\dist\tracking-v3-smoke20\20260515_000002\TrackingV3PointCloudSurfaceMap.ply`，`43,071,548` bytes，`1,595,233` vertices，`0` faces，PCA bbox `92.431 x 81.330 x 17.086 mm`；日志 summary 为 `processedFrames=20`、`historySize=20`、`schedulerEvents=21`、`mapFrames=20`、`mapVertices=1595233`、`poseMode=surface-centroid-translation`。
- 更新 `docs/planning/task_plan.md`：阶段 103 标记为 complete；新增阶段 104，下一步把 centroid 诊断 pose 替换为真实 tracking pose 链，优先接 LK 诊断候选与 Particle/ICP adapter。
- 继续执行阶段 104：新增 `src/TrackingV3/Pose/SurfacePoseProvider.h` 与 `SequentialSurfacePoseProvider`，把 V3 pose provider 从 `SlamSample` 局部 centroid 诊断逻辑提升为可复用边界；首帧 identity，后续先用 OpenCV `calcOpticalFlowPyrLK` 追踪相邻帧，再用对应 3D 点做刚体 SVD 估计并沿历史 pose 递推。
- 实现：当 LK 3D 对应不足时，新增 ordered 3D rigid fallback，同分辨率有效点按 stride 建立相邻帧 3D 对应并估计刚体；只有该 fallback 也不可用时才退回 centroid。`SlamSample v3-smoke20` 不再持有 `surface-centroid-translation` provider，日志 `poseMode` 改为 `sequential-lk-surface-rigid`，并记录 `poseLk / poseOrdered / poseCentroid / poseFailed / poseLastResidual / poseLastConfidence`。
- 测试：`tests/TrackingV3ContractTest.cpp` 新增合成相邻帧 LK 位姿测试，验证 LK 跟踪 + 3D 刚体估计能恢复已知平移；`CMakeLists.txt` 为 contract targets 增加 `SequentialSurfacePoseProvider.cpp` 和 OpenCV 链接。
- 验证结果：首次构建因缺 `Eigen/LU` 导致 `determinant()` 链接失败，已补 include 后通过；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功，`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功，默认 runner 退出码 0 且仍保持空 pipeline 兼容输出；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 真实 20 帧运行：工作目录 `D:\code\slam-refactor\dist\tracking-v3-smoke20\stage104b`，命令为 `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 38 ... v3-smoke20 tracking_v3_stage104_ordered_pose 60000`，退出码 0。
- 真实 20 帧输出：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage104_final\TrackingV3PointCloudSurfaceMap.ply`，`1,595,233` vertices，`0` faces，PCA bbox `101.716 x 73.651 x 33.953 mm`；runtime summary 为 `processedFrames=20`、`historySize=20`、`schedulerEvents=21`、`mapFrames=20`、`poseMode=sequential-lk-surface-rigid`、`poseLk=9`、`poseOrdered=10`、`poseCentroid=0`、`poseFailed=0`。
- 继续执行阶段 105：新增 `PassThroughPreprocessStage`、`StaticFrameQualityEvaluator`、`SurfaceMapReferenceProvider`、`SequentialMotionPriorEstimator`、`HighestConfidencePoseInitializer`、`PriorPoseFineAligner`、`SurfacePoseValidator`，把 Stage 104 的 sequential pose provider 接入正式 `BasicTrackingPipeline` stage 组合。
- 修改 `BasicTrackingPipeline`：向 `MotionPriorRequest` 传入 `SurfaceFrame*`，向 `AlignmentRequest` 传入 initializer confidence/residual/overlap/correspondence，并在 accepted commit 后通过可选 `SurfaceMap*` 执行 `MapUpdate`。
- 修改 `SlamSample v3-smoke20`：删除 sample-local `TrackingV3SurfaceMapPipeline`，改为组合 `PassThroughPreprocessStage -> StaticFrameQualityEvaluator -> SurfaceMapReferenceProvider -> SequentialMotionPriorEstimator -> HighestConfidencePoseInitializer -> PriorPoseFineAligner -> SurfacePoseValidator -> HistoryStateCommitStage -> PointCloudSurfaceMap`。
- 扩展 `tests/TrackingV3ContractTest.cpp`：验证 `SequentialMotionPriorEstimator` 能从合成相邻帧输出 LK candidate，并验证 concrete `BasicTrackingPipeline` 可以连续接受 2 帧、写 history、触发 scheduler/metrics/publisher、执行 `MapUpdate`。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 runner 退出码 0，仍保持空 pipeline 兼容口径：`processedFrames=20`、`frameStatus=-8`、`sourceFrames=20`、`events=21`。
- 验证记录：旧的 `TrackingV3ContractRunner.exe 3` 参数口径已失效，返回 `Unknown argument: 3`；当前正确显式帧数参数是 `--frames 3`，补跑 `TrackingV3ContractRunner.exe --frames 3` 成功，输出 `processedFrames=3`、`sourceFrames=3`、`events=4`。
- 验证结果：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 真实 20 帧运行：工作目录 `D:\code\slam-refactor\dist\tracking-v3-smoke20\stage105_basic_pipeline`，命令为 `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 38 D:\code\slam-refactor\dist\bin\Release\algPara.json v3-smoke20 tracking_v3_stage105_basic_pipeline 60000`，退出码 0。
- 真实 20 帧输出：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage105_basic_pipeline\TrackingV3PointCloudSurfaceMap.ply`，`43,071,548` bytes，`1,595,233` vertices，`0` faces，PCA bbox `101.716 x 73.651 x 33.953 mm`；日志 summary 为 `processedFrames=20`、`historySize=20`、`schedulerEvents=21`、`mapFrames=20`、`poseMode=sequential-lk-surface-rigid`、`poseLk=9`、`poseOrdered=10`、`poseCentroid=0`、`poseFailed=0`、`poseLastResidual=0.258`、`poseLastConfidence=0.979`。
- 验证结果：`git diff --check` 退出码 0，仅提示工作区既有 LF/CRLF 转换警告。
- 更新 `docs/planning/task_plan.md`：阶段 105 标记为 complete；新增阶段 106，下一步把 `PriorPoseFineAligner` 从 pass-through 边界升级为真正几何精配准。
- 继续执行阶段 106：将 `PriorPoseFineAligner` 从 pass-through 升级为 V3-native CPU 点云 ICP 精修；`AlignmentRequest` 现在携带当前 `SurfaceFrame` 和 `ReferenceResult`，`ReferenceResult` 增加 typed `SurfaceMap*`，`PointCloudSurfaceMap` 暴露只读点/法向访问，避免 fine aligner 只能猜 `void*` 或复制整张 map。
- 实现细节：空 map / 首帧仍作为 bootstrap 透传；map 有参考点时，从当前 `SurfaceFrame.positions` 按有效 mask 抽样，将初值 pose 下的当前点和 `PointCloudSurfaceMap` 参考点做最近邻匹配，按残差分位裁剪后用 SVD 估计刚体 delta，输出 `residual / overlap / correspondenceCount / iterationCount / confidence / stable`。这仍是 CPU point-to-point ICP，尚不是 TSDF/projective/point-to-plane 终局。
- `SlamSample v3-smoke20` 的 runtime summary 已补 `alignFrames / alignBootstrap / alignIcp / alignFailed / alignLastResidual / alignLastOverlap / alignLastCorr / alignLastIter`，默认 info 仍只输出 run 级摘要，不打印逐点或逐迭代明细。
- 测试：`tests/TrackingV3ContractTest.cpp` 增加合成 map-to-frame ICP 精修断言：给第二帧一个偏差初值，`PriorPoseFineAligner` 应把 x 平移拉向已知真值；正式 `BasicTrackingPipeline` contract 断言首帧 bootstrap、第二帧 ICP refined。
- 验证中遇到一次 Eigen 链接错误：`PriorPoseFineAligner.cpp` 使用 `determinant()` 但未包含 `Eigen/LU`，MSVC 链接报 unresolved external；根因与 Stage 104 相同，补 `#include <Eigen/LU>` 后通过。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功。
- 验证结果：`dist\bin\Release\TrackingV3ContractRunner.exe` 默认 20 帧成功，仍保持空 pipeline 兼容口径：`processedFrames=20`、`frameStatus=-8`、`events=21`；`dist\bin\Release\TrackingV3ContractRunner.exe --frames 3` 成功，输出 `processedFrames=3`、`events=4`。
- 验证结果：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 真实 20 帧运行：工作目录 `D:\code\slam-refactor\dist\tracking-v3-smoke20\stage106_icp`，命令为 `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 38 D:\code\slam-refactor\dist\bin\Release\algPara.json v3-smoke20 tracking_v3_stage106_icp 60000`，退出码 0。
- 真实 20 帧输出：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage106_icp\TrackingV3PointCloudSurfaceMap.ply`，`43,071,548` bytes，`1,595,233` vertices，`0` faces，PCA bbox `98.216 x 73.247 x 31.872 mm`；日志 summary 为 `processedFrames=20`、`historySize=20`、`schedulerEvents=21`、`mapFrames=20`、`poseMode=sequential-lk-surface-rigid`、`poseLk=9`、`poseOrdered=10`、`poseCentroid=0`、`poseFailed=0`、`alignFrames=20`、`alignBootstrap=1`、`alignIcp=19`、`alignFailed=0`、`alignLastResidual=0.148`、`alignLastOverlap=0.849`、`alignLastCorr=902`、`alignLastIter=4`。
- 验证结果：`git diff --check` 退出码 0，仅提示工作区既有 LF/CRLF 转换警告。
- 针对用户指出 Stage 106 点云每帧存在大量脏数据，先按 `systematic-debugging` 回查旧链路。确认 Stage 106 ICP 是 V3 自写最小 CPU point-to-point ICP，不是成熟库搬运；脏点根因是 V3 smoke 输入只按 `z>0` 构造 validity，没有执行旧 `SlamInterface::InputFrameMat()` 中的 `PointImage::delete_island(frameIslandRange, frameIslandDist, frameIslandThre)`。
- 复核旧接口后确认 `delete_single_frame_point_teeth()` 目前转入的 `TeethSLAM::delete_single_frame_through_distoIso()` 基本为空，不能作为本次清洗接入口；真正应迁移的是 `PointImage::delete_island` 的有序帧孤岛过滤。
- 继续执行阶段 107：新增 `src/TrackingV3/Preprocess/SurfaceFrameIslandFilter.h/.cpp`，以 V3-native `positions + validity` 实现输入帧孤岛过滤，避免把 `PointImage` / `RangeImage` 带回 V3 核心。
- 修改 `SlamSample v3-smoke20`：从 `algPara.json` 的 `common.frameIslandRange / frameIslandDist / frameIslandThre` 读取清洗参数；构造 `SurfaceFrame` 前先更新 validity mask；run 级 `LogInfo` 新增 `TRACKING_V3_SURFACE_MAP_INPUT_CLEAN_SUMMARY`，输出 raw/filtered/removed/components 统计。
- 修改 `tests/TrackingV3ContractTest.cpp`：增加合成有序帧孤岛过滤断言，验证大连通块保留、小连通块被清除。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 20 帧 runner 输出 `processedFrames=20`，显式 `--frames 3` 输出 `processedFrames=3`。
- 验证中遇到一次 `SlamSample` 编译错误：`#include "json.hpp"` 在 sample target 下找不到；修正为项目已有路径 `#include "Utils/json.hpp"` 后，`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 真实 20 帧运行：工作目录 `D:\code\slam-refactor\dist\tracking-v3-smoke20\stage107_input_clean`，命令为 `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 38 D:\code\slam-refactor\dist\bin\Release\algPara.json v3-smoke20 tracking_v3_stage107_input_clean 60000`，退出码 0。
- 真实 20 帧输出：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage107_input_clean\TrackingV3PointCloudSurfaceMap.ply`，`42,147,095` bytes，`1,560,994` vertices，`0` faces，PCA bbox `20.825 x 16.410 x 15.061 mm`；清洗统计为 `rawValid=1,595,233`、`filteredValid=1,560,994`、`removedPoints=34,239`、`components=474`、`removedComponents=447`。
- 验证结果：`git diff --check` 退出码 0，仅提示工作区既有 LF/CRLF 转换警告。
- 继续执行阶段 108/109：将 `SurfacePoseValidator` 从宽松接受改为几何质量裁决，默认检查 frame quality、alignment stable、confidence、overlap、correspondence、residual 和 ICP pose update，并输出 accepted/rejected/reason summary；第一帧 bootstrap 允许无几何 reference 通过。
- 实现阶段 109：`PointCloudSurfaceMap` 增加有界采样 voxel nearest index，默认全量导出点云不变，但最近邻索引用最多约 60k 个 map 点；`PriorPoseFineAligner` 的 ICP 最近邻查询改为调用 `PointCloudSurfaceMap::findNearest()`，不再线性扫描全 map。
- `SlamSample v3-smoke20` 新增 run 级 `TRACKING_V3_SURFACE_MAP_VALIDATION_SUMMARY` 与 `TRACKING_V3_SURFACE_MAP_INDEX_SUMMARY`，记录 validator 裁决计数、最后一帧几何指标、索引点数、voxel 数、nearest query/hit/candidate 数；默认 info 仍只输出摘要。
- 验证中发现第一版 validator 把 ICP 相对初值修正量的硬阈值设为 `12mm`，真实 20 帧中有 1 帧被 `LargeJump` 拒绝，导致 `historySize=19 / mapFrames=19`。该现象说明“ICP 修正了较差初值”不应被过早当成硬失败；默认阈值已放宽到 `30mm / 0.75rad`，仍保留极端发散裁决。
- 验证中发现第一版 voxel index 把 156 万 map 点全部建索引，`nearestCandidates=11,603,699,263`，反而不符合 Stage 109 加速目标；已改为有界采样索引，最终 `indexedVertices=57,815`、`voxels=738`、`nearestCandidates=941,234,350`、`avgCandidatesPerQuery=18,761.648`，真实 smoke 总运行约 `6.4s`。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功，`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功，默认 20 帧和 `--frames 3` runner 均退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 真实 20 帧运行：工作目录 `D:\code\slam-refactor\dist\tracking-v3-smoke20\stage109_validator_index_sampled`，命令为 `SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 38 D:\code\slam-refactor\dist\bin\Release\algPara.json v3-smoke20 tracking_v3_stage109_validator_index_sampled 60000`，退出码 0。
- 真实 20 帧输出：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage109_validator_index_sampled\TrackingV3PointCloudSurfaceMap.ply`，`42,147,095` bytes，`1,560,994` vertices，`0` faces，PCA bbox `20.919 x 16.280 x 15.021 mm`；runtime summary 为 `processedFrames=20`、`historySize=20`、`mapFrames=20`、`alignIcp=19`、`accepted=20`、`rejected=0`。

## 2026-05-15 Stage 110 V3/旧链路 40 帧对照

- 根据用户反馈，当前 20 帧 V3 点云 PCA bbox 偏小且视觉上缺少扫描移动感，先暂停继续堆 ICP 策略，转为同段 V3 / 旧链路对照排查。
- 复核 `SlamSample` 参数：当前固定 `step=2`，因此 40 帧输入应使用 `startIdx=0, endIdx=78`；`v3-smoke20` 会强制 20 帧，40 帧必须使用 `v3-smoke`。
- 首次运行 `v3-smoke 0..78` 和探针 `v3-smoke 0..38` 均崩溃，退出码 `-1073741819`，而同段 `v3-smoke20 0..38` 成功，说明问题不在 40 帧 ICP 规模，而在 `force20Frames=false` 的加载路径。
- 根因定位：`LoadTrackingV3SmokeFrames()` 在 `maxFrames=0` 时 `reserve(0)`，而 `SurfaceFrame` tensor 是指向 `TrackingV3SmokeFrame` 内部 `cv::Mat` / `validity` / `colorsRgb` 缓冲的非拥有视图；vector 扩容搬移元素后，早期帧 tensor 可能悬空。`v3-smoke20` 因为预留 20 个容量没有暴露该问题。
- 修正：`SlamSample/SlamSample.cpp` 现在按有限 replay 范围预留 `((endIdx-startIdx)/step)+1` 个 frame 容量，避免非 20 帧路径在加载过程中触发已挂载 SurfaceFrame 的元素搬移。
- 验证结果：`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；修正后 `v3-smoke 0..78 step=2` 退出码 0。
- V3 40 帧输出目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage110_compare_v3_0_78_after_reserve_fix`；`TrackingV3PointCloudSurfaceMap.ply` 为 `3,673,987` vertices、`0` faces、PCA bbox `25.487 x 20.203 x 18.837 mm`；runtime summary 为 `processedFrames=40`、`historySize=40`、`mapFrames=40`、`accepted=40`、`rejected=0`、`alignIcp=39`。
- 同段旧链路对照：`SlamSample.exe ... 0 78 ... finish tracking_v3_smoke40_compare_legacy_0_78 60000` 配合 `SLAM_SAMPLE_EXPORT_MESH=1` 退出码 0；输出目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\stage110_compare_legacy_0_78`。
- 旧链路 `FinalFusionFront.ply` 为 `17,144` vertices、`32,044` faces、PCA bbox `28.232 x 23.520 x 13.216 mm`；`ICP_SUMMARY attempted=36 success=29 failure=7 successRate=80.56%`，前 3 帧因初始点数不足被拒绝。
- 对照结论：40 帧同段下 V3 PCA bbox 主平面尺寸与旧链路接近，不是明显被 ICP 压扁到错误尺度；但 V3 当前导出 raw point-map，旧链路导出 TSDF mesh，vertices 数量不能直接要求相同。已把“V3 真实 smoke 默认必须与旧链路同段 vertices/faces/PCA bbox 对照”的规则写入 `AGENTS.md`。
- 回归验证：`v3-smoke20 0..38 step=2` 在 `D:\code\slam-refactor\dist\tracking-v3-smoke40\stage110_regression_v3_smoke20_after_reserve_fix` 退出码 0，仍输出 `1,560,994` vertices、PCA bbox `20.919 x 16.280 x 15.021 mm`。
- 最终检查：`git diff --check` 退出码 0，仅提示当前工作区既有 LF/CRLF 转换警告。
- 更新 `docs/planning/task_plan.md`：阶段 110 标记为 complete；新增阶段 111，下一步继续补 pose path / init-vs-refined 诊断，并评估 point-to-plane / GICP 或成熟库 adapter 替换当前最小 point-to-point ICP。

## 2026-05-15 Stage 111 当前 V3 “千层饼”错误诊断

- 继续按 `systematic-debugging` 口径诊断用户指出的 V3 40 帧点云视觉层状错误；本轮没有先改算法。
- 已确认当前 `task_plan.md` 中 Stage 111 为 complete，Stage 112 为 pending；`progress.md` 此前缺少 Stage 111 收尾记录，因此本节补记诊断证据。
- 40 帧诊断目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage111_pose_diagnostics_identity_0_78`。
- 运行日志显示 `processedFrames=40`、`accepted=40`、`rejected=0`、`alignIcp=39`、`mapFrames=40`、`mapVertices=3,673,987`。
- 点云诊断产物：
  - `TrackingV3IdentityPointCloud.ply`：`3,673,987` vertices、`0` faces、PCA bbox `31.430 x 17.060 x 16.248 mm`。
  - `TrackingV3InitialPosePointCloud.ply`：`3,673,987` vertices、`0` faces、PCA bbox `25.540 x 20.186 x 18.156 mm`。
  - `TrackingV3RefinedPosePointCloud.ply`：`3,673,987` vertices、`0` faces、PCA bbox `25.487 x 20.203 x 18.837 mm`。
  - `TrackingV3PointCloudSurfaceMap.ply`：`3,673,987` vertices、`0` faces、PCA bbox `25.487 x 20.203 x 18.837 mm`。
- 位姿路径不是静止不动：initial path PCA bbox `72.501 x 36.541 x 17.186 mm`、累计平移 `267.224 mm`、首尾平移 `45.526 mm`；refined path PCA bbox `73.693 x 40.104 x 19.160 mm`、累计平移 `251.292 mm`、首尾平移 `45.990 mm`。
- `TrackingV3PoseDiagnostics.csv` 统计：40 行，`initialStepAvg=6.681mm`、`initialStepMax=33.334mm`、`refinedStepAvg=6.282mm`、`refinedStepMax=40.518mm`、`initToRefinedAvg=6.354mm`、`initToRefinedMax=14.091mm`、`residualAvg=0.184`、`overlapAvg=0.848`。
- 代码路径复核：`SlamSample v3-smoke` 当前只实例化 `PointCloudSurfaceMap`，`BasicTrackingPipeline` 在 accepted commit 后调用 `SurfaceMap::integrate()`；`PointCloudSurfaceMap::integrate()` 对每个有效点执行 pose transform 后直接 `push_back` 到 `vertices_ / colors_ / normals_`。
- `LegacyOctreeTsdfBackend` 当前仍返回 `NotImplemented`，没有接入旧 `FusionTsdf<LeafTSDFTeeth>` / `Octree<LeafTSDFTeeth>`；V3 的 `MapUpdate` 因此没有任何 TSDF 体素权重融合、去重、遮挡一致性、raycast delete 或 marching cubes surface extraction。
- 旧链路对照路径则会调用 `FusionTsdf::fusion_one_frame_speckle_parallel_teeth()` 写入 `Octree<LeafTSDFTeeth>`，并通过 `RealtimeMarchingCubes::GetShowDataFullOctreeMesh()` 导出 mesh；这和 V3 当前 raw point-map 是不同类别的输出。
- 当前根因判断：V3 “千层饼”不是一个可以靠 PCA bbox 或继续微调 point-to-point ICP 解释过去的问题；它是 map backend 仍停留在 raw point accumulation，尚未进入真实融合 backend 的结构性缺口。
- 下一步 Stage 112 应优先实现真实融合修正：把 `MapUpdate` 从 `PointCloudSurfaceMap` raw 点累积推进到可替换融合 backend。优先级高于继续堆 ICP 阈值或小诊断工具。

## 2026-05-15 Stage 112 pose sanity guard

- 根据用户纠正，重新解释 Stage 111：`refined path PCA 73.693 x 40.104 x 19.160mm` 和累计平移 `251.292mm` 对 40 帧两颗牙段来说明显过大，不能作为“tracking 有移动”的正向证据。
- 已复查概要设计：Stage 112 不能只接 fusion backend；必须先避免错误 pose 被写入 fusion，否则 TSDF 会把错误路径固化。
- 修改 `src/TrackingV3/Pose/SequentialSurfacePoseProvider.h/.cpp`：默认禁用同像素 ordered 3D fallback；增加相邻帧 motion prior 上限 `8mm / 0.35rad`；LK 失败时改用 bounded constant-velocity fallback，不再让 `SurfaceCorrespondence` 大跳直接进入 ICP。
- 修改 `SlamSample/SlamSample.cpp`：`TRACKING_V3_SURFACE_MAP_RUNTIME_SUMMARY` 增加 `poseConstantVelocity / poseRejectedMotion / alignInitialFallback / alignLargeUpdateReject` 摘要字段。
- 修改 `tests/TrackingV3ContractTest.cpp`：新增无纹理大位移场景，验证默认不接受 ordered fallback，而是回到 `ConstantVelocity`；新增 ICP 大修正保护的 contract 断言。
- 第一轮验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`TrackingV3ContractTest.exe` 成功；`TrackingV3ContractRunner.exe --frames 3` 成功。
- 第一次尝试运行 40 帧 smoke 时，工具先切换到尚未创建的 `stage112_pose_guard_0_78` 工作目录，报 `目录名称无效`，未进入程序。随后单独创建目录后重跑。
- 第一轮 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage112_pose_guard_0_78`。结果：`poseOrdered=0`、`poseConstantVelocity=14`，initial path 降为 `36.398 x 24.447 x 4.834mm`、累计 `95.555mm`、最大步长 `7.864mm`。
- 第一轮同时暴露第二问题：raw point-map ICP 把 refined path 拉到 `119.522 x 76.136 x 19.060mm`、累计 `503.815mm`，validator 因 `largeJump=21` 拒绝 22 帧，最终 `historySize=18 / mapFrames=18`。
- 修改 `src/TrackingV3/Align/PriorPoseFineAligner.h/.cpp`：在 ICP 前评估 initial pose 的几何支持；如果 ICP 相对 initial 的修正超过 `8mm / 0.35rad` 且 initial pose 有足够对应点，则回退接受 initial pose，避免 raw point-map ICP 大跳覆盖 prior。
- 第二轮验证中，新增 contract test 初版使用 `initialPose=1.2mm`，实际 ICP 修正未必超过 `0.1mm` 阈值，导致断言过强失败；已改成 `initialPose=0mm` 的明确大修正场景。
- 第二轮验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`TrackingV3ContractTest.exe` 成功；`TrackingV3ContractRunner.exe --frames 3` 成功。
- 第二轮 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage112_pose_icp_guard_0_78`。结果：`processedFrames=40`、`accepted=40`、`rejected=0`、`mapFrames=40`、`poseLk=25`、`poseOrdered=0`、`poseConstantVelocity=14`、`alignInitialFallback=7`、`alignLargeUpdateReject=7`。
- 第二轮 pose path：initial `36.398 x 24.447 x 4.834mm` / cumulative `95.555mm`；refined `37.761 x 24.094 x 6.614mm` / cumulative `100.251mm` / max step `7.642mm`；`avgUpdateTranslation=2.359mm`、`maxUpdateTranslation=7.716mm`。
- 第二轮 point-map 输出：`TrackingV3PointCloudSurfaceMap.ply` 为 `3,673,987` vertices、`0` faces、PCA bbox `29.335 x 23.543 x 17.105mm`。这已经接近旧链路同段 `FinalFusionFront.ply` 的 `28.232 x 23.520 x 13.216mm` 尺度，但仍是 raw 点云，不是 TSDF mesh 融合结果。
- 20 帧回归 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke20\stage112_pose_icp_guard_regression`。结果：`processedFrames=20`、`accepted=20`、`rejected=0`、`poseLk=11`、`poseOrdered=0`、`poseConstantVelocity=8`、`alignInitialFallback=4`、`largeJump=0`；point-map PCA bbox `20.067 x 17.981 x 17.168mm`。
- `git diff --check` 退出码 0，仅有当前工作区既有 LF/CRLF 转换 warning。

## 2026-05-15 Stage 112 Legacy Octree TSDF adapter

- 用户允许“如果重新设计结构麻烦，可以先接入旧的 Octree”，因此本轮直接把 `LegacyOctreeTsdfBackend` 接到 V3 的 `SurfaceMap` 后端边界，不再继续把 V3 map update 解释成 raw point-map 已经足够。
- `LegacyOctreeTsdfBackend` 当前实现已从 `NotImplemented` 占位变成真实 adapter：内部持有旧 `Volume` / `FusionTsdf<LeafTSDFTeeth>` / `RealtimeMarchingCubes<LeafTSDFTeeth>`，将 `SurfaceFrame.positions / normals / validity / colors / labels` 打包回 `PointImage`，并调用 `fusion_one_frame_speckle_parallel_teeth()` 做 TSDF 融合，随后用 `GetShowDataFullOctreeMesh()` 提取 mesh。
- 为避免旧类型污染 V3 核心，`TrackingFusionSurfaceMap` 只在 adapter 层组合 `PointCloudSurfaceMap` 和 `LegacyOctreeTsdfBackend`：前者继续提供 reference / point-map，后者负责 TSDF 融合和 mesh 提取。
- `CMakeLists.txt` 已给 `TrackingV3ContractTest` / `TrackingV3ContractRunner` 补上 `OpenMeshCore` / `OpenMeshTools`、`spdlog/include` 和 `_USE_MATH_DEFINES`，否则旧 `RealtimeMarchingCubes.h` 无法在新 target 下编译。
- `tests/TrackingV3ContractTest.cpp` 已更新：旧 `LegacyOctreeTsdfBackend` 在缺少 normals 时返回 `InvalidInput`；带有 positions / normals / validity 的合成有序帧可以成功 `integrate()`，并且 `extractMesh()` 可调用。
- 验证结果：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；`dist\\bin\\Release\\TrackingV3ContractTest.exe` 退出码 0；`dist\\bin\\Release\\TrackingV3ContractRunner.exe --frames 3` 退出码 0。
- 真实 40 帧 V3 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage112_legacy_octree_0_78`。运行结果为 `processedFrames=40`、`accepted=40`、`mapFrames=40`、`poseLk=25`、`poseOrdered=0`、`poseConstantVelocity=14`、`alignInitialFallback=7`、`alignLargeUpdateReject=7`。
- V3 产物：`TrackingV3PointCloudSurfaceMap.ply` 为 `3,673,987` vertices、`0` faces、PCA bbox `29.335 x 23.543 x 17.105mm`；`TrackingV3OctreeTsdfFusionMesh.ply` 为 `62,017` vertices、`114,260` faces、PCA bbox `29.167 x 22.320 x 16.091mm`。
- 旧链路同段对照目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage112_legacy_octree_compare_legacy_0_78`。`FinalFusionFront.ply` 为 `17,703` vertices、`33,237` faces、PCA bbox `28.847 x 23.009 x 13.212mm`，`ICP_SUMMARY attempted=36 success=34 failure=2 successRate=94.44%`。
- 当前判断：旧 Octree TSDF backend 已经可以作为 V3 第一版真实融合后端使用，但 mesh 面数明显高于旧链路，说明 V3 仍需要后续收敛 mesh extraction / pose / fusion 参数，而不是继续把 raw point-map 当作最终融合结果。
- `git diff --check` 尚未重新执行；本轮下次收口前需要再跑一次。

## 2026-05-15 Stage 113/114 TSDF 验收与融合准入

- 按要求重新加载并使用 `superpowers`、`planning-with-files-zht`、`cpp-pro`，重新读取 `AGENTS.md` 和所有必读规划文件；`git status --short` 显示工作区已有多处 Tracking V3 改动与未跟踪文件，本轮继续在这些 V3 文件上增量实现，不回退用户/前序改动。
- Stage 113 只读诊断确认：Stage 112 V3 TSDF mesh `62,017` vertices / `114,260` faces / PCA `29.167 x 22.320 x 16.091mm`，legacy `17,703` / `33,237` / `28.847 x 23.009 x 13.212mm`；edge 尺寸接近但 V3 area 和厚度明显更高，不能解释为单纯分辨率差异。
- 修改文件：`FrameQualityTypes.h` / `StaticFrameQualityEvaluator.cpp` 增加 valid/total point count；`SurfaceMapTypes.h` 增加 map integration metrics；新增 `FusionEligibilityPolicy.h/.cpp`；`TrackingFusionSurfaceMap` 改为 reference map 全量更新、fusion map 按 eligibility 更新；`BasicTrackingPipeline` 将 frame quality / align metrics 传入 map update；`SlamSample` 增加 `TRACKING_V3_FUSION_ELIGIBILITY_SUMMARY`；`CMakeLists.txt` 和 contract test 同步。
- `FusionEligibilityPolicy` 默认规则：低于 `50,000` 点的帧不进 TSDF；首个 eligible frame 可 bootstrap；之后默认跳过 initial-only alignment frame；保留 overlap/corr/residual/pose-update 门槛；默认关闭“到上个已融合 pose 的步长门控”，避免跳帧后累计误杀。
- 第一轮真实 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage114_fusion_eligibility_0_78`。该轮因为默认 `maxStepFromLastFusion=5mm`，只融合 `6/40`，TSDF mesh PCA `14.717 x 13.352 x 6.946mm`，判断为门控过激并修正。
- 修正后真实 V3 40 帧目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage114b_fusion_eligibility_no_step_gate_0_78`。运行退出码 0，`processedFrames=40`、`accepted=40`、`pointMapFrames=40`、`fusion eligible=31`、`skipped=9`、`insufficientPoints=4`、`initialOnly=5`。
- 修正后 V3 TSDF mesh：`TrackingV3OctreeTsdfFusionMesh.ply` 为 `48,384` vertices、`89,364` faces、PCA bbox `29.117 x 22.594 x 12.164mm`；raw point-map 仍为 `3,673,987` vertices，PCA bbox `29.335 x 23.543 x 17.105mm`。
- Fresh legacy 对照目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage114_compare_legacy_0_78`。`FinalFusionFront.ply` 为 `17,400` vertices、`32,671` faces、PCA bbox `28.762 x 23.141 x 13.188mm`，`ICP_SUMMARY attempted=37 success=32 failure=5 successRate=86.49%`。
- PLY 面片只读统计：V3 area `1166.276`，legacy area `443.988`；edge P50/P90/P99 基本一致，说明 V3 面片尺度没有变细，仍然有重复 surface 或厚度问题。
- 验证已执行：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 成功；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 runner 和 `--frames 3` 均退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；V3/legacy 40 帧 smoke 均退出码 0。

## 2026-05-16 Stage 115 Legacy fusion cleanup adapter

- 按要求重新加载并使用 `superpowers`、`planning-with-files-zht`、`cpp-pro`、`systematic-debugging`，重新读取 `AGENTS.md` 和必读规划文件；`git status --short` 显示工作区已有前序 Tracking V3 改动和未跟踪文件，本轮继续增量实现，不回退前序改动。
- 复核旧链路：`TeethSLAM::fusion()` 在进入 TSDF 前先执行 `deletePointsOfOutDepth()`，再复制 `PointImage` 并调用 `find_points_of_inconsistent_depth()`；旧 `_rawDataQueue` 默认 `9` 帧，`_corrDisThr=3`，`_deleteDisThread=track.disUniform`，当前 `algPara.json` 为 `0.3`。
- 修改 `src/TrackingV3/Map/LegacyOctreeTsdfBackend.h/.cpp`：在 adapter 内增加旧 `viewBox` 深度范围过滤和帧间 inconsistent-depth 队列清理；旧 `RawDataQueue` / `PointImage` 仍只在 adapter 内出现，不进入 V3 `SurfaceFrame` 核心契约。
- 修改 `SlamSample/SlamSample.cpp`：从 JSON 读取 `fusion.viewBox`、`track.disUniform` 和可选 consistency 参数，并在 `TRACKING_V3_LEGACY_OCTREE_TSDF_SUMMARY` 输出 `depthRangeRejected / consistencyQueued / consistencyReady / consistencyVotes / consistencyRemoved`。
- 修改 `tests/TrackingV3ContractTest.cpp`：新增合成双帧突起点场景，验证 consistency queue ready 后会产生 vote 并删除点。
- 修改 `CMakeLists.txt`：`TrackingV3ContractTest` / `TrackingV3ContractRunner` 独立源列表补入 `src/IO/RawDataQueue.cpp` 与 include path，修复新增 adapter 内部旧队列依赖的链接错误。
- 验证中遇到一次链接错误：`RawDataQueue::RawDataQueue()` / `RawDataQueue::ini()` unresolved。根因是 contract target 独立编译未包含 `RawDataQueue.cpp`；补 CMake 后解决。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；默认 runner 和 `--frames 3` 均退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 真实 V3 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage115_consistency_filter_0_78`，命令为 `SlamSample.exe ... 0 78 ... v3-smoke tracking_v3_stage115_consistency_filter_0_78 60000`，退出码 0。
- V3 结果：`processedFrames=40`、`accepted=40`、`fusion eligible=31`、`depthRangeRejected=1,135,657`、`consistencyQueued=31`、`consistencyReady=23`、`consistencyVotes=0`、`consistencyRemoved=0`；`TrackingV3OctreeTsdfFusionMesh.ply` 为 `36,392` vertices、`66,614` faces、PCA `28.412 x 19.090 x 12.454mm`。
- 同段旧链路 fresh compare 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage115_compare_legacy_0_78`；`FinalFusionFront.ply` 为 `17,795` vertices、`33,369` faces、PCA `28.899 x 23.161 x 13.252mm`，`ICP_SUMMARY attempted=36 success=34 failure=2 successRate=94.44%`。
- 面片只读统计：V3 area `871.071`、edge P50/P90/P99 `0.206 / 0.285 / 0.316mm`；legacy area `453.587`、edge P50/P90/P99 `0.205 / 0.286 / 0.315mm`。Stage 115 相比 Stage 114 的 area `1166.276` 有改善，但仍约为 legacy 的 `1.92x`，连续融合验收仍未通过。

## 2026-05-16 Stage 116 fusion admission / reference 診斷

- 重新加载并使用 `superpowers`、`planning-with-files-zht`、`cpp-pro`、`systematic-debugging`、`verification-before-completion`；重新读取 `AGENTS.md` 和必读规划文件，执行 `git status --short`，工作区仍为前序 V3 大改动的 dirty 状态。
- 修改 `FusionEligibilityPolicy`：summary 中记录 eligible / skipped frame ids，用于 run-level frameset 摘要，不输出逐帧 info 刷屏。
- 修改 `LegacyOctreeTsdfBackend`：在 adapter 内调用旧 `FusionTsdf::get_space_contribution()` 作为诊断，记录 checks / total / avg / min / max / below-threshold；旧 `PointImage` 仍只在 adapter 内出现。
- 修改 `SlamSample`：新增 `TRACKING_V3_FUSION_FRAMESET_SUMMARY`，并扩展 `TRACKING_V3_LEGACY_OCTREE_TSDF_SUMMARY` 的 space contribution 字段。
- 修改 `tests/TrackingV3ContractTest.cpp`：断言 legacy Octree TSDF adapter 至少记录一次 space contribution 诊断。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0。
- 第一次尝试 Stage 116 V3 smoke 时，把尚未创建的输出目录直接作为 `workdir` 导致 `目录名称无效`；程序未启动。随后改为先创建目录并 `Push-Location` 后执行。
- Stage 116 V3 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage116_space_contribution_0_78`，运行退出码 0。
- V3 结果：`eligibleFrames=4;6-10;12-16;18-31;35-40`、`skippedFrames=1-3;5;11;17;32-34`、`spaceContributionChecks=31`、`spaceContributionTotal=325843`、`spaceContributionAvg=10511.065`、`spaceContributionMin=0`、`spaceContributionMax=85981`、`spaceContributionBelowThreshold=11/31`。
- V3 mesh：`TrackingV3OctreeTsdfFusionMesh.ply` 为 `36,394` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.453mm` / area `871.071` / edge P50/P90/P99 `0.206 / 0.285 / 0.316mm`。
- 同段 fresh legacy compare 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage116_compare_legacy_0_78`，运行退出码 0；`FinalFusionFront.ply` 为 `17,784` vertices / `33,342` faces / PCA `28.884 x 23.171 x 13.258mm` / area `453.358` / edge P50/P90/P99 `0.205 / 0.286 / 0.314mm`。
- 旧链路成功 ICP 累计 `globalStepT=52.515mm`、最大成功步长 `3.817mm`；V3 refined path 累计 `100.251mm`、最大步长 `7.642mm`，eligible frame 序列累计约 `88.634mm`、最大跨 eligible 步长 `12.573mm`。
- 结论：Stage 116 确认剩余厚面不是 `isRayCastDelete` 默认缺失，也不是 V3 融合帧更多造成；主要差异转向 V3 当前 raw point-map reference + 最小 point-to-point ICP 仍让 pose path 偏长。`task_plan.md` 已将 Stage 116 标记 complete，并新增 Stage 117：实现可替换 map-to-frame reference / point-to-plane 或 GICP 候选。

## 2026-05-16 Stage 117/118 map-to-frame reference 候选

- 本轮继续使用 `superpowers`、`planning-with-files-zht`、`executing-plans`、`systematic-debugging`；重新读取 `AGENTS.md` 和所有必读规划文件，`git status --short` 显示工作区仍为前序 V3 大改动状态，本轮只增量修改 V3 reference/aligner 主线和规划文件。
- 先同步 Stage 117 事实：`SurfaceCorrespondenceMap` 已作为 fine aligner 的 map-to-frame correspondence 边界，`PointCloudSurfaceMap` 实现该接口；`BasicTrackingPipeline` / `SurfaceMapReferenceProvider` 默认请求 `ProjectiveMapAssociation`，不把 raycast 作为默认 reference。
- Stage 117 point-to-plane 结果：强制 point-to-plane 的 40 帧 smoke 出现 regression；保守候选版恢复到 Stage 116 行为，`alignPointToPlaneCandidate=39`、`alignPointToPlane=0`、`alignPointToPointFallback=39`，说明当前 point-to-plane 只能保留为候选，不能默认启用。
- 本轮修改 `PointCloudSurfaceMap.h/.cpp`：新增 `replaceWithSnapshot()`，用于把 TSDF mesh snapshot 转成可查询的 map-to-frame correspondence cache。
- 本轮修改 `TrackingFusionSurfaceMap.h/.cpp`：新增 TSDF mesh reference cache、`TrackingFusionReferenceSummary`、`setMeshPatchReferenceEnabled()`；默认 `meshPatchReferenceEnabled=false`，即 mesh patch 只构建和记录候选，不参与 alignment，避免未验证算法改变主链路。
- 本轮修改 `SlamSample/SlamSample.cpp`：新增 `TRACKING_V3_REFERENCE_SUMMARY`，记录 `requested / meshPatch / pointMapFallback / meshRefresh / lastMesh*`，不输出逐帧 reference 明细。
- 本轮修改 `tests/TrackingV3ContractTest.cpp`：新增 contract 断言，覆盖 `PointCloudSurfaceMap::replaceWithSnapshot()` 和 `TrackingFusionSurfaceMap` 的 mesh patch reference 开关；默认未开启时仍回落 point-map，显式开启后返回 `ReferenceSource::MeshPatch`。
- 失败尝试 1：`stage118_mesh_reference_0_78` 将 mesh patch 作为默认 reference，首个 TSDF mesh 只有 1 个融合帧，结果 `accepted=33`、`fusion eligible=1`、TSDF PCA `12.176 x 8.646 x 4.676mm`，判定为明显回归。
- 失败尝试 2：`stage118b_mesh_reference_min4_0_78` 增加最少 4 个融合帧门槛，仍只有 `fusion eligible=7`、TSDF PCA `14.670 x 13.367 x 7.046mm`，仍回归。
- 失败尝试 3：`stage118c_mesh_reference_refresh1_0_78` 改为每次融合后刷新 mesh cache，tracking `accepted=40`，但 `fusion eligible=10`、TSDF PCA `15.817 x 14.523 x 8.558mm`，仍不能默认。
- 最终策略：mesh patch reference 默认诊断候选，不参与 alignment。`stage118d_mesh_reference_diagnostic_0_78` 退出码 0，`accepted=40`、`fusion eligible=31`、`eligibleFrames=4;6-10;12-16;18-31;35-40`，与 Stage 116 帧集一致；`TRACKING_V3_REFERENCE_SUMMARY requested=40 meshPatch=0 pointMapFallback=40 meshRefresh=27 lastMeshFrames=30 lastMeshVertices=36130 lastMeshFaces=66116`。
- Stage 118d V3 TSDF mesh：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage118d_mesh_reference_diagnostic_0_78\TrackingV3OctreeTsdfFusionMesh.ply`，`36,384` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.454mm`。
- 同段 legacy fresh compare 带 mesh export：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage118_compare_legacy_mesh_0_78\FinalFusionFront.ply`，`17,579` vertices / `32,954` faces / PCA `28.764 x 23.167 x 13.200mm`；`ICP_SUMMARY attempted=36 success=30 failure=6 successRate=83.33%`。该轮 legacy 随机性比 Stage 116 差，但几何口径仍显示 V3 纵向/厚度和 faces 约 2x 的问题未解决。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest`、`dist\bin\Release\TrackingV3ContractTest.exe`、`cmake --build dist/build/x64 --config Release --target SlamSample`、V3/legacy 同段 40 帧 smoke 均退出码 0。
- `git diff --check` 退出码 0；只出现当前工作区既有 LF/CRLF warning。
- `task_plan.md` 已将 Stage 117 标为 complete，并新增 Stage 118 pending：接入真正能改善连续融合的 PCL/GICP 或稳健 projective / mesh patch ICP adapter，必须通过 V3-vs-legacy 非回归门槛后才能默认启用。
- 继续推进 Stage 118：本轮准备把 `D:\code\ThirdPartyLibraries\PCL 1.14.1` 接入 CMake，并新增 `SurfacePointSetMap` 边界，让 `PriorPoseFineAligner` 可以评估 PCL `GeneralizedIterativeClosestPoint` 候选。该候选只在 residual 明显优于当前内部 ICP 时采用，否则回退；目标是成熟库 adapter 先进入诊断闭环，不把未验证结果强行默认化。
- 已修改 `CMakeLists.txt`、`PointCloudSurfaceMap`、`PriorPoseFineAligner`、`SlamSample`、`TrackingLogSchema.md` 和 contract test：新增 `alignPclGicpCandidate / alignPclGicp / alignPclGicpFallback / alignPclGicpFailed` 摘要字段，并保持 `PointImage` / `RangeImage` 仍只在 adapter/backend 边界。
- 第一次运行 `TrackingV3ContractTest.exe` 退出码 `-1073741515`，根因为独立 contract test/runner 没有复制 PCL/FLANN/Qhull 运行时 DLL；已在 CMake 中对 `TrackingV3ContractTest` / `TrackingV3ContractRunner` 调用 `copy_slam_runtime_dlls()` 修复。
- 验证通过：`cmake -B dist/build/x64 -S . -DCMAKE_BUILD_TYPE=Release` 成功找到 PCL 1.14.1；`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- 反证 smoke：`stage118e_pcl_gicp_candidate_0_78` 允许 PCL/GICP 自动采用，运行退出码 0，但 `alignPclGicp=36/39`、refined path 累计 `117.706mm`、fusion eligible `29/40`、TSDF `39,100` vertices / `71,628` faces / PCA `29.798 x 17.317 x 14.842mm`，比 Stage 118d 更差。
- 修正策略：`PriorPoseFineAlignerOptions::enablePclGicp` 默认关闭；`SlamSample v3-smoke` 显式打开诊断评估但保持 `adoptPclGicp=false`，成熟库候选只记录、回退，不默认参与主位姿。
- 修正后 V3 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage118f_pcl_gicp_diagnostic_0_78`，退出码 0；`alignPclGicpCandidate=39`、`alignPclGicp=0`、`alignPclGicpFallback=39`、`accepted=40`、`fusion eligible=31`、TSDF `36,384` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.454mm`。
- 同段 legacy compare 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage118f_compare_legacy_0_78`，退出码 0；`FinalFusionFront.ply` 为 `16,803` vertices / `31,551` faces / PCA `28.792 x 22.018 x 13.205mm`，`ICP_SUMMARY successRate=83.78%`。
- 额外验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；`dist\bin\Release\TrackingV3ContractRunner.exe --frames 3` 退出码 0。
- 继续推进 Stage 118：本轮修改 `AlignmentTypes.h`、`PriorPoseFineAligner.h/.cpp`、`SlamSample.cpp`、`TrackingLogSchema.md` 和 contract test，把 PCL/GICP 从 residual-only 选择升级为带 frame-level 候选对比和保守 adoption gate 的诊断候选。新增逐帧 CSV 字段：internal ICP residual/overlap/corr/update、PCL/GICP residual/overlap/corr/update、residual ratio、extra update 和 `pclGicpDecision`。
- 新的 `adoptPclGicp=true` gate 不再只看 residual：还要求 PCL/GICP 相对 initial 的 pose update 不越界、相对内部 ICP 的 update 增长不越界，且 overlap / correspondence 不回归。`SlamSample v3-smoke` 仍保持 `adoptPclGicp=false`，所以默认主链路只诊断不采用。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 成功；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 成功。
- Stage 118g V3 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage118g_pcl_gicp_gate_diagnostic_0_78`，退出码 0；`alignPclGicpCandidate=39`、`alignPclGicp=0`、`alignPclGicpFallback=39`、`alignPclGicpRejectDisabled=39`，pose path 仍为 refined cumulative `100.251mm`、max step `7.642mm`；TSDF 为 `36,392` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.453mm`。
- 同段 fresh legacy compare 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage118g_compare_legacy_0_78`，退出码 0；`FinalFusionFront.ply` 为 `17,418` vertices / `32,725` faces / PCA `28.813 x 23.087 x 13.213mm`，`ICP_SUMMARY successRate=86.11%`。V3 faces 仍约 2x、PCA Y 仍偏窄，Stage 118 尚未完成连续融合验收。
- 额外验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractRunner` 成功；`dist\bin\Release\TrackingV3ContractRunner.exe --frames 3` 退出码 0。

## 2026-05-16 Stage 119 架构回正检查点

- 本轮按要求重新确认并使用 `superpowers:using-superpowers`、`superpowers:systematic-debugging` 和 `planning-with-files-zht`；重新读取 `AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、激进重构计划、概要设计和架构评审报告，并检查 `git status --short`。
- 只读复核当前 V3 主链路：`BasicTrackingPipeline`、`ReferenceTypes`、`SurfaceMapReferenceProvider`、`SequentialMotionPriorEstimator`、`TrackingFusionSurfaceMap`、`PriorPoseFineAligner` 和 Stage 118 规划记录。
- 判断结果：总体设计没有被推翻，pipeline / SurfaceFrame / SurfaceMap / CUDA 占位 / status adapter / ReLOC adapter / scheduler 边界仍符合第一阶段方向；但 Stage 118 的实施顺序已经偏向 registration 候选堆叠，缺少先把 reference request 与 predicted pose / last accepted pose / prior context 打通的步骤。
- 已将 `findings.md` 追加“架构回看”结论，并把 `task_plan.md` 中 Stage 118 从 `pending` 调整为 `deferred`，新增 Stage 119：先做 reference-grounding 回正，再继续默认启用任何 GICP/mesh/projective 候选。
- 本轮未修改 C++ 代码，下一步代码改动前应先列文件清单；建议优先修改 `ReferenceTypes.h`、`SurfaceMapTypes.h`、`BasicTrackingPipeline.cpp`、`SurfaceMapReferenceProvider.cpp`、`TrackingFusionSurfaceMap.*` 及对应 contract test，把 predicted pose / last accepted pose / prior context 纳入 reference 请求链路。
- Stage 119 第一轮代码改动文件：`src/TrackingV3/Reference/ReferenceTypes.h`、`src/TrackingV3/Map/SurfaceMapTypes.h`、`src/TrackingV3/Reference/SurfaceMapReferenceProvider.cpp`、`src/TrackingV3/Pipeline/BasicTrackingPipeline.h/.cpp`、`tests/TrackingV3ContractTest.cpp`。
- 代码改动内容：`ReferenceRequest` / `SurfaceMapReferenceRequest` 增加 predicted pose、last accepted pose、prior source/confidence 和 guide context；`BasicTrackingPipeline` 改为先估计 motion prior，再用最佳 prior 构造 reference request；accepted commit 后保存 last accepted pose，供下一帧 reference 使用。
- contract test 新增 `CapturingReferenceSurfaceMap` 和 accepting pipeline 断言，覆盖 provider 字段转发、首帧 predicted pose、第二次 process 的 last accepted pose 传递。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0；`dist\bin\Release\TrackingV3ContractRunner.exe --frames 3` 退出码 0。
- Stage 119 已收口为接口和 pipeline 语义回正。它没有改变 ICP/GICP 默认采用策略，也没有宣称连续融合已通过；Stage 120 应让 reference provider 真正消费 predicted pose / last accepted pose，raw point-map 只作为 bootstrap/fallback。

## 2026-05-16 Stage 120 pose-aware reference 第一小步

- 准备修改文件：`src/TrackingV3/Map/PointCloudSurfaceMap.cpp`、`tests/TrackingV3ContractTest.cpp`，并同步规划文件。范围限定为 point-map reference quality 消费 predicted pose，不新增或默认启用任何 registration 候选。
- `PointCloudSurfaceMap::buildReference()` 已在 `SurfaceMapReferenceRequest` 包含 `frame + predictedPose` 时采样当前帧点，按 predicted pose 转到 map 坐标，并用现有 nearest index 统计 pose-aware `validCount / overlap`；没有 pose/frame 时仍使用旧 fallback 口径。
- contract test 新增：正确 predicted pose 时 point-map reference quality `validCount=1 / overlap=1.0`；明显错误 predicted pose 时 `validCount=0 / overlap=0.0`。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 真实 40 帧 V3 smoke：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage120_pose_aware_pointmap_reference_0_78`，退出码 0。结果为 `processedFrames=40`、`accepted=40`、`fusion eligible=31`、refined path cumulative `100.251mm`、TSDF mesh `36,394` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.453mm`。
- 结论：pose-aware point-map quality 没有造成回退，但也没有改善连续融合。Stage 120 仍在进行中，下一步应让真正的 projective / TSDF / mesh reference provider 消费 `predictedPose` / `lastAcceptedPose`，raw point-map 继续降级为 bootstrap/fallback。

## 2026-05-16 Stage 120 TSDF/mesh reference candidate gate

- 本轮继续使用 `superpowers`、`planning-with-files-zht` 和 `cpp-pro`；按要求重读 `AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、激进重构计划、概要设计和架构评审报告，并检查 `git status --short`。
- 准备修改文件：`src/TrackingV3/Map/TrackingFusionSurfaceMap.h/.cpp`、`SlamSample/SlamSample.cpp`、`tests/TrackingV3ContractTest.cpp`、`docs/planning/TrackingLogSchema.md` 和规划文件。范围限定为 reference selection / quality gate，不新增 ICP/GICP 候选，不触碰 ReLOC 内部。
- `TrackingFusionSurfaceMap` 新增 `TrackingFusionReferenceOptions` 和 candidate summary 字段：`meshCandidate`、`meshAdoptionDisabled`、`meshRejectMissingPose`、`meshRejectQuality`、`meshRejectPointMapBetter`、last mesh / point-map reference quality。
- mesh reference 现在要求 `frame + predictedPose`，并用 mesh point-map cache 的 pose-aware `buildReference()` 计算质量；质量不足或明显弱于 point-map 时回落 point-map。
- 真实 smoke 反证了直接默认 adoption：宽松门槛时 `meshPatch=24`、`fusion eligible=20`；收紧到 `0.80 / 0.10` 后仍 `meshPatch=22`、`fusion eligible=29`；收紧到 `0.90 / 0.0` 后仍 `meshPatch=18`、refined path 累计 `108.967mm`，都没有改善连续融合。
- 最终修正为 `adoptMeshPatchReference=false`：mesh reference 保留候选评估和质量日志，通过门槛但默认不采用时记 `meshAdoptionDisabled`，主链路回落 point-map。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 最终 V3 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage120_mesh_candidate_diagnostic_0_78`，退出码 0；`meshCandidate=32`、`meshPatch=0`、`pointMapFallback=40`、`meshAdoptionDisabled=19`、`meshRejectQuality=9`、`meshRejectPointMapBetter=4`；`accepted=40`、`fusion eligible=31`、TSDF `36,391` vertices / `66,614` faces / PCA `28.413 x 19.090 x 12.454mm`。
- 同段 legacy fresh compare 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage120_mesh_candidate_compare_legacy_0_78`，退出码 0；`FinalFusionFront.ply` 为 `17,740` vertices / `33,326` faces / PCA `28.902 x 23.239 x 13.230mm`，`ICP_SUMMARY successRate=91.67%`。
- `docs/planning/TrackingLogSchema.md` 已补充 `ReferenceSummary` 新字段和默认 adoption 关闭的解释；`task_plan.md` 已将 Stage 120 标为 complete，并新增 Stage 121：转向真正 projective/map association reference。

## 2026-05-16 Stage 121 guide-frame projective reference

- 准备修改文件：`src/TrackingV3/Reference/ReferenceTypes.h`、`src/TrackingV3/Map/SurfaceMapTypes.h`、`src/TrackingV3/Reference/SurfaceMapReferenceProvider.cpp`、`src/TrackingV3/Pipeline/BasicTrackingPipeline.h/.cpp`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.h/.cpp`、`SlamSample/SlamSample.cpp`、`tests/TrackingV3ContractTest.cpp`、`docs/planning/TrackingLogSchema.md` 和规划文件。
- `ReferenceRequest` / `SurfaceMapReferenceRequest` 新增 `lastAcceptedFrame`；`SurfaceMapReferenceProvider` 负责转发；`BasicTrackingPipeline` 在 accepted commit 后保存上一 accepted `SurfaceFrame` 拷贝，并在下一帧 reference request 里带出。
- `TrackingFusionSurfaceMap` 新增 guide-frame projective reference candidate：从 `lastAcceptedFrame + lastAcceptedPose` 构建局部 `PointCloudSurfaceMap`，用当前 `frame + predictedPose` 计算 pose-aware quality，并记录 `guideCandidate / guideFrameReference / guideAdoptionDisabled / guideReject* / lastGuide*`。
- contract test 已覆盖两类语义：pipeline 第二帧 reference request 中存在 `lastAcceptedFrame`；guide-frame reference 在 synthetic organized frame 上可独立通过质量门槛并返回 `ProjectiveMapAssociation` reference。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 默认只诊断、不采用的 V3 40 帧 smoke：`stage121_guide_frame_reference_candidate_0_78` 退出码 0；`guideCandidate=21`、`guideFrameReference=0`、`guideAdoptionDisabled=20`、TSDF `36,394 / 66,614 faces`、PCA `28.413 x 19.090 x 12.454mm`，主链路保持非回归。
- 临时打开 guide-frame adoption 后的 V3 40 帧 smoke：`stage121_guide_frame_reference_adopt_0_78` 退出码 0；`guideCandidate=22`、`guideFrameReference=21`、`meshPatch=0`、`pointMapFallback=19`、TSDF `35,858` vertices / `65,496` faces / PCA `28.523 x 19.137 x 12.605mm`；refined path cumulative `98.994mm`，但 max step `11.841mm`。
- 结论：guide-frame projective reference 已进入主链路并给出弱正向信号，但还没通过连续融合验收。`task_plan.md` 已将 Stage 121 标为 complete，新增 Stage 122：为 guide-frame/projective reference 增加风险控制和 adoption gate。

## 2026-05-16 Stage 122 guide-frame adoption 风险控制

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:executing-plans`、`superpowers:verification-before-completion` 和 `planning-with-files-zht`；重新读取 `AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、激进重构计划、概要设计和架构评审报告，并检查 `git status --short`。
- 本轮准备修改文件：`src/TrackingV3/Map/TrackingFusionSurfaceMap.h/.cpp`、`SlamSample/SlamSample.cpp`、`tests/TrackingV3ContractTest.cpp`、`docs/planning/TrackingLogSchema.md` 和规划文件。范围限定为 guide-frame/projective reference adoption gate，不新增 ICP/GICP 候选，不触碰 ReLOC 内部。
- `TrackingFusionSurfaceMap` 已新增 guide-frame 风险门槛：predicted pose 相对上一 accepted pose 的最大步长、上一帧 fusion eligibility 必须为 eligible、连续 guide-frame reference 采用次数上限。新增摘要字段：`guideRejectPoseStep`、`guideRejectFusionRisk`、`guideRejectConsecutive`、`lastGuideStepMm`、`lastGuideStepRad`、`lastGuideConsecutive` 及对应配置字段。
- `tests/TrackingV3ContractTest.cpp` 已覆盖三类新增拒绝：predicted pose 大步长拒绝、连续 guide-frame 超上限拒绝、上一帧 fusion eligibility 非 eligible 时拒绝；第一次测试失败暴露了 fallback point-map 为空导致回退失败，已通过 seed point-map 修正测试场景。
- 初步验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- V3 40 帧 smoke：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage122_guide_risk_gate_0_78`，退出码 0。结果：`guideCandidate=21`、`guideFrameReference=9`、`guideRejectPoseStep=5`、`guideRejectFusionRisk=6`、`guideRejectConsecutive=0`、`pointMapFallback=31`；refined path cumulative `94.431mm`、max step `7.542mm`；TSDF `35,799` vertices / `65,545` faces / PCA `28.529 x 19.140 x 12.596mm`。
- 同段 legacy fresh compare：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage122_guide_risk_gate_legacy_0_78`，退出码 0；`FinalFusionFront.ply` 为 `16,835` vertices / `31,600` faces / PCA `28.850 x 21.928 x 13.203mm`，`ICP_SUMMARY successRate=81.08%`。
- `git diff --check` 退出码 0；只出现当前工作区既有 LF/CRLF warning。

## 2026-05-16 Stage 123 map-projective reference 诊断候选

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:executing-plans`、`superpowers:verification-before-completion` 和 `planning-with-files-zht`；重新读取 `AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、激进重构计划、概要设计和架构评审报告，并检查 `git status --short`。
- 本轮修改文件：`src/TrackingV3/Map/TrackingFusionSurfaceMap.h/.cpp`、`SlamSample/SlamSample.cpp`、`tests/TrackingV3ContractTest.cpp`、`docs/planning/TrackingLogSchema.md` 和规划文件。范围限定为 map/projective association 使用多帧地图上下文和 fusion feedback，不新增 registration 候选，不触碰 ReLOC 内部。
- `TrackingFusionSurfaceMap` 新增多帧 map-projective reference cache：在 map update 后保存最近 accepted frame 的 map-space point snapshot，并标记该帧是否通过 TSDF fusion eligibility；build reference 时优先选择最近的 fusion-eligible frame snapshot 组合成 projective reference。
- 新增 `TrackingFusionReferenceSummary` 字段：`mapProjectiveCandidate / mapProjectiveReference / mapProjectiveAdoptionDisabled / mapProjectiveReject* / lastMapProjective*`，`SlamSample` 的 `TRACKING_V3_REFERENCE_SUMMARY` 和 `TrackingLogSchema.md` 已同步。
- contract test 新增覆盖：显式 `adoptMapProjectiveReference=true` 且有两个 fusion-eligible context frame 时，map-projective reference 能被构建并采用，且记录 frame count / eligible frame count / point count。
- 初步验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 失败尝试 1：`stage123_map_projective_reference_0_78` 把 map-projective 放在 guide-frame 之前直接采用，退出码 0 但回归；`mapProjectiveReference=19`、refined path cumulative `100.611mm`、fusion eligible `23/40`、TSDF `28,876 / 52,841 faces`、PCA `27.701 x 17.107 x 12.293mm`。
- 失败尝试 2：`stage123_map_projective_after_guide_0_78` 改为 guide-frame 之后再尝试 map-projective，仍回归；`mapProjectiveReference=11`、fusion eligible `23/40`、TSDF `28,783 / 52,655 faces`、PCA `27.654 x 17.115 x 12.325mm`。
- 最终策略：`adoptMapProjectiveReference=false`，map-projective 默认只诊断、不参与 alignment。安全 smoke `stage123_map_projective_diagnostic_0_78` 退出码 0；`mapProjectiveCandidate=12`、`mapProjectiveReference=0`、`mapProjectiveAdoptionDisabled=5`、`guideFrameReference=9`、`pointMapFallback=31`；refined path cumulative `94.431mm`、TSDF `35,802 / 65,545 faces`、PCA `28.530 x 19.140 x 12.596mm`。
- 同段 legacy fresh compare：`stage123_map_projective_diagnostic_legacy_0_78` 退出码 0；`FinalFusionFront.ply` 为 `17,708 / 33,214 faces`、PCA `28.911 x 23.193 x 13.195mm`，`ICP_SUMMARY successRate=86.11%`。
- `git diff --check` 退出码 0；只出现当前工作区既有 LF/CRLF warning。
- 收到用户补充原则：频繁出现问题时，可以回看旧链路原理并有选择性借鉴。已将下一阶段设为 Stage 124：回看旧链路 reference / raycast / fusion admission 原理，提取可迁移的 map-to-frame 语义和采用门槛，但不把旧 `PointImage` / `RangeImage` 或 worker/manager 结构搬回 V3 core。

## 2026-05-16 Stage 124 旧链路原理回看

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:systematic-debugging`、`superpowers:executing-plans` 和 `planning-with-files-zht`；重新读取 `AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、激进重构计划、概要设计和架构评审报告，并检查 `git status --short`。
- 运行 `planning-with-files-zht` 的 `session-catchup.py`，无未同步恢复输出。
- 只读检查旧链路关键位置：`TeethSLAM::raycast()`、`TeethSLAM::rayCast()`、`get_projectguid_thread()`、`fusion()`、`fine_regist()`、`track_and_fusion_thread_function()`、`FusionAttach::raycast_teeth()`、`FusionDataTeeth`、`FusionTrackWorker::DoFusionSuccess()`。
- 结论写入 `findings.md`：旧链路可迁移原则是 view-pose TSDF raycast reference、guide depth search window、reference valid hard gate、tracking accept 与 TSDF fusion admission 分离、只把实际融合帧进入优化/history 语义。
- 已更新 `AGENTS.md`：频繁出现同类问题时可以回看旧链路原理并选择性借鉴，但借鉴必须停留在 V3 adapter/interface 边界，不把旧类型或旧 worker/manager 所有权搬回 core。
- `task_plan.md` 已将 Stage 124 标为 complete，并新增 Stage 125：实现非默认 TSDF raycast reference 候选诊断。

## 2026-05-16 Stage 125 TSDF raycast reference 候选提交前校验

- Stage 125 当前实现保持默认诊断、不采用：`LegacyOctreeTsdfBackend::buildReference()` 在 adapter 内部调用旧 `FusionAttach::raycast_teeth()`，旧 `PointImage` 只停留在 backend 内，向 V3 外部返回 `SurfaceMapReferenceResult` / `ReferenceQuality`。
- `TrackingFusionSurfaceMap` 已接入 `tsdfRaycastCandidate / tsdfRaycastReference / tsdfRaycastAdoptionDisabled / tsdfRaycastReject* / lastTsdfRaycast*` 摘要字段；`SlamSample` 和 `TrackingLogSchema.md` 已同步日志口径。
- 提交前验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- V3 40 帧 smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage125_tsdf_raycast_diagnostic_0_78`，退出码 0。结果：`processedFrames=40`、`accepted=40`、`fusion eligible=30`、refined path cumulative `94.431mm`、max step `7.542mm`；TSDF mesh `35,798` vertices / `65,545` faces / PCA `28.529 x 19.140 x 12.596mm`。
- Stage 125 TSDF raycast 诊断字段已出现：`tsdfRaycastCandidate=21`、`tsdfRaycastReference=0`、`tsdfRaycastAdoptionDisabled=2`、`tsdfRaycastRejectQuality=10`、`tsdfRaycastRejectPointMapBetter=5`；adapter 内部 raycast 统计为 `raycastRefRequests=21`、`raycastRefSuccess=17`、`raycastRefFailure=4`、`raycastRefValid=9556`、`raycastRefOverlap=0.353`。
- 同段 legacy fresh compare：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage125_tsdf_raycast_diagnostic_legacy_0_78`，退出码 0；`FinalFusionFront.ply` 为 `17,685` vertices / `33,158` faces / PCA `28.910 x 23.168 x 13.214mm`，`ICP_SUMMARY successRate=86.49%`。
- Stage 125 结论：view-pose TSDF raycast reference 已经以非默认诊断候选进入 V3 adapter 边界，未把旧 `PointImage` 泄漏到 V3 core；当前默认主链路保持 `guideFrameReference=9`、`pointMapFallback=31`，V3 仍 faces 约 `1.98x`、PCA Y 向低于 legacy，连续融合验收尚未通过。

## 2026-05-16 Stage 126 默认验证段调整为 30..70

- 按用户要求将 `SlamSample` 默认采集段从 `0..1110` 改为 `30..70`，步长继续保持 `2`；显式命令行参数仍会覆盖默认 `startIdx/endIdx`，因此既有可重复实验命令不受影响。
- 本轮修改文件：`SlamSample/SlamSample.cpp`、`docs/planning/progress.md`、`docs/planning/task_plan.md`。
- 第一次运行 V3 smoke 时把尚未创建的输出目录作为 `workdir`，进程启动前失败，错误为“目录名称无效”；已改为先创建 `stage126_segment30_70_v3` 和 `stage126_segment30_70_legacy` 目录，再从对应目录启动。
- 验证通过：`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`git diff --check` 退出码 0，仅有当前工作区既有 LF/CRLF warning。
- V3 `30..70 step=2` smoke 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage126_segment30_70_v3`，退出码 0；`loadedFrames=21`、`processedFrames=21`、`accepted=21`、`fusion eligible=18`、`guideFrameReference=6`、`tsdfRaycastCandidate=12`、`tsdfRaycastReference=0`。
- V3 TSDF mesh：`TrackingV3OctreeTsdfFusionMesh.ply` 为 `19,127` vertices / `34,870` faces / PCA `25.721 x 15.271 x 9.472mm`；point-map PLY 为 `2,242,311` vertices / `0` faces / PCA `25.796 x 20.389 x 10.141mm`。
- 同段 legacy compare 目录：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage126_segment30_70_legacy`，退出码 0；`FinalFusionFront.ply` 为 `14,464` vertices / `26,983` faces / PCA `28.603 x 19.317 x 10.715mm`，`ICP_SUMMARY successRate=95.00%`。
- 无参数默认段回归：`D:\code\slam-refactor\dist\tracking-v3-smoke40\stage126_default_noargs_30_70`，退出码 0；确认不传 start/end 时使用新默认段，`FinalFusionFront.ply` 为 `14,127` vertices / `26,372` faces / PCA `28.461 x 19.188 x 10.830mm`，`ICP_SUMMARY successRate=90.00%`。
- 结论：`30..70 step=2` 比起起始段更适合作为后续局部三颗牙 smoke 段；V3 当前 TSDF 尺寸仍比 legacy 窄，且 TSDF raycast reference 仍只作为诊断候选，后续 Stage 126 继续围绕 raycast valid/overlap 和 guide window 差异做诊断。
- 按用户要求收敛 generated output 策略：`dist` 只保留 `build/bin/include/lib/tracking-v3-smoke40`，`tracking-v3-smoke40` 下只保留 `current_v3` 与 `legacy_compare` 两个固定输出目录；后续 smoke 不再创建 stage/datetime 新目录。
- Fresh legacy compare 已在固定目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare` 跑通，退出码 0；日志为 `log_legacy_compare_30_70_2026-05-16_23-00-20.log`，点云为 `FinalFusionFront.ply`。
- 新增 legacy 每帧位姿日志 `LEGACY_FRAME_POSE` 已生效，本次共记录 19 个 accepted pose；frame 20/21 在 legacy 链路中 tracking 失败，因此没有 accepted pose。
- 已从日志提取 `LegacyFramePoseDiagnostics.csv`，并生成 `PoseComparison_30_70.csv` 与 `PoseComparisonSummary_30_70.json`。本次对比显示：V3 pose count `21`，legacy accepted pose count `19`；V3 refined path `50.394mm`，legacy logged path `26.874mm`；19 个共同帧的平均平移差 `6.832mm`，最大平移差 `15.574mm`。
- Fixed-dir fresh legacy mesh 指标：`FinalFusionFront.ply` 为 `14,382` vertices / `26,883` faces / PCA `28.560 x 18.534 x 10.741mm`，`ICP_SUMMARY successRate=90.00%`。
- 结论补充：用户观察到 `current_v3` 点云仍未融合是有效问题。当前证据说明 V3 不只是 TSDF mesh 导出口径不同，V3 refined pose path 已经明显长于 legacy accepted path，且后段与 legacy 平移轨迹分叉；Stage 126 后续应优先查 pose/reference 语义，而不是继续看 mesh 导出命名或点数口径。

## 2026-05-17 Stage 126 reference diagnostics 补充

- 本轮继续沿用固定目录：`dist/tracking-v3-smoke40/current_v3` 与 `dist/tracking-v3-smoke40/legacy_compare`；`legacy_compare` 仅作为参考答案，后续只有 reference 口径或旧链路代码变化时才重新刷新，不再纳入每次 V3 诊断循环。
- 按用户纠正，不再把“V3 视觉上未融合”说成“V3 与 legacy 一定相差很大”；当前应分别看待“肉眼未融合”与“pose/reference 指标分叉”两类证据。
- 已新增 `TrackingV3ReferenceDiagnostics.csv`，落在 `current_v3` 固定目录，记录 21 帧的 reference 候选选择和质量：`guideFrameReference=6`、`pointMapFallback=15`、`tsdfRaycastCandidate=12`、`tsdfRaycastReference=0`。
- 本轮 V3 reference 选择统计显示：TSDF raycast 在 12 次候选里没有进入主链路，主要被 `qualityRejected=4`、`pointMapBetter=5`、`adoptionDisabled=2`、`candidateFailed=1` 挡住；guide-frame 最终采用 6 次，说明当前 reference 仍主要依赖局部 guide / point-map fallback，而不是 view-pose TSDF raycast。
- `current_v3` 这次 smoke 仍保持 `accepted=21`、`fusion eligible=18`、refined path `50.394mm`、TSDF mesh `19,127 vertices / 34,870 faces / PCA 25.721 x 15.271 x 9.472mm`。对照 legacy fixed-dir 结果 `14,159 vertices / 26,399 faces / PCA 28.448 x 19.372 x 10.818mm`，V3 仍然偏窄，且 reference 采用路径没有转向 TSDF raycast。
- `TrackingLogSchema.md` 已补充 `TrackingV3ReferenceDiagnostics.csv` 的字段语义，当前 CSV 仅做离线诊断，不进入默认 `info` 日志。

## 2026-05-17 第一阶段边界复核与重新规划

- 按用户要求暂停实现，回看概要设计和架构评审中的第一阶段边界。
- 复核结论：第一阶段严格范围是“骨架替换 + 诊断统一 + 最小可跑逐帧闭环”，不是把 V3 调到连续融合质量完全达标。
- 当前已完成第一阶段核心交付：pipeline / facade / lifecycle / history / scheduler / status code / CUDA backend 占位 / SurfaceFrame / SurfaceMap / legacy TSDF backend / ReLOC adapter / real-data smoke 诊断。
- 当前 `current_v3` 未连续融合的问题已经进入第二阶段前置范围：需要把现有 raycast / ICP / particle / ReLOC 语义真正包进新边界并校正 reference / pose 链路，而不是继续把它记作第一阶段骨架任务。
- 已更新 `docs/planning/task_plan.md`：Stage 126 标为 complete，并新增 Stage 127-132。后续 Stage 127 只做第一阶段收尾提交准备；Stage 128 开始进入 Phase 2-0 reference grounding 规划与诊断。

## 2026-05-17 Stage 127 第一阶段收尾

- 已明确进入第一阶段收尾，停止新增算法行为；本轮只做状态检查、验证和规划记录。
- `git status --short` 只显示已跟踪文件修改，没有未跟踪 generated artifacts 进入工作区状态。
- `git diff --stat` 显示当前变更集中在 `AGENTS.md`、`SlamSample/SlamSample.cpp`、`docs/planning/*`、`src/Core/TeethSlam.cpp`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.*`。
- `git diff --check` 退出码 0；仅有工作区既有 LF/CRLF warning。
- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0。
- `dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0。
- `cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 已将 `task_plan.md` 中 Stage 127 标为 complete。下一阶段是 Stage 128：写 Phase 2-0 reference grounding 计划，不应在未明确进入第二阶段前继续改算法。

## 2026-05-17 Stage 128 Phase 2-0 reference grounding 规划

- 本轮按用户要求进入第二阶段前置，不再把工作算作第一阶段；继续使用 `superpowers:using-superpowers`、`superpowers:writing-plans` 和 `planning-with-files-zht`。
- 开始前已检查 `git status --short --branch`：当前分支 `refactor`，已有修改集中在 `AGENTS.md`、`SlamSample/SlamSample.cpp`、`docs/planning/*`、`src/Core/TeethSlam.cpp`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.*`；本轮不回滚这些既有改动。
- 已重新读取 `AGENTS.md`、`docs/planning/task_plan.md`、`docs/planning/findings.md`、`docs/planning/progress.md`、`docs/planning/TrackingLogSchema.md`、激进重构计划、概要设计和架构评审报告。
- 已运行 `planning-with-files-zht` 的 `session-catchup.py`，无未同步恢复输出。
- 本轮准备修改并实际修改的文件只有规划文档：新增 `docs/planning/2026-05-17-tracking-v3-phase2-reference-grounding-plan.md`，更新 `docs/planning/progress.md` 和 `docs/planning/task_plan.md`；未改 C++ 算法代码。
- 新计划文档已明确 Phase 2-0 目标、第一阶段已完成内容、第二阶段遗留问题、禁止事项、固定输出目录、legacy_compare 复用规则、Stage 129-132 拆分和验收标准。
- 已将 `task_plan.md` 中 Stage 128 标为 complete；下一步 Stage 129 应先只读对齐 `TrackingV3ReferenceDiagnostics.csv`、`TrackingV3PoseDiagnostics.csv`、`PoseComparison_30_70.csv`，定位 pose 分叉起点。

## 2026-05-17 Stage 129 pose / reference CSV 对齐

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:executing-plans`、`superpowers:systematic-debugging` 和 `planning-with-files-zht`；按 Stage 129 只读诊断，不改 C++ 算法代码。
- 开始前已检查 `git status --short --branch`：当前分支 `refactor`，已有修改和未跟踪 Stage 128 规划文档保持不回滚。
- 已重新读取 `AGENTS.md`、`docs/planning/task_plan.md`、`docs/planning/findings.md`、`docs/planning/progress.md` 和 `docs/planning/2026-05-17-tracking-v3-phase2-reference-grounding-plan.md`。
- 已运行 `planning-with-files-zht` 的 `session-catchup.py`，无未同步恢复输出。
- 已确认固定目录文件：`current_v3` 下有 `TrackingV3ReferenceDiagnostics.csv` 与 `TrackingV3PoseDiagnostics.csv`，`legacy_compare` 下有 `PoseComparison_30_70.csv` 与 `PoseComparisonSummary_30_70.json`；未重跑 `legacy_compare`。
- 已用 PowerShell `Import-Csv` 逐帧合并三份 CSV：reference=21 行，pose=21 行，comparison=19 行。当前 comparison 覆盖 frameId `1-17,20-21`，缺少 `18-19`。
- 诊断结论已写入 `findings.md`：frame 2 首次出现非零差异，frame 3 是首个实质分叉点；frame 13/14 是第二次差异扩大段；frame 18/19 同时缺 legacy comparison 且被 V3 fusion eligibility 跳过。
- 已将 `task_plan.md` 中 Stage 129 标为 complete。下一步 Stage 130 应检查 `LegacyOctreeTsdfBackend` 的 TSDF raycast guide/search-window 语义，并重点解释 `pointMapBetter` 是否因 point-map 口径不可比而压过 TSDF raycast。

## 2026-05-17 Stage 130 TSDF raycast guide 语义检查

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:executing-plans`、`superpowers:systematic-debugging`、`superpowers:verification-before-completion` 和 `planning-with-files-zht`。
- 开始前已检查 `git status --short --branch`：当前分支 `refactor`，已有修改包括 `AGENTS.md`、`SlamSample/SlamSample.cpp`、`docs/planning/*`、`src/Core/TeethSlam.cpp`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.*`，以及未跟踪的 Stage 128 规划文档；本轮不回滚、不提交。
- 已重新读取用户要求的上下文文件：`AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、`TrackingLogSchema.md`、激进重构计划、概要设计、架构评审报告和 Phase 2-0 reference grounding 计划。
- `planning-with-files-zht` 文档中的旧 `.claude` catch-up 脚本路径在本机不存在；已改用实际安装目录 `C:\Users\lenovo\.agents\skills\planning-with-files\skills\planning-with-files-zht\scripts\session-catchup.py`，无未同步恢复输出。
- 本轮准备修改并实际修改的文件只有规划文档：`docs/planning/findings.md`、`docs/planning/progress.md`、`docs/planning/task_plan.md`；未改 C++ 算法代码。
- 只读检查代码位置：`src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp/.h`、`src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp/.h`、`src/Fusion/FusionAttach.hpp`、`src/Core/TeethSlam.cpp`、`src/TrackingV3/Reference/SurfaceMapReferenceProvider.cpp` 和 `src/TrackingV3/Map/PointCloudSurfaceMap.cpp`。
- 结论已写入 `findings.md`：TSDF raycast adapter 内部正确把 guide 作为 ray marching search window，而不是最终 reference 点集；但 V3 guide 来源不等价于旧 `_projectGuid`，且主链路仍被 guide-frame / point-map 实体 reference 和不可比的 `pointMapBetter` 口径压住。
- 已将 `task_plan.md` 中 Stage 130 标为 complete。下一步 Stage 131 应修正 TSDF raycast reference 的 valid hard gate、quality 口径和 point-map 对比口径，默认仍不全局启用 adoption。
- 文档级校验 `git diff --check` 退出码 0，仅有当前工作区既有 LF/CRLF warning。尝试执行 `planning-with-files-zht` 的 `check-complete.ps1` 时脚本因编码损坏产生 PowerShell 解析错误；这是本机技能脚本问题，本轮不围绕该脚本重复重试。

## 2026-05-17 Stage 131 raw source-valid split / point-map compare opt-in

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:executing-plans`、`superpowers:verification-before-completion` 和 `planning-with-files-zht`；本阶段不改 ReLOC 内部，不新增 registration 候选。
- 开始前已检查 `git status --short --branch`：当前分支 `refactor`，已有修改集中在 `AGENTS.md`、`SlamSample/SlamSample.cpp`、`docs/planning/*`、`src/Core/TeethSlam.cpp`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.*`、`src/TrackingV3/Reference/ReferenceTypes.h`、`src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp`、`tests/TrackingV3ContractTest.cpp`；本轮不回滚这些既有改动。
- 已重新读取 `AGENTS.md`、`docs/planning/task_plan.md`、`docs/planning/findings.md`、`docs/planning/progress.md`、`docs/planning/TrackingLogSchema.md`、激进重构计划、概要设计、架构评审报告和 Phase 2-0 reference grounding 计划。
- 已运行 `planning-with-files-zht` 的 `session-catchup.py`，无未同步恢复输出。
- 继续复用固定输出目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3` 与 `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`，没有创建新的 stage/datetime 目录，也没有刷新 legacy_compare。
- 代码侧变更已在前一轮完成并进入验证：`ReferenceQuality.sourceValidCount`、TSDF raw support hard gate、point-map compare opt-in、`tsdfRaycastSourceValid` CSV 字段、`fusion.fusionLimitNum` 到 TSDF backend 的映射，以及相关 contract test / log schema 调整。
- `current_v3` smoke 结果：`TRACKING_V3_REFERENCE_SUMMARY` 为 `guideFrameReference=6 / pointMapFallback=15 / tsdfRaycastCandidate=12 / tsdfRaycastReference=0 / tsdfRaycastAdoptionDisabled=7`；`TRACKING_V3_FUSION_ELIGIBILITY_SUMMARY` 为 `eligible=18 / skipped=3 / integrated=18`；`TRACKING_V3_POSE_PATH_SUMMARY kind=refined` 为 `poses=21 / cumulativeTranslationMm=50.394 / maxStepTranslationMm=5.868 / firstToLastTranslationMm=26.505`。
- `current_v3` 关键诊断：frame 2 为 `tsdfRaycastValid=1580 / tsdfRaycastSourceValid=17805`，frame 3 为 `2264 / 10681`，说明 raw support 已和 matched valid 明确分离；TSDF raycast 的 compare gate 不再依赖缓存化 point-map 结果。
- `current_v3` mesh / point-map 指标：`TrackingV3OctreeTsdfFusionMesh.ply` 为 `19127 vertices / 34870 faces / pcaBBoxMm=25.721x15.271x9.472`；`TrackingV3PointCloudSurfaceMap.ply` 为 `2242311 vertices / 0 faces / pcaBBoxMm=25.796x20.389x10.141`。
- 固定 `legacy_compare` 仍保留 `legacyLoggedPathMm=28.442 / commonAverageTranslationDeltaMm=6.939 / commonMaxTranslationDeltaMm=15.774`，说明 V3 仍未达到连续融合验收线。
- 已将 `task_plan.md` 中 Stage 131 维持为 complete，并把 Stage 132 的验收结果同步为 complete 但未通过默认 adoption 线。下一步如果继续推进，需要另开新阶段而不是回退到第一阶段。

## 2026-05-17 原始链路闭环复盘

- 继续只读分析原始链路 `TeethSLAM::rayCast()` / `get_projectguid_thread()` / `FusionAttach::raycast_teeth()`，以及 V3 的 `TrackingFusionSurfaceMap::buildReference()` / `buildGuideFrameReference()` / `LegacyOctreeTsdfBackend::buildReference()` / `BasicTrackingPipeline` reference request 传参。
- 确认旧链路的 guide 只是 TSDF ray marching 的 search window，`_projectGuid` 由上一轮 TSDF raycast `referFrame` 投影而来，不是 raw accepted frame 本身。
- 确认旧链路把 tracking accept 和 TSDF fusion admission 分开；V3 当前主要问题是 reference grounding 仍停在 `lastAcceptedFrame` / point-map fallback，没有把旧反馈环复原。
- 本轮只更新规划材料，没有新增 C++ 算法代码，也没有刷新 `legacy_compare`。
- 已把 Stage 133/134 写入 `task_plan.md` 和 Phase 2-0 plan：下一步围绕 “raycast reference history + guide window” 实现，而不是再加 registration 候选。

## 2026-05-18 Stage 134 raycast feedback loop recovery

- 本轮按用户授权进入 C++ 修改；继续使用 `superpowers:using-superpowers`、`superpowers:executing-plans`、`superpowers:systematic-debugging`、`superpowers:verification-before-completion`、`cpp-pro` 和 `planning-with-files-zht`。
- 开始前已检查 `git status --short --branch`：当前分支 `refactor`，工作区已有多处阶段性修改和未跟踪 Phase 2-0 规划文档；本轮不回滚、不提交、不推送。
- 本轮代码修改文件：`src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp`、`src/TrackingV3/Map/LegacyOctreeTsdfBackend.h`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`、`tests/TrackingV3ContractTest.cpp`、`SlamSample/SlamSample.cpp`。其中 `LegacyOctreeTsdfBackend.h`、`SlamSample/SlamSample.cpp` 已含前置统计/日志字段，本轮继续沿用。
- 已恢复 adapter 内部的 raycast-reference history state：`LegacyOctreeTsdfBackend` 在成功 raycast 后保存 `resultFrame + predictedPose`，后续 `buildReference()` 优先用 history guide，再 fallback 到 last accepted frame。
- 已修正 guide-window 初始化语义：旧链路 `get_projectguid_thread()` 是先用当前帧点填充 `_projectGuid`，再用上一轮 TSDF `referFrame` 投影补空洞；V3 此前只保留历史投影点，导致 guide 稀疏。现在 `projectGuideFrameFromSource()` 先保留当前帧 guide，再让 history / lastAccepted 投影补洞。
- 已把 `pointMapBetter` 比较改为 support-aware：raw point-map 只有在 support count 不低于候选 support count 时，才能因 overlap 优势压过 TSDF / mesh / guide / map-projective 候选。
- 已补失败诊断：TSDF raycast 即使因 `minRaycastReferenceValidCount` 硬门槛失败，也会把 raw `sourceValidCount` 写进 failure value；`TrackingFusionSurfaceMap` 会把该值写入 `TrackingV3ReferenceDiagnostics.csv` 和 summary。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 首次 V3 smoke 后发现清目录命令 `Remove-Item -LiteralPath .\*` 没有删除旧日志/旧图；已改用 `Get-ChildItem -Force | Remove-Item -Force -Recurse` 正确清空 `dist/tracking-v3-smoke40/current_v3` 后重跑。`legacy_compare` 未刷新。
- 固定目录 V3-only smoke 结果：`loadedFrames=21 / processedFrames=21 / accepted=21 / fusion eligible=18 / integrated=18`；refined path 仍为 `50.394mm`，max step `5.868mm`。
- reference summary：`pointMapFallback=15 / guideFrameReference=6 / tsdfRaycastCandidate=12 / tsdfRaycastReference=0 / tsdfRaycastAdoptionDisabled=3`；`pointMapBetter` 和 quality reject 不再是 TSDF raycast 的主阻塞。
- TSDF backend summary：`raycastRefRequests=12 / raycastRefSuccess=3 / raycastRefFailure=9 / raycastRefGuideHistory=10 / raycastRefGuideLastAccepted=1 / raycastRefGuidePoints=6562`。guide 点数已从稀疏投影恢复到完整 search-window 量级。
- 新 CSV 证据：TSDF raycast 成功帧为 frame 2/3/4，`sourceValid=16968 / 9080 / 5616`；失败但有 raw support 的 frame 5/9/10/14 分别为 `2320 / 792 / 711 / 361`；frame 18-21 为 `0`。这说明继续盲目降低 hard gate 只能多拿到少数弱候选，不能解决后段 reference grounding。
- 当前 V3 TSDF mesh：`TrackingV3OctreeTsdfFusionMesh.ply` 为 `19128 vertices / 34870 faces / PCA 25.721 x 15.273 x 9.473mm`；raw point-map 为 `2242311 vertices / PCA 25.796 x 20.389 x 10.141mm`。固定 legacy mesh 仍为 `14159 vertices / PCA 28.45 x 19.37 x 10.82mm`，V3 视觉连续性仍未达标。
- 已生成本轮点云对比图：`D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\visual_current_v3_vs_legacy.png`，包含 V3 raw point-map、V3 TSDF mesh 和固定 legacy mesh 的 PCA 主平面/厚度投影。
- 结论：Stage 134 已把“history guide 稀疏”和 `pointMapBetter` 偏置修掉，并补齐失败 raw support 诊断；但本轮不应默认启用 TSDF raycast adoption，也不应简单降 `fusionLimitNum=3000`。下一步应进入 Stage 135，围绕低 raw support 与 pose 分叉做受控 hard-gate / fallback 实验。

## 2026-05-18 Stage 135 TSDF raycast adopt500 controlled experiment

- 本轮接续使用 `superpowers:using-superpowers`、`superpowers:systematic-debugging`、`superpowers:verification-before-completion` 和 `planning-with-files-zht`；恢复上下文时重新读取 `AGENTS.md`、`docs/planning/task_plan.md`、`docs/planning/findings.md`、`docs/planning/progress.md`、`docs/planning/TrackingLogSchema.md`、激进重构计划、概要设计、架构评审报告和 Phase 2-0 reference grounding plan。
- 开始前 `git status --short --branch` 显示当前分支 `refactor`，工作区已有多处阶段性修改和未跟踪 Phase 2-0 规划文档；本轮不回滚、不提交、不推送。
- Stage 135 代码侧已完成并验证：新增 `LowSourceSupport` reference decision，区分 TSDF raycast raw source support 不足与 generic quality/candidate failure；`SlamSample` 增加 JSON 控制的 V3 reference / TSDF raycast 实验参数；`TrackingV3ContractTest` 和 `TrackingLogSchema.md` 已同步。
- 验证已通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 已清空并复用 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`，未刷新 `legacy_compare`。临时实验配置写入 `current_v3\phase135_tsdf_adopt500_algPara.json`，只用于本轮受控实验。
- V3 only smoke 命令：`dist\bin\Release\SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 30 70 <phase135 config> v3-smoke phase135_tsdf_adopt500 60000`，退出码 0。
- 实验结果：`accepted=21 / fusion eligible=18 / integrated=18`；TSDF raycast `candidate=9 / adopted=4 / lowSourceReject=5`；reference distribution 为 `pointMap=16 / tsdfRaycast=4 / guideFrame=1`。
- 反证结果：refined path 从 Stage 134 的 `50.394mm` 恶化到 `62.771mm`，TSDF mesh 从 Stage 134 的 `19,128 vertices / 34,870 faces / PCA 25.721 x 15.273 x 9.473mm` 恶化为 `29,876 vertices / 54,967 faces / PCA 25.688 x 15.149 x 10.747mm`。因此降低 hard gate 到 500 并打开 TSDF raycast adoption 没有改善连续融合，不能默认化。
- 已按用户最新要求调整后续输出习惯：以后 smoke 只负责生成固定目录下的 PLY 点云 / TSDF mesh 并报告路径与指标，不再额外生成点云对比图；用户会自行打开点云查看。

## 2026-05-18 Stage 136 recoverable rejection runtime semantics

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:systematic-debugging`、`planning-with-files-zht` 和 `cpp-pro`；开始前重新确认 `git status --short --branch`，工作区已有多处阶段性修改和未跟踪 Phase 2-0 规划文档，本轮不回滚、不提交、不推送。
- 已重新读取必需上下文：`AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、`TrackingLogSchema.md`、激进重构计划、概要设计、架构评审报告和 Phase 2-0 reference grounding plan；`planning-with-files-zht` 的 `session-catchup.py` 无未同步输出。
- 本轮代码修改文件：`src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`、`tests/TrackingV3ContractTest.cpp`；文档同步：`docs/planning/TrackingLogSchema.md`、`docs/planning/progress.md`、`docs/planning/task_plan.md`。
- 根因：Stage 136 最新 smoke 实际已处理完 21 帧，只是最后 4 帧被 `SurfacePoseValidator` 因 `HighResidual` 可恢复拒绝；`BasicTrackingPipeline` 之前把这种终态拒帧作为 pipeline `ComputeFailed` 返回，导致 `SourceDrivenTrackingRuntime` 摘要显示 `frameStatus=-1 / frameCompleted=false`，把“跳过坏帧”误记成“整段失败”。
- C++ 修正：`BasicTrackingPipeline` 继续把 `PoseValidate` / `ReLOC` stage status 写入诊断，但对 `RejectedRecoverable` / `NeedsReloc` 这类终态决定不再计入 blocking pipeline failure；最终 `TrackingPipelineResult::status` 表示 pipeline 是否完成到终态，`TrackingFrameSummary` / publisher 仍用 rejected status 表达该帧未 accepted。
- Contract test 新增 `RecoverableRejectingPoseValidator` 覆盖：高残差可恢复拒帧返回 `TrackingStatusCode::Ok`、`completed=true`，不写入 history，记录 `TrackingRisk`，并通过 publisher 输出；这保证 rejected frame 不伪装成 accepted，也不把 runtime 整段打失败。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`git diff --check` 退出码 0，仅有当前工作区既有 LF/CRLF warning。
- 已清空并复用固定目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`，未刷新 `legacy_compare`。V3 only smoke 命令使用固定 adopt500 实验配置：`SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 30 70 D:\code\slam-refactor\dist\tracking-v3-smoke40\phase135_tsdf_adopt500_algPara.json v3-smoke phase136_recoverable_status 60000`，退出码 0。
- 最新 smoke 摘要：`loadedFrames=21 / processedFrames=21 / frameStatus=0 / frameCompleted=true / historySize=17 / mapFrames=17`；validator 仍是 `accepted=17 / rejected=4 / highResidual=4`，说明状态语义已修正，但连续融合质量没有被宣称通过。
- 最新 reference / fusion：`tsdfRaycastCandidate=12 / tsdfRaycastReference=0 / tsdfRaycastRejectLowSource=8 / tsdfRaycastRejectPointMapBetter=4`；`fusion eligible=16 / skipped=1 / integrated=16`，eligible frames 为 `1;3-17`，skipped frame 为 `2`。
- 最新 pose / PLY：refined path `55.142mm`，max step `5.868mm`；`TrackingV3PointCloudSurfaceMap.ply` 为 `1,810,661` vertices / PCA `25.723 x 16.741 x 9.509mm`；`TrackingV3OctreeTsdfFusionMesh.ply` 为 `18,006` vertices / `32,981` faces / PCA `25.680 x 15.342 x 9.666mm`。本轮只生成点云/mesh，不再生成点云对比图。

## 2026-05-18 Stage 137 legacy world RT reference export

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:executing-plans`、`superpowers:systematic-debugging`、`superpowers:verification-before-completion`、`cpp-pro` 和 `planning-with-files-zht`；开始前已检查 `git status --short --branch`，当前分支 `refactor`，已有多处阶段性修改，本轮不回滚、不提交、不推送。
- 已重新读取必需上下文：`AGENTS.md`、`docs/planning/task_plan.md`、`docs/planning/findings.md`、`docs/planning/progress.md`、`docs/planning/TrackingLogSchema.md`、激进重构计划、概要设计、架构评审报告和 Phase 2-0 reference grounding plan；`planning-with-files-zht` 的 `session-catchup.py` 无未同步输出。
- 本轮代码修改文件：`src/Core/TeethSlam.cpp`、`SlamSample/SlamSample.cpp`；文档同步：`docs/planning/TrackingLogSchema.md`、`docs/planning/findings.md`、`docs/planning/progress.md`、`docs/planning/task_plan.md`。
- `TeethSlam.cpp` 已增强 `LEGACY_FRAME_POSE`：在 `_volumeFront->_rtRecord` 写入并 `regularizationRT()` 后记录 `rtRecordIndex`、`world=1`、`tx/ty/tz`、`r00..r22` 和完整 `m00..m33`。记录点覆盖初始帧、普通 tracking success 和 ReLOC success，不记录 failed input frame。
- `SlamSample.cpp` 已在 legacy 普通运行结束后解析本次 log，结合输入帧 `frameId -> sourceIndex/sourceFolder` 写出 `LegacyWorldPoseDiagnostics.csv`；同时写出 accepted-only 兼容版 `LegacyFramePoseDiagnostics.csv` 和 `LegacyWorldPoseSummary.json`。
- 验证 `cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 已清空并复用固定目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare`，设置 `SLAM_SAMPLE_EXPORT_MESH=1`、`SLAM_SAMPLE_ENABLE_VTK=0`、`SLAM_SAMPLE_PRINT_PARAMS=0`，执行 legacy run：`SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 30 70 D:\code\slam-refactor\SlamSample\algPara.json finish legacy_compare_30_70_worldrt 60000`，退出码 0。
- 本次 legacy 输出文件：`FinalFusionFront.ply`、`LegacyWorldPoseDiagnostics.csv`、`LegacyWorldPoseSummary.json`、`LegacyFramePoseDiagnostics.csv`、`log_legacy_compare_30_70_worldrt_2026-05-18_20-58-13.log`。
- 本次 legacy RT 结果：输入 21 帧，记录 20 个 accepted world RT，缺失 frameId `13` / sourceIndex `54`；`cumulativeTranslationMm=28.898`，`maxStepTranslationMm=4.229`。
- 本次 legacy mesh：`FinalFusionFront.ply` 为 `14,414 vertices / 26,895 faces / PCA 28.503 x 19.308 x 10.716mm`。本轮只生成点云/mesh 和 RT CSV，不生成点云对比图。
- 已用 `Import-Csv` 校验 `LegacyWorldPoseDiagnostics.csv` 可读，并确认缺失行是 frameId `13` / sourceIndex `54`。
- 收尾验证：`git diff --check` 退出码 0，仅有当前工作区既有 LF/CRLF warning；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0。

## 2026-05-18 Stage 138 V3 vs legacy world RT full compare

- 在 `SlamSample/SlamSample.cpp` 中为 `TrackingV3PoseDiagnostics.csv` 补齐 `initialR00..initialR22` 与 `refinedR00..refinedR22`，用于完整 RT 对照。
- 重新编译 `SlamSample` 通过后，清空并复用固定 `current_v3` 目录，重新跑 `v3-smoke`，生成新的 V3 点云 / mesh 和带旋转字段的 pose CSV。
- 这次 smoke 只保留固定点云输出，不再生成对比图；输出包括 `TrackingV3IdentityPointCloud.ply`、`TrackingV3InitialPosePointCloud.ply`、`TrackingV3RefinedPosePointCloud.ply`、`TrackingV3PointCloudSurfaceMap.ply`、`TrackingV3OctreeTsdfFusionMesh.ply`。
- 新的 V3/legacy 比较文件写到 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\V3VsLegacyWorldPoseComparison_30_70.csv`。
- 对照结果确认：legacy world RT 数学上成立，但 V3 与 legacy 仍在 frame 2/3 就开始分叉；20 个 common world pose 平均平移差 `7.604206mm`，平均旋转差 `8.931822deg`，最大平移差 `15.621239mm`，最大旋转差 `24.963556deg`。
- 下一步不是继续重复 legacy compare，而是用这份 full RT compare 回到 V3 的 early pose / reference arbitration 根因，优先处理 frame 2/3 的初始姿态和候选选择路径。

## 2026-05-18 Stage 139 grounded large-update fallback

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:systematic-debugging`、`superpowers:executing-plans`、`cpp-pro` 和 `planning-with-files-zht`；开始前已检查 `git status --short --branch`，当前分支 `refactor`，工作区已有多处阶段性修改，本轮不回滚、不提交、不推送。
- 已重新读取必需上下文：`AGENTS.md`、`task_plan.md`、`findings.md`、`progress.md`、`TrackingLogSchema.md`、激进重构计划、概要设计、架构评审报告和 Phase 2-0 reference grounding plan；`planning-with-files-zht` 的 `session-catchup.py` 无未同步输出。
- 本轮代码修改文件：`src/TrackingV3/Prior/MotionPriorEstimator.h`、`src/TrackingV3/Prior/SequentialMotionPriorEstimator.h/.cpp`、`src/TrackingV3/Pose/SurfacePoseProvider.h`、`src/TrackingV3/Pose/SequentialSurfacePoseProvider.h/.cpp`、`src/TrackingV3/Pipeline/BasicTrackingPipeline.cpp`、`src/TrackingV3/Align/AlignmentTypes.h`、`src/TrackingV3/Align/PriorPoseFineAligner.h/.cpp`、`src/TrackingV3/Reference/ReferenceTypes.h`、`src/TrackingV3/Map/TrackingFusionSurfaceMap.cpp`、`src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp`、`tests/TrackingV3ContractTest.cpp`。
- 第一处修正：motion prior / pose provider 增加 accepted-frame commit hook，`SequentialSurfacePoseProvider` 不再在 `estimate()` 内提前提交 previous frame；`BasicTrackingPipeline` 只在 accepted commit 后调用 `motionPrior_.notifyFrameAccepted(*frame, acceptedPose)`。
- 第二处修正：`PriorPoseFineAlignerOptions::fallbackToInitialPoseOnLargeUpdate` 默认改为 false；large internal ICP update 不再静默返回 poseUpdate=0 的 initial pose。
- 第三处修正：新增 `adoptPclGicpOnLargeInternalUpdate` 受控 fallback。PCL/GICP 仍不全局采用；只有内部 ICP large-update、已有 PCL/GICP 候选通过 gate，且 reference 允许 large-update recovery 时才采用。
- 第四处修正：`ReferenceResult::supportsLargeUpdateRecovery` 标明当前 reference 是否是 grounded reference。`TrackingFusionSurfaceMap` 仅对实际选中的 mesh / TSDF raycast / guide-frame / map-projective reference 置 true；point-map fallback 保持 false，避免后段 drift 被 raw point-map + GICP 接上。
- 验证通过：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 曾用 `phase135_tsdf_adopt500_algPara.json` 做同配置验证：frame 2 PCL/GICP adopted 后不再停在 identity，但 frame 19 也会被 late PCL/GICP 接上并放大尾段误差。随后增加 reference-grounded gate，point-map fallback 不再触发 large-update PCL recovery。
- 最终保留在固定 `current_v3` 的 run 使用标准 `SlamSample/algPara.json`，未刷新 `legacy_compare`。命令为：`SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 30 70 D:\code\slam-refactor\SlamSample\algPara.json v3-smoke phase139_default_grounded_pcl 60000`，退出码 0。
- 最新 smoke 摘要：`loadedFrames=21 / processedFrames=21 / frameStatus=0 / frameCompleted=true / historySize=18 / mapFrames=18`；validator `accepted=18 / rejected=3 / largeJump=3`；align summary `alignPclGicpCandidate=20 / alignPclGicp=1 / alignLargeUpdateReject=3 / alignInitialFallback=0`。
- 最新 pose 对齐：frame 2 V3 与 legacy 的平移差约 `0.16mm`，frame 3 约 `1.68mm`；`1-5` 平均差约 `0.83mm`，`1-12` 平均差约 `2.05mm`。后段仍失败：frame 18-21 平均差约 `27.18mm`。
- 最新点云 / mesh 输出在 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`：`TrackingV3IdentityPointCloud.ply`、`TrackingV3InitialPosePointCloud.ply`、`TrackingV3RefinedPosePointCloud.ply`、`TrackingV3PointCloudSurfaceMap.ply`、`TrackingV3OctreeTsdfFusionMesh.ply`。本轮未生成点云对比图。
- 最新 mesh 指标：`TrackingV3PointCloudSurfaceMap.ply` 为 `1,904,469` vertices / PCA `26.167 x 19.057 x 9.618mm`；`TrackingV3OctreeTsdfFusionMesh.ply` 为 `16,480` vertices / `30,592` faces / PCA `27.195 x 15.833 x 10.487mm`。
- 当前结论：Stage 139 early pose 修正有效，但整段 continuous fusion 未达标；后续应继续查 frame 14-18 的 guide / map-projective pose-step gate 与 point-map fallback 仲裁，而不是全局启用 GICP 或 TSDF adoption。

## 2026-05-19 Stage 139 extended 0..400 smoke

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:verification-before-completion` 和 `planning-with-files-zht`；开始前已检查 `git status --short --branch` 并重新读取必需上下文文件。工作区已有多处阶段性修改，本轮不回滚、不提交、不推送。
- 已确认 `SlamSample` 的运行口径：命令行传入 `startIdx=0 / endIdx=400`，内部仍按 `step=2` 读取；当前 hardcoded `pauseIdx=1060` 大于本轮约 201 帧输入，因此不会触发 Pause。本轮没有修改 C++ 算法代码。
- 验证构建：`cmake --build dist/build/x64 --config Release --target SlamSample` 退出码 0。
- 已安全清空固定生成目录 `D:\code\slam-refactor\dist\tracking-v3-smoke40\legacy_compare` 与 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3`，保留 `dist/build`、`dist/bin`、`dist/include`、`dist/lib`。
- legacy run 命令：`SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 400 D:\code\slam-refactor\SlamSample\algPara.json finish legacy_compare_0_400_worldrt 300000`，环境为 `SLAM_SAMPLE_EXPORT_MESH=1 / SLAM_SAMPLE_ENABLE_VTK=0 / SLAM_SAMPLE_PRINT_PARAMS=0`，退出码 0。
- legacy 输出：`FinalFusionFront.ply`、`LegacyWorldPoseDiagnostics.csv`、`LegacyWorldPoseSummary.json`、`LegacyFramePoseDiagnostics.csv`、`log_legacy_compare_0_400_worldrt_2026-05-19_07-58-33.log`。
- legacy 指标：`FinalFusionFront.ply` 为 `106,118 vertices / 202,666 faces / PCA 69.724 x 54.299 x 29.838mm`；world RT 为 `rows=201 / poses=176 / missing=25 / cumulativeTranslationMm=330.688 / maxStepTranslationMm=8.069`；`ICP_SUMMARY attempted=197 / success=176 / failure=21 / successRate=89.34%`。
- V3 run 命令：`SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 400 D:\code\slam-refactor\SlamSample\algPara.json v3-smoke phase139_v3_0_400 300000`，退出码 0。
- V3 输出：`TrackingV3IdentityPointCloud.ply`、`TrackingV3InitialPosePointCloud.ply`、`TrackingV3RefinedPosePointCloud.ply`、`TrackingV3PointCloudSurfaceMap.ply`、`TrackingV3OctreeTsdfFusionMesh.ply`、`TrackingV3PoseDiagnostics.csv`、`TrackingV3ReferenceDiagnostics.csv`、`log_phase139_v3_0_400_2026-05-19_07-59-46.log`。本轮未生成点云对比图。
- V3 指标：`processed=201 / historySize=45 / validator accepted=45 / rejected=156 / fusion integrated=40`；`TrackingV3OctreeTsdfFusionMesh.ply` 为 `53,384 vertices / 99,444 faces / PCA 38.253 x 25.295 x 18.471mm`；refined path 为 `124.290mm`。
- 长段结论：V3 40 帧段看起来接近后，0..400 扩展段暴露出明显差距：legacy 同段保留 176 个 world RT，而 V3 只 accepted 45、TSDF 只融合 40。Stage 139 仍保持 `in_progress`，下一步应查长段 rejected 156 帧中的 `highResidual=116 / largeJump=30` 与 reference 退回 point-map 的关系。

## 2026-05-19 Stage 139 0..400 alignment and summary-field update

- 本轮继续使用 `superpowers:using-superpowers`、`superpowers:systematic-debugging`、`superpowers:executing-plans`、`superpowers:verification-before-completion`、`cpp-pro` 和 `planning-with-files-zht`；开始前已重新读取必需上下文文件，执行 `git status --short --branch`，并运行 `session-catchup.py`。工作区已有阶段性修改，本轮不回滚、不提交、不推送。
- 代码侧已完成上一轮诊断补强：`NullTrackingMetricsSink` 现在保留逐帧 `TrackingFrameSummary`；`TrackingV3PoseDiagnostics.csv` 新增 `frameSummaryEvent / frameSummaryStatus / frameSummaryAccepted / frameSummaryPriorSource / frameSummaryReferenceSource / frameSummaryDecisionReason`，用于区分临时 refined pose 与真正 committed/accepted 的 V3 frame。
- 默认 reference rescue 已回到保守口径：`allowTsdfRaycastReferenceRescue=false`、`allowGuideFrameFusionRiskRescue=false`；`SlamSample` 增加 `trackingV3.reference.allowTsdfRaycastReferenceRescue` JSON 读取；contract test 已覆盖默认不 rescue、显式配置才允许 TSDF raycast rescue 的行为。
- 已重新构建并验证：`cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample` 退出码 0；`dist\bin\Release\TrackingV3ContractTest.exe` 退出码 0；`git diff --check` 退出码 0，仅有当前工作区既有 LF/CRLF warning。
- 已在固定 `current_v3` 目录重新跑 V3 only 0..400：`SlamSample.exe D:\Data\output260128_CastModel_bareEquip_01\Upper 0 400 D:\code\slam-refactor\SlamSample\algPara.json v3-smoke phase140_v3_0_400_summary_fields 300000`，环境为 `SLAM_SAMPLE_EXPORT_MESH=1 / SLAM_SAMPLE_ENABLE_VTK=0 / SLAM_SAMPLE_PRINT_PARAMS=0`，退出码 0。
- 最新 V3 0..400 指标：`processed=201 / historySize=45 / validator accepted=45 / rejected=156 / TSDF eligible=40 / integrated=40`；pose CSV 中 `frameSummaryAccepted` 为 `45` 个 accepted、`156` 个 rejected；rejected 的 summary reason 主要为 `9`，表示可恢复拒绝后没有 ReLOC recovery。
- 最新 reference summary：`pointMapFallback=181 / guideFrameReference=20 / tsdfRaycastReference=0 / tsdfRaycastCandidate=159 / tsdfRaycastRejectLowSource=143 / tsdfRaycastRejectQuality=12 / tsdfRaycastRejectPointMapBetter=4 / guideRejectFusionRisk=104`。
- 最新点云仍只生成 PLY，不生成对比图：`TrackingV3OctreeTsdfFusionMesh.ply` 为 `53,379 vertices / 99,444 faces / PCA 38.253 x 25.295 x 18.472mm`；`TrackingV3PointCloudSurfaceMap.ply` 为 `4,579,757 vertices / PCA 38.518 x 25.092 x 18.145mm`。
- 已生成逐帧对齐表 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\V3VsLegacyWorldPoseAlignment_0_400.csv` 和断点清单 `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\V3VsLegacyWorldPoseBreakpoints_0_400.md`。
- 对齐表结论：legacy world RT + V3 refined common rows 为 `176`，其中 V3 accepted/committed common rows 只有 `38`；平均 anchor-relative translation delta 为 `26.097mm`，accepted rows 平均仍有 `22.159mm`；首个 `>5mm` 断点在 frame `6` / source `10`，首个 `>20mm` 断点在 frame `31` / source `60`，后段最大相对偏差到 frame `200` / source `398` 的 `54.984mm`。
- 当前阶段判断：Stage 139 仍未完成；下一步应进入 C++，优先处理长段里 guide 因 fusion-risk 被长期拒绝后，point-map fallback 仍以高 overlap 支撑错误临时 refined pose、但无法形成 committed history 的问题。

## 2026-05-19 Stage 139 reference-aware validator / map-projective rescue experiment

- 本轮新增 C++ 代码：`ValidationInput` 携带 `ReferenceResult`，`SurfacePoseValidator` 可区分 grounded reference 与 raw point-map fallback，`SlamSample` 读取并打印 `maxUngroundedReferencePoseUpdateMm / Rad`，`TrackingFusionSurfaceMap` 增加 `allowMapProjectiveReferenceRescue` 受控开关，契约测试覆盖新增边界。
- 已验证默认配置不受影响：标准 0..400 仍为 `accepted=155 / rejected=46 / historySize=155 / mapFrames=155 / TSDF integrated=148`，说明 validator gate 默认关闭没有破坏主线。
- 已完成两次反证：其一，默认开启 ungrounded reference gate 会把 0..400 压到 `accepted=6`，明显打断 history；其二，`allowMapProjectiveReferenceRescue=true` 的受控实验只得到 `accepted=113 / mapProjectiveReference=57 / pointMapFallback=45`，TSDF mesh 缩到 `109,334 vertices / 204,443 faces`，不如标准默认 run，因此 rescue 不能默认化。
- 本轮结束时，`current_v3` 已恢复为标准默认配置输出，并重新生成 0..400 对齐 CSV / 断点清单，作为后续继续诊断的基线。
