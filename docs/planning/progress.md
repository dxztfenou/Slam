# 粒子粗配准调参 — 进度日志

## 2026-05-21

- Equip2_01 baseline 带 PLY 输出重跑完成（`SLAM_SAMPLE_EXPORT_MESH=true`），输出 `AftOptFront.ply`（129,621 顶点, 244,576 面片, 6.7MB）。
- PLY 几何分析：
  - X span 59.6mm, Y span 55.8mm, Z span 36.2mm，轴比 1.07:1.00:0.65 — 典型牙弓尺寸，无扁平/拉伸
  - 无 NaN/Inf 顶点
  - 83.8% 唯一 0.1mm 桶 — 表面覆盖良好，无退化
  - 最大桶密度仅 6 点 — 无大规模重复
  - 与 4 月 27 日旧 PLY（166K 顶点）尺寸/形态一致
- **标定参数验证结论：Q 矩阵正确，点云无畸形。ICP 低成功率的瓶颈在 `ret7_no_correspondence`（fine ICP 对应点匹配失败），非标定问题。**
- AftOptBack.ply 导出为空（back field 无顶点），符合预期（realtimeReg 在 Equip2_01 上未完成一轮全局优化）。

## 2026-05-20

- 开始执行 `output260520_CastModel_Equip2_01` 与 `output260520_CastModel_Equip2_02` 的当前项目/此前项目 DLL 对比测试。
- 已读取现有规划文件并运行 session catchup；文档示例路径不存在，改用实际安装路径 `C:\Users\lenovo\.agents\skills\planning-with-files\skills\planning-with-files-zh\scripts\session-catchup.py`，无额外恢复输出。
- 本轮统计目标限定为 ReLOC 与 ICP 成功率差异；此前 DLL 仅替换运行目录中的 `Slam.dll`，不编译 `D:\code\slam-framework`。
- 已确认数据集实际输入目录在 `Upper` 下：`Equip2_01` 为 `0..624` 共 625 帧；`Equip2_02` 为 `0..723` 共 724 帧。
- 已完成当前项目 Release 构建：`cmake -B "dist/build" -S . -DCMAKE_BUILD_TYPE=Release` 与 `cmake --build "dist/build" --config Release --target SlamSample` 均成功。
- 已创建本轮对比运行目录：`dist\experiments-equip2-dll-compare\20260520_140424`。
- DLL SHA256：current `95F250C7AE65A794C40D28F01988C7422E5B93C6464C82A1BF47E73CD46E5973`，previous `80CF2B0BD45C7B1F842CDDA09254DD300B46B17625C23BD05D26F42B5E8E0C82`。
- 用户补充要求：Q 矩阵必须从 `D:\code\dentalscanserviceinterface\build\Release\res\scan\config\calibParams.yml` 中读取；不要暂停帧；不要输出点云。
- 已修改 `SlamSample.cpp` 支持通过 `SLAM_SAMPLE_CALIB_PARAMS` 读取 OpenCV YAML 中的 `Q` 矩阵；若未设置环境变量仍使用原硬编码 Q。
- 当前 `pauseIdx = 0`，并且 `SLAM_SAMPLE_ENABLE_VTK`、`SLAM_SAMPLE_EXPORT_MESH` 默认 false，本轮重跑会保持不暂停、不输出点云。
- 使用当前样例直接加载旧 `Slam.dll` 时曾因 `ConfigureTeethScanOptDirectImpl` 新旧签名不一致启动崩溃；本轮测试样例已改为只调用两边共有的最小接口，并通过 `slam.SetOptimizationMode(false)` 避免 9 参数新接口。
- 已完成 common-ABI + 标定 Q 四组最终运行，均 `ExitCode=0`：current/previous × `Equip2_01`/`Equip2_02`。
- 最终运行目录：`dist\experiments-equip2-dll-compare\20260520_140424\*_commonabi_calib`，汇总 CSV：`commonabi_calib_summary_v2.csv`。
- 约束验证：四组日志均包含 `Loaded camera Q matrix from calibration params`；`PauseTest` 计数为 0；`AftOptFront/AftOptBack/ExportPly/Saved point cloud` 计数为 0。
- 用户质疑 previous ReLOC 曾成功。复核旧 DLL 源码与日志后确认：旧 DLL 成功路径不写 `ReLOC success` 到 spdlog，而是 `printf("ICP check pass, update the refer frame!!!")` 到 stdout；此前只查 spdlog，漏统计了旧 DLL 成功。
- 已修正 previous ReLOC 统计：`Equip2_01` 仍为 `0/123`，`Equip2_02` 为 `4/151 = 2.65%`。当前项目 `Equip2_02` 为 `4/158 = 2.53%`，两者基本持平，current 略低 `0.12 pp`。
- 用户要求继续把 current 项目分别改成 small9 和 multi-candidate 复测。已确认控制方式：small9 只需 JSON `relocExternalTrialMode=1`；multi-candidate 需要 CMake `-DSLAM_RELOC_MULTI_CANDIDATE=ON` 且 JSON `relocMultiCandidateEnable=true`。


## 2026-05-16

- 已将性能测试规则同步到 `AGENTS.md`：`output260327_ yiguanshi/Upper` 的 ReLOC/Tracking 性能结论必须跑完整 `0..1444` 共 1445 帧；只要全量不崩溃，不能用短帧 smoke/probe 替代最终结论。
- 已明确 `SlamSample.cpp` 性能比较时不得通过 pause 触发全局优化；当前 `pauseIdx = 0`，四组全量日志中 `PauseTest/global_optimization` 计数均为 0。
- 已补回并使用 `RELOC_TIMING` 精确分段计时，避免继续用日志时间戳粗估 ReLOC 耗时。
- 已完成 1445 帧全量复测：baseline、SMALL9 串行、multi-candidate 串行、multi-candidate 外层 raycast 并行，全部 full run 正常结束。
- 全量 `RELOC_TIMING` 结果：baseline `89.482ms`，SMALL9 串行 `273.545ms`，multi-candidate 串行 `230.157ms`，multi-candidate 外层并行 `241.845ms`。
- 已追加 SMALL9 外层 trial 并行测试，日志到达末帧并确认 `parallel=true`；`RELOC_TIMING` 平均 `288.315ms`。
- 结论：外层并行没有提升计算效率。multi-candidate 外层并行比串行慢约 `5.08%`，SMALL9 外层并行比串行慢约 `5.40%`。
- 根因判断：`raycast()` 内部已使用 TBB 像素级并行，外层再并行候选/trial 会形成嵌套并行，增加调度、缓存、内存带宽与 octree 读竞争开销。
- 决策：`relocRaycastParallelEnable` 不建议默认开启；后续提速方向转为“减少完整 raycast 次数”，例如 SMALL9 稀疏预筛 Top1/Top2 或 multi-candidate 稀疏候选评分。

## 2026-05-14

- 已完成 yiguanshi 全量 `0..1445, step=1` 三方案各重复 3 次耗时测试，结果目录：`dist/experiments-reloc-runtime-0-1445-step1-repeat3/20260514_145248`。
- 已确认整体 wall-clock 平均耗时差异不大：baseline `140.67s`、multi-candidate-3 `144.00s`、small9 `144.67s`，但这会掩盖 ReLOC 过程自身变慢的问题。
- 已按 `RELOC_ATTEMPT -> RELOC_METRIC` 统计 ReLOC 过程级耗时：baseline `92.85ms`、multi-candidate-3 `222.16ms`、small9 `255.30ms`。
- 已按 success/failure 拆分：multi-candidate-3 success `265.7ms`、failure `220.0ms`；small9 success `272.6ms`、failure `254.8ms`。
- 已拆出 multi-candidate-3 五个阶段：S1 `55.2ms`、S2 `80.1ms`、S3 `44.0ms`、S4 `25.5ms`、S5 `17.7ms`。
- 已和用户确认：Hough top-1 是投票空间最高峰；Hough top-k 是前 k 个局部峰值，本实验 k=3。
- 已将并行耗时优化方案落盘到 `docs/planning/task_plan.md`，当前状态为 planned，尚未实施代码改动。
- 下一步若用户批准实施：先做 P0 `RELOC_TIMING` 精确计时日志，再分别做 P1 per-candidate RANSAC 并行化和 P2 candidate raycast 并行化。

## 2026-05-13

- 本轮目标已从 ParticleTrack 粒子参数转向 ReLOC attempt 成功率；明确不再继续从粒子参数方向调 ReLOC。
- 已基于 yiguanshi 高频 ReLOC 实验确认：ReLOC successRate 约 `3%~6%`，失败主因是 `fine_regist`，其次是 `refer_too_small`。
- 已明确代码边界：禁止修改 `src/ReLoc/**` 内部实现，只允许改 ReLOC 外部接口、调用逻辑、日志、参数入口和离线分析工具。
- 已新增方案文档：`docs/plans/2026-05-13-reloc-success-rate-improvement-plan.md`。
- 方案推荐顺序：先加外部诊断日志与 precheck observe，再做可配置 gate，最后才考虑外部多初始化/扰动候选；所有实验必须按 `RELOC_METRIC attempt/success/failure/successRate` 评估。
- 阶段 A 已开始实施：在 `src/Core/TeethSlam.cpp` 的 ReLOC 外部调用链新增 `RELOC_ATTEMPT / RELOC_FEATURE_RESULT / RELOC_RAYCAST_RESULT / RELOC_FINE_INPUT / RELOC_FINE_ICP_RESULT / RELOC_FINE_RESULT` 诊断日志；未修改 `src/ReLoc/**`。
- 已扩展 `tools/summarize_slam_logs.ps1` 解析 ReLOC candidateCount、selectedDelta 分位数、fine 输入 refer/curr 有效点、fine 失败 corr/overlap 等阶段 A 指标。
- 已记录 yiguanshi 数据集全量帧数：`D:\Data\output260327_ yiguanshi\Upper\` 共 1445 帧；阶段 A 后正式评估应优先逐帧输入 `0..1444` 全量帧，而不是只跑 500 帧。
- 阶段 B/C 已实现外部 precheck 与默认关闭 gate：新增 `relocPrecheckMode / relocSelectedDeltaMax / relocReferValidExtraMin / relocTriggerFailOffset`，默认 `0/-1/0/0` 保持历史行为。
- 已新增 `RELOC_PRECHECK` 日志与汇总字段，可统计 precheck action/reason、delta gate 与 refer gate 通过数。
- 已扩展实验脚本 case：`reloc-precheck-observe-dense`、`reloc-gate-delta150-dense`、`reloc-gate-refer-extra500-dense`、`reloc-trigger-earlier-dense`、`reloc-trigger-later-dense`。
- 阶段 D 暂缓：需先用 yiguanshi 1445 帧比较 B/C 的 success count、successRate 与失败簇影响，再决定是否做外部多初始化/扰动候选。
- 根据用户反馈已纠正方向：简单 gate 不能制造成功，主线改为外部 trial pose 扩展以提高 ReLOC 恢复能力。
- 已新增 `relocExternalTrialMode`，默认 0 不改变历史行为；mode=1 为 small9 外部候选扩展（原始候选 + yaw ±4/±8 + x/y ±2mm），逐个 raycast 后选择 referValid 最大者进入现有 ParticleTrack + fine_regist。
- 已新增 `RELOC_TRIAL` 与 `RELOC_TRIAL_BEST` 日志，并新增实验 case `reloc-expand-raycast-small9-dense`。

## 2026-05-09

- 阅读两篇诊断/思考文档，提取 ICP 失败与粗配准初值的因果链。
- 搜索 ParticleTrack 粗配准参数、调用链和可调项，整理为 findings.md。
- 更新 docs/planning 下的 task_plan.md、findings.md、progress.md。
- 与用户确认：参数硬编码需提取、失败帧场景未分类、需要帮忙搭 A/B 实验环境。
- 已将 `particleTrackPtAfterSample`、`particleCubeDistribution`、`particleDis`、`particleEllipsoid`、`particleTrackCorrDelRate`、`particleTrackDiagnostics` 打通到 JSON 配置。
- 已新增 `PARTICLE_TRACK_METRIC` 粗配准诊断日志，记录粒子数量、筛选数量、最优粒子和 residual。
- 已扩展 `tools/run_slam_experiments.ps1`，支持 `particle-baseline`、`particle-wide`、`particle-dense` 三个 A/B case。
- 编译验证通过：`cmake --build "dist/build" --config Release --target SlamSample` 成功，仅有既有 warning。
- 20 帧 smoke 通过：`particle-baseline` 正常运行，`PARTICLE_TRACK_METRIC` 从 frame 5 起出现。
- 已按计划执行 500 帧三组 A/B 实验，目录：`dist/experiments-particle-track/20260509_151259`。
- 三组均 `ExitCode=0`：baseline 21s，wide 20s，dense 20s。
- 结果显示：`particle-dense` 最优（ICP successRate 97.17%，失败 attempts 7）；`particle-wide` 明显劣化（ICP successRate 29.29%，RelocFailure 83）。
- 本轮结论：当前不应盲目扩大搜索范围，优先验证更密粒子/局部精细搜索方向。
- 已追加 dense 方向对照实验：`particle-baseline / particle-dense-1500 / particle-dense-7cube / particle-dense`，目录：`dist/experiments-particle-track-contrast/20260509_211355`。
- 四组均 `ExitCode=0`，duration 都为 20s。
- 结果显示：`particleDis` 变密本身就有效；`particleCube` 从 7 扩到 9 的收益不明显；`samplePoints` 从 1500 提升到 2000 的收益非常明显。
- 当前更新后的优先方向：保留 dense 路线，并追加 `particle-dense-7cube-2000` 验证最小有效改动组合。

## 2026-05-11

- 已新增 `particle-dense-7cube-2000` case，用于验证 7cube + denseDis + 2000 点是否能逼近 `particle-dense`。
- 已在数据集 `01 / 03 / 04` 上执行两组对照：`particle-dense` vs `particle-dense-7cube-2000`，每组 500 帧。
- `...02` 数据集 500 帧实验 1 秒内结束，表现异常，本轮不纳入结论。
- 跨数据集结果显示：`particle-dense` 在三个数据集上均优于 `particle-dense-7cube-2000`，平均 successRate 优势约 `+5.07%`。
- 更新判断：`particleCubeDistribution=[9,9,3]` 的收益在跨数据集条件下是稳定成立的，不再建议回退到 `[7,7,3]`。
- 当前建议：暂不急于扩大到 1000 帧，先将 `[9,9,3] + [1,1,0.05] + 2000` 作为默认候选继续推进。
- 已执行 `particle-dense` 在 `01 / 03 / 04` 三个数据集上的 `500` 帧 × `3` 轮稳定性实验。
- 数据集 `01` 稳定性最好：successRate `96.76% ~ 97.17%`，`std=0.19`。
- 数据集 `03` 存在中等波动：successRate `94.38% ~ 97.20%`，`std=1.19`。
- 数据集 `04` 波动最大：successRate `90.84% ~ 95.18%`，且第 3 轮出现 `relocFailure=2`。
- 更新判断：`particle-dense` 已可作为默认候选参数，但定版前仍建议针对 `04` 的退化段做补充分析，必要时补 1000 帧验证。
- 已完成 `04` 第 3 轮失败段调试：主失败模式不是 `no_best_particle`，而是粒子粗配准仍返回 success，但 fine ICP 落入 `corrCount=0 / overlap≈0` 的无对应点区域。
- 当前 root cause 判断：dataset 04 中后段进入对 overlap 更敏感的扫描区间，后段连续失败簇更像参考帧/可见区域退化，而不是单纯的搜索空间不足。
- 更新决策：1000 帧验证可以继续后置；下一步更值得做参考帧质量与失败簇前后 overlap 变化分析。
- 已继续完成代码层核查：`referFrame` 在 tracking 中由 raycast 直接覆盖 `_dataForTrack._referFrame`；ReLOC 路径若新 refer 太小会回退旧 refer。
- 已确认 fine ICP 的最终拒绝 gate 位于 `check_overlap_rate_and_Stable_after_icp_teeth()`，其核心依据是 correspondence 数和 overlap 阈值，而不是 ParticleTrack 的 success/fail 状态。
- 更新判断：dataset 04 的问题更像“referFrame 几何重叠退化 + fine ICP gate 拒绝”，不是单纯的粒子搜索不足。
- 已提取 `04` 第 3 轮失败簇前后窗口（220-224、225、239-243、244-251）的 `referValid/currValid/overlap/roughResidual` 变化。
- 新证据显示：`referValid` 始终固定为 `169600`，没有点数级退化；剧烈变化的是 `currValid`、`corrCount` 和 overlap。
- 更新判断：问题更像当前帧有效几何/可见区域突变导致与 referFrame 的 overlap 断裂，而不是 referFrame 本身变小或永久失效。
- 已形成 referFrame 局部质量/更新触发机制设计：推荐先实现“成功帧局部质量预警 + 失败后质量驱动 re-reference”的两阶段方案。
- 初始先只加 `REFER_QUALITY_METRIC` 诊断，不改行为；验证能否提前覆盖 `04` 的 `225` 与 `239-243` 脆弱区间，再启用 re-reference / ReLOC 触发。
- 已实现第一阶段 `REFER_QUALITY_METRIC` 诊断，挂在 `record_icp_frame_metrics()` 后，不改变 ICP gate、raycast、ReLOC 或位姿更新行为。
- 新诊断维护最近 8 个成功帧窗口，输出 `currValidRatioToRecent`、`overlapFix`、`overlapMove`、`roughResidualRatioToRecent`、`largeJump`、`qualityWeak` 和 `action=diagnose_only`。
- 构建验证通过：`cmake --build "dist/build" --config Release --target SlamSample`，生成 `Slam.dll` 与 `SlamSample.exe`。
- 04 片段 smoke 通过：`dist/experiments-refer-quality-04/20260511_164458`，`particle-dense` exit=0，日志出现 `REFER_QUALITY_METRIC`。
- 新证据：frame `100` 失败时 `currValidRatioToRecent=0.1850`、`overlapFix=0`、`overlapMove=0`、`qualityWeak=true`；frame `101/102` 虽然 ICP 成功，但 `currValidRatioToRecent=0.5489/0.6324`，仍被标记为 `qualityWeak=true`。
- 当前结论：该诊断能捕获失败帧和成功但脆弱的低局部质量帧，支持进入第二阶段“只在 qualityWeak 时尝试更保守的 re-reference / ReLOC 触发”。但阈值不能直接定版，因为早期 frame `4` 也会因 overlap 为 0 被标弱，需要后续基于全量 04 失败簇统计误报率。
- 已对 `dist/experiments-refer-quality-04/20260511_164458` 做 `qualityWeak` 覆盖率统计：125 个有 ICP 指标的帧中，成功 121、失败 4、`qualityWeak` 26。
- 4 个失败帧 `61 / 96 / 100 / 122` 全部被 `qualityWeak=true` 覆盖，失败覆盖率 `100%`；成功帧中有 22 个被标弱，成功弱标记率 `18.18%`。
- 更保守的 `weak && overlapFix < 0.08` 仍覆盖全部 4 个失败帧，同时成功弱标记降到 10 帧，成功标记率 `8.26%`。
- 最保守的失败后触发规则 `ret7 + qualityWeak` 或 `ret7 + hard_overlap_zero` 在当前样本中覆盖 4/4 失败帧，且不会影响成功帧。
- 成功帧预警规则若用“连续 2 帧 weak 且 overlapFix < 0.08”，只会标记 frame `66 / 109`，成功触发率 `1.65%`；若用“5 帧内 3 帧满足 weak+lowOverlap”，只标记 frame `109`，成功触发率 `0.83%`。
- 当前阶段结论：可以先实现失败后保守补救（`ret7 + qualityWeak/hardOverlapZero` 立即 ReLOC 或 re-reference），成功帧提前 re-reference 仍建议继续保持诊断，不宜马上改行为。
- 用户复核后认为该方案整体效果一般：它解释失败有帮助，但新增实时诊断和后续触发机制的工程收益不足以支撑继续推进。
- 已先回退 `REFER_QUALITY_METRIC` 相关 C++ 代码：移除 `record_refer_quality_metric()`、滚动窗口状态和 `REFER_QUALITY_METRIC` 日志输出；保留已有 `ICP_METRIC`、`PARTICLE_TRACK_METRIC`、粒子参数配置化和实验脚本。
- 文档保留该方案的分析结论，作为后续如果重新讨论 referFrame 局部质量机制时的参考，但当前不进入第二阶段触发实现。
- 用户明确：`02` 数据集暂不考虑；当前电脑较忙，先不做耗时测试，优先做第三项“最终 mesh 精度/完整度验证”。
- 已搜索并确认此前的精度对比工具仍在：`tools/compare_ply_to_reference.py`、`tools/compare_mesh_to_reference_open3d.py`、`tools/run_slam_experiments.ps1`、`tools/generate_experiment_report.ps1`。
- 本轮采用更可信的 Open3D 面片距离脚本 `tools/compare_mesh_to_reference_open3d.py`，以 teeth-only reference 的 `reference -> source` signed RMS / AbsAvg / `(90-10)/2` / Central80 为主指标。
- 已在 `01 / 03 / 04` 上重新导出 `particle-baseline` 与 `particle-dense` 的 `AftOptFront.ply`，实验目录：`dist/experiments-particle-mesh-quality-open3d/20260511_184017`。
- 已对 6 个输出 mesh 分别与 4 个 reference PLY 做 Open3D 面片距离对比，并生成 `mesh_compare_open3d_all.csv`、`mesh_compare_open3d_summary.csv`、`mesh_compare_open3d_deltas.csv`、`mesh_compare_open3d_overall.csv`。
- Mesh 结果：三数据集平均 R2S RMS 从 baseline `0.361497` 降到 dense `0.327897`，约 `-9.3%`；AbsAvg、`(90-10)/2`、Central80 也整体下降。
- 分数据集看：`03` 改善最明显（R2S RMS `-0.099665mm / -12.27%`），`01` 小幅改善，`04` 的 RMS/AbsAvg 略差但 `(90-10)/2` 略好。
- 当前结论更新：`particle-dense` 已证明能显著提升 tracking ICP successRate；最终 mesh Open3D 指标整体偏正向，但 mesh 精度收益还没有达到多轮稳定复现的定版证据强度。


## 2026-05-12：粒子 timing 与 successRate 帕累托分析

- 已完成全部 13 个历史 experiment 目录的 timing 数据提取（extract_timing.ps1），共计 30 行原始数据、25 行聚合数据。
- 已编译 xisting_timing_data.csv（30 行）和 xisting_timing_aggregate.csv（25 行）。
- 已完成 pareto_analysis.ps1 的完整实现（从 9 行 stub 扩展为 168 行），支持 baseline/dense 对比、帕累托边界标记和 markdown/CSV 双输出。
- 已对全部历史数据运行帕累托分析：preliminary_pareto.md（5365 字节）和 preliminary_pareto.csv（2354 字节）。
- **历史初步结论（已被下方受控计时最终结论 supersede）**：
  - dense 平均每帧多耗约 +0.73ms（AvgTrackMs），换取 +3.73% successRate。
  - 但 P95TrackMs 在 01/04 数据集上反而**降低**，说明 dense 的长尾更稳（失败减少→尾部耗时回归均值）。
  - Pareto 分析：27 个数据点中 26 个 dense 为 frontier，1 个 dominated（03 数据集某 run）。
  - 现有历史数据足以给出初步方向建议；正式定论需补充 idle-machine 受控计时实验。

### 进度状态总览

| 任务 | 状态 | 备注 |
|------|------|------|
| T1（case 定义核查） | **done** | 3/6 case 缺失已记录 |
| T2（case 配置实现） | **done** | pareto_analysis.ps1 完成 |
| T3（现有数据汇总） | **done** | 30 行 master CSV |
| T4（受控计时实验） | **done** | 14 轮×2 case×3 数据集，受控环境 |
| T5（多轮 Pareto 矩阵） | **done** | 84 行原始数据，8 行汇总 |
| T6（timing 提取验证） | **done** | t6-controlled-timing-summary.csv |
| T7（Pareto 分析） | **done** | t6-controlled-analysis.txt |
| T8（文档更新） | **done** | findings/progress/task_plan 同步更新 |
| F1（计划合规审计） | **APPROVE** | 全部护栏遵守 |
| F2（数据完整性） | **RESOLVED** | 初步产物 Dataset=unknown/基线非零 delta 问题已在受控数据中消除 |
| F3（可复现性） | **RESOLVED** | 最终矩阵有意仅用 2 个定义 case；中间 case 为探索性，不纳入最终结论 |
| F4（范围忠实度） | **RESOLVED** | preliminary_pareto.md 标记为历史；最终报告仅依赖 t6-controlled-* |

### 受控计时最终结论

- **数据集**: 01/03/04（02 排除），14 轮/case/数据集
- **Dense vs Baseline 汇总**:
  - 01: +0.798ms, +5.178% successRate
  - 03: +0.970ms, +3.972% successRate
  - 04: +0.929ms, +4.621% successRate
  - **总体: +0.899ms/帧, +4.59% successRate, gain=5.106 %/ms**
- **权威产物**: `t6-controlled-timing-summary.csv`（8 行，datasets 01/03/04/ALL）
- **初步/历史产物**: `existing_timing_data.csv`、`preliminary_pareto.csv`、`preliminary_pareto.md` 保留为参考，不作为最终结论依据

## 2026-05-12：后续测试计划补充

- 已制定下一轮 particle 参数测试计划：先复验当前默认 `particle-dense` vs 旧默认 `particle-baseline`，再按需探索 `particle-dense-1500`、`particle-dense-7cube-2000`、`particle-mid`。
- 已明确 ReLOC 不能沿用 ICP successRate 结论；下一轮需单独统计 `ReLOC attempt / success / failure / successRate / triggered frame ids`。
- 新候选判定规则：若 successRate 距 dense `<= 1%` 且 `AvgTrackMs` 比 dense 降低 `>= 0.3ms/帧`，可作为低耗时折衷方案。
- 继续排除异常 `02` 数据集，主矩阵仍使用 `01 / 03 / 04`。
- 已补充执行清单版：先跑 baseline/dense，再分别输出 tracking summary 与 ReLOC summary；dense 不退化后再加入 `particle-dense-1500`、`particle-dense-7cube-2000`，最后才考虑 `particle-mid`。

## 2026-05-12 — particle 分组实验计划执行

### Smoke 测试验证（20帧快速验证）

- 已修复 summarize_slam_logs.ps1 的两个问题：
  1. **Config 提取 bug**：原 Get-ConfigLabel 只能从日志行解析配置，无法识别 case 名称。已改为优先从父目录名（如  1_particle-baseline）提取 case 名。
  2. **文件选择 bug**：原脚本在 experiment 根目录执行时会错误包含 console.log，并漏掉实际的 log_YYYY-MM-DD_HH-MM-SS.log 文件。已改为只选择文件名符合 log_\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}\.log$ 模式的文件。
- Smoke 测试结果（20帧快速验证）：

| Config | ICP SuccessRate | RelocTriggered | RelocSuccess | RelocFailure |
|---|---|---|---|---|
| particle-baseline | 71.43% | 0 | 0 | 0 |
| particle-dense | 85.71% | 0 | 0 | 0 |
| particle-dense-1500 | 85.71% | 0 | 0 | 0 |
| particle-dense-7cube-2000 | 85.71% | 0 | 0 | 0 |
| particle-mid | 85.71% | 0 | 0 | 0 |

- **结论**：所有 case smoke 通过，下一步可进入完整 500 帧实验。
