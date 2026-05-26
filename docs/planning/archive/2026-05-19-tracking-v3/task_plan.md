# B 层内部一致性验证计划

## 目标

围绕 DirectImpl grouping / pair 策略，先完成不依赖高精度参考 PLY 的内部一致性验证：

- group-pair 有效约束图：确认约束覆盖关键闭环，而不是只集中在局部。
- pair 质量统计：汇总 `validPairs`、`validWeight`、`validGroupPairs`、`errPerWeight`。
- 稳定性统计：多轮运行比较 `finalError`、`ICP successRate`、`relocFailure` 的方差/标准差。

## 阶段

| 阶段 | 状态 | 内容 |
|---|---|---|
| 1 | complete | 检查现有 C++ 诊断与 PowerShell 汇总脚本是否完整 |
| 2 | complete | 补齐脚本解析、汇总、Markdown/CSV 输出 |
| 3 | complete | 编译 SlamSample 并运行 smoke，验证新诊断日志出现 |
| 4 | complete | 运行多轮 no-cap / cap80 / bandTopK 内部一致性实验 |
| 5 | complete | 生成报告并更新验证文档 |

## 结果位置

- 实验目录：`D:\code\slam-group\dist\experiments\20260429_172418`
- 报告：`D:\code\slam-group\dist\experiments\20260429_172418\report.md`
- 文档更新：`docs/plans/2026-04-29-grouping-validation-and-experiment-plan.md`

## 当前假设

- 不修改 `SlamSample.exe` 命令行参数；实验差异通过已有环境变量控制。
- 当前重点不是短期参数微调，而是验证 pair 策略是否保留足够约束覆盖与稳定性。
- 如果脚本或日志字段不完整，优先补工具，不先扩大实验规模。

## 下一阶段：内部算法提升

| 阶段 | 状态 | 内容 |
|---|---|---|
| 6 | complete | 补 group 数量口径诊断，区分 TeethScanGrouper 分组数和约束图连通分量 |
| 7 | complete | 实现 `cap80 + group graph protect`，过滤后候选 group-pair 图有断裂风险时补回关键 pair |
| 8 | complete | 实现 long-range 保底实验开关，避免远距离闭环候选被一刀切删光 |
| 9 | complete | 增加质量感知筛选实验入口，不继续只做 70/80/90 阈值微调 |
| 10 | complete | 编译与 smoke 验证新增诊断和策略日志 |
| 11 | complete | 运行 `no-cap / cap80 / cap80-longrange / quality-v1` 各 3 轮内部质量实验 |
| 12 | complete | 基于 3 轮内部指标设计并验证 `quality-v2`，结果不达预期，暂停 |
| 13 | complete | 基于 `quality-v1` 设计并验证 `quality-v1-guard`，低候选邻接度保护未触发，暂停 |
| 14 | complete | 实现并验证 `quality-v1-bridge`，删除 `>80mm` pair 后保持连通，内部指标优于同批 `quality-v1` |
| 15 | complete | 对 `quality-v1-bridge` 做 5 轮扩展验证，发现不稳定，暂停默认化 |
| 16 | complete | 补有效约束图质量诊断：valid degree、low-validWeight group、group-pair errPerWeight 分布 |
| 17 | complete | 基于有效约束质量实现 lowWeight + highErr group-pair 运行时过滤实验开关 |
| 18 | complete | 对 `quality-v1-runtime-filter` 做 5 轮扩展验证，正向信号复现但仍不能默认化 |
| 19 | complete | 运行 `no-cap / cap80 / quality-v1 / quality-v1-runtime-filter` 5 轮大矩阵验证，runtime hard delete 反证 |
| 20 | complete | 实现 runtime downweight，并验证 downweight32 / downweight8，结论为有内部误差信号但不能默认化 |
| 21 | complete | 将 runtime downweight 从首轮一次性判断升级为持续性判定，并验证 stable8，结论为不能默认化 |
| 22 | complete | 基于有效约束质量设计 long-range aware 降权保护并验证 stable8LR，结论为不能默认化 |
| 23 | complete | 设计并验证 role-aware 约束策略：区分 local support、bridge、long-range closure，结论为诊断有价值但策略不能默认化 |
| 24 | complete | 设计并 smoke 验证降权恢复机制，结论为每轮动态改变降权集合会破坏 tracking 稳定性，暂停 |
| 25 | complete | 将质量门槛前移到 pair 生成阶段并验证 weight-floor-v1，结论为不能默认化 |
| 26 | deferred | 基于逐帧 ICP_METRIC 做 tracking/reloc 失败段诊断；这是后续 tracking/reloc 稳定性大阶段，不在当前优化器误差阶段继续解决 |
| 27 | complete | 4 个 reference PLY 已提供；外部 PLY 对比工具链已支持 2.0-sigma 粗差剔除、点数阈值和 reference 目录自动对比；已完成 4 策略 × 3 轮外部几何精度矩阵 |
| 28 | complete | 复用已保存 PLY，对用户替换后的 teeth-only reference 重新计算外部误差；结论为牙齿-only R2S 口径更支持 `cap80`，稳定性折中仍看 `downweight8` |
| 29 | complete | 对齐第三方软件偏差统计口径；已新增 Open3D 面片距离脚本并重算策略矩阵，当前更可信结论为 `downweight8` 最优 |
| 30 | complete | 围绕 `downweight8` 做 3 轮复验矩阵；Open3D 面片距离收益未稳定复现，本轮 `cap80` 在外部几何和日志稳定性上更优 |
| 31 | complete | 实现 pair 策略从 `algPara.json` 参数化读取，并验证 `cap80 / downweight8` 均能通过 JSON 配置生效 |
| 32 | complete | 进入 tracking / ReLOC 失败段诊断阶段；补齐 frame-level `ICP_METRIC / RELOC_METRIC / RELOC_CANDIDATE`，完成 500 帧无 Pause 实验，并确认主根因为 particle 初值质量与 ReLOC 候选可信度不足 |
| 33 | complete | 验证并撤销 TrackInitGuard fail-fast；结论为能识别坏初值但未改善 tracking，且增加 ReLOC 压力，不默认化也不继续调阈值 |
| 34 | complete | 分阶段推进 tracking ICP 与 ReLOC；先聚焦 `initSource=particle && reloc=false` 的 tracking ICP，验证 particle 初值质量是否为首要卡点 |
| 35 | complete | 迁移规划文件到 `docs/planning/`，解除 `.gitignore` 对 `docs/` 的忽略，并补充仓库内约定说明 |

## 2026-05-12 新阶段：激进 tracking 重构可行性评估

### 目标

在不直接写实现代码的前提下，基于 `D:\code\slam-refactor` 当前仓库和 `docs/` 既有文档，评估 standalone tracking / tracking_v3 激进重构的可行性，输出两个月长周期项目计划、风险清单、验证策略和第一阶段任务列表。

### 边界

- 默认接受“允许激进重构，领导已默许”的前提。
- 不回到保守修补旧 tracking 主链路，除非文档或仓库事实给出强反证。
- 本轮只做评估和规划，不改 C++ 实现代码。
- 规划文件只维护在 `docs/planning/` 下。

### 阶段

| 阶段 | 状态 | 内容 |
|---|---|---|
| 36 | complete | 加载并使用 `superpowers` 与 `planning-with-files-zht`，恢复现有规划上下文 |
| 37 | complete | 阅读 standalone tracking refactor、tracking overview、tracking refactor thoughts、tracking/ReLOC 诊断等核心文档 |
| 38 | complete | 形成激进重构可行性判断、保留/废弃边界与两个月分阶段计划 |
| 39 | complete | 写入本轮关键发现、风险清单、第一阶段任务清单 |
| 40 | complete | 向用户输出结论，并明确待确认问题 |
| 41 | complete | 收到并落实新约束：API 不变、raycast 可替换、worker/manager 可被 pipeline 替代、KLT 替代粒子、预留持续全局优化、ReLOC 冻结、nlohmann include、先概要设计画图 |
| 42 | complete | 重写主计划文档并嵌入 Mermaid 概要设计图、两种全局优化模式和模块边界 |
| 43 | complete | 进入概要设计阶段，输出更细的模块流转图与接口草案，然后再开始实现 |
| 44 | complete | 细化 `tracking_v3` 目录结构、接口文件清单、单帧时序图、OptimizationScheduler 事件流和第一批 runner 骨架任务 |
| 45 | complete | 处理 VSCode Markdown Preview 未渲染 Mermaid 的反馈：确认围栏语法正确，并在概要设计文档顶部补充 VSCode 预览说明 |
| 46 | complete | 按用户新增约束复审概要设计：CUDA 运行、LK 优先、统一负数返回码、旧日志复用 |
| 47 | complete | 更新激进重构主计划和 Tracking V3 概要设计，补齐 `ComputeBackend`、`TrackingStatusCode`、日志策略和第一批任务顺序 |
| 48 | complete | 接收并阅读 `docs/planning/2026-05-13-tracking-v3-architecture-review.md` 架构评审报告 |
| 49 | complete | 将评审意见初步同步进主计划和概要设计：第一阶段 CUDA 接口、LK 命名、返回码 adapter、日志 schema、OptimizationScheduler 边界、ReLOC 冻结风险 |
| 50 | complete | 根据用户澄清修正 OptimizationScheduler 边界：第一阶段只保留接口和 `00/01/10/11` 模式语义，不触发优化；允许第二阶段只读式 ReLOC top-k 导出 |
| 51 | complete | 完成第一阶段第一个可提交小任务：`TrackingStatusCode`、`TrackingResult<T>`、`RetVal` adapter、`TrackingTypes` 草案与 `TrackingLogSchema.md` |
| 52 | complete | 实现 `FrameResidency` / `ComputeContext` 之外的 `ComputeBackend`、`CpuBackend`、`CudaBackend` 占位与 CPU fallback 日志边界 |
| 53 | complete | 实现 `OptimizationScheduler` 空实现：保存 `00/01/10/11` 模式，记录 accepted/risk/finish/stop 事件，不生成优化请求 |
| 54 | complete | 实现 `ScanLifecycleStateMachine` 最小状态转换契约：保持 public API 语义映射，不触碰 `SlamInterface` 对外接口 |
| 55 | complete | 实现 `TrackingFacade` 内部薄壳：封装生命周期状态机和 OptimizationScheduler，不挂接现有 public API |
| 56 | complete | 实现 `FrameBundle` 最小数据外壳：声明 CPU/GPU view 与 residency 字段，不接入旧 `ptrScanData` |
| 57 | complete | 实现 `FrameIngressStage` 最小入口：从 CPU view 构建 `FrameBundle`，暂不依赖旧扫描数据类型 |
| 58 | complete | 实现 `TrackingSession` 最小骨架：串接 `FrameIngressStage`，暂不接 reference / prior / ICP |
| 59 | complete | 实现 `ReferenceProvider` 抽象和空 provider：定义 request/result/quality，不包装旧 raycast |
| 60 | complete | 实现 `MotionPriorEstimator` 抽象和空 estimator：定义 LK / Particle fallback 候选接口，不接具体算法 |
| 61 | complete | 实现 `FineAligner` 抽象和空 aligner：定义 alignment request/result，不包装旧 ICP |
| 62 | complete | 实现 `PoseValidator` 抽象和空 validator：定义 decision input/result，暂不迁移旧 residual/jump/resume/anchor gate |
| 63 | complete | 实现 `ReLOCAdapter` 抽象和空 adapter：只定义触发入口、结果类型和日志边界，不触碰 ReLOC 内部 |
| 64 | complete | 实现 `StateCommitStage` 抽象和空 commit：定义 accepted decision 到 frame record/history 事件的边界，不改旧 map/history |
| 65 | complete | 实现 `TrackingMetricsSink` 抽象和空 sink：定义 frame summary / stage log 边界，遵守 `TrackingLogSchema.md`，不新增刷屏日志 |
| 66 | complete | 实现 `FrameQualityEvaluator` 抽象和空 evaluator：定义 frame quality request/result，不接旧 mask/depth/normal 预处理 |
| 67 | complete | 实现 `PreprocessStage` 抽象和空 stage：定义 FrameBundle 到 preprocess result / frame quality request 的边界，不接旧预处理逻辑 |
| 68 | complete | 实现 `PoseInitializer` 抽象和空 initializer：定义 reference / prior / frame quality 到 selected init pose 的边界，不接旧 Particle 或 ICP |
| 69 | complete | 实现 `TrackingPipeline` 抽象和空 pipeline：定义单帧 pipeline 输入/输出和 stage 状态边界，不接具体算法 |
| 70 | complete | 为 `TrackingSession` 增加 pipeline 调用入口：串接 ingress 到 pipeline 边界，默认仍不接真实算法 |
| 71 | complete | 为 `TrackingFacade` 增加内部 frame processing 入口：只在 Running 状态转发到 session/pipeline，不改变 public API |
| 72 | complete | 实现 `GpuResourceManager` / `DeviceFrameCache` 空边界：只定义资源请求和缓存记录，不启用 CUDA 编译或 GPU 算法 |
| 73 | complete | 实现 `FrameHistory` 抽象和空 history：定义 V3 frame record append/query 边界，不改旧 history/map |
| 74 | complete | 实现 `InMemoryFrameHistory` 最小实现：仅保存 V3 frame record 供骨架闭环测试，不复用旧 history/map |
| 75 | complete | 实现 history-backed `StateCommitStage`：accepted decision 写入 V3 `FrameHistory`，不触碰旧 map/history |
| 76 | complete | 实现 `ResultPublisher` 抽象和空 publisher：定义 tracking result 发布边界，不接旧 success/fail callback |
| 77 | complete | 补齐 `OptimizationScheduler` started/finished 事件记录：仍只记录事件，不生成或执行优化请求 |
| 78 | complete | 检查当前 `SlamSample` 是否已可用带数据验收；补运行时 DLL 复制规则，运行一次生成点云并核对文件大小与包围盒 |
| 79 | complete | 修正 `SlamSample` PLY 产物命名：最终融合前台改为 `FinalFusionFront.ply`，后台场仅非空时导出，并同步实验 runner |
| 80 | complete | 为 `SlamSample` PLY 导出补充 `LogInfo` 点数、面数和 PCA 包围盒尺寸 |
| 81 | complete | 更新根部 `AGENTS.md`，明确 Tracking V3 激进重构姿态：旧链路仅作对比，不合理内部结构应大刀阔斧替换而非修补 |
| 82 | complete | 实现 Tracking V3 最小 `BasicTrackingPipeline` 组合骨架：只串接现有空 stage 和边界结果，不接旧算法 |
| 83 | complete | 实现 Tracking V3 默认组件装配容器：集中拥有空 stage、`BasicTrackingPipeline`、V3 history / scheduler / metrics / publisher，仍不挂接旧算法 |
| 84 | complete | 为 `TrackingFacade` 增加默认组件装配入口：Running 状态可直接执行默认空 pipeline，仍不挂接 `SlamInterface` 或旧算法 |
| 85 | complete | 实现 Tracking V3 runner 级最小内部入口草案：只驱动 `TrackingFacade` 默认空 pipeline 和 contract 数据，不读取真实扫描数据、不接旧算法 |
| 86 | complete | 实现 Tracking V3 contract runner 可执行入口：用独立 target 调用 `TrackingV3ContractRunner`，仍只跑合成 contract 帧，不读取真实扫描数据、不接旧算法 |
| 87 | complete | 暂停 runner sequence 扩展，补充 `SurfaceFrame` / `SurfaceMap` 数据模型与旧 `Octree` 替代策略设计：明确 `PointImage` / `RangeImage` 只在 adapter 边界出现，`Octree` 先作为 `LegacyOctreeTsdfBackend` |
| 88 | complete | 实现 Tracking V3 最小 `SurfaceFrame` / `SurfaceStorage` / `SurfaceMap` 契约：让逐帧 surface 数据和持久地图边界先落地，旧 `PointImage` / `RangeImage` / `Octree` 仍只在 adapter/backend 边界出现 |
| 89 | complete | 扩展 Tracking V3 contract runner 支持多合成帧 sequence：默认 smoke 改为 20 帧并取消公开单帧 runner 路径；验证 session counters、scheduler events、metrics / publisher 计数累计，仍不读取真实扫描数据、不接旧算法 |
| 90 | complete | 将 `FrameIngressStage` 从临时 `FrameBundle` 输入逐步迁移到 `SurfaceFrame` 契约：session / pipeline / preprocess / device-cache 边界改为消费 `SurfaceFrame*`，仍只做合成/adapter 边界，不接真实扫描数据、不接旧算法 |
| 91 | complete | 清理 `FrameBundle` 残留临时外壳：确认无生产链路依赖后删除旧 contract 测试和临时头文件，避免后续入口重新退回旧命名数据壳 |
| 92 | complete | 实现 Tracking V3 真实输入 adapter 边界草案：只在 adapter 边界接收旧扫描帧/owner token 并生成 `SurfaceFrame`，不挂接 `SlamInterface` 或旧 tracking 算法 |
| 93 | complete | 抽出 Tracking V3 帧源接口草案：统一 synthetic sequence 与 scanner adapter 输入，让 runner 不再手写 `FrameIngressInput`，仍默认 20 帧 smoke |
| 94 | complete | 丰富 Tracking V3 contract runner 的 frame source 诊断摘要：记录 source kind / exhausted / failure frame 等结构化计数，不增加默认 info 刷屏 |
| 95 | complete | 将 frame source 诊断字段同步到 `TrackingLogSchema.md` 和概要设计，明确 source summary 属于结构化摘要而非逐帧 info 日志 |
| 96 | complete | 将 contract runner 的 frame source 诊断从零散计数字段收敛为 typed `FrameSourceDiagnostics` 契约，保持 CLI 输出字段兼容 |
| 97 | complete | 把 `FrameSourceDiagnostics` 继续外提为可复用的 source metric/value 对象，便于后续 source、runner 和日志层共用同一 typed 诊断口径 |
| 98 | complete | 让 `SurfaceFrameSource` / runner / log schema 共享同一个 source diagnostics 取值 helper，减少后续各层对 `FrameSourceDiagnostics` 字段名的重复依赖 |
| 99 | complete | 将 source diagnostics helper 接入 runner summary 输出以外的结构化记录入口，为后续 `TrackingMetricsSink` 记录 `FrameSourceSummary` 做准备 |
| 100 | complete | 将 Tracking V3 run/session 级 summary 继续靠近真实入口：梳理 contract runner、facade、SlamSample 之间的最小接入点，不再扩展诊断小工具 |
| 101 | complete | 把 source-driven run loop 从 contract runner 抽到可复用 Tracking V3 runtime entry，供 contract runner 和未来 SlamSample 接入共用，仍不挂接旧算法 |
| 102 | complete | 将 `SourceDrivenTrackingRuntime` 接入 `SlamSample` 的真实数据 smoke 入口：`v3-smoke20` 读取 20 帧真实 EXR/PNG，构造 `SurfaceFrame`，通过 smoke accept pipeline 写入 V3 history/scheduler，并导出 source-frame identity 点云 PLY |
| 103 | complete | 从 smoke accept 进入 V3 pose/map 边界：实现 `PointCloudSurfaceMap` backend、pose 字段契约和 `surface-centroid-translation` 诊断 pose provider；`SlamSample v3-smoke20` 不再绕过 map 手工拼 source-frame identity 点云 |
| 104 | complete | 将诊断 centroid pose 替换为真实 tracking pose 链：新增 `SequentialSurfacePoseProvider`，真实入口按 LK 3D 刚体估计 / ordered 3D fallback / centroid last-resort 递推 pose，并用 20 帧 smoke 验证 V3 map 输出 |
| 105 | complete | 将 sequential pose provider 接入真实 pipeline 组合：新增最小 concrete stages，并把 `SlamSample v3-smoke20` 主路径切到 `BasicTrackingPipeline` 的 prior / initializer / fine aligner / validator / commit / map update 链 |
| 106 | complete | 将 `PriorPoseFineAligner` 从 pass-through 边界升级为 CPU 点云 ICP 精配准：首帧 bootstrap，后续 19 帧真实 smoke 进入 ICP 并输出 residual / overlap / corr / iteration |
| 107 | complete | 将旧输入帧 `PointImage::delete_island(frameIslandRange, frameIslandDist, frameIslandThre)` 迁入 V3 输入边界：新增 `SurfaceFrameIslandFilter`，在 `SlamSample v3-smoke20` 构造 `SurfaceFrame` 前更新 validity mask，并记录 raw/filtered/removed 清洗统计 |
| 108 | complete | 将 `SurfacePoseValidator` 从宽松接受升级为几何质量裁决：基于 residual / overlap / correspondence / frame quality / ICP pose update 设置最小拒绝与 summary 口径，仍不触发优化算法 |
| 109 | complete | 为 `PointCloudSurfaceMap` 增加有界采样 voxel nearest index，并将 `PriorPoseFineAligner` 的 ICP 最近邻查询改走 map index；真实 `v3-smoke20` 保持 20 帧 accepted 并输出 index summary |
| 110 | complete | 建立 V3 与旧链路同段 40 帧 smoke 对照口径，修正 `v3-smoke` 非 20 帧路径崩溃，并用 vertices / PCA bbox 判断当前 ICP 是否压扁扫描运动 |
| 111 | complete | 诊断当前 V3 “千层饼”错误：导出 identity / initial / refined 三种点云和逐帧 pose CSV，确认问题不是单纯 ICP 拉塌，而是当前 raw point-map 没有真实融合 |
| 112 | complete | 完成真实融合修正前的 pose sanity 收口，并把 V3 map update 从 raw point accumulation 推进到 `LegacyOctreeTsdfBackend` 旧 Octree TSDF 融合 adapter；40 帧 smoke 已同时输出 raw point-map 和 TSDF mesh，并保留旧链路同段对照 |
| 113 | complete | 收敛 V3 TSDF mesh 验收：确认 V3 不是单纯分辨率更高，而是仍有重复/层状 surface；主要差异来自 40/40 无差别融合、缺少 fusion eligibility、pose path 仍偏长和缺少旧链路帧间 inconsistent-depth 清理 |
| 114 | complete | 实现 Tracking V3 fusion eligibility gate：tracking accepted 帧继续进入 point-map/reference，但 TSDF backend 只融合低风险帧；40 帧 smoke 从 40/40 TSDF 融合降到 31/40，并输出 fusion eligibility summary |
| 115 | complete | 迁移旧链路 `deletePointsOfOutDepth` / `find_points_of_inconsistent_depth` 到 `LegacyOctreeTsdfBackend` adapter；40 帧 V3 TSDF area 从 `1166.276` 降到 `871.071`，但仍约为 legacy `453.587` 的 `1.92x`，连续融合验收未通过 |
| 116 | complete | 定位 V3 TSDF 仍偏厚的剩余差异：补 fusion frameset / space contribution 诊断，确认当前段不是 `isRayCastDelete` 或融合帧更多导致；主因转向 V3 pose path 仍偏长且 reference 仍是 raw point-map |
| 117 | complete | 建立可替换 map-to-frame reference 候选：`SurfaceCorrespondenceMap` 解耦 fine aligner，point-to-plane 作为候选但保守回落，TSDF mesh patch reference 先作为诊断候选；旧 `PointImage` 仍只在 adapter/backend 内，raycast 不作为默认方案 |
| 118 | deferred | PCL/GICP 与 mesh patch reference 已形成诊断反证；继续新增 registration 候选前先暂停，等待 reference request / predicted pose / map-to-frame reference 语义回正 |
| 119 | complete | 架构回正检查点：补齐 `ReferenceRequest` / `SurfaceMapReferenceRequest` 的 predicted pose、last accepted pose、prior/context 字段，`BasicTrackingPipeline` 改为先 motion prior 后 reference，并把 last accepted pose 传给后续帧 reference |
| 120 | complete | 实现 pose-aware reference provider 第二步：point-map reference 和 TSDF/mesh reference candidate 均消费 `frame + predictedPose` 计算质量；mesh adoption 默认关闭并记录 `meshAdoptionDisabled / meshReject*`，避免已验证回归进入主链路；暂不新增 registration 候选 |
| 121 | complete | 从 mesh nearest 候选转向 guide-frame projective reference：`ReferenceRequest` 携带 `lastAcceptedFrame`，`TrackingFusionSurfaceMap` 可用 `lastAcceptedFrame + lastAcceptedPose + predictedPose` 建立局部 projective reference；真实 40 帧 smoke 默认采用 21 次，未解决连续融合但有弱正向信号 |
| 122 | complete | 为 guide-frame/projective reference 增加风险控制：结合 pose step、fusion eligibility、legacy 对照指标收紧 adoption gate，避免上一帧局部 reference 带来漂移；40 帧 smoke 确认 guide adoption `21 -> 9`、max step `11.841mm -> 7.542mm`，但连续融合仍未通过 |
| 123 | complete | 从局部 guide-frame 继续推进到带地图一致性的 projective reference：已实现多帧 fusion-eligible map-projective reference cache 和诊断摘要；真实 smoke 反证直接默认采用会回归，因此默认保持诊断候选、不改变主链路 |
| 124 | complete | 有选择性回看旧链路 reference / raycast / fusion admission 原理，提取可迁移的 map-to-frame 语义和采用门槛，不把旧 `PointImage` / `RangeImage` 或 worker/manager 结构搬回 V3 core |
| 125 | complete | 在 V3 adapter 边界实现非默认 TSDF raycast reference 候选：从 `LegacyOctreeTsdfBackend` 暴露 view-pose raycast reference 诊断，40 帧同段确认 `tsdfRaycastCandidate=21 / Reference=0`，默认不替代 guide-frame 主链路 |
| 126 | complete | 第一阶段边界复核与 reference 诊断收口：`30..70 step=2` 固定段已输出 V3/legacy pose 对比和 `TrackingV3ReferenceDiagnostics.csv`，确认当前主问题是 V3 reference 仍主要落在 guide-frame / point-map fallback，而不是 view-pose TSDF raycast；后续“受控 adoption 并追求连续融合通过”已超出第一阶段严格边界 |

## 2026-05-17 阶段重划：第一阶段收口与第二阶段前置

### 结论

按照概要设计和架构评审，第一阶段的严格边界是“骨架替换 + 诊断统一 + 最小可跑逐帧闭环”。当前已完成或基本完成：

- public API 语义保持不变。
- Tracking V3 pipeline / session / facade / lifecycle / history / metrics / scheduler 边界已落地。
- `TrackingStatusCode` / `TrackingResult<T>` / 旧返回码 adapter / 日志 schema 已落地。
- CPU/CUDA backend、FrameResidency、ComputeContext、GpuResourceManager、DeviceFrameCache 占位已落地。
- ReLOC 仅做 adapter 边界，内部冻结。
- `LegacyOctreeTsdfBackend` 已把旧 Octree/TSDF 包在 V3 map backend 内，旧 `PointImage` / `RangeImage` 未进入 V3 core。
- 真实数据 smoke 已能走 V3 runtime、history、scheduler、TSDF backend 和离线诊断。

因此第一阶段不再继续以“调到肉眼连续融合通过”为目标。连续融合质量达标属于第二阶段前置：把现有 particle / raycast / ICP / ReLOC 真正包进新边界并校正 reference / pose 语义。

### 重新规划后的阶段

| 阶段 | 状态 | 内容 |
|---|---|---|
| 127 | complete | 第一阶段收尾提交准备：已确认 generated artifacts 未进入 git 状态；完成 `git status`、`git diff --stat`、`git diff --check`、`TrackingV3ContractTest` 构建与运行、`SlamSample` Release 构建；本阶段不再新增算法行为 |
| 128 | complete | 第二阶段前置设计小结：已新增 `docs/planning/2026-05-17-tracking-v3-phase2-reference-grounding-plan.md`，明确 Phase 2-0 目标、边界、验收口径、固定输出目录和 legacy 复用规则；本阶段不改 C++ 算法代码 |
| 129 | complete | Phase 2-0 诊断一：已逐帧对齐 `TrackingV3ReferenceDiagnostics.csv`、`TrackingV3PoseDiagnostics.csv`、`PoseComparison_30_70.csv`；确认 frame 2 首次出现非零差异，frame 3 成为首个实质分叉点，frame 13/14 进入第二次扩大段；本阶段只读分析，不改变主链路 |
| 130 | complete | Phase 2-0 诊断二：已检查 `LegacyOctreeTsdfBackend` / `FusionAttach::raycast_teeth` / 旧 `_projectGuid` 链路；确认 TSDF adapter 内部 guide 只是 ray marching 窗口，但 V3 guide 来源不等价于旧 TSDF `referFrame` 投影，且 `pointMapBetter` 口径不可比会压过 TSDF raycast |
| 131 | complete | Phase 2-0 修正一：修正 TSDF raycast reference 的 raw source valid hard gate、quality 口径和 point-map 对比口径；默认仍不全局启用 adoption，只允许受控候选实验 |
| 132 | complete | Phase 2-0 验收：已在固定 `current_v3` 与 `legacy_compare` 上执行 V3 only 对照；TSDF raw source-valid split 已落地，但 pose path、reference source、fusion eligibility、TSDF mesh 和肉眼连续性仍未达到默认 adoption 线，因此继续保持 adoption 关闭 |
| 133 | complete | 原始链路闭环复盘：确认 legacy 的 `referFrame -> projectGuid -> next raycast` feedback loop、guide 只是 search window、fusion admission 与 tracking accept 分离；V3 目前仍被 lastAcceptedFrame / point-map fallback 取代这条反馈环 |
| 134 | complete | 以 adapter 方式补回 raycast-reference history / guide-window state，并校正 `pointMapBetter` 的可比口径；固定段 smoke 显示 guide-window 稀疏问题已修复，但 TSDF raycast 后段 raw support 仍快速下降，因此仍不默认启用 adoption |
| 135 | complete | 基于 Stage 134 的 failure-source-valid 诊断，完成 TSDF raycast hard-gate / fallback 受控实验；adopt500 让 TSDF raycast adopted 增至 4，但 refined path 和 TSDF mesh 明显恶化，因此确认不能靠降低 hard gate 或默认 adoption 解决连续融合问题 |
| 136 | complete | 回到 reference source arbitration / pose validator / legacy pose update 语义对齐：已修正可恢复拒帧不应被 runtime 记为整段失败的 pipeline 状态语义；本阶段不宣称连续融合通过，后续继续保持默认 adoption 关闭下的有目的修正 |
| 137 | complete | 导出 legacy 逐输入帧 world RT reference：已增强 `LEGACY_FRAME_POSE` 日志和 `SlamSample` 收尾导出，刷新固定 `legacy_compare`，生成 `LegacyWorldPoseDiagnostics.csv` / `LegacyWorldPoseSummary.json` / `LegacyFramePoseDiagnostics.csv` 与 `FinalFusionFront.ply`；当前 30..70 step=2 共 21 个输入帧、20 个 accepted world RT，frameId 13 / sourceIndex 54 无 accepted pose |
| 138 | complete | V3 vs legacy world RT full compare：已为 `TrackingV3PoseDiagnostics.csv` 补齐 `initialR/refinedR`，重新跑固定 `current_v3`，生成 `V3VsLegacyWorldPoseComparison_30_70.csv`；确认 legacy RT 数学上成立，但 V3 在 frame 2/3 就已与 legacy 分叉，平均平移差约 `7.604mm`、平均旋转差约 `8.932deg` |
| 139 | in_progress | 基于 full RT compare 修正 V3 early pose / reference arbitration：已确认 `fallbackToInitialPoseOnLargeUpdate` 会把 frame 2 静默留在 initial pose，并实现受 reference-grounded gate 约束的 PCL/GICP large-internal-update fallback；0..400 标准配置当前为 `accepted=155 / TSDF integrated=148`，逐帧对齐为 `commonAcceptedRows=137 / acceptedAvgRel=15.825mm / maxRel=42.725mm`，说明 coverage 已改善但 pose 仍漂移；已加入 reference-aware validator 和 map-projective rescue 受控开关，但 ungrounded gate 与 rescue 实验均为负向，默认不启用；Stage 139 继续修正长段 reference/history grounding |
