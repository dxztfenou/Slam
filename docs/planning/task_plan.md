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
| 51 | pending | 下一步进入 `tracking_v3` 实现计划和代码骨架阶段；优化算法设计仍延后 |
