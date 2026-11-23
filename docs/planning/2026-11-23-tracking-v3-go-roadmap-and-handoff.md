# Tracking V3 牙弓回环后续实施路线与接手提示词

**用途：** 将牙弓回环离线诊断、Tracking V3 产品路线，以及稀疏输入、验边、GPU 与 DSSI 的约束收在一个交接入口。阶段状态仍记在活跃计划和实测记录中。

**当前状态：** 产品路线为 P0 通过、P1 待执行。稠密诊断的 G0 已通过；G1/G2 同图数值对照和 G3 重融合同已有实测记录，但这不代表产品 P3/P4 已通过。产品工作应按 [活跃游标](task_plan.md) 和 [P0–P6 手册](2026-11-21-realtime-loop-closure-runbook.md)推进。下面的状态以 [最新实测记录](progress.md) 为准；较早方案正文中的待执行描述不能覆盖后续实绩。

## 目标与边界

目标是在真实无输入法向的稀疏牙扫中，可靠发现同牙面重访，独立验证跨时段约束，以后台位姿校正和配对重融消除可信的历史错层，并安全更新显示与导出。相似异牙和无回环扫描不得误触发纠偏；用户能继续扫描，最终导出与屏幕使用同一地图版本。

保持 V3 前端和牙科 TSDF。Cartographer 只借鉴短段子图组织，不引入整套 Cartographer。回环候选、独立几何验边、位姿图求解、配对重融、实时发布和宿主验收是不同门槛；求解器一致或图残差下降，单独都不证明牙面改善。

产品位姿门槛继续使用平移 5 mm / 旋转 5°。通过位姿门槛后，仍须按预登记的目标区几何改善量、保护区退化、覆盖损失、同向双层和负例误接纳门槛验收；没有重复性和预算依据的数值记为待定，不用台扫仪标称精度代替测量不确定度。

## 两条并行工作线

### 产品实时回环：按 P1–P6 推进

| 阶段 | 可落地工作 | 验收和分流 | 当前状态 |
|---|---|---|---|
| P0 基线 | 固定输入、标定、Release 工件、日志、源帧映射和性能计时；保留 V3/legacy 对照口径。 | 同策略重复；报告输入、accepted、world pose、融合帧、缺帧和哈希。 | 已通过。 |
| P1 稀疏入口 | 从 `groupcodedmultiline3d` 接入 packed XYZ/UV/可选颜色及 event/burst/标定引用；由 V3 自己拥有异步数据；共用帧构造器并保持 `InputFrameMat` 旧语义。先加原生稀疏 `SlamSample` 回放。 | 覆盖空输入、NaN、重复 UV、多 event、缓冲覆写后 XYZ/UV/ID 哈希稳定、旧入口兼容。随后以真实稀疏时序验证 source ID 对应的 accepted/world poses。仅模拟点表通过时记“入口通过，稀疏跟踪待证”。 | **下一步；产品游标待执行。** |
| P2 子图与可信验边 | 已接受观测按短扫段封存；保存 source→submap→局部位姿和唯一主归属，两个验边窗口不共享观测。先几何召回，后接可选 FCGF 召回/初值。ReLOC 成功仅是恢复事实，恢复边须经连续独立观测确认后才能成为 surface-revisit edge。 | 逐候选记录窗口、召回排名、双向覆盖、留出残差、空间分布、信息矩阵/可观测方向和接受/拒绝原因。真同牙正例有正确边；相似异牙与无回环负例零误接；弱方向不成为全秩强边。没节点回查 P1，没召回查索引，错牙查验边。 | 待 P1 数据与合同；已有详细方案。 |
| P3 位姿图 | 固定首锚、节点、顺序边、回环测量 Zij、权重、信息矩阵和因子 ID；图变量使用 SE(3)，明确坐标系、mm/rad、弱方向和断连处理。GTSAM 批量 LM 可作为首个外部对照；iSAM2 用相同因子前缀增量更新，并测试撤边。 | 同图比较 InternalPoseGraph、批量 LM、iSAM2；固定输入复跑，覆盖反向边、断连、误边撤销和无锚图。无锚分量不发布。只报告真正影响目标牙位的节点和边。 | 离线稠密 G1/G2 数值对照已通过；稀疏产品 P3 仍待 P1/P2。 |
| P4 配对重融 | 对同一接受帧、同一 TSDF 参数和后端，仅切换原 RT 与通过门槛的优化 RT；原 RT 网格、公共起扫锚区网格和优化网格分开保存。稀疏 TSDF 沿观测射线积分，未知间隙保持未知；CPU 小夹具核对 CUDA 位置积分语义。 | 固定参考、ROI、采样、截面及帧哈希；报告双向 P50/P95、双层间距、覆盖、保护牙位和跨弓标志。坏帧不能被删掉以改善分数；负例不出错牙校正。 | 冻结包的配对入口/合同可用；尚无跨病例产品几何通过。 |
| P5 后台安全换版 | 把检索、验边、求解和重建移出前端热路径。首版后台全量重建；在安全点以同一版本替换网格、删除集和显示位姿，游标之后尾帧恰好补一次，失败保留上一版。正确后才尝试脏块局部重融。 | 压测满队、慢求解、连续闭环、迟到结果、错边撤回、Pause/Stop/Finish/重启。旧层确实删除、续扫不长回旧位置、迟到旧版不能覆盖新版；局部重融须与全量结果等价。 | 待实施和验收；可先独立做并发合同。 |
| P6 DSSI 宿主验收 | 仅在 P4 几何与 P5 版本协议通过后，用隔离 DSSI 副本检查全量 chunk 同步/删除、显示、切颌、暂停续扫、结束回调及最终导出。 | 屏幕、扫描头、牙面和导出同版；慢 UI 期间增量完整补齐；续扫不会长回旧层。 | 最后阶段；本路线文档不授权部署。 |

详细接口、测试和验收命令见 [P0–P6 实施手册](2026-11-21-realtime-loop-closure-runbook.md)。方案取舍见 [Cartographer 子图与 iSAM2](../2026-11-21-realtime-loop-closure-options.md)。

### 稠密病例离线诊断：用已有冻结输入补几何证据

1. 保持 [550–680 G0 包](../../dist/go-compare-1535/frozen/manifest.json)只读。它用于复现已人工辨认的 614↔658 单边策略、全部自动边策略、旧解和 A/A，不用于推断稀疏输入产品质量。
2. 同图 G1/G2 已有独立诊断程序与结果：InternalPoseGraph、GTSAM 批量 LM、iSAM2 可按同一图对拍，LM/iSAM2 数值差处于记录容差内。四个原始 GTSAM 解均在 5 mm / 5° 位姿门槛被拒；因此“求解器结果一致”没有放行牙面纠偏。
3. G3 `SlamSample --go-refusion` 配对重融合同已通过，坏门槛分支不会产生可用后网格。可用 [G3 命令和验收矩阵](2026-11-23-go-mechanism-review-and-next-steps.md#implementation)继续新的冻结图实验，但不得重跑跟踪后拼接旧产物。
4. [长冻结包](../../dist/go-compare-1535-third-visit-full/frozen/manifest.json)提供 80389 局部样本和其反向纹理视角 1422–1427。80389 的指定稠密目标区配对分数改善，但 1422–1427 独立纹理法向误差恶化，全弓基本不变；结论限局部，不能接入产品或推广到整弓。
5. 同一长冻结包中的 17631 双层候选虽减少同向交点，却移走较准的一层并损失覆盖，已拒绝。33780 缺乏足够相机位姿支持，不能为少量局部射线移动整段相机。下一轮需要预登记的独立重复、真实同向双层阳性、相似异牙和无回环负例。

病例和标定路径是 `D:\Data\output2611211535\Upper` 与该病例自带的 `calibParams.yml`；几何参考为 `D:\Data\台扫数据\260522多个精度对比\锐利度0625.ply`。扩展冻结和结果都位于 `dist/` 生成目录，开跑前须检查目录存在并验证清单/输入哈希，不能把另一轮的网格、图或接受帧拼进来。测量流程和固定设置要求见 [PLY 台扫精度记录](2026-11-23-ply-reference-accuracy.md) 与 [用例模板](loop-closure-case.example.json)。

## 用户明确要求的技术约束

- 稀疏 XYZ 不随帧提供法向。不得制造恒定 +Z、伪造 N×1 深度图或因缺输入法向删帧；只有点到面 ICP 在目标局部按支持量估法向。点图过滤、显示和 TSDF 要分别验证无输入法向路径。
- Legacy FCGF 只用于候选召回和粗配初值；每条入图边独立验边。候选、ReLOC 成功、预测 RT 差都不是闭环证据。
- GPU 移植一次一个热点；同机器、同原始输入、同有效索引和候选，对照位姿、错边、牙面几何、传输和排队、峰值显存、前端 P95/P99 及回访到可见更新端到端时延。无端到端收益或拖慢前端就不迁移。
- 算法与输入合同先在 `SlamSample` 和 `TrackingV3ContractTest` 验；DSSI 只验库内无法覆盖的宿主显示、续扫与导出行为。
- GTSAM/iSAM2 是图求解后端，不是候选召回器或验边器。产品仅在有可信因子后讨论后端替换；只有证据证明批量求图是响应瓶颈，且 iSAM2 在同图几何质量相当时降低可见延迟，才进入生产构建。
- 不以全帧实时全局 ICP、整套 Cartographer、ReLOC accepted 即闭环、首先采用 DBoW2/Scan Context 或 EIBA、放宽跟踪阈值作为当前主线；不改 ReLOC 内部实现。

## 另列的实时性能路线

回环正确性与 25 Hz 前端性能要分开验收。另有 [Tracking V3 前端性能 P0–P6 计划](tracking-v3-frontend-latency/task_plan.md)，覆盖 CPU 八叉树融合成本、重访几何验证移出提交路径、变化块发布、下一帧参考等待、ReLOC/暂停预算与长跑验收。历史记录的 DSSI 用户复测为 22.56 Hz，长段吞吐未达标；不能把 GTSAM/iSAM2 等同为前端提速。

若测量证明全量重融才是瓶颈，再参考 [重融提速设计](../plans/2026-04-21-refusion-speedup-design.md)：保守 E-lite 空间分片优先，边界回退到已验证路径；D 两阶段融合暂缓，F 异步重融仅减少感知等待，不先当成计算加速。每项需独立 A/B 和几何一致性验证。

## 下一阶段的可执行顺序

1. **当前领取 P1。** 先做 packed XYZ/UV/ID 所有权合同、保持旧输入兼容，再实现原生稀疏 `SlamSample` 回放入口。
2. 先用本机模拟夹具验证接口：`D:\code\groupcodedmultiline3d\build\regression\crowns_noise\points.csv`、`plane\points.csv`、`step\points.csv`。它们是静态模拟点表，不是真实稀疏时序；`1535` 的 `calibParams.yml` 是该稠密病例标定，不能当作通用稀疏病例标定。
3. 构建并运行 `TrackingV3ContractTest --group frame-storage`、原有有序输入路径和 `SlamSample` 目标；若只通过模拟夹具，记录“入口通过，稀疏跟踪待证”，**不推进 P1 游标**。
4. 补入真实稀疏独立短序列后，确认 accepted/world poses 可由 source ID 回读，记录有效几何和哈希，再验收 P1。真实同牙/异牙/无回环标注和产品时延预算当前仍需补齐。
5. P1 后按 P2→P3→P4→P5→P6 顺序推进。各阶段只在自己的验收证据齐全后移游标；不得因下游工具存在、合同通过或视觉上有 PLY 就宣告牙面/产品验收通过。

本机测试命令以仓库当前配置为准：

```powershell
cmake --build dist/build/x64 --config Release --target SlamSample TrackingV3ContractTest
& dist/bin/Release/TrackingV3ContractTest.exe --group frame-storage
& dist/bin/Release/TrackingV3ContractTest.exe --group graph-optimization
```

若某合同组尚不存在，先实现测试分组再运行，不能把未知参数的退出码当作通过。真实稀疏回放命令也要随新入口一起定义；当前不预设尚未实现的 CLI 参数。

## 可复制的提示词

### 项目总目标

```text
目标：让 Tracking V3 在真实的无输入法向稀疏牙扫中，识别同牙重访并纠正已经融合的
历史双层；相似异牙和无回环扫描不触发校正，换版后可以继续扫描，最终导出与显示同版。

在 D:\code\slam-refactor 先读 AGENTS.md、docs/planning/task_plan.md、最新 progress.md
和 docs/planning/2026-11-23-tracking-v3-go-roadmap-and-handoff.md。按当前产品游标只领取
一个阶段；用同一冻结输入复用已有 G0–G3 证据，优先建立可信跨子图边，再做批量求图、
稀疏配对重融、安全换版和宿主验收。保留工作树已有改动。每阶段实测后报告验收证据、
阻塞项与下一阶段条件；缺少真实病例、标定或预算时标明待证。安装新依赖、部署 DSSI
或开放产品行为须在对应阶段另行明确范围。
```

### 当前可直接开工：P1

```text
请在 D:\code\slam-refactor 接手 Tracking V3 牙弓回环，按
docs/planning/2026-11-23-tracking-v3-go-roadmap-and-handoff.md
和 docs/planning/2026-11-21-realtime-loop-closure-runbook.md 执行。先读 AGENTS.md、
docs/planning/task_plan.md、docs/planning/progress.md 的最新记录，以及本路线文档。
保留当前所有未提交改动；开始前检查 Git 状态。仓库有 .codegraph 时按 AGENTS.md
先用 CodeGraph 定位代码关系。

本次只领取当前产品游标 P1：实现 groupcoded 稀疏 packed XYZ/UV/可选颜色输入的
拥有型存储与原生 SlamSample 回放；共用帧构造逻辑并保持旧 InputFrameMat 语义。
覆盖空输入、NaN、重复 UV、多 event，以及复用/覆写 SDK 源缓冲后 retained
XYZ/UV/ID 哈希不变；验证旧有序输入不退化。不得假设输入带法向，不得造 +Z 法向
或伪造深度图。点到面 ICP 仅在目标局部、支持足够时估法向；显示与 TSDF 也须能
验证无输入法向路径。

优先使用 D:\code\groupcodedmultiline3d\build\regression 下的
crowns_noise、plane、step 模拟 CSV 验接口；它们是静态点表，不是真实稀疏时序。
D:\Data\output2611211535\Upper\calibParams.yml 只属于该稠密病例，不能当作通用
稀疏标定。若没有真实稀疏序列，不要用稠密帧、注入 RT 或合成时序冒充稀疏跟踪通过；
准确记录“入口通过，稀疏跟踪待证”，保留 P1 游标待证。

运行与改动范围：构建 Release SlamSample 和 TrackingV3ContractTest；运行
TrackingV3ContractTest --group frame-storage 及相关 graph-optimization/旧入口回归。
实现原生稀疏 CLI 和对应测试，保持产品默认配置。算法只在 SlamSample/tests
验证；本次不做 P2 及以后阶段，不改 ReLOC internals，不安装或引入新的 GTSAM
产品依赖，不部署 DSSI，不发布产品行为。

把实现、构建和测试命令、各退出码、帧数/有效点数/accepted 与 world-pose 数、
源 ID 对应关系、输出路径和 SHA256 追加到 docs/planning/progress.md。只有真实
稀疏输入链路满足合同和前端 world-pose 验收，才把 P1 标为通过；否则明确区分
“入口合同通过”和“真实稀疏跟踪待证”，不移动产品游标。最后汇报改了什么、验证
结果、待补数据，以及进入 P2 是否具备条件。
```

## 交接检查

本路线只新增规划文档；没有修改活跃游标、默认配置、算法源码或 DSSI。此工作树已有其他未提交修改，提交或切分工作前须按 `git status` / `git diff` 单独审阅。所有 `dist/` 冻结包和网格都是本地产物，继续运行前核对清单哈希及其路径；不要假定它们会随 Git 分支长期保留。
