# 前端性能：源码依据与 legacy 参照

[分阶段实施手册](task_plan.md) · [验证记录](progress.md) · [legacy 性能报告](../../../../slam-framework/docs/2026-11-21-normal-fusion-latency.md) · [legacy skill 原件](../../../../slam-framework/.agents/skills/slam-ui-latency/SKILL.md)

## 实施后确认的边界

- P2 将普通验边延到批处理消费者。在线仍记录图代、顺序边与恢复事实。连续优化有即时消费者，沿用该模式的策略。
- P4 仅当 CUDA 是主参考且本帧已更新常驻参考时，CPU 八叉树才能在后台追齐。借用的 raycast 视图先复制所需数据；导出和 CPU 读回退通过排空拿到一致的图。P3 沿用 legacy 的变化块边界，块的 MC 提取由八叉树写者执行，发往 DSSI 的替换块和删除标记由独立线程合批。这样网格回调不与跟踪争用同一临界区。
- 在 DSSI 回放里，原入口同一线程先解码文件再执行 SDK，同源文件解码约 17 ms，导致核心具备 25 Hz 吞吐后宿主仍只有约 19.5 Hz。预读一个完整帧后宿主实测跟踪接近 25 Hz，VTK 绘制仍受取批节拍约束。实际设备的采集线程还会在 `startScan` 解码后同步调用 SDK；本地预读不会改变该线程。真机复测应同时记录采集、解码、SDK 入口、后台融合和 VTK。
- 位姿成功和可融合是两个判定。CPU 融合沿用“无有效输入不更新体积”的规则；后台和恢复投影只对明确的无有效点标记推进游标，独立计数，其他错误照常返回。首次需要旧式原生参考时，恢复投影仍可能同步补历史；长段要单独把这笔工作和特征计算分开观察。
- 最终长段的 CPU 融合队列未满且能排空，入口却被最长 12.56 s 的单帧处理和多次恢复阻塞。492 与 2233 的特征重定位主要等恢复图补齐；1813 没有触发特征重定位，不能把三处停顿归为同一原因。本轮先保住了正常扫描节拍和停扫输出，下一步分别验证恢复图追齐、连续失败时的重试节拍和 1813 的普通恢复路径。

## 正常扫描中为什么差到近四倍

legacy SDK 的同源 40 ms 回放在 445 个共同正常帧上达到 **输入 24.99 / Stage B 24.94 / 融合 24.91 Hz**。Stage A、Stage B、融合和显示分别处理不同帧，前三段工作 P50/P95 分别是 **21.5/25.9、23.0/30.1、17.1/21.3 ms**，融合完成时 `qTsdf=0`。阶段串起来可以超过 40 ms 单帧延迟，每 40 ms 仍可完成一帧。历史 DSSI 压测的输入到渲染返回 P95 是 148.0 ms，录制与本次不同。[legacy 入口分段](../../../../slam-framework/src/Core/TeethSlam.cpp#L1207)

V3 在 [SlamInterface](../../../src/Interface/SlamInterface.cpp#L793) 同步送入 [TrackingV3Runtime](../../../src/TrackingV3/Runtime/TrackingV3Runtime.cpp#L574)，持同一把锁执行跟踪、接受帧地图更新和周期整模提取。原 DSSI 0–487 帧 **488/488 接受，结果 6.69 Hz，牙面网格 1.34 Hz**。基线核心 113.52 ms/帧中，地图更新占 86.62 ms，八叉树原生融合占其中 63.48 ms，精配准只占 3.02 ms。GPU 已提供常驻参考，CPU 地图仍要更新。优先收回 CPU 更新和串行交接成本；仅加快 ICP 的上限很小。

## 按故障环节选择改动

| 已核对的代码行为 | 实施取舍 |
|---|---|
| [发布 JSON](../../../SlamSample/algPara.json#L149) 将 `legacyOctreeTsdf.codeNum` 设为 1，[原生融合核](../../../src/Fusion/FusionTsdf.hpp#L522) 用它限制 `tbb::task_arena`。legacy 对照配置未覆盖该项，[默认值](../../../../slam-framework/src/Parameters/Fusion/FusionParameter.cpp#L14) 取硬件并行度。 | P1 使用同二进制改变 arena 上限。解码、渲染、其他线程池同时存在，硬件并发数只是搜索上界。 |
| [调度器](../../../src/TrackingV3/Optimization/OptimizationScheduler.cpp#L568) 先 `publishSnapshot`，再走模式分支。`publishSnapshot` 含图代、顺序边、恢复观测、重访检测与验边。已存在快照满载后的 `needsResync`；[GraphFrameSnapshot](../../../src/TrackingV3/Optimization/GraphTypes.h#L67) 携带保留帧。 | P2 不提前从 `notifyFrameAccepted` 整体返回。先拆普通重访，保留必要图事实和恢复语义，按原图代补齐；复用现有回环验边接口。17–19 ms/帧是原同步调度路径的整体时间。 |
| [V3 实时网格](../../../src/TrackingV3/Runtime/TrackingV3Runtime.cpp#L597) 首帧和每 5 个接受帧提取一次整模，使用同一块号。legacy 从融合携带的变化集合提取 MC，[只发变化块](../../../../slam-framework/src/Core/TeethSlam.cpp#L6706)；DSSI 现有 V3 兼容分支会忽略 legacy 的全量同步和删块帧号。 | P3 借鉴变化范围和生产/消费边界。沿用公共 `ScanChunkMesh` 形状，成对修改 SDK 和 DSSI 对删除、恢复、合批的解释。legacy 的裸节点指针、锁持有范围和 Worker 所有权不直接照搬。把发布间隔改成 1 会让同步整模更频繁。 |
| [参考地图服务](../../../src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.cpp#L252) 更新常驻 GPU 参考、点图与 CPU 地图。核心 488 个接受帧的 CPU 参考图全部更新，按融合节拍判为合格的只有 237 帧。[当前整模选择](../../../src/TrackingV3/Runtime/TrackingV3ComponentGraph.cpp#L215) 优先取专用 CPU 参考树，实时提取传 `false` 禁止回放兜底；[输出投影](../../../src/TrackingV3/Commit/AcceptedFrameMapProjections.cpp#L255) 可按已接受帧追齐。 | P4 按参考与输出职责分开。先验证某棵树是否仍用于 CPU 回退或恢复，及迁移后输出融合收了哪些帧；单开 `asyncFusionMapIntegration` 或进一步增大融合步长不会自动移走当前更新。沿用 V3 存储、投影和生命周期。 |
| 492 帧在 [ReLOC 适配器](../../../src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp#L1533) 的失配路径上触发整图和当前帧处理。原日志 **32.582 s** 结果空窗，排入暂停后还等 **25.630 s**；核心独立复现特征重定位工作 **39.999 s**，仍失败。[legacy 此路径](../../../../slam-framework/src/Core/TeethSlam.cpp#L3693) 有参考特征缓存。 | P5 计时到子阶段，按会话隔离重复、过期结果。在不改 ReLOC 内核的前提下试验参考复用与暂停可响应性。legacy 同源帧普通 FCGF 成功是路径线索，不能当作同种 ReLOC 的加速比。 |

原日志没有逐帧渲染计时；后续 DSSI 对照的回调到绘制 P50 约 10–11 ms，只代表牙面已交付后的时间。`v3-smoke` 核心工作时间与 DSSI 结果间隔的差包含文件回放、宿主和完整的接口工作，不能从差值给某个函数定耗时。详细口径、位姿和牙面证据见[原始诊断](../../2026-11-21-tracking-v3-frontend-latency.md)与[验证记录](progress.md)。
