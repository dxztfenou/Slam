# GO-4 MVP Shadow Version 收尾与下一步计划

日期：2026-07-31

## 结论

先收一个版本，但这个版本只定义为 **GO-4 MVP shadow version**：

- 后台全局优化链路已经能消费图快照、运行 `InternalPoseGraph`、产出 versioned `OptimizedPoseOverlay`。
- 优化结果能打印 changed pose 的优化前/后 RT、translation delta、rotation delta 和 edge/gate 诊断。
- 当前版本不发布 optimized mesh，不回写前端 tracking truth，不修改 accepted truth / motion prior / live TSDF。

这不是最终“全局优化救场版”。它是一个可审计、可回滚、与前端隔离的后台优化骨架版本。

## 持续实验失败的教训

1. ReLOC 续连不等于回环。断连后重新接上可能回到旧区域，也可能退回几颗牙；只有 surface overlap 和独立几何验证通过后，才能形成 loop edge。
2. 低 overlap 的 stable legacy ICP 不能简单全禁。它既可能是早期桥接帧，也可能是污染后续轨迹的坏候选；一个全局阈值无法区分这两类。
3. same-anchor dense retry 已证伪。绕过同 anchor gate 后，world pose 覆盖明显退化，说明“多试几次”会扩大污染，而不是稳定续连。
4. ReLOC adapter 当前主要不是 stale projection 或点数太少。诊断显示部分失败帧 recovery projection 已追到 accepted head，fine fixed/moving 点也足够，但候选已经落入错误 basin。
5. 当前 V3-only GO-4 refusion 仍 blocked。新数据证明有后端全局优化救场需求，但 V3 前端在 loop-pair 区域前已经缺 world pose / usable surface revisit edge，不能把空图或 no-edge 图拿去发布 mesh。

## 当前版本边界

已进入版本的内容：

- `GlobalOptimization()` 在 V3 下保持异步 request enqueue 语义；`true` 只表示 request queued。
- `OptimizationScheduler` 维护 snapshot/request/result 生命周期，输出 `globalVersion` 和 `OptimizedPoseOverlay`。
- `InternalPoseGraph` shadow solve 同时处理 translation 与 bounded rotation correction。
- `NoUsableSurfaceRevisitEdges`、`ExcessivePoseDelta`、`Se3BackendNotValidated` 分别作为独立 gate 输出。
- `SlamSample` 输出更多诊断字段，用于解释 recovery work 消失、pending recovery 生命周期、particle fallback 越界、ReLOC projection/reference 输入和 alignment candidate 选择。
- 新数据验证入口固定为 `docs/planning/2026-07-29-go4-new-data-validation-runbook.md`。

明确不进入版本的内容：

- 不发布 optimized mesh。
- 不把 optimized pose 写回 `AcceptedFrameStore`。
- 不让前端 tracking、motion prior、reference provider 读取 `globalPose`。
- 不修改 ReLOC internals。
- 不放宽 validator / ReLOC / ICP 阈值。
- 不接入 legacy/global-opt backend 作为隐式救场路径。

## 当前阻断

GO-4 的“正式 refusion/publish”仍不满足条件：

| 条件 | 当前状态 |
|---|---|
| V3 能稳定到达新数据 loop-pair 区域 | 未满足 |
| usable surface revisit edges | 新数据前缀不足，常见 `NoUsableSurfaceRevisitEdges` |
| changed pose before/after RT | shadow 有能力打印，但新数据 V3-only 图经常没有可用边 |
| refusion gate | 仍停在 `NoUsableSurfaceRevisitEdges` / `Se3BackendNotValidated` 等保护状态 |
| mesh 发布安全性 | 未实现，且不应绕过 gate |

因此当前交付口径是：

- GO-4 MVP shadow version：可收尾。
- GO-4 versioned refusion / optimized mesh publish：继续 blocked。

## 下一步计划

### GO-4A：Versioned diagnostic refusion dry-run

目标：只做离线/后台诊断 mesh，不发布产品输出。

最小工作：

1. 从 `OptimizedPoseOverlay` 和 retained snapshot 构建独立 refusion input。
2. 新建独立 map/mesh version，禁止读取 live TSDF / live tracking map。
3. 失败或 stale overlay 时直接丢弃本次 version。
4. 输出独立诊断文件名，例如 `FinalFusionFront_go4_shadow.ply`。
5. 日志打印 mesh version、base epoch、pose version、frame count、empty mesh gate。

退出条件：

- no-edge / excessive / stale overlay 不会触发 refusion。
- refusion dry-run 不影响前端继续扫描。
- 生成的 mesh 只作为诊断，不替代当前 `FinalFusionFront.ply`。

### GO-4B：新数据对照验证

目标：用用户新数据验证“优化后 mesh 是否真的救裂开”。

最小工作：

1. 对 `output2607291521_castModel_01`、`output2607291530_castModel_02` 跑同一套 V3 shadow + diagnostic refusion。
2. 保留 legacy/global-opt RT/PLY 作为参考，不把它混成 V3 truth。
3. 对比 pre/post RT delta、PCA bbox、局部裂缝视觉和 changed pose 分布。

退出条件：

- 如果 V3-only 图仍 no-edge，记录为前端可达性 blocker。
- 如果 diagnostic mesh 改善明显，再讨论是否进入 publish gate。

### GO-4C：Publish gate 设计

目标：只有 diagnostic refusion 证明有效后，才设计产品发布路径。

最小工作：

1. 定义 mesh version publish API。
2. 定义旧 overlay 过期、Stop/Finish、后台取消、空 mesh、异常 delta 的回滚规则。
3. 明确 UI/下游看到的是 tracking mesh、optimized diagnostic mesh，还是 promoted optimized mesh。

退出条件：

- publish 前必须有版本号、epoch、质量 gate 和回滚路径。
- 没有这些条件，不允许 optimized mesh 替代实时输出。

## 不继续做的事

- 不再开 GO-3V / GO-3W。
- 不再做“再放宽一点 validator”的实验。
- 不再扩大 same-anchor retry。
- 不再把 ReLOC 失败当作 GO-4 里的 loop closure 问题修。
- 不用 PLY 非空证明 GO-4 成功。
