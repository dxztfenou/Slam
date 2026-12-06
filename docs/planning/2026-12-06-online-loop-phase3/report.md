# Tracking V3 在线回环：Phase 1b 收口与 Phase 3 验收记录

最新结果：跳窗、三类触发器、Viewer 模拟实时输入和批末兜底已落地。加速版四轮 40 ms 压力回放中，两轮到达闭合区，首次发布分别为 **0.637 / 0.624 s**；另外两轮在闭合区前失跟。Viewer 两轮模拟实时，一轮首次发布 **0.640 s**、渲染 **59.98 FPS**，另一轮未到闭合区。成功闭合的三轮共检查 **127 条准入记录**，换版后的固定重叠点对 P95 最大约 **0.326 mm**。全程重复性、真实 FCGF 恢复后 T2 发布与物理采集仍未验收。SlamSample 默认保持 `off`。

## 实施范围

- 将在线帧入图和子图验边拆开。原始队列较长时先赶到最新已提交帧附近；有三个以上未验窗口时优先验恢复窗或最新窗。跳过的窗保留原索引和拟合几何，仍可作为 FCGF 和几何召回的历史锚点。批末 T6 从原提交记录独立重新封窗，按原规则全量检索、验边和按需重融。
- 时序核验保留原计数和门槛。当包围盒可以证明没有 0.50 mm 内的对应，或已有结果已使中间窗同时无法构成持续可见和离开见证时，跳过剩余近邻查询。
- T2 只从失跟后由重定位器提交的位姿开始计数。FCGF 沿用原有两帧确认；粒子恢复的通用标记不触发 T2。确认后连续接受满 8 帧才优先查找跨断口的边。T3 按 80 帧、80 mm 或 90° 三者之一触发一次加宽召回，默认 FCGF Top-K 由 4 增至 8，几何召回半径由 32 增至 64 mm；探测未命中后需再消耗一份预算，成功在线换版则复位。T4 需要 15 个低运动步，阈值为 0.3 mm / 0.5°；可消化已准入边或在空档继续验待处理窗口。有通过门槛的边才允许求解。T1–T4 共用 350 ms 聚合、1.8 s 冷却和单飞约束。
- Viewer 分类显示 T1/T2/T3/T4/T6，默认演示会话开启在线回环，可从目录换到按采集周期运行的模拟实时源。SDK 接口、回调顺序及 DSSI 停扫路径保持原约定。SlamSample 默认 `off`；未修改前端参考图、第 136 帧的恢复路径或生产验边门槛。

## 计量口径

输入使用 `D:/Data/output2612041956_circle/Upper` 的源帧 45–710 和同源 `calibParams.yml`。运行产物位于 `dist/online-loop-phase3/`：首轮在根目录，收紧 T2 后在 `final/`，时序核验缩短后的复测在 `latest/`。各构建的 EXE、DLL 和配置 SHA256 见对应 `fingerprints.json`。性能比较取同一 40 ms 压力回放的源帧 45–135，按实际返回间隔计算 Hz，SDK P99 对 `returnedMs - submitMs` 取最近秩。整段吞吐和失跟数量另记，不能据此归因于回环。Viewer 记录的是 OpenGL 缓冲和纹理分配，和 SLAM/CUDA 显存分开。

`sealToPublishMs` 从进入该次聚合的第一条新边所属子图末帧提交算起，到 SDK 发布线程构造完换版事件时为止。它涵盖在线验边、聚合、冷却、求解以及发布排队；回调返回有独立打点，屏幕绘制不在该计时内。`submitToPublishMs` 则从求解快照游标对应帧起算，不能替代闭环延迟。首次发布和后续受 T5 冷却约束的发布分别列出。

几何核验读取每条边两侧实际留出的原始 XYZ，用日志中的局部位姿合成两侧留出窗并按 0.45 mm 体素采样。以边测量选定 0.50 mm 内互为最近邻的点对，固定身份再计算换版前后 P95；同时分别计算双向 0.50 mm 覆盖率、各自覆盖点 P95 和全体点 P95。不重拟合位姿，不借用生产验边的对应点，也不使用 RGB。全窗分母包含未重叠区，需将覆盖率与 P95 一起看。截图和几何复核都不能替代独立的物理同牙真值。

## 构建与合约

最终构建使用 Visual Studio 2022 Release，启用 CUDA、FCGF 和 Viewer；`TrackingV3ContractTest --group all`、`SlamInterfacePublicApiContract`、`TrackingV3FcgfContract` 均退出 0，日志在 `dist/online-loop-phase3/latest/`。新增合约覆盖在线跳窗索引及批末独立验边、T2/T3/T4 实际验边求解与回调发布、重定位稳定帧及断点重置、粒子恢复不误触、T3 各项预算和换版复位、T4 运动中不误触及 T5 聚合冷却。

SDK 停扫兼容性复测（T2 来源收紧前的同一实现路径）：45–615 的 `v3-paced-pause` 中 `Pause()` 成功，T6 重融 543 帧；`Finish()` 后读回批末重融网格，PLY 为 125,685 顶点、226,731 面。验证使用公开 DLL 接口，没有启动 DSSI 实扫应用或写入部署目录。Viewer 不传 `--config` 的短跑确认自身默认会话 `mode=3`。

最终构建也用下文的短段折返序列跑过同一 SDK 路径：`Pause()` 返回成功，T6 准入 15 条边并重融 **168/168 帧**，`Finish()` 后导出 **25,058 顶点 / 46,199 面**。证据在 `latest/paced-pause-refusion/`。这是 SDK 网格回归，不是物理扫描或 DSSI 应用验收。

## 40 ms 压力回放与 Viewer

首轮带跳窗的构建中，三次完整到达闭合区的在线组各跳过 9–11 个初验窗口，各发布 2 次在线和 1 次 T6。首次延迟 **1.317 / 1.447 / 1.133 s**。三轮正常段均接收 91/91；关闭组 **24.24 Hz / 80.36 ms**，在线组 **24.03–24.39 Hz / 73.21–79.84 ms**。另一次在线组在闭合区前失跟，只接收 103/666 帧。连续三次成功只证明这些轮次达标，不能据此推断任何一轮都能到达闭合区。

| T2 来源收紧后（`final/`） | 整段提交成功 / 666 | 45–135 返回节拍 / SDK P99 | 在线初验跳窗 | 首次发布 |
| --- | ---: | ---: | ---: | ---: |
| paced off | 104 | 23.90 Hz / 99.76 ms | — | — |
| paced on 1 | 214 | 24.29 Hz / 73.40 ms | 0 | 未到闭合区 |
| paced on 2 | 257 | 24.11 Hz / 78.14 ms | 0 | 未到闭合区 |
| paced on 3 | 531 | 24.07 Hz / 78.48 ms | 14 | 2.022 s |

上述四轮正常段均接收 91/91；本样本未见在线模式拖慢。第 3 轮首次发布：从封窗末帧到开始验边 **656 ms**，FCGF **90 ms**，几何 **853 ms**，收集与等候求解 **396 ms**，求解与发布 **27 ms**；这时发布队列为 0。该轮第二次在线发布 **1.986 s**；首轮其他后续发布 **1.535–2.593 s**。后续还受 T5 冷却等条件约束。前端失跟和重定位波动仍在，本轮未改这条路径。

同一首轮构建的 Viewer 目录 / 模拟实时分别接收 **554 / 533 帧**，渲染 **59.987 / 59.981 FPS**，OpenGL 分配 **180.458 / 174.473 MiB**，在线发布 **5 / 3 次**，首次延迟 **0.927 / 0.827 s**。旧目录轮首次事件把粒子恢复计作 T2，已更正，不能用它验收重定位后的 T2。严格判定版目录 / 模拟实时复跑接收 **265 / 259 帧**，未到闭合区。

| 续测前构建（`latest/`） | 整段提交成功 / 666 | 45–135 返回节拍 / SDK P99 | 在线跳窗 | 首次 / 第二次在线发布 | T6 准入边 |
| --- | ---: | ---: | ---: | ---: | ---: |
| paced off | 195 | 23.87 Hz / 81.37 ms | — | — | — |
| paced on 1 | 529 | 24.04 Hz / 75.85 ms | 11 | 1.203 / 2.781 s | 28 |
| paced on 2 | 541 | 23.86 Hz / 85.97 ms | 8 | 1.240 / 2.118 s | 29 |
| paced on 3 | 530 | 23.90 Hz / 82.86 ms | 10 | 1.514 / 1.912 s | 27 |

`latest/` 四轮正常段仍均接收 91/91；在线 P99 有升有降，未观察到持续退化。三轮均到达闭合区并在线换版，**两轮满足严格 < 1.5 s**。第三轮晚 14.1 ms，分别耗时 **706 ms** 等待验边开始、**14 ms** FCGF、**416 ms** 几何核验、**353 ms** 聚合与等候、**25 ms** 求解与发布。该轮发布队列也是 0。保留该超时轮，不把 1.514 s 四舍五入成通过。

最终构建的 Viewer 模拟实时轮接收 **532/666 帧**、**726.7 万点**，3 次 T1 和 1 次 T6，首次发布 **0.891 s**，后两次 **2.691 / 2.213 s**。OpenGL 分配 **174.461 MiB**，窗口渲染实测 **7.63 FPS**（停止后的绕转 **8.06 FPS**）；该次不能复证首轮的约 60 FPS，不将帧率变化归因于算法。目录轮接收 **102/666 帧**，没有到达闭合区。

## 几何与波浪抽查

首轮 3 次压力回放和 2 次 Viewer 共 **195 条准入记录**（不同路线或轮次允许重复边），全部能读到原始留出 XYZ。其中各轮首条在线边的固定点对 P95 从 **8.020–25.226 mm** 降至 **0.220–0.315 mm**。严格判定版的第 3 轮另复算 **34 条**；首边 45 → 558 有 **811** 对，固定 P95 **10.985 → 0.258 mm**，两向覆盖 **3.1% / 2.4% → 51.7% / 39.8%**。线上约束残差与这些独立点对 P95 是不同指标。

抽看了 [模拟实时波浪截图](../../../dist/online-loop-phase3/viewer-live-r1/wave.png) 和 [T4 波浪截图](../../../dist/online-loop-phase3/viewer-idle/wave.png)，可看到颜色沿牙弓推进，时间轴显示对应触发。两图仍有牙弓之外的少量孤立点片。这里记录的是几何合拢与显示结果，不能把整窗非重叠部分当作错牙定性。

最终构建的三次压力回放和一次模拟实时合计检查 **146 条准入记录**，留出读回齐全。每条边取其所属路线最后一次已发布的换版；四轮的固定重叠点对 P95 中位数从 **12.481–25.791 mm** 降至 **0.251–0.259 mm**，最大后值 **0.341 mm**，未发现某条的 P95 恶化 > 0.01 mm。各轮首边如下：

| 回放 | 首边源帧 | 固定点对数 | 合拢前 → 后 P95 | 双向 0.50 mm 覆盖（前 → 后） |
| --- | --- | ---: | ---: | --- |
| paced on 1 | 45 → 534 | 629 | 15.718 → 0.220 mm | 3.2% / 2.2% → 39.4% / 28.1% |
| paced on 2 | 45 → 535 | 624 | 12.057 → 0.218 mm | 1.7% / 1.5% → 39.8% / 28.9% |
| paced on 3 | 45 → 533 | 609 | 23.122 → 0.233 mm | 0.2% / 0.4% → 40.2% / 28.3% |
| Viewer 模拟实时 | 45 → 537 | 753 | 17.589 → 0.274 mm | 0.2% / 0.2% → 47.4% / 36.0% |

最终模拟实时的 [波浪初段](../../../dist/online-loop-phase3/latest/viewer-live-r1/wave-start.png) 和 [末段](../../../dist/online-loop-phase3/latest/viewer-live-r1/wave-end.png) 可见右下侧牙面点层向主牙弓合拢，仍保留少量离散点。截图期间继续送帧，点数不同；同点的前后定量比较以表中固定点对为准。

## 触发场景

- **T2：** 只开 T2 的跳转版以原源 45–430 连续扫描，再送原源 535–620（显示为 431–516）。早段 FCGF 有确认并成功封恢复窗，但未出现通过验边的跨断口；跳转本身被前端拒绝，FCGF 粗配有候选、地图支持为 0。该轮 347/472 提交，在线发布 0。首轮目录中源 538 失跟、539 粒子恢复后的拼接确实改善留出错位，但 `relocAccepted=false`，不计入 T2。
- **T3：** 只开 T3、预算改为 8 帧的诊断轮实际执行 23 个加宽窗口（Top-K 8、半径 64 mm），在闭合区前失跟，没有准入边，发布 0；预算为 24 帧的严格判定版在到闭合前执行 3 个加宽窗口，也未盲解。成功发布与换版重置由 Release 合约覆盖。
- 同一 24 帧配置在最终构建的真实 XYZ 折返对照中提交 **168/168**，发出 **3 次 `DriftBudgetProbe`**，首轮发布 **1.435 s**，4 条约束最大残差 **0.0646 → 0.0027 mm**。先前无准入的加宽窗没有求解；首轮在提交序号 112 求解，换版后下一次加宽窗末帧序号为 136。首条边 77 → 141 的 **1,532** 对固定留出 P95 为 **0.228 → 0.223 mm**，合拢后覆盖 **85.8% / 92.7%**。[T3 波浪](../../../dist/online-loop-phase3/latest/viewer-reverse-drift/wave.png)
- **T4：** 只开 T4，原源 45–615 后将源 615 重复 27 次模拟停顿。首轮提交 552/598，在线 **1 次**，批末 **1 次**。等待停顿期间积累 20 条准入约束，发布时最大约束残差 **7.329 → 0.022 mm**，求解 **31.5 ms**；首边 45 → 539 的 792 对独立留出 P95 **7.503 → 0.299 mm**。**7.992 s** 是已存第一条边到停顿后发布的端到端记录，不能作为 T1 的首闭环延迟。
- 最终构建的短段直接跳回对照中，原始轨迹的 70 帧稳定提交，回到已扫区后未通过重定位器的地图支持，三种隔离配置均未在线误发。
- 最终构建的折返断口对照中，送入四个错位帧导致真实失跟（输入 ID 159–162）。原源 69 接回时以普通跟踪提交，`relocAttempted=false`。后续正常验出边，T2-only 仍在线发布 0，T6 发布 1 次。折返加站定的 T4-only 轮也只有批末发布；这轮不能复证 T4，首轮 615 停顿的正例另列。
- 同一断口改从原源 65 / 61 回扫时，恢复提交都未走 FCGF；从原源 57 回扫时，进入单帧候选，下一帧精配未通过前端原有验证。重复原源 57 两次的诊断轮也未确认重定位。这些轮次均无 T2 发布。带真 FCGF 确认且通过跨断口验边的回放正例仍缺失，保持 `off`。

## 续测与耗时定位

源 540 的旧超时轮在末帧提交后 384 ms 完成封窗，此时先验了源 532 的旧窗，直到 706 ms 才开始验源 540。在线验边现在先让原始帧队列追近提交尾部。只要有两个常规窗口待验就取最新，待验恢复窗按时间顺序优先保留。历史窗口仍能充当锚点，T6 仍从提交序列独立全量复核。封窗先用哈希累计体素，再按原词典序选择质心，保持体素内累加顺序及取样规则。

这一中间构建在 `followup/` 的四轮在线压力测试提交 101 / 583 / 195 / 553 帧。第 2、4 轮到闭合区，首次发布 **1.022 / 1.728 s**，另外两轮未覆盖闭合区。第 2 轮等待验边 104 ms、封窗 41 ms。第 4 轮等待 347 ms、FCGF 25 ms、几何 950 ms、聚合与等候 364 ms、求解与发布 41 ms。两轮首边的独立固定点对 P95 为 **12.222 → 0.233 mm**（45 → 533，597 对）和 **9.698 → 0.320 mm**（45 → 540，827 对）。两轮共复核 **62 条**准入记录，所需留出齐全。四轮在 45–135 均接收 91 帧。关闭组为 24.20 Hz / 77.62 ms，在线组为 23.59–24.24 Hz / 68.04–158.12 ms，其中第 4 轮 P99 升高。

该构建的模拟实时初测接收 207/666 帧，未到闭合区，记录到 59.99 FPS。单独 T2 压力回放在原源 534 / 544 / 553 直接跳回时无地图支持；从原源 98 折返后断开并接回原源 87 时，提交恢复来自常规跟踪，跨断口约束仅批末发布。1535 的 480–970 公开 SDK 回放也未确认 FCGF 恢复。以上结果均计入日志，未作为触发正例。

### 加速版 Release（`qualify/`）

双向拟合读取同一份不可变几何，在线使用两个低优先级计算槽；批末仍提供完整逐候选统计。在线仅在普通留出覆盖不足且满足部分共视前提时计算共视区，记录预测覆盖所需命中而省掉诊断残差；已经不可能准入的边不做时序统计。离开证据成立且剩余窗口即使全部可见也不会改变结论时，提前结束时序扫描。双向奇帧 P95、满秩及 `departed_and_returned` 条件不变。Release 三项合约均退出 0；在线与批末的持续可见、空档和真实返窗准入一致，正例的位姿与双向 P95 也一致。

| 40 ms 回放 | 提交成功 / 666 | 45–135 返回节拍 / SDK P99 | 跳过初验 | 首次发布 |
| --- | ---: | ---: | ---: | ---: |
| paced off | 257 | 24.36 Hz / 68.14 ms | — | — |
| paced on 1 | 249 | 23.76 Hz / 138.56 ms | 0 | 未到闭合区 |
| paced on 2 | 178 | 24.10 Hz / 76.76 ms | 0 | 未到闭合区 |
| paced on 3 | 545 | 23.99 Hz / 73.77 ms | 6 | **0.637 s** |
| paced on 4 | 525 | 24.16 Hz / 71.50 ms | 5 | **0.624 s** |
| Viewer 模拟实时 1 | 549 | — | 0 | **0.640 s** |
| Viewer 模拟实时 2 | 109 | — | 0 | 未到闭合区 |

正常段五轮压力回放均接收 91/91。四轮在线较关闭组慢 **0.20–0.60 Hz**；除第 1 轮外，SDK P99 高 **3.36–8.62 ms**。第 1 轮 P99 尖峰为源 135 的粒子跟踪，开始于源 132 验边已经结束以后；两组取源 45–134 时分别为 24.38 Hz / 70.77 ms 与 24.50 Hz / 68.14 ms。不能用这一个离群轮归因于后台回环，也不能据此宣称全轮零退化。

第 3 轮首边分解为 **33 ms 排队 / 16 ms FCGF / 218 ms 几何 / 353 ms 聚合与等待 / 17 ms 求解发布**。第 4 轮的对应耗时为 **39 / 12 / 204 / 350 / 20 ms**，3 次 T1 在线发布、1 次 T6，批末准入 25 条边。[第 4 轮日志](../../../dist/online-loop-phase3/qualify/paced-on-r4/process.log)及[逐帧统计](../../../dist/online-loop-phase3/qualify/paced-on-r4/TrackingV3PacedFrames.csv)保留了全段返回 16.50 Hz、队列满 571 次的原始计数。两轮后续发布耗时 1.937–2.132 s，包含 T5 冷却，和首次闭合分开评价。连续三轮端到端重复性未通过。

模拟实时第 1 轮送完 666 帧，记录 **748.5 万点 / 59.98 FPS / 180.45 MiB OpenGL 分配**，在线 3 次、批末 1 次，无版本拒绝。首边等待 32 ms、FCGF 18 ms、几何 215 ms。抽查 [波浪开始](../../../dist/online-loop-phase3/qualify/viewer-live-r1/wave-start.png) 与 [波浪末段](../../../dist/online-loop-phase3/qualify/viewer-live-r1/wave-end.png)，闭合后的侧牙点层更接近主牙弓，弓内仍有离散点片。两图期间继续送帧，不能将变化全部归到姿态修正。[第 2 轮](../../../dist/online-loop-phase3/qualify/viewer-live-r2/viewer-summary.txt)同样送完 666 帧，仅接收 109 帧，记录 59.30 FPS / 42.36 MiB，无换版、无波浪截图，该帧率只反映这轮较小的点池。

目录回放同配置接收 204/666 帧，未到闭合区，不能计入延迟通过。压力第 3、4 轮和模拟实时第 1 轮共核验 **127 条在线及批末准入记录**，留出全部可读。下表每轮中位数按每条边所在路线最后一次已发布的换版计算；首边按首次发布计算。三轮没有点对 P95 恶化超过 0.01 mm 的边。此统计依赖边测量确定重叠位置，不作为物理牙位真值。

| 回放 | 复核边数 | 每边固定点对 P95 的中位数，换版前 → 后 | 首边，固定点对数 / P95 前 → 后 |
| --- | ---: | ---: | --- |
| paced on 3 | 41 | 6.675 → 0.253 mm | 45 → 533，619 对 / 6.502 → 0.234 mm |
| paced on 4 | 39 | 24.078 → 0.249 mm | 45 → 539，786 对 / 25.765 → 0.325 mm |
| Viewer 模拟实时 1 | 47 | 23.982 → 0.250 mm | 45 → 539，783 对 / 24.189 → 0.312 mm |

- **T2：** 压力第 3 轮源 147 经 FCGF 两帧确认，源 148–155 稳定提交后对该窗执行跨断口检索。第 4 轮又核验了源 145 / 255 / 351 / 386 恢复后的四个窗口，均无跨断口准入边。另用原源 45–114 正扫、113–88 倒扫、406–411 断开，回扫原源 87–45 时保持牙面三维几何并用已知相机转角重投影。24° / 34° / 43° 三轮分别提交 151 / 96 / 96（各 157 输入），都没有发布 T2。24° 的接回来自常规跟踪，其他两轮未恢复。转角对照是受控输入，并非实扫。
- **T3：** 最终加速版仍在短段折返中接收 **168/168**，发送 3 个 `DriftBudgetProbe` 和 1 个批末事件。首次发布 **1.085 s**，4 条约束的最大残差 **0.0793 → 0.0024 mm**；首边固定重叠 P95 **0.232 → 0.222 mm**（1544 对）。按 24 帧预算，三次求解的提交游标为 112 / 136 / 160。
- **T4：** 短段在源 86、74 各重复 55 次，220/220 帧成功接收；仅开放 T4 时发布 **2 次 `IdleOpportunistic`**，均在第二处停顿，有 3 / 6 条约束，两次间隔约 **1.93 s**。第一次在线发布的最大残差 **0.0346 → 0.0025 mm**，首边 1308 对固定留出 **0.246 → 0.240 mm**；[T4 波浪](../../../dist/online-loop-phase3/qualify/viewer-idle-two-stops/wave.png)。另一个在原源 45 停顿的短段只发布批末，不把重复输入直接当作满足姿态稳定门槛。
- **SDK：** 同一加速版的短段 SDK 回归中，`Pause()` 成功；T6 用 15 条边高精度重融 **168/168 帧**，`Finish()` 后导出 **25,134 顶点 / 46,344 面**。未启动 DSSI 应用或写入部署目录。

## 交接与放行条件

1. 从 `qualify/fingerprints.json` 核对二进制与配置，沿用下列 40 ms 命令和同一标定，逐轮保留跟踪覆盖、正常段吞吐与 P99、首闭环的 `sealToPublishMs`。目前只有到达闭合区的轮次满足首次延迟，并未证明连续三轮可复现。源 136 附近失跟与前端节拍按原分工交给前端路线。
2. 补采或选取确实离开再返回同一牙区、能由原重定位器恢复的独立序列。负例保留本次的普通跟踪接回和恢复后无边；正例需在同一次记录中串起实际失跟、FCGF 两帧确认、连续 8 个稳定提交、跨断口边准入和 `kind=PostRelocStitch` 发布。按固定留出点对与双向覆盖报告接缝前后变化，并用 Viewer 抽查同一版的合拢。避免继续用已有跳接失败段尝试放宽前端或验边门槛。
3. 按 [Viewer 接入步骤](../../../apps/SlamViewer/README.md#接入物理采集源)完成设备联调，另验真实设备的数据单位、标定、丢帧及停扫网格。模拟实时与公开 SDK 停扫试验只覆盖软件链路。当前保留 SlamSample 默认 `off`，不覆盖任何实扫机部署目录。

## 复现命令

```powershell
cmake -S . -B dist/build/x64 -DBUILD_SLAM_VIEWER=ON -DSLAM_ENABLE_FCGF=ON
cmake --build dist/build/x64 --config Release --target SlamSample SlamViewer TrackingV3ContractTest SlamInterfacePublicApiContract TrackingV3FcgfContract
& .\dist\bin\Release\TrackingV3ContractTest.exe --group all
& .\dist\bin\Release\SlamInterfacePublicApiContract.exe
& .\dist\bin\Release\TrackingV3FcgfContract.exe

$repo = (Get-Location).Path
$bin = Join-Path $repo 'dist/bin/Release'
$out = (New-Item -ItemType Directory -Path 'dist/online-loop-phase3' -Force).FullName
$data = 'D:/Data/output2612041956_circle/Upper'
$calibration = 'D:/Data/output2612041956_circle/calibParams.yml'
$env:SLAM_SAMPLE_CALIB_PARAMS = $calibration
$env:SLAM_SAMPLE_ENABLE_VTK = '0'
$env:SLAM_SAMPLE_EXPORT_MESH = '0'
$env:SLAM_SAMPLE_EXPORT_TRACKING_V3_DIAGNOSTIC_POINTCLOUDS = '0'
$env:SLAM_SAMPLE_EXPORT_TRACKING_V3_POINT_SURFACE_MAP = '0'
$env:SLAM_SAMPLE_EXPORT_TRACKING_V3_TSDF_MESH = '0'
$on = Join-Path $out 'circle-on.json'
$off = Join-Path $out 'circle-off.json'
# 若尚未有两份回放配置，就从样例的副本生成。请指定本机已有的 FCGF 模型目录。
$model = Join-Path $repo 'dist/dssi-circle-loop-diagnose/final-verify-45-710/app/model'
$config = Get-Content -LiteralPath 'SlamSample/algPara.json' -Raw | ConvertFrom-Json -AsHashtable -Depth 100
$config.common.pipelineTiming = @{ enable = $true; frameStride = 1; slowMs = 40 }
$config.fusion.viewBox = @(90.0, 135.0)
$v3 = $config.trackingV3
$v3.reference.asyncTrackingReferenceOctree = $true
$v3.legacyOctreeTsdf.codeNum = 24
$v3.slamInterfaceRealtimeMesh = @{ enabled = $false; incremental = $true; intervalAcceptedFrames = 1 }
$v3.reloc = @{ mode = 'fcgf'; featureBudgetMs = 0; pauseCancellable = $true; modelDirectory = $model }
$v3.Remove('revisitFcgf')
$v3.globalOptimization.deferRoutineRevisits = $true
$v3.globalOptimization.batchEnd.enableFinalTsdfRefusion = $false
$v3.globalOptimization.mode = 'onlineAutoWithBatchEnd'
$config | ConvertTo-Json -Depth 100 | Set-Content -LiteralPath $on -Encoding utf8NoBOM
$config.trackingV3.globalOptimization.mode = 'off'
$config | ConvertTo-Json -Depth 100 | Set-Content -LiteralPath $off -Encoding utf8NoBOM

$dir = (New-Item -ItemType Directory -Path (Join-Path $out 'paced-repro') -Force).FullName
Push-Location -LiteralPath $dir
try {
    & (Join-Path $bin 'SlamSample.exe') $data 45 710 $on 'v3-paced' 'phase3-repro' 180000 40 *> process.log
} finally { Pop-Location }
# 关闭组传 $off；分不同目录复测，避免覆盖各轮 CSV。
& (Join-Path $bin 'SlamViewer.exe') --scan $data --calibration $calibration --first 45 --last 710 --source directory --interval 40 --config $on --record (Join-Path $out 'viewer-directory-repro')
& (Join-Path $bin 'SlamViewer.exe') --scan $data --calibration $calibration --first 45 --last 710 --source live --interval 40 --config $on --record (Join-Path $out 'viewer-live-repro')
python tools/check_online_loop_holdout.py --scan $data --log (Join-Path $dir 'process.log') --output (Join-Path $dir 'holdout-geometry.json')
```

几何脚本依赖 NumPy 和支持 EXR 的 OpenCV。Viewer 用输出目录中的 `slam_viewer.log` 作 `--log`，T2 和 T4 的重排回放需传对应的重排目录作 `--scan`。

复现隔离实验时，对 `$on` 的副本在 `trackingV3.globalOptimization.online` 中将四项 `enableLoopClosureTrigger`、`enablePostRelocTrigger`、`enableDriftBudgetTrigger`、`enableIdleOpportunisticTrigger` 仅保留被测项为 `true`。T3 帧数预算试验设 `driftBudgetFrames=24`（首轮为 8），并将 `driftBudgetPathMm` 与 `driftBudgetRotationDeg` 设为 10000，隔离帧数条件。几何验边参数不变。重排序列可用工作区内的目录联接复现，保留原始文件与标定：

| 场景 | Viewer 输入 ID → 原源帧号 | 运行参数 |
| --- | --- | --- |
| T2 大跳转 | 45–430 同号；431–516 → 535–620 | `--first 45 --last 516 --source directory --interval 40`，T2 配置 |
| T4 停顿 | 45–615 同号；616–642 → 615 | `--first 45 --last 642 --source directory --interval 40`，T4 配置 |
| 短段直接跳回 | 45–114 同号；115–163 → 45–93；164–191 → 93 | `--first 45 --last 191 --source directory --interval 40`，分别使用隔离配置 |
| 短段折返 | 45–114 同号；115–183 → 113–45 倒序；184–212 → 45 | `--first 45 --last 212 --source directory --interval 40`，T3 或 T4 配置 |
| 两处停顿 | 45–114 同号；115–142 → 113–86 倒序；143–197 → 86；198–209 → 85–74 倒序；210–264 → 74 | `--first 45 --last 264 --source directory --interval 40`，T4 配置 |
| 折返断口 | 45–114 同号；115–158 → 113–70 倒序；159–162 → 406–409；163 起从 69（另测 65 / 61 / 57）倒序到 45 | `--first 45 --last 187`（另测 183 / 179 / 175），目录，40 ms，T2 配置 |
| 断口重复一帧 | 45–162 同折返断口；163–164 → 57；165–176 → 56–45 倒序 | `--first 45 --last 176 --source directory --interval 40`，T2 配置 |

```powershell
# 建立 T4 停顿输入例。其他序列通过表中的 ID 映射改写 $sourceId。
$seq = (New-Item -ItemType Directory -Path (Join-Path $out 'idle-repro-input')).FullName
foreach ($id in 45..642) {
    $sourceId = [Math]::Min($id, 615)
    New-Item -ItemType Junction -Path (Join-Path $seq $id) -Target (Join-Path $data $sourceId) | Out-Null
}
& (Join-Path $bin 'SlamViewer.exe') --scan $seq --calibration $calibration --first 45 --last 642 --source directory --interval 40 --config (Join-Path $out 'circle-idle-only.json') --record (Join-Path $out 'viewer-idle-repro')

# SDK 停扫重融：复用 $on，仅在此副本中开启最终重融和网格导出。
$run = (New-Item -ItemType Directory -Path (Join-Path $out 'pause-refusion-repro')).FullName
$cfg = Get-Content -LiteralPath $on -Raw | ConvertFrom-Json -Depth 100
$cfg.trackingV3.globalOptimization.batchEnd.enableFinalTsdfRefusion = $true
$pauseCfg = Join-Path $run 'pause.json'
$cfg | ConvertTo-Json -Depth 100 | Set-Content -LiteralPath $pauseCfg -Encoding utf8NoBOM
Push-Location -LiteralPath $run
try {
    $env:SLAM_SAMPLE_EXPORT_MESH = '1'
    & (Join-Path $bin 'SlamSample.exe') $data 45 615 $pauseCfg 'v3-paced-pause' 'phase3-pause' 180000 40 *> process.log
} finally {
    $env:SLAM_SAMPLE_EXPORT_MESH = '0'
    Pop-Location
}
```

复现最终构建的短段 SDK 对照时，将上例的 `$data 45 615` 换为已按表生成的短段折返目录和 `45 212`。
