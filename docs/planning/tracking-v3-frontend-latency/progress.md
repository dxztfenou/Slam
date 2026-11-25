# 前端性能：验证结果与复跑方法

2026-11-21 · 共同输入 `D:/Data/output2611211550/Upper`。原始 DSSI 在 0–487 帧的跟踪结果为 **6.69 Hz**；最终候选的隔离对照为 **24.85 Hz**，用户回放复测为 **22.56 Hz**，两轮均完成 488 帧跟踪和融合。短段功能与显示通过，25 Hz 跟踪还未稳定复现；长段吞吐未达标，尚无真机性能记录，发布默认配置保持原值。[分阶段实施手册](task_plan.md) · [原始诊断](../../2026-11-21-tracking-v3-frontend-latency.md) · [本机实验记录](../../../dist/frontend-latency-implementation/)

## P0：已核对的基线

- 用户原 DSSI 日志在 0–487 源帧 **488/488 接受**，接口结果 **6.69 Hz**，实时网格 **1.34 Hz**，没有开渲染逐帧计时。隔离的 1 线程宿主对照分别为 **6.56 / 1.31 Hz**。
- 同源 legacy SDK 固定 40 ms 供帧，5 个共同正常区间为 `1–70, 72–385, 387–404, 406–428, 441–460`（445 个帧、440 个相邻间隔），输入/Stage B/融合 **24.99 / 24.94 / 24.91 Hz**，输入 pending 峰值 3，融合完成 `qTsdf=0`。这轮没有 UI。legacy 历史实际约 25 Hz 的 DSSI 双开回放，输入至渲染返回 P50/P95 **112.6 / 148.0 ms**（A/C 共有 UI 记录的 211 帧，另一段录制）。
- 基线 V3 的 DSSI 回放读取和同步调用串行，配置 `fps=25`。40 ms 独立供帧和排队能力见 P4/P6。

## P1：融合线程数实测

同一台 Core Ultra 9 275HX（24 个逻辑处理器）/ RTX 5060 Laptop GPU。核心与宿主使用相同 V3 Release `Slam.dll`，SHA-256 `706573ED3CE0BB71EBDD6197060814F45316454D4E66CD07A0F7752DE1F53A4B`。录制和宿主加载的标定文件 SHA-256 均为 `186D60DBEF314073C320BE0DEB609988972527D0014B25B0E37720A3D22B9F55`。核心只改 `legacyOctreeTsdf.codeNum`，0–487 步长 1、关闭 VTK/导出。下列均为累计工时除以 488，CPU 八叉树仍每个接受帧更新。

| 八叉树线程上限 | 原生融合 ms/帧 | 地图更新 ms/帧 | 调度器 ms/帧 | 核心总计 ms/帧 | 对 1 线程 RT 差 P95：mm / ° |
|---:|---:|---:|---:|---:|---:|
| 1（原基线） | 63.48 | 86.62 | 17.04 | 113.52 | — |
| 8 | 11.95 | 30.14 | 18.70 | 59.24 | 1.19 / 0.62 |
| 12 | 9.62 | 28.06 | 18.81 | 57.53 | 1.50 / 0.97 |
| 16 | 8.64 | 25.51 | 19.22 | 54.61 | 0.69 / 0.44 |
| 24 | 7.71 | 25.52 | 19.03 | 55.29 | 2.00 / 1.12 |
| 24（原试验） | 8.32 | 28.64 | 17.26 | 54.73 | 0.97 / 0.56 |

4 个新核心试验都输出了 **488/488** 有效世界位姿，精配准均值 **3.50–3.79 ms/帧**。16 和 24 的核心时间已接近，仍比整帧 40 ms 预算高约 15 ms。1 线程按早先相同前缀复跑的位姿差 P95 也有 **1.64 mm / 0.80°**。因此线程数造成的位姿净影响还未分离。角度取旋转矩阵正交化后相对旋转角，按源帧对齐，未做事后轨迹对齐。

宿主六轮固定 EXE、ServiceInterface/Slam/解码 DLL 的加载路径与哈希及逐帧计时。使用同一布局的独立运行副本，每轮新进程和病例；执行顺序 `16 开 → 24 开 → 16 关`、`16 关 → 24 开 → 16 开`。开/关指 V3 实时整模，DSSI 补洞、供帧和其他开关保持原值。

| DSSI 条件 | 接受/输入（每轮） | 结果 Hz | 结果间隔 P95（ms） | 新网格 Hz | 回调到第一次绘制返回 P50/P95（ms） |
|---|---:|---:|---:|---:|---:|
| 1 线程，实时整模开（原试验） | 488/488 | 6.56 | 208.0 | 1.31 | 11 / 19 |
| 16 线程，实时整模开（两轮） | 488/488 | **10.36–10.66** | 148.0–154.7 | **2.07–2.13** | 10–11 / 17–19 |
| 24 线程，实时整模开（两轮） | 488/488 | **10.78–10.80** | 147.0–147.4 | **2.16** | 10 / 15–16 |
| 16 线程，实时整模关（两轮） | 488/488 | **11.51–11.69** | 100.0–101.0 | 无实时回调 | — |

开组每轮 98 个网格回调都能在停扫前配到绘制返回。只取 P0 的 445 个共同正常帧，16/24 线程开组的结果速率分别为 **10.28–10.56 / 10.68–10.69 Hz**。建议用 **24 线程**作为这台机器的下一阶段性能对照，保留 **16** 作为并行资源较少的备选。24 在两轮宿主中快约 1–4%，核心没有同样优势。产品默认值等目标机器重复和几何验收后确定。

### 几何检查

| 暂停前网格 | 顶点数 / 面数 | 最大连通面 PCA 三轴（mm） |
|---|---:|---|
| 同源 legacy SDK 原生前端 TSDF | 90,889 / 170,230 | 63.82 / 51.09 / 14.84 |
| V3 DSSI 1 线程原试验 | 79,573 / 151,391 | 64.03 / 50.38 / 14.61 |
| 16 线程开组（两轮） | 79,505–79,520 / 151,240–151,311 | 63.73–64.11 / 50.30–50.38 / 14.65–14.66 |
| 24 线程开组（两轮） | 79,519–79,619 / 151,328–151,503 | 63.66–64.04 / 50.27–50.47 / 14.62–14.66 |
| 16 线程关组（两轮） | 79,582–79,589 / 151,398–151,470 | 63.75–63.95 / 50.35–50.39 / 14.62–14.65 |

DSSI 网格经过宿主去小岛和退化面清理，legacy 行是 SDK 原始网格。计数和尺度没有显示明显整体塌缩；不能据此判断逐点精度、真实缺洞改善或位姿等价。

## P2–P4：从送帧线程移出可独立执行的工作

各行是阶段内同一 DLL、同源 0–487 帧的两轮对照。阶段之间使用不同版本的 DLL，收益不可相加。核心回放按绝对 40 ms 截止时间供帧，有界入口满时阻塞并记录；实际 `offerHz` 可能低于目标。

| 对照 | 实际供帧 → 返回 | 队列和结果 |
|---|---|---|
| P2：同步验重访 → 批末或显式优化补齐（`off`） | 13.53 → 13.44 Hz；16.12 → 16.01 Hz | 同步验边累计 **6.16 s**；延期保留 487 条待处理记录，扫描期间不跑普通验边。两轮均接受 488 帧。 |
| P4：同步 CPU 八叉树 → 单写者后台更新（均关实时网格） | 19.82 → 19.72 Hz；24.99 → **25.02 Hz** | 下一帧仍等 CUDA 参考提交；后台 CPU 队列峰值 1，488 应融合、488 已融合。CPU 读回退、暂停和导出先排空。 |
| P3：每 5 帧同步整模 → 每 2 帧后台变化块（均开异步 CPU 图） | 20.51 → 20.37 Hz；24.98 → **25.02 Hz** | 增量组 245 批，累计 MC 提取约 1.60 s，融合队列排空。该对照同时改变发布频率和执行线程。 |

短段平均达到 25 Hz，入口仍有波动。最终 P3 核心每两帧发布的试验中，入口队列峰值 3、满队 165 次、排队 P95 135 ms、最大 209 ms；CPU 融合队列峰值 1，从未满队。DSSI 使用下文的单帧预读入口，这笔等待不计入 DSSI 的渲染延迟。

增量回放与刻意在消费者中等待 **120 ms/批** 的慢回调回放分别发 245、160 批。慢组用新版本覆盖了同一块的旧状态 **1,823** 次；最后 239 个活动块拼成的 PLY 与同次运行主动全量补齐的 PLY **逐字节相同**。两轮分别与同一地图的停扫整模相比，**157,661 / 157,923** 个三角面全部配对，RGB 一致，配对顶点的最大距离 **0.00000382 mm**。按块去重使顶点数多于整模。这里验证了同图表面和颜色；光照接缝、跨颌续扫及长期几何仍需产品验证。复算：[正常回调](../../../dist/frontend-latency-implementation/p3-geometry-delta/mesh-validation.json)、[慢回调](../../../dist/frontend-latency-implementation/p3-geometry-slow/mesh-validation.json)、[脚本](../../../dist/frontend-latency-implementation/verify-mesh.py)。

## DSSI：实际供帧和绘制

独立 DSSI Release，设置 25 FPS，不连接设备。三个条件复用同一 EXE、ServiceInterface、SLAM、解码 DLL 和标定，逐轮新病例与日志，自动停上颌，退出码 0。每轮 488/488 接受、488/488 CPU 融合。原日志里的 1.34 Hz 是网格回调；下表的绘制是 VTK 返回，合批按最新帧号计。

| DSSI 条件 | 实测 SDK 入口 / 跟踪 / 新牙面绘制 Hz | 绘制间隔 P95 | SDK 入口 → 首次绘制 P50 / P95 | 配对批次 |
|---|---:|---:|---:|---:|
| [串行读盘，2 帧/批](../../../dist/frontend-latency-implementation/dssi-delta-serial/cadence.txt) | 19.51 / 19.54 / 9.79 | 123 ms | 65 / 75 ms | 244 |
| [预读一帧，2 帧/批](../../../dist/frontend-latency-implementation/dssi-delta-prefetch/cadence.txt) | 24.68 / 24.73 / 12.40 | 91 ms | 67 / 82 ms | 244 |
| [预读一帧，1 帧/批](../../../dist/frontend-latency-implementation/dssi-delta-interval1/cadence.txt) | 24.83 / 24.89 / 21.28 | 55 ms | 88 / 109 ms | 416 |

读盘加解码 P50 约 17 ms；预读将这段和 SDK 处理重叠。每帧发布时扫描期的网格回调 **24.88 Hz**，416 个同帧绘制样本占 487 个扫描期回调的 85%。绘制函数 P95 11.7 ms，回调至绘制返回 P95 47 ms；UI 取批下限 40 ms，实测取批 P50 47 ms。发布间隔 1 的画面更新更频繁；间隔 2 减少绘制负载，单批延迟更低。端到端从 SDK 入口估计至 VTK 返回，不含采集、重建、读盘和屏幕出光。

### 合入长段排空修复后的最终复测

隔离 DSSI 加载最终 Release `Slam.dll`，SHA-256 `F5ACE43A3B49DB9F3A0E5855973EE089E70323B4AD90C7F1B9C22FE8AFC41612`，与 P6 长段核心一致。保持一帧预读、每个接受帧可发变化块，`featureBudgetMs=0`。488 帧依序输入并全部接受和融合；CPU 队列峰值 2，从未满队，退出时无待处理、跳过或失败。SDK 入口 / 跟踪 / 网格回调 / VTK 新牙面分别是 **24.79 / 24.85 / 24.84 / 21.25 Hz**。跟踪结果间隔 P95 **48 ms**；绘制间隔 P95 **55 ms**。扫描期间 487 个网格回调中有 416 个与首次绘制返回配对，SDK 入口到绘制返回 P50/P95 **87.77 / 110.10 ms**。见[节拍](../../../dist/frontend-latency-implementation/dssi-delta-interval1-final/cadence.txt)、[日志](../../../dist/frontend-latency-implementation/dssi-delta-interval1-final/run.log)、[实际加载模块与哈希](../../../dist/frontend-latency-implementation/dssi-delta-interval1-final/modules.json)。

| 同源 0–487 导出 | 顶点 / 面 | 最大连通面 PCA 三轴（mm） |
|---|---:|---:|
| 原 V3，DSSI 暂停前 | 79,573 / 151,391 | 64.03 / 50.38 / 14.61 |
| 最终 V3 候选，DSSI 暂停前 | 79,459 / 151,228 | 63.77 / 50.37 / 14.58 |
| legacy 原生前端 TSDF | 90,889 / 170,230 | 63.82 / 51.09 / 14.84 |

两份 DSSI 导出经过宿主网格清理，legacy 是 SDK 原始网格。[几何摘要](../../../dist/frontend-latency-implementation/dssi-delta-interval1-final/mesh-summary.json)未显示整体尺度退化；逐牙局部表面、真实缺洞及位姿精度仍需按发布门槛检查。

### 用户复测

用户反馈验证通过。可复查的隔离版回放日志 `%APPDATA%/AiditeSlamRefactorLive/DentalScanSystem_log/261121-211324.log` 同样使用 0–487 源帧和单帧预读。**488/488 接受并融合**，队列无失败或残留，重新导出了 `UpperbeforePause.ply`。SDK 入口 / 跟踪 / VTK 新牙面为 **22.50 / 22.56 / 20.79 Hz**；新牙面更新间隔 P95 **58 ms**，入口到绘制返回 P95 **119.98 ms**（449 个配对批次）。导出与显示通过；这一轮实测入口和跟踪均未达到 24.5 Hz，保留与隔离对照的差异，未据此推定原因或真机结果。

## P5：重定位与暂停

原日志 492 帧空窗 **32.582 s**，排入暂停后又等 **25.630 s**。新核心到该帧可能走普通恢复；最终长段明确进入特征 ReLOC，总计 **5.366 s**，其中恢复地图回放 **4.926 s**，等待特征任务 **247 ms**，随后精配准质量检查拒绝 492。两次恢复轨迹可能不同，不能把数字当成重定位的纯加速比。另一次[取消用例](../../../dist/frontend-latency-implementation/p5-pause/stdout.log)在 492 帧送入后发起 Pause，命中地图回放，**7.6 ms** 返回，492 没有提交位姿。特征任务中的暂停、成功重定位以及恢复后切颌仍需独立验收；整会话销毁可能等待已经进入的不可中断特征调用退出。

## P6：长段门槛

首轮 0–2272 帧压测发现，CPU 异步队列把 72 个无可融合输入当作永久失败，阻断 `Finish`；同类输入也会让恢复图反复重试同一提交。修复后，明确区分“无有效点”“过滤后无一致点”和真实融合错误。前两类保留已接受位姿、计数并推进对应图的游标；真实错误仍使排空失败。回归覆盖空帧之后继续融合以及恢复图游标前进。

最终长段仍以 40 ms 为目标送帧、每接受帧可发布变化块，特征等待预算 **2,500 ms** 仅用于压力对照。

| 验收项 | 最终长段 0–2272 |
|---|---|
| 逐帧对账 | **2,273 输入 = 2,211 接受 + 62 跟踪拒绝**。进入 CPU 后台队列的 **2,205 = 2,143 融合 + 62 无有效点跳过**；无一致点跳过、失败、残留均为 0。CPU 队列峰值 2、未满，最大等待约 7.0 ms。62 个跟踪拒绝与 62 个融合跳过是不同统计。 |
| 入口与跟踪 | 入口实际供帧 **15.39 Hz**、结果 **15.37 Hz**。入口满队 1,811 次，峰值 3，等待 P95 **152.7 ms**、最大 **12.68 s**。连续至少 15 帧接受且无特征 ReLOC 的 2,205 帧，结果 **24.21 Hz**，仍低于 24.5 Hz 门槛。 |
| 恢复停顿 | 492 的恢复地图回放约 **4.93 s**，2233 约 **4.16 s**；2233 起集中重复尝试特征重定位。最慢的 **1813** 单帧约 **12.56 s**，日志未进入特征 ReLOC，需在普通恢复/CPU 读回退路径继续拆账。 |
| 停扫与网格 | `Finish` 和 `Stop` 均返回 0 并导出。变化块拼接与同图全量补齐 PLY 逐字节一致；与停扫整模的 **333,595** 面全部配对，顶点最大差 **0.0000054 mm**，RGB 单通道最大差 **1**。这是同图发布一致性检查。 |

证据：[长段原始日志](../../../dist/frontend-latency-implementation/p6-long-drain-fix/stdout.log) · [队列与分段统计](../../../dist/frontend-latency-implementation/p6-long-drain-fix/paced-analysis.json) · [长段网格对照](../../../dist/frontend-latency-implementation/p6-long-drain-fix/mesh-validation.json) · [配置](../../../dist/frontend-latency-implementation/p6-long-drain-fix/algPara.json)和[工件哈希](../../../dist/frontend-latency-implementation/p6-long-drain-fix/manifest.json)。

### 发布判断

Release `SlamSample`、Tracking V3 全合同、公开 API 合同和 DSSI Release 构建均通过。隔离短段对照通过跟踪和绘制门槛，用户复测通过功能和绘制，跟踪未到 24.5 Hz；长段通过排空与同图网格检查，**没有通过吞吐门槛**。先移走首轮恢复必须等待的旧图补齐、定位 1813 的停顿，并在连续失败段限制重复的高成本尝试，再复跑 40 ms 长段和成功重定位。发布还需要稀疏 XYZ+颜色、续扫切颌及真机并发验收。整机通过之前用隔离配置回放，保留现用实扫包。

## 2026-11-22 · 部署到常用路径

`D:/DentalScanner_SlamRefactor_LiveTest_20261121` 已替换为与隔离回放一致的三件 EXE/DLL 和算法配置。原回放仍自动跑上颌 0–999，INI 只新增单帧预读；原标定和解码库哈希未变。旧文件及 SHA-256 保存在该包的 `_backup_frontend_latency_20261122`。从原路径启动时核对了[加载模块和哈希](../../../dist/frontend-latency-implementation/deploy-original-20261122/modules.json)；[日志](../../../dist/frontend-latency-implementation/deploy-original-20261122/run.log)确认 CUDA、增量网格和预读生效，全局优化仍为 off。该轮提前正常退出，退出前 6 帧全部接受、融合并导出网格，用于核对部署；没有形成新的一千帧性能结果。原病例和输出目录已还原。

## 复跑入口

界面操作、日志检查和真机试扫见[手动验收步骤](manual_verification.md)。

实施脚本和结果归档在本机忽略的 [dist/frontend-latency-implementation](../../../dist/frontend-latency-implementation/)，其中 [verify-runs.py](../../../dist/frontend-latency-implementation/verify-runs.py) 运行 40 ms 核心回放，[summarize-paced.py](../../../dist/frontend-latency-implementation/summarize-paced.py) 复算队列和正常区间，[run-dssi.ps1](../../../dist/frontend-latency-implementation/run-dssi.ps1) 执行隔离宿主对照、校验模块路径和哈希。两种执行脚本都要求空的运行输出位置；复跑时为新轮次指定新的结果标签或先迁移旧证据。较早的基线保存在 [dist/ui-latency-analysis](../../../dist/ui-latency-analysis/)。下列宿主复算排除了停止送帧后的网格和渲染：

```powershell
python tools/analyze_tracking_v3_ui_cadence.py dist/frontend-latency-implementation/dssi-delta-interval1-final/run.log --first 0 --last 487
python dist/ui-latency-analysis/p1-sweep/summarize.py
```

- 核心再跑时使用[脚本](../../../dist/ui-latency-analysis/p1-sweep/run-core.py)同级新证据目录、绝对输入和候选配置，固定复用 `dist/tracking-v3-smoke40/current_v3` 作工作目录。结束后归档本轮文件并清空该工作目录；不要动同目录级别的旧 `legacy_compare`。命令为 `SlamSample.exe <Upper> 0 487 <cfg> v3-smoke <tag> 120000`，设 `SLAM_SAMPLE_CALIB_PARAMS=<Upper>/calibParams.yml`，关闭 VTK 与网格导出。核查 `step=1`、`TRACKING_V3_LEGACY_OCTREE_OPTIONS`、`TRACKING_V3_PIPELINE_RUNTIME_SUMMARY` 和世界位姿 CSV。
- 宿主用[隔离副本准备脚本](../../../dist/ui-latency-analysis/p1-sweep/prepare-dssi.py)及[运行脚本](../../../dist/ui-latency-analysis/p1-sweep/run-dssi.ps1)。复跑时把脚本放在新的试验目录，并采用新的日志组织名和病例；核对加载模块、源帧范围、Q 和计时标志。归档每轮 `run.log`、`modules.json`、配置信息和 `UpperbeforePause.ply`。
- legacy 40 ms 标杆用[已归档的接口压测程序](../../../dist/ui-latency-analysis/legacy-fixed25/legacy-probe.cpp)和对应的 SDK（`FF8C16B5…C27319`）。使用 legacy [`compare.py`](../../../.agents/skills/slam-ui-latency/scripts/compare.py) 对 A/C 的 PipeLag 样本按共同正常段、同帧配对复算。当前 legacy checkout 不能替代归档 DLL 的版本证据。
