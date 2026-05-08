# 人工链路 vs developer_auto_scan.flag 链路等价性评估

**版本**: v1.0 / 2026-04-28
**配合文档**: `host-manual-validation-sop.md`、`host-semi-auto-validation.md`、`host-scan-flag-analysis.md`
**评估目标**: 判定纯人工操作链路与 `developer_auto_scan.flag` 半自动链路之间的等价程度，明确何种场景下可互相替代、何种场景下不可。

---

## 1. 评估范围与方法

### 1.1 评估对象

| 链路 | 入口 | 定义文档 |
|---|---|---|
| 人工链路 | 用户手动点击"扫描"/"停止扫描"按钮 | `host-manual-validation-sop.md` |
| 半自动链路 | `developer_auto_scan.flag` 触发 QTimer 定时序列 | `host-semi-auto-validation.md` |

### 1.2 评估维度

从以下四个维度逐一对比两条链路：

1. **启动方式** — 如何触发扫描开始
2. **扫描触发与帧采集** — 数据流是否一致
3. **停止语义** — 何时、以何种条件停止扫描
4. **停止后优化/重建路径** — 停止后宿主内部的后续处理是否一致

### 1.3 评估方法

以代码静态分析为主，结合已完成的宿主代码阅读结论。不依赖运行时黑盒观测。

---

## 2. 逐维度等价性分析

### 2.1 启动方式

| 对比项 | 人工链路 | developer_auto_scan.flag 链路 |
|---|---|---|
| 触发入口 | 用户点击 UI 按钮 | QTimer::singleShot(4000, StartScanner) |
| 实际调用函数 | Widget::StartScanner() → _serviceInterface.StartScanner() | 同左，调用同一函数 |
| Service 层感知 | 无特殊 flag 影响 | 无特殊 flag 影响 |
| 上下文环境 | 宿主已稳定运行，用户就绪后点击 | 宿主启动后 4 秒自动触发 |

**等价性判断：部分等价**

**依据**：
- `Widget::StartScanner()`（`Widget.cpp:903-906`）是纯粹的直通调用 `_serviceInterface.StartScanner()`，无论是人工点击还是 QTimer 触发，最终走的是同一条代码路径。
- ServiceInterface 层不检测 `developer_auto_scan.flag`（仅检测 `developer_auto_resume_only.flag`），因此不会因为 flag 存在而进入任何旁路逻辑。
- 差异点：人工链路中用户可能等待数秒到数十秒才点击，而 flag 链路固定 4 秒触发。但此差异仅影响**触发时间**，不影响触发后的代码路径。

### 2.2 扫描触发与帧采集

| 对比项 | 人工链路 | developer_auto_scan.flag 链路 |
|---|---|---|
| 数据来源 | ss_config.ini 中 LocalFrame.imgDir.* 指定的本地帧 | 同左 |
| 帧读取路径 | ScanServiceIo.cpp → ss_config.ini → 读取 LocalFrame | 同左 |
| fps 配置 | ss_config.ini 中 Scanner.fps | 同左 |
| Service 层处理 | 正常 ScanService 处理链路 | 同左 |

**等价性判断：完全等价**

**依据**：
- `developer_auto_scan.flag` 分支（`Widget.cpp:307-377`）不包含任何 QSettings 操作，不读写 `ss_config.ini`，不修改 `imgDir.*`。
- ServiceInterface 层完全不感知该 flag 的存在，帧采集链路不受任何影响。
- 两条链路使用完全相同的 `ss_config.ini`、`algPara.json`、数据目录和 fps 配置。
- 帧到达 Service 层后，Slam.dll 接收到的数据流和调用方式完全一致。

### 2.3 停止语义

| 对比项 | 人工链路 | developer_auto_scan.flag 链路 |
|---|---|---|
| 停止触发条件 | 用户观察到约 1100 帧后手动点击"停止扫描" | QTimer 固定延时（Upper 10s, Lower 10s, Occ1 10s, Occ3 8s） |
| 停止函数 | Widget::StopScanner() → _serviceInterface.StopScanner() | 同左，调用同一函数 |
| 帧数控制 | 用户根据帧进度实时判断 | 无帧数感知，纯时间驱动 |
| 颌位数量 | 用户可自由选择扫描哪些颌位 | 固定 Upper → Lower → Occ1 → Occ3 → Occ4 序列 |
| 单颌位扫描帧数 | 由用户决定（"约 1100 帧"为总观察口径） | 由固定秒数 × fps 隐含决定 |

**等价性判断：不等价**

**依据**：
- 这是两条链路最核心的不等价点。人工链路中用户的核心行为是"观察到约 1100 帧后点击停止"，这是一个**基于状态的停止决策**。flag 链路的停止是**基于时间的固定触发**，与帧数无关。
- `developer_auto_scan.flag` 的 QTimer 定时器（`Widget.cpp:314-377`）硬编码了 4s/14s/15s/16s/26s/... 等时间点，从未读取任何帧计数或 Slam 状态。
- 宿主日志中用户历史观察的"约 1100 帧"是一个总帧数口径。flag 链路中每个颌位独立扫描约 10 秒（以 fps=22 估算约 220 帧/颌位），4 个颌位总计约 880 帧，与人工链路的 ~1100 帧存在约 20% 偏差。
- 即使通过调整 fps 或时长使名义帧数接近 1100，这仍然是"凑巧接近"而非"基于帧数停止"，不具备统计意义。

### 2.4 停止后优化/重建路径

| 对比项 | 人工链路 | developer_auto_scan.flag 链路 |
|---|---|---|
| StopScanner 后续处理 | _serviceInterface.StopScanner() → PauseSlam → 优化运算 | 同左 |
| Service 层 flag 检测 | 无 developer_auto_scan.flag 相关检测 | 同左 |
| 重建线程 | 正常 join 等待和重建流程 | 同左 |
| ReconstructTexture | 正常执行 | 同左 |

**等价性判断：完全等价**

**依据**：
- `Widget::StopScanner()`（`Widget.cpp:908-911`）是纯粹的直通调用 `_serviceInterface.StopScanner()`。
- ServiceInterface 层只检测 `developer_auto_resume_only.flag`（`ScanService.cpp:945`、`ScanServiceRender.cpp:533,1362`），不检测 `developer_auto_scan.flag`。
- 因此停止后的 PauseSlam、优化运算、重建线程等后续处理链路完全一致。
- 这意味着：如果两条链路在相同帧数下停止，停止后的优化运算耗时是可直接对比的。问题仅在于两条链路可能**停在完全不同的帧数上**。

---

## 3. 等价性分级总结

| 维度 | 等价性 | 级别 |
|---|---|---|
| 启动方式 | 调用路径一致，仅触发时机不同 | 部分等价 |
| 帧采集 | 数据源、配置、处理链路完全一致 | 完全等价 |
| 停止语义 | 人工基于帧数决策 vs 固定时间触发，帧数不对齐 | 不等价 |
| 停止后处理 | Service 层不感知 flag，处理链路完全一致 | 完全等价 |

### 综合判断

> **综合等价性：部分等价**
>
> 两条链路在帧采集和停止后处理两个维度上完全等价，在启动方式上部分等价，但在停止语义这一关键维度上不等价。由于"约 1100 帧停止"是用户验证的核心口径，停止语义的不等价决定了两条链路不能直接互换用于最终性能裁决。

---

## 4. 代码依据索引

| 判断 | 代码依据 |
|---|---|
| StartScanner 直通调用 | `Widget.cpp:903-906`：`_serviceInterface.StartScanner()` |
| StopScanner 直通调用 | `Widget.cpp:908-911`：`_serviceInterface.StopScanner()` |
| flag 不改写 ss_config.ini | `Widget.cpp:307-377`：无 QSettings 操作 |
| Service 层不感知 flag | `ScanService.cpp:945`：仅检测 `developer_auto_resume_only.flag` |
| flag 停止为固定时间 | `Widget.cpp:319-377`：QTimer::singleShot 硬编码延时 |
| Service 层不跳过重建 | `ScanServiceRender.cpp:533,1362`：仅对 resume_only 跳过，对 auto_scan 不检测 |

---

## 5. 适用场景判定

基于以上等价性分析，明确两类场景：

### 5.1 可使用 developer_auto_scan.flag 的场景

| 场景 | 适用原因 | 注意事项 |
|---|---|---|
| 冒烟测试 | 可验证 DLL 替换后程序是否正常启动、扫描、停止 | 不用于性能对比 |
| 回归检查 | 固定 UI 序列可快速检测粗粒度退化 | 不替代人工验证 |
| 辅助定位 | 固定时序减少人工操作抖动，便于对齐日志 | 结论需人工链路确认 |
| 验证 DLL 加载正确性 | 确认宿主正确加载了新/旧 DLL | 仅用于加载验证 |

### 5.2 不可使用 developer_auto_scan.flag 的场景

| 场景 | 不适用原因 |
|---|---|
| 最终性能裁决 | 停止帧数与人工链路不对齐，优化运算耗时不可直接对比 |
| "约 1100 帧"口径复现 | flag 无法基于帧数停止，与用户操作口径不一致 |
| 优化阶段耗时对比 | 帧数差异导致优化运算输入不同，耗时不可直接比较 |
| 替代人工 SOP | 用户要求最终结论基于人工链路 |

---

## 6. 如果仍需使用 flag 做近似对比

若用户在理解上述不等价性后仍希望使用 `developer_auto_scan.flag` 做近似参考对比，必须满足以下条件：

1. **固定 fps 配置**：确保 `ss_config.ini` 中 `Scanner.fps` 不变。
2. **记录实际帧数**：从日志中提取每次 StopScanner 时 Slam 实际处理的帧数，而非假设固定帧数。
3. **同版本内对比**：仅在同一 flag 流程下对比新旧 DLL，不得跨链路混比。
4. **标注不等价性**：结论中必须明确标注"基于固定时序而非帧数口径"。
5. **人工最终确认**：flag 流程得出的趋势必须由人工链路最终确认。

---

## 7. 结论

| 项目 | 结论 |
|---|---|
| 整体等价性 | **部分等价** — 帧采集和停止后处理完全等价，停止语义不等价 |
| 核心不等价点 | 停止时机：人工基于帧数决策 vs flag 基于固定时间触发 |
| 对性能裁决的影响 | 停止帧数不同导致优化运算输入不同，耗时不可直接比较 |
| 可用场景 | 冒烟、回归检查、辅助定位、DLL 加载验证 |
| 不可用场景 | 最终性能裁决、"约 1100 帧"口径复现、优化阶段耗时直接对比 |
| 最终裁决权归属 | 纯人工链路（`host-manual-validation-sop.md`） |
