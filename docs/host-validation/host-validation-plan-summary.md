# 第三方宿主场景验证计划（汇总文档）

**版本**: v1.0 / 2026-04-28
**性质**: 本文档汇总项目内结论与第三方宿主验证方案，供执行人员按图操作。
**结构**: 第一部分为本项目 SlamSample 参考结论（非最终结论）；第二部分为宿主验证方案。

---

## 第一部分：本项目 SlamSample 参考结论

> **重要声明**：本部分结论仅适用于项目内 `SlamSample` 环境，不代表客户宿主场景的最终判定。任何对客户场景的推论都必须经过宿主验证后才能做出。

### 1.1 测试方式

在两个完全隔离的源码/构建空间中对基线版本与当前版本施加等价性能插桩，使用同一数据、同一暂停帧（1060 帧）、同一调用方式运行 `Slam.dll`，每版本至少 3 次。

### 1.2 核心结果

| 阶段 | 旧版 (avg, ms) | 新版 (avg, ms) | 变化率 |
|---|---|---|---|
| global_optimization total | 17,682 | 10,496 | **-41%** |
| refusion | 13,059 | 6,162 | **-53%** |
| registration_total | 4,237 | 3,972 | -6% |
| iter_loop_total | 584 | 1,218 | +109%（回归点） |

新版整体更快（-41%），但 iter 循环出现显著回归（+109%），iter 次数从 7 跃升至 50。

### 1.3 与宿主历史观察的矛盾

宿主日志中用户观察到：优化运算耗时新版 ~4,500 ms vs 旧版 ~3,500 ms，**旧版快 22%**。这与 SlamSample 中 registration_total 新版净正（-6%）方向不同，是推进宿主验证的核心动因。

### 1.4 局限性

1. 运行入口不同（SlamSample 命令行 vs DentalScanSystem 宿主）
2. 数据集单一
3. iter_count 差异未归因
4. 宿主线程调度/渲染/负载因素在 SlamSample 中不存在
5. 两套数据方向不一致，无法互为替代

详细结论参见：`D:\code\slam\docs\conclusion-2026-04-27-in-project-slam-comparison.md`

---

## 第二部分：第三方宿主验证方案

### 2.1 验证目标

在第三方宿主 `DentalScanSystem.exe` 中，通过可控的 DLL 替换对比，判定"新 `Slam.dll` 优化阶段是否比 `Slam.dll0421` 慢"这一用户历史观察是否稳定复现。

**核心判定标准**：如果新 `Slam.dll` 优化阶段在宿主场景中确实比 `Slam.dll0421` 慢，则必须解释原因并提出优化动作。

### 2.2 固定环境

| 项目 | 固定值 |
|---|---|
| 宿主运行目录 | `D:\code\dentalscanserviceinterface\build\Release` |
| 宿主程序 | `DentalScanSystem.exe` |
| 验证对象 | `Slam.dll`（编译时链接，非 `TeethScanAlgorithm.dll`） |
| 旧版本锚点 | `Slam.dll0421` |
| algPara.json | 必须从当前项目复制到 `build\Release` |
| 日志目录 | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log` |
| 数据目录 | `D:/data/output260409_occ_test`（ss_config.ini 中 imgDir.*） |
| fps | 22 |

### 2.3 两条验证链路

本方案提供两条验证链路，职责与优先级不同：

#### 链路一：纯人工链路（最终裁决链）

- **定义文档**：`host-manual-validation-sop.md`
- **操作**：替换 DLL → 启动 → 手动点击"扫描" → 约 1100 帧手动点击"停止" → 收集日志
- **定位**：最终裁决，结论直接决定判定结果
- **要求**：每版本至少 3 次有效运行
- **关键约束**：不使用任何 developer flag

纯人工链路 SOP 包含 14 个步骤，覆盖：确认目标 → 关闭程序 → 备份 DLL → 替换 DLL → 校验 ss_config.ini → 复制 algPara.json → 确认无 developer flag → 启动 → 点击扫描 → 约 1100 帧停止 → 等待完成 → 收集日志 → 校验配置是否漂移 → 恢复环境。

#### 链路二：半自动链路（辅助证据链）

- **定义文档**：`host-semi-auto-validation.md`
- **操作**：放置 `developer_auto_scan.flag` → 启动 → 程序自动执行 51 秒固定 UI 序列 → 收集日志 → 删除 flag
- **定位**：辅助证据，可用于冒烟/回归检查/辅助定位，不可替代人工最终裁决
- **关键约束**：
  - 不写入 `ss_config.ini`，不修改 `imgDir.*`（安全）
  - 停止时机为固定时间而非帧数，**不满足"约 1100 帧"口径**

#### 等价性评估

| 维度 | 等价性 | 说明 |
|---|---|---|
| 帧采集 | 完全等价 | 数据源、配置、处理链路一致 |
| 停止后处理 | 完全等价 | Service 层不感知 flag |
| 启动方式 | 部分等价 | 调用同一函数，仅触发时机不同 |
| 停止语义 | **不等价** | 人工基于帧数 vs flag 基于固定时间 |

**综合结论**：部分等价。因停止语义不等价，半自动链路不可替代人工链路做最终性能裁决。

详细等价性分析参见：`host-equivalence-evaluation.md`

### 2.4 运行前准备

每次验证前必须完成以下准备（参见 `host-dll-and-config-protocol.md`）：

1. **完全关闭** `DentalScanSystem.exe`，确认进程已退出
2. **备份**当前 `Slam.dll`（带轮次/时间戳命名）
3. **替换**为本轮目标版本 DLL，记录哈希值
4. **校验** `ss_config.ini`：重点字段 `LocalFrame.imgDir.*`、`LocalFrame.onoff`、`Scanner.fps`、`BiteAlign.mode`，做运行前快照
5. **复制** `algPara.json` 到 `build\Release`，记录哈希值
6. **确认**不存在误留的 `developer_*.flag`（除非本轮为半自动链路）

### 2.5 日志采集与分析

#### 日志定位

- 目录：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log`
- 命名：`{YYMMDD}-{HHMMSS}.log`
- 通过启动时间锁定本轮日志

#### 关键事件

| 事件 | 日志关键词 | 用途 |
|---|---|---|
| 扫描开始 | `Local Scanner  Cap  Start!` | 时间线起点 |
| 停止完成 | `PauseSlam scanMesh points:` | 优化阶段核心指标 |
| 优化耗时 | `PauseSlam ... took:` | **核心判定指标** |

#### 归档规范

日志归档命名模板：`host-{mode}-{version}-run-{NN}.log`
- mode: `manual` 或 `auto`
- version: `new` 或 `old`
- 每次运行必须同时归档日志和对应 `ss_config.ini` 快照

详细日志分析参见：`host-log-analysis.md`、`host-log-archive-rules.md`、`host-timing-template.md`

### 2.6 判定标准

#### 三类判定结果

| 结果 | 含义 | 记号 |
|---|---|---|
| 复现 | 新版优化阶段确实比基线慢，满足触发条件 | REPRODUCED |
| 未复现 | 新版不比基线慢，或差异在可接受范围内 | NOT_REPRODUCED |
| 证据不足 | 现有数据无法支持判定 | INSUFFICIENT |

#### 单次判据（S1-S4 全部满足）

| 条件 | 内容 |
|---|---|
| S1 | DLL 替换已完成并记录 |
| S2 | 关键日志事件完整（Start + PauseSlam） |
| S3 | 新版 PauseSlam took > 旧版，差值 ≥ 500 ms |
| S4 | 变慢幅度 ≥ 10%（相对旧版） |

#### 多次判据

| 情况 | 判定 |
|---|---|
| 3 次中 ≥ 2 次满足 S1-S4 | 复现 |
| 中位数差值 < 300 ms 且 ≤ 1 次满足 | 未复现 |
| 其余 | 证据不足，追加至 5 次 |

#### 链路优先级

- 人工链路结论为最终裁决依据
- 半自动链路仅作辅助证据，不能推翻人工链路结论
- 两条链路结论一致时，可信度提升

详细判定标准参见：`host-validation-criteria.md`

### 2.7 风险控制

10 项已识别风险：

| 编号 | 风险 | 优先级 | 核心缓解措施 |
|---|---|---|---|
| R1 | ss_config.ini 数据目录漂移 | 高 | 运行前快照 + 逐字段核对 |
| R2 | algPara.json 版本不一致 | 高 | 每轮强制复制 + 哈希记录 |
| R3 | CWD 与 EXE 目录歧义 | 高 | 固定从 build\Release 启动 |
| R4 | 人工点击时机误差 | 高 | 每版本 ≥ 3 轮，看趋势不看单点 |
| R5 | 日志事件缺失 | 高 | 运行后第一时间锁定关键行 |
| R6 | flag 残留影响下一轮 | 中 | 启动前检查 + 用后立即删除 |
| R7 | DLL ABI 兼容性问题 | 高 | 替换前完全关闭程序 |
| R8 | 宿主环境与 SlamSample 不一致 | 高 | 承认差异，不混用计时体系 |
| R9 | BiteAlign.mode 被改写 | 中 | 纳入必检字段 |
| R10 | 上一轮残留未恢复 | 中 | 固定恢复流程 + 环境清洁检查 |

详细风险清单参见：`host-risk-inventory.md`

### 2.8 复现后的强制后续动作

当判定为**复现**时：

1. **解释原因**：定位到具体函数/算法路径/参数变更，给出量化原因
2. **提出优化方案**：可执行方案 + 预估收益
3. **在宿主中验证优化效果**：确认优化阶段耗时回归至与 `Slam.dll0421` 持平或更优

---

## 附录：文档索引

| 文档 | 内容 |
|---|---|
| `conclusion-2026-04-27-in-project-slam-comparison.md` | 本项目 SlamSample 测试结论（参考） |
| `host-runtime-layout.md` | 宿主运行目录与路径分析 |
| `host-config-baseline.md` | ss_config.ini 基线与锁定规范 |
| `host-scan-flag-analysis.md` | developer_auto_scan.flag 安全性分析 |
| `host-log-analysis.md` | 宿主日志格式与分析方法 |
| `host-manual-validation-sop.md` | 纯人工复现 SOP（14 步） |
| `host-semi-auto-validation.md` | 半自动 flag 复现流程 |
| `host-dll-and-config-protocol.md` | DLL/algPara.json 替换协议 |
| `host-log-archive-rules.md` | 日志归档规范 |
| `host-timing-template.md` | 时间分析模板 |
| `host-equivalence-evaluation.md` | 人工 vs 半自动等价性评估 |
| `host-risk-inventory.md` | 风险清单（10 项） |
| `host-validation-criteria.md` | 判定标准（复现/未复现/证据不足） |
