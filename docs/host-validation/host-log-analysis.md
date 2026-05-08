# DentalScanSystem.exe 日志分析

## 1. 日志目录与文件

### 1.1 日志根目录

**观察到的日志目录**：
```
C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log
```

**构造逻辑**：`Settings\Settings.cpp:293-317`

```cpp
set = new QSettings(QSettings::IniFormat, QSettings::UserScope,
    aftercure::Settings::GetComporateName(), aftercure::Settings::GetProjectName());
// ...
const QFileInfo ini_f(set->fileName());
const QString active_path = ini_f.absolutePath();
LoadingLogs(active_path + "/" + aftercure::Settings::GetProjectName() + "_log");
```

`Settings::Init()` 创建的是 `QSettings::UserScope` 存储，文件路径由 Windows 用户配置目录 + 组织名 (Aidite) + 项目名 (DentalScanSystem) 构成。日志目录 `DentalScanSystem_log` 是从该配置文件的父目录路径派生出来的。

**重要区分：应用设置存储路径 vs. 运行时扫描配置路径**

| 路径类型 | 来源 | 位置 |
|----------|------|------|
| QSettings UserScope 存储 | `Settings::Init()` 第293行 | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem\` |
| 日志目录 | 从 QSettings 文件路径派生（第317行） | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\` |
| 运行时 ss_config.ini | 相对路径 `"ss_config.ini"`（第239行 ScanService 读取） | 取决于可执行文件运行时工作目录（CWD） |

**结论**：观察到的用户日志目录与 UserScope 设置存储路径一致，但这**不能直接证明** ScanService 运行时读取的 `ss_config.ini` 也位于同一目录。ScanService 使用的是相对路径解析，其实际位置取决于 EXE 启动时的工作目录。

### 1.2 文件命名规则

日志文件名构造位于 `Settings\Settings.cpp:226`：

```cpp
const QString Log_file_name = log_activity_path + "/" + QDate::currentDate().toString("yyMMdd") + QTime::currentTime().toString("-HHmmss.log");
```

**命名格式**：
```
{YYMMDD}-{HHMMSS}.log
```

**示例**：`260427-153831.log` 表示 2026年4月27日 15:38:31 创建的日志文件。

### 1.3 时间戳格式

日志时间戳格式由 spdlog 框架决定，格式为：
```
[YYYY-MM-DD HH:MM:SS.mmm] [level] message
```

**示例**：
```
[2026-04-25 15:58:36.110] [info] Local Scanner  Cap  Start!
[2026-04-25 16:00:10.660] [info] PauseSlam scanMesh points:166405 took:12485
```

### 1.4 日志文件轮转策略

- 日志文件**不自动轮转**，每次启动程序创建新文件
- 文件名包含启动时间的秒级时间戳（`HHMMSS`），确保唯一性
- 需手动清理或移动旧日志文件

---

## 2. 日志格式分析

### 2.1 时间戳格式

spdlog 默认时间戳格式：`[YYYY-MM-DD HH:MM:SS.mmm]`

- **年-月-日**：4位年-2位月-2位日
- **时:分:秒.毫秒**：24小时制，毫秒精度

### 2.2 关键事件关键词

根据源代码 `LogInfo()` 调用分析和 backup 日志实际内容，关键事件及对应日志关键词：

| 事件 | 可能的日志关键词 | 代码位置 |
|------|----------------|----------|
| 扫描开始 | `Local Scanner  Cap  Start!`（本地扫描）或 `Scanner  Cap  Start!`（设备扫描） | ScanService.cpp:398 |
| 停止扫描 | `PauseSlam scanMesh points:` | ScanService.cpp:881 |
| 优化进度 | `SignalOptimizeProgress(15/30/45/55/95/100)`（候选，需在目标日志中确认） | ScanServiceRender.cpp:1840-2043 |
| 重建开始 | `ExecuteReconstructionTask: Processing jawType =`（候选，需在目标日志中确认） | ScanServiceRender.cpp:1835 |
| 重建完成 | `SignalOptimizeProgress(100)`（候选，需在目标日志中确认） | ScanServiceRender.cpp:2043 |

**说明**：上述四个 backup 日志均使用 `Local Scanner  Cap  Start!`，而其他源码分支中可能使用无 `Local` 前缀的 `Scanner  Cap  Start!`。实际提取时请同时搜索两种变体。

### 2.3 日志级别

源代码 `Log\Log.cpp:54-60`：

```cpp
#ifndef NDEBUG
    LOG->set_level(spdlog::level::level_enum::trace);  // DEBUG 构建：trace 级别
#else
    LOG->set_level(spdlog::level::level_enum::info);  // RELEASE 构建：info 级别
#endif
    LOG->set_level(spdlog::level::level_enum::trace); // 强制设置为 trace
```

**结论**：强制设置为 trace 级别，所有日志均会输出。

### 2.4 示例日志行（来自 backup 目录）

从 `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup` 目录中的实际日志文件提取的关键行：

**文件 `260425-155831-new.log`（new 版本，新算法）**：
```
[2026-04-25 15:58:36.110] [info] Local Scanner  Cap  Start!
[2026-04-25 16:00:10.660] [info] PauseSlam scanMesh points:166405 took:12485
```
扫描耗时：16:00:10.660 - 15:58:36.110 ≈ 94,550 ms（约 94.5 秒），`took:12485` 为 PauseSlam 自身操作耗时。

**文件 `260425-160235-old.log`（old 版本，旧算法）**：
```
[2026-04-25 16:02:38.881] [info] Local Scanner  Cap  Start!
[2026-04-25 16:04:13.141] [info] PauseSlam scanMesh points:164938 took:15250
```
扫描耗时：16:04:13.141 - 16:02:38.881 ≈ 94,260 ms（约 94.3 秒），`took:15250` 为 PauseSlam 自身操作耗时。

**文件 `260425-162904-old.log`（old 版本，旧算法）**：
```
[2026-04-25 16:29:07.987] [info] Local Scanner  Cap  Start!
[2026-04-25 16:30:51.140] [info] PauseSlam scanMesh points:165843 took:15906
```
扫描耗时：16:30:51.140 - 16:29:07.987 ≈ 103,153 ms（约 103.2 秒），`took:15906` 为 PauseSlam 自身操作耗时。

**文件 `260425-163454-new.log`（new 版本，新算法）**：
```
[2026-04-25 16:34:59.261] [info] Local Scanner  Cap  Start!
[2026-04-25 16:36:37.689] [info] PauseSlam scanMesh points:169302 took:11766
```
扫描耗时：16:36:37.689 - 16:34:59.261 ≈ 98,428 ms（约 98.4 秒），`took:11766` 为 PauseSlam 自身操作耗时。

**注**：`SignalOptimizeProgress` 和 `ExecuteReconstructionTask` 未在这四个 backup 日志中出现——这些日志记录的是扫描采集阶段，停止后的优化重建阶段未在此时触发。实际使用时需在完整日志中确认这些事件是否存在。

---

## 3. 计时提取方法

### 3.1 关键时间点定义

#### 起点事件：扫描开始

**日志关键词（双版本）**：
- `Local Scanner  Cap  Start!`（本地扫描触发，四个 backup 日志均为此版本）
- `Scanner  Cap  Start!`（设备扫描触发，可能出现在其他日志中）

**代码位置**：`ScanService.cpp:398`

**说明**：当用户点击"开始扫描"或程序自动触发扫描时记录。实际提取时请同时匹配两种变体。

#### 终点事件：停止扫描完成

**日志关键词**：`PauseSlam scanMesh points:`

**代码位置**：`ScanService.cpp:881`

**说明**：`PauseSlam` 是用户点击"停止扫描"后 SLAM 暂停时记录，日志中的 `took:{}` 字段（毫秒）为该操作自身耗时。

**候选终点（需在目标日志中确认）**：`SignalOptimizeProgress(100)` —— 这是优化重建全部完成信号，但四个 backup 日志中均未出现该事件（这些日志只覆盖到扫描停止，未进入后处理）。

### 3.2 扫描持续时间计算（适用于历史对比）

四个 backup 日志均可使用以下方式计算扫描持续时间：

```
扫描持续时间 = "PauseSlam scanMesh points:" 时间戳 - "Local Scanner  Cap  Start!" 时间戳
```

**示例计算**：

| 日志文件 | 开始事件时间戳 | 停止事件时间戳 | 扫描持续时间 |
|----------|---------------|---------------|-------------|
| 260425-155831-new.log | 15:58:36.110 | 16:00:10.660 | ≈ 94.5 秒 |
| 260425-160235-old.log | 16:02:38.881 | 16:04:13.141 | ≈ 94.3 秒 |
| 260425-162904-old.log | 16:29:07.987 | 16:30:51.140 | ≈ 103.2 秒 |
| 260425-163454-new.log | 16:34:59.261 | 16:36:37.689 | ≈ 98.4 秒 |

**注意**：`PauseSlam` 日志中的 `took:{}` 字段（毫秒）是该操作自身耗时，**不是**总扫描时间。总扫描时间必须用两个事件的时间戳相减得到。

### 3.3 按时间窗口过滤

日志文件本身包含了完整的毫秒级时间戳信息，与 `ss_config.ini` 的实际位置无关。通过日志文件名的日期时间前缀可以精确定位到特定时间段的日志：

```
# 查找特定日期的日志
260425-*.log  # 2026年4月25日所有日志

# 查找特定小时内的日志
260425-16*.log  # 2026年4月25日 16:00-16:59 的日志
```

### 3.4 异常与空日志处理

**如果关键事件缺失**：

| 情况 | 处理方式 |
|------|----------|
| 无 "Local Scanner  Cap  Start!" | 检查是否使用了设备扫描（非本地扫描），尝试搜索 `Scanner  Cap  Start!`（无 `Local` 前缀） |
| 无 "PauseSlam" | 扫描被中断或程序异常退出 |
| 无 "SignalOptimizeProgress(100)" | 优化被中断，检查是否有 "Error" 或 "failed" 日志 |
| 日志文件不存在 | 确认日志目录路径是否正确（`%AppData%\Aidite\DentalScanSystem_log`） |

**注意**：日志目录位置基于 UserScope QSettings 派生，与 ScanService 运行时读取的 `ss_config.ini` 位置是两个独立的路径。即使 ScanService 的配置文件因 CWD 不同而有所差异，日志文件的记录仍然是完整且可用的。

---

## 4. 与 SlamSample [PERF] 标签的差异

**重要说明**：DentalScanSystem_log 的时间戳与 SlamSample 的 [PERF] 标签**不是同一套计时体系**。

| 特性 | DentalScanSystem_log | SlamSample [PERF] 标签 |
|------|---------------------|----------------------|
| 精度 | 毫秒（spdlog 时间戳） | 微秒级（代码级 instrumentation） |
| 层级 | 应用层日志 | SLAM DLL 内部精确计时 |
| 用途 | 应用状态追踪 | 性能分析、瓶颈定位 |
| 典型标签 | `[info] Local Scanner  Cap  Start!` | `[PERF][GO] KeyFrameOptimization took 12345us` |

**不能直接混用**：
- DentalScanSystem_log 适合估算"用户感知"的扫描时长
- [PERF] 标签适合精确定位 SLAM 内部的优化耗时

两者结合使用的方法：
1. 用 DentalScanSystem_log 的时间戳确定扫描时间窗口
2. 在该时间窗口内查找 [PERF] 标签进行细粒度分析

---

## 5. 快速提取脚本示例

### 5.1 提取扫描持续时间

```bash
# 查找最新日志文件
LOG_DIR="C:/Users/lenovo/AppData/Roaming/Aidite/DentalScanSystem_log"
LOG_FILE=$(ls -t "$LOG_DIR"/*.log | head -1)

# 提取关键时间戳（同时搜索两种扫描开始变体）
START=$(grep -E "Local Scanner  Cap  Start!|Scanner  Cap  Start!" "$LOG_FILE" | head -1 | cut -d'[' -f2 | cut -d']' -f1)
PAUSE=$(grep "PauseSlam scanMesh points:" "$LOG_FILE" | tail -1 | cut -d'[' -f2 | cut -d']' -f1)

echo "扫描开始: $START"
echo "停止暂停: $PAUSE"
```

### 5.2 提取优化进度时间线

```bash
LOG_FILE="C:/Users/lenovo/AppData/Roaming/Aidite/DentalScanSystem_log/260427-153831.log"

# 提取所有优化进度点
grep "SignalOptimizeProgress" "$LOG_FILE"
```

---

## 6. 参考代码索引

| 功能 | 文件位置 | 行号 |
|------|----------|------|
| 日志初始化 | Settings.cpp | 317 |
| 日志文件名构造 | Settings.cpp | 226 |
| 日志框架 (spdlog) | Log.cpp | 1-72 |
| 扫描开始日志 | ScanService.cpp | 398 |
| 停止扫描日志 | ScanService.cpp | 881 |
| 优化进度信号 | ScanServiceRender.cpp | 1840-2043 |
| 重建任务执行 | ScanServiceRender.cpp | 1835 |
