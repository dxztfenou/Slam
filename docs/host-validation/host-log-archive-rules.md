# 第三方宿主验证：日志采集、命名与归档规范

## 1. 概述

本文档定义 DentalScanSystem 日志的采集、命名与归档规则，确保不同版本、不同模式的日志可追溯、可对比、可扩展。

后续 Task 10（时间分析模板）与 Task 13（判据设计）将基于本规范的命名与归档结果进行，因此必须严格遵守。

---

## 2. 术语定义

| 术语 | 说明 |
|------|------|
| **宿主日志** | DentalScanSystem.exe 运行产生的日志，原始路径 `%AppData%\Aidite\DentalScanSystem_log` |
| **备份目录** | 历史归档根目录 `...\DentalScanSystem_log\backup` |
| **归档日志** | 经过命名规范重命名后的日志文件 |
| **配置快照** | ss_config.ini 或 algPara.json 在某次运行前的完整副本或 hash |
| **Slam.dll 版本标识** | 用于标记当前加载的 Slam.dll 版本（如 `current`、`0421`） |

---

## 3. 日志源目录与文件名格式

### 3.1 日志根目录

```
C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log
```

### 3.2 原始文件名格式

```
{YYMMDD}-{HHMMSS}[-{variant}].log
```

**示例**：
- `260425-155831-new.log`
- `260425-160235-old.log`
- `260427-153831.log`

**说明**：
- `YYMMDD`：年（后两位）、月、日
- `HHMMSS`：时、分、秒（24小时制）
- `-new`/`-old`：可选变体后缀，表示算法版本（来源于源码编译选项或调试分支）
- 每次程序启动创建新文件，文件名包含秒级时间戳，确保唯一性

### 3.3 日志时间戳格式（spdlog）

```
[YYYY-MM-DD HH:MM:SS.mmm] [level] message
```

**示例**：
```
[2026-04-25 15:58:36.110] [info] Local Scanner  Cap  Start!
```

---

## 4. 归档命名模板

### 4.1 模板概览

归档文件名由以下字段按顺序组成：

```
host-{mode}-{versionTag}-run-{runId}{,-snapshot-info}.log
```

| 字段 | 含义 | 示例 |
|------|------|------|
| `host` | 固定前缀，表示宿主日志 | `host` |
| `{mode}` | 运行模式 | `manual` / `auto-scan` |
| `{versionTag}` | Slam.dll 版本标识 | `current` / `0421` / `v2.3.1` |
| `{runId}` | 两位数轮次编号（从 01 开始） | `01`、`02` |
| `-snapshot` | 可选快照后缀 | （见 4.3 节） |

### 4.2 两套推荐模板

#### 模板 A：人工链路（manual）

```
host-manual-{versionTag}-run-{runId}.log
```

**示例**：
- `host-manual-current-run-01.log`
- `host-manual-0421-run-01.log`
- `host-manual-v2.3.1-run-02.log`

#### 模板 B：半自动链路（auto-scan）

```
host-auto-scan-{versionTag}-run-{runId}.log
```

**示例**：
- `host-auto-scan-current-run-01.log`
- `host-auto-scan-0421-run-01.log`
- `host-auto-scan-v2.3.1-run-02.log`

### 4.3 避免覆盖旧日志

**规则**：
1. 每次归档前，先在目标目录查找是否存在同名文件
2. 如已存在，轮次编号递增（`run-02`、`run-03`……）
3. 禁止覆盖或删除任何历史归档文件

**检查逻辑（PowerShell 示例）**：

```powershell
$runId = "01"
while (Test-Path "host-manual-$versionTag-run-$runId.log") {
    $runId = "{0:D2}" -f ([int]$runId + 1)
}
# $runId 即为本次应使用的编号
```

---

## 5. 配置快照要求

每次运行归档**必须**同时记录以下快照信息：

### 5.1 快照字段表

| 字段 | 说明 | 示例 |
|------|------|------|
| `slam_dll_tag` | Slam.dll 版本标识 | `current`、`0421` |
| `algPara_version` | algPara.json 版本或校验值 | `v1.2`、`MD5:a1b2c3` |
| `ss_config_hash` | ss_config.ini 文件的 MD5 hash | `MD5:d4e5f6...` |
| `run_mode` | 运行模式 | `manual`、`auto-scan` |
| `run_timestamp` | 运行开始时间（原始日志文件名时间戳） | `260425-155831` |

### 5.2 快照存储方式

快照信息存储在同名配置文件（`.snapshot.ini`）中：

```
host-manual-current-run-01.snapshot.ini
```

**快照文件格式**：

```ini
[Snapshot]
slam_dll_tag=current
algPara_version=MD5:a1b2c3d4e5f6g7h8
ss_config_hash=MD5:d4e5f6a7b8c9d0e1
run_mode=manual
run_timestamp=260425-155831
archived_from=260425-155831-new.log
archive_date=2026-04-27
```

### 5.3 algPara.json 版本获取方式

`algPara.json` 位于 ScanService 运行时工作目录，通常与 `ss_config.ini` 同目录。推荐通过以下方式记录版本：

1. **文件路径**：`DentalScanSystem.exe` 同目录下的 `algPara.json`
2. **校验值**：`Get-FileHash algPara.json -Algorithm MD5`
3. **版本字段**：如文件内部有 version 字段，额外记录其值

---

## 6. 从原始文件名到归档名的映射规则

### 6.1 映射流程

```
原始文件名 → 解析时间戳 → 确定模式 → 分配归档名 → 验证唯一性 → 执行归档
```

### 6.2 原始文件名解析

从原始日志文件名提取以下信息：

| 原始文件名 | 时间戳 | 变体后缀 | 说明 |
|-----------|--------|----------|------|
| `260425-155831-new.log` | `260425-155831` | `-new` | new 版本算法 |
| `260425-160235-old.log` | `260425-160235` | `-old` | old 版本算法 |
| `260425-162904-old.log` | `260425-162904` | `-old` | old 版本算法 |
| `260425-163454-new.log` | `260425-163454` | `-new` | new 版本算法 |

### 6.3 模式判定规则

运行模式根据以下线索判定：

| 判定依据 | manual | auto-scan |
|----------|--------|-----------|
| 日志关键词 | `Local Scanner  Cap  Start!` | 同一关键词，但通过 `developer_auto_scan.flag` 触发自动流程 |
| 配置状态 | `BiteAlign.mode=manual` | `BiteAlign.mode=auto` |
| 启动方式 | 人工点击"开始扫描" | `developer_auto_scan.flag` 存在时自动触发 |

**注意**：如无法从日志内容判定模式，默认记为 `manual`，并在快照文件中注明 `(mode unspecified)`。

### 6.4 Slam.dll 版本标识来源

通过以下方式获取 Slam.dll 版本标识（按优先级）：

1. **DLL 文件名**：如 `Slam0421.dll`，提取 `0421` 作为 versionTag
2. **文件属性**：右键查看 DLL 属性 → 详细信息 → 产品版本
3. **默认标识**：如无法确定，使用 `current`

---

## 7. 四份基线日志参考

backup 目录中的以下四份日志作为基线参考，用于时间分析对比：

| 基线日志文件 | 算法版本 | 归档后对应名称（参考） | 扫描持续时间 |
|-------------|----------|----------------------|-------------|
| `260425-155831-new.log` | new（新算法） | `host-manual-current-run-01.log`（假设 current = new） | ≈ 94.5 秒 |
| `260425-160235-old.log` | old（旧算法） | `host-manual-0421-run-01.log`（假设 0421 = old） | ≈ 94.3 秒 |
| `260425-162904-old.log` | old（旧算法） | `host-manual-0421-run-02.log` | ≈ 103.2 秒 |
| `260425-163454-new.log` | new（新算法） | `host-manual-current-run-02.log` | ≈ 98.4 秒 |

**基线日志扫描持续时间**：

| 日志文件 | 开始事件时间戳 | 停止事件时间戳 | 扫描持续时间 |
|---------|---------------|---------------|-------------|
| `260425-155831-new.log` | 15:58:36.110 | 16:00:10.660 | ≈ 94,550 ms（94.5 秒） |
| `260425-160235-old.log` | 16:02:38.881 | 16:04:13.141 | ≈ 94,260 ms（94.3 秒） |
| `260425-162904-old.log` | 16:29:07.987 | 16:30:51.140 | ≈ 103,153 ms（103.2 秒） |
| `260425-163454-new.log` | 16:34:59.261 | 16:36:37.689 | ≈ 98,428 ms（98.4 秒） |

**起点事件**：`Local Scanner  Cap  Start!`（本地扫描）
**终点事件**：`PauseSlam scanMesh points:`（停止扫描完成）

---

## 8. 用户原始 backup 历史日志保护规则

### 8.1 禁止操作

- **不得**删除 `backup` 目录中的任何原始日志文件
- **不得**重命名 `backup` 目录中的原始日志文件
- **不得**覆盖 `backup` 目录中的任何文件

### 8.2 归档操作范围

归档操作仅针对**当前活跃日志目录**（`DentalScanSystem_log`，不含 `backup` 子目录）中的日志文件。归档后：

1. 原始日志可选择**保留**（推荐）或移至 `backup`（须保留原始文件名）
2. 归档日志存放于**用户指定的历史备份目录**或 `backup` 子目录
3. `backup` 子目录的结构与文件名**不受归档操作影响**

---

## 9. 归档目录结构建议

```
DentalScanSystem_log/
├── backup/                          # 用户原始 backup 历史日志（只读）
│   ├── 260425-155831-new.log
│   ├── 260425-160235-old.log
│   ├── 260425-162904-old.log
│   └── 260425-163454-new.log
├── archive/                         # 归档目录（推荐）
│   ├── host-manual-current-run-01.log
│   ├── host-manual-current-run-01.snapshot.ini
│   ├── host-auto-scan-0421-run-01.log
│   └── host-auto-scan-0421-run-01.snapshot.ini
└── [当前活跃日志文件...].log        # 原始文件名，当前正在使用
```

---

## 10. 快速归档脚本示例（PowerShell）

```powershell
# 配置
$logDir = "C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log"
$archiveDir = "$logDir\archive"
$versionTag = "current"          # 替换为实际版本
$mode = "manual"                  # manual 或 auto-scan
$originalLog = "$logDir\260425-155831-new.log"

# 确保归档目录存在
if (-not (Test-Path $archiveDir)) {
    New-Item -ItemType Directory -Path $archiveDir | Out-Null
}

# 计算 ss_config.ini hash
$ssConfigPath = "D:\code\dentalscanserviceinterface\ss_config.ini"
$ssConfigHash = (Get-FileHash $ssConfigPath -Algorithm MD5).Hash

# 计算 algPara.json hash（如果存在）
$algParaPath = "D:\code\dentalscanserviceinterface\build\Release\algPara.json"
$algParaHash = if (Test-Path $algParaPath) {
    (Get-FileHash $algParaPath -Algorithm MD5).Hash
} else { "N/A" }

# 确定 runId
$runId = "01"
while (Test-Path "$archiveDir\host-$mode-$versionTag-run-$runId.log") {
    $runId = "{0:D2}" -f ([int]$runId + 1)
}
$archiveName = "host-$mode-$versionTag-run-$runId"

# 复制日志文件
Copy-Item $originalLog "$archiveDir\$archiveName.log"

# 创建快照文件
$snapshotContent = @"
[Snapshot]
slam_dll_tag=$versionTag
algPara_version=MD5:$algParaHash
ss_config_hash=MD5:$ssConfigHash
run_mode=$mode
run_timestamp=260425-155831
archived_from=260425-155831-new.log
archive_date=$(Get-Date -Format "yyyy-MM-dd")
"@
Set-Content "$archiveDir\$archiveName.snapshot.ini" $snapshotContent

Write-Host "归档完成: $archiveName.log"
```

---

## 11. 附录：关键事件关键词参考

| 事件 | 日志关键词 | 备注 |
|------|-----------|------|
| 扫描开始（本地） | `Local Scanner  Cap  Start!` | 四份基线日志均为此版本 |
| 扫描开始（设备） | `Scanner  Cap  Start!`（无 `Local` 前缀） | 设备扫描触发 |
| 停止扫描完成 | `PauseSlam scanMesh points:` | 日志中 `took:{}` 为该操作自身耗时 |
| 优化进度 | `SignalOptimizeProgress(N)` | N = 15/30/45/55/95/100 |
| 重建完成 | `SignalOptimizeProgress(100)` | 优化重建全部完成信号 |

---

## 12. 可扩展性说明

本文档设计的命名规范具备以下可扩展方向：

1. **新增运行模式**：如 `host-manual-pointcloud-{versionTag}-run-01.log`，可按需扩展第三个字段
2. **新增版本标识**：支持语义化版本（`v2.3.1`）或日期版本（`0421`）
3. **子目录分层**：可按 `versionTag/` 或 `mode/` 子目录进一步分层归档

如需扩展，请在本节记录新增约定，并更新 Task 10/13 的关联引用。
