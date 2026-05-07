# 第三方宿主场景下 Slam.dll / algPara.json 替换与回退协议

## 1. 文档目的

本协议为 Wave 2 验证体系的核心文档，定义在第三方宿主环境中替换 `Slam.dll` 及更新 `algPara.json` 的标准化操作流程。本协议是后续人工 SOP 和日志归档规范的引用基线。

---

## 2. 关键文件定义

| 文件 | 性质 | 加载方式 | 验证角色 |
|------|------|----------|----------|
| **Slam.dll** | 编译时链接库 | 由操作系统 PE 加载器在进程启动时解析，非 `LoadLibrary` | **本轮验证对象** |
| **Slam.dll0421** | 基线备份（旧版本锚点） | — | 用于与当前版本比对，验证 SLAM 算法差异 |
| **algPara.json** | 算法参数配置 | 纯相对路径，仅从 CWD 读取 | 运行前须从项目复制到宿主 `build\Release` |
| **TeethScanAlgorithm.dll** | 运行时加载库 | `LoadLibraryA` | **非验证对象，不得混淆** |

> **路径约定**：宿主执行目录统一为 `D:\code\dentalscanserviceinterface\build\Release`
>
> **algPara.json 读取约束**：仅从当前工作目录（CWD）读取，即必须放置于 `D:\code\dentalscanserviceinterface\build\Release\algPara.json`，不得放置于 EXE 所在目录。

---

## 3. 推荐命名规范

```
D:\code\dentalscanserviceinterface\build\Release\
├── DentalScanSystem.exe           # 主程序
├── Slam.dll                       # 当前待测版本（替换目标）
├── Slam.dll0421                   # 基线备份（来自旧版本锚点）
├── TeethScanAlgorithm.dll         # 非验证目标，勿动
├── ss_config.ini                  # 运行时配置（如需）
├── algPara.json                   # 算法参数（从项目复制）
├── algPara.json.baseline          # algPara.json 基线备份
└── ...（其他依赖库）
```

---

## 4. 替换前准备工作

### 4.1 进程退出（必须完全退出）

**禁止热替换。** `Slam.dll` 是编译时链接到 `ServiceInterface` 的库，由操作系统 PE 加载器在进程启动时解析。运行时替换会导致进程启动失败或崩溃。

**操作要求**：
1. 确认 `DentalScanSystem.exe` 已完全退出
2. 使用任务管理器确认进程已终止（不存在残留）
3. 如存在残留，强制终止后等待 5 秒确认句柄释放

### 4.2 备份现有文件

#### 4.2.1 备份 Slam.dll（已有 Slam.dll0421 时跳过）

```powershell
# 备份当前在位版本为 Slam.dll0421
cd D:\code\dentalscanserviceinterface\build\Release
copy Slam.dll Slam.dll0421
```

#### 4.2.2 备份 algPara.json（如存在）

```powershell
# 备份当前 algPara.json（如存在）
if exist algPara.json (
    copy algPara.json algPara.json.baseline
)
```

### 4.3 记录基线状态

在执行替换前，记录以下信息用于后续校验：

```powershell
# 记录 Slam.dll 文件信息
Get-Item Slam.dll | Select-Object Name, Length, LastWriteTime
certutil -hashfile Slam.dll SHA256

# 记录 algPara.json（如存在）
if exist algPara.json.baseline (
    Get-Item algPara.json.baseline | Select-Object Name, Length, LastWriteTime
    certutil -hashfile algPara.json.baseline SHA256
)

# 记录 ss_config.ini 基线（如需保留原始配置）
certutil -hashfile ss_config.ini SHA256
```

**最小校验要求**：必须记录 SHA256 哈希（强校验），文件大小和时间戳作为辅助参考。

---

## 5. 替换流程

### 5.1 复制 algPara.json（先于 DLL 替换）

`algPara.json` 须从当前项目复制到宿主 `build\Release`：

```powershell
# 源路径（项目输出目录）
$srcAlgPara = "D:\code\slam\build\Release\algPara.json"

# 目标路径（宿主目录）
$dstAlgPara = "D:\code\dentalscanserviceinterface\build\Release\algPara.json"

# 复制前如已有备份，跳过；无备份则创建
if not exist algPara.json.baseline (
    copy $dstAlgPara algPara.json.baseline
)

# 复制新版本
copy $srcAlgPara $dstAlgPara -Force
```

**校验**：复制后立即计算目标文件 SHA256，与源文件比对：

```powershell
$srcHash = (certutil -hashfile $srcAlgPara SHA256)[1] -replace "\s",""
$dstHash = (certutil -hashfile $dstAlgPara SHA256)[1] -replace "\s",""
if ($srcHash -ne $dstHash) {
    Write-Host "[ERROR] algPara.json 校验失败！"
    exit 1
}
```

### 5.2 替换 Slam.dll

```powershell
# 源路径（新版本 Slam.dll 的临时来源路径）
$srcDll = "<新版本 Slam.dll 所在路径>\Slam.dll"

# 目标路径
$dstDll = "D:\code\dentalscanserviceinterface\build\Release\Slam.dll"

# 执行替换
copy $srcDll $dstDll -Force
```

### 5.3 替换后校验

```powershell
# 校验 Slam.dll 哈希
$newHash = (certutil -hashfile $dstDll SHA256)[1] -replace "\s",""
Write-Host "[INFO] 新版 Slam.dll SHA256: $newHash"

# 校验文件大小
$newSize = (Get-Item $dstDll).Length
Write-Host "[INFO] 新版 Slam.dll 大小: $newSize bytes"
```

---

## 6. 冷启动验证

### 6.1 冷启动要求

替换完成后，**必须通过冷启动验证进程正常加载**：

1. **不得**使用已有进程的热重载
2. **必须**启动全新 `DentalScanSystem.exe` 进程
3. 观察启动日志，确认：
   - 进程正常启动，无加载错误
   - Slam.dll 符号正确解析
   - 无 ABI 不兼容导致的崩溃

### 6.2 启动失败判定

以下情形视为启动失败：

| 判定条件 | 说明 |
|----------|------|
| 进程无法启动 | PE 加载器无法解析依赖 |
| 启动后立即崩溃 | ABI 不兼容或符号错误 |
| 启动日志显示 DLL 加载失败 | 依赖库缺失或路径错误 |
| 无启动日志 | 进程异常退出，未写入日志 |

### 6.3 启动后行为校验

进程启动成功后，继续观察以下行为：

| 检查项 | 预期 | 异常处理 |
|--------|------|----------|
| 主界面正常显示 | UI 正常渲染 | 可能 Slam.dll ABI 不兼容 |
| 扫描功能入口可见 | 无报错 | 检查日志 |
| 日志文件生成 | `DentalScanSystem.log` 或类似文件存在 | 配置日志级别或检查日志路径 |
| ss_config.ini 未漂移 | 关键字段未被意外修改 | 检测配置漂移并记录 |

---

## 7. 失败场景处理

### 7.1 宿主无法启动

**触发条件**：执行 `DentalScanSystem.exe` 后进程未正常启动或立即退出。

**处理步骤**：
1. 记录错误现象（截图、日志片段）
2. 恢复 Slam.dll 至锚点版本：
   ```powershell
   copy Slam.dll0421 Slam.dll
   ```
3. 冷启动复测，确认是否为 DLL 版本问题
4. 如恢复后仍无法启动，排除其他因素（依赖库、配置错误）

### 7.2 启动后崩溃

**触发条件**：进程启动后在运行过程中崩溃（非启动时立即崩溃）。

**处理步骤**：
1. 收集崩溃日志或 dump（如有）
2. 恢复 Slam.dll 至锚点版本
3. 冷启动复测，确认崩溃是否复现
4. 如锚点版本不崩溃，确定为新版 Slam.dll 问题
5. 如锚点版本也崩溃，排除其他因素

### 7.3 日志缺失

**触发条件**：启动后无日志文件生成，或日志路径异常。

**处理步骤**：
1. 检查配置文件中 `LogLevel.level` 设置
2. 确认日志路径（可能写入 EXE 目录或 CWD）
3. 检查是否有权限写入日志目录
4. 临时启用 debug 日志级别辅助排查

### 7.4 发现 ss_config.ini 漂移

**触发条件**：启动后发现 `ss_config.ini` 关键字段被修改（常见于 `imgDir.*`、`BiteAlign.mode`）。

**原因**：Widget.cpp 中 TestResume / TestMulti / TestManual 路径会通过 `QSettings` 写入配置。

**处理步骤**：
1. 计算当前 `ss_config.ini` SHA256 与基线比对
2. 如检测到漂移，记录变更字段及新值
3. 恢复至基线配置：
   ```powershell
   copy ss_config.ini.backup.<version> ss_config.ini
   ```
4. 建议：执行测试前移除 `developer_*.flag` 文件，避免触发自动化测试路径

---

## 8. 回退操作

### 8.1 触发回退条件

以下情形需要回退至锚点版本：

- 冷启动验证失败
- 启动后无法正常工作
- 出现不可解释的崩溃或异常行为

### 8.2 回退命令

```powershell
# 回退 Slam.dll
cd D:\code\dentalscanserviceinterface\build\Release
copy Slam.dll0421 Slam.dll

# 回退 algPara.json（如需要）
if exist algPara.json.baseline (
    copy algPara.json.baseline algPara.json
)
```

### 8.3 回退后验证

回退后重新冷启动，确认：
1. 进程正常启动
2. 功能恢复至锚点版本状态
3. 日志无异常

---

## 9. 校验记录模板

执行替换前后的校验记录建议格式：

```
=== Slam.dll 版本替换校验记录 ===

替换时间：[YYYY-MM-DD HH:MM:SS]
操作者：[姓名]

--- 基线状态（替换前）---
Slam.dll SHA256: [哈希值]
Slam.dll 大小: [字节数]
Slam.dll 修改时间: [时间戳]
algPara.json SHA256: [哈希值]（如存在）
ss_config.ini SHA256: [哈希值]

--- 替换后状态 ---
Slam.dll SHA256: [哈希值]
Slam.dll 大小: [字节数]
algPara.json SHA256: [哈希值]

--- 启动验证 ---
冷启动结果: [成功/失败]
启动日志: [正常/异常描述]
ss_config.ini 漂移检测: [无/有-描述]

--- 结论 ---
[通过/不通过] - [说明]
```

---

## 10. 附录：关键文件路径索引

| 文件 | 源位置 | 目标位置 | 说明 |
|------|--------|----------|------|
| Slam.dll（新版本） | 用户提供 | `D:\code\dentalscanserviceinterface\build\Release\Slam.dll` | 替换目标 |
| Slam.dll0421 | 原 Slam.dll 备份 | `D:\code\dentalscanserviceinterface\build\Release\Slam.dll0421` | 基线锚点 |
| algPara.json | `D:\code\slam\build\Release\algPara.json` | `D:\code\dentalscanserviceinterface\build\Release\algPara.json` | 从项目复制 |
| ss_config.ini | — | `D:\code\dentalscanserviceinterface\ss_config.ini` | 配置备份另见 `host-config-baseline.md` |

---

## 11. 附录：禁止事项清单

- **禁止**热替换 `Slam.dll`（运行时替换编译时链接的 DLL 会导致进程启动失败）
- **禁止**将 `TeethScanAlgorithm.dll` 作为验证对象
- **禁止**跳过 `algPara.json` 的复制与校验
- **禁止**修改 `ss_config.ini` 以外的其他配置文件
- **禁止**在进程未完全退出的情况下执行 DLL 替换