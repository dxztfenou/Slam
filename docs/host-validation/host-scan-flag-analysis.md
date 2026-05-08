# developer_auto_scan.flag 单点分析

## 1. 检测位置与检测逻辑

**代码位置**: `D:\code\dentalscanserviceinterface\src\Widget.cpp:309-312`

```cpp
// 【测试功能】通过检测只有开发者才拥有的标记文件来触发自动化测试
// 适配 Visual Studio F5 调试：检查 EXE 所在路径或当前工作目录 (CWD)
QString flagFileExe = QCoreApplication::applicationDirPath() + "/developer_auto_scan.flag";
QString flagFileCwd = QDir::currentPath() + "/developer_auto_scan.flag";
if (QFile::exists(flagFileExe) || QFile::exists(flagFileCwd)) {
    LogInfo("[Test] Found flag file. Scheduling auto scan-switch scenario. PATH: {}", flagFileExe.toStdString());
```

**检测逻辑**:
- 检查 EXE 所在目录 或 当前工作目录 (CWD) 是否存在 `developer_auto_scan.flag` 文件
- 仅存在于 `Widget.cpp`，**未在 ServiceInterface 层被检测**

---

## 2. 触发的行为

### 2.1 Widget.cpp 中的行为

**触发函数**: 仅调用 `StartScanner()`, `StopScanner()`, `LowerJaw()`, `Occ1Jaw()`, `OnAddOccButtonClicked()` 等 UI 控制函数。

**时序行为** (Widget.cpp:314-377):

| 时间点 | 触发动作 | 函数调用 |
|--------|----------|----------|
| 4000ms | Step1 StartScanner Upper | `StartScanner()` |
| 14000ms | Step2 StopScanner Upper | `StopScanner()` |
| 15000ms | Step3 Switch Lower | `LowerJaw()` |
| 16000ms | Step4 StartScanner Lower | `StartScanner()` |
| 26000ms | Step5 StopScanner Lower | `StopScanner()` |
| 27000ms | Step6 Switch Occ1 | `Occ1Jaw()` |
| 28000ms | Step7 StartScanner Occ1 | `StartScanner()` |
| 38000ms | Step8 StopScanner Occ1 | `StopScanner()` |
| 39000ms | Step9 Switch Occ2 | `Occ2Jaw()` |
| 41000ms | Step10 Add Occ3 | `OnAddOccButtonClicked()` |
| 42000ms | Step11 StartScanner Occ3 | `StartScanner()` |
| 50000ms | Step12 StopScanner Occ3 | `StopScanner()` |
| 51000ms | Step13 Add Occ4 | `OnAddOccButtonClicked()` |

**特点**: 纯 UI 层时序控制，模拟完整的牙弓扫描切换流程。

### 2.2 ServiceInterface 中的行为

**结论**: `developer_auto_scan.flag` **不在** ServiceInterface 层被检测。

在 `ScanService.cpp` 和 `ScanServiceRender.cpp` 中，**唯一被检测的 flag 是** `developer_auto_resume_only.flag`:
- `ScanService.cpp:945` - `developer_auto_resume_only.flag`
- `ScanServiceRender.cpp:533` - `developer_auto_resume_only.flag`
- `ScanServiceRender.cpp:1362` - `developer_auto_resume_only.flag`

---

## 3. 对 ss_config.ini 的影响

**结论: 不写入 ss_config.ini**

### 3.1 QSettings 写入 imgDir.* 的位置

在 Widget.cpp 中，向 `ss_config.ini` 写入 `imgDir.*` 路径的操作**仅存在于** `developer_auto_multi_instance.flag` 分支 (Widget.cpp:604-630):

```cpp
// 将配置写入 ss_config.ini 的 LocalFrame 段
QString iniPath = QCoreApplication::applicationDirPath() + "/ss_config.ini";
QSettings settings(iniPath, QSettings::IniFormat);

// 注意：IniConfig 使用 "." 作为分隔符，所以这里用 "LocalFrame.imgDir.Upper" 格式
// 设置各颌位的数据路径
if (config.contains("Upper")) {
    settings.setValue("LocalFrame.imgDir.Upper", config["Upper"]);
}
if (config.contains("Lower")) {
    settings.setValue("LocalFrame.imgDir.Lower", config["Lower"]);
}
// ... Occ1, Occ2, max_frames 等
settings.sync();
```

### 3.2 developer_auto_scan.flag 分支不包含任何 QSettings 操作

`developer_auto_scan.flag` 分支 (Widget.cpp:307-377) 仅包含:
- `QFile::exists()` 检测
- `QTimer::singleShot()` 设置定时器
- LogInfo 日志输出

**没有任何** `QSettings` 或 `ss_config.ini` 读写操作。

---

## 4. 与其他 flag 的行为差异

| Flag | Widget.cpp | ScanService.cpp | ScanServiceRender.cpp | 写入 ss_config.ini |
|------|------------|-----------------|----------------------|-------------------|
| `developer_auto_scan.flag` | ✅ 检测 (纯UI时序) | ❌ 不检测 | ❌ 不检测 | ❌ 不写入 |
| `developer_auto_resume_only.flag` | ✅ 检测 (帧驱动续扫) | ✅ 检测 (跳过reconstruction join) | ✅ 检测 (跳过重建线程/ReconstructTexture) | ❌ 不写入 |
| `developer_auto_multi_instance.flag` | ✅ 检测 (120s多实例测试+配置写入) | ❌ 不检测 | ❌ 不检测 | ✅ **写入 imgDir.*** |

### 4.1 developer_auto_resume_only.flag 的 Service 层绕过行为

**ScanService.cpp:945-956**:
```cpp
const bool resumeOnlyMode = std::filesystem::exists("developer_auto_resume_only.flag");
// 等待前一个 reconstruction thread 完成，避免多线程竞态
if (_reconstructionThread.joinable()) {
    if (resumeOnlyMode) {
        LogInfo("[TestResume] Skip pre-Finish reconstruction join in resume-only mode.");
    }
    else {
        _reconstructionThread.join();
    }
}
```

**ScanServiceRender.cpp:533-536**:
```cpp
if (QFile::exists("developer_auto_resume_only.flag")) {
    LogInfo("[TestResume] Skip global optimize reconstruction thread in resume-only mode.");
    return;  // 直接返回，跳过重建线程
}
```

**ScanServiceRender.cpp:1362-1366**:
```cpp
if (QFile::exists("developer_auto_resume_only.flag")) {
    LogInfo("[TestResume] Skip ReconstructTexture in resume-only mode.");
    emit SignalHideCircle();
    return;  // 跳过纹理重建
}
```

**而 `developer_auto_scan.flag` 在 Service 层完全没有感知**，不会触发任何绕过逻辑。

---

## 5. 安全评估

### 5.1 数据目录路径安全性

| 检查项 | developer_auto_scan.flag | developer_auto_multi_instance.flag |
|--------|-------------------------|----------------------------------|
| 是否读取 imgDir 配置 | ❌ 否 | ✅ 是 |
| 是否写入 imgDir 配置 | ❌ 否 | ✅ 是 |
| 是否修改任何数据目录路径 | ❌ 否 | ✅ 是 |
| Service 层是否感知 | ❌ 否 | ❌ 否 |

### 5.2 潜在风险

**`developer_auto_scan.flag` 本身无风险**，因为:
1. 仅触发预定义的 UI 时序操作
2. 不读写任何配置文件
3. Service 层完全不感知此 flag
4. 所有操作都是显式的扫描仪控制 (StartScanner/StopScanner) 和颌位切换

**唯一需要注意的是**: 如果在正式环境中存在 `developer_auto_scan.flag` 文件，系统会自动执行 51 秒的扫描切换时序测试，可能影响正常操作。但不会造成配置污染或数据路径损坏。

---

## 6. 结论与使用建议

### ✅ GO: 可以安全使用

**理由**:
1. `developer_auto_scan.flag` **不会写入** `ss_config.ini`
2. **不会修改** `imgDir.*` 或任何数据目录路径
3. **不会触发** ServiceInterface 层的任何特殊逻辑
4. 仅在 Widget.cpp 触发纯 UI 层的定时扫描切换时序

**使用建议**:
- 用于宿主环境验证时，可安全放置此 flag
- 建议在测试环境中使用，并确保 51 秒内不进行其他操作
- 不会对 `ss_config.ini` 造成任何配置污染
- 可用于验证扫描仪控制链路和颌位切换逻辑是否正常

**与 `developer_auto_resume_only.flag` 的关键区别**:
- `developer_auto_scan`: 完整扫描时序测试 (Scan All → Stop → Switch → Scan...)
- `developer_auto_resume_only`: 续扫场景测试，**跳过 Service 层重建线程**
- `developer_auto_multi_instance`: 多实例配置测试，**唯一会写入 ss_config.ini 的 flag**

---

## 参考代码汇总

| 文件 | 行号 | 内容 |
|------|------|------|
| Widget.cpp | 307-377 | `developer_auto_scan.flag` 检测与 UI 时序触发 |
| Widget.cpp | 378-449 | `developer_auto_resume_only.flag` 检测与帧驱动测试 |
| Widget.cpp | 580-638 | `developer_auto_multi_instance.flag` 检测与 **QSettings 写入** |
| ScanService.cpp | 945 | `developer_auto_resume_only.flag` 检测 (跳过 reconstruction join) |
| ScanServiceRender.cpp | 533 | `developer_auto_resume_only.flag` 检测 (跳过重建线程) |
| ScanServiceRender.cpp | 1362 | `developer_auto_resume_only.flag` 检测 (跳过 ReconstructTexture) |
