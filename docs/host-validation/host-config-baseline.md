# Host Config 基线文档

## 概述

本文档记录 `ss_config.ini` 的当前基线状态，标识必须在 Slam.dll 版本对比测试中锁定的字段，并记录 QSettings 运行时写入风险及备份/恢复协议。

---

## 附录 A：ss_config.ini 完整快照

文件路径：`D:\code\dentalscanserviceinterface\ss_config.ini`

```ini
[LocalFrame]
onoff=true
imgDir.Upper=D:/data/output260409_occ_test
imgDir.Lower=D:/data/output260409_occ_test
imgDir.Occ1=D:/data/output260409_occ_test
imgDir.Occ2=D:/data/output260409_occ_test

[DataSave]
onoff=true

[HoleFiller]
onoff=false

[LogLevel]
level=info

[Scanner]
fps=22

[BiteAlign]
mode=auto
manual_algorithm=multi_point
min_point_pairs=3
auto_fallback_to_manual=false
manual_trigger=explicit_confirm
manual_side_policy=strict
manual_single_point_fallback=false
```

---

## 附录 B：ScanService.cpp 运行时读取位置

`ScanService.cpp:72` 在服务初始化时读取 ini 配置：

```cpp
_readIniCfg.Load("ss_config.ini");
_localFrame = _readIniCfg.GetBool("LocalFrame.onoff", false);
_TestModel = _readIniCfg.GetBool("LoadModel.onoff", false);
_frameFPS = _readIniCfg.GetInt("Scanner.fps", 16);
```

这意味着 `LocalFrame.onoff`、`LoadModel.onoff`、`Scanner.fps` 的值直接影响运行时行为。

---

## 1. 必须锁定的字段表

| Section | Field | 当前值 | 锁定要求 | 锁定原因 |
|---------|-------|--------|----------|----------|
| LocalFrame | onoff | true | **必须锁定** | 控制是否启用本地回放。false 则走实时扫描流程，true 则从 imgDir 加载图像帧 |
| LocalFrame | imgDir.Upper | D:/data/output260409_occ_test | **必须锁定** | 数据路径必须一致，否则加载的图像来源不同，帧序号、fps 计算均受影响 |
| LocalFrame | imgDir.Lower | D:/data/output260409_occ_test | **必须锁定** | 同上 |
| LocalFrame | imgDir.Occ1 | D:/data/output260409_occ_test | **必须锁定** | 同上 |
| LocalFrame | imgDir.Occ2 | D:/data/output260409_occ_test | **必须锁定** | 同上 |
| LocalFrame | max_frames | （配置文件中未显式列出，代码默认值 500） | **必须锁定** | 控制最大帧数，影响扫描何时停止 |
| LocalFrame | start_frame | （配置文件中未显式列出，代码默认值 0） | 建议锁定 | 控制起始帧偏移 |
| LocalFrame | fps | （配置文件中未显式列出，代码默认值 16） | **必须锁定** | 影响帧率计算 |
| DataSave | onoff | true | 建议锁定 | 影响是否保存数据，可能改变输出文件 |
| LogLevel | level | info | 建议锁定 | 影响日志详细程度，不直接影响扫描结果 |
| Scanner | fps | 22 | **必须锁定** | 扫描器帧率，直接影响扫描节奏和算法输入 |
| BiteAlign | mode | auto | **必须锁定** | auto vs manual 决定咬合对齐算法路径，输出结果可能不同 |
| BiteAlign | manual_algorithm | multi_point | **必须锁定**（当 mode=manual 时） | manual 模式下的对齐算法 |
| BiteAlign | min_point_pairs | 3 | **必须锁定**（当 mode=manual 时） | 最少点对数量 |
| BiteAlign | auto_fallback_to_manual | false | **必须锁定** | 是否在 auto 失败时回退到 manual |
| BiteAlign | manual_trigger | explicit_confirm | 建议锁定 | manual 触发方式 |
| BiteAlign | manual_side_policy | strict | 建议锁定 | 单侧策略 |
| BiteAlign | manual_single_point_fallback | false | 建议锁定 | 单点回退策略 |

---

## 2. QSettings 运行时写入风险分析

### 2.1 Widget.cpp 中的 QSettings 写入位置

Widget.cpp 在多个测试入口点通过 `QSettings` 将配置回写 `ss_config.ini`：

#### 写入点 1：TestResume（续扫测试）— Widget.cpp ~408-457

```cpp
QString iniPath = QCoreApplication::applicationDirPath() + "/ss_config.ini";
QSettings settings(iniPath, QSettings::IniFormat);
settings.setValue("LocalFrame.onoff", true);                    // ← 写入
settings.setValue("LocalFrame.imgDir.Upper", upperFirstDir);     // ← 写入
settings.setValue("LocalFrame.imgDir.Lower", config["Lower"]);   // ← 写入
settings.setValue("LocalFrame.max_frames", commonMax);           // ← 写入
settings.sync();
```

**触发的条件**：上层调用链中检测到 `UpperFirst`、`UpperResume`、`Lower` 等配置 key 时。

**修改的字段**：`LocalFrame.onoff`、`LocalFrame.imgDir.Upper`、`LocalFrame.imgDir.Lower`、`LocalFrame.max_frames`。

#### 写入点 2：TestMulti（多实例测试）— Widget.cpp ~604-637

```cpp
QString iniPath = QCoreApplication::applicationDirPath() + "/ss_config.ini";
QSettings settings(iniPath, QSettings::IniFormat);
// 设置各颌位的数据路径
settings.setValue("LocalFrame.imgDir.Upper", config["Upper"]);   // ← 写入
settings.setValue("LocalFrame.imgDir.Lower", config["Lower"]);   // ← 写入
settings.setValue("LocalFrame.imgDir.Occ1", config["Occ1"]);     // ← 写入
settings.setValue("LocalFrame.imgDir.Occ2", config["Occ2"]);     // ← 写入
settings.setValue("LocalFrame.max_frames", config["max_frames"]);// ← 写入
settings.sync();
```

**修改的字段**：`LocalFrame.imgDir.*`（全部四个 Upper/Lower/Occ1/Occ2）、`LocalFrame.max_frames`。

#### 写入点 3：TestManual（手动对准测试）— Widget.cpp ~1068-1071, 1118-1128

```cpp
auto iniPath = QCoreApplication::applicationDirPath() + "/ss_config.ini";
QSettings settings(iniPath, QSettings::IniFormat);
settings.setValue("BiteAlign.mode", "manual");   // ← 写入 BiteAlign.mode
settings.sync();
// ...
settings.setValue("LocalFrame.onoff", true);                        // ← 写入
settings.setValue("LocalFrame.imgDir.Upper", upper);                 // ← 写入
settings.setValue("LocalFrame.imgDir.Lower", lower);                 // ← 写入
settings.setValue("LocalFrame.imgDir.Occ1", occ1);                   // ← 写入
settings.sync();
```

**修改的字段**：`BiteAlign.mode`（强制设为 manual）、`LocalFrame.onoff`、`LocalFrame.imgDir.*`（Upper/Lower/Occ1）。

### 2.2 developer_auto_scan.flag 的影响

`developer_auto_scan.flag` 的检测代码位于 Widget.cpp ~309-310：

```cpp
QString flagFileExe = QCoreApplication::applicationDirPath() + "/developer_auto_scan.flag";
QString flagFileCwd = QDir::currentPath() + "/developer_auto_scan.flag";
if (QFile::exists(flagFileExe) || QFile::exists(flagFileCwd)) {
    // 触发自动扫描切换场景
    QTimer::singleShot(4000, this, [this]() { StartScanner(); });
    // ... 后续 Start/Stop/Switch 时序
}
```

**重要结论**：`developer_auto_scan.flag` 本身的存在仅触发一连串 `StartScanner()`、`StopScanner()`、`LowerJaw()`、`Occ1Jaw()` 等操作，**不会直接触发 QSettings 写入**。

但是，如果开发者在调试过程中使用了 TestResume、TestMulti 或 TestManual 功能路径（这些路径与 flag 触发的自动扫描时序有重叠），则这些功能路径中的 QSettings 写入会被执行，从而修改 `ss_config.ini`。

**风险**：开发者在调试台上同时运行自动扫描和手动测试功能时，可能意外重写 `imgDir.*` 等字段。

### 2.3 imgDir.* 字段被修改的完整路径

以下代码路径均会写入 `LocalFrame.imgDir.*`：

| 代码位置 | 触发条件 | 写入字段 |
|---------|---------|---------|
| Widget.cpp:410 | TestResume 路径 | `LocalFrame.onoff` |
| Widget.cpp:423 | TestResume + 有 UpperFirst | `LocalFrame.imgDir.Upper` |
| Widget.cpp:430 | TestResume + 有 Lower | `LocalFrame.imgDir.Lower` |
| Widget.cpp:611, 615, 619, 623 | TestMulti 路径 | `LocalFrame.imgDir.Upper/Lower/Occ1/Occ2` |
| Widget.cpp:1070 | TestManual（咬合对准模式切换） | `BiteAlign.mode = "manual"` |
| Widget.cpp:1118, 1120, 1123, 1126 | TestManual + 有 mesh 文件参数 | `LocalFrame.onoff`, `imgDir.*` |

---

## 3. 运行前/后备份恢复协议

### 3.1 运行前备份流程

```
1. 复制 ss_config.ini 为 ss_config.ini.backup.<version>
   示例：copy ss_config.ini ss_config.ini.backup.v1.dll
   
2. 计算并记录备份文件的 MD5 哈希值
   示例：certutil -hashfile ss_config.ini.backup.v1.dll MD5
   
3. 记录以下关键字段的原始值：
   - LocalFrame.onoff
   - LocalFrame.imgDir.Upper / Lower / Occ1 / Occ2
   - LocalFrame.max_frames
   - Scanner.fps
   - BiteAlign.mode
   
4. 确认 developer_auto_scan.flag 不存在于 EXE 目录或 CWD
   （如存在，删除或移走以避免触发自动扫描路径）
```

### 3.2 运行后校验与恢复流程

```
5. 运行完成后，比对当前 ss_config.ini 与备份是否一致
   - 计算当前文件的 MD5，与备份哈希对比
   - 逐字段比对关键值是否发生变化
   
6. 如检测到变更：
   a) 记录变更的字段及新值
   b) 提示操作者：
      - 选项 A：接受新配置（覆盖备份）
      - 选项 B：恢复到备份版本（copy ss_config.ini.backup.<version> ss_config.ini）
   
7. 如无需变更，确认配置未被动过，进入下一轮测试
```

### 3.3 自动校验脚本示例（PowerShell）

```powershell
$iniPath = "D:\code\dentalscanserviceinterface\ss_config.ini"
$backupPath = "D:\code\dentalscanserviceinterface\ss_config.ini.backup"
$expectedHash = "a1b2c3d4e5f6..."  # 备份时记录

$currentHash = (Get-FileHash $iniPath -Algorithm MD5).Hash
if ($currentHash -ne $expectedHash) {
    Write-Host "[WARNING] ss_config.ini has been modified!"
    Write-Host "Current hash: $currentHash"
    Write-Host "Expected:     $expectedHash"
    # 提示操作者确认
}
```

---

## 4. 版本对比测试配置锁定建议

进行 Slam.dll 版本对比测试时，推荐的最小锁定配置：

```ini
[LocalFrame]
onoff=true
imgDir.Upper=<固定测试数据集路径>
imgDir.Lower=<固定测试数据集路径>
imgDir.Occ1=<固定测试数据集路径>
imgDir.Occ2=<固定测试数据集路径>
max_frames=500
fps=16

[DataSave]
onoff=false    # 避免文件 IO 干扰

[LogLevel]
level=warning  # 减少日志干扰

[Scanner]
fps=22

[BiteAlign]
mode=auto      # 统一使用 auto 模式
```

> **注意**：上述推荐配置仅供参考，实际测试应依据具体测试目的调整。建议在测试文档中明确记录每次测试所使用的 ini 配置快照（snapshot），并与测试结果一起归档。

---

## 5. 风险总结

| 风险项 | 严重程度 | 描述 |
|--------|----------|------|
| imgDir.* 被 TestMulti/TestResume/TestManual 覆盖 | 高 | 数据路径改变导致对比测试比较的是不同数据源，结论无效 |
| BiteAlign.mode 被 TestManual 强制改为 manual | 高 | 对齐算法路径改变，输出结果不可比 |
| max_frames 被覆盖 | 中 | 扫描长度改变，帧数统计不一致 |
| Scanner.fps 未锁定 | 高 | 帧率直接影响算法输入节奏，不同 fps 下 Slam 输出不可比 |
| developer_auto_scan.flag 存在时触发意外自动流程 | 中 | 可能绕过人工测试意图，导致测试路径与预期不符 |
| LocalFrame.onoff 被重置为 true | 中 | 可能影响是否走本地回放逻辑 |
