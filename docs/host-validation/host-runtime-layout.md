# 宿主运行目录与查找路径分析

## 1. 运行环境概述

DentalScanSystem 是一个基于 Qt 的口扫主控软件，采用 CMake + VS2022 构建。

**执行目录（验证计划约定）**：`D:\code\dentalscanserviceinterface\build\Release`

本验证计划约定以此目录作为标准执行位置，因为这是用户实际运行 `DentalScanSystem.exe` 的工作目录。源码中不同模块对路径的解析方式不同，具体行为取决于启动上下文：

- `QCoreApplication::applicationDirPath()` → EXE 所在目录（固定）
- `QDir::currentPath()` / `std::filesystem::current_path()` → CWD（取决于启动方式）

在该目录下，程序依赖的核心文件分布如下：

| 文件/目录 | 位置 | 说明 |
|-----------|------|------|
| DentalScanSystem.exe | build/Release/ | 主程序 |
| Slam.dll / Slam_d.dll | build/Release/ | SLAM 核心库（编译时链接，用户的比对目标） |
| TeethScanAlgorithm.dll | build/Release/ | 图像扫描算法 DLL（运行时 LoadLibrary 加载） |
| ss_config.ini | EXE目录 或 CWD | 运行时配置文件（取决于模块） |
| developer_*.flag | EXE目录 或 CWD | 开发者标记文件 |
| algPara.json | CWD | 算法参数配置文件 |

**路径行为说明**：源码中既使用 EXE 所在目录（`QCoreApplication::applicationDirPath()`）也使用当前工作目录（`QDir::currentPath()` / `std::filesystem::current_path()`）。本验证计划约定将 `D:\code\dentalscanserviceinterface\build\Release` 作为标准执行目录，以保证所有路径行为可预期。

---

## 2. 关键文件查找路径

### 2.1 ss_config.ini 查找路径

**优先级：EXE 所在目录 > 当前工作目录（CWD）**

源码依据 (`src/Widget.cpp` 第 225-231 行)：

```cpp
const QString exeIniPath = QCoreApplication::applicationDirPath() + "/ss_config.ini";
NormalizeRuntimeConfigInFile(exeIniPath, input);

const QString cwdIniPath = QDir::currentPath() + "/ss_config.ini";
if (cwdIniPath != exeIniPath) {
    NormalizeRuntimeConfigInFile(cwdIniPath, input);
}
```

**行为说明**：
1. **首先**尝试从 EXE 所在目录加载 `ss_config.ini` 并进行配置标准化
2. **然后**尝试从当前工作目录（CWD）加载 `ss_config.ini`（如果路径不同）
3. 两份配置都会被读取，但 EXE 目录的版本**先于** CWD 版本被处理

在 ScanServiceIo.cpp 第 63 行，LocalFrame 模式下的配置加载：

```cpp
std::string iniPath = (std::filesystem::current_path() / "ss_config.ini").string();
const bool iniReloadOk = _readIniCfg.Load(iniPath.c_str());
```

此处使用 `std::filesystem::current_path()`，即 CWD 路径。

**总结**：
- **配置写入**：Widget.cpp 在检测到 flag 文件时，优先写入 `QCoreApplication::applicationDirPath() + "/ss_config.ini"`（第 408、605 行）
- **LocalFrame 读取**：ScanServiceIo.cpp 从 CWD 读取 `ss_config.ini`
- **存在路径歧义**：两处读取路径不一致，可能导致配置漂移

---

### 2.2 Developer Flag 文件查找路径

**策略：OR 逻辑——如果任一位置存在则触发，不要求同时存在**

所有 developer flag 文件均采用**双重位置检测**：

| Flag 文件 | 检测位置（OR） | 源码依据 |
|-----------|----------------|----------|
| developer_auto_scan.flag | EXE目录 **或** CWD | Widget.cpp 第 309-311 行 |
| developer_auto_resume_only.flag | EXE目录 **或** CWD | Widget.cpp 第 380-382 行 |
| developer_auto_multi_instance.flag | EXE目录 **或** CWD | Widget.cpp 第 583-585 行 |
| developer_denture_registration.flag | EXE目录 **或** CWD | Widget.cpp 第 284-286 行 |
| developer_manual_registration.flag | EXE目录 **或** CWD | Widget.cpp 第 297-299 行 |

**源码示例**（developer_auto_resume_only.flag，第 380-385 行）：

```cpp
QString flagFileResume = QCoreApplication::applicationDirPath() + "/developer_auto_resume_only.flag";
QString flagFileResumeCwd = QDir::currentPath() + "/developer_auto_resume_only.flag";
if (QFile::exists(flagFileResume) || QFile::exists(flagFileResumeCwd)) {
    LogInfo("[TestResume] Found resume-only flag file...");
    QString flagPath = QFile::exists(flagFileResume) ? flagFileResume : flagFileResumeCwd;
```

**优先级规则**：
- 如果**仅 EXE 目录**存在 flag → 使用 EXE 目录版本
- 如果**仅 CWD** 存在 flag → 使用 CWD 版本
- 如果**两者都存在** → **优先使用 EXE 目录版本**（`flagPath = flagFileResume`）

**特殊注意**：`developer_auto_resume_only.flag` 还在 ScanService.cpp 第 945 行被检测：

```cpp
const bool resumeOnlyMode = std::filesystem::exists("developer_auto_resume_only.flag");
```

此处使用纯文件名 `std::filesystem::exists("developer_auto_resume_only.flag")`，**仅检查 CWD**，不检查 EXE 目录。这是**另一个路径歧义点**。

---

### 2.3 Slam.dll 与 TeethScanAlgorithm.dll 的区别

宿主进程包含**两个相关算法依赖**，性质截然不同：

#### 2.3.1 Slam.dll（Slam / Slam_d）

| 属性 | 说明 |
|------|------|
| **加载方式** | **编译时链接**，非运行时 LoadLibrary |
| **链接方式** | CMake `target_link_libraries(... PRIVATE Slam)` |
| **依据** | ServiceInterface/CMakeLists.txt 第 132-135 行、根 CMakeLists.txt 第 165、187 行 |
| **用户替换目标** | 是——用户通过比对 `Slam.dll` 与 `Slam.dll0421` 验证 SLAM 算法差异 |
| **备份文件名** | `Slam.dll0421`（用户指定的基线备份） |

**链接源码依据**（ServiceInterface/CMakeLists.txt 第 132-135 行）：

```cmake
target_link_libraries(${PROJECT_NAME} PRIVATE
    $<$<CONFIG:Debug>:Slam_d>
    $<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:Slam>
)
```

以及根 CMakeLists.txt 第 165、187 行：

```cmake
target_link_libraries(ServiceInterface PRIVATE Slam dentaltoolkit)
target_link_libraries(ServiceInterface PRIVATE Slam)
```

**重要澄清**：Slam.dll 在编译时通过 CMake 链接到 ServiceInterface 动态库，运行时由操作系统加载器（PE 加载器）完成解析。**代码中不存在 `LoadLibrary("Slam.dll")` 调用**。这不是运行时动态加载，而是编译时链接。

#### 2.3.2 TeethScanAlgorithm.dll

| 属性 | 说明 |
|------|------|
| **加载方式** | **运行时动态加载** via `LoadLibraryA` |
| **源码依据** | `threeScan.hpp` 第 29-34 行，`ScanService.h` 第 498 行 |
| **用户替换目标** | 否——此 DLL 不在用户验证范围内 |
| **加载时机** | ScanService 构造时（第 76 行 `_scanLoad = new ThreeScanLoader(_dllImgDecodeName)`） |

**加载源码依据**（`threeScan.hpp` 第 29-34 行）：

```cpp
explicit ThreeScanLoader(const std::string& dllPath) {
    hDll_ = LoadLibraryA(dllPath.c_str());
    if (!hDll_) {
        throw std::runtime_error("Failed to load DLL: " + dllPath + ...);
    }
```

**文件名**（`ScanService.h` 第 498 行）：

```cpp
const char* _dllImgDecodeName = "TeethScanAlgorithm.dll";
```

**总结**：本运行时布局分析文件的验证对象是 **`Slam.dll`（Slam）**，而非 `TeethScanAlgorithm.dll`。两者在链接方式、加载时机和验证目的上完全不同。

---

### 2.4 algPara.json 查找路径

**仅从当前工作目录（CWD）读取，不检查 EXE 目录。**

源码依据（`ScanService.cpp` 第 637、738 行）：

```cpp
if (std::filesystem::exists("algPara.json")) {
    jsonConfig = LoadJsonConfigFromFile("algPara.json");
```

使用 `std::filesystem::exists("algPara.json")` —— 这是一个**纯相对路径**，解析为**当前工作目录**。

**结论**：如果需要使用 `algPara.json` 进行算法参数配置，必须将其放置在 **CWD**（`D:\code\dentalscanserviceinterface\build\Release`），而非 EXE 所在目录。

---

## 3. DLL 替换协议

### 3.1 Slam.dll 替换流程（核心验证对象）

**用户的比对目标**：`D:\code\dentalscanserviceinterface\build\Release\Slam.dll`
**基线备份**：`Slam.dll0421`

**必须遵循的步骤**：

```
1. 【关闭进程】确保 DentalScanSystem.exe 已完全退出
   - 任务管理器确认进程已终止
   - 不能使用"热替换"——运行时替换编译时链接的 DLL 会导致进程启动失败

2. 【备份原文件】将当前的 Slam.dll 备份为 Slam.dll0421
   - 如果已存在 Slam.dll0421，可跳过此步
   - 执行命令：copy Slam.dll Slam.dll0421

3. 【复制新文件】将新版本 Slam.dll 复制到 EXE 所在目录
   - 源路径：新版本 Slam.dll 的位置
   - 目标路径：D:\code\dentalscanserviceinterface\build\Release\Slam.dll

4. 【冷启动验证】重新启动 DentalScanSystem.exe
   - 观察启动日志确认进程正常加载
   - 执行对比测试
```

**警告**：`Slam.dll` 是通过 CMake 编译时链接到 ServiceInterface 的，其符号和接口在编译时已固定。替换后需要保证 ABI 兼容，否则进程可能无法启动或运行时崩溃。

### 3.2 TeethScanAlgorithm.dll（次要，非验证目标）

此 DLL 由 `threeScan.hpp` 在运行时通过 `LoadLibraryA` 加载：

```cpp
const char* _dllImgDecodeName = "TeethScanAlgorithm.dll";
_scanLoad = new ThreeScanLoader(_dllImgDecodeName);
```

**替换流程与 Slam.dll 相同**（关闭进程 → 备份 → 复制 → 冷启动），但此 DLL **不在本次验证范围内**，请勿将其与 Slam.dll 混淆。

**建议**：两者的备份和替换操作应分开进行，每次只替换一个 DLL，以便精确定位问题。

---

## 4. 运行前检查清单

在启动 `DentalScanSystem.exe` 之前，确认以下文件已正确放置：

### 4.1 必需文件（EXE 目录）

| 文件 | 路径 | 说明 |
|------|------|------|
| DentalScanSystem.exe | build/Release/ | 主程序 |
| Slam.dll / Slam_d.dll | build/Release/ | SLAM 核心库（编译时链接） |
| TeethScanAlgorithm.dll | build/Release/ | 图像算法 DLL（运行时加载） |
| Qt6*.dll 等依赖库 | build/Release/ | Qt 运行时库 |
| OpenCV*.dll 等依赖库 | build/Release/ | OpenCV 运行时库 |
| vcruntime140*.dll | build/Release/ | MSVC 运行时 |

### 4.2 可选文件（按需放置）

| 文件 | 放置位置 | 说明 |
|------|----------|------|
| ss_config.ini | EXE目录 或 CWD | 配置文件 |
| algPara.json | CWD（build/Release/） | 算法参数配置 |
| Slam.dll0421 | build/Release/ | Slam.dll 基线备份（如已执行备份） |
| developer_*.flag | EXE目录 或 CWD | 触发自动化测试 |

### 4.3 目录结构验证

建议的 build/Release 目录内容：

```
D:\code\dentalscanserviceinterface\build\Release\
├── DentalScanSystem.exe          # 主程序
├── Slam.dll                      # SLAM 核心库（验证目标）
├── Slam.dll0421                  # Slam.dll 基线备份（如已备份）
├── TeethScanAlgorithm.dll        # 图像算法 DLL（勿混淆）
├── ss_config.ini                 # 配置文件（如需）
├── Qt6Core.dll, Qt6Gui.dll ...   # Qt 依赖
├── opencv_world453.dll ...      # OpenCV 依赖
├── vcruntime140.dll ...          # MSVC 运行时
├── output/                       # LocalFrame 模式输出目录
├── algPara.json                  # 算法参数（如需）
└── developer_*.flag              # 开发者标记（如需）
```

---

## 5. 已识别的风险

### 5.1 路径歧义风险

| 风险项 | 描述 | 影响 |
|--------|------|------|
| ss_config.ini 双源读取 | Widget.cpp 优先读 EXE 目录，ScanServiceIo.cpp 读 CWD | 如果两份配置不同，可能出现不可预期行为 |
| resumeOnlyMode 检测单一路径 | ScanService.cpp 第 945 行仅检查 CWD 的 flag | 如果 flag 只放在 EXE 目录，resumeOnlyMode 不会触发 |
| algPara.json 仅支持 CWD | 不支持从 EXE 目录读取 | 必须在 CWD 放置该文件 |

### 5.2 DLL 加载/链接风险

| 风险项 | 描述 | 影响 |
|--------|------|------|
| 热替换编译时链接 DLL | 运行时替换 Slam.dll（编译时链接，非 LoadLibrary） | 进程启动失败或崩溃 |
| 热替换运行时加载 DLL | 运行时替换 TeethScanAlgorithm.dll | 进程崩溃或 DLL 加载失败 |
| Slam.dll ABI 不兼容 | 替换的 Slam.dll 与编译时接口不一致 | 进程启动失败或运行时错误 |
| 依赖库缺失 | TeethScanAlgorithm.dll 依赖的库不在 PATH 或 EXE 目录 | 启动失败 |

### 5.3 配置漂移风险

| 风险项 | 描述 | 影响 |
|--------|------|------|
| flag 文件位置不一致 | developer_*.flag 可能在 EXE 目录或 CWD | 测试行为不一致，难以排查 |
| 配置覆盖顺序不确定 | Widget.cpp 中配置标准化顺序固定 | 后加载的配置可能覆盖先加载的 |

### 5.4 DLL 混淆风险

| 风险项 | 描述 | 影响 |
|--------|------|------|
| 误替换 TeethScanAlgorithm.dll | 将 TeethScanAlgorithm.dll 误认为验证目标 | 浪费时间且无法达到验证目的 |
| 误用 Slam.dll0421 | 混淆基线备份与当前版本 | 测试结果不准确 |

---

## 附录：关键源码索引

| 功能 | 文件 | 行号 |
|------|------|------|
| ss_config.ini EXE 目录路径 | Widget.cpp | 225 |
| ss_config.ini CWD 路径 | Widget.cpp | 228 |
| flag 文件双重检测（通用） | Widget.cpp | 284-311, 380-385, 583-585 |
| resumeOnlyMode CWD 检测 | ScanService.cpp | 945 |
| algPara.json CWD 读取 | ScanService.cpp | 637, 738 |
| Slam 编译时链接（ServiceInterface） | ServiceInterface/CMakeLists.txt | 132-135 |
| Slam 编译时链接（根） | CMakeLists.txt | 165, 187 |
| TeethScanAlgorithm.dll 加载 | threeScan.hpp | 29-34 |
| DLL 名称定义 | ScanService.h | 498 |
| LocalFrame ini 路径 | ScanServiceIo.cpp | 63 |