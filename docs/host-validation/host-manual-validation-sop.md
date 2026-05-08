# 第三方宿主纯人工复现 SOP（DentalScanSystem）

## 1. 目的与适用范围

本文用于在第三方宿主 `DentalScanSystem.exe` 中，按**纯人工操作链路**复现并比对不同版本 `Slam.dll` 的运行表现，重点确认“新版优化运算耗时约 4500 ms、旧版约 3500 ms，旧版快约 22%”这一历史差异是否能够稳定复现。

> 重要边界：
>
> - 本 SOP **仅适用于第三方宿主场景**，不以 `SlamSample` 结果直接替代宿主结论。
> - 本 SOP **不得使用** `developer_auto_scan.flag`，因为本次要求是**纯人工链路**。
> - 本轮验证对象是 `Slam.dll`，**不是** `TeethScanAlgorithm.dll`。
> - 旧版本锚点固定为：`D:\code\dentalscanserviceinterface\build\Release\Slam.dll0421`。

## 2. 固定路径与验证对象

| 项目 | 固定值 |
|---|---|
| 宿主运行目录 | `D:\code\dentalscanserviceinterface\build\Release` |
| 宿主程序 | `D:\code\dentalscanserviceinterface\build\Release\DentalScanSystem.exe` |
| 当前对比 DLL 落点 | `D:\code\dentalscanserviceinterface\build\Release\Slam.dll` |
| 旧版本锚点 DLL | `D:\code\dentalscanserviceinterface\build\Release\Slam.dll0421` |
| algPara.json 目标位置 | `D:\code\dentalscanserviceinterface\build\Release\algPara.json` |
| 日志目录 | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log` |
| 历史参考日志目录 | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup` |

## 3. 执行前总规则

1. 必须全程在同一台机器、同一宿主目录、同一套数据目录下执行。
2. `ss_config.ini` 必须在运行前做**快照/校验**，并确认 `LocalFrame.imgDir.*`、`Scanner.fps` 等关键字段未漂移。
3. 当前项目的 `algPara.json` 必须复制到 `D:\code\dentalscanserviceinterface\build\Release\algPara.json`，不得遗漏。
4. 只允许替换 `Slam.dll`；**不得**把 `TeethScanAlgorithm.dll` 当作本轮验证对象。
5. 每次替换 DLL 前，必须先**完全关闭** `DentalScanSystem.exe`，禁止热替换。
6. “约 1100 帧”以**用户可见帧进度**或**宿主可观察计数**为准；如果界面没有明确帧数显示，必须在记录中写明人工估计依据。

## 4. 执行产出要求

每次单轮验证至少归档以下证据：

1. 本轮使用的 `Slam.dll` 文件名、来源路径、大小、时间戳、哈希值（建议 MD5 或 SHA256）。
2. `ss_config.ini` 运行前快照，以及运行后校验结果。
3. `algPara.json` 已复制到宿主目录的证明（截图或文件属性记录）。
4. 宿主界面关键截图：启动前、点击“扫描”后、约 1100 帧附近、点击“停止扫描”后。
5. 本轮生成的日志文件名。
6. 从日志中提取的关键时间点或关键日志行。

---

## 5. 操作步骤

### 步骤 1：确认本轮验证目标与记录单

**前置条件**
- 已明确本轮是“新版 `Slam.dll`”还是“旧版 `Slam.dll0421`”验证。
- 已准备记录单或记录表，用于登记时间、截图、日志名、哈希值与观察结论。

**动作**
- 在记录单中填写本轮测试标识（建议格式：日期 + 版本标识 + 轮次）。
- 写明本轮目标 DLL 来源：
  - 旧版锚点：`D:\code\dentalscanserviceinterface\build\Release\Slam.dll0421`
  - 新版：填写实际待测文件来源路径。
- 明确本 SOP 为**纯人工复现**，本轮**不得使用**任何 developer flag，尤其是 `developer_auto_scan.flag`。

**成功判据**
- 记录单中已明确“版本、轮次、操作者、开始时间、目标 DLL”。
- 已明确写下“纯人工链路，不使用 developer flag”。

**证据要求**
- 记录单截图或保存的测试记录文档。

### 步骤 2：关闭宿主程序并确认进程已退出

**前置条件**
- 机器上可能存在上一次未关闭的 `DentalScanSystem.exe`。

**动作**
- 关闭 `D:\code\dentalscanserviceinterface\build\Release\DentalScanSystem.exe`。
- 使用任务管理器或等效系统工具确认 `DentalScanSystem.exe` 进程已完全退出。
- 若上轮运行异常，额外确认不存在残留子进程或卡死窗口。

**成功判据**
- 系统中看不到 `DentalScanSystem.exe` 正在运行。
- 宿主目录中的 `Slam.dll` 可以被正常复制/覆盖，不出现“文件被占用”。

**证据要求**
- 任务管理器截图，或“无占用、可替换 DLL”的操作记录。

### 步骤 3：备份当前宿主目录内的 Slam.dll

**前置条件**
- `D:\code\dentalscanserviceinterface\build\Release` 目录可访问。
- 当前目录下存在 `Slam.dll`。

**动作**
- 检查宿主目录中当前的 `Slam.dll`。
- 若本轮开始前需要保留现场版本，先将当前 `Slam.dll` 备份为带轮次或时间戳的备份文件。
- 同时确认旧版本锚点文件 `Slam.dll0421` 存在且未被误覆盖。

**成功判据**
- 当前现场 DLL 已有可追溯备份。
- `Slam.dll0421` 仍保留为旧版本锚点，不被本轮操作覆盖。

**证据要求**
- 宿主目录截图，显示 `Slam.dll`、备份文件、`Slam.dll0421` 同时存在。
- 备份文件名记录。

### 步骤 4：替换本轮目标 Slam.dll

**前置条件**
- `DentalScanSystem.exe` 已完全退出。
- 已明确本轮要测试的新/旧版本 DLL 来源。

**动作**
- 将本轮目标版本的 `Slam.dll` 复制到 `D:\code\dentalscanserviceinterface\build\Release\Slam.dll`。
- 若本轮是旧版对照组，则使用 `Slam.dll0421` 覆盖正式落点 `Slam.dll`。
- 记录该 DLL 的文件大小、修改时间、哈希值。

**成功判据**
- 宿主目录中的 `Slam.dll` 已被替换为本轮目标版本。
- DLL 校验信息完整，能与上一轮区分。

**证据要求**
- `Slam.dll` 文件属性截图。
- DLL 哈希值记录（建议 MD5 或 SHA256）。

### 步骤 5：校验 ss_config.ini，防止数据目录漂移

**前置条件**
- 已知 `ss_config.ini` 可能受运行路径和历史调试操作影响。

**动作**
- 在运行前对 `ss_config.ini` 做快照备份。
- 重点检查以下字段是否符合本轮基线：
  - `LocalFrame.onoff`
  - `LocalFrame.imgDir.Upper`
  - `LocalFrame.imgDir.Lower`
  - `LocalFrame.imgDir.Occ1`
  - `LocalFrame.imgDir.Occ2`
  - `LocalFrame.max_frames`（如存在）
  - `Scanner.fps`
  - `BiteAlign.mode`
- 核对数据目录是否与本轮计划一致，**不得发生目录漂移**。
- 若 EXE 目录与当前工作目录下存在多份 `ss_config.ini`，必须记录实际校验位置，并确保本轮使用的配置一致。

**成功判据**
- 已保留 `ss_config.ini` 运行前快照。
- 关键字段与本轮基线一致，未发现数据目录漂移。

**证据要求**
- `ss_config.ini` 快照文件名。
- 关键字段截图或文本摘录。
- 如使用哈希校验，保留哈希值。

### 步骤 6：复制并校验 algPara.json

**前置条件**
- 已拿到当前项目对应的 `algPara.json`。

**动作**
- 将当前项目的 `algPara.json` 复制到：
  `D:\code\dentalscanserviceinterface\build\Release\algPara.json`
- 覆盖前先确认是否需要保留原文件备份。
- 记录复制后的文件大小、修改时间；必要时记录哈希值。

**成功判据**
- 宿主运行目录中存在 `algPara.json`。
- 复制后的文件就是本轮计划要求使用的版本。

**证据要求**
- `algPara.json` 文件属性截图。
- 如有备份，记录备份文件名。

### 步骤 7：确认未使用任何 developer flag

**前置条件**
- 宿主目录和当前工作目录可能残留历史调试 flag 文件。

**动作**
- 检查 `D:\code\dentalscanserviceinterface\build\Release` 及实际当前工作目录中是否存在 `developer_*.flag`。
- 至少确认 `developer_auto_scan.flag` **不存在**。
- 若发现任何 developer flag，先移走或重命名，再继续。

**成功判据**
- 本轮运行前，不存在会改变行为路径的 developer flag。
- 记录中明确标记“本轮为纯人工链路”。

**证据要求**
- 宿主目录截图，证明未放置 `developer_auto_scan.flag`。
- 记录单中注明“未使用 developer flag”。

### 步骤 8：启动宿主程序

**前置条件**
- `Slam.dll`、`ss_config.ini`、`algPara.json` 均已完成校验。
- 宿主目录处于可运行状态。

**动作**
- 启动 `D:\code\dentalscanserviceinterface\build\Release\DentalScanSystem.exe`。
- 等待主界面加载完成，不进行额外调试操作。
- 记下启动时间，用于后续匹配日志文件名。

**成功判据**
- 宿主程序成功启动且界面可操作。
- 未出现 DLL 缺失、ABI 不兼容或启动即崩溃。

**证据要求**
- 主界面截图。
- 记录单中登记启动时间。

### 步骤 9：人工点击“扫描”并开始观察帧进度

**前置条件**
- 宿主主界面已稳定可操作。
- 操作者已知道本轮应观察哪一种帧计数显示方式。

**动作**
- 由人工点击界面中的“扫描”按钮。
- 从点击时刻开始观察用户可见的帧进度、扫描进度或宿主可观察计数。
- 若 UI 可直接显示帧数，则持续跟踪该计数；若 UI 不显示明确帧数，则记录人工估计依据，例如：
  - 宿主状态栏中的扫描计数；
  - 过程日志窗口中的帧增长；
  - 按既往同数据集运行节奏进行人工估算。

**成功判据**
- 扫描已成功开始。
- 操作者已明确本轮“约 1100 帧”的判定依据。

**证据要求**
- 点击“扫描”后的界面截图。
- 若无明确帧数显示，记录人工估计依据文字。

### 步骤 10：在约 1100 帧时人工点击“停止扫描”

**前置条件**
- 扫描正在进行。
- 操作者能够基于 UI 或可观察计数判断已接近 1100 帧。

**动作**
- 在约 1100 帧时，人工点击“停止扫描”。
- 如果界面有明确帧数，记录点击瞬间的帧值。
- 如果没有明确帧值，记录“为何判断此刻约为 1100 帧”，例如依据扫描时长、计数器区间、界面进度位置。

**成功判据**
- “停止扫描”由人工触发，非自动触发。
- 本轮已留下“约 1100 帧”判定依据。

**证据要求**
- 停止扫描前后截图。
- 记录单中写明停止时的帧值或人工估计依据。

### 步骤 11：等待停止流程完成并锁定本轮日志文件

**前置条件**
- 已点击“停止扫描”。
- 程序未崩溃，仍可继续输出日志。

**动作**
- 等待宿主完成停止扫描相关处理。
- 到 `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log` 中查找本轮新生成的日志文件。
- 通过文件名时间戳（格式 `YYMMDD-HHMMSS.log`）和启动时间，锁定本轮对应日志。
- 优先确认日志中是否出现以下关键行：
  - `Local Scanner  Cap  Start!` 或 `Scanner  Cap  Start!`
  - `PauseSlam scanMesh points:`

**成功判据**
- 能唯一确定本轮日志文件名。
- 日志中至少能找到扫描开始与停止相关关键行之一；理想情况下两者都存在。

**证据要求**
- 记录本轮日志文件名。
- 保存关键日志行截图或文本摘录。

### 步骤 12：收集并整理本轮证据

**前置条件**
- 本轮日志文件已定位。
- 本轮界面截图与配置快照已收集。

**动作**
- 汇总以下证据：
  1. 本轮日志文件名；
  2. 启动/扫描/约 1100 帧/停止扫描截图；
  3. 本轮 `Slam.dll` 的哈希值、大小、时间戳；
  4. `ss_config.ini` 运行前快照与运行后校验结果；
  5. `algPara.json` 复制证明；
  6. “约 1100 帧”的判定依据。
- 若需要做历史参照，可对照 `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup` 中参考日志，但**不得**把历史参考直接写成本轮最终结论。

**成功判据**
- 本轮证据完整，足以支持后续人工比对与日志分析。
- 证据能够区分本轮测试版本与其他轮次。

**证据要求**
- 归档后的证据目录或压缩包清单。

### 步骤 13：运行后校验配置是否被污染

**前置条件**
- 本轮扫描已结束。
- 运行前 `ss_config.ini` 快照仍可访问。

**动作**
- 将当前 `ss_config.ini` 与运行前快照比对。
- 重点复核 `LocalFrame.imgDir.*`、`LocalFrame.max_frames`、`Scanner.fps`、`BiteAlign.mode` 是否发生变化。
- 若发现变化，先记录变更，再决定是否立即恢复。

**成功判据**
- 已确认配置是否发生漂移。
- 如发生变化，已被明确记录，避免污染下一轮测试。

**证据要求**
- 运行后配置校验记录。
- 如有变化，保留差异截图或差异文本。

### 步骤 14：恢复环境，准备下一轮

**前置条件**
- 本轮证据已完成归档。

**动作**
- 将 `Slam.dll` 恢复为下一轮计划要求的版本；如本轮结束后需要还原现场，则恢复到原始 DLL。
- 恢复 `ss_config.ini` 到运行前快照版本。
- 如本轮为了放置 `algPara.json`、备份文件或临时记录文件做了额外修改，按现场要求恢复。
- 再次确认宿主目录中不存在误留的 `developer_auto_scan.flag` 或其他 developer flag。

**成功判据**
- 环境已恢复到可重复执行下一轮的干净状态。
- 不会因本轮遗留 DLL、配置或 flag 影响下一轮结论。

**证据要求**
- 恢复后的宿主目录截图。
- 恢复动作记录（恢复了哪个 DLL、哪个配置快照）。

---

## 6. 结果记录模板（建议）

| 字段 | 填写内容 |
|---|---|
| 测试标识 |  |
| 测试日期 |  |
| 操作者 |  |
| 版本类型 | 新版 / 旧版 `Slam.dll0421` |
| 实际落地 DLL 路径 | `D:\code\dentalscanserviceinterface\build\Release\Slam.dll` |
| DLL 来源路径 |  |
| DLL 哈希值 |  |
| ss_config.ini 快照名 |  |
| algPara.json 版本/时间戳 |  |
| 启动时间 |  |
| 点击“扫描”时间 |  |
| 点击“停止扫描”时间 |  |
| 停止时帧值或估计依据 |  |
| 本轮日志文件名 |  |
| 关键日志摘录 |  |
| 是否恢复环境 | 是 / 否 |
| 备注 |  |

## 7. 判定与后续说明

1. 本 SOP 的目标是**稳定复现宿主场景差异**，不是直接下最终根因结论。
2. 若新版 `Slam.dll` 在宿主中稳定表现为优化阶段更慢，则下一阶段必须继续解释原因并提出优化方案。
3. 若本轮结果与 `SlamSample` 结论不同，应优先信任宿主复现链路，并结合日志再做归因分析。
