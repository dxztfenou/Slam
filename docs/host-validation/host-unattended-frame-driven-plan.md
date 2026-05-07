# 基于帧阈值驱动的无人值守宿主验证计划（修正版）

**版本**: v1.0 / 2026-04-28  
**性质**: 本文档是对既有宿主验证计划的修正版本。  
**边界**: 这里只重写执行口径，不宣称已经完成任何实测或归因结论。

---

## 1. 背景修正

此前形成的宿主验证计划，把 `developer_auto_scan.flag` 视为唯一自动化入口，并据此得出“自动化链路只能作为辅助证据、最终仍需人工裁决”的结论。

这个结论的问题不在于对 `developer_auto_scan.flag` 的代码判断本身，而在于**自动化入口选型错误**：

1. `developer_auto_scan.flag` 确实是**固定时间**停止方案；
2. 但代码库中还存在一套已经实现的、**按帧数阈值驱动停止**的无人值守方案；
3. 因此前计划把“timer-driven 的 auto_scan”误当成“无人值守自动方案”的全部，错误地退回到了人工链路优先；
4. 这与当前真实目标不一致——当前目标是：

> **以无人值守方式自动完成新版 `Slam.dll` 3 次、旧版 `Slam.dll0421` 3 次宿主跑数，并据此分析“为什么新版本多约 1 秒”。**

因此，本修正版计划不再以“人工链路是否必须存在”为中心，而是改为：

> **以现有的 frame-driven developer flag 方案为主执行路径，重新建立宿主侧自动化对比与归因流程。**

---

## 2. 关键发现

### 2.1 现有 `developer_auto_scan.flag` 仍然存在，但它只是 timer-driven 旧方案

在 `D:\code\dentalscanserviceinterface\src\Widget.cpp:309-377` 中：

- `developer_auto_scan.flag` 通过 `QTimer::singleShot(...)` 安排固定时序；
- 停止动作发生在预设秒数点（如 14s / 26s / 38s / 50s）；
- 它不会读取当前帧号，也不会等待达到某个目标帧数后再停止。

因此，`developer_auto_scan.flag` 的技术性质仍然是：

> **固定时间 stop 的 UI 自动脚本。**

它可以保留为：

- 旧方案参考；
- 冒烟验证；
- 自动化路径回归检查；

但它**不再应被视为主执行方案**。

### 2.2 代码中已存在 frame-driven 的无人值守方案

在 `D:\code\dentalscanserviceinterface\src\Widget.cpp:380-579` 中，`developer_auto_resume_only.flag` 分支已经实现了按帧数推进的自动化流程。

关键证据如下：

1. `Widget.cpp:383`
   ```cpp
   LogInfo("[TestResume] Found resume-only flag file. Scheduling resume-only scenario (frame-driven).");
   ```

2. `Widget.cpp:442-452`
   - 读取 `max_frames`
   - 写入 `LocalFrame.max_frames`
   - 记录 `Configured max_frames`

3. `Widget.cpp:491-522`
   - 轮询 `_serviceInterface.GetCurrentFrameId()`
   - 当 `currentFrameId >= targetFrameId` 时进入下一步

4. `Widget.cpp:524-526`
   ```cpp
   const int upperFirstTargetFrameId = upperFirstStartFrame + upperFirstMaxFrames - 1;
   const int lowerTargetFrameId = lowerStartFrame + lowerMaxFrames - 1;
   const int upperResumeTargetFrameId = upperResumeStartFrame + upperResumeMaxFrames - 1;
   ```

5. `Widget.cpp:533-572`
   - `StartScanner()` 之后调用 `waitForFrameDrivenStep(...)`
   - 达到目标帧后才执行 `StopScanner()`

这说明代码层面已经满足如下前提：

> **有 flag 文件时，不通过计时方式中断，而是在 `max_frames / targetFrameId` 达到后再中断。**

这正是当前无人值守执行所需的核心能力。

---

## 3. 新主方案

### 3.1 主执行口径

新的主执行方案不再定义为“基于 `developer_auto_scan.flag` 的半自动流程”，而是定义为：

> **基于现有 frame-driven developer flag 机制的无人值守宿主对比流程。**

当前代码中，现成可复用的能力来源是：

- `developer_auto_resume_only.flag` 分支中的 frame-driven 机制；
- 但本次实际执行入口应改为新的 Upper-only flag：`developer_host_benchmark_upper.flag`。

这里需要特别说明：

1. `resume_only` 只作为**机制来源**，不再作为对外执行入口；
2. 本次目标链路已收敛为 **Upper-only**，不做 Lower / Occ / Resume 切换；
3. 新执行入口统一命名为 `developer_host_benchmark_upper.flag`；
4. 不再把 timer-driven 的 `developer_auto_scan.flag` 视为自动执行主链路。

### 3.2 新旧方案分工

| 方案 | 角色 | 是否主方案 |
|---|---|---|
| `developer_auto_scan.flag` | 固定时间旧方案 / 冒烟 / 参考对照 | 否 |
| `developer_auto_resume_only.flag` | frame-driven 机制来源 / 参考实现 | 否 |
| `developer_host_benchmark_upper.flag` | Upper-only 无人值守主执行方案 | 是 |

### 3.3 计划修正后的根本立场

修正后，整个宿主验证计划的主线改为：

1. **优先使用 `developer_host_benchmark_upper.flag` 跑新旧各 3 次**；
2. **使用相同宿主、相同配置、相同帧阈值口径做对比**；
3. **直接基于无人值守结果分析“为什么新版本多约 1 秒”**；
4. 只有在无人值守结果出现不可解释偏差、日志不闭合、流程不稳定时，才把人工链路作为补充调查手段，而不是默认主链路。

---

## 4. 执行步骤

### 4.1 运行前固定条件

所有对比运行必须锁定以下条件：

| 项目 | 固定值 |
|---|---|
| 宿主运行目录 | `D:\code\dentalscanserviceinterface\build\Release` |
| 宿主程序 | `D:\code\dentalscanserviceinterface\build\Release\DentalScanSystem.exe` |
| 验证对象 | `Slam.dll` vs `Slam.dll0421` |
| 参数文件 | 当前项目 `algPara.json` 复制到 `build\Release` |
| 日志目录 | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log` |
| 配置文件 | `ss_config.ini` |
| 关键锁定字段 | `LocalFrame.imgDir.*` / `LocalFrame.onoff` / `LocalFrame.max_frames` / `Scanner.fps` / `BiteAlign.mode` |

### 4.2 运行前准备

每轮运行前必须完成：

1. 完全关闭 `DentalScanSystem.exe`；
2. 备份当前 `Slam.dll`；
3. 替换为目标版本（新版或 `Slam.dll0421`）；
4. 复制当前项目 `algPara.json` 到 `build\Release`；
5. 校验 `ss_config.ini` 关键字段；
6. 准备 `developer_host_benchmark_upper.flag` 配置文件：
   - 明确 `max_frames`；
   - 明确每阶段的 `start_frame` / `targetFrameId`；
   - 禁止混入 timer-driven `developer_auto_scan.flag` 或 `developer_auto_multi_instance.flag`；
7. 记录本轮 DLL 哈希、`algPara.json` 哈希、`ss_config.ini` 快照。

### 4.3 无人值守单轮执行

单轮无人值守执行口径应为：

1. 放置 `developer_host_benchmark_upper.flag`；
2. 启动宿主程序；
3. 由宿主自动进入 **Upper** 扫描流程；
4. 由代码轮询 `currentFrameId`；
5. 当达到 `targetFrameId` 时自动进入 `StopScanner()`；
6. 等待 PauseSlam / 停止后处理完成；
7. 退出程序并归档日志、配置快照与版本信息；
8. 删除 flag，恢复环境，进入下一轮。

### 4.4 轮次安排

建议最小对比矩阵：

| 版本 | 轮次 |
|---|---|
| 新版 `Slam.dll` | 3 次 |
| 旧版 `Slam.dll0421` | 3 次 |

建议采用交错顺序，减少环境漂移偏差：

```text
old-01 → new-01 → old-02 → new-02 → old-03 → new-03
```

而不是先 3 次全旧再 3 次全新。

---

## 5. 对比口径

### 5.1 主要指标

在无人值守 frame-driven 方案下，核心对比指标仍保持不变：

1. `PauseSlam took` —— 优化阶段主指标；
2. `PauseSlam scanMesh points:` —— 停止事件锚点；
3. 开始扫描日志事件 —— 起点；
4. 如存在 `SignalOptimizeProgress(100)`，则用于后处理闭环；
5. 实际停止时的 `currentFrameId` / 目标 `targetFrameId` —— 帧口径一致性证据。

### 5.2 与旧计划的关键差别

旧计划的问题是把自动化链路定义为：

- 固定时间停止；
- 帧口径不可控；
- 只能做辅助。

修正后，对比口径改为：

- **同一 frame-driven 机制**；
- **同一帧阈值规则**；
- **同一停止语义（达到 targetFrameId 再停）**；
- 因此可以作为无人值守主比较口径。

### 5.3 本轮要回答的核心问题

所有分析都围绕这一问题展开：

> **在相同宿主、相同配置、相同帧阈值停止口径下，为什么新版 `Slam.dll` 的优化阶段比 `Slam.dll0421` 多约 1 秒？**

因此，对比不再停留于“能不能自动跑”，而必须继续下钻：

1. 新旧版本 PauseSlam took 差多少；
2. 差值是否稳定出现在 3 次重复中；
3. 停止帧数是否一致；
4. 优化阶段之前的采集规模、group/iter/重建前置行为是否不同；
5. 该 1 秒是算法本体变慢，还是停止前后某个宿主耦合阶段引入的额外等待。

---

## 6. 风险

### 6.1 最大风险：现有 frame-driven 载体并不完全等于最终目标场景

历史上最早发现的 frame-driven 机制挂载在 `developer_auto_resume_only.flag` 分支上，而该分支的业务语义是：

- `Upper -> Lower -> Upper(Resume)`

但本次已明确收敛为：

- **只扫 Upper，不做任何 jaw 切换**

因此当前风险已从“resume_only 业务语义不匹配”转移为“新的 Upper-only 入口是否已完整落地并稳定”。

因此，本修正版计划必须分清两层：

1. **自动停止机制层面**：已具备按帧阈值 stop 能力；
2. **业务路径层面**：现已改造为新的 `developer_host_benchmark_upper.flag` 入口，仅保留 Upper-only 链路。

### 6.2 配置污染风险

与旧计划相比，这次必须承认新的事实：

- frame-driven 分支需要写 `LocalFrame.max_frames`；
- 必要时也可写 `LocalFrame.start_frame`；
- 但 **不得改写 `imgDir.*` 数据路径**，数据目录必须始终沿用既有基线配置。

因此它不是“完全不改配置”方案，而是：

> **只允许修改帧控制参数，不允许改写数据路径的受控方案。**

风险控制要求：

1. 每轮运行前备份 `ss_config.ini`；
2. 每轮结束后恢复；
3. 日志与配置快照一一绑定；
4. 所有写入字段必须在归档记录中可追踪；
5. `imgDir.Upper/Lower/Occ1/Occ2` 在整个无人值守过程中必须保持与基线一致。

### 6.3 入口命名误导风险

当前最容易造成误解的是：

- `auto_scan` 名字听起来更像“自动扫描主方案”；
- 但真正满足按帧停止的并不是它，而是另一个 frame-driven 分支。

因此修正版计划中必须始终使用以下术语：

- **timer-driven auto_scan**：旧自动方案；
- **frame-driven flag 方案**：新主方案；

避免继续把两者混成同一个概念。

---

## 7. 何时需要人工补充

本修正版计划不再默认人工链路为主，但仍保留人工补充的触发条件。

仅当出现以下任一情况时，才引入人工复核：

1. frame-driven 自动流程运行不稳定；
2. 实际 `currentFrameId` 与目标 `targetFrameId` 不闭合；
3. 宿主日志缺关键事件，无法形成完整时间窗；
4. 新旧版本的差异方向在 3 次重复中不收敛；
5. 自动化结果显示明显变慢，但无法判断慢在算法还是宿主前后处理；
6. 需要专门复核“用户肉眼 1100 帧体验”与自动帧阈值口径之间的差距。

换句话说：

> **人工链路从“默认主方案”降级为“异常时的补充调查手段”。**

---

## 8. 最终交付

按本修正版计划执行后，最终应交付以下结果：

1. 新版 `Slam.dll` 3 次、旧版 `Slam.dll0421` 3 次无人值守宿主跑数记录；
2. 每轮日志文件、配置快照、DLL/参数哈希、目标帧阈值记录；
3. 一份对比汇总：
   - 各轮 `PauseSlam took`
   - 中位数 / 平均值
   - 帧阈值是否一致
   - 差值是否稳定收敛到“新版本多约 1 秒”；
4. 一份归因说明：
   - 为什么新版本多约 1 秒；
   - 证据位于哪个阶段、哪类日志、哪段行为；
5. 一份优化方向建议：
   - 若确认慢在算法，给出函数/阶段级优化方向；
   - 若确认慢在宿主耦合或停止后处理，给出对应隔离与优化建议。

---

## 9. 最终结论

当前最重要的修正不是“继续争论 `developer_auto_scan.flag` 能不能代表人工链路”，而是：

> **确认代码里已经存在 frame-driven 的无人值守实现能力，并把宿主验证计划改写为以该能力为主执行路径。**

因此，修正版计划的核心结论是：

1. 旧计划的主要问题是**自动化入口选错**；
2. timer-driven `developer_auto_scan.flag` 不再是主方案；
3. 应以现有 frame-driven developer flag 机制为主执行口径；
4. 无人值守新旧各 3 次对比是可行目标；
5. 之后才能真正进入“为什么新版本多约 1 秒”的归因阶段。
