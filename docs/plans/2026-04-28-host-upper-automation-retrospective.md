# 2026-04-28 宿主 Upper 自动化复盘

## 一、最终目的是什么

这次工作的最终目的，从头到尾都不是“写一个脚本”，也不是“把自动暂停链路打通”本身。

最终目的只有两个：

1. **用无人值守方式稳定复现此前手动测试中观察到的新旧版本耗时差异。**
   具体来说，就是让宿主程序 `D:\code\dentalscanserviceinterface\build\Release\DentalScanSystem.exe` 在相同数据、相同 jaw（只跑 `Upper`）、相同停止条件下，分别加载新旧版本 `Slam.dll`，然后复现“某个版本在停止扫描后的算法阶段更慢”的现象。

2. **在复现差异后，定位时间增长发生在哪个阶段，并分析可能根因。**
   不是只看总时间，而是要看停止扫描后的各个阶段，例如 `PauseSlam`、global optimization、re-fuse、stop/退出收尾等，到底哪一段更慢，为什么更慢。

因此，自动化脚本只是达到最终目的的前置手段，不是终点。

## 二、今天真正遇到的问题是什么

本次工作的对象是宿主程序 `D:\code\dentalscanserviceinterface\build\Release\DentalScanSystem.exe` 的 Upper 本地扫描自动化链路。今天的核心问题不是算法本身，而是“为了复现新旧版本耗时差异，首先需要一个稳定、可重复、不会污染环境的自动化执行入口”。

在今天开始时，这个前提并没有成立。自动化执行链路存在以下问题：

1. 自动化停止条件不稳定，旧方案里混有 timer-driven 逻辑，不符合“达到指定帧数后自动停止”的要求。
2. `ss_config.ini` 的运行时改写逻辑会误删 `LocalFrame.imgDir.*`，导致数据路径被清空或被错误回退，进而让测试失真。
3. 脚本启动宿主时没有固定 `WorkingDirectory`，会导致宿主内部相对路径读取不稳定。
4. 标定文件 `D:\code\dentalscanserviceinterface\build\Release\res\scan\config\calibParams.yml` 没有受到自动化脚本保护，存在“来源不确定、运行后是否被改不确定”的风险。
5. 第一版脚本按 5 分钟超时强杀进程，导致日志尾部的停止后算法阶段未完整打印，看起来像“没有结果”，但实际是“结果被超时截断”。

## 三、我被要求达成的阶段性目标是什么

用户给出的真实目标分两层，但它们都服务于上面的最终目的：

### 第一层：先把自动化入口做对

只完成第一阶段任务：

- 使用指定数据库目录（当前使用 `D:\Data\output260128_CastModel_bareEquip_01`）
- 只跑 `Upper`
- 只运行一次
- 跑到 `1060` 帧后自动暂停
- 如果 5 分钟内没有返回值，直接杀死进程
- 不随意删除 `D:\code\dentalscanserviceinterface\ss_config.ini` 中原有字段，只允许改路径和帧数相关字段

### 第二层：在自动化入口稳定后，再做历史结果复现与差异核对

- 重新运行并拿到完整时间日志
- 与 `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup` 中既有四次测试（两个 new、两个 old）做对比
- 判断当前是否复现了此前的结论

## 四、当前进行到了哪一阶段

当前已经完成到“第二阶段的基础验证”，但还没有进入真正的“新旧版本差异复现 + 根因定位”阶段。

### 已完成

1. 已写出阶段一脚本：
   - `D:\code\slam\scripts\run-upper-1060.ps1`
2. 脚本已经具备以下能力：
   - 从根模板构造 `build\Release\ss_config.ini`
   - 保留原始 ini 结构和非目标字段
   - 注入 `LocalFrame.max_frames=1060`
   - 注入 `LocalFrame.start_frame=0`
   - 写入 `developer_host_benchmark_upper.flag`
   - 从 `calibParams - 0128.yml` 恢复 `config\calibParams.yml`
   - 运行前后校验标定文件 SHA256，确保标定未被脚本带偏
   - 支持可配置超时
3. 已验证自动化入口可正确工作：
   - 正确读取 `Upper` 数据目录
   - 正确跑到 `frameId=1059`
   - 正确触发 `StopScanner`
4. 已确认 `260428-155311.log` 尾部时间缺失的原因：
   - 不是没跑到停止
   - 不是单纯日志没刷出来
   - 是脚本按 300 秒超时把进程杀掉，导致停止后的优化与收尾未完整打印
5. 已完成一次“完整时间日志”复跑：
   - 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260428-161852.log`
   - 关键结果：`PauseSlam scanMesh points:164593 took:15187`
   - 程序最终正常退出：`re code = 0`

### 当前结论

当前自动化脚本复现出来的是“旧版本表现”，不是此前认知中的“新版本更慢”或“新版本更快”链路。原因已经由用户确认：

- 当前 `D:\code\dentalscanserviceinterface\build\Release\Slam.dll` 的时间戳就是 `04.21`，即旧版本。

因此，本轮自动化虽然跑通了，但本质上是在复现旧版本结果，不足以完成最初真正想达成的“新旧版本差异复现 + 慢点定位”目标。

## 五、为什么过去连“写一个自动化脚本”都失败了

今天耗时很长，不是因为脚本文件本身难写，而是因为自动化目标依赖的运行前提并不稳定，导致“脚本写完 ≠ 可用”。失败原因可以归纳为四类。

### 1. 把“脚本问题”和“宿主运行时问题”混在了一起

表面任务看上去只是写 PowerShell，但真正影响结果的是宿主内部：

- `developer_host_benchmark_upper.flag` 的读取时机
- `NormalizeRuntimeConfigForRuntime(...)` 对 ini 的改写方式
- `ScanServiceIo.cpp` 里对 `LocalFrame.imgDir.* / max_frames / start_frame` 的重新加载逻辑
- 停止后 `PauseSlam -> global_optimization -> re-fuse -> stop_scan_i` 的收尾耗时

也就是说，脚本只是入口层，真正的脆弱点在宿主内部状态机和配置读写行为。

### 2. 运行环境存在“隐式状态”，不是单纯命令行可控

影响结果的文件不仅有 `ss_config.ini`，还有：

- `developer_host_benchmark_upper.flag`
- `res\scan\config\calibParams.yml`
- 宿主当前工作目录
- `output\Upper.tsdf` 等运行副产物

如果不把这些状态固定下来，就会出现：

- 相同脚本，不同结果
- 路径被误清空
- 标定来源不确定
- 5 分钟内看似“没返回”，实际只是后台还在跑全局优化

### 3. 第一阶段的“成功定义”一开始没有被严格拆开

今天前半段混入了太多更高层目标：

- 想同时做自动化入口
- 想同时复现新旧版本差异
- 想同时分析慢在哪里

但实际上，第一阶段真正可验证的目标应该只有：

- 指定目录
- 跑到 1060 帧
- 自动停止
- 超时兜底
- 不污染配置/标定

在没有先把这一层锁死之前，继续谈新旧版本差异，只会扩大混乱。

### 4. 关键环境对象没有先做保护，导致每次验证都在“怀疑环境”

最明显的是两个文件：

- `build\Release\ss_config.ini`
- `build\Release\res\scan\config\calibParams.yml`

在没有“运行前恢复、运行后校验”的机制前，任何一次结果都很难被当成可信基线。

## 六、今天实际产出是什么

### 1. 可运行脚本

- 主脚本：`D:\code\slam\scripts\run-upper-1060.ps1`

当前脚本行为：

- 以 `D:\code\dentalscanserviceinterface\ss_config.ini` 为模板
- 保留原有字段结构
- 写入目标数据路径与 `max_frames/start_frame`
- 恢复并保护标定文件
- 启动宿主并等待指定时长
- 超时则强杀
- 输出关键日志线索

### 2. 一次完整可用日志

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260428-161852.log`

关键值：

- 到达目标帧：`currentFrameId=1059`
- 停止后时间：`PauseSlam scanMesh points:164593 took:15187`
- 正常退出：`re code = 0`

### 3. 阶段性判断

这次完整结果更接近 `backup` 中的 old 组，而不是 new 组：

- 当前：`15187 ms`
- old: `15250 / 15906 ms`
- new: `12485 / 11766 ms`

因此这次自动化结果不能拿来证明“新版本更慢”，因为当前运行对象本身就是旧版本 DLL。也就是说，今天的真正产出不是“完成最终目标”，而是把最终目标所依赖的自动化前置链路基本打通，并确认当前还停留在旧版本自动化复现阶段。

## 七、后续最合理的下一步

如果后续继续推进，应严格按下面顺序，而不是同时展开：

1. 固定并封存当前脚本版本（避免再次被无意改乱）
2. 明确“新版本 DLL”和“旧版本 DLL”的真实文件对应关系
3. 用同一脚本、同一目录、同一帧数、同一标定，分别跑：
   - 新版本 1 次完整日志
   - 旧版本 1 次完整日志
4. 再做同口径对比

在这之前，不应该直接跳去分析“为什么新版本慢”，因为当前还没有新的新版本自动化结果。换句话说：**今天还没有触达最终目的，只是把通往最终目的的前置条件推进到了可用状态。**

## 八、关联文件

- 主脚本：`D:\code\slam\scripts\run-upper-1060.ps1`
- 备份脚本：见同目录下 `docs/plans` 中说明
- 完整运行日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260428-161852.log`
- 历史对比日志目录：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup`
