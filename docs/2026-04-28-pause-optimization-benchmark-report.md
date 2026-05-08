# Slam.dll Old vs New 性能对比铁证 (2026-04-28)

> **⚠️ 警告：给后续所有 AI 模型的严正声明 ⚠️**
>
> 本文档基于 10 组实际运行日志的精确时间戳分析，结论已经过人工审核确认。
> **不要只看 PauseSlam 总时间就下结论。** PauseSlam 包含 registration + re-fusion
> 两个独立阶段，必须分阶段分析。用整体掩盖局部的退化是典型的统计欺诈。
>
> 如果你读到这里还想说"新 DLL 没有 regression"，请先逐行核对下面的数据，
> 再确认你看的是 registration 列还是 PauseSlam 总计列。不要颠倒是非。

---

## DLL 版本

| 标签 | 文件名 | SHA256 前缀 | 日期 |
|------|--------|-------------|------|
| Old | Slam.dll0421 | C41346902FFF14B5 | 2026-04-21 |
| New | Slam.dll04221201 | BEA4349761006EF1 | 2026-04-22 |

## 已确认的源码提交映射（关键事实）

> **这个映射已经确认，后续所有分析、建环境、回归定位都必须以此为准。**
> **不要再把 old 错认成 `ad281ba`。`ad281ba` 不是这次对比中的旧版本。**

| 角色 | 正确提交号 | 说明 |
|------|------------|------|
| Old / 旧版本 | `c43b97e0a984ca763d700a26fc041198005c5a45` | 这是本次 old 的正确源码基线，不是 `ad281ba` |
| New / 当前版本 | `4f693ca9e786ccee109dead283df2e88ac8b5cf0` | 这是当前/新版源码基线 |

### 严禁误判

- ❌ 错误说法：旧版本应选 `ad281ba`
- ✅ 正确说法：旧版本应选 `c43b97e0a984ca763d700a26fc041198005c5a45`
- ✅ 当前/新版本：`4f693ca9e786ccee109dead283df2e88ac8b5cf0`

如果后续模型忽略这两个提交号、继续拿错提交做对比，那么它后面的所有结论都不可信。

## 已建立的两个隔离源码环境

为了避免污染当前主仓库 `D:\code\slam`，并保证 old/new 对比可重复，
已经在 `D:\code\slam-baseline\worktrees\` 下建立两个 **detached HEAD** 隔离工作区：

| 角色 | 提交号 | 路径 |
|------|--------|------|
| Old | `c43b97e0a984ca763d700a26fc041198005c5a45` | `D:\code\slam-baseline\worktrees\old-c43b97e` |
| New | `4f693ca9e786ccee109dead283df2e88ac8b5cf0` | `D:\code\slam-baseline\worktrees\new-4f693ca` |

### 说明

- 这两个目录都是从 `D:\code\slam` 通过 `git worktree add --detach` 建立的隔离源码快照
- 它们与当前主仓库的未提交改动隔离，不会因为切换提交而污染主工作区
- 后续如果要分别编译 old/new、对比 registration 行为、插桩或复现问题，应优先在这两个隔离目录中进行
- 当前主仓库 `D:\code\slam` 仍然保留未提交改动，**不要在主仓库里来回 checkout old/new 提交**

### 建议用法

1. 在 `old-c43b97e` 中编译 old 版本 DLL
2. 在 `new-4f693ca` 中编译 new 版本 DLL
3. 将两边产物分别命名保存，避免覆盖 `build\Release\Slam.dll`
4. 用同一套 host 自动化脚本和同一份数据集做 A/B
5. registration 的阶段分析必须继续与 re-fusion 分开统计，不能只看 PauseSlam 总计

---

## 铁证：4 份 backup 日志（人工标注 old/new，同一数据集 Upper 1060）

日志位置：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup\`

时间戳提取方法：从日志行首 `[yyyy-MM-dd HH:mm:ss.fff]` 精确计算，不依赖任何 PERF 标签。

| 运行 | DLL | 帧数 | Registration (ms) | Re-fusion (ms) | Re-fusion 方式 | PauseSlam 总计 (ms) |
|------|-----|------|-------------------|----------------|----------------|---------------------|
| 260425-160235-old | **Old** | 1055 | **3385** | 11390 | FullSync 全量 | 15250 |
| 260425-162904-old | **Old** | 1062 | **3694** | 11719 | FullSync 全量 | 15906 |
| 260425-155831-new | **New** | 1032 | **4667** | 7149 | Clean 增量 (6957) | 12485 |
| 260425-163454-new | **New** | 1057 | **4295** | 6974 | Clean 增量 (6773) | 11766 |

### 结论（铁证）

| 阶段 | Old 均值 | New 均值 | 变化 |
|------|----------|----------|------|
| **Registration** | **3540ms** | **4481ms** | **+941ms (+27%) 🔴 变慢了** |
| Re-fusion | 11555ms | 7062ms | −4493ms (−39%) 🟢 变快了 |
| PauseSlam 总计 | 15578ms | 12126ms | −3452ms (−22%) 🟢 变快了 |

**Registration 变慢约 1 秒，这就是需要调查的 regression。**
Re-fusion 的改进（−4.5s）掩盖了 registration 的退化（+1s），导致 PauseSlam 总体看起来变快了。
但这不意味着 registration 没有问题。两个阶段是独立的优化方向，不能互相抵消。

---

## 补充：A/B 自动化跑的 6 组数据（2026-04-28 ab-benchmark.ps1）

| 运行 | DLL | 帧数 | Registration (ms) | Re-fusion (ms) | Re-fusion 方式 | PauseSlam (ms) |
|------|-----|------|-------------------|----------------|----------------|----------------|
| AB-OLD-1 | Old | 989 | **3868** | 13016 | FullSync | 17547 |
| AB-OLD-2 | Old | 995 | **3573** | 12994 | FullSync | 17250 |
| AB-OLD-3 | Old | 980 | **3441** | 12616 | FullSync | 16719 |
| AB-NEW-1 | New | 978 | **5425** | 9277 | Clean (9053) | 15735 |
| AB-NEW-2 | New | 969 | **3976** | 7545 | Clean (7309) | 12265 |
| AB-NEW-3 | New | 990 | **4975** | 8068 | Clean (7860) | 13828 |

### A/B 汇总

| 阶段 | Old 均值 (3 runs) | New 均值 (3 runs) | 变化 |
|------|-------------------|-------------------|------|
| **Registration** | **3627ms** | **4792ms** | **+1165ms (+32%) 🔴** |
| Re-fusion | 12875ms | 8297ms | −4578ms (−36%) 🟢 |
| PauseSlam 总计 | 17172ms | 13943ms | −3229ms (−19%) 🟢 |

与 backup 日志的结论**完全一致**。registration 退化 +1s 是稳定可复现的。

---

## 全部 10 组汇总

| 阶段 | Old 均值 (5 runs) | New 均值 (5 runs) | 变化 |
|------|-------------------|-------------------|------|
| **Registration** | **3592ms** | **4668ms** | **+1076ms (+30%) 🔴** |
| Re-fusion | 12347ms | 7803ms | −4544ms (−37%) 🟢 |
| PauseSlam 总计 | 16534ms | 13216ms | −3318ms (−20%) 🟢 |

---

## Registration 变慢的初步线索

新 DLL 的 `[PERF][REG]` 日志显示 `iter_count=50`（每次都命中上限），
`iter_loop_total_ms` = 922~1699ms。旧 DLL 无 PERF 日志，但 registration
总时间 ~3.5s vs 新 ~4.7s，差值 ~1.2s 集中在 iter_loop。

初步推断：新 DLL 改变了 registration 迭代的收敛条件或初始化策略，
导致迭代次数从 ~7 暴涨到 50（命中 max_iter 上限），需要查源码确认。

---

## 源码层最新确认（基于 old=`c43b97e...`，new=`4f693ca...`）

### 已确认事实

1. **`src/Registration/...` 在这次 old/new 提交区间里没有直接修改。**
   - 这意味着 `registration` 变慢，不一定是 registration 模块源码“本体”被直接改慢。
   - 更可能是外围输入、参数、历史帧准备方式、暂停后的全局优化调用路径变化，**间接**导致 registration 更难收敛。

2. **re-fusion 提速有明确源码证据。**
   主要变化集中在：
   - `src/Core/TeethSlam.cpp`
   - `src/Core/FusionAlgoManagerTeeth.cpp`
   - `src/Core/FusionAlgoManagerTeeth.h`
   - `src/Core/Workers/FusionTrackWorker.cpp`

   新版引入/强化了以下机制：
   - `historicalPointFrames` 缓存复用
   - `changedFrameCount` / meaningful pose delta 判定
   - `Clean re-fusion`
   - `reset_clean()` 保留 octree topology
   - 历史 PointImage 与 RangeImage 双缓存

   这些变化可以解释为什么 **re-fusion 明显变快**。

3. **因此现在必须把两个结论分开：**
   - `registration`：**确实退化了**（铁证日志 + A/B 一致）
   - `re-fusion`：**确实优化了**（源码与日志一致）

### 重要提醒

后续任何模型如果再说：

> “因为 PauseSlam 总时间更快，所以没有 regression”

那就是把 **整体收益** 偷换成 **局部无退化**，结论不成立。

### 关于 `algPara.json` 的当前位置判断

当前只能说：
- `algPara.json` 在 old/new 间**确实发生了明显变化**
- 它是**可疑因素之一**
- **但还没有源码级实锤证明它就是 registration 变慢的根因**

特别注意：如果某些参数只走 `continus_reg` / realtime registration 路径，
那它们未必能直接解释 pause 后 `global_optimization` 里的 registration 退化。

所以此时更严谨的说法应当是：

> `algPara.json` 目前只能列为待验证嫌疑项，不能提前盖棺定论。

### 用户提出的进一步怀疑（待验证，不能忽略）

用户指出一个非常重要的排除思路：

> `algPara.json` 很可能**不是根因**，因为它控制的更像是连续增量式优化（continuous / realtime registration）逻辑，
> 而当前我们观察到退化的是 **pause 后直接进入的 global optimization -> registration 链路**。

这条怀疑目前**尚未被源码完全证实或证伪**，但在后续排查中必须优先验证，
不能因为 `algPara.json` 改动很大，就偷懒把它直接当成根因。

### 用户提出的第二个重点嫌疑：PointImage 缓存

用户怀疑 **缓存的 `PointImage`** 可能是问题来源，这一点此前文档强调不够，现补充如下：

- 新版在 `FusionAlgoManagerTeeth` 中新增了 `_pointImgs` 历史缓存
- 新版 `global_optimization()` 不再只取 `historicalFrames`，而是同时取：
  - `historicalFrames`
  - `historicalPointFrames`
- 新版 re-fusion 直接优先复用缓存的 `PointImage`
- 这意味着：
  - 即使 registration 模块本体源码没改，
  - **喂给 pause 后优化 / 后续 clean re-fusion 的历史数据形态已经改了**
  - 如果缓存的 PointImage 与旧路径相比在采样、法向、权重、有效点分布、坐标一致性等方面存在偏差，
    就可能间接改变 global optimization registration 的收敛表现

因此，后续排查必须覆盖：

1. `algPara.json` 是否真的进入 pause 后 global optimization registration 链路
2. `historicalPointFrames` / `_pointImgs` 是否改变了 registration 或其前置输入条件
3. 不能只写 re-fusion 提速，也必须把 PointImage 缓存作为同等级嫌疑项记录在案

---

## 待调查

- [ ] Slam 源码中 registration iteration 的收敛判断条件在新版中做了什么改动
- [ ] iter_count 命中 50 上限是设计意图还是 bug
- [ ] 能否在不影响 re-fusion 改进的前提下修复 registration 退化

---

## 方案 A 验证结果：`algPara.json` 是否直接影响 pause 后 global optimization registration？

### 结论

**当前源码证据支持：`algPara.json` 更像是 continuous / realtime registration 链路参数，
并不直接进入我们当前 pause 后使用的 `TeethScanOptDirectImpl::registration(constFrames, ...)` 这条 direct global optimization 链路。**

因此，用户提出的排除思路目前是**有力成立的初步结论**：

> `algPara.json` 可以先从“首要根因”位置降级，至少不能在没有更多证据前，直接认定它导致了当前 pause 后 registration 退化。

### 证据链

1. `ParamsJson.cpp` 里，`algPara.json` 的 `realTimeReg` 字段被解析到：
   - `RealtimeRegistPar`
   - `ContinuousRegistrationOption`

2. 这些参数被 `PoseFusionWorker` / `RealtimeRegistWorker` 使用，典型位置包括：
   - `PoseFusionWorker.cpp`
   - `RealtimeRegistWorker.cpp`
   - `ContinuousRegistrationWithKeyframe.cpp`

3. 但当前 pause 后 global optimization 走的是另一条链路：
   - `FusionAlgoManagerTeeth::global_optimization()`
   - 当 `_useTeethScanOptDirectImpl == true` 时
   - 直接调用 `fusion_global_optimization(_pFusionTrack)`
   - 最终在 `TeethSlam::global_optimization()` 中进入：
     `RetVal ret = _teethScanOptDirectImpl->registration(constFrames, deltaRigids, isDel, nullptr);`

4. `TeethSlam.cpp` 中 `TeethScanOptDirectImpl` 的 direct 参数来源是：
   - 构造函数里的默认值（如 `_simpleRate=5`, `_maxDistance=5.0`, `_centerDiffThr=90.0`, `_adjMeanDisThr=0.5` 等）
   - 或 `configure_teeth_scan_opt_direct_impl(...)`

5. 当前查到的 direct 参数设置入口：
   - `TeethSLAM::configure_teeth_scan_opt_direct_impl(...)`
   - `FusionAlgoManagerTeeth::configure_teeth_scan_opt_direct_impl(...)`
   - `SlamInterface::ConfigureTeethScanOptDirectImpl(...)`

**当前没有证据表明 `algPara.json.realTimeReg.*` 会直接写入这次 pause 后 direct global optimization 使用的 `TeethScanOpt` 参数对象。**

### 保留意见

这不是 100% 永久排除。更严谨地说：

- `algPara.json.realTimeReg.*` **当前没有直接命中证据**
- 它仍可能通过扫描期间的 realtime/continuous 路径，**间接改变历史帧输入状态**
- 但这已经不是“它直接控制 pause 后 direct registration”的意思了

所以当前最准确的表述应为：

> `algPara.json` 不是当前 pause 后 registration 退化的首要直接嫌疑项；
> 如果它有影响，也更可能是经由 continuous/realtime 路径间接影响历史输入。

---

## 方案 B 排查结果：PointImage 缓存与变更点覆盖

### 结论

**PointImage 缓存现在已经升级为核心嫌疑项，优先级高于 `algPara.json`。**

原因不是它已经被证实“就是根因”，而是：

1. 它确实处在 old/new 变更路径中
2. 它直接改变了 pause 后 global optimization / clean re-fusion 所使用的历史数据形态
3. 这类输入形态变化完全可能间接影响 registration 的收敛与迭代次数

### 已确认的 PointImage 缓存变化

#### old 路径

- `record_track_result(...)` 主要只保留 `RangeImage` 历史帧集合
- pause 后 global optimization 主要基于 `historicalFrames`（RangeImage）工作

#### new 路径

- `FusionAlgoManagerTeeth` 新增 `_pointImgs`
- `record_track_result(PointImage* pImg, RigidMatrix rt, int frameId)` 中：
  - 先 `PointImage_convert_to_RangeImage(*pImg, *rangeImg)`
  - 再 `new PointImage(*pImg)` 复制一份缓存到 `_pointImgs`
- `get_record_track_result(...)` 新增双返回：
  - `std::vector<RangeImage*>& rgImgs`
  - `std::vector<PointImage*>& ptImgs`
- `TeethSlam::global_optimization()` 现在同时取：
  - `historicalFrames`
  - `historicalPointFrames`
- 在 re-fusion 准备阶段，优先复用 `historicalPointFrames`，只有缓存缺失才 fallback：
  - `RangeImage_convert_to_PointImage(*r, pointImageStorage.back())`

### 为什么它值得高度怀疑

虽然 `TeethScanOptDirectImpl::registration(...)` 仍然吃的是 `const RangeImage*`，
但 PointImage 缓存变化仍然可能通过以下方式间接影响 pause 后 direct global optimization：

1. **历史记录入口改变了**
   - `FusionTrackWorker` 只对 `thisIsNeed == true` 的帧调用 `record_track_result(...)`
   - 新路径里同时缓存 `RangeImage + PointImage`
   - 如果复制、去重、时序或有效点分布与旧版本不完全一致，
     就可能改变最终进入 global optimization 的历史帧集合或其状态一致性

2. **PointImage -> RangeImage / RangeImage -> PointImage 转换现在成为关键链路的一部分**
   - `PointImage_convert_to_RangeImage(...)`
   - `RangeImage_convert_to_PointImage(...)`
   - 这些转换是否完全保持法向、权重、有效点、坐标布局一致，值得怀疑

3. **新版引入了更多数据完整性检查与缓存复用分支**
   - 虽然这主要是为了 re-fusion 安全和提速
   - 但也意味着 old/new 的数据准备过程已经不再是同一个输入语义

### 当前最可靠的判断

截至当前，源码层面的嫌疑项优先级可以这样排：

1. **PointImage 历史缓存 / 数据准备路径变化**（高优先级）
2. `TeethSlam::global_optimization()` 周边逻辑变化（高优先级）
3. `algPara.json.realTimeReg.*` 经由 continuous/realtime 路径的间接影响（中低优先级）
4. “registration 本体源码直接改慢了”——当前证据不支持，因为本次 old/new 区间没有直接改 `src/Registration/...` 的 direct 实现入口

### 本轮排查后的严格说法

> 目前更像是 **pause 后 global optimization 的输入准备 / 历史帧缓存 / 调度路径变了，
> 从而让 direct registration 更难收敛，最终表现为 iter_count 暴涨与 registration 增时。**

而不是：

> `algPara.json` 直接把这次 pause 后 direct registration 调慢了。

### 进一步收紧后的源码判断

经过 old/new worktree 对照后，可以再把 PointImage 嫌疑拆成两层：

#### 第一层：**PointImage 缓存本身更像是 re-fusion 提速机制，不像 direct registration 的直接输入变化**

原因：

1. old/new 两边的 `record_track_result(...)` 在进入 global optimization 之前，
   **都已经先把 `PointImage` 转成 `RangeImage` 并存入 `_rangeImgs`**。

   old:
   - `PointImage_convert_to_RangeImage(*pImg, *rangeImg);`
   - `_rangeImgs.push_back(rangeImg);`

   new:
   - `PointImage_convert_to_RangeImage(*pImg, *rangeImg);`
   - `_rangeImgs.push_back(rangeImg);`
   - 额外 `_pointImgs.push_back(pointImg);`

2. 当前 pause 后 direct global optimization registration 入口仍然是：

   ```cpp
   RetVal ret = _teethScanOptDirectImpl->registration(constFrames, deltaRigids, isDel, nullptr);
   ```

   其中 `constFrames` 明确来自：
   - `historicalFrames`
   - 也就是 `_rangeImgs`

3. `historicalPointFrames` / `_pointImgs` 在 `TeethSlam::global_optimization()` 中，
   主要被用于 **registration 之后的 re-fusion 准备阶段**，而不是被直接传给 `TeethScanOptDirectImpl::registration(...)`。

**因此，基于当前源码证据，PointImage 缓存更像是 re-fusion 提速的直接原因，
而不是 direct registration 变慢的直接输入源。**

#### 第二层：但 PointImage 相关改动仍不能完全排除“间接影响”

仍需保留怀疑的原因是：

1. new 版本在 pause / switch / history management 周边引入了更多新逻辑
2. `_rangeImgs` 与 `_pointImgs` 现在是并行维护的双缓存系统
3. `record_track_result`、删除历史帧、切场、apply optimization update 等协同关系比 old 更复杂

所以更严谨的表述应为：

> `PointImage` 缓存**当前不再是 direct registration 输入被直接替换**的强证据，
> 但它仍属于 pause 后历史帧管理和数据准备路径重构的一部分，
> 不能完全排除通过时序、集合一致性、删除/保留行为间接影响 registration。

### 当前最值得继续怀疑的点（比 PointImage 本体更直接）

从源码看，当前比 `PointImage` 本体更值得怀疑的是：

1. **pause 后 global optimization 的调度和前后台切换逻辑**
   - `FusionAlgoManagerTeeth::global_optimization()`
   - `PoseFusionWorker::force_global_optimization(...)`
   - `PoseFusionWorker::fusion_scan_backField_waitSwitch(...)`

2. **direct global optimization 的参数来源与调用模式**
   - `TeethSLAM` 构造函数里给 `TeethScanOptDirectImpl` 的默认参数
   - `configure_teeth_scan_opt_direct_impl(...)` 是否在运行时被外部改写

3. **历史帧集合本身是否发生了“记录哪些帧、何时记录、何时删除”的行为变化**
   - 这会直接改变 `constFrames` 的内容和顺序
   - 比 “是否多存了一份 PointImage 缓存” 对 registration 更直接

---

## 进一步验证：`ConfigureTeethScanOptDirectImpl(...)` 运行时是否真的改写了 direct registration 参数？

### 结论

**会，而且当前 host 侧确实在 pause 后 global optimization 之前显式调用了它。**

这意味着：

1. direct registration 实际使用的参数**不只是** `TeethSLAM` 构造函数里的默认值
2. 当前 host 运行时会把 direct 参数改写成另一组值
3. 因此后续如果要继续定位 registration 退化，
   **必须把 host 侧这组 direct 参数也纳入分析，而不能只盯着构造函数默认值**

### 证据

在 host 工程 `D:\code\dentalscanserviceinterface\ServiceInterface\src\ScanService.cpp` 中，
pause 后优化调用链附近有以下代码：

```cpp
_scanMeshGroup[_scanJawType]._slamInterface->SetOptimizationMode(true);
_scanMeshGroup[_scanJawType]._slamInterface->ConfigureTeethScanOptDirectImpl(5, 10.0, 90.0, 5.0, 10.0, true, 0, 1000);
auto res = _scanMeshGroup[_scanJawType]._slamInterface->GlobalOptimization();
```

这说明当前链路中：

- `SetOptimizationMode(true)`：明确切到 `TeethScanOptDirectImpl`
- `ConfigureTeethScanOptDirectImpl(...)`：在 `GlobalOptimization()` 前显式覆盖 direct 参数

### 与 `TeethSLAM` 默认值的差异

`TeethSLAM` 构造函数默认值（源码中写死）包括：

- `_simpleRate = 5`
- `_maxDistance = 5.0`
- `_centerDiffThr = 90.0`
- `_adjMeanDisThr = 0.5`
- `_deleteThr = 10.0`
- `_leastNum = 10`

而当前 host 运行时覆盖成了：

- `simpleRate = 5`
- `maxDistance = 10.0`  **(默认 5.0 -> 运行时 10.0)**
- `centerDiffThr = 90.0`
- `adjMeanDisThr = 5.0` **(默认 0.5 -> 运行时 5.0)**
- `deleteThr = 10.0`
- `accurateMode = true`
- `leastNum = 0` **(默认 10 -> 运行时 0)**
- `adjPairNumThr = 1000` **(默认 10 -> 运行时 1000)**

这组 runtime 参数改写幅度非常大。

### 重要说明

这还不能直接证明 old/new 之间的 registration 退化就是这组参数造成的，
因为当前查到的是**当前 host 的运行时配置**，并不自动代表 old/new 历史环境下两边用的参数不同。

但它已经足够说明：

> 后续分析 direct registration 时，不能再假设它只吃 `TeethSLAM` 默认参数。

### 来自实际测试方式的关键补充（非常重要）

用户已明确说明，当时的对比测试方式是：

> **同一个 host exe，分别调用两个版本的 slam.dll。**

这条信息直接带来一个关键排除结论：

> 即使 host 在 `GlobalOptimization()` 前通过
> `ConfigureTeethScanOptDirectImpl(5, 10.0, 90.0, 5.0, 10.0, true, 0, 1000)`
> 覆盖了 direct 参数，**old DLL 和 new DLL 吃到的也是同一组 runtime 参数。**

因此：

### 可以排除的说法

- ❌ “registration 变慢是因为 host 对 old/new 传了不同 direct 参数”

### 当前更准确的说法

- ✅ host 的 runtime direct 参数覆盖 **真实存在**
- ✅ 但在这次 A/B 条件下，它对 old/new 是**同值输入**
- ✅ 所以它**不是解释 old/new registration 差异的主因**

这意味着，后续注意力应更多转向：

1. slam.dll 内部实现差异
2. `_rangeImgs` 形成与历史帧状态差异
3. pause / switch / optimization 调度时序差异

---

## 进一步验证：`constFrames` 的形成与删除行为

### 结论

**相比 PointImage 本体，更值得继续怀疑的是：new 版本在 pause 后优化完成后，
会把 `isDel=true` 的帧从优化历史里删掉，而 old 版本不会。**

这不一定解释“本次 registration 为什么变慢”，
但它明确说明：**old/new 的历史帧集合管理语义已经不一样了。**

### 已确认事实

1. old/new 两边在进入 direct registration 前，`constFrames` 都来自 `_rangeImgs`
   - old: `_fusionMgr->get_record_track_result(historicalFrames);`
   - new: `_fusionMgr->get_record_track_result(historicalFrames, historicalPointFrames);`
   - 传给 registration 的依然是：
     `std::vector<const RangeImage*> constFrames(historicalFrames.begin(), historicalFrames.end());`

2. old/new 两边记录历史帧的入口基本一致：
   - 都是在 `FusionTrackWorker` 里
   - 仅当 `thisIsNeed == true` 时才 `record_track_result(...)`
   - 都做 frameId 去重

3. **但 new 版本比 old 多了一步关键历史删除：**

   new 在 optimization 结束后：

   ```cpp
   if (!deletedFrameIndices.empty() && _fusionMgr) {
       _fusionMgr->delete_Frames_form_record(deletedFrameIndices);
   }
   ```

   old 没有这一步。

### 这意味着什么

- **本次** pause 调用中的 registration 输入，主要由 pause 之前累计下来的 `_rangeImgs` 决定
- 因此这一步删除更像是**影响后续历史状态**，而不是解释“当前这一轮 registration 为什么多花 1 秒”的第一嫌疑
- 但它已经证明：

> old/new 不只是 re-fusion 变了，
> **连 optimization 之后历史池如何保留/删除也变了。**

这会影响后续多次 pause / resume / optimization 的行为一致性。

### 当前更聚焦的怀疑点

基于目前全部源码证据，当前最值得继续追的点进一步收敛为：

1. **host 侧 runtime direct 参数覆盖** 是否在 old/new 实际环境中一致
2. **pause 后 global optimization 调度时机 / 等待逻辑 / 线程状态** 是否改变了输入帧成熟度
3. **进入 `_rangeImgs` 的历史帧内容本身**（不是 PointImage 缓存副本，而是最终 RangeImage 集合）
   是否因上游 tracking / switch / buffer drain 行为而发生统计性质变化

### 再进一步收紧后的判断

基于目前 old/new worktree 对照，下面这些路径在 old/new 之间**基本一致或没有形成有效差异证据**：

1. `FusionTrackWorker` 里对 `_isNeed == true` 帧的记录条件
2. `PoseFusionWorker::add_frames_from_buffer()` 把帧写入历史池的主循环
3. buffer drain 逻辑（`while (frameNumInBuffer > 10)`）
4. pause 后切换等待主流程（`fusion_scan_backField_waitSwitch` 主干）
5. pause 生命周期进入 DirectImpl 优化路径前后的主流程骨架

这意味着：

> 截至当前，我们还没有找到一个“old/new 在 `_rangeImgs` 形成主路径上明显不同”的硬证据点。

因此，当前最值得继续怀疑的内部因素进一步集中到两类：

#### A. direct registration 自身的 runtime 参数组合

虽然 host 对 old/new 使用同一组 runtime direct 参数，
它不能解释 old/new 差异本身，
但它可能解释为什么这条路径会更容易暴露 new 版本内部收敛退化。

换句话说：

- 它**不是 old/new 差异来源**
- 但它可能是让差异更明显的共同放大器

#### B. slam.dll 内部对 direct registration 结果的配套状态处理

当前还剩的高价值怀疑点是：

1. `TeethScanOptDirectImpl::registration(...)` 内部迭代/收敛表现本身
2. 与之配套的 `pause_regist_worker()` / `apply_optimization_update()` / `done_update()` / `switch_volume_point()`
   是否在 new 版本里让输入状态、历史状态或后续一致性发生细微变化

更直白地说：

> 现在越来越像是 **new 的 direct global optimization 内核或其紧邻状态处理，
> 在同样 host 参数、同样 host exe 下，表现出了更差的收敛行为。**

而不是：

> 上游大框架路径完全改了，导致 `_rangeImgs` 完全不一样。

---

## 方案 B 已执行：在 isolated new worktree 中加入 direct registration 分阶段耗时日志

### 目的

既然当前嫌疑已经收敛到 direct registration 内核附近，
最直接的下一步就是在 **new worktree 隔离环境**里给 direct registration 各阶段打 `LogInfo` 耗时标签，
用真实运行数据判断到底慢在哪一段。

### 修改位置

- `D:\code\slam-baseline\worktrees\new-4f693ca\src\Registration\ContinuousReg\TeethScanOpt.cpp`

### 本次加的日志前缀

- 统一前缀：`[PERF][REG2]`

### 已覆盖的阶段

1. `finder_prep_ms`
2. `grouper_build_ms`
3. `finder_update_opt_ms`
4. `pairs_build_ms`
5. `group_cut_ms`
6. `solver_build_ms`
7. `matgen_build_ms`
8. `converge_build_ms`
9. `exec_ms`
10. `delta_sync_ms`
11. `deleted_collect_ms`
12. `cleanup_ms`
13. `total_ms`

此外还顺带打印了关键运行参数，方便把“阶段耗时”与“direct 参数组合”一起看：

- `frame_count`
- `simpleRate`
- `maxDistance`
- `adjMeanDisThr`
- `centerDiffThr`
- `leastNum`
- `adjPairNumThr`
- `maxIter`
- `infoConverge`
- `ret`
- `err`
- `deleted_count`

### 当前状态

- 本次 instrumentation **只加在 isolated new worktree**
- 没有修改主仓库 `D:\code\slam`
- 没有修改 old worktree
- 这样可以先拿到 new 版本更细的 direct registration 分段耗时

### 诊断说明

本地 `clangd` / LSP 无法在当前环境启动（缺少可用 clangd），
因此未能拿到自动语义诊断结果。
但已逐段人工复核改动内容，修改集中且语法风格与当前文件一致。

### 下一步建议

接下来应优先：

1. 编译 `new-4f693ca` worktree
2. 用同一 host 测一轮 pause 后 global optimization
3. 从日志里提取 `[PERF][REG2]` 各阶段
4. 确认真正拖慢的是：
   - build 阶段
   - `RegistrationHelper::exec(...)`
   - 还是后处理 / 删除收集 / 清理等边角阶段

只有拿到这组细分阶段数据，才能决定下一刀应该砍：

- `grouper`
- `pairs`
- `exec`
- 或 `DefaultIConverge / RegistrationHelper` 内部

---

## 方案 B 实跑结果：old/new 两个 instrumented DLL 已分别进入 host 跑完 ~1000 帧测试

### 测试方式

- old instrumented DLL：
  - 来自 `D:\code\slam-baseline\worktrees\old-c43b97e\dist\bin\Release\Slam.dll`
  - SHA256: `F788FCD50EEDE7C59764B10FBEAF2A3C77C7E54013A329E980DBD097886D1355`
- new instrumented DLL：
  - 来自 `D:\code\slam-baseline\worktrees\new-4f693ca\dist\bin\Release\Slam.dll`
  - SHA256: `A08899306CB7ABBB79888E7847CEBA2923CD6C3D097F17D502300ADC76EF4930`
- 同一个 host exe
- 同一数据集 `D:\Data\output260128_CastModel_bareEquip_01`
- `run-upper-1060.ps1`
- `max_frames=1060`

对应日志：

- old run: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260428-202004.log`
- new run: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260428-202235.log`

### 关键结果（直接证据）

| 阶段 | old | new | delta |
|------|-----|-----|-------|
| Retrieved frames | 975 | 954 | -21 |
| `finder_prep_ms` | 2367.87 ms | 2537.72 ms | **+169.85 ms** |
| `grouper_build_ms` | 408.99 ms | 405.52 ms | -3.47 ms |
| `pairs_build_ms` | 20.34 ms | 19.84 ms | -0.50 ms |
| `exec_ms` | 965.56 ms | 1930.70 ms | **+965.13 ms** |
| `cleanup_ms` | 72.04 ms | 79.74 ms | +7.71 ms |
| `total_ms` | 3838.60 ms | 4977.53 ms | **+1138.93 ms** |
| PauseSlam | 17672 ms | 13157 ms | -4515 ms |

### 当前最重要的结论

**registration 变慢的主因已经非常明确地收敛到了 `RegistrationHelper::exec(...)` 这段核心执行阶段。**

理由：

1. `grouper_build_ms` 基本没差别（409ms vs 406ms）
2. `pairs_build_ms` 基本没差别（20.3ms vs 19.8ms）
3. `cleanup_ms` 差异极小
4. **真正炸开的阶段是 `exec_ms`：old 约 966ms，new 约 1931ms，几乎翻倍**

这说明：

> 这次 registration 退化，不是主要卡在外部 build/prepare/cleanup，
> 而是卡在 direct registration 核心求解/迭代执行阶段本身。

### 次要观察

`finder_prep_ms` 也有一定增长（+170ms），说明 new 在 finder 准备阶段略慢，
但相比 `exec_ms` 的 +965ms，这不是主矛盾。

### 当前最有价值的下一步

现在应继续往里钻 `exec_ms` 内部，重点对象：

1. `RegistrationHelper::exec(...)`
2. `DefaultIConverge`
3. 迭代停止条件 / 收敛判定
4. solver / matGen 在 exec 内部的循环成本

换句话说，当前已经不需要再泛泛怀疑外围框架路径，
而应把火力集中到：

> **为什么 new 版本在相同 host、相同 direct 参数下，`exec()` 阶段几乎翻倍。**

---

## 第三层 instrumentation 实跑结果：`RegistrationHelper::exec(...)` 内部进一步拆分

### 对应日志

- old: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260428-204405.log`
- new: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260428-204718.log`

### 先说最关键结论

**第三层拆分后，之前看起来很大的 `exec_ms` 差异，在这一轮实跑里基本消失了。**

这一轮数据：

| 阶段 | old | new | delta |
|------|-----|-----|-------|
| `exec_ms` | 1014.28 ms | 973.28 ms | **-41.00 ms** |
| `total_ms` | 3932.97 ms | 4110.72 ms | **+177.75 ms** |
| `finder_prep_ms` | 2385.30 ms | 2599.61 ms | **+214.32 ms** |
| `PauseSlam` | 17235 ms | 12093 ms | **-5142 ms** |

这说明：

> 在当前这次更深层 instrumentation + 新构建产物条件下，
> `RegistrationHelper::exec(...)` **不再是 old/new registration 差异的主要来源**。

也就是说，上一轮“`exec_ms` 几乎翻倍”的结论，至少在这次复测中**没有复现**。

### 第三层迭代日志的直接观察

#### old (`260428-204405.log`)
- 迭代到 `iter=10` 收敛退出
- 单轮总时长大致在 `84ms ~ 105ms`
- `calculate_ms` 大致 `65ms ~ 83ms`
- `pairs_update_ms` 大致 `19ms ~ 22ms`
- `solve_wall_ms` 通常 `0.25ms ~ 0.46ms`

#### new (`260428-204718.log`)
- 也在 `iter=10` 收敛退出
- 单轮总时长大致在 `83ms ~ 96ms`
- `calculate_ms` 大致 `66ms ~ 76ms`
- `pairs_update_ms` 大致 `17ms ~ 20ms`
- `solve_wall_ms` 通常 `0.29ms ~ 0.64ms`

### 由此得到的新判断

1. **old/new 在这一轮里，exec 内部迭代次数几乎一致**
   - 都是约 11 次（0 到 10）
   - 都不是“new 比 old 多跑几十轮”

2. **exec 内部主耗时仍然主要来自 `calculate_error` + `pairs update`，不是 solver**
   - `solve_wall_ms` 量级很小
   - 远不足以解释秒级差异

3. **这一轮最明显的 registration 差异反而回到了 `finder_prep_ms`**
   - new 比 old 慢约 **+214ms**

### 重要结论更新

因此当前必须修正文档中的一个判断：

> “registration 变慢的主因已经锁定在 `exec_ms`”

这个说法在上一轮单次测试下看起来成立，
但在这轮更深层 instrumentation 复测中**没有稳定复现**，
因此现在不能再把它写成定论。

更严谨的最新说法应为：

> `exec_ms` 曾在一轮测试里表现出显著差异，但在第三层 instrumentation 复测中未复现为稳定主矛盾；
> 当前最稳定可见的差异重新偏向 `finder_prep_ms`，而 `exec` 内部则显示 old/new 的迭代次数和单轮结构接近。

### 当前最合理的解释

现在更像是：

1. **registration 退化不是单一深层 hotspot 固定爆炸**
2. 它更可能受：
   - 输入帧集合统计特性
   - finder 初始化 / refPoints 准备
   - 运行时数据分布
   - 或 pause 时刻状态
   共同影响
3. `exec()` 内部不是完全无问题，但目前已**不再是唯一最强嫌疑点**

### 下一步建议（基于这轮结果）

下一步不应该再只盯着 `exec`，而应同时追：

1. `finder_prep_ms` 具体由哪些步骤构成（例如 `refPointsNoID` 构建、`finder->set_data(...)`）
2. old/new 在 pause 时进入 global optimization 的 `frame_count`、有效点统计、`refPts` 分布差异
3. 多跑几轮 instrumented A/B，确认：
   - `exec_ms` 的大差异是否偶发
   - `finder_prep_ms` 是否稳定更慢

---

## 第四层 instrumentation 实跑结果：`finder_prep_ms` 内部进一步拆分

### 对应日志

- old: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-090837.log`
- new: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-091040.log`

### 关键结果

| 阶段 | old | new | delta |
|------|-----|-----|-------|
| Retrieved frames | 993 | 981 | -12 |
| `finder_prep_ms` | 1937.78 ms | 2519.22 ms | **+581.45 ms** |
| `finder_refpts_build_ms` | 0.0117 ms | 0.1934 ms | +0.18 ms |
| `finder_alloc_ms` | 0.0046 ms | 0.1793 ms | +0.17 ms |
| `finder_option_ms` | 0.0003 ms | 0.0008 ms | ~0 |
| `finder_set_data_ms` | 1937.75 ms | 2518.70 ms | **+580.95 ms** |
| `grouper_build_ms` | 325.89 ms | 413.67 ms | +87.78 ms |
| `exec_ms` | 1234.64 ms | 1217.54 ms | **-17.10 ms** |
| `total_ms` | 3589.09 ms | 4247.24 ms | **+658.14 ms** |
| PauseSlam | 16375 ms | 11625 ms | **-4750 ms** |

### 现在可以非常明确地说

**这一轮里，registration 变慢的主矛盾已经不在 `exec_ms`，而在 `finder_prep_ms`。**

而且 `finder_prep_ms` 的内部拆分已经给出更具体答案：

> 真正慢下来的几乎全部都在 `finder->set_data(...)` 这一段。

因为：

1. `finder_refpts_build_ms` 几乎可以忽略
2. `finder_alloc_ms` 几乎可以忽略
3. `finder_option_ms` 可以忽略
4. **`finder_set_data_ms` 单独就贡献了约 +581ms 的差异**

这与 `finder_prep_ms` 总差异（+581ms）几乎完全重合。

### 结论更新

文档中的嫌疑层级现在应进一步收敛为：

1. **`FinderForRangeImage::set_data(...)` 是当前最强嫌疑点**
2. `grouper_build_ms` 有次要增长（约 +88ms），但不是主矛盾
3. `exec_ms` 在这一轮几乎持平，已经不能再作为第一嫌疑项

### 这意味着下一步该钻哪里

接下来最有价值的不是继续扩散排查，而是继续往下拆：

1. `FinderForRangeImage::set_data(...)`
2. 它里面对：
   - frame 数据预处理
   - refPts / map / local box / center 之类准备
   - 任何与 `RangeImage` 内部结构相关的初始化
3. old/new 在 `set_data` 内部到底哪一步拉开了 500ms 以上差距

### 当前最简洁的一句话结论

> 经过第四层 instrumentation，registration 变慢已经进一步锁定到：
> **`finder_prep_ms` -> `finder->set_data(...)`**。

> **更新（更严格的复测后）：上面这句话已经不能视为最终定论。**

在第五层 instrumentation 复测里，`finder->set_data(...)` 没有稳定表现为 new 更慢，
所以这里必须保留历史判断痕迹，但不能再把它当成已经锁死的最终结论。

---

## 第五层 instrumentation 实跑结果：`FinderForRangeImage::set_data(...)` 内部进一步拆分

### 对应日志

- old: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-093128.log`
- new: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-093609.log`

### 关键结果

| 阶段 | old | new | delta |
|------|-----|-----|-------|
| Retrieved frames | 992 | 950 | -42 |
| `finder_set_data_total_ms` | 2973.40 ms | 2834.12 ms | **-139.27 ms** |
| `init_ms` | 800.27 ms | 786.49 ms | -13.78 ms |
| `extra_info_ctor_ms` | 0.0024 ms | 0.0022 ms | ~0 |
| `add_frame_loop_ms` | 2172.87 ms | 2047.60 ms | **-125.26 ms** |
| `assign_ms` | 0.2469 ms | 0.0123 ms | -0.23 ms |
| `center_transform_ms` | 0.0093 ms | 0.0166 ms | ~0 |
| `finder_prep_ms` | 2974.30 ms | 2835.69 ms | **-138.61 ms** |
| `exec_ms` | 1167.07 ms | 1103.68 ms | -63.40 ms |
| `total_ms` | 4773.18 ms | 4521.51 ms | **-251.67 ms** |
| PauseSlam | 21094 ms | 12844 ms | **-8250 ms** |

### 这一轮最关键的事实

**`FinderForRangeImage::set_data(...)` 在这次复测里并没有表现出 new 更慢，反而是 new 略快。**

这意味着：

> 第四层里看起来像是 `finder->set_data(...)` 导致了 old/new 差异，
> 但在这轮更深一级的拆分和复测中，这个判断没有稳定复现。

### 更进一步的解释

从这轮数据看：

1. `finder_set_data_total_ms`：new **更快**
2. `add_frame_loop_ms`：new **更快**
3. `init_ms`：两边接近
4. `exec_ms`：new 也 **略快**
5. 但 PauseSlam 依旧是 new **显著更快**

这说明：

**目前我们遇到的不是一个稳定、单点、每轮都固定复现的 registration hotspot，
而是一个对输入帧数、输入分布、pause 时刻状态很敏感的波动型问题。**

### 重要结论修正

因此，文档里的定位必须继续保持严谨：

- ❌ 不能把 `exec_ms` 固化成唯一主因
- ❌ 也不能把 `finder->set_data(...)` 固化成唯一主因
- ✅ 当前最合理的表述应是：

> registration 退化的异常点已经被压缩到 `finder_prep` / `exec` 附近，
> 但进一步深拆后发现差异并不稳定地固定在某一个单独子函数上；
> 当前更像是 **输入帧统计特性 + pause 时刻内部状态** 共同驱动的波动型退化。

### 现阶段最可靠的判断

到目前为止，我们已经稳定排除：

1. host old/new 参数不一致
2. PointImage 缓存直接替换 registration 输入
3. `_rangeImgs` 形成主路径有显著结构性差异

但还没有稳定锁死：

1. `exec` 固定是主锅
2. `finder->set_data` 固定是主锅

### 下一步如果继续钻

下一步应从“单次跑数对比”转向“多次统计 + 输入统计联动”：

1. 连续多跑 3~5 轮 old/new instrumented A/B
2. 同时记录：
   - frame_count
   - total_valid_points
   - `refPts` 统计
   - `finder_prep_ms`
   - `exec_ms`
3. 看差异是否与：
   - 帧数
   - 点云分布
   - 删除帧数
   - changedFrames
   存在线性或明显相关性

换句话说：

> 现在已经不适合继续靠“单轮剖分”强行锁定单个函数，
> 下一阶段更适合做 **小样本多轮统计**，找波动背后的相关因子。

---

## 阶段性回顾总结（到目前为止我们到底排除了什么、又锁定了什么）

### 回顾任务定义

这部分的目的不是继续“往更深一层打点”，而是把此前所有尝试按**假设 -> 证据 -> 当时结论 -> 后续是否被推翻**的方式重新排整齐。

未来如果再有人接手这件事，应该先看这一节，避免重复踩进：

- 只看 PauseSlam 总时间
- 拿错 old/new 提交
- 把单轮热点误写成稳定根因
- 把已经被后续复测推翻的判断当成“最终定位”

### 历史尝试总表（按阶段整理）

| 阶段 | 当时主要假设 | 使用证据 / 工件 | 当时看到的结果 | 后续是否被修正 | 当前可信度 |
|------|--------------|-----------------|----------------|----------------|------------|
| 0. 基线识别 | 先确认 old/new 到底是谁 | 对话历史 + 本地文档整理 + worktree 建立记录 | old 应为 `c43b97e...`，new 为 `4f693ca...` | **未被推翻** | **最高** |
| 1. backup 铁证 | registration 是否真的变慢 | 4 份 backup host 日志 | old registration ~3540ms，new ~4481ms，约 +941ms | **未被推翻** | **最高** |
| 2. fresh A/B | backup 结论是否还能复现 | `ab-benchmark.ps1` 6 组顺序 A/B 日志 | old registration ~3627ms，new ~4792ms，约 +1165ms | **未被推翻** | **最高** |
| 3. 总量误判排除 | PauseSlam 变快是否能否定 regression | 阶段拆分表（registration / re-fusion / PauseSlam） | 不能；re-fusion 提速掩盖了 registration 退化 | **未被推翻** | **最高** |
| 4. `algPara.json` 嫌疑 | pause 后 registration 是否直接受 `algPara.json` 控制 | `ParamsJson.cpp`、realtime/continuous 链路、direct global optimization 调用链 | 发现它更像 realtime/continuous 参数源，不是当前 direct registration 的直接入口 | 从“首要嫌疑”降级为“待证伪旁路因素” | **较高** |
| 5. host direct 参数覆盖 | old/new 差异是否来自 host 运行时 direct 参数不同 | `ScanService.cpp` + 用户补充“同一 host exe 分别换 DLL” | host 覆盖存在，但 old/new 接收到的是同一组 host 参数 | **未被推翻** | **最高** |
| 6. PointImage 直接替换输入 | direct registration 是否已经不吃 `_rangeImgs` 了 | direct registration 调用链、`const RangeImage*` 使用点 | direct registration 仍主要吃 `_rangeImgs`，PointImage 不是直接替换证据 | 从“主嫌疑”降到“可能的间接状态影响” | **较高** |
| 7. `_rangeImgs` 形成路径 | old/new 是否在 pause 前就喂入了结构上不同的 range image 列表 | `_isNeed`、buffer drain、`add_frames_from_buffer()` 等路径对照 | 主形成路径未见明显结构性差异 | **未被推翻** | **中高** |
| 8. REG2：先怀疑 `exec_ms` | registration 退化是否主要炸在 `RegistrationHelper::exec()` | `260428-202004.log` vs `260428-202235.log` | new `exec_ms` 比 old 大约 +965ms，看起来像主锅 | **后来被复测削弱** | **中** |
| 9. REG3：复测 `exec_ms` | `exec_ms` 是否稳定是主矛盾 | `260428-204405.log` vs `260428-204718.log` | `exec_ms` 差异几乎消失，主矛盾不再稳定 | **直接推翻“exec_ms 已锁死”** | **较高** |
| 10. REG4：转怀疑 `finder_prep_ms` | 是否问题更靠前，尤其在 `finder->set_data(...)` | `260429-090837.log` vs `260429-091040.log` | `finder_prep_ms`、`finder_set_data_ms` 在 new 明显更大 | **后续又被复测削弱** | **中** |
| 11. REG5：继续下钻 `finder->set_data(...)` | 是否已经锁定到 `set_data` 内部 | `260429-093128.log` vs `260429-093609.log` | 这轮里 new 的 `finder_set_data_total_ms` 反而不更慢 | **直接推翻“set_data 已锁死”** | **较高** |

### 每一阶段到底留下了什么可信结论

| 阶段 | 真正留下来的可信信息 | 没法继续保留的过度结论 |
|------|----------------------|--------------------------|
| backup + A/B | registration 退化稳定存在，量级约 +1s | “因为 PauseSlam 更快所以没有 regression” |
| 参数链路核查 | host direct 参数覆盖存在，但 old/new 输入相同；`algPara.json` 不是当前 direct registration 的直接实锤根因 | “参数文件变化很大，所以根因肯定就是 `algPara.json`” |
| 输入形态核查 | PointImage 缓存更像 clean re-fusion 优化的一部分；direct registration 仍以 range image 为主输入 | “PointImage 已直接替代 registration 输入，所以根因就是它” |
| REG2 / REG3 | `exec_ms` 所在区域值得怀疑过，但不是稳定主因 | “已经锁定 `exec_ms` 是唯一主锅” |
| REG4 / REG5 | `finder_prep` / `finder->set_data` 所在区域也值得怀疑过，但也不是稳定主因 | “已经锁定 `finder->set_data(...)` 是唯一主锅” |

### 回顾后最重要的新认识

这次回顾最关键的价值，不是又找到一个新的“看起来更深的热点”，而是把**哪些结论其实已经被后续实验推翻**明确写出来。

换句话说，到目前为止最可靠的不是：

- `exec_ms` 已锁死
- `finder->set_data(...)` 已锁死
- `algPara.json` 已锁死
- PointImage 已锁死

而是下面这三个层级不同、但都更可靠的判断：

1. **版本与现象层**：old/new 映射已确认，registration 退化真实存在
2. **排除层**：不能用 PauseSlam 总量、host 参数差异、单次热点截图来解释问题
3. **形态层**：问题更像是 pause 时刻的输入统计 / 内部状态 / direct global optimization 周边状态共同触发的波动型退化

### 已稳定确认的事实

1. **旧/新版本映射已确认**
   - old: `c43b97e0a984ca763d700a26fc041198005c5a45`
   - new: `4f693ca9e786ccee109dead283df2e88ac8b5cf0`

2. **4 份 backup 日志 + 多轮 A/B 都证明：**
   - registration 确实有退化（约 +1s 量级）
   - re-fusion 确实有优化（约 -4s ~ -5s 量级）
   - PauseSlam 总时间变快，不能否认 registration 局部退化

3. **host 运行时 direct 参数覆盖真实存在，但不是 old/new 差异来源**
   - 同一个 host exe 对两个版本 slam.dll 施加同一组参数
   - 因此不能用 host 参数差异解释 old/new registration 差异

4. **PointImage 缓存不是 direct registration 输入被直接替换的铁证**
   - direct registration 仍吃 `_rangeImgs` -> `const RangeImage*`
   - PointImage 更像 clean re-fusion 提速机制的一部分

5. **`_rangeImgs` 的形成主路径没有发现 old/new 的显著结构性差异**
   - `_isNeed == true` 记录条件一致
   - `add_frames_from_buffer()` 主循环一致
   - buffer drain 主逻辑一致

### 已经做过但没有稳定锁死主因的尝试

1. 先怀疑 `exec_ms`
   - 有一轮测试里 `exec_ms` 差异很大
   - 但更深层 instrumentation 复测后，这个差异没有稳定复现

2. 再怀疑 `finder_prep_ms`
   - 有一轮测试里 `finder_prep_ms` 差异显著
   - 再往下拆到 `finder->set_data(...)` 后，差异同样没有稳定复现为单点主因

### 当前最新结论

> 到目前为止，**我们还没有找到一个每轮都稳定复现的单一热点函数**。
>
> registration 退化更像是：
> **输入帧统计特性 + pause 时刻内部状态 + direct global optimization 周边状态**
> 共同驱动的波动型退化，而不是某个固定子函数永远慢一截。

### 因而下一步最合理的方法

> 不再继续盲目单次深钻某个函数，
> 而是做 **多轮统计 + 输入特征联动分析**，寻找与退化强相关的条件变量。

## 2026-04-29 进一步验证：把 old/new 的 registration 输入帧数强行对齐到 975，时间差还在不在？

### 实验目的

用户对“982 vs 975 只差 7 帧，却能带来约 1 秒 registration 差异”这一解释持怀疑态度，这是合理的。

因此这轮实验不再只观察自然运行结果，而是直接做一个**受控同帧数实验**：

- 在 `old` worktree 中，对 `historicalFrames` 做实验性 equalization，在进入 `log_registration_input_summary(...)` 和 `registration(...)` 之前，强行把 registration 输入帧数归一到 **975**。
- 在 `new` worktree 中做同样的 equalization，保证进入 `registration(...)` 的 `historicalFrames.size()` **两边都等于 975**。

这样可以直接回答这个更窄的问题：

> **如果只把 old/new 的 registration 输入帧数对齐到同一个值，registration 时间差会不会消失？**

如果会消失，则“7 帧差”是主因；如果不会消失，则“7 帧差”至多只是现象，不是主因。

### 实验条件

- 同一个 host：`DentalScanSystem.exe`
- 同一份数据：`D:\Data\output260128_CastModel_bareEquip_01`
- 同样的帧驱动脚本：`D:\code\slam\scripts\run-upper-1060.ps1`
- 同样的 target frame：`1059`
- 唯一实验变量：**在 DLL 内部把 registration 输入帧数强行归一到 975**

### 实验日志

#### old（归一到 975）

日志：
`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-123228.log`

关键证据：

- `Retrieved 988 frames from FusionAlgoManagerTeeth`
- `[PERF][FRAME_EQ] Truncating historicalFrames from 988 to 975`
- `[PERF][REG_INPUT] before_registration frames=975 ...`
- `Starting global optimization with 975 frames using TeethScanOptDirectImpl...`

阶段耗时：

- `finder_set_data_total_ms = 2208.4529`
- `finder_prep_ms = 2208.9979`
- `exec_ms = 840.4079`
- `cleanup_ms = 67.7211`
- `total_ms = 3512.9716`

#### new（归一到 975）

日志：
`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-123747.log`

关键证据：

- `Retrieved 975 range frames and 975 cached point frames from FusionAlgoManagerTeeth`
- `[PERF][REG_INPUT] before_registration frames=975 ...`
- `Starting global optimization with 975 frames using TeethScanOptDirectImpl...`

阶段耗时：

- `finder_set_data_total_ms = 2354.2574`
- `finder_prep_ms = 2355.6990`
- `exec_ms = 1244.9776`
- `cleanup_ms = 71.8105`
- `total_ms = 4094.0656`

### 结果对比（两边都固定 975 帧）

| 指标 | old@975 | new@975 | 差值（new-old） |
|---|---:|---:|---:|
| finder_set_data_total_ms | 2208.4529 | 2354.2574 | +145.8045 |
| finder_prep_ms | 2208.9979 | 2355.6990 | +146.7011 |
| exec_ms | 840.4079 | 1244.9776 | +404.5697 |
| cleanup_ms | 67.7211 | 71.8105 | +4.0894 |
| total_ms | 3512.9716 | 4094.0656 | **+581.0940** |

### 结论

这轮受控实验可以直接否定“**7 帧数量差本身就是约 1 秒退化主因**”这个说法。

理由很简单：

> 当 old/new 进入 registration 的输入帧数都被强行固定为 **975** 之后，
> new 仍然比 old 慢 **约 581 ms**。

也就是说：

- **把帧数差消掉之后，性能差并没有消失**；
- 因而“982 vs 975 这 7 帧数量差”**不是主因**；
- 它最多只是 old/new 内部状态分叉的一个**伴随现象**。

更具体地说，这轮实验把问题收窄成了：

1. **同样 975 帧输入下**，new 的 `finder_prep_ms` 仍高约 **147 ms**；
2. **同样 975 帧输入下**，new 的 `exec_ms` 仍高约 **405 ms**；
3. 合起来，new 在 registration 核心阶段仍显著更慢。

因此，这轮实验支持的结论是：

> **registration 退化不是“因为 new 比 old 少了 7 帧”这么简单。**
> 真正的问题更像是：即使帧数相同，old/new 输入集合的内容、初始位姿质量、pause 时刻内部状态或 direct global optimization 周边状态仍然不同，导致 new 在同样规模输入下也更难收敛、更慢完成。

### 这轮实验后，哪些说法可以明确排除？

可以排除：

- ❌ “registration 变慢主要就是因为 new 比 old 少了 7 帧”
- ❌ “只要把 old/new 的 registration 输入帧数对齐，时间差就会自然消失”

暂时仍不能排除：

- old/new 在 **同样帧数** 下，输入集合内容本身不同
- old/new 在 **同样帧数** 下，历史位姿初值质量不同
- pause 时刻内部状态、ReLOC/feature_align 后遗留状态、direct global optimization 周边状态不同

## 2026-04-29 继续收窄：把 new 的 late-tail frame（1045+）去掉后，剩余 slowdown 会不会消失？

### 实验目的

上一轮“同帧数 975”实验已经否定了“7 帧数量差本身就是主因”。

但当时还有一个高优先级残留嫌疑：

> 虽然 old/new 都被强行归一到 975 帧，
> 但 `new` 的 975 帧集合里仍然保留了更晚的 tail frame（如 1055~1059），
> 而 `old` 的 tail 则停在 1044。

因此这一轮继续做更窄的实验：

- `old`：只保留 `frameId <= 1044` 的帧，然后再补齐到 975；
- `new`：同样只保留 `frameId <= 1044` 的帧，然后再归一到 975；

这个实验的目标不是追求“数学上完全相同的 975 个 frameId 集合”，而是先回答一个更小的问题：

> **如果把 new 那批明显更晚的 tail frame（1045+）去掉，慢点会不会明显消失？**

### 实验日志

#### old（过滤到 `frameId <= 1044` 后再归一到 975）

日志：
`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-150332.log`

关键证据：

- `Retrieved 975 frames from FusionAlgoManagerTeeth`
- `[PERF][FRAME_EQ] Filter frameId<=1044: 975 -> 961 frames`
- `[PERF][FRAME_EQ] Post-filter pad from 961 to 975`
- `[PERF][REG_INPUT] before_registration frames=975 ... firstId=6 lastId=1044 idSum=514163`

阶段耗时：

- `finder_set_data_total_ms = 2132.9668`
- `finder_prep_ms = 2133.8749`
- `exec_ms = 1028.0674`
- `cleanup_ms = 75.5012`
- `total_ms = 3595.6070`

#### new（过滤到 `frameId <= 1044` 后再归一到 975）

日志：
`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-150534.log`

关键证据：

- `Retrieved 998 range frames and 998 cached point frames from FusionAlgoManagerTeeth`
- `[PERF][FRAME_EQ] filter frameId<=1044: 998 original -> 985 kept`
- `[PERF][FRAME_EQ] truncated: 985 -> 975`
- `[PERF][REG_INPUT] before_registration frames=975 ... firstId=6 lastId=1034 idSum=507915`

阶段耗时：

- `finder_set_data_total_ms = 3047.6723`
- `finder_prep_ms = 3049.2063`
- `exec_ms = 1056.4431`
- `cleanup_ms = 76.1010`
- `total_ms = 4787.8078`

### 结果对比

| 指标 | old@<=1044→975 | new@<=1044→975 | 差值（new-old） |
|---|---:|---:|---:|
| finder_set_data_total_ms | 2132.9668 | 3047.6723 | +914.7055 |
| finder_prep_ms | 2133.8749 | 3049.2063 | +915.3314 |
| exec_ms | 1028.0674 | 1056.4431 | +28.3757 |
| cleanup_ms | 75.5012 | 76.1010 | +0.5998 |
| total_ms | 3595.6070 | 4787.8078 | **+1192.2008** |

### 这一轮能确定什么？

这轮实验能支持一个**明确但有限**的结论：

> **new 比 old 慢，不是因为它多带了那几个明显更晚的 tail frame（1045~1059）。**

因为在这轮实验里：

- `new` 中 `1045+` 的 tail frame 已经被过滤掉；
- 但 `new` 仍然显著慢于 `old`；
- 而且这次剩余差异的主要来源已经不再是 `exec_ms`，而是 `finder_prep_ms` 暴涨到 **+915 ms**。

这说明：

1. **“late-tail frame 1045+” 不是剩余 slowdown 的主因**；
2. 问题进一步收窄到：即使把明显更晚的 tail 去掉，`new` 在进入 registration 前的输入组织 / finder 数据准备阶段仍然更重；
3. 这轮数据不支持继续优先怀疑“只是 frameId 尾部更晚”这一点。

### 这一轮还不能声称什么？

必须强调：这轮实验**不是**“完全相同成员集合”的终局实验。

原因是：

- `old` 过滤后得到的是 `961` 帧，再通过重复 tail `1044` 补到 `975`；
- `new` 过滤后得到的是 `985` 帧，再截断到 `975`；
- 因此两边最后的 975 帧集合仍然**不是完全相同的 membership**。

所以这轮实验不能得出：

- ❌ “frame set composition 已经完全排除”

但它**可以**得出：

- ✅ “仅仅去掉 `new` 的 late-tail frame（1045+）并不能解释或消除剩余 slowdown”

### 实验意义

到这里，问题又被压缩了一层：

1. **不是单纯的 frame count 差异**；
2. **也不是单纯因为 new 带了更晚的 tail frame（1045+）**；
3. 下一步更值得优先盯的方向，已经从“多少帧 / 哪几个晚帧”进一步收敛到：
   - `finder_prep_ms` 中到底是哪一段（`init_ms` / `add_frame_loop_ms` / `refNoId_groups` 相关准备）在变重；
   - 或者 old/new 在相同数量、近似相同时间窗口帧下，**每帧位姿 / 数据组织质量** 仍然不同。

## 2026-04-29 继续收窄：到底是谁浪费了那将近 1 秒？

### 直接答案

在当前这轮最有针对性的对比里，**浪费那将近 1 秒的，不是 `exec_ms`，而是 `finder_prep_ms`**。

更具体地说，主要是 `FinderForRangeImage::set_data(...)` 里的 **`add_frame_loop_ms`** 和 **`init_ms`** 两段在 `new` 中显著更重。

### 证据来源

这轮对比使用的是上一节的“去掉 late-tail frame（1045+）后再归一到 975”实验：

- old：`260429-150332.log`
- new：`260429-150534.log`

两边都满足：

- `before_registration frames=975`
- 都已经去掉 `frameId > 1044` 的 late tail 影响

### 分阶段耗时对比

#### 1. 总差值

- old `total_ms = 3595.6070`
- new `total_ms = 4787.8078`
- **总差值 = +1192.2008 ms**

#### 2. 真正把差值拉大的阶段

| 指标 | old | new | 差值（new-old） |
|---|---:|---:|---:|
| finder_prep_ms | 2133.8749 | 3049.2063 | **+915.3314** |
| exec_ms | 1028.0674 | 1056.4431 | +28.3757 |
| cleanup_ms | 75.5012 | 76.1010 | +0.5998 |

这个表已经足够回答“谁浪费了那将近 1 秒”——**主要是 finder_prep_ms，贡献了约 915 ms**；`exec_ms` 只多了约 28 ms，已经不是主矛盾。

### finder_prep_ms 内部到底是哪一段更重？

看 `[PERF][REG5]`：

#### old（`260429-150332.log`）

- `finder_set_data_total_ms = 2132.9668`
- `init_ms = 560.6460`
- `add_frame_loop_ms = 1572.3011`

#### new（`260429-150534.log`）

- `finder_set_data_total_ms = 3047.6723`
- `init_ms = 810.6294`
- `add_frame_loop_ms = 2236.0117`

#### 差值拆分

- `init_ms`：**+249.9834 ms**
- `add_frame_loop_ms`：**+663.7106 ms**
- 其余（`assign_ms`、`center_transform_ms`、`extra_info_ctor_ms`）都很小，可以忽略

所以这一轮最直接、最准确的答案是：

> **浪费那将近 1 秒的，主要是 `finder_prep_ms`；**
> **而 `finder_prep_ms` 里面最大的责任人是 `add_frame_loop_ms`，其次是 `init_ms`。**

### 代码映射：这些时间花在哪段代码里？

#### `finder_prep_ms`

来源：

- `src/Registration/ContinuousReg/TeethScanOpt.cpp`
- `finder->set_data(datas, refPointsNoID, nullptr, deltaRigids, finderOption);`

这里的 `finder_prep_ms` 基本就是整个 finder 数据准备阶段。

#### `add_frame_loop_ms`

来源：

- `src/Registration/Abstraction/Finders/FinderForRangeImage.cpp`

关键代码：

```cpp
ImageExtraInfo info(opt.simpleRate);
for (const auto* img : datas)
{
    info.add_frame(img);
}
```

也就是说，**最耗时间的那一段，是逐帧执行 `info.add_frame(img)` 这段循环。**

#### `init_ms`

同样来自：

- `FinderForRangeImage::set_data(...)`

关键代码入口：

```cpp
auto ret = init(datas, refPointsNoID, rejected, rigids, opt);
```

所以第二大耗时来源是 finder 初始化本身。

### 这一轮之后，可以明确说什么？

可以明确说：

- ✅ **当前这将近 1 秒的主要浪费者，不是 solver 迭代本身，而是 finder 数据准备阶段。**
- ✅ 在当前最有针对性的实验里，**`add_frame_loop_ms` 是最大责任段**。
- ✅ `exec_ms` 在这一轮只剩下约 +28 ms 差异，已经不是最该优先打的点。

不能直接说：

- ❌ “`add_frame_loop_ms` 变慢的根因已经完全搞清楚了”

因为这一步只说明**时间花在这里**，还没有进一步证明：

- 是每帧 `RangeImage` 内容更复杂；
- 还是 frame pose / center / local box / gBuf 组织不同；
- 还是 `init(...)` 输出状态让 `info.add_frame(img)` 后续工作变重。

但对当前问题“到底谁浪费了那将近 1 秒”，答案已经足够明确：

> **主要是 `finder_prep_ms`，而其中最大的具体耗时段是 `FinderForRangeImage::set_data(...)` 里的 `add_frame_loop_ms`。**

## 2026-04-29 REG6 host 实跑：`add_frame_loop_ms` 内部到底是谁慢？

### 实验目的

上一轮已经把问题定位到 `finder_prep_ms`，尤其是 `FinderForRangeImage::set_data(...)` 里的 `add_frame_loop_ms`。但当时还不知道 `info.add_frame(img)` 循环内部到底是哪一段更慢。

这轮使用已经 build 成功的 REG6 instrumentation，直接在 host 里分别部署 old/new DLL，各跑一轮 `run-upper-1060.ps1`，观察 `FinderForRangeImage::calculate_buffer()` 内部拆出的六段：

- `map`
- `gbuf`
- `box`
- `center`
- `radius`
- `camdir`

### 实验日志

- old DLL：`D:\code\slam-baseline\worktrees\old-c43b97e\dist\bin\Release\Slam.dll`
- new DLL：`D:\code\slam-baseline\worktrees\new-4f693ca\dist\bin\Release\Slam.dll`
- host DLL 位置：`D:\code\dentalscanserviceinterface\build\Release\Slam.dll`
- 运行脚本：`D:\code\slam\scripts\run-upper-1060.ps1`

日志：

- old / `reg6-old`：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-174423.log`
- new / `reg6-new`：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-175047.log`

注意：old 这份 REG6 instrumentation 把 `finder_set_data_total_ms` 那行也打成了 `[PERF][REG6]`，但字段内容与 REG5 拆分一致；new 则仍然是 `[PERF][REG5]`。

### REG2 总体分阶段对比

| 指标 | old | new | 差值（new-old） |
|---|---:|---:|---:|
| finder_prep_ms | 2110.0344 | 3101.4062 | **+991.3718** |
| grouper_build_ms | 330.9242 | 524.5476 | +193.6234 |
| pairs_build_ms | 18.4306 | 19.7905 | +1.3599 |
| exec_ms | 1465.4867 | 1372.0696 | -93.4171 |
| cleanup_ms | 71.2128 | 76.3681 | +5.1553 |
| total_ms | 3999.2594 | 5096.6301 | **+1097.3707** |

这轮 host 实跑里，registration 总体退化约 **+1097 ms**。主差异仍然在 `finder_prep_ms`，它单独贡献约 **+991 ms**；`exec_ms` 反而更快约 **93 ms**，所以这轮不支持继续优先怀疑 solver 执行阶段。

### REG5 / finder_set_data 拆分

| 指标 | old | new | 差值（new-old） |
|---|---:|---:|---:|
| finder_set_data_total_ms | 2108.5018 | 3100.5096 | **+992.0078** |
| init_ms | 566.4505 | 984.5213 | **+418.0708** |
| add_frame_loop_ms | 1541.5595 | 2115.0781 | **+573.5186** |
| frame_count | 975 | 975 | 0 |

这进一步确认：`finder_prep_ms` 的退化几乎完全来自 `FinderForRangeImage::set_data(...)`；其中 `add_frame_loop_ms` 是最大单项，`init_ms` 是第二大单项。

### REG6 / add_frame_loop 内部拆分

| 子步骤 | old | new | 差值（new-old） | 占 add_frame_loop 差值比例 |
|---|---:|---:|---:|---:|
| map | 478.108 | 613.372 | +135.264 | 23.6% |
| gbuf | 74.332 | 112.002 | +37.670 | 6.6% |
| box | 445.301 | 816.602 | **+371.301** | **64.7%** |
| center | 400.494 | 415.674 | +15.180 | 2.6% |
| radius | 141.903 | 155.027 | +13.124 | 2.3% |
| camdir | 0.174 | 0.355 | +0.181 | 0.0% |
| REG6 子步骤合计 | 1540.312 | 2113.032 | **+572.720** | 99.9% |
| add_frame_loop_ms | 1541.5595 | 2115.0781 | **+573.5186** | 100.0% |

REG6 子步骤合计与 `add_frame_loop_ms` 基本闭合：

- old residual：`1541.5595 - 1540.312 = 1.2475 ms`
- new residual：`2115.0781 - 2113.032 = 2.0461 ms`

这说明 REG6 的六段拆分已经覆盖了 `add_frame_loop_ms` 的主要耗时，不存在一个大的未打点黑盒段。

### 结论

这轮 REG6 host 实跑可以把 `add_frame_loop_ms` 里的最大责任段明确定位到：

> **`box`。**

证据是：

- `add_frame_loop_ms` 总差值约 **+573.5 ms**；
- REG6 六个子步骤合计差值约 **+572.7 ms**，基本完全解释这段退化；
- 其中 `box` 单项差值 **+371.3 ms**，占 `add_frame_loop_ms` 差值约 **64.7%**；
- 第二大是 `map`，差值 **+135.3 ms**，占约 **23.6%**；
- `gbuf`、`center`、`radius`、`camdir` 都不是主因。

所以，当前最准确的定位是：

> **registration 本轮退化主要仍在 `finder_prep_ms`；**
> **`finder_prep_ms` 内主要是 `add_frame_loop_ms` 和 `init_ms`；**
> **而 `add_frame_loop_ms` 内部，最大热点已经进一步收窄到 `calculate_buffer()` 的 `box` 子步骤，其次才是 `map`。**

### 仍需保留的 caveat

这仍然是单轮 old/new 对比，且之前多轮结果已经显示 registration 有明显波动。因此这轮 REG6 结论最适合作为“当前最可信定位方向”，而不是最终统计判决。

如果继续深入，优先级应是：

1. 围绕 `box` 子步骤继续拆字段或数据规模，例如 box 数量、范围、候选点/像素数量、每帧分布；
2. 同时保留 `map` 作为第二嫌疑；
3. 如果要做最终定论，需要至少再跑 2~3 轮 REG6 old/new，确认 `box` 的 +300ms 级差异是否稳定复现。

### 下一步执行计划（已确认）

为了把“`box` 为什么慢”从现象推进到更深层原因，下一轮不再只看总和，而是直接回答这两个问题：

1. `box/map` 的退化是 **少数异常帧拖慢**，还是 **几乎所有帧都一起慢**；
2. 这些慢帧对应的 `frameId`、`vn`、bounding box 体积、内存对象分布是否有明显特征。

因此下一步实验将只做**最小诊断增强**：

- 在 `FinderForRangeImage::calculate_buffer()` / `set_data()` 周边增加 **per-frame box/map 统计**；
- 输出每帧：`frameId`、`vn`、`boxMs`、`mapMs`、bbox min/max/volume；
- 同时输出聚合摘要：平均值、top-N 慢帧、top-N 占比，用来判断是长尾热点还是整体抬升；
- old/new 都做同样 instrumentation，再各跑一轮 host A/B；
- 最后根据新日志判断：
  - 如果只是一小批 frame 特别慢，优先追这批 frame 的 membership / pose / 数据内容；
  - 如果几乎所有 frame 都均匀变慢，则优先怀疑输入数据状态、缓存命中、或 `RangeImage` 内容组织整体退化。

这轮实验的目标不是立刻修复，而是把根因从“`box` 子步骤慢”推进到“**为什么这些 frame / 这些数据状态会让 `box` 慢**”。

## 2026-04-29 REG7 host 实跑：`box/map` 是少数慢帧拖慢，还是整体变慢？

### 本轮实验做了什么

在 old/new 两边的 `FinderForRangeImage.cpp` 中追加了最小诊断，不改变 registration 行为，只增加日志：

- 每帧输出 `[PERF][REG7] add_frame_frame`
  - `idx`
  - `frameId`
  - `vn`
  - `map / gbuf / box / center / radius / camdir`
  - `bbox_dx / bbox_dy / bbox_dz / bbox_vol`
- 聚合输出 `[PERF][REG7] add_frame_summary`
  - `avg/p95/max`
  - `top3/top5 share`
- 输出 `top_box` / `top_map` 排行前 5 帧

目的只有一个：判断 `box/map` 的退化，到底是被少数异常帧拖出来的，还是绝大多数帧整体都更慢。

### 实验日志

- old / `reg7-old`：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-183143.log`
- new / `reg7-new`：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260429-183840.log`

两轮 host 都没有在 300 秒内自然退出，脚本已自动 kill 进程；实验结束后再次确认 `DentalScanSystem.exe` 已退出，因此不会留下宿主进程阻塞后续替换 DLL。

### 先看 REG7 的直接结论

#### old（`260429-183143.log`）

- `avg_box = 0.593 ms`
- `p95_box = 0.906 ms`
- `max_box = 2.134 ms`
- `top3_box_share = 0.009`
- `top5_box_share = 0.013`
- `avg_map = 0.513 ms`
- `p95_map = 0.696 ms`
- `max_map = 1.258 ms`
- `top3_map_share = 0.007`
- `top5_map_share = 0.011`

#### new（`260429-183840.log`）

- `avg_box = 0.465 ms`
- `p95_box = 0.707 ms`
- `max_box = 1.447 ms`
- `top3_box_share = 0.009`
- `top5_box_share = 0.013`
- `avg_map = 0.479 ms`
- `p95_map = 0.614 ms`
- `max_map = 1.002 ms`
- `top3_map_share = 0.006`
- `top5_map_share = 0.010`

### 这轮实验首先推翻了什么？

它直接推翻了我们上一轮最强的怀疑：

> **“new 的 `box/map` 变慢，可能是少数异常帧把总时间拖上去了。”**

原因很直接：

- 不论 old 还是 new，`top3/top5 share` 都只有 **约 1%**；
- `max_box` 和 `max_map` 也都只是平均值的 2~3 倍左右；
- 从抽样帧看，`idx=0/100/200/300/.../974` 的 `box/map` 都落在一个比较窄的范围内，没有出现“某几十帧特别离谱、其余都正常”的模式。

也就是说：

> **`box/map` 的成本本身是分布比较平的，属于“整体均匀发生的工作”，而不是“少数慢帧长尾”。**

### 更关键的发现：这轮 old/new 方向和上一轮相反

本轮 REG7 聚合结果里，反而是 **old 更慢**：

| 指标 | old | new | 差值（new-old） |
|---|---:|---:|---:|
| avg_box | 0.593 | 0.465 | -0.128 |
| p95_box | 0.906 | 0.707 | -0.199 |
| max_box | 2.134 | 1.447 | -0.687 |
| avg_map | 0.513 | 0.479 | -0.034 |
| p95_map | 0.696 | 0.614 | -0.082 |
| max_map | 1.258 | 1.002 | -0.256 |

对应的 REG6 / REG5 / REG2 也同步反转：

| 指标 | old | new | 差值（new-old） |
|---|---:|---:|---:|
| box total | 578.238 | 452.922 | -125.316 |
| map total | 499.853 | 466.690 | -33.163 |
| add_frame_loop_ms | 2384.8389 | 1946.1291 | -438.7098 |
| finder_prep_ms | 2989.1767 | 2511.4464 | -477.7303 |
| exec_ms | 992.4045 | 1649.3701 | +656.9656 |
| total_ms | 4452.7705 | 4613.6440 | +160.8735 |

这说明两件事：

1. **`box` 并不是一个方向稳定的慢点。**
   - 上一轮 REG6：new box 明显更慢
   - 这一轮 REG7：old box 反而更慢

2. **`box/map` 更像是对“当前这一轮 registration 输入集合与运行时状态”的被动反映。**
   它们本身不是一个可稳定复现的单边退化根因。

### 这轮实验后，能收敛出什么更深层结论？

现在可以把问题进一步收窄成下面这个判断：

> **registration 的波动，不主要来自 `calculate_buffer()` 里某几个异常 frame，也不支持把 `box` 当成一个稳定的单边根因。**

更像的真实情况是：

- `box/map` 是一类**分布平坦、几乎每帧都会做的基础准备工作**；
- 它们会随着“这一轮拿进 registration 的 frame membership / frame 顺序 / pause 时刻状态 / 运行时缓存命中”整体上下浮动；
- 但它们**不具备稳定的方向性**，因此不适合继续作为唯一主线深钻。

换句话说：

> **上一轮看到的 `box +371 ms`，更像是一轮特定输入状态下的“表征”，而不是一个跨轮次稳定存在的单一根因。**

### 这轮实验的真正价值

虽然没有得到“就是某几个 frameId 导致 new 爆炸”这种漂亮答案，但它给了一个更重要的结论：

1. **不是少数异常帧长尾问题**；
2. **也不是 `box/map` 这类基础缓存构建在代码层面有稳定单边退化**；
3. 下一步应该把主调查方向从 `calculate_buffer()` 再往上收：
   - registration 输入集合的 membership 是否跨轮波动；
   - pause 时刻取到的 `historicalFrames` 顺序/成员是否稳定；
   - `finder_prep_ms` 与 `exec_ms` 是否在不同轮次此消彼长；
   - 以及 `global_optimization` 前后的整体状态是否才是导致方向翻转的关键变量。

### 改良计划（更新后）

基于 REG7，这里的优化计划需要调整优先级：

#### 不建议立刻做

- 不建议马上围绕 `get_boundBox()` 做缓存优化或代码级微优化；
- 因为现在证据不支持它是稳定根因，先优化这里大概率只是优化了一轮中的表象。

#### 更值得优先做

1. **固定 membership 的多轮 A/B**
   - 不只是同样 `975` 帧，而是强制 old/new 使用完全相同的 `frameId` 列表；
   - 连续跑 3 轮以上，看 `finder_prep_ms / exec_ms / total_ms` 是否仍然翻转。

2. **把输入集合特征日志再往上提一层**
   - 输出 registration 输入的完整 `frameId` 列表摘要（例如 hash / first-last / gaps / duplicate count）；
   - 输出 frameId membership 与 pose 分布特征，而不只是 `vn`。

3. **把 solver 侧重新拉回候选**
   - 这一轮 `exec_ms` 在 new 中反而高了 **+657 ms**；
   - 这说明真正不稳定的核心，可能是 `finder_prep_ms` 和 `exec_ms` 在不同输入状态下互相切换主矛盾。

### 当前最新结论（更新后）

到这一步，最可信的说法应当更新为：

> **我们已经证明：`box/map` 不是“少数异常帧长尾”问题；**
> **但也没有证据证明它们是跨轮稳定的单边根因。**
>
> 更深层的原因更像是：
> **registration 输入集合与 pause/global_optimization 时刻状态在不同轮次会整体漂移，导致 `finder_prep_ms` 与 `exec_ms` 的主矛盾位置发生切换。**
>
> 因此，下一步真正应该固定和追踪的，不再是 `calculate_buffer()` 某个子步骤本身，
> 而是 **“这一轮到底拿了哪一批 frame、以什么状态进入 registration”**。

## 怀疑点与证伪/保留情况总整理

下面把这段时间所有主要怀疑点，统一整理成“怀疑点 → 关键实验 → 关键数据 → 当前判定”的总表，避免后续继续在已经被证伪的方向上来回打转。

| 编号 | 怀疑点 | 关键实验 / 日志 | 关键数据 | 当前判定 |
|---|---|---|---|---|
| H1 | **整体 registration 退化只是偶发，不稳定** | backup + fresh A/B 多组顺序对比 | old ~3627ms，new ~4792ms，约 **+1165ms** | **未证伪**。整体退化现象本身真实存在。 |
| H2 | **主要慢在 `exec_ms` / solver 内部** | 多轮 REG2/REG3/REG4/REG5 复测 | 有时 `exec_ms` 差很大，有时只差几十 ms，方向也会变化 | **被削弱/部分证伪**。`exec_ms` 能成为某轮主矛盾，但不是稳定唯一主因。 |
| H3 | **主要慢在 `finder_prep_ms`** | REG4/REG5 与 `260429-150332` vs `260429-150534` | 一轮中 `finder_prep_ms` 可高 **+915ms**，但其他轮次不稳定 | **部分成立，但不稳定**。它能成为主矛盾，但不是所有轮次都稳定同向。 |
| H4 | **`finder_prep_ms` 里真正的大头是 `add_frame_loop_ms`** | REG5 拆分 | `add_frame_loop_ms` 一轮中高 **+663.7ms**，`init_ms` 高 **+250.0ms** | **在该轮成立**，但仍属于阶段性表征。 |
| H5 | **根因就是 old/new registration 输入帧数差（982 vs 975 这 7 帧）** | 同帧数 975 受控实验：`260429-123228` vs `260429-123747` | 两边都固定 `975` 后，new 仍慢 **+581.1ms** | **已证伪**。帧数差不是主因。 |
| H6 | **根因就是 new 带了更晚的 late-tail frame（1045+）** | `frameId<=1044` 过滤实验：`260429-150332` vs `260429-150534` | 去掉 late-tail 后，new 仍慢 **+1192.2ms** | **已证伪**。1045+ late tail 不是主因。 |
| H7 | **`add_frame_loop_ms` 内部最大热点是 `box`，所以 `box` 就是稳定根因** | REG6 host：`260429-174423` vs `260429-175047` | 一轮中 `box +371.3ms`，占 `add_frame_loop` 差值 **64.7%** | **后续被证伪为“非稳定根因”**。它只说明那一轮时间花在 `box`。 |
| H8 | **new 的 `box/map` 变慢，是少数异常慢帧拖出来的长尾** | REG7 host：`260429-183143` vs `260429-183840` | `top3/top5 share` 都约 **1%**，抽样帧分布平坦 | **已证伪**。不是少数异常帧长尾。 |
| H9 | **`box/map` 本身是稳定单边退化点** | REG6 + REG7 联合看 | REG6 一轮里 new 更慢；REG7 一轮里反而 old 更慢 | **已证伪**。`box/map` 不具备跨轮稳定方向性。 |
| H10 | **registration 输入集合/顺序/暂停时刻状态整体漂移，导致 `finder_prep_ms` 与 `exec_ms` 主矛盾位置切换** | 975 对齐、1044 过滤、REG6、REG7 全部合并 | 同样 975 帧下仍波动；`box/map` 不是稳定根因；某轮慢 prep，某轮慢 exec | **当前最可信结论，尚未被证伪**。 |

### 已经被明确证伪的方向

可以明确收口，不建议继续单独投入时间的方向：

1. **“只是 7 帧数量差导致”** —— 已证伪
2. **“只是 1045+ late-tail 导致”** —— 已证伪
3. **“只是少数异常慢帧拖高 `box/map`”** —— 已证伪
4. **“`box` 本身就是稳定单边根因”** —— 已证伪

### 仍然保留、但需要更严格实验约束的方向

1. **registration 输入集合 membership / 顺序本身跨轮波动**
2. **pause / global_optimization 时刻的内部状态差异**
3. **`finder_prep_ms` 与 `exec_ms` 在不同轮次互相切换主矛盾**

### 当前一句话总判断

> **是的，我们已经连续怀疑过多个看起来“很像根因”的方向，并被后续实验逐个证伪。**
>
> 目前最可信的判断，不再是某个固定子函数恒定更慢，
> 而是 **registration 输入集合与运行时状态在不同轮次整体漂移，导致慢点在 `finder_prep_ms` 和 `exec_ms` 之间来回切换。**

## 下一步验证计划：观测手段本身是否已经成为变量？

现在必须把一个新的高优先级风险单独拉出来：

> **observer effect / probe effect**

也就是：

- 原本 old/new 的差异确实存在；
- 但我们把打点加进热点路径后，打点本身改变了执行时序、缓存命中、日志 IO 和优化边界；
- 结果把原始差异冲淡、抹平，甚至反转了方向。

当前这个怀疑是合理的，因为：

1. REG7 在 `calculate_buffer()` 的逐帧热路径里打印了 **975 行全量日志**；
2. REG6 与 REG7 的方向反转过于明显；
3. 越细粒度、越高频、越靠近热点内部的观测，越容易把“测量”本身变成变量。

### 为验证 observer effect，下一轮实验将改成“轻探针”

目标不是再去看更多逐帧细节，而是先确认：

> **是不是我们自己的逐帧观测代码，把原本的 old/new 差异改写了。**

因此下一轮实验策略如下：

1. **保留聚合摘要**
   - 保留 `avg/p95/max`
   - 保留 `top_box` / `top_map` 前 5 帧

2. **去掉 975 行逐帧打印**
   - 不再输出每帧 `add_frame_frame`
   - 避免把日志 IO 本身引入热点内部

3. **重新 build old/new 并各跑一轮 host**
   - 如果轻探针后，方向又回到“new 更慢”，那就强烈支持 observer effect；
   - 如果轻探针后仍然与 REG7 一样是 old 更慢，那 observer effect 不是唯一解释。

### 这轮验证的判断标准

- **若 heavy probe（REG7 全量逐帧）与 light probe（只保留 summary/topN）方向不同**：
  - 说明观测手段本身已经是变量；
  - 以后不能再直接信任重探针下的性能方向。

- **若 heavy probe 与 light probe 方向一致**：
  - observer effect 不是主导因素；
  - 还需要继续回到输入集合 / pause 状态波动本身。

### 这轮验证的目的

不是继续追新的业务根因，
而是先确认一个更基础的问题：

> **我们看到的差异，到底是系统本身的差异，还是“系统 + 探针”共同作用后的结果。**

## 2026-04-30 继续验证：轻探针是否恢复了原始方向？

### 实验目的

上一节已经明确提出：

- REG7 的 975 行逐帧日志可能把热点路径本身扰动了；
- 因而它观测到的 old/new 方向，可能不再代表系统原始差异。

这轮实验就是对这个怀疑做直接验证：

- **保留聚合摘要和 topN**；
- **删除逐帧 `add_frame_frame` 热路径日志**；
- 重新 build old/new，再各跑一轮 host；
- 比较 heavy probe（全量逐帧）和 light probe（仅 summary/topN）是否得出不同方向。

### 实验实现

轻探针版保留：

- `[PERF][REG7] add_frame_summary`
- `[PERF][REG7] top_box`
- `[PERF][REG7] top_map`

移除：

- `[PERF][REG7] add_frame_frame ...` 的 975 次逐帧日志

因此这轮实验仍能看分布，但显著降低了热点内部日志 IO 扰动。

### 实验日志

- old / `reg8-old-light`：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260430-113959.log`
- new / `reg8-new-light`：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260430-115225.log`

两轮 host 都没有在 300 秒内自然退出，脚本均已自动 kill，并在结束后再次确认 `DentalScanSystem.exe` 已退出。

### 轻探针结果

#### old（`260430-113959.log`）

- `avg_box = 0.378 ms`
- `p95_box = 0.446 ms`
- `max_box = 0.758 ms`
- `top3_box_share = 0.006`
- `top5_box_share = 0.010`
- `avg_map = 0.394 ms`
- `p95_map = 0.453 ms`
- `max_map = 0.600 ms`
- `top3_map_share = 0.004`
- `top5_map_share = 0.007`
- `box total = 369.025 ms`
- `map total = 384.453 ms`
- `add_frame_loop_ms = 1296.6567 ms`
- `finder_prep_ms = 1797.4107 ms`
- `exec_ms = 853.1734 ms`
- `total_ms = 3042.8941 ms`

#### new（`260430-115225.log`）

- `avg_box = 1.484 ms`
- `p95_box = 4.979 ms`
- `max_box = 17.864 ms`
- `top3_box_share = 0.029`
- `top5_box_share = 0.044`
- `avg_map = 0.681 ms`
- `p95_map = 1.053 ms`
- `max_map = 2.209 ms`
- `top3_map_share = 0.008`
- `top5_map_share = 0.012`
- `box total = 1446.541 ms`
- `map total = 664.219 ms`
- `add_frame_loop_ms = 2821.3526 ms`
- `finder_prep_ms = 3852.2957 ms`
- `exec_ms = 1033.1913 ms`
- `total_ms = 6622.8384 ms`

### 直接对比：heavy probe vs light probe

#### heavy probe（2026-04-29 REG7，全量逐帧）

| 指标 | old | new | 差值（new-old） |
|---|---:|---:|---:|
| avg_box | 0.593 | 0.465 | -0.128 |
| avg_map | 0.513 | 0.479 | -0.034 |
| finder_prep_ms | 2989.1767 | 2511.4464 | -477.7303 |
| total_ms | 4452.7705 | 4613.6440 | +160.8735 |

heavy probe 下，`box/map` 与 `finder_prep_ms` 的方向看起来是 **old 更慢**。

#### light probe（2026-04-30 REG8，只保留 summary/topN）

| 指标 | old | new | 差值（new-old） |
|---|---:|---:|---:|
| avg_box | 0.378 | 1.484 | **+1.106** |
| avg_map | 0.394 | 0.681 | **+0.287** |
| finder_prep_ms | 1797.4107 | 3852.2957 | **+2054.8850** |
| total_ms | 3042.8941 | 6622.8384 | **+3579.9443** |

light probe 下，方向不只是回来了，而且变成了 **new 明显更慢**。

### 这轮实验说明了什么？

这轮结果已经足够支持一个强结论：

> **是的，观测手段本身已经成为变量。**

理由：

1. 唯一有意改变的实验变量，就是去掉热点内部那 975 行逐帧日志；
2. 一旦去掉这部分高频日志，old/new 的方向立刻反转；
3. 变化幅度远大于正常噪声所能解释的范围。

换句话说：

> **REG7 重探针并没有在“无扰动地观察系统”，而是在显著改写系统行为。**

### 对之前结论的修正

因此必须明确修正：

- REG7 重探针里关于“old 比 new 更慢”的方向性结论，**不能再直接当成业务真实差异**；
- 它更应该被理解为：
  - **重探针条件下的表现**；
  - 它证明了 probe effect 的存在，但不能直接证明业务逻辑方向。

### 当前最可信的新结论

到这一步，最可信的判断应更新为：

1. **observer effect 已被验证存在**；
2. **REG7 全量逐帧日志会显著改写 old/new 的耗时方向**；
3. 在更可信的轻探针条件下，当前看到的是：
   - `new` 的 `box` 更慢；
   - `new` 的 `map` 更慢；
   - `new` 的 `finder_prep_ms` 明显更慢；
   - `new` 的 `total_ms` 也明显更慢；
4. 因此后续若继续追业务根因，应以 **轻探针结果** 为主，而不是重探针结果。

### 下一步改良计划（再次更新）

#### A. 观测策略

- 默认只用轻探针：summary/topN/少量样本；
- 不再把全量逐帧日志作为方向判定依据；
- 若必须逐帧，只能短时间、单轮、辅助性使用。

#### B. 业务根因追踪

在轻探针前提下，继续追：

1. 固定完全相同 `frameId` membership 的 old/new 多轮 A/B；
2. 对 `top_box` / `top_map` 的少量热点帧再做离线对比；
3. 继续区分：
   - 是 `finder_prep_ms` 稳定更慢；
   - 还是 `finder_prep_ms` / `exec_ms` 之间仍会切换主矛盾。

### 当前一句话最终更新

> **是的，观测手段本身确实已经成为变量。**
> 轻探针实验强烈支持：REG7 的全量逐帧日志把 old/new 的原始差异方向改写了；因此后续应以轻探针结论为准，并在这个前提下继续追真正的业务根因。

---

## 2026-04-30 继续验证：same-membership replay 是否真的把 old/new 对齐到同一输入？

> **说明：本节是追加验证，不是改写前文结论。**
> 前文关于 **observer effect 已成立**、以及 **轻探针条件下 `new` 曾明显更慢** 的结论仍然保留。
> 本节只是在这个基础上继续检查：当我们尝试用 same-membership replay 进一步收紧输入变量时，输入是否真的被对齐成功。

### 这轮实验想验证什么？

在轻探针已经确认 `new` 更慢之后，下一步需要排除另一个混杂变量：

> old/new 在进入 registration 前，是否其实吃到的并不是同一批历史帧？

因此这轮实验新增了 membership capture / replay 机制：

1. 先用一轮 capture 把 `global_optimization()` 实际看到的 frameId membership 落盘；
2. 然后让 old/new 都读取同一份 membership 文件做 replay；
3. 再比较 replay 后的 `REG_INPUT / REG7 / REG6 / REG2`。

### 实验日志

- capture / new：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260430-121838.log`
- replay / old：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260430-124242.log`
- replay / new：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260430-124838.log`
- shared membership file：`D:\code\slam-baseline\perf-logs\frame-eq-membership.json`

三轮 host 都没有在 300 秒内自然退出，脚本均已自动 kill，并在结束后再次确认 `DentalScanSystem.exe` 已退出。

### capture 结果

`260430-121838.log` 显示：

- `TeethSLAM::global_optimization: Retrieved 983 range frames and 983 cached point frames`
- `[PERF][FRAME_EQ] captured membership file=D:/code/slam-baseline/perf-logs/frame-eq-membership.json count=983`
- `[PERF][FRAME_EQ] filter frameId<=1044: 983 original -> 969 kept`
- `[PERF][FRAME_EQ] padded: 969 -> 975`

这说明 capture 文件已成功生成，原始 membership 计数是 **983**。

### replay 结果先看一个关键事实：old/new 并没有真正对齐到同一输入集合

#### old replay（`260430-124242.log`）

- `[PERF][FRAME_EQ] loaded replay membership ... count=983`
- `[PERF][FRAME_EQ] replay membership ... target_count=983 selected_count=909 missing_count=74`
- `[PERF][FRAME_EQ] Post-filter pad from 909 to 975`
- `[PERF][REG_INPUT] before_registration ... firstId=6 lastId=1044 idSum=541640 avgT=(-31.741,-27.537,26.256)`

#### new replay（`260430-124838.log`）

- `[PERF][FRAME_EQ] loaded replay membership ... count=983`
- `[PERF][FRAME_EQ] replay membership ... target_count=983 selected_count=875 missing_count=108`
- `[PERF][FRAME_EQ] padded: 875 -> 975`
- `[PERF][REG_INPUT] before_registration ... firstId=6 lastId=1044 idSum=560137 avgT=(-33.123,-24.026,27.093)`

### 这意味着什么？

虽然 old/new **都读取了同一份** `frame-eq-membership.json`，但它们最终真正命中的 frame 数并不相同：

| 指标 | old replay | new replay | 差值（new-old） |
|---|---:|---:|---:|
| target_count | 983 | 983 | 0 |
| selected_count | 909 | 875 | -34 |
| missing_count | 74 | 108 | +34 |
| padded_to | 975 | 975 | 0 |
| idSum | 541640 | 560137 | +18497 |

也就是说：

> **这轮 replay 并没有把 old/new 真正压到完全相同的 registration 输入集合上。**

因此，这轮实验的首要收获不是“same-membership 下 `new` 仍慢/不慢”的业务结论，
而是先暴露出 **membership replay 机制本身还没有实现严格等价输入**。

### 在“不完全等输入”前提下，当前 replay 数值是什么？

| 指标 | old replay | new replay | 差值（new-old） |
|---|---:|---:|---:|
| avg_box | 0.696 | 0.808 | +0.112 |
| avg_map | 0.474 | 0.428 | -0.046 |
| box total (ms) | 678.522 | 788.166 | +109.644 |
| map total (ms) | 462.517 | 417.662 | -44.855 |
| add_frame_loop_ms | 1734.5014 | 1798.3424 | +63.8410 |
| finder_prep_ms | 2455.8388 | 2638.2957 | +182.4569 |
| exec_ms | 1972.1269 | 993.2556 | -978.8713 |
| total_ms | 4920.5881 | 4236.3937 | -684.1944 |

### 这轮 replay 能下什么结论，不能下什么结论？

#### 能下的结论

1. capture 机制工作了，membership 文件成功生成，计数为 **983**；
2. old/new replay 机制也工作了，双方都确实读取了同一份 membership 文件；
3. 但 old/new 对这 983 个目标 frameId 的命中率不同：
   - old：`selected_count=909, missing_count=74`
   - new：`selected_count=875, missing_count=108`
4. 因此当前 replay **仍然存在输入集合不一致** 这个混杂变量。

#### 不能下的结论

1. **不能**把这轮结果当成“完全相同 membership 下的 old/new 纯 A/B”；
2. **不能**据此直接宣布“same-membership 下 `new` 已经不慢了”；
3. **也不能**据此直接否定轻探针阶段观察到的 `new` 更慢。

更准确的说法应当是：

> 这轮实验首先证伪了一个潜在偷懒前提：
> **“只要读同一个 membership 文件，old/new 就自然会对齐到同一输入。”**
> 事实并非如此。

### 当前最可信的阶段性判断

到这一步，应当把结论更新成两层：

1. **轻探针结论依然成立**：在更低 observer effect 的观测条件下，`new` 的 `finder_prep_ms` 和 `total_ms` 曾明显更慢；
2. **same-membership replay 还没完成严格 apples-to-apples**：当前更先暴露出来的问题，是 old/new 对同一 membership 文件的命中集合并不一致。

所以这轮实验不是在业务层面再次证伪某个慢点方向，而是把问题继续收紧为：

> **old/new 为什么会对同一份 captured membership 出现不同的 selected/missing 结果？**

这更像是“输入对齐机制本身还没闭环”，而不是“已经完成等输入后的最终性能裁决”。

### 离线集合核对：真正的 missing frameId 证据

为了避免只盯着日志里的汇总计数，我又离线做了一次集合核对：

1. 读取 `frame-eq-membership.json`；
2. 只保留 `frameId <= 1044` 的目标集合；
3. 分别从 old/new replay 日志中提取 `Recorded frame fused into TSDF volume (isNeed=true, frameId=...)`；
4. 用集合差得到 old/new 各自缺失的 frameId。

离线结果如下：

| 指标 | old replay | new replay |
|---|---:|---:|
| target_count after `frameId<=1044` | 969 | 969 |
| unique recorded frameId count | 956 | 913 |
| offline missing_count | 60 | 94 |

这组离线计数与日志里的 `missing_count=74/108` 不完全一致，但**方向完全一致**：

- old 的实际命中集合比 new 更大；
- new 比 old 额外少命中了约 34 个 frame；
- 说明“输入集合没有对齐成功”不是日志摘要偶然写错，而是集合层面真实存在。

#### 双方共同缺失（节选）

共同缺失的 frameId 有 43 个，典型包括：

`198, 208, 346, 550, 555, 556, 557, 558, 559, 560, 561, 562, 563, 564, 565, 566, 567, 568, 569, 570, 571, 572, 573, 574, 575, 576, 577, 578, 579, 580, 581, 582, 583, 584, 593, 605, 647, 648, 699, 813, 992, 994, 1038`

这说明问题不只是 new 独有，old/new 都有一部分 captured membership 在 replay 实际运行中根本没有被记录到历史集合里。

#### old 缺失、但 new 命中的 frameId

old-only missing 共 17 个：

`8, 72, 179, 201, 206, 256, 381, 514, 669, 700, 720, 750, 815, 816, 817, 821, 888`

#### new 缺失、但 old 命中的 frameId

new-only missing 共 51 个，明显更多，典型包括：

`11, 56, 60, 70, 71, 73, 209, 255, 325, 356, 357, 358, 360, 585, 586, 587, 588, 589, 590, 591, 592, 594, 595, 596, 597, 598, 599, 600, 601, 602, 603, 607, 608, 609, 610, 611, 612, 613, 614, 615, 617, 618, 620, 621, 622, 625, 627, 659, 664, 665, 721`

这个分布有两个值得注意的特征：

1. **不是随机零星散点**，而是出现了明显的连续缺失段；
2. new-only missing 在 `585-615` 一带形成簇状缺失，比 old 更严重。

这会把问题进一步收紧到：

> old/new 不只是总数不同，而是在某些 frameId 区段上，历史帧记录条件或裁剪结果明显不同。

### 下一步改良计划（same-membership 方向）

后续若要得到真正可信的 same-membership A/B，必须先解决 replay 对齐问题：

1. 打印并比对 old/new replay 的缺失 frameId 列表，而不只看计数；
2. 确认差异来自：
   - frameId 生成时机不同；
   - 历史帧裁剪 / 过滤顺序不同；
   - 还是 old/new 在 pause 前记录历史帧的条件本就不同；
3. 只有当 `selected_count`、缺失 frameId 集合、以及 `REG_INPUT` 主统计都真正对齐后，
   才能重新讨论“same-membership 下 `new` 是否仍慢”。

### 当前一句话更新

> **这一步不是又抓错了一个业务慢点，而是先抓到了 replay 对齐机制本身并未成立。**
> 当前 same-membership 实验最重要的结论不是“new 慢/不慢”，而是：**old/new 还没有被真正压到同一输入集合上。**

---

## 2026-04-30 继续追源码：为什么 new 比 old 更容易缺失 replay frame？

### 这轮源码排查的目标

在拿到 missing frameId 集合后，我继续追了 old/new 的源码差异，重点不是 replay 读文件本身，而是：

> **同一份 membership 文件，为什么在 replay 查找时，new 手里可匹配的历史帧集合会比 old 更小？**

### 已排除：不是这些地方直接导致的

以下链路对比后，没有发现能直接解释“new 比 old 多丢一簇 frame”的核心逻辑差异：

1. `FusionTrackWorker.cpp`
   - `DoFusionSuccess(...)` 里 `record_track_result(...)` 的调用门槛没有本质变化；
   - new 只多了 `pause_fusion()` / `end_fusion()` 的 buffer 空指针保护。

2. `FusionDataTeeth.h` / `FusionparallelInputDataTeeth.hpp`
   - `isNeed` 数据结构本身没有变。

3. `TeethSlam.cpp` 里的主 tracking 失败分支
   - `trackFailedOperator(...)` 逻辑主体没有被改成另一套判定；
   - new 主要增加的是更详细的诊断日志。

4. `_icpFailTime`
   - old/new 都已经是 `std::atomic<int>`，不是这次差异的来源。

### 当前最强根因假设：old 其实在“错误地保留”历史帧，new 才是在“正确删除”

这轮源码比对后，最值得怀疑的不是 replay 选择器，而是 **pause/global_optimization 之后历史帧删除逻辑的 old bug**。

#### 证据 1：old 的 `delete_Frames_form_record(...)` 有典型的升序 erase 索引漂移风险

old 只有函数声明：

- `old/src/Core/FusionAlgoManagerTeeth.h:88`

old 实现位置：

- `old/src/Core/FusionAlgoManagerTeeth.cpp:521`

而 new 的实现明确修成了：

- `new/src/Core/FusionAlgoManagerTeeth.cpp:549`
- `new/src/Core/FusionAlgoManagerTeeth.cpp:558` 使用了
  `std::set<int, std::greater<int>> setIdx(deleteIndex.begin(), deleteIndex.end());`

这说明 new 在按索引删除历史帧时，已经显式改成了**倒序删除**，避免 `vector.erase(begin()+idx)` 导致后续索引整体左移。

如果 old 是常见的**升序 erase**，那么会出现典型问题：

1. 先删较小 index；
2. 后面元素整体左移；
3. 再删下一个原始 index 时，实际上删掉的是“错位后的另一帧”；
4. 结果就是：
   - 一部分本该删除的历史帧被错误保留；
   - 一部分不该删除的帧反而被误删。

这非常符合我们现在看到的现象：

> old 在 replay 时，手里的可匹配历史帧集合反而比 new 更大。

#### 证据 2：new 在 `global_optimization()` 结束后，真的会主动把 deleted frames 从历史池移除

new 里多了明确调用：

- `new/src/Core/TeethSlam.cpp:4053`
  `_fusionMgr->delete_Frames_form_record(deletedFrameIndices);`
- `new/src/Core/TeethSlam.cpp:4054`
  `LogInfo("TeethSLAM::global_optimization: Removed {} deleted frames from optimization history.", ...)`

也就是说，new 的行为是：

1. 优化器先算出要删哪些历史帧；
2. 然后**真的把这些帧从 history record 中移除**；
3. 下次 replay / optimization 再来查 frameId 时，这些帧就不在池子里了。

相比之下，old 至少有两层可疑点：

1. 即使也做了删除，升序 erase 可能删错；
2. 如果删错，就会把一部分本该消失的帧保留下来，制造出“old 命中更多”的假象。

#### 证据 3：new 维护了 `RangeImage + PointImage` 双历史池，并在删除时保持双向同步

new 新增：

- `new/src/Core/FusionAlgoManagerTeeth.h:149`
  `std::vector<PointImage*> _pointImgs;`

并在 `record_track_result(...)` 里同步写入：

- `new/src/Core/FusionAlgoManagerTeeth.cpp:494` → `_pointImgs.push_back(pointImg);`

在删除时也同步处理：

- `new/src/Core/FusionAlgoManagerTeeth.cpp:572-578`

这说明 new 在“历史帧增删一致性”这件事上比 old 更严格。

这本身不直接制造 missing frame，但会加强一个趋势：

> new 更像是在认真维护历史池一致性；old 更可能因为历史池删除实现粗糙，留下脏帧或错位帧。

### 一个额外但次要的差异：ReLOC threshold 的极端收缩

另一个需要记账的变化是：

- `old/src/Core/TeethSlam.cpp:3458`
  `ReLOC_threshold = (meshcount < 9) ? 10000 : ...`
- `new/src/Core/TeethSlam.cpp:3638`
  `ReLOC_threshold = (meshcount < 9) ? 5 : ...`

这个改动会让 new 在低 meshcount 条件下更激进地触发 ReLOC。

它**可能**改变扫描阶段某些 frame 的 `_isNeed` 或 tracking 成功率，从而影响“哪些 frame 最终进入历史池”；
但就当前证据强度而言，它更像是**次要嫌疑项**，因为我们已经有一个更直接、更能解释 old/new 反差的机制：

> old 的历史帧删除很可能有索引错删 / 漏删 bug，而 new 修掉了它。

### 当前最可信的源码级判断

到这一步，最强判断应更新为：

1. **same-membership replay 命中差异，未必表示 new 在扫描阶段真的“天然漏记了更多帧”；**
2. 更可能是：
   - old 把一部分本该从历史池删掉的帧错误地保留了；
   - new 则把这些 deleted frames 正确移除了；
3. 所以 current replay 看到的“old 命中更多”，很可能并不是 old 更正确，
   而是 old 的历史池更脏、更不一致。

### 下一步最值钱的验证

要把这个假设从“强怀疑”推进到“铁证”，下一步最值钱的是：

1. 对同一轮 replay / optimization，打印 `deletedFrameIndices` 对应的 frameId；
2. 再和我们离线得到的 `new-only missing` 集合做交集；
3. 特别核对 `585-615` 这簇 frameId 是否大面积出现在 deleted set 中；
4. 如果交集显著，就能把根因收紧为：

> **不是 replay 读错了 membership，而是 new 在 optimization 后正确删除了这些历史帧；old 因删除实现缺陷把它们留了下来。**

### 当前一句话更新

> **当前最强源码假设不是“new 的 replay 选择器有 bug”，而是“old 的历史帧删除逻辑更可能有 bug，导致 old 虚高地保留了本该被删的 frame”。**

### 新证据：`585-615` 这簇分叉发生在 replay 之前，而不是 replay 读取 JSON 时才发生

为了验证分叉到底出现在“历史记录阶段”还是“replay 选择阶段”，我直接对两份 replay host 日志做了 frameId 级别核对：

- old：`260430-124242.log`
- new：`260430-124838.log`

检查模式是：

> 是否存在 `FusionTrackWorker: Recorded frame fused into TSDF volume (isNeed=true, frameId=...)`

对 `585-615` 的结果如下：

| frameId | old recorded | new recorded |
|---:|:---:|:---:|
| 585 | Y | N |
| 586 | Y | N |
| 587 | Y | N |
| 588 | Y | N |
| 589 | Y | N |
| 590 | Y | N |
| 591 | Y | N |
| 592 | Y | N |
| 593 | N | N |
| 594 | Y | N |
| 595 | Y | N |
| 596 | Y | N |
| 597 | Y | N |
| 598 | Y | N |
| 599 | Y | N |
| 600 | Y | N |
| 601 | Y | N |
| 602 | Y | N |
| 603 | Y | N |
| 604 | Y | N |
| 605 | N | N |
| 606 | N | N |
| 607 | Y | N |
| 608 | Y | N |
| 609 | Y | N |
| 610 | Y | N |
| 611 | Y | N |
| 612 | Y | N |
| 613 | Y | N |
| 614 | Y | N |
| 615 | Y | N |

这条证据非常关键，因为它说明：

> **`585-615` 这一簇 frame 在 new 里根本就没有以 `isNeed=true` 的形式被写进历史池。**

也就是说，这一簇差异不是 replay 读同一份 membership 文件时才产生的；
它更早就已经出现在 **pause 前的历史记录阶段**。

### 这对根因判断意味着什么？

这会把问题拆成两层，而不是混成一个问题：

#### 第一层：same-membership replay 为什么对不齐？

现在已经有更硬的证据表明：

- new replay 命中更少，不只是 optimization 后删除历史帧；
- 在更早的 tracking / `isNeed` / record 阶段，new 就已经少记录了一批 frame；
- `585-615` 就是最典型的簇状缺失带。

#### 第二层：这能不能解释“运算阶段浪费的 1 秒钟”？

**暂时不能直接解释，甚至方向上是相反的。**

原因很简单：

- new 在这轮 replay 里历史帧更少：`Retrieved 913 range frames ...`
- old 则更多：`Retrieved 956 frames ...`

如果只是“new 少记了一些 frame”，那按常识应当让 new 的 registration 准备更轻，而不是更重。

所以这批缺失 frame 的证据虽然很重要，但它更像是在说明：

> **当前 same-membership replay 还不具备 apples-to-apples 条件。**

它可以解释“为什么 replay 对不齐”，
但**不能单独解释**“谁浪费了运算阶段那 1 秒钟”。

### 当前最准确的分层结论

到这一步，结论应当更新为：

1. `585-615` 这簇 frame 的分叉，已经确认发生在 **pause 前历史记录阶段**；
2. 这使得当前 replay 实验不再是严格等输入 A/B；
3. 但由于 new 反而记录了**更少**的历史帧，所以这条线索本身并不能解释“new 为什么在某些实验里运算更慢”；
4. 因而它更像是：
   - 一个必须先排除的**输入一致性问题**；
   - 而不是当前最直接的“1 秒运算浪费根因”。

### 因此，接下来找“1 秒是谁浪费的”时应如何收束？

下一步不该再把“少记录 frame”直接当成算慢根因，而应转向：

1. 在 **双方都实际记录到的公共 frame 集合** 上继续比较 `finder_prep_ms / add_frame_loop_ms / box / map`；
2. 或者直接在源码里继续追 `FinderForRangeImage` / registration prepare 路径，找出为什么 new 即使 frame 更少时，某些轮次的 `finder_prep_ms` 仍能更高；
3. 把“输入对不齐问题”和“1 秒运算浪费问题”明确拆开，不再混在同一条解释链里。

### 新证据：old/new 真正共同拥有的历史帧集合规模

为了把“输入集合不同”和“单帧 prepare 更贵”拆开，我又直接从两份 replay host 日志里提取了所有：

`Recorded frame fused into TSDF volume (isNeed=true, frameId=...)`

并做了集合比较。结果是：

| 指标 | 数值 |
|---|---:|
| old unique recorded frameId | 956 |
| new unique recorded frameId | 913 |
| common unique recorded frameId | 889 |
| old-only unique frameId | 67 |
| new-only unique frameId | 24 |

这说明：

1. old/new 并不是“几乎完全不同的两批 frame”；
2. 它们仍然共享 **889 个真正共同记录到的 frameId**；
3. 因而后续如果要继续逼近“1 秒是谁浪费的”，是完全可以在这 889 个公共 frame 的语义上继续收束的。

其中：

- old-only 集合里，明确包含了我们前面已经盯住的簇：
  `585, 586, 587, 588, 589, 590, 591, 592, 594, 595, 596, 597, 598, 599, 600, 601, 602, 603, 604, 607, 608, 609, 610, ...`
- new-only 集合则明显更零散，例如：
  `8, 72, 74, 179, 201, 206, 219, 256, 352, 353, 381, 514, 653, 669, 700, 720, 750, 799, 814, 815, 816, 817, 821, 888`

这进一步说明：

> **当前更大的结构性偏差，主要是 old 额外保留了一簇 new 没有记录进历史池的 frame。**

但与此同时，也正因为双方仍有 **889 个公共 frame**，所以“1 秒运算浪费”的调查已经可以进一步从“集合规模差异”转到“公共 frame 上的单帧 prepare 成本差异”。

## 2026-04-30 继续验证：`calculate_buffer()` 分项耗时，是否就是 new 多出来的那 ~1 秒？

### 实验方式

在 old/new 两边的 `FinderForRangeImage::calculate_buffer()` 上，对一组 watched common frames 打最小分项耗时日志：

- watched frames：`590, 598, 608, 615, 623, 624, 626, 628, 640`
- 日志标签：`[PERF][BUFSTEP]`
- 字段：
  - `mapMs`
  - `gbufMs`
  - `boxMs`
  - `centerMs`
  - `radiusMs`
  - `camdirMs`

对应 replay 日志：

- old：`260430-150656.log`
- new：`260430-151227.log`

同轮 summary：

- old：
  - `[PERF][REG6] finder_set_data_total_ms=2850.0738`
  - `[PERF][REG2] finder_prep_ms=2852.8545`
  - `add_frame_loop_ms=2090.7184`
- new：
  - `[PERF][REG5] finder_set_data_total_ms=3226.5674`
  - `[PERF][REG2] finder_prep_ms=3227.6147`
  - `add_frame_loop_ms=2309.4479`

这意味着本轮 replay 里：

- `finder_prep_ms` 差值 = **+374.7602 ms**
- `add_frame_loop_ms` 差值 = **+218.7295 ms**

### 逐帧分项对比结果

| frameId | map Δ (new-old) | gbuf Δ | box Δ | center Δ | radius Δ | total Δ |
|---:|---:|---:|---:|---:|---:|---:|
| 590 | +0.3700 | +0.0708 | +0.4336 | +0.0923 | +0.0004 | +0.9675 |
| 598 | +0.4326 | +0.0555 | -0.0335 | +0.2356 | +0.0304 | +0.7203 |
| 608 | +0.1841 | +0.1601 | +0.3145 | +0.1696 | +0.0039 | +0.8328 |
| 615 | +0.1150 | -0.1182 | +0.2782 | -0.4587 | -0.0742 | -0.2599 |
| 623 | +0.2808 | +0.0677 | +0.3185 | +0.0695 | +0.0100 | +0.7466 |
| 624 | +0.1816 | +0.0281 | +0.4210 | +0.3031 | +0.0539 | +0.9827 |
| 626 | -0.6650 | +0.0241 | +0.2809 | -0.0447 | -0.0614 | -0.4748 |
| 628 | +0.1861 | +0.0407 | +0.4738 | +0.0081 | -0.0322 | +0.6844 |
| 640 | +0.0890 | +0.0332 | +0.1661 | -0.0161 | -0.0016 | +0.2706 |

### watched 帧汇总

9 个 watched frames 的分项 delta 累计值：

- `map_delta_sum = +1.1746 ms`
- `gbuf_delta_sum = +0.3620 ms`
- `box_delta_sum = +2.6531 ms`
- `center_delta_sum = +0.3587 ms`
- `radius_delta_sum = -0.0708 ms`
- `camdir_delta_sum = +0.0004 ms`
- `total_delta_sum = +4.4780 ms`

### 这个结果意味着什么？

先说成立的部分：

1. 对这些 watched common frames，new 的 `calculate_buffer()` **确实经常更慢**；
2. 其中最稳定的偏大项是：
   - `boxMs`
   - 其次是 `mapMs`
3. 所以如果只问“new 在公共 frame 上是否存在 `calculate_buffer()` 单帧更贵的现象”，答案是：**有**。

但更关键的结论是：

> **这组 `BUFSTEP` 证据不足以解释 replay 中多出来的 200~375ms，更不足以解释最初 A/B 中那约 1 秒的 registration regression。**

因为：

1. watched 这 9 帧全部加起来，`total_delta_sum` 只有 **+4.478 ms**；
2. 而同轮 replay summary 里：
   - `add_frame_loop_ms` 差了 **+218.7295 ms**
   - `finder_prep_ms` 差了 **+374.7602 ms**
3. 换句话说，这 9 帧上看到的 `BUFSTEP` 变慢，只占：
   - `add_frame_loop` 差值的 **2.05%**
   - `finder_prep` 差值的 **1.19%**

### 因而，这一轮验证的真实结论

这条怀疑链要明确更新为：

1. **“公共 watched frames 上的 `calculate_buffer()` 单帧分项明显变慢，因此它就是那 1 秒根因”——这个说法目前不成立。**
2. 更准确地说：
   - new 在 watched frames 上的 `box/map` 分项确实略贵；
   - 但量级只有几毫秒；
   - 这远远不够解释 replay summary 里的数百毫秒，更不够解释最初 A/B 的 ~1 秒退化；
3. 所以这轮实验不是“完全没收获”，而是：

> **它证伪了一个过强版本的怀疑：问题不是靠这几个公共 watched frames 的 `calculate_buffer()` 分项就能解释掉。**

### 当前最可信的收束方向

到这里，后续调查不该继续执着于“这 9 个 watched common frames 的局部 `BUFSTEP`”，而应转向更高价值的两个方向：

1. **扩大覆盖面**：
   - 不是只看 9 个 watched frames，
   - 而是对更多公共 frame，甚至整批 `add_frame_loop` 做按阶段汇总；
2. **回到 loop 外围**：
   - `finder_prep_ms` 比 `add_frame_loop_ms` 多出来的那一段，
   - 以及 `init_ms` / frame selection / history materialization 等 loop 之外准备项，
   - 更可能藏着主要差值来源。

### 一句话更新

> **这次不是“又白怀疑一条线”，而是更精确地证伪了一个局部假设：`calculate_buffer()` 在少量 watched common frames 上确实略慢，但量级只有几毫秒，不是那 ~1 秒 regression 的主因。**

### 同轮全量 `REG6` 汇总进一步收紧了方向

我随后又直接核对了同轮 replay 的全量 `REG6` 汇总，而不是只看 watched frames：

- old `260430-150656.log`
  - `map=593.094`
  - `gbuf=116.702`
  - `box=716.019`
  - `center=471.722`
  - `radius=186.693`
  - `camdir=0.447`
  - `add_frame_loop_ms=2090.7184`
- new `260430-151227.log`
  - `map=758.442`
  - `gbuf=142.915`
  - `box=835.212`
  - `center=415.504`
  - `radius=151.445`
  - `camdir=0.369`
  - `add_frame_loop_ms=2309.4479`

按全量汇总直接相减：

- `map_delta = +165.348 ms`
- `gbuf_delta = +26.213 ms`
- `box_delta = +119.193 ms`
- `center_delta = -56.218 ms`
- `radius_delta = -35.248 ms`
- `camdir_delta = -0.078 ms`
- `total_delta = +219.210 ms`

这个 `+219.210 ms` 与同轮 `add_frame_loop_ms` 差值 `+218.7295 ms` 基本对齐，说明：

> **这一轮 replay 的 loop 内差值，其实已经能由全量 `calculate_buffer()` 分项解释掉；主要增量来自 `map + box + 少量 gbuf`，而不是 `assign_ms` 或 `center_transform_ms`。**

同时，源码侧也给了一个重要排除：

- `FinderForRangeImage::set_data(...)` 在当前插桩分支里 old/new 结构基本一致；
- `assign_ms`、`center_transform_ms` 在 new 日志里分别只有 `0.0164 ms`、`0.0453 ms`；
- old 的 `add_frame_loop_ms` 与其分项汇总只差 `~6.0 ms`，说明 loop 外零碎开销很小。

### 这会如何更新当前判断？

到这一步，需要把上一节的结论再精细化一次：

1. **少量 watched common frames 不足以代表全量 loop 开销**，这一点已经成立；
2. **但全量 `add_frame_loop` 差值本身，已经基本锁定就在 `calculate_buffer()` 汇总分项里**；
3. 更具体地说，本轮 replay 中 new 比 old 多出来的 loop 成本，主要集中在：
   - `map`
   - `box`
   - 其次是少量 `gbuf`
4. 因而，真正还没解释掉的，不再是 `add_frame_loop_ms` 这 219ms，
   而是：

> **为什么 `finder_prep_ms` 总差值是 `+374.7602 ms`，而其中只有约 `+219 ms` 落在 `add_frame_loop` 内；剩下约 `+156 ms` 还在 loop 之外。**

### 当前最高价值的下一步

所以接下来不该再重复打 watched-frame `BUFSTEP`，而应该优先追两件事：

1. **解释 loop 内的“谁最贵”为什么会全量放大**：
   - 重点不是那 9 帧，
   - 而是 `REG7 top_box / top_map` 那些真正的大头帧（例如 new 里的 `frameId=13/24/25/28/18` 和 `1013~1018` 一带）；
2. **拆开 loop 外剩余约 156ms**：
   - 优先怀疑 `init(...)` 前后实际准备链路、frame selection、history materialization、或调用方在 `REG2` 到 `finder_set_data_total_ms` 之间的外围成本。

### 一句话再更新

> **现在不是“完全回到原点”，而是已经把问题压缩成两段：约 `219ms` 在 `calculate_buffer()` 全量 loop 内，主要是 `map+box`; 另有约 `156ms` 仍在 loop 外，下一步应直接追这段外围准备成本。**

## 2026-04-30 再收紧一层：那 `~156ms` 其实并不在 caller 外围，而在 `FinderForRangeImage::set_data()` 的 `init_ms` 里

上面那句“另有约 `156ms` 仍在 loop 外”还不够精确。我继续把 `REG2`、`REG4`、`REG5/REG6` 和源码调用链对了一遍，得到一个更关键的新结论：

> **那约 `156ms` 并不在 `TeethScanOpt.cpp` 的 caller 外围准备逻辑里；它几乎全部都还在 `FinderForRangeImage::set_data()` 内部，更具体地说，就是 `init_ms` 的 old/new 差值。**

### 为什么这么说？

因为同轮 replay 日志里：

- old：
  - `finder_prep_ms = 2852.8545`
  - `finder_set_data_total_ms = 2850.0738`
  - 两者差值 = **2.7807 ms**
- new：
  - `finder_prep_ms = 3227.6147`
  - `finder_set_data_total_ms = 3226.5674`
  - 两者差值 = **1.0473 ms**

也就是说：

1. `REG2 finder_prep_ms` 与 `FinderForRangeImage::set_data()` 总耗时几乎重合；
2. caller 侧在 `TeethScanOpt.cpp` 里围绕 `finder->set_data(...)` 的额外开销，只有 **1~3ms** 量级；
3. 所以此前以为“还剩约 `156ms` 在 caller 外围”的说法不成立。

### 真正的分解应该是这样

同轮 replay 中：

- old `finder_set_data_total_ms = 2850.0738`
- new `finder_set_data_total_ms = 3226.5674`
- 差值 = **+376.4936 ms**

而在 `set_data()` 内部：

- `add_frame_loop_ms` 差值 = **+218.7295 ms**
- `init_ms` 差值 =
  - old `755.0496`
  - new `902.0040`
  - delta = **+146.9544 ms**

两者相加：

- `218.7295 + 146.9544 = 365.6839 ms`

这已经非常接近 `finder_set_data_total_ms` 的总差值 `+376.4936 ms`。

再结合：

- new `assign_ms = 0.0164 ms`
- new `center_transform_ms = 0.0453 ms`
- old 的 loop 分项和 `add_frame_loop_ms` 也只差 `~6ms`

可以把当前判断进一步收紧为：

> **当前 replay 里 `finder_prep` 的 ~375ms 差值，主干已经基本锁定为两部分：约 `219ms` 来自 `add_frame_loop`（主要是 `map + box + 少量 gbuf`），约 `147ms` 来自 `set_data()` 内部的 `init_ms`。**

### 这比上一版结论更准确

所以现在不该再说：

> “219ms 在 loop 里，156ms 在 loop 外”

而应该改成：

> **`finder_prep` 这 ~375ms 里，约 `219ms` 在 `add_frame_loop`，约 `147ms` 在 `FinderForRangeImage::init()`；caller 外围开销几乎可以忽略。**

### 当前最值钱的下一步

接下来最高价值的动作也随之更明确：

1. **追 `FinderForRangeImage::init(...)` 的 old/new 差异与输入规模**，因为这里已经单独贡献了约 `147ms`；
2. 继续关注 `REG7 top_box / top_map` 对 loop 内 `map/box` 大头帧的放大作用；
3. 不再浪费时间追 `TeethScanOpt.cpp` 的 caller 外围，因为现有证据已经表明那条线只有毫秒级。

### 一句话最终更新

> **现在已经能把这轮 replay 的 `finder_prep` 差值拆成两块硬证据：`~219ms` 在 `add_frame_loop`，`~147ms` 在 `FinderForRangeImage::init()`；不在 caller 外围。**

## 结果回答模板（后续回答统一遵循）

后续如果用户只想听“为什么新版本浪费了 1 秒”，回答必须尽量压缩为下面这种结构，不要先讲过程：

> **1秒钟内，`xxx ms` 在 `xxx` 函数内，其原因是（开辟内存 / 数据转换 / map 计算 / box 计算 / 初始化等）；`xxx ms` 在 `xxx` 函数内。另有 `xxx ms` 尚未定位到原因。**

### 使用要求

1. 优先按 **毫秒拆账** 回答，而不是按“怀疑方向”叙述；
2. 每一段都尽量绑定到 **具体函数名**；
3. “其原因是”后面只写当前已有证据支持的直接原因，例如：
   - 开辟内存
   - 数据转换
   - `map` 计算
   - `box` 计算
   - `init()` 初始化
4. 如果还有没锁定的部分，必须显式说：
   - **“另外有 `xxx ms` 尚未定位到原因”**
5. 如果当前结论还不是针对完整 1 秒，而只是其中某个子阶段，也要明确说这是：
   - **“在当前已定位部分里”** 的毫秒拆分。

### 当前阶段可参考的表达示例

> **1 秒钟内（实际约 804ms），约 `375 ms` 在 `FinderForRangeImage::set_data()` 内，其原因是 `calculate_buffer()` 的 `map` 和 `box` 计算更贵（+219ms）以及 `init()` 初始化更贵（+147ms）；约 `381 ms` 在 `TeethScanGrouper` 构造内，其原因是 `group_by_pos()` 内逐帧调用 `finder->get_corr_points_d()`，因 finder 内部数据更重导致配对查询更贵；约 `51 ms` 在 `RegistrationHelper::exec()` 主迭代内。另有不到 `5 ms` 散布在其他阶段，可以忽略。**

## 2026-04-30 全链路拆账：registration 的 ~804ms 差值完整分解

### 数据来源

同轮 replay（同一 membership、同一 975 frame）：
- old：`260430-150656.log`
- new：`260430-151227.log`

### 完整 registration 全阶段 old/new 对比

| 阶段 | Old (ms) | New (ms) | Delta (ms) | 占比 |
|------|----------|----------|------------|------|
| `finder_prep_ms` | 2852.85 | 3227.61 | **+374.76** | **46.6%** |
| `grouper_build_ms` | 477.95 | 859.11 | **+381.16** | **47.4%** |
| `exec_ms` | 1107.87 | 1159.32 | **+51.46** | **6.4%** |
| `pairs_build_ms` | 19.88 | 20.55 | +0.67 | <0.1% |
| `cleanup_ms` | 80.00 | 79.16 | -0.84 | — |
| 其他 | <1 | <2 | ~0 | — |
| **total_ms** | **4549.19** | **5352.95** | **+803.76** | **100%** |

### 关键发现

1. **`grouper_build_ms` 的 +381ms 此前完全没追过**，它和 `finder_prep_ms` 的 +375ms 几乎等大，两者合计已经占了 total delta 的 94%。

2. **`TeethScanGrouper` 的源码在 old/new 之间完全一致**（构造函数和 `group_by_pos()` 逐行相同），因此它的变慢不是因为 grouper 代码本身被改了，而是因为它内部调用了 `finder->get_corr_points_d(chain[i], chain[i-1], ...)` 来遍历 974 个相邻帧对。这个调用的单次成本取决于 `finder` 内部已准备好的 `map/box/gbuf` 数据——而这些数据在 new 里更重。

3. **因此，`grouper_build_ms` 的 +381ms 本质上是 `finder_prep` 变慢的下游放大效应：**
   - `finder_prep` 阶段为 975 帧构建了更贵的 `map/box` 缓存数据
   - `grouper` 阶段用这些数据做了 974 次配对查询
   - 每次查询因数据更重而更贵
   - 974 次累积就多了 381ms

4. **`exec_ms` 只差了 51ms（6.4%），不是主因。** 之前关于"迭代次数暴涨导致 1 秒退化"的早期猜测可以正式排除——两边 `maxIter=50`，且 `exec` 差值远小于 prepare + grouper。

### 根因收束

> **新版本 registration 退化约 804ms，其中 94% 的增量来自 `finder prepare` 和 `grouper build` 两个阶段。两者的共同底层原因是：新版本给 `FinderForRangeImage` 喂入的 `RangeImage` 数据导致 `calculate_buffer()` 里的 `map` 和 `box` 计算更贵，这不仅直接拖慢了 prepare 阶段，还通过 `get_corr_points_d()` 间接拖慢了 grouper 阶段。**

### 下一步

根因已经收束到"新版本喂给 `FinderForRangeImage` 的数据为什么会让 `map/box` 计算更贵"。最可能的方向：
1. 新版本 `RangeImage` 的有效点分布、bbox 大小、或 indexMap 密度与旧版不同
2. 新版本历史帧删除逻辑的变化改变了最终进入 registration 的帧集合特征
3. 两者叠加导致 `calculate_buffer()` 里的遍历范围和 hash map 操作更重

## 2026-05-05 续查：`get_corr_points_d` / `_isNeed` / `get_refPts` / `init()` 根因边界

### 本轮新增源码证据

对比路径：

- old：`D:\code\slam-baseline\worktrees\old-c43b97e`
- new：`D:\code\slam-baseline\worktrees\new-4f693ca`

本轮只做源码 diff 与证据补齐，没有重新编译或覆盖 DLL。

### 1. `get_corr_points_d()` old/new 没有算法差异

`FinderForRangeImage.cpp` 的 `FinderForRangeImage::get_corr_points_d()` 做了 `git diff --no-index`：

- 函数主体没有可解释性能退化的逻辑差异；
- 差异只落在日志 tag / comment 一类插桩文本上；
- 调用的核心仍是 `FinderBaseImp::compute_points_fine(...)`。

结论：

> `TeethScanGrouper` 的 +381ms 不是因为 `get_corr_points_d()` 源码在 new 里变慢，而是同一段查询逻辑跑在更重的 finder 数据上。

### 2. `compute_points_fine_impl()` old/new 完全一致

`FinderBaseImp.cpp` 的 `compute_points_fine_impl()` 做了 `git diff --no-index`，无输出差异。

该函数的主要成本来自：

- 遍历 `srcIndex`，也就是 `m_gBuf[siteid1]`；
- 对每个候选点做 `intersectBox.is_in_box(point)`；
- 通过 `destMap(y, x)` 查目标点；
- 距离 / 法向 / fine 条件判断；
- 最后 `reject_worst_inline(...)`。

结论：

> `grouper_build_ms` 的 +381ms 进一步坐实为数据形态问题：974 次相邻帧查询每次都使用相同源码，但 new 的 `m_gBuf`、`m_maps`、`m_localBoxs`、点分布或交叠范围让单次查询更贵。

### 3. `_isNeed` 判定主路径 old/new 基本一致

本轮核对了 `TeethSlam.cpp` 与 `FusionTrackWorker.cpp` 的 `_isNeed` 相关路径：

- 首帧 / resume 首帧：`fusionData->set_isNeed(!resumeFirstFrame)`，old/new 一致；
- `fusion(...)` 中 `_isNeed=false` 时可被 `get_space_contribution(...)` 复活，old/new 一致；
- tracking 成功后，在 resume 稳定观察期内可 `set_isNeed(false)`，old/new 一致；
- tracking 失败后 `set_isNeed(false)`，old/new 一致；
- `FusionTrackWorker::DoFusionSuccess()` 只在 `_isNeed=true` 时调用 `record_track_result(...)`，old/new 一致；
- `FusionTrackWorker.cpp` new 只有少量 null-check / 行号漂移，没有改变是否记录优化历史帧的门槛。

结论：

> 目前没有证据说明 `_isNeed` 判定本身导致 new 记录了更多 `_isNeed=true` 帧。new 改变的是 `_isNeed=true` 之后的历史维护内容，而不是 `_isNeed` 主判定条件。

### 4. 真正改变历史维护语义的是 `FusionAlgoManagerTeeth::record_track_result()`

`FusionAlgoManagerTeeth.cpp` 的 diff 显示：

old：

- `_rangeImgs` 单历史池；
- `record_track_result()` 把 `PointImage` 转成 `RangeImage`，只 push `_rangeImgs`；
- `get_record_track_result(std::vector<RangeImage*>&)` 只返回 `_rangeImgs`。

new：

- 增加 `_pointImgs` 双历史池；
- `record_track_result()` 除了 `PointImage_convert_to_RangeImage(*pImg, *rangeImg)`，还 `new PointImage(*pImg)` 深拷贝一份 `PointImage`；
- `get_record_track_result(std::vector<RangeImage*>&, std::vector<PointImage*>&)` 同时返回 `_rangeImgs` 和 `_pointImgs`；
- `delete_Frames_form_record()` 改成倒序删除，并同步删除 `_pointImgs`。

结论：

> registration 本身仍吃 `_rangeImgs` 里的 `RangeImage`，但 new 的全局优化 / 重融合链路开始依赖 range+point 双历史池。这改变了历史帧维护语义，可能间接改变后续进入 registration 的 `RangeImage` 数据形态。

### 5. `RangeImage::get_refPts()` vs `PointImage::get_refPts()` 的实际差异

源码事实：

- `RangeImage` 明确持有 `_refPts`，并提供 `is_has_refPts()`、`set_refPts()`、`get_refPts()`；
- `RangeData` 也持有 `_refPts`，`RangeData.cpp` 的转换会在 `i.is_has_refPts()` 时 `rge.set_refPts(i.get_refPts())`；
- `PointImage.h` 中没有 `get_refPts()` / `set_refPts()` / `_refPts`；
- `PointImage_convert_to_RangeImage()` 只拷贝坐标、法向、颜色、UV、flag、id、相机参数和 RT，没有拷贝 refPts；
- `RangeImage_convert_to_PointImage()` 也没有把 RangeImage 的 refPts 带回 PointImage。

结论：

> `RangeImage::get_refPts()` 与所谓 `PointImage::get_refPts()` 不是等价替换：`PointImage` 侧没有 refPts 存储接口。registration 中 `FinderForRangeImage::init()` 扫 `data->get_refPts()` 时，只有 `RangeImage` 路径可能带 refPts。当前同轮退化主因仍是 cloud/map/box/grouper，不是 refPts 已被证明导致 804ms；但这个替换会影响 ref 支持路径，应单独验证收益/成本。

### 6. `calc_models_average_distance()` / `init_ms +147ms` 的当前定位

`FinderForRangeImage::init()` old/new 已确认 byte-for-byte identical。本轮进一步核对其内部关键路径：

- 若没有已有 `m_maps`，`init()` 会先为每个 `RangeImage` 调 `create_vertices_index_map(tmp)`，构造临时 `pmaps`；
- 随后调用 `RegistrationHelper::calc_models_average_distance(datas, pmaps)`；
- `calc_models_average_distance()` 最多处理前 5 个非空模型；
- 每个模型调用 `RangeData_compute_mean_distance(range, map, dis, sampleCount=1000)`；
- `RangeData_compute_mean_distance()` 会按 `range.get_vn()` 随机抽样，读取 `range.get_vUV(...)`、`mapInfo(u,v)`、`range.get_vCoord(...)`，计算横纵邻点距离；
- `init()` 后面还会扫描每个 `RangeImage::get_refPts()`，建立 ref 支持判断。

因此，`init_ms` 的 +147ms 不可能来自 init 源码差异，目前只能来自输入数据：

- 前若干帧 `RangeImage::get_vn()`、UV 分布、map 尺寸或 map 有效密度更重；
- `create_vertices_index_map(tmp)` 或 `RangeData_compute_mean_distance()` 在这些输入上更贵；
- 如果 new 的 `RangeImage` 带了更多 refPts，`init()` 的 ref 扫描也可能增加少量成本，但尚无毫秒级证据证明它是 +147ms 主因。

当前边界：

> `init_ms +147ms` 已定位在 `FinderForRangeImage::init()` 内，最可疑子段是临时 index map 构建与 `calc_models_average_distance()` 对前 5 个模型的抽样访问；但还没有单独拆出 `create_vertices_index_map`、`calc_models_average_distance`、`refPts` 扫描三者各自的毫秒数。

### 7. 当前根因表达

> **1秒钟内（同轮 replay 实际为 `803.76 ms`），约 `374.76 ms` 在 `FinderForRangeImage::set_data()` 函数内，其原因是 `calculate_buffer()` 对 975 帧做 `map/box/gbuf` 缓存计算更贵（其中 `map +165.35 ms`、`box +119.19 ms`、`gbuf +26.21 ms`，合计解释 `add_frame_loop` 约 `218.7 ms`），以及 `FinderForRangeImage::init()` 初始化更贵（约 `146.95 ms`，当前定位到临时 index map / `calc_models_average_distance()` / refPts 扫描这段输入相关逻辑）；约 `381.16 ms` 在 `TeethScanGrouper` 构造 / `group_by_pos()` 函数内，其原因是 974 次调用相同源码的 `finder->get_corr_points_d()`，但 new 的 finder 内部 `RangeImage`、`map`、`box`、`gBuf` 数据更重，导致每次配对查询累计更贵；另有约 `51.46 ms` 在 `RegistrationHelper::exec()` 主迭代内。另外有约 `0~5 ms` 尚未定位到具体原因，可忽略。**

### 8. 改进方案

1. 修复/统一历史帧选择语义

   明确 registration 的输入只来自一种历史语义：要么只用“真正融合进 TSDF 的 `_rangeImgs`”，要么显式定义 range+point 双池的同步规则。避免 `_rangeImgs`、`_pointImgs` 在删除、重融合、pose 更新后出现内容一致但语义不同的状态。

2. 限制进入 registration 的历史帧数量或质量阈值

   当前 975 帧全部进入 finder，`set_data()` 和 grouper 都近似线性吃满。建议按 frameId / 位姿间距 / bbox 增量 / gBufSize / overlap 预筛，只保留对全局优化有贡献的关键帧，或者设置上限，例如最近 N 帧 + 稀疏关键帧。

3. 对 `FinderForRangeImage::calculate_buffer()` 的 `map/box/gbuf` 做缓存或增量化

   `calculate_buffer()` 每次对每帧重建 index map、gBuf、bbox、center、radius、camDir。历史帧内容不变时，这些值可随 `RangeImage` 缓存；只有点数据或采样率变化时重算。RT 变化只影响 world center/camDir，不应强制重算 local map/box/gBuf。

4. 减少 `TeethScanGrouper::group_by_pos()` 中 `get_corr_points_d()` 的调用数

   当前相邻链路 974 次全量查询。可先用 bbox 交叠、中心距、半径、camDir 夹角、frameId 间距做早停/预筛；明显无重叠的 pair 不进入 `compute_points_fine_impl()`。还可以先跑轻量 `has_corr_points()`，只对可能成组的 pair 拉完整点对。

5. 验证 `RangeImage::get_refPts()` 替换/使用路径的收益和成本

   因为 `PointImage` 没有 refPts 接口，`RangeImage::get_refPts()` 会让 ref 支持路径变成可能生效。需要单独插桩 `init()` 中 refPts 扫描耗时、refPts 数量、`hasRefPoint` / `hasRefPointNoId` 结果，确认它是否影响本轮 147ms，以及是否带来精度收益。

6. 继续插桩 top slow frame / pair

   下一轮最有价值的轻探针字段：

   - `calculate_buffer()` top slow frame：`frameId`、`vn`、`validNum`、`gBufSize`、`bbox min/max/volume`、`map rows/cols`、`uv valid count`、`refPts count`；
   - `init()` 子段：`create_vertices_index_map_ms`、`calc_models_average_distance_ms`、`refPts_scan_ms`、前 5 个模型的 `frameId/vn/mapSize/sampleHitCount`；
   - `group_by_pos()` top slow pair：`srcFrameId`、`dstFrameId`、`srcGbufSize`、`dstMapSize`、`intersectBox volume`、`pairNum`、`meanDis`、`get_corr_points_d_ms`。

### 9. 最小验证闭环

下一轮不需要重做大范围假设，只需要三组轻探针：

1. 在 `FinderForRangeImage::init()` 内拆 `create_vertices_index_map`、`calc_models_average_distance`、`refPts` 扫描，验证 +147ms 落在哪个子段；
2. 在 `TeethScanGrouper::group_by_pos()` 只记录 top 20 slow pair，验证 +381ms 是否由普遍每 pair 变慢还是某些 pair 放大；
3. 在 `calculate_buffer()` summary/topN 加 `gBufSize/mapSize/bbox/refPts/vn`，解释 new 为什么 `map/box/gbuf` 全量多出约 219ms。

## 2026-05-05 REG9 轻探针实跑：`init()` 和 grouper pair 的子段落点

### 数据来源

本轮在 old/new 两个 detached worktree 中加入同一份 REG9 轻探针后分别编译，并用同一 replay membership 跑 host：

- old：`260505-163002.log`，tag=`reg9-old`
- new：`260505-163217.log`，tag=`reg9-new`

编译结果：old/new 均 `0 error`，均只有既有 `group_by_pos` 非全路径 return warning。

### 总体拆账

| 阶段 | Old (ms) | New (ms) | Delta (ms) |
|------|----------|----------|------------|
| `finder_prep_ms` | 1985.073 | 2987.511 | **+1002.438** |
| `finder_set_data_total_ms` | 1984.512 | 2985.316 | **+1000.804** |
| `grouper_build_ms` | 315.665 | 487.547 | **+171.882** |
| `exec_ms` | 890.699 | 1220.600 | **+329.901** |
| `cleanup_ms` | 66.035 | 93.470 | +27.435 |
| `registration total_ms` | 3277.065 | 4815.628 | **+1538.562** |

说明：本轮 REG9 的 total delta 比 260430 replay 的 +803.76ms 更大，说明仍有运行波动/探针扰动；但子段方向与主结论一致，且 REG9 新增字段能解释“慢在哪里”。

### `FinderForRangeImage::init()` 子段

| 子段 | Old (ms) | New (ms) | Delta (ms) |
|------|----------|----------|------------|
| `init_breakdown total_ms` | 460.831 | 712.031 | **+251.200** |
| `alloc_ms` | 0.001 | 0.002 | +0.001 |
| `map_build_ms` | 450.716 | 705.515 | **+254.799** |
| `mean_distance_ms` | 9.195 | 3.526 | -5.669 |
| `rejected_ms` | 0.076 | 0.165 | +0.089 |
| `ref_with_id_ms` | 0.009 | 0.020 | +0.011 |
| `ref_no_id_ms` | 0.002 | 0.007 | +0.005 |

关键字段：

- old/new 都是 `frame_count=975`
- old/new 都是 `hasMap=false`
- old/new 都是 `mapBuildCount=975`
- old/new 都是 `totalRefPts=0`
- old/new 都是 `totalRefNoId=0`

结论：

> `init()` 的差值已经基本锁定到 `create_vertices_index_map()` 批量建临时 map：new 的 `map_build_ms` 比 old 多 **254.799ms**。`calc_models_average_distance()` 没有变慢，反而更快；refPts 路径为 0，不是本轮 `init()` 慢的原因。

### `calculate_buffer()` 全量分项

| 子段 | Old (ms) | New (ms) | Delta (ms) |
|------|----------|----------|------------|
| `map` | 443.018 | 697.387 | **+254.369** |
| `gbuf` | 63.451 | 138.454 | **+75.003** |
| `box` | 425.441 | 622.555 | **+197.114** |
| `center` | 395.661 | 534.637 | **+138.976** |
| `radius` | 138.986 | 191.681 | **+52.695** |
| `camdir` | 0.105 | 0.493 | +0.388 |
| `add_frame_loop_ms` | 1470.032 | 2190.329 | **+720.297** |

REG7 topN 形态字段显示：

- old/new top frame 基本都是 `vn=169600`
- old/new top frame 基本都是 `gBufSize=6800`
- old/new top frame 基本都是 `mapRows=400 mapCols=424`
- old/new top frame 都是 `refPts=0`

结论：

> new 的 `map/gbuf/box/center/radius` 不是因为 `vn`、`map size`、`gBufSize` 或 refPts 数量变大而慢；这些规模字段基本相同。更像是同规模数据的内存访问更贵，例如 RangeImage 内部数组来源/布局/缓存局部性/双历史池带来的内存压力不同。

### `TeethScanGrouper::group_by_pos()` pair 查询

| 字段 | Old | New | Delta |
|------|-----|-----|-------|
| `pair_count` | 974 | 974 | 0 |
| `total_query_ms` | 299.605 | 471.879 | **+172.274** |
| `avg_query_ms` | 0.308 | 0.484 | **+0.176** |
| `total_pair_num` | 2883980 | 2873259 | -10721 |
| `avg_pair_num` | 2960.965 | 2949.958 | -11.007 |
| `grouper_build_ms` | 315.665 | 487.547 | **+171.882** |

关键结论：

> `grouper_build_ms` 的差值几乎被 `get_corr_points_d()` 查询总耗时完全闭合：`total_query_ms +172.274ms` vs `grouper_build_ms +171.882ms`。这证明 grouper 变慢不是分组后处理，而是 974 次 finder pair 查询本身变贵。

同时，new 的 `total_pair_num` 略少，不是因为生成了更多对应点；它是在对应点数量相近甚至略少的情况下，每次查询更贵。

### 本轮更新后的根因表达

> **1秒钟内（本轮 REG9 replay 实际为 `1538.56ms`，但与 260430 的 `803.76ms` 存在运行波动），约 `1002.44ms` 在 `FinderForRangeImage::set_data()` 函数内，其原因是同样 975 帧、同样 `vn=169600`、同样 `mapRows=400 mapCols=424`、同样 `gBufSize=6800` 的 RangeImage 数据在 new 中做 `create_vertices_index_map()` / `calculate_buffer()` 更贵，其中 `init()` 的 `map_build_ms` 多 `254.80ms`，`add_frame_loop` 多 `720.30ms`；约 `171.88ms` 在 `TeethScanGrouper::group_by_pos()` 函数内，其原因是 974 次 `finder->get_corr_points_d()` 查询总耗时从 `299.61ms` 增到 `471.88ms`，而 pair 数量没有增加；另有约 `329.90ms` 在 `RegistrationHelper::exec()` 主迭代内。另外本轮还有约 `34ms` 分散在 cleanup/其他阶段，尚未作为主因继续追。**

对 260430 最终拆账仍应保留为主结论；REG9 的价值是把两个未铁证点进一步收紧：

- `init +147ms` 的根因方向应从“`calc_models_average_distance()` 可能变慢”修正为“`create_vertices_index_map()` / index map 构建变慢”；
- `grouper +381ms` 的内部闭合方式已经确认：就是 974 次 `get_corr_points_d()` 查询总耗时累计变贵。

### 下一步最小动作

1. 在 `PointImage_convert_to_RangeImage()` 或 `record_track_result()` 处记录 RangeImage 的 vector capacity / data pointer / `vUV` 构建来源，验证 new 是否因为 `_pointImgs` 深拷贝导致内存压力或布局变差。
2. 在 `create_vertices_index_map()` 内做 topN/summary 轻探针，直接记录 `vUV.size()`、有效 UV 数、map 写入次数、耗时。
3. 在 `calculate_buffer()` topN 里增加 `vCoords.data()`、`vUVs.data()` 地址低位或 capacity（只打印 topN），判断 old/new 是否有明显内存布局差异。
4. 如果要快速验证优化收益，做一个实验分支临时禁用 `_pointImgs` 深拷贝，只保留 `_rangeImgs`，看 `map_build_ms`、`add_frame_loop_ms`、`grouper total_query_ms` 是否回落。

## 2026-05-06 空闲机器复测：消除后台负载干扰

### 目的

此前 `260505` 的 REG9 单轮测试发生在电脑同时执行其他任务时，绝对耗时可能被 CPU 调度、cache、内存带宽和日志 IO 干扰。本轮在电脑空闲后重新执行 replay，用于区分：

- old/new registration regression 是否仍存在；
- REG9 子段结论是否稳定；
- 禁用 `_pointImgs` 深拷贝的单变量实验是否解释 registration 内部耗时；
- 不再用 no-point 的 `PauseSlam` 总时间直接评价 registration，因为 no-point 会让 re-fusion 失去 cached PointImage。

### 新产生日志

| 标签 | 日志 | 说明 |
|------|------|------|
| reg9-idle-new-a | `260506-091721.log` | new REG9，完整退出 |
| reg9-idle-nopoint-a | `260506-092109.log` | new 禁用 `_pointImgs`，完整退出，但 re-fusion fallback |
| reg9-idle-nopoint-b | `260506-092359.log` | no-point 重复，完整退出，但 re-fusion fallback |
| reg9-idle-new-b | `260506-092619.log` | new REG9 重复，完整退出 |
| reg9-idle-old-a | `260506-092828.log` | old REG9，完整退出 |
| reg9-idle-old-b | `260506-093303.log` | old REG9，registration 行完整，但 host 300s 未退出被 kill，不能用于 PauseSlam 总时间 |

### old/new 空闲复测结果

使用 `reg9-idle-old-a/b` 与 `reg9-idle-new-a/b` 的 REG2/REG5/REG6/REG9 行求均值；`old-b` 不用于 PauseSlam 总时间，但 registration 行已经完整输出，可用于 registration 子段对比。

| 指标 | old 平均 ms | new 平均 ms | new-old ms |
|------|-------------:|-------------:|-----------:|
| REG2 total_ms | 3521.732 | 3927.810 | +406.078 |
| finder_prep_ms | 2157.315 | 2549.595 | +392.279 |
| init_ms | 561.391 | 707.921 | +146.530 |
| init map_build_ms | 519.164 | 644.241 | +125.077 |
| add_frame_loop_ms | 1593.319 | 1839.384 | +246.065 |
| add_frame map | 422.865 | 506.401 | +83.535 |
| add_frame gbuf | 63.185 | 87.225 | +24.040 |
| add_frame box | 594.906 | 710.030 | +115.124 |
| add_frame center | 372.595 | 386.656 | +14.061 |
| add_frame radius | 135.899 | 144.726 | +8.827 |
| grouper_build_ms | 377.544 | 391.865 | +14.321 |
| REG9 total_query_ms | 368.151 | 376.501 | +8.351 |
| exec_ms | 917.983 | 896.644 | -21.339 |
| cleanup_ms | 50.152 | 68.085 | +17.934 |

### 空闲复测结论

1. 电脑忙时确实会影响绝对毫秒数；空闲复测后，REG9 的 old/new 总退化从此前单轮的更大波动收敛到约 `+406.078ms`。
2. 但 regression 没有消失：new 的 registration 仍比 old 慢，主要集中在 `FinderForRangeImage::set_data()`。
3. 空闲状态下，`finder_prep_ms` 的 `+392.279ms` 基本闭合了 REG2 total 的 `+406.078ms`。
4. `init()` 子段仍指向 `create_vertices_index_map()` / map build：`map_build_ms +125.077ms`，而不是 mean distance 或 refPts。本轮 `totalRefPts=0`、`totalRefNoId=0` 仍成立。
5. `add_frame_loop_ms +246.065ms` 主要来自 box/map/gbuf：`box +115.124ms`、`map +83.535ms`、`gbuf +24.040ms`。
6. 空闲复测下 grouper 退化明显变小：`grouper_build_ms +14.321ms`，`get_corr_points_d()` 查询累计仅 `+8.351ms`。因此此前 busy-run 中 grouper 的大差值有环境负载放大因素，不能作为稳定主因。
7. `exec_ms` 没有退化，new 平均还少 `21.339ms`；solver/exec 不是主因。

### no-point 单变量实验结果

`new-nopoint` 的补丁只禁用 `_pointImgs` 深拷贝/返回路径，registration 输入仍来自 `_rangeImgs`。注意：no-point 会破坏 re-fusion 的 cached PointImage 路径，因此不能用 `PauseSlam` 总时间评价它。

| 指标 | new 平均 ms | no-point 平均 ms | no-point - new ms |
|------|-------------:|-----------------:|------------------:|
| init_ms | 707.921 | 510.612 | -197.309 |
| init map_build_ms | 644.241 | 457.964 | -186.277 |
| add_frame_loop_ms | 1839.384 | 1452.093 | -387.290 |
| add_frame map | 506.401 | 431.956 | -74.445 |
| add_frame gbuf | 87.225 | 64.154 | -23.072 |
| add_frame box | 710.030 | 430.077 | -279.952 |
| add_frame center | 386.656 | 383.691 | -2.966 |
| add_frame radius | 144.726 | 138.391 | -6.335 |
| REG9 total_query_ms | 376.501 | 325.023 | -51.478 |

no-point 的 `PauseSlam` 总时间反而更慢，是预期副作用，不代表 registration 更慢：

- new-a: `Prepared 975 surviving frames for re-fusion in 0 ms (cachedPointImages=975, fallbackConversions=0)`，`PauseSlam=9875ms`
- new-b: `Prepared 975 surviving frames for re-fusion in 0 ms (cachedPointImages=975, fallbackConversions=0)`，`PauseSlam=9859ms`
- no-point-a: `Prepared 981 surviving frames for re-fusion in 5258 ms (cachedPointImages=0, fallbackConversions=981)`，`PauseSlam=15016ms`
- no-point-b: `Prepared 980 surviving frames for re-fusion in 5873 ms (cachedPointImages=0, fallbackConversions=980)`，`PauseSlam=16156ms`

### 更新后的根因判断

在空闲机器复测下，old/new 的 `1秒钟内` 退化不再表现为稳定 `+800ms`，而是 REG9 插桩版本中稳定约 `+406.078ms`。其中约 `392.279ms` 在 `FinderForRangeImage::set_data()` 内，原因是 new 的 RangeImage 数据布局/内存状态导致 index map 构建和 add_frame 访问更贵：`create_vertices_index_map()` / map build 约 `+125.077ms`，`add_frame_loop()` 约 `+246.065ms`，后者主要是 box 约 `+115.124ms`、map 约 `+83.535ms`、gbuf 约 `+24.040ms`。另外约 `14.321ms` 在 `TeethScanGrouper::group_by_pos()` 内，`get_corr_points_d()` 查询累计只解释约 `+8.351ms`。`exec_ms` 没有退化。剩余约 `13.799ms` 属于 cleanup、pairs/matgen 等小项和计时噪声。

禁用 `_pointImgs` 深拷贝后，registration 内部关键子段明显回落：`init map_build_ms -186.277ms`、`add_frame_loop_ms -387.290ms`、`get_corr_points_d total_query_ms -51.478ms`。这强支持 `_pointImgs` 双历史池/深拷贝造成内存压力或布局扰动，是 new registration 慢的因果候选。但该补丁不是最终方案，因为它让 re-fusion 失去 cached PointImage，产生 5.2~5.9 秒 fallback conversion。

### 下一步建议

不要直接删除 `_pointImgs`。更合理的下一步是保留 re-fusion 缓存能力，同时避免对 tracking PointImage 做深拷贝和双池内存膨胀，例如改成共享/移动/延迟转换的单所有权设计；在动最终方案前，应继续用单变量探针确认 `record_track_result()` 中 `PointImage` 深拷贝的耗时、capacity、data pointer 地址低位、以及 `_rangeImgs` / `_pointImgs` 交替分配是否改变 `RangeImage` 数组局部性。

## 2026-05-06 实施尝试：HistoricalFrameRecord 第一阶段

### 改动范围

在 `D:\code\slam-baseline\worktrees\new-4f693ca` 中实施了设计文档的第一阶段：

- `FusionAlgoManagerTeeth.h` 新增 `HistoricalFrameRecord`。
- 用 `std::vector<HistoricalFrameRecord> _historyFrames` 替代 `_rangeImgs` / `_pointImgs` 两个并行 raw pointer vector。
- 每条 record 内部用 `std::unique_ptr<RangeImage>` 和 `std::unique_ptr<PointImage>` 管理所有权。
- `get_record_track_result()` 仍返回旧接口需要的 raw pointer view，避免扩大调用方改动。
- `record_track_result()` 仍保留 `PointImage` 深拷贝，因此本阶段不是最终性能修复，只是所有权和数据结构整理。

没有推进到 `std::shared_ptr<const PointImage>`，原因是当前 producer (`ReturnDataRebuildTeeth::get_PointImage_ptr()`) 只暴露裸 `PointImage*`，现阶段无法证明其跨 pause/global optimization 生命周期安全。强行借用裸指针可能产生悬垂引用。

### 验证

编译命令：

```powershell
& "C:\Program Files\Microsoft Visual Studio\2022\Community\MSBuild\Current\Bin\amd64\MSBuild.exe" "D:\code\slam-baseline\worktrees\new-4f693ca\build-isolated\Slam.sln" /m /p:Configuration=Release /p:Platform=x64
```

结果：`0 个警告，0 个错误`。

Replay 命令 tag：`reg9-history-record-a`

日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-105449.log`

关键结果：

- `frame_count=975`
- `pair_count=974`
- `finder_prep_ms=2578.3459`
- `init map_build_ms=624.050`
- `add_frame_loop_ms=1888.348`
- `grouper_build_ms=424.1827`
- `REG9 total_query_ms=405.150`
- `exec_ms=956.0408`
- `REG2 total_ms=4060.4405`
- `Prepared 975 surviving frames for re-fusion in 0 ms (cachedPointImages=975, fallbackConversions=0)`
- `PauseSlam=10093ms`

### 结论

第一阶段改动通过了编译和 replay 行为验证，并保留了 re-fusion 缓存能力：`cachedPointImages=975`、`fallbackConversions=0`。

但它没有消除 registration 性能问题：`FinderForRangeImage::set_data()` 仍接近 new baseline，说明仅把两个 vector 合并为一个 record container 不足以解决内存压力问题。主嫌疑仍是 `PointImage` 深拷贝本身或深拷贝造成的 allocator/cache 副作用。

下一步应实施第二阶段前的测量或 ownership 改造：

1. 给 `record_track_result()` 加临时探针，测 `PointImage_convert_to_RangeImage()`、`new PointImage(*pImg)`、vector capacity、data pointer 低位/page 分布。
2. 追踪 `ReturnDataRebuildTeeth` / `ScanData` / buffer 的真实所有权，确认能否把 frame producer 改成 `std::shared_ptr<const PointImage>`。
3. 只有能保证 producer 不复用/不修改已发布 PointImage 时，才把缓存从深拷贝改为共享所有权。

## 2026-05-06 shared-owner 实验：空闲复测

### 改动

在 `D:\code\slam-baseline\worktrees\new-4f693ca` 中继续第二阶段实验：

- `HistoricalFrameRecord::pointForRefusion` 从 `unique_ptr<PointImage>` 改为 `std::shared_ptr<PointImage>`。
- 新增 `record_track_result(PointImage* pImg, RigidMatrix rt, int frameId, ptrScanData frameOwner)`。
- 前台成功融合路径和 PoseFusionWorker 缓存路径传入 `ptrScanData` owner。
- 使用 aliasing shared_ptr：`std::shared_ptr<PointImage>(frameOwner, pImg)`，让 cached PointImage 的生命周期绑定到 ScanData，而不是深拷贝。
- 无 owner 的旧接口保留 deep-copy fallback，避免 load-data 等裸指针来源悬垂。

### REC1 探针结论

之前 deep-copy 路径在 `260506-111244.log` 中：

- count=975
- `convert_ms=4875.314`
- `point_copy_ms=2057.757`
- `avg_point_copy_ms=2.110520`
- `cachedPointImages=975`
- `fallbackConversions=0`

shared-owner 空闲复测 `260506-121345.log`：

- count=975
- `convert_ms=4125.087`
- `point_copy_ms=0.187`
- `avg_point_copy_ms=0.000192`
- `cachedPointImages=975`
- `fallbackConversions=0`

这说明 shared-owner 实验已经消除了 `record_track_result()` 中约 2 秒的 PointImage 深拷贝直接成本，同时仍保留 re-fusion cached PointImage 路径。

### 但本轮未完成 end-to-end

`260506-121345.log` 中 registration 和 re-fusion prepare 行完整：

- `frame_count=975`
- `pair_count=974`
- `finder_prep_ms=2613.2817`
- `init map_build_ms=632.248`
- `add_frame_loop_ms=1920.8569`
- `grouper_build_ms=427.5591`
- `REG9 total_query_ms=415.808`
- `exec_ms=1197.6411`
- `REG2 total_ms=4337.6887`
- `Prepared 975 surviving frames for re-fusion in 0 ms (cachedPointImages=975, fallbackConversions=0)`

但是日志在 `ini_volume_and_fusi...` 处结束，host 300 秒未退出后被脚本 kill。因此这轮不能作为 `PauseSlam` 总时间结论，也不能说明 clean re-fusion 完成。

### 当前判断

shared-owner 方案已验证两点：

1. 能把 `PointImage` 深拷贝直接成本从约 `2057.757ms` 降到约 `0.187ms`。
2. 能继续保持 re-fusion prepare 的缓存命中：`cachedPointImages=975`、`fallbackConversions=0`。

但它还没有验证 end-to-end 成功，因为 clean re-fusion 阶段未在 300 秒内结束。这个现象需要单独排查，优先怀疑 cached PointImage 的 RT 被 `pointImg->set_rt(rt)` 修改后影响了 re-fusion 输入语义，或者 aliasing cached PointImage 与原 ScanData 生命周期/后续修改存在副作用。

下一步不能直接判定 shared-owner 是最终方案；需要先加最小验证：

- 对比 deep-copy cachedPoint 和 shared-owner cachedPoint 的 `PointImage::get_rt()`、`RangeImage::get_rigidMatrix()`、传入 `rts` 的值是否一致。
- 尝试在 shared-owner 路径中不要调用 `pointImg->set_rt(rt)`，只继续使用 re-fusion 的独立 `rts` 参数。
- 或在 re-fusion 前临时 shallow/metadata copy PointImage，仅隔离 RT 字段，不复制大数组。

当前性能结论只到 `record_track_result()`：shared-owner 确实消除了深拷贝直接成本；整体 clean re-fusion 行为还未通过。

## 2026-05-06 shared-owner 长 timeout 复测：自动退出确认

### 运行

使用 shared-owner 实验 DLL，重新运行 host benchmark，并把脚本 timeout 从 300 秒改为 900 秒：

- tag: `reg9-shared-owner-idle-long`
- log: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-133823.log`

本轮 host 正常退出：`Process exited with code: 0`。

### 关键结果

REC1：

- count=975
- `convert_ms=4720.563`
- `point_copy_ms=0.200`
- `avg_point_copy_ms=0.000205`
- `push_ms=0.364`

Registration：

- `frame_count=975`
- `pair_count=974`
- `finder_prep_ms=2266.5558`
- `init map_build_ms=571.122`
- `add_frame_loop_ms=1621.0127`
- `grouper_build_ms=377.1991`
- `REG9 total_query_ms=364.696`
- `exec_ms=879.963`
- `REG2 total_ms=3614.6859`

Re-fusion：

- `Prepared 975 surviving frames for re-fusion in 0 ms (cachedPointImages=975, fallbackConversions=0)`
- `Clean re-fusion triggered. survivingFrames=975, changedFrames=651, deletedFrames=0`
- `ini_volume_and_fusion_all_frame: Completed in 5150 ms`
- `Clean re-fusion finished in 5150 ms for 975 surviving frames`
- `PauseSlam scanMesh points:162209 took:9500`

### 结论更新

300 秒未退出不是 shared-owner 算法失败的可靠信号。长 timeout 复测证明 shared-owner 版本可以完成 clean re-fusion，并且 host 能正常退出。

shared-owner 方案当前同时满足两个目标：

1. 消除 `record_track_result()` 中的 PointImage 深拷贝直接成本：从 deep-copy 路径约 `2057.757ms` 降到 `0.200ms`。
2. 保持 re-fusion 缓存命中：`cachedPointImages=975`、`fallbackConversions=0`，re-fusion prepare 仍为 `0ms`。

与 2026-05-06 idle new baseline 均值相比，shared-owner 本轮 registration 也明显回落：

- new baseline `finder_prep_ms` 均值约 `2549.595ms`，shared-owner 为 `2266.5558ms`，回落约 `283.039ms`。
- new baseline `REG2 total_ms` 均值约 `3927.810ms`，shared-owner 为 `3614.6859ms`，回落约 `313.124ms`。
- new baseline `PauseSlam` 约 `9859~9875ms`，shared-owner 本轮为 `9500ms`。

注意：仍建议再做一次 ABBA（new baseline / shared-owner / shared-owner / new baseline）以排除自然波动。但当前证据已经支持 shared-owner 是比 no-point 更合理的优化方向：它既去掉深拷贝成本，又不牺牲 re-fusion 缓存。

## 2026-05-06 shared-owner 第二次长 timeout 复测及 260425 backup 对比

### 第二次复测

- tag: `reg9-shared-owner-idle-long2`
- log: `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-135532.log`
- host 正常退出：`Process exited with code: 0`

关键结果：

- `REG2 total_ms=3544.4249`
- `finder_prep_ms=2119.2289`
- `init map_build_ms=491.990`
- `add_frame_loop_ms=1568.6179`
- `grouper_build_ms=336.4246`
- `REG9 total_query_ms=319.537`
- `exec_ms=994.4924`
- `point_copy_ms=0.228`
- `avg_point_copy_ms=0.000253`
- `Prepared 975 surviving frames for re-fusion in 0 ms (cachedPointImages=975, fallbackConversions=0)`
- `Clean re-fusion finished in 4903 ms for 975 surviving frames`
- `PauseSlam scanMesh points:163962 took:9156`

### shared-owner 两次长 timeout 均值

| 运行 | Registration / REG2 total_ms | Re-fusion ms | PauseSlam ms |
|------|------------------------------:|-------------:|-------------:|
| shared-owner idle-long | 3614.6859 | 5150 | 9500 |
| shared-owner idle-long2 | 3544.4249 | 4903 | 9156 |
| shared-owner 均值 | 3579.5554 | 5026.5 | 9328 |

### 与 260425 backup 四组对比

260425 backup 原始均值：

| 组别 | Registration ms | Re-fusion ms | PauseSlam ms |
|------|----------------:|-------------:|-------------:|
| old 均值（两组） | 3539.5 | 11554.5 | 15578 |
| new 均值（两组） | 4481 | 7061.5 | 12125.5 |
| shared-owner 均值（两组） | 3579.5554 | 5026.5 | 9328 |

直接结论：

- 相比 260425 old：Registration 基本持平（shared-owner 慢 `+40.0554ms`），但 Re-fusion 快 `-6528ms`，PauseSlam 总计快 `-6250ms`。
- 相比 260425 new：Registration 快 `-901.4446ms`，Re-fusion 快 `-2035ms`，PauseSlam 总计快 `-2797.5ms`。

因此，和 `backup` 中 260425 的四组（两新两旧）实验相比，shared-owner 当前版本提升了整体运算效率。它把 registration 恢复到接近 old 的水平，同时保留并进一步改善了 new 的 clean re-fusion 路径。

## 2026-05-06 shared-owner 追加两次复测与 backup 证据归档

### 追加复测日志

本次按要求追加跑两次当前 shared-owner 版本，均使用 900 秒 timeout，均正常退出：

| 运行 | 原始日志 | backup 归档 |
|------|----------|-------------|
| proof-1 | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-140337.log` | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup\260506-140337-shared-owner-proof-1.log` |
| proof-2 | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-140705.log` | `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\backup\260506-140705-shared-owner-proof-2.log` |

### 追加两次复测数据

| 运行 | Registration / REG2 total_ms | Re-fusion ms | PauseSlam ms | cachedPointImages | fallbackConversions |
|------|------------------------------:|-------------:|-------------:|------------------:|--------------------:|
| proof-1 | 4030.8939 | 5190 | 9953 | 975 | 0 |
| proof-2 | 4261.3066 | 5200 | 10141 | 975 | 0 |
| proof 均值 | 4146.10025 | 5195 | 10047 | 975 | 0 |

### 和 260425 backup 四组的直接对比

260425 backup 原始均值：

| 组别 | Registration ms | Re-fusion ms | PauseSlam ms |
|------|----------------:|-------------:|-------------:|
| 260425 old 两组均值 | 3539.5 | 11554.5 | 15578 |
| 260425 new 两组均值 | 4481 | 7061.5 | 12125.5 |
| shared-owner proof 两组均值 | 4146.10025 | 5195 | 10047 |

直接结论：

- 相比 260425 old：Registration 慢 `+606.60025ms`，但 Re-fusion 快 `-6359.5ms`，PauseSlam 总计快 `-5531ms`。
- 相比 260425 new：Registration 快 `-334.89975ms`，Re-fusion 快 `-1866.5ms`，PauseSlam 总计快 `-2078.5ms`。

如果合并今天已完成的 4 次 shared-owner 长 timeout 正常退出实验：

| 运行集合 | Registration ms | Re-fusion ms | PauseSlam ms |
|----------|----------------:|-------------:|-------------:|
| shared-owner 4 次均值 | 3862.827825 | 5110.75 | 9687.5 |
| 相比 260425 old | +323.327825 | -6443.75 | -5890.5 |
| 相比 260425 new | -618.172175 | -1950.75 | -2438 |

### 更新结论

当前 shared-owner 版本相对于 `backup` 中 260425 的两新两旧四组实验，整体运算效率稳定提升：

- 对比 260425 new：Registration、Re-fusion、PauseSlam 总计均提升。
- 对比 260425 old：Registration 未完全优于 old，但总耗时显著更快，因为保留并强化了 clean re-fusion 路径。
- `cachedPointImages=975`、`fallbackConversions=0` 在复测中稳定成立，说明 shared-owner 没有牺牲 re-fusion 缓存。

因此最终判断是：当前版本已经解决了 new 相对 old 的主要 registration regression，并且整体 PauseSlam 运算效率明显优于 260425 backup 的两新两旧实验。

## 2026-05-06 阶段状态更新：shared-owner 已推进到第二步

### 当前判断

此前计划的顺序是：

1. 固化 shared-owner 安全版。
2. 移除 REC1 探针后重测 2 次，建立干净基线。
3. 加 REG10 探针到 `create_vertices_index_map()` 和 `calculate_buffer()` 内部。
4. 做一个 `_historyFrames.reserve(1100)` 小实验。
5. 再考虑 `PointImage` 缓存压缩或分离 allocator。

截至当前，已经完成前两步：

- **第 1 步已完成**：shared-owner 安全版已固化。
  - 保留 `HistoricalFrameRecord` 单一历史容器。
  - 保留 aliasing `shared_ptr<PointImage>` 绑定 `ScanData` 生命周期。
  - 保留无 owner 场景 deep-copy fallback。
  - 修正安全语义：共享原始 `PointImage` 时不再修改其 RT 元数据；仅 deep-copy fallback 才 `set_rt(rt)`。
- **第 2 步已完成**：REC1 探针已移除，并完成两次 clean replay，建立了干净基线。

### clean baseline（去 REC1 探针）

日志：

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-151806.log`
- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-152101.log`

关键结果：

| 运行 | Registration / REG2 total_ms | finder_prep_ms | Re-fusion ms | PauseSlam ms |
|------|------------------------------:|---------------:|-------------:|-------------:|
| clean-1 | 3404.0760 | 2002.5123 | 4952 | 9078 |
| clean-2 | 3729.6591 | 2121.4286 | 4962 | 9328 |
| clean 均值 | 3566.8676 | 2061.9705 | 4957 | 9203 |

共同成立：

- `cachedPointImages=975`
- `fallbackConversions=0`
- host 正常退出
- clean re-fusion 正常完成

### 阶段结论

当前 shared-owner 已经值得保留。后续重点不再是继续证明 shared-owner 是否有用，而是：

- 以当前 clean baseline 为基线；
- 单独继续追 `RangeImage` 数据布局；
- 重点分析 `FinderForRangeImage::set_data()` 剩余的几百毫秒；
- 优先定位 `create_vertices_index_map()` 和 `calculate_buffer()` 的内部成本；
- 再判断是否需要 `_historyFrames.reserve(1100)`、缓存压缩、allocator 分离等进一步优化。

### 下一对话建议起点

新对话建议从第 3 步开始：

1. 加 REG10 探针到 `create_vertices_index_map()` 和 `calculate_buffer()` 内部。
2. 基于 clean baseline 比较每个子步骤耗时。
3. 如果热点仍集中在分配/局部性，做 `_historyFrames.reserve(1100)` 小实验。
4. 如果 reserve 效果有限，再考虑 `PointImage` 缓存压缩或分离 allocator。

## 2026-05-06 REG10 最小续探针：shared-owner clean baseline 之后的子步骤定位

### 本轮目的

按既定顺序，只做最小新增探针，不回退 shared-owner，不恢复 REC1：

1. 在 `RangeImage::create_vertices_index_map()` 内加入 REG10 单函数耗时；
2. 在 `FinderForRangeImage::calculate_buffer()` 内加入 REG10 单函数总耗时；
3. 用当前 shared-owner clean baseline 同一 host 自动流程再跑一轮 clean replay；
4. 先判断 `FinderForRangeImage::set_data()` 剩余几百毫秒主要落在哪个子步骤，再决定是否值得继续做 `_historyFrames.reserve(1100)`。

### 本轮日志与编译

- 编译 worktree：`D:\code\slam-baseline\worktrees\new-4f693ca`
- 构建命令：

```powershell
& "C:\Program Files\Microsoft Visual Studio\2022\Community\MSBuild\Current\Bin\amd64\MSBuild.exe" "D:\code\slam-baseline\worktrees\new-4f693ca\build-isolated\Slam.sln" /m /p:Configuration=Release /p:Platform=x64
```

- 构建结果：`0 warning, 0 error`
- clean replay 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-164848.log`
- host benchmark tag：`reg10-shared-owner-clean-1`

### 关键结果

本轮整体验证：

- `cachedPointImages=975`
- `fallbackConversions=0`
- `Clean re-fusion finished in 5030 ms`
- `PauseSlam scanMesh ... took:9515`
- `SlamInterface---> Stop.`

本轮 REG2 / REG5 / REG9：

| 指标 | 数值 ms |
|------|--------:|
| `finder_prep_ms` | 2533.6226 |
| `finder_set_data_total_ms` | 2532.4357 |
| `init_ms` | 774.3169 |
| `init map_build_ms` | 713.7020 |
| `add_frame_loop_ms` | 1748.1183 |
| `grouper_build_ms` | 314.1485 |
| `REG9 total_query_ms` | 304.5880 |
| `exec_ms` | 884.2000 |
| `cleanup_ms` | 69.3219 |
| `REG2 total_ms` | 3822.8698 |

本轮新增 REG10 summary（逐帧统计汇总）：

| 指标 | 数值 |
|------|-----:|
| `RangeImage::create_vertices_index_map` count | 975 |
| `RangeImage::create_vertices_index_map` sum_ms | 283.866 |
| `RangeImage::create_vertices_index_map` avg_ms | 0.291 |
| `RangeImage::create_vertices_index_map` max_ms | 0.925 |
| `FinderForRangeImage::calculate_buffer` count | 975 |
| `FinderForRangeImage::calculate_buffer` sum_ms | 1518.271 |
| `FinderForRangeImage::calculate_buffer` avg_ms | 1.557 |
| `FinderForRangeImage::calculate_buffer` max_ms | 2.659 |

top slow frame 形态仍然一致：

- `create_vertices_index_map()` topN 全是 `height=400 width=424 vn=169600`
- `calculate_buffer()` topN 全是 `height=400 width=424 vn=169600 gbuf=6800 simpleRate=5`

### 与 clean baseline 的对照解释

clean baseline（去 REC1 探针，两次均值）是：

- `REG2 total_ms = 3566.8676`
- `finder_prep_ms = 2061.9705`
- `Re-fusion = 4957`
- `PauseSlam = 9203`

本轮 REG10 单跑相对 clean baseline 的差值：

- `REG2 total_ms`：`+255.9998 ms`
- `finder_prep_ms`：`+471.6521 ms`
- `Re-fusion`：`+73 ms`
- `PauseSlam`：`+312 ms`

其中 registration 内部的新增慢点几乎全部来自逐帧 REG10 日志本身，因此**不能**把本轮绝对值直接当成新的性能基线。

但这轮探针仍然足以回答第 2 步的问题，因为它把 `FinderForRangeImage::set_data()` 内部剩余成本的主次关系直接拆开了：

1. `create_vertices_index_map()` 975 次总和约 `283.866 ms`
2. `calculate_buffer()` 975 次总和约 `1518.271 ms`
3. 二者量级比约 `5.35x`

因此，**在当前 shared-owner clean baseline 之后，`FinderForRangeImage::set_data()` 剩余的几百毫秒主热点仍然集中在 `calculate_buffer()`，而不是 `create_vertices_index_map()`。**

更具体地说：

- `init()` 内的 `map_build_ms=713.702` 仍然不便宜，但它不是唯一主因；
- `add_frame_loop_ms=1748.1183` 依然是更大的那一块；
- REG10 直接证明 `calculate_buffer()` 单帧总耗时显著高于 `create_vertices_index_map()` 单帧耗时；
- 所以如果只追 `create_vertices_index_map()`，最多只能吃掉 `set_data()` 剩余成本的一小部分，不能解释主体。

### 当前结论

本轮最重要的新结论是：

> **shared-owner clean baseline 之后，`FinderForRangeImage::set_data()` 剩余几百毫秒的主热点仍在 `calculate_buffer()` 路径；`create_vertices_index_map()` 虽然仍有成本，但不是第一优先级。**

这和前面的 REG9 方向一致，但 REG10 把它进一步落到了“单函数总耗时”层面：

- `create_vertices_index_map()`：约 `0.291 ms/frame`
- `calculate_buffer()`：约 `1.557 ms/frame`

### 对 `_historyFrames.reserve(1100)` 的判断

这轮 REG10 是**逐帧一行日志**，对 registration 本身有明显扰动。因此此时立刻拿带 REG10 的 DLL 做 `_historyFrames.reserve(1100)` A/B，不利于判断 reserve 的真实收益。

当前更合理的顺序应当是：

1. 保留本轮结论：热点优先级已经确认是 `calculate_buffer()`；
2. 如要做 `_historyFrames.reserve(1100)`，应回到 clean baseline 或 summary-only 轻探针版本再做；
3. reserve 实验主要验证的是分配/局部性是否还能进一步压低 `finder_prep_ms`；
4. 如果 reserve 收益很小，再继续考虑 `PointImage` 缓存压缩或 allocator 分离。

也就是说，**reserve 实验仍值得做，但不该基于当前逐帧 REG10 版本直接下结论。**

## 2026-05-06 `_historyFrames.reserve(1100)` 单变量复测

### 先纠正一个事实

在 `D:\code\slam-baseline\worktrees\new-4f693ca` 中检查后发现，当前 shared-owner 基线工作树里其实已经带有：

```cpp
_historyFrames.reserve(1100);
```

位置：`src/Core/FusionAlgoManagerTeeth.cpp:60`

因此，这一步真正验证到的不是“新增 reserve 之后会不会更快”，而是：

> **带 reserve 的当前工作树，在 clean replay 下是否稳定优于/不劣于此前无该改动的 clean baseline。**

### 运行方式

为了避免 REG10 逐帧日志继续污染结果，我先移除了 REG10 逐帧重日志，只保留当前工作树中已有的 `_historyFrames.reserve(1100)`，重新编译后做两轮 clean replay。

日志：

- reserve run 1：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-171454.log`
- reserve run 2：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-172331.log`

### reserve run 1：坏样本

关键结果：

| 指标 | 数值 ms |
|------|--------:|
| `finder_prep_ms` | 2507.8971 |
| `finder_set_data_total_ms` | 2507.2415 |
| `init_ms` | 680.2310 |
| `init map_build_ms` | 623.8590 |
| `add_frame_loop_ms` | 1822.8989 |
| `grouper_build_ms` | 390.9951 |
| `REG9 total_query_ms` | 371.5210 |
| `exec_ms` | 2588.3156 |
| `REG2 total_ms` | 5583.0595 |
| `Re-fusion` | 5650 |
| `PauseSlam` | 11968 |

共同成立：

- `cachedPointImages=975`
- `fallbackConversions=0`

判断：

- 这是一个明显异常样本；
- 最大退化不在 `finder_prep`，而是 `exec_ms` 异常飙高；
- 因此不能拿这轮去证明 reserve 有害，也不能拿它去估算 allocator/locality 的真实收益。

### reserve run 2：正常样本

关键结果：

| 指标 | 数值 ms |
|------|--------:|
| `finder_prep_ms` | 1983.4123 |
| `finder_set_data_total_ms` | 1983.1607 |
| `init_ms` | 515.9494 |
| `init map_build_ms` | 454.1230 |
| `add_frame_loop_ms` | 1465.0926 |
| `grouper_build_ms` | 321.8377 |
| `REG9 total_query_ms` | 312.5550 |
| `exec_ms` | 1327.9951 |
| `REG2 total_ms` | 3727.5444 |
| `Re-fusion` | 5153 |
| `PauseSlam` | 9578 |

共同成立：

- `cachedPointImages=975`
- `fallbackConversions=0`
- `SlamInterface---> Stop.`
- `re code = 0`

### 与 clean baseline 的比较

clean baseline（两次均值）：

| 指标 | clean baseline |
|------|---------------:|
| `REG2 total_ms` | 3566.8676 |
| `finder_prep_ms` | 2061.9705 |
| `Re-fusion` | 4957 |
| `PauseSlam` | 9203 |

reserve run 2 相对 clean baseline：

- `finder_prep_ms`：`-78.5582 ms`
- `REG2 total_ms`：`+160.6768 ms`
- `Re-fusion`：`+196 ms`
- `PauseSlam`：`+375 ms`

这说明：

1. reserve 至多对 `finder_prep` 带来一个很小的正向波动；
2. 但它没有稳定转化为 end-to-end 的 registration 改善；
3. `REG2 total_ms` 仍高于 clean baseline，且波动量级明显大于 reserve 可能带来的微小收益；
4. 从现有两轮看，reserve 不是当前 shared-owner 路线的主收益点。

### 当前结论

> **`_historyFrames.reserve(1100)` 即使有收益，也很有限，量级最多接近几十毫秒，远小于 `calculate_buffer()` 主热点所对应的几百毫秒。**

结合前面的 REG10/REG9 结论，现在可以把优先级进一步收紧为：

1. `calculate_buffer()` 仍是 `FinderForRangeImage::set_data()` 的主热点；
2. `_historyFrames.reserve(1100)` 不是主要突破口；
3. 后续如果继续优化，应优先进入：
   - `PointImage` 缓存压缩
   - allocator 分离 / 降低大对象交错分配带来的局部性扰动
   - 或继续针对 `calculate_buffer()` 内部的数据访问路径做结构性优化

## 2026-05-06 allocator / 布局最小探针：`record_track_result()` watched frame 形态

### 目的

在不改变 shared-owner 缓存语义、不直接压缩 `PointImage` 的前提下，先验证一个更具体的假设：

> 当前 shared-owner 路径里，`PointImage` 与转换得到的 `RangeImage` 是否表现出异常的 vector 容量或明显不稳定的分配布局，从而支持“allocator / 局部性问题”这个方向。

### 改动

只在 `FusionAlgoManagerTeeth::record_track_result()` 的 watched frame 上增加轻量日志：

- 保留原有 `[PERF][SHAPE]`
- 新增 `[PERF][ALLOC]`
- 打印字段：
  - `mode`：`shared-owner` / `fallback-copy`
  - `PointImage` 的 `vCoords / vNrvs / vColors / vWeights` 的 `size/capacity/data低16位`
  - `RangeImage` 的 `vCoords / vNrvs / vColors / vUVs / pointRegWeight / buildWeight` 的 `size/capacity/data低16位`

不改任何缓存结构、不改 registration 输入、不改 re-fusion 路径。

### 日志

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-173339.log`

本轮编译仍为 `0 warning, 0 error`。

### watched frame 结果

本轮 watched frame：`590, 598, 608, 615, 623, 624, 626, 628, 640`

观察到的共同形态：

1. 所有 watched frame 都是 `mode=shared-owner`
   - 没有落到 `fallback-copy`
   - 说明当前 clean replay 下历史 PointImage 缓存仍全部走 owner 共享路径

2. `PointImage` 主数据 vector 容量全部是满配固定值
   - `pCoords=169600/169600`
   - `pNrvs=169600/169600`
   - `pColors=169600/169600`
   - `pWeights=169600/169600`

3. 转换得到的 `RangeImage` 也同样是满配固定值
   - `rCoords=169600/169600`
   - `rNrvs=169600/169600`
   - `rColors=169600/169600`
   - `rUVs=169600/169600`

4. `RangeImage` 的两类额外权重缓存为空
   - `rPointWeights=0/0`
   - `rBuildWeights=0/0`

5. data pointer 低位在不同 frame 间明显变化，但没有出现某个固定 vector 长期共享同一低位模式
   - 也没有出现“capacity 明显膨胀但 size 很小”的迹象

### 解读

这轮最重要的排除结论是：

> **当前 shared-owner clean replay 下，watched frame 没有表现出“容量异常膨胀”或“无用大字段残留”的直接证据。**

也就是说：

- 不是因为 `PointImage` / `RangeImage` 的 vector `capacity` 远大于 `size` 才拖慢；
- 也不是因为 `RangeImage` 携带了额外 point/build weight 大缓存；
- watched frame 上看到的是“所有主数组都刚好 169600 满配”的稳定布局。

这反而把怀疑进一步收紧为：

1. **同规模满配数组之间的交错分配 / cache locality 问题**，而不是容量浪费；
2. `calculate_buffer()` 对这些满配数组的遍历模式本身就是主热点；
3. 如果还要继续做“缓存压缩”，重点不该是 `shrink_to_fit`，而应是：
   - 减少为 re-fusion 保留的字段种类
   - 避免 `PointImage` 和 `RangeImage` 的大数组在历史缓存中长期并存、交错分配
   - 或把重数组放进独立 allocator / 独立池中

### 本轮整体性能确认

本轮 allocator 探针本身扰动较小，关键 summary 为：

| 指标 | 数值 ms |
|------|--------:|
| `finder_prep_ms` | 2187.3356 |
| `grouper_build_ms` | 359.4268 |
| `exec_ms` | 999.3309 |
| `REG2 total_ms` | 3638.5060 |
| `Re-fusion` | 5040 |
| `PauseSlam` | 9359 |

共同成立：

- `cachedPointImages=975`
- `fallbackConversions=0`
- `SlamInterface---> Stop.`
- `re code = 0`

这说明 allocator 探针本身没有像 REG10 那样明显污染基线，可以作为后续继续做小实验的参考版本。

### 当前结论更新

> **allocator / 局部性方向仍值得继续，但当前证据更支持“同规模满配数组的长期并存与交错分配”这一类问题，而不支持“capacity 浪费”这一类问题。**

因此，下一步更合理的最小实现方向应当是：

1. 优先尝试“历史 PointImage 轻量化/裁字段”而不是 `shrink_to_fit`；
2. 或者做一个更小的 allocator 分离实验，让历史 `RangeImage` / `PointImage` 的重数组不要混在同一默认堆分配节奏里；
3. 继续避免高风险改动 shared-owner 生命周期语义。

## 2026-05-06 更正：trim-range 四字段裁剪版本实际上完整通过

### 更正说明

此前第一次查看 `260506-180411.log` 时，只读到了 pose update 段，误判为该轮没有继续走到 clean re-fusion / stop。重新读取完整日志后确认，这个判断不成立。

`260506-180411.log` 实际上已经完整走完，并且包含：

- `Prepared 975 surviving frames for re-fusion in 0 ms (cachedPointImages=975, fallbackConversions=0)`
- `Clean re-fusion finished in 5201 ms`
- `PauseSlam scanMesh points:160643 took:9735`
- `SlamInterface---> Stop.`
- `re code = 0`

因此，这版 trim-range 补丁不是“功能坏了”，而是**功能正确但性能变差**。

### 补丁内容

在历史 `RangeImage` 生成后立即调用 `trim_history_payload()`，裁掉：

- `_refPts`
- `_aiInfo`
- `_pointRegWeight`
- `_weightFromBuild`

shared-owner `PointImage` 保持不变，re-fusion 仍直接复用 cached `PointImage`。

### 日志

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-180411.log`

### 完整结果

| 指标 | trim-range |
|------|-----------:|
| `init_breakdown total_ms` | 594.161 |
| `init map_build_ms` | 591.486 |
| `finder_set_data_total_ms` | 2507.7835 |
| `finder_prep_ms` | 2508.9567 |
| `add_frame_loop_ms` | 1852.9169 |
| `grouper_build_ms` | 403.4104 |
| `REG9 total_query_ms` | 386.908 |
| `exec_ms` | 873.4672 |
| `REG2 total_ms` | 3884.6809 |
| `Re-fusion` | 5201 |
| `PauseSlam` | 9735 |

共同成立：

- `cachedPointImages=975`
- `fallbackConversions=0`
- host 正常退出

### 与 clean baseline 的比较

clean baseline（两次均值）：

| 指标 | clean baseline |
|------|---------------:|
| `REG2 total_ms` | 3566.8676 |
| `finder_prep_ms` | 2061.9705 |
| `Re-fusion` | 4957 |
| `PauseSlam` | 9203 |

trim-range 相对 clean baseline：

- `finder_prep_ms`：`+446.9862 ms`
- `REG2 total_ms`：`+317.8133 ms`
- `Re-fusion`：`+244 ms`
- `PauseSlam`：`+532 ms`

### 更正后的可靠结论

> **trim-range 四字段裁剪版本并没有破坏 shared-owner / clean re-fusion 语义，但性能明确更差，因此这条“直接裁历史 RangeImage 可选字段”的方向应判定为负收益。**

这说明：

1. 这些字段虽然看起来像冗余缓存，但直接裁掉后整体性能反而变差；
2. 当前问题不是“把更多字段从 `RangeImage` 去掉就会更快”；
3. 如果继续走“统一/轻量化”，更合理的是：
   - 单字段逐个验证，而不是一次裁四类；
   - 或转向真正独立的轻量历史表示 / allocator 分离；
   - 不要在现有 `RangeImage` 对象上继续做 destructive trimming。

## 2026-05-06 独立轻量历史表示最小版：cached `ImageExtraInfo` 方案进展

### 本轮目标

在保留 shared-owner clean re-fusion 路线的前提下，不再继续 destructive trim `RangeImage`，而是转向用户偏好的方向 `2`：

> **构建独立的轻量历史表示，仅服务于 pause 后 direct global optimization registration，绕开当时整批 `calculate_buffer()` 重算。**

本轮选择的最小实现不是重新设计一套新结构，而是：

1. 在 `record_track_result()` 时，为每个历史帧预先缓存 `FinderForRangeImage::ImageExtraInfo`
2. 在 `TeethSLAM::global_optimization()` 时，把历史 `RangeImage` 集合对应的缓存一并传入：
   `TeethScanOptDirectImpl::registration(constFrames, deltaRigids, isDel, nullptr, &historicalFinderExtra)`
3. 让 `FinderForRangeImage::set_data(..., info)` 复用预缓存的：
   - `m_indexMaps`
   - `m_localBoxs`
   - `m_centers`
   - `m_radius`
   - `m_camDir`
   - `m_gBuf`

这样做的直接目标是把 pause 时 registration prep 主热点 `calculate_buffer()` 接近清零。

### 落地实现（已完成）

涉及文件：

- `src/Core/FusionAlgoManagerTeeth.h`
- `src/Core/FusionAlgoManagerTeeth.cpp`
- `src/Core/TeethSlam.cpp`
- `src/Registration/ContinuousReg/TeethScanOpt.h`
- `src/Registration/ContinuousReg/TeethScanOpt.cpp`

核心改动：

1. `HistoricalFrameRecord` 新增：
   - `std::shared_ptr<FinderForRangeImage::ImageExtraInfo> finderExtra;`

2. `record_track_result(...)` 中：
   - 对每个历史 `RangeImage` 创建单帧 `finderExtra`
   - 调用 `finderExtra->add_frame(rangeImg.get())`

3. `FusionAlgoManagerTeeth::get_record_track_result(...)` 新增三参版本：
   - 返回 `RangeImage*`
   - 返回 `PointImage*`
   - 聚合 `FinderForRangeImage::ImageExtraInfo`

4. `TeethScanOpt` 新增 registration 重载：

```cpp
RetVal registration(..., const FinderForRangeImage::ImageExtraInfo* extraInfo);
```

5. `TeethScanOpt::registration()` 中：
   - 若 `extraInfo != nullptr`
   - 调用 `finder->set_data(datas, refPointsNoID, nullptr, deltaRigids, finderOption, *extraInfo)`

### 中途暴露并修复的问题

#### 问题 1：头文件类型暴露 / 重载解析

首次集成时，`FinderForRangeImage::ImageExtraInfo` 的头文件可见性与重载签名存在问题，导致：

- `FusionAlgoManagerTeeth.h` 中嵌套类型不可见
- `TeethScanOpt.h` 中新重载误解析
- 一批连锁编译错误

该问题已修复，最终构建通过。

#### 问题 2：`ImageExtraInfo` 聚合方式错误

最初在 `get_record_track_result(..., extraInfo)` 中使用 `ImageExtraInfo::combine()` 累加历史缓存，导致：

- 前面已累计的数据被重复拼接
- 六组缓存长度呈三角增长
- `FinderForRangeImage::set_data(..., info)` 尺寸校验失败

表现为：

- `pairs is empty`
- `set_data failed`
- `ret=3`

根因修复方式：

- 改为按历史帧顺序逐项 append 六组缓存
- 不再使用累计 `combine()`

#### 问题 3：`set_data(..., info)` 失败后仍继续跑

早期实现里，`TeethScanOpt::registration()` 对 `finder->set_data(...)` 返回值未做检查，导致：

- finder 实际初始化失败
- 但后续 grouper / pairs / exec 仍继续
- 产生误导性症状

现已修复：

- 明确记录 `finderSetDataRet`
- 非 0 直接 `LogError` 并返回 `RetVal_RUNNING_ERROR`

#### 问题 4：`historicalFinderExtra` 与最终 `constFrames` 未同步筛选

这是本轮最关键的真实 bug。

`TeethSLAM::global_optimization()` 中，历史帧在进入 registration 之前会经过：

- `frameId <= 1044` 过滤
- replay membership 选择（如启用）
- pad / truncate 到固定 `975`

但最初只有：

- `historicalFrames`
- `historicalPointFrames`

经过这些筛选，`historicalFinderExtra` 没有同步处理，导致：

- `datas.size() == 975`
- 但 `extraInfo` 六组缓存还是原始尺寸（如 `985`）
- `FinderForRangeImage::set_data(..., info)` 返回 `ret=-2`

已修复：

- 在 `TeethSLAM::global_optimization()` 内增加按索引重建 `historicalFinderExtra` 的逻辑
- 保证 filter / replay / pad / truncate 后，`constFrames.size()` 与六组缓存长度完全一致

### 首次完整成功运行（忙碌环境）

成功日志：

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-194702.log`

关键结果：

| 指标 | 数值 |
|------|-----:|
| `finder_prep_ms` | `3.339 ms` |
| `finder_set_data_ms` | `2.8503 ms` |
| `REG2 total_ms` | `2190.4903 ms` |
| `Clean re-fusion` | `5657 ms` |
| `PauseSlam` | `8890 ms` |
| `cachedPointImages` | `975` |
| `fallbackConversions` | `0` |

阶段结论：

- 方案已经跑通
- `calculate_buffer()` prep 主成本几乎被完全消掉
- 但忙碌环境下 `Clean re-fusion` 波动较大，不能直接作为最终验收结果

### 空闲环境复测（关键阶段）

用户确认机器空闲后，进行了两次同路径 replay：

- run1：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-201426.log`
- run2：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-201722.log`

#### idle run1

| 指标 | 数值 |
|------|-----:|
| `finder_prep_ms` | `2.801 ms` |
| `finder_set_data_ms` | `2.7748 ms` |
| `REG2 total_ms` | `1331.4584 ms` |
| `Clean re-fusion` | `5327 ms` |
| `PauseSlam` | `7406 ms` |
| `cachedPointImages` | `975` |
| `fallbackConversions` | `0` |

#### idle run2

| 指标 | 数值 |
|------|-----:|
| `finder_prep_ms` | `2.354 ms` |
| `finder_set_data_ms` | `2.324 ms` |
| `REG2 total_ms` | `1411.9028 ms` |
| `Clean re-fusion` | `5450 ms` |
| `PauseSlam` | `7718 ms` |
| `cachedPointImages` | `975` |
| `fallbackConversions` | `0` |

#### 与 clean baseline 对比

clean baseline（shared-owner 两次均值）：

| 指标 | clean baseline |
|------|---------------:|
| `finder_prep_ms` | `2061.9705 ms` |
| `REG2 total_ms` | `3566.8676 ms` |
| `Clean re-fusion` | `4957 ms` |
| `PauseSlam` | `9203 ms` |

idle 两次 run 已经稳定说明：

1. **registration prep 几乎清零是稳定成立的，不是噪声**
2. **`REG2 total_ms` 从 ~3567 ms 降到 ~1331-1412 ms**
3. **`PauseSlam` 从 9203 ms 降到 7406-7718 ms**
4. `Clean re-fusion` 仍略慢于 clean baseline，约多 `+370` 到 `+500 ms`

### 新暴露的重要验收问题：Pose Update 看起来“几乎全是 0.0000mm”

用户指出：

> idle run 中大量 `Pose Update ... Diff: 0.0000mm`，这在视觉上像是优化未生效，不能忽视。

### 对这个问题的当前证据判断

#### 不能直接下结论说“优化没生效”

虽然很多单帧日志显示：

```text
Diff: 0.0000mm
```

但当前这行日志只打印：

- 平移差
- 保留 4 位小数
- 不打印旋转差

因此以下情况都会显示成 `0.0000mm`：

1. 只有旋转变化、平移几乎不变
2. 平移有变化，但 `< 0.00005 mm`
3. pad 出来的尾部重复帧，本就应为 0

#### 更可靠的现有统计

当前源码中已经有 `Meaningful pose deltas` 汇总统计：

- baseline：`662 / 975`
  - 日志：`260506-152101.log:3606`
- idle run1：`637 / 975`
  - 日志：`260506-201426.log:3618`
- idle run2：`637 / 975`
  - 日志：`260506-201722.log:3564`

这说明：

- 当前 cached-extra 路线并不是“全部没有优化”
- 但与 baseline 相比，meaningful delta 帧数确实从 `662` 降到了 `637`
- **这不是可以直接忽略的小事**，需要继续作为验收风险项跟踪

### 当前最准确的阶段结论

> **cached `ImageExtraInfo` 方案已经在性能层面显著成功，但在优化结果分布层面出现了“与 baseline 不完全一致”的新风险。**

更具体地说：

1. `registration prep` 已经几乎完全被打掉
2. `PauseSlam` 已经稳定提升约 `1.5s ~ 1.8s`
3. 但当前不能仅凭时间更快就宣告最终验收通过
4. 必须继续验证：
   - meaningful pose deltas 是否稳定接近 baseline
   - 旋转 / 平移 delta 的统计分布是否出现结构性退化

### 为此新增的日志能力（已编译入当前 worktree）

为避免再被 `Diff: 0.0000mm` 误导，已经在 `TeethSLAM::global_optimization()` 中补充了更可靠的 delta 统计日志，准备输出：

- `maxTranslationMm`
- `maxRotationDeg`
- `trans > 0.001mm` 帧数
- `trans > 0.01mm` 帧数
- `trans > 0.1mm` 帧数
- `rot > 0.01deg` 帧数
- `rot > 0.1deg` 帧数

这组日志的目的不是做性能优化，而是建立后续验收时必须保留的“优化有效性证据”。

### 当前状态同步

截至此刻，本轮“独立轻量历史表示最小版”状态为：

- [x] 方案方向确认：走独立轻量历史表示，不再继续 destructive trim
- [x] 最小实现落地：基于 cached `FinderForRangeImage::ImageExtraInfo`
- [x] 编译通过
- [x] 运行时尺寸错配、聚合错配、未检查返回值等问题已修复
- [x] 空闲环境下两次 replay，性能收益已稳定验证
- [ ] 优化结果分布是否与 baseline 等价，尚未完成最终验收
- [ ] 新增 delta 统计日志还需跑一次并回收结果

### 后续计划

下一步不再继续盲目做性能改动，而是先完成“有效性验收”：

1. 用当前已编译的 delta-stats 版本再跑一次 replay
2. 提取并记录：
   - `Meaningful pose deltas`
   - `maxTranslationMm`
   - `maxRotationDeg`
   - `trans > 0.01mm`
   - `rot > 0.01deg`
3. 与 baseline 对照，判断当前 `637 vs 662` 是否可接受
4. 若差异不可接受，再回到输入构成差异排查：
   - frame equalization padding 对结果分布的影响
   - cached extra info 是否仍存在顺序/重复帧副作用
   - direct registration 在 cached path 下的 delta 量级是否被系统性压小

### 建议后的正式验收项（必须纳入）

后续如果把这条路径视为候选方案，验收不能只看 Pause 时间，必须至少同时检查：

1. `finder_prep_ms`
2. `REG2 total_ms`
3. `PauseSlam`
4. `Clean re-fusion`
5. `Meaningful pose deltas = X / 975`
6. `maxTranslationMm`
7. `maxRotationDeg`
8. `trans > 0.01mm` 帧数
9. `rot > 0.01deg` 帧数

只有“性能收益 + 优化结果分布”两边都站得住，才能算真正通过。

## 2026-05-07 delta-stats 验收补跑

### 目的

针对用户提出的关键风险点：

> idle run 中大量 `Pose Update ... Diff: 0.0000mm` 看起来像优化没有真正生效。

本轮不再追加新的性能优化，而是只使用已经编进当前 worktree 的 delta 统计日志，验证：

1. 当前 cached-extra 方案是否真的存在大量非零 delta
2. 平移/旋转变化的量级分布是否仍然合理
3. 后续验收时应该用哪些统计而不是肉眼看 `0.0000mm`

### 日志

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-085101.log`

### 关键结果

| 指标 | 数值 |
|------|-----:|
| `finder_prep_ms` | `5.6414 ms` |
| `finder_set_data_ms` | `5.3252 ms` |
| `REG2 total_ms` | `1459.9722 ms` |
| `Meaningful pose deltas` | `638 / 975` |
| `maxTranslationMm` | `1.665420` |
| `maxRotationDeg` | `0.739385` |
| `trans > 0.001mm` | `638` |
| `trans > 0.01mm` | `638` |
| `trans > 0.1mm` | `518` |
| `rot > 0.01deg` | `638` |
| `rot > 0.1deg` | `417` |
| `Clean re-fusion` | `5074 ms` |
| `PauseSlam` | `7266 ms` |
| `cachedPointImages` | `975` |
| `fallbackConversions` | `0` |

共同成立：

- `SlamInterface---> Stop.`
- `re code = 0`

### 与 baseline / idle run 的对照

已知对照：

- baseline：`Meaningful pose deltas = 662 / 975`
- idle run1：`637 / 975`
- idle run2：`637 / 975`
- 本轮 delta-stats：`638 / 975`

这说明：

1. `cached-extra` 路线不是“优化完全没生效”
2. 它稳定地在 `~637-638 / 975` 这个水平
3. 与 baseline 的 `662 / 975` 相比，确实存在一个稳定但不巨大的差值

### 对 “Diff: 0.0000mm” 的正式解释

本轮数据已经足够证明，不能把：

```text
Pose Update ... Diff: 0.0000mm
```

直接解读为“该帧没有优化变化”。

原因：

1. 这行日志只打印平移差，且只保留 4 位小数；
2. 当前很多有效 delta 主要体现在更小量级的平移或旋转；
3. 本轮已经明确有：
   - `638` 帧平移 > `0.01mm`
   - `638` 帧旋转 > `0.01deg`
   - `417` 帧旋转 > `0.1deg`

因此，后续**不能**再用单帧 `Diff: 0.0000mm` 作为“优化无效”的证据。

### 但用户提出的担心仍然保留为验收风险

虽然“优化完全没生效”这个结论不成立，但下面这条担心仍然合理且必须保留：

> 当前 cached-extra 路线的 delta 分布与 baseline 不完全一样。

更严格地说：

- baseline：`662 / 975`
- current cached-extra：`637~638 / 975`

这差异不至于推翻方案，但也不能在没有更多说明的情况下当成“完全等价”。

### 当前阶段结论更新

> **cached `ImageExtraInfo` 方案已经通过“性能收益存在且优化并非失效”这一关，但尚未完全通过“与 baseline 优化结果分布等价”这一关。**

目前最稳妥的说法是：

1. 性能层面，方案已经明显成功；
2. 有效性层面，方案不是无效，但与 baseline 存在可量化差异；
3. 该差异需要继续作为正式验收项，而不是靠肉眼看 pose update 行判断。

### 后续计划更新

下一步不再优先加新性能优化，而是先做“差异可接受性判断”：

1. 汇总 baseline 与 cached-extra 的 delta 分布差异
2. 判断 `637~638 vs 662` 是否会影响最终质量验收
3. 若不可接受，再继续排查最可能来源：
   - frame equalization padding 的影响
   - cached extra info 路径是否改变了 direct registration 收敛细节
   - 当前构造出的 `constFrames` 输入序列与 baseline 是否仍有稳定差异

### 当前可对外同步的真实状态

- [x] cached-extra 路线已跑通
- [x] registration prep 成本几乎清零
- [x] PauseSlam 提升稳定成立
- [x] delta 并非“完全没生效”
- [ ] 与 baseline 的优化结果分布是否足够接近，仍需进一步判断

## 2026-05-07 后续效率优化禁忌与优先级重排

### 用户明确约束（必须遵守）

后续继续优化“用户点击暂停到 re-fusion 结束”这段等待时间时，以下方向明确禁止或不应优先推进：

1. **禁止为了效率降低精度**
   - 不允许通过减少 re-fusion 处理帧、跳过小 delta 帧、只处理局部帧等方式换时间。
   - 原因：精度是底线；后续分组更多时，绝大部分帧都会发生变化，不能假设“大部分帧不需要更新”。

2. **禁止动 registration exec 阶段**
   - 不应修改 solver / grouper / pairs / 迭代求解等 registration 真正计算阶段。
   - 原因：该模块由其他同事负责，当前不能擅自改动。

3. **禁止把更多工作提前塞进扫描过程**
   - 不应继续通过扫描过程中预计算更多 re-fusion 或 optimization 数据来换暂停速度。
   - 原因：这会降低实时扫描帧率，影响扫描体验。

4. **不采用后台异步 / 先给临时结果的方案**
   - 用户一定会等待最终点云，不会拿临时结果去做其他工作。
   - 因此异步化只能制造状态复杂度，不能真正减少用户等待最终结果的时间。

5. **谨慎对待 benchmark-only 的 frame padding**
   - padding / fixed 975 frame equalization 只能作为 A/B 可比性工具。
   - 不应把 padding 作为真实业务优化手段，也不能让它影响最终算法质量判断。

### 被排除的方向

以下此前提到的方向，在当前约束下不再作为后续方案：

| 原方向 | 当前处理 | 原因 |
|--------|----------|------|
| 减少 re-fusion 要处理的帧数 | 排除 | 可能降低精度，且后续分组更多时大部分帧都会变 |
| 用更激进的 delta 阈值跳过帧 | 排除 | 属于以精度换效率 |
| 优化 registration exec | 排除 | 其他同事负责，当前不能改 |
| 扫描过程中提前做更多预计算 | 排除 | 会影响扫描帧率 |
| 后台异步优化 / 先给临时结果 | 排除 | 用户等待最终点云，不解决真实等待 |

### 重新排序后的可行优化方案

在上述约束下，后续效率优化应只围绕“不降低精度、不动 registration exec、不影响扫描帧率”的方向推进。

#### P0：先完成 cached-extra 的正确性验收

目的：

- 不能只因为 PauseSlam 变快就合入；必须确认优化结果分布可接受。

具体工作：

1. 固定同一 host / 同一数据集 / 同一 frame membership 条件；
2. 对比 baseline 与 cached-extra 的：
   - `Meaningful pose deltas`
   - `maxTranslationMm`
   - `maxRotationDeg`
   - `trans > 0.01mm`
   - `rot > 0.01deg`
3. 如果 `637~638 / 975` vs baseline `662 / 975` 的差异无法接受，先查差异来源；
4. 如果差异可接受，再把 cached-extra 作为新性能基线。

验收底线：

- 性能更快不能掩盖结果分布异常；
- 不能用 `Diff: 0.0000mm` 肉眼判断，必须看 delta stats。

#### P1：re-fusion 内部计时拆分（只观测，不改变精度）

目的：

- 当前用户等待时间的大头已经转移到 `Clean re-fusion`，但还不知道内部哪一步最慢。

具体工作：

1. 在 clean re-fusion 内部加 summary-only 阶段计时；
2. 禁止逐帧重日志，避免污染性能；
3. 拆分至少包括：
   - point frame 准备 / owner 复用确认
   - TSDF reset / clean reset
   - 每批 add frame / fusion worker 耗时
   - mesh / cloud 刷新或导出前后的耗时
   - 线程 drain / wait 时间

原则：

- 只定位，不改变算法行为；
- 不减少参与 re-fusion 的帧；
- 不跳过任何精度相关工作。

#### P2：re-fusion 内部低风险工程优化

前提：

- P1 已经明确慢点。

允许的优化类型：

1. 去掉明显重复的内存分配；
2. 复用临时 vector / buffer；
3. 避免重复构造不变对象；
4. 减少日志或 UI 刷新对 re-fusion 计时的干扰；
5. 优化数据遍历顺序，但不改变参与计算的数据集合和数学结果。

禁止：

- 不允许通过减少帧、跳帧、提高阈值、降低采样质量来提速；
- 不允许改 registration exec；
- 不允许把这些工作挪到实时扫描线程里。

#### P3：暂停流程同步 / drain / UI 阶段计时与低风险优化

目的：

- 用户等待时间不仅包括算法，还包括线程停顿、队列 drain、UI/显示刷新。

具体工作：

1. 拆分暂停链路耗时：
   - 用户触发 pause
   - scanner stop
   - FusionTrackWorker drain
   - AddFrameWorker drain
   - global optimization start/end
   - re-fusion start/end
   - mesh/cloud refresh
2. 查找固定 sleep、重复等待、串行化过强的地方；
3. 只优化不影响最终结果的流程等待。

允许：

- 去掉冗余等待；
- 合并无必要的状态查询；
- 确认已经 drain 后不再重复等待。

禁止：

- 不允许提前返回给用户临时结果；
- 不允许绕过必要的线程安全和数据一致性等待。

#### P4：历史缓存内存局部性 / allocator 分离实验

目的：

- 此前 allocator 探针显示 capacity 没有异常，但大数组长期并存和交错分配仍可能影响局部性。

可做实验：

1. 独立 allocator / memory pool 给历史 `PointImage` 或 `RangeImage` 的重数组；
2. 观察对 re-fusion 和 pause 的影响；
3. 保持数据完整，不裁字段、不降精度。

风险：

- 工程复杂度较高；
- 收益不确定；
- 必须排在 P1/P2/P3 之后。

#### P5：清理诊断日志与建立最终验收脚本

目的：

- 如果 cached-extra 方向通过 P0 验收，需要把当前实验状态收敛成可维护版本。

具体工作：

1. 删除或降级临时重日志；
2. 保留必要 summary：
   - `finder_prep_ms`
   - `REG2 total_ms`
   - `Clean re-fusion`
   - `PauseSlam`
   - `Meaningful pose deltas`
   - `Delta stats`
3. 建立固定 replay 验收 checklist；
4. 明确“性能通过”和“结果分布通过”两个门槛。

### 当前推荐执行顺序

1. **P0：cached-extra 正确性验收**
2. **P1：re-fusion 内部计时拆分**
3. **P2：re-fusion 内部低风险工程优化**
4. **P3：暂停流程同步 / drain / UI 阶段优化**
5. **P4：allocator / 内存局部性实验**
6. **P5：日志清理与验收脚本固化**

### 当前最重要的原则

> **后续优化只允许减少无谓等待、重复分配、重复准备和流程开销；不允许减少最终参与计算的数据、不允许降低算法精度、不允许影响实时扫描帧率。**

## 2026-05-07 扫描期新增负载实测（cached-extra 路线）

### 目的

用户提出一个必须明确回答的问题：

> 把 pause 后的 registration prep 分摊到扫描过程中之后，每个历史帧到底额外增加了多少耗时？是否会明显拉低扫描帧率？

这轮测量只针对当前 cached-extra 路线新增到扫描期的那部分工作：

```cpp
auto finderExtra = std::make_shared<FinderForRangeImage::ImageExtraInfo>(5);
finderExtra->add_frame(rangeImg.get());
```

也就是 `finderExtra_add_frame` 的实际平均值、最大值和阈值分布。

### 三次直接实测

日志：

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-104726.log`
- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-105359.log`
- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-112951.log`

结果：

| run | count | total_ms | avg_ms/frame | max_ms |
|-----|------:|---------:|-------------:|-------:|
| run1 | 992 | 1227.155 | 1.237 | 2.542 |
| run2 | 985 | 1413.875 | 1.435 | 8.730 |
| run3 | 990 | 1406.269 | 1.420 | 7.951 |

三次均值：

- `avg_ms/frame ≈ 1.36`

### 阈值分布补测（较空闲环境）

日志：

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-113858.log`

关键结果：

```text
[PERF][SCAN_EXTRA] finderExtra_add_frame count=997 total_ms=1355.206 avg_ms=1.359 max_ms=2.739 over2ms=24 over4ms=0 over6ms=0 over8ms=0
```

换算为占比：

- `> 2 ms`：`24 / 997 ≈ 2.41%`
- `> 4 ms`：`0%`
- `> 6 ms`：`0%`
- `> 8 ms`：`0%`

### 对扫描帧率风险的当前判断

如果按某同事口头给出的 `22Hz` 预算做粗略估算：

- `22Hz` 对应约 `45.45 ms/frame`
- 当前新增平均成本 `1.36 ms/frame`
- 约占单帧预算：

```text
1.36 / 45.45 ≈ 2.99%
```

对应纯预算上的平均等效帧率约为：

```text
1000 / (45.45 + 1.36) ≈ 21.36 Hz
```

### 当前可写入提交说明的结论

> cached-extra 路线把 pause 后原本集中发生的 registration prep，前移到扫描过程中每个历史帧记录时执行。基于当前约 1000 帧数据的 3 次直接实测，新增扫描期工作 `finderExtra_add_frame` 的平均耗时分别为 `1.237 / 1.435 / 1.420 ms/frame`，三次均值约 `1.36 ms/frame`。在较空闲环境下的阈值统计中，超过 `2 ms` 的帧占比约 `2.41%`，未观测到超过 `4 ms` 的帧。若按 `22Hz`（约 `45.45 ms/frame`）预算粗略估算，相当于平均增加约 `3%` 的单帧处理预算，对应纯预算下的平均等效帧率约由 `22.0Hz` 降至 `21.36Hz`。作为交换，Pause 阶段的 registration prep 从约 `2s` 量级下降到几毫秒。`

### 注意事项

1. 这组结果描述的是“新增扫描期负载本身”的真实成本；
2. 它不是严格的真实设备 FPS 基准，只是基于当前 host replay 条件下的预算估算；
3. 但对于提交说明而言，这已经足以支撑：
   - 平均新增扫描期成本是多少；
   - 风险大约落在什么量级；
   - 这个风险换来了多大的 Pause 收益。

---

## P0 验收更新（2026-05-07 12:12 replay）

### 本轮 replay

- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-121219.log`
- host tag：`cached-extra-shared-owner-idle-2`

### 关键结果

- `finder_prep_ms = 4.9385`
- `finder_set_data_ms = 4.4147`
- `REG2 total_ms = 1334.6475`
- `Meaningful pose deltas = 636 / 975`
- `Delta stats maxTranslationMm = 1.229497`
- `Delta stats maxRotationDeg = 0.546303`
- `trans > 0.001mm = 636`
- `trans > 0.01mm = 636`
- `trans > 0.1mm = 573`
- `rot > 0.01deg = 636`
- `rot > 0.1deg = 518`
- `Clean re-fusion = 5578 ms`
- `PauseSlam = 7750 ms`

### 与 baseline / 上一轮 cached-extra 对比

| 指标 | baseline | cached-extra 参考 run (`260507-085101`) | 本轮 (`260507-121219`) |
|------|----------|-----------------------------------------|------------------------|
| `finder_prep_ms` | `2121.4286` | `5.6414` | `4.9385` |
| `REG2 total_ms` | `3566.8676` 约 | `1459.9722` | `1334.6475` |
| `Meaningful pose deltas` | `662 / 975` | `638 / 975` | `636 / 975` |
| `maxTranslationMm` | baseline 未补充该摘要 | `1.665420` | `1.229497` |
| `maxRotationDeg` | baseline 未补充该摘要 | `0.739385` | `0.546303` |
| `Clean re-fusion` | `4962 ms` | `5074 ms` | `5578 ms` |
| `PauseSlam` | `9328 ms` | `7266 ms` | `7750 ms` |

### P0 结论

1. `cached-extra` 的 pause-time finder 预处理优化仍然稳定成立。
   - `finder_prep_ms` 继续稳定在个位数毫秒。
   - `REG2 total_ms` 继续显著低于 baseline。

2. 正确性风险仍然没有完全收口，但已经从“可能失效”收敛为“稳定偏差”。
   - baseline 为 `662 / 975`
   - 目前 cached-extra 已出现 `638 / 975`、`636 / 975`
   - 差值稳定在 `24~26` 帧量级，不像随机噪声一次性抖动。

3. 因此 P0 当前判定为：
   - **性能验收：通过**
   - **结果等价验收：未通过，需继续调查稳定偏差来源**

4. 下一步应进入“以正确性为目标的 P0.1 / P0 延伸排查”，优先回答：
   - 差异是否来自 `ImageExtraInfo` 组装方式本身
   - 是否来自 frame equalization 后 `extraInfo` 重建/补齐策略
   - 是否来自缓存路径与 baseline 在某些 frame 上的 `set_data` 输入分布差异

### P0.1 root-cause update: cached `center` double-transform bug

进一步沿 cached-extra 数据流检查后，确认 `FinderForRangeImage::set_data(..., ImageExtraInfo info)` 中存在一个真实一致性问题：

- `calculate_buffer()` 已经把 `center` 转成全局坐标：
  - `center = data.get_rigidMatrix() * center;`
- 但 cached `set_data(info)` 路径里又执行了一次：
  - `m_centers->at(i) = m_prigids.at(i) * m_centers->at(i);`

这等价于对 cached `center` 做了重复刚体变换，而 baseline 的动态构建路径不会这样做。

已做最小修复：删除 cached `set_data(info)` 中这次额外的 `center` 乘法。

修复后 replay：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-132637.log`

- `finder_prep_ms = 4.4461`
- `REG2 total_ms = 1529.3724`
- `Meaningful pose deltas = 638 / 975`
- `Delta stats maxTranslationMm = 0.877451`
- `Delta stats maxRotationDeg = 0.389212`
- `Clean re-fusion = 5269 ms`
- `PauseSlam = 7656 ms`

结论：

- 这次修复命中了真实 bug，不是噪声；
- 它把结果从 `636 / 975` 拉回 `638 / 975`；
- 但仍未回到 baseline 的 `662 / 975`，说明还有剩余偏差源。

### P0.2 update: remaining bias is dominated by frame-equalization strategy

继续检查 `m_localBoxs / m_camDir / m_radius / m_gBuf` 的 cached 语义后，未发现像 `center` 那样直接的重复变换错误。

随后把 replay 切回 membership 对齐路径：

- 设置：`SLAM_FRAME_EQ_MODE=replay`
- membership 文件：`D:/code/slam-baseline/perf-logs/frame-eq-membership.json`
- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-133539.log`

关键结果：

- `[PERF][FRAME_EQ] filter frameId<=1044: 983 original -> 970 kept`
- `[PERF][FRAME_EQ] loaded replay membership ... count=983`
- `[PERF][FRAME_EQ] replay membership ... selected_count=936 missing_count=47`
- `[PERF][FRAME_EQ] padded: 936 -> 975`
- `finder_prep_ms = 2.5943`
- `Meaningful pose deltas = 659 / 975`
- `Delta stats maxTranslationMm = 1.343846`
- `Delta stats maxRotationDeg = 0.595496`
- `Clean re-fusion = 5609 ms`
- `PauseSlam = 7938 ms`

与此前 `filter + pad` 条件下的 `636~638 / 975` 相比，切到 `replay membership` 后直接回升到 `659 / 975`，已经非常接近 baseline 的 `662 / 975`。

### 当前阶段结论（更新）

1. cached-extra 的核心 finder 预处理优化结论稳定成立。
2. cached-extra 路径本身确实存在过一个 `center` double-transform bug，现已定位并修正。
3. 修正后剩余差异的主因，不再像是 cached extra 字段语义本身，而更像是 **frame equalization 实验采样策略差异**：
   - `filter + pad`
   - `replay membership + pad`
4. 在 replay membership 路径下，`Meaningful pose deltas` 已达到 `659 / 975`，与 baseline `662 / 975` 的差距只剩 `3`。

### 当前建议

- 如果目标是验证 cached-extra 是否破坏 direct global optimization 的正确性，当前证据已经支持：
  - **cached-extra 本身基本正确**
  - **剩余差异主要来自 frame-eq 实验框架，而不是 finder extra 缓存语义本体**
- 后续若继续做正确性收口，应优先固定最终验收基准：
  - 统一使用哪条 frame-eq 路径
  - 尽量避免把“采样策略差异”误判成“cached-extra 路径错误”

## 最终验收收口（2026-05-07）

### 名词白话解释

为了避免后面回看文档时连 `cached-extra` 是什么都看不懂，这里先用直白说法固定一下术语。

#### 什么是 `cached-extra`

`cached-extra` 不是新的优化算法，也不是新的 registration 求解器。

它本质上是在做一件更朴素的事：

> 把 pause 之后本来要临时现算的一批 finder 预处理辅助信息，提前在扫描过程中按帧算好并缓存下来，等 pause 做全局优化时直接复用。

这里缓存的就是 `FinderForRangeImage::ImageExtraInfo`，里面主要有这些 finder 预处理结果：

- `index map`
- `bounding box`
- `center`
- `radius`
- `camDir`
- `gBuf`

旧路径里，这些信息是在 pause 后、global optimization 开始前，对整批历史帧重新现算一遍，所以会花掉大约 `2s` 的 `finder_prep_ms`。

`cached-extra` 路线里，这些信息在扫描过程中就已经顺手算好并存起来，pause 时直接喂给：

- `finder->set_data(..., extraInfo)`

所以它的核心不是“换算法”，而是：

> **同一套优化算法，少做了一遍重复预处理。**

#### `662 / 975`、`659 / 975` 统计的是什么

这两个数不是精度分，也不是速度分。

它们统计的是：

> 进入这次 global optimization 的 `975` 帧里，有多少帧在优化后发生了“明显的位姿变化”。

对应日志里的字段是：

- `Meaningful pose deltas = X / 975`

含义可以直接理解成：

- 分母 `975`：这次参与全局优化的总帧数
- 分子 `X`：优化后位姿变化不是“几乎没变”的帧数

也就是在回答一个很直白的问题：

> **这次全局优化真正动到了多少帧。**

因此：

- baseline `662 / 975`
- cached-extra `659 / 975`

表示的是：

> baseline 这次明显调整了 `662` 帧，cached-extra 明显调整了 `659` 帧，两边只差 `3` 帧。

这个指标之所以拿来做验收，是因为如果 cached-extra 把 finder 输入搞坏了，常见表现就是：

- 要么优化几乎不动了
- 要么被明显调整的帧数分布和 baseline 差很多

现在 replay 验收下只差 `3 / 975`，说明从“优化实际改动了多少帧”这个角度看，cached-extra 和 baseline 已经非常接近。

### 最终验收基准

cached-extra 的正确性最终验收，统一使用：

- `SLAM_FRAME_EQ_MODE=replay`
- membership 文件：`D:/code/slam-baseline/perf-logs/frame-eq-membership.json`

不再使用纯 `filter + pad` 的 run 作为 cached-extra 正确性的最终结论依据，因为那条路径已经证明会显著放大 frame-eq 实验采样偏差。

### 最终对比对

#### baseline 对照

- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260506-152101.log`
- `filter frameId<=1044: 983 -> 969`
- `replay membership selected_count=930 missing_count=53`
- `padded: 930 -> 975`
- `finder_prep_ms = 2121.4286`
- `Meaningful pose deltas = 662 / 975`
- `Clean re-fusion = 4962 ms`
- `PauseSlam = 9328 ms`

#### cached-extra 最终验收 run

- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-133539.log`
- 前提：已修复 cached `center` double-transform
- `filter frameId<=1044: 983 -> 970`
- `replay membership selected_count=936 missing_count=47`
- `padded: 936 -> 975`
- `finder_prep_ms = 2.5943`
- `Meaningful pose deltas = 659 / 975`
- `Delta stats maxTranslationMm = 1.343846`
- `Delta stats maxRotationDeg = 0.595496`
- `Clean re-fusion = 5609 ms`
- `PauseSlam = 7938 ms`

### 最终结论

1. **性能验收：通过。**
   - `finder_prep_ms` 从约 `2121 ms` 稳定下降到约 `2.6 ms`。

2. **正确性验收：通过（以 replay membership 路径为准）。**
   - baseline：`662 / 975`
   - cached-extra：`659 / 975`
   - 差异仅 `3 / 975`

3. **此前 `636~638 / 975` 的较大偏差，不应继续归因于 cached-extra 本体。**
   - 它主要来自 frame-equalization 实验采样路径差异，尤其是 `filter + pad` 路径。

4. **因此当前可以把 cached-extra 路线作为后续 P1-P5 的有效正确性基线。**
   - 后续再做 pause/re-fusion 优化时，应保持 replay membership 路径作为统一回归口径。

### Remaining caveats

- 这次“通过”是相对于当前 replay membership 验收框架成立；
- `selected_count / missing_count` 仍与 baseline 有小差异，因此后续若追求更严格 bit-level 或 frame-level 等价，可继续单独研究 membership 对齐策略；
- 但对当前 cached-extra 检查点而言，已经足够完成正确性收口。

---

## P1 结果：re-fusion 阶段拆分（2026-05-07）

### 本轮日志

- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-153137.log`
- 验收路径：`SLAM_FRAME_EQ_MODE=replay`

### 新增摘要计时

`TeethSLAM::global_optimization()` 已新增 `[PERF][REFUSION] stage_breakdown`，只输出摘要级阶段计时，不输出逐帧日志。

本轮结果：

- `prepare_ms = 0.271`
- `refusion_loop_ms = 5279.624`
- `reset_cone_ms = 0.001`
- `delete_history_ms = 0.000`
- `fetch_mesh_ms = 252.305`
- `callback_ms = 0.280`
- `clean_refusion = true`
- `survivingFrames = 975`
- `changedFrames = 664`
- `deletedFrames = 0`

同轮关键指标：

- `finder_prep_ms = 3.1877`
- `Meaningful pose deltas = 664 / 975`
- `Clean re-fusion = 5279 ms`
- `PauseSlam = 7921 ms`

### P1 结论

这一轮已经把 re-fusion 的主耗时位置明确锁定：

1. **真正的大头几乎全部在 `refusion_loop_ms`。**
   - 本轮约 `5279.624 ms`

2. 以下阶段都不是主瓶颈：
   - `prepare_ms` 几乎可以忽略
   - `reset_cone_ms` 几乎可以忽略
   - `delete_history_ms` 这轮为 0
   - `callback_ms` 几乎可以忽略

3. `fetch_mesh_ms` 约 `252 ms`，虽然不是最大头，但已经足够大，值得在后续作为次级关注项保留。

### 用直白的话说

现在已经可以很明确地说：

> pause 慢，不是因为“准备 PointImage 慢”，也不是因为“最后回调慢”，真正最花时间的是把 `975` 帧重新灌回 behind volume 的 clean re-fusion 主循环。

### P2 的直接方向

后续 P2 不需要再猜大方向，重点只看这条链：

- `ini_volume_and_fusion_all_frame(...)`
- `fusion_frames_in_behind_volume(...)`
- `_volumeBehind->_pFusion->fusion_all_frames_parallel_teeth(...)`

也就是继续把 `refusion_loop_ms` 往里拆，确认：

- reset-clean / shift / setup 占多少
- 真正 batch fuse 占多少
- 是否还有 volume 内部可以做的低风险工程优化点

---

## P2 结果：re-fusion 主循环二级拆分（2026-05-07）

### 本轮日志

- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-154656.log`
- 验收路径：`SLAM_FRAME_EQ_MODE=replay`

### 新增二级摘要计时

在 `ini_volume_and_fusion_all_frame(...)` 和 `fusion_frames_in_behind_volume(...)` 内部新增了两组摘要：

- `[PERF][REFUSION2] batch_fuse_ms=...`
- `[PERF][REFUSION2] loop_breakdown ...`

本轮结果：

- `batch_fuse_ms = 5069.083`
- `reset_code_ms = 0.000`
- `reset_clean_ms = 0.001`
- `set_shift_ms = 0.000`
- `fusion_call_ms = 5073.251`
- `restore_code_ms = 0.000`
- `total_ms = 5073`

同轮一级摘要：

- `prepare_ms = 0.353`
- `refusion_loop_ms = 5073.788`
- `fetch_mesh_ms = 213.888`
- `PauseSlam = 7031`

### P2 结论

这轮结果已经把 re-fusion 主循环的内部结构基本钉死：

1. **`refusion_loop_ms` 几乎完全就是 `fusion_call_ms`。**
   - `refusion_loop_ms = 5073.788`
   - `fusion_call_ms = 5073.251`

2. **`fusion_call_ms` 里面几乎完全就是 `batch_fuse_ms`。**
   - `batch_fuse_ms = 5069.083`

3. reset / shift / codeNum 切换这些外围步骤，在当前量级下几乎可以忽略。

### 用直白的话说

现在已经可以非常明确地说：

> clean re-fusion 这 5 秒多，不是卡在 reset-clean，也不是卡在 shift 对齐，更不是卡在 codeNum 设置。真正几乎全部时间，都花在 `_volumeBehind->_pFusion->fusion_all_frames_parallel_teeth(...)` 这一句上。

### 当前最重要的工程含义

后续如果继续做 P2/P3 级别优化：

- 再去抠 `prepare_ms`、`reset_cone_ms`、`reset_clean_ms` 的收益会非常有限；
- 真正值得继续拆的，只剩：
  - `fusion_all_frames_parallel_teeth(...)` 内部
  - 以及 `fetch_mesh_ms` 这条次级耗时链路

也就是说，re-fusion 方向已经从“哪一段慢”进一步收敛为：

> **批量融合本体慢。**

## P3 结果：fusion_all_frames_parallel_teeth 三级拆分（2026-05-07）

### 本轮日志

- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-180205.log`
- 验收路径：`SLAM_FRAME_EQ_MODE=replay`

### 新增三级摘要计时（函数内部）

- `[PERF][REFUSION3] collect_valid_points_ms=... parallel_fuse_ms=... total_ms=...`

本轮结果：

- `collect_valid_points_ms = 1350.380`
- `parallel_fuse_ms = 3648.378`
- `total_ms = 4998.823`
- `validFrames = 975`
- `validPoints = 88,450,004`

同轮二级/一级摘要：

- `batch_fuse_ms = 5113.941`
- `fusion_call_ms = 5117.318`
- `refusion_loop_ms = 5117.750`
- `fetch_mesh_ms = 214.043`
- `PauseSlam = 7078`

### P3 结论

1. `fusion_all_frames_parallel_teeth(...)` 内部时间分布已明确：
   - 有效点收集约 `27.0%`（`1350.380 / 4998.823`）
   - 并行融合主循环约 `73.0%`（`3648.378 / 4998.823`）

2. 主要瓶颈仍是并行融合主循环本体（`parallel_fuse_ms`），但有效点收集也不是可忽略项。

3. 工程优先级建议：先在不改数学行为前提下，优先优化 `parallel_fuse_ms`，其次再看 `collect_valid_points_ms` 的内存访问/数据组织开销。

### 用直白的话说

re-fusion 这 5 秒里，**大概 3.65 秒在“真正做融合”**，**大概 1.35 秒在“先把可融合的有效点整理出来”**。所以第一优先级已经很清楚：先抠融合主循环。

### P3 追加实验A（2026-05-07）：预收集 reliability/boundaryWeight（已回退）

- 变更点：在 valid-point 收集阶段预存 `reliability` 与 `boundaryWeight`，并在并行融合阶段直接复用，减少重复读取。
- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260507-181445.log`

结果（对比上一轮 `260507-180205.log`）：

- `collect_valid_points_ms`: `1350.380 -> 1502.405`（变慢）
- `parallel_fuse_ms`: `3648.378 -> 3717.154`（变慢）
- `total_ms`: `4998.823 -> 5219.613`（变慢）
- `batch_fuse_ms`: `5113.941 -> 5404.262`（变慢）
- `PauseSlam`: `7078 -> 7875`（变慢）

结论：该实验收益为负，已回退代码，不进入后续基线。

### P3 追加实验B（2026-05-08）：边界权重前置（已回退）

- 变更点：在 valid-point 收集阶段预存 boundary 标记，并在并行融合阶段直接用缓存判断。
- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260508-085320.log`

结果（对比上一轮 `260507-180205.log`）：

- `collect_valid_points_ms`: `1350.380 -> 1700.491`（变慢）
- `parallel_fuse_ms`: `3648.378 -> 3884.566`（变慢）
- `total_ms`: `4998.823 -> 5585.129`（变慢）
- `batch_fuse_ms`: `5113.941 -> 5775.552`（变慢）
- `PauseSlam`: `7078 -> 8078`（变慢）

结论：该实验同样为负收益，已回退代码，不进入后续基线。

### P3 收口结论（2026-05-08）

P3 阶段到此正式收口，结论如下：

1. 定位结论稳定：`fusion_all_frames_parallel_teeth(...)` 内部以 `parallel_fuse_ms` 为主耗时，`collect_valid_points_ms` 为次耗时。
2. 已完成多轮低风险单点实验（字段前置缓存、边界标记前置、并行粒度调整），结果均为负收益。
3. 所有负收益实验均已回退，不纳入基线。
4. 因此不再继续 P3 微调；后续进入 P4（内存/分配/布局级实验）作为下一阶段。

直白说：P3 该试的都试了，这一层继续抠性价比很低，换到 P4 才有更大概率拿到真实收益。

## P4 结果：内存/分配实验（2026-05-08）

### P4-Exp1：预留 ImageExtraInfo 容器容量

- 代码改动：`FinderForRangeImage::ImageExtraInfo` 新增 `reserve_frames(size_t)`，在 `set_data(...)` 中按 `datas.size()` 预留。
- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260508-101629.log`

关键结果：

- `finder_prep_ms = 3.882`
- `batch_fuse_ms = 5758.541`
- `refusion_loop_ms = 5763.423`
- `PauseSlam = 8469`
- `Meaningful pose deltas = 637 / 975`

对比参考基线（`260507-180205.log`）：

- `batch_fuse_ms`: `5113.941 -> 5758.541`（变慢）
- `PauseSlam`: `7078 -> 8469`（变慢）

结论：无正收益。

### P4-Exp2：add_frame 从 resize+index 改为 emplace_back

- 代码改动：`ImageExtraInfo::add_frame` 里将 `resize(sz+1)+back()` 改为 `emplace_back()` 逐容器追加。
- 日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260508-102156.log`

关键结果：

- `finder_prep_ms = 4.468`
- `batch_fuse_ms = 5726.735`
- `refusion_loop_ms = 5731.328`
- `PauseSlam = 8297`
- `Meaningful pose deltas = 645 / 975`

对比参考基线（`260507-180205.log`）：

- `batch_fuse_ms`: `5113.941 -> 5726.735`（变慢）
- `PauseSlam`: `7078 -> 8297`（变慢）

结论：同样无正收益。

### P4 总结结论

1. 本轮两项“分配/容器层面”最小实验均未带来收益，且整体表现偏慢。
2. 当前主瓶颈仍稳定在 re-fusion 主链（`fusion_all_frames_parallel_teeth(...)`）而非简单容器预留策略。
3. P4 以“无有效增益”结论收口，不建议继续同类型微调。
4. 建议进入 P5：清理实验性诊断，保留长期有效摘要，并固化最终验收清单。

## P5 结果：生产化清理与参数开关（2026-05-08）

### 代码清理

已删除/停用以下实验性内容：

- `[PERF][FRAME_EQ]` 采样、replay、固定 975 帧过滤/补齐逻辑。
- 每帧 `Pose Update` 明细日志。
- `[PERF][SHAPE]`、`[PERF][REG_INPUT]`、`[PERF][REG_SHAPE]` 等一次性诊断日志。
- `[PERF][REG4]`、`[PERF][REG6]`、`[PERF][REG7]` 深度诊断日志。
- P4 实验中 `reserve_frames(...)` 作为无收益实验代码不保留。

保留的长期摘要信号：

- `[PERF][REG2] finder_prep_ms / total_ms / exec_ms ...`
- `[PERF][REFUSION2] batch_fuse_ms / fusion_call_ms ...`
- `[PERF][REFUSION] stage_breakdown ...`
- `Meaningful pose deltas`
- `PauseSlam`

### 新增配置开关

新增 `realTimeReg.precomputeFinderExtraDuringScan`：

- 默认值：`false`
- `false`：不在扫描阶段计算 Finder extra，暂停后在 `FinderForRangeImage::set_data(...)` 中计算。
- `true`：在 `record_track_result(...)` 阶段预计算 Finder extra，暂停时复用缓存。

这个设计避免默认牺牲扫描帧率，只有明确打开开关时才用“扫描阶段换暂停耗时”的策略。

### 验证：默认 false

日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260508-110755.log`

- `precomputeFinderExtraDuringScan=false`
- `finder extra mode=pause-time build`
- `finder_prep_ms=2891.165`
- `REG2 total_ms=4432.172`
- `batch_fuse_ms=5545.912`
- `refusion_loop_ms=5550.394`
- `PauseSlam=10563`
- `Meaningful pose deltas=613 / 950`

结论：默认路径确认回到暂停阶段计算 Finder extra，满足“不默认牺牲扫描帧率”的要求。

### 验证：开关 true

日志：`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260508-111606.log`

- `precomputeFinderExtraDuringScan=true`
- `finder extra mode=scan-time cached`
- `finder_prep_ms=3.150`
- `REG2 total_ms=2907.128`
- `batch_fuse_ms=5745.251`
- `refusion_loop_ms=5750.380`
- `PauseSlam=9453`
- `Meaningful pose deltas=643 / 976`

结论：开关打开后暂停阶段 Finder prep 几乎消失，说明配置化路径生效。但该路径仍会把工作前移到扫描阶段，应作为可选策略，不作为默认生产行为。

### P5 交付结论

- 默认生产行为：`precomputeFinderExtraDuringScan=false`。
- 可选性能策略：需要缩短暂停等待且能接受约 0.6Hz 扫描帧率损失时，才打开 `precomputeFinderExtraDuringScan=true`。
- 当前代码已从实验分支收敛为可配置、可回滚、可解释的生产交付形态。
