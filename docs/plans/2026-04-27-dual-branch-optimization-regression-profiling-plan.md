# 双分支同步对比定位优化运算时间增长方案

**日期**: 2026-04-27  
**目标**: 在两个相互隔离的源码/构建空间中，对基线版本与当前版本施加完全对称的性能插桩，使用同一份数据、同一暂停帧、同一调用方式运行 `Slam.dll`，精确定位“新版融合更快但优化计算更慢”的时间增长发生在哪个环节。

---

## 1. 版本定义

### 当前版本（新版）

- **commit**: `4f693ca9e786ccee109dead283df2e88ac8b5cf0`
- **角色**: 当前主分支版本
- **已知现象**:
  - re-fusion 更快
  - 优化计算时间相对基线变长

### 基线版本（旧版）

- **commit**: `c43b97e0a984ca763d700a26fc041198005c5a45`
- **角色**: 04.21 前对照版本
- **用途**: 作为定位性能回归的基准版本

### 核心问题

我们不是要泛泛比较“总耗时”，而是要回答下面这个更具体的问题：

> 当前版本相对 `c43b97e0...`，到底是在 **global optimization 总流程中的哪一层、哪一个子阶段、哪一个函数路径** 出现了额外时间增长？

---

## 2. 对比原则

为了避免比较失真，本次验证必须满足以下约束：

1. **同一份数据**
   - 数据路径固定为：`D:/data/output260128_CastModel_bareEquip_01`

2. **同一暂停时机**
   - 按照 sample 代码，固定在 **1060 帧** 时暂停并启动优化

3. **同一编译方式**
   - 两边都使用 **CMake + Release/O2**

4. **同一插桩代码结构**
   - 两个版本必须加上 **完全等价、命名一致、日志格式一致** 的性能日志
   - 除必要的兼容性适配外，不允许一边多打一层日志、一边少打一层

5. **同一运行入口**
   - 都通过 `SlamSample`/样例调用 `Slam.dll`
   - 不允许一个走 sample，另一个走业务宿主

6. **同一机器、同一环境**
   - 同一台 Windows 机器
   - 运行时关闭其他重负载任务，避免 CPU 抢占干扰

---

## 3. 工作空间隔离方案

为了避免两个版本互相污染，使用 **两个独立源码目录 + 两个独立 build 目录 + 两套产物目录**。

### 3.1 工作空间布局

建议目录如下：

```text
D:\code\slam\                      # 当前版本工作区（新版）
D:\code\slam-baseline\             # 基线版本工作区（旧版）

D:\code\slam\build-current\       # 当前版本独立构建目录
D:\code\slam-baseline\build-base\ # 基线版本独立构建目录

D:\code\slam\dist-current\        # 当前版本产物目录（可选）
D:\code\slam-baseline\dist-base\  # 基线版本产物目录（可选）
```

### 3.2 创建方式

优先使用 `git worktree`，保证两个目录可同时存在且版本清晰：

```powershell
cd D:\code\slam
git worktree add D:\code\slam-baseline c43b97e0a984ca763d700a26fc041198005c5a45
```

### 3.3 原则

- 不在同一个源码目录里来回 `git checkout`
- 不共用同一个 `build/`
- 不共用同一份生成的 `Slam.dll`
- 两边的日志文件也要分开放置

---

## 4. 总体定位策略

本次定位采用 **三层拆分法**：

1. **第一层：global_optimization 总流程拆分**
   - [x] 当前分支已在 `src/Core/TeethSlam.cpp` 完成 layer-1 插桩
   - [x] 基线分支已在 `src/Core/TeethSlam.cpp` 完成 layer-1 插桩
   - 判断时间增长是在优化前准备、优化本体、还是优化后 re-fusion

2. **第二层：registration 内部拆分**
   - [x] 当前分支已完成 layer-2 插桩
   - [x] 基线分支已完成 layer-2 插桩
   - 判断时间增长是在分组、初始对应点、每轮求解、更新半径，还是收敛后处理

3. **第三层：init_corr_points 内部拆分**
   - [x] 当前分支已完成 layer-3 插桩
   - [x] 基线分支已完成 layer-3 插桩
   - 判断时间增长是在数据规模、候选搜索、过滤、参考点构建中的哪一步

目标是从“总耗时变长”逐步收敛到“具体哪一个阶段、哪一个循环、哪一类输入导致的增长”。

---

## 5. 第一层插桩：global_optimization 总流程

### 5.1 插桩文件

- `src/Core/TeethSlam.cpp`

### 5.2 要拆出来的阶段

在 `global_optimization()` 内，把以下阶段逐一计时：

1. `get_record_track_result()`
2. 历史帧容器整理 / 数据复制 / 指针整理
3. `PointImage -> RangeImage` 转换
4. `registration()` 调用总耗时
5. `deltaRigids` 应用 / 后处理
6. re-fusion / volume rebuild / fusion_all_frames
7. 前后场切换 / 最终收尾

### 5.3 推荐日志格式

统一使用可 grep 的标签，例如：

```cpp
[PERF][GO] record_track_ms=...
[PERF][GO] pointimage_to_rangeimage_ms=... frame_count=...
[PERF][GO] registration_total_ms=...
[PERF][GO] apply_delta_ms=...
[PERF][GO] refusion_ms=...
[PERF][GO] swap_field_ms=...
[PERF][GO] total_ms=...
```

### 5.4 同时记录的数据规模

除了时间，必须同步记录输入规模，否则单看耗时没有意义：

- 历史帧数
- 转换出的 RangeImage 数量
- 每帧点数（至少总和、平均值、最小/最大值）
- refPts 总量（如果容易拿到）
- 是否存在删除帧 / 空帧 / 无效帧

推荐输出：

```cpp
[PERF][GO] frame_stats frame_count=... total_pts=... avg_pts=... min_pts=... max_pts=...
```

### 5.5 第一层要回答的问题

第一层完成后，要先回答：

1. `registration_total_ms` 是否真的变长？
2. 若变长，是不是因为传入 `registration()` 之前已经做了更多准备工作？
3. 两个版本进入 `registration()` 的帧数/点数是否一致？
4. re-fusion 提速带来的收益是否掩盖了 registration 前部的退化？

---

## 6. 第二层插桩：registration 内部拆分

### 6.1 插桩文件

- `src/Registration/ContinuousReg/TeethScanOpt.cpp`
- 如有必要：`src/Registration/Abstraction/RegistrationHelper.cpp`

### 6.2 要拆出来的阶段

对 `registration()` 的主路径进行更细粒度分解：

1. 分组前准备
2. grouper 分组
3. 首次 `init_corr_points()`
4. 每轮 iter 的：
   - `init_corr_points()`
   - `calculate_error()` / `calculate cost`
   - solve / registration step
   - `update_search_radius()`
5. 收敛判定
6. iter 循环结束后的后处理

### 6.3 推荐日志格式

```cpp
[PERF][REG] grouping_ms=... group_count=...
[PERF][REG] init_corr_first_ms=...
[PERF][REG][ITER=0] init_corr_ms=...
[PERF][REG][ITER=0] solve_ms=...
[PERF][REG][ITER=0] update_radius_ms=...
[PERF][REG][ITER=0] error=...
[PERF][REG] iter_loop_total_ms=... iter_count=...
[PERF][REG] post_process_ms=...
[PERF][REG] total_ms=...
```

### 6.4 必须补充的结构性统计

每次运行同时记录：

- group 数量
- 每组帧数分布（最少/最多/平均）
- 每轮对应点数量
- 每轮保留点对数量
- 是否存在某些轮次异常变慢

推荐输出：

```cpp
[PERF][REG] group_stats groups=... min_group=... max_group=... avg_group=...
[PERF][REG][ITER=i] corr_pairs=... valid_pairs=...
```

### 6.5 第二层要回答的问题

第二层完成后，要明确：

1. 新版变慢是集中在 **首次 init_corr_points**，还是 **iter 内反复 init_corr_points**？
2. solve 本身是否真的变慢，还是只是输入规模变大？
3. 分组数、每组规模是否变化，进而改变了 registration 工作量？
4. 新版是否做了更多“优化前/优化后”的额外处理，但误被计入“优化计算时间”？

---

## 7. 第三层插桩：init_corr_points 内部拆分

### 7.1 插桩文件

- `src/Registration/Abstraction/Finders/FinderForRangeImage.cpp`

### 7.2 要拆出来的阶段

`init_corr_points()` 内部要尽量拆成几个稳定的子阶段：

1. 输入数据遍历准备
2. 候选对应点搜索
3. 法向/距离/阈值过滤
4. 参考点/refPts 构建
5. 输出对应点结构写回

### 7.3 推荐日志格式

```cpp
[PERF][CORR] input_prepare_ms=...
[PERF][CORR] search_ms=... candidate_pairs=...
[PERF][CORR] filter_ms=... kept_pairs=... drop_pairs=...
[PERF][CORR] refpts_ms=... refpts_count=...
[PERF][CORR] total_ms=...
```

### 7.4 必须记录的输入规模信息

`init_corr_points()` 单独变慢，往往不是代码逻辑变了，而是输入规模或输入分布变了。因此必须记录：

- 参与计算的 frame 数
- 每帧 `vn` / 点数
- 总点数
- refPts 数量
- 搜索半径 / 关键阈值
- 过滤前候选对数量、过滤后数量

可选统计：

- 每组内点数分布
- 每组间 pair 数量
- 删除帧/跳过帧数量

### 7.5 第三层要回答的问题

第三层结束后，必须把问题收敛成下面几类中的一类：

1. **数据量增大**：同样函数、同样逻辑，但输入点数/帧数更多
2. **数据分布变化**：点数相近，但候选对更多、过滤成本更高
3. **分组变化**：group 划分变了，导致 init_corr_points 工作模式变化
4. **参数变化**：search radius、阈值等改变，导致搜索空间扩大
5. **调用次数变化**：新版额外多调用了若干次 `init_corr_points()`

---

## 8. 运行验证方案

### 8.1 样例入口

使用现有 sample 调用链，固定：

- 数据路径：`D:/data/output260128_CastModel_bareEquip_01`
- 暂停帧：`1060`
- 触发动作：暂停后启动优化

### 8.2 每个版本的执行步骤

对当前版与基线版分别执行：

1. CMake 配置 Release
2. 编译 `Slam.dll` 与 `SlamSample.exe`
3. 运行 sample，加载固定数据路径
4. 固定在 1060 帧暂停
5. 收集整段日志
6. 重复至少 3 次

### 8.3 重复次数

建议每个版本至少 **3 次**，原因：

- 消除偶发调度抖动
- 验证某一步是否稳定变慢，而非一次性的噪声
- 可以输出均值/最小值/最大值

### 8.4 日志命名建议

```text
D:\code\slam\perf-logs\current-run-01.log
D:\code\slam\perf-logs\current-run-02.log
D:\code\slam\perf-logs\current-run-03.log

D:\code\slam-baseline\perf-logs\baseline-run-01.log
D:\code\slam-baseline\perf-logs\baseline-run-02.log
D:\code\slam-baseline\perf-logs\baseline-run-03.log
```

---

## 9. 构建与产物隔离方案

### 9.1 当前版

```powershell
cmake -S D:\code\slam -B D:\code\slam\build-current -DCMAKE_BUILD_TYPE=Release
cmake --build D:\code\slam\build-current --config Release
```

### 9.2 基线版

```powershell
cmake -S D:\code\slam-baseline -B D:\code\slam-baseline\build-base -DCMAKE_BUILD_TYPE=Release
cmake --build D:\code\slam-baseline\build-base --config Release
```

### 9.3 产物命名建议

为避免手工运行时搞混，建议把编译产物复制到明确目录：

```text
Slam-current.dll
SlamSample-current.exe

Slam-baseline.dll
SlamSample-baseline.exe
```

如果不想重命名 DLL 本身，也至少保证运行目录完全隔离。

---

## 10. 对比分析输出模板

最终对比时，不只看总耗时，而是按层输出表格。

### 10.1 第一层表格

| 阶段 | baseline | current | 差值 | 结论 |
|------|----------|---------|------|------|
| record_track | | | | |
| pi2ri_convert | | | | |
| registration_total | | | | |
| apply_delta | | | | |
| refusion | | | | |
| total | | | | |

### 10.2 第二层表格

| 阶段 | baseline | current | 差值 | 结论 |
|------|----------|---------|------|------|
| grouping | | | | |
| init_corr_first | | | | |
| iter_loop_total | | | | |
| avg_iter_init_corr | | | | |
| avg_iter_solve | | | | |
| post_process | | | | |

### 10.3 第三层表格

| 阶段 | baseline | current | 差值 | 结论 |
|------|----------|---------|------|------|
| input_prepare | | | | |
| search | | | | |
| filter | | | | |
| refpts | | | | |
| corr_total | | | | |

---

## 11. 预期定位路径

按现有认知，本次计划最可能会把问题定位到以下几类之一：

### 路径 A：registration 前输入数据变重

表现：

- `frame_count` 相同
- 但 `total_pts` / `avg_pts` / `refpts_count` 变大
- `init_corr_points()` 变慢

含义：

> 不是优化器算法退化，而是进入优化器的数据变重了。

### 路径 B：grouping 结果变化导致优化工作量增加

表现：

- group_count 不同
- 每组规模分布不同
- corr pair 数量明显增加

含义：

> 同样的 registration 代码，因分组输出变化导致计算路径变重。

### 路径 C：PointImage/RangeImage 构建路径变化

表现：

- `pi2ri_convert` 时间增长
- 进入 registration 前数据规模已发生差异

含义：

> 退化发生在 global optimization 的准备阶段，而不是 solve 本身。

### 路径 D：调用次数变多

表现：

- current 版本多了一轮或多次 `init_corr_points()` / 额外后处理

含义：

> 时间增长来自“次数”而非“单次速度”。

---

## 12. 执行顺序建议

### Phase 1：搭环境

1. 创建 baseline worktree
2. 分离 build 目录
3. 确认两边都能用 CMake 编译通过

### Phase 2：加第一层日志

1. 先只加 `global_optimization()` 总流程日志
2. 跑两边，确认退化是否已经足够明显

### Phase 3：加第二层日志

1. 若 `registration_total` 确认变慢，再加 registration 内部日志
2. 定位是 iter 内、iter 外，还是 grouping

### Phase 4：加第三层日志

1. 若矛头指向 `init_corr_points()`，再深入其内部
2. 把时间增长归因到 search/filter/refpts 的具体子阶段

### Phase 5：输出结论

1. 给出时间增长发生点
2. 给出导致增长的数据或调用模式变化
3. 给出修复建议

---

## 13. 风险与注意事项

### 13.1 插桩本身会引入轻微扰动

缓解方案：

- 用轻量级计时
- 日志只在关键边界打点，不在深层内循环疯狂打印
- 两边保持完全对称

### 13.2 Windows 调度抖动

缓解方案：

- 每边至少跑 3 次
- 关注均值与稳定趋势，而不是单次结果

### 13.3 基线版本的编译兼容性

缓解方案：

- worktree 建好后先做一次纯编译验证
- 如 CMake 配置有差异，单独修正构建脚本，但不要改变算法逻辑

### 13.4 日志格式不一致导致难以对比

缓解方案：

- 先设计统一标签前缀
- 所有版本共用同一套 key=value 输出格式

---

## 14. 最终交付物

本次定位工作完成后，预期产出：

1. **两个独立工作空间**
   - current
   - baseline

2. **两套带插桩的 DLL / Sample 产物**

3. **至少 6 份日志**
   - current × 3
   - baseline × 3

4. **一份对比结论**
   - 明确指出时间增长发生在哪一层、哪一段

5. **一份修复建议**
   - 针对被定位出的具体退化点提出优化方向

---

## 15. 本计划的结论性定义

本计划不是直接猜测“新版本哪里慢”，而是建立一套 **可复现、可对称、可归因** 的双分支 profiling 体系。

只要按本计划执行，最终我们应该能够把问题从：

> “新版优化计算变慢了”

收敛成类似这样的结论：

> “相对于 `c43b97e0...`，`4f693ca9...` 的时间增长主要发生在 `global_optimization()` 中进入 registration 之后的 `init_corr_points()` 阶段；根因是输入 RangeImage/refPts 规模增加（或 group 划分变化 / 调用次数增加 / search filter 成本上升）。”

这才是后续真正能指导修复的结论。
