# Finish() 收尾同步优化方案 A

## 背景

当前 `SlamInterface::Finish(int timeout_ms)` 的行为是：

1. 调用 `FusionAlgoManagerTeeth::wait_for_processing(timeout_ms)` 等待输入队列和融合线程排空。
2. 若排空成功，则继续调用 `_fusionMgr->global_optimization()`。

相关代码位置：

- `src/Interface/SlamInterface.cpp:137`
- `src/Core/FusionAlgoManagerTeeth.cpp:159`
- `src/Core/TeethSlam.cpp:3443`

## 现状问题

### 1. `wait_for_processing()` 只保证流水线排空，不保证优化结果已经落地

`wait_for_processing()` 关注的是：

- `AddFrameWorker` 输入缓冲是否为空
- `FusionTrackWorker` 输入缓冲是否为空
- `FusionTrackWorker` 活跃任务数是否归零

它不检查 `RealtimeRegistWorker` 中是否仍然存在待消费的 pending update。

相关代码：

- `src/Core/Workers/RealtimeRegistWorker.cpp:352`
- `src/Core/Workers/RealtimeRegistWorker.cpp:384`

### 2. ContinuousRegistration 模式下，`Finish()->global_optimization()` 不是“尾部补一小段优化”

在 `ContinuousRegistration` 模式下，`TeethSLAM::global_optimization()` 不会只处理尾部若干帧，而是：

1. 通过 `_forceOptimizationCallback` 进入 `PoseFusionWorker::force_global_optimization()`
2. 若 `RealtimeRegistWorker::need_update()` 为真，则调用 `fusion_scan_backField_waitSwitch(false)`
3. 该路径最终可能进入 `switch_scan_back_field()`
4. 一旦判定历史位姿与 `_stablePoses` 有明显偏差，就会执行全量 rebuild

也就是说，当前 `Finish()` 复用 `global_optimization()` 的副作用偏重：

- 不是单纯消费 pending update
- 而是可能按整套最新 RT 重新构建后场 volume

相关代码：

- `src/Core/TeethSlam.cpp:3471`
- `src/Core/Workers/PoseFusionWorker.cpp:716`
- `src/Core/Workers/PoseFusionWorker.cpp:395`
- `src/Core/Workers/PoseFusionWorker.cpp:252`

### 3. `Finish()` 的职责被混淆

当前 `Finish()` 混合了两种语义：

- 停扫收尾：等待处理链路排空
- 主动全局优化：通过 `global_optimization()` 触发重路径

这导致后续维护时难以判断：

- `Finish()` 是轻量收尾接口
- 还是一个隐式的“最终全局优化”入口

## 目标

在 `ContinuousRegistration` 模式下，将 `Finish()` 调整为：

- 负责排空流水线
- 只在存在 pending optimization update 时执行最终同步
- 不再直接复用 `global_optimization()` 作为收尾入口

在 `TeethScanOptDirectImpl` 模式下：

- `Finish()` 不自动再触发一次全局优化
- 显式全局优化仍由独立接口控制

## 方案 A

### 核心思路

新增一个 finish 专用的“pending 收尾同步”接口，替换 `Finish()` 中对 `global_optimization()` 的直接调用。

第一阶段不重写底层切换逻辑，而是：

1. 先判断是否真的存在 pending update
2. 只有在 pending 存在时，才复用现有 `fusion_scan_backField_waitSwitch(false)` 落地流程
3. 无 pending 时直接返回，不触发任何重路径

这样可以先解决两个问题：

- 避免无 pending 时的空触发
- 将 `Finish()` 的职责从“显式全局优化入口”切回“收尾同步入口”

### 推荐接口设计

#### 1. `FusionAlgoManagerTeeth`

新增：

```cpp
bool finalize_pending_optimization_update();
```

语义：

- `TeethScanOptDirectImpl` 模式：直接返回 `true`，不自动优化
- `ContinuousRegistration` 模式：委托给 `PoseFusionWorker`

建议伪代码：

```cpp
bool FusionAlgoManagerTeeth::finalize_pending_optimization_update()
{
    if (!_pFusionTrack) return false;

    if (_useTeethScanOptDirectImpl) {
        LogInfo("Finish finalization: skip auto optimization in DirectImpl mode.");
        return true;
    }

    if (!_poseFusionWorker) return true;

    return _poseFusionWorker->finalize_pending_optimization_update();
}
```

#### 2. `PoseFusionWorker`

新增：

```cpp
bool finalize_pending_optimization_update();
```

建议伪代码：

```cpp
bool PoseFusionWorker::finalize_pending_optimization_update()
{
    auto* pRealReg = get_real_reg_safe();
    if (!pRealReg) return true;

    if (!pRealReg->need_update()) {
        LogInfo("Finish finalization: no pending optimization update.");
        return true;
    }

    LogInfo("Finish finalization: applying pending optimization update.");
    return fusion_scan_backField_waitSwitch(false);
}
```

#### 3. `SlamInterface::Finish()`

将当前：

```cpp
_fusionMgr->global_optimization();
```

替换为：

```cpp
_fusionMgr->finalize_pending_optimization_update();
```

## 方案 A 的边界

### 它解决什么

- 将 `Finish()` 从显式全局优化入口中解耦出来
- 无 pending 时不再触发重路径
- 有 pending 时仍然能保证最终模型落地

### 它暂时不解决什么

- 仍然复用 `fusion_scan_backField_waitSwitch(false)`，所以有 pending 时仍可能触发 rebuild
- 没有重新拆分出更轻量的 finish-only rebuild 路径
- 没有从根本上减少“有 pending 时”的计算成本

因此，方案 A 是一个“先把语义理顺、先把无意义触发去掉”的最小正确方案。

## 为什么先选方案 A

与重新设计 finish 专用 rebuild 路径相比，方案 A 有几个优势：

- 改动小
- 风险低
- 复用现有稳定逻辑
- 易于验证

它适合作为第一阶段落地方案。等行为稳定后，再评估是否需要进一步拆出真正轻量的 finish-only 同步路径。

## 后续实现建议

建议按以下顺序实现：

1. 在 `FusionAlgoManagerTeeth` 增加 `finalize_pending_optimization_update()` 声明与实现
2. 在 `PoseFusionWorker` 增加 `finalize_pending_optimization_update()` 声明与实现
3. 修改 `SlamInterface::Finish()` 调用入口
4. 保留现有 `GlobalOptimization()` 接口不变
5. 增加日志，明确区分：
   - `Finish finalization`
   - `Explicit global optimization`

## 验证要点

实现后至少验证以下场景：

1. `ContinuousRegistration` 模式，无 pending update 时调用 `Finish()`
   - 预期：排空后直接返回，不触发全局落地路径

2. `ContinuousRegistration` 模式，有 pending update 时调用 `Finish()`
   - 预期：触发最终同步并落地，模型结果与最新 RT 一致

3. `TeethScanOptDirectImpl` 模式调用 `Finish()`
   - 预期：不自动执行 final global optimization

4. 显式调用 `GlobalOptimization()`
   - 预期：仍保留原有行为，不受 `Finish()` 改造影响
