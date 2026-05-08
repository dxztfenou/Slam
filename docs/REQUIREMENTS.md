# SLAM 实时全局优化需求文档

## 最终目标

**用户需求：** 修改 `algpara.json` 开启全局优化功能（`bEnable=true`），但**关闭**"每隔 xxx 帧就强制启动"的自动触发机制。当 UI 上点击"暂停扫描"时，SLAM 触发暂停并**在此时**对历史帧进行全局优化。

## 限制条件

1. **不能无脑关闭实时优化** — 根据帧数自动触发的逻辑只是现在不用，**将来一定要用**。
2. **必须保留配置灵活性** — 未来可能需要重新启用自动触发机制。
3. **暂停时必须触发全局优化** — 这是核心需求，暂停 = 全局优化的触发点。

---

## 当前问题分析

### 问题 1：为何 `maxUpdateThre=20000` 仍然启动了实时全局优化？

**根本原因：** `maxUpdateThre` 不是"最大帧数阈值"，而是"最小强制更新保证"。

**实际触发全局优化的三重机制（全部独立于 `maxUpdateThre`）：**

| 触发机制 | 源码位置 | 默认值 | 当前状态 |
|---|---|---|---|
| `isApplayRealtimeReg=true` | `GlobalRegistPar.h:107` | `true` | ✅ 已开启 |
| `switchFrameThreshold` | `GlobalRegistPar.h:96` | `50` 帧累积即触发 | 每 50 帧强制一次 |
| 关键帧配准回调 `set_update(true)` → `force_run()` | `ContinuousRegistrationWithKeyframe.cpp:572-581` | 配准引擎内部判定 | 关键帧检测触发 |

**日志印证：** 第一次 `GLOBAL_OPT_START` 在 frame 116 触发（13:28:42），远小于 20000。这是因为 `switchFrameThreshold=50` + 关键帧配准回调的双重触发。

**结论：** 想关闭自动触发，应该设 `isApplayRealtimeReg=false`，或者设 `bEnable=false`。但这会完全关闭实时优化，不符合需求。

---

### 问题 2：13:30:34 暂停后，为何持续运算到 13:49？

**Pause() 确实被调用了（日志 13:30:50.441），但后台配准线程完全无视暂停状态，形成无限循环。**

#### 时间线：

```
13:30:50.441  SlamInterface---> Pause.          ← Pause 生效
13:30:50.673  PauseSlam scanMesh points:126714  ← Mesh 提取完成
13:30:50.795  [TestUpperOnly] Stop condition met ← 扫描停止

13:30:57.607  [KEYFRAME_S] Starting keyframe selection (504 frames) ← 后台线程开始！
13:31:34.627  RealtimeRegistWorker: Callback (506 frames)
13:31:34.703  deal_next called with FORCE RUN    ← 第一次 FORCE RUN
13:32:02.848  deal_next called with FORCE RUN    ← 第二次
13:32:32.145  deal_next called with FORCE RUN    ← 第三次
... (每 ~28 秒一次)
13:49:29.984  deal_next called with FORCE RUN    ← 第 37 次！
13:49:30.513  RegistrationHelper::exec returned 0 ← 最后一次（进程被杀）
```

#### 无限循环的根因（反馈环路）：

```
全局优化产生新 RTs (506帧)
  ↓
realTime_regist_callBack 存入 pendingDeltaRTs
  ↓
set_update(true) → force_run()   [ContinuousRegistrationWithKeyframe.cpp:581]
  ↓
m_forceRun = true
  ↓
deal_next() 检测到 force=true → 再跑一轮配准
  ↓
配准产生新结果 → 回调通知有更新
  ↓
回到顶部（无限循环）
```

#### 为何 Pause 拦不住：

1. **`TeethSLAM::fusion_and_track_parallel`** line 337:
   ```cpp
   if (0 && _isPause)  // ← 暂停检查被硬编码禁用！
   ```
   注释说明开发者故意用 `if (0 && ...)` 关掉了 pause 数据拦截。

2. **`RegContinousWithKeyframeWorker`** 完全没有检查任何暂停标志——它是一个独立后台线程，只看 `m_forceRun` 和 `m_buf` 是否有数据。

3. **`RealtimeRegistWorker`** 也没有暂停检查——只要 `_hasPendingUpdate=true`（被全局优化的回调反复设置为 true），就会持续工作。

4. **`PoseFusionWorker::force_global_optimization()`** (line 716-743) 由定时心跳触发，不检查暂停状态。

#### 为何每轮 ~28 秒：

配准处理 506 帧（包含关键帧分组、ICP 迭代）每轮约 0.5-1 秒，但中间有一个 ~28 秒的间隔——这很可能是 `force_global_optimization()` 被外部定时器周期调用的间隔。

#### 系统死机原因：

37 轮配准 × 506 帧处理 + 每轮的全局优化（switch_back_field, TSDF volume rebuild），CPU 和内存持续高负载近 19 分钟。

---

## 触发链路完整追踪

### 核心触发机制：UpdateConsole 计数器

**`UpdateConsole` 类（`CommonStructure.cpp:63-81`）是实时优化触发的核心判定器：**

```cpp
class UpdateConsole {
    int counter = 0;        // 累计帧数计数器
    int thre = 100;         // leastUpdateThre（最小触发阈值）
    int maxThre = 500;      // maxUpdateThre（强制触发阈值）
    bool needUpdate = false;
};
```

**触发逻辑（`CommonStructure.cpp:123-134`）：**

```cpp
bool UpdateConsole::need_update(std::string& comment) {
    if (counter < thre) {
        needUpdate = false;
        return false;  // 未达到最小阈值，不触发
    }
    return needUpdate;  // 达到阈值后，返回 needUpdate 标志
}
```

**计数器增长（`CommonStructure.cpp:104-111`）：**

```cpp
void UpdateConsole::add_round_result(unsigned char roundV, int addNum, int difNum) {
    // ...
    int i1 = counter / maxThre;
    counter += difNum;  // 每次配准后累加新增帧数
    int i2 = counter / maxThre;
    if (i1 != i2) {  // 跨越 maxThre 边界
        lastCommet += "\t maxThre reached";
        needUpdate = true;  // 强制触发！
    }
}
```

**关键：** `counter` 每次配准后累加 `difNum`（新增帧数）。当 `counter / maxThre` 发生变化时（例如从 0→1），`needUpdate` 被强制设为 `true`。

---

### 自动触发路径（当前问题所在）：

```
[每帧融合]
FusionTrackWorker::fusion_operator (每帧调用)
  ↓ line 263
force_global_optimization(nullptr)  ← 每帧都检查一次！
  ↓ PoseFusionWorker.cpp:716
检查 need_update() → _hasPendingUpdate
  ↓ 如果 true
fusion_scan_backField_waitSwitch(false)
  ↓ line 448
_needSwitch = true
  ↓ line 455
switch_scan_back_field() → 全局优化开始
  ↓ line 260
_framesSinceLastOpt = 0  ← 重置计数器
```

---

### 配准回调触发路径（无限循环的根源）：

```
[配准线程]
RegContinousWithKeyframeWorker::deal_next()
  ↓ line 1297
m_upConsole.add_round_result(b1, addedNum, difNum)  ← counter += difNum
  ↓ line 1300
needUpdate = m_upConsole.need_update(c4)
  ↓ 判定逻辑：
    - counter >= thre (leastUpdateThre=50)
    - counter / maxThre 跨越边界 (maxThre=100)
  ↓ 如果 needUpdate=true (line 1352)
setUpdate(true)  ← 这是传入的 lambda
  ↓ ContinuousRegistrationWithKeyframe.cpp:279
this->set_update(true)
  ↓ line 578
m_needUpdate = true
  ↓ line 581
m_pWorker->force_run()  ← 设置 m_forceRun=true
  ↓ line 1533
m_forceRun = true
  ↓ 下一轮 deal_next() (line 1098)
force = m_forceRun.exchange(false)
  ↓ 如果 force=true (line 1104)
继续执行配准 → 产生新结果 → add_round_result() → counter 继续增长
  ↓
如果 counter 再次跨越 maxThre 边界 → needUpdate=true → 循环！
```

---

### 关键发现：

1. **`FusionTrackWorker::fusion_operator` line 263 每帧都调用 `force_global_optimization(nullptr)`** — 这是一个**轮询检查**机制，每处理一帧就检查一次是否有 pending update。

2. **`UpdateConsole::counter` 在每次配准后累加** — 即使暂停了扫描，配准线程仍在运行，`counter` 持续增长。

3. **`maxThre` 触发是强制的** — 当 `counter / maxThre` 跨越边界时，`needUpdate` 被强制设为 `true`，无视其他条件。

4. **无限循环的根因：** 配准产生新结果 → `counter` 增长 → 跨越 `maxThre` → `needUpdate=true` → `force_run()` → 再次配准 → 循环。

5. **暂停无效的原因：** `RegContinousWithKeyframeWorker` 是独立线程，不检查暂停状态。只要 `m_forceRun=true` 或有新数据，就会继续运行。

---

## 解决方案方向

### 方案 A：条件化 `force_global_optimization()` 调用

**修改点：** `FusionTrackWorker::fusion_operator` line 261-264

**当前代码：**
```cpp
if (auto pPoseWorker = _parentPtr->get_poseFusionWorker_handle()) {
    pPoseWorker->force_global_optimization(nullptr);
}
```

**修改为：**
```cpp
if (auto pPoseWorker = _parentPtr->get_poseFusionWorker_handle()) {
    // 只在非暂停状态下检查 pending update
    if (!_isPaused) {
        pPoseWorker->force_global_optimization(nullptr);
    }
}
```

**优点：** 简单直接，暂停时不再轮询。
**缺点：** 暂停时也不会触发全局优化（不符合需求）。

---

### 方案 B：在 Pause() 时主动触发全局优化

**修改点：** `FusionAlgoManagerTeeth::pause_scan_i()` 或 `SlamInterface::Pause()`

**在暂停逻辑中添加：**
```cpp
// 暂停前先触发全局优化
if (_poseFusionWorker) {
    auto prom = std::make_shared<std::promise<void>>();
    auto fut = prom->get_future();
    _poseFusionWorker->force_global_optimization(prom);
    // 等待优化完成（带超时）
    if (fut.wait_for(std::chrono::seconds(30)) == std::future_status::ready) {
        LogInfo("Global optimization completed before pause.");
    } else {
        LogWarn("Global optimization timed out during pause.");
    }
}
// 然后执行原有的暂停逻辑
```

**优点：** 符合需求，暂停 = 触发全局优化。
**缺点：** 需要确保优化完成后再暂停，可能延长暂停响应时间。

---

### 方案 C：禁用自动触发 + 暂停时手动触发

**修改点：**
1. `algpara.json` 设置 `isApplayRealtimeReg=false` 或新增开关 `autoTriggerOnFrameCount=false`
2. 在 `Pause()` 时调用 `global_optimization()`

**优点：** 完全符合需求，自动触发关闭，暂停时手动触发。
**缺点：** 需要新增配置项，修改面较大。

---

### 方案 D：修复无限循环 + 保留自动触发

**修改点：**
1. `RegContinousWithKeyframeWorker::deal_next()` 检查暂停状态
2. `RealtimeRegistWorker::realTime_regist_callBack()` 检查暂停状态
3. `PoseFusionWorker::force_global_optimization()` 检查暂停状态

**在关键位置添加：**
```cpp
// 检查是否暂停
if (_parentPtr->is_paused()) {
    LogInfo("System paused, skipping optimization trigger.");
    return;
}
```

**优点：** 修复无限循环，保留自动触发机制。
**缺点：** 不符合"暂停时触发全局优化"的需求。

---

## 推荐方案

**方案 B + 方案 C 的组合：**

1. **新增配置项** `autoTriggerRealtimeOpt=false` 到 `algpara.json`
2. **修改 `FusionTrackWorker::fusion_operator`**：
   ```cpp
   if (auto pPoseWorker = _parentPtr->get_poseFusionWorker_handle()) {
       // 只在启用自动触发时检查
       if (_parentPtr->get_realTimeRegParam().autoTriggerRealtimeOpt) {
           pPoseWorker->force_global_optimization(nullptr);
       }
   }
   ```
3. **修改 `SlamInterface::Pause()`**：
   ```cpp
   bool SlamInterface::Pause()
   {
       LogInfo("SlamInterface---> Pause. Triggering global optimization...");
       
       // 暂停前触发全局优化
       bool optSuccess = _fusionMgr->global_optimization();
       if (optSuccess) {
           LogInfo("Global optimization completed successfully before pause.");
       } else {
           LogWarn("Global optimization failed or timed out.");
       }
       
       // 执行原有暂停逻辑
       return _fusionMgr->pause_scan();
   }
   ```

**优点：**
- 完全符合需求
- 保留配置灵活性
- 修复无限循环（因为暂停后不再有新帧触发回调）

**缺点：**
- 需要修改多个文件
- 需要新增配置项

---

---

## switchFrameThreshold 深度分析

### 用户疑问：为什么 `switchFrameThreshold` 看起来"不能修改"？

**答案：`switchFrameThreshold` 本身完全可以修改**（`algPara.json` 有对应字段，`ParamsJson.cpp:361` 会解析它）。

用户说"不能修改"的本质意思是：**把它改大之后（比如改成 999999），全局优化仍然被提前触发了**，好像改了没效果。

### 根因：`check_need_switch()` 的双重 OR 条件

**源码位置：** `PoseFusionWorker.cpp:697-713`

```cpp
bool PoseFusionWorker::check_need_switch()
{
    // 条件 1: 算法引擎原本就请求了更新（如关键帧触发）
    if (_needSwitch) return true;  // ← 直接返回 true，绕过条件 2
    
    // 条件 2: 基于缓冲区的阈值判断（收尾优化）
    std::lock_guard<std::mutex> lock(_mtxForFrameBuffer);
    int threshold = _parentPtr->get_realTimeRegParam().opt.switchFrameThreshold;
    
    if (_newAddFrameBuffer.size() >= threshold) {
        LogInfo("PoseFusionWorker: check_need_switch forced by buffer threshold (size={}, threshold={})", 
            _newAddFrameBuffer.size(), threshold);
        return true;
    }
    
    return false;
}
```

**关键发现：即使你把 `switchFrameThreshold` 改成 999999，条件 1 仍然会绕过它。**

### 为什么优先级这么高？—— `_needSwitch` 的反馈环路

`_needSwitch` 被设置为 `true` 的唯一位置在 `fusion_scan_backField_waitSwitch()` 的 line 448：

```cpp
_needSwitch = true;  // ← 在全局优化执行过程中无条件设置
```

**触发链路（修正版）：**

```
1. 任何原因触发第一次全局优化（比如 UpdateConsole 的 maxUpdateThre 计数器）
   ↓
2. 执行 fusion_scan_backField_waitSwitch() → line 448 设置 _needSwitch=true
   ↓
3. FusionTrackWorker line 199 调用 check_need_switch() → 命中条件 1 → 返回 true
   ↓
4. FusionTrackWorker 暂停融合、调用 switch_fields() → 完成切换
   ↓
5. 但 UpdateConsole 的反馈环路还在运行：
   - 配准结果 → realTime_regist_callBack 存入 pendingDeltaRTs
   - set_update(true) → force_run()
   - deal_next() 检测到 force=true → 再跑一轮配准
   - 配准产生新结果 → 回调通知有更新
   - need_update() 再次返回 true
   ↓
6. force_global_optimization 再次进入 fusion_scan_backField_waitSwitch
   ↓
7. 再次 _needSwitch=true → 回到步骤 3（无限循环）
```

**所以 `switchFrameThreshold` 根本不是问题核心** — 它只是两道门中的第二道，**第一道门 `_needSwitch` 才是被反馈环路反复打开的那道。**

### `_newAddFrameBuffer` 的累积机制

**为什么缓冲区会累积到 50 帧？**

**源码位置：** `PoseFusionWorker.cpp:136-158`

```cpp
void PoseFusionWorker::add_frame_to_group(ptrScanData buildFusionData, bool isFusionSuccess)
{
    add_frame_to_buffer(buildFusionData, isFusionSuccess);  // 先塞进 _newAddFrameBuffer
    
    // 非阻塞抢锁：
    bool updating = _mtxForUpdata.try_lock();
    
    if (updating) {
        // 成功 → 表示当前没有人在做"切换场"
        frameNumInBuffer = add_frames_from_buffer();  // 清空 buffer
        _mtxForUpdata.unlock();
    }
    // 失败 → 帧留在 buffer 中持续累积！
}
```

**关键点：**
- 每帧调用 `add_frame_to_group()` → 塞入 `_newAddFrameBuffer`
- 如果 `_mtxForUpdata` 被占用（后场正在优化）→ `try_lock()` 失败 → 帧留在 buffer 中
- 后场优化期间，前场持续扫描 → buffer 持续累积
- 累积到 50 帧 → 触发条件 2

**但这只是次要触发路径。主要问题仍然是条件 1 的反馈环路。**

---

## 方案 E+ (优化版)

基于以上分析，方案 E（B+C 组合）需要进一步优化以彻底阻断反馈环路：

### 核心修改点对比

| 修改点 | 原方案 E | 方案 E+ (优化) |
|---|---|---|
| **禁用自动触发** | `FusionTrackWorker` 中跳过 `force_global_optimization` | **同左** + 加 `if (!_isPaused)` 条件保护 |
| **暂停时触发** | `pause_scan_i()` 中调用 `global_optimization()` | **同左** — 通过 `_forceOptimizationCallback` |
| **循环防护** | 无 | **新增** — `force_global_optimization` 中检查 `_isPaused`，非暂停时拒绝触发 |
| **`_needSwitch` 重置** | 未处理 | **关键新增** — 确保 `switch_scan_back_field` 结束时 `_needSwitch=false`（line 391 已有），但必须确保循环防护生效 |
| **switchFrameThreshold** | 未处理 | **保持原值不动** — 在自动触发被禁用后，此参数变得无意义（因为 `_needSwitch` 不会再被循环设置为 true）。但保持原值，将来重新启用自动触发时自然恢复 |

### 方案 E+ 的三处关键修改

#### 修改 1: `FusionTrackWorker.cpp` line 263 — 禁用扫描期间的自动轮询

**目的：** 阻断 `force_global_optimization` 的每帧轮询，防止自动触发。

```cpp
// 原代码:
force_global_optimization(nullptr);

// 修改为:
// [Plan E+] 仅在暂停时允许 force_global_optimization 触发
// 扫描期间不再每帧轮询，避免自动触发全局优化
if (_isPaused) {
    force_global_optimization(nullptr);
}
```

**效果：**
- 扫描期间：`force_global_optimization` 不再被调用 → 不触发自动优化
- 暂停时：`_isPaused=true` → 允许执行 → 触发一次全局优化

---

#### 修改 2: `FusionTrackWorker.cpp` line 199 — 仅在暂停/结束时响应 `_needSwitch`

**目的：** 即使 `_needSwitch` 被设置为 true，也只在暂停或扫描结束时才响应切换请求。

```cpp
// 原代码:
bool need = _parentPtr->get_poseFusionWorker_handle()->check_need_switch();

// 修改为:
// [Plan E+] 只在暂停或扫描结束时响应 _needSwitch
// 扫描期间即使 _needSwitch=true 也不触发切换，避免自动优化
bool need = false;
if (_isPaused || _isStopping) {
    need = _parentPtr->get_poseFusionWorker_handle()->check_need_switch();
}
```

**效果：**
- 扫描期间：即使 `_needSwitch=true`，也不会触发 `switch_fields()` → 不执行全局优化
- 暂停/结束时：允许检查 `_needSwitch` → 执行全局优化

---

#### 修改 3: `TeethSlam.cpp` line 337 — 修复被硬编码禁用的暂停检查

**目的：** 恢复暂停状态检查，确保暂停时后台线程能正确停止。

```cpp
// 原代码:
if (0 && _isPause)  // 硬编码禁用！导致暂停无效

// 修改为:
if (_isPause)  // 恢复暂停检查
```

**效果：**
- 暂停时：后台线程检测到 `_isPause=true` → 停止处理 → 不再产生新的配准结果
- 阻断反馈环路：没有新配准结果 → 不触发 `set_update(true)` → 不再 `force_run()` → 循环终止

---

### 方案 E+ 的完整工作流程

#### 扫描期间（自动触发已禁用）：

```
1. FusionTrackWorker 每帧处理
   ↓
2. line 263: if (_isPaused) → false → 跳过 force_global_optimization
   ↓
3. line 199: if (_isPaused || _isStopping) → false → need=false
   ↓
4. 不触发 switch_fields() → 不执行全局优化
   ↓
5. 继续扫描下一帧
```

#### 暂停时（触发全局优化）：

```
1. 用户点击"暂停扫描"
   ↓
2. SlamInterface::Pause() 调用 _fusionMgr->global_optimization()
   ↓
3. TeethSlam::global_optimization() 调用 _forceOptimizationCallback
   ↓
4. 回调到 FusionAlgoManagerTeeth::force_optimization_callback()
   ↓
5. 调用 PoseFusionWorker::fusion_scan_backField_waitSwitch(true)
   ↓
6. 执行全局优化 → _needSwitch=true (line 448)
   ↓
7. FusionTrackWorker 下一帧:
      - line 263: if (_isPaused) → true → 调用 force_global_optimization
      - line 199: if (_isPaused) → true → need = check_need_switch() → true
      - 触发 switch_fields() → 完成切换
   ↓
8. 优化完成 → _needSwitch=false (line 391)
   ↓
9. TeethSlam line 337: if (_isPause) → true → 后台线程停止
   ↓
10. 无新配准结果 → 反馈环路终止 → 无循环
```

---

### 方案 E+ 的优势

| 优势 | 说明 |
|---|---|
| **完全符合需求** | 扫描期间无自动触发，暂停时触发全局优化 |
| **保留配置灵活性** | 所有参数和代码逻辑完整保留，将来移除 `if (_isPaused)` 保护即可重新启用 |
| **修复无限循环** | 三处修改协同工作，彻底阻断反馈环路 |
| **最小侵入性** | 仅修改 3 处条件判断，不改变核心算法逻辑 |
| **易于回退** | 所有修改都是条件保护，删除保护即可恢复原行为 |

---

### 为什么 `switchFrameThreshold` 不需要修改？

**答案：在方案 E+ 中，`switchFrameThreshold` 变得无意义。**

**原因：**
1. 修改 1 禁用了扫描期间的 `force_global_optimization` 轮询 → `_needSwitch` 不会被设置为 true
2. 修改 2 禁用了扫描期间对 `check_need_switch()` 的响应 → 即使 `_needSwitch=true` 也不触发
3. 因此 `check_need_switch()` 的两个条件都不会在扫描期间生效：
   - 条件 1: `_needSwitch` 不会被设置
   - 条件 2: `_newAddFrameBuffer.size() >= switchFrameThreshold` 即使满足也不响应

**保持 `switchFrameThreshold=50` 的好处：**
- 将来重新启用自动触发时，参数自然恢复工作
- 不需要额外的配置管理
- 代码逻辑完整保留，易于维护

---

## 实现记录

### 第 1 轮实现（方案 E+ 初版，3 处修改）

**修改 1:** `FusionTrackWorker.cpp` line 264 — 包裹 `if (_isPaused)` 保护  
**修改 2:** `FusionTrackWorker.cpp` line 199 — 包裹 `if (_isPaused || _toStop || _isStopped)` 保护  
**修改 3:** `TeethSlam.cpp` line 337 — `if (0 && _isPause)` → `if (_isPause)`  

**测试结果：失败。** 用户手工测试日志 `260418-164752.log` 显示：
- 扫描期间仍出现 `GLOBAL_OPT_START`（2 次自动触发）
- 暂停后没有触发全局优化

### 第 1 轮失败根因分析

**根因 1：DLL 未同步。** `slam_frame` 编译产物（16:44:42）没有复制到 `dentalscanserviceinterface/build/Release/`（仍为 11:17:41 旧版）。SHA256 不匹配确认。

**根因 2：FusionTrackWorker 主循环时序缺陷。** 当 `_isPaused=true` 时，`fusion_operator()` 主循环在 line 170-176 被 `continue` 短路：
```cpp
// line 170-176
if (_isPaused) {
    if (_toStop) break;
    CompleteFrame(buildFusionData, DROPPED_BY_PAUSE);
    continue;  // ← 直接跳回循环顶部，后面的代码全部跳过
}
// line 200: check_need_switch 保护 ← 永远不执行
// line 264: force_global_optimization 保护 ← 永远不执行
```
因此修改 1 和修改 2 在暂停状态下**完全不生效**。

**根因 3：`SlamInterface::Pause()` 从未调用全局优化。** Pause 接口仅调用 `fusion_pause()`，不触发 `global_optimization()`。这是"暂停后没有全局优化"的直接原因。

### 第 2 轮实现（修正版，新增修改 4）

**保留修改 1-3**（阻断扫描期间的自动触发路径 + 恢复暂停数据拦截）。

**新增修改 4:** `SlamInterface.cpp` line 128 — Pause 中主动调用全局优化：
```cpp
bool SlamInterface::Pause()
{
    _fusionMgr->fusion_pause();
    
    // 暂停后对历史帧执行一次全局优化
    if (_fusionMgr) {
        LogInfo("SlamInterface---> Pause: triggering global optimization on historical frames...");
        bool optOk = _fusionMgr->global_optimization();
        LogInfo("SlamInterface---> Pause: global optimization %s.", optOk ? "succeeded" : "failed");
    }
    
    LogInfo("SlamInterface---> Pause.");
    return true;
}
```

**编译验证：** Release 构建通过（Slam.dll + SlamSample.exe）  
**DLL 同步：** 三处路径 SHA256 一致，时间戳 2026/4/18 17:08:12

### 完整修改清单（7 处）

| # | 文件 | 修改内容 | 目的 |
|---|---|---|---|
| 1 | `FusionTrackWorker.cpp` | `force_global_optimization` 包裹 `if (_isPaused)` | 扫描期间不轮询全局优化 |
| 2 | `FusionTrackWorker.cpp` | `check_need_switch` 包裹 `if (_isPaused \|\| _toStop \|\| _isStopped)` | 扫描期间不响应切换请求 |
| 3 | `TeethSlam.cpp` | `if (0 && _isPause)` → `if (_isPause)` | 恢复暂停时的数据拦截 |
| 4 | `SlamInterface.cpp` | Pause 中新增 `global_optimization()` 调用 | 暂停时触发全局优化 |
| 5 | `ContinuousRegistrationWithKeyframe.h/.cpp` | Worker 增加 `m_requestPause` 标志和 `set_pause()` 方法；外层类增加 `pause_worker()`/`resume_worker()` | 配准线程暂停能力 |
| 6 | `ContinuousRegistrationWithKeyframe.cpp` | `func()` 线程主循环检查 `m_requestPause`，暂停时 sleep 而非调用 `deal_next()` | 阻断 force_run 反馈环路 |
| 7 | `FusionAlgoManagerTeeth.cpp` | `pause_scan_i()` 中调用 `pause_regist_worker()`；`restart_scan_i()` 中调用 `resume_regist_worker()` | 暂停/恢复时联动配准线程 |

中间层代理：`RealtimeRegistWorker.h/.cpp` 增加 `pause_regist_worker()`/`resume_regist_worker()` 方法（`dynamic_cast` 到 `RegContinousWithKeyFrame` 调用 `pause_worker()`/`resume_worker()`）。`PoseFusionWorker.h/.cpp` 增加同名代理方法。

---

### 第 2 轮测试结果（日志 `260418-171028.log`）

**✅ 扫描期间无 `GLOBAL_OPT_START`** — 修改 1/2 生效。

**✅ 暂停后触发了全局优化** — 修改 4 生效（line 4401: `triggering global optimization on historical frames`）。

**❌ 暂停后仍出现死循环** — `FORCE RUN` 从 17:10:53 持续到日志结束（17:17:41），约 270 次循环，每次 ~1.5 秒。

**根因：** `RegContinousWithKeyframeWorker` 后台线程（`func()` 方法）是 `while(true)` 无限循环，每次迭代调用 `deal_next()`。暂停时没有任何人设置 `m_requestStop`（只有销毁时才设置），也没有暂停检查。`deal_next()` 内部的 `force_run` 反馈环路持续驱动配准。

**修复（第 3 轮）：** 给 `RegContinousWithKeyframeWorker` 增加 `m_requestPause` 标志。`func()` 线程主循环检查该标志，暂停时 sleep 等待。`FusionAlgoManagerTeeth::pause_scan_i()` 暂停时设置该标志，`restart_scan_i()` 恢复时清除。

---

## 待验证事项

用户手工运行测试后，检查新日志确认：
1. 扫描期间无 `[AUTO-TRIGGER]` 或 `GLOBAL_OPT_START`
2. 暂停后出现 `triggering global optimization on historical frames` 日志
3. 暂停后出现 `registration worker paused` 日志，且**不再有 `FORCE RUN` 循环**
4. 系统不死机

---

## 第 4 轮问题复盘（日志 `260418-175135.log`）

### 当前现象

用户进一步反馈：

1. 暂停后的死循环问题已经解除。
2. 但从业务预期看，点击暂停后**似乎没有真正执行一次完整的全局优化**。
3. 用户明确指出：按理应走 `_useTeethScanOptDirectImpl=false` 路径；并且一旦进入真正的优化流程，应该包含关键帧选择、分组、优化 RT 计算等一系列耗时动作，**不可能在 1ms 内结束**。

### 日志事实

日志 `260418-175135.log` 表明：

- 每次暂停都出现了：
  - `SlamInterface---> Pause: triggering global optimization on historical frames...`
  - `Using ContinuousRegistration for global optimization`
  - `PoseFusionWorker: [AUTO-TRIGGER] Pending update detected. Moving to sync waitSwitch (Direct)...`
  - `TeethSLAM::global_optimization finished successfully.`
  - `global_optimization: callback triggered with ... valid points`
- 但是整个 `global_optimization()` 调用几乎瞬间结束（<1ms）
- 这与“真正的全局优化”应有的耗时完全不符

### 关键结论

**结论：当前 Pause 时触发的并不是一轮完整的全局优化，而只是“消费已有 pending update”的快速路径。**

也就是说：

- 从接口层面看，`Pause()` 的确触发了 `global_optimization()`
- 但从算法层面看，这次调用并没有主动发起一轮新的 ContinuousRegistration 配准计算
- 它只是检查 `RealtimeRegistWorker::_hasPendingUpdate`，若存在 pending update，则调用 `fusion_scan_backField_waitSwitch(false)` 将已有结果应用到前场
- 因此用户观察到的“没有真正跑优化”是正确的

### 根因分析

#### 1. 当前确实走的是 `_useTeethScanOptDirectImpl=false` 路径

日志已明确打印：

```text
Using ContinuousRegistration for global optimization
```

对应 `TeethSLAM::global_optimization()` 中的 `else` 分支：

```cpp
else {
    LogInfo("Using ContinuousRegistration for global optimization");
    if (_bufferForFusion)
    {
        if (_forceOptimizationCallback) {
            auto prom = std::make_shared<std::promise<void>>();
            auto fut = prom->get_future();
            _forceOptimizationCallback(prom);
            ... 等待 promise 完成 ...
        }
        ... 读取前场点云并回调 ...
        return true;
    }
}
```

#### 2. `_forceOptimizationCallback` 并不会主动发起一轮新的配准

当前 callback 链路：

```text
SlamInterface::Pause()
  → FusionAlgoManagerTeeth::global_optimization()
    → fusion_global_optimization(_pFusionTrack)
      → TeethSLAM::global_optimization()
        → _forceOptimizationCallback(prom)
          → PoseFusionWorker::force_global_optimization(prom)
            → RealtimeRegistWorker::need_update()
              → return _hasPendingUpdate
            → 若为 true：fusion_scan_backField_waitSwitch(false)
            → prom->set_value()
```

这里的核心问题是：

`PoseFusionWorker::force_global_optimization()` 只会检查：

```cpp
shouldTrigger = pRealReg->need_update();
```

而 `RealtimeRegistWorker::need_update()` 的实现只是：

```cpp
return _hasPendingUpdate.load();
```

也就是说，这条路径只是在问：

> “当前有没有一份已经算好的 pending RT 更新可供应用？”

它并不会主动做以下任何事情：

- 重新选关键帧
- 重新分组
- 再跑 ICP / registration
- 重新生成优化后的 deltaRTs

因此它不是“发起优化”，而是“消费结果”。

#### 3. 真正的配准计算发生在 `RegContinousWithKeyframeWorker::deal_next()` 后台线程中

真正耗时的动作（关键帧选择、分组、求优化 RT）都在：

```cpp
RegContinousWithKeyframeWorker::deal_next()
```

里面完成。

但是在第 3 轮修复里，为了解除暂停后的死循环，我们新增了 `m_requestPause`，并在：

```cpp
FusionAlgoManagerTeeth::pause_scan_i()
```

中调用了：

```cpp
pause_regist_worker()
```

这意味着：

- 一旦用户点击暂停
- 后台配准线程会被先暂停
- 然后才调用 `global_optimization()`

结果就是：

> 真正负责“算优化结果”的线程已经停了，后续 `global_optimization()` 只能消费暂停前残留的 pending update，自然会在极短时间内结束。

这正是当前行为不符合预期的根本原因。

---

## 方案候选（供审阅）

### 方案 F：暂停时先不暂停配准线程，等它自然完成一轮后再消费结果

#### 思路

调整 `pause_scan_i()` 的时序：

1. 先停止前台扫描（不再接收新帧）
2. 等待 `FusionTrackWorker` 排空
3. **不要立刻暂停 `RegContinousWithKeyframeWorker`**
4. 给后台配准线程一点时间，让它把当前积压帧做完一轮 `deal_next()`
5. 等 `RealtimeRegistWorker::_hasPendingUpdate=true`
6. 再调用 `force_global_optimization()` / `global_optimization()` 消费结果
7. 最后再 `pause_regist_worker()`，防止死循环

#### 优点

- 最符合现有架构
- 不需要重写 ContinuousRegistration 的优化入口
- 用户点击暂停后，确实会触发一轮完整的配准计算

#### 缺点

- Pause 响应时间会增加（需等待一轮配准完成）
- 需要加等待条件和超时逻辑

---

### 方案 G：Pause 时强制走 DirectImpl 路径，执行真正的同步全局优化

#### 思路

无论 `_useTeethScanOptDirectImpl` 当前配置如何，只要是 Pause 触发的全局优化，就统一走 `TeethScanOptDirectImpl::registration()` 那条同步路径。

也就是将 Pause 语义改成：

> “暂停扫描后，立刻在主线程上对全部历史帧执行一次真正的 TeethScanOptDirectImpl 全局优化。”

#### 优点

- 语义最清晰
- 一定会执行完整的关键帧选择 / 分组 / ICP / RT 优化
- 用户可感知的耗时和效果会更符合预期

#### 缺点

- 与当前 `_useTeethScanOptDirectImpl=false` 的配置语义不完全一致
- 需要确认 `_teethScanOptDirectImpl` 在 false 模式下是否始终已初始化、可安全调用
- 引入“运行时分支与配置分支不一致”的设计复杂度

---

### 方案 H（推荐）：延迟暂停配准线程，先等 ContinuousRegistration 完成一轮再冻结系统

#### 核心思路

保持 `_useTeethScanOptDirectImpl=false` 的路径语义不变，继续使用 ContinuousRegistration；但修正 Pause 时序：

**不要在 `pause_scan_i()` 一开始就暂停后台配准线程。**

新的时序：

```text
1. pause_fusion()                 // 停止接收新帧
2. 等待 FusionTrackWorker 排空
3. switch_scan_fields_ifNeeded()
4. 保持后台配准线程继续运行一小段时间
5. 等待其完成一轮 deal_next()，直到 _hasPendingUpdate=true（或超时）
6. 调用 global_optimization() / force_global_optimization() 消费结果
7. 再 pause_regist_worker()，冻结后台线程
```

#### 为什么推荐它

- **最符合原始需求**：Pause 时触发的仍是 ContinuousRegistration 体系下的一轮完整优化
- **不篡改配置语义**：既然你预期 `_useTeethScanOptDirectImpl=false`，就不应该在 Pause 时偷偷切换到 DirectImpl
- **改动集中**：主要是调整 Pause 时序与等待条件，不必重构整条优化链路
- **可控**：可通过日志明确看到“关键帧选择 → callback → pending update → 应用结果”的全过程

#### 风险与注意事项

- 必须加入超时保护，避免再次引入“Pause 卡住”
- 必须在真正消费完 pending update 之后再冻结后台配准线程
- 可能需要额外日志明确区分：
  - “消费已有 pending update”
  - “等待后台线程生成新的 pending update”

---

## 当前推荐

**推荐方案 H。**

原因：

1. 保持 `_useTeethScanOptDirectImpl=false` 的架构预期不变
2. 修复的是 Pause 时序问题，而不是强行切到另一套实现
3. 与用户原始需求最一致：
   - 打开 `bEnable=true`
   - 关闭扫描期间自动触发
   - 在 Pause 时触发一次真正的全局优化
   - 将来帧数触发逻辑仍可恢复

换句话说，当前真正的问题不是“优化没被调用”，而是：

> Pause 太早把配准线程冻住了，导致后续只能消费旧结果，无法在 Pause 当下真正完成一轮新的 ContinuousRegistration 优化。

---

## 第 5 轮实现记录（执行方案 F）

### 本轮目标

根据用户最新指令，先执行 **方案 F**：

> Pause 时不立即冻结 ContinuousRegistration 后台配准线程，而是先让它自然完成一轮新的优化并生成 fresh pending update；随后再消费该结果，并在消费完成后暂停后台配准线程。

### 本轮实际改动

#### 改动 1：取消 `pause_scan_i()` 中“过早暂停配准线程”

文件：`FusionAlgoManagerTeeth.cpp`

- 删除了 `pause_scan_i()` 结尾处立即调用 `pause_regist_worker()` 的逻辑
- 保留前台扫描暂停与 `switch_scan_fields_ifNeeded()`

这样 Pause 之后，后台配准线程还能继续自然完成一轮 `deal_next()`。

#### 改动 2：`RealtimeRegistWorker` 增加 fresh pending 等待能力

文件：`RealtimeRegistWorker.h/.cpp`

- 新增：`wait_for_fresh_pending_update(int timeout_ms)`
- 新增：`_pendingGeneration` 原子计数器
- 在 `realTime_regist_callBack()` 中，每次生成新的 pending update 时递增 generation

用途：

- 区分“旧的 pending update”与“Pause 之后新生成的一轮 pending update”
- `PoseFusionWorker` 可据此等待真正的新一轮优化结果，而不是误消费旧结果

#### 改动 3：`PoseFusionWorker::force_global_optimization()` 改为支持等待 fresh pending

文件：`PoseFusionWorker.cpp`

新逻辑：

1. 先检查当前是否已有 pending update
2. 如果没有，则调用 `wait_for_fresh_pending_update(15000)` 等待一轮新的配准结果
3. 等 fresh pending 到达后，再执行 `fusion_scan_backField_waitSwitch(false)` 消费结果
4. 消费成功后，再调用 `pause_regist_worker()` 冻结后台配准线程

这样 Pause 时就不是“立即消费旧结果”，而是“先等一轮新结果，再消费”。

### 编译与同步结果

- `slam_frame` Release 构建通过
- `Slam.dll` 已同步到：
  - `D:\code\slam_frame\dist\bin\Release\Slam.dll`
  - `D:\code\ThirdPartyLibraries\SlamInstall\bin\Slam.dll`
  - `D:\code\dentalscanserviceinterface\build\Release\Slam.dll`
- 三处 SHA256 一致：`4984E5DD434D6D3D1BCFABCFA76CB80B63BEE4C40442FF44E59E6125860A88F7`
- 最新编译时间：`2026/4/19 18:32:51`

### 当前验证状态

本轮**已完成代码实现、编译、DLL 同步**。

但由于 Pause 场景需要真实 UI 点击与运行日志验证，当前还**没有新的运行日志**来证明：

1. 扫描期间仍无自动实时优化
2. Pause 后确实等待并执行了一轮新的 ContinuousRegistration 优化
3. Pause 后无死循环

因此本轮状态应表述为：

> **方案 F 已落地到代码并完成构建同步；功能验证待下一份运行日志确认。**

### 下一次日志应重点关注的证据

下一份测试日志需要重点确认：

1. Pause 之后是否出现：
   - `No pending update yet. Waiting for one fresh optimization round...`
   - `RealtimeRegistWorker: fresh pending update observed after pause request.`
2. 之后才出现：
   - `PoseFusionWorker: [AUTO-TRIGGER] Pending update detected...`
   - `TeethSLAM::global_optimization finished successfully.`
3. `global_optimization()` 的耗时是否明显大于此前的 `<1ms`
4. Pause 后是否仍无持续 `FORCE RUN` 死循环

### 第 5 轮补丁修正：避免旧 pending 短路 fresh pending 等待

在执行方案 F 后，最新日志（`260419-185004.log`）暴露了一个实现细节问题：

- `Pause()` 的确调用了 `global_optimization()`
- 但 `PoseFusionWorker::force_global_optimization()` 仍然会先看 `need_update()`
- 只要检测到一个**旧的 pending update**，就会立刻消费它
- 导致根本不会进入“等待 fresh pending update”的逻辑

这就是为什么日志里：

- 没有出现 `Waiting for one fresh optimization round...`
- 却仍然立刻出现 `Pending update detected` 和 `global_optimization finished successfully`

#### 本次补丁

文件：`PoseFusionWorker.cpp`

将 `force_global_optimization()` 的逻辑改为：

- **显式 Pause / GlobalOptimization 调用（`prom != nullptr`）**：
  - 不再先检查旧 pending
  - 直接进入 `wait_for_fresh_pending_update(15000)`
- **扫描期轮询调用（`prom == nullptr`）**：
  - 仍保留原来的 `need_update()` 快速消费逻辑

这样可以确保：

> Pause 场景下，必须等待一轮新的 ContinuousRegistration 结果，而不是误消费 Pause 之前残留的旧结果。

#### 编译与同步结果

- Release 构建通过
- 三处 `Slam.dll` SHA256 一致：`862A93A00E73682E46E21402968CD767B1076E7F47815BC47EDA7C2310373373`
- 最新编译时间：`2026/4/19 18:55:20`

### 第 6 轮补丁修正：Pause 后对后台注册线程做“硬冻结”

在日志 `260419-193014.log` 中，虽然已经出现：

- `Explicit optimization request received. Waiting for one fresh optimization round...`
- `fresh pending update observed after pause request.`

说明方案 F 的核心路径已经跑通；但 Pause 完成后仍连续出现多次 `FORCE RUN`，表明后台注册线程没有真正冻结。

#### 根因

`pause_regist_worker()` 最终只是调用：

```cpp
RegContinousWithKeyframeWorker::set_pause(true)
```

而之前的 `set_pause(true)` 只设置了 `m_requestPause = true`，**没有清理已经置位的 `m_forceRun`**。因此即使 Pause 完成，后台线程仍可能被残余的 `force_run` 请求继续拉起若干轮 `deal_next()`。

#### 本次修正

文件：`ContinuousRegistrationWithKeyframe.cpp`

- 在 `RegContinousWithKeyframeWorker::set_pause(true)` 中新增：

```cpp
if (pause) {
    m_forceRun = false;
}
```

作用：

- Pause 完成后不仅进入 paused 状态
- 还会清掉残余的 `force_run` 标志
- 防止后台线程在 Pause 之后继续被旧请求拉起多轮 `deal_next()`

文件：`PoseFusionWorker.cpp`

- 新增日志：

```cpp
PoseFusionWorker: Fresh pending update consumed. Pausing registration worker after optimization.
```

用于下一轮日志中明确验证：

1. fresh pending 确实被消费
2. 消费之后确实进入了后台线程冻结动作

#### 编译与同步结果

- Release 构建通过
- 三处 `Slam.dll` SHA256 一致：`D7E5B6F873AACDB4AF77511A0EAF8B6BF901E8BB8EF0680CA6C5A1EE26E037E0`
- 最新编译时间：`2026/4/19 19:38:07`

---

## 后续优化路线评估（在当前方案 F 收口后继续发掘更优方案）

### 当前方案 F 的局限

方案 F 目前已经具备以下能力：

- 扫描期间不自动触发全局优化
- Pause 时会等待一轮 fresh pending update
- Pause 后不会再陷入持续死循环

但它的实现仍然偏“补丁式”，核心原因是：

1. Pause 语义并不是一个一等状态，而是分散在多个标志与时序条件中
2. 关键行为依赖以下组合关系共同成立：
   - `prom != nullptr`
   - `_hasPendingUpdate`
   - `_pendingGeneration`
   - `m_needUpdate`
   - `m_forceRun`
   - `m_requestPause`
3. 从可维护性角度看，当前 Pause 优化不是“被一个明确对象拥有”，而是跨多层协同形成的结果

换言之：

> 当前方案 F 已经功能可用，但从长期维护、可解释性、抗回归能力来看，仍然偏脆弱。

---

## 备选方案评估

### 方案 A：保留 ContinuousRegistration，但将 Pause 优化升级为“带请求 ID 的一次性命令”

#### 核心思想

不要再通过“generation 变大了没有”来推断 Pause 触发的那轮优化是否完成，而是引入显式的 request/result 绑定：

- Pause 发起一个 `requestId`
- 后台配准线程处理这一轮请求
- 回调返回的结果也带上同一个 `requestId`
- `PoseFusionWorker` 只消费这一轮匹配的结果

#### 优点

- 保留现有 ContinuousRegistration 路线
- 解决“fresh pending 是不是这次 Pause 的结果”这一类语义不清问题
- 比当前 generation 检测更稳定、更易调试

#### 缺点

- 仍然延续 callback + pending update 架构
- 还是跨多层协同，不如同步事务那样直观

#### 风险等级

低到中

#### 适用场景

如果团队希望在**不切换优化引擎**的前提下，把当前方案 F 打磨得更工程化，则方案 A 是最自然的演进方向。

---

### 方案 B：Pause 时统一走 DirectImpl，ContinuousRegistration 仅负责扫描期间的增量位姿维护

#### 核心思想

将职责明确拆开：

- **扫描期间**：ContinuousRegistration 只负责增量配准 / 位姿维护
- **点击 Pause**：统一切到 `TeethScanOptDirectImpl::registration()` 路径，做一次真正的同步全局优化

也就是说，Pause 优化不再依赖：

- pending update
- `_pendingGeneration`
- `force_run`
- `m_requestPause`

而是直接把 Pause 变成一个明确、同步、一次性的“完整优化事务”。

#### 优点

- 最符合用户对“Pause 时做一次真正全局优化”的直觉
- 语义最清晰：Pause = 真优化
- 最容易避免 stale pending / force_run / callback 时序问题
- 从产品行为上最容易解释

#### 缺点

- Pause 路径与扫描期路径将使用两套不同优化引擎
- 需要处理 Pause 后 DirectImpl 结果与扫描期 ContinuousRegistration 内部状态的同步问题
- 如果未来要保持两条路的一致性，需要额外约束

#### 风险等级

中

#### 适用场景

如果团队接受“Pause 是一条独立优化通道”，并把用户体验、语义清晰度放在第一优先级，则这是产品层面最干净的方案。

---

### 方案 C：引入明确的 Pause Optimization 状态机

#### 核心思想

不要再让 Pause 事务依赖散落的布尔状态，而是显式定义状态：

- `Scanning`
- `PauseRequested`
- `DrainingFrontPipeline`
- `OptimizationRequested`
- `OptimizationRunning`
- `OptimizationReadyToApply`
- `ApplyingSwitch`
- `PausedStable`
- `ResumeRequested`

Pause/Resume 的完整生命周期由状态机统一驱动。

#### 优点

- 从架构上最不容易再引入“时序修补式”问题
- 日志、调试、故障定位都会最清晰
- 可同时兼容方案 A 或方案 B 作为内部优化 backend

#### 缺点

- 相比当前代码，改动更偏架构层面
- 需要对 Pause/Resume 全流程收口，而不是局部补丁

#### 风险等级

中

#### 适用场景

如果这个 Pause/Resume/Optimize 能力会长期存在，并且后续还会不断演进，那么状态机是最值得的长期投入。

---

### 方案 D：抽象一个 Pause Optimization Backend 接口，允许 ContinuousReg / DirectImpl 插拔

#### 核心思想

将 Pause 优化抽象成统一接口：

- `PauseOptimizer::runOnce()`

底层可以有两种实现：

- `ContinuousRegPauseOptimizer`
- `DirectImplPauseOptimizer`

这样 Pause 流程固定，但具体优化后端可切换。

#### 优点

- 便于实验与 AB 对比
- 有利于逐步从当前方案 F 迁移到更干净的方案

#### 缺点

- 抽象层增加，如果没有明确切换需求，可能显得过度设计

#### 风险等级

中

---

## 推荐结论

### 保守演进推荐

如果希望在当前基础上继续稳定演进、尽量少动现有结构：

> **推荐方案 A**：保留 ContinuousRegistration，但把 Pause 优化改造成“带 requestId 的一次性命令”。

这是当前方案 F 最自然、最稳妥的升级版。

### 产品语义最优推荐

如果希望 Pause 的语义最清晰，且更符合“点击暂停就做一次真正完整全局优化”的直觉：

> **推荐方案 B**：Pause 统一走 DirectImpl，ContinuousRegistration 只负责扫描期间增量维护。

### 长期架构推荐

如果这个能力将长期维护并持续扩展，最值得的目标形态是：

> **方案 C + 方案 B 组合**：
> - 用状态机统一 Pause/Resume 生命周期
> - 用 DirectImpl 作为 Pause 的唯一优化后端

这个组合的好处是：

- 扫描期间：无自动优化
- Pause：只做一次明确、同步的真正优化
- Paused：进入稳定冻结状态
- Resume：从已同步的优化结果恢复扫描

也就是说，它最接近最终理想模型：

> **扫描期与 Pause 期职责彻底分离，Pause 成为一个边界清晰、可验证、不可歧义的优化事务。**

---

## 当前建议

在当前版本已经基本可用的前提下，建议分两阶段推进：

### 阶段 1（近期）

- 先保留当前方案 F 收口版本作为可用实现
- 如果还要继续增强稳定性，优先做**方案 A**（requestId 化）

### 阶段 2（中长期）

- 如果确认 Pause 优化会长期保留并成为产品能力的一部分
- 则逐步演进到**方案 C + 方案 B**

这样既不打断当前可用版本，也给后续长期重构留下了清晰路线。

---

## 方案 C+B 实施（当前版本）

### 决策

用户选择直接实施 **方案 C + 方案 B 组合**，跳过方案 A 演进。

理由：
- 方案 F 虽然功能可用，但补丁式实现跨多层协同，维护脆弱
- 用户希望一次性建立清晰的 Pause/Resume 架构
- 将来帧数触发逻辑仍可恢复，不破坏

### 架构概述

**核心原则：扫描期与 Pause 期职责彻底分离**

- **状态机**（方案 C）：`FusionAlgoManagerTeeth` 拥有 `PauseResumeState` 生命周期
- **DirectImpl 优化后端**（方案 B）：Pause 时统一切换到 `TeethScanOptDirectImpl::registration()`，做一次同步全局优化
- **ContinuousRegistration**：仅在扫描期间使用，不参与 Pause 优化路径

### 状态机定义

```
Running → [pause request] → PauseOptimizing → [optimization done] → Paused
Paused  → [resume request] → Running
```

| 状态 | 含义 |
|---|---|
| `Running` | 正常扫描中，不接受 Pause 路径优化 |
| `PauseOptimizing` | 已收到 Pause 请求，正在执行 DirectImpl 全局优化 |
| `Paused` | 优化完成，扫描完全暂停 |

### 代码变更清单

#### 1. FusionAlgoManagerTeeth.h

新增：

```cpp
enum class PauseResumeState {
    Running,
    PauseOptimizing,
    Paused
};

// 私有成员
PauseResumeState _pauseResumeState = PauseResumeState::Running;

// 私有方法
bool pause_and_commit_optimization_i();
```

#### 2. FusionAlgoManagerTeeth.cpp

**`fusion_pause()` 重写：**

- 状态机驱动：检查 `_pauseResumeState == Running` 才接受 Pause
- 转入 `PauseOptimizing` 状态
- 调用 `pause_and_commit_optimization_i()`（内部方法）
- 完成后转入 `Paused` 状态
- 非 Running 状态下调用时打印警告并直接返回

**`fusion_resume()` 增强：**

- 新增 `Paused` 前置检查：仅当 `_pauseResumeState == Paused` 时才执行 resume
- 非 Paused 状态下调用时打印警告并直接返回
- Resume 后将状态重置为 `Running`

**`pause_and_commit_optimization_i()`（新增方法）：**

```cpp
bool FusionAlgoManagerTeeth::pause_and_commit_optimization_i()
{
    // 1. 先暂停扫描引擎（停止新帧输入）
    pause_scan_i();

    // 2. 切换到 DirectImpl 模式执行全局优化
    std::lock_guard<std::recursive_mutex> rangeLock(_mtxForRangeImgs);
    bool oldMode = _useTeethScanOptDirectImpl;
    set_optimization_mode(true);   // 强制 DirectImpl

    bool ret = fusion_global_optimization(_pFusionTrack);

    set_optimization_mode(oldMode); // 恢复原配置

    // 3. 刷新展示数据
    update_scanMesh_i();
    update_scanCloud_i();

    return ret;
}
```

关键设计决策：
- `pause_scan_i()` 先于优化调用，确保扫描引擎停止输入
- `_mtxForRangeImgs` 保护帧数据一致性
- 临时切换 DirectImpl 模式，优化完成后恢复原配置
- 优化后立即刷新 Mesh 和 Point Cloud 展示

#### 3. SlamInterface.cpp

**`Pause()` 简化：**

```cpp
bool SlamInterface::Pause()
{
    _fusionMgr->fusion_pause();
    LogInfo("SlamInterface---> Pause.");
    return true;
}
```

- 不再单独调用 `global_optimization()`
- 优化逻辑完全由 `fusion_pause()` 内部状态机驱动
- `SlamInterface` 不感知优化细节

### 编译与同步

- Release 构建通过
- 三处 `Slam.dll` SHA256 一致：`38646A5D63C6E4137A7811745ADD5CEEFCA613E4E8CCB368255EA5163F8D6D76`
- 同步时间：2026/4/19

### 预期日志行为

正常流程（Pause → Optimization → Paused）：

```
FusionAlgoManagerTeeth: Pause requested, state=Running → PauseOptimizing
TeethScanOptDirectImpl: Using TeethScanOptDirectImpl for global optimization
TeethScanOptDirectImpl: Direct global optimization completed. Duration=XXXms
FusionAlgoManagerTeeth: Pause optimization done, state=PauseOptimizing → Paused
SlamInterface---> Pause.
```

异常情况（重复 Pause / 非法 Resume）：

```
FusionAlgoManagerTeeth: fusion_pause called but state=Paused, ignoring
FusionAlgoManagerTeeth: fusion_resume called but state=Running, ignoring
```

### 与方案 F 的关系

- 方案 F 的修改仍保留在代码中（`FusionTrackWorker` 的 `_isPaused` 保护、`ContinuousRegistrationWithKeyframe` 的 `m_forceRun` 清空等）
- C+B 路径下，Pause 不再经过 `FusionTrackWorker` 主循环的 `force_global_optimization` 分支
- 方案 F 的保护逻辑成为冗余安全网，不会产生冲突
- 未来清理时可移除方案 F 的补丁代码

### 已知限制（本版本不处理）

1. **前台运行态不同步**：DirectImpl 优化后更新 `_rangeImgs` 和后台场，但不同步前台运行态（`_volumeFront->_rtRecord`、`_dataForTrack._globalPos`、`_rtToGlobalOfFramePre`、`_framePre`、`_theLastFrame`）
2. **isDel 结果未应用**：DirectImpl 标记删除的帧不会从 `_rangeImgs` 中移除
3. **前后台场切换依赖旧路径**：`switch_fields()` 仍有 `isApplayRealtimeReg` 和 `_needSwitch` 前置条件，C+B 路径下不满足这些条件
4. **帧数触发逻辑暂未恢复**：`algPara.json` 中 `bEnable` 仍为 true，`maxUpdateThre` 仍为 20000，但 C+B 架构已预留恢复空间

### 待用户验证项

- [x] 扫描期间无 `GLOBAL_OPT_START` 日志 — **验证通过** (260419-204506.log)
- [x] 暂停后出现 `Using TeethScanOptDirectImpl for global optimization` 日志 — **验证通过**
- [ ] 暂停后无死循环（日志不再持续输出优化相关信息） — **第一轮部分通过，已修复**
- [x] 暂停后 Mesh/Point Cloud 有视觉更新（优化结果反映在展示上） — **验证通过** (88360 points)
- [ ] Resume 后可继续正常扫描

---

## C+B 第一轮测试日志分析（260419-204506.log）

### 测试结果

| 检查项 | 结果 |
|---|---|
| 扫描期间无 GLOBAL_OPT_START | ✅ 通过 |
| DirectImpl 优化路径触发 | ✅ 通过（300帧、code 0、88148优化点、3.7秒） |
| 暂停后 Mesh 刷新 | ✅ 通过（88360 points） |
| 暂停后不死循环 | ⚠️ 部分通过（3轮残余后自行停止） |
| ContinuousRegistration 不参与 Pause 路径 | ❌ 未通过 |

### 问题

DirectImpl 优化完成后，回调被 `RealtimeRegistWorker` 接收并存储为 pending update，唤醒了 `ContinuousRegistration` 后台线程执行了 3 轮 `deal_next (FORCE RUN)`。

**链路**：
```
DirectImpl callback (88148 points)
  → RealtimeRegistWorker::Callback entered (deltaRts size: 301)
  → Stored pending update
  → ContinuousRegistration::deal_next (FORCE RUN) × 3 轮
  → 自行收敛停止
```

### 修复（C+B 补丁 1）

**文件**：`FusionAlgoManagerTeeth.h`

新增公开方法：

```cpp
bool is_scan_running() const { return _pauseResumeState == PauseResumeState::Running; }
```

**文件**：`RealtimeRegistWorker.cpp`

在 `realTime_regist_callBack` 入口处增加状态检查：

```cpp
if (_parentPtr && !_parentPtr->is_scan_running())
{
    LogInfo("RealtimeRegistWorker: Callback discarded (pause state active, not Running).");
    return;
}
```

**效果**：PauseOptimizing / Paused 状态下，DirectImpl 优化完成后触发的回调会被直接丢弃，不再存储 pending update，ContinuousRegistration 后台线程不会被唤醒。

### 编译与同步

- Release 构建通过
- 三处 `Slam.dll` SHA256 一致：`9678A2C682CECDE0FE747EEECF6E4A12B3054FB33155E391C2D90B7548F4F9B2`
- 同步时间：2026/4/19

### 预期新日志行为

修复后，Pause 流程应为：

```
FusionAlgoManagerTeeth: Pause lifecycle entering DirectImpl optimization path.
Using TeethScanOptDirectImpl for global optimization
TeethScanOptDirectImpl::registration() returned with expected code 0
global_optimization: callback triggered with XXXXX optimized points.
RealtimeRegistWorker: Callback discarded (pause state active, not Running).
FusionAlgoManagerTeeth: Pause optimization committed successfully while staying paused.
SlamInterface---> Pause.
```

关键差异：`Callback discarded` 替代了 `Stored pending update`，不再出现 `deal_next called with FORCE RUN`。

---

## C+B 第二轮测试日志分析（260419-210836.log）

### 测试结果

| 检查项 | 结果 |
|---|---|
| 回调 guard（补丁 1） | ✅ 生效：出现 `Callback discarded (pause state active, not Running)` |
| DirectImpl 优化路径 | ✅ 通过：198帧、code 0 |
| ContinuousRegistration 后台线程停止 | ❌ 未停止：仍出现 3 次 `deal_next called with FORCE RUN` |

### 问题

补丁 1（回调 guard）只阻止了新的 pending 存储，但 ContinuousRegistration 后台线程的 `func()` 循环本身没有被暂停。后台线程通过 `m_forceRun` 或自身的唤醒条件继续执行 `deal_next`，每轮产生 callback 被 discard，但线程循环并不因此停止。

回调 guard 是必要的但不充分——还需要冻结后台线程本身。

### 修复（C+B 补丁 2）

**文件**：`FusionAlgoManagerTeeth.cpp`

在 `pause_and_commit_optimization_i()` 中，`pause_scan_i()` 之后追加冻结 ContinuousRegistration 后台线程：

```cpp
pause_scan_i();

// 冻结 ContinuousRegistration 后台线程
if (_poseFusionWorker) {
    _poseFusionWorker->pause_regist_worker();
}
```

调用链：
```
_poseFusionWorker->pause_regist_worker()
  → RealtimeRegistWorker::pause_regist_worker()
  → RegContinousWithKeyFrame::pause_worker()
  → m_pWorker->set_pause(true)
```

对称恢复已在 `restart_scan_i()` 中存在：
```
_poseFusionWorker->resume_regist_worker()
```

### 编译与同步

- Release 构建通过
- 三处 `Slam.dll` SHA256 一致：`7C063237640AA252E488E27A6CBCE22E764CBB05FDCFFAA42FEB2B83090B4EB3`
- 同步时间：2026/4/19

### 预期第三轮日志行为

```
RealtimeRegistWorker: registration worker paused.
FusionAlgoManagerTeeth: Pause lifecycle entering DirectImpl optimization path.
Using TeethScanOptDirectImpl for global optimization
TeethScanOptDirectImpl::registration() returned with expected code 0
global_optimization: callback triggered with XXXXX optimized points.
RealtimeRegistWorker: Callback discarded (pause state active, not Running).
FusionAlgoManagerTeeth: Pause optimization committed successfully while staying paused.
SlamInterface---> Pause.
```

关键差异：`registration worker paused` 出现在 DirectImpl 优化之前，Pause 完成后不再出现任何 `deal_next` 或 `FORCE RUN`。

---

## C+B 第三轮测试日志分析（260419-213140.log）

### 测试结果

| 检查项 | 结果 |
|---|---|
| 补丁 2（registration worker paused） | ✅ 生效 |
| 回调 guard（Callback discarded） | ✅ 生效 |
| Pause 后无 FORCE RUN | ✅ 通过 |
| DirectImpl 多帧联合配准执行 | ✅ 通过（196帧、7组、267对、11次迭代） |
| 位姿实际更新 | ❌ 全部 Diff=0.0000mm |

### 根因分析

Diff=0 的原因：**`bEnable=true` 导致 ContinuousRegistration 在扫描期间持续运行**（日志中看到每帧都在调用 `deal_next` → `registration()`），到 Pause 时帧位姿已经被充分优化。DirectImpl 输入的 RangeImage 携带的是 ContinuousRegistration 优化过的绝对位姿，所以 DirectImpl 计算出的增量 delta 接近零。

### 用户澄清

用户的真实需求：

> "虽然我很乐意实时的增量优化，但是性能卡顿，所以我保留该功能但是关闭，想在暂停的时候调用一次全量的重新的优化。"

即：
1. **扫描期间关闭 ContinuousRegistration**（因 CPU 资源消耗导致卡顿）
2. **Pause 时做一次全量多帧联合配准**（此时 DirectImpl 的输入是原始 tracking 位姿，增量将有实质性修正）
3. **保留 ContinuousRegistration 功能**，将来可通过配置恢复

### 修复（C+B 补丁 3）

**配置修改**：将 `realTimeReg.bEnable` 设为 `false`

| 文件 | 修改 |
|---|---|
| `SlamSample/algPara.json` | `bEnable: true` → `bEnable: false` |
| `build/Release/algPara.json` | `bEnable: true` → `bEnable: false` |
| `build/Release/res/algPara.json` | `bEnable: true` → `bEnable: false` |

当 `bEnable=false` 时：
- `PoseFusionWorker` 构造函数中不创建 `RealtimeRegistWorker`（`_pRealReg == nullptr`）
- ContinuousRegistration 后台线程完全不启动
- 扫描期间只做 tracking，不做增量优化
- Pause 时 DirectImpl 的输入是原始 tracking 位姿，全量联合配准将产生有意义的位姿修正
- 将来恢复：只需将 `bEnable` 改回 `true`

不修改任何代码，仅通过配置切换。
