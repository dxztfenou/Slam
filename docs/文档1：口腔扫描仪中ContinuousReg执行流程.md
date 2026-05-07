# 口腔扫描仪中 ContinuousReg 的执行流程

## 一、角色与位置

**ContinuousRegistration** 是口扫里的**后台全局位姿优化器**：

- 在**独立后台线程**里运行，不阻塞融合/跟踪
- 对**已加入的多帧**做**关键帧 + 普通帧**的全局优化，减小漂移、提高一致性
- 优化完成后通过 **need_update()** 通知前台；前台用 **FastReg** 把新位姿应用到后场并做后场融合

口扫中通过 **RealtimeRegistWork** 持有并驱动 ContinuousReg，帧由 **PoseFusionWorker** 在 `add_frames_from_buffer()` 里添加。

---

## 二、整体数据流（从“加帧”到“回调”）

```
[PoseFusionWorker] add_frames_from_buffer()
        │
        ▼
  _realTimeReg->add_frame() / add_frames()   ← 前台：按帧或批量把 RangeImage + correspondingId 送入
        │
        ▼
  m_parallelAccess.push(cap)   ← 写入线程安全队列，cap = { data, correspondingId, currentId }
        │
        ▼
[RegContinousWithKeyframeWorker 后台线程]
        │
        │  循环: func() → deal_next() → pull_data() → registration() → select_key_frame() → fast_align() → 回调
        │
        ▼
  setUpdate(needUpdate)   ← 若 needUpdate，前台 need_update() 变为 true
  m_callBack(m_cbCahe)    ← 通知前台：优化后的 RT、关键帧/普通帧/删除信息
```

- **前台**：只负责 `add_frame`/`add_frames`、`need_update()`、`done_update()`，以及收到“需要更新”时做后场融合 + FastReg。
- **后台**：不断从队列取帧、做全局优化、选关键帧、快速对齐，最后通过 `setUpdate` 和 `m_callBack` 把结果和“是否要更新”通知出去。

---

## 三、创建与线程启动（只执行一次）

### 1. 创建实例（`realTimeRegistWorker.cpp`）

```cpp
ContinuousRegistration::CallBack func = bind(
    &RealtimeRegistWork::realTime_regist_callBack, this, _1, _2, _3);
_realTimeReg = ContinuousRegistration::create(
    func, ContinuousRegistration::KeyframeDentalVersion, _parentPtr->get_realTimeRegParam().opt);
```

- 口扫使用 **KeyframeDentalVersion**，内部实现为 **RegContinousWithKeyFrame**。

### 2. 后台线程启动（`ContinuousRegistrationWithKeyframe.cpp` 构造函数）

```cpp
m_pWorker = new RegContinousWithKeyframeWorker(&m_parallelAccess, callBack, opt, m_dump, [this](bool b){ this->set_update(b); }, ...);
// Worker 内部:
m_thread = new thread(func, this);   // 线程入口为 func(worker)
```

- 工作线程一经创建就开始循环执行 `func(worker)`，即下面说的 **deal_next() 循环**。

---

## 四、前台：帧如何进入 ContinuousReg

- **入口**：PoseFusionWorker 在 `add_frames_from_buffer()` 里调用  
  `RealtimeRegistWork::add_frame(fusionFrame, toGlobalRt, bFusionSuccess)`（或批量版本）。
- **add_frame 内部**（`realTimeRegistWorker.cpp`）：
  - 把 `PointImage` 转成 `RangeImage`，带上当前位姿 `toGlobalRt`。
  - 根据融合是否成功、位移等决定 **correspondingId**（上一帧或更早的参考帧）。
  - 调用 `_realTimeReg->add_frame(&pRangeImage, corrFrameId)`。

- **RegContinousWithKeyFrame::add_frame**（`ContinuousRegistrationWithKeyframe.cpp`）：
  - 校验数据、拷贝一帧到 `std::shared_ptr<RangeImage>`。
  - 构造 `RegContinuousS::DataCap cap`（data, correspondingId, currentId = m_idx++, 时间戳）。
  - **m_parallelAccess.push(&cap)**：把本帧送入后台的队列。
  - 同时在前台侧维护 `imgs`、`correspondings` 等（用于一致性检查等）。

**add_frames** 同理，只是多帧一起 push 到 `m_parallelAccess`。

---

## 五、后台线程主循环：func() → deal_next()

线程函数（简化）：

```cpp
void RegContinousWithKeyframeWorker::func(RegContinousWithKeyframeWorker* worker)
{
    while (true) {
        worker->m_requestMutex.lock();
        if (worker->m_requestStop) { ... break; }
        worker->deal_next();
        worker->m_requestMutex.unlock();
        this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
```

即：**每次循环做一次 deal_next()，然后休眠 1ms**。  
所有“执行流程”都发生在 **deal_next()** 里。

---

## 六、deal_next() 单轮执行流程（核心）

`deal_next()` 的一轮大致分为：**拉数据 → 全局 registration → 选关键帧 → 快速对齐 → 写回位姿 → 判断是否 need_update → 回调**。

### 6.1 拉取新数据：pull_data(m_keyFrameFlag)

- 从 **m_parallelAccess** 里把尚未处理的 **DataCap** 取出来。
- 对每个新帧：
  - **m_buf.push_back(*p)**：加入 worker 内部缓冲区；
  - **m_extInfo.add_frame(p->data.get())**：更新每帧的索引、包围盒、半径等（用于后续配准与关键帧选择）；
  - 若是 **update_frame**（替换某一帧）则只更新 **m_buf[id]** 和 **m_extInfo**。
- 若本轮没有新数据且 `m_buf.size() == m_deltaRTs.size()`，且非“强制每轮都优化”模式，则 **直接 return**，不做优化。

### 6.2 帧数门槛

- **if (m_buf.size() < 30) return;**  
  不足 30 帧不进行本轮的 registration/关键帧/快速对齐，只拉数据。

### 6.3 取当前位姿与删除标记

- 加锁复制：**rts = m_deltaRTs**，**del = m_isDel**，**lastRT = m_lastRT**（上次前台通知的 RT），**keyFrameFlagLocal = m_keyFrameFlag**。
- 若前台曾 **done_update**，会置 **m_lastChanged**，这里用完后清掉，并据此修正“关键帧被删”等带来的删除链。

### 6.4 全局 Registration：registration(...)

- 输入：当前 **rts**、**lastRT**、**del**、**m_buf**、**m_extInfo**、关键帧标记等。
- 作用：在多帧之间做**全局图优化/配准**，得到新的 **rts**（每帧到全局的位姿）。
- 同时会得到 **b1**（点对质量/变化程度）、**b2**（如定位误差）等，用于后面判断是否 **need_update**。
- 对非关键帧：用 **keyFrameFlagLocal[i].deltaRtFromKeyFrame * rts[correspondingKeyFrame]** 得到其全局 RT。

### 6.5 关键帧选择：select_key_frame(...)

- 根据当前 **rts**、**m_buf**、**m_extInfo** 更新 **m_selector** 中的帧信息。
- 调用 **m_selector.select(isConnect)**（基于连接关系图选关键帧）。
- 更新 **keyFrameFlagLocal**：  
  - 哪些是关键帧 **isKeyframe**；  
  - 普通帧对应的 **correspondingKeyFrame** 和 **deltaRtFromKeyFrame**。
- 条件：通常要 **validSize >= 300** 且比上次选择多约 100 帧才重新选关键帧，避免过于频繁。

### 6.6 再次 pull_data(keyFrameFlagLocal)

- 用新的关键帧标记再拉一次数据（可能把刚算出的关键帧信息与后续新帧合并）。
- 若本次有新数据：
  - 再次修正“关键帧被删”导致的删除链；
  - 执行 **fast_aligin(...)**：在已有关键帧和 rts 基础上，对新帧或未对齐帧做**快速对齐**，更新 **rts** 和 **del**。

### 6.7 是否通知前台更新：m_upConsole.need_update(c4)

- **m_upConsole** 根据：
  - 本轮的 **b1**（点对质量/变化）、**addedNum**、**rts 相对 m_deltaRTs 的增量**；
  - 以及选项 **leastUpdateThre / maxUpdateThre**（最少/最大更新间隔）；
  决定本轮是否算“需要通知前台更新”。
- 若 **b1 >= 128** 会 **force_update**。
- **needUpdate = m_upConsole.need_update(c4)** 为 true 时，表示“后台认为应该用新位姿做后场融合了”。

### 6.8 写回位姿并通知前台

- **m_deltaRTs = rts**，**m_isDel = del**，**m_keyFrameFlag = keyFrameFlagLocal**（加锁写回）。
- **setUpdate(needUpdate)**：  
  - 若 needUpdate 为 true，则 **RegContinousWithKeyFrame::set_update(true)** 把 **m_needUpdate = true**，  
  这样前台下次调用 **need_update()** 会得到 true 并被置回 false。
- **m_callBack(m_cbCahe)**：  
  - **m_cbCahe** 里已填好 **frameInfo**（每帧的 rt、isKey、isNormal、isDel、dstKeyFrameid 等）和 **keyFrameGroup**。  
  口扫侧在回调里根据 **need_update()** 决定是否做后场融合 + FastReg。

---

## 七、前台如何响应“需要更新”

口扫侧（`realTimeRegistWorker.cpp`）在 **realTime_regist_callBack** 中：

```cpp
bool needUpdate = realTimeReg->need_update();
if (needUpdate) {
    _deltaRTs_new = deltaRts;
    create_fast_regist_object();
    _parentPtr->get_poseFusionWorker_handle()->fusion_scan_backField_waitSwitch();  // 后场融合并等待可切换
    if (updated) {
        _deltaRTs = _deltaRTs_new;
        realTimeReg->done_update(deltaRts, needPersists);
    }
    delete_fast_regist_object();
}
```

- **need_update()** 为 true 表示后台刚完成一轮优化并认为应更新。
- 前台保存新 RT、创建 FastReg 对象、执行 **fusion_scan_backField_waitSwitch()**（后场用新位姿融合、等待可切换）。
- 融合/切换成功后调用 **done_update(deltaRts, needPersists)**，后台会 **m_upConsole.updated()** 并更新 **m_lastRT**，从而在下一轮 **deal_next()** 里用“当前前台状态”作为 **lastRT** 继续优化。

---

## 八、流程小结（简图）

```
[前台]
  add_frame/add_frames  →  m_parallelAccess.push(cap)
       ↑
       │  每帧融合后由 PoseFusionWorker 调用
       │
[后台线程循环]
  deal_next() {
    1) pull_data()                    // 从队列取新帧进 m_buf、更新 m_extInfo
    2) if (m_buf.size() < 30) return;
    3) 取 m_deltaRTs / m_isDel / m_lastRT
    4) registration(...)               // 全局优化 → 新 rts
    5) select_key_frame(...)           // 更新关键帧/普通帧标记
    6) pull_data() + fast_align(...)   // 新帧快速对齐
    7) needUpdate = m_upConsole.need_update(...)
    8) m_deltaRTs = rts; setUpdate(needUpdate); m_callBack(m_cbCahe);
  }
       │
       ▼
[前台]
  need_update() == true  →  后场融合 + FastReg  →  done_update(rts, isDel)
```

---
