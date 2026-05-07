# 新帧参与 ContinuousReg 全局优化详解


---

## 一、上次优化成功 + 前后场切换后，新帧与老帧的完整流程

### 1. 起点

- 上次 ContinuousReg 后台全局优化已完成，`need_update() == true`。
- 前台完成**后场融合**并**前后场切换**，调用 `done_update(rts, isDel)`。
- 后台更新 `m_lastRT = rts`。
- 前台开始用新场做跟踪融合，陆续产生几十个新帧。

### 2. 新帧在前台的路径

- **入队**：融合成功 → `add_frame_to_buffer` → `_newAddFrameBuffer.push_back(frameData)`。
- **送入 ContinuousReg**：`add_frames_from_buffer()` 中调用 `_pRealReg->add_frame(currentFrame, currentPose, fusionSuccess)`。
- **correspondingId** 在 `RealtimeRegistWork::add_frame` 中确定：
  - 默认 `corrFrameId = index - 1`（上一帧）；
  - 若与上一帧重心距离 `dis > 7`，则 `bFusionSuccess = false`，并调用 `get_corresponding_frameId(index)` 取重心最近的历史帧；
  - 最终 `_realTimeReg->add_frame(&pRangeImage, corrFrameId)`，`correspondingId` 写入 `DataCap`。
- **进后台队列**：`RegContinousWithKeyFrame::add_frame` 中 `m_parallelAccess.push(&cap)`。

### 3. 后台 deal_next 中的处理

- **pull_data**：从 `m_parallelAccess` 取出新帧，`m_buf.push_back(*p)`，`m_extInfo.add_frame` 为新帧算 indexMaps、centers、radius。此时 `m_buf` = 老帧 0..N-1 + 新帧 N..N+M-1。
- **registration**：
  - 先对**全体帧**（含新帧）做 **fast_align**，给新帧**初始位姿**（用 correspondingId 链 + KD 树邻帧 + solve_init_mat）。
  - 构建 chains、ExpandGrouper、DynamicAppendPairs、ElementBasedRegistration：**新帧有 data，会进 finder，参与分组和约束对，位姿作为优化变量参与图优化**。
  - 优化后：老帧非关键帧用 `deltaRtFromKeyFrame * rts[k]` 覆盖；**新帧不进入该覆盖循环，保留图优化结果**。
- **select_key_frame**：若 `validSize - m_lastSelectorSize < 100`（例如只新增几十帧），则不重选关键帧，新帧暂无 keyFrameFlag。
- **写回**：`m_deltaRTs`、`m_isDel`、`m_keyFrameFlag` 更新；新帧的最终位姿 = 本次 registration 图优化的结果。

### 4. 小结（流程与数据）

- 新帧：`_newAddFrameBuffer` → `add_frame(correspondingId)` → `m_parallelAccess` → `pull_data` → `m_buf`。
- 新帧在 registration 中：**先 fast_align 得初值，再作为变量参与全局图优化**，最终位姿来自图优化。
- 老帧：关键帧被优化；非关键帧由关键帧位姿 + deltaRt 推导。
- 若本轮回新增不足 100 帧，关键帧集合与分组不变，新帧“挂”在已有结构上参与优化。

---



新帧经历：

1. 先通过 **fast_align** 得到**初始位姿**；
2. 再作为**优化变量**进入 **registration 的图优化**，与关键帧一起被优化。

### 1. 谁进入 finder（谁参与优化）

registration 里构建传给 finder 的 `datas` 时：

- 只对 **id < keyFrameFlag.size()** 的帧：若非关键帧或已删除，则 `datas[id] = nullptr`。
- 对 **id >= keyFrameFlag.size()** 的**新帧**：不满足“老帧非关键帧”条件，只要 `t.data` 有效就 **datas.push_back(t.data.get())**。

因此：**新帧会进入 finder**，和关键帧一起参与后续的 grouper、pairs 和图优化。

### 2. 新帧在优化中的角色

- **ExpandGrouper**：按“有 data”的帧分组，新帧有 data，会进分组。
- **DynamicAppendPairs**：在分组内找帧对，会得到关键帧–新帧、新帧–新帧等约束。
- **ElementBasedRegistration**：对 finder 里所有有数据的帧的位姿做图优化，**优化变量包含新帧位姿**；初值来自前面的 fast_align。

### 3. 优化结束后谁被覆盖

- 优化结果先写回 `_rts`（含新帧）。
- 随后仅对 **i < keyFrameFlag.size()** 且**非关键帧**的老帧做：  
  `_rts[i] = deltaRtFromKeyFrame * _rts[correspondingKeyFrame]`。
- **新帧**（下标 ≥ keyFrameFlag.size()）**不进入该循环**，因此**保留的是图优化得到的位姿**。

### 4. 流程小结表

| 阶段           | 新帧在做什么                         |
|----------------|--------------------------------------|
| fast_align     | 用 correspondingId + 邻帧算**初始位姿** |
| 建 finder      | 新帧有 data，**进入 finder**         |
| Grouper/Pairs  | 新帧参与分组和约束对                  |
| 图优化         | 新帧位姿是**优化变量**，一起被优化    |
| 写回 _rts      | 新帧**保留优化结果**，不被关键帧公式覆盖 |

**结论**：新帧会先经 fast_align 得到初值，再参与本次后台的全局优化计算；**最终位姿来自这次全局优化，而不是“只经历 fast_align”。**
