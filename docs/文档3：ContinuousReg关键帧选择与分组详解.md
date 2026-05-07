# ContinuousReg 后台：关键帧选择与分组

## 一、整体流程

关键帧逻辑在 `RegContinousWithkeyframeWorker::select_key_frame` 中，由 `deal_next()` 在 registration 之后调用，核心实现在 `ContinousSelectKeyFrame.cpp` 和 `KeyFrameSelector.cpp`。

---

## 二、触发条件

不是每帧都重选关键帧，有阈值控制：

```cpp
if (validSize < 30)
    return;
if (validSize - m_lastSelectorSize < 10)
    return;
m_lastSelectorSize = validSize;
```

- **validSize >= 30**：有效帧数达到 30 才执行
- **validSize - m_lastSelectorSize >= 10**：自上次选择以来**至少新增 10 帧**才重选
- 避免过于频繁重新选关键帧

---

## 三、分组逻辑：`KeyFrameSelector::group`

分组基于**帧与全局 seed 的映射**，用并查集做连通分量。

### 1. `gen_frame_to_seed()`

- 为每帧建立 `frameId → {seedId...}` 的映射
- 通过 KD 树，把各帧在全局坐标系下的采样点（seeds）统一成一套全局 seed
- 若某帧的点与已有 seed 重叠（在 meanDis 半径内），则共享同一 seed 索引

### 2. `group(f2seeds)`

- 输入：`mapInfo[i]` 表示第 i 帧包含的 seed 索引
- 规则：**两帧若有公共 seed，则视为连通**，归为同一组
- 用并查集合并，得到若干连通分量
- 输出：`_groups`，每组是一个帧 id 列表

```cpp
// 有公共 seed 的帧合并到同一组
for (auto& labels : mapInfo) {
    if (labels.empty()) continue;
    set<int> intersections;
    for (auto& label : labels)
        if (buf[label] >= 0)
            intersections.insert(buf[label]);
    // ... 合并逻辑
}
```

---

## 四、组内关键帧选择：`ContinousSelectKeyframe::select`

对每个组单独选关键帧，使用 `KeyFrameSelectorWithInitval::find_key_frame`。

### 1. 连接性检查 `isConnect(s1, s2)`

- 基于 `FinderForRangeImage` 的对应点结果
- 两帧有足够多对应点则视为“连接”

### 2. 空间邻近性 `isNearby(f1, f2)`

- 两帧中心距离 < 0.8 × (r1 + r2)
- 用于约束候选关键帧的空间分布

### 3. 选帧策略（`find_next`）

- 以已有关键帧为起点，贪心扩展
- 对候选帧计算评分 `get_value`（与 outLast、outCur、total 相关）
- 选能覆盖最多“未覆盖 seed”的帧，且必须 `has_neighbor`（与已有关键帧有连接）

### 4. 稳定性补充

- 对 `maxKeyFrame` 之后的帧：若 cover < 0.5 且后续关键帧覆盖也不好，则补充为关键帧
- 保证覆盖的完整性

---

## 五、非关键帧到关键帧的映射

```cpp
selector.map_normal_to_key_frame(keyFrames, buf, maps, 3, isConnect);
```

- `map_normal_to_key_frame`：为每个非关键帧找对应的关键帧
- 至少需要 **3 个公共 seed**，且 `connectCheck` 通过
- 非关键帧的位姿由 `deltaRtFromKeyFrame * rts[correspondingKeyFrame]` 推导

---

## 六、`keyFrameGroup` 的生成

`keyFrameGroup` 在回调的 `m_cbCahe` 里填充：

- **`m_opt.useGInfo == true`**：从 `m_ginfo`（由 registration 里的 ExpandGrouper 的 `group_info()` 得到）提取，每组只保留关键帧 id
- **`useGInfo == false`**：每个关键帧单独成一组，`keyFrameGroup[i] = [keyFrameId_i]`

---

## 七、总结

| 步骤 | 作用 |
|------|------|
| **分组** | 按帧–seed 重叠关系（并查集）划分连通分量，有重叠的帧在同一组 |
| **组内选关键帧** | 在每组内贪心选帧，使覆盖最多未覆盖 seed，且满足连接性和空间邻近约束 |
| **非关键帧映射** | 为每个非关键帧分配至少 3 个公共 seed 且 connect 通过的关键帧 |
| **keyFrameGroup** | 从 registration 的 grouper 组信息中筛选出关键帧 id，或默认每关键帧单独一组 |
