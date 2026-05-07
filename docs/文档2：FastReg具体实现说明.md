# FastReg 具体是怎么做的

## 一、FastReg 的用途

**FastReg（快速注册）** 在口扫里的作用是：

- **时机**：ContinuousRegistration 后台优化完成后，通过回调通知前台 `need_update()`；前台要**用新的全局位姿做后场融合**时，需要先把“**尚未被后台优化到的那些新帧**”也拼到这套新位姿上。
- **做什么**：在**不重新跑完整全局 registration** 的前提下，利用后台已有的**关键帧 + 位姿 + 对应关系**，只对**新增的帧**做一次**轻量级对齐**，得到这些新帧在新全局坐标系下的位姿（deltaRT），从而和后台的 `_deltaRTs_new` 一起组成完整的位姿序列，供后场融合使用。

也就是说：**后台给的是“已优化帧”的位姿；FastReg 负责把“新来的帧”快速挂到这套位姿上，输出完整 deltaRT 序列。**

---

## 二、FastReg 的创建与持有状态（create_fast_reg_object）

### 2.1 口扫侧何时创建

在 **need_update() 为 true** 时，前台在回调里会：

1. 保存后台传来的新位姿 `_deltaRTs_new`；
2. **create_fast_regist_object()**：`_fastReg = _realTimeReg->create_fast_reg_object(_deltaRTs_new.size())`；
3. 做后场融合时通过 **get_fast_regNewDeltaRts(allRgImgs)** 里调用 **fast_regist_new_frames(allRgImgs)**，内部再调 **\_fastReg->fast_reg(...)** 得到新帧的 deltaRT 并追加到 `_deltaRTs_new`；
4. 融合/切换完成后 **delete_fast_regist_object()**。

传入的 **idx0 = _deltaRTs_new.size()** 表示“当前已由后台优化好的帧数”，即 FastReg 对象只负责这之后的新帧。

### 2.2 create_fast_reg_object(idx0) 做了什么

**入口**：`RegContinousWithKeyFrame::create_fast_reg_object(int idx0)`  
→ 取当前前台保存的 **imgs/correspondings** 的前 **idx0** 帧，传给 Worker 的 **create_fast_reg_object(imgs, corrs)**。

**Worker 内**（`RegContinousWithKeyframeWorker::create_fast_reg_object`）会造一个 **FastRegObject**，并从后台**快照**一份状态进去：

| 成员 | 含义 |
|------|------|
| **rawImgs** | 前 idx0 帧的 RangeImage 拷贝（即“已优化帧”的数据） |
| **corrs** | 前 idx0 帧的 correspondingId |
| **ext** | **m_extInfo.clone()**：当前后台的 ImageExtraInfo（每帧的 indexMap、centers、radius、camDir 等），用于 Finder 算对应点 |
| **_lastRt** | **m_lastRT** 的前 idx0 个：上次前台传给后台的位姿（用于相对位姿约束） |
| **_isDel** | **m_isDel** 的前 idx0 个：删除标记 |
| **_keyFrame** | **m_keyFrameFlag** 的前 idx0 个：关键帧/普通帧及 correspondingKeyFrame、deltaRtFromKeyFrame |
| **_fixEx / _fixFrames** | 若有固定帧，指向后台的 fixFramesEx 和 fixFrames |

因此：**FastRegObject = “已优化帧”的数据 + 后台当前的关键帧结构 + 位姿/删除标记**。之后 **fast_reg(datas, deltaRTs, lastDeltaRts, correspondingId, parallel)** 里，会在这份“已优化帧”的基础上**追加新帧**并只对新帧做对齐。

---

## 三、fast_reg() 的输入与输出

### 3.1 接口（IFastReg）

```cpp
virtual RetVal fast_reg(
    const std::vector<const RangeImage*>& datas,   // 本批要拼的“新帧”
    std::vector<RigidMatrix>& deltaRTs,           // 输出：本批新帧的 deltaRT
    const std::vector<RigidMatrix>& lastDeltaRts,  // 当前已优化好的位姿（≥ frame_size()）
    const std::vector<int>& correspondingId,      // datas 每帧对应的参考帧 id
    bool parallel) = 0;
```

- **datas**：本次要参与快速注册的**新帧**（RangeImage，需带法向等）。
- **lastDeltaRts**：当前已有的全局位姿序列，长度 ≥ **frame_size()**（即 ≥ 创建 FastReg 时的 idx0）；通常是后台回调给的 **\_deltaRTs_new**。
- **correspondingId[i]**：第 i 个新帧以哪一帧为参考（该帧 id 在“已优化序列”里的下标）。
- **deltaRTs**：输出，只包含**本批新帧**的 deltaRT，与 datas 一一对应。

注意：每次调用后，FastReg 内部会把本批 **datas** 追加到 **rawImgs**，并更新 **corrs**，所以 **frame_size()** 会变大；下次再调用时，lastDeltaRts 需要包含之前所有帧（含上次 fast_reg 输出的 deltaRT 已追加到前台_deltaRTs_new 后）。

### 3.2 口扫侧如何调

**get_fast_regNewDeltaRts(allRgImgs)** 被后场融合流程调用时：

1. **fast_regist_new_frames(allRgImgs)**：
   - 若 `allRgImgs.size() <= _deltaRTs_new.size()`，说明没有新帧，直接 return。
   - 否则，**新帧数 = allRgImgs.size() - _deltaRTs_new.size()**；
   - 把这批新帧转成 **RangeImage** 放进 **buf**，并为每帧算 **bufIds**（correspondingId）：
     - 若融合成功且与上一帧重心距离 < 7，则用上一帧 i-1；
     - 否则用 **get_corresponding_frameId(i)** 等逻辑选参考帧。
   - 调用 **\_fastReg->fast_reg(buf, bufDelta, _deltaRTs_new, bufIds, true)**；
   - 把 **bufDelta** 里的位姿逐个 **push_back** 到 **\_deltaRTs_new**。

因此：**FastReg 只负责计算“新帧”的 deltaRT；前台把结果追加到 _deltaRTs_new，得到完整位姿序列供后场融合使用。**

---

## 四、fast_reg() 内部实现（核心）

### 4.1 数据合并与扩展信息

**FastRegObject::fast_reg** 里（`ContinuousRegistrationWithKeyframe.cpp` 约 3077–3158 行）：

1. **deltaRTs.assign(datas.size(), RigidMatrix())**，做输入校验（datas 与 correspondingId 长度一致、lastDeltaRts.size() ≥ frame_size()）。
2. 把 **rawImgs**（已优化帧）和本批 **datas**（新帧）合并成一个大列表 **d**：
   - 有效新帧（点数 > 20）会 **push_back** 到 **rawImgs** 并加入 **d**；
   - 无效的用 nullptr 占位。
3. **corrs** 追加本批 **correspondingId**。
4. **ext**（ImageExtraInfo）更新：若 **parallel** 则先对 datas 占位再 TBB 并行 **update_frame**；否则串行 **add_frame**，保证每帧都有 center、radius 等。
5. **tmp = lastDeltaRts**（当前完整位姿），**tt** 作为待写回的位姿向量；**newDel** 作为本批的删除标记输出。
6. 调用 **fast_reg_imp(d, ext, tt, c, _keyFrame, ..., tmp, _lastRt, _isDel, newDel, true, parallel, ...)**，其中 **tt** 会先被置为与 **tmp** 一致，然后在 fast_reg_imp 内部被更新。
7. 输出：**deltaRTs** 只取 **tt** 里“对应本批新帧”的那一段（从 **lastSize** 到 **tt.size()**），即 **deltaRTs = tt[lastSize :]**。

所以 **fast_reg** 的核心逻辑在 **fast_reg_imp**，再下沉到 **fast_aligin**。

---

## 五、fast_reg_imp 做什么

**fast_reg_imp**（约 1015–1124 行）：

- 把 **datas** 转成 **RegContinuousS::DataCap2** 的 **local**（含 currentId、correspondingId、data）。
- 若 **local.size() <= rts.size()**（没有真正的新帧需要算），直接 **deltaRTs = rts** 并 return。
- **outDel = del**（继承之前的删除标记）。
- 根据是否 **fine** 或存在 **m_fixFrames**：
  - **fine 或 fixFrames 非空**：调 **fast_aligin(local, rts, last, outDel, extra, keyFrameFlag, isIntraoral, parallel, m_fixFrames, m_fixFramesEx, true)**；
  - 否则：调 **fast_aligin_f(...)**（更简化的路径）。
- 最后 **deltaRTs = rts**（rts 在 fast_aligin 里已被更新）。

口扫场景下会走 **fast_aligin** 分支，且 **fine=true**。下面以 **fast_aligin** 为主说明“具体怎么做”。

---

## 六、fast_aligin 具体步骤（FastReg 的算法核心）

**fast_aligin** 的输入包括：**data**（含已优化帧 + 新帧）、**\_rts**（当前位姿，会被写回）、**lastRt**（上一轮前台位姿）、**\_isDel**、**\_extraInfo**、**keyFrameFlag**、**m_fixFrames / m_fixFramesEx** 等。

### 6.1 只保留“关键帧 + 新帧”

- 若 **keyFrameFlag** 存在，则只保留 **keyFrameFlag[i].isKeyframe == true** 的已优化帧，以及 **data** 里所有“新帧”（下标 ≥ lastSize）；
- 无效帧（无数据或点数 < 20、或 _isDel）不参与，在 **idTransFrom** 里标为 -1。
- 得到 **datas**（Finder 用）、**idTrans / idTransFrom**（data 下标 ↔ Finder 内下标的映射）、**drt**（当前位姿）。

这样做的目的：**FastReg 只在“关键帧 + 新帧”这张小图上做优化**，计算量小，且与后台的关键帧结构一致。

### 6.2 Finder

- 用 **FinderForRangeImage**，**set_data(datas, refPointsNoID, nullptr, drt, opt, tInfo)**，建立帧间几何与对应点能力（用于后面算 pair 和误差）。

### 6.3 分组（Grouper）

- **groupInfo**：第一组 = 所有“已参与注册的帧”在 Finder 中的 id（fixGroup，即 lastSize 内的关键帧 + fixFrames）；第二组 = 本批新帧在 Finder 中的 id。
- **groupInfo2**：第一组同上，第二组是**每个新帧单独成一组**（每组一个 id）。
- 使用 **DefaultGrouper**，**supportMultiRegion = false**，即不允许多连通区域，保证是一整块图。

这样“已优化帧”作为一组固定，新帧作为另一组（或按 groupInfo2 细分为多组）参与优化。

### 6.4 初始位姿（resolveInitPos）

- 若无 fixFrames，会对**每个新帧**用 **gen_neighbors** 在已有关键帧中心里找最近邻；
- 结合 **data[i].correspondingId** 和 **lastRt**，构造若干 **candicate** 初始 RT，并调用 **solve_init_mat** 得到该新帧在 Finder 里的 **drt**，从而给出合理的初值，避免优化陷入局部最优。

### 6.5 Pairs（约束对）

- **fixPairs**：  
  - 先用 **DynamicAppendPairs** 在 **grouper1**（groupInfo）上生成“已有关键帧之间 + 关键帧与新帧之间”的 pair（minCorrPointNum=30）；  
  - 再根据 **data[i].correspondingId** 为**新帧与其参考帧**显式加 **CLASS_CLOUD + TYPE_MIX_DIS** 的 pair（对应点误差类型）。  
- 最终用 **DefaultRunningPairs(fixPairs)** 固定住 pair 集合，不再动态扩展。

这样既利用几何邻接，又利用前台给的“谁对谁”的参考关系，使新帧快速贴到已优化帧上。

### 6.6 求解器与执行

- **NullGroupCut**（不剪枝）、**SparseSolver**、**DefaultIConverge(1e-5, 5)**；
- **ElementBasedRegistration**（option 里 **useLenWeight=true**、**lenThre=0.01** 等，适合口内）；
- **RegistrationHelper::exec(&gen, &grouper2, &finder, &pairs, &cut, &solver, &con, ExecOption(2.0, 2.0, ...), &err)**。

这里用 **grouper2**（新帧每人一组），在“已优化帧为一组、新帧多组”的图上做**基于对应点的图优化**，得到所有参与帧的新 **drt**。

### 6.7 写回

- 把 **drt** 按 **idTrans** 写回 **lrts**，再映射回 **\_rts**、**\_isDel**（未参与的新帧标记为删除）。

**fast_reg** 取的是 **\_rts** 里“新帧”那一段作为 **deltaRTs** 输出，即本批新帧的全局位姿。

---

## 七、流程小结（简图）

```
[口扫前台]
  need_update() == true
       │
       ▼
  create_fast_reg_object(_deltaRTs_new.size())
       │  → 后台快照：rawImgs(前 idx0), ext, _lastRt, _keyFrame, _isDel
       ▼
  后场融合流程需要完整位姿时
       │
       ▼
  get_fast_regNewDeltaRts(allRgImgs)
       │
       ├─ fast_regist_new_frames(allRgImgs)
       │      │  新帧 = allRgImgs[lastNum :], 算 correspondingId (bufIds)
       │      ▼
       │  _fastReg->fast_reg(buf, bufDelta, _deltaRTs_new, bufIds, true)
       │      │
       │      ├─ 合并 rawImgs + buf → d, 更新 ext, corrs
       │      ├─ fast_reg_imp(...) → fast_aligin(...)
       │      │      ├─ 只保留关键帧 + 新帧，建 Finder
       │      │      ├─ Grouper：已优化帧一组，新帧一组(或每人一组)
       │      │      ├─ 新帧初始位姿 resolveInitPos
       │      │      ├─ Pairs：关键帧间 + 新帧与 correspondingId 的 pair
       │      │      └─ ElementBasedRegistration + SparseSolver → 新 drt
       │      └─ deltaRTs = tt[lastSize :]  (本批新帧的 deltaRT)
       │
       └─ 将 bufDelta 逐个 push_back 到 _deltaRTs_new
       ▼
  delete_fast_regist_object()
```

---

## 八、与 ContinuousRegistration 的关系

| 项目 | ContinuousRegistration | FastReg |
|------|------------------------|--------|
| 运行位置 | 后台线程，持续 deal_next | 前台按需创建、调用、销毁 |
| 数据范围 | 所有已 add 的帧 | 创建时的“已优化帧”+ 每次传入的“新帧” |
| 位姿来源 | 全局 registration + 关键帧选择 + fast_align | 后台给出的 _deltaRTs_new（lastDeltaRts） |
| 主要计算 | registration（ExpandGrouper + 图优化）、select_key_frame、fast_align | 仅 fast_aligin：关键帧+新帧的小图 + 固定 pairs + 一次图优化 |
| 输出 | 回调里 m_deltaRTs、need_update | 本批新帧的 deltaRT，由前台追加到 _deltaRTs_new |

总结：**FastReg 不重新做全局优化，只利用后台已有的关键帧和位姿，把“新帧”快速对齐到这套位姿上，输出新帧的 deltaRT，与后台的 _deltaRTs_new 拼成完整序列供后场融合使用。**
