# Re-fusion 提速方案设计

**日期**: 2026-04-21
**问题**: 全局优化后 re-fusion 364 帧耗时 3.46s，占优化总时间的 73%
**目标**: 将 re-fusion 耗时降至 1s 以内

## 瓶颈诊断

### 时间线（来自日志）

| 阶段 | 耗时 | 占比 |
|------|------|------|
| 导出 PLY | 0.17s | 4% |
| 优化计算（SparseSolver） | 0.89s | 19% |
| 应用 deltaRigids（364帧） | 0.035s | <1% |
| **Re-fusion（核心瓶颈）** | **3.46s** | **73%** |
| 前后场切换 | 0.19s | 4% |

### 核心计算量

- 364 帧 × ~60K 有效点/帧 = ~20M 个点
- 每个点更新 3×3×3 = 27 个体素
- **总计约 540M 次体素更新**

### 并行度分析：TBB 的实际效果

**结论：TBB 并行确实在工作，但存在严重的锁争用问题，导致多核扩展效率极低。**

#### 锁争用链（每个点的处理路径）

重融合中 `fusion_all_frames_parallel_teeth` 对每个点的处理涉及 4 层锁：

1. **TopTree 层** — `get_top_Index_parallal()` (Octree.hpp:1877-1904)
   - `tbb::spin_mutex` 保护 TopTree 节点创建
   - 新节点创建时才锁，已存在则无锁 ✓

2. **MiddleTree 层** — `get_down_tree_index_parallel()` (Octree.hpp:2205-2241)
   - 每个 MiddleTree 节点有独立的 `tbb::spin_mutex`
   - 新节点创建时锁，已存在则无锁 ✓

3. **Leaf 层** — `toleaf_parallel()` (Octree.hpp:2035-2085)
   - 每个 LeafNode 有 `tbb::spin_mutex` 保护坐标初始化
   - 仅首次创建时锁 ✓

4. **TSDF 数据更新** — `LeafTSDFTeeth::run()` (LeafTSDFTeeth.cpp:551-587)
   - **`_forPara` spin_mutex 锁住整个 TSDF 更新操作** ← 核心瓶颈
   - `color_run()` 又加一次 `_forPara` 锁
   - **同一个体素被不同线程的点同时命中时，所有线程串行等待**

#### 争用严重程度估算

20M 个点映射到约 200 万个体素（考虑空间局部性），每帧 ~60K 点在空间上高度聚集。

- 假设 N 个线程（`codeNumSet = hardware_concurrency - 2`，通常 6-14）
- 每个体素平均被 ~10 个点命中（20M/200万）
- 每次锁持有时间：`run()` 约 30 条指令 + `color_run()` 约 20 条指令 ≈ ~50ns
- 但 TBB 的 `spin_mutex` 在争用时是 busy-wait，CPU 空转消耗极大

**关键问题**：27 邻域更新意味着一个点的处理可能同时锁定最多 27 个体素。如果两个线程的点在空间上相邻（牙科扫描数据空间局部性极强），它们会争抢同一批体素锁。

#### TBB task_arena 配置

```cpp
// FusionTsdf.hpp:849
tbb::task_arena threadLimit(_codeNumSet);  // codeNumSet = hardware_concurrency - 2
```

`codeNumSet` 默认值 = `std::thread::hardware_concurrency() - 2`（FusionParameter.cpp:14）。

algPara.json 中未配置 `codeNumSet`，因此使用默认值。

**TBB 在运行，但 spin_mutex 争用使得并行效率远低于理想线性加速。**

---

## 方案提案

### 方案 A: 增量重融合（Incremental Re-fusion）⭐ P0 推荐

**核心思想**：只重融合位姿发生变化的帧，跳过位姿未变的帧。

**依据**：从日志看，364 帧中 frame 0-237 的 deltaRigid 全为 0.0000mm，只有 frame 238-363（126 帧）的位姿发生了变化（0.23-0.37mm）。

**实现改动**：
```cpp
// fusion_all_frames_parallel_teeth 入口处或调用前
for (size_t fi = 0; fi < rtSet.size(); ++fi) {
    if (isIdentity(deltaRigids[fi])) {
        continue; // 跳过位姿未变的帧
    }
    // 只融合位姿变化的帧
}
```

或者在 `global_optimization()` 中记录哪些帧的 `deltaRigid` 非 0，构建子集传入。

**预期提速**：126/364 = 65% 帧可跳过 → 3.46s → ~1.2s
**风险**：低。位姿未变的帧在 behind volume 中已有正确的融合结果。
**复杂度**：低。仅需在循环中加一个判断 + 传入标记。
**改动文件**：TeethSlam.cpp（global_optimization 函数）、FusionTsdf.hpp（可选加过滤参数）

---

### 方案 B: 先 Reset 再融合（Clean Re-fusion）⭐ P0 配合方案 A

**核心思想**：取消注释 `_volumeBehind->reset()`，先清空 behind volume 再重融合。

**依据**：当前 `TeethSlam.cpp` ~3470 行的 `reset()` 被注释掉了。重融合在已有数据上追加融合，会导致：
1. TSDF 权重叠加（同一个体素被旧数据+新数据各融合一次）
2. 表面精度下降（旧位姿和新位姿的 TSDF 值混合）
3. 冗余计算（已存在的体素仍需遍历）

**实现改动**：
```cpp
// TeethSlam.cpp global_optimization() 中
// 取消注释下行：
_volumeBehind->reset();  // 重融合前清空，确保干净重建
```

配合方案 A：reset 后只融合 126 帧变化帧 → 更干净、更快。

**预期效果**：质量提升 + 配合方案 A 耗时 ~1.2s
**风险**：中。需要验证 reset 后重建质量。
**复杂度**：极低。取消注释一行。

---

### 方案 C: 消除 spin_mutex 争用 — 原子操作替代 ⭐ P1

**核心思想**：将 `LeafTSDFTeeth::run()` 和 `color_run()` 中的 `_forPara` spin_mutex 替换为 lock-free 原子操作。

**当前问题**：
```cpp
void LeafTSDFTeeth::run(const float& TSDFInput, const float& weightInput, bool isTeethFrame) {
    _forPara.lock();              // ← spin_mutex 阻塞所有竞争线程
    // TSDF 加权平均
    _TSDF = (_TSDF * _weight + TSDFInput * weightInput) / (_weight + weightInput);
    _weight += flag * weightInput;
    _forPara.unlock();
}
```

**优化方案**：
```cpp
void LeafTSDFTeeth::run_lockfree(const float& TSDFInput, const float& weightInput) {
    float oldWeight, newWeight;
    do {
        oldWeight = _weight.load(std::memory_order_relaxed);
        float oldTSDF = _TSDF.load(std::memory_order_relaxed);
        float newTSDF = (oldTSDF * oldWeight + TSDFInput * weightInput) / (oldWeight + weightInput);
        newWeight = oldWeight + weightInput;
    } while (!_weight.compare_exchange_weak(oldWeight, newWeight));
    _TSDF.store(newTSDF, std::memory_order_relaxed);
}
```

或者更简单：对于 re-fusion 场景，因为是重建（所有帧从零开始融合），可以用 CAS 保护 `_weight`，用 relaxed store 更新 `_TSDF`。

**预期提速**：消除 spin wait → 多核扩展效率从 ~30% 提升到 ~70% → 整体提速 2-3x
**风险**：中。需要仔细处理 ABA 问题和内存序。
**复杂度**：中。需修改 LeafTSDFTeeth 的核心数据成员为 atomic。

---

### 方案 D: 分层融合策略（Two-Phase Fusion）⭐ P1

**核心思想**：重融合时先做粗融合（降低融合范围），再做精细融合（仅边界区域）。

**实现思路**：
1. Phase 1：所有帧以 `fusionRange=1`（只更新中心体素，跳过 27 邻域）快速填充体素
2. Phase 2：仅对 TSDF 接近 0 的表面体素做完整 `fusionRange=3` 的 27 邻域更新

**预期提速**：Phase 1: 540M/27 = 20M 次更新 (~0.13s)；Phase 2: 约 5% 的表面体素 = ~27M 更新 (~0.2s)。总计 ~0.33s
**风险**：中。需要验证两阶段融合的表面质量是否一致。
**复杂度**：中。需要增加融合范围参数的运行时切换。

---

### 方案 E: 空间分片并行（Spatial Partitioning）⭐ P2 长期

**核心思想**：将八叉树空间按区域划分，每个线程独占一个区域，消除所有锁争用。

**实现思路**：
1. 将空间按 TopTree 节点（8×8×8=512 个区域）分区
2. 按分区对点排序，每个线程处理互不重叠的分区
3. 分区边界处的体素（27邻域跨分区）需要二次处理或双缓冲

**预期提速**：消除所有锁 → 接近线性加速 → ~0.5s（假设 8 核）
**风险**：高。边界处理复杂。
**复杂度**：高。需要重写并行融合的数据流。

---

### 方案 F: 异步重融合（Background Thread）⭐ P2 长期

**核心思想**：将重融合放入后台线程，主线程立即切换前后场继续扫描。

**预期提速**：用户感知延迟 0s
**风险**：高。并发控制复杂。
**复杂度**：高。需要双缓冲 + 状态机。

---

## 推荐实施路线

| 阶段 | 方案 | 预期耗时 | 改动量 |
|------|------|----------|--------|
| **Phase 1** (立即) | A + B: 增量融合 + Reset | 3.46s → ~1.2s | ~50 行 |
| **Phase 2** (短期) | C: 消除 spin_mutex | 1.2s → ~0.5s | ~100 行 |
| **Phase 3** (可选) | D: 分层融合 | 0.5s → ~0.3s | ~150 行 |

Phase 1 即可达到 1s 以内的目标。

---

## 2026-04-21 补充结论（实测复盘）

### 方案 A 暂时放弃

经过两轮实测，方案 A 的前提不够稳定：它假设“全局优化后大部分帧位姿不变，只需重融变化帧”。这个假设在当前 DirectImpl 输出上并不牢靠。

- 一轮实测中，365 帧里有 127 帧发生了明显位姿变化
- 另一轮实测中，370 帧里有 128 帧发生了明显位姿变化
- 用户判断也成立：如果优化算法合理，变化通常不会只集中在最后一小段

因此，方案 A 不应作为当前主优化方向。后续除非优化器输出特性发生变化，或者引入“可验证的旧位姿反融合”机制，否则不再继续投资这个方向。

### 方案 B 当前为什么反而更慢

现有方案 B 已经实现为 clean re-fusion，但实测结果显示它比基线更慢。根因不是“清空本身不该做”，而是“清空的粒度过大，导致 topology 也被重建”。

当前实现路径：

1. `global_optimization()` 先把所有 `RangeImage` 转成 `PointImage`
2. 调用 `ini_volume_and_fusion_all_frame()`
3. `ini_volume_and_fusion_all_frame()` 内部对 `behind volume` 调用 `_volumeBehind->reset()`
4. `reset()` 进一步调用 `FusionTsdf::reset()`，最终触发 `_octreeObject.reset_tree()`
5. 后续 re-fusion 在空树上重新创建 TopTree / MiddleTree / Leaf

这带来两个额外成本：

- **树拓扑重建成本**：不仅清掉 TSDF/weight，还把八叉树结构也清空了，导致融合阶段重新分配和建树
- **全量数据准备成本**：每次 pause 优化都要把所有历史帧重新做一次 `RangeImage -> PointImage` 转换

### 实测结果

与基线日志 `build/log_2026-04-21_09-30-45.log` 对比：

- 基线：优化计算 `0.893s`，re-fusion `3.495s`，pause 总路径 `4.581s`
- 方案 B 当前实现：优化计算约 `0.94s`，clean re-fusion `4.19s`，pause 总路径约 `6.97s`

结论：

- **方案 B 的 clean rebuild 质量方向是对的**
- **当前实现方式不对**，因为用了 `reset_tree()` 级别的清空

### 方案 B 的下一步优化方向（已提升优先级）

#### B1. 保留八叉树拓扑，只清空体素内容

将 `ini_volume_and_fusion_all_frame()` 中的 `_volumeBehind->reset()` 改为保留树结构的清空方式，优先尝试：

- `reset_clean()`
- 额外手动清理必要的缓存（如 `pointsCone`）

目标：

- 避免 TopTree / MiddleTree / Leaf 全量重建
- 保留已有空间拓扑，减少后续融合中的建树锁争用

这是当前方案 B 最优先验证的一步。

#### B2. 消除全量 `RangeImage -> PointImage` 转换

当前 pause 优化前的串行准备成本较高，后续需要：

- 在记录历史帧时同步缓存 `PointImage`
或
- 让批量融合路径直接支持 `RangeImage`

这一步主要是解决 clean re-fusion 前的准备时间。

#### B3. 将诊断型完整性检查降为 Debug 开关

当前 `global_optimization()` 中为防崩溃加入了较重的 buffer 检查。保留是有价值的，但性能版本应考虑通过宏或参数降级，只在调试模式启用。

### 最新推荐路线

| 阶段 | 方案 | 目标 |
|------|------|------|
| **Phase 1** | **B1: reset_clean 替代 reset** | 先验证“保留 topology 的 clean rebuild”能否把 re-fusion 拉回基线附近 |
| **Phase 2** | **B2: 缓存 PointImage / 直吃 RangeImage** | 降低 pause 优化前的串行准备成本 |
| **Phase 3** | **C: 消除 TSDF 层 spin_mutex 争用** | 解决 clean rebuild 融合本体的并行扩展问题 |

当前不再把方案 A 作为主线，后续优化主线调整为 **B1 -> B2 -> C**。

## 2026-04-21 补充结论（二）：B1 实测结果

基于 `dist/bin/Release/log_refusion_b1_2026-04-21_16-15-44.log`，对 B1（`reset_clean()` 保留 topology）做了首轮实测。

### B1 相对当前 B 的收益

- `registration()`：`16:16:16.255 -> 16:16:17.062`，优化计算约 `0.807s`
- clean re-fusion 触发：`16:16:18.017`
- `ini_volume_and_fusion_all_frame: Completed in 3791 ms`
- front/back swap：`16:16:22.119`

对比上一版 tree-destructive clean rebuild：

- 上一版 B：clean re-fusion 约 `4.19s`
- B1：clean re-fusion 约 `3.79s`

说明：

- **B1 已经生效**
- 它带来了约 `0.40s` 的 re-fusion 改善
- 证明“保留八叉树 topology，避免 reset_tree 级别重建”这个方向是正确的

### 为什么 B1 仍未回到基线

对比基线日志 `build/log_2026-04-21_09-30-45.log`：

- 基线 re-fusion：约 `3.495s`
- B1 re-fusion：约 `3.791s`

也就是说，B1 虽然把 tree rebuild 成本压下去了，但仍比基线慢约 `0.30s`。这说明当前剩余额外成本主要不在“建树”，而在 pause 路径上的其余准备动作。

从当前源码看，最明确的剩余开销是：

1. `global_optimization()` 中仍在对所有 surviving frames 执行全量 `RangeImage -> PointImage` 转换
2. 诊断型 buffer 完整性检查仍然是全量串行扫描
3. clean rebuild 仍要完整重新跑一遍融合核，TSDF 层 spin_mutex 争用依旧存在

### 同步结论

- **方案 A 暂时维持放弃**
- **方案 B 继续推进，但必须从“只保留 topology”升级到“保留 topology + 消除 pause 前转换开销”**

因此，当前主线更新为：

- **B1 已验证有效，保留**
- **B2 立即实施：缓存历史 `PointImage`，避免 pause 时重复转换**
- **C 仍是后续真正的大头：消除 TSDF 叶子层锁争用**

## 2026-04-21 补充结论（三）：B2 实施与实测

已在 `FusionAlgoManagerTeeth::record_track_result()` 增加历史 `PointImage` 缓存，并在 `TeethSLAM::global_optimization()` 中优先复用缓存点图，仅在缓存缺失时才回退到 `RangeImage -> PointImage` 转换。

### B2 实测日志

日志：`dist/bin/Release/log_refusion_b2_2026-04-21_16-37-08.log`

关键观测：

- `Retrieved 364 range frames and 364 cached point frames`
- `Prepared 364 surviving frames for re-fusion in 0 ms (cachedPointImages=364, fallbackConversions=0)`
- `Clean re-fusion finished in 3515 ms`

### 三组结果对比

- 基线：re-fusion `3.495s`，pause 总路径约 `4.581s`
- B1：re-fusion `3.791s`，pause 总路径约 `5.864s`
- B1+B2：re-fusion `3.515s`，pause 总路径约 `4.551s`

### 结论

- **B2 明显生效**
- pause 前的全量数据准备基本被消掉了
- clean re-fusion 主体已经基本回到基线水平
- 当前剩余大头已经不再是 `RangeImage -> PointImage` 转换，而是融合核本体

换句话说，方案 B 在补上 B2 之后已经成立：

- `reset_clean()` 负责消除 topology 重建成本
- `PointImage` 缓存负责消除 pause 前重复转换成本

二者组合后，pause 总路径已经从 B1 的明显退化状态拉回到与基线几乎持平。

### 下一阶段建议

如果还要继续压缩到明显优于基线，下一阶段就不该再盯着 prepare 阶段，而应直接进入 **方案 C**：

- 优先处理 `LeafTSDFTeeth::_forPara` 的 `spin_mutex`
- 其次再看 TopTree / MiddleTree / Leaf 建树路径上的锁

此时继续打磨方案 B 的收益已经会明显递减。

## 2026-04-21 补充结论（四）：方案 C 第一轮实现与结果

### C1 实现内容

本轮先做了一个低风险版本的方案 C：

- 在 `LeafTSDFTeeth` 中新增单次持锁接口，将
  - `run()`
  - `color_run()`
  - `set_isupdata(1)`
  合并为一次 `_forPara` 临界区提交
- `FusionTsdf` 的两条热点路径都已切到新接口：
  - 常规单帧融合路径
  - `fusion_all_frames_parallel_teeth()` 批量 re-fusion 路径

核心目的不是彻底消灭锁，而是先消掉“同一叶子一次更新连续上 3 把锁”的额外开销。

### C1 实测日志

日志：`dist/bin/Release/log_refusion_c1_2026-04-21_16-48-45.log`

关键数据：

- `Prepared 369 surviving frames for re-fusion in 0 ms`
- `Clean re-fusion finished in 3478 ms`

与 B2 对比：

- B2：`3515 ms`（364 帧）
- C1：`3478 ms`（369 帧）

pause 总路径：

- B2：约 `4.551s`
- C1：约 `4.535s`

### 结论

- **C1 有正向收益，但幅度很小**
- re-fusion 仅改善了约 `37 ms`
- 这说明“减少锁次数”是对的，但还没有触及真正的大头

### 为什么 C1 收益有限

根因有两个：

1. **锁虽然从 3 次降到 1 次，但同一个叶子的竞争关系并没有消失**
   - 多线程仍然在争同一个 `_forPara`
   - 只是把三次短临界区变成了一次较长临界区

2. **锁内仍有较重的点内重复计算**
   - 颜色 HSV 调整、tone mapping 仍在锁内
   - 同一帧同一点的颜色预处理，在 27 邻域上被重复做 27 次

因此，C1 更像是“去掉显式的锁操作冗余”，但没有真正把热点计算从临界区中搬出去，也没有消除多线程对同体素的竞争。

### 方案 C 的下一步

建议继续按下面顺序推进：

#### C2. 将点级不变量搬到锁外，并按点只计算一次

包括：

- `normal.normalize()` 从 27 邻域循环中提到点级
- 颜色 HSV / tone mapping 从叶子锁内移到点级
- 每个点只准备一次颜色样本，再写入 27 个邻域体素

这一轮的目标是进一步缩短单次持锁时间。

#### C3. 真正降低叶子冲突

两条候选路线：

- 按空间分桶 / 分片后并行写入，尽量让不同线程写不同区域
- 或者对叶子 TSDF 更新引入更激进的 lock-free / staged merge 方案

这一步才是决定能否明显优于 B2 的关键。

## 2026-04-21 补充结论（五）：方案 C 第二轮实现与结果

### C2 实现内容

本轮继续沿着“缩短叶子锁持有时间”推进，但不改变并发语义：

- 新增 `prepare_color_sample()`，将颜色 HSV 调整与 tone mapping 提到点级、锁外执行
- 新增 `run_with_prepared_color_and_update()`，叶子锁内只保留：
  - TSDF / weight 更新
  - 颜色写回
  - `isUpdata` 标记
- `FusionTsdf` 的两条热点路径都改为：
  - 每个点只做一次 `normal.normalize()`
  - 每个点只做一次颜色预处理
  - 27 邻域体素复用同一份 prepared color

### C2 实测日志

日志：`dist/bin/Release/log_refusion_c2_2026-04-21_17-10-42.log`

关键数据：

- `Prepared 364 surviving frames for re-fusion in 0 ms`
- `Clean re-fusion finished in 1960 ms`

### 与 B2 / C1 对比

- B2：`3515 ms`
- C1：`3478 ms`
- C2：`1960 ms`

pause 总路径：

- B2：约 `4.551s`
- C1：约 `4.535s`
- C2：约 `3.045s`

### 结论

- **C2 明显生效**
- 相比 B2，re-fusion 下降约 `1.56s`
- 相比 C1，再下降约 `1.52s`

这说明当前阶段真正有效的不是“单纯减少锁次数”，而是：

1. **把重计算从锁内搬出去**
2. **把点级不变量从 27 邻域重复计算压缩为一次**

换句话说，`_forPara` 的争用不仅是“线程在抢同一把锁”，更是“锁里塞了太多本来不该在锁里的工作”。C2 命中的是这个核心问题，所以收益远大于 C1。

### 当前状态判断

- 方案 B2 + C2 后，re-fusion 已从 `3.515s` 压到 `1.960s`
- pause 总路径已从约 `4.55s` 压到约 `3.05s`
- 目前距离 1s 目标还差约 1s，但已经明显进入下一阶段问题：
  - **剩余瓶颈主要不再是锁内计算，而是真实的叶子写冲突与八叉树访问成本**

### 下一步建议

如果继续推进方案 C，优先级建议调整为：

#### C3. 空间分桶 / 分色批处理，主动降低叶子冲突

思路：

- 基于点对应的 `volumeId` 做空间分桶
- 让同一轮并行内尽量避免处理 27 邻域会互相覆盖的点

这是下一步最可能继续带来可观收益的方向。

#### C4. 再考虑更激进的 leaf staged merge / lock-free

在 C2 之后，直接上 lock-free 的收益风险比会比之前更清晰，也更值得评估。

### C1 / C2 效果汇总

| 版本 | prepare | re-fusion | pause 总路径 | 相对 B2 |
|------|---------|-----------|--------------|---------|
| **B2** | `0 ms` | `3515 ms` | `4.551s` | 基线 |
| **C1** | `0 ms` | `3478 ms` | `4.535s` | re-fusion 仅改善 `37 ms` |
| **C2** | `0 ms` | `1960 ms` | `3.045s` | re-fusion 改善约 `1.56s` |

简化结论：

- **C1 证明“减少锁次数”方向正确，但收益有限**
- **C2 证明“把点级计算移出锁，并消除 27 邻域重复计算”才是当前最有效的提速手段**
- 当前方案 C 已经从“轻微优化”进入“明显改善”阶段，后续再继续做 C3 才有意义

## 2026-04-21 补充结论（六）：方案 C 第三轮实现与结果

### C3 实现内容

本轮先验证一个低风险版的“空间分波次”方案：

- 在 `fusion_all_frames_parallel_teeth()` 中，不再把所有点扔进一次大 `parallel_for`
- 改为基于点中心 `volumeId` 的 `mod 3` 结果做 `3 x 3 x 3 = 27` 个 spatial waves
- 同一 wave 内再并行；不同 wave 顺序执行

设计意图是：

- 如果两个点的中心体素不同，但可能命中同一组 `3 x 3 x 3` 邻域叶子
- 那么它们一定会被拆到不同 wave 中
- 这样可以主动降低“邻近点并发写同一批叶子”的概率

### C3 实测日志

日志：`dist/bin/Release/log_refusion_c3_2026-04-21_17-33-09.log`

关键数据：

- `Retrieved 358 range frames and 358 cached point frames`
- `Prepared 358 surviving frames for re-fusion in 0 ms`
- `Clean re-fusion finished in 1950 ms`

### 与 C2 对比

- C2：`1960 ms / 364 帧`
- C3：`1950 ms / 358 帧`

如果按每帧均摊看：

- C2：约 `5.38 ms / frame`
- C3：约 `5.45 ms / frame`

pause 总路径（从进入全局优化到 pause 提交完成）：

- C2：约 `3.045s`
- C3：约 `2.964s`

但这里 C3 的 surviving frames 更少，因此不能把这 `~80 ms` 直接解读成有效优化收益。

### 结论

- **C3 首轮实现没有带来可确认的进一步收益**
- 从同口径结果看，它基本与 C2 持平
- 甚至按每帧归一化后，C3 还略慢一点

### 为什么 C3 没有继续起效

初步判断有三点：

1. **C2 已经把“锁内重计算”这个大头打掉了**
   - 在 C2 之后，叶子锁争用已经不再夹带颜色预处理、normal normalize 等重计算
   - 因此“仅仅把邻近点拆到不同 wave”带来的边际收益明显变小

2. **当前 C3 只消除了“邻近不同中心体素”的冲突，没有消除“相同中心体素”的冲突**
   - 同一表面在多帧重投影后，很多点会落到同一个 `volumeId`
   - 这些点仍会在同一 wave 内并发命中同一批叶子锁
   - 如果剩余冲突主要来自这种“same-center replay”，那 C3 就很难继续降时

3. **八叉树访问和 wave 调度本身的额外成本，抵消了潜在收益**
   - 当前实现为了分 wave，在融合前额外做了一轮 `volumeId` 计算和波次分发
   - 即使它减少了一部分叶子冲突，也可能被额外的数据整理成本抵消

### 同步判断

- **C3 的“简单空间着色”版本验证价值已经完成**
- 结论是：它不足以在 C2 之后继续明显压缩 re-fusion

如果继续沿 C3 方向做，下一步不该再是“更细的颜色分波”，而应升级到更强的结构化方案，例如：

- **C3-bucket**：按 coarse bucket 分组，同 wave 内按 bucket 串行、bucket 间并行
- **C3-center-batch**：按精确 `volumeId` 聚合，同一中心体素的点先局部累计，再统一写回 27 邻域
- **C4 staged merge / lock-free**：直接绕开叶子级细粒度锁竞争

也就是说，**C3 的低风险版本可以视为“已验证但不再继续投入”的分支**；若还要继续挖这条线，必须进入“按中心体素/桶做批处理”的更激进版本。

## 2026-04-21 补充结论（七）：C3-b 同中心体素分组尝试

在 C3 首轮之后，又继续验证了一版更激进的 C3-b：

- 仍然保留 `27-wave` 的空间着色
- 但在每个 wave 内，先按精确 `volumeId` 排序
- 将落到同一中心体素的点收成 group
- group 内串行处理，group 间并行

这版的目标是进一步消除“same-center replay”导致的叶子锁竞争。

### C3-b 实测日志

日志：`dist/bin/Release/log_refusion_c3b_2026-04-21_17-40-52.log`

关键数据：

- `Retrieved 364 range frames and 364 cached point frames`
- `Prepared 364 surviving frames for re-fusion in 0 ms`
- `Clean re-fusion finished in 2591 ms`

### 与 C2 / C3 对比

- C2：`1960 ms / 364 帧`
- C3：`1950 ms / 358 帧`
- C3-b：`2591 ms / 364 帧`

pause 总路径（从进入全局优化到 pause 提交完成）：

- C2：约 `3.045s`
- C3：约 `2.964s`（帧数更少，不能直接视为收益）
- C3-b：约 `3.780s`

### 结论

- **C3-b 明显失败**
- 它不仅没有进一步提速，反而比 C2 慢了约 `631 ms`

### 为什么 C3-b 反而更慢

初步原因很明确：

1. **排序成本太高**
   - 每次 clean re-fusion 都要对大量点做 `volumeId` 编码、排序、分组
   - 这部分额外整理成本直接进入 re-fusion 主体时间

2. **“同中心串行化”过度压缩了并行度**
   - 它虽然减少了锁冲突
   - 但也让大量原本可并行的点被合并进了更粗的串行 group
   - 在当前 C2 已经显著缩短临界区的前提下，这种串行化损失大于锁收益

3. **当前瓶颈更像是 octree 访问 / neighbor 获取，而不是纯叶子写冲突**
   - 如果真正大头仍在 `get_node_and_midtree_parallel()` 与邻域获取
   - 那么只在叶子写阶段做 group 化，就很难再拿到正收益

### 同步决策

- **C3 首轮（简单 27-wave）保留为“已验证无显著收益”的结论**
- **C3-b（同中心体素分组）保留为“已验证且明确退化”的结论**
- **代码已回退到 C2 稳定实现，不保留 C3 实验代码在主路径中**

回退后的主路径重新实测日志：

- `dist/bin/Release/log_refusion_c2restore_2026-04-21_17-46-02.log`
- `Clean re-fusion finished in 1667 ms for 364 surviving frames`

这说明：

- 当前代码状态已经恢复到 **不含 C3 实验代码** 的稳定版本
- 且本轮实测还优于最早一版 C2 的 `1960 ms`
- 因此后续继续优化时，应以当前回退后的稳定实现作为新的性能基线

因此，方案 C 的当前状态更新为：

- **C1：轻微有效**
- **C2：显著有效，当前最佳**
- **C3 / C3-b：均已验证，但不作为继续投入方向**

如果继续往下做，优先级应切换到：

- 直接分析 `get_node_and_midtree_parallel()` / `get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors()` 的访问代价
- 或者进入更彻底的 staged merge / lock-free 方案

## 2026-04-21 补充结论（八）：C4 八叉树 no-create fast path 诊断

在 C3 路线确认不值得继续投入之后，开始切换到 C4：

- 不再继续做 wave / group 调度
- 转而直接压缩 re-fusion 热路径里的 octree 访问代价
- 核心改动是：
  - center node 优先走 `get_node_and_midtree_without_create_parallel()`
  - 27 邻域优先走 `get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors_without_create()`
  - 只有 fast path 失败时，才 fallback 到原有 create-capable 路径

### C4a 首轮实测

日志：`dist/bin/Release/log_refusion_c4a_2026-04-21_18-03-02.log`

关键数据：

- `Retrieved 355 range frames and 355 cached point frames`
- `Prepared 355 surviving frames for re-fusion in 0 ms`
- `Clean re-fusion finished in 1562 ms`

### 为什么 C4a 当时不能直接下结论

虽然 `1562 ms` 看起来明显优于 C2 基线 `1667 ms`，但这轮 surviving frames 只有 `355`，而不是基线的 `364`。

因此：

- 这轮结果只能说明 **C4 方向有潜力**
- 但还不能证明“净收益已经被可靠确认”

所以后续又补做了一轮同口径诊断版本 C4b。

### C4b 诊断版实测

日志：`dist/bin/Release/log_refusion_c4b_2026-04-21_18-08-46.log`

关键数据：

- `Retrieved 365 range frames and 365 cached point frames`
- `Prepared 365 surviving frames for re-fusion in 0 ms`
- `FusionTsdf::fusion_all_frames_parallel_teeth[C4]: lookup stats`
- `points=28602922`
- `centerFast=28602347 (100.00%)`
- `centerFallback=575 (0.00%)`
- `neighborFast=28577245 (99.91%)`
- `neighborFallback=25677 (0.09%)`
- `centerFallbackMisses=0`
- `Clean re-fusion finished in 1659 ms`

### C4b 结论

- **no-create fast path 已经几乎打满**
- center lookup 的 fast path 命中率接近 `100%`
- neighbor lookup 的 fast path 命中率也达到了 `99.91%`

这说明：

1. **TBB 并不是完全没生效**
   - 现在已经把 octree “创建路径”这部分额外成本基本压掉了
   - 也就是说，当前工作确实释放了 TBB 在“只读拓扑访问”侧的一部分潜能

2. **但 TBB 的主要潜能仍然没有被完全释放**
   - 因为 fast path 已经接近全命中后，re-fusion 仍只比 C2 基线快了几个毫秒
   - 这意味着剩余大头已经不是 fallback / create 路径
   - 更可能还是：
     - leaf 级 `spin_mutex` 写竞争
     - fast path 本身的常驻 pointer chasing / neighbor resolve 成本
     - 多线程写同一区域体素导致的 cache / busy-wait 损耗

因此，C4 后续不该再围着 fallback 继续打补丁，而应该直接优化 fast path 本体。

## 2026-04-21 补充结论（九）：C4c 直邻域解析缓存

基于 C4b 的诊断，继续推进了一版 C4c：

- 在 `middleTreeNode` 上增加 `_directNeighborsResolved`
- `add_neighbors_for_middleNodeNeighbor()` 在首次补齐 6 个轴向邻接后，直接打标
- 后续再进入同一 middle node 时，跳过重复的：
  - middle node 坐标推导
  - 6 个方向的存在性检查
  - 相邻 middle node 的反向补链

这个改动不改变拓扑语义，只是削减 fast path 的常驻开销。

### C4c 实测

日志：`dist/bin/Release/log_refusion_c4c_2026-04-21_18-14-09.log`

关键数据：

- `Retrieved 368 range frames and 368 cached point frames`
- `Prepared 368 surviving frames for re-fusion in 0 ms`
- `FusionTsdf::fusion_all_frames_parallel_teeth[C4]: lookup stats`
- `points=28706087`
- `centerFast=28705578 (100.00%)`
- `centerFallback=509 (0.00%)`
- `neighborFast=28679863 (99.91%)`
- `neighborFallback=26224 (0.09%)`
- `centerFallbackMisses=0`
- `Clean re-fusion finished in 1574 ms`

### 与 C2 / C4b 对比

- C2 稳定基线：`1667 ms / 364 帧`
- C4b 诊断版：`1659 ms / 365 帧`
- C4c：`1574 ms / 368 帧`

按每帧归一化大致为：

- C2：约 `4.58 ms / frame`
- C4b：约 `4.55 ms / frame`
- C4c：约 `4.28 ms / frame`

### C4 当前结论

- **C4 现在已经被验证为有效方向**
- C4b 证明了：fallback 已不是主瓶颈
- C4c 证明了：继续压缩 fast path 本体，确实还能继续提速

当前更稳妥的判断是：

- 我们已经 **部分释放了 TBB 的潜能**
- 释放掉的是“拓扑创建 / create-path”这一层
- 但还没有释放掉“高冲突 TSDF 写入”这一层

换句话说：

- **TBB 在 C4 上已经不再是“没生效”**
- 但也绝不是“已经被吃满”

### C4 后续建议

如果继续做 C4，优先级建议更新为：

1. **继续压 fast path 本体**
   - 例如进一步减少 `get_MiddleNodeNeighbors_of_middleNode()` / 邻域指针追踪的重复成本

2. **开始评估 staged merge / local accumulation**
   - 如果想真正释放 TBB 的剩余潜力，迟早要绕开 leaf 级 `spin_mutex` 的高冲突写路径

因此，方案 C 现在可以更新为：

- **C1：轻微有效**
- **C2：显著有效**
- **C3 / C3-b：已验证但停止投入**
- **C4b：诊断完成，确认 fallback 不是主瓶颈**
- **C4c：已验证有效，当前是方案 C 下新的最佳实现**

## 2026-04-21 补充结论（十）：C4d thread-local leaf accumulation

在 C4c 之后，继续往“fast path 本体 + 叶子锁争用”这个方向推进，做了一版更激进但仍可控的 C4d：

- 不做全局排序
- 不做跨线程 merge
- 只在每个 TBB worker 内，对当前处理到的 leaf 做 thread-local 累积
- 积累到阈值后，再批量落锁写回

核心思想是：

- 原实现是“每个点命中 27 个 leaf，就上 27 次锁”
- C4d 改成“同一 worker 在一段时间内命中同一个 leaf 的多次更新，先在本地合并，再只上一次锁”

### 语义边界

这版不是无条件开启，而是只在 **rigid re-fusion** 下启用：

- 通过 `LeafTSDFTeeth::can_batch_refusion_accumulate()` 做保护
- 当前条件是 `LeafTSDFTeeth::_isNonRigid == false`

也就是说：

- 对当前暂停优化后的牙科 rigid re-fusion 路径，C4d 生效
- 对 scan plant / 非刚体融合路径，这版不会冒险复用

### C4d 首轮实测

日志：`dist/bin/Release/log_refusion_c4d_2026-04-21_18-25-07.log`

关键数据：

- `Retrieved 366 range frames and 366 cached point frames`
- `Prepared 366 surviving frames for re-fusion in 0 ms`
- `points=28619601`
- `centerFast=28619129 (100.00%)`
- `neighborFast=28593532 (99.91%)`
- `rawLeafContribs=772729227`
- `flushedLeafUpdates=7615679`
- `leafWriteCollapse=101.47x`
- `batchAccumulation=true`
- `Clean re-fusion finished in 1313 ms`

### C4d 复测

日志：`dist/bin/Release/log_refusion_c4d_rerun_2026-04-21_18-27-16.log`

关键数据：

- `Retrieved 370 range frames and 370 cached point frames`
- `Prepared 370 surviving frames for re-fusion in 0 ms`
- `points=28913182`
- `centerFast=28912732 (100.00%)`
- `neighborFast=28886902 (99.91%)`
- `rawLeafContribs=780655914`
- `flushedLeafUpdates=7695109`
- `leafWriteCollapse=101.45x`
- `batchAccumulation=true`
- `Clean re-fusion finished in 1485 ms`

### 与 C4c 对比

- C4c：`1574 ms / 368 帧`
- C4d 首轮：`1313 ms / 366 帧`
- C4d 复测：`1485 ms / 370 帧`

按每帧归一化大致为：

- C4c：约 `4.28 ms / frame`
- C4d 首轮：约 `3.59 ms / frame`
- C4d 复测：约 `4.01 ms / frame`

### 当前判断

- **C4d 的收益已经得到验证**
- 首轮结果非常激进
- 复测虽然回弹，但仍明显优于 C4c

更重要的是，日志已经把收益来源解释清楚了：

- `leafWriteCollapse ≈ 101x`
- 说明这次确实不是“偶然更少帧”带来的虚假收益
- 而是因为 worker 内局部累积，把大量原本要单独上锁的 leaf 更新合并掉了

### 为什么 C4d 能继续起效

因为到 C4c 为止，我们已经证明：

- fallback 基本被清空
- fast path 命中率已经接近打满

这时剩余瓶颈自然就会集中到：

- leaf 级 `spin_mutex`
- 高频重复写同一批体素

而 C4d 正好直接减少了这部分锁进入次数。

### C4 当前阶段性结论

到目前为止，方案 C 可以进一步细化为：

- **C1：轻微有效**
- **C2：显著有效**
- **C3 / C3-b：均已验证，不继续投入**
- **C4b：证明 fallback 不是主瓶颈**
- **C4c：压缩 fast path 常驻成本，有稳定收益**
- **C4d：压缩 leaf 锁进入次数，收益进一步扩大，当前是新的最佳实现**

### 后续建议

如果继续沿 C4 深挖，优先级建议改为：

1. **继续优化 C4d 的局部累积策略**
   - 例如调 flush 阈值
   - 或进一步降低 `unordered_map` / flush 本身的管理开销

2. **如果想继续逼近极限，再评估真正的 staged merge**
   - 但在 C4d 已经拿到明显收益后，下一步不必立刻做大改

因此，当前最合理的状态是：

- 先保留 C4d 作为新的工作实现
- 后续围绕它做低风险调参和进一步验证

## 2026-04-21 补充结论（十一）：C4 质量回退确认与主路径回退

在用户手动复测中，`Paused.ply` 与 `PausedBfOpt.ply` 都出现了“细节明显减少、第三方查看器可见小孔洞”的现象。针对这个反馈，重新做了两层核查：

### 1. 先用历史日志横向比对，确认问题从哪一轮开始

暂停后导出的 `Paused.ply` 网格规模在各轮日志中如下：

- C1：`104079 vertices / 197296 faces`
- C2：`104365 / 197714`
- C2restore：`103953 / 197126`
- C3：`104327 / 197459`
- C4a：`98550 / 177686`
- C4b：`98798 / 177640`
- C4c：`99298 / 179640`
- C4d：`99344 / 179485`
- C4d rerun：`99450 / 180141`

这个对比说明：

- **质量回退从 C4a 就已经开始**
- 不是 C4d 局部累积单独引入的问题
- 真正可疑的起点是 **C4a 引入的 no-create fast path**

也就是说，后续的 C4b / C4c / C4d 虽然继续提速，但它们是建立在一个已经退化过的几何基线上。

### 2. 先整条回退 C4，验证质量是否能恢复

日志：`dist/bin/Release/log_c4revert_2026-04-21_18-47-38.log`

该轮做法是：

- 回退 `FusionTsdf.hpp` 中的 C4 no-create / batch 路径
- 回退 `Octree.hpp` / `MiddleTree.*` 中的 C4c 邻域缓存逻辑

实测结果：

- `PausedBfOpt.ply`：`103834 / 196949`
- `Paused.ply`：`103844 / 196998`
- `Clean re-fusion finished in 3602 ms for 366 surviving frames`

结论：

- **质量确实恢复了**
- 但这次回退过头，连 C2 的安全提速也一起退掉了
- 因此虽然孔洞问题消失，但耗时回到了接近最早原始基线的水平

### 3. 在质量恢复的前提下，只恢复 C2 安全优化

随后重新把 **C2** 接回，但继续保持 **全部 C4 关闭**：

- 保留 `prepare_color_sample()`
- 保留 `run_with_prepared_color_and_update()`
- 仅恢复“点级预处理搬到锁外、每点只做一次颜色/normal 计算”
- 不恢复 no-create fast path
- 不恢复 C4d 的 thread-local leaf accumulation
- 不恢复 C4c 的 middle-node 直邻域缓存

日志：`dist/bin/Release/log_c2safe_restore_2026-04-21_18-51-33.log`

实测结果：

- `PausedBfOpt.ply`：`103980 / 196972`
- `Paused.ply`：`104067 / 197017`
- `Clean re-fusion finished in 1728 ms for 359 surviving frames`
- 结束时前台网格：`124861 / 237005`

这一组结果已经重新回到 C2 / C3 时期的质量区间，同时 re-fusion 也回到 `~1.7s` 量级。

### 当前最终结论

- **C4 路线目前确认存在不可接受的几何质量回退**
- 问题起点大概率在 **C4a 的 no-create fast path**
- 在没有严格证明“拓扑保留 + 无创建邻域解析”不会漏更新之前，**C4 不应继续保留在主路径**
- 当前可接受工作状态应回退为：
  - **保留 C2**
  - **放弃全部 C4 主路径代码**

### 对后续推进的约束

如果未来还想重启 C4 类思路，必须先补足下面两项验证，否则不再进入主路径：

1. **拓扑完整性验证**
   - 证明 reset-clean 之后，re-fusion 覆盖到的 center / 27-neighbor 体素集合，与 create-capable 原路径完全一致

2. **几何等价性验收**
   - 至少对 `PausedBfOpt.ply` / `Paused.ply` 做顶点数、面数、孔洞可视检查三项对比
   - 不允许只看耗时下降就合入

因此，本轮同步决策为：

- **C4：停止作为当前工作实现**
- **当前主路径：C2 safe restore**

## 2026-04-21 补充结论（十二）：D / E / F 的当前优先级

在 A 已放弃、C4 已放弃、当前主路径稳定在 `C2 safe restore` 之后，re-fusion 提速文档里还剩下的候选方向主要是：

- **D：Two-Phase Fusion**
- **E：Spatial Partitioning**
- **F：Asynchronous Re-fusion**

结合最新的质量回退复盘，当前推荐顺序需要调整如下。

### 方案 D：保留，但不作为当前首选

`D` 的潜在收益仍然存在，但它本质上是在改“哪些体素先更新、哪些体素后更新、哪些区域只做粗更新”的融合语义。

这和本轮已经证伪的 C4 存在同类风险：

- 都试图减少原本完整的 27 邻域更新工作
- 都有可能在边界、薄层结构、局部细节区域引入几何缺失

因此，虽然 `D` 不是明确失败方案，但在当前阶段：

- **不建议优先投入**
- 只有在 `E` 明确没有足够收益之后，才考虑回头验证

### 方案 E：当前最值得继续的 re-fusion 提速方向

`E` 的优势是：它主要改的是**并行组织方式**，而不是融合数学本身。

如果实现得当，它可以继续复用当前已经验证通过的：

- `reset_clean` + create-capable 原语义
- `prepare_color_sample()`
- `run_with_prepared_color_and_update()`
- 当前 C2 safe restore 的几何行为

也就是说，`E` 更有机会做到：

- 继续降低 `_forPara` / octree 访问争用
- 不重新引入 C4 那类“快了但网格稀了”的问题

当前对 `E` 的推荐不是“一步到位的大重写”，而是：

- **优先考虑保守增量版 E（E-lite）**
- 先做空间 tile / top-tree 分桶
- 先只让“27 邻域完全落在 tile 内”的点走分片并行路径
- 边界点全部 fallback 到当前 C2 safe restore 原路径

这样可以把风险收敛在：

- 内区加速
- 边界保守回退
- 质量验收继续直接对照当前 `PausedBfOpt.ply / Paused.ply`

### 方案 F：暂时搁置

`F` 的价值主要在于“降低用户感知等待时间”，而不是直接缩短 re-fusion 计算本身。

但在当前产品行为下，**用户在 Pause 期间仍然明确在等待结果**，因此：

- `F` 暂时不解决当前最核心的问题
- 即使后台异步了，只要结果未完成，用户依然会觉得在等

所以当前决策是：

- **F 暂时搁置**
- 不作为下一阶段 re-fusion 提速工作的候选主线

### 当前推荐顺序

如果还要继续投入 re-fusion 提速，当前优先级为：

1. **E（优先采用保守增量版 E-lite）**
2. **D（保留，但放在 E 之后）**
3. **F（暂时搁置）**
