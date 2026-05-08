# SLAM 跟踪流程概要

本文基于当前代码实现梳理 `TeethSLAM` 的跟踪主流程，重点回答三个问题：

1. 是否使用了 `raycast` 作为参考帧来源。
2. 是否使用了粒子滤波作为粗配准。
3. 是否使用了典型的点到面 ICP 作为精配准。

## 1. 当前主跟踪流程

当前跟踪主链路位于 `src/Core/TeethSlam.cpp` 的 `track_and_fusion_thread_function()` 中，可概括为：

1. 若不是首帧，则依据当前全局位姿 `globalPos` 从融合体做一次 `raycast`，生成 `_dataForTrack._referFrame`。
2. 将当前输入帧作为 moving frame，将 `referFrame` 作为 fixed frame。
3. 先执行 `_particleTrackRough->partical_track_teeth(...)`，得到粗配准初值 `_icpIniPosition`。
4. 再执行 `fine_regist(...)`，内部调用 `_pIcpFine->realTime_icp_and_check_teeth(...)` 做精配准，输出 `_rtTwoFrame`。
5. 若精配准失败，则按条件触发 `feature_align_updata_dataForTrack(...)` 做 ReLOC；ReLOC 成功后，仍会再次进入“raycast -> 粒子粗配准 -> ICP 精配准”的链路。

因此，当前实现并不是“只有 ICP 的纯帧间跟踪”，而是“融合地图参考帧 + 粒子粗配准 + ICP 精配准 + ReLOC 兜底”的混合流程。

## 2. 是否使用了 raycast 作为参考帧

结论：`是`。

证据如下：

- `TeethSLAM::rayCast(const PointImage& currFrame, const RigidMatrix& currRt)` 会将 `_dataForTrack._referFrame` 清零后，通过 `_fusionAttach->raycast_teeth(...)` 从当前融合体 `_volumeFront` 生成参考帧。
- 在 `track_and_fusion_thread_function()` 中，非首帧路径会先调用 `rayCast(_framePre, globalPos)`，再读取 `const PointImage& referFrame = _dataForTrack._referFrame;` 进入跟踪。
- 在 ReLOC 路径 `feature_align_updata_dataForTrack(...)` 中，也会先根据 feature align 结果重新 `raycast(...)` 出新的 `referFrame`，然后再做粗配准和 ICP。

补充说明：

- 当前 `raycast` 既支持带 guide 的模式，也支持无 guide 的模式。
- 对牙齿场景，`referFrame` 的来源更偏向“地图投影参考帧”，而不是单纯上一帧原始深度图。

## 3. 是否使用了粒子滤波作为粗配准

结论：`是，但更准确地说是基于离散粒子采样 + 局部迭代优化的粗配准`。

证据如下：

- 初始化阶段会创建 `_particleTrackRough = new ParticleTrack(...)`。
- 主跟踪中会调用 `_particleTrackRough->partical_track_teeth(referFrame, *pCurrentFrameCloud, _icpIniPosition, frameId)`。
- `ParticleTrack` 内部会：
  - 预先生成一组粒子位姿 `generate_partical(...)`；
  - 对每个粒子独立找对应、计算残差并优化；
  - 以残差排序，保留最优粒子；
  - 最终输出最佳粗配准位姿。

这里的实现并不是概率意义上带权重传播、重采样的标准 Bayes 粒子滤波器，更像是工程上常说的“particle-based coarse registration / particle search initialization”。代码命名沿用了 `ParticleTrack` 和 `partical_track_teeth`，所以在项目内部可以称为“粒子滤波粗配准”，但从算法表述上建议更严谨地称为：

`粒子采样搜索粗配准` 或 `particle-based coarse alignment`。

## 4. 是否使用了典型点到面 ICP

结论：`是`。

证据如下：

- `ParticleTrack` 中的对应误差直接使用

```cpp
fabs((pointTemp - pointFixed).dot(normalFix))
```

这就是点到参考面法向的距离。

- `ParticleTrack::get_mat(...)` 中构造线性系统时，使用了：

```cpp
rowTemp.block<3, 1>(0, 0) = pointMove.cross(normalFixed);
rowTemp.block<3, 1>(3, 0) = normalFixed;
rowTemp[6] = normalFixed.dot(pointFixed - pointMove);
```

这正是经典 point-to-plane ICP 线性化形式。

- `IcpBaseOnCam` 中也多处使用

```cpp
normalfixed.dot(pointfixed - pointmove)
```

来构造误差项和法方程，因此精配准 `realTime_icp_and_check_teeth(...)` 可明确视为点到面 ICP，而不是点到点 ICP。

## 5. 当前实现的结构特征

从重构角度看，当前 tracking 逻辑具备以下结构特征：

1. 参考帧来源不是原始前一帧，而是融合地图的 `raycast` 投影。
2. 粗配准与精配准是两个独立阶段，中间通过 `_icpIniPosition` / `_groudIcpResult` 传递初值。
3. 正常跟踪失败后，会触发特征对齐 ReLOC，再回到同样的粗到精链路。
4. 代码中掺杂了较多场景分支、resume 模式守卫、日志与阈值判断，导致主流程可读性较差，适合做职责拆分。

## 6. 对后续重构的直接启示

如果要重构 tracking，建议首先把流程显式拆成以下阶段接口：

1. `build_reference_frame()`：统一管理 raycast / referFrame 生成。
2. `coarse_align()`：封装 `ParticleTrack` 粗配准。
3. `fine_align()`：封装 ICP 精配准与稳定性检查。
4. `relocalize_if_needed()`：封装 ReLOC 触发与回退逻辑。
5. `accept_or_reject_pose()`：集中管理 residual gate、jump gate、anchor guard 等判定。

这样做不会改变现有算法路线，但会显著降低当前 `track_and_fusion_thread_function()` 的复杂度，方便后续替换粗配准或精配准算法。
