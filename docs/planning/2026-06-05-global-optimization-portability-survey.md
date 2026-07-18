# 2026-06-05 Tracking V3 全局优化移植调研

## 背景

05 月中旬的 Tracking V3 概要设计已经明确：第一阶段只做逐帧 tracking 闭环，但必须从一开始预留 `OptimizationScheduler`，后续接入 continuous / batch optimization backend。2026-07-17 Phase 6 更新后，V3 的 `SlamInterface::GlobalOptimization()` 不再伪装成成功空操作；在优化后端未安装时记录 `status=unsupported reason=OptimizationBackendNotInstalled` 并返回 `false`。老链路仍委托 `_fusionMgr->global_optimization()`。

这次调研的目标不是找一个完整 SLAM 系统整体替换 V3，而是判断哪些成熟项目的全局优化后端或建模方式能迁入牙扫数据链路。

## 外部项目筛选

| 项目 | 许可证 / 工程形态 | 可借鉴内容 | 对当前项目的结论 |
|---|---|---|---|
| ZJUCVG/EIBA | Apache-2.0，C++ 增量 BA | Efficient Incremental BA，支持 keyframe feature measurements 与 between-frame constraints | 值得做原型。许可证友好，和截图里的 EIBA 对齐，但它要求 2D 特征/逆深度观测；牙扫若只稳定产出 3D ICP 对，应先做 pose-graph，不宜直接改成 EIBA 数据模型。 |
| ZJUCVG/SegmentBA | GPL-3.0，Segment based BA | 分段 BA / 粗到细 SfM 组织方式 | 只能参考设计，不应直接移植代码到产品 DLL。GPL 风险高，输入也是 SfM 特征轨，不是当前 surface frame / TSDF 主数据。 |
| ZJUCVG/ENFT | 非商业限制，GPU feature tracking | 非连续特征轨恢复思想 | 只适合参考“跨段特征连接”思路。许可证和输入形式都不适合直接集成。 |
| ORB-SLAM3 | GPL-3.0，完整视觉/视觉惯性 SLAM | Local BA、loop closing、multi-map 管理、ORB 特征地图 | 不建议直接移植代码。适合参考后台线程与关键帧图结构，但视觉特征地图和牙扫 surface map 差别大。 |
| VINS-Fusion | GPL-3.0，优化式多传感器状态估计 | 滑窗优化、pose graph / loop fusion 组织 | 不建议直接移植代码。它的 IMU/视觉残差不匹配牙扫输入，GPL 也不适合产品集成。 |
| RTAB-Map | BSD-style，完整 RGB-D / lidar SLAM 应用 | 图优化、回环、数据库化地图管理 | 可参考架构，但整体太重。若只需要优化后端，直接接 GTSAM/g2o/Ceres 更干净。 |
| GTSAM | BSD，C++ factor graph / SAM 库 | Pose3 factor graph、BetweenFactor、robust noise、iSAM2 / batch optimizer | 第一优先候选。许可证友好，概念正好对应 V3 后续 `OptimizationBackend` 边界；风险在于 Windows 第三方包和自定义 surface-ICP 因子的稳定性。 |
| g2o | BSD core，C++ graph optimization | Pose graph / BA 通用框架，SLAM/BA 示例成熟 | 第二候选。比 GTSAM 更贴近 ORB-SLAM 系生态，但依赖和许可证细节要避开 GPL/LGPL 组件。 |
| Ceres Solver | Apache-2.0 / BSD/MIT 组合，大规模非线性最小二乘 | 自定义 point-to-plane / pose residual 最灵活 | 适合作为自研后端的底层 solver。缺点是需要自己写图管理、增量调度、marginalization/窗口策略。 |

## 当前项目适配判断

### 不能直接搬完整 SLAM 系统

成熟视觉 SLAM 的全局优化通常围绕 2D keypoint、inverse depth、IMU preintegration、place recognition 和 keyframe map。当前牙扫 V3 的真实可用数据是：

- `SurfaceFrame` / `SurfaceView` 输入；
- TSDF / point-map / guide / projective reference；
- 每帧跟踪产生的 world pose、候选来源、residual、overlap、correspondence count；
- 旧链路可提供 `RangeImage` / `PointImage` adapter 和 legacy ICP / particle 初始化结果。

所以移植边界应是“全局优化 backend”，不是“完整 SLAM frontend”。

### 推荐建模

第一版全局优化应先做 pose graph，不直接上完整 BA：

1. 变量：关键帧或 fusion-eligible frame 的 `Pose3`。
2. 边：
   - 顺序边：相邻 accepted / integrated frame 的相对位姿，信息矩阵来自 tracking residual、overlap、corr count、frame quality；
   - 回环/跨段边：来自 guide/projective/TSDF/raycast 或 legacy particle+normal ICP 的高置信重配准；
   - 先验边：首帧或 jaw-level anchor，避免 gauge freedom；
   - 可选软约束：对 provisional/quarantine 链设置较弱边，等 grounded confirmation 后再强化。
3. 优化输出：
   - 优化后的 frame world poses；
   - 每帧是否被优化更新；
   - 失败/退化诊断；
   - 触发 TSDF batch re-fusion 或局部 re-fusion，而不是直接污染实时 map anchor。

第二阶段才考虑 EIBA / BA：

- 如果能从牙扫图像或表面块稳定提取跨帧特征轨，再把 EIBA 作为 `IncrementalBundleAdjustmentBackend` 候选；
- 否则 EIBA 只能借鉴“增量变量更新和 changed-set 输出”思想，不适合直接成为第一版 backend。

## 推荐迁移路线

### Phase GO-1：V3 全局优化接口补齐

- 在 `src/TrackingV3/Optimization/` 下补 `OptimizationBackend` / `OptimizationProblem` / `OptimizationResult`。
- `OptimizationScheduler` 从只记录事件升级为能生成 batch request，但默认仍可配置关闭。
- `SlamInterface::GlobalOptimization()` 在 V3 下调用 scheduler/backend，而不是空操作。
- 先实现 `NullOptimizationBackend` 和 `LegacyContinuousRegistrationAdapter` 两个后端，用于验证生命周期、日志、回调和 re-fusion 语义。

### Phase GO-2：Pose graph 原型

- 首选 GTSAM，备选 g2o，保底 Ceres 自研。
- 只优化关键帧/融合帧位姿，不优化点；
- 先用 tracking 已有相对 RT 与质量指标构造 between-pose factors；
- 加 robust kernel / switchable constraint 或等价权重，防止坏恢复边拉坏整图；
- 输出优化 pose CSV，并和 legacy world-pose CSV 比较，不立即接生产 re-fusion。

### Phase GO-3：重融合闭环

- 通过 V3 map backend 执行 batch re-fusion；
- 对比优化前/优化后 TSDF mesh、PCA bbox、world-RT direct/adjacent 指标；
- 只有在固定 12-pair 矩阵上同时改善 RT 和融合覆盖时，才允许成为默认。

## 当前建议

推荐先做 GTSAM pose-graph backend 原型，而不是直接搬 ORB-SLAM3 / VINS-Fusion / SegmentBA。

理由：

- 它绕开了 GPL 完整 SLAM 项目的产品集成风险；
- 它匹配当前 V3 已有的 pose/history/reference/fusion 分层；
- 它能先解决当前最迫切的全局一致性和跨段漂移问题；
- 它不要求立刻重建 2D feature track / inverse-depth BA 数据模型。

EIBA 可以列为第二阶段研究项：如果后续证明牙扫帧间有足够稳定的非连续特征轨，它是截图里最值得深挖的增量 BA 代码；但第一版全局优化不应押注在 EIBA 输入模型上。
