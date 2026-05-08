# SLAM 跟踪重构思考：LK、Raycast 与算法替换路线

本文是 `tracking_overview.md` 的姐妹文档。前一篇主要回答“当前 tracking 做了什么”，本文进一步整理围绕 LK/光流、raycast 是否可替换、ICP 升级和整体重构路线的思考。

## 1. 核心判断

当前 tracking 的核心不是单纯 ICP，而是：

```text
融合地图 -> raycast referFrame -> 当前帧对地图跟踪
```

这意味着当前系统本质是 `map-to-frame tracking`，不是纯 `frame-to-frame tracking`。

这个判断很重要。因为如果为了引入 LK/光流而去掉 raycast，系统很容易从“当前帧对融合地图配准”退化成“当前帧对上一帧配准”。在口扫长序列中，这会显著增加漂移、错层、厚边、局部鼓包和续扫失败风险。

因此，LK 值得引入，但它不应替代地图参考机制。

推荐定位是：

```text
LK/KLT 光流 = 高频运动先验 / 粗跟踪初值
Raycast = 地图参考帧生成
ICP/GICP = 最终几何精配准
```

### 1.1 再次确认：当前 raycast 是 map-to-frame，不是 frame-to-frame

结合当前代码主路径，可以确认当前 tracking 已经是 `map-to-frame` 方案。

证据链如下：

1. `track_and_fusion_thread_function()` 在非首帧中取 `_volumeFront->_rtRecord.back()` 作为当前地图视角位姿 `globalPos`。
2. 随后调用 `rayCast(_framePre, globalPos)`。
3. `rayCast(...)` 内部调用 `_fusionAttach->raycast_teeth(_volumeFront->_pFusion->get_fusion_tree(), _projectGuid, currRt, _dataForTrack._referFrame, ...)`。
4. `_dataForTrack._referFrame` 来自 `_volumeFront->_pFusion->get_fusion_tree()`，即融合 TSDF 地图，而不是直接把上一帧点云作为 fixed frame。
5. 后续 `fine_regist(referFrame, *pCurrentFrameCloud, ...)` 是当前帧对这个 raycast 出来的地图参考帧做 ICP。

因此，当前主链路应描述为：

```text
上一帧/guide + 上一帧全局位姿
-> 从融合 TSDF map raycast 出当前视角 referFrame
-> 当前帧对 referFrame 做粗到精配准
```

这里需要一个细微但重要的表述：

```text
它不是纯 frame-to-frame，
但 raycast 的视角、搜索范围和有效区域仍然强依赖上一帧位姿与 guide frame。
```

也就是说，它的几何参考来自地图，但地图参考生成过程仍然可能被上一帧位姿误差、guide 质量、raycast 缺洞影响。

这也是后续优化的关键：不是把它从 frame-to-frame 改成 map-to-frame，因为它已经是 map-to-frame；而是提高 `map reference` 的质量、可诊断性和鲁棒性。

## 2. LK/光流式 ICP 是否存在

存在相关算法，但它们不是传统意义上“把 point-to-plane ICP 换成 LK”这么简单。

相关方向包括：

1. `PointNetLK`
2. `FMR (Feature-Metric Registration)`
3. `Direct RGB-D Odometry`
4. `Projective ICP`
5. `DROID-SLAM / RAFT-like dense flow`
6. `KLT sparse optical flow + 2D-3D pose estimation`

这些方法和传统 point-to-plane ICP 的主要区别是：

| 方法 | 优化目标 | 对应关系 | 典型用途 |
|---|---|---|---|
| point-to-plane ICP | 几何点到面距离 | 显式几何对应 | 高精度几何精配准 |
| LK / KLT | 光度或局部图像误差 | 图像局部跟踪 | 连续小运动估计 |
| PointNetLK / FMR | 全局或局部特征距离 | 特征空间隐式对应 | 粗配准或对象级配准 |
| Direct RGB-D Odometry | 光度 + 深度误差 | 投影域隐式对应 | RGB-D 前端跟踪 |
| Projective ICP | 投影域几何误差 | 像素投影对应 | 快速深度/点云跟踪 |
| DROID/RAFT 类 | 学习型密集流残差 | 网络预测流场 | 高性能视觉 SLAM |

对当前口扫场景，最可落地的是：

```text
KLT sparse optical flow + 2D-3D/SVD/PnP motion prior + point-to-plane ICP/GICP
```

## 3. LK 是否适配口扫场景

适配，但必须限定职责。

LK/KLT 的优势：

1. 速度快。
2. 适合连续帧小运动。
3. 可高频输出 motion prior。
4. 可减少粒子粗配准调用频率。
5. 可让 ICP 从更好的初值开始，减少迭代次数。

LK/KLT 的弱点：

1. 牙釉质表面弱纹理，容易出现孔径问题。
2. 唾液、高光、结构光反射会破坏亮度一致性。
3. 小视场和低重叠会降低跟踪点稳定性。
4. 大面积牙龈、无牙颌、金属冠、正畸托槽等场景可能失效。
5. LK 本身无法提供融合地图参考，也无法保证最终几何精度。

因此，LK 不适合直接替代 point-to-plane ICP，也不适合承担 ReLOC/resume 的重定位职责。

推荐职责是：

```text
LK/KLT 只负责估计 _icpIniPosition 的候选值。
最终位姿仍由 ICP/GICP 接受或拒绝。
```

## 4. LK 引入后还需不需要 raycast

需要。

原因是 LK 和 raycast 解决的是两个不同问题：

```text
LK 给的是运动初值。
Raycast 给的是地图参考几何。
```

当前 raycast 的职责包括：

1. 从融合地图生成当前视角下的 `referFrame`。
2. 给 ICP 提供 fixed frame。
3. 让 tracking 从帧间配准变成帧到地图配准。
4. 抑制帧间漂移累计。
5. 在 ReLOC、resume、switch volume 等路径里重新建立地图参考。

如果完全去掉 raycast，链路会退化成：

```text
previous frame image/depth + current frame image/depth
-> LK motion prior
-> current vs previous ICP
-> pose update
```

主要风险：

1. 漂移更快累计。
2. `fine_regist(referFrame, currentFrameCloud, ...)` 缺少稳定 fixed frame。
3. ReLOC 成功后缺少地图投影参考。
4. fusion map 无法反向约束 tracking。
5. 特殊状态下恢复能力下降。

因此，短期不建议删除 raycast。

## 5. 能不能把 raycast 换掉

可以换掉 `TSDF raycast referFrame` 这个实现方式，但不能换掉“地图参考”这个概念。

可替代 raycast 的参考帧/地图参考形式包括：

1. 局部 surfel map 投影。
2. 局部 voxel map 最近邻或 projective association。
3. 局部 mesh patch reference。
4. 局部 active map point-to-plane / point-to-triangle。
5. learned feature map reference。

这些方案本质上仍然是：

```text
map reference -> current frame alignment
```

而不是纯 frame-to-frame。

所以可以考虑将 `raycast` 重构为一个 `ReferenceProvider`，后续根据性能和质量选择不同实现。

## 6. 推荐的 LK 引入方式

第一阶段不替换现有算法，只增加一个 motion prior 分支。

推荐链路：

```text
raycast referFrame
+ current frame
+ previous image/depth
-> KLT/LK estimate T_init
-> if LK good:
       _icpIniPosition = T_init
   else:
       ParticleTrack -> _icpIniPosition
-> fine_regist(referFrame, currentFrame)
```

也就是：

```text
LK 优先，ParticleTrack fallback，ICP/GICP 最终裁决。
```

LK 质量评估应包括：

1. 光流跟踪点数量。
2. forward-backward error。
3. PnP/SVD 内点率。
4. 重投影误差。
5. 估计位姿的平移/旋转幅度。
6. 与上一帧速度模型的一致性。
7. 是否落在高光/低置信深度区域。

只有质量通过时，LK 才能作为 `_icpIniPosition`。

## 7. 是否每帧都需要 raycast

不一定。

短期建议保留每帧 raycast，保证行为和现有系统一致。等 LK 和指标体系稳定后，可以将 raycast 改为按需触发。

可能的触发条件：

1. 距离上次 raycast 超过 N 帧。
2. 累计平移超过 X mm。
3. 累计旋转超过 Y 度。
4. LK 质量下降。
5. ICP residual 上升。
6. overlap 下降。
7. referFrame valid count 不足。
8. 进入 ReLOC、resume、volume switch 等特殊状态。

这种策略的目标不是删除 raycast，而是：

```text
把 raycast 从每帧固定成本，变成由质量和状态驱动的地图参考更新。
```

## 8. ICP/GICP 可能比 LK 更优先

如果目标是提高跟踪稳定性，LK 未必是第一优先级。

当前最终位姿仍由 ICP 接受，所以 ICP 误差模型和权重体系非常关键。

推荐升级顺序：

```text
point-to-plane ICP
-> weighted point-to-plane ICP
-> robust kernel point-to-plane ICP
-> GICP
```

原因：

1. LK 只改善初值。
2. 最终几何精度仍依赖 ICP/GICP。
3. 口扫中的高光、边缘飞点、软组织点会污染几何优化。
4. 如果 ICP 对异常点不鲁棒，LK 给出的好初值也可能被拖偏。

因此，`KLT motion prior` 和 `robust/GICP fine aligner` 应该并行规划。

## 8.1 当前 map-to-frame raycast 链路的潜在缺陷与优化方案

当前方案方向是正确的：它已经通过 `raycast referFrame` 实现了 map-to-frame 约束。但从代码结构和口扫场景看，仍有一些重要风险需要优化。

### 缺陷 1：referFrame 质量缺少显式评分

当前主路径主要用 `referFrame.count_vaildNum()` 判断参考帧是否足够，低于 `_icpLimitNum` 时触发 ReLOC。但 `valid count` 只能说明点数够不够，不能说明这个参考帧是否“适合配准”。

可能出现的问题：

1. referFrame 点数足够，但主要分布在平滑区域，约束弱。
2. referFrame 点数足够，但和当前帧重叠区域小。
3. referFrame 中存在 raycast hole、边界断裂或法向异常。
4. referFrame 来自错误视角，仍可能有足够点数，但会把 ICP 拉向错误局部极小。

建议新增 `ReferenceQuality` 指标：

1. `valid_count`：有效点数。
2. `valid_ratio`：有效点占图像比例。
3. `overlap_estimate`：当前帧投影到 referFrame 后的有效对应比例。
4. `normal_consistency`：初值下当前帧法向与 referFrame 法向一致性。
5. `hole_ratio`：raycast 空洞比例。
6. `edge_discontinuity_ratio`：深度断裂/边界比例。
7. `curvature_distribution`：高曲率点比例，避免大面积平滑区域主导。
8. `initial_point_to_plane_residual`：粗配准初值下的初始点到面残差。

优化建议：

```text
只要 referFrame 质量差，就不要盲目进入常规 ICP。
应触发重新 raycast、扩大 raycast 搜索范围、切换无 guide raycast、Particle fallback 或 ReLOC。
```

### 缺陷 2：raycast 受上一帧位姿和 guide 影响，错误可能被传递

虽然 referFrame 来自地图，但 raycast 的 `viewPoint` 使用上一条成功位姿 `globalPos`，guide 使用 `_projectGuid` 或相关上一帧数据。这会带来一个风险：

```text
上一帧位姿轻微漂移
-> raycast 参考帧偏移或缺失
-> 粗配准/ICP 在错误参考上收敛
-> 位姿继续偏移
```

这不是纯 frame-to-frame 漂移，但仍然是一种 `reference generation drift`。

优化建议：

1. raycast 前引入多候选视角。
2. 在上一帧位姿、constant velocity 预测位姿、LK 预测位姿之间选择 referFrame 质量最高者。
3. 当 guide raycast 质量差时，自动切换到无 guide raycast 或扩大搜索区间。
4. 对 resume/ReLOC 后的若干帧强制使用更保守的 raycast 策略。
5. 将 `_projectGuid` 的来源和质量显式记录，避免 guide 被错误帧污染。

推荐策略：

```text
ReferenceProvider 输入多个候选 viewPoint：
    last_global_pose
    constant_velocity_pose
    KLT_motion_prior_pose
    ReLOC_candidate_pose

分别快速评估 referFrame 质量，选择最可信的 reference。
```

### 缺陷 3：粗配准只有单一粒子搜索结果，缺少 motion prior 融合

当前 `_icpIniPosition` 主要来自 `ParticleTrack`，resume 特殊窗口可能直接 identity。这个设计能工作，但没有利用运动连续性、图像光流、速度模型等先验。

风险：

1. 粒子搜索范围不合适时容易错过真实初值。
2. 粒子数量和步长是强参数，场景变化后需要调参。
3. 对连续小运动而言，粒子搜索可能比必要的更重。
4. 对突然运动而言，固定粒子范围又可能不够。

优化建议：

1. 增加 `ConstantVelocityPrior`。
2. 增加 `KLTPrior`。
3. 保留 `ParticlePrior` 作为 fallback。
4. 每种 prior 输出位姿、置信度和失败原因。
5. ICP 前选择最可信 prior，或对多个 prior 做轻量并行验证。

推荐策略：

```text
MotionPriorEstimator 输出候选集：
    identity
    constant_velocity
    KLT
    ParticleTrack
    ReLOC

PoseInitializer 根据 reference quality + initial residual + prior confidence 选择 _icpIniPosition。
```

### 缺陷 4：ICP 接受逻辑分散，阈值有经验化痕迹

当前代码中存在 residual gate、jump gate、anchor guard、resume guard 等逻辑，这些逻辑是必要的，但分散在主流程里，且部分阈值明显带有特定问题调参痕迹。

风险：

1. 主流程越来越难读。
2. 阈值之间缺少统一解释。
3. 不同模式下的 gate 互相影响。
4. 新算法接入后，很难判断失败来自 prior、reference、ICP 还是 validator。

优化建议：

1. 抽出 `PoseValidator`。
2. 所有 gate 统一输出 `Accept/Reject` 和 reason code。
3. 每次 rejection 记录当前 reference quality、prior quality、ICP metrics。
4. 将 resume mode 的特殊阈值收敛到状态机配置，而不是散落在主流程中。

建议的 rejection reason：

```text
ReferenceTooSparse
ReferenceLowOverlap
PriorLowConfidence
IcpRetValFailed
IcpUnstable
ResidualTooLarge
RotationTooLarge
TranslationJumpTooLarge
AnchorTooFar
SoftTissueDominated
```

### 缺陷 5：ICP 误差模型对异常区域不够语义化

当前 ICP 已经是 point-to-plane，但 point-to-plane 本身不区分牙体、牙龈、反光噪声、边缘飞点和软组织。口扫场景中，这些点对优化结果的影响差异非常大。

优化建议：

1. 将点权重体系前置为 tracking 核心输入。
2. 对牙体硬组织、高曲率区域提高权重。
3. 对牙龈、软组织、高光、低置信深度、掠射角点降低权重。
4. 在 ICP 中引入 robust kernel，例如 Huber、Tukey、Welsch。
5. 中期可升级为 GICP，将局部协方差和测量不确定性纳入误差模型。

推荐顺序：

```text
weighted point-to-plane ICP
-> robust weighted point-to-plane ICP
-> GICP / covariance-aware ICP
```

### 缺陷 6：raycast 成本和质量没有解耦

当前讨论中不建议删除 raycast，但每帧 raycast 也可能不是最优。问题不只是性能，而是某些帧强行 raycast 可能得到质量差的 referFrame。

优化建议：

1. 先保留每帧 raycast，增加质量指标。
2. 再做 `CachedReferenceProvider`，允许短期复用高质量 referFrame。
3. 只有当累计运动、ICP 质量或 reference 质量触发阈值时才更新。
4. 对高风险帧反而要强制重新 raycast，而不是复用。

按需 raycast 不应以固定帧率为唯一条件，而应由质量驱动。

### 缺陷 7：缺少统一的 tracking 诊断闭环

目前日志中已有很多单点指标，但缺少统一的每帧 tracking 决策记录。

建议每帧记录：

1. `reference_source`。
2. `reference_quality`。
3. `prior_source`。
4. `prior_confidence`。
5. `initial_residual`。
6. `icp_ret`。
7. `icp_residual`。
8. `overlap_fixed/move`。
9. `pose_delta_translation/rotation`。
10. `validator_result`。
11. `fallback_path`。
12. `final_status`。

这套指标会直接回答三个关键问题：

```text
是 reference 坏了？
是 prior 坏了？
还是 ICP/validator 坏了？
```

没有这套诊断，后续引入 LK、GICP 或按需 raycast 后会很难定位收益和回归。

## 9. AI/语义权重的重要性

当前代码中已经存在 `vFlag`、AI flag、点权重等机制，但还没有成为 tracking 的核心权重体系。

口扫场景中应该降权或剔除：

1. 牙龈。
2. 舌头、颊侧软组织。
3. 唾液高光区域。
4. 边缘飞点。
5. 低置信深度点。
6. 掠射角过大的点。

应该加权或优先使用：

1. 牙尖。
2. 窝沟。
3. 切缘。
4. 邻接面。
5. 高曲率牙体区域。
6. 稳定硬组织区域。

该权重体系应同时作用于：

1. LK 特征点选择。
2. ParticleTrack 采样。
3. ICP/GICP 对应点权重。
4. pose accept/reject 判断。

这可能比单独引入 LK 更直接提升稳定性。

## 10. Resume / ReLOC 不应依赖 LK

LK 适合连续小运动，不适合断扫后恢复。

以下场景不应依赖 LK：

1. resume 首帧。
2. 大位姿跳变。
3. 断扫后重新进入。
4. 局部重叠未知。
5. 当前帧和上一帧没有可靠连续性。

这些场景仍应依赖：

```text
ReLOC / feature alignment / map-based matching
```

LK 最多在 ReLOC 成功后的连续几帧中用于 motion smoothing。

## 11. 推荐重构架构

建议将 tracking 拆为以下模块：

```text
ReferenceProvider
    TSDFRaycastReferenceProvider
    CachedReferenceProvider
    LocalSurfelReferenceProvider

MotionPriorEstimator
    ConstantVelocityPrior
    KLTPrior
    ParticlePrior
    ReLOCPrior
    IdentityPrior

FineAligner
    PointToPlaneICP
    RobustPointToPlaneICP
    GICP

PoseValidator
    ResidualGate
    OverlapGate
    JumpGate
    AnchorGate
    ReferenceQualityGate

TrackingOrchestrator
    负责状态机、策略选择和失败恢复
```

这样以后替换算法时，不需要继续扩大 `track_and_fusion_thread_function()`。

## 12. 建议实施路线

推荐按低风险顺序推进：

1. 先重构，不换算法。
2. 把 `raycast`、`ParticleTrack`、`fine_regist`、`ReLOC`、pose gate 拆成独立阶段。
3. 增加指标，不改变行为。
4. 显式记录 referFrame 质量、粗配准质量、ICP 质量。
5. 增加 `MotionPriorEstimator` 接口。
6. 先把现有 `ParticleTrack` 包成一个 prior 实现。
7. 再增加 `KLTPrior`，只作为 `_icpIniPosition` 候选。
8. 保留 `ParticleTrack` fallback。
9. 升级 ICP 权重体系或引入 robust/GICP。
10. 最后再考虑 raycast 降频或替换为其他地图参考实现。

## 13. 推荐的第一版实验方案

第一版实验不要追求大改，应尽量和现有系统并行。

建议实验链路：

```text
每帧仍 raycast referFrame
-> KLT 尝试估计 T_init
-> KLT 质量通过则使用 KLT init
-> 否则使用 ParticleTrack init
-> 调用现有 fine_regist
-> 记录指标对比
```

需要记录的指标：

1. KLT 成功率。
2. KLT 被拒绝原因。
3. ParticleTrack fallback 频率。
4. ICP residual。
5. ICP overlap。
6. ICP 迭代次数。
7. 单帧 tracking 耗时。
8. tracking failure rate。
9. ReLOC 触发频率。
10. 最终融合质量。

只有这些指标证明 LK 可靠后，才考虑降低 ParticleTrack 或 raycast 的调用频率。

## 14. 最终结论

LK 值得引入，但最佳定位不是“LK ICP 替代 ICP”，而是：

```text
LK/KLT 作为 motion prior，替代或辅助 ParticleTrack；
raycast 继续提供 map reference；
point-to-plane ICP/GICP 继续提供最终几何精配准。
```

短期最佳方案：

```text
KLT sparse optical flow
+ forward-backward check
+ highlight/low-confidence mask
+ 2D-3D/SVD/PnP pose init
+ current fine_regist(point-to-plane ICP)
+ ParticleTrack fallback
```

中期最佳方案：

```text
KLT/Particle/ReLOC 多 prior 策略
+ ReferenceProvider 抽象
+ robust ICP/GICP
+ 按需 raycast
```

长期最佳方案：

```text
map-to-frame tracking 框架保持不变，
但 raycast、motion prior、fine aligner 都可插拔替换。
```

一句话总结：

```text
不要让 LK 把系统带回纯帧间跟踪；
应该让 LK 成为当前 map-to-frame tracking 的高速运动先验。
```
