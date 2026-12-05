# Tracking V3 基于 FCGF 的重定位与子图回环复用方案

- 日期：2026-12-04
- 目标仓库：`D:\code\slam-refactor`
- 参考实现：`D:\code\slam-framework`
- 状态：三阶段代码已接入，保留默认路径；首次离线结果见第 7 节，自动复核结论见第 8 节

---

## 1. 背景与问题定位

1. **当前阻塞问题**：
   - Tracking V3 已为无源法向 `packed` 帧补齐了 `PointCloudSurfaceMap` 按需局部目标法向估计。原始 1535（480–865）回放共接收 173 帧，619 出现首个拒帧，659 是最后一个接收帧。
   - 从第 623 帧触发特征重定位时，`LegacyFeatureReLOCAdapter` 报 `stage=mapMesh status=-2 reason=legacy TSDF backend requires ordered image-layout positions`。该适配器不能用 `packed` 帧执行恢复，即使常规跟踪此后偶有接收。
2. **核心诉求**：
   - 参考原项目 `D:\code\slam-framework` 的 FCGF（Fully Convolutional Geometric Features）+ VLAD 方案，为 Tracking V3 提供不依赖有序图布局与源法向的重定位能力；
   - 评估并复用同一套 FCGF + VLAD 特征检索基础设施，服务后端 `SubmapRevisitVerifier` 的子图回环候选召回。

---

## 2. 可行性与基础条件核实

结合对原项目源码与本机环境的调研，已确认以下前提条件全部就绪：

1. **输入天然脱离源法向与有序图约束**：
   - `D:\code\slam-framework\src\Tracking\Fcgf\aidite_fcgf\api.h` 中的 `AiditeFcgfPointCloud` 仅接收交错排列的 `float32 XYZ`（`xyz` + `point_count`），完全不消费点云法向。
   - 原项目 `FcgfInput.h` 检查法向平方模长仅是为了兼容旧 `PointImage` 用零法向标记 raycast 无效点的约定；在 Tracking V3 中直接传入 `packed XYZ`，即可彻底绕开旧 TSDF/Mesh 有序布局限制。
2. **提供完整的 GPU 缓存、VLAD 检索与 FGR 粗配 API**：
   - `aidite_fcgf_cache_reference` / `aidite_fcgf_cache_query`：提取单帧/子图局部 FCGF 特征并驻留 GPU 缓存，避免重复推理；
   - `aidite_fcgf_compute_vlad`：在 GPU 上将局部特征聚合成紧凑 VLAD 全局描述子，用于候选帧/子图快速召回；
   - `aidite_fcgf_register_cached_pair`：直接对两个 GPU 缓存执行互近邻匹配与 FGR 粗配准，输出 `source_to_target[16]`、`correspondence_count` 与 `geometric_residual`。
3. **坐标单位一致**：
   - 核实 `D:\code\slam-framework\src\Tracking\Fcgf\api.cpp` 及原项目配置参数，FCGF 直接运行在**毫米（mm）**尺度下（如 `voxel_size = 0.05`、`geometric_inlier_distance = 0.5`），与 Tracking V3 坐标系一致。
4. **本机模型与运行时完备**：
   - `D:\code\ThirdPartyLibraries\tensorrt_fcgf_1103` 已包含 `aidite_fcgf.lib`、`aidite_fcgf.dll`、`aidite_fcgf_plugin.dll`、`spconv.dll`、`nvinfer_11.dll`、`fcgf_vlad_codebook.bin` 及匹配本机 GPU（`sm120`）的 `model_fcgf_sm120.engine`。

---

## 3. 总体架构：复用索引实现，分别管理前端与后端数据

将 FCGF 封装为“共享底层特征引擎 + 索引库”，上层按职责拆分为两条独立路径，避免耦合：

```mermaid
flowchart TD
    subgraph Shared["共享层：TrackingV3 FCGF 特征引擎与索引"]
        E["FcgfFeatureEngine\n封装 aidite_fcgf C API 与 GPU 采样/体素化/FGR\n直接消费 packed XYZ（无源法向）"]
        I["FcgfDescriptorIndex\nGPU 特征缓存 + CPU VLAD 向量库\n支持容量淘汰与多样性过滤"]
        E --> I
    end

    subgraph RelocPath["路径 A：前端失跟重定位（FcgfReLOCAdapter）"]
        R1["已提交关键帧（packed XYZ）\n按位姿变化阈值稀疏入库"] --> I
        R2["失跟帧（packed XYZ）\ncacheQuery + computeVlad"] --> I
        I --> R3["VLAD Top-K + 多样性去重\nregisterCachedPair 产出粗配初值"]
        R3 --> R4["V3 无源法向点到面精配\n+ SurfacePoseValidator + 连续帧确认"]
        R4 --> R5["仅恢复前端跟踪位姿\n（不直接生成回环因子）"]
    end

    subgraph LoopPath["路径 B：后端子图回环召回（FcgfRevisitProposer）"]
        L1["封存子图（仅偶帧 fitPoints）\ncacheReference + computeVlad"] --> I
        I --> L2["排除近邻时间窗后 VLAD Top-K\nregisterCachedPair 产出无位姿依赖 seed"]
        L2 --> L3["构造 RevisitGeometryProposal\n送入 SubmapRevisitVerifier"]
        L3 --> L4["双向点到面精配 + 共视奇帧留出验边\n+ 6-DoF 满秩 + departed_and_returned"]
        L4 --> L5["admittedFactor 触发 GTSAM / iSAM2"]
    end
```

---

## 4. 两条路径的详细设计

### 4.1 共享层：`FcgfFeatureEngine` 与 `FcgfDescriptorIndex`

- **底层源码复用边界**：
  - 复用 `D:\code\slam-framework\src\Tracking\Fcgf\` 下的核心实现（`api.cpp`、`FGR.cpp`、`gpu_feature_matching.cu`、`GpuPointSampler.cu`、`GpuVoxelizer.cu` 及对应头文件）；
  - 去掉上层对 `PointImage` 的依赖，提供直接接收 `packed XYZ` 点数组的 V3 C++ 封装。
- **索引管理**：
  - 每条索引记录包含：唯一标识（`frameId` 或 `submapId`）、参考位姿、CPU 侧归一化 VLAD 描述子、GPU 侧 `FcgfFeatureCache` 句柄；
  - 检索时先在 CPU 计算 VLAD 内积排序，再做多样性抑制，最后仅对 Top-K 候选调用 GPU `registerCachedPair`。

### 4.2 路径 A：前端重定位（`FcgfReLOCAdapter`）

实现 `src/TrackingV3/Recovery/ReLOCAdapter.h` 接口，冻结 `LegacyFeatureReLOCAdapter` 内部逻辑不改动：

1. **参考帧稀疏入库**：
   - 参考原项目 `TeethSlam::reserve_fcgf_tracking_reference_cache` / `cache_fcgf_tracking_reference` 策略，仅在已提交帧相对最近入库参考帧的平移或旋转超过阈值（原项目参考配置：平移 `1.0 mm`、旋转 `3.0°`）时入库，并设置 FIFO 最大条目上限（如 `1000~3000`）。
   - 不对正常跟踪帧每帧推理，入库尽量异步化，避免阻塞前端 25 Hz 跟踪主链。
2. **失跟查询与候选粗配**：
   - 对当前失跟帧 `packed XYZ` 调用 `cacheQuery` + `computeVlad`；
   - 按 VLAD 相似度降序筛选，应用原项目的空间/帧间隔多样性抑制（参考配置：`minFrameGap=5`、`minTranslation=2.0 mm`、`minRotationDeg=5.0°`、`maxCandidates=5`）；
   - 对 Top-K 候选调用 `registerCachedPair`，过滤不满足最小几何内点数（参考配置：`minCorrespondenceCount=30`）的候选，按 `geometricScore = overlapRatio / (1 + residual / geometricInlierDistance)` 排序。
3. **精配与安全准入**：
   - 将最佳粗配位姿送入 V3 无源法向点到面精配（利用 `PointCloudSurfaceMap` 按需局部目标法向）及 `SurfacePoseValidator`；
   - **安全约束**：重定位结果仅用于恢复当前跟踪位姿，**绝不直接作为回环边写入后端优化图**；建议配合连续帧一致性确认再退出 `Lost` 状态。

### 4.3 路径 B：后端子图回环召回（`FcgfRevisitProposer`）

直接对接 `src/TrackingV3/Optimization/SubmapRevisitVerifier.h` 中已提供的 `evaluateRevisitProposals` 接口：

1. **严格数据隔离**：
   - 子图封存后，**仅使用偶帧 `fitObservations` / `fitPoints`** 构建子图局部点云并提取 FCGF 缓存与 VLAD。
   - **严禁触碰奇帧留出观测**，确保后端验边独立性不被破坏。
2. **时间窗隔离与召回**：
   - 检索时必须过滤当前子图近邻时间窗口内的历史子图，只检索跨越足够时间/子图间隔的历史目标；
   - 经 VLAD Top-K 召回与 `registerCachedPair` 粗配后，将通过基础内点数门槛的候选封装为 `RevisitGeometryProposal`（提供 `anchorSourceId`、`currentSourceId` 与无位姿依赖的粗配初值 `anchorFrameFromCurrentFrame`）。
3. **独立验边与优化触发**：
   - 送入 `SubmapRevisitVerifier::evaluateRevisitProposals` 执行既有完整流水线：双向点到面精配 → 共视脚印区奇帧留出双通道验边 → 6-DoF 满秩检查 → `departed_and_returned` 离开返回时序判定；
   - 仅当 `admittedFactor == true` 时才触发 GTSAM LM / iSAM2 优化。

### 4.4 两条路径核心差异对照

| 维度 | 路径 A：前端重定位 (`FcgfReLOCAdapter`) | 路径 B：后端子图回环 (`FcgfRevisitProposer`) |
| :--- | :--- | :--- |
| **入库粒度** | 已提交关键帧 `packed XYZ`（稀疏入库） | 封存子图 `RevisitSubmap`（仅偶帧 `fitPoints`） |
| **时间过滤** | 允许召回刚失跟前的邻近帧 | 必须剔除滑动窗口近邻子图，防止连续跟踪段误判 |
| **初值用途** | 送入 V3 点到面精配 + 位姿校验 | 封装为 `RevisitGeometryProposal` 送入 `evaluateRevisitProposals` |
| **图优化权限** | 无权限，仅恢复跟踪位姿 | 必须通过奇帧留出验边与时序判定后才产出 `admittedFactor` |

---

## 5. 关键工程边界与风险防线

1. **红线：FCGF 只做“召回 + 粗配初值”，绝不替代几何验边**
   - 口扫中相邻磨牙、前磨牙或对称牙位具有高度相似的局部几何结构，VLAD 与 FGR 均可能产生局部高分误匹配。
   - 因此回环路径必须保留奇帧留出验边、6-DoF 满秩与 `departed_and_returned` 时序判定；重定位路径必须过 V3 精配与质量门控，宁可拒绝也不接受错牙位瞬移。
2. **构建解耦与纯几何回退**
   - CMake 增加可选开关（如 `SLAM_ENABLE_FCGF`），自动探测 `AIDITE_FCGF_ROOT`（兼容 `tensorrt_fcgf_1103` 与 `tensorrt_fcgf` 目录）。
   - 在未启用 FCGF 或缺少 `.engine`/码本的环境中，回环检测自动回退到已实现的纯 CPU `intrinsic_xyz_relief` 召回，不影响现有 `TrackingV3ContractTest` 与构建链路。
3. **配置与兼容性约束**
   - 按仓库规范，新增参数（如 `relocalizationMode`、引擎/码本路径、体素大小、最小内点数等）统一通过 `algPara.json` 配置，不新增产品环境变量。
   - 不修改冻结的 legacy `ReLOC` 内部实现；通过 `ReLOCAdapter` 多态切换或配置路由接入。
4. **GPU 资源与线程安全**
   - 同一 `aidite_fcgf` 句柄内部串行执行 TensorRT 推理与匹配。前后端若共用索引或引擎，需做好互斥或队列调度，避免后端子图推理抢占前端失跟重定位窗口。

---

## 6. 分阶段落地与验证计划

1. **阶段 1：共享 FCGF 引擎接入与离线契约验证**
   - 完成 `SLAM_ENABLE_FCGF` 构建配置及底层文件接入，封装无源法向 `packed XYZ` 接口；
   - 编写最小离线契约测试：验证本机 `sm120` 引擎加载、`cacheReference` → `computeVlad` → `registerCachedPair` 端到端精度与耗时。
2. **阶段 2：前端 `FcgfReLOCAdapter` 接入与失跟恢复验证**
   - 实现 `FcgfReLOCAdapter` 并接入 `TrackingV3ComponentGraph` / `ReLOCRecoveryWorkflow`；
   - **验收标准**：在无源法向 `1535 (480..865)` 上验证首次触发特征重定位（`frameId=623`）后能恢复跟踪，并独立核对恢复处牙位。区分首次拒帧、触发重定位、提交恢复位姿三个时点。
3. **阶段 3：后端 `FcgfRevisitProposer` 接入与闭环对比验证**
   - 将 FCGF 子图召回接入 `SubmapRevisitVerifier` / `--revisit-submaps` 流程；
   - **验收标准**：
     - 4 组负例对照（`1535-diff-tooth`、`260901-no-return`、`1535-continuous`、`1535-short-sway`）保持 **0 误触发**；
     - 在 `1535 (470..980)` 与 `1535 Full (0..2032)` 上对比 `intrinsic_xyz_relief` 与 FCGF 的候选覆盖、耗时及精配/重融合精度；若没有穷尽的真值回环，以基线已准入边为对照。

## 7. 实施与验证记录

构建时使用 `-DSLAM_ENABLE_FCGF=ON`（默认关闭，依赖 CUDA）。默认从第三方目录探测 `tensorrt_fcgf_1103` 或 `tensorrt_fcgf`，可通过 CMake 的 `AIDITE_FCGF_ROOT` 指定。SDK 只提供推理；注册、缓存和 VLAD 源码取自 `slam-framework@478bddd`。`TrackingV3FcgfContract.exe` 在 SM120 上将正确参考排第一，1806 个内点，已知变换平移误差 **0.0012 mm**、旋转误差 **0.00037 rad**。全组 Tracking V3 契约通过。关闭 FCGF 和 CUDA 时，其占位目标也能编译。

前端仅在 `algPara.json` 的 `trackingV3.reloc.mode` 设为 `fcgf` 时启用。首次通过校验的位姿只暂存；下一帧用相邻两帧的 XYZ 量出短步运动，再从该预测位姿和本帧独立粗配两路验证同一位置，才可提交恢复位姿。短步验证只创建私有点云，不写入地图。重定位不会直接生成后端回环因子。支持在 `reloc` 中设置 `modelDirectory`、`codebookPath`、`voxelSizeMm`、`geometricInlierDistanceMm`、`minCorrespondences`、`capacity` 和 `maxCandidates`。

1535 无源法向 `packed XYZ` 的 480–865 首轮全窗回放接收并提交 **288/386** 帧；同输入的原重定位基线接收 **173/386** 帧。两者首个拒帧都是 619。FCGF 在 623 暂存候选，624 确认位姿，随后连续接收至 694；中间再次失跟，在 698、721、743 提交过恢复位姿。最后接收帧从基线的 **659** 延伸至 **809**，810–865 未再接收。480–635 定点回放接收 **152/156** 帧，同样在 624 恢复。后续两次完整复跑未复现 288 帧，见第 8 节。

独立核对先在原始纹理上找同点，再用原始 XYZ 的刚体一致性筛选，最后用回放位姿计算同点距离。长短回放在 624 的位姿近乎一致；下一帧位姿平移相差 **0.206 mm**，下表使用长回放位姿。表中的配准残差来自恢复流程，P95 来自独立纹理同点，两者含义不同。

| 确认帧 | 恢复重叠率 / 残差 | 长回放独立核对：参考帧、同点数、距离 P95 |
| --- | --- | --- |
| 624 | 84.8% / 0.081 mm | 618：26 点、0.229 mm；620：33 点、0.234 mm。支持初次恢复没有跳到错牙位。 |
| 698 | 84.6% / 0.044 mm | 690：59 点、0.222 mm；694：42 点、0.541 mm。 |
| 721 | 64.3% / 0.308 mm | 642：40 点、0.241 mm；703：10 点、1.053 mm。部分参考重合较好，近邻证据偏弱且误差较大。 |
| 743 | 79.3% / 0.267 mm | 726：35 点、0.329 mm；727：22 点、0.526 mm；下一帧 744：63 点、0.238 mm。 |

本机证据：[长窗回放](../dist/fcgf-validation/front-480-865-r4.json)、[独立纹理核对](../dist/fcgf-validation/front-full-texture-qa.json)。核对只覆盖能建立同点的局部区域；尚未验证全程位姿精度、25 Hz 实时性能或设备扫描表现。

回环对照：`SlamSample --revisit-submaps <冻结清单> <新报告> --fcgf [algPara.json]`。可选配置读 `trackingV3.revisitFcgf`。不加 `--fcgf` 运行现有基线（跟踪预估及纯 XYZ 召回）。模型不可用时新入口回退到基线；已用缺模型目录复测。候选只从偶帧拟合数据产生，奇帧、可观性和时序准入由原验证器负责。

| 冻结输入 | 基线准入 | FCGF 准入 | FCGF 几何通过 / 粗配提案 |
| --- | ---: | ---: | ---: |
| 1535 相似异牙 | 0 | 0 | 1 / 5 |
| 260901 无返回 | 0 | 0 | 0 / 2 |
| 1535 持续可见 | 0 | 0 | 12 / 45 |
| 1535 短摆动 | 0 | 0 | 3 / 6 |
| 1535 470–980 | 1 | 0 | 42 / 131 |
| 1535 0–2032 | 65 | 6 | 135 / 414 |

470–980 的同窗基线因子（源 486–493 ↔ 933–940）没进 FCGF 的 VLAD 前四。0–2032 的 65 个基线因子中，7 个进 VLAD 前四，5 个最终也获准入；FCGF 另得 1 个不同因子。这个统计是对基线已准入边的覆盖，没有穷尽的真值回环可用作召回率分母。双方均准入的 5 个因子，共视区奇帧双向匹配距离 P95 的最大差为 **0.00084 mm**；这不是设备绝对精度。

本机计时不含读取和封存输入。470–980 基线验边约 **40.1 s**，FCGF 召回和粗配 **1.6 s**、验边 **16.9 s**；0–2032 分别为 **231.5 s**，以及 **3.9 s + 67.5 s**。两路验边候选数量不同，离线任务存在并行负载，耗时仅供量级对照。

完整段的 6 个 FCGF 因子已触发 GTSAM LM 和 iSAM2；470–980 无准入因子，两种求解均未启动。两路 TSDF 重融合均卡在读入校验：完整段冻结清单引用的 `dist/go-compare-1535-third-visit-full/frozen/observations.bin` 不在本机，预期大小为 8,862,956,800 字节，SHA256 为 `edc4522e1f1558f3c0f78ecbc9dd0b4026c5f6171654bdef5345cf5303325844`。补回与清单一致的原始文件后才能完成网格对照。当前数据支持保留 FCGF 作为离线回环对照入口；现有默认回环继续使用基线。

## 8. 自动复核：首轮恢复可重复，全段收益未复现

使用同一 Release 程序和同一份 1535 无源法向 480–865 清单。比较脚本确认逐帧几何指纹一致，两份配置仅实验组增加 `trackingV3.reloc.mode=fcgf`。首轮实验与独立的回环基线任务有重叠；隔离复跑期间没有其他样例回放。两轮均复现第 623 帧提出候选、第 624 帧确认，重叠率 84.8%、残差 0.081 mm；独立纹理同点对 618、620 的 P95 分别为 0.229、0.234 mm。

| 复核组 | 接收 / 提交输入帧 | 最后接收帧 | FCGF 确认帧 |
| --- | ---: | ---: | --- |
| 基线 | 173/386 | 659 | — |
| FCGF 开，第一轮 | 168/386 | 657 | 624 |
| FCGF 开，隔离复跑 | 174/386 | 657 | 624 |

两次复跑都未在 721 提交位姿。另对先前 288 帧结果做了不按估计位姿预筛的原始纹理搜索：第 721 帧对 630–644 有 13 个参考帧各至少 20 个可靠同点，P95 为 0.241–0.490 mm；对 680–692 有 12 个参考帧满足同点数，P95 为 0.510–0.827 mm。该次恢复有共视牙面支持，跨参考区间的一致性仍弱。首轮复跑与先前结果的 624、625 位姿接近，从 626 的常规跟踪开始就可量到差别；当前证据还没定位分歧来源。

810–865 的 56 帧全部读入。两次 FCGF 复跑各有 **31 帧未产出粗配初值**。其余帧分别为：地图支持不足 **11 / 22**，点到面精配未产出结果 **1 / 0**，位姿校验拒绝 **11 / 1**，无适配器日志 **2 / 2**。现有信息日志无法继续把无粗配初值分成召回、特征匹配和粗配拒绝。下一轮优先固定并记录入库关键帧、召回和粗配结果，同时追踪 626 前后的常规跟踪差异，再评估全段收益。

回环复跑保持四组负例 **0 准入**，470–980 为 **基线 1、FCGF 0**，0–2032 为 **基线 65、FCGF 6**，交集仍为 5 条；完整段两路均触发 LM 和 iSAM2。470–980 的基线边 `486–493 ↔ 933–940` 仍在 FCGF 召回前四之外；额外的原始纹理核对仅得 4 个通过刚体筛选的同点，无法独立标为牙位真值。

两路完整段重融合重新运行，均因缺少原 `observations.bin` 退出。另一个归档中的 470–980 观测已验明 SHA256，与短窗清单一致；该窗 FCGF 没有准入边，没有 FCGF 校正后网格可对照。设备与 25 FPS 验收未执行。当前推荐保持默认配置。

本机产物：[输入身份](../dist/fcgf-validation/auto-verify/front-inputs-sha256.json)、[前端 A/B](../dist/fcgf-validation/auto-verify/front-summary.json)、[隔离复跑](../dist/fcgf-validation/auto-verify/front-summary-repeat.json)、[721 独立纹理核对](../dist/fcgf-validation/auto-verify/front-summary-previous.json)、[回环复跑](../dist/fcgf-validation/auto-verify/revisit-summary.json)。
