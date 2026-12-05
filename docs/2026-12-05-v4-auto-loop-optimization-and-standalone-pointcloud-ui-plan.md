# 扫描中自动多维全局优化、波浪点亮动效与独立点云原生 UI 落地方案

> **文档状态**：设计方案（可直接用于 Phase 1–3 工程立项与分阶段编码）<br>
> **日期**：2026-12-05<br>
> **关联前置文档**：<br>
> - [2026-11-21-realtime-loop-closure-options.md](./2026-11-21-realtime-loop-closure-options.md)（局部子图 + 后台约束 + 版本化换版总体路线）<br>
> - [2026-12-04-fcgf-reloc-and-loop-closure-plan.md](./2026-12-04-fcgf-reloc-and-loop-closure-plan.md)（共享 FCGF 特征引擎与前端重定位 / 后端回环双路径设计）<br>
> **对应代码基线**：`Tracking V3` + `BatchEndLoopClosure`（V4 验证版，2026-12-05 实扫验证通过）

---

## 0. 背景与核心问题

在 2026-12-05 的全圆周牙弓实扫验证（`output2612041956_circle/Upper`，实扫入口 `DentalScanSystem.exe`，534 帧跟踪接收）中，基于 `BatchEndLoopClosure` 的批末闭环方案已证实算法完全有效：
- **回环检测与验边**：自动召回并经奇帧留出独立验边准入 **25 条子图回环边**（最大跨度 544 帧）；
- **位姿图收敛**：SE(3) 稀疏 Levenberg-Marquardt 仅耗时 **0.110 s**，最大表面错位从 **8.252 mm 降至 0.016 mm**，最大旋转误差从 **7.45° 降至 0.20°**；
- **肉眼效果**：停扫优化并重融后，首尾原本明显的双层错位与分层完全合拢消失。

但实测同时暴露出三个影响产品体验与演进效率的核心痛点：
1. **触发时机滞后**：扫描过程中累计误差已肉眼可见，但目前仅在用户手动点击“停止 / 暂停”时才触发 `batchEnd` 优化，扫描中途无法自动消解误差；
2. **触发维度单一**：除首尾大回环外，重定位恢复断口、长程扫描漂移、局部反复扫补、扫描停顿空档等场景尚无统一的自动优化调度机制；
3. **重度受限于 DSSI + TSDF 重融的展示链路**：
   - DSSI 强绑定传统 TSDF 体素融合与 Marching Cubes（MC）网格重算，一次 530 帧全量重融耗时 **10.21 s**，无法实现扫描中实时可见的无缝拉合；
   - 现有 UI 无法直观展示“哪些帧参与了本次优化、误差如何从回环点向整条牙弓传导消解”，缺少令用户直观感知算法实力的视觉反馈（例如：**触发优化时参与帧依次点亮并实时合拢**）。

本文档针对上述三点，提出一套**后端自动多维触发 + 帧级优化事件协议 + 脱离 DSSI 的独立点云原生 UI** 的完整可落地方案。

---

## 1. 现状性能解剖与实时化可行性论证

先用 2026-12-05 实扫日志（`261205-153015.log`，RTX 5060 Laptop，534 帧）的真实耗时拆解当前瓶颈：

| 阶段 | 当前 `batchEnd` 一次性耗时 | 瓶颈本质 | 在线增量 + 点云直渲改造后耗时 |
|---|---:|---|---:|
| 1. 子图封存（85 子图 / 64 可验） | **3.340 s** | 停扫时一次性重建全部 85 个子图的体素重心 | **~0 ms**（扫描中每满 8 帧异步封存 1 个子图，均摊 ~40 ms/次） |
| 2. FCGF 召回 + 奇帧留出验边 | **9.203 s** | 停扫时一次性遍历全部 64 个可验子图（均摊 ~144 ms/子图） | **~150–220 ms**（每封存 1 个新子图即在后台低优先级单子图检索验边） |
| 3. SE(3) 稀疏 LM 求解 | **0.110 s** | 534 节点 + 25 条子图回环边全局稀疏求解 | **~80–150 ms**（纯 CPU Eigen 稀疏求解即可直接在线实时触发） |
| 4. 模型重融 / 画面刷新 | **10.206 s**（TSDF 重融 + MC） | 八叉树 TSDF 全量重投影与 MC 网格重建 | **< 1 ms**（点云原生 UI 仅需向 GPU 更新 534 个 4×4 位姿矩阵，总计 ~34 KB） |
| **端到端触发到画面开始合拢** | **22.86 s**（停扫阻塞等待） | 全批串行 + TSDF 重融主导 | **< 300 ms**（后台全异步，前端 25 Hz 零阻塞，UI 60 FPS 动画合拢） |

> **关键结论**：
> 1. 现役 SE(3) 稀疏 LM 求解器本身只需 **~110 ms**，**短期无需引入 iSAM2 等重型增量图优化第三方库**，只要把“子图封存”与“单子图 FCGF 验边”改为扫描中流式后台增量执行，就能立即支撑实时自动回环优化。
> 2. 脱离 TSDF/MC 强依赖、在自研点云原生 UI 中以**每帧相机系点云常驻显存 + 世界位姿矩阵 SSBO 动态驱动**的方式渲染，可将“优化结果上屏”从 10 秒级压缩到 **亚毫秒级**，同时天然解锁“波浪顺序点亮 + 平滑合拢”的震撼视觉效果。

---

## 2. 自动触发与多维全局优化触发机制设计

### 2.1 总体异步流式架构

为了严守“**前端 25 Hz 跟踪零阻塞、局部坐标系不瞬跳**”红线，将原先一次性执行的 `BatchEndLoopClosure` 拆解为四条解耦流水线，并复用仓库已有的 `OptimizationScheduler` 接口边界（`OptimizationRequestKind::Continuous` 与 `BatchEnd`）：

```mermaid
flowchart LR
    subgraph Frontend["前端实时跟踪线程 (25 Hz, 零阻塞)"]
        F1["输入帧 InputFrameMat"] --> F2["跟踪与 ICP 局部对齐"]
        F2 --> F3["提交 AcceptedFrameRecord\n(带 commitOrdinal / sessionEpoch)"]
    end

    subgraph SubmapWorker["后台子图封存与增量回环检测线程 (低优先级)"]
        S1["增量封存器\n(每满 8 帧封存 1 个 Submap\n偶帧拟合 / 奇帧留出)"]
        S2["单子图 FCGF 特征提取\n(与前端 Lost 重定位互斥让路)"]
        S3["FcgfRevisitProposer\n+ 几何近邻补充召回"]
        S4["SubmapRevisitVerifier\n(双通道留出 P95 + 6-DoF 满秩\n+ departed_and_returned)"]
        S1 --> S2 --> S3 --> S4
    end

    subgraph TriggerHub["多维触发仲裁器 (OptimizationScheduler 扩展)"]
        T1["6 类触发器评估"]
        T2["冷却 / 聚合防抖门控\n(Cooldown & Coalesce)"]
        T1 --> T2
    end

    subgraph SolverWorker["后台 SE(3) 优化与版本发布线程"]
        O1["冻结快照游标 C\n(Snapshot CommitOrdinal)"]
        O2["稀疏 SE(3) LM 求解\n(~100 ms, 质心解耦杠杆臂)"]
        O3["安全门控校验\n(闭环误差收敛 + 无畸变跳变)"]
        O4["原子换版发布\n(globalVersion++\nC 之后新帧按增量对齐)"]
        O1 --> O2 --> O3 --> O4
    end

    subgraph UI["点云原生 UI / DSSI 桥接"]
        U1["接收 OptimizationVisualEvent\n(含波次序号 waveRank)"]
        U2["60 FPS 波浪顺序点亮\n+ 位姿平滑插值合拢"]
        U3["停扫 / 导出时按需触发\n最终高精度 TSDF 重融"]
        U1 --> U2
    end

    F3 -->|"增量推入"| S1
    F3 -->|"帧接受 / 风险 / 恢复事件"| T1
    S4 -->|"新准入回环边 EdgeFact"| T1
    T2 -->|"派发 Continuous / BatchEnd 请求"| O1
    O4 -->|"推送位姿表 + 动效事件"| U1
    O4 -.->|"同步最终位姿供暂停/停扫导出"| U3
```

### 2.2 六类分层触发机制矩阵（Trigger Matrix）

除用户直觉指出的“检测到回环自动触发”外，结合口扫临床轨迹特性，设计**六类互补触发器**，覆盖从“大回环闭环”到“断口拼接、漂移预警、停顿精化、终态兜底”的全生命周期：

| 编号 | 触发器名称 | 触发条件（可由 `algPara.json` 配置） | 优先级 | 核心价值与适用场景 |
|---|---|---|---|---|
| **T1** | **实时回环自动触发**<br>(`LoopClosureAuto`) | 后台单子图验边新产出 `≥ 1` 条通过全部红线（双通道留出 P95 + 6-DoF 满秩 + `departed_and_returned`）的子图回环边；且满足以下之一：<br>① 首尾回环跨度 `frameGap ≥ minLoopFrameGap`（默认 40 帧）且当前表面错位 `preSurfaceErr ≥ 0.6 mm`；<br>② 形成新的大跨度连通回环或累计新准入边数达到 `minNewEdgesToTrigger`（默认 2 条） | **高（核心）** | 只要扫回到已扫区域并确认回环，**1 秒内自动拉合分层**，无需等待用户停扫 |
| **T2** | **重定位恢复断口锚定**<br>(`PostRelocStitch`) | 前端经历 `Lost` 后经 `FcgfReLOCAdapter` 连续两帧确认恢复，并稳定连续跟踪满 `N = 8` 帧（形成完整恢复后子图） | **高** | 重定位虽然接回了主图，但恢复点往往存在 0.5–2 mm 局部阶跃；自动触发一次跨断口验边与局域/全局精化，无缝抹平接缝 |
| **T3** | **累计路径 / 漂移预算触发**<br>(`DriftBudgetProbe`) | 自上次成功优化后，新增有效帧数 `≥ 80` 或累计轨迹长度 `≥ 80 mm` 或累计偏航/俯仰角 `≥ 90°` | **中** | 不强行无边盲解，而是**主动提升后台回环检索力度**（扩大 FCGF Top-K、放宽空间近邻半径），一旦命中已有重叠区域立即转 T1 触发优化，防止长程扫描（如全牙弓颊侧→咬合面→舌侧）持续积攒误差 |
| **T4** | **扫描停顿机会窗口触发**<br>(`IdleOpportunistic`) | 扫描头低速悬停或短暂停顿（连续 `15` 帧帧间质心位移 `< 0.3 mm` 且旋转 `< 0.5°`），且存在尚未消化的新准入边或待精化子图 | **低** | 医生换手、观察屏幕或微调口镜的 0.5–1 s 空档，正是算力最充裕且视觉最稳定的窗口；自动消化积累的微弱重叠边，体验零打扰 |
| **T5** | **防抖冷却与边聚合门控**<br>(`CooldownAndCoalesce`) | 并非独立发起器，而是对 T1–T4 的统一节流阀：<br>- **聚合等待窗**：首条新回环边命中后等待 `coalesceWindowMs = 350 ms`（收集同一重叠段连续 2–3 个子图的回环边，一次性联合求解，防止反复拉扯）；<br>- **最小冷却间隔**：两次在线优化之间间隔 `cooldownMs = 1800 ms`（除非新回环最大错位 `≥ 3.0 mm` 触发紧急抢占）；<br>- **单飞约束**：同一时刻后台最多运行 1 个求解任务，新请求自动合并为 pending | **控制门控** | 解决扫描头在回环重叠区连续走过 20 帧产生 20 条边时反复触发、画面频繁闪烁的问题 |
| **T6** | **停扫 / 切颌终态兜底**<br>(`BatchEndFinalization`) | 用户点击 `Pause()` / `Finish()`，或切换上下颌/咬合页，且距上次在线优化仍有未优化新帧或残余可验子图 | **终态必达** | 保留并复用当前已验证的 `BatchEndLoopClosure` 全量终检，确保导出 `Upper.ply` / `Lower.ply` 前 100% 闭环并按需执行高精度 TSDF 重融 |

### 2.3 FCGF GPU 资源互斥与前端优先策略

当前 `aidite_fcgf`（TensorRT）引擎在同一 GPU 上下文中串行执行推理。在线架构必须明确**前端重定位绝对优先**：
- **正常跟踪状态（`Tracking`）**：前端每关键帧入库特征或后台子图提取共享一个轻量 `FcgfJobQueue`；单子图体素点数仅 ~2,000–3,000 点，单次推理耗时约 15–25 ms。
- **失跟重定位状态（`Lost`）**：一旦前端进入 `Lost`，立即置位原子标志 `frontendRelocActive = true`：
  - 后台子图检索线程主动挂起等待，不抢占 FCGF TensorRT 锁；
  - 待前端恢复 `Tracking` 稳定 3 帧后，后台自动恢复子图检索。

### 2.4 并发安全、代际（Epoch）与前端零跳变协议

严格沿用 [2026-11-21-realtime-loop-closure-options.md](./2026-11-21-realtime-loop-closure-options.md) 的版本化换版契约：
1. **快照隔离**：后台求解启动时锁定当前已提交帧游标 `C = lastCommitOrdinal` 与会话代际 `E = sessionEpoch`，仅拷贝 `0..C` 的轻量位姿与已准入回环边（不含点云原始图像，拷贝 < 0.2 ms）。
2. **前端不阻塞**：在后台求解这 ~100 ms 期间，前端继续在旧局部坐标系 `V_old` 下接受第 `C+1, C+2, ...` 帧。
3. **原子换版与尾帧对齐**：
   - 若求解完成时 `sessionEpoch != E`（例如用户中途清场重扫），直接丢弃过期结果；
   - 若通过安全门控（所有准入边最大表面误差严格下降且 `postMaxSurfaceErr ≤ 0.5 mm`、旋转误差可控、无异常单帧跳变），生成新版本号 `globalVersion = V_new`；
   - 对游标之后的新提交帧 `k > C`，用锚点帧 `C` 的修正刚体变换 $\Delta T_C = T_C^{\text{new}} (T_C^{\text{old}})^{-1}$ 做平滑左乘传递：
     $$T_k^{\text{new}} = \Delta T_C \cdot T_k^{\text{old}}$$
     同时更新前端局部参考坐标锚点，确保第 `C+n+1` 帧无感衔接新坐标系，不诱发前端失跟。
4. **回滚兜底**：若任意安全门控未通过，保留 `V_old` 不变，记录结构化拒绝原因日志，绝不污染当前扫描状态。

### 2.5 `algPara.json` 配置扩展草案

遵循仓库规范，所有参数统一收敛在 `SlamSample/algPara.json` 的 `trackingV3.globalOptimization` 节点，不引入新的产品环境变量：

```json
"trackingV3": {
  "globalOptimization": {
    "mode": "onlineAutoWithBatchEnd",
    "framesPerSubmap": 8,
    "submapVoxelMm": 0.45,
    "online": {
      "enableLoopClosureTrigger": true,
      "enablePostRelocTrigger": true,
      "enableDriftBudgetTrigger": true,
      "enableIdleOpportunisticTrigger": true,
      "minLoopFrameGap": 40,
      "minPreSurfaceErrorMm": 0.6,
      "minNewEdgesToTrigger": 2,
      "urgentSurfaceErrorMm": 3.0,
      "coalesceWindowMs": 350,
      "cooldownMs": 1800,
      "postRelocStableFrames": 8,
      "driftBudgetFrames": 80,
      "driftBudgetPathMm": 80.0,
      "idleConsecutiveFrames": 15,
      "idleMaxStepTranslationMm": 0.3,
      "idleMaxStepRotationDeg": 0.5
    },
    "batchEnd": {
      "enableFinalSolve": true,
      "enableFinalTsdfRefusion": true
    },
    "visualization": {
      "enableOptimizationEvents": true,
      "defaultWaveOrder": "topologicalBfs",
      "waveDurationMs": 1100
    }
  }
}
```

> 兼容说明：`mode` 支持 `off`、`batchEnd`（当前已验证的停扫优化模式）、`onlineAuto`（仅在线点云优化，不强制停扫 TSDF 重融）、`onlineAutoWithBatchEnd`（推荐默认：扫描中自动优化 + 停扫终态兜底）。

---

## 3. 优化过程“波浪式顺序点亮”震撼可视化设计

用户提出了一个非常有产品感染力的交互构想：
> “当触发优化的时候，参与优化的帧应该在 UI 上直接点亮一次（甚至可以按照序号依次点亮让用户感受到算法震撼）。”

将这一构想工程化为**数据驱动、GPU 全速渲染、后端零阻塞**的视效子系统。

### 3.1 视觉叙事三幕剧（总时长 1.0–1.4 s，60 FPS 丝滑播放）

让用户肉眼直观“看见算法在工作”，而非黑盒卡顿后画面突变：

```mermaid
sequenceDiagram
    participant SLAM as TrackingV3 后端
    participant UI as UI 渲染线程 (60 FPS)
    participant GPU as OpenGL 顶点/片元着色器

    SLAM->>UI: 推送 OptimizationVisualEvent\n(triggerReason, loopEdges, frameUpdates[frameId, oldPose, newPose, waveRank])
    Note over UI,GPU: 阶段 1：回环锁定 (0 ~ 200 ms)
    UI->>GPU: 高亮回环锚点对帧 + 绘制 3D 弧形连接光束 (Loop Arc)
    Note over UI,GPU: 阶段 2：波浪顺序点亮 + 实时吸合归位 (200 ~ 1150 ms)
    loop 每帧动画 tick (16.6 ms)
        UI->>UI: 计算波前进度 p(t) ∈ [0, 1]\n按 waveRank / frameId 计算每帧激活系数 alpha_i 与发光强度 glow_i
        UI->>UI: 对每帧位姿执行 SE(3) 插值\npose_i(t) = SlerpLerp(oldPose_i, newPose_i, smoothstep(alpha_i))
        UI->>GPU: glBufferSubData 更新 SSBO (~48 KB, < 0.05 ms)
        GPU->>GPU: 顶点实时变换到 pose_i(t)\n片元叠加青蓝/暖金边缘发光带
    end
    Note over UI,GPU: 阶段 3：余辉衰减与闭环反馈 (1150 ~ 1400 ms)
    UI->>GPU: 发光强度指数衰减回真实牙面色彩，显示闭环 HUD 角标\n("自动闭环完成 · 25 约束 · 错位 8.25 mm → 0.02 mm")
```

### 3.2 两种“依次点亮”排序模式（支持 UI 一键切换）

每帧在优化事件中携带两个序号，客户端可自由选择或作为设置项切换：
1. **模式 A：按帧序号顺序扫过（`frameOrder`）**
   - 严格按 `commitOrdinal`（或 `frameId`）从首帧 `0` 依次点亮到最新帧 `N`（或反向从当前扫描头位置回溯至首帧）。
   - **视觉特点**：像一条扫描光带沿着医生的完整扫描轨迹重新走过一遍，每扫过一帧，该帧瞬间点亮并“咔哒”吸合到优化后的精准位姿，特别符合用户对“轨迹重整”的直觉。
2. **模式 B：按位姿图拓扑波次双向扩散（`topologicalBfs`，推荐默认）**
   - 以刚刚触发本次优化的**回环闭合点**（`anchorFrameId` 与 `currentFrameId`）为波源，沿位姿图做 BFS 计算每一帧的归一化拓扑距离 `waveRank ∈ [0.0, 1.0]`。
   - **视觉特点**：回环闭合瞬间在接缝处迸发一道光环，随后两道光波沿牙弓左右两侧向远端扩散，**波前扫过之处，原本错开的两层牙面像拉链一样被精准拉合**，同时发光强度可与该帧实际位移修正量 `surfDeltaMm` 挂钩（修正越大的区域光晕越醒目，修正近 0 的稳态区域温和掠过），极具科技震撼力与可解释性。

### 3.3 面向 `SlamInterface` 的无破坏事件协议

保留现有 `SlamInterface.h` 中所有既有回调（不破坏 DSSI 与 `SlamSample` 二进制兼容），新增两类面向现代点云 UI 的结构化回调：

```cpp
namespace mastercontrol {

// 1. 单帧原始/降采样点云提交事件（仅传一次相机系点云，后续位姿变更零重传）
struct FramePointCloudEvent {
    uint64_t sessionEpoch = 0;
    uint64_t commitOrdinal = 0;
    int frameId = -1;
    Eigen::Matrix4f worldPose = Eigen::Matrix4f::Identity();
    // 相机坐标系下的有效表面点（建议后端已做轻度体素/步长抽稀，约 8k~15k 点）
    std::vector<Eigen::Vector3f> pointsCam;
    std::vector<Eigen::Vector3f> normalsCam;
    std::vector<Eigen::Vector3f> colorsRgb; // [0, 1]
    bool isRecoveryFrame = false;
};

// 2. 回环边可视摘要
struct LoopEdgeVisual {
    int anchorFrameId = -1;
    int currentFrameId = -1;
    Eigen::Vector3f anchorCentroidWorld = Eigen::Vector3f::Zero();
    Eigen::Vector3f currentCentroidWorld = Eigen::Vector3f::Zero();
    float preSurfaceErrorMm = 0.0f;
    float postSurfaceErrorMm = 0.0f;
};

// 3. 单帧位姿更新与波浪动效元数据
struct FrameOptimizationDelta {
    uint64_t commitOrdinal = 0;
    int frameId = -1;
    Eigen::Matrix4f oldPose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f newPose = Eigen::Matrix4f::Identity();
    float surfaceDeltaMm = 0.0f;     // 该帧牙面质心修正幅度
    float normalizedOrderRank = 0.0f; // 按帧序号归一化 [0, 1]
    float normalizedWaveRank = 0.0f;  // 按回环波源拓扑扩散归一化 [0, 1]
};

// 4. 一次全局优化完成的完整可视化事件包
struct OptimizationVisualEvent {
    uint64_t sessionEpoch = 0;
    uint64_t globalVersion = 0;
    std::string triggerReason; // "LoopClosureAuto" / "PostRelocStitch" / "IdleOpportunistic" / "BatchEnd"
    float solveMs = 0.0f;
    float preMaxErrorMm = 0.0f;
    float postMaxErrorMm = 0.0f;
    std::vector<LoopEdgeVisual> loopEdges;
    std::vector<FrameOptimizationDelta> frameDeltas;
};

using FramePointCloudCallback = std::function<void(const FramePointCloudEvent&)>;
using OptimizationVisualCallback = std::function<void(const OptimizationVisualEvent&)>;

} // namespace mastercontrol
```

> **设计亮点**：
> - `FramePointCloudEvent` 传递的是**相机坐标系**点云，每个帧一生只上传 GPU 一次；
> - `OptimizationVisualEvent` 仅传递轻量位姿数组（500 帧总大小 < 100 KB），**绝不包含点云拷贝**；
> - 既有 `GlobalOptimizationFrameRtCallbackPtr` 也可从同一份 `OptimizationVisualEvent` 直接派发，老客户端零改动即可兼容。

---

## 4. 脱离 DSSI 的独立点云原生 UI 架构方案

用户明确指出：“我们这套 UI 脱胎于 DSSI，但其实完全可以根据 VTK / OpenGL 等自行创作一套，只要它正常显示点云（哪怕没有 TSDF 融合以及 MC 网格也可以）。”

这是一条**极大加速 SLAM 算法迭代、彻底摆脱 DSSI 历史包袱（MFC/Qt 业务流、加密狗/扫描仪硬耦合、强制 TSDF 重融等待）**的正确战略路线。

### 4.1 技术栈选型对比

| 维度 | 方案 A：**GLFW + Dear ImGui + 现代 OpenGL 4.3+（首选推荐）** | 方案 B：Qt6 + QOpenGLWidget | 方案 C：VTK 9.3（仓库已有依赖） |
|---|---|---|---|
| **核心定位** | 独立高性能 SLAM 实时点云工作台 & 演示器 | 面向完整临床商业软件壳层 | 离线科研网格/点云查看工具 |
| **每帧位姿实时变形能力** | **极强**：SSBO 存 `mat4[2048]`，500 帧改位姿 `< 0.05 ms`，原生支持 60 FPS 逐帧波浪合拢动画 | 强（底层仍写 OpenGL 4.3） | **弱**：VTK `vtkActor` 数量多时管理重，合并到单一 `vtkPolyData` 后改位姿需每帧重传全部顶点，难做流畅 60 FPS 逐帧插值 |
| **波浪点亮 / EDL 实体质感** | **极简直观**：200 行 GLSL 自定义顶点发光带 + Eye-Dome Lighting 屏幕后处理即可媲美网格质感 | 同左，但多了 Qt 信号槽与构建配置成本 | 自定义 Shader 需侵入 `vtkOpenGLPolyDataMapper` 回调，调试繁琐 |
| **工程轻量度与依赖** | **极致轻量**：GLFW + GLAD + ImGui 全部可源码直接编译进仓库子目录（< 5 MB），零外部安装环境，Windows 秒编译 | 依赖数 GB Qt 运行时与 MOC/UIC 工具链 | 依赖大型 VTK DLL 集合，启动偏重 |
| **交互 HUD / 参数热调** | Dear ImGui 自带实时曲线、帧时间轴、触发日志、动效开关、点大小/EDL 强度调节，开发效率极高 | 控件美观但研发周期长 3–5 倍 | 缺少现代 HUD 控件，仍需配 Qt/ImGui |

**最终推荐**：**采用方案 A（`GLFW + GLAD + Dear ImGui + OpenGL 4.3+`）** 作为独立的 `SlamViewer`（可执行目标放于仓库独立子模块，如 `apps/SlamViewer` 或 `SlamViewer/`，直接链接 `Slam.dll`），专注做“**实时点云可视化 + 自动回环优化震撼呈现 + 回放/实扫双驱动调试**”。若后续产品部需要迁入商业壳层，核心 OpenGL 渲染器（`PointCloudSceneRenderer`）可零改动嵌入 Qt `QOpenGLWidget`。

### 4.2 零 TSDF / 零 MC 的点云原生 GPU 渲染管线

在纯点云模式下，需要同时解决**性能（百万级点云 60 FPS 实时变形）**与**观感（不显得稀疏零散、具备牙冠实体立体感）**两个核心问题：

```mermaid
flowchart TB
    subgraph CPU["CPU 数据桥接层 (无锁双缓冲环形队列)"]
        Q1["Slam.dll 回调线程\nFramePointCloudEvent / OptimizationVisualEvent"]
        Q2["UI 主线程每帧消费\n更新 FrameRegistry & AnimationController"]
        Q1 --> Q2
    end

    subgraph GPU_Mem["GPU 常驻显存布局 (一次上传, 全程复用)"]
        B1["静态点池 VBO (Ring/Chunk Pool)\n每点 32 Byte: pos(12) + packedNormal(4) + rgba(4) + frameIdx(4) + pad(8)\n500 帧 × 15k 点 = 750 万点 ≈ 240 MB 显存"]
        B2["动态帧状态 SSBO (每帧更新 < 0.05 ms)\nstruct FrameGpuState {\n  mat4 worldPose;\n  vec4 highlightColorAndIntensity;\n  uint flags;\n} frames[4096];  // 仅 ~320 KB"]
    end

    subgraph Pass1["Pass 1: Splat 点云几何着色与波浪点亮"]
        V1["Vertex Shader\n1. 按 frameIdx 读取 SSBO 中实时插值的 worldPose\n2. 变换顶点与法向至世界/裁剪空间\n3. 根据相机距离自适应计算 gl_PointSize"]
        F1["Fragment Shader\n1. 圆形/法向投影椭圆 Splat 裁剪 (discard 圆外)\n2. 局部深度修正 gl_FragDepth 消除点间穿插\n3. 真实牙色 × Blinn-Phong + 波浪荧光高亮混合\n4. 写入 Color FBO + LinearDepth FBO"]
        V1 --> F1
    end

    subgraph Pass2["Pass 2: 屏幕空间 Eye-Dome Lighting (EDL) 质感增强"]
        P2["Full-Screen Quad Shader\n基于 LinearDepth FBO 的 8 邻域深度梯度计算环境遮蔽阴影\n→ 无需三角网格即呈现清晰牙沟、邻接缝与立体边缘"]
    end

    subgraph Pass3["Pass 3: 3D 辅助叠加与 Dear ImGui HUD"]
        P3["实时相机视锥 + 轨迹折线 + 3D 回环飞线弧光\n+ 右侧控制面板 (触发日志 / 错位曲线 / 动效模式切换 / 一键导出 PLY)"]
    end

    Q2 -->|"新帧追加一次 glBufferSubData"| B1
    Q2 -->|"每帧更新位姿与发光权重"| B2
    B1 --> V1
    B2 --> V1
    F1 --> P2 --> P3
```

#### 关键工程细节与显存预算
1. **显存完全可控**：
   - 单个原始帧有效点约 20k–40k；后端在推送渲染回调前可做一次轻量 `0.35–0.45 mm` 相机系网格抽稀（或在接收线程按步长抽稀至 ~12k–15k 点），既完全保留牙冠细节，又能让 **1,000 帧全程点云仅占 ~450 MB 显存**（RTX 5060 等主流显卡轻松富余）。
   - 若扫描超长（> 1,500 帧），前端点池自动对重叠高密度历史帧应用轻度冗余剔除或 LOD 降抽稀。
2. **波浪点亮着色器核心逻辑（GLSL 示意）**：
   ```glsl
   // Fragment Shader 伪代码：真实牙面着色 + 波浪扫光高亮
   vec3 litColor = computeToothBlinnPhong(vColor, vNormalWorld, vPosWorld);
   // glowIntensity 由 CPU AnimationController 按波前高斯脉冲驱动，范围 [0.0, 1.0]
   // 边缘 Fresnel 增强，让波前扫过的牙面呈现柔和通透的科技蓝/暖金边缘光晕
   float fresnel = pow(1.0 - max(dot(normalize(vNormalWorld), viewDir), 0.0), 2.2);
   vec3 glowTint = mix(vec3(0.15, 0.78, 1.0), vec3(1.0, 0.72, 0.20), vDeltaSeverity);
   vec3 finalColor = mix(litColor, glowTint, vGlowIntensity * (0.45 + 0.55 * fresnel));
   ```
3. **为什么要加 Eye-Dome Lighting（EDL）**：
   - 普通点云在缺少三角面连接时，容易显得“扁平”或分不清前后层次；
   - EDL 只需 30 行屏幕空间片元着色器，根据像素周围 8 个方向的深度差自动勾勒软阴影，**不需要任何法向重建或 MC 网格，就能让纯点云立刻拥有接近石膏/树脂牙模的实体立体感**，且在帧位姿动态插值合拢时实时跟随、零伪影。

### 4.3 独立 UI 的功能模块规划（MVP 到完整工作台）

| 区域 | 功能内容 | 价值 |
|---|---|---|
| **3D 主视口** | 点云 EDL 实时渲染、相机视锥体跟踪跟随（支持自动视角跟随 / 自由环绕切换）、扫描轨迹线、回环 3D 弧光连线、波浪顺序点亮与合拢动效 | 实时观察扫描质量与闭环拉合全过程 |
| **顶部状态栏** | 实时帧率（前端 Tracking Hz / 渲染 FPS）、跟踪状态灯（`Tracking` / `Reloc` / `Lost`）、已接收帧数、已封存子图数、已准入回环边数、当前全局优化版本号 `vN` | 一眼掌控 SLAM 健康度 |
| **右侧控制台（可折叠）** | ① 数据源切换：**本地帧目录回放（含起止帧、倍速/逐帧步进、重播回环动效）** vs **实时采集输入**；<br>② 优化控制：手动触发一次优化、切换波浪模式（按帧序号 / 按拓扑波源）、重放最近一次优化点亮动画；<br>③ 渲染开关：点大小、EDL 开关、轨迹/回环边显隐、按帧色彩/真实牙色/修正热力图切换 | 既可给客户/管理层做极具冲击力的算法演示，又是研发日常调优回环与重定位的超级诊断台 |
| **底部事件时间轴** | 标注每一次重定位恢复、每一次自动触发优化的触发原因（T1–T6）、优化前后最大错位对比（如 `8.25 mm → 0.02 mm`），点击历史优化节点可**慢动作回放那一次的波浪点亮合拢过程** | 直观复盘误差是如何一步步被算法吃掉的 |

---

## 5. 分阶段实施路线图与验收标准

严格坚持**先后端自动触发闭环、再独立点云 UI 呈现、最后全链路融合**的渐进节奏，每个阶段均有独立可量化的验收闭环：

### Phase 1：在线增量回环检测与自动触发（预计 5–7 工作日）
- **核心改动范围**：
  - 将 `BatchEndLoopClosure` 中的子图封存、FCGF 单子图召回与 `SubmapRevisitVerifier` 抽离为增量状态机 `IncrementalLoopClosureWorker`；
  - 在 `OptimizationScheduler` 与 `TrackingV3Runtime` 中接入 **T1（实时回环自动触发）**、**T5（聚合与冷却门控）** 及 **T6（停扫终态兜底）**，实现快照冻结、110 ms 后台 SE(3) 求解、代际校验与游标后增量位姿传递；
  - 在 `SlamInterface` 扩展 `SetFramePointCloudCallback` 与 `SetOptimizationVisualCallback`（保持现有 ABI 完全向后兼容）；
  - 在 `algPara.json` 落地 `onlineAutoWithBatchEnd` 配置段。
- **验收标准（使用 `output2612041956_circle/Upper` 45–710 同源回放）**：
  1. 扫描中途首次闭合经过起点重叠区后 **≤ 1.5 s 内自动触发**在线全局优化，无需点击停止；
  2. 全程前端 25 Hz 跟踪帧率与 P99 延迟较 `off` 模式无明显退化（回环后台不阻塞前端，Lost 时严格让路）；
  3. 连续 3 轮同源回放零假回环边、零错牙位跳变，在线优化后首尾表面错位 **< 0.1 mm**；
  4. `TrackingV3ContractTest` 新增“在线增量封存 + 过期 epoch 丢弃 + 游标后新帧增量对齐”单元测试并全量通过。

### Phase 2：独立 OpenGL 点云原生 UI 与波浪点亮动效 MVP（预计 6–8 工作日）
- **核心改动范围**：
  - 在仓库独立目录（如 `apps/SlamViewer/`）引入轻量 `GLFW + GLAD + Dear ImGui`，通过 CMake 可选开关（`-DBUILD_SLAM_VIEWER=ON`）构建，零污染现有 `Slam` / `SlamSample` 构建；
  - 实现 `PointCloudSceneRenderer`（静态点池 VBO + 动态 `FrameGpuState` SSBO + 圆形/椭圆 Splat + 屏幕空间 EDL 着色器）；
  - 实现 `OptimizationWaveAnimator`（支持 `frameOrder` 逐帧序号点亮与 `topologicalBfs` 回环波源扩散点亮，60 FPS 同步执行 `oldPose → newPose` 平滑插值与 3D 回环飞线展示）；
  - 接入本地目录回放驱动器，直接加载 `Slam.dll` 跑通 `output2612041956_circle/Upper` 实时扫描与中途自动点亮拉合演示。
- **验收标准**：
  1. **零 TSDF / 零 MC** 条件下，530+ 帧全牙弓点云稳定保持 **60 FPS** 交互旋转与实时扫描；
  2. 扫描到闭合区域自动触发优化时，肉眼清晰看到**回环弧光闪现 → 参与优化帧按序/按波次依次点亮 → 原本分层的双层牙面随光波实时吸合归位**；
  3. 支持一键慢放/重放当次优化点亮动画，一键导出合并点云 `.ply`。

### Phase 3：多维触发器补全与生态融合（预计 4–5 工作日）
- **核心改动范围**：
  - 补全 **T2（重定位恢复断口锚定）**、**T3（路径/漂移预算探测）**、**T4（扫描停顿机会窗口）** 三类触发器与可视化 HUD 统计；
  - 接入真实扫描仪采集流适配层（或通过轻量 IPC/回调桥接实扫数据源），使独立 `SlamViewer` 同时具备实扫演示能力；
  - 保持现有 DSSI 实扫入口兼容：当 DSSI 端调用 `Pause()` / `Finish()` 时仍正常接收最终高精度 TSDF 重融闭合网格，确保临床导出流程不受影响。
- **验收标准**：
  1. 在含人工失跟重定位的多段测试集上，T2 能自动抹平重定位接缝；
  2. 独立点云 UI 与 DSSI 导出模型在同源数据上的闭环精度一致（表面错位均 `< 0.1 mm`）。

---

## 6. 必须坚守的架构红线与风险防控

1. **宁漏勿错的验边红线不变**：在线自动触发绝不能为了追求“更快触发”而放宽 `SubmapRevisitVerifier` 的奇帧留出双通道 P95、6-DoF 满秩与 `departed_and_returned` 门控；一旦放入一条假边，线上画面会瞬间“拧麻花”。
2. **FCGF 只做召回与粗配**：延续既有架构纪律，FCGF 只提供候选与初值，最终边权重与准入完全由独立几何验边决定。
3. **前端与 UI 绝对解耦**：动画播放耗时（1.0–1.4 s）完全发生在 UI 渲染线程，SLAM 后端永不等待动画结束；若动画播放期间又来了一次新优化，UI 以当前插值姿态作为新 `oldPose` 平滑接续，不跳帧、不死锁。
4. **TSDF / MC 退居后台导出与按需服务**：扫描过程中的实时可视反馈完全由点云原生渲染承接，仅在需要临床网格导出（STL/PLY 三角网格）或最终保存时再执行一次高精度 TSDF 重融，彻底消除扫描中的重融卡顿。
