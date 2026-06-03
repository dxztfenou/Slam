# Tracking V3 激进重构架构评审报告

评审日期：2026-05-13
评审对象：`docs/planning/2026-05-12-tracking-v3-overview-design.md` 与 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md`
评审人：Claude Opus 4.7
评审立场：允许激进重构，领导已默许；不退回保守修补旧 tracking，除非给出强反证

---

## 一、总体结论

### 1.1 评审结果

**基本通过，但有 3 个强制前提条件：**

1. **CUDA 数据驻留边界必须从第一阶段就设计进接口**，否则后续 GPU 化会破坏 pipeline 边界并重新污染主链路。
2. **LK 优先级必须高于 KLT**，KLT 只作为稀疏特征跟踪范式或历史称呼；实现任务应命名为 `LkMotionPrior`。
3. **统一返回码与旧日志复用策略必须在第一阶段落地**，否则后续 benchmark 诊断和错误分支会混乱。

### 1.2 通过前提

- 第一阶段只做"骨架替换 + 诊断统一 + 最小可跑闭环"，不追求算法超越。
- 第二阶段把现有 particle / raycast / ICP / ReLOC 包进新边界，确保可替换但不强求新算法落地。
- 第三阶段再做真正的算法替换和稳定性提升。
- 两个月计划只覆盖第一阶段和第二阶段前半部分。

### 1.3 不通过的情况

如果出现以下任一情况，概要设计不通过：

- 把 CUDA backend 当作"后续优化项"而不是第一阶段接口约束。
- 继续把 KLT 当作比 LK 更高优先级的独立路线。
- 没有统一的 `TrackingStatusCode` 和旧 `RetVal` adapter。
- 默认 info 日志继续逐点/逐迭代刷屏。

---

## 二、主要问题

按严重程度排序。

### 问题 1：CUDA 数据驻留边界后补风险 [CRITICAL]

**问题：**

当前 CMake 没有 CUDA target，但 `TrackParameter.use_cuda` 已存在。概要设计虽然提到 `ComputeBackend` / `GpuResourceManager` / `DeviceFrameCache`，但没有明确要求第一阶段必须落地这些接口。

**影响：**

如果 CUDA 边界后补，每个 stage 会重复 host/device 拷贝，性能收益被抵消；更严重的是，GPU 资源会泄漏到高层生命周期状态机，破坏 pipeline 边界。

**证据：**

- `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md` 第 207 行："当前仓库已经有 `TrackParameter.use_cuda` 参数和 JSON 读取，但 CMake 尚未发现 `find_package(CUDAToolkit)`、`enable_language(CUDA)` 或 `.cu` 源文件。结论不是否定 CUDA，而是要求 Tracking V3 从第一阶段就把 GPU 边界设计出来。"
- `docs/planning/2026-05-12-tracking-v3-overview-design.md` 第 122-153 行：CUDA/GPU 架构复审图已存在，但没有明确要求第一阶段必须落地。

**建议修正：**

1. 第一阶段任务清单必须包含：
   - 建立 `ComputeBackend` / `CpuBackend` / `CudaBackend` 占位。
   - 定义 `FrameResidency` / `ComputeContext`。
   - 定义 `GpuResourceManager` / `DeviceFrameCache` 接口。
   - `CudaBackend` 可以先返回 `DeviceUnavailable`，但接口必须存在。
2. 每个 stage 的接口草案必须声明输入输出数据驻留位置。
3. `FrameBundle` 必须同时暴露 `CpuFrameView` 和可选 `GpuFrameView`。

---

### 问题 2：LK 与 KLT 优先级混乱 [HIGH]

**问题：**

`docs/2026-05-06-tracking-refactor-thoughts.md` 多次提到 "KLT sparse optical flow"，但 `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md` 明确要求 "LK 优先级高于 KLT，KLT 只作为稀疏特征跟踪范式或历史称呼"。

**影响：**

如果实现阶段继续把 KLT 当作独立路线，会分散资源；OpenCV 的 API 是 `calcOpticalFlowPyrLK`，不是 `calcOpticalFlowKLT`。

**证据：**

- `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md` 第 21 行："LK 替代粒子滤波的路线是否合理；注意 LK 优先级高于 KLT，KLT 只作为稀疏特征跟踪范式或历史称呼。"
- `docs/2026-05-06-tracking-refactor-thoughts.md` 第 85 行："推荐链路：KLT/LK estimate T_init"。

**建议修正：**

1. 所有文档中的 "KLT" 应统一改为 "LK"，除非明确说明是历史称呼。
2. 实现任务应命名为 `LkMotionPrior`，不是 `KltMotionPrior`。
3. 第一阶段任务清单应明确：OpenCV `calcOpticalFlowPyrLK` 是主要实现路径。

---

### 问题 3：统一返回码与旧 `RetVal` 混用风险 [HIGH]

**问题：**

旧 `RetVal` 是 `uint32_t` 正向枚举，新 `TrackingStatusCode` 是 `int32_t` 负数枚举。如果直接混用，错误分支可能被反转或吞掉。

**影响：**

- `RetVal_OK=0` 与 `TrackingStatusCode::Ok=0` 相同，但 `RetVal_ILLEGAL_INPUT=1` 与 `TrackingStatusCode::InvalidInput=-2` 不兼容。
- 旧 registration / ReLOC 里存在 raw `return -1/-2/-3/-4`，如果直接当作 `TrackingStatusCode`，会和旧 `RetVal` 的正向枚举冲突。

**证据：**

- `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md` 第 214-228 行：已定义 `TrackingStatusCode` 和 `TrackingResult<T>`，但没有明确要求第一阶段必须落地 adapter。
- `docs/planning/2026-05-12-tracking-v3-overview-design.md` 第 174-207 行：已定义 `TrackingStatusCode` 枚举，但没有明确要求 adapter。

**建议修正：**

1. 第一阶段任务清单必须包含：
   - 建立 `TrackingStatusCode` / `TrackingResult<T>`。
   - 建立 `RetVal -> TrackingStatusCode` adapter。
   - 建立旧 raw negative int -> `TrackingStatusCode` adapter。
2. 新模块内部统一使用 `TrackingStatusCode`，只在边界处通过 adapter 映射旧返回值。

---

### 问题 4：默认 info 日志刷屏风险 [MEDIUM]

**问题：**

当前日志方法大量使用 `LogInfo`，但没有明确禁止 per-point / per-iteration / per-candidate 细节进入 info 级别。

**影响：**

如果默认 info 日志继续逐点/逐迭代输出，benchmark 日志会被污染，实时性能也会受影响。

**证据：**

- `docs/planning/2026-05-12-aggressive-tracking-refactor-plan.md` 第 230 行："默认 info 等级只打印 session、阶段摘要、帧级 accept/reject 汇总、OptimizationScheduler 触发、ReLOC 尝试结果；per-candidate、per-iteration、per-point 细节必须放到 debug/trace 或采样输出。"
- `docs/planning/2026-05-12-tracking-v3-overview-design.md` 第 770-780 行：已定义日志策略，但没有明确禁止刷屏。

**建议修正：**

1. 第一阶段任务清单必须包含：
   - 定义 `TrackingLogSchema.md`，明确 info / warn / error / debug / trace 的边界。
   - 禁止 per-point / per-iteration / per-candidate 细节进入 info 级别。
2. 每个 stage 的日志输出必须遵守 schema。

---

### 问题 5：OptimizationScheduler 触发条件不够具体 [MEDIUM]

**问题：**

概要设计提到 `OptimizationScheduler` 支持多种触发条件（路径误差、回环、帧数阈值、连续低 overlap），但没有明确哪些条件在第一阶段必须实现。

**影响：**

如果第一阶段只记录事件但不实现任何触发逻辑，后续接入 continuous / batch optimization backend 时会发现触发语义不清晰。

**证据：**

- `docs/planning/2026-05-12-tracking-v3-overview-design.md` 第 356-387 行：已定义 `OptimizationScheduler` 接口，但没有明确第一阶段必须实现哪些触发条件。

**建议修正：**

1. 第一阶段至少实现以下触发条件：
   - 帧数阈值（最简单）
   - stop / finish 请求（必需）
2. 路径误差、回环、连续低 overlap 可以预留接口，但不强制第一阶段实现。

---

### 问题 6：ReLOC 边界过于保守 [LOW]

**问题：**

概要设计明确 "ReLOC 内部默认冻结，只碰触发入口、adapter、日志和结果接入"。但根据 `docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md`，当前 ReLOC 的主要问题是 "只有 1 个候选，且多数失败候选离当前位姿很远"。

**影响：**

如果 ReLOC 内部完全冻结，无法改善候选数量和候选质量，tracking 失败后的恢复能力不会提升。

**证据：**

- `docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md` 第 243-260 行："本轮所有 ReLOC 触发都只有 1 个候选...失败样本平均 `selectedDelta=110.08mm`...当前 ReLOC 主矛盾不是'根本没触发'，也不是'触发后完全没候选'，而是：触发后几乎总是只有 1 个候选；多数失败候选离当前位姿非常远，最终全部死在 fine_regist。"

**建议修正：**

1. 第一阶段保持 ReLOC 内部冻结是合理的。
2. 但第二阶段应评估是否允许修改 ReLOC 候选生成逻辑，至少输出 top-k 候选。
3. 如果 ReLOC 内部确实不可维护，应在评审报告中明确说明这是已知风险。

---

## 三、架构合理性评估

### 3.1 Pipeline + State Machine vs Worker/Manager

**评估：合理，且比当前 worker/manager 更适合 CUDA。**

**理由：**

1. 当前 worker/manager 通过 success/fail callback、`record_track_result()`、`PoseFusionWorker`、`RealtimeRegistWorker` 形成隐式触发链，状态分散。
2. Pipeline + bounded queue + explicit state machine 可以让数据流和控制流分离。
3. CUDA 需要显式的 stream/context 和数据驻留管理，pipeline 比 worker/manager 更容易表达这些约束。

**风险：**

1. 第一阶段不应引入复杂并发框架（如 TBB flow graph），避免把重构风险转移到并发框架。
2. 第一阶段可以使用薄 pipeline abstraction + bounded queue，中期再评估 TBB flow graph。

---

### 3.2 ReferenceProvider / Raycast 替换

**评估：合理，raycast 降级为 ReferenceProvider 的一种实现是正确方向。**

**理由：**

1. `docs/2026-05-06-tracking-refactor-thoughts.md` 已明确：当前 tracking 本质是 `map-to-frame tracking`，不是纯 `frame-to-frame tracking`。
2. Raycast 是地图参考帧生成的一种实现，不是不可动核心。
3. 后续可以替换为 local surfel、mesh patch、projective map association 或 cached reference。

**风险：**

1. 如果第一阶段就急于替换 raycast，可能从 map-to-frame 退化成 frame-to-frame。
2. 第一阶段应先用 `TsdfRaycastReferenceProvider` 包装当前 raycast，保持行为可比。

---

### 3.3 LK MotionPrior

**评估：合理，但必须有质量门槛和 ParticleTrack fallback。**

**理由：**

1. `docs/2026-05-06-tracking-refactor-thoughts.md` 已明确：LK 适合连续小运动，但牙釉质表面弱纹理、唾液高光、低重叠会导致失效。
2. LK 应只负责估计 `_icpIniPosition` 的候选值，最终位姿仍由 ICP/GICP 接受或拒绝。
3. ParticleTrack 应作为 fallback 和对照，不再作为唯一初值源。

**风险：**

1. 如果 LK 首版质量不稳，会拖垮闭环。
2. 第一阶段应让 LK prior 先输出诊断和候选，ParticleTrack fallback 保证可跑。

---

### 3.4 FineAligner / ICP Adapter

**评估：合理，第一阶段包装现有 ICP 是正确策略。**

**理由：**

1. 第一阶段不追求算法超越，只做骨架替换。
2. 包装现有 point-to-plane ICP，保持行为可比。
3. 后续可以评估 GICP 或 robust ICP，但不应成为第一阶段 blocker。

**风险：**

1. 如果本机没有 PCL / Open3D / libpointmatcher，不应把新库安装变成第一阶段 blocker。
2. 可以先用 Eigen + OpenCV 构建加权 robust point-to-plane ICP。

---

### 3.5 ReLOCAdapter

**评估：边界合理，但需要明确已知风险。**

**理由：**

1. ReLOC 内部是离职同事留下的不可维护代码，冻结是合理的。
2. 只改触发入口、adapter、日志和结果接入，不深入改 LRF/Hough/RANSAC/候选生成内部。

**风险：**

1. 根据 `docs/plans/2026-05-07-tracking-reloc-failure-diagnostics.md`，当前 ReLOC 的主要问题是候选数量和候选质量。
2. 如果 ReLOC 内部完全冻结，tracking 失败后的恢复能力不会提升。
3. 应在评审报告中明确说明这是已知风险，后续可能需要重写 ReLOC。

---

### 3.6 OptimizationScheduler

**评估：合理，第一阶段预留接口是正确策略。**

**理由：**

1. 如果第一阶段不预留 `OptimizationScheduler`，后续接入 continuous optimization 会重新污染 tracking 主链路。
2. 第一阶段只需要接收 frame accepted、tracking risk、stop/finish 等事件，不强制完成完整优化。

**风险：**

1. 如果触发条件不够具体，后续接入 backend 时会发现触发语义不清晰。
2. 第一阶段至少实现帧数阈值和 stop/finish 触发。

---

### 3.7 CUDA Backend

**评估：方向合理，但必须从第一阶段就设计进接口。**

**理由：**

1. Pipeline + state machine 比当前 worker/manager 更适合 CUDA。
2. `ComputeBackend` / `GpuResourceManager` / `DeviceFrameCache` 可以集中管理 device buffer、stream、显存分配失败和 CPU fallback。

**风险：**

1. 如果 CUDA 边界后补，每个 stage 会重复 host/device 拷贝，性能收益被抵消。
2. 第一阶段可以只实现 CPU backend，但接口必须能表达 CUDA backend。

---

### 3.8 统一返回码

**评估：合理，但必须在第一阶段落地 adapter。**

**理由：**

1. 旧 `RetVal` 是 `uint32_t` 正向枚举，新 `TrackingStatusCode` 是 `int32_t` 负数枚举，不能直接混用。
2. 旧 registration / ReLOC 里存在 raw `return -1/-2/-3/-4`，需要统一映射。

**风险：**

1. 如果直接混用，错误分支可能被反转或吞掉。
2. 第一阶段必须建立 `RetVal -> TrackingStatusCode` 和旧 raw negative int -> `TrackingStatusCode` 的 adapter。

---

### 3.9 日志策略

**评估：合理，沿用旧日志方法是正确策略。**

**理由：**

1. 不引入新日志框架，避免增加重构风险。
2. 继续使用 `LogInfo` / `LogWarn` / `LogError` / `LogDebug` / `LogTrace`。

**风险：**

1. 如果默认 info 日志继续逐点/逐迭代刷屏，benchmark 日志会被污染。
2. 第一阶段必须定义 `TrackingLogSchema.md`，明确 info / warn / error / debug / trace 的边界。

---

## 四、两个月计划风险

### 4.1 第 0-1 周：概要设计与图

**风险：低。**

**理由：**

1. 概要设计已基本完成，只需要补充 CUDA 边界、LK 优先级、统一返回码和日志策略。
2. Mermaid 图已存在，只需要微调。

**建议调整：**

1. 补充 CUDA 数据驻留边界图。
2. 明确 LK 优先级高于 KLT。
3. 补充 `TrackingStatusCode` adapter 设计。

---

### 4.2 第 1-2 周：骨架和边界

**风险：中。**

**理由：**

1. 建立 `tracking_v3` 目录树和 standalone runner 是可行的。
2. 但 `ComputeBackend` / `GpuResourceManager` 空接口和 CPU fallback 可能被低估。

**建议调整：**

1. 第一阶段任务清单必须包含 `ComputeBackend` / `CpuBackend` / `CudaBackend` 占位。
2. `CudaBackend` 可以先返回 `DeviceUnavailable`，但接口必须存在。

---

### 4.3 第 3-4 周：逐帧 Tracking 闭环

**风险：高。**

**理由：**

1. 接入现有 TSDF raycast provider 和现有 ICP wrapper 是可行的。
2. 但接入 LK motion prior 首版可能被低估，OpenCV `calcOpticalFlowPyrLK` 需要调参和质量评估。

**建议调整：**

1. LK prior 先输出诊断和候选，ParticleTrack fallback 保证可跑。
2. 不强求 LK 首版质量超越 ParticleTrack。

---

### 4.4 第 5-6 周：Reference 与 Optimization 预留

**风险：中。**

**理由：**

1. 把 raycast 从固定实现升级为 `ReferenceProvider` 插拔点是可行的。
2. 但设计并验证替代 reference provider 的实验入口可能被低估。

**建议调整：**

1. 第一阶段只需要 `TsdfRaycastReferenceProvider` 可替换。
2. 替代 reference provider 的技术预研文档可以延后到第二阶段。

---

### 4.5 第 7-8 周：验证与收口

**风险：低。**

**理由：**

1. 对比旧系统 benchmark 是可行的。
2. 验证 API 兼容、tracking 指标、性能和日志可诊断性是可行的。

**建议调整：**

1. 固化下一阶段替换计划。
2. 输出回归风险清单。

---

## 五、第一阶段建议任务清单

按优先级排序，可以立即进入实现前准备的任务列表。

### 5.1 强制任务（第 0-1 周）

1. **补充概要设计**：
   - 补充 CUDA 数据驻留边界图。
   - 明确 LK 优先级高于 KLT。
   - 补充 `TrackingStatusCode` adapter 设计。
   - 补充 `TrackingLogSchema.md`。

2. **评审 worker/manager 替代方案**：
   - 决定 pipeline 替代 worker/manager 的最小形态。
   - 第一阶段不引入复杂并发框架。

3. **完成 CUDA 数据驻留边界、统一返回码、旧日志复用策略评审**。

---

### 5.2 核心任务（第 1-2 周）

4. **建立 `TrackingStatusCode` / `TrackingResult<T>`**：
   - 统一负数返回码。
   - 建立 `RetVal -> TrackingStatusCode` adapter。
   - 建立旧 raw negative int -> `TrackingStatusCode` adapter。

5. **建立 `TrackingTypes` 和 `TrackingLogSchema`**：
   - 统一 reason code 与 metrics 字段。
   - 明确 info / warn / error / debug / trace 的边界。

6. **建立 `ComputeBackend` / `CpuBackend` / `CudaBackend` 占位**：
   - 接入 `use_cuda` 选择。
   - 定义 `DeviceUnavailable`、`DeviceMemory` 和 CPU fallback 日志。
   - `CudaBackend` 可以先返回 `DeviceUnavailable`，但接口必须存在。

7. **建立 `TrackingFacade` 和 `ScanLifecycleStateMachine`**：
   - 只做 API 映射和状态转换测试。
   - 保持 public API 不变。

8. **建立 `tracking_v3` 目录树和 standalone runner**：
   - 保持 public API 不变。
   - 建立 lifecycle state machine 和 pipeline skeleton。

---

### 5.3 闭环任务（第 3-4 周）

9. **建立 `FrameIngressStage`**：
   - 把 `ptrScanData` 转为 `FrameBundle`。
   - 同时保留 CPU/GPU view 字段。

10. **建立 `TsdfRaycastReferenceProvider` adapter**：
    - 先包装旧 raycast。
    - 输出 `ReferenceResult` + `ReferenceQuality`。

11. **建立 `IcpFineAlignerAdapter`**：
    - 先包装旧 ICP。
    - 统一 `AlignmentResult`。

12. **建立 `PoseValidator`**：
    - 迁移 residual/jump/resume/anchor gate 的判断口径。
    - 输出统一 reason code。

13. **建立 `MotionPriorEstimator`**：
    - 先接 Particle fallback。
    - 再接 LK 诊断候选（OpenCV `calcOpticalFlowPyrLK`）。
    - LK prior 先输出诊断和候选，不强求质量超越 ParticleTrack。

14. **建立 `ReLOCAdapter`**：
    - 只打通触发入口和结果回传。
    - 不改 LRF/Hough/RANSAC/候选生成内部。

15. **建立 `OptimizationScheduler` 空实现**：
    - 接收 accepted/risk/finish/stop 事件。
    - 至少实现帧数阈值和 stop/finish 触发。

16. **建立 runner**：
    - 对同一段数据输出旧链路与新 pipeline 的 per-frame 对比日志。

---

## 六、待确认问题

只列真正需要确认的问题，不列泛泛问题。

### 6.1 CUDA 边界

**问题：**

第一阶段是否允许 `CudaBackend` 只返回 `DeviceUnavailable`，不实现任何 GPU 算法？

**建议：**

允许。但接口必须存在，且每个 stage 必须声明输入输出数据驻留位置。

---

### 6.2 LK 质量门槛

**问题：**

第一阶段 LK prior 的质量门槛是什么？是否允许 LK 质量不如 ParticleTrack？

**建议：**

允许。第一阶段 LK prior 先输出诊断和候选，ParticleTrack fallback 保证可跑。不强求 LK 首版质量超越 ParticleTrack。

---

### 6.3 ReLOC 边界

**问题：**

第一阶段是否允许修改 ReLOC 候选生成逻辑，至少输出 top-k 候选？

**建议：**

第一阶段不允许。但应在评审报告中明确说明这是已知风险，后续可能需要重写 ReLOC。

---

### 6.4 OptimizationScheduler 触发条件

**问题：**

第一阶段必须实现哪些触发条件？

**建议：**

至少实现帧数阈值和 stop/finish 触发。路径误差、回环、连续低 overlap 可以预留接口，但不强制第一阶段实现。

---

### 6.5 两个月计划覆盖范围

**问题：**

两个月计划是否只覆盖第一阶段和第二阶段前半部分？

**建议：**

是的。第一阶段做"骨架替换 + 诊断统一 + 最小可跑闭环"，第二阶段前半部分把现有 particle / raycast / ICP / ReLOC 包进新边界。第三阶段的算法替换和稳定性提升不在两个月计划内。

---

## 七、评审结论

### 7.1 通过条件

概要设计**基本通过**，前提是：

1. 补充 CUDA 数据驻留边界、LK 优先级、统一返回码和日志策略。
2. 第一阶段任务清单包含 `ComputeBackend` / `TrackingStatusCode` / `TrackingLogSchema`。
3. 两个月计划只覆盖第一阶段和第二阶段前半部分。

### 7.2 不通过条件

如果出现以下任一情况，概要设计不通过：

1. 把 CUDA backend 当作"后续优化项"而不是第一阶段接口约束。
2. 继续把 KLT 当作比 LK 更高优先级的独立路线。
3. 没有统一的 `TrackingStatusCode` 和旧 `RetVal` adapter。
4. 默认 info 日志继续逐点/逐迭代刷屏。

### 7.3 已知风险

1. ReLOC 内部完全冻结，tracking 失败后的恢复能力不会提升。
2. LK 首版质量可能不如 ParticleTrack，需要 fallback 保证可跑。
3. 第一阶段不追求算法超越，只做骨架替换。

---

**评审完成。**
