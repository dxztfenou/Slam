# Tracking V3 CUDA/GPU 加速回溯与默认 GPU 化计划

日期：2026-07-20

## 证据摘要

本专题只讨论 CUDA / GPU 加速路线。两个当前视觉覆盖败方不在本轮范围内。

结论先分口径：

- 历史结论成立：7 月 12 日左右的 CUDA / no-mesh / source-neutral tracking-core CSV 支持“V3 相比 legacy 约 0.8x，且多数行更快”。
- 当前 CPU/export-on 慢速结论也成立，但它不是同一口径：当前默认是 CPU build/config，process elapsed 包含 V3 final TSDF mesh extraction/export。
- 本轮现场复跑 CUDA/no-mesh/source-neutral 后，当前代码没有复刻 R101/R126 的历史速度分布：aggregate `1.061x`、mean `1.070x`、`<=0.8x` 为 `4/12`。
- 后续默认 GPU 效率门槛不是“恢复 R101/R126 aggregate”，而是用户确认的：12 行最终 ratio 算术平均 `<=1.1x`，且至少 `6/12 <=0.8x`。因此当前 mean 已达标，快行数量还差 2 行。
- `bareEquip02_lower 000_300` 与 `bareEquip01_upper 000_300` 的明显慢速先归入通用 tracking 代码回退候选，不自动归因于 CUDA，也不作为 CUDA 默认化阻塞项；只有同 HEAD GPU/CPU A/B 和 bucket 证据证明 CUDA owner 占主导时，才纳入本专题优化。

现场状态：

- HEAD：`8eb3ee62aaaf4981e95263b8701827a80c667f82`
- branch：`refactor...origin/refactor [ahead 5]`
- dirty：`M docs/planning/progress.md`、`?? docs/planning/2026-07-20-slamsample-current-12x-matrix.md`、`?? manual_replace/`
- 已知/本任务相关：`docs/planning/progress.md`、`docs/planning/2026-07-20-slamsample-current-12x-matrix.md`
- 必须排除：`manual_replace/`

build / DLL 证据：

- 默认 build dir：`dist/build/x64`，`SLAM_ENABLE_CUDA:BOOL=OFF`
- CUDA build dirs：`dist/build/x64-cuda`、`dist/build/x64-cuda-p2`、`dist/build/x64-cuda-probe`，均 `SLAM_ENABLE_CUDA:BOOL=ON`
- 本轮 clean CUDA P2 build：
  `cmake --build dist/build/x64-cuda-p2 --config Release --target Slam --clean-first --parallel 1 -- /p:CL_MPCount=1`
- 本轮 CUDA `dist/bin/Release/Slam.dll`：
  - SHA256 `78DF26A8FE965505DC9209E119FF2D11E205AB3252F92AD47B220BD9E27B3073`
  - size `3,461,120`
  - dumpbin `/dependents` 显示 `cudart64_12.dll`
- 初始/默认 CPU DLL 记录：
  - SHA256 `DF74D6249EF1EFC8EE44B6C9ACEB24C8D78905BA9F6698DE938AC541569CD672`
  - size `3,330,048`
  - dumpbin `/dependents` 不显示 `cudart64_12.dll`

## 历史 CSV 计算

计算口径：

- V3：`harnessRuntimeRunSourceNeutralSec`
- legacy：`harnessRuntimeRunNoFeedSleepSec`
- ratio：V3 source-neutral runtime / legacy no-feed runtime
- comparable row：V3 和 legacy `returnCode=0` 且上述 timing 均存在

| Run | CSV | comparable | excluded | sum V3 source | sum legacy no-feed | aggregate | mean | max | `<=0.8x` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| R68 | `dist/tracking-v3-r68-post-r67-revert-keychecks-no-mesh/run_results.csv` | 2 | 0 | 14.452 | 13.464 | 1.073x | 1.066x | 1.241x | 0/2 |
| R74 | `dist/tracking-v3-r74-suppress-accepted-ordered-prior-12x-no-mesh/run_results.csv` | 12 | 0 | 64.391 | 83.290 | 0.773x | 0.775x | 1.090x | 8/12 |
| R94 | `dist/tracking-v3-r94-ordered-reference-cache-matrix12/run_results.csv` | 1 | 0 | 3.821 | 6.746 | 0.566x | 0.566x | 0.566x | 1/1 |
| R101 | `dist/tracking-v3-r101-no-mesh-journal-gated-matrix12/run_results.csv` | 11 | 1 | 42.802 | 84.058 | 0.509x | 0.526x | 0.874x | 10/11 |
| R110 | `dist/tracking-v3-r110-native-fixed-pointimage-no-copy-matrix12/run_results.csv` | 12 | 0 | 45.524 | 85.417 | 0.533x | 0.535x | 0.864x | 11/12 |
| R112 | `dist/tracking-v3-r112-skip-direct-pixel-repeat-matrix12/run_results.csv` | 12 | 0 | 46.240 | 86.516 | 0.534x | 0.538x | 0.869x | 11/12 |
| R126 | `dist/tracking-v3-r126-current-idle-matrix12/run_results.csv` | 12 | 0 | 51.926 | 76.583 | 0.678x | 0.682x | 1.094x | 10/12 |

R101 row ratios：

| Row | V3 source | legacy no-feed | ratio |
|---|---:|---:|---:|
| bareEquip01_upper 000_300 | 3.780 | 7.188 | 0.526x |
| bareEquip01_upper 201_500 | 3.379 | 7.619 | 0.443x |
| bareEquip01_upper 301_600 | 3.961 | 7.491 | 0.529x |
| bareEquip02_lower 201_500 | 3.348 | 7.140 | 0.469x |
| bareEquip02_lower 301_600 | 4.185 | 6.915 | 0.605x |
| bareEquip03_upper 000_300 | 2.872 | 6.409 | 0.448x |
| bareEquip03_upper 201_500 | 3.937 | 13.279 | 0.296x |
| bareEquip03_upper 301_600 | 3.698 | 7.088 | 0.522x |
| bareEquip04_upper 000_300 | 6.282 | 7.188 | 0.874x |
| bareEquip04_upper 201_500 | 3.764 | 6.810 | 0.553x |
| bareEquip04_upper 301_600 | 3.596 | 6.931 | 0.519x |

R101 excluded row：

- `bareEquip02_lower 000_300`：V3 `returnCode=0`，legacy `returnCode=3221225477`，legacy no-feed timing missing

R126 row ratios：

| Row | V3 source | legacy no-feed | ratio |
|---|---:|---:|---:|
| bareEquip01_upper 000_300 | 4.700 | 5.993 | 0.784x |
| bareEquip01_upper 201_500 | 3.522 | 6.481 | 0.543x |
| bareEquip01_upper 301_600 | 4.210 | 7.147 | 0.589x |
| bareEquip02_lower 000_300 | 6.183 | 6.523 | 0.948x |
| bareEquip02_lower 201_500 | 3.042 | 6.640 | 0.458x |
| bareEquip02_lower 301_600 | 4.476 | 7.282 | 0.615x |
| bareEquip03_upper 000_300 | 3.604 | 5.859 | 0.615x |
| bareEquip03_upper 201_500 | 4.154 | 6.151 | 0.675x |
| bareEquip03_upper 301_600 | 4.132 | 6.262 | 0.660x |
| bareEquip04_upper 000_300 | 6.516 | 5.955 | 1.094x |
| bareEquip04_upper 201_500 | 3.517 | 5.812 | 0.605x |
| bareEquip04_upper 301_600 | 3.870 | 6.478 | 0.597x |

## 本轮现场 CUDA/no-mesh 复跑

命令：

```powershell
python tools\run_slam_sample_dataset_matrix.py --output-root dist\tracking-v3-cuda-default-plan-20260720-matrix12 --v3-config dist\tracking-v3-cuda-p2-config-2026-07-20\algPara.cuda-v3.json --legacy-config SlamSample\algPara.json --timeout-sec 900 --finish-timeout-ms 600000 --legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh --prune-extra-ply --no-plot
```

输出：

- `dist/tracking-v3-cuda-default-plan-20260720-matrix12/run_results.csv`
- `dist/tracking-v3-cuda-default-plan-20260720-matrix12/comparison_results.csv`
- `dist/tracking-v3-cuda-default-plan-20260720-matrix12/summary.md`

结果：

- 24/24 run `returnCode=0`
- comparable rows：12
- sum V3 source-neutral：`112.744s`
- sum legacy no-feed：`106.290s`
- aggregate ratio：`1.061x`
- mean ratio：`1.070x`
- max ratio：`2.948x`
- `<=0.8x`：`4/12`
- CUDA active 日志：12/12 V3 logs 均 `compiledWithCuda=true available=true`，final state 均 `usedForTrackingReference=true status=Ok`

本轮 row ratios：

| Row | V3 source | legacy no-feed | ratio |
|---|---:|---:|---:|
| bareEquip01_upper 000_300 | 14.069 | 8.830 | 1.593x |
| bareEquip01_upper 201_500 | 6.063 | 9.838 | 0.616x |
| bareEquip01_upper 301_600 | 6.246 | 9.899 | 0.631x |
| bareEquip02_lower 000_300 | 25.668 | 8.707 | 2.948x |
| bareEquip02_lower 201_500 | 7.475 | 9.605 | 0.778x |
| bareEquip02_lower 301_600 | 7.808 | 9.766 | 0.800x |
| bareEquip03_upper 000_300 | 6.884 | 7.779 | 0.885x |
| bareEquip03_upper 201_500 | 6.766 | 7.671 | 0.882x |
| bareEquip03_upper 301_600 | 7.061 | 8.050 | 0.877x |
| bareEquip04_upper 000_300 | 9.143 | 9.233 | 0.990x |
| bareEquip04_upper 201_500 | 7.621 | 8.111 | 0.940x |
| bareEquip04_upper 301_600 | 7.940 | 8.801 | 0.902x |

Interpretation:

- 当前 CUDA build/config 已实际进入 GPU resident reference/backend，不是 CPU fallback。
- 当前 mean `1.070x` 已满足新的 `<=1.1x` 门槛；`<=0.8x` 只有 `4/12`，尚未满足至少 6 行的门槛。
- 最大异常行是 `bareEquip02_lower 000_300`，其次 `bareEquip01_upper 000_300`。它们需要另行定位通用代码回退，但不能在没有 A/B 证据时写成 CUDA 回退。
- “剔除两行后约 `0.823x`”只用于解释分布，不是验收计算，也不允许通过剔除行达标。

## 当前 CPU/export-on 拆分

当前 CPU/export-on 矩阵：

- CSV：`dist/slamsample-dataset-matrix/current-20260720/run_results.csv`
- process elapsed sum：V3 `351.125s` / legacy `133.202s` = `2.636x`
- source-neutral sum：V3 `211.763s` / legacy no-feed `108.672s` = `1.949x`
- V3 mesh extraction sum：`124.737s`
- V3 mesh service extraction sum：`124.731s`
- V3 mesh export sum：`0.263s`
- legacy mesh extraction sum：`1.661s`
- legacy mesh export sum：`0.275s`

所以今天看到的 `1.87x..3.39x` process elapsed 慢速来自混合口径：

- CPU build/config：默认 `dist/build/x64` 是 `SLAM_ENABLE_CUDA=OFF`，默认 `SlamSample/algPara.json` 中 `track.use_cuda=false` 且 `trackingV3.cudaTsdfSurfaceState.*=false`
- export-on：V3 final TSDF mesh service extraction 被计入 process elapsed
- timing 口径：process elapsed 包含 harness、finish、mesh；历史速度结论用 source-neutral tracking-core
- 当前源码额外回退：即使恢复 CUDA/no-mesh/source-neutral，本轮 aggregate 仍为 `1.061x`，说明 R126 之后还存在 tracking-core 路径漂移

## 已确认决策

1. 默认 GPU 效率门槛
   - 固定计划 12 行；实验失败只记录并跳过，不补跑、不整行重跑。
   - 只有 12 行均得到最终 ratio 时才正式判定完整矩阵门槛；存在失败时只报告
     comparable 数和失败清单，将本次矩阵标为 incomplete，停止并等待用户决定。
   - 12 行最终 ratio 的算术平均 `<=1.1x`。
   - 至少 `6/12` 行的最终 ratio `<=0.8x`。
   - aggregate ratio、max ratio 继续报告，但不作为通过门槛。
   - 少数明显慢于 legacy 的行单列为通用 tracking 回退，不因数值大就归因于 CUDA，
     也不阻塞达到上述门槛后的默认 GPU 化。

2. 重复与后台负载口径
   - 后台 Optuna 默认继续运行，不要求机器空闲，也不建议主动暂停。
   - 每一行固定执行 `V3-1 -> legacy-1 -> V3-2 -> legacy-2`。
   - 两个配对 ratio 分别为 `r1=V3-1/legacy-1`、`r2=V3-2/legacy-2`，
     最终行 ratio 为 `(r1+r2)/2`。
   - 矩阵 mean 和 `<=0.8x` 行数都基于 12 个最终行 ratio 计算；不能择优选一次结果。
   - 同时记录 `r1`、`r2` 和差值。差异大时标记后台负载干扰，不把其中较快一次当结论。
   - 任一 run 失败时记录数据、模式、repetition、错误码和日志路径，然后继续下一 run；
     不补跑失败 repetition，不因失败延长实验。

3. 必要时暂停 Optuna 的操作边界
   - 只有交替双跑仍无法解释时，才执行桌面 `临时暂停.bat`。
   - 执行后等待 8 分钟，再检查 Optuna/worker 是否确实暂停，不能以脚本返回码代替确认。
   - 测试结束、失败或中断后都必须执行桌面 `resume.bat`，并确认 worker 恢复。
   - 暂停测试与未暂停测试必须使用不同 output root，summary 中明确标注负载状态。

4. GPU/CPU 归因
   - 增加同一 HEAD、同一 CUDA-capable `Slam.dll`、同一 no-mesh/source-neutral 输入的
     V3 GPU/CPU A/B；只切换现有 CUDA JSON 字段，避免 CPU/CUDA 两个 build 的编译差异。
   - A/B 用于判断耗时 owner，不作为默认 GPU 速度门槛。
   - CUDA bucket 明显占主导才进入本专题；attempt/recovery、公共 pipeline 或其他 CPU
     bucket 占主导时，登记到独立 tracking 回退队列，不用 CUDA 微优化掩盖。

5. session backend 语义
   - session 启动时一次选择 backend。
   - CUDA-capable build 检测到可用 GPU 并完成初始化后，本次 session 全程只走 GPU；
     禁止帧级 CPU fallback 和 GPU/CPU 混跑。
   - CPU-only build、无 GPU 或启动阶段无法形成可用 GPU backend 时，本次 session 才整段走 CPU。
   - GPU session 启动成功后发生显存、kernel、integration 或 resident-reference contract
     失败，必须显式报错并终止本次扫描，不得静默切换 CPU。

6. 默认配置入口
   - 新 CMake build dir 的 `SLAM_ENABLE_CUDA` 默认值改为 `ON`；无 CUDA toolchain 的构建
     显式使用 `-DSLAM_ENABLE_CUDA=OFF`。
   - 产品默认继续使用 `SlamSample/algPara.json`，开启现有 CUDA resident/backend 字段。
   - 不新增环境变量，不新增 `backendMode=auto/gpu/cpu`，不新增第二条配置路径。
   - 当前源码搜索只发现 `track.use_cuda` 被读取和打印，没有发现它参与 Tracking V3 backend
     选择；不能把它当作 V3 默认 GPU 开关，后续以真实 composition owner 为准。

## 正确方向清单

1. source-neutral timing / no-feed baseline
   - 证据：R101、R126 CSV 均按 V3 `harnessRuntimeRunSourceNeutralSec` / legacy `harnessRuntimeRunNoFeedSleepSec` 得到历史速度优势。
   - 代码/工具证据：`tools/run_slam_sample_dataset_matrix.py` 已显式输出这两个字段。

2. no-mesh tracking-core benchmark
   - 证据：R101/R110/R126 均为 no-mesh/source-neutral 后的 tracking-core 结论。
   - 代码/工具证据：`tools/run_slam_sample_dataset_matrix.py --skip-v3-tsdf-mesh`；commit `9ab1c96 perf(tracking-v3): 拆分 V3 mesh 导出与效率基准`。

3. final-mesh journal gating / finish-time mesh separation
   - 证据：R101 aggregate `0.509x`，比 R74 `0.773x` 更强；当前 CPU/export-on V3 mesh extraction sum `124.737s` 证明 final mesh 不能混进 tracking-core timing。
   - git 证据：commit `9ab1c96` 修改 `SlamSample/SlamSample.cpp` 和矩阵脚本，拆分 mesh 导出与效率基准。

4. CUDA resident reference/backend，而不是浅层 CUDA probe
   - 证据：commit `13fa520 feat(tracking-v3): 落地 CUDA 常驻参考提速闭环` 大量修改 `CudaTsdfSurfaceState`、`TrackingReferenceSurfaceMapService`、`CudaResidentTrackingMapBackend` 等；本轮日志 12/12 `compiledWithCuda=true available=true usedForTrackingReference=true`。
   - 早期铺垫：`aa00f77` 增加 CUDA ordered-quality backend，`818ea64` 增加 CUDA TSDF 常驻状态与预处理。

5. ordered-reference scratch/cache reuse，作为局部收益而非主线
   - 证据：R94 focused row `0.566x`，R110 full matrix aggregate `0.533x`；commit `bb8521d feat(tracking-v3): 拆分原生参考缓存降低回放成本`。
   - 边界：只能作为减少重复生产的辅助项，不能替代 resident backend 主线。

## 错误或低收益方向清单

1. 小缓存 / 重复 branch gating / copy shaving
   - 证据：`docs/planning/2026-07-09-tracking-v3-table-flip-root-redesign.md` 明确要求停止 shave copies、branch guards、thresholds；small cache 能移动子 bucket，但不改整体 ratio。
   - 失败原因：局部命中不等于端到端加速，容易引入更多 attempt 或 recovery churn。

2. 浅层 CUDA host readback probe
   - 证据：同一 planning 文档把 “CPU PointImage -> pack -> CUDA probe -> unpack -> CPU legacy raycast/fusion” 列为 forbidden CUDA shape。
   - 失败原因：增加 pack/transfer，不移走 CPU TSDF/raycast 生命周期。

3. R112 direct-pixel repeat skip
   - 证据：R110 aggregate `0.533x` / mean `0.535x`；R112 aggregate `0.534x` / mean `0.538x`，略差。
   - 失败原因：局部优化未泛化，不能作为主线。

4. legacy ICP reuse / legacy projective 复用作为速度主线
   - 证据：历史 planning 把继续围绕 legacy `PointImage` / raycast internals 打转列为失败模式。
   - 失败原因：保留了 legacy adapter 的生产成本，可能改善单行，但不移走真正 owner。

5. threshold/gate 试错或 dataset 特例
   - 证据：用户硬规则和 7 月 9 日 planning 均明确禁止 threshold tuning、branch-specific dataset exceptions。
   - 失败原因：容易把诊断信号拟合成配置特例，不解决 GPU residency / reference lifecycle。

6. 把 final mesh / ReLOC 输入线塞回 tracking hot path
   - 证据：当前 CPU/export-on V3 mesh extraction sum `124.737s`；ReLOC internals 已冻结。
   - 失败原因：mesh/export 是 finish 或视觉产物成本；混入 tracking-core 会污染速度结论，并扩大 ReLOC 风险面。

7. 把 `PointImage` / `RangeImage` 放回 V3 core
   - 证据：7 月 9 日 planning 和 archive 都要求 V3 core 保持 `SurfaceTensor` / ordered reference product，`PointImage` 只允许留在 legacy adapter/backend 内部。
   - 失败原因：会把新 V3 core 重新绑回 legacy 数据结构，破坏 backend residency 边界。

## 默认 GPU 化设计方案

目标不是“手动复制 GPU DLL”，也不是增加产品环境变量，而是由现有 CMake、JSON
和 backend composition 在 session 启动时形成唯一 backend 选择。

### Build-time capability

- `CMakeLists.txt` 中 `SLAM_ENABLE_CUDA` 的新配置默认值由 `OFF` 改为 `ON`。
- CUDA build 继续定义 `AIDITE_SLAM_TRACKING_V3_WITH_CUDA=1`，默认产物必须满足：
  - `dumpbin /dependents dist\bin\Release\Slam.dll` 可见 `cudart64_12.dll`；
  - log 为 `compiledWithCuda=true`；
  - SHA256 与 build 记录一并写入结果 summary。
- CPU-only build 不删除，但必须显式 configure：
  `cmake -B dist/build/x64-cpu -S . -DSLAM_ENABLE_CUDA=OFF`。
- 已存在的 `dist/build/x64` cache 不代表新默认值。默认化验证必须用新 build dir，或显式
  `cmake -S . -B <dir> -DSLAM_ENABLE_CUDA=ON` 重新配置。

### Runtime config default

- 只使用 `SlamSample/algPara.json`，默认开启：
  - `trackingV3.cudaTsdfSurfaceState.useCudaTsdfSurfaceState=true`
  - `trackingV3.cudaTsdfSurfaceState.useResidentReferenceOutput=true`
  - `trackingV3.cudaTsdfSurfaceState.allowResidentReferenceAsPrimaryTsdf=true`
- 不新增 `backendMode`、环境变量或临时 DLL 复制逻辑。
- `track.use_cuda` 当前没有 Tracking V3 backend owner，不把它改成表面上的默认 GPU 证据。

### Session backend contract

- composition owner 在启动阶段调用现有 CUDA availability/allocation 能力，并只安装一个
  session backend：GPU 或 CPU。
- GPU session：integration、tracking reference 和相关 resident service 全程使用 GPU owner；
  禁止 resident reference 失败后继续落到 CPU tracking map。
- CPU session：只在 CPU-only build、无设备或 GPU backend 启动失败时形成。
- 当前代码与目标 contract 的已知差距：
  - `TrackingV3Runtime` 当前忽略 `cudaTsdfState.ensureAllocated()` 返回状态；
  - `TrackingReferenceSurfaceMapService::acquireReference()` 当前在 resident reference 失败后
    会继续尝试 CPU map；
  - `CudaResidentTrackingMapBackend::support()` 当前固定报告
    `cpuFallbackAvailable=true`。
- 后续实现必须在上述真实 owner 收口，不在每个 caller 增加零散 guard。
- GPU session 运行时失败必须沿现有 `TrackingResult` / lifecycle 错误路径显式结束扫描，
  不能把普通 tracking rejection 误判为 CUDA 故障，也不能触碰 ReLOC internals。

### CPU fallback boundary

- `compiledWithCuda=false`：启动为 CPU session，并记录原因。
- `compiledWithCuda=true` 但没有可用 device：启动为 CPU session，并记录设备探测结果。
- CUDA 初始化/初始 allocation 无法形成可用 backend：启动为 CPU session，并记录状态。
- GPU session 已建立后的显存、kernel、integration 或 reference contract 失败：本次扫描失败，
  不切 CPU。
- 日志至少能 grep 出 `selectedBackend`、`compiledWithCuda`、`available`、`selectedDevice`、
  `startupFallbackReason`、`runtimeFailureStatus` 和最终 backend；不输出逐帧 info spam。

## 优化决策树

先使用现有统计，不预设“慢就是 kernel 慢”：

1. `residentReferencePackSeconds`、`integrationPackSeconds` 占主导
   - 检查重复 host tensor 描述、重复打包和 scratch 生命周期。
   - 只有确认相同 frame/reference 被重复生产，才扩展既有 scratch/cache；不再做无 owner
     证据的小缓存。

2. `residentReferenceTransferSeconds`、`integrationUploadSeconds` 占主导
   - 检查 guide tensor 是否被每次重复上传、resident frame cache 是否命中、输出 readback
     是否确有 CPU consumer。
   - 不为了“零拷贝”把 `PointImage`/`RangeImage` 放回 V3 core，也不直接启动 GPU aligner
     重写；先删除能由现有 residency contract 证明的重复传输。

3. `residentReferenceKernelSeconds`、`integrationKernelSeconds` 占主导
   - 再进入 kernel launch、grid、memory access 和同步点分析。
   - 不通过更改算法 threshold、subsample 或数据集 gate 换速度。

4. CUDA bucket 很小，但 source-neutral runtime 仍高
   - 对照 GPU/CPU A/B、attempt/recovery 数量和公共 pipeline timing。
   - 若 owner 是 attempts、recovery、pipeline 或其他 CPU 路径，登记到独立 tracking 回退
     队列；本专题不以 CUDA 名义修复，也不阻塞默认 GPU 门槛。

5. mesh bucket 占主导
   - 归入 mesh-enabled export 成本专题，不进入 no-mesh tracking-core 结论。

任何优化候选都必须先回答：减少了哪个现存 bucket、删除了哪次重复生产/传输/同步，
以及哪个 owner 的统计能证明；回答不了就不改代码。

## 最小实现步骤

每个代码步骤前继续先追加 `docs/planning/progress.md`，写目标、非目标、触碰文件、退出边界。

### 步骤 0：扩展现有矩阵 runner 的配对重复能力

目标：让同一行严格按 `V3/legacy/V3/legacy` 执行并自动汇总，不创建第二套 runner。

触碰文件：

- `tools/run_slam_sample_dataset_matrix.py`

实现边界：

- 新增 `--repetitions`，默认 `1`，本专题使用 `2`。
- case 顺序为 dataset -> range -> repetition -> mode，保证每行交替。
- `run_results.csv` 增加 `repetition`；每次运行保留独立目录，禁止第二次覆盖第一次。
- 新增配对汇总字段或 CSV：`ratioRun1`、`ratioRun2`、`ratioMean`、`ratioSpread`。
- 历史默认命令和 `--repetitions 1` 输出语义保持兼容。

验证命令：

```powershell
python -m py_compile tools\run_slam_sample_dataset_matrix.py
python tools\run_slam_sample_dataset_matrix.py --help
```

退出边界：focused 一行产生 4 个独立 `returnCode=0` 记录，顺序正确，配对公式与手算一致。

### 步骤 1：建立交替双跑 CUDA 基线

目标：在不暂停 Optuna 的真实后台负载下，建立后续唯一速度基线。

触碰文件：无源码；只生成 `dist/` 结果。

命令骨架：

```powershell
cmake --build dist/build/x64-cuda-p2 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1
python tools\run_slam_sample_dataset_matrix.py `
  --output-root dist\tracking-v3-cuda-paired-baseline-matrix12 `
  --v3-config dist\tracking-v3-cuda-p2-config-2026-07-20\algPara.cuda-v3.json `
  --legacy-config SlamSample\algPara.json `
  --repetitions 2 --timeout-sec 900 --finish-timeout-ms 600000 `
  --legacy-feed-sleep-ms 0 --skip-v3-tsdf-mesh --prune-extra-ply --no-plot
```

必须记录：

- 每行两次 V3 source-neutral、两次 legacy no-feed、`r1/r2/ratioMean/ratioSpread`；
- 12 行 mean、aggregate、max、`<=0.8x` 行数；
- 12 行两轮 CUDA summary 均 `compiledWithCuda=true`、`available=true`、
  `usedForTrackingReference=true`，且没有 CPU fallback。

退出边界：得到可复算的 48-run CSV。若 ratio spread 普遍过大，才进入暂停协议；否则不暂停 Optuna。

### 步骤 2：同 HEAD GPU/CPU A/B 归因

目标：先证明耗时属于 CUDA owner 还是公共 tracking owner，再选优化点。

触碰文件：

- 默认不改源码。
- 在 `dist/` 下生成 GPU-on 和 GPU-off 实验 JSON；两者只允许三个现有
  `trackingV3.cudaTsdfSurfaceState` 布尔字段不同。

执行边界：

- 两组都使用同一个 CUDA-capable `Slam.dll`，不能拿 CPU build 与 CUDA build 直接 A/B。
- 两组都用 V3、no-mesh、source-neutral；不加入 legacy feed 或 export 差异。
- 先对当前接近 `0.8x` 边界和代表性正常行做 focused A/B；结论不一致时再扩到 12 行。
- A/B 是 owner 诊断，不改变步骤 1 的 V3/legacy 验收公式。

提取既有 bucket：

- CUDA state：reference/integration 的 pack、upload/transfer、kernel、attempt、success、fallback；
- map service：update accepted frame、resident reference、acquire reference、CPU tracking-map update；
- pipeline：processed/accepted/rejected、recovery/reloc attempts 与 source-neutral runtime；
- mesh：应为 0 或未执行。

退出边界：每个慢 bucket 都被归类为 CUDA、公共 tracking、mesh 或未解释四者之一；
未解释 bucket 不允许直接进入代码优化。

### 步骤 3：R126 到 HEAD 的 owner 回溯

目标：解释历史速度分布变化，但不要求复制历史代码或逐行恢复 R126 数值。

只读输入：

- `dist/tracking-v3-r126-current-idle-matrix12/run_results.csv`
- `dist/tracking-v3-r110-native-fixed-pointimage-no-copy-matrix12/run_results.csv`
- `dist/tracking-v3-cuda-paired-baseline-matrix12`
- `git log`、`git show`、`git diff 64d12b9..HEAD`

检查顺序：

1. 先比 accepted/rejected/recovery/reloc attempts，识别行为量变化。
2. 再比 CUDA reference/integration attempts 与 fallback，识别 backend 生命周期变化。
3. 再比 pack/transfer/kernel/service buckets，识别每次 attempt 成本变化。
4. 最后才看小缓存、branch 和 copy diff，不从提交标题猜结论。

退出边界：形成“owner -> 新增次数或单次成本 -> 影响行”的证据表。
`bareEquip02_lower 000_300` 和 `bareEquip01_upper 000_300` 若由公共 attempts/recovery 主导，
转入独立 tracking 回退清单，不作为 CUDA 优化目标。

### 步骤 4：只实施排名第一的 CUDA-owned 降耗

目标：一次只删除一个已证实的主要 CUDA 成本，不并行堆叠多个小优化。

可能触碰文件由步骤 2/3 决定，优先 owner 范围：

- `src/TrackingV3/Backend/CudaTsdfSurfaceState.*`
- `src/TrackingV3/Backend/CudaDeviceFrameCache.*`
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.*`
- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.*`
- 对应 `.cu` kernel，仅当 kernelSeconds 明确占主导时触碰。

禁止触碰：

- `src/ReLOC/*` internals；
- `PointImage` / `RangeImage` 进入 V3 core；
- threshold/subsample 试错、数据集分支、额外产品环境变量；
- 没有 bucket 证据的第二层 cache 或 speculative GPU aligner 重写。

最小验证：

```powershell
cmake --build dist/build/x64-cuda-p2 --config Release --target TrackingV3ContractTest SlamSample --parallel 1 -- /p:CL_MPCount=1
dist\bin\Release\TrackingV3ContractTest.exe
```

先跑能够复现该 bucket 的 focused 行，要求目标 bucket 降低且 attempts/有效 pose 不发生
无法解释的变化；随后回到完整交替双跑矩阵。若 bucket 未降，回退该候选方向，不用第二个
微优化掩盖失败。

### 步骤 5：CUDA 效率门槛

完整矩阵继续使用步骤 1 命令口径。通过条件全部满足：

- 计划执行 12 行，每行 `V3/legacy/V3/legacy`；失败只记录并跳过，不自动补齐；
- 12 行均 comparable 时，才对完整矩阵应用以下数值门槛；有失败则报告 incomplete 并停止；
- 12 个最终行 ratio 的算术平均 `<=1.1x`；
- 至少 `6/12` 个最终行 ratio `<=0.8x`；
- 12 行两轮均为 GPU session，无 CPU fallback；
- aggregate、max 和两个明显慢行照常报告，但不是 blocking gate。

到达门槛即停止 CUDA 微优化。没有证据支持的“继续追 R101 0.509x”属于额外目标，
本计划不预先扩张。

### 步骤 6：落地默认 GPU 与 session contract

目标：速度门槛通过后，才改变默认产品行为。

预计触碰文件：

- `CMakeLists.txt`：`SLAM_ENABLE_CUDA` 新配置默认 `ON`。
- `SlamSample/algPara.json`：三个现有 CUDA resident/backend 字段默认 `true`。
- `src/TrackingV3/Runtime/TrackingV3Runtime.*`：检查 allocation 结果并在 composition 时确定
  唯一 session backend。
- `src/TrackingV3/Reference/CudaResidentTrackingMapBackend.*`：backend support 与选中状态一致。
- `src/TrackingV3/Reference/TrackingReferenceSurfaceMapService.*`：GPU session 的 resident
  reference 失败向上传播，不落入 CPU reference。
- `SlamSample/SlamSample.cpp`：只补 session 选择和 fatal CUDA 状态 summary；不增加逐帧日志。
- 现有 Tracking V3 config/resident map contract tests；不新建大型测试框架。

最小 contract：

1. CUDA available + 默认 JSON -> GPU session，CPU fallback path 不被调用。
2. CPU-only build + 默认 JSON -> CPU session，启动成功且原因明确。
3. CUDA build + startup unavailable -> CPU session，原因明确。
4. GPU session + integration/reference backend failure -> 返回失败并终止，不调用 CPU map。
5. 普通 tracking rejection -> 仍是 tracking 结果，不升级为 CUDA fatal。

验证命令：

```powershell
cmake -S . -B dist/build/x64-cuda-default -DCMAKE_BUILD_TYPE=Release
cmake --build dist/build/x64-cuda-default --config Release --target TrackingV3ContractTest SlamSample --parallel 1 -- /p:CL_MPCount=1
dist\bin\Release\TrackingV3ContractTest.exe
dumpbin /dependents dist\bin\Release\Slam.dll

cmake -S . -B dist/build/x64-cpu-explicit -DCMAKE_BUILD_TYPE=Release -DSLAM_ENABLE_CUDA=OFF
cmake --build dist/build/x64-cpu-explicit --config Release --target TrackingV3ContractTest SlamSample --parallel 1 -- /p:CL_MPCount=1
dist\bin\Release\TrackingV3ContractTest.exe
```

退出边界：新 build dir 不传 CUDA 参数即可得到 CUDA-capable DLL；CPU-only 必须显式 OFF；
默认 JSON 不需要临时覆盖即可选择 GPU session；运行时失败不静默 CPU fallback。

### 步骤 7：默认配置下最终 12 组速度矩阵

目标：证明默认行为，而不是证明临时 CUDA config 可用。

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --output-root dist\tracking-v3-default-gpu-paired-matrix12 `
  --legacy-config SlamSample\algPara.json --repetitions 2 `
  --timeout-sec 900 --finish-timeout-ms 600000 --legacy-feed-sleep-ms 0 `
  --skip-v3-tsdf-mesh --prune-extra-ply --no-plot
```

退出边界：不传 `--v3-config` 临时文件，仍满足步骤 5 全部门槛；summary 记录 DLL SHA256、
`cudart64_12.dll` dependency、GPU device 和 session backend。

### 步骤 8：单独评估 mesh-enabled export 成本

目标：测量默认 GPU 下 finish/mesh 成本，但不回写 tracking-core gate。

```powershell
python tools\run_slam_sample_dataset_matrix.py `
  --output-root dist\tracking-v3-default-gpu-mesh-cost-matrix12 `
  --legacy-config SlamSample\algPara.json --repetitions 2 `
  --timeout-sec 900 --finish-timeout-ms 600000 --legacy-feed-sleep-ms 0 `
  --prune-extra-ply --no-plot
```

单独报告：

- process elapsed；
- source-neutral tracking runtime；
- `meshServiceExtractSec`、`meshExportSec`、`meshPcaSummarySec`；
- no-mesh 与 mesh-enabled 的同字段差值。

退出边界：形成 mesh 成本表和后续是否需要 GPU mesh extraction 的独立决策；不因
export-on elapsed 变慢推翻已通过的 CUDA tracking-core 结论。

## 暂停与恢复检查表

仅在交替双跑仍无法解释时使用：

1. 记录当前 Optuna/worker 进程和实验 output root。
2. 执行桌面 `临时暂停.bat`。
3. 等待 8 分钟后再次检查进程、日志或 study 是否停止产生新 trial；未确认暂停则不测试。
4. 使用带 `paused` 标识的新 output root 执行必要矩阵。
5. 测试成功、失败或中断后执行桌面 `resume.bat`。
6. 确认 worker 恢复产生进度，并在 `progress.md` 记录暂停和恢复证据。

## 计划停止条件

- 达到 mean `<=1.1x` 且 `>=6/12 <=0.8x` 后，停止 CUDA 效率微优化并进入默认化。
- A/B 证明主要耗时不在 CUDA owner 时，停止在 CUDA 文件中寻找修复，转独立 tracking 回退。
- 优化导致 attempts、有效 pose 或视觉输出出现无法解释的变化时，停止该候选；不能用速度
  覆盖行为回退。
- 默认化 contract 未能保证 GPU session 不落 CPU 时，不运行最终性能验收。
- mesh 成本只在 tracking-core 与默认化完成后评估。
