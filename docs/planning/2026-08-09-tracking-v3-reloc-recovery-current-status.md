# 2026-08-09 Tracking V3 重定位恢复当前状态

## 当前证据结论

当前产品对外 SLAM 路径是 Tracking V3。本问题不能把 legacy 作为默认产品结论；
legacy 只作为内部诊断对照，用来比较“持续尝试重定位”的算法原则。

原始现场失败由
`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-100311.log`
第二次扫描 session 复现：

- V3 session start：line `1268`，
  `SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start`。
- session frame 范围：`0..298`，共 `299` 帧；解析结果 accepted `207`，
  rejected `92`，last accepted frame `207`。
- frame `206` 在 line `1988` accepted；frame `207` 在 line `1991` accepted。
- frame `208` 在 line `1994` rejected；frame `298` 在 line `2267` 仍 rejected。
- 第二 session 唯一 ReLOC attempt 是 line `2001`：frame `210`，
  `accepted=false`，`stage=frameMesh`，`status=-2`，
  reason `ReLOC current frame has no valid points`，`frameV=0`，
  `frameF=0`，`candidates=0`，`projectionLastFrame=207`。
- Pause mesh 输出在 line `2270`，`integratedFrames=207`，说明 frame `207`
  之后没有融合进输出 mesh。

保存帧诊断支持用户“移回旧区域扫描”的描述，但也说明 frame `210` 本身是差触发帧：

- CSV：
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\geometry_revisit_candidates_2608051004_0_298_baseline.csv`。
- frame `210`：`targetValid=3130`，`targetNormals=18`；best geometric
  candidate 是旧 frame `80`，但 `geomDistance=7.973` 且 `orbGood=0`。
- frame `211`：`targetValid=121184`，`targetNormals=81234`；geometric top-1
  是旧 frame `49`，`geomDistance=0.643`；ORB top-1 是旧 frame `86`，
  `orbGood=154`。
- 后续代表帧也有可解释旧帧候选：frame `220 -> 87`、`240 -> 58`、
  `260 -> 58`、`280 -> 114/115`、`298 -> 115`。

## 已实施切片

第一轮已实施 owner 是 V3 ReLOC workflow 的 retry gate：避免一个低质量帧或一次
失败的 ReLOC attempt 永久封锁同一个 lost-recovery episode 中后续 eligible dense
frame 的重定位尝试。

代码位置：

- `D:\code\slam-refactor\src\TrackingV3\Workflow\ReLOCRecoveryWorkflow.cpp:155`
  到 `214`：持续失败 gate、当前帧质量 gate、allowed/deferred counters。
- `D:\code\slam-refactor\src\TrackingV3\Workflow\ReLOCRecoveryWorkflow.cpp:229`
  到 `233`：仍构造 `ReLOCRequest`，且 `candidateLimit = 1`。
- `D:\code\slam-refactor\src\TrackingV3\Recovery\LegacyFeatureReLOCAdapter.cpp:453`
  到 `459`：当前帧转换为空时仍映射为
  `ReLOC current frame has no valid points`。
- `D:\code\slam-refactor\src\TrackingV3\Recovery\LegacyFeatureReLOCAdapter.cpp:385`
  和 `671`：输出 `fineMovingBoxValid`；字段来源是
  `D:\code\slam-refactor\src\TrackingV3\Align\LegacyIcpReferenceAligner.h:52`，
  填充位置是
  `D:\code\slam-refactor\src\TrackingV3\Align\LegacyIcpReferenceAligner.cpp:227`。
- 合同测试覆盖点在
  `D:\code\slam-refactor\tests\TrackingV3RelocPipelineContract.cpp:964`、
  `1022`、`1063`，分别覆盖 FrameMesh、RaycastReference、FineAlignment 失败后的
  retry 行为。

已记录验证见 `docs\planning\progress.md:3927` 到 `3930`：

- `cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest --parallel 1 -- /p:CL_MPCount=1`
- `dist\bin\Release\TrackingV3ContractTest.exe`
- `cmake --build dist/build/x64 --config Release --target SlamSample --parallel 1 -- /p:CL_MPCount=1`
- touched ReLOC workflow、adapter diagnostic、aligner diagnostic、test、progress
  files 的 `git diff --check` 通过，仅 CRLF warning。

当前同步到下游产品目录的 runtime DLL 与仓库 Release 输出一致：

- `D:\code\slam-refactor\dist\bin\Release\Slam.dll`
- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll`
- SHA256：`E52BA7E8EAB52032F5073E4608ED0189921E99CB99E1E8743A686992A86846B2`

## 产品复跑状态

retry 修复已经改变失败模式：V3 不再卡在“只尝试一次 ReLOC”。现在会持续尝试，
但仍没有恢复 accepted frame。

当前产品日志证据：

- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-112506.log`
  是一次跑到 frame `298` 的 local-frame pass，但没有 `Pause`、mesh 输出和 PLY
  export。它在 line `49` 确认 V3，在 line `556` 到达
  `Reached max frames: 299`；处理 `0..298`，accepted `149`，rejected `150`，
  last accepted `148`，frame `206` 之后 accepted `0`。ReLOC attempts `140`，
  accepted `0`；stage 分布为 `fineAlignment=131`、`coarseAlignment=9`。首次
  attempt 在 line `268`，最后一次 frame `298` attempt 在 line `554`。
- `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-114331.log`
  是当前 hash 的 stop/export 证据，但用户当次实际停在 frame `247`，不是要求的
  完整 `0..298`。它在 line `49` 确认 V3，line `464` pause，line `461` 和
  `465` 输出 mesh `integratedFrames=148`，line `470` 导出 `Upper.ply`。解析
  结果：处理 `0..247`，accepted `149`，rejected `99`，last accepted `148`，
  frame `206` 之后 accepted `0`。ReLOC attempts `94`，accepted `0`；stage 分布
  为 `raycastReference=1`、`coarseAlignment=5`、`fineAlignment=88`。
- `260805-114331.log` 已能定位当前失败层。首次 ReLOC attempt 是 frame `151`，
  line `268`，`stage=raycastReference`，`status=-2`，
  `legacy TSDF raycast reference produced too few valid points`。后续大部分 frame
  进入 FineAlignment 后被 legacy quality checks 拒绝。例如 line `451` frame `244`
  有 `frameV=84268`、`refNativeValid=94753`、`coarsePoseValid=1`，但
  `fineRetVal=7`、`fineOverlap=0.000`、`fineCandidateValid=0`、
  `fineMovingBoxValid=84268`。
- 当前日志目录里时间最新的
  `C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260805-195322.log`
  只在 line `39` 和 `43` 初始化 V3；没有 `TRACKING_V3_INTERFACE_FRAME`，也没有
  ReLOC attempt，不能作为本问题验证日志。

当前结论：原始“一次 ReLOC 后不再尝试”的 trigger 问题已处理，但重定位恢复尚未
解决。当前失败层下沉到 ReLOC adapter 的 candidate/reference/coarse-to-fine handoff：
可以生成 candidate，部分帧 coarse pose 有效，但 legacy fine ICP 以
`RetVal_MULTIPLY_REGIONS(7)` 或 zero usable fine overlap 拒绝。
`fineMovingBoxValid` 诊断显示当前失败不是简单的 `90..115mm` moving box-depth filter
把 moving 点清空。

## 当前单 owner

Owner：`LegacyFeatureReLOCAdapter` pose/reference/coarse-to-fine consistency。

### 2026-08-09 已批准执行切片：位姿链与 fine ICP 退出事实

本切片只补足 adapter 的可观测性，不改变任何重定位接受、候选数量、阈值或
validator 策略。原因是当前产品证据已经排除了“一次失败后不再触发”为主阻断，
但还无法区分 feature pose、raycast pose、particle pose、fine ICP 输入之间的
坐标语义错误与候选本身无几何支撑：

- 完整 local-frame 运行 `260805-112506.log`（line `268..554`）有 `140` 次
  ReLOC attempt，其中 `131` 次进入 `fineAlignment`，但没有 accepted；这不是
  触发频率不足。
- 当前 runtime hash 的 stop/export 运行 `260805-114331.log` 在 line `451`
  显示 frame `244`：`frameV=84268`、`refNativeValid=94753`、
  `coarsePoseValid=1`，但 `fineRetVal=7`、`fineOverlap=0.000`、
  `fineCandidateValid=0`。现有 summary 不能说明这是否为错误的位姿组合。
- 对 `260805-112506.log` 的重解析结果：`131` 个 FineAlignment summary 都是
  `fineRetVal=7`；`127` 个 `fineCorr=0`，仅 frame `167/168/169/205` 有正
  correspondence，且 overlap 都小于 `0.1`。这要求输出 fine ICP 的真实输入和
  退出事实，而不是放宽 `RetVal_MULTIPLY_REGIONS`。
- `LegacyRaycastParticleCoarseAligner.cpp:306-312` 当前把 `coarseCorr` 写成
  `min(fixedValid,movingValid)`，它不是 particle 的真实 correspondence 支撑；
  因此不能用“coarseCorr 很大”证明 particle pose 有效。

**实施内容**

1. 在 `LegacyFeatureReLOCAdapter` 为每个 adapter attempt 记录结构化位姿链：
   feature world pose、实际 raycast world pose、particle relative pose、fine
   initial relative pose、fine result relative pose、重构后的 final world pose，
   并记录组合不变量误差。
2. 在 `LegacyIcpReferenceAligner` 输出 fine ICP 初始与最终 correspondence、
   fixed/moving overlap、residual，以及 `RetVal_MULTIPLY_REGIONS` 的可辨别
   退出原因。`IcpBaseOnCam` 将以只读方式暴露 first-iteration correspondence、
   core return 与 post-check return；若仍无法在 legacy core 内部细分，必须明确
   记录为 `legacyCoreOpaque`，不伪造分类。
3. 把歧义的 `selectedDelta` 拆为仅诊断字段：
   `featureDeltaFromLastAccepted`、`raycastPoseDeltaFromFeature`、
   `particleDeltaFromFeature`、`fineDeltaFromParticle`；保留原字段兼容现有
   CSV/log，但不再将它用作策略判断。
4. 为 `coarseCorr` 增加真实语义字段或明确 `coarseSupportProxy`，避免将
   valid-point 下界误报为 correspondence。
5. 将完整 pose-chain 矩阵写入 `SlamSample` 的离线 Tracking V3 CSV；产品
   local-frame runtime 保留紧凑 info summary，以避免默认日志输出逐候选矩阵。

**明确非目标**

- 不把 legacy 作为产品输出；它只用于对照 `TeethSlam.cpp:2257-2354` 的
  feature -> raycast -> particle -> fine -> world pose 链原则。
- 不改变 `ReLOCRecoveryWorkflow.cpp:232` 的 `candidateLimit=1`，也不修改
  ReLOC 内部 Hough/RANSAC；现有代码中该字段尚未被 adapter 消费，不能作为
  当前失败的已证实根因。
- 不放宽 `LegacyIcpReferenceAligner` quality checks、validator、ReLOC gate 或
  GO 权重，不增加无限 retry，不将 fine failure 直接 accepted。

**本切片退出标准**

1. 合同测试锁住给定 known transform 的 pose composition，且 bad fine candidate
   不会改变 accepted history 或 map。
2. 每个目标 attempt 的 info summary 可以回答 pose chain 是否自洽；完整矩阵仅
   写 CSV/debug 输出，避免默认 info log 逐候选刷屏。
3. `TrackingV3ContractTest`、`SlamSample` Release build 通过，且
   `git diff --check` 无 whitespace error。
4. 只在 source/runtime `Slam.dll` SHA256 一致后，用
   `D:\code\_worktrees\dssi-adapt-res1f\build\Release` 完成同数据 `0..298`
   产品重跑。根据新事实决定下一步：pose/recomposition bug、particle 破坏有效
   feature pose、top-k hypothesis recall，或 raw candidate 无 overlap。

下一步要回答的问题：

为什么产品 run 可以持续看到 dense current frame、dense native reference、部分有效
coarse pose，但最终 `LegacyIcpReferenceAligner` candidate 仍 invalid 或 zero-overlap？

目标：

1. 用当前 hash 完成一次下游产品链复跑：
   `D:\Data\output2608051004_castModel_01\Upper`，frame `0..298`。证据必须包含
   start、frame `298` 或 `Reached max frames: 299`、stop/pause、mesh output、
   `Upper.ply` export、DLL hash。
2. 若完整产品复跑仍失败，只检查 ReLOC adapter handoff 事实：selected candidate
   pose、selected delta、raycast reference pose/source、coarse particle output pose、
   fine ICP input pose、fixed/moving valid counts、correspondence/overlap、
   candidate selection normalization。
3. 只有现有 summary 无法区分 pose 语义错配、reference 错配、candidate quality 失败或
   fine ICP rejection 时，才补最小诊断。

非目标：

- 不把 legacy 结果作为产品默认输出。
- 不放宽 validator、ReLOC gate、GO 权重或 fine ICP quality checks 来制造成功。
- 不改 `candidateLimit`，除非日志证明 top-1 selection 是阻断。
- 不重写 ReLOC internals，除非 adapter 证据证明当前 adapter boundary 暴露不了必要
  candidate facts。

退出标准：

1. 当前 hash 产品复跑记录 accepted/rejected 数、last accepted frame、frame `206` 后
   accepted 数、ReLOC attempted/accepted 数、stage 分布、first/last ReLOC summary、
   mesh `integratedFrames`、`Upper.ply` hash。
2. 如果恢复成功，报告首次恢复帧、恢复后连续 accepted 数、mesh integration count、
   是否有可见或日志化错拼风险。
3. 如果仍失败，报告具体失败层：数据不重合、trigger 未触发、current-frame mesh build、
   candidate generation、candidate selection gate、coarse pose invalid、fine ICP
   rejection，或 final workflow rejection。

## 2026-08-09 Feature-Pose Fine 对照结论

本切片已完成，结论是否定的：不能把 particle coarse 当作本数据的已证实单一
阻断，也不能把 feature ReLOC pose 直接晋升为 V3 恢复候选。

实现保持 V3 adapter 边界和原行为路径：

- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:707-721` 在相同的
  raycast reference 上，以 feature world pose 构造一个只读 fine ICP hypothesis；
  它不写入 `result.candidates`，不参与 workflow 的 candidate selection，也不改变
  accepted history 或 map。
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h:41` 和
  `LegacyFeatureReLOCAdapter.cpp:566` 使用独立的
  `featurePoseFineIcp_`。因此探针不会复用、污染主 particle->fine 路径的
  `legacyIcp_` 实例状态。
- `TRACKING_V3_RELOC_POSE_CHAIN` 只输出紧凑假设事实；
  `SlamSample.cpp:2841-2918` 将 direct hypothesis 的 ret、core/post-check、
  correspondence、residual/overlap 和三组矩阵写入离线 CSV。
- `tests/TrackingV3RelocPipelineContract.cpp:794-805` 锁住其只作为 metrics
  发布：一个可用的 direct diagnostic world pose 不能替代真正的 fine candidate。

有效离线重放（独立 aligner 版本）产物：

- stdout：`D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\reloc_feature_pose_fine_isolated_2608051004_0_298_20260809.stdout.log`。
- runtime log：同目录 `log_reloc_feature_pose_fine_isolated_2608051004_0_298_20260809_` 前缀文件，line `459` 写出 CSV `rows=204`，line `479` 记录
  `runtimeRunSec=282.469`。
- CSV：`D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3ReLOCPoseChainDiagnostics.csv`。
  该 replay 处理 source `0..298`（runtime summary：loaded/processed `299`），
  committed history `82`；它与产品链分叉更早，仍只是 adapter 诊断，不能取代
  产品 `260805-100311.log` 的 `207/92` 基线。

CSV 事实：

- `204` 个 ReLOC row，raw legacy transform count 都是 `1`；其中 FineAlignment
  failure `178`、CoarseAlignment `25`、RaycastReference `1`，ReLOC accepted `0`。
- feature-seeded fine 实际调用 `203` 次，已有质量检查通过 `0` 次；其中 legacy
  core reject `200`，core 成功但 post-check reject `3`。该 hypothesis 首轮
  correspondence 正的次数为 `197/203`，所以失败不是“没有进入 fine ICP”。
- CSV internal frameId `>=208` 的 `84` 次 feature hypothesis 没有一次通过；
  `84/84` 首轮 correspondence 为正，`83` 次死于 core、`1` 次死于 post-check。
- feature pose 与 raycast reference pose 的相对 initial translation 最大仅
  `1.71e-5 mm`；这与先前 pose composition error 小于 `0.01mm` 一致，不能支持
  feature/raycast/fine 坐标组合错误。

`ReLOCRecoveryWorkflow.cpp:232` 虽仍写入 `candidateLimit=1`，但
`LegacyFeatureReLOCAdapter.cpp:459-477` 并未读取该 request field，而是直接使用
`ReLOC::Align()` 返回的 transforms vector 的首个元素。本次 `204/204` 都只返回
一个 raw transform，因此当前没有证据表明调大 `candidateLimit` 会恢复重定位。

下一 owner 是 raw feature candidate 的生成/可信度事实，而不是 particle 参数、
validator 或 fine ICP 门槛。下一切片应先在 ReLOC 内部或其最小导出边界记录
descriptor/Hough/verification support 和实际 transform rank；只有证实存在多个可解释
候选且 top-1 排序阻断时，才设计保守、配置化的 top-k fine evaluation。产品验证仍需
在 source/runtime SHA 一致后由用户手动完成 `0..298` local-frame 扫描。

## 2026-08-09 已执行离线 Pose-Chain 回放与下一诊断步

已归档普通 `SlamInterface` `finish` 回放：

- stdout：`D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\reloc_pose_chain_2608051004_0_298_20260809.stdout.log`。
- runtime log：`D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\log_reloc_pose_chain_2608051004_0_298_20260809_2026-08-09_15-20`。
- 完成 summary：stdout line 末段
  `TRACKING_V3_INTERFACE_SUMMARY stage=Finish ... processed=299 accepted=82 rejected=217 mapFrames=76`；
  last accepted frame `85`，ReLOC `204/0`，FineAlignment `182`、CoarseAlignment
  `22`。该结果比产品早分叉，只能用于 adapter 内部诊断，不能代替产品
  `260805-100311.log` 的 `207/92` 基线。
- 该回放中 `raycastPoseDeltaFromFeatureMm=0`，所有已记录的 fine/final pose
  composition error 小于 `0.01mm`；目前没有证据表明 adapter 在
  feature/raycast/fine 世界坐标组合上出错。

发现的诊断覆盖缺口：

- `TrackingV3ReLOCPoseChainDiagnostics.csv` 由
  `SlamSample.cpp:2830` / `4417` 的 `RunTrackingV3Smoke` 路径写出；普通
  `SlamInterface` `finish` harness 没有 `TrackingFrameSummary` sink，因此本次
  没有 CSV 是预期行为，不应硬接一套不完整的普通路径 writer。
- 所有 fine attempt 仍记录 `fineFirstCorr=-1`。根因是
  `IcpBaseOnCam::realTime_icp_teeth()` 的实际 fine loop 在首轮
  `get_correspond_and_disAvg()` 后没有赋值该只读 snapshot；这不是“首轮零
  correspondence”的证据。

当前执行子步：只在该 loop 的 iteration `0` 写入首轮 correspondence，随后以
显式 `v3-smoke` 重放同一数据生成 CSV。该切片不改变 ReLOC candidateLimit、
trigger、validator、fine ICP quality checks 或 accepted/map 行为；产品验证仍以
`D:\code\_worktrees\dssi-adapt-res1f\build\Release` 的用户驱动 `0..298` 回放为准。

## 2026-08-09 下一切片：Feature-Seeded Fine 只读对照

`D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\TrackingV3ReLOCPoseChainDiagnostics.csv`
有 `194` 次 ReLOC row 和 `174` 次 fine call：`156` 次为
`fineCoreRet=7/finePostCheckRet=7`，但其中 `147` 次首轮 correspondence 为正，
平均 `377`；另有 `17` 次 core 返回 `0` 后被 post-check `7` 拒绝。core-rejected
group 的 `particleDeltaFromFeature` 中位数 `46.630mm`，但 feature/raycast/fine
组合误差低于 `0.01mm`。

`TeethSlam.cpp:2257-2316` 表明 legacy 也采用 feature -> unguided raycast ->
particle -> fine，且当前 V3 particle 的 `interDistance=200`、`interNum=4`、
sample `1500` 保持一致；不能据此直接调粒子参数或判定坐标错误。

下一步是在 `LegacyFeatureReLOCAdapter` 对相同 raycast reference 额外运行一次
以 feature ReLOC world pose 为初值的 fine ICP，并只导出其质量事实。现有 particle-
seeded fine 仍是唯一行为路径；不改 accepted/map、candidateLimit、validator、
ReLOC internals 或任何 quality gate。只有该对照稳定通过现有 gate，才会设计 V3
候选仲裁修复。

### 2026-08-09 Runtime Deployment Readiness

本轮 V3 DLL 已从 `D:\code\slam-refactor\dist\bin\Release\Slam.dll` 同步到
用户指定的 `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Slam.dll`。
同步前确认 `DentalScanSystem` 未运行，原文件备份为
`Slam.dll.before-reloc-feature-pose-fine-20260809-1612`。source/runtime
SHA256 均为 `D7ACB8F87FBB2F0E7536DCE493D6B66E294906E934A3BF360B0749EBA44A67D6`。
下一次用户手动产品 `0..298` 扫描的 `TRACKING_V3_RELOC_POSE_CHAIN` 会包含
`featurePoseFine*` 字段；它们只能判定 candidate/fine basin，不代表 recovery
accepted。

## 2026-08-09 Flag 驱动产品回放结论

此前“产品回放仍需用户手动完成”的状态已被本次自动回放取代。自动化只通过
flag、配置文件和进程启动执行，没有控制鼠标、键盘或窗口：

- 下游目录：`D:\code\_worktrees\dssi-adapt-res1f\build\Release`。
- `D:\code\_worktrees\dssi-adapt-res1f\src\Widget.cpp:125` 增加仅在
  `developer_auto_local_scan.flag` 存在时启用的开发入口；它从
  `ss_config.ini` 读取 `start_frame/max_frames`，等待目标帧提交后调用原有
  `StopScanner -> StopLocalScanner -> PauseSlam`，然后退出。
- flag 已在运行结束后改名为
  `developer_auto_local_scan.flag.disabled-after-260809-163213`，不会影响下一次
  普通启动。
- 本次 V3 source/runtime `Slam.dll` SHA256 仍一致：
  `D7ACB8F87FBB2F0E7536DCE493D6B66E294906E934A3BF360B0749EBA44A67D6`。

产品日志：
`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260809-163213.log`；
归档副本：
`dist/tracking-v3-smoke40/current_v3/product_auto_local_scan_2608051004_0_298_260809-163213.log`，
SHA256 `C0CD5E009345A7ADF4749580F76D0854E1BB42A04AF1C032DB6EA4C3C9CB00D0`。

关键产品事实：

- line `25` 识别 flag；line `49` 确认输入
  `output2608051004_castModel_01/Upper`、`start_frame=0`、`max_frames=299`；
  line `50` 确认 `backend=TrackingV3 stage=Start`。
- 完整处理 frame `0..298`。line `677` summary 为 accepted `173`、
  rejected `126`、mapFrames `172`。当前 local replay 在 frame `148`（line
  `265`）开始第一次丢失，早于原现场日志的 frame `208`；这是产品 local replay
  与原实时 session 的已知差异，不能把两者统计混为同一 baseline。
- ReLOC adapter 从 frame `150`（line `268`）开始持续尝试，共 `117` 次：
  FineAlignment `110`、CoarseAlignment `7`。只有 frame `249` 产生通过现有
  gate 的 selectable fine candidate：line `559` 为 `fineRetVal=0`、
  `fineCandidateValid=1`、residual `0.011049`、overlap `0.338`、
  correspondence `27413`。
- line `561` 的 frame `249` 以 `accepted=true prior=6` 接入 V3；
  `TrackingTypes.h:27-35` 定义 `prior=6` 为 `MotionPriorSource::Reloc`。
  `ReLOCRecoveryWorkflow.cpp:107-128` 从 adapter candidates 选择并归一化候选，
  `280-290` 将 workflow decision 置为 accepted 并写入 Reloc prior。因此本次
  workflow ReLOC 是 attempted `117` / accepted `1`，不能按 adapter 行中的
  预归一化 `accepted=false` 误统计为 `0`。
- frame `249..273` 连续 accepted `25` 帧；frame `274` 再次丢失，直到 frame
  `298` 未发生第二次恢复。相对于要求关注的 frame `206..298`，accepted 为
  `25`，首次恢复 frame `249`，last accepted frame `273`。
- line `663` 到达 `Reached max frames: 299`；line `666/670` 输出 mesh
  `integratedFrames=172`；line `671` PauseSlam；line `675` 导出新的
  `Upper.ply`；line `676` 自动 Stop 完成。

输出 mesh：

- `D:\code\_worktrees\dssi-adapt-res1f\build\Release\Upper.ply`，
  `58,023` vertices / `111,076` faces，SHA256
  `CB9D627EBA3A5B65C02D67FF561B909C69B2041BA64D7B5797B43CCED128A6A8`。
- mesh 是单一连通分量；PCA bbox 为
  `57.876 x 22.631 x 15.082 mm`。与之前 integrated-148 产品 mesh
  `55.412 x 22.180 x 14.974 mm` 相比没有尺寸爆炸或远离主体的第二分量。
- 新 mesh 顶点到旧 mesh 表面的距离中，`96.31% <= 0.2mm`、
  `97.75% <= 1.0mm`；恢复后新增区域占 `>0.2mm` 顶点约 `3.69%`，仍与主体
  连通。投影证据在
  `dist/tracking-v3-smoke40/current_v3/product_reloc_recovery_249_overlay.png`。
  当前没有明显的漂浮、整体重复或 bbox 爆炸错拼迹象；这不是牙位级人工视觉或
  ground-truth 精度验收，不能表述为已经完全排除局部错拼。

### 更新后的单 owner

Owner：`ReLOCRecoveryWorkflow` 最终结果可观测性与同数据复跑稳定性。

本次已经证明 continuous retry 可以在不放宽任何 gate 的情况下，于 frame `249`
找到并接入有效候选。因此暂缓修改 raw candidate rank、`candidateLimit`、particle
参数或 fine/validator 阈值。先完成以下闭环：

1. 新增 workflow 级 `TRACKING_V3_RELOC_WORKFLOW_SUMMARY`，明确记录 attempted、
   accepted、selected source、poseValid、residual、overlap、correspondence 和
   adapter status；保留 adapter 的 candidate-facts 日志，但不再用它统计最终
   accepted。
2. Release contract/build 通过并重新同步相同 V3 DLL 后，再用同一 flag 流程跑
   `0..298`。若再次在不变 gate 下恢复，记录恢复帧的跨运行变化和连续 accepted
   长度；若不恢复，再进入 raw candidate provenance/rank/recall，而不是调阈值。
3. 保留已知边界：local replay 在 frame `148` 提前丢失，且 frame `274` 后第二个
   episode 未恢复。这两点仍需分别归类为产品 replay/live 差异与候选召回稳定性，
   不能用一次 frame `249` 成功掩盖。

## 2026-08-09 第二次同配置自动回放反证

第二次回放已完成，且推翻了“一次 frame 249 恢复即可证明 ReLOC 稳定修复”的结论。
执行仍只使用 `developer_auto_local_scan.flag`、配置文件和 `Start-Process`，没有控制
鼠标、键盘或窗口。运行结束后 flag 已改名为
`developer_auto_local_scan.flag.disabled-after-260809-170722`，当前无启用 flag，
也无 `DentalScanSystem` 进程。

产品日志：
`C:\Users\lenovo\AppData\Roaming\Aidite\DentalScanSystem_log\260809-170722.log`，
SHA256
`6A8741CCAF53ED54B3D7998BBEB14EBDD705560CABACFE0E41A30620DE9E6332`。
本次 source/runtime `Slam.dll` SHA256 均为
`13D36071A088E24AA5F69546D80FA6E4FD7693F6FA1E07D7974694C035DACA0D`。

关键事实：

- line `25` 识别一次性 flag；line `50` 确认产品运行
  `backend=TrackingV3 stage=Start`。
- line `837/839` 证明完整处理 frame `0..298`；line `843/845/849/850`
  证明 Pause、mesh、`Upper.ply` 和自动 Stop 均完成；line `851` summary 为
  processed `299`、accepted `149`、rejected `150`、mapFrames `148`。
- last accepted frame 为 `148`；frame `208..298` accepted `0`。line `840/844`
  mesh 均为 `integratedFrames=148`。
- workflow summary 共 `140` 次，accepted `0`；adapter stage 分布为
  FineAlignment `134`、CoarseAlignment `5`、RaycastReference `1`。line `271`
  是首次 frame `151` 失败，line `835` 是 frame `298` 仍失败，证明 continuous
  retry 正常工作，但没有形成稳定恢复。
- line `265` 的 frame `148` 本次仍 accepted；第一次成功回放同一 line `265`
  则是 frame `148` rejected。两次在 ReLOC 之前已经分叉，导致 retained map、
  projection ordinal 和 feature anchor 不同，不能把差异简单归因于 ReLOC 随机种子。
- frame `249` 对比最直接：成功 run `260809-163213.log:560` 为
  `featureDelta=107.346mm`、`particleDelta=49.033mm`、`fineCoreRet=0`；失败 run
  `260809-170722.log:653-654` 为 `featureDelta=100.474mm`、
  `particleDelta=58.210mm`、`fineCoreRet=7`、workflow `accepted=false`。
  两者 pose composition error 都在微米以下，当前证据不支持通过放宽 fine ICP
  或修正 pose composition 制造成功。
- 新 `Upper.ply` SHA256 为
  `FD5A4ACC8D27B7968BBA0E31118F0BD945247EFE6B8C63ABF9501D4258FDC0A6`；
  它只包含 `integratedFrames=148` 的未恢复结果，不能替代第一次恢复 mesh。

### 当前证据结论与单 owner

结论：continuous retry 已修复“只尝试一次”，workflow 最终结果也已可观测；但同一
保存数据的产品 ReLOC 恢复不可重复，V3 ReLOC 功能仍未完成修复。原现场
`260805-100311.log` 的 `207/299` 基线继续有效，local replay 在 frame `148/149`
附近提前分叉是独立的可比性边界。

Owner：raw feature candidate provenance / recall，只做可观测性闭环：

1. 在 `ReLOC::PrepareRegistration/Align` 输出 map/current feature 数、descriptor 数、
   raw match 数、Hough maxima/support、RANSAC consensus 数与比例、raw transform。
2. 将这些事实接入 V3 adapter summary 和离线 CSV；不改变 detector、matcher、
   Hough、RANSAC、candidate、阈值、validator 或 accepted/map 行为。
3. 检查 `ApplyFlatPointsDetector_tbb()` 的并行收集顺序是否可能改变 feature 顺序，
   先用两次自动产品回放的 raw 诊断证明差异位置，再决定是否修复确定性。
4. 只有证实存在多个有效 raw hypothesis 且当前单一导出丢掉正确候选后，才设计
   配置有界、默认保守的 top-k；`candidateLimit=1` 当前仍未被 adapter 消费，不能
  直接调大。

## 2026-08-11 离线确定性修复与剩余失败层

本轮已经执行两类修复，均不改变 detector/Hough/RANSAC/fine/validator 阈值：

1. src/ReLoc/ReLOC_LRF.cpp：固定 TBB flat-point detector 的输入/输出顺序，并把
   半径查询改为线程本地 KdTree、邻域 id 排序后再累加。
2. src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp：在进入 legacy ReLOC 前
   对 map/current mesh 做 vertex/face canonicalization，避免 TSDF/marching
   cubes 输出顺序改变 feature index。

验证结果：

- git diff --check、Release TrackingV3ContractTest build/exe、Release
  SlamSample build 均通过。
- 仅修 ReLOC_LRF.cpp 后，短跑已让 current frame feature 稳定，但 map feature
  仍漂；加入 adapter mesh canonicalization 后，短双跑
  reloc_canon_short_r1/r2 0..100 的 14 个共同 ReLOC attempt 在 feature
  count/order/set hash、raw match、Hough support、RANSAC consensus/ratio 上全部
  一致，只剩 frame 94 raw matrix 末位浮点打印差异。
- 全段 reloc_canon_full_20260811 0..298 完成，日志为
  D:\code\slam-refactor\log_reloc_canon_full_20260811_2026-08-11_13-47-25.log。
  204 次 ReLOC attempt 覆盖 frame 88..299，其中 frame >=208 为 84 次；
  workflow accepted 0。
- raw ReLOC 层已经不是失败层：所有 204 次都到 stage=transform 且
  rawTransformValid=1；map feature count/hash 全段固定为
  2576 / 7092653595140927367。
- 失败集中在 V3 adapter 后半段：FineAlignment 188、CoarseAlignment 16；
  fine exit 为 legacy core rejected 167、legacy quality-check rejected 21、
  not-run 16。TRACKING_V3_WORLD_POSE_MISSING 仍为 86-299，离线仍未重定位恢复。

当前证据结论：

- 已修复“只尝试一次”和“raw candidate provenance 不稳定”两个问题。
- 现在不能再把失败归因于 ReLOC 未触发、当前帧无点、candidate=0、map feature
  随机漂移或 raw transform 缺失。
- 下一单 owner 是 V3 ReLOC adapter 的 refine/selection 接入：对 frame 209
  （post-206 最强，fine corr 685、overlap 0.250、但 quality-check reject）、
  frame 287，以及 pre-206 control 177/135，逐层比较 raw feature pose、
  forced raycast reference、feature-seeded fine、particle/coarse pose、final fine
  拒绝原因。
- legacy 只作为内部诊断对照：参考它如何在 continuous retry 后接入/校验 ReLOC
  pose，但不能把旧链路结果作为产品默认输出。
- 仍不允许放宽 validator/fine ICP gate 或盲改 candidateLimit。只有证明存在
  被丢弃的正确 raw alternate hypothesis 后，才进入保守 top-k 设计。

## 2026-08-10 Raw 诊断产品复跑与确定性根因

新诊断 DLL source/runtime SHA256 均为
`EE4CCEF9B73E655B45D6ACE7AE96904C0239BFD5FED8E8D87CAAC59E6E448FB3`。
`TrackingV3ContractTest` build/exe、`SlamSample` Release build 均通过；离线
`v3-smoke 0..298` 写出 `204` 行、`224` 列的
`TrackingV3ReLOCPoseChainDiagnostics.csv`，每行都包含有效 raw transform。

两次完全相同的 flag 产品回放：

1. `260810-152056.log`，SHA256
   `5496B7A579AF3E6DD223597FBCD3E0F4CFC97617CD09E28AB507FF26C2465A6E`：
   accepted `182` / rejected `117`，ReLOC workflow `108/2`，在 frame `217`
   和 `256` accepted；frame `206` 后 accepted `33`，范围 `217..231`、
   `256..273`；mesh `integratedFrames=180`；`Upper.ply` SHA256
   `44890F38971914EC786E6E520BCB4463CDD266F91217645E2520BE2974FBC05F`。
2. `260810-152549.log`，SHA256
   `BCA93972830A6F763653484C909FEB7AB055CA59D1FD60DF0252C4414C3C0BDE`：
   accepted `150` / rejected `149`，ReLOC workflow `138/1`，仅 frame `230`
   accepted；frame `206` 后 accepted `1`；mesh `integratedFrames=149`；
   `Upper.ply` SHA256
   `CA8F9F3AABCEDEABD6F32B43A6219C5E3FF77C7FAD54EC770525CCCB932CD4FC`。

关键 raw 对照：

- 两次都在 frame `148` accepted、frame `149` rejected，并在首次 recovery 前有
  `64` 个共同 ReLOC attempt，可直接比较相同输入 frame。
- 这 `64` 个共同 attempt 中：frame feature count `58/64` 不同，frame feature
  order hash `64/64` 不同，frame feature set hash `62/64` 不同；map feature
  count/order/set `64/64` 不同；raw match `64/64`、Hough support `63/64`、
  RANSAC consensus `60/64`、raw transform `64/64` 不同。
- 例如 frame `151`：`260810-152056.log:270` 是 frame features `218`、matches
  `15339`、Hough `84`、consensus `40`；`260810-152549.log:270` 是 features
  `222`、matches `19159`、Hough `78`、consensus `51`，raw transform 完全不同。
- 输入 frame 的 feature set 本应只由保存帧几何决定。相同 frame 的 feature
  count/set/order 大范围变化，已经把首个不稳定层定位到 raw feature detector，
  早于 matcher、Hough、RANSAC、particle 和 fine ICP。

代码证据：`src/ReLoc/ReLOC_LRF.cpp:1275-1323` 的
`ApplyFlatPointsDetector_tbb()` 使用并行写入的 `unordered_map` 生成未排序
`voxelVectors`，再把 `tbb::concurrent_vector` 的完成顺序直接赋给
`vFeaturePointIndexes`。`extractImpl():705-732` 又把该顺序用于第二级 mesh 和最终
feature 索引，导致相同输入的 feature 集合/顺序及后续 transform 摆动。

### 当前单 owner

Owner：`ApplyFlatPointsDetector_tbb()` deterministic canonicalization。

- 对每个 voxel 的 point id 排序；按 voxel key 固定 voxel 顺序；对并行输出的
  best point id 排序后再进入第二级 detector。
- 不改 flatness、半径、覆盖率、matcher、Hough、RANSAC seed/threshold、candidate、
  particle、fine ICP 或 validator。
- 修复后先连续跑两次相同 `v3-smoke`，要求 frame feature count/set/order hash 和
  raw transform 对齐；再连续跑产品 `0..298` 验证恢复帧和 mesh 是否收敛。

## 2026-08-11 one-frame TSDF 当前帧 mesh 修复

新的证据把前一节的失败层继续向后推进：raw ReLOC 已稳定，但 V3 adapter 给
legacy ReLOC 的 current-frame mesh 与 legacy 产品路径语义不一致。

代码证据：

- legacy 路径的 `TeethSLAM::get_frame_meshdata` 会把当前 `PointImage` 先融合进
  one-frame TSDF，再经 Marching Cubes 得到 ReLOC 当前帧 mesh。
- V3 adapter 之前用 ordered `PointImage` 像素邻接直接组三角面片，语义上不是同一个
  ReLOC 输入。
- 本轮在 `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:33` 增加
  `LegacyReLOCFrameMeshBuilder`，在
  `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.cpp:684-720` 先尝试
  `legacyOneFrameTsdf`，必要时才回退 direct frame mesh。
- `src/TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h:23-25` 暴露保守默认：
  `useLegacyOneFrameTsdfFrameMesh=true`、`allowDirectFrameMeshFallback=true`。
- `src/TrackingV3/Runtime/TrackingV3ComponentGraph.cpp:60-63` 把 V3 legacy octree
  TSDF 参数传给 adapter，避免新建第二套运行时配置。

离线复现与验证：

- 数据：`D:\Data\output2608051004_castModel_01\Upper`，source `0..298`。
- 完整离线无导出 run：
  `D:\code\slam-refactor\log_reloc_oneframe_full_20260811_2026-08-11_14-37-43.log`。
- 带 mesh 导出复验 run：
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\log_reloc_oneframe_mesh_20260811_2026-08-11_14-44-07.log`。
- 两轮结果一致：`TrackingV3WorldPoseDiagnostics.csv` 共 `299` 行，唯一
  accepted source 为 `193`，rejected 为 `106`，last accepted source 为
  `298`。
- source `208..298` 中 accepted `70` 帧：
  `211-230;234;237-268;271-272;284-298`；最长连续恢复段为
  `237-268`（32 帧）。
- ReLOC workflow attempted `78`、accepted `7`，接受帧为
  `90;118;123;140;212;235;285`。post-206 ReLOC accepted 为
  `212;235;285`。CSV 证据：
  `dist/tracking-v3-smoke40/current_v3/TrackingV3ReLOCPoseChainDiagnostics.csv:72`,
  `:73`, `:79`。
- post-206 的 `10` 次 ReLOC attempt 全部使用 `frameMeshBuildMode=1`
  （legacy one-frame TSDF），`frameMeshFallbackUsed=0`。之前原始日志的
  `frameV=0/candidates=0` 不再出现。
- log line `302/306/330` 分别记录 frame `212/235/285` 的
  `TRACKING_V3_RELOC_WORKFLOW_SUMMARY accepted=true`；这些是 V3 workflow
  最终接受，不是 legacy 输出。

mesh / 发布风险：

- 导出 PLY：
  `D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3\FinalFusionFront.ply`。
- `PLY_EXPORT_SUMMARY` 在 log line `382` 记录 `65805` vertices、
  `125252` faces、PCA bbox `57.727 x 28.638 x 22.666mm`。
- `TRACKING_V3_TRACKING_REFERENCE_TSDF_SUMMARY` line `381` 记录 tracking
  reference TSDF `frames=179`，`validLeaves=283448`。
- 组件检查显示当前 PLY 有 `520` 个 face 连通分量，主分量
  `58362/65805` vertices（`88.69%`），第二/第三分量分别为
  `3396`（`5.16%`）和 `2221`（`3.38%`）vertices。作为对照，
  `product_partial_integrated148_reference.ply` 与 8 月 10 日两个产品 PLY
  均为单连通分量。
- 抽样近邻距离：当前 mesh 到 integrated-148 参考面 `80.683% <=0.2mm`、
  `86.625% <=1mm`、`88.417% <=2mm`；反向 integrated-148 到当前 mesh
  `99.833% <=2mm`。这说明旧面被当前 mesh 覆盖，但当前 mesh 有约
  `11.6%` 抽样顶点离旧面超过 `2mm`。
- 不能把这些组件直接定性为错拼：本离线 run 在 source `146` 后长时间丢失，
  早于原现场在线日志的 frame `208`，中间连接面缺失会自然制造 detached
  components。也不能反过来说已经排除错拼；当前离线 PLY 只能证明没有
  bbox 爆炸，但还不是产品可发布 mesh 验收。

当前证据结论：

- V3 ReLOC 的“持续触发 + raw candidate 稳定 + 当前帧 mesh 构建”三层已形成
  闭环，post-206 离线恢复成立。
- 本轮没有放宽 ReLOC、fine ICP、validator、GO 权重或 candidateLimit。
- 下一单 owner 不再是 raw ReLOC 或 current mesh，而是恢复后发布/融合安全：
  区分“有效跳回旧区域但离线缺连接面”和“ReLOC 接受导致 detached wrong island”。
  优先增加可观测的 recovery episode / fusion publish 证据，再做产品同路径 flag
  复跑；不要把旧链路作为默认结果。
