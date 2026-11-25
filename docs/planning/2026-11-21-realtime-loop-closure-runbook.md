# Tracking V3 实时回环：分阶段实施与验收手册

**交付目标：** 在已有真实牙扫中不依赖输入法向；回到同一牙面时纠正已经融合的历史表面，在相似异牙或无回环扫描中不触发纠正，纠正后能续扫，显示和最终导出一致。先独立验跨子图边，再做批量求图；GTSAM 批量解与 iSAM2 可用已有冻结图做离线对照，只有求解耗时确为瓶颈才考虑接入 iSAM2。[方案取舍](../2026-11-21-realtime-loop-closure-options.md)解释原因，本手册规定实施顺序。

**2026-11-24 执行入口：** 优先使用已有 1535 病例连续帧及其标定，去掉源法向做 P1；不要求新采 groupcoded 或固定点密度。既有 550–680 冻结与 [G0–G3 同图诊断](2026-11-23-go-mechanism-review-and-next-steps.md#implementation)仅用于复用工具和对照，不代替本次无源法向的输入、跟踪或几何验收。游标以[活跃计划](task_plan.md)为准。

## 从哪里开始

1. 读[仓库约定](../../AGENTS.md)、[当前阶段游标](task_plan.md)和 [progress.md](progress.md) 中最新的 `RTLC/P` 记录。开始前记录四库实际 SHA、分支和相关未提交改动；以下命令按 `slam-refactor@b0ec307` 核对，若有变化以当前源码为准。外部三库先只读，优先使用 V3 适配层；勿覆盖并行工作或替换公用 SDK。
2. 一次领取一个阶段：**P0 基线 → P1 稀疏入口 → P2 子图与验边 → P3 批量求图 → P4 诊断重融 → P5 扫描中换版 → P6 宿主验收**。P0 的环境和有序回放通过即可开展 P1。缺真实样本时可开发 P1 合同及 P2–P4 的离线夹具，标记“仅夹具通过”；不能据此放行真实几何、发布或性能验收。P5 并发合同可独立开发，开放可见发布必须等 P4 通过。iSAM2 的离线对照列入诊断；产品是否采用增量解另按 P5 数据决定。
3. 有 `.codegraph/` 的仓库先用 `codegraph explore "<本阶段的符号>"` 核实调用链。**下文标为“新增”的接口、产物和测试均待实现**。产品参数继续走原有 JSON 通道，GO 默认关闭；实验复制配置，不改默认行为。

## P0 · 建立可复跑的基线

| 数据及本机状态（2026-11-21，只核对路径和格式） | 用在哪一步 | 不足以证明什么 |
| --- | --- | --- |
| `D:/Data/output2607291521_castModel_01/Upper`：0..120 各有 `0.exr / 1.exr / 2.png`，病例根目录的 `calibParams.yml` 有 4×4 Q。 | P0 旧格式回放、配置切换及诊断产物演练。 | 没有新单帧契约，也不能据此确认重访牙位。历史 `output2607301352_castModel_01/Upper` 在原路径未找到；167 ↔ 229 是待恢复的历史线索，不能当成此牙模的标签。 |
| `D:/code/groupcodedmultiline3d/build/regression/{crowns_noise,plane,step}/points.csv` 已有。生成方式见 [SDK 回放说明](../../../groupcodedmultiline3d/README.md)，字段见 [CSV 写出](../../../groupcodedmultiline3d/apps/replay/ReplayIO.cpp)。 | P1 点列、投影及所有权；平面、台阶可构造 P2/P4 的退化和已知几何夹具。CSV 有 XYZ、UV、RGB、event_id，整批 burst、标定及采集顺序另存。 | 三个静态模拟场景不是连续扫描；对同一片点云施加已知变换只能检验数学。 |
| `D:/Data/output2611211535/Upper` 已有校正后左相机 XYZ、像素和配套标定，法向另存；其他已有病例按同牙两次独立观测、相似异牙、无回环直扫等实际证据登记，并留出未参与定参的病例或独立回访。 | 1535 用于 P1 真实无输入法向跟踪、后续按实际证据选用正负例。已知实物间距或独立参考扫描用于确认尺度和跨弓形变。 | 单一病例或缺独立标签不能证明错牙率为零或物理精度达标。 |

每个用例复制[用例清单模板](loop-closure-case.example.json)到生成物目录；它是**测试清单，不是运行时配置**。填写 `inputKind`（dense-exr / sparse-sim / sparse-real）、`split`（development / holdout）、颌、源帧范围、输入清单与标定哈希、XYZ 坐标系和单位。真实用例登记两个扫描窗口、标签依据、未参与配准的测量区和非重访保护区；无回环用例可无第二窗口。填写本阶段必需字段后才将 `templateOnly` 置为 false；不适用项在运行记录注明原因。Git 只保留脱敏 case ID 与结论。

**已有命令：** 新开 PowerShell，从仓库根目录执行。P0 已用这些目标生成标准 `dist/bin/Release`；换 checkout 或机器时核对二进制来源，其他 `build/` 的存在不代表当前 Release 合同已通过。

```powershell
Set-Location 'D:/code/slam-refactor'
$ErrorActionPreference = 'Stop'
if (!$env:AIDITE_SLAM_THIRDPARTY -or !(Test-Path -LiteralPath $env:AIDITE_SLAM_THIRDPARTY)) { throw '缺少依赖目录 AIDITE_SLAM_THIRDPARTY' }
cmake -S . -B dist/build/x64 -G 'Visual Studio 17 2022' -A x64 -DSLAM_BUILD_CONTRACT_TESTS=ON
if ($LASTEXITCODE -ne 0) { throw 'configure failed' }
cmake --build dist/build/x64 --config Release --target TrackingV3ContractTest SlamSample
if ($LASTEXITCODE -ne 0) { throw 'build failed' }
$bin = (Resolve-Path 'dist/bin/Release').Path
& (Join-Path $bin 'TrackingV3ContractTest.exe') --group graph-optimization
if ($LASTEXITCODE -ne 0) { throw 'graph contract failed' }
```

同一 shell 运行下面一组，以 `batchEnd` 演练现有 shadow 路径，再用 `off` 跑关闭对照。按仓库约定复用 `current_v3`、`legacy_compare`；保存上一轮摘要与哈希后清理固定目录中的旧生成物，不碰构建目录。命令不会自动删除文件，只认本次启动后写出的产物。

```powershell
$repo = (Get-Location).Path
$caseRoot = 'D:/Data/output2607291521_castModel_01'
$frames = (Resolve-Path (Join-Path $caseRoot 'Upper')).Path
$env:SLAM_SAMPLE_CALIB_PARAMS = (Resolve-Path (Join-Path $caseRoot 'calibParams.yml')).Path
$env:SLAM_SAMPLE_ENABLE_VTK = '0'
$env:SLAM_SAMPLE_EXPORT_MESH = '0'
$work = (New-Item -ItemType Directory -Force -Path (Join-Path $repo 'dist/tracking-v3-smoke40/current_v3')).FullName
$mode = 'batchEnd'
$tag = 'rtlc_p0_1521_' + $mode + '_' + (Get-Date -Format 'yyyyMMdd_HHmmss')
$cfg = Join-Path $work ($tag + '.json')
$j = Get-Content -LiteralPath (Join-Path $repo 'SlamSample/algPara.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$j.trackingV3.globalOptimization.mode = $mode
[IO.File]::WriteAllText($cfg, ($j | ConvertTo-Json -Depth 100), [Text.UTF8Encoding]::new($false))
Get-FileHash -LiteralPath $cfg, $env:SLAM_SAMPLE_CALIB_PARAMS -Algorithm SHA256
Push-Location $work
try {
    & (Join-Path $bin 'SlamSample.exe') $frames 0 120 $cfg v3-smoke $tag 120000
    if ($LASTEXITCODE -ne 0) { throw "SlamSample failed: $tag" }
} finally { Pop-Location }
```

**P0 通过：** Release 合同通过；`off`、`batchEnd` 同数据/标定/前端配置各有运行记录，同模式至少一组重复。核对日志的模式、实际步长、输入数和源帧 ID（本基线 main 为 1；勿用只跑 20 帧的 `v3-smoke20`）。分别报读入、accepted、有世界位姿、实际融合数和缺口。`batchEnd` 的 `TRACKING_V3_POSE_GRAPH_SHADOW_SUMMARY` 和本轮 overlay/边诊断应能解释用边或拒绝原因；若称重融成功，须同时核对 `TRACKING_V3_GO4_SHADOW_REFUSION_SUMMARY` 版本、`exported=true`、`failedFrames=0` 及跳帧原因。无边是有效的基线结果，不是配准通过。做有序数据的 V3/legacy 烟测时，另用同段显式 legacy 配置（`trackingV3.slamInterfaceBackend=legacy`，常规 `finish` 路径）在 `legacy_compare` 核对后端、点面数和 PCA 尺寸；不要用 v3-smoke 充作 legacy。

**几何对照和计时分两轮。** 上面为了演练和计时关闭常规 PLY。若要比较两条链的点面数和 PCA，几何轮两端均设 `$env:SLAM_SAMPLE_EXPORT_MESH='1'`，V3 同时设 `$env:SLAM_SAMPLE_EXPORT_TRACKING_V3_TSDF_MESH='1'`，在各自标签的日志核对 `PLY_EXPORT_SUMMARY file=FinalFusionFront.ply`、非空顶点/面和文件哈希。不得拿 shadow 文件代替 live 输出。计时轮把这两个开关恢复为 `'0'`。

## P1 · 让无输入法向的实际扫描到达 V3

- **落点和交付：** 从 [Reconstructor.h](../../../groupcodedmultiline3d/include/groupcoded/Reconstructor.h)、[SurfaceTensor](../../src/TrackingV3/Surface/SurfaceTensor.h)、[FrameStorage](../../src/TrackingV3/Surface/FrameStorage.h) 和 [BuildTrackingV3Frame](../../src/TrackingV3/Runtime/TrackingV3Runtime.cpp) 开始。新增稀疏入口和 `SlamSample` 原生稀疏回放，二者共用一个构造器，保留原 `InputFrameMat` 语义。使用 packed(N,3) XYZ、UV、可选颜色、自有存储和 event/burst/标定引用，不假定有设备指针、时间戳、置信度或连续深度栅格。过滤后保留索引映射，异步路径不能引用下次 SDK 调用会复用的内存。
- **需要拆开的依赖：** 审计 [OrderedSurfaceAccess](../../src/TrackingV3/Surface/OrderedSurfaceAccess.cpp)、图像域岛滤与质量门槛；不伪造 N×1 深度图或恒定法向。用匹配观测域的标定核查 UV：历史 XYZ 用校正后的 `P_L`；groupcoded CSV 用原左图畸变模型。像素重投影不能单独验证毫米尺度。只有点到面 ICP 可在有足够局部支持的**目标**表面估法向；点图里的 +Z 占位不能被当作可用测量，显示不能因缺 normals 丢帧。
- **验收：** [SurfaceAdapter 合同](../../tests/TrackingV3SurfaceAdapterContract.cpp)（`--group frame-storage`）覆盖无 normals、零点、NaN、重复像素、多 event 和 SDK 源缓冲覆写后读回哈希稳定。模拟 CSV 可回放，旧有序入口不退化。另用带同病例标定的真实连续 XYZ 只读回放，验证 ingress 和 retained 帧不带法向、非起扫世界位姿、失跟区间和按源 ID 读回。合成夹具、注入 RT 或旧有法向诊断不能放行。目标窗口没有可靠位姿时先查入口/前端，不调图权重。

## P2 · 建立子图和可信的跨时间约束

- **落点和交付：** 在 [AcceptedFrameStore](../../src/TrackingV3/Commit/AcceptedFrameStore.h) 下游读取已接受观测，以 [GraphTypes](../../src/TrackingV3/Optimization/GraphTypes.h) 的会话和提交序号关联 `sourceId → submapId → T_submap_frame`。先做短段封存、单一主归属及有界观测缓存；两次独立扫描建两片局部表面，排除共享原始点/相邻窗。扩展 [LoopCueDetector / SurfaceRevisitVerifier](../../src/TrackingV3/Optimization/LoopClosureTypes.cpp)：先有可重复的几何候选，再插拔 FCGF；精验检查双向覆盖、空间分布、留出点残差及退化方向。
- **怎样兼容 legacy：** 读 [FCGF SDK API](../../../slam-framework/src/Tracking/Fcgf/aidite_fcgf/api.h)、[FcgfInput](../../../slam-framework/src/Tracking/FcgfInput.h)、[FcgfCoarseTracker](../../../slam-framework/src/Tracking/FcgfCoarseTracker.h)。从粗配和重定位借候选能力；ReLOC 成功、预测 RT 差或同源 raycast 都不是独立闭环。首版用 host compact XYZ，绕开旧适配层“零法向=无效点”的约定，raycast miss 用独立标记。记录模型/引擎/码本与子图几何版本。缺匹配模型时几何路径仍可运行，FCGF 不作 P2 的硬依赖。
- **验收与分流：** `--group graph-optimization` 新增真回环、相似异牙、单条纹/平面和无回环用例。输出逐候选表：双方窗口/子图、召回来源及排名、独立测量方向、对应数、双向覆盖、残差、可观测方向、接受/拒绝原因。标注正例须在正确窗口产生至少一条精验边；负例集中异牙与无回环误接纳数为 0；退化方向不得产生全秩强边。比较几何与 FCGF 时固定数据和精验器，报 top-K 召回及错边。没有节点回 P1；没召回查检索；候选错牙查精验。
- **离线候选对拍：** `SlamSample --revisit-submaps <frozen-scan.json> <fresh-report.json> [proposals.json]`。可选清单为 `schemaVersion: 1`、`kind: "tracking-v3-xyz-revisit-proposals"`、`frozenManifestSha256` 与 `proposals`。每行含偶数 `anchorSourceId`、`currentSourceId`、查询内 `rank`（1–4）和 4×4 `anchorFrameFromCurrentFrame`（毫米，当前相机到历史相机）。先只在拟合帧上生成并封存候选，再由 Sample 对原提交子图验边。原 RT 继续给留出基线，未提交或属留出集的种子不会进入精验。输出的接受数只计几何；是否离开后返回仍须独立证明，报告不产生入图因子。

## P3 · 用同一张图验证位姿校正

- **落点和交付：** 从 [OptimizationScheduler](../../src/TrackingV3/Optimization/OptimizationScheduler.cpp) 封存节点、顺序边、重访测量、权重、首锚和因子 ID。按[同图实施方案 G1/G2](2026-11-23-go-mechanism-review-and-next-steps.md#implementation)对照 `InternalPoseGraph`、GTSAM `Pose3` 批量 LM，以及按相同因子前缀更新的 iSAM2。子图接入继续使用这一合同：`Xi=T_world_i`、`Zij=T_i_j`、残差 `Log(Zij⁻¹ Xi⁻¹ Xj)`，记录坐标系和 rad/mm。测量的弱方向降权或拒边；无锚分量不发布。
- **验收：** 用含非对易旋转、平移及已知误差的闭环验证方向和尺度，误差须落在事先冻结的数值容差内。反向边、断连、误边撤销、无回环图分别设断言。输出因子残差和逐锚校正；固定输入重复求解，原 accepted pose 和前端 reference 不变。仅矩阵正交或全图 `Ready` 不算通过；实扫图要指出 P2 的目标边以及受它影响的位姿。

## P4 · 只改变位姿，证明双层真的合上

- **落点和交付：** 复用 [ExportTrackingV3Go4ShadowRefusionMesh](../../SlamSample/SlamSample.cpp) 的版本隔离；它现用 [LegacyOctreeTsdfBackend](../../src/TrackingV3/Map/LegacyOctreeTsdfBackend.cpp) 且强制 full 融合，实时 PLY 不是公平的前测。新增配对重放：同一帧序列、采样、权重、体素、截断带及后端，只切换原 RT / P3 校正 RT。不能跳过难帧让 post 变好。
- **稀疏 TSDF：** 从相机沿实测射线累积表面截断带；未观测间隙保持未知，不跨条纹补面或清空体素。先测 [V3 CUDA 积分核](../../src/TrackingV3/Backend/CudaTsdfSurfaceState.cu)，不要把位置积分与仍需要法向的有序引导 raycast 混为一谈。以 CPU 小夹具提供独立射线/体素参考，断言深度符号、表面位置、空白体素和融合权重；记录完全不传 normals 时的实际积分帧数。
- **验收：** 在同一参考坐标与冻结的牙位截面，用留出 ROI 报双层间距（mm）、双向距离 P50/P95、有效覆盖和参与帧哈希；同时报告保护牙位与跨弓标志点距离。`改善 = pre − post`（距离越小越好），`覆盖损失 = pre覆盖率 − post覆盖率`。目标改善须超过冻结的最小改善量，保护区退化和覆盖损失不超预算；负例不得产生错牙校正版。保留配对网格、截面对比和测量 CSV，排除穿插、缺面、错牙。若一块子图内部已经分层，回 P2 缩短封存段或加块内关键帧；刚性移动整块不能修好块内错层。

## P5 · 扫描中换版，保证旧表面消失、尾帧不丢

- **落点和交付：** 让 [TrackingFrameSchedulerWorkflow](../../src/TrackingV3/Workflow/TrackingFrameSchedulerWorkflow.cpp) 只交不可变快照，检索、验边和求解移出接受帧热路径。[TrackingV3Runtime](../../src/TrackingV3/Runtime/TrackingV3Runtime.cpp) 管后台队列与生命周期。首版后台全量重建并在安全点全量替换；正确后才试局部重融。包携带 `session/jaw/baseMapVersion/poseVersion/inputCursor`，一次切换网格、删除集和显示位姿；不能把校正变换塞进扫描头的 RT，不能用源 frameId 代替地图版本。
- **验收：** 在现有 `lifecycle / commit-projection / backend` 合同及 `SlamSample` 长回放注入慢求解、队满、连续两次闭环、尾帧在途、错误撤回、Pause/Stop/Finish 与重启。迟到版不覆盖新版；游标后的帧恰好补齐一次；失败时保持上一完整版本；关 GO 回到基线。若优化脏块，需与全量重融在同一几何容差内，核对旧位置删除和接缝。输出时标、队列高水位以及版本/游标轨迹。
- **GPU 取舍在此决定：** 对照 [V3 设备缓存](../../src/TrackingV3/Backend/CudaDeviceFrameCache.h) 与 [legacy 工作区](../../../slam-framework/src/Tracking/GpuTrackingWorkspace.cu)，不要假设 host 输出可零拷贝。一次替换一个热点，固定硬件、原始帧、有效索引、模型/候选，预热后交错跑 CPU 参考、V3 和借用实现。先比 pose/inlier、错边和 P4 精度，再比传输字节、GPU 排队、峰值显存、前端 P95/P99 与可见校正延迟。若端到端无收益或拖慢前端，保留 V3 并记原因。算法计时关闭显示；`v3-smoke` 达条件仍写 shadow PLY，落盘须单独计时。

## P6 · DSSI 验证库内无法覆盖的显示行为

- **前置：** P4 真实几何和 P5 版本合同已过。在隔离的 DSSI Release 副本记录 exe/DLL/配置哈希，不覆盖公用安装。读 [自动上颌回放](../../../dentalscanserviceinterface/src/Widget.cpp)、[本地读帧](../../../dentalscanserviceinterface/ServiceInterface/src/ScanServiceIo.cpp) 和 [RecevMarchingCubeChunkColorMesh](../../../dentalscanserviceinterface/ServiceInterface/src/ScanServiceRender.cpp)。独立 `DentalScanSystem` 回放会清除上颌历史；`[LocalFrame]` 设置 `onoff=true`、`autoStart.Upper=true`、`imgDir.Upper=<含 Upper 子目录的病例根>`、`start_frame`、`max_frames`。例如源区间 100..200（含两端）设 start_frame=100、max_frames=101：前者是首个源编号，后者是最多推进的源项数（含跳过项），不是末编号或 accepted 数。现有读取缺 `1.exr` 会跳帧，不能替代原生稀疏回放。
- **验收：** 对照 [SLAM chunk 发布](../../src/Interface/SlamInterface.cpp) 与宿主的 full sync / 删除语义。对同一事件记录观测到达、边通过、求解完成、地图就绪、渲染完成；核对慢 UI 期间的在途差量得到补齐，旧牙层已删除，扫描头和模型用同版，续扫不长回旧位置。测切颌、暂停续扫、结束后迟到回调与最终导出。宿主渲染 epoch 不等于算法版本。若只有稠密宿主输入，标“宿主协议通过；稀疏端到端待接入”。两种证据都齐之前保持产品默认关闭。

**产品是否用 iSAM2，由 P5 决定。** 离线增量对照已列入[诊断 G2](2026-11-23-go-mechanism-review-and-next-steps.md#implementation)。在 P5 复用这些因子流，测求解排队、内存、前端 P99 和长闭环从观测到显示的延迟；只有批量解确实超预算、iSAM2 几何与批量解在冻结容差内且可见更新更快，才纳入生产构建与部署，否则保留批量解。

## 判定与交接

- **先冻结标准，再看结果。** P0 记录目标硬件、采集帧周期及产品允许的可见延迟；用独立重复扫描/参考件估计测量重复性，冻结 P4 的 mm 和覆盖容差。数值与来源填入用例清单，不能在留出病例上反复调阈值。性能报告给出帧数、回环事件数和测量窗口，事件太少则列出原始延迟，不宣称 P95 稳定。真值、预算或样本缺失时记“待数据/待预算”，不能将 null 当 0。
- **每个结果可追到观测。** 生成物入 `dist/`，不入 Git。保存 runTag、SHA/工作区差异、二进制/配置/标定哈希、源 ID ↔ accepted ordinal ↔ 子图/版本映射、命令和退出码。P2 加候选/边表；P3 加固定图和 overlay；P4 加 pre/post 指标与配对产物哈希；P5/P6 加版本与时延轨迹。重跑前保留对照，不认上轮遗留 CSV/PLY。
- **状态：** 待执行 / 执行中 / 仅夹具通过 / 通过 / 阻塞。证据齐全才移游标；旧病例缺失而改用另一例，只能验证工具链，须另记 case ID。没有世界位姿 → P1；错牙或无可信边 → P2；位姿图翻转 → P3；网格仍双层 → P4；地图或显示混版 → P5/P6。

每阶段结束，将下列记录追加到 [progress.md](progress.md)，可复用事实记入 [findings.md](findings.md)，再更新 [task_plan.md](task_plan.md) 顶部游标。未执行不是失败，已排队不是已显示。

```text
RTLC/P__ | 状态：__ | case/runTag：__ | 代码/配置/标定：__
改动范围与开关：__；执行命令与退出码：__
输入/接受/有位姿/融合帧数：__；真边/错边/拒绝原因：__
阈值及来源：__；实测：__；证据路径与哈希：__
尚未验证/失败分类：__；回退方法：__；下一位从 [文件::符号] 做 [唯一下一步]：__
```
