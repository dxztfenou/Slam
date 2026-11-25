# Tracking V3 牙弓回环：机制复盘与 GTSAM 实施方案

**结论（2026-11-23）：** 这次跑的是 V3 自研的 `InternalPoseGraph`：它在一批已接受帧上求出一份候选位姿。没有运行 Cartographer，也没有运行 GTSAM/iSAM2。在有台扫对照的后牙片段里，自动图通过了 5 mm 校正量门槛，却把牙面拉成了双层。**用这道门槛判断牙面能否发布，是错的；这个结果没有推翻位姿图路线。** 还需区分三种原因：回环相对位姿量错、同一处重复观测被当成多份独立证据、平移和旋转分开求解。先在同一张图上查清，再实施原定的短段子图方案。

## 当前实际跑了什么

以下以 `slam-refactor` 的 `refactor@8b5eaa7` 加现有工作区诊断改动为准。宿主复测所用 DLL 另有[哈希与日志](2026-11-22-dssi-go-retest1000.md)，二者不混算。

| 环节 | 现有实现 | 对结果的含义 |
| --- | --- | --- |
| 测量两次观测的相对位姿 | 已接受帧是节点。[顺序边](../../src/TrackingV3/Optimization/GraphTypes.cpp#L114)来自连续前端位姿之差；[回环验边](../../src/TrackingV3/Optimization/LoopClosureTypes.cpp#L497)按提交时序从历史锚帧抽候选，在跟踪位姿给出的初值上做单帧对单帧的点到面 ICP。默认每片最多 128 个样点、4 次迭代；对应数和可观测自由度的[最低要求](../../src/TrackingV3/Optimization/LoopClosureTypes.h#L22)各为 1，点到面残差上限 1 mm、对应距离上限 2 mm、Huber 尺度 1 mm。 | 同牙、ICP 残差小，不等于沿牙面滑动和绕法向旋转都测得准。当前两帧的取点都依赖输入法向，也不是新库所需的稀疏输入路径。 |
| 构图与求解 | [组图](../../src/TrackingV3/Optimization/OptimizationScheduler.cpp#L1145)时，顺序边权为 1，通过筛选的回环边取 `0.15 × robustWeight`，每条边对平移、旋转各用同一标量。验边得到的 `6×6` 信息矩阵没有进入求解。[内部求解器](../../src/TrackingV3/Optimization/OptimizationScheduler.cpp#L295)固定首帧，以**原跟踪旋转**将边的平移换到世界系，用 Eigen 稠密 LDLT 解整图平移；再单解旋转，最多 4 轮，每个节点相对原姿态限幅 0.065 rad（约 3.72°），旋转改完不回代平移。 | 这是分两步的批量帧图。位姿矩阵即使合法，也可能在弱方向上被牵动；有旋转校正时，已解的平移不一定再满足同一条相对位姿约束。 |
| 门槛与发布 | `externalSolverInputReady` 表示图满足输入条件；`se3BackendValidationPassed` 检查候选矩阵是否为合法刚体变换。重融另有最大改变量门槛（5 mm / 5°）。[V3 公共请求](../../src/Interface/SlamInterface.cpp#L670)只入队；[批末诊断](../../src/TrackingV3/Runtime/TrackingV3Runtime.cpp#L600)在暂停后复制调度器并求解。[SlamSample 配对导出](../../SlamSample/SlamSample.cpp#L3361)才把同一批帧用两套位姿分别重融。 | 样例配置默认 GO 为 `off`。本次 DSSI 的常规 PLY 在停扫诊断前就已生成。求解成功、离线重融成功、扫描中替换旧牙面，是三个不同的结果；当前还没有完成第三项。 |

**与[此前两种方案](../2026-11-21-realtime-loop-closure-options.md)的关系：** 方案一借鉴 Cartographer 的是短段局部子图。两个独立扫段建可信的跨子图约束，联合优化六自由度，按新位姿重建并替换历史表面。已有帧快照、调度器、候选位姿和离线重融可复用；子图、独立跨段测量、使用方向性信息的联合求解、扫描中安全换版仍未完成。方案二只在这些环节正确、且解图阻塞可见纠偏时，才在产品中用 iSAM2 复用上次分解。DSSI 千帧批末诊断的 14.82 s 中，13.67 s（92.3%）用于延后检索和验边；余下时间也不全是求解。当前没有优先换求解器来提速的依据。 这不妨碍现在用成熟库独立验证旧解。

## 台扫对照说明了什么

病例为 `D:/Data/output2611211535/Upper`，使用该目录的 `calibParams.yml`；参考为 `D:/Data/台扫数据/260522多个精度对比/锐利度0625.ply`。以下为 **SlamSample** 结果。每一行的前后共享接受帧、融合参数和由起扫锚区拟合的刚体变换；测量区不参与锚区精配准。台扫仪标称 10 µm，不能直接作为本次配准、取样和测量的验收容差。

| 源帧与回环策略 | 图的结果 | 相对于原位姿的牙面变化 |
| --- | --- | --- |
| 0–999，自动图 | 936 帧接受、310 条重访边，最大平移 9.583 mm | 超 5 mm，未产生优化后网格；不能报告整段前后精度。DSSI 的 940 帧、8.394 mm 是另一次回放，也被拒。 |
| 550–680，自动图 | 首跑 5.582 mm 被拒；重跑 4.874 mm 放行，前后各融合相同的 131 帧 | 留出区回放→台扫 P95 **0.228 → 2.176 mm**；固定局部台扫样本距回放 ≤0.50 mm 的比例 **45.18% → 19.93%**。[同一剖面](../../dist/ply-reference-20261123/paired/distal-auto-repeat-0550-0680/accuracy/section.png)出现额外一层牙面。 |
| 550–680，仅保留源帧 614/658 的重访边 | [红点和牙沟](../../dist/ply-reference-20261123/paired/distal-selected-edge.png)支持同牙；128 对对应、ICP 残差 0.085 mm。最大校正 1.442 mm，前后各融合 131 帧 | 正向 P95 **0.240 → 0.281 mm**；固定参考的反向 P95 1.834 → 1.832 mm。没有一致改善；已核实牙面身份，未独立核准六自由度测量。 |

自动图和单边行**各自内部**是同一次回放的前后配对，两行的原位姿指纹不同，不能用两行之差证明“删掉其余边就能修好”。测量定义、复跑命令、原始清单和图见[精度报告](2026-11-23-ply-reference-accuracy.md)。

有两个值得先查的线索。对放行轮的[逐边记录](../../dist/ply-reference-20261123/paired/distal-auto-repeat-0550-0680/TrackingV3PoseGraphEdgeDiagnostics.csv)只计入图的 `SurfaceRevisit`：99 条边只连向 **7 个历史锚帧**，其中 **63 条**两端相隔不超过 16 个接受帧。[逐节点位姿](../../dist/ply-reference-20261123/paired/distal-auto-repeat-0550-0680/TrackingV3OptimizedPoseOverlay.csv)中 **85/131** 个旋转校正落在 0.065 rad ± 0.00001。短间隔不等于错牙，触限也不等于限幅是根因。顺序边和回环边的源码表达式均符合 `Zij = Xi⁻¹ Xj`（j 系到 i 系）的约定，现无证据称变换取反；要用非对易旋转夹具验证全链路。

<a id="implementation"></a>

## 实施方案：先分清是回环边错，还是位姿解错

**下一位 agent 只领取 G0。** G0–G3 是同一病例上的离线诊断，G4 才把结论带回子图和产品。当前产品游标仍为 **P0 基线通过，P1 稀疏无输入法向待实施**；P2/P3 的子图方案未完成，P4 有配对工具但几何未过，P5/P6 未验收。下文标为“新增”的文件、命令和阶段都还没有实现。

选 GTSAM 是为了只替换求解环节，能解释实验差异；目前没有 GTSAM 比 Cartographer 更准的实测证据。

| 技术 | 这次用它回答什么 | 实施决定 |
| --- | --- | --- |
| Cartographer | 两段扫描怎样形成子图、怎样找到并验证跨段约束？ | P2 借鉴扫描到子图匹配与独立验边；保留 V3 跟踪和牙科 TSDF。在诊断帧图时不同时换子图或前端。 |
| GTSAM 批量 LM | 给定这批节点与相对位姿，联合求解旋转和平移，牙面是否仍被拉坏？ | G1 直接用 `Pose3` 和 `LevenbergMarquardtOptimizer` 做批量参考解，取代旧计划中的自写 Eigen 参考解。现有 `InternalPoseGraph` 保留为实测基线。 |
| GTSAM iSAM2 | 同一批约束按到达顺序加入，与每个时点的批量解有多大差别？ | G2 使用同一份因子构造代码，离线验证增量更新和撤边。iSAM2 是 GTSAM 中的求解器；它不判断同牙、不重建 TSDF。通过离线对照不等于选为产品后端。 |

### G0 · 从一次 550–680 回放封存输入（已通过）

冻结清单为 `dist/go-compare-1535/frozen/manifest.json`。131 帧一次回放的两套旧解已在独立进程复现，原 RT 全段及起扫锚区 A/A 均逐项相同。命令、退出码和哈希见 [progress.md](progress.md)。

**起点。** [现有单边清单](../../dist/ply-reference-20261123/paired/reviewed-0614-0658/TrackingV3GoPair.json)内，源帧 614/658 对应本轮内部帧号 65/109，接受序列指纹为 `8211024745208032528`。同目录的自动与单边位姿表有完全相同的 131 份原 RT，最大校正分别为 4.576 和 1.442 mm；只导出了单边后网格。不要拼接另一轮自动图。若旧目录缺融合观测或完整因子，按[已有回放命令](2026-11-23-ply-reference-accuracy.md)的配置、随帧标定，在一次新的冻结回放中生成全部对照；新回放独立编号。

**改哪里。** 在 [SlamSample::配对导出及单边分支](../../SlamSample/SlamSample.cpp#L3361)新增诊断模式 `v3-go-freeze`。从同一次接受帧存储和调度器快照取数，保留实际运行的两份旧解。让同一旧求解入口也能在诊断程序中读取反序列化的图，不另写一个“近似旧解”。新增冻结清单如下，写到运行目录，不入 Git：

| 文件 | 后续读者必须能还原的内容 |
| --- | --- |
| `frozen/manifest.json` | 病例、源帧/内部帧/提交序号映射、原 RT、观测文件及哈希、融合顺序与 TSDF 设置、二进制/实际配置/标定哈希，以及图、旧解、锚区的相对路径和指纹。保存可重放的融合输入，或保存能按哈希读回完全相同输入的路径与解码约定；读入时不再跑跟踪。 |
| `frozen/graph.json` | 节点键、初值、固定首锚、每节点先验；每条边的稳定 ID、类型、实际方向、`Zij`、信息矩阵及其坐标系/分量次序/单位、实际标量权重、入图或剔除原因、首次可用的事件序号。顺序边及回环边分别导出；[验边原始字段](../../src/TrackingV3/Optimization/LoopClosureTypes.cpp#L819)和[组图权重](../../src/TrackingV3/Optimization/OptimizationScheduler.cpp#L1145)来自不同位置。另存“仅 614↔658”“全部已用自动边”两个掩码。 |
| `frozen/internal/` | 原 RT 公共前网格、起扫前 20 个接受帧的原位姿锚区网格、旧解两种边策略的位姿、门槛原因及获准的后网格。所有分支用同一帧序、空的同配置 TSDF；观测缺失或拒融不能静默跳过。 |

**交付才可转 G1：** 用新增 `SlamSample --go-check-frozen` 在另一个进程只读冻结包，复现旧解的节点/边数、位姿表与门槛；检查整段输入、锚区和两组原 RT 指纹相同。原 RT 对原 RT 的重复重融须通过 A/A 测量。拒绝组只交原因，没有后网格。缺任一 `Zij`、源帧映射或融合输入就补 G0；不能用优化后 RT 反推测量。保留可复现老结果，即使它很差。

### G1 · 接入 GTSAM 批量解，先用已知答案检验坐标约定

- **依赖与落点。** 当前[顶层构建](../../CMakeLists.txt)未声明 GTSAM，已配置的 `AIDITE_SLAM_THIRDPARTY` 下本次也未找到 GTSAM CMake 配置。新增 `SLAM_BUILD_GTSAM_DIAGNOSTICS`（默认 OFF），只在 ON 时 `find_package(GTSAM CONFIG REQUIRED)`，仅链接新增的 `tests/` 诊断目标 `TrackingV3GtsamReplay`；`Slam.dll`、公共 ABI、GO 默认值不动。首轮固定 [GTSAM 4.2.0，提交 4f66a49](https://github.com/borglab/gtsam/tree/4f66a491ffc83cf092d0d818b11dc35135521612)，记录包哈希、Eigen/Boost 版本、编译选项；Windows 与现有 VS 2022 x64 Release、动态 CRT 匹配。只核实了上游版本与当前依赖目录，尚未在本机编译该包。验 OFF 时原目标可无 GTSAM 构建；ON 缺包明确失败，不降级成旧解后报成功。
- **图合同。** 统一 `Xi=T_world_i`，`Zij=T_i_j`（把 j 系点变到 i 系），残差 `Log(Zij⁻¹ Xi⁻¹ Xj)`。GTSAM 边用 `BetweenFactor<Pose3>`，平移沿用 mm，旋转 rad，切空间顺序 `[ωx,ωy,ωz,vx,vy,vz]`；用夹具确认所锁版本的局部坐标约定。首锚作为已知量固定（与其相连残差代入常值），其他连通分量无锚不输出。首轮仅用已封存的旧标量权重，系数 `w` 对应白化后的平方权重（标准差 `1/√w`），不再叠加鲁棒核。旧解的弱跟踪先验、旋转限幅和分开求解逐项登记；GTSAM 两种解必须共用同一目标函数。旧解差异只能先归到“旧后端整体”，不可直接归因于 LDLT。
- **验收。** 复用[图优化合同](../../tests/TrackingV3GraphOptimizationContract.cpp)，在新增诊断程序内用同一组夹具测 GTSAM：已知平移加绕不同轴的非对易旋转、调换端点并反转测量、无回环连续链、无锚断连。对无噪声双精度夹具，预设相对真值最大误差 ≤0.01 mm、≤0.0001 rad；首锚不动，无回环不产生可发布校正，坏输入记录原因。该数值只检验数学，不代表设备精度。输出每条边求解前后残差、每节点位姿和改变量。未过先查方向、长度单位、首锚和权重，暂停真实病例结论。

### G2 · 用同一建图代码逐批喂给 iSAM2

保留一个 `ISAM2` 实例。按 G0 的事件编号，每批只向 `update(newFactors, newValues)` 提交新增因子和首次出现的键；端点未到先暂存。保留逻辑因子 ID 到 iSAM2 返回槽位的映射，供撤销误闭环；不把整图重复加入，也不用 LM 终态暖启动。若旧批末录制没有真实的因子到达时间，按确定性顺序合成事件流，标“模拟顺序”，不能据此报告实时延迟。

在首个回环、末个回环和撤边后三个检查点，用**同一前缀**重建 G1 批量解对照。撤边后再与从未含该边的批量图比较。保存前缀因子 ID/数量、每节点差值、共同目标函数、单次更新时间及重线性化设置；若额外更新至收敛，单列次数与耗时。已知夹具沿用 G1 容差。实扫对拍另在开跑前登记节点平移/旋转差和共同代价差的容差与来源，报告最大值和 P95；未定容差只报数。两种成熟解不一致，先查重复因子、键映射、撤边、噪声模型与重线性化，不将差异归给牙面观测。

### G3 · 只改位姿重融，靠牙面而非图残差选下一步

| 固定的边 | 旧 `InternalPoseGraph` | GTSAM 批量 LM | GTSAM iSAM2 |
| --- | --- | --- | --- |
| 仅已核实同牙的 614↔658 回环（顺序边保留） | G0 留存 | G1 求解 | G2 求解 |
| 全部自动入图回环（同一批顺序边） | G0 留存 | G1 求解 | G2 求解 |

两行共用**一份原 RT 前网格**，最多六份后网格；同一格不因未过门槛而重跑挑结果。新增 `SlamSample --go-refusion` 从冻结包和位姿表重融，以[已有配对导出](../../SlamSample/SlamSample.cpp#L3361)的清单和网格格式供脚本使用。每个配对目录放同一前网格、锚网格的硬链接或逐字节副本并比哈希；评估脚本只接受本目录的文件名。对每组执行同样的节点/刚体合法性、连通性和 **5 mm / 5°** 门槛；[现有检查](../../src/TrackingV3/Optimization/OptimizationScheduler.cpp#L534)还检查后端枚举，诊断须单独记录真实后端，不能伪装成 `InternalPoseGraph` 绕过。禁止回写前端位姿或 DSSI 地图。

**测量。** 用[台扫对照脚本](../../tools/compare_go_mesh_pair.py)及同一份 `锐利度0625.ply`。由公共锚区只确定一份最终刚体变换；固定测量区、保护牙位、截面、台扫面积样本/种子和统一色标。现有 `--initial-transform` 仅是初值，核对各报告的 `T_source_to_reference`、锚/参考/原网格哈希与固定样本；不一致则停止汇总，先支持读取冻结的测量设置。保存双向点到三角面 P50/P95、固定台扫样本距回放 ≤0.50 mm 的比例、剖面层间距与覆盖，人工检查同一截面。550–680 是**防退化**病例；“纠正分层”另需有优化前双层的阳性重访，加相似异牙和无回环负例。根据独立重复扫描/测量先填写[用例清单](loop-closure-case.example.json)中的最低改善量、保护区退化与覆盖损失预算；资料不足记“待验”，不拿台扫标称 10 µm 作容差。源帧 0–999 待局部对照可解释后再扩展。

**几何放行规则：** 已标注阳性牙位的层间距和留出 P95 改善须超过预登记的最小改善量，防退化片段和保护区的退化、覆盖损失不超各自预算，负例没有错牙校正；保存同尺度剖面供人工确认。只满足图残差下降或两个求解器一致，均不能转入可见发布。

| 实测组合 | 下一步 |
| --- | --- |
| LM 与 iSAM2 在冻结容差内一致，且二者对台扫均优于旧解 | 核对旧解的弱先验、平移/旋转分解和限幅，每次只改变一项；保留获益的批量解作为子图基线。 |
| LM 与 iSAM2 明显不一致 | 回 G2 排实现差异；不能据此选“好看”的网格。 |
| 三者均退化；或单边尚可、全自动普遍退化 | 在独立留出牙沟/视角复验 `Zij`，再对同锚点簇逐簇去边。然后才试方向性信息：把 ICP 世界系左扰动的 Hessian 变换到边的残差坐标系，核对 rad/mm、噪声尺度与秩，弱方向降权或拒绝；同图一次改一项。 |
| 任一组拒绝、独立阳性未改善或保护区超预算 | 记录对应组无可发布结果；固定 5 mm 门槛，保留原版牙面。无参考/标签的场景只报探索结果。 |

### 运行入口与移交

G0 的 `TrackingV3ContractTest.exe --group graph-optimization`、`SlamSample ... v3-go-freeze` 和 `SlamSample --go-check-frozen` 已验证。旧 `v3-go-pair` 与对照脚本的命令、标定与输出见[精度报告](2026-11-23-ply-reference-accuracy.md)。以下 G1–G3 命令仍为待实现接口。路径按本机标准 Release；各命令非零退出即停，拒绝组保留清单和原因。

```powershell
$repo = 'D:/code/slam-refactor'
$bin = "$repo/dist/bin/Release"
$data = 'D:/Data/output2611211535/Upper'
$ref = 'D:/Data/台扫数据/260522多个精度对比/锐利度0625.ply'
$cfg = "$repo/dist/ply-reference-20261123/paired/reviewed-0614-0658/algPara.json"
$out = "$repo/dist/go-compare-1535"  # 本轮空目录；已有证据时另选空目录
$env:SLAM_SAMPLE_CALIB_PARAMS = "$data/calibParams.yml"
$env:SLAM_SAMPLE_ENABLE_VTK = '0'
$env:SLAM_SAMPLE_EXPORT_MESH = '0'

# G0：用现有 Release 构建树；此步无需安装 GTSAM
cmake --build "$repo/dist/build/x64" --config Release --target SlamSample TrackingV3ContractTest
if ($LASTEXITCODE) { throw 'G0: build failed' }
& "$bin/TrackingV3ContractTest.exe" --group graph-optimization
if ($LASTEXITCODE) { throw 'G0: baseline contract failed' }
New-Item -ItemType Directory -Path $out -ErrorAction Stop | Out-Null
Push-Location $out
try {
    & "$bin/SlamSample.exe" $data 550 680 $cfg v3-go-freeze go_1535 120000 614 658
    if ($LASTEXITCODE) { throw 'G0: freeze failed' }
} finally { Pop-Location }
& "$bin/SlamSample.exe" --go-check-frozen "$out/frozen/manifest.json"
if ($LASTEXITCODE) { throw 'G0: frozen replay mismatch' }

# G1/G2：没有匹配包时，从上文固定提交准备独立源码目录；先提供匹配的 x64 Boost。
# 以下三行是可选的制包步骤；$env:GTSAM_SOURCE 指向已核对 HEAD 的源码。
# cmake -S "$env:GTSAM_SOURCE" -B "$out/gtsam-build" -G 'Visual Studio 17 2022' -A x64 "-DCMAKE_INSTALL_PREFIX=$out/gtsam-prefix" -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_POSE3_EXPMAP=ON
# cmake --build "$out/gtsam-build" --config Release --target install
# $env:GTSAM_DIR = (Get-ChildItem -LiteralPath "$out/gtsam-prefix" -Recurse -File -Filter GTSAMConfig.cmake | Select-Object -First 1).DirectoryName
if (-not $env:GTSAM_DIR -or -not (Test-Path -LiteralPath "$env:GTSAM_DIR/GTSAMConfig.cmake")) { throw 'G1: pinned GTSAM package missing' }
cmake -S $repo -B "$repo/dist/build/go-diag" -G 'Visual Studio 17 2022' -A x64 -DSLAM_BUILD_CONTRACT_TESTS=ON -DSLAM_BUILD_GTSAM_DIAGNOSTICS=ON "-DGTSAM_DIR=$env:GTSAM_DIR"
if ($LASTEXITCODE) { throw 'G1: configure failed' }
cmake --build "$repo/dist/build/go-diag" --config Release --target TrackingV3GtsamReplay
if ($LASTEXITCODE) { throw 'G1: build failed' }
& "$bin/TrackingV3GtsamReplay.exe" --self-test
if ($LASTEXITCODE) { throw 'G1/G2: fixture failed' }
& "$bin/TrackingV3GtsamReplay.exe" --case "$out/frozen/manifest.json" --out "$out/solves"
if ($LASTEXITCODE) { throw 'G1/G2: graph replay failed' }

# G3：index.json 列出两种边策略下的旧解、LM 和 iSAM2，含被拒组
& "$bin/SlamSample.exe" --go-refusion "$out/frozen/manifest.json" "$out/solves/index.json" "$out/meshes"
if ($LASTEXITCODE) { throw 'G3: refusion failed' }
# 对每个获准的配对清单运行；此处以自动边批量解为例。
python "$repo/tools/compare_go_mesh_pair.py" --pair "$out/meshes/automatic/lm/TrackingV3GoPair.json" --reference $ref --initial-transform "$repo/dist/ply-reference-20261123/paired/distal-seed.json" --output "$out/accuracy/automatic-lm"
if ($LASTEXITCODE) { throw 'G3: accuracy comparison failed' }
```

每阶段在 [progress.md](progress.md) 留一条：`G号 / 状态 / 病例和冻结包指纹 / 命令及退出码 / 帧与因子计数 / 门槛原因或测量 JSON / 下一项`。原始数据、网格和日志放 `dist/`。G0 交付物可复核后再领取 G1，不以“计划已写”更新实验状态。

### G4 · 从离线结论走到扫描中可见的纠偏

1. **P1/P2：建立可信跨子图边。** 在 [AcceptedFrameStore](../../src/TrackingV3/Commit/AcceptedFrameStore.h) 下游按短扫段封存局部表面、局部位姿及主归属，两个用于验边的窗口不共享原始观测。以相似异牙和无回环直扫检验误接，以另一视角或留出牙面验证同牙测量；用平面或条纹夹具检验弱方向不被当作全约束。同一观测只融合一次；块内已分层先缩短子图或引入块内关键帧。将独立跨段测量送入已验证的 GTSAM 批量解，再用 G3 协议在真实稀疏病例上验 P4。
2. **P5/P6：验证用户看见的变化。** P4 几何通过后，先让 `SlamSample` 在安全点一次替换同版本的历史网格、删除集与显示位姿，补齐尾帧；失败保留上一版。再用隔离部署 `D:/DentalScanner_SlamRefactor_LiveTest_20261121/DentalScanSystem.exe` 自动回放并人工实时扫描：回到同牙时旧层消失、续扫不长回去，暂停/结束后的导出与屏幕同版。记录验证前后的二进制和配置哈希。分段量检索、验边、求解、重融、直到显示的时间；只有解图确实超预算且 iSAM2 保持牙面质量、降低可见延迟，才采用产品增量后端。详细发布/回退条件沿用[实施手册](2026-11-21-realtime-loop-closure-runbook.md)。

实施时保留四项约束：

- [groupcodedmultiline3d](../../../groupcodedmultiline3d/include/groupcoded/Reconstructor.h) 提供变长稀疏 XYZ，不随帧提供法向。异步处理前持有自己的观测；仅点到面 ICP 在目标侧按需局部估法向，显示和目标 TSDF 路径均按无法向验证。
- [legacy FCGF](../../../slam-framework/src/Tracking/FcgfInput.h) 的粗配准/重定位可提供候选和初值。XYZ 的有效性不能沿用“无法向即无效”的旧过滤；匹配结果仍须独立几何验边。
- 对[legacy GPU 实现](../../../slam-framework/src/Tracking/GpuTrackingWorkspace.cu)和 V3 使用同一硬件、同一输入，比误边、几何和含传输/排队的端到端时延。质量保持且确有收益才迁移，否则保留 V3。
- 算法先用 `TrackingV3ContractTest --group graph-optimization`、`SlamSample` 和本仓 PLY 脚本自测；DSSI 验显示、续扫、停扫和导出。
