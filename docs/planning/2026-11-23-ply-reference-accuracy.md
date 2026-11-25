# 2026-11-23 · 用台扫网格验证回环前后牙面

首次试跑找回了 legacy 脚本，建立了 0–999 源帧常规牙面的台扫基线。随后已将脚本纳入本仓，并取得同病例的局部配对结果：自动图整段仍被门槛拒绝，局部放行的一轮牙面反而变差。实际配对见文末。

## 复用入口

- 历史仓库：D:/code/slam-framework。现有说明见 [Medit Link 精度对齐记录](../../../slam-framework/docs/2026-06-26-medit-link-accuracy-alignment.md)。首次从 Git 提交 84ac69ae765a18f29ed3cec498943ef4655f68f3 提取了 tools/bayes_opt/compare_cloud_to_reference.py 与其依赖 compare_ply_to_reference.py；二者现在已原样纳入本仓 tools/mesh_reference，未改 legacy 工作区。旧 .agents/sripts 版在后续提交 101e384 中移除。
- compare_cloud_to_reference.py：PCA/ICP 刚体配准、双向点到三角面距离、JSON/CSV 与可选热图。独立的 compare_ply_to_reference.py 是历史点云入口，不能把它的点间距离或历史分位数代理当三角面误差。整模自对比的双向 P95 约 2.5 µm；其中包含脚本重新配准时的采样偏差，不能解释为设备重复性。
- 本轮用 [fit_crown_slab.py](../../dist/ply-reference-20261123/fit_crown_slab.py) 检查去底座后的对应关系。脚本提供固定刚体变换的入口，可复用本轮结果而不重新配准。该脚本保存于生成目录；本轮没有改生产代码。

## 输入与配准

| 输入 | 来源 | 顶点 / 三角面 |
| --- | --- | ---: |
| 台扫参考 | D:/Data/台扫数据/260522多个精度对比/锐利度0625.ply | 162,387 / 322,931 |
| 优化前试跑 | [批末组常规 Upper.ply](../../dist/dssi-go-replay1000/retest-20261122/batchEnd/scan-cases/tracking-v3-live_temp/Upper.ply)，原始回放 D:/Data/output2611211535/Upper 源帧 0–999，1,000 帧送入、940 帧接受，使用该病例的标定 | 116,976 / 223,760 |

参考 SHA-256 为 C074EE2E0FE65A72EA80C79555317F58B9FB792F1A77DE914B3FC75A7B641101。回放网格 SHA-256 为 2BA908EFFC36BFC4B916533DD34FFAEC7060533C88AEB2CD907FCA7055ACEFAA。工作目录内的 ASCII 名文件是逐字节复制，便于 Windows 读取。台扫 PLY 头不含单位，按牙弓物理尺寸及固定尺度下的牙位对应采用 mm，未估计缩放。

直接用历史工具整模配准时，台扫端在 2 mm 匹配门槛下的 fitness 只有 0.225，台扫底座与扫描边界把结果混入大量非牙面取样。试跑先按台扫 PCA 高度去掉底座侧：保留三个顶点均在牙冠侧半空间的三角面（189,337 面，具体平面见 JSON）。在固定尺度 1 下用多初值刚体配准；拟合允许剔除部分残差，正式统计则对所列范围内的所有面积采样点计算无符号点到三角面距离，不做统计裁尾。此裁剪仍有牙龈和边缘，不是逐牙标注。

## 优化前的探索性结果

| 方向与范围 | 面积采样数 | P50 | P95 | ≤ 0.50 mm |
| --- | ---: | ---: | ---: | ---: |
| 回放裁剪区 → 台扫裁剪区 | 128,677 | 0.179 mm | 1.346 mm | 76.75% |
| 台扫裁剪区 → 完整回放网格 | 140,000 | 0.387 mm | 2.832 mm | 55.55% |

[咬合面叠图与双向偏差图](../../dist/ply-reference-20261123/crown-fit/alignment-and-distances.png) 上，偏差主要在图左侧后牙和扫描边缘；反向偏差也受覆盖缺失影响。表中最后一列是阈值内近面比例，并不区分形变与漏扫。提供 [距离与刚体 JSON](../../dist/ply-reference-20261123/crown-fit/metrics.json)、[对齐回放网格](../../dist/ply-reference-20261123/crown-fit/scan-aligned.ply) 与 [去底座参考](../../dist/ply-reference-20261123/crown-fit/reference-crown-slab.ply) 供目测。台扫仪标称 10 µm，不能据此推定本次参考网格、配准与区域选择的合成不确定度。

复现命令（PowerShell）：

    Set-Location D:/code/slam-refactor/dist/ply-reference-20261123
    python legacy-84ac69a/tools/bayes_opt/compare_cloud_to_reference.py --source pre_go_1000.ply --reference reference.ply --format json --sigma 0 --output legacy-baseline-raw.json
    python fit_crown_slab.py --source pre_go_1000.ply --reference reference.ply --output crown-fit
    python fit_crown_slab.py --source pre_go_1000.ply --reference reference.ply --use-transform crown-fit/metrics.json --output crown-fit-fixed-check

有同世界坐标的候选网格时，最后一条命令只替换 --source 和 --output 即可检查粗裁剪区变化；需保留同一个参考文件。该命令不替代下述正式的固定牙位试验。实测用冻结变换重复处理同一 PLY，所有距离统计完全一致；平面夹具能读回 0、0.05、0.10 mm 的已知偏移。

## 转入正式前后对照的条件

1. 上次批末组的 UpperbeforePause.ply 与 Upper.ply SHA-256 相同，两者都在求解前导出。[日志第 4248 行](../../dist/dssi-go-replay1000/retest-20261122/batchEnd/run.log#L4248) 显示最大平移 8.393538 mm，超过 5 mm 重融门槛，被 ExcessivePoseDelta 拒绝。不能把两个停扫导出或两次独立回放当作 A/B。
2. 在 SlamSample 冻结一次回放的融合帧 ID、原位姿、图约束和标定。门槛通过后，保持两组的融合帧、权重、体素及 TSDF 后端一致，分别用原位姿和优化位姿独立重融。实时网格发布继续独立验收。
3. 按起扫的稳定牙面定一个刚体坐标基准，必要时先用已知锚点把两个重融结果统一到同一世界坐标。台扫明确圈出对齐牙位与留出的双侧后牙、回环牙位；两份网格用同一基准、同一批台扫面积采样点和同一误差色标。用 P50/P95、双向近面比例检查误差和覆盖，并检查跨弓形变及重访区剖面是否仍双层。不能靠分别全弓最佳配准或删除差区掩盖形变。
4. 本参考可用于该稠密病例的几何对照。后续 groupcoded 稀疏无输入法向仍需用自身采集重验；FCGF 作为候选前端与 legacy GPU 迁移各自保留独立同条件对照。距离测量不需要输入法向；仅配准使用参考三角面法向。

## 已实施：SlamSample 同次回放前后对照

[现有点到面入口](../../tools/compare_mesh_to_reference_open3d.py) 和 [点云入口](../../tools/compare_ply_to_reference.py) 现在指向本仓的 [Plan A 网格实现](../../tools/mesh_reference/compare_cloud_to_reference.py) 和 [点云依赖](../../tools/mesh_reference/compare_ply_to_reference.py)，和 legacy 提交里的两个原文件逐字节一致。

[配对入口](../../tools/compare_go_mesh_pair.py) 读取 SlamSample 的 v3-go-pair 清单。双份网格分别在空的相同 TSDF 中，以同一提交序列和同一融合参数重放所有已接受帧；只有世界位姿不同。任一帧缺失、拒融或位姿图门槛不通过，都不会产生可用配对。另用前 20 个接受帧的原位姿重融配准块。最终刚体变换只在该块上拟合，两个网格共用；首次粗配准允许用预先保存的种子。脚本验证清单状态和帧序，记录前后网格及参考的哈希。

同一批台扫面积样本用来测反向距离；正向按各网格面积采样。留出区排除离配准块 ≤0.75 mm 的区域。局部反向只在优化前离回放 ≤2 mm 的固定台扫样本上统计，其目的为限定本次局部扫过的牙面；全参考与配准区数据也保留在 JSON。P95 和近面率均不裁尾。下面的近面率是台扫样本距离回放网格不超过指定阈值的比例，缺扫和形变都能降低它。

| 同一病例的源帧 / 处理 | 接受帧 | 用边 | 最大平移校正 | 前后网格 |
| --- | ---: | ---: | ---: | --- |
| 0–999，自动图 | 936 | 310 | 9.583 mm | 拒绝 |
| 0–119，起扫短重访，自动图 | 120 | 71 | 6.886 mm | 拒绝 |
| 550–680，后牙重复观测，自动图首跑 | 131 | 98 | 5.582 mm | 拒绝 |
| 550–680，仅保留源帧 614/658 的已验边 | 131 | 1 | 1.442 mm | 配对成功 |
| 550–680，自动图重跑 | 131 | 99 | 4.874 mm | 配对成功 |

三次拒绝均为 ExcessivePoseDelta。普通 v3-smoke 另用原二进制复现了 0–999 的 8.635 mm 阻断。550–680 的不同回放虽都接受了 131 帧，冻结原位姿序列的指纹不同；自动结果可跨过门槛。单边跑里，同一次冻结输入上的原自动图诊断也为 Ready（4.576 mm），但该轮只导出了单边配对。**每行几何结果是各自独立的同次 A/B，行间不能直接归因为删边。**

单边诊断预先选了 [源帧 614 和 658](../../dist/ply-reference-20261123/paired/distal-selected-edge.png)：红点及牙沟可辨认，原有验证器保留 128 对对应，残差 0.085 mm。该诊断隔离其他回环因子，沿用冻结的节点、顺序约束、求解器及原门槛；不改变默认优化逻辑。自动图和单边各自的前后重融都完整积分 131 帧。

| 局部配对 | 留出区 回放→台扫 P50 | 留出区 回放→台扫 P95 | 固定局部参考 台扫→回放 P95 | 固定局部参考 ≤0.50 mm |
| --- | ---: | ---: | ---: | ---: |
| 自动图 | 0.104 → 1.153 mm | 0.228 → 2.176 mm | 1.837 → 2.917 mm | 45.18% → 19.93% |
| 已验单边 | 0.103 → 0.131 mm | 0.240 → 0.281 mm | 1.834 → 1.832 mm | 45.17% → 45.52% |

自动图的 [同一剖面](../../dist/ply-reference-20261123/paired/distal-auto-repeat-0550-0680/accuracy/section.png) 出现额外的表面层，和 [双幅误差图](../../dist/ply-reference-20261123/paired/distal-auto-repeat-0550-0680/accuracy/holdout-deviation.png) 的退化一致。单边也没有一致改善：正向 P95 上升，反向 P95 持平，固定局部参考在 0.10 mm 内的近面率从 16.88% 降到 12.91%。这次后牙片段不支持当前回环已改善几何，更不能放行整弓纠偏。

复跑时每次使用空目录。以下为已跑的自动后牙对照所用的配置和标定；若去掉 '--initial-transform'，工具会先从优化前网格找粗对齐，再只用配准块精配准。

    $repo = 'D:/code/slam-refactor'
    $data = 'D:/Data/output2611211535/Upper'
    $ref = 'D:/Data/台扫数据/260522多个精度对比/锐利度0625.ply'
    $audit = "$repo/dist/ply-reference-20261123/paired"
    $work = "$audit/replay-new"
    $cfg = "$audit/distal-auto-repeat-0550-0680/algPara.json"
    $env:SLAM_SAMPLE_CALIB_PARAMS = "$data/calibParams.yml"
    $env:SLAM_SAMPLE_ENABLE_VTK = '0'
    $env:SLAM_SAMPLE_EXPORT_MESH = '0'
    New-Item -ItemType Directory -Path $work
    Push-Location $work
    & "$repo/dist/bin/Release/SlamSample.exe" $data 550 680 $cfg v3-go-pair plyab_replay 120000
    Pop-Location
    python "$repo/tools/compare_go_mesh_pair.py" --pair "$work/TrackingV3GoPair.json" --reference $ref --initial-transform "$audit/distal-seed.json" --output "$work/accuracy"

单边诊断在 SlamSample 命令的 120000 后附加源帧 614 658，另用空目录。默认不加。Python 需要 NumPy、SciPy、Open3D、Matplotlib。

验证：Release SlamSample 与 TrackingV3ContractTest 构建通过；graph-optimization 合同退出码 0。项目 PLY 脚本整模自比通过；同一真实前网格作为 A/A 时，新脚本每项统计均完全相同；门槛被拒的清单不会产生精度报告。实际产物见 [自动图前后清单](../../dist/ply-reference-20261123/paired/distal-auto-repeat-0550-0680/TrackingV3GoPair.json)、[自动图测量 JSON](../../dist/ply-reference-20261123/paired/distal-auto-repeat-0550-0680/accuracy/metrics.json)、[单边测量 JSON](../../dist/ply-reference-20261123/paired/reviewed-0614-0658/accuracy/metrics.json)、[整段拒绝清单](../../dist/ply-reference-20261123/paired/full-0000-0999/TrackingV3GoPair.json)。本轮证据限于稠密回放和离线重融，未修改 DSSI 部署或稀疏输入、FCGF、GPU 方案。
