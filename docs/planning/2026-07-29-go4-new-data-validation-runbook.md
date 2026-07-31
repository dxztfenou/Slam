# GO-4 新数据验证 Runbook

日期：2026-07-29

目的：在用户解锁/采集新的牙扫数据后，用统一口径判断这组数据是否足以支持进入 GO-4 versioned background refusion implementation。

本文不打开 GO-4，不发布 optimized mesh，不修改 front-end tracking truth / accepted truth / motion prior / live TSDF。它只定义数据到手后的验证入口。

## 输入要求

用户提供新数据时，至少给出：

| 字段 | 必填 | 说明 |
|---|---:|---|
| 数据路径 | 是 | 例如 `D:\Data\...\Upper` 或 `D:\Data\...\Lower` |
| 颌位 | 是 | Upper / Lower |
| 起止帧 | 是 | 可先给全量范围；若不确定，先自动扫描 frame folders |
| 主观回环帧号 | 建议 | 例如“约 420 回到 180 附近” |
| 是否发生 ReLOC | 建议 | 标出大概断连/续连帧号；ReLOC 续连不直接等同 loop edge |
| 回环类型 | 建议 | 同牙同面、同牙不同面、跨几颗牙回到旧区域 |
| 扫描说明 | 建议 | 是否有意识离开旧区域后再回到点云重合区域 |

## 验证流程

### 1. 数据完整性

- 确认编号帧文件夹连续性、起止范围和颌位目录。
- 若存在 texture RT 或前端导出的 RT，先记录 RT 文件路径；RT 是相对首帧的优先证据。
- 不用单段 PLY 非空作为回环证据；PLY 只能作为视觉辅助。

### 2. RT 轨迹回环证据

优先使用 texture/前端导出的 RT：

- 计算非相邻帧之间的 translation distance / rotation distance。
- 排除相邻窗口和 ReLOC 续连窗口。
- 标出 top-N 非相邻近邻对：`queryFrame -> anchorFrame`、距离、时间间隔、是否落在用户标注回环附近。

判定：

- 如果没有非相邻近邻，先判为“数据未证明回环”，不要进入 GO-4。
- 如果近邻只发生在 ReLOC 断连续连附近，先判为“Recovery continuation”，不能当作 surface revisit loop edge。
- 如果近邻落在用户有意识回到旧牙面/旧牙附近的位置，进入 V3 shadow 检查。

### 3. V3 shadow pose graph 检查

运行 V3 batch-end shadow 优化，不打开 refusion / mesh 发布：

```powershell
$runDir = 'D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3'
$exe = 'D:\code\slam-refactor\dist\bin\Release\SlamSample.exe'
$config = Join-Path $runDir 'algPara_go3r_weight015_batchEnd.json'
$data = '<NEW_DATA_UPPER_OR_LOWER_PATH>'
$start = 0
$end = '<END_FRAME>'
$tag = 'go4_candidate_<dataset>_<jaw>_<start>_<end>'
$env:SLAM_SAMPLE_EXPORT_MESH = '0'
$env:SLAM_SAMPLE_ENABLE_VTK = '0'
Push-Location $runDir
& $exe $data $start $end $config v3-smoke $tag 120000 |
    Out-File -LiteralPath (Join-Path $runDir "$tag.stdout.log") -Encoding utf8
Pop-Location
```

抽取 summary：

```powershell
$runDir = 'D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3'
$log = Get-ChildItem -LiteralPath $runDir -Filter 'log_go4_candidate_*.log' |
    Sort-Object LastWriteTime -Descending |
    Select-Object -First 1
Select-String -LiteralPath $log.FullName -Pattern `
    'TRACKING_V3_SURFACE_REVISIT_DIAGNOSTIC_SUMMARY|TRACKING_V3_POSE_GRAPH_SHADOW_SUMMARY|TRACKING_V3_OPTIMIZATION_QUALITY_SUMMARY' |
    ForEach-Object { $_.Line }
```

必须记录：

| 字段 | 来自日志 | 用途 |
|---|---|---|
| `graphAdmissibility` | pose graph summary | Ready / NoUsable / stale 等入口判定 |
| `backend` / `fallbackUsed` | pose graph summary | 是否真实走 `InternalPoseGraph` |
| `externalSolverInputReady` | pose graph summary | 图是否达到 solver 输入条件 |
| `refusionGate` | pose graph summary | 是否被 no-edge / excessive delta / 未验证 SE(3) gate 拦住 |
| `resultSurfaceEdges` / `overlayUsedSurfaceEdges` | pose graph summary | 是否真的有 usable surface revisit edge |
| `resultChangedPoses` | pose graph summary | 是否产生 shadow RT 改动 |
| `resultPoseDeltaMaxMm` | pose graph summary | 是否触发平移安全边界 |
| `resultPoseRotationDeltaMaxRad` | pose graph summary | 是否触发旋转安全边界 |
| rejected / switched counts | diagnostic + summary | 坏边是否可解释 |

### 4. 可视化辅助

只有 shadow 检查接近 GO-4 条件时，才打开 mesh/PLY 视觉辅助：

- 目的：确认结果不是“所有帧叠加点云 / layer cake”。
- 不能用 PLY 非空替代 graph gate。
- 必要时和 legacy 同段输出做 PCA bbox / 视觉对比。

## GO-4 pass / blocked 判定

可以建议进入 GO-4 implementation 的最低条件：

| 条件 | 要求 |
|---|---|
| 图入口 | `graphAdmissibility=Ready` |
| backend | `backend=InternalPoseGraph` 且 `fallbackUsed=false` |
| solver 输入 | `externalSolverInputReady=true` |
| surface edges | 至少存在可解释的 used surface revisit edge；不能是纯 no-edge |
| pose delta | 不触发 `ExcessivePoseDelta` |
| RT 审计 | changed poses 有优化前/后 RT delta 证据 |
| 坏边处理 | rejected/switched reason 可解释，不能由单条坏边拉坏整图 |
| 版本隔离 | 后续 GO-4 只能发布独立 globalVersion，不能回写前端 truth |

保持 GO-4 blocked 的典型原因：

| 阻断原因 | 解释 | 下一步 |
|---|---|---|
| `NoUsableSurfaceRevisitEdges` | 数据或 verifier 未形成 usable loop edge | 等新数据或只补最小诊断 |
| `ExcessivePoseDelta` | 优化拉动超过安全边界 | 不 refusion；检查 edge mismatch / 旋转约束 |
| `fallbackUsed=true` | 没走真实 InternalPoseGraph | 检查 graph admissibility / backend gate |
| changed poses 为 0 | 没有实际优化效果 | 不进入 GO-4 |
| RT 近邻只对应 ReLOC | 是续连，不是 surface revisit loop | 标注为 Recovery continuation |
| mesh 视觉退化 | 点云叠层或覆盖退化 | 不发布 optimized mesh |
| 数据证据不足 | 用户标注回环不明确或 RT/点云不支持 | 等新数据 |

## 输出模板

每组新数据验证后，在 `docs/planning/progress.md` 追加一段：

```markdown
## 新数据 GO-4 候选验证：<dataset>/<jaw>/<range>

- 数据路径：
- 用户标注回环：
- 是否发生 ReLOC：
- RT 非相邻近邻证据：
- V3 shadow summary：
  - graphAdmissibility：
  - backend / fallback：
  - externalSolverInputReady：
  - refusionGate：
  - used surface edges：
  - changed poses：
  - delta avg/max：
  - rotation avg/max：
- 视觉辅助：
- 判定：GO-4 candidate / GO-4 blocked
- blocked 原因：
- 下一步：
```
