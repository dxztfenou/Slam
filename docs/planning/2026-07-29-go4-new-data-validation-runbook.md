# GO-4 新数据验证 Runbook

日期：2026-07-29

目的：在用户解锁/采集新的牙扫数据后，用统一口径判断这组数据是否足以支持进入 GO-4 versioned background refusion implementation。

本文不打开 GO-4，不发布 optimized mesh，不修改 front-end tracking truth / accepted truth / motion prior / live TSDF。它只定义数据到手后的验证入口。

## 2026-08-01 可实施性审计修正

本次审计后，本文按以下口径执行；若后文旧描述与本节冲突，以本节为准：

- 本文是 gate runbook，不是 GO-4A 开工许可。当前最新基线只证明 smoke 分支可复现，尚未证明有可消费的 usable overlay。
- 当前 `D:\Data\output2607301352_castModel_01\Upper 0..120` 的稳定结果是 `34/121` visible world poses，missing 为 `5;21;35;37-120`。用户决定可暂缓的是局部 `37-40` 缺口，不是 `37-120` 长缺口；长缺口仍是 GO-4A 的硬阻断。
- `trackingV3.globalOptimization.mode` 已经可 JSON 参数化，默认 `off`；`batchEnd` / `continuous` / `continuousAndBatchEnd` 已有配置合同覆盖。后续任务是验证和部署该开关，不是重新实现配置路径。
- 现有代码中 `InternalPoseGraph` 即使成功求解，也会因 `Se3BackendNotValidated` 保持 `refusionReady=false`。因此 LP4 之前必须先完成显式 SE(3) backend validation gate；不能把 `Se3BackendNotValidated` 当作可发布 mesh 的通过态。
- `SlamSample` 的 Tracking V3 smoke 会覆盖标准 CSV 文件名。每次复跑后必须立即归档 `TrackingV3*Diagnostics.csv`、overlay/edge CSV 和 stdout/log，否则无法比较两次复跑。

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

最小可复现检查：

~~~powershell
$data = '<NEW_DATA_UPPER_OR_LOWER_PATH>'
$frames = Get-ChildItem -LiteralPath $data -Directory |
    Where-Object { $_.Name -match '^\d+$' } |
    ForEach-Object { [int]$_.Name } |
    Sort-Object
$textureRt = Join-Path $data 'texture'
$rtCount = if (Test-Path $textureRt) {
    (Get-ChildItem -LiteralPath $textureRt -Filter '*.txt' -File).Count
} else { 0 }
"frames=$($frames.Count) first=$($frames[0]) last=$($frames[-1]) textureRt=$rtCount"
~~~

### 2. RT 轨迹回环证据

优先使用 texture/前端导出的 RT：

- 计算非相邻帧之间的 translation distance / rotation distance。
- 排除相邻窗口和 ReLOC 续连窗口。
- 标出 top-N 非相邻近邻对：`queryFrame -> anchorFrame`、距离、时间间隔、是否落在用户标注回环附近。

判定：

- 如果没有非相邻近邻，先判为“数据未证明回环”，不要进入 GO-4。
- 如果近邻只发生在 ReLOC 断连续连附近，先判为“Recovery continuation”，不能当作 surface revisit loop edge。
- 如果近邻落在用户有意识回到旧牙面/旧牙附近的位置，进入 V3 shadow 检查。

临时 RT 近邻表不用新增仓库脚本，直接用标准库 Python 跑：

~~~powershell
$env:GO4_RT_DIR = '<NEW_DATA_UPPER_OR_LOWER_PATH>\texture'
$env:GO4_MIN_GAP = '40'
$env:GO4_TOPN = '30'
@'
import math, os
from pathlib import Path

def read_rt(path):
    rows = []
    for line in path.read_text(encoding='utf-8').splitlines():
        vals = [float(x) for x in line.split()]
        if vals:
            rows.append(vals)
    return rows if len(rows) >= 4 else None

def tdist(a, b):
    return math.sqrt(sum((a[i][3] - b[i][3]) ** 2 for i in range(3)))

def rdist(a, b):
    tr = sum(sum(a[k][i] * b[k][i] for k in range(3)) for i in range(3))
    c = max(-1.0, min(1.0, (tr - 1.0) * 0.5))
    return math.degrees(math.acos(c))

root = Path(os.environ['GO4_RT_DIR'])
min_gap = int(os.environ.get('GO4_MIN_GAP', '40'))
topn = int(os.environ.get('GO4_TOPN', '30'))
poses = []
for p in root.glob('*.txt'):
    if not p.stem.isdigit():
        continue
    rt = read_rt(p)
    if rt:
        poses.append((int(p.stem), rt))
poses.sort()
pairs = []
for i, (fi, ri) in enumerate(poses):
    for fj, rj in poses[:i]:
        gap = fi - fj
        if gap < min_gap:
            continue
        pairs.append((tdist(ri, rj), rdist(ri, rj), fi, fj, gap))
for d, deg, fi, fj, gap in sorted(pairs)[:topn]:
    print(f'{fi}->{fj} gap={gap} transMm={d:.3f} rotDeg={deg:.3f}')
'@ | python -
~~~

### 3. V3 shadow pose graph 检查

运行 V3 batch-end shadow 优化，不打开 refusion / mesh 发布：

```powershell
$runDir = 'D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3'
$exe = 'D:\code\slam-refactor\dist\bin\Release\SlamSample.exe'
$config = Join-Path $runDir 'algPara_go3r_weight015_batchEnd.json'
$data = '<NEW_DATA_UPPER_OR_LOWER_PATH>'
$start = 0
$end = '<END_FRAME>'
$tag = 'go4_candidate_<dataset>_<jaw>_<start>_<end>_r1'
$env:SLAM_SAMPLE_EXPORT_MESH = '0'
$env:SLAM_SAMPLE_ENABLE_VTK = '0'
Push-Location $runDir
& $exe $data $start $end $config v3-smoke $tag 120000 |
    Out-File -LiteralPath (Join-Path $runDir "$tag.stdout.log") -Encoding utf8
foreach ($name in @(
    'TrackingV3PoseDiagnostics.csv',
    'TrackingV3WorldPoseDiagnostics.csv',
    'TrackingV3WorldPoses.txt',
    'TrackingV3ReferenceDiagnostics.csv',
    'TrackingV3OptimizedPoseOverlay.csv',
    'TrackingV3PoseGraphEdgeDiagnostics.csv')) {
    $src = Join-Path $runDir $name
    if (Test-Path $src) {
        $dst = Join-Path $runDir (($name -replace '\.csv$', "_$tag.csv") -replace '\.txt$', "_$tag.txt")
        Copy-Item -LiteralPath $src -Destination $dst -Force
    }
}
Pop-Location
```

抽取 summary：

```powershell
$runDir = 'D:\code\slam-refactor\dist\tracking-v3-smoke40\current_v3'
$tag = 'go4_candidate_<dataset>_<jaw>_<start>_<end>'
$log = Get-ChildItem -LiteralPath $runDir -Filter "log_${tag}_*" |
    Sort-Object LastWriteTime -Descending |
    Select-Object -First 1
$summarySource = if ($log) {
    $log.FullName
} else {
    Join-Path $runDir "$tag.stdout.log"
}
Select-String -LiteralPath $summarySource -Pattern `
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

### 5. 前端可达性 fallback 诊断

当 GO-4 gate 因 world pose / usable edge 不足 blocked 时，先抽取
`TrackingV3PoseDiagnostics.csv` 的早期断点，不直接调 GO/refusion 参数：

```powershell
$env:GO4_POSE_CSV = Join-Path $runDir "TrackingV3PoseDiagnostics_$tag.csv"
@'
import csv
import os
from pathlib import Path
p = Path(os.environ['GO4_POSE_CSV'])
rows = list(csv.DictReader(p.open(newline='', encoding='utf-8-sig')))
for source in range(35, 51):
    matches = [r for r in rows if r.get('sourceIndex') == str(source)]
    if not matches:
        continue
    r = matches[-1]
    print(source, r['frameId'], r['frameSummaryAccepted'],
          r['frameSummaryDecisionReason'],
          r['frameSummaryPrimaryAttemptDecisionReason'],
          r['frameSummaryRecoveryNoWorkReasonName'],
          r['frameSummarySelectedAlignmentCandidateSource'],
          r.get('frameSummarySelectedAlignmentCandidateStatus', ''),
          r.get('frameSummarySelectedAlignmentCandidatePoseValid', ''),
          r['frameSummarySelectedAlignmentCandidateUpdateMm'],
          r.get('frameSummarySelectedAlignmentCandidateStepFromLastAcceptedMm', ''),
          r['residual'], r['overlap'], r['correspondenceCount'])
'@ | python -
```

重点字段：

| 字段 | 用途 |
|---|---|
| `frameSummarySelectedAlignmentCandidateStatus` | 区分真可用候选与失败诊断载荷 |
| `frameSummarySelectedAlignmentCandidatePoseValid` | 避免把 invalid fallback 当成 selector 接受 |
| `frameSummarySelectedAlignmentCandidateUpdateMm/Rad` | 判断 fine alignment 自身 update 是否过大 |
| `frameSummarySelectedAlignmentCandidateStepFromLastAcceptedMm/Rad` | 判断候选相对 accepted anchor 是否已污染/跳齿 |
| `frameSummaryPrimaryAttemptDecisionReason` | 定位 validator 首个拒绝 gate |
| `frameSummaryRecoveryNoWorkReasonName` | 区分“候选被拒”与 same-anchor recovery deferred |
| `frameSummaryStatePromotionDeferred` | 区分 pending recovery 与常规 accepted；若后续 `currentFrameConfirmsPendingRecovery=1` 确认了该 pending frame，可作为 `v3-provisional-confirmed` 诊断 pose，否则不能计入 GO graph node |

当前 260729 新数据的示例结论：

- `output2607291530_castModel_02/Upper 0..40`：source `11` 为 `LargeJump`，source `12` 为 `HighResidual`，source `13+` 才进入 `lostRecoveryEscalationDeferred`。
- source `16/17` 形态的 `selected status=-1 / fit=-1` 是无可用候选时的失败载荷，不是可发布候选。
- 后续行为 owner 应围绕 bridge candidate 的 provisional / delayed promotion，而不是放宽 validator、增加同 anchor retry 或调整 GO 权重。

已验证的 delayed confirmation retention 只能视为前端可达性缓解：

- pending recovery 首帧确认失败后最多保留到 `gap=2`，`gap=3` 自动丢弃；它不改变 validator / ReLOC / GO / TSDF。
- `output2607291530_castModel_02/Upper 0..40` 从 `7/41` 提升到 `9/41` world poses。
- `output2607291530_castModel_02/Upper 0..120` 仍为 `9/121` world poses，且 `NoUsableSurfaceRevisitEdges` / `changedPoses=0`；不能因此进入 GO-4A。
- 不要只看 `frameSummaryAcceptedRecordCommitted=1`：如果同时 `frameSummaryStatePromotionDeferred=1` 且没有后续 confirmation，该帧只是未确认 pending recovery，不应进入可见 world poses / GO graph；若后续确认，`TrackingV3WorldPoseDiagnostics.csv` 应标记为 `v3-provisional-confirmed`。
- 下一步仍应查 source `12` 延迟确认成功后的 reference / aligner continuity，而不是放宽 validator 或调 GO 权重。

当前 `output2607301352_castModel_01` 最新备份数据的示例结论：

- `D:\Data\output2607301352_castModel_01\Upper` 全量 `0..923`：数字帧 `924` 个，texture RT `799` 个，说明产品导出路径后段仍有大量 RT。
- source `35..45` 附近 RT 连续存在，邻帧 step 大多为 `0.5..3.4mm`；数据本身不能被判为“37 后断跟踪”。
- 当前 repo V3 smoke 曾在同一 `0..120` 上有强摆动：`mode=off` / `batchEnd`、prefetch / retained 下可从 `19/121` 到 `105/121` graph-visible world poses；修复 stale particle residual 与 confirmed-provisional 诊断后，DSSI Release config 复跑收敛到 `34/121`、`35/121`，但主断点仍在 source `36/37` 后。
- 因此这组数据应作为当前优先基准，但 GO-4A 判定前必须同时满足 repeatability gate 与 usable-overlay gate：同一 config / 同一 input mode 至少连续两次得到同类 world-pose 覆盖和相同主断点，并且有可解释的 usable surface revisit edge。
- 在 repeatability gate 之前，不要用单次 `batchEnd 0..923` 结果判定最新数据 blocked，也不要放宽 validator 或调 GO 参数。

## GO-4 gate ladder

后续不再用一个“GO-4 pass”混合所有语义，分四级 gate：

| Gate | 可进入的工作 | 最低条件 | 失败时下一步 |
|---|---|---|---|
| G0 repeatability | 继续诊断前端和 graph gate | 同一数据、同一 config、同一 input mode 至少两次复跑，visible count、missing ranges、provisional-confirmed count 和 graph nodes 完全一致 | 先修复非确定性，不评价 GO |
| G1 usable overlay | LP3 hardening / SE(3) validation | `graphAdmissibility=Ready`、`backend=InternalPoseGraph`、`fallbackUsed=false`、`externalSolverInputReady=true`、used surface edge > 0、changed poses > 0、delta 未 excessive | 回到 LP1/LP2，不做 refusion |
| G2 diagnostic refusion | LP4 versioned diagnostic mesh dry-run | G1 通过，且代码已把 `Se3BackendNotValidated` 转为显式 validation pass/fail；只有 `refusionGate=Ready` 才能生成诊断 mesh version | 补 SE(3) validation gate 或保持 blocked |
| G3 product publish | DSSI 可配置发布路径 | LP4/LP5 证明 pre/post mesh 改善裂缝且不退化，版本/回滚/默认关闭策略验证通过 | 只保留 shadow/diagnostic，不发布 optimized mesh |

保持 blocked 的典型原因：

| 阻断原因 | 解释 | 下一步 |
|---|---|---|
| `37+` 后 world pose 长缺口 | graph-visible nodes 不足；当前不是 `37-40` 小缺口问题 | LP1 reference/acquire/aligner/recovery-confirmation |
| `NoUsableSurfaceRevisitEdges` | detector/verifier 没形成 usable surface overlap edge | LP2 诊断 used/rejected/switched reason |
| `Se3BackendNotValidated` | 当前代码明确禁止 refusion publish | LP3.5 显式 SE(3) validation gate |
| `ExcessivePoseDelta` | 优化拉动超过安全边界 | 查 edge mismatch / rotation conditioning，不 refusion |
| `fallbackUsed=true` | 没走真实 InternalPoseGraph | 查 graph admissibility / backend gate |
| changed poses 为 0 | 没有实际优化效果 | 不进入 refusion |
| RT 近邻只对应 ReLOC | 是续连，不是 surface revisit loop | 标注为 Recovery continuation |
| mesh 视觉退化 | 点云叠层或覆盖退化 | 不发布 optimized mesh |
| 数据证据不足 | 用户标注回环不明确或 RT/点云不支持 | 等更明确的新数据 |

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

## 后续长路径方案设计与任务规划（2026-08-01）

### 当前基线

最新稳定基线以 `D:\Data\output2607301352_castModel_01\Upper 0..120` 为准：

- serial raycast 已把同配置 smoke 分支收敛到可复现；`ReferenceOnlyProvisional` 不再写入 tracking/reference map 后，两次复跑稳定为 `34/121` visible world poses。
- 两次复跑 missing 均为 source `5;21;35;37-120`，`primaryReference` 关键字段在 source `0..45` 一致。
- GO shadow 能构建 graph/overlay 并打印优化前后 RT delta，但当前图节点覆盖不足，不能进入 optimized mesh publish。
- 用户决定暂不单独修的只有 `37-40` 局部窗口；`37-120` 的持续长缺口仍属于 LP1 blocker，不能在 gate 判定中忽略。

当前结论：

- GO-4 MVP shadow skeleton 可以继续保留为后台诊断能力。
- GO-4A diagnostic refusion / optimized mesh publish 仍 blocked。
- 下一段长路径的主线不是“让 GO 救前端”，而是先让 V3 前端在真实新数据上稳定产生足够 graph-visible world poses 和可解释 surface revisit edge。

### 总体路线

```mermaid
flowchart TD
    A["当前基线: latest data 0..120 稳定 34/121"] --> B["LP1: 前端可达性修复"]
    B --> C{"world poses 是否稳定覆盖 loop-pair 区域?"}
    C -- 否 --> B
    C -- 是 --> D["LP2: Surface revisit / loop cue 证据链"]
    D --> E{"是否有非 ReLOC 的 surface-overlap loop edge?"}
    E -- 否 --> D
    E -- 是 --> F["LP3: Pose graph / overlay gate 硬化"]
    F --> G{"graph Ready 且 delta 可控?"}
    G -- 否 --> F
    F --> F2["LP3.5: SE(3) backend validation gate"]
    F2 --> G
    G -- 是 --> H["LP4: Versioned diagnostic refusion dry-run"]
    H --> I{"诊断 mesh 是否真实改善裂缝且不退化?"}
    I -- 否 --> B
    I -- 是 --> J["LP5: Publish gate / DSSI runtime integration"]
    J --> K["默认关闭自动 GO; 只在 gate 通过后可配置开启"]
```

### 设计原则

1. 前端 truth 与 GO overlay 分离：`AcceptedFrameStore`、motion prior、live TSDF 不读取 optimized pose。
2. ReLOC continuation 不等于 loop closure：ReLOC 只作为续连/重定位事实；loop edge 必须有非相邻 surface overlap + ICP/几何验证。
3. pending recovery 只走两阶段语义：未确认 pending 不进 graph-visible world poses；确认后可作为 `v3-provisional-confirmed` 诊断 pose。
4. 不用阈值放宽换覆盖率：validator、ReLOC、GO 权重都不能作为第一修复手段。
5. 先诊断 mesh，后产品发布：GO-4A 只能输出独立 versioned diagnostic artifact，不能替代实时输出。

### LP1：前端可达性修复

目标：

- 解决 source `37+` 后无法持续产生 world pose 的主断点。
- 证明最新数据不是“数据本身 37 后断跟踪”，而是 V3 reference/acquire/aligner/recovery-confirmation 链路问题。

任务：

| ID | 任务 | 文件/证据 | 退出条件 |
|---|---|---|---|
| LP1.1 | 对 source `35..50` 做 accepted / pending / rejected 时序表 | `TrackingV3PoseDiagnostics.csv`、`TrackingV3WorldPoseDiagnostics.csv` | 明确每个 source 是 normal accepted、pending start、pending confirmed、abandoned pending 还是 rejected |
| LP1.2 | 对比 source `35..50` 的 reference acquire 与 aligner candidate | `TrackingV3ReferenceDiagnostics.csv`、pose diagnostics candidate 字段 | 找到是 reference insufficient、candidate invalid、ICP basin 错误还是 validator 合理拒绝 |
| LP1.3 | 和 legacy 同段做最小 RT/ICP 对照 | legacy log `ICP_METRIC` / `RELOC_METRIC` | 明确 legacy 是 particle rough + normal ICP 续上，还是 ReLOC 续上 |
| LP1.4 | 只在根因明确后补最小代码 | 对应 owner 文件 + contract | coverage 提升不能依赖失败 candidate、未确认 pending 或阈值放宽 |

LP1 禁止项：

- 不新增 GO 权重调参。
- 不把 ReLOC accepted 当 loop edge。
- 不把 invalid fallback pose 发布为 accepted。
- 不把 pending recovery 直接写入 tracking/reference map。

### LP2：Surface revisit / loop cue 证据链

目标：

- 从 graph-visible accepted/provisional-confirmed history 中产生 conservative loop cue。
- 区分“回到同一颗牙但不同面”和“同位姿回环”；只要求点云重合证据，不要求位姿面完全相同。
- 复用现有 `LoopCueDetector` / `SurfaceRevisitVerifier`；本阶段只补证据导出、边状态解释和 gate，不另造第二套 detector。

任务：

| ID | 任务 | 证据 | 退出条件 |
|---|---|---|---|
| LP2.1 | 建立 RT 非相邻近邻候选表 | texture RT / V3 world pose RT | 排除相邻帧与 ReLOC 续连窗口后，仍存在非相邻近邻 |
| LP2.2 | 建立 surface-overlap verifier | bbox / TSDF/raycast/reference / ICP residual | 候选必须通过 overlap + geometry consistency |
| LP2.3 | 输出 LoopConstraintCandidate 诊断 CSV | from/to ordinal、frame、surface、residual、overlap、reject reason | 能解释 used/rejected/switchable loop edges |
| LP2.4 | 形成 loop cue gate | graph summary | 没有 usable edge 时保持 `NoUsableSurfaceRevisitEdges` |

### LP3：Pose graph / overlay gate 硬化

目标：

- 让后台优化只消费经过 LP2 验证的 sequential / surface revisit edge。
- 使优化结果可审计、可拒绝、可回滚。

任务：

| ID | 任务 | 退出条件 |
|---|---|---|
| LP3.1 | 固化 graph snapshot 输入 | 每个 node/edge 有 base generation、source frame、pose source |
| LP3.2 | 强化 edge diagnostics | sequential / surface / rejected / switched edge 数量与原因可解释 |
| LP3.3 | 限制 pose delta | `ExcessivePoseDelta` 能阻止 refusion |
| LP3.4 | 输出 overlay RT delta | 每个 changed pose 都有 before/after RT、translation/rotation delta |
| LP3.5 | 把 SE(3) backend validation 变成显式 gate | 固定数据能明确 `validationPassed`；只有通过时 `refusionGate=Ready`，否则保持 `Se3BackendNotValidated` |

### LP4：Versioned diagnostic refusion dry-run

目标：

- 只生成诊断 mesh，不发布产品输出。
- 证明 optimized overlay 对裂缝有真实改善，且不会污染前端在线扫描。
- LP4 的进入条件是 G2；不得用 `Se3BackendNotValidated` 或未确认 provisional pose 绕过 gate。

任务：

| ID | 任务 | 退出条件 |
|---|---|---|
| LP4.1 | 从 `OptimizedPoseOverlay` + retained frame snapshot 构建独立 refusion input | 不读取 live TSDF / live tracking map |
| LP4.2 | 生成独立 mesh version | 文件名带 `go4_shadow` / version / base generation |
| LP4.3 | 加入 empty mesh / stale overlay / no-edge gate | gate 失败不生成或丢弃 version |
| LP4.4 | 输出 pre/post PLY 与 RT 对照 | 能看见裂缝是否收敛；不能用 PLY 非空当成功 |

### LP5：新数据矩阵验证

优先数据：

- `D:\Data\output2607291521_castModel_01`
- `D:\Data\output2607291530_castModel_02`
- `D:\Data\output2607301352_castModel_01\Upper`
- 后续用户采集的“有意识创造回环”数据。

每组数据至少记录：

| 项 | 要求 |
|---|---|
| V3 world poses | valid/missing count、首个连续断点、provisional-confirmed count |
| legacy 对照 | 是否 ReLOC、是否 particle rough + normal ICP、legacy valid count |
| RT 证据 | 非相邻近邻 top-N、是否避开 ReLOC continuation |
| graph gate | `graphAdmissibility`、`externalSolverInputReady`、usable surface edges |
| overlay 效果 | changed poses、delta max、rejected/switched edge |
| mesh 视觉 | pre/post/legacy PLY，PCA bbox 与局部裂缝截图/预览 |

### LP6：Publish gate / DSSI runtime integration

目标：

- 只有 LP4/LP5 证明有效后，才进入产品发布路径。
- 后端自动全局优化默认关闭，必须可参数化打开。

任务：

| ID | 任务 | 退出条件 |
|---|---|---|
| LP6.1 | 验证现有 JSON 配置开关 | `trackingV3.globalOptimization.mode` 的 `off` / `batchEnd` / `continuous` / `continuousAndBatchEnd` 在 repo 与 DSSI Release 各完成一次读取、hash、运行日志核对；默认仍为 `off` |
| LP6.2 | 定义 publish API / mesh version | UI/下游能区分 tracking mesh、diagnostic optimized mesh、promoted optimized mesh |
| LP6.3 | 定义回滚规则 | stale overlay、Stop/Finish、空 mesh、excessive delta 均可放弃 |
| LP6.4 | DSSI Release 同步验证 | DLL/config 同步到目标 Release 后 hash/ABI/config 可查 |

### 建议的近期执行顺序

1. 先做 LP1.1 / LP1.2：整理 source `35..50` 的状态机与 candidate 表，确认 source `37+` 是 reference/acquire 断、candidate 断，还是 confirmation 断。
2. 若 legacy 同段可续上，做 LP1.3：确认 legacy 原理是否为“raycast/reference frame + particle rough + normal ICP”，只借原理，不搬旧 owner。
3. 只开一个代码 owner：修复最小可证的 reference/aligner/recovery-confirmation 断点。
4. 最新数据 `0..120` 至少复跑两次；只有稳定改善后才扩大到 `0..260` / 全量。
5. world-pose 覆盖到 loop-pair 区域后，再进入 LP2 loop cue，不提前做 refusion publish。

### 当前不做

- 不继续 GO-3 字母序扩展。
- 不通过调低 validator、ReLOC gate 或 GO robust weight 伪造成功。
- 不在没有 usable loop edge 时发布 optimized mesh。
- 不把新数据裂缝直接归因给 GO 缺失；先证明前端 graph-visible nodes 足够。
