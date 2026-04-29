# B 层内部一致性验证发现

## 已知背景

- DirectImpl `angleDiffThr` 透传此前已验证生效。
- 已有 pair 诊断字段：`diagGroup1`、`diagGroup2`、`diagRankInGroupPair`、`diagSelectedInGroupPair`、`diagDistance`。
- 已有实验策略：`no-cap`、`cap80`、`bandTopK-d70`。

## 待确认

- 新增 C++ 诊断是否在当前 Release `SlamSample.exe` 中稳定出现。
- 多轮统计是否能输出 `finalError`、`ICP successRate`、`relocFailure` 方差/标准差。

## 2026-04-29 工具检查

- `tools/summarize_slam_logs.ps1` 已补齐按策略聚合的 sample stddev / variance：`FinalError`、`IcpSuccessRate`、`RelocFailure`。
- 汇总脚本已展示 `PairErrPerWeight`、`ValidGroupPairs`、long-range bucket、over80 bucket、graph degree 字段。
- 修复 PowerShell 零值过滤问题：`0 -ne ''` 会把 0 当成空字符串过滤，导致 `DroppedSelected=0` 聚合为空。
- `tools/generate_experiment_report.ps1` 已增加 `All Samples By Config`，用于展示 valid / borderline / invalid 分布和稳定性统计。

## 2026-04-29 Smoke 验证

- `cmake --build dist/build/x64 --config Release --target SlamSample` 成功，`SlamSample.exe` 时间戳更新到 2026-04-29 17:18:45。
- no-cap smoke 生成 `log_2026-04-29_17-19-02.log`，包含 quality bucket、group-pair coverage、constraint graph、constraint graph degree、PoseDeltaDiagnostics、ICP_SUMMARY。
- smoke 汇总显示有效约束图连通：`GraphComponents=1`，`GraphLargestPct=100`，`ValidGroupCoverage=100`。
- smoke 的 long-range 指标可被脚本解析：`LongRangeValid=144`，`LongRangeValidWeight=34192`，`LongRangeValidGroupPairs=86`。

## 2026-04-29 B 层 3x3 实验

- 实验目录：`D:\code\slam-group\dist\experiments\20260429_172418`。
- 9 次运行均 `exit=0`。
- 三种策略均保持有效约束图连通：`validGroupCoverage=100%`、`components=1`、`largestComponentPct=100%`。
- 全样本 pair 质量：`cap80` 的 `AvgValidPairs=1531`、`AvgValidWeight=1028670.67`、`AvgLongRangeValidWeight=54789.33` 高于 `no-cap`，但 `AvgPairErrPerWeight=0.0009310` 略高于 `no-cap=0.0008817`。
- `bandTopK=d70_all_d80_k5` 删除 pair 更多，但第 3 轮 `finalError=0.0017528914`、`errPerWeight=0.0017653429` 明显偏高，当前不能作为更稳策略。
- 稳定性：三种策略 valid 样本都只有 1 个；`no-cap` 和 `cap80` 各有 1 次 invalid，主要由 `ICP successRate < 85%` 触发；`bandTopK` 无 invalid 但 finalError 方差更大。
- B 层当前结论：`cap80` 可继续进入 A 层 reference PLY 验证；`bandTopK-d70` 暂不应推进为默认策略。

## 遇到的错误

| 错误 | 尝试次数 | 解决方案 |
|------|---------:|----------|
| `-Cases no-cap,cap80,bandTopK-d70` 被 `powershell -File` 当成单个字符串 | 1 | runner 已增加逗号字符串拆分；文档推荐命令改为 `-Cases @('no-cap','cap80','bandTopK-d70')` |
| 嵌套 `powershell -File` 传多个 log 路径时，第二个路径误绑定到 `-Format` / `-IncludeClass` | 1 | 将 runner/report 内部调用改成同进程 `& $script -Path $logs` |
