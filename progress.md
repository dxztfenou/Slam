# B 层内部一致性验证进度

## 2026-04-29

- 创建本次验证的轻量计划文件，目标锁定在 group-pair 约束图、pair 质量、稳定性统计。
- 补齐 `tools/summarize_slam_logs.ps1` 的方差/标准差、long-range、over80、graph degree 输出。
- 补齐 `tools/generate_experiment_report.ps1` 的全样本按策略聚合章节。
- 用现有 `log_2026-04-29_*.log` 自检汇总脚本，确认 Markdown/CSV 可正常生成。
- 编译 Release `SlamSample` 成功，并运行 no-cap smoke。
- smoke 日志 `log_2026-04-29_17-19-02.log` 已确认包含 B 层新增诊断，汇总脚本能解析关键字段。
- 首次启动 3x3 实验时发现 `-Cases` 参数绑定问题，改用 PowerShell 数组形式后成功。
- 完成 3 轮 × 3 策略实验，实验目录为 `D:\code\slam-group\dist\experiments\20260429_172418`。
- 修复多 log 路径传递给汇总脚本的后处理问题，并重新生成 `log_summary*.md/csv` 与 `report.md`。
- 更新验证文档，新增“2026-04-29 B 层首次执行结果”。
- 增强 `tools/run_slam_experiments.ps1`：现在同时接受逗号分隔字符串和 PowerShell 数组形式的 `-Cases`。
- 用 `-Repeat 0 -Cases 'no-cap,cap80,bandTopK-d70'` 验证 runner 参数解析不再失败。
