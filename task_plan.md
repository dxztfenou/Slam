# B 层内部一致性验证计划

## 目标

围绕 DirectImpl grouping / pair 策略，先完成不依赖高精度参考 PLY 的内部一致性验证：

- group-pair 有效约束图：确认约束覆盖关键闭环，而不是只集中在局部。
- pair 质量统计：汇总 `validPairs`、`validWeight`、`validGroupPairs`、`errPerWeight`。
- 稳定性统计：多轮运行比较 `finalError`、`ICP successRate`、`relocFailure` 的方差/标准差。

## 阶段

| 阶段 | 状态 | 内容 |
|---|---|---|
| 1 | complete | 检查现有 C++ 诊断与 PowerShell 汇总脚本是否完整 |
| 2 | complete | 补齐脚本解析、汇总、Markdown/CSV 输出 |
| 3 | complete | 编译 SlamSample 并运行 smoke，验证新诊断日志出现 |
| 4 | complete | 运行多轮 no-cap / cap80 / bandTopK 内部一致性实验 |
| 5 | complete | 生成报告并更新验证文档 |

## 结果位置

- 实验目录：`D:\code\slam-group\dist\experiments\20260429_172418`
- 报告：`D:\code\slam-group\dist\experiments\20260429_172418\report.md`
- 文档更新：`docs/plans/2026-04-29-grouping-validation-and-experiment-plan.md`

## 当前假设

- 不修改 `SlamSample.exe` 命令行参数；实验差异通过已有环境变量控制。
- 当前重点不是短期参数微调，而是验证 pair 策略是否保留足够约束覆盖与稳定性。
- 如果脚本或日志字段不完整，优先补工具，不先扩大实验规模。
