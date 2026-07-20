# 2026-07-20 P0-final progress archive

本文件归档 `docs/planning/progress.md` 在 P0-final 前过厚的执行日志摘要。归档前活跃
`progress.md` 约 855 行，包含 2026-07-18 封箱、2026-07-20 P0/P1/P2/P2A 执行记录。
归档目的不是改变源码结论，而是把活跃进度文件缩回当前交付/提交卫生可读状态。

## 归档范围

- 2026-07-18 control-doc sealing、commit range audit、focused risk validation、
  commit/push、post-closure risk validation、outlier diagnosis、reference diagnostics
  publication contract、CUDA path / speed check。
- 2026-07-20 后续代办文档、P0 初次交付与提交卫生审查、P1
  `sourceIndex=460` accepted false-positive 分析、P1A/P1B/P1C public accepted
  publication contract 修复。
- 2026-07-20 P2 CUDA resident backend 真验证和 P2A CUDA build macro contract
  closure。

## 关键结论

- 当前 HEAD 基准为 `7df22d13e8c48433c1fdf32a29c7a2fe7c835bea`，分支
  `refactor`。
- Tracking V3 架构主干当前口径是 `source_evidenced + representative smoke
  accepted`；不要继续扩展 Phase 3F/3G/3H 或新 Phase。
- `AcceptedFrameTransactionWorkflow` / `AcceptedFrameStore` / projection barrier
  已作为 accepted-frame transaction truth；不要再把早期 transaction-accounting
  blocker 当作当前入口。
- P1C 已闭合 `sourceIndex=460` public accepted false-positive：pending recovery
  start 可保留内部 transaction/provisional reference record，但 `TrackingV3WorldPoseDiagnostics.csv`
  对 `ReferenceOnlyProvisional` 输出 `hasWorldPose=0, poseSource=v3-provisional-deferred`。
- Focused P1C `bareEquip03_upper 301_600` 结果：common `245`，direct max
  `1.136335mm / 0.755190deg`，adjacent relative max
  `0.985373mm / 0.668626deg`，无 direct/relative/adjacent threshold hit。
- P2A 修复 CUDA build macro contract：三个 CUDA `.cu` 文件统一使用
  `AIDITE_SLAM_TRACKING_V3_WITH_CUDA`。
- P2 CUDA resident backend 已验证 active：`compiledWithCuda=true`、device available、
  resident integration/reference 有成功计数、`usedForTrackingReference=true`。
- P2 不是 speed win，也不能默认打开：focused CUDA V3 process `29.563s` vs
  legacy `25.875s`；V3 source-neutral runtime `12.262s` vs legacy no-feed
  runtime `8.922s`；adjacent hit `159->160/sourceIndex=460`
  `3.702688mm / 2.412953deg`。

## 验证摘要

- `git diff --check` 多次通过，仅 CRLF 提示。
- 默认 Release `SlamSample` build 通过。
- `TrackingV3ContractTest` build + executable 通过。
- CUDA build `dist/build/x64-cuda-p2` 下 `TrackingV3CudaKernels`、`SlamSample`、
  `TrackingV3ContractTest` build 通过，`TrackingV3ContractTest.exe` 通过。
- P2 后已重跑默认 `dist/build/x64` 的 `SlamSample`，恢复共享 `dist/bin/Release`
  为默认 Release 输出。

## 提交卫生结论变更

- 早期 P0 初次审查在 P2A 前完成，已经过期。
- P0-final 必须以当前 dirty tree 重新审查，包含 P2A 的 3 个 CUDA `.cu` 文件、
  follow-up TODO、progress archive/trim 结果。
- `manual_replace/` 和 `dist/` 生成物继续明确排除，不 stage、不 commit，除非用户另行指定。
