# Tracking V3 前端性能：手动验收

先用同一份录制跑 488 帧，确认本机加载了提速版并能稳定生成牙面。再接设备查长扫、暂停和续扫。开始前先退出其他口扫程序。以下 488 帧复测使用隔离包的 [DentalScanSystem.exe](../../../dist/frontend-latency-implementation/dssi-isolated-runtime/DentalScanSystem.exe)。

2026-11-22 起，常用路径 `D:/DentalScanner_SlamRefactor_LiveTest_20261121/DentalScanSystem.exe` 也已部署同一套提速工件，保留自动回放 1,000 帧和原标定。旧包的 EXE、DLL 和配置备份在该目录的 `_backup_frontend_latency_20261122`。核对版本用 `Slam.dll` 哈希前缀 `F5ACE43A3B49`；两个路径默认使用同一日志前缀。

## 1. 回放 488 帧

1. 隔离包的 `ss_config.ini` 保持 `[LocalFrame]` 中的 `onoff=true`、`prefetch=true`、`imgDir.Upper=D:/Data/output2611211550`、`start_frame=0`、`max_frames=488`，以及 `[Scanner] fps=25`。程序会给数据路径加上 `Upper`。保留随包的 `algPara.json` 和标定。
2. 默认 `[LocalFrame] autoStart.Upper=true`，打开后会自动跑上颌，送帧约 20 秒，之后自动停扫并关窗。如果想自己按按钮，先把它改成 `false`，再打开程序，点 **上 → 扫**；等到源帧 487（日志出现 `Reached max source frames: 488`），点 **停**，等牙面稳定后退出。到达帧数上限只代表送帧结束；手动模式还要点停才会导出。如果隔离目录有上一轮的 `scan-cases` 或 `output`，关闭程序后先将它们改名留档，免得看到旧病例或旧文件。
3. 下列 PowerShell 命令为本次试验单独建立日志前缀。SDK 哈希应以 `F5ACE43A3B49` 开头。每个进程只跑一次回放，便于统计。

   ```powershell
   $pkg = 'D:\code\slam-refactor\dist\frontend-latency-implementation\dssi-isolated-runtime'
   Get-FileHash -LiteralPath "$pkg\Slam.dll"
   Start-Process -FilePath "$pkg\DentalScanSystem.exe" -WorkingDirectory $pkg -ArgumentList '"Comporate Name" V3LatencyManualReplay'
   ```

   如果直接双击 EXE，日志在 `%APPDATA%\AiditeSlamRefactorLive\DentalScanSystem_log`，通过日志开头的运行目录辨别隔离回放和常用路径。

4. 程序退出后在 PowerShell 里算实际节拍；如果直接双击，将下面的 `V3LatencyManualReplay` 改成 `AiditeSlamRefactorLive` 并确认新日志来自隔离包。

   ```powershell
   $log = Get-ChildItem -LiteralPath "$env:APPDATA\V3LatencyManualReplay\DentalScanSystem_log" -Filter '*.log' |
       Sort-Object LastWriteTime -Descending | Select-Object -First 1
   $log.FullName
   python 'D:\code\slam-refactor\tools\analyze_tracking_v3_ui_cadence.py' $log.FullName --first 0 --last 487
   Select-String -LiteralPath $log.FullName -Pattern 'selectedBackend=cuda|processed=488|TRACKING_V3_OCTREE_QUEUE|Successfully exported.*UpperbeforePause'
   ```

| 看哪一项 | 通过门槛 | 隔离对照结果 |
|---|---|---|
| `pre-SDK submit gaps` / `adjacent result gaps` | SDK 入口 24.5–25.5 Hz；跟踪 ≥24.5 Hz；`488 results, 488 accepted` | 24.79 / 24.85 Hz |
| `rendered batch gaps before stop` / `SDK input to first matching render return before stop` | 新牙面更新间隔 P95 ≤120 ms；SDK 入口到绘制返回 P95 ≤160 ms，并有同帧配对样本 | 21.25 Hz、间隔 P95 55 ms；端到端 P95 110.1 ms，配对 416 批 |
| 停扫后的 `TRACKING_V3_OCTREE_QUEUE` 和 PLY | `enqueued=488 applied=488 failed=0 pending=0`；`scan-cases/tracking-v3-live_temp/UpperbeforePause.ply` 为本轮新导出 | 79,459 顶点 / 151,228 面，整体牙弓尺度与原 V3 接近 |

画面应随推进连续长出新牙面，停扫后应是一张连续、可辨识的牙面，检查有无明显跳模、双影或层叠。UI 会合批；跟踪和 VTK 绘制的 Hz 分别看。这里的延迟从 SDK 入口算起，不含设备采集、重建和屏幕出光。对照[同源统计](../../../dist/frontend-latency-implementation/dssi-delta-interval1-final/cadence.txt)及[用户复测](progress.md#用户复测)；隔离包和原始日志是本机构建与运行工件，不随 Git 分发。

## 2. 真机用牙模验证

1. 在隔离包关窗后修改其 `ss_config.ini`：`[LocalFrame]` 设 `onoff=false`、`autoStart.Upper=false`。接同一台与包内标定配套的 mach6/H1 设备。首轮仅验跟手时，可以把 `[DataSave] onoff=false`；需要留下解码帧时用 `onoff=true`、`sourceImages=false`，并记下开关。启动命令同上，把日志前缀改为 `V3LatencyManualDevice`。
2. 选 **上 → 扫**，从一端后牙平稳扫到另一侧并回到已扫过的牙位。先做一轮短扫看跟手和牙面重影，再连续扫 2 分钟左右，看模型变大后有没有秒级停顿。可在牙模上移开扫描头片刻，再回到原牙位，观察能否接上原牙面；若界面卡住，点一次 **停**，记下时间和牙位，分别记下停止送帧与最终牙面就绪的时间。
3. 在同一个进程里，停扫稳定后再点 **扫** 续上颌。随后停扫并切到 **下** 扫一小段，再切回上颌。检查两个牙面各自保留，续扫没有错位、清空或串颌。最后点停再退出。当前包不以关闭重启后的续扫作为验收项。
4. 保留日志和出现异常的时间、牙位及操作；记录是否开了数据保存。复核日志中的 `TRACKING_V3_INTERFACE_FRAME`、`TRACKING_V3_RELOC_TIMING`、`queued pause task`、`stage=Pause` 和最终的 `TRACKING_V3_OCTREE_QUEUE`。上面的回放统计脚本要求单次文件回放，别用它统计真机切颌日志。真机的入口/跟踪/绘制要单独量；短回放通过不代表长扫达标。

测完若要回到 488 帧回放，关程序后恢复隔离包的[已归档回放 INI](../../../dist/frontend-latency-implementation/dssi-delta-interval1-final/ss_config.ini)。主包和标定文件不需要替换。
