# SlamViewer：独立点云回放与采集预览

SlamViewer 用本地扫描帧驱动 Tracking V3，经 `Slam.dll` 接收点云和优化事件。显示路径仅绘制点云。跟踪仍使用配置中的参考图；界面会对自己的会话关闭实时网格提取和批末重融。

需要支持 OpenGL 4.3 的显卡驱动和本仓库的 CMake 依赖。GLFW、GLAD 和 Dear ImGui 只在启用 Viewer 时加入构建。

```powershell
cmake -S . -B dist/build/x64 -DBUILD_SLAM_VIEWER=ON -DSLAM_ENABLE_FCGF=ON
cmake --build dist/build/x64 --config Release --target SlamViewer
```

不传 `--config` 时，Viewer 读取随程序构建的 JSON，并在自己的会话中开启 `onlineAutoWithBatchEnd`。传入 `--config` 时保留该 JSON 指定的优化模式；如需复现某次实验，可在副本中指定 FCGF 模型路径。SlamSample 的默认模式保持 `off`。

```powershell
& 'D:/code/slam-refactor/dist/bin/Release/SlamViewer.exe' --scan 'D:/Data/output2612041956_circle/Upper' --first 45 --last 710 --source directory --interval 40
& 'D:/code/slam-refactor/dist/bin/Release/SlamViewer.exe' --scan 'D:/Data/output2612041956_circle/Upper' --first 45 --last 710 --source live --interval 40
```

每帧读取 `0.exr`（XYZ）、`2.png`（颜色）和可选的 `1.exr`（法向）、`3.png`（掩码）。没有源法向时由 Tracking V3 从有序 XYZ 计算。默认从扫描目录或其上一层读 `calibParams.yml` 中的 `Q`，也可用 `--calibration` 指定。回放在初始化时将采集内参写入该会话的配置。

右侧数据源可切换目录回放和模拟实时采集。扫描中可点 **Finish** 结束当前输入，再点 **Start next run** 用所选数据源重开。**Pause** / **Step** 控制送帧。目录回放 `--interval 40` 表示每次跟踪返回后再等 40 ms，`--interval 0` 不额外等待；模拟实时源按 40 ms 的采集周期回读目录，跟踪较慢时顺延、不突发补帧。固定 25 Hz 的独立生产队列压力测试仍使用 SlamSample 的 `v3-paced`。

右侧按 T1 回环、T2 恢复拼接、T3 漂移探测、T4 停顿精化、T6 批末分类计数。底部选中某次优化可查看触发原因、约束数、最大约束残差和求解耗时，并重播波浪。面板可切换帧序或拓扑波次、查看点云配色和修正热图，以及导出当前画面姿态下的合并 PLY。

可添加 `--record <输出目录>`，一轮结束后保存统计、显存分配量、截屏、版本位姿和 PLY，并自动退出。在线事件实际触发时才会生成波浪截屏。

## 接入物理采集源

1. 在 Viewer 中实现 `ScanFrameSource`。设备侧以采集回调或小型有界队列交付 `ScanFrame`：递增的采集 ID、以毫米计的有序 `CV_32FC3` XYZ、`CV_8UC3` BGR，可选同尺寸法向和 `CV_8UC1` 掩码。队列需持有缓冲区或深拷贝；记录背压和丢帧，保留原采集 ID。用设备标定生成的 4×4 `Q` 实现 `cameraQ()`。
2. 将适配器传给 `ReplaySession`，由会话线程串行调用现有 `SlamInterface::InputFrameMat()`。用设备时钟控制采集，关闭 Viewer 的额外等待。若 `next()` 等待设备，使用短超时检查取消标记；采集结束或用户结束输入后退出。
3. 联调时先检查帧尺寸、单位、标定与 ID，再验证启动、暂停、恢复、结束、版本连续性和波浪；保留接收率、丢帧数、触发统计与点云。该适配不依赖 DSSI 的界面或授权组件。DSSI 自己的 `Pause()` / `Finish()` 和批末高精度 TSDF、网格路径由现有 SDK 管理。
