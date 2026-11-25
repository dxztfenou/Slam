# 2026-11-21 · Tracking V3 真机观察与回放基线交接

用户暂停此前数据上的 P0/P1 验证。本次先部署独立 DSSI 实扫包；用户手动测试并指出值得对照的重访段。不要用此前数据的回放结果替代这次判断。

## 实扫包

- DSSI 分支 `zhou/dssi-slam-refactor-live`，基于 `9586223`。源码 worktree：`C:\Users\lenovo\.codex\worktrees\dssi-slam-refactor-live\dentalscanserviceinterface`。
- 运行目录：`D:\DentalScanner_SlamRefactor_LiveTest_20261121`。直接双击 `DentalScanSystem.exe`。程序使用其所在目录的配置，日志与设置使用独立的 `AiditeSlamRefactorLive`；操作和输出位置见 `实扫说明.md`。
- SLAM SDK：`slam-refactor/refactor@b0ec307`；发布 DLL SHA256 `706573ED3CE0BB71EBDD6197060814F45316454D4E66CD07A0F7752DE1F53A4B`。使用 `SlamSample/algPara.json` 的 Tracking V3 后端，优化模式 `off`；观察实时跟踪和网格显示。
- DSSI 构建显式配置 `-DDSSI_TRACKING_V3_COMPAT=ON -DDSSI_SYNC_RUNTIME_ARTIFACTS=OFF -DSLAMDLLPATH=<隔离 SDK>`。先从 SLAM Release build 通过 `cmake --install <build> --config Release --prefix <隔离 SDK>` 暂存同一套头、导入库和 DLL，再构建 `DentalScanSystem` Release。旧的全块同步、删块事件和法向补充块判定只在 legacy 模式启用。V3 不提交可续扫的磁盘 TSDF；在同一进程中观察新扫描，勿以重启续扫验收。
- 设备链仍用现有 mach6 H1 的 GrayPhase 配置。DSSI 从程序目录读取 `reconsAlgPara.json`，再以它的目录解析 `calibParamsPath`。已从用户指定用例复制标定至运行根目录；原装包源码、正在使用的 DSSI checkout 和共享 SDK 无覆盖。
- 数据保存通过现有后台队列处理。开启 `DataSave.onoff` 和 `DataSave.sourceImages`，关闭 `TemporalFrameTest.onoff`。原图接入队列时拥有独立内存，待写帧达到 48 时跳过新增原图并累计计数，解码数据仍可保存。原图为 DSSI 的 `ReadFreamNormal` 方向转换后、送入旧解码器重排/裁剪前的 18 对图。读盘前确认每个拟用原图 burst 有完整的 36 张 BMP。

Release 编译通过。从另一个工作目录无参数启动程序，验证不依赖脚本。启动检查关闭设备连接与自动回放，确认窗口响应、正常退出、新包中的 DLL 实际加载，以及日志用文件 Q、配置为采集 18 张 / 解码 16 张、默认病例缓存在 `scan-cases/tracking-v3-live_temp`。证据在运行目录的 `startup-verification.json`、`startup-verification.log`。解码库记录了原设备包已有的 AI 预热样图缺失提示，窗口和标定初始化继续完成。检查结束后切回实扫配置，未连接或启动设备。

## 用户指定的真实回放用例

| 项目 | 已核对内容 |
| --- | --- |
| 源数据 | `D:/Data/output2611211535/Upper`，数字目录 `0..2695` 连续，四件文件 `0.exr` / `1.exr` / `2.png` / `3.png` 均齐全 |
| 标定 | 根目录与 `Upper/calibParams.yml` SHA256 均为 `186D60DBEF314073C320BE0DEB609988972527D0014B25B0E37720A3D22B9F55`；与新运行包和原设备包一致 |
| 标定契约 | mach6；H1 installed head；424×400；rectification hash `fcb827fadb86529c`；Q 为 4×4，源帧 0、1347、2695 的两张 EXR 均可读，为 424×400 三通道 float32 |
| 附件 | 2,696 张 texture BMP、2,259 个 RT 文本；无 `SourceImg`。RT 是原运行的输出，不是配准真值 |

后续优先用 `SlamSample` / `tests` 读这份数据和其 `calibParams.yml`，先从用户指出的重访小段检查导入、有效点与位姿，再冻结同输入对照。保存帧号与牙位/时间的关系；没有同牙、异牙或无回环人工标注前，不据 RT 产出单独判定牙弓纠偏效果。DSSI 用于实机观察或算法库无法覆盖的宿主检查。

仍保留四条约束：

1. 目标输入源 `D:/code/groupcodedmultiline3d` 输出稀疏 XYZ/颜色点列，不要求随帧法向。只在点到面 ICP 局部估计法向，显示和 TSDF 不以输入法向为前置条件。这份密集用例与本包录制的 GrayPhase 原图都不能当作该接口的真实稀疏验收。
2. `D:/code/slam-framework` 的新版粗配准和重定位已转向 FCGF，后续通过候选适配并用独立几何验边。
3. legacy GPU 迁移按相同设备、数据和端到端指标对照。只有收益得到验证时才移植。
4. 算法回归优先在 `SlamSample` 或 `tests/`；DSSI 的本地回放作为宿主对照，实扫交给用户手动控制。

### 后续：DSSI 自动回放验证

已按用户要求取本用例前 1000 帧，比对 `off / batchEnd`。实扫目录未因本轮试验改动。隔离 EXE 的停扫线程可运行批末位姿图 shadow；7.294 mm 的最大校正被重融门槛拦住。见[复跑与证据](2026-11-21-dssi-go-replay1000.md)。
