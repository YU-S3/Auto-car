# MyGo TC264DA 出弯回速实施计划

**目标**　在现有 TC264DA 车板、相机、双轮驱动和 2S 供电上，缩短弯前降速至稳定回速的时间，通过左右弯、灯泡遮挡和连续短弯实车对照。

**基线**　`main` 的 `01baf8c` 加 2026-12-01 当前工作树。提交基线和工作树应分别编号。当前变更中已有 ±1000°/s 设置、非阻塞风扇检查、照片路线和纵向对位的源码。目标二进制、DMA、实车完赛需要本计划逐级验证。[转弯算法计划](2026-12-01-mygo-turn-algorithm.md)

**主路径**　精测编号路线先完成出弯闭环。CPU1 采集并报告实际看见的出口几何，CPU0 用角速度和站号控制转向并决定回速。照片路线复用已验证的出口识别与限速条件。开发使用 C11、GCC、ADS/TASKING 与 Python 离线工具。

## 硬件约束与执行决策

| 本车条件 | 实施约束 |
| --- | --- |
| TC264DA 双核。现有时钟配置 200 MHz，链接脚本分配 CPU0 72 KiB、CPU1 120 KiB DSPR，每核用户栈 2 KiB。CPU1 已有约 71.2 kB 的相机原始区、描述符和两张解包图 | CPU0 保留 IMU、编码器、保护和输出，CPU1 用现有缓冲做带走廊的稀疏拟合。CPU0 的 2 ms 名义预算约 40 万周期，按整个控制拍实测，初始放行目标取最长 ≤1.6 ms 且不漏拍。用 `.map` 和栈高水位验收，候选几何输出限为小结构。[链接脚本](../../../MyGo/tc264-seekfree/Lcf_Tasking_Tricore_Tc.lsl#L29-L68) · [Infineon AURIX 文档](https://documentation.infineon.com/aurix/) |
| 裸 MT9V034，PCLK P14.3、FRAME_VALID P33.7，DMA4/5，解包 96×120。历史实拍行有消隐。归档地面模型配置结果间隔 85 ms、使用年龄 60 ms。历史冲刺回放人工覆盖为 15/15 ms | 分别量传感场间隔、可用帧发布间隔和采集到控制年龄。速度放行依据本板实测年龄和可信可见距离。60 ms 内以 3.22 m/s 前进约 193 mm，以 400°/s 转约 24°，两项都应进视觉门控。参考工程的 packed 帧格式、传感器额定帧率不作为本板验收结果。[历史实拍](../../../MyGo/simulate/runs/archive-20261130/docs/diagnostics/track-camera-20261124-150730/result.md#L5-L13) · [模型配置](../../../MyGo/simulate/runs/archive-20261130/host/track-lab/ground-model.json) · [MT9V034 数据手册](https://www.onsemi.com/pdf/datasheet/mt9v034-d.pdf) |
| IMU660RB 走 QSPI0。工作树 `CTRL2_G=0x48`、35 mdps/LSB、104 Hz。2/5 ms 轮控周期均会重复使用最近的陀螺样本 | 台架核对芯片身份、寄存器回读、正负角度和饱和，保存采样间隔分布。积分/零偏按新样本和实际时间更新，重复周期用于预测，控制保护区分样本失效与视觉失效。先保持本板当前带宽。[板级 IMU](../../../MyGo/tc264-seekfree/board/board_io.c#L205-L232) · [ST LSM6DSR 寄存器与灵敏度参考](https://www.st.com/resource/en/datasheet/lsm6dsr.pdf) |
| 左右编码器分别 4002/4209 counts/rev，手推计米分别 18.6383/18.6040 µm/count，有效轮距 142 mm。直行轮速响应约 104/96 ms，弯中约 56/45 ms。车身撤驱偏航衰减拟合约 111 ms | 速度反馈保留左右独立标定，区分轮速、地速、车头方向和车身运动方向。先按现有正向给力和撤驱滑行建立轮控包络。用同电池区间的负载复跑标定提前量，姿态收敛与制动距离由波形和顶拍核对。[实车动力拟合](../../../MyGo/simulate/runs/archive-20261130/docs/diagnostics/field-physics-20261130/result.md#L11-L34) · [差速运动学](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/differential-drive-kinematics.html) |
| 左右轮 PWM 为 P11.11/TOM0 CH14 和 P11.9/TOM0 CH12，风扇为 P21.2/TOM0 CH0。载波 1 kHz，风扇无测速线，当前运行指令 350‰、先起 450 ms，轮驱每路上限 750‰。欠压 7.20 V，STM0 CMP1 独立超时 110 ms | 首轮固定 35% 风扇并保留硬件保护。ADC 先用表对照空载和带载，试验低压边缘用台架供电。以电压余量决定回速，风扇状态记 PWM 波形，负压抓地需单独试验。IPS 只在待机/停车刷屏，本板背光直连 3.3 V，保留 P15.4 避让。[板级资源](../../../MyGo/tc264-seekfree/README.md#L32-L44) · [PWM 与看门狗](../../../MyGo/tc264-seekfree/board/board_drive.c#L25-L61) · [风扇压降与抓地证据](../../../MyGo/simulate/runs/archive-20261130/docs/diagnostics/single-corner-model-20261130/result.md#L32-L44) |

## 批次 A　固定版本、打点、修板级同步

- [ ] **保存基线和最小日志。** 在 `app/vehicle_app.c` 和 `board/board_camera.c` 采 STM 时间、DMA 场序号、主/次场采样区间、包发布/消费时刻、IMU 采样时刻、阶段/路段、目标和实际左右轮速、最终 PWM、板端电压、航向与 yaw。按事件采集固定长摘要和可回读的首弯/灯泡环形窗口，两核分别记最长执行时间和漏周期。测试固件把事件回读到 PC，烧录文件、日志、速度表、地图和模型记录 SHA-256。禁止在轮控里阻塞传输或刷屏。
- [ ] **打通 CPU1 中断。** `user/isr.c` 注册表 1 向量 60，`board/board_camera.c` 的 DMA4 完成请求指向 CPU1，而当前 LSL 给 CPU1 `__INTTAB_CPU1` 配了表 0 入口。为 CPU1 链接匹配的表 1 并核对 PFlash 空间与 Startup 设置。目标 `.map` 显示 `camera_marker_isr` 在 CPU1 BIV 对应向量，禁驱连接后用 DMA4 请求计数与 ISR 计数做一致性检查。CPU0 的 CMP1 向量 230 独立验证。[相机中断](../../../MyGo/tc264-seekfree/user/isr.c#L12-L17) · [当前 BIV 链接配置](../../../MyGo/tc264-seekfree/Lcf_Tasking_Tricore_Tc.lsl#L361-L368)
- [ ] **确保新帧才更新。** `app/ipc_mailbox.h` 实施明确槽所有权的有界单生产者单消费者通道。两个方向各测发布过程中抢占、满队列、重复及回卷。`vehicle_app.c` 在采信结果前按观测时刻校验世代、路段、相机序号和年龄。保留最近姿态/轮程历史，按图像时间插值再计算对位。测试 `55 ms` 决策配置下旧 `35 ms` 门槛跨周期的行为。低置信、有效传输、可信控制观测分别计时。[邮箱与时序](../../../MyGo/tc264-seekfree/app/ipc_mailbox.h#L56-L92) · [当前帧消费](../../../MyGo/tc264-seekfree/app/vehicle_app.c#L567-L629)
- [ ] **台架端点。** S1 断，断开执行器负载，使用 `MYGO_ENABLE_DRIVE=0`。先保存 ELF、HEX、`.map` 与已知可恢复镜像；核对本板 CHIPID、启动头和擦写范围，由板上负责人按 ADS/DAP 流程操作。连续取样至少 30 s，报告间隔/年龄 P95 与最大值、丢帧数、CPU0 漏拍、CPU1 栈余量。IMU 静置检查 32 个新样本的零偏，使用量角标记重复左右 90° 各 5 次并报告实际角度误差。用示波器量 S3、GPIO 时间标记与相机 FRAME_VALID。以已知标点校验图像正向及相机中心 x≈45。首轮角度校验候选标准为每趟误差 ≤3°，超过时先查轴向、零偏和时序。[当前工程上板说明](../../../MyGo/tc264-seekfree/README.md#L10-L17) · [历史实车恢复依据](../../../field-tests/tc264-outer-lap-cruise-8-1/README.md#L14-L26)

## 批次 B　收口真实轮驱与减速包络

- [ ] **唯一执行通道。** `control/numbered_course.c` 产出速度及偏航目标，`control/wheel_speed.c` 独立更新实际轮速。`app/vehicle_app.c` 把整形后的目标与最终电压限制交给编号分配器，禁止“整形/PI 后重新用原目标覆盖 PWM”。电压或外轮饱和时在可行范围保留收弯差模、优先减共模，按最终输出处理积分。现有堵转、反转、S3、欠压、姿态、硬件超时保护继续使用。[当前覆盖位置](../../../MyGo/tc264-seekfree/app/vehicle_app.c#L306-L358)
- [ ] **测试可执行约束。** 在 `host/test_vehicle_app.c` 加相同给定下的 `cv=810/740/719`，强偏航、斜率限制、两轮达到外侧上限、撤驱再启和两轮编码符号校验。断言输出限幅作用在真正下发的 PWM，719 cV 触发欠压停驱，停驱后积分清空。记录申请和下发的左右 PWM 来定位是前馈、差速还是电池在限幅。
- [ ] **架空验收。** 使用专门驱动构建。先断负载测方向与 1 kHz、750‰、S3 和 110 ms 保护。测停止刷新后 CMP1 实际切断两路轮驱及风扇的延迟。按 2/5 ms 两档检查 P21.2 非阻塞高、低采样是否覆盖全部载波初相位，50 ms 窗内能看到双电平。若固定相位漏检，在 `board_drive.c` 用 GTM 相位或可验证的异相采样修复，保留已有定时资源。接负载后先架空，确认方向、编码计数、风扇先起和停车恢复。[当前风扇检查](../../../MyGo/tc264-seekfree/board/board_drive.c#L382-L412)

## 批次 C　远端接线、惯导收弯、分级放开回速

- [ ] **先补视觉证据再接控制。** 在 `vision.c` 及 `vision_features.c` 维护地面参考走廊，输出 `far_measured`、`near_measured`、支持长度、拟合残差、路线端口、弱恢复来源。出弯从远端连续窄主茎向下延伸。灯泡/短横臂/反光候选不因轮廓覆盖而晋升。用实车打印白线，在弯出口沿线布标定点，从已装相机获取行号→地面距离。稀疏 LUT 将候选点投到地面，保留镜头俯仰敏感的最远区作为弱证据。先对比现有三带阈值，只有局部反光回归证明确有收益才加入 Soberup 的分块补偿。洞察取自参考工程的出口拓扑和阶段化前瞻，算法仍用本车图像、线宽和视距。[Soberup 视觉入口](../../../soberup/upstream/code/planning/planning_api.c#L31-L39) · [Soberup 阈值](../../../soberup/upstream/code/planning/image.c#L5-L31) · [地面投影原理](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html)
- [ ] **以角速度结束转向。** 在 `numbered_course.c` 保留渐变曲率和站号，加入带符号剩余角、曲率及预测角速度驱动的阻尼。约 70–80° 可以启动远线扫描，收敛阶段根据实测航向和角速度提高视觉权重；第一轮候选接管条件是误差 ≤8°、残余角速度 ≤60°/s、2 张独立可信远线。根据帧龄约束测量外推，远线支持航向、近线实测后才用横偏，单帧元件/上沿恢复只供限速桥接。失线保护继续按时间和里程执行。每弯纵向校正只在路线方向一致、观测距离随车前进收敛时触发；失配时记录残差。引入左右镜像、高残余角速度、旧帧、灯泡横臂、连续转向和不应提速的合成/实拍序列测试。[Soberup 弯尾阻尼与待退出](../../../soberup/upstream/code/planning/state_control.c#L81-L137) · [当前编号控制](../../../MyGo/tc264-seekfree/control/numbered_course.c#L101-L201)
- [ ] **制动与回速共用可达目标。** 在线限速取速度表、曲率/双轮可行性、下一制动点、姿态/帧龄、电压的最小值。失线限速和退出同时受距离与时间约束。首轮候选帧龄预算可用 `min(40 mm / |v_ground|, 8° / |yaw_rate|)`，零速度项忽略。按台架实测误差和可信视距回标这两个预算。以 60 ms 年龄示例，航向残余 133°/s 已用尽 8° 预算，地速 0.67 m/s 已用尽 40 mm 预算。缺少实测下游误差复核时保持低速惯导接管。方向前瞻参考 `clamp(L0 + Tv)`，裁切到实际可见范围；缩短真实连接段的策略等待，按左右轮已辨识的正向驱动与滑行响应支配加减速。做 A/B 时固定图、负压、轮胎和电池区间。先过单左、单右和出口灯泡，再跑左右相邻短弯。严格按相同物理门度量接管时间和车身横偏。[Soberup 速度表与在线速度上限](../../../soberup/upstream/code/planning/inertial_navigation.c#L529-L679) · [Nav2 前瞻与曲率限速](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html) · [TUM 正反向规划](https://github.com/TUMFTM/trajectory_planning_helpers/blob/master/trajectory_planning_helpers/calc_vel_profile.py)

## 批次 D　限速实车阶梯与连续弯验收

| 放行级别 | 构建/工况 | 通过条件 |
| --- | --- | --- |
| 禁驱验收 | `MYGO_ENABLE_DRIVE=0`, `MYGO_NUMBERED_COURSE=1`, `MYGO_ROUTE_PLAN_MODE=0`。分别测试 `MYGO_HIGH_SPEED_MODE=0/1` | CPU1 真正收到相机中断，帧龄/IMU/编码数据可信。5 ms、2 ms 控制分别零漏拍。所需负载和临界分支的时间与栈余量均已记录。 |
| 低速首跑 | A、B 台架通过后，编号模式 `MYGO_ENABLE_DRIVE=1`, `MYGO_SPEED_SCALE_PERMILLE=200`，DRS/ESO 均为 0。当前 40 rps 表的平均最高目标名义约 8 rps，试验前核对真实轮速限制。使用已经实测通过的控制周期 | 直线启停和单左右弯各 5 趟，确保圈速跟踪、停车和 S3 均通过。编号赛道由已知起点按表起跑，单弯用同源测试路线或同一编号路线的目标弯，按实际地面门截取。退出需对齐俯拍与板端，留下一组能重复的低档基线。 |
| 中速验证 | 固定 35% 负压，倍率 400 → 600。先单弯，再灯泡/二极管、连续两弯和整圈 | 每档至少 5 趟关键工况，完整过门、方向正确、保护不误触发、出弯无加速抢占转向、停车留在起点区。确认相机年龄在本档速度下满足帧位移/角位移预算，失败回上一档保留原始数据。 |
| 高速验收 | 同一电池区间、地图、轮组和测量方式，倍率 800 → 1000。2 ms 目标验收通过才启用该调度档 | 当前编号图 24 门、22 弯、规定停车全部通过。固定地面弯组和全圈用时都报告中位数和最差值。其余指标稳定且有足够转向与电压余量后，才开展半径、DRS 或 ESO 的单变量对照。 |

**A/B 判据**　以 5 次及以上同工况配对为一批，固定弯前入门、几何出口、出弯空间门及下一段目标。用 STM 和顶拍 LED 同步，将物理过门、第一次远线、稳定偏航、允许加速和实际回速分别打点。指标以往返完整过门为先，比较弯组通过时间、出口 250 mm 窗口的横偏、偏航过冲、加速许可到实际响应和全圈时间。试验目标为同空间弯组用时下降 ≥10%、稳定接管中位时间下降 ≥20%，出弯横偏和完整通过率不劣化。短腿达不到 40 rps 时使用冻结的同一可达目标并比较整组用时。旧模型的 12.836 s 全圈与标定模型在首弯故障归档只供复现。[历史耗时对照](../../../MyGo/simulate/runs/archive-20261130/docs/diagnostics/field-physics-20261130/result.md#L34-L38)

## 可执行的 PC 命令

在仓库根目录运行。`Temp` 只放可丢弃的可执行文件和候选速度表。命令使用当前机器已核对的 GCC，也可将 `$gcc` 指向可用的 MinGW GCC。

```powershell
$gcc = 'D:/RedPanda-Cpp/MinGW64/bin/gcc.exe'
$p = 'MyGo/tc264-seekfree'
$out = Join-Path ([IO.Path]::GetTempPath()) ('mygo-execution-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $out | Out-Null
$control = @('vision.c', 'vision_features.c', 'outer_lap.c', 'wheel_speed.c', 'route_plan.c') |
    ForEach-Object { "$p/control/$_" }
foreach ($high in 0, 1) {
    $vision = Join-Path $out "vision-$high.exe"
    & $gcc -std=c11 -O2 -Wall -Wextra -Werror "-DMYGO_HIGH_SPEED_MODE=$high" `
        "$p/host/test_vision_opt.c" @control -o $vision
    if ($LASTEXITCODE -ne 0) { throw "Vision build $high failed" }
    & $vision
    if ($LASTEXITCODE -ne 0) { throw "Vision test $high failed" }
    foreach ($photo in 0, 1) {
        $app = Join-Path $out "app-$high-$photo.exe"
        & $gcc -std=c11 -O2 -Wall -Wextra -Werror "-DMYGO_HIGH_SPEED_MODE=$high" `
            "-DMYGO_ROUTE_PLAN_MODE=$photo" "$p/host/test_vehicle_app.c" @control `
            "$p/control/numbered_course.c" "$p/board/board_display.c" -lm -o $app
        if ($LASTEXITCODE -ne 0) { throw "App build $high/$photo failed" }
        & $app
        if ($LASTEXITCODE -ne 0) { throw "App test $high/$photo failed" }
    }
}
```

`plan_numbered_speed.py` 可用仓库里的赛道和标定文件生成候选表。检测站号严格单调、轮速/曲率/净空约束后才替换固件表。

```powershell
$map = 'MyGo/simulate/runs/archive-20261130/host/track-lab'
$profile = Join-Path $out 'numbered_speed_candidate.inc'
python -E -B -X utf8 "$p/host/plan_numbered_speed.py" --profile field-sprint40 `
    --course "$map/maps/dimensions-v1/course.json" --model "$map/ground-model.json" --output $profile
if ($LASTEXITCODE -ne 0) { throw 'Speed table generation failed' }
Get-FileHash $profile, "$p/control/numbered_speed.inc" -Algorithm SHA256
```

**速度表溯源**　本次实际用公开归档输入生成了 **1,883** 站点、累计弧长 **20.825 m** 的候选表，参考积分用时 **11.787 s**，SHA-256 前缀 `35755b4a`。固件现有表为 **1,920** 站点、累计弧长 **21.270 m**，SHA-256 前缀 `e519e424`。两张表应分别编号。比较控制器时冻结现有固件表，比较表或地图时固定控制器，并重新验收 24 门、22 弯及停车。当前回放脚本会重生成表。批次 A 给 `host/numbered_replay.py` 增加显式 `--table` 输入，在临时编译树上替换生成步骤，并在 `audit.json` 和 `debug.json` 写实用表 SHA-256。先回归“传入固件表后哈希相同”，再做控制器 A/B。当前下方命令对应重生成表的仿真基线。

**闭环仿真前置条件**　当前仓库的归档目录用于读取证据和离线生成速度表。完整 Track Lab 需要本机提供 `mygo.py`、`mygo_archive.py`、`mygo_vision.py`、`course_map.py`、`plant.py`、模型与地图。闭环驱动编译调用还依赖该仓库的 `sources/build` 实现。确认构建使用目标提交，`--scratch` 只指定输出方式，还需从产物校验输入哈希；逐个确认速度倍率、相机周期/帧龄与虚拟陀螺量程实际进了模拟。确认后用下列命令建立场地模型基线，对照 `--camera-timing sprint` 测 15 ms 假设的敏感性。无完整环境时可继续 PC 单测、速度表、目标台架和视觉录像分析。[参数与外部依赖](../../../MyGo/tc264-seekfree/host/numbered_replay.py#L144-L201)

完整 Track Lab 放在 `MYGO_TRACK_LAB` 环境变量指定的目录。确认其中的 `output` 目录可写后执行。

```powershell
$lab = $env:MYGO_TRACK_LAB
if (-not $lab -or -not (Test-Path $lab -PathType Container)) { throw 'Set MYGO_TRACK_LAB to a complete Track Lab directory' }
New-Item -ItemType Directory -Force -Path (Join-Path $lab 'output') | Out-Null
foreach ($name in 'mygo.py','mygo_archive.py','mygo_vision.py','course_map.py','plant.py','ground-model.json') {
    if (-not (Test-Path (Join-Path $lab $name) -PathType Leaf)) { throw "Missing Track Lab file: $name" }
}
python -E -B -X utf8 "$p/host/numbered_replay.py" --lab $lab --profile field-sprint40 `
    --camera-timing field --imu-period-ms 9.6 --gyro-limit-dps 1000 --scratch (Join-Path $out 'field-baseline')
if ($LASTEXITCODE -ne 0) { throw 'Numbered replay failed' }
```

目标板部分需要 ADS/TASKING、下载器、示波器、万用表与车板。公开资料给算法与器件机制，本车帧龄、PWM、负压负载和动态响应以台架及实测归档为准。当前仓库已有旧版恢复依据。本计划的 PC 验证与目标板验收分别记录，后者在设备可用时执行。
