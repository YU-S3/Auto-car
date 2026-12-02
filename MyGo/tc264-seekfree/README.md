# MyGo TC264D 视觉智能车固件

> [!IMPORTANT]
> **MyGo 重构版暂不能直接烧录上车。** 已通过 PC 回归与 ADS 配置静态检查。ADS/TASKING 目标编译与链接尚未验证，当前没有新版 HEX 或链接 `.map`，也尚未完成台架和实车验收。

默认构建使用精测编号路线。`MYGO_ROUTE_PLAN_MODE=1` 选择照片路线，`-DMYGO_UNIFIED_ROUTE=1` 启用整合后的**统一分段路线与首圈示教架构**（见 [统一架构与实地流程](docs/unified-field-workflow.md)）。`MYGO_HIGH_SPEED_MODE` 切换 5/2 ms 控制节拍及 104/416 Hz IMU ODR，编号速度由 `MYGO_SPEED_SCALE_PERMILLE` 控制，首次落地验证从 `200` 千分比开始。TC264 目标构建（`__TASKING__`）默认启用 `MYGO_CAMERA_CONTINUOUS=1` 连续环形 DMA 逐场采集与滑动双场视觉（可传 `-DMYGO_CAMERA_CONTINUOUS=0` 切回旧版批采）；主机默认保留 `0` 以兼容历史虚拟板接口。

[转弯算法计划](../../docs/superpowers/plans/2026-12-01-mygo-turn-algorithm.md) · [台架执行计划](../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md) · [本车硬件](docs/hardware.md) · [参数标定](docs/calibration.md) · [实车归档](../../field-tests/tc264-outer-lap-cruise-8-1/README.md) · [第三方声明](docs/THIRD_PARTY_NOTICES.md)

## ADS 构建和首次上板

1. **构建默认配置。** 在 AURIX Development Studio 用 **Existing Projects into Workspace** 就地导入本目录。相对链接 `PARENT-1-PROJECT_LOC/libraries` 指向 `MyGo/libraries/`。核对实际器件型号和封装，再用 TASKING 构建。保存 ELF、HEX 和 `.map`，核对 PFlash、启动头、烧录擦除范围、DMA 缓冲区、栈和 CSA。
2. **验证启动与采样。** 优先用备用板，或先断开电机和风机负载。使用比赛板前先验证旧版恢复路径。保持 `MYGO_ENABLE_DRIVE=0`，检查相机方向、编码器增量符号、IMU 数据和 S3 状态。此配置下非零驱动请求会被拒绝，管脚保持低电平，应用将该请求记录为 `MOTOR_CLOCK`。可通过调试符号 `trace` 和 `trace_count` 查看记录。
3. **验证实际输出。** 台架专用构建才设置 `MYGO_ENABLE_DRIVE=1`。先断开电机和风机负载测量 PWM、方向、风机先起和控制停顿后的输出切断。输出保护使用 STM0 CMP1 的 **110 ms** 超时，逐飞延时使用 CMP0。波形与保护验收通过后，再架空验证执行器和 S3 停车。
4. **逐级跑车。** 从低速直线、直过岔口和单左右弯开始。随后核对连续弯、24 个路标及停车。

`MYGO_ENABLE_IPS=1` 可启用上电和停车状态显示，启用前核对 P15.4 背光接线。

## 从哪里读代码

| 路径 | 职责 |
| --- | --- |
| `user/` | ADS 的 CPU0/CPU1 入口和中断接线。CPU0 运行控制，CPU1 负责相机与视觉。 |
| `app/vehicle_app.c` | 唯一的路线状态写入者。按 5/2 ms 读取轮计数和更新控制，批采模式下视觉间隔下限 55/12 ms，连续采集模式（`MYGO_CAMERA_CONTINUOUS=1`）按新场立即触发并做滑动双场。记录故障、帧序号、相机/视觉计时直方图及控制最大间隔。 |
| `board/` | 引脚与定时资源、IMU/编码器/ADC 采样、相机 DMA 和输出切断。逐飞接口和 iLLD 寄存器访问集中在此处。 |
| `control/` | 纯 C 视觉、路线规划执行（`numbered_course.c` / `route_plan.c` / `segment_route.c` / `corner_controller.c`）、统一底盘分配器与 TD（`chassis_allocator.h`）、时序位姿环（`pose_history.h`）与标定参数。 |
| `docs/` | 硬件适配说明、改进执行计划与标定迁移记录。 |
| `host/` | 应用调度、视觉回归与闭环仿真脚本，ADS 配置排除该目录。 |

数据流为 `board_camera → vision → numbered_course → board_drive`。当相机在采集时，应用继续更新轮速。DMA 交还缓冲后，相机适配按现版规则解包为 96×120 灰度图。`PARKED` 和 `FAULT` 会切断执行器并保持终态，重置后重新完成静置校准和 S3 起步流程。

## 内存与外设选择

- 实车 MT9V034 的 SCCB 为 SDA P32.4 / SCL P33.13，PCLK P14.3 / VSYNC P33.7，灰度数据 P00.0–P00.7。该裸传感器模式带行消隐，首版保留原采集边沿、行解包和图像方向，未采用逐飞模块特有的 packed 采集方式。
- 相机在 CPU1 DSPR 段使用约 **48,160 B** 原始区、描述符及标记，CPU1 DSPR 另有两张各 **11,520 B** 的解包图，CPU0 的诊断环使用约 **3,328 B**。对齐、模块状态、逐飞库、栈和 CSA 另外以 `.map` 为准。旧版 PSPR 的 16 KiB 与启动扇区的 16 KiB 各自核算。新版使用常规 PFlash 布局。
- 保留 TOM PWM 的实车引脚与输出切断顺序。IMU 用逐飞 RB 初始化和 SPI，编码器和 ADC 使用 iLLD 保留现场计数模式及非阻塞采样。用硬件确认采图方向、编码器倍率、ADC 定标和输出电平后再改变驱动后端。

| 资源 | 当前实车映射 |
| --- | --- |
| 双轮 PWM 与方向 | 左 P11.11 / TOM0 CH14、方向 P11.12，右 P11.9 / TOM0 CH12、方向 P11.10。 |
| 风机与切断 | P21.2 / TOM0 CH0。STM0 CMP1 使用 CPU0 向量 230。 |
| 双轮编码器 | 左 GPT120 T4，计数 P02.8、方向 P00.9。右 GPT120 T6，计数 P20.3、方向 P20.0。 |
| IMU、电压、按键 | RB 用 QSPI0 P20.11–P20.14，电压为 VADC G0 AN11，S3 为 P20.7 低有效。 |
| 相机捕获 | VSYNC 与 PCLK 分别进入 DMA4/5；目标构建 `__INTTAB_CPU1`（`LCF_INTVEC1_START = 0x800F8000` / `inttab1.lsl`）在 CPU1 向量 60 挂载 `camera_marker_isr`、连续模式向量 61 挂载 `camera_block_isr`，实际向量、DSPR 与帧率统计需结合 `.map` 与 `camera_stats` / `vision_timing` 上板确认。 |

## 主机回归

### 红线 1–24 的本地 40 圈/秒闭环试验

使用完整 Track Lab 目录及 [台架执行计划中的闭环命令](../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md#可执行的-pc-命令)。需要 GCC、NumPy、SciPy 和 Pillow。脚本启用 `MYGO_HIGH_SPEED_MODE=1`、`MYGO_NUMBERED_COURSE=1` 和模拟驱动，将独立回放加入版本目录。

正式路线采用实拍底图坐标。`host/plan_numbered_speed.py` 在 PC 端用 NumPy 和 SciPy 生成弧长、位置、航向、曲率和速度表 `control/numbered_speed.inc`。速度规划分别约束两只轮子的驱动和无动力滑行能力。每个直角采用逐渐增加、再逐渐减小的曲率；连续短路段共用一份速度表。回放按选用的配置生成速度表。候选表和固件内置表的溯源见台架执行计划。

从指定起点朝左出发，编码器和陀螺仪估算位置，在直路上用可靠的视觉白线修正方向。控制器按两轮各自所需的加减速给前馈，保留编码器闭环、风扇就绪、75% PWM 上限及实测欠压停驱。模型轮胎直径为 23 mm，每圈左 4002、右 4209 计数，有效轮距为 142 mm。轮胎实际抓地力及高速右弯响应仍需实车验证。

默认档 `field-sprint40` 对应 40 圈/秒直道目标、48 圈/秒单轮目标上限。`--profile sprint40` 放宽弯中侧向加速度规划预算，`--profile probe50` 另用 50 圈/秒直道目标、65 圈/秒单轮上限探索 10 秒用时。后两者从临时目录编译。可用 `--lateral-limit 9.81` 将模型车身的侧向加速度限制在约 1 g，也可用 `--voltage 8.25 --yaw-response 0.9` 比较电池和偏航响应。此敏感性试验只限制车身偏航，不模拟完整的轮胎侧滑或载荷转移。所有成绩从首个非零轮驱输出计时到停稳，另存从上电起算的时间、各阶段用时和侧向加速度峰值。

仿真验收独立检查 24 个编号的穿越方向及顺序（横向容差 75 mm）、22 次实际转向和停车位置。弯道前后的 120 mm 不计入直段中心误差统计。15 ms 的相机帧周期和首场延迟是高速工况假设。逐帧数据、相机图集、轨迹图和验收明细保存在每轮回放旁。

从仓库根目录运行主干必过回归测试（`test_vehicle_app.c` 与 `test_vision_opt.c`）：

```powershell
$project = 'MyGo/tc264-seekfree'
foreach ($photo in 0, 1) {
    foreach ($cont in 0, 1) {
        $appTest = Join-Path $env:TEMP "mygo-test-vehicle-app-$photo-$cont.exe"
        gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 `
            "-DMYGO_ROUTE_PLAN_MODE=$photo" "-DMYGO_CAMERA_CONTINUOUS=$cont" `
            "$project/host/test_vehicle_app.c" "$project/control/vision.c" `
            "$project/control/vision_features.c" "$project/control/outer_lap.c" `
            "$project/control/wheel_speed.c" "$project/control/numbered_course.c" `
            "$project/control/route_plan.c" "$project/board/board_display.c" -lm -o $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test build failed' }
        & $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test failed' }
    }
}

$photoRouteTest = Join-Path $env:TEMP 'mygo-test-photo-route.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 `
    "$project/host/test_photo_route.c" "$project/control/route_plan.c" -o $photoRouteTest
if ($LASTEXITCODE -ne 0) { throw 'photo route test build failed' }
& $photoRouteTest
if ($LASTEXITCODE -ne 0) { throw 'photo route test failed' }

$visTest = Join-Path $env:TEMP 'mygo-test-vision-opt.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_vision_opt.c" `
    "$project/control/vision.c" "$project/control/vision_features.c" `
    "$project/control/outer_lap.c" "$project/control/wheel_speed.c" `
    "$project/control/route_plan.c" -o $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test build failed' }
& $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test failed' }

$turnTest = Join-Path $env:TEMP 'mygo-test-numbered-turn.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_numbered_turn.c" `
    "$project/control/outer_lap.c" "$project/control/vision.c" -lm -o $turnTest
if ($LASTEXITCODE -ne 0) { throw 'turn test build failed' }
& $turnTest
if ($LASTEXITCODE -ne 0) { throw 'turn test failed' }

foreach ($cont in 0, 1) {
    $uniAppTest = Join-Path $env:TEMP "mygo-test-vehicle-app-unified-$cont.exe"
    gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 -DMYGO_UNIFIED_ROUTE=1 `
        "-DMYGO_CAMERA_CONTINUOUS=$cont" "$project/host/test_vehicle_app.c" `
        "$project/control/vision.c" "$project/control/vision_features.c" "$project/control/outer_lap.c" `
        "$project/control/wheel_speed.c" "$project/control/numbered_course.c" "$project/control/route_plan.c" `
        "$project/control/segment_route.c" "$project/control/corner_controller.c" "$project/board/board_display.c" -lm -o $uniAppTest
    if ($LASTEXITCODE -ne 0) { throw 'unified app test build failed' }
    & $uniAppTest
    if ($LASTEXITCODE -ne 0) { throw 'unified app test failed' }
}

$uniTest = Join-Path $env:TEMP 'mygo-test-unified-route.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 `
    "$project/host/test_unified_route.c" "$project/control/segment_route.c" `
    "$project/control/corner_controller.c" "$project/control/vision.c" "$project/control/outer_lap.c" -lm -o $uniTest
if ($LASTEXITCODE -ne 0) { throw 'unified test build failed' }
& $uniTest
if ($LASTEXITCODE -ne 0) { throw 'unified test failed' }

python -B "$project/host/test_numbered_replay.py"
if ($LASTEXITCODE -ne 0) { throw 'replay test failed' }
```

`test_vehicle_app` 用模拟时钟、IMU 和输出验证 2/5 ms 节拍、双核 Ping-Pong 邮箱、静置校准、风机先起、超时切断、`MYGO_CAMERA_CONTINUOUS=1` 逐场无节流连续采图、照片/编号/统一三路线驱动以及 `NO_LINE` / `TILT_LIMIT` 保护；`test_unified_route` 验证直道 TD 死区阻尼、偏航优先分配器、位姿插值环、90° 欧拉弧积分精度、板端速度扫掠、CRC32 打包以及“首圈冷学习→热启动欧拉切弯”完整闭环；`test_photo_route` 验证照片路线预减速、延迟/乱序/跨步帧、左右镜像预测收角、两帧出口确认与投影终点制动；`test_vision_opt` 验证三带阈值、抗元器件 RANSAC、Far-to-Near 与走廊远端出口提取（传入解包灰度场及标签文件可额外检查 186 帧历史实车样本）；`test_numbered_turn` 验证弯尾预测收偏航、连续 PWM 过渡、85 ms 双帧确认、分级回速、短直段下一弯制动上限与偏航优先电池预算；`test_numbered_replay.py` 验证回放 CLI 与离线审计。`check_replay.py` 仅保留作冻结历史版本 `cruise-8-1` 的对照工具（视觉与控制重构升级后与旧快照不再逐位一致）。实际保护由 STM 比较器独立执行，延迟需要台架测量。
