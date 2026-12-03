# MyGo TC264D 视觉智能车固件

MyGo 当前已完成与 `9ad4274` 动力学参考版的统一合并（工作区仅保留 `MyGo/tc264-seekfree/` 单一目录），并统一使用**最新照片路线规划器**作为单一比赛路线控制器：`control/planning/route_plan.c` 按照片导出的拓扑序列与路口端口（含第 9/21 弯 `PORT_UP` 禁用保护与升级版 `repeats_exit()` 防重入）执行“直道 → 逼近 → 枢轴转弯 → 双帧/预读出弯恢复 → 终点投影停车”，搭配 `control/common/vehicle_model.h`（统一米制尺度 + SI `car_model` 摩擦圆/滑移物理模型）、`control/planning/pose_history.h`（128 槽曝光位姿对齐）、`control/planning/speed_profile.h` 统一制动包络，以及 `control/motion/chassis_tracking.h`（无互锁单向动力学 + 18 ms 连续横摆权限调度）+ `control/motion/wheel_servo.h`（单轮前馈 + 双向预算伺服）+ `board/drive_output.h`（2 ms 换向死区）；默认保留 376 mm 相机视距物理制动上限。

> [!IMPORTANT]
> **当前固件暂不能直接烧录上车。** ADS/TASKING 目标构建尚未验证，当前没有新版 HEX 或链接 `.map`，台架（16 kHz PWM / IMU ±8 g / 风机压降）、外部 Track Lab 闭环复测和实车验收待完成。

[架构拆分、改动说明与保留项清单](docs/architecture-and-changes-2026-12-03.md) · [本车硬件](docs/hardware.md) · [参数标定](docs/calibration.md) · [实车归档](../../field-tests/tc264-outer-lap-cruise-8-1/README.md) · [第三方声明](docs/THIRD_PARTY_NOTICES.md)

## 路口框线与执行判据

端口以车体为参考。`DOWN` 是来路，`UP` 是直行出口，`LEFT` 和 `RIGHT` 是侧向出口。宽白带只提供候选位置。侧臂需要在内框外继续看到窄白线，达到外延尺度或在图像边缘实测到线。空心元件按其轮廓过滤。二极管邻域采用更宽的外延验证，真正伸出元件的支路仍可成立。

| 视觉证据 | 路线状态机的处理 |
| --- | --- |
| 必需端口均有支撑，禁止端口均已确认无路 | 按曝光时刻里程关联同一弯心。两个独立观测一致且至少一个为强确认后，才按直穿或转弯动作执行。 |
| 前向端口未检出，但上框外有杂线、低对比度或画面裁切 | 前向保持未知。锁定直穿前，同一候选需重新取得两帧一致证据。若接近起转窗口，则停车等待。 |
| 出现禁止端口，或必需端口已确认无路 | 拒绝该候选。同一位置已锁定直穿时停车并报告拓扑冲突。其它逼近候选撤销确认并恢复循线寻口。 |

首弯后的左侧三岔要求 `DOWN + UP + LEFT`。双帧证据新鲜且路口距离上界进入 160 mm 时锁定位置。即使路口框线暂时淡出，只要循线和惯导有效、航向合格，即可保持向南，最高以 450 mm/s 逼近。交接设在距估计岔心 35 mm 以内，为下一步保留前视距离。锁定受 650 ms 时间和 180 mm 正向行程限制。

交接后依据两次定位的误差和 20 mm 抖动余量排除旧岔口。100 mm 内可定位为另一处的近邻弯还需强观测确认没有前向路，再经双帧确认。左下和右上尽头弯要求 `DOWN + LEFT`，同时要求上框外连续 8 行的检查区域可见、具备有效阈值且无亮线。其它转弯按表中的必需端口确认。对于多个真实路口拥有同一端口组合的路段，仍需依靠明确的直穿步骤或经验证的里程窗口区分。

## ADS 构建和首次上板

1. **构建默认配置。** 在 AURIX Development Studio 用 **Existing Projects into Workspace** 就地导入本目录。相对链接 `PARENT-1-PROJECT_LOC/libraries` 指向 `MyGo/libraries/`。核对实际器件型号和封装，再用 TASKING 构建。保存 ELF、HEX 和 `.map`，核对 PFlash、启动头、烧录擦除范围、DMA 缓冲区、栈和 CSA。
2. **验证启动与采样。** 优先用备用板，或先断开电机和风机负载。使用比赛板前先验证旧版恢复路径。保持 `MYGO_ENABLE_DRIVE=0`，检查相机方向、编码器增量符号、IMU 数据和 S3 状态。此配置下非零驱动请求会被拒绝，管脚保持低电平，应用将该请求记录为 `MOTOR_CLOCK`。可通过调试符号 `trace` 和 `trace_count` 查看记录。
3. **验证实际输出。** 台架专用构建才设置 `MYGO_ENABLE_DRIVE=1`。先断开电机和风机负载测量 PWM、方向、风机先起和控制停顿后的输出切断。输出保护使用 STM0 CMP1 的 **110 ms** 超时，逐飞延时使用 CMP0。波形与保护验收通过后，再架空验证执行器和 S3 停车。
4. **逐级跑车。** 首次落地用 `MYGO_SPEED_SCALE_PERMILLE=200`。从低速直线、直过岔口和单左右弯开始，随后核对连续弯、24 个路标及停车。

| 构建选项 | 用途 |
| --- | --- |
| `MYGO_HIGH_SPEED_MODE=1` | 将控制节拍从 5 ms 改为 2 ms，并将 IMU 默认配置从 104 Hz / ±2 g / ±1000 °/s 切至 416 Hz / ±8 g / ±2000 °/s。 |
| `MYGO_ENABLE_PRIOR_SPEED=1` | 在段距先验 `dist_mm > 0` 且视觉 ±90 mm 有界重定位保持锚定、白线新鲜时放宽 377 mm 视距限制；默认 `0`。 |
| `MYGO_CAMERA_CONTINUOUS` | TC264 目标构建（`__TASKING__`）默认使用 `1`，启用连续环形 DMA 和逐场滑动双场处理。设为 `0` 可选择批采。主机默认使用 `0`。 |
| `MYGO_SPEED_SCALE_PERMILLE` | 将规划速度按 `200..1000` 千分比缩放，默认 `1000`；实测盲跑受视距与交付带宽约束自动限速。 |
| `MYGO_ENABLE_IPS=1` | 启用上电和停车状态显示。启用前核对 P15.4 背光接线。 |

## 从哪里读代码

| 路径 | 职责 |
| --- | --- |
| `user/` | ADS 的 CPU0/CPU1 入口和中断接线。CPU0 运行控制，CPU1 负责相机与视觉。 |
| `app/` | 双核无锁邮箱 (`ipc_mailbox.h`)、调度与故障互锁 (`vehicle_app.c`)、128 槽控制周期黑匣子 `control_trace`。批采下视觉间隔下限 55/12 ms，连续采集每场立即入滑动双场处理。 |
| `board/` | 引脚与定时资源（轮驱 16 kHz / 风机 1 kHz）、IMU/编码器/ADC 采样、`board_imu_raw_stats`、相机 DMA 与 GPIO 急停切断。逐飞接口和 iLLD 寄存器访问集中在此处。 |
| `control/common/` | L0 单一物理模型 (`vehicle_model.h`)、动力学标定 (`course_dynamics.h`)、速度档位与 CPR (`outer_lap_params.h`) 及基础数学 (`control_math.h`)。 |
| `control/vision/` | CPU1 视觉主轴拟合、四候选原始端口检测 (`vision.c`)、双场恢复 (`vision_features.c`)、地面投影 (`camera_geom.h`) 与元件日志 (`icon_log.h`)。 |
| `control/planning/` | CPU0 128 槽位姿环 (`pose_history.h`)、统一制动包络 (`speed_profile.h`)、24 步路线状态机与有界重定位 (`route_plan.c`)、15 cm 锥桶走廊切弯影子几何 (`turn_path.h`) 与发车/外圈辅助 (`outer_lap.c`)。 |
| `control/motion/` | CPU0 编码器突刺剔除与 4 ms 低通轮速观测 (`wheel_speed.c`)、内轮优先不对称差速 (`chassis_tracking.h`)、双轮独立伺服与预算投影 (`wheel_servo.h`)。 |
| `docs/` | 架构改进与保留项说明、硬件适配说明、标定与第三方声明。 |
| `host/` | 应用调度、视觉与照片路线单元测试，以及闭环回放/离线审计工具。ADS 配置排除该目录。 |

数据流为 `board_camera → control/vision → ipc_mailbox → pose_history + speed_profile + route_plan → chassis_tracking → wheel_servo → board_drive`。相机采集期间，应用继续更新轮速。DMA 交还缓冲后，相机适配按现版规则解包为 96×120 灰度图。`PARKED` 和 `FAULT` 会切断执行器并保持终态，重置后重新完成静置校准和 S3 起步流程。

## 内存与外设选择

- 实车 MT9V034 的 SCCB 为 SDA P32.4 / SCL P33.13，PCLK P14.3 / VSYNC P33.7，灰度数据 P00.0–P00.7。该裸传感器模式带行消隐，沿用实车采集边沿、行解包和图像方向。
- 相机在 CPU1 DSPR 段使用约 **48,160 B** 原始区、描述符及标记，CPU1 DSPR 另有两张各 **11,520 B** 的解包图，CPU0 的 `trace[40]` 约 **2,880 B**，控制周期环 `control_trace[128]` 约 **3,584 B**。对齐、模块状态、逐飞库、栈和 CSA 另外以 `.map` 为准。旧版 PSPR 的 16 KiB 与启动扇区的 16 KiB 各自核算。新版使用常规 PFlash 布局。
- 保留 TOM PWM 的实车引脚与输出切断顺序（轮驱切至 FXCLK0 `16 kHz`，风机保持 FXCLK1 `1 kHz`）。IMU 用逐飞 RB 初始化和 SPI，编码器和 ADC 使用 iLLD 保留现场计数模式及非阻塞采样。用硬件确认采图方向、编码器倍率、ADC 定标和输出电平后再改变驱动后端。

| 资源 | 当前实车映射 |
| --- | --- |
| 双轮 PWM 与方向 | 左 P11.11 / TOM0 CH14、方向 P11.12，右 P11.9 / TOM0 CH12、方向 P11.10。 |
| 风机与切断 | P21.2 / TOM0 CH0。STM0 CMP1 使用 CPU0 向量 230。 |
| 双轮编码器 | 左 GPT120 T4，计数 P02.8、方向 P00.9。右 GPT120 T6，计数 P20.3、方向 P20.0。 |
| IMU、电压、按键 | RB 用 QSPI0 P20.11–P20.14，电压为 VADC G0 AN11，S3 为 P20.7 低有效。 |
| 相机捕获 | VSYNC 与 PCLK 分别进入 DMA4/5。CPU1 向量表 `__INTTAB_CPU1`（`LCF_INTVEC1_START = 0x800F8000` / `inttab1.lsl`）在向量 60 挂载 `camera_marker_isr`，连续模式还在向量 61 挂载 `camera_block_isr`。结合 `.map` 和 `camera_stats` / `vision_timing` 核对实际向量、DSPR 与帧率。 |

## 主机回归

准备 GCC 和 Python，从仓库根目录运行以下 PowerShell 命令。应用回归覆盖 5/2 ms 控制周期与批采/连续采集的四种组合。

```powershell
$project = 'MyGo/tc264-seekfree'
foreach ($fast in 0, 1) {
    foreach ($cont in 0, 1) {
        $appTest = Join-Path $env:TEMP "mygo-test-vehicle-app-$fast-$cont.exe"
        gcc -std=c11 -O2 -Wall -Wextra -Werror "-DMYGO_HIGH_SPEED_MODE=$fast" `
            "-DMYGO_CAMERA_CONTINUOUS=$cont" "$project/host/test_vehicle_app.c" `
            "$project/control/vision/vision.c" "$project/control/vision/vision_features.c" `
            "$project/control/planning/outer_lap.c" "$project/control/motion/wheel_speed.c" `
            "$project/control/planning/route_plan.c" "$project/board/board_display.c" -lm -o $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test build failed' }
        & $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test failed' }
    }
}

$photoTest = Join-Path $env:TEMP 'mygo-test-photo-route.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_photo_route.c" `
    "$project/control/planning/route_plan.c" "$project/control/vision/vision.c" -lm -o $photoTest
if ($LASTEXITCODE -ne 0) { throw 'photo test build failed' }
& $photoTest
if ($LASTEXITCODE -ne 0) { throw 'photo test failed' }

$visTest = Join-Path $env:TEMP 'mygo-test-vision-opt.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_vision_opt.c" `
    "$project/control/vision/vision.c" "$project/control/vision/vision_features.c" `
    "$project/control/planning/outer_lap.c" "$project/control/motion/wheel_speed.c" `
    "$project/control/planning/route_plan.c" -lm -o $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test build failed' }
& $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test failed' }

python -B "$project/host/test_numbered_replay.py"
if ($LASTEXITCODE -ne 0) { throw 'replay test failed' }
```

- `test_vehicle_app` 用模拟时钟、IMU 和输出验证控制节拍、双核邮箱、静置校准、S3 发车、风机先起、照片路线控制、376 mm 视距制动上限、`NO_LINE` / `TILT_LIMIT` 停驱与连续双场发布。STM 比较器的实际切断延迟仍需台架测量。
- `test_photo_route` 验证候选弯口制动包络、延迟/乱序/跨步帧拒收、左右镜像 50 ms 预测收角、双帧出口确认与末段投影停车。
- `test_vision_opt` 验证三带阈值、抗元器件干扰的 RANSAC、四方向路口端口检测、Far-to-Near 与走廊远端出口提取。可按顺序传入解包灰度场二进制文件和逐场标签文本，额外检查 186 帧历史实车样本。
- `test_numbered_replay.py` 验证回放命令行参数与离线审计兼容性。

## 闭环回放与离线审计

完整回放需要外部 Track Lab 目录、GCC、NumPy、SciPy 和 Pillow。运行 `python -B MyGo/tc264-seekfree/host/numbered_replay.py --help` 查看选项。`--lab` 指定外部 Track Lab 目录，`--audit-telemetry` 可单独审计已有的 `telemetry.json` 或 `debug.json`。

[台架执行与回放记录](../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md) · [转弯算法计划](../../docs/superpowers/plans/2026-12-01-mygo-turn-algorithm.md)
