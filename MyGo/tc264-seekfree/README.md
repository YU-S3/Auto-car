# MyGo TC264D 视觉智能车固件

MyGo 使用单一比赛控制器执行红线 1–24 的精测编号路线。`control/numbered_course.c` 负责路线进度、转弯与停车，`control/numbered_speed.inc` 提供规划轨迹及速度表。

> [!IMPORTANT]
> **当前固件暂不能直接烧录上车。** ADS/TASKING 目标构建尚未验证，当前没有新版 HEX 或链接 `.map`，台架和实车验收待完成。

[本车硬件](docs/hardware.md) · [参数标定](docs/calibration.md) · [实车归档](../../field-tests/tc264-outer-lap-cruise-8-1/README.md) · [第三方声明](docs/THIRD_PARTY_NOTICES.md)

## ADS 构建和首次上板

1. **构建默认配置。** 在 AURIX Development Studio 用 **Existing Projects into Workspace** 就地导入本目录。相对链接 `PARENT-1-PROJECT_LOC/libraries` 指向 `MyGo/libraries/`。核对实际器件型号和封装，再用 TASKING 构建。保存 ELF、HEX 和 `.map`，核对 PFlash、启动头、烧录擦除范围、DMA 缓冲区、栈和 CSA。
2. **验证启动与采样。** 优先用备用板，或先断开电机和风机负载。使用比赛板前先验证旧版恢复路径。保持 `MYGO_ENABLE_DRIVE=0`，检查相机方向、编码器增量符号、IMU 数据和 S3 状态。此配置下非零驱动请求会被拒绝，管脚保持低电平，应用将该请求记录为 `MOTOR_CLOCK`。可通过调试符号 `trace` 和 `trace_count` 查看记录。
3. **验证实际输出。** 台架专用构建才设置 `MYGO_ENABLE_DRIVE=1`。先断开电机和风机负载测量 PWM、方向、风机先起和控制停顿后的输出切断。输出保护使用 STM0 CMP1 的 **110 ms** 超时，逐飞延时使用 CMP0。波形与保护验收通过后，再架空验证执行器和 S3 停车。
4. **逐级跑车。** 首次落地用 `MYGO_SPEED_SCALE_PERMILLE=200`。从低速直线、直过岔口和单左右弯开始，随后核对连续弯、24 个路标及停车。

| 构建选项 | 用途 |
| --- | --- |
| `MYGO_HIGH_SPEED_MODE=1` | 将控制节拍从 5 ms 改为 2 ms，并将 IMU 默认输出速率从 104 Hz 改为 416 Hz。 |
| `MYGO_CAMERA_CONTINUOUS` | TC264 目标构建（`__TASKING__`）默认使用 `1`，启用连续环形 DMA 和逐场滑动双场处理。设为 `0` 可选择批采。主机默认使用 `0`。 |
| `MYGO_SPEED_SCALE_PERMILLE` | 将规划速度按 `200..1000` 千分比缩放，默认 `1000`。 |
| `MYGO_ENABLE_IPS=1` | 启用上电和停车状态显示。启用前核对 P15.4 背光接线。 |

## 从哪里读代码

| 路径 | 职责 |
| --- | --- |
| `user/` | ADS 的 CPU0/CPU1 入口和中断接线。CPU0 运行控制，CPU1 负责相机与视觉。 |
| `app/vehicle_app.c` | 调度编号路线、轮速、视觉和安全检查。批采模式下视觉间隔下限为 55/12 ms，连续采集模式下每个新场立即进入滑动双场处理。记录故障、帧序号、相机和视觉计时直方图及最大控制间隔。 |
| `board/` | 引脚与定时资源、IMU/编码器/ADC 采样、相机 DMA 和输出切断。逐飞接口和 iLLD 寄存器访问集中在此处。 |
| `control/` | 编号路线控制、视觉、轮速闭环、底盘输出分配和动力学参数。 |
| `docs/` | 硬件适配说明、标定与第三方声明。 |
| `host/` | 应用调度、视觉和编号转弯回归，以及编号赛道闭环回放工具。ADS 配置排除该目录。 |

数据流为 `board_camera → vision → numbered_course → board_drive`。相机采集期间，应用继续更新轮速。DMA 交还缓冲后，相机适配按现版规则解包为 96×120 灰度图。编码器和陀螺仪估算位置，直路上用可靠的视觉白线修正方向。`PARKED` 和 `FAULT` 会切断执行器并保持终态，重置后重新完成静置校准和 S3 起步流程。

## 内存与外设选择

- 实车 MT9V034 的 SCCB 为 SDA P32.4 / SCL P33.13，PCLK P14.3 / VSYNC P33.7，灰度数据 P00.0–P00.7。该裸传感器模式带行消隐，沿用实车采集边沿、行解包和图像方向。
- 相机在 CPU1 DSPR 段使用约 **48,160 B** 原始区、描述符及标记，CPU1 DSPR 另有两张各 **11,520 B** 的解包图，CPU0 的诊断环使用约 **3,328 B**。对齐、模块状态、逐飞库、栈和 CSA 另外以 `.map` 为准。旧版 PSPR 的 16 KiB 与启动扇区的 16 KiB 各自核算。新版使用常规 PFlash 布局。
- 保留 TOM PWM 的实车引脚与输出切断顺序。IMU 用逐飞 RB 初始化和 SPI，编码器和 ADC 使用 iLLD 保留现场计数模式及非阻塞采样。用硬件确认采图方向、编码器倍率、ADC 定标和输出电平后再改变驱动后端。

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
            "$project/control/vision.c" "$project/control/vision_features.c" `
            "$project/control/outer_lap.c" "$project/control/wheel_speed.c" `
            "$project/control/numbered_course.c" "$project/board/board_display.c" -lm -o $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test build failed' }
        & $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test failed' }
    }
}

$turnTest = Join-Path $env:TEMP 'mygo-test-numbered-turn.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_numbered_turn.c" `
    "$project/control/outer_lap.c" "$project/control/vision.c" -lm -o $turnTest
if ($LASTEXITCODE -ne 0) { throw 'turn test build failed' }
& $turnTest
if ($LASTEXITCODE -ne 0) { throw 'turn test failed' }

$visTest = Join-Path $env:TEMP 'mygo-test-vision-opt.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_vision_opt.c" `
    "$project/control/vision.c" "$project/control/vision_features.c" `
    "$project/control/outer_lap.c" "$project/control/wheel_speed.c" -o $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test build failed' }
& $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test failed' }

python -B "$project/host/test_numbered_replay.py"
if ($LASTEXITCODE -ne 0) { throw 'replay test failed' }
```

- `test_vehicle_app` 用模拟时钟、IMU 和输出验证控制节拍、双核邮箱、静置校准、风机先起、编号路线控制、相机调度及 `NO_LINE` / `TILT_LIMIT` 停驱。STM 比较器的实际切断延迟仍需台架测量。
- `test_numbered_turn` 验证弯尾预测收偏航、连续 PWM 过渡、85 ms 双帧确认、分级回速、短直段下一弯制动上限与偏航优先电池预算。
- `test_vision_opt` 验证三带阈值、抗元器件干扰的 RANSAC、Far-to-Near 与走廊远端出口提取。可按顺序传入解包灰度场二进制文件和逐场标签文本，额外检查 186 帧历史实车样本。
- `test_numbered_replay.py` 验证编号回放命令行与离线审计。

## 编号赛道闭环回放

完整回放需要外部 Track Lab 目录、GCC、NumPy、SciPy 和 Pillow。运行 `python -B MyGo/tc264-seekfree/host/numbered_replay.py --help` 查看选项。`--lab` 指定外部 Track Lab 目录，`--audit-telemetry` 可单独审计已有的 `telemetry.json` 或 `debug.json`。

`host/plan_numbered_speed.py` 从实拍底图坐标生成弧长、位置、航向、曲率和速度表。速度规划分别约束两轮的驱动和无动力滑行能力，每个直角平滑改变曲率，连续短路段共用一份速度表。回放默认按配置重新生成速度表，也可用 `--table` 指定固件内置表。

回放模型的轮胎直径为 23 mm，有效轮距为 142 mm，左轮每圈 4002 计数，右轮 4209 计数。轮胎实际抓地力及高速右弯响应需实车验证。

默认 `field-sprint40` 对应 40 圈/秒直道目标和 48 圈/秒单轮目标上限。`--profile sprint40` 放宽弯中侧向加速度预算，`--profile probe50` 使用 50 圈/秒直道目标和 65 圈/秒单轮上限。`--lateral-limit 9.81` 在模型中将车身侧向加速度限制在约 1 g，`--voltage 8.25 --yaw-response 0.9` 可用于比较电池与偏航响应。模型对侧向加速度的限制通过车身偏航实现。成绩从首个非零轮驱输出计时到停稳，并另存从上电起算的时间、各阶段用时和侧向加速度峰值。

审计独立核对 24 个编号的穿越方向及顺序（横向容差 75 mm）、22 次实际转向和停车位置。弯道前后的 120 mm 从直段中心误差统计中剔除。相机周期和首场延迟按回放工况设定。逐帧数据、相机图集、轨迹图和验收明细保存在回放目录。

[台架执行与回放记录](../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md) · [转弯算法计划](../../docs/superpowers/plans/2026-12-01-mygo-turn-algorithm.md)
