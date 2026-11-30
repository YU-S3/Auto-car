# MyGo TC264D 外圈固件

> [!IMPORTANT]
> **MyGo 重构版暂不能直接烧录上车。** 已通过 PC 回归和 ADS 配置静态检查。ADS/TASKING 目标编译与链接尚未验证，当前没有新版 HEX 或链接 `.map`，也尚未完成台架和实车验收。

仓库记录的最新版实车快照是 `outer-lap-cruise-8-1`（2026-11-27，基于 `outer-lap-8-entry-1` 演进）。继续跑车或对照实测现象可参考对应实车说明。[新版实车说明](../../field-tests/tc264-outer-lap-cruise-8-1/README.md) · [旧版烧录说明](../../field-tests/tc264-outer-lap-20261125/README.md) · [启动扇区读回记录](../../field-tests/tc264-outer-lap-cruise-8-1/evidence/boot-readback.json)

MyGo 使用 `../libraries/` 中的逐飞库和英飞凌 iLLD，巡线、转弯、双场视觉恢复与轮速算法已同步至 `outer-lap-cruise-8-1`。实测参数及适用条件见 [calibration.md](calibration.md)。

## ADS 构建和首次上板

1. **构建默认配置。** 在 AURIX Development Studio 用 **Existing Projects into Workspace** 就地导入本目录。相对链接 `PARENT-1-PROJECT_LOC/libraries` 指向 `MyGo/libraries/`。核对实际器件型号和封装，再用 TASKING 构建。保存 ELF、HEX 和 `.map`，核对 PFlash、启动头、烧录擦除范围、DMA 缓冲区、栈和 CSA。
2. **验证启动与采样。** 优先用备用板，或先断开电机和风机负载。使用比赛板前先验证旧版恢复路径。保持 `MYGO_ENABLE_DRIVE=0`，检查相机方向、编码器增量符号、IMU 数据和 S3 状态。此配置下非零驱动请求会被拒绝，管脚保持低电平，应用将该请求记录为 `MOTOR_CLOCK`。可通过调试符号 `trace` 和 `trace_count` 查看记录。
3. **验证实际输出。** 台架专用构建才设置 `MYGO_ENABLE_DRIVE=1`。先断开电机和风机负载测量 PWM、方向、风机先起和控制停顿后的输出切断。输出保护使用 STM0 CMP1 的 **110 ms** 超时，逐飞延时使用 CMP0。波形与保护验收通过后，再架空验证执行器和 S3 停车。
4. **逐级跑车。** 从低速直线、直过岔口和单个左直角开始。通过后再用同工况对照新旧版本，记录四弯外圈和停车表现。

`MYGO_ENABLE_IPS=1` 可启用上电和停车状态显示，启用前核对 P15.4 背光接线。

## 从哪里读代码

| 路径 | 职责 |
| --- | --- |
| `user/` | ADS 的 CPU0/CPU1 入口和中断接线。首版业务由 CPU0 执行。 |
| `app/vehicle_app.c` | 唯一的路线状态写入者。按 5 ms 读取轮计数和更新控制，按至少 55 ms 的节拍处理新视觉事件。记录故障、帧序号、控制最大间隔和漏周期。 |
| `board/` | 引脚与定时资源、IMU/编码器/ADC 采样、相机 DMA 和输出切断。逐飞接口和 iLLD 寄存器访问集中在此处。 |
| `control/` | 纯 C 视觉、外圈状态机、双轮轮速控制和外圈计数定标。 |
| `host/` | 旧版对拍与应用调度模拟，ADS 配置排除该目录。 |

数据流为 `board_camera → vision → outer_lap → wheel_speed → board_drive`。当相机在采集时，应用继续更新轮速。DMA 交还缓冲后，相机适配按现版规则解包为 96×120 灰度图。`PARKED` 和 `FAULT` 会切断执行器并保持终态，重置后重新完成静置校准和 S3 起步流程。

## 内存与外设选择

- 实车 MT9V034 的 SCCB 为 SDA P32.4 / SCL P33.13，PCLK P14.3 / VSYNC P33.7，灰度数据 P00.0–P00.7。该裸传感器模式带行消隐，首版保留原采集边沿、行解包和图像方向，未采用逐飞模块特有的 packed 采集方式。
- 相机在 CPU1 DSPR 段使用约 **48,160 B** 原始区、描述符及标记，CPU0 应用使用 **11,520 B** 主帧 `frame` 与 **3,328 B** 诊断环，并在 CPU1 DSPR 额外分配 **11,520 B** 次场缓冲 `next_frame` 用于双场匹配。对齐、模块状态、逐飞库、栈和 CSA 另外以 `.map` 为准。旧版 PSPR 的 16 KiB 与启动扇区的 16 KiB 各自核算。新版使用常规 PFlash 布局。
- 保留 TOM PWM 的实车引脚与输出切断顺序。IMU 用逐飞 RB 初始化和 SPI，编码器和 ADC 使用 iLLD 保留现场计数模式及非阻塞采样。用硬件确认采图方向、编码器倍率、ADC 定标和输出电平后再改变驱动后端。

| 资源 | 当前实车映射 |
| --- | --- |
| 双轮 PWM 与方向 | 左 P11.11 / TOM0 CH14、方向 P11.12，右 P11.9 / TOM0 CH12、方向 P11.10。 |
| 风机与切断 | P21.2 / TOM0 CH0。STM0 CMP1 使用 CPU0 向量 230。 |
| 双轮编码器 | 左 GPT120 T4，计数 P02.8、方向 P00.9。右 GPT120 T6，计数 P20.3、方向 P20.0。 |
| IMU、电压、按键 | RB 用 QSPI0 P20.11–P20.14，电压为 VADC G0 AN11，S3 为 P20.7 低有效。 |
| 相机捕获 | VSYNC 与 PCLK 分别进入 DMA4/5，DMA4 使用 CPU0 向量 60。 |

## 主机回归

### 红线 1–24 的本地 40 圈/秒闭环试验

在本目录执行 `python host/numbered_replay.py --lab D:/文杰杯/host/track-lab`。需要本车的赛道实验室、GCC、NumPy 和 Pillow。脚本启用 `MYGO_HIGH_SPEED_MODE=1`、`MYGO_NUMBERED_COURSE=1` 和模拟驱动，将独立回放加入版本目录。默认路线仍可单独编译。

正式路线采用实拍底图坐标。`host/plan_numbered_speed.py` 在 PC 端用 NumPy 和 SciPy 生成弧长、位置、航向、曲率和速度表 `control/numbered_speed.inc`。速度规划分别约束两只轮子的驱动和无动力滑行能力。每个直角采用逐渐增加、再逐渐减小的曲率；连续短路段共用一份速度表。默认回放直接编译归档的表，运行 `python host/plan_numbered_speed.py` 可重新生成。

从指定起点朝左出发，编码器和陀螺仪估算位置，在直路上用可靠的视觉白线修正方向。控制器按两轮各自所需的加减速给前馈，保留编码器闭环、风扇就绪、75% PWM 上限及实测欠压停驱。持续转向不足时降低后续目标。模型轮胎直径为 23 mm，每圈左 4002、右 4209 计数，有效轮距为 142 mm。轮胎实际抓地力及高速右弯响应仍需实车验证。

默认档 `balanced40` 对应 40 圈/秒直道目标、48 圈/秒单轮目标上限。`--profile sprint40` 放宽弯中侧向加速度规划预算，`--profile probe50` 另用 50 圈/秒直道目标、65 圈/秒单轮上限探索 10 秒用时。后两者从临时目录编译。可用 `--lateral-limit 9.81` 将模型车身的侧向加速度限制在约 1 g，也可用 `--voltage 8.25 --yaw-response 0.9` 比较电池和偏航响应。此敏感性试验只限制车身偏航，不模拟完整的轮胎侧滑或载荷转移。所有成绩从首个非零轮驱输出计时到停稳，另存从上电起算的时间、各阶段用时和侧向加速度峰值。

仿真验收独立检查 24 个编号的穿越方向及顺序（横向容差 75 mm）、22 次实际转向和停车位置。弯道前后的 120 mm 不计入直段中心误差统计。15 ms 的相机帧周期和首场延迟是高速工况假设。逐帧数据、相机图集、轨迹图和验收明细保存在每轮回放旁。

从仓库根目录运行。`check_replay.py` 使用 Python 标准库和可启动的 GCC 或 Clang，对照现版测试和归档帧。

```powershell
$project = 'MyGo/tc264-seekfree'
python -E -B "$project/host/check_replay.py" --cc gcc
if ($LASTEXITCODE -ne 0) { throw 'replay failed' }
$appTest = Join-Path $env:TEMP 'mygo-test-vehicle-app.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror "$project/host/test_vehicle_app.c" `
    "$project/control/vision.c" "$project/control/vision_features.c" `
    "$project/control/outer_lap.c" "$project/control/wheel_speed.c" `
    "$project/board/board_display.c" -o $appTest
if ($LASTEXITCODE -ne 0) { throw 'app test build failed' }
& $appTest
if ($LASTEXITCODE -ne 0) { throw 'app test failed' }
```

`check_replay.py` 对照了 186 张归档帧的视觉、路线命令和轮速输出。相机解包另对 122 种合成行宽做了逐字节对拍。`test_vehicle_app` 用模拟时钟、IMU 和输出验证 5 ms 节拍、静置校准、风机先起、超时切断、重复帧和过期帧。实际保护由 STM 比较器独立执行，延迟需要台架测量。
