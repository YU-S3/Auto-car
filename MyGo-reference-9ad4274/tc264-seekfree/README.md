# MyGo TC264D 实车控制工程

本地重构基于远程提交 `ad5bcbf`，使用原版红线 1–24 照片路线。上电经静止校准、按 S3 发车，风机先行 450 ms。CPU1 通过 ERU/DMA 采集 96×120 图像，CPU0 将曝光时刻的白线和路口观测与编码器、陀螺仪对齐，驱动两侧车轮。停车或故障时关闭轮驱和风机。

## 按用途找代码

| 需要修改的内容 | 文件与作用 |
| --- | --- |
| 走哪条路 | [路线表](control/route_tables.inc)。比赛表含 22 个弯、一个显式直穿、末弯后 2556 mm 停车。中间段没有预置坐标或分段里程。 |
| 判断路口、何时起转 | [路线执行](control/route_plan.c)。匹配端口、关联两次曝光的弯心估计，用当前地速和滞后来确定起转位置。十字处会比对已走过的同向路段；如路线要求重复进入同一路段，可以在表中显式指定十字。 |
| 怎么认线 | [视觉](control/vision.c) 从三带灰度、窄线、元件外侧的延长线提取主线与出口。出弯时可用近远接线或三次方向一致的远线，连续弯还可沿用已经拍到的下一处路口。 |
| 如何分配速度和轮力 | [物理参数](control/vehicle_model.h) 与[运动控制](control/motion_servo.h)。直道、入弯和停车共享制动包络，转弯按曲率和剩余角度给角速度，陀螺仪每个控制周期参与纠偏。两侧轮子各用自己的转速反馈、前馈和积分。 |
| 上车接口 | [应用与遥测](app/vehicle_app.c)、[轮驱与负压](board/board_drive.c)、[IMU 配置](board/imu_profile.h)。轮驱 16 kHz、风机 1 kHz，换向至少零输出 2 ms，STM 输出保护为 110 ms。 |
| 标定依据 | [实车来源和当前取值](docs/calibration.md)。车轮每圈计数、每计数地面距离、带负载滚动系数分别使用。 |

## 构建和运行

在 AURIX Development Studio 就地导入本目录，保留同级的 `../libraries`。**Debug** 默认关闭驱动，只检查采样和启动。**Release** 启用驱动及 IPS 待命和停车显示，高速配置为 2 ms 控制、416 Hz IMU、±8 g、±2000 °/s。CPU1 连续采图默认在 TASKING 构建中启用。物理板镜像需要 TASKING 生成 ELF、HEX 和链接 map。主机测试生成的是 PC 可执行文件。

默认巡航目标 40 圈/秒、单轮目标上限 48 圈/秒、轮驱 PWM 上限 75%、风机 35%。改变风机可在编译选项设 `MYGO_FAN_PERMILLE` 为 350～750，速度倍率可通过 `MYGO_SPEED_SCALE_PERMILLE` 设为 200～1000。视距、弯半径和实测供电会改变运行目标。轮驱指令可为负值，表示主动制动或反转。

板端 `trace` 保留最近 40 条左右轮目标/反馈、请求 PWM、风机、电压、角速度、视觉中心、路线步和故障。PC 闭环还记录换向间隔后的实际轮驱命令。板端 `vision_timing` 用于读取每场计算时长及交付年龄。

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
            "$project/control/route_plan.c" "$project/board/board_display.c" -lm -o $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test build failed' }
        & $appTest
        if ($LASTEXITCODE -ne 0) { throw 'app test failed' }
    }
}

$photoTest = Join-Path $env:TEMP 'mygo-test-photo-route.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_photo_route.c" `
    "$project/control/route_plan.c" "$project/control/vision.c" -lm -o $photoTest
if ($LASTEXITCODE -ne 0) { throw 'photo test build failed' }
& $photoTest
if ($LASTEXITCODE -ne 0) { throw 'photo test failed' }

$visTest = Join-Path $env:TEMP 'mygo-test-vision-opt.exe'
gcc -std=c11 -O2 -Wall -Wextra -Werror -DMYGO_HIGH_SPEED_MODE=1 "$project/host/test_vision_opt.c" `
    "$project/control/vision.c" "$project/control/vision_features.c" `
    "$project/control/outer_lap.c" "$project/control/wheel_speed.c" `
    "$project/control/route_plan.c" -lm -o $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test build failed' }
& $visTest
if ($LASTEXITCODE -ne 0) { throw 'vision test failed' }

python -B "$project/host/test_numbered_replay.py"
if ($LASTEXITCODE -ne 0) { throw 'replay test failed' }
```


另运行 `gcc -std=c11 -O2 -Wall -Wextra -Werror MyGo/tc264-seekfree/host/test_motion.c -lm -o motion-test` 并执行。覆盖双轮纠偏、饱和、换向、IMU 和里程标定。

Track Lab 可用项目的 `host/track_lab_board.c` 对接同一份应用。该文件只替代板级 IO，在 PC 侧按 IMU 采样节拍、方向与换向间隔下发作用于动力学模型的 PWM；赛道坐标留给生成相机图像和事后评分。
