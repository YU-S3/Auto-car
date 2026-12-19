# MyGo R8c · TC264 外圈固件

本目录保存 2026 年 12 月 14 日 R8c 实车构建使用的三个 AURIX Development Studio 工程。三个档位的控制源码相同，方向、速度和动力学参数由各工程的 `.cproject` 指定。

| 工程 | 方向 | 直道目标 | 半径 | 起转基准 MYGO_ARC_TRIGGER_MM | 版本字 r8_status[23] |
|---|---|---:|---:|---:|---|
| [v3000](mygo-r8c-outer-ccw-fan80-v3000/) | 逆时针 | 3.0 m/s | 0.290 m | 365 mm | `0x52380007` |
| [v2500 CCW](mygo-r8c-outer-ccw-fan80-v2500/) | 逆时针 | 2.5 m/s | 0.250 m | 320 mm | `0x52380005` |
| [v2500 CW](mygo-r8c-outer-cw-fan80-v2500/) | 顺时针 | 2.5 m/s | 0.250 m | 320 mm | `0x52380006` |

## 导入和编译

1. 保持三个工程与 [libraries](libraries/) 同级。工程通过 `PARENT-1-PROJECT_LOC/libraries` 引用本版依赖，其中包含 [STM1 驱动](libraries/zf_driver/zf_driver_delay.c)。
2. 在 AURIX Development Studio 1.10.40 中选择 **File → Open Projects from File System**，选中需要的工程目录，使用 TASKING Release 编译。保留原目录位置，单独复制工程会丢失对共享库的引用。
3. 三档均启用轮驱，行驶风扇设为 80%，轮驱 PWM 上限为 85%。按 S3 会发车。原版 IPS 待机文字固定显示 `R8 2.5 WAIT S3`，请用上表的工程名和版本字核对实际档位。

## 源码入口

以逆时针 3.0 m/s 档为例，查看[整车控制与记录](mygo-r8c-outer-ccw-fan80-v3000/app/vehicle_app.c)、[路线控制](mygo-r8c-outer-ccw-fan80-v3000/control/fast_route.c)、[路线表](mygo-r8c-outer-ccw-fan80-v3000/control/route_tables.inc)和[主机单测](mygo-r8c-outer-ccw-fan80-v3000/host/test_fast_route.c)。
