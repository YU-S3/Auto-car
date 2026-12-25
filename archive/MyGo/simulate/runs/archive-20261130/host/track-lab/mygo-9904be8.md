# MyGo 在本车上的烧录可用性核对

2026-11-29 核对远端 main 的提交 `9904be83d11740349de813a4a99cfcb79c9afba4`。在隔离的源码副本编译并执行 PC 测试。本次没有连接主控或调用烧录器。[核对的源码](https://github.com/YU-S3/Auto-car/tree/9904be83d11740349de813a4a99cfcb79c9afba4/MyGo/tc264-seekfree)

## 构建和板卡

- 提交内包含 ADS 的 `.project`、`.cproject`、TASKING 链接脚本，以及相邻的 `MyGo/libraries`。`MyGo/` 内无 HEX、ELF 或 MAP。本机未检出可执行的 ADS/TASKING 目标构建入口。现有实车固件的 TriCore 构建及虚拟烧录仍对应 `outer-lap-lamp-exit-1`。
- 两处 ADS 配置的器件封装值均为 `bga292`。本车历史实读 CHIPID 为 `0x05476852`，归档对应 SAK-TC264DA-40F200N BC，官方封装为 PG-LQFP-144。生成上板版本前需要核对目标配置、启动头、链接段及实际擦除范围。[项目配置](https://github.com/YU-S3/Auto-car/blob/9904be83d11740349de813a4a99cfcb79c9afba4/MyGo/tc264-seekfree/.cproject) · [本车识别记录](../../docs/diagnostics/first-hardware-contact.md) · [英飞凌器件资料](https://www.infineon.com/part/SAK-TC264DA-40F200N-BC)
- 默认 `MYGO_ENABLE_DRIVE=0`，首次非零输出请求会被拒绝，应用可进入 MOTOR_CLOCK。默认 `MYGO_ENABLE_IPS=0`；即使显式启用，显示内容也限于初始化、待命及终态信息。轮速、IMU 两页实时显示还需迁移。[应用](https://github.com/YU-S3/Auto-car/blob/9904be83d11740349de813a4a99cfcb79c9afba4/MyGo/tc264-seekfree/app/vehicle_app.c)

## PC 实际运行结果

1. `python -E -B MyGo/tc264-seekfree/host/check_replay.py --cc gcc` 通过四个左弯等构造场景，以及 186 个归档图像场与 11 月 25 日基线的视觉、路线和轮速输出对照。
2. 使用仓库 README 的 `gcc -std=c11 -O2 -Wall -Wextra -Werror` 命令构建和执行 `test_vehicle_app.c`，5 ms 调度、静置标定、风机先起、输出超时、过期场和重复场通过。
3. 将本车 11 月 27 日两趟第三弯记录另行输入 MyGo 原版 `route_view` 和 `route_decide`。每一场独立按第三弯 PIVOT、两个弯已完成、出弯确认数零起算，带入对应记录的轮计数起点、末值、航向、转弯起始航向、阶段时长及停车采样电压，决策间隔 55 ms。未重新演算这两趟的前序运动。两次的第二场都与 `last-frame.bin` 逐字节一致。

| 实车记录 / 场 | MyGo 支持行 | 近 / 远列 | 位于第三弯末点时的 MyGo 结果 |
| --- | ---: | ---: | --- |
| 第 2 趟 / 2 | 52 | 58 / 77 | 故障 6，已确认 2 弯 |
| 第 2 趟 / 3 | 54 | 60 / 79 | 故障 6，已确认 2 弯 |
| 第 3 趟 / 2 | 46 | 35 / 36 | 故障 6，已确认 2 弯 |
| 第 3 趟 / 3 | 51 | 34 / 40 | 故障 6，已确认 2 弯 |

四个单场均给出有效线。第 2 趟末帧的远线超过 MyGo 的出弯范围，第 3 趟末帧仅有 46 个支持行且有侧线；实际轮差已分别达到 13,329 和 13,531。当前本车版本在同两趟停车位置对两独立场做配对，都能确认第三弯、回到直行。另有一项本车定标差异，MyGo 直行以第 48 列为参考，车身静态对中测得第 45 列。[第 2 趟](../../docs/diagnostics/route-trial/ground-outer-lap-cruise-8-1-run2/result.md) · [第 3 趟](../../docs/diagnostics/route-trial/ground-outer-lap-cruise-8-1-run3/result.md) · [本车版本回放输出](output/checks.json) · [静态标定](../../docs/diagnostics/car-baseline.md)

MyGo 的 board、control、app 分层可用于后续移植。要作为本车替代固件，先迁入后续实车版的对中、缺线与出弯逻辑及 IPS 遥测，再做同输入回归、实际 TASKING 目标构建和台架验证。
