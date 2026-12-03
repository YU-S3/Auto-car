# MyGo 本地控制方案参考版

本目录保存本地提交 `9ad4274cbbf33968317ec0b05b7b1a5f42ba1991` 的 MyGo 快照，基于 `ad5bcbf`。工程、依赖库和当时的仿真测试资料分别位于 [tc264-seekfree](tc264-seekfree/README.md)、[libraries](libraries/) 和 [simulate](simulate/)。主项目位于仓库顶层的 [MyGo](../MyGo/)。

[动力学参数](tc264-seekfree/control/vehicle_model.h) · [车身速度与双轮控制](tc264-seekfree/control/motion_servo.h) · [照片路线表](tc264-seekfree/control/route_tables.inc)

在 AURIX Development Studio 中导入本目录下的 `tc264-seekfree`，它会从同级 `libraries` 读取依赖。运行工程说明里的主机测试时，将命令中的工程路径设为 `MyGo-reference-9ad4274/tc264-seekfree`。使用外部 Track Lab 重放本目录源码时，使用 `host/numbered_replay.py --lab <Track-Lab目录> --working-tree --scratch <新输出目录>`；按仓库提交号取源码的入口默认读取顶层 `MyGo`。

本版在红线 1–24、40 圈/秒档、35% 风机的五组 PC 闭环中依次正确通过 8、20、20、20、20 个弯，完赛 0/5。本次发布的是源码参考快照。
