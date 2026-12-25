# 文杰杯视觉智能车

## 当前烧录状态

| 版本 | 验证状态 |
| --- | --- |
| [R8g V37 正式赛道高速版](MyGo-R8g/mygo-r8g-v37-fast-fan90-v5000/) | 当前实跑版本，巡航 5.0 m/s、风扇 90%。两趟计时器成绩 16.066 s、15.866 s，均完成 42 步，零故障。 |
| [R8g V21 正式赛道高速版](MyGo-R8g/mygo-r8g-v21-fast-fan80-v2000/) | 2.0 m/s、风扇 80%，使用测绘修订后的 42 步路线表。 |
| [R8g V20 正式赛道测绘版](MyGo-R8g/) | 1.0 m/s、风扇 60%。含测绘与高速各版的路线对照及编译说明。 |
| [MyGo 照片路线固件](MyGo/tc264-seekfree/README.md) | 使用单一最新照片路线规划器（`control/route_plan.c` + 视距制动保护）执行红线 1–24 拓扑转向与终点停车。**暂不能直接烧录上车。** 尚无 ADS/TASKING 构建生成的 HEX 和链接 `.map`，台架和实车验收待完成。 |
| [实车旧版 `outer-lap-8-entry-1`](field-tests/tc264-outer-lap-20261125/README.md) | 仓库记录的板上版本，启动扇区已烧录并读回校验。继续调试可沿用板上旧版，整圈实跑仍待验证。 |

## Soberup 参考工程

TC264 参考工程按两个业务层划分，便于分别负责运动控制与路线规划。

| 目录（相对 `soberup/upstream/`） | 职责与维护人 |
| --- | --- |
| `code/motion/` | 运动侧：电机、编码器、PID/ADRC、姿态估计、斜坡与安全停车 |
| `code/planning/` | 算法侧：图像处理、循迹偏差、路口状态、地图、路线进度、轨迹记录和速度表 |
| `code/common/` | 双方约定的接口与通用辅助函数，接口变更需双方同步 |
| `code/app/`、`user/` | 集成侧：初始化、菜单、调参、遥测、双核入口和中断调度 |
| `libraries/` | 逐飞驱动、Infineon iLLD、链接库及调试配置 |

控制流：CPU1 每帧调用 `planning_process_frame()`；CPU0 控制中断调用 `app_control_tick()`，依次记录轨迹、获取规划命令、执行运动控制、反馈速度与姿态。原中断周期、图像处理顺序及控制公式保留。

协作入口：

- `code/common/motion_api.h`：`MotionCommand` 包含基础速度、循迹偏差、轨迹速度、负压策略和转向阻尼；`MotionFeedback` 提供左右速度、累计里程和 yaw。停车仍通过 `car_stop(StopReason)` 立即执行。
- `code/common/planning_api.h`：获取规划命令、接收运动反馈、处理图像及记录轨迹。
- `code/app/control_loop.c`：两层对接与停车后的菜单提示。双方新增功能应经公共接口对接，避免引用对方私有头文件或新增跨层全局变量。

速度和里程沿用编码器计数及原控制周期，偏差沿用原图像坐标符号，角度为度。命令和反馈是 CPU0 调用栈上的对象，不新增跨核共享邮箱；反馈中的多字段不保证跨核原子快照。CPU1 的原有图像状态与共享变量机制保留。菜单与 SDK 的历史总头文件仍聚合业务头文件，因此本次分层尚不意味着算法可脱离 SDK 独立编译。

在 AURIX Development Studio 中导入 `soberup/upstream/`，使用配套 TASKING 工具链构建。`.cproject` 已为各编译配置增加分层目录的头文件路径；链接脚本为 `Lcf_Tasking_Tricore_Tc.lsl`。部分源码采用 GBK/GB18030 编码，不应批量转码。

主机检查：在仓库根目录运行 `python -m unittest discover -s tests -v`。控制回归使用 GCC 和外围函数替身，对比基线与分层实现的 240 组输入；这些检查不替代 ADS 完整编译和双核实车验证。

源码来源：Mantou-WYH/soberup-2026-public，基线提交 `7abfdac0d0156576ba5186716a7c1e42992359ca`，本地已作分层修改。尚未完成本车硬件适配、ADS 编译或实车验证。

许可见 [LICENSE](soberup/upstream/LICENSE) 和 [第三方声明](soberup/upstream/THIRD_PARTY_NOTICES.md)。
