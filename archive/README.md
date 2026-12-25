# 历史工程索引

新开发请使用 [TC264 主工程](../firmware/README.md)。这里保留整理前提交 `758461f` 的完整工程。旧文档中的仓库根目录路径需加 `archive/` 前缀，查询历史提交时仍用当时的路径。

| 用途 | 版本与入口 |
| --- | --- |
| 正式赛道高速基线 | [V37](MyGo-R8g/mygo-r8g-v37-fast-fan90-v5000/)，5.0 m/s，风扇 90% |
| 正式赛道低速回退 | [V21](MyGo-R8g/mygo-r8g-v21-fast-fan80-v2000/)，2.0 m/s，实测修订路线 |
| 正式赛道测绘 | [V20](MyGo-R8g/mygo-r8g-v20-survey-fan60-v1000/)，1.0 m/s，保留旧停车逻辑 |
| 外环标定 | [R8c](MyGo-R8c/README.md)，顺时针和逆时针共三套 |
| 历史照片路线 | [MyGo](MyGo/tc264-seekfree/README.md)，TrackLab 的 mygo 入口 |
| 历史实车对照 | [MyGo-reference](MyGo-reference-9ad4274/README.md)，目录沿用旧名，实际版本 a16489d |

回退时单独导入相应 ADS 工程，保留它与同级 libraries 的相对位置。各版本的控制逻辑也有差异，仅切换速度参数无法复现。参见 [R8g 历史配置、实跑记录与 HEX 哈希](MyGo-R8g/README.md)。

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
