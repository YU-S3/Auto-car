# MyGo 照片路线首弯改造方案

基线为固件 `ce6fcec`、归档提交 `6bf2cc7`，目标入口为 `MYGO_ROUTE_PLAN_MODE=1`。驱动连续采集升级与照片模式控制修复并行启动。驱动按完整场逐场交付，控制在新时序下利用新鲜观测，并在慢相机工况下验证限速降级。首弯通过后再验证连续弯、24 路标整圈及实板提速。默认模式继续使用精测编号路线。本文是实现规格和验收计划。

## 1. 基线证据与根因

| 交付周期 / 首场图龄 | 首次左转指令 | 轨迹门内转过的角度 | 结果 |
| --- | --- | --- | --- |
| 85 / 60 ms | 无 | −0.2° | 1 个有序路标，`NO_LINE` |
| 85 / 15 ms | 无 | −0.2° | 同上 |
| 40 / 60 ms | 2.680 s，过弯心约 25 mm | 1.0° | 未通过首弯，`NO_LINE` |
| 40 / 15 ms | 2.640 s，弯前约 94 mm | 13.6° | 未通过首弯，`NO_LINE` |
| 20 / 15 ms | 2.640 s，弯前约 94 mm | 13.6° | 未通过首弯，`NO_LINE` |

来源为 [12 月 2 日仿真归档](../../simulate/runs/archive-20261202/README.md)、[五组汇总](../../simulate/runs/archive-20261202/host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/camera-timing/summary.json) 和 [基准遥测](../../simulate/runs/archive-20261202/host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/run-01/telemetry.json)。门内转角由仿真地面位姿在半径 160 mm 的门内计算。控制器 `corners=1` 表示内部推进，几何评分仍可失败。此前引用的 0.261–0.384 m 来自 `straight_max_error_m`，该指标按控制器转弯计数选直段，不能直接用作弯内最大横偏。[评分器](../host/numbered_replay.py#L42-L81)

1. **采样和时间语义。** 85 ms、60 ms、10 ms 分别是基准仿真的成对交付周期、首场图龄、场间隔，实板的最高频率和当前交付周期仍待测。实板驱动确认存在四个 `FRAME_VALID` 边沿组成一批、停 DMA、解包、重启的路径。双场成功时 `completed_ms` 对应较新场末边界，照片路口用较旧的 `frame`，其实际年龄无法从这个时间戳直接得到。`VisionPacket.captured_ms` 当前赋值为视觉步骤收到的 `now`，也不能当作曝光时间。[驱动](../board/board_camera.c#L221-L239) · [双场交付](../board/board_camera.c#L349-L405) · [路口调用](../app/vehicle_app.c#L589-L600) · [历史实拍](../../simulate/runs/archive-20261130/docs/diagnostics/track-camera-20261124-150730/result.md)
2. **寻口和预减速。** 约 3.0 m/s 时，85 ms 两次交付之间相隔约 255 mm。现有检测只扫第 24–96 行，触发还要求两次端口匹配、`cy` 不减且 `cy ≥ 52`。日志未记录各帧 `JunctionView` 和拒绝原因，因此可以确认两组未触发，具体掉在扫描、端口、去抖或行号哪一关须回放复核。即使触发，照片模式也从直道巡航直接进入 `PIVOT`，94 mm 相当于约 31 ms 的原速行程。两种低图龄工况均失败，说明交付周期缩短以后仍需解决制动与接管。[检测](../control/vision.c#L509-L566) · [触发](../control/route_plan.c#L159-L193) · [轮速目标](../app/vehicle_app.c#L270-L307)
3. **转弯和出弯。** 视觉邮箱回调既接收路口又推进转向状态。`rolling_turn()` 用实测入弯航向加 90° 当目标，`route_plan_update()` 却用路线表的目标航向和 ±18° 窗口判完成。照片模式回到 `STRAIGHT` 后马上请求巡航转速，实际轮速仍受目标整形、PI 和电压预算约束。三个发生转向的样本在切回直行 162–182 ms 后报 `NO_LINE`。440 ms 预算从上一次有效线时间戳计算，持续覆盖 `PIVOT`；日志足以确认计时规则和停机时序，缺少逐帧有效线刷新事件，无法重建每一次预算消耗。[弯中控制](../control/outer_lap.c#L236-L276) · [阶段推进](../app/vehicle_app.c#L648-L674) · [失线规则](../app/vehicle_app.c#L270-L302)
4. **直道方向。** 基准逐帧数据在靠近弯心前横移约 28 mm，偏航角速度约 −2.3°/s。照片模式有效线分支以像素误差生成轮速差，双轮各有 PI，缺少用实测偏航角速度闭合方向环的路径。方向符号、侧偏和轮驱不对称须用镜像和扰动试验分别验证。[直行控制](../app/vehicle_app.c#L284-L302) · [双轮调节](../app/vehicle_app.c#L327-L359)
5. **验证入口。** 当前 `numbered_replay.py` 从提交快照编译编号模式，并依赖完整外部 Track Lab。12 月 2 日目录保存了结果和查看器。照片模式的可复跑场景、时序矩阵和模型哈希需要落实到现有主机入口，固件改动和评分器也要用同一套输入对照。[现有回放入口](../host/numbered_replay.py#L149-L232)

## 2. 从参考实现提取的做法

| 参考及代码证据 | 适用做法与迁移条件 |
| --- | --- |
| **Soberup** 双爬虫以同侧出边、无顶部贯通和出边行判断锐弯。三叉由单帧几何和可选里程窗裁决。 | 同一场利用入口纵线、预期横臂、框外延伸和元件否决形成强候选。单帧可降低速度。执行转向还要有物理距离、车速预条件和当前步匹配。里程窗用于已提供且标定过段距的步骤。Soberup 的地图强制触发依赖记录路线。[锐弯与假三叉](../../../soberup/upstream/code/planning/element_line.c#L145-L220) · [状态机](../../../soberup/upstream/code/planning/state_control.c#L400-L478) · [里程窗](../../../soberup/upstream/code/planning/route_progress.c#L400-L456) |
| **Soberup** 在 IMU 中断更新弯尾阻尼，特定三叉允许切到 `fork_exit_pending`，视觉侧完成状态收尾。转向 PD 在视觉误差死区保留陀螺仪阻尼。 | CPU0 控制节拍收角和限制运动，CPU1 提供新图证据。40°、60° 和 2 倍属于该参考车的设定。阻尼结构可借鉴，MyGo 应按实测 yaw 方向、实际 IMU 更新周期及轮驱标定增益。[状态机](../../../soberup/upstream/code/planning/state_control.c#L81-L127) · [中断入口](../../../soberup/upstream/user/isr.c#L45-L62) · [转向控制](../../../soberup/upstream/code/motion/controllers.c#L148-L174) |
| **MyGo 历史外圈和当前编号模式** 已有按交付间隔限速、预减速、航向预判；编号模式还按场龄与航向筛选出口证据，分阶段恢复速度。 | 复用像素几何、观测质量、预测收角和速度许可思想。照片模式只维护当前路口及局部出口坐标。编号模式的全局站号、外圈固定弯数与历史场地里程留在其来源模式。[历史限速](../control/outer_lap.c#L184-L229) · [编号弯尾和出口](../control/numbered_course.c#L95-L250) |
| **Nav2 RPP** 支持将跟踪前瞻与曲率前瞻分开，按曲率调节速度。**TUM** 对已知路径向后传播制动上界，再向前施加加速约束。 | 近线确定当前方向，远端路口确定何时减速。照片模式可用局部距离和实测减速包络计算速度上界。精测编号模式已有按路线生成速度表的逻辑。[Nav2 参数](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html) · [RPP 论文](https://arxiv.org/abs/2305.20026) · [TUM 实现](https://github.com/TUMFTM/trajectory_planning_helpers/blob/master/trajectory_planning_helpers/calc_vel_profile.py) · [本机速度表生成](../host/plan_numbered_speed.py) |
| **WPILib** 按测量时间处理视觉延迟，并支持有限角速度、角加速度和末端速度约束。**OpenCV** 给出平面单应性标定方法。 | 图像与编码器、航向对齐到同一时钟，使用短历史插值补偿；弯尾同时看角差与角速度；用地面标尺获得图像点到地面的距离和误差范围。使用本机 C 实现及台架数据。[位姿估计](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html) · [梯形剖面](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/trapezoidal-profiles.html) · [平面单应性](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html) |
| **onsemi MT9V034 数据手册** 给出全分辨率标称 60 fps、读出模式和帧时序。 | 用 `0x0D` 核对 4×4 合并，用 PCLK、消隐、曝光及 `FRAME_VALID` 测量核算此板场频。历史 96×120 是驱动解包后的输入尺寸。器件标称值和读取模式均不能证明本车已经达到 100 Hz。[传感器手册](https://www.onsemi.com/pdf/datasheet/mt9v034-d.pdf) · [板级初始化](../board/board_camera.c#L306-L337) |

## 3. 目标架构与状态归属

```mermaid
flowchart LR
    DMA["板级 DMA 和场元数据"] --> Vision["CPU1 巡线、路口、出口证据"]
    Vision --> Mailbox["最新视觉证据邮箱"]
    Mailbox --> Route["CPU0 照片路线状态和局部位姿"]
    IMU["IMU 和编码器历史"] --> Route
    Route --> Motion["均速限制与偏航控制"]
    Motion --> PI["双轮 PI、功率预算和保护"]
    Route --> Hint["当前步骤与出口搜索走廊"]
    Hint --> Vision
```

CPU1 只提取观测并发布结果。CPU0 消费邮箱后把证据放入缓存，控制节拍在更新 IMU、编码器和独立保护后统一推进路线，每拍生成一次有效轮速目标。高速和低速仍用 2/5 ms 节拍，偏航使用带采样时间的新陀螺仪数据。`route_plan` 拥有照片步骤状态，`RouteControl.phase` 保留给调度、保护、屏显和既有日志，并从照片状态投影。恢复状态在遥测新增独立字段，现有数值相位和故障码继续可读。

| 状态 | 进入与退出 | 输出和故障处理 |
| --- | --- | --- |
| 寻口 `STRAIGHT` | 路线步指定预期端口。首个可信候选进入 `APPROACH`。 | 相机间距和有效视野约束巡航。失去可用线则降速并检查直道失线预算。 |
| 逼近 `APPROACH` | 缓存候选和捕获位姿，按实际行进距离更新到弯心剩余量。空间匹配、车速与新鲜度达到条件后进入 `PIVOT`。 | 跟入口线减速。弱候选只降低速度，经过有限距离仍无法确认则退出候选或停驱。制动空间已不足时保持制动并记录原因。 |
| 转向 `PIVOT` | 以起跑航向加路线目标建立绝对出口目标，用符号一致的角差与实测角速度收口。姿态稳定后进入恢复状态。 | 维持弯速上界和可用差速，限制转向时长、行进距离及超转。独立 IMU、相机交付和驱动保护继续运行。 |
| 出口恢复 | 每个出口绑定当前步骤及捕获序号。第一张可信远线提供有限修正与回速许可，两张独立同向观测且近线实测、姿态稳定后推进步骤。 | 还未见线时以限速惯导搜索，计时和里程双限。一旦证据失效取消回速许可，超预算则停驱。恢复期间检测的下一个路口仅作为保守减速提示，待当前步推进后重新验证。 |
| 终点停车 | 末弯确认后执行独立的终点条件。 | 终点需有已标定停点距离或可验证的终点观测。当前照片表零距离 `ROUTE_STOP` 会立即停车。全程验收前为该项补齐可检验的终点契约。 |

## 4. 按目录实施

路径相对 `MyGo/tc264-seekfree`。每阶段以测试结果推进，照片功能独立可验证。现有编号控制改动只涉及必要的共享接口适配，并以固定表回放校验。

### A. 建可复跑基线和诊断

- [x] `host/numbered_replay.py` 增加显式路线模式 `--route-mode`、时序覆盖参数 `--camera-period-ms` / `--capture-age-ms` / `--field-gap-ms` / `--camera-phase-ms` 与工作树 `--scratch --working-tree`。保留当前默认编号构建，并通过临时快照注入 `-DMYGO_ROUTE_PLAN_MODE=1`；离线审计与 `test_numbered_replay.py` 已通过（完整外部 Track Lab 闭环五组实跑待在持有外部 Lab 的环境执行）。[当前入口](../host/numbered_replay.py)
- [x] `app/vehicle_app.c` 的定长诊断 `VehicleTrace` 与 `vision_timing` 增加候选端口、`cy`、观察年龄、交付间隔、目标均速/yaw、状态/原因及退出确认数，并将相机活性、最近有效直线与可信出口时间分开管理（目标机探针自身开销待实板测量）。
- [x] `host/numbered_replay.py` 保留原物理门评分，并增加 `first_bend` 入口纵向距离、实际转弯区间、出口切线横偏、首个可信出口时间与外轮饱和占比；离线归档基准遥测 13 项评分键复算校验通过。

### B. 建立逐场时序和路口观测契约

- [x] `board/board.h` 定义 `BoardCameraField {sequence, start_ms, end_ms}`，由 `board_camera_take_fields()` 返回逐场序号与起止边界，保留 `board_camera_take()` 兼容；照片路口优先选取较新完整场。
- [x] `control/vision.c`、`control/vision.h` 保留 `vision_detect_junction()` 和臂延伸校验，并将三带阈值与扫描起始行号抽为 `vision_junction_thresholds()` 共享入口（`PHOTO_PREVIEW_ROW=16`）；186 场实车样本保持零误报。
- [x] `app/ipc_mailbox.h` 与 `app/vehicle_app.c` 发布实际观测/支撑时间及不确定度，CPU0 维护 96 槽 `PhotoPose` 时钟历史并按带环绕时间差插值，重复、乱序、过期及跨步帧均不推进计数；`host/test_vehicle_app.c` 已补齐逐场元数据虚拟相机桩。

### C. 实现可观测限速、制动和局部入弯

- [x] `control/camera_geom.h` 提供 `vision_ground_range_mm()` 共享查表入口，`numbered_course.c` 复用同一实现且通过编号回归。
- [x] `control/route_plan.c/.h` 拆分 `route_plan_submit_photo()` 与 `route_plan_tick_photo()`，基于捕获位姿与增量里程计算局部窗口，以物理距离、空间一致两帧与速度/时间余量替代静态 `cy >= 52` 触发。
- [x] `control/course_dynamics.h` 收纳照片模式几何/距离阈值，`control/route_plan.c` 与 `app/vehicle_app.c` 按近期交付间隔与时间不确定度输出 `observe_limit_mm_s`（实际传感时序待实板标定后更新）。
- [x] 入弯限速根据 `d_now = d_img - Δs_odo` 扣除几何误差与执行滞后，由 `photo_brake_limit()` 提前制动，制动窗不足时按规则停止发大差速并触发 `PHOTO_REASON_BRAKING_WINDOW`（实车滑行减速度下界待实板标定）。
- [x] `app/vehicle_app.c` 在 `control_tick()` 内基于编码器增量触发 `PHOTO_APPROACH → PHOTO_PIVOT`；代码侧低/高速单元测试通过（完整闭环五组时序待外部 Track Lab 运行）。

### D. 完成偏航闭环和出弯接管

- [x] `control/route_plan.c` 锁存相对起跑坐标的绝对 `exit_heading_mdeg`，以统一环绕计算 `e_pred` 提前收舵并检查角速度收敛阈值，`test_photo_route.c` 已覆盖左右镜像与 ±180° 跨界。
- [x] `app/vehicle_app.c` 与 `control/wheel_speed.c` 将照片模式方向外环升级为横偏/切线 + 正交航向生成 `yaw_ref`，高频叠加 `yaw_valid` 门控陀螺仪反馈与 `wheel_effort_observed()`，优先在可转均速内分配差速余量。
- [x] `control/vision.c`、`app/vehicle_app.c` 与 `control/route_plan.c` 复用 `vision_exit_stripe_thresholds()` 与 `ControlHint` 局部走廊，按 2 帧一致远端 + 实测近线分级恢复并推进步骤。
- [x] `app/vehicle_app.c` 分离直道 440 ms 失线、弯中转向预算与出口恢复预算，均可在超时/越限时触发停驱切断；`MYGO_NUMBERED_PHOTO_PLAN[22].dist_mm` 已补齐 `2556` 并支持出口投影终端制动。

### E. 首批并行升级连续采集与逐场交付

- [ ] `board/board_camera.c`、`board/board_camera_config.h`、`user/isr.c` 在禁驱台架采集连续至少 30 s 实板数据（对比 `-DMYGO_CAMERA_CONTINUOUS=0` 与默认 `1`），核对 `.map` 中 `__INTTAB_CPU1`（`inttab1.lsl`）、DSPR、栈与 CSA 余量，并读取 `camera_stats` / `vision_timing` 与 CPU0 漏拍。[ADS 与台架流程](../../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md)
- [x] 实施连续 DMA 并设为目标默认模式：`board/board.h` 在 `__TASKING__` 下默认定义 `MYGO_CAMERA_CONTINUOUS=1`（保留 `-DMYGO_CAMERA_CONTINUOUS=0` 批采路径供 A/B 对照与回退），`board/board_camera.c` 使用 `3 × 16,000 B` 环形链表、`camera_block_isr` 向量 61、区间/序号/8 B 写护栏校验与 `TRL`/覆写 resync，CPU0 全程不等待 DMA。
- [x] `app/vehicle_app.c` 在 `MYGO_CAMERA_CONTINUOUS=1` 下取消固定 `VISION_INTERVAL_MS` 节流，用乒乓缓冲复用上一场组成滑动双场，清晰直道跳过重轮廓分析，并复用 `vision_frame_thresholds()` 共享单场阈值（CPU1 实板 P99 耗时待台架测量）。
- [x] CPU0 每拍仅消费最新序列 `VisionPacket`，分层记录 `vision_timing`（`taken`、`published`、`consumed`、`sequence_gaps` 与耗时直方图）；`test_vehicle_app.c` 已验证 10 ms 连续双场无节流发布与缓冲交替（高负载注入实测待台架验证）。[Infineon TC26x 文档入口](https://www.infineon.com/products/microcontroller/32-bit-tricore-microcontroller/32-bit-tricore-aurix-tc2xx/aurix-family-tc26xt)

## 5. CPU1 逐场处理能力与验证方法

### 可用证据

- 当前构建的 PLL 配置为 200 MHz。以下周期换算假设 CPU1 实际运行在 200 MHz，台架用 `IfxScuCcu_getCpuFrequency(IfxCpu_ResourceCpu_1)` 或经核对的时钟寄存器读数确认，再按 STM 自身频率换算计时。相机解包后每场 96×120，计 11,520 B。CPU0 控制核的周期单独验收。[PLL 配置](../../libraries/infineon_libraries/Configurations/Ifx_Cfg.h#L39) · [双核台架计划](../../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md#L13) · [相机尺寸](../board/board.h#L13)
- 2026-11-27 `outer-lap-cruise-8-1` 留存 32 次上板决策。按 nearest-rank 重算 CSV，`capture_ms` 中位 57.25 ms、P95 63.3 ms、最大 63.5 ms，`vision_ms` 中位 12.90 ms、P95 与最大均为 20.1 ms。两项分栏计时。12.90 ms 的倒数约 77.5 次/s，20.1 ms 的倒数约 49.8 次/s，两者仅用于旧处理负载的量级估算。旧固件与当前 CPU1 逐场架构、算法和计时边界不同。这 32 次样本也不足以证明最坏耗时。[旧版实车记录](../../simulate/runs/archive-20261130/docs/diagnostics/route-trial/ground-outer-lap-cruise-8-1-run1/result.md#L12) · [原始 timing CSV](../../simulate/runs/archive-20261130/docs/diagnostics/route-trial/ground-outer-lap-cruise-8-1-run1/decisions.csv)
- 当前应用仍有高速 12 ms、低速 55 ms 的最小视觉节拍。即使连续 DMA 已完成，若继续用同一节流，逐场结果上界分别约 83.3 次/s、18.2 次/s，实际值还受场相位、计算与调度影响。每场主分析可能发生多次阈值与轮廓遍历，断线时还会分析第二场并尝试多级恢复。12 月 2 日归档的 `vision.us` 属于 PC 模型侧记录，本节的板上预算使用独立的 STM 计时。[应用节拍](../app/vehicle_app.c#L436-L458) · [档位定义](../control/outer_lap_params.h#L19-L43) · [重路径](../control/vision_features.c#L489-L583)

### 目标档位和预算

候选放行预算采用单场间隔的 80%，预留其余 20% 给突发、ISR 和共享总线波动。CPU1 的单场服务耗时包括 ISR 摊销、一次解包、当前场必要特征和结果发布。采集可与处理重叠，分别统计处理耗时、排队时间和消费图龄。表内数字是目标门槛，实际交付受实测传感帧率、DMA 完整场速率和 CPU1 服务能力中的最小值约束。

| 逐场目标 | 平均场周期 | CPU1 每场预算 | 200 MHz 等效预算 | 定位 |
| ---: | ---: | ---: | ---: | --- |
| 50 fps | 20.00 ms | 16.00 ms | 320 万周期 | 首档基础链目标。旧版中位有余量，尾部超预算，必须在当前链复测。 |
| 60 fps | 16.67 ms | 13.33 ms | 267 万周期 | 下一档。旧版中位已接近预算，优先消除重复解包和重复阈值扫描。 |
| 75 fps | 13.33 ms | 10.67 ms | 213 万周期 | 优化验证档。 |
| 100 fps | 10.00 ms | 8.00 ms | 160 万周期 | 基础链进阶目标，依赖足够快的实测传感场频和计算链。 |
| 120 fps | 8.33 ms | 6.67 ms | 133 万周期 | 容量对照档，暂无本车达标证据。 |

### 如何测出实际速率

1. `board/board_camera.c` 记录 `FRAME_VALID`、DMA 封存、解包开始和结束时刻。`app/vehicle_app.c` 在 STM 上分别标记基础视觉结束、选做恢复/识别结束、CPU1 发布和 CPU0 首次消费时刻。按场序号连接记录，使用定长缓冲与在线直方图，停驱后导出。测量记录探针自身开销和回绕处理。
2. 每档稳定运行至少 30 s。覆盖清晰直道、路口、弯尾、断线、打印元件与低对比画面。分别报告传感边沿速率、有效解包速率、基础处理速率、完整处理完成速率、消费结果速率、分支 P50/P95/P99/最大耗时、积压水位和丢场原因。连续输入实测 P99 服务耗时达到场预算、有效场无软件跳帧、消费图龄达标且 CPU0 无漏拍时，该档才算通过。另按现有台架计划核对高速 CPU0 单拍最长 1.6 ms 的初始门槛。[板端验收门槛](../../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md#L13)
3. `control/vision.c` 让当前场的阈值、入口线与路口/出口必要结果共享，上一场只补充独立证据。`control/vision_features.c` 将完整轮廓、分类和多级恢复作为条件工作，给每场重分支执行上限，并记录降级结果。若基础处理实测能跑 100 fps，完整恢复仍可能只能按需运行。每次减少计算量都用同一历史帧集验证近远白线、路口端口和出弯误报。

## 6. 实施顺序与阶段交付

下表按验收顺序执行。阶段 3、4 可在阶段 1 完成后使用虚拟板提前开发。它们进入实车集成前，须完成阶段 2 的驱动验收。

| 阶段 | 架构与代码落点 | 退出条件 |
| --- | --- | --- |
| 0 · 复现与建立基线 | `host/numbered_replay.py` 固定编译模式、场景和五组相机时序。`app/vehicle_app.c` 加诊断，记录旧驱动 `FRAME_VALID`、DMA 和有效帧的速率。对应 A 及 E 的基线测量。 | 归档五组输入与基线结果。若外部 Track Lab 未就绪，单独标记闭环复跑阻塞。轮驱禁用台架留存计时与丢场数据。 |
| 1 · 打通板端路径和时序契约 | `user/isr.c`、`Lcf_Tasking_Tricore_Tc.lsl` 核对 DMA4 指向的 CPU1 向量 60 与 `__INTTAB_CPU1`。当前 ISR 登记在表 1，LSL 指向表 0，需在 ADS 的 `.map`、BIV 读数和实板 ISR 计数上确认并修正。`board/board.h`、`app/ipc_mailbox.h` 和虚拟板统一逐场时间和序号。对应 B。 | CPU1 DMA4 请求与 ISR 计数匹配。两种采集模式使用同一帧元数据接口。重复、过期和跨步帧均不能推进计数。CPU0 的 2/5 ms 调度与输出保护通过回归。 |
| 2 · 交付连续 DMA 和逐场基础视觉 | `board/board_camera.c` 连续封存完整场，`app/vehicle_app.c` 按新场调度并滑动配对，`control/vision*.c` 共享每场中间结果及限制重分支开销。保留批采路径做比较。对应 E。 | 正常负载下有效场均完成基础处理，并按本节方法确认 50、60 fps 候选档实际能力。若实测传感器更慢，记录传感链上限。P95 图龄较批采下降，无新增 CPU0 漏拍，通过 DMA 覆写与坏场恢复测试。发布实测上限，随后再试 75、100 fps。 |
| 3 · 完成预减速与入弯 | `control/camera_geom.h`、`control/route_plan.c/.h`、`control/course_dynamics.h` 和 `app/vehicle_app.c` 落实距离查表、时序限速、制动包络和高频控制拍触发。对应 C。 | 慢相机和实测时序均能在左右弯上提前减速、在物理窗口内进入转向。错误候选只允许减速，制动不可达时触发明确的降级或停驱路径。 |
| 4 · 完成偏航与出口闭环 | `control/route_plan.c`、`control/outer_lap.c`、`control/wheel_speed.c`、`control/vision.c` 和 `app/vehicle_app.c` 统一角度基准、方向反馈、远近线接管与恢复预算。对应 D。 | 左右首弯通过独立物理门、确认正确出口并推进路线一步。缺线和超时能切断输出，编号模式通过固定表回归。 |
| 5 · 整圈和实车逐级放行 | `host/` 评分和日志归档验证连续弯、24 路标、22 转向与停车。复核 ADS `.map`、DMA 与控制节拍，使用台架实测参数更新 `docs/calibration.md`。 | 按下节矩阵通过连续弯、整圈、禁驱台架与低速实车。每次提速用该档车体响应、实际图龄和可用制动距离复测。 |

## 7. 验收矩阵

| 验收级别 | 输入与通过条件 |
| --- | --- |
| C 单元与控制集成 | 在 [README 的 GCC 回归命令](../README.md#L60-L91) 基础上，用 `-DMYGO_ROUTE_PLAN_MODE=1` 分别运行高、低速应用测试。扩展 `host/test_vision_opt.c` 覆盖左右、真实断线、元件横臂、远端真出口和错误出口。扩展 `host/test_vehicle_app.c` 覆盖新旧场、乱序/重复、跨步、编码器补偿、高速图龄、IMU 更新空档、单帧减速、物理窗口触发、转弯超限、恢复超限与实际 PWM 切断。继续运行编号模式三条既有回归。 |
| 闭环首弯 | 固定车模、地图、IMU 和相机五组对照；各组合再覆盖一个交付周期内四个等分相位及左右镜像。首弯进入正确 `APPROACH`，实际降速早于 `PIVOT`，独立物理门评分通过，锁定对应出口并推进一步，无错误加速、误计弯或 `NO_LINE`。记录每组实际速度，达到 40 rps 的工况单独标记。 |
| 连续弯与整圈 | 加入左左、左右短连接、带灯泡出口和直穿路口。按现有评分通过 24 个有序路标、22 次真实转向及起点停车，基线现用停车半径 80 mm、航向容差 15°，且输出为零。记录首次可信出口、恢复速度、降速开始位置、轨迹误差和故障原因。编号模式用固定速度表复跑，比较路线结果和切断行为。[现有整圈判定](../host/numbered_replay.py#L60-L81) |
| 实板和实车 | 先验证 ADS 产物与 2/5 ms 实时性、每场元数据、相机数据完整性和输出联锁。其后按低速首弯、左右弯、短连接、整圈、逐步提速的顺序验证。每次提速依据实际 PWM、地速、制动距离、最长图龄和偏航收敛包络。仿真模型和相机标称值只作为候选参数来源。[板级约束](hardware.md) · [现有标定](calibration.md) |

按阶段 0–5 留存交付与验收证据。集成验收同时覆盖实测连续时序及 85/60 ms 降级工况。公开资料按原项目入口引用，其参数用于比对方法，MyGo 的数值由本车标定与回放决定。[Infineon TC26x 文档入口](https://www.infineon.com/products/microcontroller/32-bit-tricore-microcontroller/32-bit-tricore-aurix-tc2xx/aurix-family-tc26xt)
