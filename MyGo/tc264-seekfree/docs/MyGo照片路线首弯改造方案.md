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

- [ ] `host/numbered_replay.py` 增加显式路线模式和三项时序覆盖参数 `--camera-period-ms`、`--capture-age-ms`、`--field-gap-ms`。保留当前默认构建。通过完整外部 Track Lab 的构建接口传入 `MYGO_ROUTE_PLAN_MODE=1` 并在结果中核对 `case`、编译宏、提交号、模型和可执行文件哈希。基线固定 `ce6fcec`、`dimensions-v2`、40 rps 档、35% 负压和原始动力配置；五组各独立运行。完整 Track Lab 需提供 `mygo.py`、`plant.py`、`mygo_archive.py`、`mygo_vision.py`、`course_map.py` 和地图资源，仓库现有归档可用于对读结果。若版本或哈希无法对齐，记录差异并保留可独立执行的 C 单元回归。[当前入口](../host/numbered_replay.py#L149-L231)
- [ ] `app/vehicle_app.c` 的定长诊断和 host 序列化增加候选端口、`cy`、支持度/拒绝原因、有效观测年龄、参考/实际均速、目标/实测 yaw、当前限速来源、状态转移原因、出口场与确认数、实际 PWM。日志可在相位变化和新场到达时写入；关闭诊断时测量控制开销。将相机活性、最近有效直线和最后可信出口三个时间分别记录。
- [ ] `host/numbered_replay.py` 保留原物理门评分，并增加入口纵向距离、实际转弯区间、出口切线横偏、首个可信出口时间和外轮限幅占比。新增评分只消费仿真真值，控制器输入仍为相机、编码器和 IMU。为旧遥测样本校验兼容读入。

### B. 建立逐场时序和路口观测契约

- [ ] `board/board.h` 定义轻量场元数据，每场独立携带序号、开始/结束时刻、估计观测时刻及时间不确定度。`board/board_camera.c` 从已有相邻场边沿构造元数据，第一版保留现有批采。曝光中心未实测前，以明确标注的边沿时间近似，并将未知曝光延迟计入不确定度。照片路口优先选较新且已通过解包验证的场，回退单场时使用该场自己的元数据。
- [ ] `control/vision.c`、`control/vision.h` 保留 `vision_detect_junction()` 和臂延伸校验，将现有端口、行号补充为可追溯的支持信息。优先检验宽度、入口线、预期侧臂和元件否决。远端候选用于提前降速，采用扩展扫描前先用历史实拍回放检验误报；若单帧不足以区分横臂，维持低速直到有独立确认或预算耗尽。
- [ ] `app/ipc_mailbox.h` 发布每类观测实际使用的场与时间。保留发布序号与相机序号的区别。应用在 CPU0 保存覆盖有效帧年龄上界的固定长 `{time_ms, odo, heading}` 历史，按带环绕的时间差插值，在历史之外的包不得推进路线。重复、乱序、过期包不增加确认计数。相机活性和有效线有各自的更新条件。若观测来自跨场融合，传递使用的两场时间范围，按较老证据计算安全余量。同步调整 `host/test_vehicle_app.c` 的虚拟相机及外部 Track Lab 虚拟板接口。[现有邮箱](../app/ipc_mailbox.h#L34-L94) · [板级接口](../board/board.h#L41)

### C. 实现可观测限速、制动和局部入弯

- [ ] `control/camera_geom.h` 提供像素点到地面距离的查表入口，行号与距离按实际安装位置和解包方向标定。记录距离单调性、视场边界、远近端误差及无效区。`numbered_course.c` 的 `corner_range_mm()` 可用于 PC 首轮投影对照。查表共享须证明两种模式坐标和默认表一致，保留编号回归。[现有距离表](../control/numbered_course.c#L137-L146)
- [ ] `control/route_plan.c/.h` 在现有 `RouteStep` 和 `RoutePlanState` 上明确“提交视觉观测”和“推进控制节拍”两个入口。路口候选和锁定对象携带步骤号、观测场、地面距离下界和捕获里程。窗口使用捕获位姿和当前推进量，当 `dist_mm=0` 时走纯视觉路径。首先匹配 `expected_ports`，再检查新场几何是否与里程预测相容。候选过期、行进方向不一致、超过局部窗或跨步均清除。每个路口只消费一次，退出后下一步须在新的空间位置重新确认。将静态 `cy ≥ 52` 从唯一开关改为物理距离和可达车速条件。
- [ ] `control/course_dynamics.h` 收纳有来源的制动、时序与视觉距离参数。`control/route_plan.c` 输出当前路口可接受的速度上界。设 `D_confirm` 为按标定和回放取得的有效确认带下界，`T_gap` 为近期新场交付间隔的保守上界，`T_age` 为曝光到控制的剩余不确定时间或尚未补偿的年龄，`N` 为所需独立观测数。按最不利采样相位预留 `N × T_gap`，把允许的空间位移和图龄预算换成 `v_observe ≤ D_confirm / (N × T_gap + T_age)`。尚无可靠时序或有效确认距离时采用已验证低速档。对图龄已用编码器扣掉的观测，不重复扣除同一段位移。
- [ ] 入弯限速先算 `d_now = d_img − Δs_odo`。有效距离 `d_eff` 再扣地面距离误差、轮速执行滞后的行进距离和转向建立余量。用实测制动包络的保守下界 `a_brake` 反推 `v_brake = sqrt(v_turn² + 2·a_brake·max(d_eff, 0))`，与巡航上限、可观测限速、下步逼近、低电压及附着许可取小值。若采用速度相关的滑行数据，直接用标定包络反查速度。轮速目标整形参数描述命令斜率，不能替代实测减速度。空间不足且实际速度仍高于可行入弯速度时，不发大差速并报告制动窗口不足。
- [ ] `app/vehicle_app.c` 在消费视觉后缓存证据，在 `control_tick()` 内用当前编码器推进 `APPROACH → PIVOT`，无需等待下一帧。首轮在 85/60 慢相机工况验证低速左、右弯的预减速和转向进入位置，并检查干扰样本。完整首弯由 D 实现后验收。40 rps 是待验能力，车速许可优先服从回放和实测预算。[当前高频控制](../app/vehicle_app.c#L401-L432) · [现有阶段切换](../app/vehicle_app.c#L648-L674)

### D. 完成偏航闭环和出弯接管

- [ ] `control/route_plan.c` 进入转向时锁存 `start_heading`、当前动作方向与相对起跑坐标的绝对 `exit_heading`。全程以同一环绕和正负约定计算目标、角差、超转和直道参考。`control/outer_lap.c` 的 `rolling_turn()` 可抽取接收显式目标的窄接口，照片调用显式目标，既有调用保持原计算。转角判定用 `wrap(exit_heading − heading)` 和已转角，收口用 `e_pred = e_rem − τ_eff·ω_forward` 逐步降低同向请求。到固定角度同时仍在快速旋转时维持收敛。`τ_eff` 和离开转向的角差、角速阈值由左右弯响应测得，并验证 ±180° 环绕及右弯符号。
- [ ] `app/vehicle_app.c` 与 `control/wheel_speed.c` 把照片模式方向外环从纯像素轮速差改为物理横偏/切线与参考航向生成 `yaw_ref`，高频方向反馈使用 `yaw_ref − yaw_measured`。首轮保留独立轮 PI，由方向控制在轮速目标域分配有限差速，用差速运动学将角速度换算为 `Δv=(轮距)×yaw`，结合正向最小轮速、单轮上限和电压预算优先保留可用转向余量。避免轮速整形抹去必要差速。记录真实 PWM，验证零侧偏持续偏航、左右扰动和饱和后的恢复。短时缺线保持由可信方向与惯导导出的目标并限制均速，不依赖旧像素持续加速。[轮速接口](../control/wheel_speed.h) · [编号分配器参考](../control/numbered_course.c#L401)
- [ ] `control/vision.c` 复用 `vision_exit_stripe()`。照片模式根据已锁定的路口捕获位姿、入口方向和预期出口方向建立局部走廊，由 `ControlHint` 带当前步 ID、预计近远坐标，CPU1 返还该步的远近实测支持与场时间。远线候选拒绝横臂、反方向、旧步骤和超出空间/航向误差的包。实测近线和外推近线分别标记。`app/vehicle_app.c` 接收匹配出口后，从惯导方向过渡到出口切线，再恢复横偏反馈。恢复限速按无可信线、首张可信远线、两场一致且有实测近线逐级放开，下一弯过近则继续服从制动上界。[既有出口观测](../control/numbered_course.c#L148-L250) · [视觉接口](../control/vision.h)
- [ ] `app/vehicle_app.c` 将直道失线预算、PIVOT 转向预算和出口恢复预算分开。相机交付仍有全程活性超时，保持 IMU、欠压、倾角、按键和独立 STM 输出看门狗。出口恢复从控制状态进入该阶段计时，同时受实际行程限制。超限调用现有切断路径，测试三路 PWM 归零。禁止用人工更新时间戳掩盖未见线。`route_plan.c` 在出口确认后推进步骤。整圈首版用 `ROUTE_STOP.dist_mm` 配置末弯出口锚点至停车点的标定段距，以已锁定的出口位置为里程零点，按同一制动包络将目标降至零。只有实际低速且进入停车容差才置 `PARKED`，超过终点窗口按故障停驱。若赛场要求全程无段距先验，再为可确认的终点视觉特征定义独立步骤输入。[现有保护](../app/vehicle_app.c#L417-L424) · [切断路径](../app/vehicle_app.c#L160-L173) · [终步逻辑](../control/route_plan.c#L107-L136)

### E. 首批并行升级连续采集与逐场交付

- [ ] `board/board_camera.c`、`board/board_camera_config.h`、`user/isr.c` 在当前批采驱动先采集连续至少 30 s 台架数据。分别量传感 `FRAME_VALID` 间隔、每场结束到解包完成、组发布间隔、CPU0 消费年龄、丢场及 `TRL`；报告中位数、P95、最大值和序号跳变。以同一光照、配置和时钟比较。检查 `Lcf_Tasking_Tricore_Tc.lsl` 与 ADS `.map` 中 DSPR 放置、栈及 CSA 余量，并报告 CPU0 漏拍。首次台架使用 `MYGO_ENABLE_DRIVE=0`。[ADS 与台架流程](../../../docs/superpowers/plans/2026-12-01-mygo-tc264-corner-execution.md)
- [ ] 实施连续 DMA。每个 `FRAME_VALID` 边界封存刚结束的完整场的字节区间、序号和时间戳，DMA 继续写入下一段。CPU1 仅解包已封存且仍受保护的完整场，发布前再校验该区间的所有权和序号。根据 TC26x 手册和 ADS `.map` 确认描述符链、原始数据最坏占用、场指针一致性及缓冲布局。DMA 追上消费者、边界丢失或出现 `TRL` 时统计并丢弃受影响场，重新同步。保留批采构建供 A/B 和回退，CPU0 全程不等待 DMA。
- [ ] `app/vehicle_app.c` 的轻量巡线、路口和出口提取改为新场驱动。正常负载下，每个完整场都能启动一次基础处理，取消固定 `VISION_INTERVAL_MS` 对该路径的逐场节流。对 `frame[n−1]` 和 `frame[n]` 做滑动双场，`frame[n]` 到达就可更新结果，下一场可复用已解包的 `frame[n]`。双场按真实序号去重，跨丢场或超龄时回退单场。较重的元件识别或恢复按需执行，并实测 CPU1 的处理耗时。
- [ ] CPU0 每拍优先使用最新有效结果。满载时优先保住新鲜度，记录因超载被合并或丢弃的场，旧帧不得排队追算。按 `FRAME_VALID` 边界数、完整可解包场数、CPU1 处理场数和 CPU0 消费结果数分层计数。正常负载下验收每个有效场完成一次基础处理并具备发布机会，P95 消费图龄较批采下降，CPU0 无新增漏拍。高负载注入验证有界延迟、丢场可解释、无撕裂或重复确认。连续模式通过实板验证后替换当前路径。[Infineon TC26x 文档入口](https://www.infineon.com/products/microcontroller/32-bit-tricore-microcontroller/32-bit-tricore-aurix-tc2xx/aurix-family-tc26xt)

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
