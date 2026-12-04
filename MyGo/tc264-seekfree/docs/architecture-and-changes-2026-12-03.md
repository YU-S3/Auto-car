# MyGo TC264 架构拆分、代码改进与保留项调试说明（2026-12-03）

本文记录本次围绕“统一动力学架构、双轮独立闭环、疯狂电路赛规适配与 `control/` 子模块拆分”所做的全部固件修改，并明确列出**刻意保留的保守配置与解锁条件**，方便后续台架、ADS 构建和实车调试。

---

## 1. 架构目录与编号模块总览

将原 `control/` 目录细分为四个严格单向依赖的子模块，匹配 CPU1 视觉感知与 CPU0 规划/运动的实际双核分工：

```text
MyGo/tc264-seekfree/
├── user/                 双核启动与中断接线（[1]）
├── board/                板级外设、传感与执行切断（[2]~[4]）
├── app/                  无锁双核邮箱、主控调度与黑匣子（[5]~[6]）
├── control/
│   ├── common/           L0 物理真相源与通用数学（[8a]，无向上依赖）
│   ├── vision/           CPU1 视觉感知与投影（[7]，仅依赖 common/）
│   ├── planning/         CPU0 L1 路线规划、位姿、制动与切弯几何（[8b][9]，依赖 common/ 与 vision/vision.h）
│   └── motion/           CPU0 L2 运动学分配 + L3 双轮伺服（[10]~[12]，仅依赖 common/）
├── docs/                 硬件、标定、第三方声明与本文档
└── host/                 GCC 宿主机回归与 Track Lab 回放入口
```

> 历史 `chassis_allocator.h`（包含旧直道错增益 `1.0f`、偏置反号及 `StraightTD`）已从工作区移除；`mygo_mm_to_counts()` 由 `camera_geom.h` 迁入 [vehicle_model.h](../control/common/vehicle_model.h)，解除 `route_plan.c` 对相机几何头文件的逆向依赖。

```mermaid
flowchart TB
    subgraph BOOT["启动与板级层 user/ + board/"]
        M1["1 启动安全入口\nuser/cpu0_main.c + cpu1_main.c"]
        M2["2 连续环形采图\nboard/board_camera.c"]
        M3["3 传感与电源采集\nboard/board_io.c"]
        M4["4 双频PWM与急停保护\nboard/board_drive.c"]
    end

    subgraph IPC["双核协同与调度层 app/"]
        M5["5 无锁双槽邮箱\napp/ipc_mailbox.h"]
        M6["6 主控调度与黑匣子\napp/vehicle_app.c"]
    end

    subgraph VIS["视觉层 control/vision/"]
        M7["7 视觉主轴与四候选\nvision.c + vision_features.c + camera_geom.h"]
    end

    subgraph BASE["共享物理层 control/common/"]
        M8A["8a 单一物理模型\nvehicle_model.h + course_dynamics.h + outer_lap_params.h"]
    end

    subgraph PLAN["规划层 control/planning/"]
        M8B["8b 128槽曝光位姿环\npose_history.h"]
        M9["9 路线状态机与制动包络\nroute_plan.c + speed_profile.h + turn_path.h + outer_lap.c"]
    end

    subgraph MOT["运动控制层 control/motion/"]
        M10["10 轮速抗刺滤波\nwheel_speed.c"]
        M11["11 单向动力学跟踪与差速分配\nchassis_tracking.h (ChassisTracker)"]
        M12["12 双轮独立伺服与预算投影\nwheel_servo.h"]
    end

    M1 --> M4
    M1 --> M6
    M2 --> M7
    M7 --> M5
    M5 --> M6
    M6 --> M5
    M5 --> M7
    M3 --> M10
    M3 --> M6
    M8A --> M7
    M8A --> M9
    M8A --> M12
    M6 --> M8B
    M8B --> M9
    M6 --> M9
    M9 --> M11
    M10 --> M12
    M11 --> M12
    M12 --> M4
```

| 编号 | 模块与源码 | 核心职责 |
| --- | --- | --- |
| **[1]** | [cpu0_main.c](../user/cpu0_main.c) · [cpu1_main.c](../user/cpu1_main.c) | CPU0 在 `clock_init()` 与双核同步前首先调用 `board_drive_safe_pins_init()` 拉低 5 根驱动脚。 |
| **[2]** | [board_camera.c](../board/board_camera.c) | MT9V034 并口 ERU + DMA4/5 连续环形采图（48 KB 缓冲在 CPU1 DSRAM）。 |
| **[3]** | [board_io.c](../board/board_io.c) | STM0 时钟、GPT120 编码器、VADC 电池电压、S3 按键、IMU660RB（高速档 `±8 g / ±2000 °/s` 及 `board_imu_raw_stats`）。 |
| **[4]** | [board_drive.c](../board/board_drive.c) · [drive_output.h](../board/drive_output.h) | GTM TOM0 轮驱 `16 kHz` (FXCLK0) / 风机 `1 kHz` (FXCLK1)、`wheel_commutate()` 2 ms 换向死区双向驱动、GPIO 急停及 110 ms `STM0 CMP1` 保护。 |
| **[5]** | [ipc_mailbox.h](../app/ipc_mailbox.h) | 双槽无锁邮箱：携带 `reset_gen`、`photo_step`、最多 4 个路口候选与真实 `photo_phase`。 |
| **[6]** | [vehicle_app.c](../app/vehicle_app.c) | 2/5 ms 调度、IMU 航向补偿纯跟踪 `vm_line_yaw()`、负压滑移里程修正、35 ms 统一 IMU 时效、跨步/错世代视觉拒收及 128 槽 `control_trace` 黑匣子。 |
| **[7]** | [vision.c](../control/vision/vision.c) · [vision_features.c](../control/vision/vision_features.c) · [camera_geom.h](../control/vision/camera_geom.h) | 三带分割、先修主轴再扫描最多 4 个原始端口证据候选、`broken_tee`/`diagonal_junction`/`side_terminal`/`interrupted_elbow` 与 `verify_intersection()` 疯狂电路专用检测器、双场恢复与地面投影表。 |
| **[8a]** | [vehicle_model.h](../control/common/vehicle_model.h) · [course_dynamics.h](../control/common/course_dynamics.h) · [outer_lap_params.h](../control/common/outer_lap_params.h) | 唯一实测 `m_per_count` 与合并后的 `9ad4274` SI `car_model`（摩擦圆 `vm_longitudinal`、滑移尺度 `vm_ground_scale`、制动包络 `vm_brake_envelope`、纯跟踪 `vm_line_yaw`）、速度档位与 CPR 常量。 |
| **[8b]** | [pose_history.h](../control/planning/pose_history.h) | 128 槽时间戳位姿环（2 ms 覆盖 254 ms），拒收稀疏间隙插值。 |
| **[9]** | [route_plan.c](../control/planning/route_plan.c) · [speed_profile.h](../control/planning/speed_profile.h) · [turn_path.h](../control/planning/turn_path.h) | 24 步路线状态机（第 9/21 弯补齐 `PORT_UP` 禁用 + 升级版 `repeats_exit()`）、`vm_turn_speed()` 动态弯速、`preview[2]` 出弯预读、`±90 mm` 有界重定位及 15 cm 锥桶走廊影子几何。 |
| **[10]** | [wheel_speed.c](../control/motion/wheel_speed.c) | 相邻增量突刺剔除（野点沿用上拍原始值）+ `4 ms` 低通轮速估计。 |
| **[11]** | [chassis_tracking.h](../control/motion/chassis_tracking.h) | 单向无互锁 `ChassisTracker`（摩擦圆纵向斜坡 `shaped_mean_mps` → 18 ms 连续直弯横摆 PI → 滑移补偿 + 直道对称 `0.0`/弯道 `0.6` 差速分配）。 |
| **[12]** | [wheel_servo.h](../control/motion/wheel_servo.h) | 左右独立辨识前馈 (`car_model.motor_gain/tau` + 加速度前馈) + 双向 PI + `|uL|+|uR|` 共/差模预算投影 + 抗饱和积分。 |

---

## 2. 本次主要代码改进汇总

1. **修复控制算法硬伤与层间互锁**：
   - 删除 `chassis_allocator.h` 与 `StraightTD` / `photo_yaw_slope` 二次求导；在 [chassis_tracking.h](../control/motion/chassis_tracking.h) 建立 `ChassisTracker` 显式持有 `shaped_mean_mps`，严格遵守有向无环图（DAG）约束——下游差速降速、`v->target[]` 与伺服限幅绝不回写上游纵向斜坡状态，并在停车、驻车、风机 450 ms 先行及零速指令时统一复位 `chassis_tracking_reset()`。
2. **修复比赛路线表第 9 / 21 弯误转并合并 `9ad4274` 全部动力学/视觉精华（并清理冗余分支目录）**：
   - 修复 [route_plan.c](../control/planning/route_plan.c) `MYGO_NUMBERED_PHOTO_PLAN` 第 9、21 步缺失的 `PORT_UP` 禁用掩码（拦截 `ports = 7 / 15` 内支路提前左转，保留第 13 步合法 `ports = 7` 路口），并将 `repeats_exit()` 升级为覆盖已驶直段上一切带多余分支（含 `PORT_UP` 出界截断的 `ports = 11`）的防重入判定。
   - 将原独立参考目录 `MyGo-reference-9ad4274/` 合并吸收进 `MyGo/tc264-seekfree/` 并删除原参考目录，仅保留单一工作目录：引入 `car_model` SI 物理与地面滑移补偿、`vm_line_yaw()` 曝光时刻 IMU 航向补偿纯跟踪、`18 ms` 连续直/弯横摆 PI、左右独立电机前馈与双向制动、`wheel_commutate()` 2 ms 换向死区、贴近车头防撤销保护与 `preview[2]` 连续弯预读，以及 `broken_tee`/`diagonal_junction`/`side_terminal`/`interrupted_elbow`/`verify_intersection()` 视觉检测器。
3. **补齐时效、跨核隔离与可观测性**：
   - `IMU_MAX_AGE_MS` 统一收紧为 `35 ms`，`consume_vision_mailbox()` 强制校验 `reset_gen`、`photo_step` 与 `photo_step_since_ms`，保留 CPU0 128 槽 `control_trace` 及 `board_imu_raw_stats`。
4. **底层响应与传感准备**：`board_drive.c` 实现轮驱 `16 kHz`（FXCLK0）/ 风机 `1 kHz`（FXCLK1）载波分离及双向死区安全换向；`board_io.c` 在 416 Hz 高速档升级为 `±8 g / ±2000 °/s`；`wheel_speed.c` 升级为突刺剔除 + `4 ms` 低通。
5. **对照 `soberup` 架构解除粗暴硬限速并升级多层次闭环协同**：
   - **标定双向主动制动真实动力学与连续误差限速**（[vehicle_model.h](../control/common/vehicle_model.h)、[chassis_tracking.h](../control/motion/chassis_tracking.h)）：将 `car_model` 从保守滑行参数更新为匹配双向 PWM 实测模型的可控上限（`accel=5.2`, `brake=4.6`, `lateral=6.2`, `yaw_max=9.0`, `yaw_decel=52.0`），并激活 `lateral_fan_gain = 4.0f` 与 `brake_fan_gain = 6.0f`；在 `chassis_tracking_step()` 保证横向饱和时减速斜坡至少保留 `0.5 * brake_lim` 不冻结，同时恢复直道 `9x` 横摆权威以压低高速直道 P95 横向误差；新增连续误差限速 `vm_error_speed_cap()` 与动态负压循线 `vm_line_yaw_at()`。
   - **分离“转向授权”与“制动承诺”并补强多候选筛选**（[route_plan.h](../control/planning/route_plan.h)、[route_plan.c](../control/planning/route_plan.c)、[vision.c](../control/vision/vision.c)）：`photo_corner_observation()` 在进入接近段后不再因单帧 `PORT_UP` 冲突退回直道重新加速，而是冻结转向授权并保留弯心制动包络（且在配对窗内保留同址单帧 `UNCERTAIN` 候选）；`scan_junction_bands()` 中的 `broken_tee()` 命中后继续收集常规宽带候选；新增 `learned.dist_mm[]` 首圈记录与 `route_plan_remaining_to_next_brake_mm()` 跨直穿连续累计减速，直穿进近及锁定期间保留下一弯制动包络。
   - **直道平滑解锁、断线缓冲、DRS 调度与风机爬坡硬清零**（[vehicle_app.c](../app/vehicle_app.c)）：风机 450 ms 爬坡期间直接下发 `board_drive_apply(0, 0, v->fan_duty)` 并复位伺服，避免手推或残余轮速触发反向 PWM；开启 `MYGO_ENABLE_PRIOR_SPEED=1` 时在 `> 500 mm` 窗外平滑抬升 `observe_limit`；已锁定主线且横向偏距 `<= 35 mm` / 航向误差 `<= 12°` 时对 `< 120 ms` 元器件断口做平滑宽限（`> 440 ms` 仍硬切 `NO_LINE`）；支持 `-DMYGO_ENABLE_DRS=1` 进行长直道降负压/弯前预充调度。

---

## 3. 特意保留的保守配置与后续调试解锁清单

以下条目**刻意保持保守或影子状态**，在未完成对应的硬件/台架/外部闭环验收前不要盲目放开：

| 保留项 | 源码位置与当前值 | 特意保留的原因 | 后续调试与解锁条件 |
| --- | --- | --- | --- |
| **出厂默认禁驱** | [board_drive.c](../board/board_drive.c#L25-L27)<br>`MYGO_ENABLE_DRIVE = 0` | 防止首次烧录/上电误转伤人或打齿，默认拒绝所有非零出力。 | 仅在已完成上电拉低检查、并准备接通负载做台架波形/实车调试的构建中，显式添加 `-DMYGO_ENABLE_DRIVE=1`。 |
| **默认低速档 (5 ms / 8 rps)** | [vehicle_model.h](../control/common/vehicle_model.h) · [outer_lap_params.h](../control/common/outer_lap_params.h)<br>`MYGO_HIGH_SPEED_MODE = 0` | 低速 5 ms 周期与 104 Hz / ±2 g IMU 用于首跑核验机械、视觉与路线顺序。 | 跑车阶段显式定义 `-DMYGO_HIGH_SPEED_MODE=1`（切换至 2 ms 周期 + 416 Hz / ±8 g / ±2000 °/s IMU），并配合 `-DMYGO_SPEED_SCALE_PERMILLE=400 -> 600 -> 800 -> 1000` 阶梯提速。 |
| **双向 PWM 上限 `±750‰`（含 2 ms 换向死区）** | [board_drive.c](../board/board_drive.c#L353-L390)<br>[drive_output.h](../board/drive_output.h)<br>[wheel_servo.h](../control/motion/wheel_servo.h)<br>`MYGO_PWM_LIMIT = 750` | 合并 `9ad4274` 双向制动与 `|uL|+|uR|` 预算，同时通过 `wheel_commutate()` 强制换向先断 PWM 2 ms 再翻转 `DIR`，防止 H 桥直通；限幅保持 `±750‰` 留足压降余量。 | 用限流稳压源架空实测 `MYGO_ENABLE_DRIVE=1` 下正反转切向、`2 ms` 死区示波器波形与驱动芯片温升后再实车跑弯。 |
| **负压风机 35% 保守占空比与 DRS 调度** | [vehicle_model.h](../control/common/vehicle_model.h) · [vehicle_app.c](../app/vehicle_app.c)<br>`MYGO_FAN_PERMILLE = 350`<br>`MYGO_ENABLE_DRS = 0`<br>`MYGO_FAN_DRS_PERMILLE = 350`<br>`MYGO_FAN_CORNER_PERMILLE = MYGO_FAN_PERMILLE`<br>`lateral_fan_gain = 4.0f` / `brake_fan_gain = 6.0f` | 11-30 归档显示 75% 风机单弯压降曾低至 `7.25 V`，紧贴 `7.20 V` 欠压停机线；默认关闭 DRS 并在 `350‰` 基线保持与原参数一致。 | ① 按 40%~50% 贴地 vs 悬空功耗法验清裙边气密性并装好安全防护罩；<br>② 实测 550~700‰ 下弯速/重刹包络，在 `vehicle_model.h` 标定实测 `lateral_fan_gain` 与 `brake_fan_gain`；<br>③ 读 `control_trace` 确认满载压降 `>= 7.40 V` 后开启 `-DMYGO_ENABLE_DRS=1 -DMYGO_FAN_DRS_PERMILLE=400 -DMYGO_FAN_CORNER_PERMILLE=600`，长直道降负压减阻、入弯前预充增抓地。 |
| **默认保留 377 mm 视距护栏（先验学习已就绪、默认关闭）** | [vehicle_app.c](../app/vehicle_app.c)<br>`MYGO_ENABLE_PRIOR_SPEED = 0`<br>`MYGO_OBSERVE_WINDOW_MM = 500`<br>`MYGO_LINE_GLITCH_GRACE_MS = 120`<br>[route_plan.c](../control/planning/route_plan.c)<br>前 23 步 `dist_mm = 0` | 在赛规确认与各段物理 `dist_mm` 实测/自学习填入之前，默认禁止绕过视距制动护栏。 | ① 确认参赛届别细则允许段距先验；<br>② 首圈运行后从 `plan.learned` 读取实测 `dist_mm[]` 或卷尺填入（通过 `route_plan_load_prior()` 注入）；<br>③ 开启 `-DMYGO_ENABLE_PRIOR_SPEED=1 -DMYGO_CAMERA_CONTINUOUS=1`，即可在 `> 500 mm` 直道平滑释放速度且不因直穿路口减速（`> 90 mm` 失锚自动退回视距护栏）。 |
| **切弯几何保持影子验证态** | [turn_path.h](../control/planning/turn_path.h)<br>默认安全半径 `100~160 mm`、`cutoff <= 50 mm` | 现行枢轴几何已合入 `car_model.radius = 115 mm` 与 `vm_turn_speed() ≈ 844 mm/s`（`lateral = 6.2 m/s²`）。 | 按 15 cm 锥桶扣减半车宽选定更激进的内切半径后，再把 `turn_path` 曲率/切点偏移接入主控。 |
| **1.70 m 历史手推尺度 & 滑移拟合曲线** | [course_dynamics.h](../control/common/course_dynamics.h#L45-L46)<br>[vehicle_model.h](../control/common/vehicle_model.h) | 沿用 11-30 实测 `m_per_count` 与 40 rps 负压地速拟合曲线。 | 上车前做 2.00 m 多次手推复测更新左右 `m_per_count` 及末段 `2556 mm` 实距；用 `control_trace` 阶跃响应复核实际闭环表现。 |
| **CPU0 软件 ISR 看门狗 & CPU1 2 KB 栈** | [board_drive.c](../board/board_drive.c#L35-L43)<br>[Lcf_Tasking_Tricore_Tc.lsl](../Lcf_Tasking_Tricore_Tc.lsl#L29-L51) | `STM0 CMP1` 切断依赖 CPU0 响应中断（CPU0/Safety WDT 已由库关闭）；当前主机无 TASKING 编译器。 | 上板前用 ADS 构建并核验 `.map` 中 CPU1 2 KB 栈与 DSPR1 余量，示波器实测急停切断与 `vision_timing` / `camera_stats`。 |
| **外部 Track Lab 目录路径耦合** | [numbered_replay.py](../host/numbered_replay.py#L366-L369) | `numbered_replay.py` 已更新为 `control/planning/route_plan.c`，但外部 `MYGO_TRACK_LAB` 中的 `mygo.py` 可能仍按旧平铺路径收集 `control/*.c`。 | 接入外部 Track Lab 跑整圈闭环前，同步检查外部 `mygo.py` 的源文件列表使其递归收集 `control/{common,vision,planning,motion}`。 |

---

## 4. 宿主机验证、TrackLab 闭环实测与环境边界

- **宿主机已完成通过**：GCC C11 `-O2 -Wall -Wextra -Werror` 下 `test_vehicle_app.c` 5 种配置（4 组基础节拍/采集组合 + 解锁 `PRIOR+DRS` 配置）、`test_photo_route.c`、`test_vision_opt.c`、`test_numbered_replay.py`（4/4 OK）、`tests/test_layers.py`（4/4 OK）及 `git diff --check -- MyGo/tc264-seekfree/`。
- **TrackLab 基线**：提交 `0217d55` 在种子 1–5 用时 `19.438–19.574 s`，全部完成 24 个路标和 22 个弯。扩展种子 10 在第 8 弯进近中触发 `WRONG_WAY`。
- **TrackLab 最新验证**：工作树 `4082a04` 在种子 1–10 全部完成 24 个路标和 22 个弯，`fault = 0`，用时 `19.340–19.554 s`。批次为 `TrackLab/output/mygo-runs/20261203-211659-4082a04-photo-53f9f0/`，相机参数为 `--continuous 20 15`。
  - 原种子 1–5 的平均用时从 `19.484 s` 降至 `19.447 s`，直道 P95 横偏范围从 `33.5–42.2 mm` 降至 `28.1–37.9 mm`。十个种子的最低电池电压为 `7.377 V`。
  - 路口拓扑未看全时，规划器可用同路线步的新鲜路口几何提前施加距离制动包络。转向授权仍由拓扑确认决定。弯前的反向制动力随轮速趋零而收敛，末段停车另外约束差速分配，使轮速目标保持前向并优先跟踪纵向制动。
  - 默认档十个种子的用时平均分布为直道 `7.354 s`、进近 `3.989 s`、转弯 `6.675 s`、末段 `1.408 s`。
- **勘测赛道高速配置**（2026-12-04）：针对 `dimensions-v2` 的 `MYGO_ENABLE_SURVEY_SPRINT=1` 在种子 1–10 全部完成 24 个路标、22 个弯并停车，`fault = 0`，用时 `14.722–14.916 s`。两次独立运行的成绩和逐种子审计一致，批次为 `TrackLab/output/mygo-runs/20261204-015709-23c9107-photo-497630/` 和 `TrackLab/output/mygo-runs/20261204-015714-23c9107-photo-d35f52/`。
  - 配置使用勘测赛道的弯心间距离，在每次视觉交接时换算到当前里程原点。路线推进和起转仍检查视觉拓扑。弯心坐标由规划器持有，即使下一弯来自上一步的双帧预览，出弯控制也能继续使用该坐标。
  - 相邻弯的制动包络按预览剩余距离收敛，出弯加速随航向和偏航角速度收敛，循迹把曝光时刻线点投影到当前车身。十个种子直道 P95 横偏 `36.9–48.6 mm`、最大弯道横偏 `71.6 mm`、最低电压 `7.400 V`。横向加速度峰值为 `10.575 m/s²`，默认档为 `8.302 m/s²`。
  - 从仓库根目录运行 `TrackLab/.venv/python.exe -B MyGo/tc264-seekfree/host/run_survey_sprint.py`。脚本在临时源码副本启用高速配置。任一种子在 `15.000 s` 或以上、漏路标或转弯、未停车或出现故障时，脚本返回非零状态。
- **当前环境未执行（需外部环境补齐）**：ADS/TASKING 编译与 `.map` 内存检查、示波器/台架实测及实车场测。
