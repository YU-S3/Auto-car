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
        M11["11 内轮优先差速分配\nchassis_tracking.h"]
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
| **[4]** | [board_drive.c](../board/board_drive.c) | GTM TOM0 轮驱 `16 kHz` (FXCLK0) / 风机 `1 kHz` (FXCLK1)、GPIO 急停及 110 ms `STM0 CMP1` 保护。 |
| **[5]** | [ipc_mailbox.h](../app/ipc_mailbox.h) | 双槽无锁邮箱：携带 `reset_gen`、`photo_step`、最多 4 个路口候选与真实 `photo_phase`。 |
| **[6]** | [vehicle_app.c](../app/vehicle_app.c) | 2/5 ms 调度、35 ms 统一 IMU 时效、跨步/错世代视觉拒收及 128 槽 `control_trace` 黑匣子。 |
| **[7]** | [vision.c](../control/vision/vision.c) · [vision_features.c](../control/vision/vision_features.c) · [camera_geom.h](../control/vision/camera_geom.h) | 三带分割、先修主轴再扫描最多 4 个原始端口证据候选、双场恢复与地面投影表。 |
| **[8a]** | [vehicle_model.h](../control/common/vehicle_model.h) · [course_dynamics.h](../control/common/course_dynamics.h) · [outer_lap_params.h](../control/common/outer_lap_params.h) | 唯一实测 `m_per_count`（消除旧 `72 mm/圈` 冲突）、速度档位、动力学标定与 CPR 常量。 |
| **[8b]** | [pose_history.h](../control/planning/pose_history.h) | 128 槽时间戳位姿环（2 ms 覆盖 254 ms），拒收稀疏间隙插值。 |
| **[9]** | [route_plan.c](../control/planning/route_plan.c) · [speed_profile.h](../control/planning/speed_profile.h) · [turn_path.h](../control/planning/turn_path.h) | 24 步路线状态机、多候选择优、视距/先验共享制动包络、`±90 mm` 有界重定位、45° 弯尾早增阻尼及 15 cm 锥桶走廊影子几何。 |
| **[10]** | [wheel_speed.c](../control/motion/wheel_speed.c) | 相邻增量突刺剔除（野点沿用上拍原始值）+ `4 ms` 低通轮速估计。 |
| **[11]** | [chassis_tracking.h](../control/motion/chassis_tracking.h) | 内轮优先降速不对称分配（`mean_mps - 0.6 * |diff|`），保证全前向轮速可行域。 |
| **[12]** | [wheel_servo.h](../control/motion/wheel_servo.h) | 双轮独立 PI + 电压前馈 + 共/差模总预算投影 + 目标变速积分与反向误差快泄 + 实际输出抗饱和。 |

---

## 2. 本次主要代码改进汇总

1. **修复控制算法硬伤**：删除 `chassis_allocator.h`（直道 `1.0f` 错增益、偏置反号、`turn_mix` 跳变）与 `StraightTD` / `photo_yaw_slope` 二次求导；接通“内轮优先差速分配 → 左右轮独立闭环伺服”链路，起转补偿并入总预算统一投影，不再单边砍轮反舵。
2. **补齐时效、跨核隔离与可观测性**：
   - `IMU_MAX_AGE_MS` 统一收紧为 `35 ms`，杜绝直道使用过期陀螺角速度或跨间隙错误积分。
   - `consume_vision_mailbox()` 强制校验 `reset_gen`、`photo_step` 与 `photo_step_since_ms`，杜绝旧步视觉污染新步直道循线。
   - 新增 CPU0 128 槽 `control_trace`（记录 `dt_ms`、`target`、`speed`、`duty`、`raw_gyro_z`、`battery_cv`、`step`、`phase`、`reason`、`fault` 并在停机自动冻结）及 `board_imu_raw_stats`。
3. **升级视觉候选、先验制动与弯尾控制**：
   - CPU1 改为先进行主轴修正与双场恢复，再提取最多 4 个带原始端口证据的候选；CPU0 通过 `route_plan_photo_candidate_priority()` 择优并拦截歧义。
   - 引入共享 [speed_profile.h](../control/planning/speed_profile.h)，对正 `dist_mm` 段补全剩余里程提前制动与 `±90 mm` 有界重定位（`PHOTO_RELOC_MAX_DRIFT_MM`），并保留失锁即退回 377 mm 视距护栏。
   - 弯尾收角阻尼提前至剩余 `45°`（预测窗 `50 → 95 ms`），新增符合 15 cm 绝缘区锥桶走廊的对称影子几何 [turn_path.h](../control/planning/turn_path.h)。
4. **底层响应与传感准备**：`board_drive.c` 实现轮驱 `16 kHz`（FXCLK0）/ 风机 `1 kHz`（FXCLK1）载波分离；`board_io.c` 在 416 Hz 高速档升级为 `±8 g / ±2000 °/s`；`wheel_speed.c` 升级为突刺剔除 + `4 ms` 低通。

---

## 3. 特意保留的保守配置与后续调试解锁清单

以下条目**刻意保持保守或影子状态**，在未完成对应的硬件/台架/外部闭环验收前不要盲目放开：

| 保留项 | 源码位置与当前值 | 特意保留的原因 | 后续调试与解锁条件 |
| --- | --- | --- | --- |
| **出厂默认禁驱** | [board_drive.c](../board/board_drive.c#L25-L27)<br>`MYGO_ENABLE_DRIVE = 0` | 防止首次烧录/上电误转伤人或打齿，默认拒绝所有非零出力。 | 仅在已完成上电拉低检查、并准备接通负载做台架波形/实车调试的构建中，显式添加 `-DMYGO_ENABLE_DRIVE=1`。 |
| **默认低速档 (5 ms / 8 rps)** | [outer_lap_params.h](../control/common/outer_lap_params.h#L11-L13)<br>`MYGO_HIGH_SPEED_MODE = 0` | 低速 5 ms 周期与 104 Hz / ±2 g IMU 用于首跑核验机械、视觉与路线顺序。 | 跑车阶段显式定义 `-DMYGO_HIGH_SPEED_MODE=1`（切换至 2 ms 周期 + 416 Hz / ±8 g / ±2000 °/s IMU），并配合 `-DMYGO_SPEED_SCALE_PERMILLE=400 -> 600 -> 800 -> 1000` 阶梯提速。 |
| **单向 PWM 输出（未开负 PWM 反接制动）** | [board_drive.c](../board/board_drive.c#L326-L330)<br>[wheel_servo.h](../control/motion/wheel_servo.h#L40-L55)<br>仅 `0..750‰` | 1. 历史驱动板 DRV8701E 零 PWM 可能是慢衰刹车而非滑行，尚未实测接线与换向死区；<br>2. `WRONG_WAY` 保护与预算仍按单向非负设计；<br>3. `soberup` 活动源码同样仅用单向 17 kHz PWM。 | ① 用限流稳压源架空确认 DRV8701E 真值表、温升与换向过零；<br>② 实测 16 kHz 慢衰减速度是否已够用；<br>③ 若确需反接急刹，须同步把预算改为 `|uL| + |uR|` 并区分主动反刹与 `WRONG_WAY` 反转保护。 |
| **负压风机 35% 保守占空比** | [vehicle_app.c](../app/vehicle_app.c#L43)<br>`FAN_RUN_PERMILLE = 350` | 11-30 归档显示 75% 风机单弯压降曾低至 `7.25 V`，紧贴 `7.20 V` 欠压停机线。 | ① 按 40%~50% 贴地 vs 悬空功耗法验清裙边气密性；<br>② 装好赛规要求的安全防护罩；<br>③ 读 `control_trace` 确认满载压降 `>= 7.40 V` 后按 `450 -> 550` 阶梯上调。 |
| **默认保留 377 mm 视距护栏（关闭先验释放）** | [vehicle_app.c](../app/vehicle_app.c#L36-L38)<br>`MYGO_ENABLE_PRIOR_SPEED = 0`<br>[route_plan.c](../control/planning/route_plan.c)<br>前 23 步 `dist_mm = 0` | 在赛规确认与各段物理 `dist_mm` 实测填入之前，禁止绕过视距制动护栏，防止未见弯口即高速冲弯。 | ① 确认参赛届别细则允许段距先验；<br>② 卷尺实测 24 步 `dist_mm` 并设置 `window_before/after`；<br>③ 打开 `-DMYGO_ENABLE_PRIOR_SPEED=1`（一旦失锁或漂移超 `90 mm` 会自动降级回视距护栏）。 |
| **弯道速度暂维持 `650/450 mm/s` 与双帧近端换步** | [route_plan.c](../control/planning/route_plan.c)<br>`SPEED_PROFILE_TURN_MM_S = 650`<br>`PHOTO_RECOVERY_SPEED_MM_S = 450` | 疯狂电路 15 cm 绝缘区锥桶 + 20 cm 平行支路与密集元件容错要求高，未通过整圈闭环前不放宽近端双帧换步门槛。 | 在 `MYGO_TRACK_LAB` 与实车单弯确认 45° 早增阻尼压住出弯回摆且无错岔后，按 `900 -> 1200 -> 1500 mm/s` 逐档抬升弯速与恢复速。 |
| **切弯几何保持影子验证态** | [turn_path.h](../control/planning/turn_path.h)<br>默认安全半径 `100~160 mm`、`cutoff <= 50 mm` | 现行枢轴与直道出口投影仍按交点正交几何工作，且 `PHOTO_TURN_LIMIT_MM = 310` 未放大圆弧。 | 按 15 cm 锥桶扣减半车宽选定安全内切半径后，再把 `turn_path` 曲率/切点偏移接入主控并联动更新起转提前量与行程门限。 |
| **1.70 m 历史手推尺度 & 默认静态 PI 参数** | [course_dynamics.h](../control/common/course_dynamics.h#L45-L46)<br>[wheel_servo.h](../control/motion/wheel_servo.h#L48-L110) | `m_per_count` 沿用 11-30 实测数据；双轮 PI 与反向积分泄放率为保守起调初值。 | 上车前做 2.00 m 多次手推复测更新左右 `m_per_count` 及末段 `2556 mm` 实距；用 `control_trace` 阶跃响应整定双轮 PI 增益。 |
| **CPU0 软件 ISR 看门狗 & CPU1 2 KB 栈** | [board_drive.c](../board/board_drive.c#L35-L43)<br>[Lcf_Tasking_Tricore_Tc.lsl](../Lcf_Tasking_Tricore_Tc.lsl#L29-L51) | `STM0 CMP1` 切断依赖 CPU0 响应中断（CPU0/Safety WDT 已由库关闭）；当前主机无 TASKING 编译器。 | 上板前用 ADS 构建并核验 `.map` 中 CPU1 2 KB 栈与 DSPR1 余量，示波器实测急停切断与 `vision_timing` / `camera_stats`。 |
| **外部 Track Lab 目录路径耦合** | [numbered_replay.py](../host/numbered_replay.py#L366-L369) | `numbered_replay.py` 已更新为 `control/planning/route_plan.c`，但外部 `MYGO_TRACK_LAB` 中的 `mygo.py` 可能仍按旧平铺路径收集 `control/*.c`。 | 接入外部 Track Lab 跑整圈闭环前，同步检查外部 `mygo.py` 的源文件列表使其递归收集 `control/{common,vision,planning,motion}`。 |

---

## 4. 宿主机验证与环境边界

- **宿主机已完成通过**：GCC C11 `-O2 -Wall -Wextra -Werror` 下 `test_vehicle_app.c` 4 种组合（2/5 ms × 批采/连续采）、`test_photo_route.c`（含先验制动与 `±90 mm` 重定位）、`test_vision_opt.c`、`test_numbered_replay.py`、`tests/test_layers.py` 及 `git diff --check`。
- **当前环境未执行（需外部环境补齐）**：ADS/TASKING 编译与 `.map` 内存检查、示波器/台架实测、实车场测及外部 Track Lab 24 步 5 种子闭环回放。
