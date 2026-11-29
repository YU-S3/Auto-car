# MyGo 视觉抗元器件、高速机动与复杂路线优化方案

## 1. 背景与仿真失败根因

当前 `MyGo/tc264-seekfree/` 外圈固件在仿真运行 [mygo-results-1129.json](../../../MyGo/simulate/runs/mygo-results-1129.json) 中已完成前 4 个外圈弯角，在 `t=32.980 s` 进入末段 `FINAL_LINE`，于 `t=35.445 s` 距起点 `2.288 m` 处触发 `fault=4`（`NO_LINE`）中止。

- **直接触发原因**：终端诊断 `unseen_ms=255`、`guide_horizon_ms=360`（`CAUTIOUS_MS`）、`counts_since_guide=5148`。在 [outer_lap.c](../../../MyGo/tc264-seekfree/control/outer_lap.c) 中谨慎桥接上限写死为 `4800` 计数（约 82 mm），恰好落在顶边右上角向西的**电感（多环空心）→ 三极管（斜腿 + 单侧支路）**连续元件区触发误判停机。
- **结构性短板**：
  1. `vision_adaptive_cut()` 采用全局单阈值，易受大面积高亮元件或反光梯度影响；
  2. 自底向上单种子逐行爬行遇近端三极管斜腿、开关斜刀或多断口电池时容易中断或偏斜；
  3. 仅检测左直角横臂，无法支持右转、T 口、十字等复杂路线；
  4. 现有默认参数面向低速巡航（`8000 mrps`，加速度限制 `+6/-16 rev/s²`，视觉决策周期 `55 ms`），不满足 `40 圈/秒`（约 `2.89 m/s`）的高速机动与快速制动需求。

## 2. 核心设计约束：规则不变量 vs 场地标定量解耦

实车场地为蓝底白线且受顶灯反光、光照梯度与镜头安装影响，同时不同场地的外圈与支路总尺寸不固定；而电子版测试地图为白底黑线、无反光、固定尺寸模型。优化必须严格隔离两类参数：

- **规则不变量**：引导线宽 `2 cm`、元器件最大外框 `<= 15 cm × 15 cm`、标准轴向直角拓扑。
- **可切换标定量**：集中放在 [camera_geom.h](../../../MyGo/tc264-seekfree/control/camera_geom.h) 与 [outer_lap_params.h](../../../MyGo/tc264-seekfree/control/outer_lap_params.h)，包含轮径、编码器 CPR、行宽先验插值及速度档位；核心视觉算法同时通过局部对比度过滤和双回归校验（合成抗元件图 + 186 帧实车 `fields.npz`），确保蓝底白线与电子图通用。

## 3. 分层技术方案

### 3.1 阶段 1：抗元器件视觉与物理桥接重构
- **三带自适应二值化**（`vision_band_thresholds`）：对远 `y=0..39`、中 `40..79`、近 `80..119` 分别做 32-bin 直方图分割；当高亮面积占比 > 35% 时由 98% 分位切回 90% 分位抑制反光斑拉偏阈值，类间差不足时回退全图阈值。
- **行宽先验与局部对比度行分类**（`camera_geom.h` + `vision.c`）：结合透视期望线宽 `vision_expected_width(y)` 与中心相对左右 2 px 背景对比度（`>= 16`），区分干净导线行（高权重）、对称空心元件双边行（低权重）、断口行（跳过）与宽块横臂行（交由节点检测）。
- **确定性整数 RANSAC + 加权最小二乘中线拟合**（`vision_fit_centerline`）：当阶段 1 逐行追踪受近端元件、多断口或斜腿干扰退化时，跨越元器件直接拟合贯穿近中远的主轴导线，输出可靠 `near_x / far_x / support` 并清除假 `elbow_y`。
- **通用四方向路口与臂延伸验证**（`vision_detect_junction`）：沿拟合中线扫描左/右臂突增拐点，结合随行号缩放的矩形框统计 `PORT_DOWN/LEFT/UP/RIGHT` 4-bit 掩码，并对左右臂做框外 `>= 8 px` 连续窄线延伸检查，在接近 `diode_y` 时否决。
- **物理距离桥接上限**（`outer_lap.h/.c`）：基于 `mygo_mm_to_counts()` 将强对齐桥接设为 `280 mm`、谨慎桥接设为 `200 mm`，覆盖连续元器件区间。

### 3.2 阶段 2：通用路线表驱动引擎
- 新增 [route_plan.h](../../../MyGo/tc264-seekfree/control/route_plan.h) 与 [route_plan.c](../../../MyGo/tc264-seekfree/control/route_plan.c)，定义 `RouteStep` 与 `RoutePlanState`。
- 支持按里程窗屏蔽非路口区的元件假拐点；当 `dist_mm == 0`（无场地尺寸先验）时自动退化为纯视觉多帧下移确认 + 标准航向角（`0/90/180/270°`）转向完成判定，提供默认 4 弯外圈表 `MYGO_OUTER_LAP_PLAN[5]`。

### 3.3 阶段 3：40 圈/秒高速机动升级
- 在 [outer_lap_params.h](../../../MyGo/tc264-seekfree/control/outer_lap_params.h) 引入 `SpeedProfile` 与 `#ifndef MYGO_HIGH_SPEED_MODE`（默认 `0` 保底 8 圈/秒，置 `1` 启用 `40000 mrps` 巡航 / `48000 mrps` 上限 / `+35/-55 rev/s²` 加减速斜率 / `feed_div=215` / `12 ms` 视觉决策节拍），并新增物理制动距离估算 `mygo_braking_counts()`。
- 在 [wheel_speed.h](../../../MyGo/tc264-seekfree/control/wheel_speed.h) 与 [wheel_speed.c](../../../MyGo/tc264-seekfree/control/wheel_speed.c) 放宽 `steps` 限幅至 `4000`，新增 `speed_update_profiled()` 与 `shape_wheel_targets_profiled()`，原接口委托默认档位零破坏。
- 在 [outer_lap.c](../../../MyGo/tc264-seekfree/control/outer_lap.c) `steering()` 加入二次非线性偏置项并适配高速档位；在 [vehicle_app.c](../../../MyGo/tc264-seekfree/app/vehicle_app.c) 接入 `MYGO_VISION_INTERVAL_MS` 与 `MYGO_ACTIVE_SPEED_PROFILE`。

## 4. 分阶段验收标准
1. **主机单元与抗元件验证**（[test_vision_opt.c](../../../MyGo/tc264-seekfree/host/test_vision_opt.c)）：三带光照梯度+反光、电容/电池/电感/三极管/二极管及组合抗干扰、四方向路口+臂延伸零误报、`fields.npz` 186 帧实车质量不退化、`RoutePlan` 引擎（含重复十字路口）与 40 圈/秒速度环全部通过。
2. **调度与兼容验证**：[test_vehicle_app.c](../../../MyGo/tc264-seekfree/host/test_vehicle_app.c) 在低速默认与 `MYGO_HIGH_SPEED_MODE=1` 下全部通过且 0 警告。
3. **工程完整性**：纯标准 C11 编译通过，单帧栈缓冲严格受控，未修改 `field-tests/`、`soberup/` 与 `MyGo/libraries/`。

---

## 5. 第二阶段增量优化（1129-1 实测归因、干练转弯与双核调度）

### 5.1 `mygo-results-1129-1.json` 归因分析
1. **第 3 弯后灯泡丢线 (`corners=3, fault=4, t=26.265s`)**：
   - `unseen_ms=425 > CAUTIOUS_MS (380)`，期间仅前行 `counts_since_guide=1878`（约 `3.2 cm`），却因出弯过转累计航向偏差达到 `+31°`（`turn_mdeg=121362`）。
   - 根因包括：① [vision.c](../../../MyGo/tc264-seekfree/control/vision.c) 阶段 1 `max_w` 放宽至 `20..24 px`，使灯泡外弧或内部交叉笔画被当成导线并拉偏 `near_x`；② `classify_row_point()` 限定 `runs<=3`，漏掉灯泡中间“左弧+`×`左+`×`右+右弧”的 4 段行；③ 阶段 2 仅凭 `COMPONENT_STEM` 即提前返回，短路了 [vision_features.c](../../../MyGo/tc264-seekfree/control/vision_features.c) 中 `component_rows` / `matched_upper_fit` 的双场兜底；④ 低速爬行未走出 6 cm 即触及 380 ms 谨慎时间窗。
2. **出弯偏斜与高速弯道轮差故障**：
   - `rolling_left()` 按相对 `+92°` 转向、出弯需等两帧视觉确认（约 170 ms 滞后）并把 `exit_yaw` 原样带入 `STRAIGHT`，且直道缺少 IMU 航向护栏，导致出弯常过转并在随后被近端元件拉偏。
   - `mygo-highspeed-fastcam`（15 ms 相机、约 30 rps）在第 1 弯 `76.8°` 因 `dr-dl=13360 > 13300` 触发 `fault=6`（`DISTANCE`）。
3. **CPU1 算力闲置**：[cpu1_main.c](../../../MyGo/tc264-seekfree/user/cpu1_main.c) 关中断空转，200 MHz 从核未参与视觉流水线，CPU0 同时承担 5/2 ms 控制环与视觉大循环，制约后续高速高帧率计算。

### 5.2 三批次实施内容
- **批次 1（视觉自顶向下锚定与抗灯泡修复）**：
  - 阶段 1 收紧 `max_w <= 17`（远端 `<= 12`），`classify_row_point()` 与阶段 1 对称空心行均放宽至 `runs <= 4`；
  - 新增 `vision_fit_centerline_opts()` 与 `route_view_guided(..., far_only, ...)`：采用**远重近轻权重**（远 `4`/中 `3`/近 `2`）+ **自顶向下（Far-to-Near）远端锚定走廊**剔除与远端不连续的近端短直线/斜腿干扰；仅当上下双端均命中或 `far_only` 锁定时才写 `COMPONENT_STEM`，不再短路双场恢复；`icon_class()` 纳入默认关闭的 `MYGO_ENABLE_ICON_CLASS=0`；`guide_limit()` 为行进 `< 60 mm` 的低速爬行保留 `BRIDGE_MS` 时间宽限。
- **批次 2（双向干练转弯与深度惯导融合）**：
  - [outer_lap_params.h](../../../MyGo/tc264-seekfree/control/outer_lap_params.h) 增加 `MYGO_PIVOT_MAX_YAW_CDPS`、`MYGO_PIVOT_TURN_DIFF_LIMIT`（高速 20000 修复 `fault=6`）、`MYGO_PIVOT_EXIT_ANGLE_MDEG (82°)`、`MYGO_EXIT_FAR_LOCK_MS (320 ms)`、`MYGO_STRAIGHT_IMU_GUARD_MDEG (15°)` 与高速 `WHEEL_PERIOD_MS=2`（500 Hz）。
  - [outer_lap.c](../../../MyGo/tc264-seekfree/control/outer_lap.c) 实现双向 `rolling_turn()` 跟踪绝对正交标准航向 `std_heading_mdeg`、控制环 `pivot_imu_exit_check()`（82° IMU 快速出弯 + 清零 `yaw_goal` + 开启 `EXIT_FAR_LOCK` 远端寻线）、直道 `±15°` IMU 护栏与平滑微分阻尼。
- **批次 3（TC264D 双核无锁 Ping-Pong 调度）**：
  - 新建 [ipc_mailbox.h](../../../MyGo/tc264-seekfree/app/ipc_mailbox.h)，实现 `VisionMailbox`（CPU1→CPU0）与 `ControlHintMailbox`（CPU0→CPU1）双槽无锁发布/读取；
  - 将 `frame`/`next_frame` 均归入 `cpu1_dsram`，DMA4 中断与 `vehicle_vision_run()` 迁移至 CPU1，CPU0 独占 2/5 ms 实时姿态与执行器安全闭环；通过 `#if MYGO_DUAL_CORE` 保持主机/仿真单线程 100% 同路径可测。

### 5.3 第二阶段验收门禁
- `test_vision_opt.exe`（高低速双模式 + 186 帧实车 `fields.npz`：`turn=5/5, branch_false=0, diode_false=0, stop=0`）全绿，新增 4-run 灯泡斜入、Far-to-Near 剔除近端干扰、`far_only` 出弯、双向 82° IMU 出弯清零、直道 `±15°` 护栏及高速弯轮差用例；
- `test_vehicle_app.exe`（低速 5 ms 与 `MYGO_HIGH_SPEED_MODE=1` 2 ms 双模式）包含双核邮箱收发验证全绿，零警告；`git diff --check` 无异常。
- **实车注意**：ADS/TASKING 编译下载后，请先悬空核对双核串口与 `MYGO_ENABLE_DRIVE=0` 状态下的 `trace` 帧率及转向方向，再落地测试。
