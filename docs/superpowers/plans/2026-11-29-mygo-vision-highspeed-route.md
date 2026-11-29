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
