# MyGo 统一架构与实地集中流程 (`MYGO_UNIFIED_ROUTE=1`)

针对原先精测编号模式（`MYGO_ROUTE_PLAN_MODE=0`）依赖离线 1920 站位坐标、照片拓扑模式（`MYGO_ROUTE_PLAN_MODE=1`）退化为保守分段转弯且未共享底层物理分配器的双轨割裂问题，仓库已构建**统一四层架构**，将两者的优势合流为一套端到端实地跑图闭环。

## 1. 统一四层架构

| 层级 | 核心文件 | 职责与核心算法 |
| --- | --- | --- |
| **底层物理分配 + 直道滤波** | `control/chassis_allocator.h` | 偏航优先联合 PWM 分配（电压前馈 `830/cv`、压降预算、反向大误差积分泄放、可选 LESO/DRS、低速起转补偿）+ 二阶线性跟踪微分器 `StraightTD`（15 Hz 临界阻尼 + 3 mm 死区仅留陀螺阻尼，消除画龙） |
| **时序位姿对齐** | `control/pose_history.h` | 96 槽位姿环与捕获时刻线性插值，补偿相机曝光与 CPU1 传输延迟 |
| **段级路线与自学习** | `control/segment_route.h/.c` | 正交 `RouteSegment` 序列（直距 + 端口 + 半径 + 航向）、解析 90° 欧拉缓和弧 `segment_route_eval_arc()`、板端双向加减速速度扫掠 `segment_route_plan_speeds()`、CRC32 Flash 打包 |
| **统一巡线与过弯控制** | `control/corner_controller.h/.c` | 自动识别段距状态：未知段距走探索保底入弯并实测弯心段距；已知/已学段距直接按距离提前制动、窗口视觉纵偏重定位（±60 mm）、连续欧拉弧曲率+侧偏超前控制、50 ms 预测收角与远近双帧出口接管 |

## 2. 端到端实地跑图流程

```mermaid
flowchart LR
    S0["0. 台架基础标定<br/>轮径/CPR/电机增益<br/>IMU 416Hz + 连续DMA"] --> S1["1. 赛场拍照解路<br/>lineprogram/solve_route.py --emit-c-segments<br/>烧录唯一一份固件"]
    S1 --> S2["2. 首圈示教勘测跑<br/>未知段距触发探索过弯<br/>自动记录每段真实弯心距<br/>终点 CRC32 存入 Data Flash"]
    S2 --> S3["3. 竞速阶梯冲刺跑<br/>上电自动加载 Flash 段距<br/>开启连续欧拉弧切弯与重定位<br/>按 40%→60%→80%→100% 提速"]
```

1. **赛场拍照导出路线段**：使用 `lineprogram/solve_route.py --emit-c-segments <header>` 直接导出带拓扑端口和粗估长度的 `RouteSegment[]`。
2. **首圈探索（Explore Lap）**：上电未检测到当前拓扑的有效 Flash 地图时，以 `-DMYGO_UNIFIED_ROUTE=1` 默认冷启动进入探索模式，安全跑通全图并在线测量每个弯心到弯心的真实毫米距离；到达终点 `UNIFIED_PARKED` 时通过 `board_flash_save_route()`（DFlash 页 0/1 + CRC32）自动保存地图。
3. **热启动竞速（Race Lap）**：再次发车自动从 Flash 读取并解包校准过的段距图，板端完成双向速度扫掠，过弯从保守状态机无缝升级为**连续欧拉弧前馈切弯 + 窗口重定位 + 长直道 DRS**，无需重新在 PC 上拟合离线速度表。

## 3. 兼容模式与主机构建

- `MYGO_ROUTE_PLAN_MODE=0`（默认）与 `MYGO_ROUTE_PLAN_MODE=1` 仍保留并已统一接入 `chassis_allocator.h` / `pose_history.h`，确保既有回归测试与 Track Lab 对照入口完全兼容。
- 启用统一栈编译开关：`-DMYGO_UNIFIED_ROUTE=1`（同时链接 `control/segment_route.c`、`control/corner_controller.c`；可通过 `-DMYGO_SPEED_SCALE_PERMILLE=400..1000` 设定档位）。
