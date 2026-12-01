# MyGo 滚动转弯与出弯回速算法更新计划

**目标**　保持现有编号路线的弧线前馈，在弯尾提前收偏航、确认正确白线并尽早恢复可用车速。评价同一片赛道从制动到稳定回速的时间、出弯横偏和过转。

**首轮范围**　工作树默认的编号路线。沿用现有地图、速度表、轮驱接口和姿态输入，测试固定同一张 `numbered_speed.inc`。改动主体是 `course_control()` 和 `course_allocate()`，视觉提供出线证据即可。[当前转弯代码](../../../MyGo/tc264-seekfree/control/numbered_course.c#L75-L236)

## 现有算法在哪失去时间

编号路径已用连续曲率、地速估计和 `ω_ff = κ·v` 做滚动转弯。现有 `PIVOT` 由站号进入，越过几何弯尾后还保留约 170 mm。该窗口结束时，`course_allocate()` 立即切换弯/直道参数，视觉小幅修正也主要在直行才启用。**170 mm 控制的是状态标签与分配器切换，速度仍由前瞻站点的速度表决定。** 因此即便弯态已经结束，车可以在没有可信白线且偏航未收住时回速。删掉固定距离或单独给远点更大权重无法同时解决这两条路径。[状态推进](../../../MyGo/tc264-seekfree/control/numbered_course.c#L101-L120) · [速度、偏航与分配器](../../../MyGo/tc264-seekfree/control/numbered_course.c#L171-L236)

历史同表对照里，旧模型首弯切直行时约 60°/s 且有线，标定模型在对应时刻约 361°/s、无有效线，轮均速已约 30.2 rps。旧模型完整一圈有 9/22 个弯直接进入下一弯逼近。因此优先处理两件事：**缩短弯尾的偏航收敛时间，让加速与收弯同时发生在可用的差速余量内。** 这些数字来自 `d481535`，作为回归场景使用。[完整旧模型遥测](../../../MyGo/simulate/runs/archive-20261130/host/track-lab/output/mygo-runs/20261130-203111-d481535-numbered-ea1f44/run-01/telemetry.json) · [标定模型遥测](../../../MyGo/simulate/runs/archive-20261130/host/track-lab/output/mygo-runs/20261130-211102-d481535-numbered-dfd11a/run-01/telemetry.json)

## 参考实现如何落到 MyGo

| 参考做法 | MyGo 的改动与验证 |
| --- | --- |
| **Soberup 弯尾阻尼和分阶段退出。** 进入约 40° 后把弯尾陀螺阻尼倍率设为 2。特定三叉允许大于 60° 进入 `fork_exit_pending`，由视觉状态机处理退出。 | 保留“先准备、再交接”的结构。MyGo 用出口切线剩余角、实测 yaw 和出线证据驱动连续权重。用同样已转 85° 的低 yaw 与高 yaw 两例证明回速时机不同。参考工程的 40°、60° 和倍率属于其岔口控制场景。[阻尼与 IMU 路径](../../../soberup/upstream/code/planning/state_control.c#L41-L126) · [视觉退出实现](../../../soberup/upstream/code/planning/state_control.c#L527-L566) |
| **Soberup 按工况选边线前瞻，Nav2 可将跟踪与限速的曲率前瞻分开。** | MyGo 在弯中以现有路径切线和曲率产生方向目标，弯尾用下一出口约束远线搜索。方向前瞻可按车速取点并裁切到本弯，制动前瞻可看到下一弯。对比两者共用一个预瞄时的提前转入、灯泡误纠和短直段回速记录。[Soberup 取点](../../../soberup/upstream/code/planning/line.c#L237-L274) · [Regulated Pure Pursuit 论文](https://arxiv.org/abs/2305.20026) · [Nav2 参数说明](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html) |
| **WPILib 按角速度与角加速度约束转角轨迹，终点可指定目标角速度。** | MyGo 采用相关的角制动思想，沿连续曲率路径收敛，因此打开回速时的目标是弯尾参考速率附近。若下一弯紧接，以新的参考曲率连续接续。`τ_eff·ω` 属于本车辨识出的预测量。用速度变化及左右弯复跑做留出验证。[运动剖面](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/trapezoidal-profiles.html) · [带末端速度的目标状态](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/profiled-pidcontroller.html) |
| **Soberup 将离线速度表与实时图像误差上限取小值，TUM 正反向规划把弯道限速向上游传播。** | MyGo 保留现有双轮速度表，在出弯按姿态、白线可信度与剩余差速逐步放开速度。下一弯的减速包络提前传回当前直段。先冻结表检验在线控制，再把整段实测用于重算速度表。[实时限速](../../../soberup/upstream/code/planning/inertial_navigation.c#L654-L679) · [TUM 参考实现](https://github.com/TUMFTM/trajectory_planning_helpers/blob/master/trajectory_planning_helpers/calc_vel_profile.py) |

本次引用公开论文和项目文档的可追溯入口，检索服务未提供实时网页核验。所有角度、帧龄和增益初值用 MyGo 回放与实测重新标定。

## 算法流程

| 阶段 | 方向控制 | 车速控制 |
| --- | --- | --- |
| 弯前减速 | 沿入口线跟踪，使用站号与本弯曲率启动预瞄 | 沿用现有速度表。后续用实际轮驱滑行曲线校准制动起点 |
| 弯中滚动 | 曲率前馈＋地图横偏/航向反馈，按本弯方向计算带符号进度 | 维持当前弯速包络，为内外轮差速留余量 |
| 弯尾收偏航 | 根据剩余角度与当前角速度提前收转向，同时搜索目标出口方向 | 以出口速度和可用差速为上限。有可信远线且姿态收敛时即可开始有限回速 |
| 出弯稳定 | 连续新帧确认出口后渐交给视觉，近线实测后再校正横偏 | 平滑回到站点速度表，速度受外轮余量与下一弯约束 |

### 第一批　把单弯转正并把偏航收住

- [x] **用路线切线定义转角。** 在 `numbered_course.c` 入弯时锁存弯 ID、方向、入口切线和几何出口切线。姿态计算沿用现有陀螺坐标中的正负号，新增测试覆盖左右镜像和 ±180° 跨界。用 `e_rem = direction × wrap(exit_heading − body_heading)` 表达本弯仍需转的角度，正值为还没转够。用 `ω_fwd = max(0, direction × yaw_rate)` 表达正在沿本弯方向转动的角速度。站号推进和弯尾锁线分别记状态，短连接段允许按地图进度直接衔接下一弯，每个弯只结束一次。
- [x] **提前收转向。** 弯中沿用 `κ·v` 与现有位姿反馈。接近出口时，按当前角速度估计剩余惯性转角，从实测高到低旋转的响应拟合 `τ_eff`，用 `e_pred = e_rem − τ_eff·ω_fwd` 估计收舵后的剩余角。进入弯尾窗口后，当 `e_pred` 接近零就逐步削减同向偏航请求。用带符号的剩余角作小幅闭环纠偏，允许受限反向修正。偏航内环已有实际角速度反馈，先在外环限制同向请求，再调内环衰减。左右弯先共用一套规则，只有配对数据确认偏差稳定时才分开标定。
- [x] **连续切换控制参数。** 在 `CourseFollower` 保存弯尾过渡权重，由弯尾进度、参考曲率回落和 yaw 收敛共同更新。`course_allocate()` 在同一 PWM 域内渐变弯、直分配及差速限幅，避开阶段跳变带来的输出一步变。记录切换前后 `yaw_goal`、实测 yaw 和实际左右占空比，回归区分“转过头”“车身还在顺弯旋转”“开始反向过纠”。[参考仓库的弯尾阻尼与待退出状态](../../../soberup/upstream/code/planning/state_control.c#L81-L137)

**这批怎么判断有效**　固定速度表和视觉，先比旧控制与提前收偏航版本。对同一左右弯，记录几何出口时 `|yaw_rate|`、出弯后 250 mm 内航向超调和横偏、差速饱和持续时间。遇到“角度已够但角速度仍高”的输入时保持收敛过程。低速、采样稀疏和左右镜像分别做模拟输入测试。历史撤驱后偏航衰减约 111 ms，可作敏感性量级，实际收舵的 `τ_eff` 应用同类弯主动给力数据辨识。[实车动力标定](../../../MyGo/simulate/runs/archive-20261130/docs/diagnostics/field-physics-20261130/result.md#L11-L16)

### 第二批　用远线尽早接管，避免灯泡和横臂拉头

- [x] **提前找出口。** 进入弯尾时，用计划出口切线、采样时航向及位置限定搜索走廊。90° 弯可先用已转约 70–80° 开启搜索，角度窗口随预计出口进入视野而开启。唯一的候选优先级是预期出口方向上的连续、窄且有纵向覆盖的远处主线。用远段切向向近处延展，候选横臂或连接不连贯时只保留远端方向。优先使用已有 `fit_far_anchor`，由 `vision_exit_stripe()` 给出真实远端支持及真实近端支持，出口结果参与控制前检查帧序号和年龄。[已有远端拟合](../../../MyGo/tc264-seekfree/control/vision.c#L171-L314) · [轮廓可覆盖结果的位置](../../../MyGo/tc264-seekfree/control/vision_features.c#L468-L517)
- [x] **按置信度交接。** 第一张可信远线且剩余角、偏航速率在候选范围内，加入受限航向修正并允许小幅回速。试验初值可用 `|e_rem|≤8°`、`|yaw_rate|≤60°/s`。第二张独立帧同方向、同走廊时提高融合权重。近端连续实测后再加横偏反馈，可以用两点地面投影计算方向。阈值以同工况对照回标。`near==far` 的外推、元件茎单帧、重复/过期帧只可用于观察或保守保持，确认计数不增长。出口暂不可见时保持地图＋惯导的限速过渡，沿用时间和里程保护。[地面投影参考](https://docs.opencv.org/4.x/d9/dab/tutorial_homography.html)
- [x] **检验短线诱导。** 同一出弯序列分别叠加近处横线、灯泡外缘、右侧真实出口、延迟远线和缺线。断言远线方向连续、单个短横臂不能取得回速权，稳定后恢复近端横偏校正。加入 15 ms 和 85 ms 两类帧间隔，避免控制回调多次使用同一张图就形成确认。

**这批怎么判断有效**　在同一地面出口处分别量首张可信远线、第一段有效航向修正、稳定接管和首次明显贴回白线的时间。选择“姿态改善但线仍丢”的案例单独调视觉走廊。选择“线已可信但姿态速率太高”的案例回到第一批调收弯。

### 第三批　从差速余量里恢复车速，联合处理连续弯

- [x] **用一个速度许可喂给真实分配器。** `numbered_course.c` 将 `v_cmd` 取表速、当前曲率限速、可用内外轮差速、姿态/视觉允许速度与下一弯制动包络的最小值。`course_allocate()` 使用限幅后的 `target_rps`，加速度前馈由连续限幅目标计算。不要只改 `goal[]`。现有 `vehicle_app.c` 在编号模式会用分配器覆盖 PI 输出，修改后测试必须断言实际下发 PWM。转向占用外轮余量或触发电压饱和时，先收共同加速，双轮均在可行区内后再提高均速。[实际输出覆盖路径](../../../MyGo/tc264-seekfree/app/vehicle_app.c#L303-L375) · [差速运动学](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/differential-drive-kinematics.html)
- [x] **把回速分成两步。** 几何弯尾仍高 yaw 或没有可信出口时，算法允许维持可控的弯尾速度。第一张可信远线且姿态达标时，沿限定加速度缓慢给力。第二张可信且近线实测/车身横偏已在可控走廊时，按本段可用加速度提升到表速。跟踪质量下降时回收回速许可，限幅后的速度参考避免向上跳变。
- [x] **短直道算值不抢速。** 设下一弯允许速度 `v_next`，有效剩余距离 `d_eff` 扣除站号不确定度与执行延迟，按实测可达的等效滑行减速度 `a_brake` 给一个候选上界 `sqrt(v_next² + 2·a_brake·max(d_eff,0))`，和现有表取小值。必要时直接查实测轮驱滑行包络。下一弯很近时，沿此上界连接两个弯，整段通过时间为验收目标。第一轮固定原速度表，姿态和视觉通过后才单独改变制动距离或曲率表。[当前双轮速度规划](../../../MyGo/tc264-seekfree/host/plan_numbered_speed.py#L69-L105) · [Soberup 在线误差速度上限](../../../soberup/upstream/code/planning/inertial_navigation.c#L654-L679) · [固定路径速度规划方法](https://web.stanford.edu/~boyd/papers/speed_opt.html)

## A/B 验收与改动清单

1. 用四组递增对照定位收益。原控制 → 只改偏航收敛 → 加远线接管 → 加可行回速。锁定地图、速度表、倍率、相机/IMU 时序和动力模型。单独测试左、右、灯泡出口、左左和左右短接，最后跑完整编号路线。
2. 用固定地面门定义弯组通过时间。另测几何出口的 yaw 和横偏、首次可信帧、加速许可、真实轮速达到该路段共同可达目标 90% 的时间。若下一个弯在 250 mm 内，整个短弯组共用空间终点。保留无效帧、超时与限幅计数。首轮目标为弯组中位用时下降 ≥10%、稳定接管中位时间下降 ≥20%，横偏、超调和完成率不劣化。百分比是待验证目标。
3. 主代码改 `control/numbered_course.c`、`control/numbered_course.h`。视觉改 `control/vision.c`、`control/vision_features.c` 和相应结果字段。`app/vehicle_app.c` 只接入出口证据、姿态和真实速度许可。回归落到 `host/test_vehicle_app.c`、`host/test_vision_opt.c` 及固定表的编号回放。低层构建与上板命令沿用已有实施文档。[本车板级约束与命令](2026-12-01-mygo-tc264-corner-execution.md)
