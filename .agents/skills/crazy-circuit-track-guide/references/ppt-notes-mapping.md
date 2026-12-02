# 华东师范直播 PPT（疯狂电路赛道）与 MyGo 工程模块映射参考

本文档作为 [SKILL.md](../SKILL.md) 的详尽索引，记录 `docs/华东师范直播PPT.pdf` 各可用页与 `MyGo/tc264-seekfree/` 源码的精确对照关系、取舍原则及回归验证样本清单。

---

## 1. 可用知识点与 MyGo 源码映射表

| PPT 页码与主题 | 核心工程知识 | 对应 MyGo 模块 / 文档 | 对当前方案的直接指导 |
| --- | --- | --- | --- |
| **第 9 页**<br>自制车模结构与动力对比 | 四轮车模重心居中、横向摩擦大但转动阻尼大，需较大扭矩；有刷易集成、力矩大 | [wheel_speed.h](../../../../MyGo/tc264-seekfree/control/wheel_speed.h)、[course_dynamics.h](../../../../MyGo/tc264-seekfree/control/course_dynamics.h) | 维持低速静摩擦起转补偿（breakaway）与差速电压前馈；更换电机/轮胎后必须按 1.70 m 手推流程重标定滚动系数 |
| **第 11 页**<br>负压裙边测试与气密性验证 | 禁止悬空或无裙边满占空比测试（风阻大导致高功率发热）；稳压电源 40%–50% 下对比“贴地 vs 悬空”功率，贴地更低且差值越大代表密封越好 | [board_io.c](../../../../MyGo/tc264-seekfree/board/board_io.c)、[hardware.md](../../../../MyGo/tc264-seekfree/docs/hardware.md) | 上车前将负压 40%–50% 功率下降作为裙边粘贴与底盘密封验收必检项；注意本车无风扇测速回传，务必防长时间悬空满转 |
| **第 12 页**<br>轮组卡滞与齿轮啮合调节 | 区分强磁顿挫与齿轮咬死；电机座微上调或编码器前后微调啮合距，避免过紧发热卡滞或过松断齿 | [board_io.c](../../../../MyGo/tc264-seekfree/board/board_io.c)、[wheel_speed.c](../../../../MyGo/tc264-seekfree/control/wheel_speed.c) | 检查编码器计数（左 4002 / 右 4209）及空载起步电流异常时，先查机械啮合再动控制增益 |
| **第 17–21 页**<br>信号滤波、定点缩放与内切思想（通用方法） | 极值剔除均值滤波；左移 7 位（`<< 7`，×128）替代浮点归一化提速；偏差内切比例过大易引发直角甩尾 | [vision.c](../../../../MyGo/tc264-seekfree/control/vision.c)、[chassis_allocator.h](../../../../MyGo/tc264-seekfree/control/chassis_allocator.h) | TC264 CPU1 图像像素/阈值路径继续优先使用定点整数运算（避免高频浮点）；直道横向增益提高后若入弯前甩尾，参照此约束校验边线与横向阻尼 |
| **第 22–23 页、32–35 页**<br>PID 基础、并级 vs 串级差速控制 | **并级式**：调试直观但抗压降差；**串级式**：位置式转向外环输出给左右轮各自增量式内环，抗电压跌落强、性能上限高但调参耦合较复杂 | [chassis_allocator.h](../../../../MyGo/tc264-seekfree/control/chassis_allocator.h)、[vehicle_app.c](../../../../MyGo/tc264-seekfree/app/vehicle_app.c) | MyGo 采用偏航优先物理分配器 `chassis_allocate()` 与 `StraightTD` 临界阻尼外环，具备电压基准（830 cV）补偿；若实车满电/半电过弯一致性下降，优先核对电源采样与压降分配预算 |
| **第 25 页**<br>2 cm 白线路径预测搜线 | 底行全扫确定初值，向上以上行中线左/右各移 `X` 列作为下一行起点缩窗搜线，大幅降低图像耗时 | [vision.c](../../../../MyGo/tc264-seekfree/control/vision.c)、[hardware.md](../../../../MyGo/tc264-seekfree/docs/hardware.md) | 保留行间预测带约束，适应连续 DMA 20 ms / 10 ms 节拍下 CPU1 的实时预算 |
| **第 26 页**<br>直角/路口中线偏移思路 | 将拐点后的中线整体偏置到目标侧图像边缘以驱动转向 | [route_plan.c](../../../../MyGo/tc264-seekfree/control/route_plan.c) | MyGo 已改由视觉测距 + `PHOTO_PIVOT` 陀螺角速度闭环接管转弯，可参考其在极近急弯时的边界保护思想，但不要破坏现有的分段照片状态机 |
| **第 27–28 页**<br>拐点 + 外包方框四边检路 + 元器件滤除 | 以拐点为核心做外包方形框，检查**上/下/左/右四条外边**有无连续出线；借此区分直角（2 口）与丁字/十字（3/4 口），且框须包过电阻、三极管等元器件轮廓，从而过滤纯内部几何折线、保留跨出元件的真实支路 | [vision.c](../../../../MyGo/tc264-seekfree/control/vision.c) (`vision_junction_thresholds`, `verify_arm_extension`) | **当前最高优先级视觉改进依据**：<br>1. 替换 `y=96 → far_row` 遇宽 `break` 的单候选返回，枚举所有候选；<br>2. 方框需真正包出元件之外并核对外侧窄臂持续延伸；<br>3. 用外框出线证据取代简单 `|diode_y - cand_y| <= 18` 粗暴否决 |
| **第 30–31 页**<br>转向状态机循环与陀螺仪终止法 | 识别路口→关路口检测→特殊转向→陀螺判结束→恢复检测；对比“相对角度差阈值”与“全局标准方向角度” | [route_plan.c](../../../../MyGo/tc264-seekfree/control/route_plan.c)、[pose_history.h](../../../../MyGo/tc264-seekfree/control/pose_history.h) | MyGo 已有绝对目标航向与 `PoseHistory` 时间戳对齐；需确保候选锁定在跨帧间指向同一地面路口，避免近端误触发提前推进状态机 |

---

## 2. 本次有意剔除（不直接复用）的内容

* **第 1–8 页（赛事通识、规则入口与逐飞 Gitee 简介）**：科普与入门导航内容，与当前 MyGo 代码迭代无直接关联。
* **第 13–16 页、20–21 页中的电感硬件专有操作**：20 kHz 漆包线交变磁场采样、机械拧电感定半量程基准、`L/R` 横向贴线极值标定等属于电磁循迹组方法，当前 MyGo 为纯视觉 + IMU + 编码器驱动（无电磁电感硬件），仅提炼其通用的“极值滤波 / `<< 7` 定点化”算法思想。

---

## 3. 结合 `fe2a5a5` 的视觉修复验收对照清单

每次依据本指南修改 `MyGo/tc264-seekfree/control/vision.c` 后，在宿主机单测（[test_vision_opt.c](../../../../MyGo/tc264-seekfree/host/test_vision_opt.c)、[test_photo_route.c](../../../../MyGo/tc264-seekfree/host/test_photo_route.c)、[test_vehicle_app.c](../../../../MyGo/tc264-seekfree/host/test_vehicle_app.c)）及闭环回放中应覆盖以下样本：

1. **左外边灯泡负样本**（对应 `archive-20261202` `20261202-193943-f49be21-photo-079a4e` Run 1–4）：直道上灯泡闭合圆弧位于近处时，不得被误判为 `PORT_LEFT`，也不得截断前方约 23 cm 处真弯的候选返回。
2. **中央二极管旁真实支路正样本**（对应同批 Run 5 第 510–513 帧第 6 弯）：当二极管横杠特征行距离左转弯口不超过 18 行时，只要左侧存在跨出元件轮廓外连续延伸的 2 cm 白线支路，必须稳定输出 `PORT_LEFT` 候选而不是直接被 `diode_y` 邻域规则否决。
3. **跨帧地面路口一致性校验**：连续两帧的候选转换到地面里程坐标后须指向同一物理路口（`PHOTO_CORNER_AGREE_MM` 内），防止近处噪点/孤立闭合环路抢占远端真实弯口。
