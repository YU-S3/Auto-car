# TC264D 实车固件重构计划

**目标**　建立独立的 ADS + 逐飞工程，复现 `outer-lap-8-entry-1` 的外圈行为，并让巡线、转弯、路线和板级驱动可以分别验证和修改。

**架构**　CPU0 统一调度。`control` 持有视觉、路线与轮速算法，`board` 管理硬件及单位换算，`app` 串起数据与故障事件。首版从 PFlash 正常执行，DMA 和缓冲区通过链接器显式放置。

**工具**　AURIX Development Studio、仓库内 TASKING 工程模板、逐飞 TC264 库和 iLLD、主机 GCC/Python、现有 DAS 读回和回放工具。以下任务按顺序执行，每个阶段留下构建或台架记录。

**实现进度**　[MyGo 工程](../../../MyGo/tc264-seekfree/README.md) 已建立，主机上对拍了原外圈状态机和 186 张归档图像，并通过模拟风机、轮速调度与超时切断验证。施工时发现裸 MT9V034 的接线与行消隐方式均有别于逐飞模块，因此首版继续用实车采图模式，DMA 区按 48,160 B 计入预算。ADS 目标构建、实际内存 map、台架及整圈验收仍待执行。

## 1. 冻结实车基线与参数来源

- [ ] 以仓库记录已烧录的 `outer-lap-8-entry-1` 为对照，登记源码提交、HEX SHA-256、板卡型号和可用回放。启动扇区 SHA-256 为 `d97e36ecccd76a59b7d0a92a6c22dc8b257282b25355b086891f32989492a368`。整圈在仓库仍标记待实跑，先做现版复测，逐项登记完成率和失败地点。[实车说明](../../../field-tests/tc264-outer-lap-20261125/README.md#L3) · [读回记录](../../../field-tests/tc264-outer-lap-20261125/docs/diagnostics/route-trial/outer-lap-8-entry-1/verified.json)
- [ ] 建立 `MyGo/tc264-seekfree/docs/calibration.md`。每条记录含源码位置及提交、数值与单位、适用硬件/路段、电压、风机或曝光条件、原始记录位置、证据等级和复测结果。证据等级分原始实测可查、源码注释有实测来源、源码行为基线、回放结果。实测原档缺失时登记缺失，补录后再提升证据等级。
- [ ] 在 `MyGo/tc264-seekfree/host/check_replay.py` 固化现版输出，逐帧记录 `valid/near_x/far_x/elbow_y/side_y/diode_y/support`，逐事件记录 `phase/corners/fault/左右轮目标`。先用现有 `test_control.c`、`test_motion.c`、`test_view.c` 和 `fields.npz`。`test_corner.c` 的历史现场输入在找到原档后加入。矩形节点回放另存为复杂路线实验基线。
- [ ] 建立恢复清单，包含 BMHD、启动扇区、历史轮驱 `0xA0240000`、其余实际会被新镜像擦除的扇区、调试下载方式和镜像哈希。首次发布优先使用备用板。使用比赛板前，核对烧录器实际擦除范围并验证恢复流程，恢复后检查启动、S3 待机、输出为零和读回 SHA-256。

### 首版参数迁移表

| 参数组 | 现版值及依据 | 新版处理 |
| --- | --- | --- |
| 时间 | 轮速调度 5 ms，视觉决策间隔至少 55 ms。现版有实际 `dt` 和漏周期统计。[轮速](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/wheel_speed.h#L8) · [视觉调度](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/drive.h#L29) | 沿用两档节拍和实际 `dt`，重复帧不计多帧确认。新帧时间戳和处理完成时间分开。 |
| 轮编码与里程 | 左 4002、右 4209 counts/rev，前进统一为正，路线里程折算为右轮等效计数。[轮速计数](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/motion.h#L198) · [里程换算](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/control.h#L24) | 先用原值作回归，复测左右轮计数倍率、符号和回卷。新驱动直接等价时沿用。倍率变化时统一换算给轮速与路线，记录标定和舍入误差。 |
| 速度与吸附 | 直线 8000、进弯 3000、短缺线 2100、轮速上限 9600，单位为 millirev/s。轮占空比上限 750‰，起转补偿左 110‰、右 135‰、弯外轮 150‰。风机 350‰，单独起转 450 ms。补偿依据包括 35% 吸附下的地面记录注释。[路线参数](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/control.h#L1) · [轮速补偿](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/wheel_speed.h#L8) · [风机联锁](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/motion.h#L190) | 沿用 PI、前馈、滤波、限幅和失速逻辑作等价回放。换 PWM 后实测频率、占空比和零输出，再在相近电压与地面条件验证载荷响应。 |
| 视觉与转弯 | 96×120 灰度，现版解包翻转行列并重采样。`line_yaw` 系数 80/210，行走差速系数取自手动转向标定注释，弯内预测 70 ms。出弯至少 70° 并有视觉证据，转角越界 −18°/112° 触发故障。第二弯 18–26 转窗口依据一次源码记录的 22.67 转丢线位置，作用是提前制动。[取图](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/field.h#L1) · [控制逻辑](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/control.h#L24) · [出弯守卫](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/control.h#L187) | 迁移有效 ROI、阈值、预览与多帧确认等整套行为。更换采集方式时用地面标记对齐视野和行坐标，再调整对应像素参数。第二弯窗口留在外圈配置内。 |
| IMU 与保护 | RB 现版用静置重力投影、偏置与航向积分。电压 7.20–12.60 V。IMU 新鲜度 220 ms，丢线减扭 180 ms，运动时视觉新鲜度超限 450 ms，STM 输出租期 110 ms。[运动与保护](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/motion.h#L108) | 保留静置校准、积分和故障语义。新版采样输出 `cdps/mdeg/centivolt`，用真实姿态、硬件时间戳和万用表交叉验证。故障计时按原触发条件与时间戳含义验证。 |

## 2. 固定模块边界和工程入口

| 文件 | 责任 |
| --- | --- |
| `MyGo/tc264-seekfree/user/cpu0_main.c`、`user/isr.c` | 逐飞启动后的应用入口和定时/DMA/STM 中断接线。ISR 有限时长，控制超时 ISR 可直接切断输出。 |
| `MyGo/tc264-seekfree/app/vehicle_app.c`、`app/vehicle_app.h` | 初始化顺序、5 ms 控制任务、55 ms 视觉决策节拍、故障和诊断。运行记录由有界环形缓冲输出。 |
| `MyGo/tc264-seekfree/board/board_config.h`、`board/board_io.c`、`board/board_camera.c`、`board/board_drive.c` | 引脚、通道、极性和资源归属。分别提供采样、帧交接和执行器输出。若 TOM 暂留在首版，由 `board_drive.c` 封装。 |
| `MyGo/tc264-seekfree/control/vision.c`、`control/outer_lap.c`、`control/wheel_speed.c`、`control/outer_lap_params.h` | 现版视觉、外圈状态机、双轮闭环和外圈专属参数，独立使用标准 C 类型编译回放。 |
| `MyGo/tc264-seekfree/Lcf_Tasking_Tricore_Tc.lsl`、`.project`、`.cproject`、`README.md` | ADS 导入、项目构建配置、段放置、工具版本、构建和烧录说明。 |
| `MyGo/libraries/` | 新固件专用的逐飞库和英飞凌 iLLD。从 `soberup/upstream/libraries/` 复制，源目录最近一次变更提交为 `f359b269693f20682663f3efc06a85de6dfec95b`。保存原有许可和版权声明，板级差异集中记录。 |

- [ ] 用 `soberup/upstream` 的 ADS 模板建立新工程，保留 TASKING 启动链和必要的中断定义。将 ADS 源码目录和头文件路径指向 `MyGo/libraries/`，从 `MyGo/tc264-seekfree/` 看是 `../libraries/`。核对 ADS 导入和构建依赖，首个产物输出 ELF、HEX 与 `.map`。上电、复位、调试器断开和初始化失败时驱动输出保持安全状态。首版 CPU1 可保留平台启动所需入口，相机中断服务核随 CPU0 应用一并核对。
- [ ] 定义数据流 `灰度帧 → RouteView → 外圈状态 → 左右目标轮速 → 轮速控制 → PWM`。`board` 交付帧序号与采集完成时间、编码器增量、IMU 和电压，`control` 消费显式输入，不访问寄存器。路线状态由 CPU0 控制调度写入，视觉任务提交带序号的结果，IMU/编码器更新和视觉事件都经状态机入口。过期事件与故障优先于施加扭矩。
- [ ] 调度采用 5 ms 定时节拍和显式获取的实际 `dt`。优先运行控制任务，随后用可让出执行权的短步骤处理非阻塞采图、规整和视觉，低优先级刷新显示。用时间探针核对最坏负载下的控制间隔。若协作式处理无法满足实测预算，先缩小阻塞段，再评估有明确单写者和缓冲所有权的双核方案。

## 3. Flash、RAM 和 DMA 验收

| 区域 | 源码或读回给出的边界 | 首版分配 |
| --- | --- | --- |
| 现版启动 Flash / PSPR0 | 启动扇区 16,384 B。PSPR0 `.payload` 为 15,728/16,384 B，余 656 B。`.constants` 为 3,792 B，两段占用 19,520/20,480 B 解压暂存预算，余 960 B。[旧链接约束](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/route.ld#L1) · [运行时读回](../../../field-tests/tc264-outer-lap-20261125/docs/diagnostics/route-trial/outer-lap-8-entry-1/runtime-elf-check.json) | 新版常规代码和常量放 PFlash，按新镜像分段烧录。若需 PSPR 优化，单独测量收益与区域占用。 |
| ADS 模板 | DSPR0 72 KiB、DSPR1 120 KiB，PSPR0 16 KiB、PSPR1 32 KiB，PFlash 两区 1 MiB + 1536 KiB。模板每核有 8 KiB CSA、2 KiB 用户栈、1 KiB 中断栈的预留配置，另有堆、对齐和保留区。链接脚本还有 512 KiB `edmem` 描述。[ADS 链接脚本](../../../soberup/upstream/Lcf_Tasking_Tricore_Tc.lsl#L29) | 先经器件标识、板卡资料和烧录器内存配置确认。首版预算排除 `edmem`，各核分别审计，避免以总 RAM 掩盖单区溢出。CSA、栈和保留区按 `.map` 实际计算。 |
| 图像、回放诊断 | 逐飞原始单帧 188×120 = 22,560 B，库默认放 `cpu1_dsram` 且 4 B 对齐。视觉工作帧 96×120 = 11,520 B，软件双区合计 34,080 B。保留第二个全尺寸原始帧时合计 56,640 B，另计描述符和其他缓冲。[逐飞帧定义](../../../soberup/upstream/libraries/zf_device/zf_device_mt9v03x.c#L64) | DMA 原始帧优先维持库的 DSPR1 段，工作帧静态放指定区域。诊断先限 4 KiB 总环形缓冲，追加显示缓存、算法临时区和日志前重新核算；若需第二帧，先把新增 22,560 B 计入所属内存区。 |

- [ ] 输出每版 `.map` 并登记 `.text/.rodata/.data/.bss`、各 RAM 区空余、DMA 帧与描述符地址、栈/CSA/堆、向量/启动头和最终 Flash 段。验收包括区域不过界、无段覆盖、烧录范围与映像一致、DMA 用全局可访问地址及相应对齐。先固定静态内存，热路径避免动态分配和大数组入栈。现版 48,000 B 原始采集区及历史遥测固定地址只用于解释和恢复旧版。新版采用链接段与符号；若为对拍临时保留旧取图，就把其实际缓冲和描述符一并列入预算。[旧取图缓冲](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/camera.h#L1)
- [ ] 在冷启动与最坏负载下测用户栈、中断栈和 CSA 高水位。连续采集时验证 DMA 与 CPU 的缓冲所有权、可见性和启动 ECC 初始化。完成标志之后仍需保证读期间没有 DMA 覆写，优先通过驱动实际支持的帧交接确认稳定窗口，不能满足时采用显式双缓冲。用帧序号及校验记录查撕裂、覆盖和重复消费。
- [ ] 首版工程预算建议每个使用的 DSPR 预留至少 10% 区域余量，活动栈按实测峰值保留至少 25% 余量。这两项是本计划的初始工程目标。低于目标时先削减副本、诊断和临时区，再根据 `.map` 与高水位复核调整。硬边界由实际器件、链接结果与 DMA 条件共同决定。

## 4. 先迁移台架，再迁移采图和外圈

- [ ] **板级清点与台架。** 把现车原理图、寄存器使用和逐飞宏逐项对照，记录 S3、ADC、RB SPI、编码器模式、PWM/DIR/使能、风机、IPS 和 DMA/ERU/中断通道。优先迁移 GPIO/ADC/IPS、IMU660RB 和确认兼容的编码器。逐飞 PWM 当前走 ATOM，现车用 TOM，测量频率、极性、不同命令下波形与关断后引脚状态后再替换。门槛为架空低占空条件下左右轮、陀螺仪符号、电压、输出波形一致。
- [ ] **验证联锁与看护。** 将 `cut_power` 和输出请求统一放在板级执行。复现风机单独起转、S3 停车、电压异常、IMU/视觉过期、轮堵转和反向保护。模拟主循环卡住，让 STM 独立执行切断，示波器记录从最后一次续期到车轮与风机输出撤销的时间。切断后故障锁存，必须走原安全起步流程后才恢复。验收以 110 ms 配置和实测中断延迟核对，禁止以屏幕上的逻辑状态代替波形证据。[原 STM 中断](../../../field-tests/tc264-outer-lap-20261125/hardware-diagnostics/route/expiry.S#L1)
- [ ] **采图验证。** 先离线检查 MT9V034 的真实 SCCB、数据口、PCLK、VSYNC 和 DMA 通道，再跑逐飞相机单测。用同一车位和曝光条件采直线、左弯、岔口、器件附近画面，对齐原版 96×120 帧的方向、视野和特征行坐标。新旧使用不同帧源时，记录近远线位置的偏差、捕获至决策延时和坏帧。对齐后按原节拍消费，队列仅保留最新完整帧。
- [ ] **算法迁移。** 先保留 `WAIT/STRAIGHT/APPROACH/PIVOT/FINAL_LINE/PARKED/FAULT` 和整数运算顺序。外圈里程和终点计算保留为该赛道任务，去除算法路径内部对硬件或 `motion_tick()` 的依赖。相同归一化输入、时间及初始化状态下，逐帧视觉和控制输出必须一致。如有有意差异，逐项记录原因和对应复测。

## 5. 联调、验收和交付

- [ ] 主机基线命令从仓库根目录执行。先运行 `gcc --version` 确认主机编译器可启动。`test_control` 应输出四个左弯、终点停车等 PASS，`test_motion` 应通过风机联锁、时钟回卷、过期和停机检查。节点回放单独输出 CSV、JSON 和图像。已有 PC 检查与实车检查分别登记。

```powershell
$base = 'field-tests/tc264-outer-lap-20261125'
$route = "$base/hardware-diagnostics/route"
$replayOut = Join-Path $env:TEMP 'wenjie-refactor-baseline'
New-Item -ItemType Directory -Force $replayOut | Out-Null
foreach ($test in @('test_control', 'test_motion')) {
    $exe = Join-Path $replayOut "$test.exe"
    gcc -std=c11 -O2 "$route/$test.c" -o $exe
    if ($LASTEXITCODE -ne 0) { throw "compile failed: $test" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "test failed: $test" }
}
python "$route/replay_nodes.py" "$replayOut/nodes" --fixtures "$base/docs/diagnostics/route-trial/node-box-replay/fields.npz"
if ($LASTEXITCODE -ne 0) { throw 'node replay failed' }
```

- [ ] 同一硬件与相近电压、光照、起跑位置和吸附条件交替测新旧版本。按直线、直过支路、单左弯、四弯整圈和停车逐级测试。每个工况每版至少三次作为首轮样本，保留所有成功和失败记录。采集车速跟踪误差、进弯/重新接线位置、最大连续丢线、5 ms 最大间隔和漏周期、视觉结果年龄、停止位置与故障原因。记录起终点偏移的同一测量单位。先用现版复测分布和测量分辨率定容差，再测新版，避免事后选择门槛。
- [ ] 发布门槛为同输入回放一致，台架保护通过，无未解释的漏周期、撕裂或输出异常，内存布局与实测高水位已审核，四弯整圈和停车完成所约定的重复试跑。若旧版复测亦无法跑完，记录共同失败工况，将可复现故障另列，整圈成绩保持待验证。若发现同时改动驱动和算法才能修复，分开提交与复测记录，避免混淆等价迁移结果。
- [ ] 交付新工程导入说明、固件 ELF/HEX 与哈希、`.map` 和 RAM/Flash 预算、引脚表、参数来源与复测记录、PC 输出对照、实车/保护记录和旧版恢复说明。将当前烧录目录作为对照快照留在仓库。

## 6. 外圈验收后的路线扩展

- [ ] 在 `MyGo/tc264-seekfree/control/` 增加可回放的路线步骤表。每步描述期望路口、行进动作、里程窗口与所需视觉证据。先用直过支路和单弯转换测试验证步骤推进，再验证重复经过同一交叉点时的区分。
- [ ] 将元器件附近误判与断线补线放入路线回放。由路线窗口激活相关策略，回放比较误触发、漏判和重获中心线位置，再安排实车验证。原外圈、参数来源和内存验收条件继续作为回归入口。
