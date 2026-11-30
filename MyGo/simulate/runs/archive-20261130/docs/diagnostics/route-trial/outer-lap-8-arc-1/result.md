# 外圈滚动左转与陀螺仪提前收转向

2026-11-25，目标仍是从上边起点向左走整张图的外圈，四个左弯后回起点停车。车主授权在 PC 验证通过后烧录，双驱 S1 关闭，S3 松开。

## 上一趟实车

首弯通过，第二弯也已通过视觉确认。第二弯实际只转过约 24.18°，故障 2 时板端供电采样为 7.18 V。落地时居中直道目标 8 圈/秒，风扇 35%，轮驱可用上限 75%；整趟实际轮驱峰值左 17.6%、右 17.6%。首弯内外轮平均实测 0.32、3.46 圈/秒，第二弯开头五条样本中平均 0.15、4.53 圈/秒。数据同时支持调整双轮差速分配和保留欠压保护。电池端子电压、瞬时电流和机械负载没有独立测量。[本车实跑和原始记录](../ground-outer-lap-8-preview-1-run1/result.md)

## 控制改动

- 参考上游将转向、双轮闭环分开执行、分别分配左右轮差速的做法，以及按累计偏航角增强弯末阻尼的实现。根据本车编码器和安装方向沿用左 4,002、右 4,209 计数/圈，采用本车固定 5 ms 轮速周期。[上游差速分配与轮速控制](../../../../soberup/upstream/code/motor.c#L539) · [上游弯末陀螺仪反馈](../../../../soberup/upstream/code/state_control.c#L81)
- 转弯期间每个轮速周期根据当前转角和陀螺仪角速度估计 70 ms 后的方向，调整差速。差速变化率限定在每 5 ms 最多改变 4°/秒的目标偏航率。基础前进目标直接给出。第一帧看见合格出弯线时开始降低差速，第二个独立画面确认后，视觉从已有转向量接管。相机采集失败仍走原有停驱逻辑。[路线控制](../../../../hardware-diagnostics/route/control.h) · [5 ms 轮速环](../../../../hardware-diagnostics/route/motion.h)
- 弯中基础轮速随入弯采到的供电在 2.8–3.3 圈/秒之间选定，本弯固定；7.45 V 及以下取 2.8，7.95 V 及以上取 3.3。目标偏航率上限相应为 100–115°/秒。轮速差的 5/8 从内轮扣除，3/8 加到外轮；在上档最大转向时，陀螺仪校正前的参考约为左 1.23、右 4.54 圈/秒。内轮欠速时也可获得随轮速衰减的补力，静止时补偿项最多 9%，轮速环仍可按需继续给力。直道上限目标为 8 圈/秒，风扇运行设定 35%，轮驱占空比上限 75%。供电低于 7.20 V 立即关闭三路输出。

## PC 验证和板上验收

| 数据 | 旧版平均目标 左 / 右 | 新版 PC 回放平均目标 左 / 右 | 上一趟实际轮速 左 / 右 |
| --- | --- | --- | --- |
| 首弯 31 条，圈/秒 | 1.00 / 3.14 | 1.84 / 3.34 | 0.32 / 3.46 |
| 第二弯起转后 5 条，圈/秒 | 0.91 / 4.00 | 1.92 / 3.28 | 0.15 / 4.53 |

回放使用同一份 C 轮速、转向和保护代码，将上一趟抽取的轮速及陀螺仪记录插值到约 5 ms；各段首条样本近似入弯时刻，按旧版首次进入出弯确认的记录注入确认标志。7.18 V 记录再次触发故障 2，左右轮和风扇归零。本试验只比较指令，实际弧线、通过时间、压降及新轮速需落地验证。[逐样本回放](pc-arc-replay.csv) · [轮驱与保护测试](pc-motion.txt)

PC 状态机验证四次左转和起点停车。全景 165 张定向裁图覆盖四个外角与 11 个沿途元件或支路；四个外角均可进入入弯，其他位置均未触发。另通过 18 个车载 DMA 原始场及上一版失线停车图的正反例回归。[状态机测试](pc-control.txt) · [全景序列](pc-map.txt) · [原始场](pc-fields.txt) · [停车图](pc-stop.txt)

烧录前板端 ADC 采样 9.04–9.10 V，这是本次静止写入时的板端估算值。保留原 16 KiB 启动扇区备份，烧录后整扇区独立读回 SHA-256 为 `db899fc2e8020d025550f172cc9a405e10b63679474a5f688c0a6be07dd48cd0`，与写入内容一致。在带下载器的待命检查中，相机帧数 198→247，IMU 样本 1,753→2,156，IPS 刷新计数 18→22，故障为 0，左右轮和风扇均保持零输出。当前摆位没有有效起步线。新版脱机实跑待测。[读回记录](verified.json) · [原扇区备份](restore-S0.hex) · [待命遥测](../standby-outer-lap-8-arc-1/telemetry.json)

复查命令如下，烧录命令的输出目录须为新的归档目录。

```powershell
gcc -O2 hardware-diagnostics/route/test_motion.c -o "$env:TEMP/route-arc-test.exe"
& "$env:TEMP/route-arc-test.exe" docs/diagnostics/route-trial/ground-outer-lap-8-preview-1-run1/motion.csv
python hardware-diagnostics/route/build.py
python hardware-diagnostics/route/install.py docs/diagnostics/route-trial/outer-lap-8-arc-1 docs/diagnostics/route-trial/outer-lap-8-preview-1
python hardware-diagnostics/route/observe.py docs/diagnostics/route-trial/standby-outer-lap-8-arc-1 --seconds 4
```
