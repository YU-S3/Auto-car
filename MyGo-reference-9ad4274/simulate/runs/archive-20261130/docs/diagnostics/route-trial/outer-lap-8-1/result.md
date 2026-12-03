# 外圈一周回起点 · outer-lap-8-1

2026-11-25，按操作者确认的方向，从全景图上边的小车位置向左出发，依次左转经过左上、左下、右下、右上四角，再沿上边回到出发点。中途的二极管和内部分支均直过。已烧录并验证带下载器待命，整圈成绩与停车误差待脱机试跑。[起点和赛道](course.jpg) · [现场路线参考视频](course-reference.mp4)

## 本车数据与调参

上次为 2S 落地、直道目标 4.00 圈/秒、风扇 35%，记录最低 7.97 V，轮驱指令峰值左 12.7%、右 14.9%，可用上限 75%。直道 1–4 秒两轮平均反馈左 4.60、右 4.40 圈/秒，近处白线中位偏右 6.5 像素。入弯视觉支撑不足时旧目标降到 0.90 圈/秒，最长约半秒双轮同时近停。左转约 85.84° 时两轮分别净转约 0.21、3.38 圈，末帧近、远中心为 29、30，支撑 61 行，旧版以差量保护停车。[上次落地原始记录及分析](../ground-route-four-corner-1-run2/result.md)

| 路段 | 本版试验设定 |
| --- | --- |
| 直道 | 居中基准 8.00 车轮圈/秒（480 RPM），沿用 5 ms 双轮闭环与两侧独立低速补力。增大近、远白线偏差的转向反馈。视觉偏差大时降低平均轮速并分配差速。 |
| 入弯 | 有效入弯线的居中基准 3.00 圈/秒。弯口须连续两帧满足位置与形状条件。沿本车原有计数标定进入滚动转弯，弯口已确认且新画面暂时缺有效细线时，以 2.10 圈/秒继续前滚并保留低速补力。 |
| 滚动左转 | 初始内轮 0.90、外轮约 4.01 圈/秒，叠加陀螺仪反馈。5 ms 控制更新时对反馈角速度滤波，航向积分使用原采样。接近目标角度时收转，累计至少 70° 且线形稳定两帧后接回视觉。强线近、远中心的接线范围扩大为中点两侧各 25 像素。保留差量、角度和时间保护。 |
| 出弯 | 接线后马上给出前滚指令。居中时从 3.20 圈/秒按编码器行程提升，约 2.3 车轮圈后可恢复 8.00 圈/秒。四次出弯均适用，最后接近起点时降低目标。 |
| 负压与停车 | 行驶风扇 35%，风扇电信号就绪后启用轮驱。回到估算起点、S3 停车或故障时切断三路输出。待命实测三路均为零。轮驱 75% 为上限，本版落地实际占空比和速度待测。 |

起点位于普通线段。程序将左 4,002、右 4,209 计数/圈归一为可比较的轮程，用本圈从左下到右下的转弯入口间距估计整条上边的长度，再减去起点至左上转弯入口的已行距离，从右上转弯入口计完余程停车。起点附近预先减速。该估计依赖对边长度接近和轮胎附着，四个转角的实际行走半径与停车惯性也会影响误差。停车后板上可导出四弯计数、首段、余程和目标里程。

## PC 验证

- 同一套 C 视觉代码回放原车 18 个完整场，7 个分支场保留直行，5 个实车弯口场检测到左弯，6 个二极管场识别到图案。另复核上趟停车帧，近远中心 29、30 落入新窗口。状态机测试使用此组实测特征，模拟连续两帧确认、四次独立转弯、出弯恢复速度、忽略沿途二极管、终点减速并停驱。[原始场回放](../replay.json) · [状态机测试](pc-control.txt) · [上次停车帧](../ground-route-four-corner-1-run2/analysis-frame.png)
- 全景照片按行进方向取 15 处、每处 11 个纵向位置，共 165 个裁图。四个外角都出现连续弯口判定，另外 11 处元件或分支没有触发弯口。这些是平面照片裁图；实车透视、遮挡和运动模糊需通过脱机首圈验证。[位置与输出](map-views.csv) · [裁图示例](map-views.png)
- 模拟轮速输入验证风扇提前量、补力、两轮 PWM 上限、过载释放，以及失去相机更新、欠压、按键和风扇异常时的停驱。[轮驱测试](pc-motion.txt)

## 烧录与板上待命

双驱 S1 已关，S3 松开。烧录前 AN11 估算 8.24–8.35 V。程序映像 16,318 字节，已备份原启动扇区，并独立读回校验完整 16,384 字节。新扇区 SHA-256 为 `11e3b4a191e24f75fca4b9c4508025a8c0879e2006bff0c1f44bbd3ef4a109e4`。[读回记录](verified.json) · [恢复映像](restore-S0.hex)

约四秒的板上观测中，相机帧 96→145，IMU 样本 923→1327，IPS 刷新数 11→15。CPU0 在运行，状态 WAIT、故障 0，左右轮和风扇输出均为零。当前拍摄位置的画面未取得可供起步的白线。脱机首跑须从图示起点沿上边向左对线，使 IPS 进入「S3启动」，再开双驱并操作 S3。停车后保留主板供电，关双驱并接回下载器即可读取记录。[待命遥测](../standby-outer-lap-8-1/telemetry.json) · [板上取帧](../standby-outer-lap-8-1/analysis-frame.png)

```powershell
gcc -O2 hardware-diagnostics/route/test_control.c -o host/build/route-control.exe
./host/build/route-control.exe
gcc -O2 hardware-diagnostics/route/test_motion.c -o host/build/route-motion.exe
./host/build/route-motion.exe
gcc -O2 hardware-diagnostics/route/test_field.c -o host/build/route-field.exe
python hardware-diagnostics/route/replay_raw.py
python hardware-diagnostics/route/replay_outer.py docs/diagnostics/route-trial/outer-lap-8-1/course.jpg docs/diagnostics/route-trial/outer-lap-8-1
python hardware-diagnostics/route/build.py
python hardware-diagnostics/route/install.py docs/diagnostics/route-trial/outer-lap-8-1 docs/diagnostics/route-trial/route-four-corner-1
python hardware-diagnostics/route/observe.py docs/diagnostics/route-trial/standby-outer-lap-8-1 --seconds 4
```
