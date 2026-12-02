# MyGo 照片路线仿真 · 2026-12-02

## 794d07b · 照片路线五趟复测

35% 负压、40 圈/秒档，沿用上一版的五个扰动种子。五趟均通过首弯，随后将应直过的三岔识作第二个左弯，整圈完成 0/5。

[逐趟结果与停驱原因](host/track-lab/output/mygo-runs/20261202-225121-794d07b-photo-f44505/result.md) · [五趟回放入口，下载后打开](host/track-lab/output/mygo-runs/20261202-225121-794d07b-photo-f44505/index.html)

## f49be21 · 按实测轮速校正扰动后的五趟仿真

同一份 MyGo 程序使用照片转向表，负压设为 35%，轮速档位为 40 圈/秒。五趟都通过首弯，整圈完成 0/5。按地图顺序通过的弯数分别为 1、1、1、1、5。

[逐趟结果](host/track-lab/output/mygo-runs/20261202-193943-f49be21-photo-079a4e/result.md) · [灯泡和二极管的逐帧对照](host/track-lab/output/mygo-runs/20261202-193943-f49be21-photo-079a4e/lamp-check/result.md) · [五趟回放入口，下载后打开](host/track-lab/output/mygo-runs/20261202-193943-f49be21-photo-079a4e/index.html)

## 7214d07 · 连续采图与首弯回放

本次归档含三个固定工况和五趟扰动复跑。每趟单独保留遥测、相机图集、轨迹评分和控制事件。下载后打开各趟回放页面即可查看动画。

[八趟结果和独立回放](host/track-lab/output/mygo-runs/20261202-130910-7214d07-photo-e94ac9/result.md) · [第二弯停车数据](host/track-lab/output/mygo-runs/20261202-130910-7214d07-photo-e94ac9/run-01/brake-detail.json)

## MyGo ce6fcec 照片模式首弯仿真

2026-12-02 的 PC 闭环测试使用[固件源码 ce6fcec](https://github.com/YU-S3/Auto-car/commit/ce6fcecb2cf65e80930c7088206273556d541953)、40 圈/秒档、35% 负压及 dimensions-v2 赛道。路线表只指定各路口的转向顺序。

基准工况通过第一个路标。控制器继续直行，随后以故障 4（失线）中止。下表五组测试均未接上第一个左弯的出口白线。

| 每组图像的交付间隔（ms） | 首幅图交付时的图龄（ms） | 首弯指令 | 控制事件与轨迹评分 |
|---:|---:|---|---|
| 85 | 60 | 继续直行 | [日志](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/camera-timing/period-85-age-60/audit.json) |
| 40 | 60 | 过弯心 2.5 cm 开始转 | [日志](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/camera-timing/period-40-age-60/audit.json) |
| 85 | 15 | 继续直行 | [日志](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/camera-timing/period-85-age-15/audit.json) |
| 40 | 15 | 弯前 9.4 cm 开始转 | [日志](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/camera-timing/period-40-age-15/audit.json) |
| 20 | 15 | 弯前 9.4 cm 开始转 | [日志](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/camera-timing/period-20-age-15/audit.json) |

[五组时序汇总](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/camera-timing/summary.json) · [基准逐帧遥测](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/run-01/telemetry.json) · [基准轨迹评分](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/run-01/audit.json) · [文件校验值](SHA256SUMS)

![基准工况轨迹](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/run-01/trajectory.png)

下载仓库后，用浏览器打开[基准动画](host/track-lab/output/mygo-runs/20261202-000903-ce6fcec-photo-cc9e96/run-01/index.html)。基准记录包含逐帧遥测、赛道底图和模拟相机画面。其余四个对照工况各自保存控制事件、轨迹评分和相机图集。
