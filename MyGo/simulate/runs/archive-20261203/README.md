# MyGo 照片路线仿真 · 2026-12-03

## 仓库版 7859e7c

固件 [7859e7c](https://github.com/YU-S3/Auto-car/commit/7859e7cb61daa7d49e0c09bf56ee8d9b0aed5cb0) 使用红线 1–24 路线，40 圈/秒档、35% 负压。相同固件跑五组扰动，按地图依次走对 1、0、0、1、0 个弯，完赛 0/5。

[逐趟结果与停机原因](host/track-lab/output/mygo-runs/20261203-121518-7859e7c-photo-2de209/result.md) · [结果 JSON](host/track-lab/output/mygo-runs/20261203-121518-7859e7c-photo-2de209/results.json) · [纠偏时轮速分配的复现数据](host/track-lab/output/mygo-runs/20261203-121518-7859e7c-photo-2de209/wheel-target-check.csv)

下载本归档目录后打开[五趟回放入口](host/track-lab/output/mygo-runs/20261203-121518-7859e7c-photo-2de209/index.html)。每趟分别保留遥测、相机图集、路线事件、轨迹图和评分。

## 本地参考版 9ad4274

[当时的参考工程](https://github.com/YU-S3/Auto-car/tree/0217d55371f59d1d7d48a9d7ea1b910bea5cc4b6/MyGo-reference-9ad4274)使用同一张红线 1–24 地图、40 圈/秒档、35% 负压及扰动种子 1–5。五趟按地图顺序正确通过的弯数为 8、20、20、20、20，完赛 0/5。

[逐趟结果与停机原因](host/track-lab/output/mygo-runs/20261203-023020-9ad4274-photo-bc3f61/result.md) · [评分 JSON](host/track-lab/output/mygo-runs/20261203-023020-9ad4274-photo-bc3f61/results.json) · [五趟独立回放，下载后打开](host/track-lab/output/mygo-runs/20261203-023020-9ad4274-photo-bc3f61/index.html)

## TrackLab 基线复现

在 Windows 11 下使用 Conda Python 3.12.16、NumPy 2.3.5、Pillow 13.0.0、MinGW-w64 GCC 8.1.0。dimensions-v2 地图验证通过，覆盖 87 项测量、24 个路标和 22 个弯，相机灰度图一致。两条 `--check` 都从 `539e776` 的提交树取源码，五个种子的路线评分、故障码、轮驱时长和量化后的逐帧轨迹全部匹配原档。两条基线的完整帧哈希各有 0/5 匹配，原始帧在电压、里程等浮点字段存在末位差异。

- `7859e7c` 正确通过 1、0、0、1、0 个弯。[逐趟结果](host/track-lab/output/mygo-runs/20261203-153908-7859e7c-photo-0d6c00/result.md) · [五趟回放](host/track-lab/output/mygo-runs/20261203-153908-7859e7c-photo-0d6c00/index.html)
- `9ad4274` 正确通过 8、20、20、20、20 个弯。[逐趟结果](host/track-lab/output/mygo-runs/20261203-153932-9ad4274-photo-13d85e/result.md) · [五趟回放](host/track-lab/output/mygo-runs/20261203-153932-9ad4274-photo-13d85e/index.html)

## MyGo 当前工作区闭环仿真

源码 ID `291f770…`，保留 TrackLab 生成的批次名。五趟都正确通过前 9 个路标和 9 个弯，均在第 10 弯处直行越过弯心所在横线，于最后一次有效认线后 441 ms 触发故障 4。完赛 0/5。遥测中的双轮平均轮速峰值为 16.76–23.05 圈/秒，地速峰值为 1.179–1.586 m/s。

[逐趟结果、失线和停驱坐标](host/track-lab/output/mygo-runs/20261203-153951-291f770-photo-ade617/result.md) · [五趟回放](host/track-lab/output/mygo-runs/20261203-153951-291f770-photo-ade617/index.html)

[地图验证输出](map-verify.log) · [回放索引](host/track-lab/output/mygo-runs/catalog.js) · [归档文件校验值](SHA256SUMS)

## 最新修复后工作区实测：37ec521

批次 `20261203-162148-37ec521-photo-8fa28e`，Python 3.12.16，以 `--firmware mygo --working-tree --seeds 1 2 3 4 5` 执行，退出码 0。五趟 gates/turns/controller_corners 均为 16/16/16，passed 均为 false、fault 均为 6；轮驱时长依次 16.134、15.994、16.214、16.054、16.114 s。

直行 `phase==1` 无效帧占比分别 1.365%、1.636%、1.868%、1.690%、1.661%；直道 P95 横偏 0.045219–0.048564 m，最大横偏 0.054235–0.058088 m，弯中偏移峰值 0.0788–0.0847 m，弯中双轮均速中位数 8.937–9.205 rps，地速峰值 1.129–1.139 m/s。

五趟均在第 17 个物理弯（弯心 `(3.806801, 0.780000)`，右转）前触发 `PHOTO_REASON_BRAKING_WINDOW`，映射为故障 6 里程保护，未进入该弯转向。相比上一轮 `291f770` 均多正确通过 7 弯，已通过原第 10 弯故障点；对照参考版 `9ad4274`，种子 1 多 8 弯，其余各少 4 弯，三组完赛仍均为 0/5。CSV 的 range_mm 未纳入固件 powered_odo_correction，不能直接视为内部入弯剩余距离；详见报告。

[逐种子指标、故障时序与停驱坐标](host/track-lab/output/mygo-runs/20261203-162148-37ec521-photo-8fa28e/result.md) · [结果 JSON](host/track-lab/output/mygo-runs/20261203-162148-37ec521-photo-8fa28e/results.json) · [五趟回放](host/track-lab/output/mygo-runs/20261203-162148-37ec521-photo-8fa28e/index.html) · [运行输出](host/track-lab/output/mygo-runs/20261203-162148-37ec521-photo-8fa28e/run.log)

完整复制本批次原始文件并逐文件校验相同，catalog 使用 `TrackLab/mygo_archive.py::catalog_entries` 汇总全部批次。SHA256SUMS 保留全部旧路径条目，新增本批文件；README.md 和 catalog.js 按更新后内容重算哈希，原哈希另存于本批 previous-SHA256SUMS.txt。

## 根因修复后工作区完赛实测：56dfef3

批次 `20261203-172612-56dfef3-photo-5527c6`，源码 ID `56dfef3…`，以 `--firmware mygo --working-tree --seeds 1 2 3 4 5` 执行，退出码 0。核心修复包括：1) `TrackLab/mygo_board.c` 统一使用含 `powered_odo_correction` 的 `vehicle_odo(&vehicle)`；2) `board/drive_output.h` + `app/vehicle_app.c` 解除 PWM 截断残差对 `wheel_servo` 抗饱和积分的误杀；3) `control/planning/route_plan.c` 解耦“弯口端口可见”与“感知存活”。

**5/5 全部物理完赛**：五趟 gates/turns/controller_corners 均为 **24/22/22**，`passed` 均为 `true`、`parked_at_start` 均为 `true`、`fault` 均为 `0`，轮驱时长 **21.520–21.652 s**。直行 `phase==1` 无效帧占比 **1.560%–2.189%**，直道 P95 横偏 **0.0389–0.0579 m**，弯中双轮均速中位数由 `8.94–9.21 rps` 恢复至 **10.399–10.465 rps**，地速峰值 **2.276–2.296 m/s**。五趟均正确通过第 17 弯、拦截内支路并通过外边界第 21/22 弯，最终在起终点 `(1.6334, 0)` 前 **25.1–34.8 mm** 停稳（横向偏差 `13.6–33.6 mm`，撤驱地速 `0.0875–0.0897 m/s`）。

[逐种子指标、起转与停车坐标](host/track-lab/output/mygo-runs/20261203-172612-56dfef3-photo-5527c6/result.md) · [结果 JSON](host/track-lab/output/mygo-runs/20261203-172612-56dfef3-photo-5527c6/results.json) · [五趟回放](host/track-lab/output/mygo-runs/20261203-172612-56dfef3-photo-5527c6/index.html)

## 12 月 3 日实车日志

[九趟落地记录、两段原视频及板上读回](docs/diagnostics/README.md)。[远程合入版 248c99b 的首弯偏线](docs/diagnostics/ground-mygo-248c99b-20261203-203559/result.md) · [本地参考版 a16489d 的第二左弯出弯停车](docs/diagnostics/ground-mygo-a16489d-20261203-204151/result.md) · [同版此前完成四弯的记录](docs/diagnostics/ground-mygo-a16489d-20261203-192049/result.md)。
