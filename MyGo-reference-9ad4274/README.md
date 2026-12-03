# MyGo 实车参考版 · a16489d

本目录当前发布本地提交 `a16489d94b033721a7d94ac891ebfadcdf6e3dac` 的 MyGo 源码。目录名沿用首次发布时的 `MyGo-reference-9ad4274`，已有工程链接和 TrackLab 的 `--firmware reference` 入口可继续使用。[主项目](../MyGo/) · [旧 9ad4274 快照](https://github.com/YU-S3/Auto-car/tree/0217d55371f59d1d7d48a9d7ea1b910bea5cc4b6/MyGo-reference-9ad4274)

## 车上的表现

本版按红线 1–24 照片路线行驶，使用低镜头的手推测距表、白线轮廓和框内外判路，并用连续画面的远线辅助穿过遮挡。实车配置为 40 圈/秒档、35% 行驶风扇、75% 单轮 PWM 上限及 S3 脱机启动。

12 月 3 日 19:20 的实跑过了四个弯，随后寻找第五个左弯时因欠压停车。20:41 的同一份固件直过岔口和灯泡，执行第二左转，出弯找线行程用尽。两趟的板上固件均已独立读回确认。[四弯记录](../MyGo/simulate/runs/archive-20261203/docs/diagnostics/ground-mygo-a16489d-20261203-192049/result.md) · [第二左弯视频与记录](../MyGo/simulate/runs/archive-20261203/docs/diagnostics/ground-mygo-a16489d-20261203-204151/result.md)

## 工程与复现

- [控制与板级源码](tc264-seekfree/README.md) 和[依赖库](libraries/)对应本地提交，工程目录的 Git 树标识为 `d8347a61cc505215c5757bdaa1b827ad366e19b7`。[路线表](tc264-seekfree/control/route_tables.inc) · [相机距离标定](tc264-seekfree/control/camera_geom.h)
- 从仓库根目录运行 `python TrackLab/run.py --firmware reference --check` 可用本版 C 控制器复测五组既有工况。独立地图依次判过 **2、2、5、2、2 弯**，整圈 0/5。源码发布前复跑已与本地归档的五趟成绩、轨迹及逐帧哈希核对一致。[基线数据](../TrackLab/baselines.json)
- [本车烧录的原始 HEX](../MyGo/simulate/runs/archive-20261203/docs/diagnostics/mygo-contour-junction-20261203/tc264-seekfree.hex) 的 SHA-256 为 `0e342df5b7581c5df3c574c72066a8bf767b4da1d9d6cb31354c352316c2c675`。[板上读回](../MyGo/simulate/runs/archive-20261203/docs/diagnostics/ground-mygo-248c99b-20261203-203559/rollback-a16489d/readback.json)
- 自行重编车上配置时，在单独的仓库副本根目录执行 `git apply --whitespace=nowarn MyGo/simulate/runs/archive-20261203/docs/diagnostics/mygo-contour-junction-20261203/a16489d-board-build.patch`。再用 AURIX Development Studio 1.10.40 导入本目录下的 `tc264-seekfree`，选 TASKING Release。补丁带入当时的工程选项（包括轮驱和 IPS）、CPU1 定时器中断向量、相机缓冲区对齐及所需头文件。[构建补丁](../MyGo/simulate/runs/archive-20261203/docs/diagnostics/mygo-contour-junction-20261203/a16489d-board-build.patch) · [历史构建记录](../MyGo/simulate/runs/archive-20261203/docs/diagnostics/mygo-contour-junction-20261203/build.log)
