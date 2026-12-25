# 历史仿真与实车日志 · 2026-11-30

[分版本回放入口](host/track-lab/mygo-compare.html) · [实车标定与历次试车索引](docs/diagnostics/car-baseline.md) · [全部文件的 SHA-256](SHA256SUMS)

## 仿真回放

共 23 批、80 趟 MyGo 闭环记录。每趟目录单独保存逐帧遥测、回放页面及原有相机图集。下载仓库后，用浏览器打开分版本回放入口，选择批次和趟次，也可以直接打开每趟的 `index.html`。每趟原始帧序列均已核对 SHA-256。较早批次未记录底图哈希，离线播放器按当时使用的照片显示背景。

| 仿真批次 | 趟数 | 固件提交 |
|---|---:|---|
| [20261129-231124-c4a7e76-93cabc](host/track-lab/output/mygo-runs/20261129-231124-c4a7e76-93cabc/) | 5 | c4a7e76 |
| [20261129-232237-c4a7e76-7dd6a1](host/track-lab/output/mygo-runs/20261129-232237-c4a7e76-7dd6a1/) | 5 | c4a7e76 |
| [20261129-232800-c4a7e76-55ms-69485d](host/track-lab/output/mygo-runs/20261129-232800-c4a7e76-55ms-69485d/) | 1 | c4a7e76 |
| [20261130-011437-1cf0d7c-7830d7](host/track-lab/output/mygo-runs/20261130-011437-1cf0d7c-7830d7/) | 5 | 1cf0d7c |
| [20261130-011453-1cf0d7c-3f3b96](host/track-lab/output/mygo-runs/20261130-011453-1cf0d7c-3f3b96/) | 5 | 1cf0d7c |
| [20261130-011554-9904be8-a2a113](host/track-lab/output/mygo-runs/20261130-011554-9904be8-a2a113/) | 3 | 9904be8 |
| [20261130-011609-c0f6ec9-b9e594](host/track-lab/output/mygo-runs/20261130-011609-c0f6ec9-b9e594/) | 3 | c0f6ec9 |
| [20261130-011720-c4a7e76-271e13](host/track-lab/output/mygo-runs/20261130-011720-c4a7e76-271e13/) | 5 | c4a7e76 |
| [20261130-013847-pivot-compare-7c3c38](host/track-lab/output/mygo-runs/20261130-013847-pivot-compare-7c3c38/) | 12 | 转弯对照 |
| [20261130-013847-pivot-repeat-8aacd2](host/track-lab/output/mygo-runs/20261130-013847-pivot-repeat-8aacd2/) | 5 | 转弯对照 |
| [20261130-020652-linearc-1cf0d7c-1fcb54](host/track-lab/output/mygo-runs/20261130-020652-linearc-1cf0d7c-1fcb54/) | 10 | 贴线弯实验 · |
| [20261130-022001-c6ed794-40rps-9481d7](host/track-lab/output/mygo-runs/20261130-022001-c6ed794-40rps-9481d7/) | 10 | c6ed794 |
| [20261130-024530-05d90cc-numbered-1db4c1](host/track-lab/output/mygo-runs/20261130-024530-05d90cc-numbered-1db4c1/) | 1 | 05d90cc |
| [20261130-030442-d481535-numbered-ec1932](host/track-lab/output/mygo-runs/20261130-030442-d481535-numbered-ec1932/) | 1 | d481535 |
| [20261130-030447-d481535-numbered-813100](host/track-lab/output/mygo-runs/20261130-030447-d481535-numbered-813100/) | 1 | d481535 |
| [20261130-030453-d481535-numbered-a1f9a7](host/track-lab/output/mygo-runs/20261130-030453-d481535-numbered-a1f9a7/) | 1 | d481535 |
| [20261130-030459-d481535-numbered-bce60b](host/track-lab/output/mygo-runs/20261130-030459-d481535-numbered-bce60b/) | 1 | d481535 |
| [20261130-030505-d481535-numbered-03ba37](host/track-lab/output/mygo-runs/20261130-030505-d481535-numbered-03ba37/) | 1 | d481535 |
| [20261130-030511-d481535-numbered-912bc0](host/track-lab/output/mygo-runs/20261130-030511-d481535-numbered-912bc0/) | 1 | d481535 |
| [20261130-030517-d481535-numbered-862861](host/track-lab/output/mygo-runs/20261130-030517-d481535-numbered-862861/) | 1 | d481535 |
| [20261130-191438-d481535-numbered-1e645f](host/track-lab/output/mygo-runs/20261130-191438-d481535-numbered-1e645f/) | 1 | d481535 |
| [20261130-203111-d481535-numbered-ea1f44](host/track-lab/output/mygo-runs/20261130-203111-d481535-numbered-ea1f44/) | 1 | d481535 |
| [20261130-211102-d481535-numbered-dfd11a](host/track-lab/output/mygo-runs/20261130-211102-d481535-numbered-dfd11a/) | 1 | d481535 |

更早的综合仿真统计和轨迹见 [track-lab 输出目录](host/track-lab/output/)。PC 视觉算法的历史输出见[连续帧与单帧回放](docs/vision/replay/)和[图像测试结果](host/build/vision-validation/)。

## 实车日志

- [单弯逐趟台账](docs/diagnostics/single-corner-model-20261130/runs.csv)收录 17 趟，共 2,871 条板端采样。每趟保留原始 `motion.bin`、解码 CSV、供电和故障记录。原始数据已按台账哈希核对。
- [早期路线试跑](docs/diagnostics/route-trial/)含 34 个以 `ground-` 命名的落地试验目录，以及分支、台架和视觉回放记录。[实车诊断目录](docs/diagnostics/)另含双轮、编码器、IMU、风扇、相机与烧录验证日志。
- [地面轨迹和模型验证](docs/diagnostics/field-physics-20261130/)保存视频时间对齐、实际位置、预测轨迹及误差。现场录像原片和人工拍摄照片保存在本地。公开归档中可按录像哈希和逐点轨迹核对对应趟次。历史报告中指向本地影像、编译产物或烧录工具的链接供追溯。
- 历史试跑沿用各自采集时的地图和参数。表内每趟的 `telemetry.json` 保留原始字节。设备检测时采集的整机 Windows 清单留在本地，文本日志中的本机用户目录以 `LOCAL_USER` 代替。
