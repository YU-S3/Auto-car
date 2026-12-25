# 文杰杯视觉智能车 · TC264

主工程为 [firmware/tc264](firmware/tc264/)，基于 [R8g V37 实车版](archive/MyGo-R8g/) 建立。后续开发只修改主工程，历史工程保留原版，供复现和回退。

## 从哪里开始

| 任务 | 入口 |
| --- | --- |
| 导入 ADS、构建与主机测试 | [主工程说明](firmware/README.md) |
| 双核调度与观测交换 | [vehicle_app.c](firmware/tc264/app/vehicle_app.c) · [ipc_mailbox.h](firmware/tc264/app/ipc_mailbox.h) |
| 视觉识别与运动控制 | [control](firmware/tc264/control/) · [board](firmware/tc264/board/) |
| 正式赛道 42 步路线 | [固件表](firmware/tc264/control/route_tables.inc) · [里程对照](firmware/steps-v37.csv) |
| 历史版本、标定和回退 | [归档索引](archive/README.md) · [早期实车记录](field-tests/) |
| 历史照片路线仿真 | [TrackLab](TrackLab/README.md)，当前适配归档 MyGo 和参考版 |

## 验证与协作

从仓库根目录运行 `python -m unittest discover -s tests -v`。完整主机回归需要 Python 3、GCC 和含历史基线的 Git 仓库。单独验证主工程可使用 `python -m unittest discover -s tests -p test_firmware.py -v`。

视觉侧维护图像处理与路口特征，控制侧维护速度、姿态、转弯和停车。修改双核消息、端口掩码、里程或航向单位时同步核对双方接口。新的实跑记录请注明提交、工程配置、路线表、计时方式和故障码。

本地 `lineprogram/` 为独立规划实验区，仍由 Git 忽略，克隆仓库无需该目录即可使用固件。地图几何距离和板端标定里程分别管理。
