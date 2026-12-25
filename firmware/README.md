# TC264 主工程

在 AURIX Development Studio 1.10.40 中导入本目录下的 [tc264](tc264/)，项目名为 `tc264`，选择 TASKING 1.1r8 的 Release 配置。保留同级 [libraries](libraries/) 供 ADS 链接，导入时不要单独复制工程到其他工作区。许可见 [LICENSE](LICENSE)。

**当前配置启用驱动，按 S3 会发车。** 首次构建后先按台架流程核对版本、轮向、急停和传感器，再进行场地验证。

## 初始基线

源自 [R8g V37](../archive/MyGo-R8g/mygo-r8g-v37-fast-fan90-v5000/)，版本字 `0x52380037`，Mode 4，直道 5.0 m/s、短弯 3.3 m/s、风扇 90%。15.866 s 和 16.066 s 为原工程现场成绩。新工程更改了 ADS 工程名和工作区引用，需独立构建、烧录和验收。

CPU1 负责视觉观测，CPU0 消费邮箱数据，执行路线与运动控制。修改正式路线时同步更新 [MYGO_FINAL_28CORNER_PLAN](tc264/control/route_tables.inc) 和 [步骤表](steps-v37.csv)。基线里程 68,364 mm，含 28 弯、13 次直穿和 1 个停车步。

## 主机验证

从仓库根目录运行 `python -m unittest discover -s tests -p test_firmware.py -v`。测试从 ADS Release 读取 MYGO 宏，编译高速路线、传感器保护和路线导出程序，逐步比对动作、端口掩码、航向、距离及累计里程。未安装 GCC 时编译项会跳过。

另有 [静态帧测试](tc264/host/test_corner_range.c)，需另备现场 40 张图像。日志解码沿用 [decode_v20.py](tc264/host/decode_v20.py)，输入为连续的 48 字节有效记录。
