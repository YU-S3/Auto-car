# TrackLab · MyGo 实车闭环仿真

当前仿真入口使用 `archive/` 下的 MyGo 与参考版，旧提交仍按原路径读取。这里的回放结果不能用于验证 [TC264 主工程](../firmware/tc264/) 的 R8g 高速控制。

在电脑上编译所选 MyGo 版本的 C 代码，从虚拟上电、S3 起步一直跑到停车。固件读取模拟相机、编码器、陀螺仪和电压，输出左右轮和风扇 PWM。动力模型据此推进下一毫秒的车身位置。地图单独评判车辆实际走过哪些路标、转对几个弯、是否回到起点。

## 蓝底实车校准模型（2026-12-04）

在仓库根目录运行以下命令，可用当前 MyGo 的照片路线比较同五种子的结果。第一条使用蓝底模型、实拍光照和支架扰动，第二条再加入按新模型重算的 35% 风机直道残差。50% 及以上负压使用第一条的残差设置。原模型仍是默认值，历史校验继续用原来的 `--check`。

```sh
python TrackLab/run.py --model TrackLab/models/blue-track-20261204.json --straight-disturbance none
python TrackLab/run.py --model TrackLab/models/blue-track-20261204.json --straight-disturbance matched
```

[四项验收、原始输入和复现步骤](diagnostics/blue-track-20261204/result.md)

## 换一台电脑运行

需要 Git、Python 3.12 和能在终端执行 `gcc --version` 的 GCC。Windows 使用 64 位 MinGW-w64 GCC，Ubuntu 使用系统 GCC。Python 依赖已固定版本。下面的命令在仓库根目录执行。

**Windows PowerShell**

```powershell
git clone --depth 1 https://github.com/YU-S3/Auto-car.git
cd Auto-car
py -3.12 -m venv TrackLab/.venv
.\TrackLab\.venv\Scripts\python.exe -m pip install -r TrackLab/requirements.txt
.\TrackLab\.venv\Scripts\python.exe TrackLab/run.py --firmware mygo --seeds 1
```

**Ubuntu**

```bash
git clone --depth 1 https://github.com/YU-S3/Auto-car.git
cd Auto-car
python3.12 -m venv TrackLab/.venv
TrackLab/.venv/bin/python -m pip install -r TrackLab/requirements.txt
TrackLab/.venv/bin/python TrackLab/run.py --firmware mygo --seeds 1
```

运行结束时终端会打印本批次的 `index.html` 路径，用浏览器打开即可回放。打开 `TrackLab/index.html` 可以从本机生成的所有批次中选两趟同步播放。每次运行都会新建目录，每趟都有独立的遥测、路线事件、轨迹图、相机图集和评分。初次下载、安装完成后可离线运行。

## 当前实车参考版

`python TrackLab/run.py --firmware reference --check` 使用本地实跑版 `a16489d` 的源码和五组已归档的基线。正确通过的弯数依次为 2、2、5、2、2。[参考工程、板用 HEX 与实车结果](../archive/MyGo-reference-9ad4274/README.md)

## 对照之前的十趟

激活上面创建的虚拟环境，或把下列 `python` 替换为前述解释器路径。

```bash
python TrackLab/run.py --firmware mygo --revision 539e776 --check
python TrackLab/run.py --firmware reference --revision 539e776 --check
```

默认使用地面实测尺寸图 `dimensions-v2`、带负压的 40 圈/秒动力模型、红线 1–24 照片路线、35% 风扇的这两版固件、20 ms 相机周期和 15 ms 图龄。五个实车扰动种子依次为 1–5。固件的路线表决定走法，相机识别路口，地图坐标只用于生成画面与赛后评分。

| 固件来源 | 对照版本 | 种子 1–5 实际正确通过的弯数 |
| --- | --- | --- |
| `archive/MyGo/tc264-seekfree` | `7859e7c` | 1、0、0、1、0 |
| `archive/MyGo-reference-9ad4274/tc264-seekfree` | `9ad4274` | 8、20、20、20、20 |

`--check` 核对路标、正确弯数、车内计数、停车原因、完赛结果及行驶时长，还逐帧核对时间与地面轨迹（时间取毫秒，坐标取微米，航向取微弧度），并打印完整遥测哈希匹配数。`--exact` 还要求逐帧遥测哈希相同。表中十趟均为中途停车，复现这里的故障也算通过对照。

本次从干净检出复跑了两套环境。Windows x64（GCC 16.1）十趟完整逐帧哈希与归档相同；Ubuntu x86-64（WSL，GCC 13.3）十趟通过的弯、停车原因、行驶时长及逐帧轨迹都一致。Linux 数学库的浮点末位差异使完整哈希不同，配对时间点的最大车位差小于 10⁻¹⁴ m。宿主机视觉耗时单独记录，未纳入轨迹哈希。[历史日志与回放](../archive/MyGo/simulate/runs/archive-20261203/README.md) · [逐趟核对值](baselines.json)

## 测自己改的固件

```bash
python TrackLab/run.py --firmware mygo --working-tree --seeds 1 2
```

默认运行当前检出的 Git 提交。加上 `--working-tree` 会重新编译本机修改过的固件与路线表。两种方式都记录源码标识、宿主编译器版本、模型和地图哈希。`--revision <提交>` 可测仓库内其他兼容版本；浅克隆需要先取回相应提交。要在新提交上复核本次发布的两版基线，可给上述对照命令加 `--revision 1776bbf`。

其他工况可用 `--fixed` 单跑一次固定条件，或用 `--continuous 40 20` 改相机周期和图龄。`--model <json>` 切换动力参数。历史编号固件可选 `--mode numbered`；当前两套正式对照采用默认的 `photo`。输入参数见 `python TrackLab/run.py --help`。较慢的电脑可用环境变量 `TRACKLAB_RUN_TIMEOUT_S` 调大单趟的主机运行时间，默认 300 秒。

## 模型、地图和实测数据

| 文件或目录 | 用途 |
| --- | --- |
| [动力参数](models/40rps-powered-fan.json)、[车身动力学](body_dynamics.py)、[车辆与相机](plant.py) | 从 PWM 计算轮速、供电压降、偏航、地面行程与滑行，并用车身姿态生成模拟车载画面 |
| [实车输入](field-data)、[工况](field_conditions.py)、[轮驱扰动](field_variation.py)、[光照与惯导](field_sensors.py) | 17 趟单弯日志、供电采样、原始灰度场与视觉时序，用固定种子重放相同工况 |
| [尺寸图与赛道](maps/dimensions-v2/README.md) | 外圈白线中心跨度 4.189 × 1.865 m，包含 87 项尺寸、24 个路标、22 个弯以及相机和轨迹共用的地图 |
| [虚拟板](mygo_board.c)、[固件编译与调度](mygo.py) | 编译应用、控制和视觉 C 源码，通过虚拟板传感器和 PWM 接口闭环运行。参考版使用该固件随附的板端适配器 |
| [原先的动力标定记录](../archive/MyGo/simulate/runs/archive-20261130/docs/diagnostics/field-physics-20261130/result.md)、[高速修正版车位](models/last-visible.csv) | 对照实车与模型在俯拍可见范围内的位置。75% 负压高速出弯仍有偏差，画外可能撞垫的尾段不用于拟合自由滑行 |

通常直接使用已生成的地图。运行 `python TrackLab/maps/dimensions-v2/verify.py` 可核对几何尺寸与模拟相机。若要从随附的 PPTX 和原图重新生成地图，先安装 SciPy，再执行同目录的 `build.py` 和 `verify.py`。

这里验证的是同一套运动与视觉代码在 PC 上的闭环运行。TC264 镜像的交叉编译、Flash 写入及板端实时耗时在固件工程与实车上验证。
