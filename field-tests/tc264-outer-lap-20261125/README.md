# 最新实车调试代码

TC264D、逐飞 MT9V034、IMU660RB、双轮编码器及 IPS114 的文杰杯实车快照，2026-11-25。当前外圈路线从上边向左出发，直过支路，依次通过四个左直角，回到起点停车。板上固件版本为 `outer-lap-8-entry-1`，通过 S3 起步，保留 IPS 监控。本版本整圈实跑仍待验证。

- [实车固件源码](hardware-diagnostics/route)含相机取场、白线及弯口检测、运动控制、轮速闭环与 PC 测试。启动和显示依赖同目录下的 [live-ips](hardware-diagnostics/live-ips) 和 [dual-wheel-sequence](hardware-diagnostics/dual-wheel-sequence)。
- [启动扇区读回](docs/diagnostics/route-trial/outer-lap-8-entry-1/verified.json)记录 16,384 字节。由本目录源码重编得到相同 SHA-256，`d97e36ecccd76a59b7d0a92a6c22dc8b257282b25355b086891f32989492a368`。
- [矩形节点识别回放](docs/diagnostics/route-trial/node-box-replay/result.md)含 PC 原型、18 个车载场、3 张停车图与 165 张地图裁图的对比。矩形算法目前只在 PC 运行；板上已有的近处左臂和多帧判定可在 `vision.h` 与 `control.h` 查看。
- [独立视觉算法](src/core/vision)、[PC 图像回放器](host/vision)和[视觉测试](tests/vision)为前期 PC 开发源码。历史扩展测试使用的外部素材按对应脚本的输入要求提供。

## 运行节点回放

在本快照目录打开 PowerShell。需要 Python 3、NumPy、Pillow 和 PATH 中的 GCC。命令会编译 C 检测器并在 PC 上输出逐场 CSV、汇总 JSON 和对照图。

```powershell
python hardware-diagnostics/route/replay_nodes.py replay-output --fixtures docs/diagnostics/route-trial/node-box-replay/fields.npz
```

## 编译目标固件

Windows 实车开发环境使用 TriCore GNU 工具、主机 GCC、Python、Pillow，以及微软雅黑和 Consolas 字体。将 `TRICORE_TOOLS` 指向含 `cc1.exe`、`tricore-elf-as.exe`、`tricore-elf-ld.exe` 和 `tricore-elf-objcopy.exe`、`tricore-elf-objdump.exe` 的目录，然后运行：

```powershell
python hardware-diagnostics/route/build.py
```

输出位于 `hardware-diagnostics/route/flash`。构建过程在 PC 校验解压后映像，并生成 HEX 与摘要。本车的安装脚本还核对上一版启动扇区和位于 `0xA0240000` 的已知轮驱模块。脚本依赖本机 DAS、AURIX Flasher 以及对应历史版本的校验记录。

## PC 调试接口

可从 [tools/das](tools/das) 的源码构建本项目的 MCD 适配器。以 DAS64 的标准安装目录为例，将编译产物及 `frameio.py` 放入适配脚本使用的临时目录。在自己的环境中将 `WENJIE_DAP_ID` 设置为目标下载器的实际标识，供打开调试会话前核对。

```powershell
$bridge = Join-Path $env:TEMP 'wenjie-tas-host-build'
New-Item -Force -ItemType Directory -Path $bridge | Out-Null
g++ -std=c++17 -shared -O2 tools/das/framebridge.cpp '-IC:/Program Files/DAS64/include' 'C:/Program Files/DAS64/lib/mcdxdas.lib' -o (Join-Path $bridge 'framebridge.dll')
Copy-Item tools/das/frameio.py $bridge
```
