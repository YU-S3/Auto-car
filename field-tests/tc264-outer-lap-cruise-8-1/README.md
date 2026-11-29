# 最新实车调试代码

`outer-lap-cruise-8-1` 是 2026-11-27 实车在第三弯灯泡前停驱时使用的 TC264 固件。外圈从上边起点向左出发，S3 启动，巡航基准 8 圈/秒，保留 IPS 遥测。负压风扇运行设定 35%，轮驱 PWM 上限 75%。

## 版本依据

| 落地试跑 | 停车帧 | 第三弯已转角度 | 右减左原始增量 | 停车电压 |
| --- | ---: | ---: | ---: | ---: |
| [第 2 趟](evidence/run2-identity.json) | 241 | 91.878° | 13,329 | 8.28 V |
| [第 3 趟](evidence/run3-identity.json) | 457 | 92.576° | 13,531 | 8.02 V |

两趟均已确认前两个弯。第三弯未完成出弯白线确认，轮计数差超过 13,300，进入故障 6（DISTANCE）。此版本保留该现象，供复现及比较。

## 源码与验证

- [实车固件源码和 PC 测试](hardware-diagnostics/route)包含视觉、弯道状态机、轮速控制、相机采集与构建入口。启动和 IPS 代码位于同级的 [live-ips](hardware-diagnostics/live-ips) 和 [dual-wheel-sequence](hardware-diagnostics/dual-wheel-sequence)。
- [归档镜像](images)含此次使用的启动区、视觉控制区 Intel HEX 和构建清单。启动程序为 15,860 字节，安装时保留本车原扇区尾部。完整启动扇区读回为 16,384 字节。视觉控制区读回为 13,440 字节。[启动区读回](evidence/boot-readback.json) · [控制区读回摘要](evidence/module-readback.json)
- 发布前从本目录源码离线重编，两个区域的有效载荷逐字节匹配归档 HEX，两趟停车记录的固件哈希均匹配读回。本机已执行并通过 `test_motion.c`。后续的灯泡出弯修正归档为另一个版本 `outer-lap-lamp-exit-1`。

在本目录使用 Windows、Python 3、Pillow、主机 GCC 以及微软雅黑和 Consolas 字体构建。环境变量 `TRICORE_TOOLS` 指向含 `cc1.exe` 和 `tricore-elf-{as,ld,objcopy,objdump}.exe` 的 TriCore 工具目录。命令在 PC 上生成 `hardware-diagnostics/route/flash/` 下的文件。

```powershell
python hardware-diagnostics/route/build.py
```

归档内的历史采集、安装和回放助手沿用当时的实车环境，部分依赖项目外的调试工具或原始采样。离线构建及上述轮驱测试可独立于这些助手运行。
