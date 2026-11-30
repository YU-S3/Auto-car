# 双轮六段台架测试准备记录

2026-11-23，充电后重新连接。当前进度为离线构建与检查完成，待取得 AURIX Flasher 并核验目标扇区。实车六段运行及写入后的读回校验均待执行。

| 项目 | 证据 |
| --- | --- |
| DAP 热连接 | `baseline.log` 记录芯片标识 `0x05476852`，两核状态均为运行 |
| 供电与起始状态 | `p21-samples.csv` 对应 4.01 秒、160 组采样。AN11 换算电压为 8.466–8.767 V。风扇和四根电机控制引脚的锁存值与输入读回值均为低 |
| 独立固件 | `hardware-diagnostics/dual-wheel-sequence/wheel.hex`。映像共 12,752 字节，范围 `0xA0240000–0xA02431CF`，载荷 SHA-256 为 `0aa3cd275f68de32562e0a707ef4a652f0d87313ae1af6060f1192a51b03081b` |
| 目标区 | TC26x 的 PF1 最后一个逻辑扇区 S24。是否空闲须在编程前对实物核验。HEX 只含扩展地址、数据与文件结束记录，复位入口不在其覆盖范围 |
| 离线验证 | 同一份控制代码通过 8 种方向脚分配与极性组合的主机仿真。覆盖六段 5 秒的次序、五次 2 秒停顿、中文屏显、陈旧启动命令、时间计数回绕，以及方向相反、堵转、心跳中断、电压越界和主动取消等退出路径。仿真使用理想化外设 |

在 `D:\文杰杯\hardware-diagnostics\dual-wheel-sequence` 构建并验证的命令如下。

```powershell
& 'D:\Download\anaconda\python.exe' .\build.py
$obj = Join-Path $env:TEMP 'wenjie-tas-host-build\gpt-compiler\tricore-elf-objdump.exe'
& $obj -fh wheel.elf
$test = Join-Path $env:TEMP 'wenjie-wheel-host-test.exe'
gcc -O2 -Wall -Wextra -o $test test_host.c
& $test
```

构建输出 `hex_records_verified: true`。ELF 只有一个可加载节，其起点为 `0xA0240000`，长度为 `0x31D0`。主机仿真两组检查均输出 `PASS`。

正式台架测试采用左前、左后、右前、右后、双轮前、双轮后的次序。点动验证过的 1 kHz、8% 占空比作为起点。实车方向引脚、前进极性和持续转动能力仍需在启动测试时验证。若实际方向错误或编码器没有足够响应，程序会提前归零并显示「测试中止」。

模块须在用户通知启动后，经 DAP 准备 GPT12 编码器、100 MHz STM、独立栈、原程序上下文和控制区后手动进入。控制区从 `0x70103D00` 开始，字段见 `wheel.c` 的 `struct control`。入口清除旧命令，主机看到新 challenge 后才能选择单轮校向或六段运行并维持心跳。烧录和读回校验阶段不进入此入口。

## 后续实车写入结果

烧录现已完成，实车六段未启动。[查看烧录与校验日志](../dual-six-flash-20261123-225943/run.log) · [查看独立读回结果](../dual-six-flash-20261123-225943/readback.json)
