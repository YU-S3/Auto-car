# TC264D 独立 IPS 监控固件

本车的调试镜像使用 `DEBUG_IPS=1`，依次初始化编码器、AN11 电池电压采样、IMU 和 IPS。车轮与风扇的 GPIO 从低电平开始，程序没有运动控制入口。显示每约 250 毫秒使用同一组采样结果，只向屏幕发送有变化的行。左右每轮分别使用 4,002 和 4,209 计数换算。未接入的风扇测速以及待标定的车速、电机轴速显示为缺测值。

### 构建与写入

两次构建分别使用 `python -B hardware-diagnostics/live-ips/build_flash.py --debug-ips 1` 和 `--debug-ips 0`。首版调试镜像为 15,960 字节，无屏监控镜像为 4,720 字节，修正版大小见下文。无屏构建排除了 IPS 引脚初始化、绘图、字体和 SPI 刷新，仍可独立采集遥测数据。正式比赛固件尚未集成这些模块。

写入前两次读取原启动扇区并核对，保留了[原扇区二进制](original-boot-sector.bin)和[可恢复的原扇区 HEX](restore-original-S0.hex)。首次经 DAP 单独请求擦除被芯片以 `FSR.PROER` 拒绝，随后对照原始备份确认整个启动扇区完好。

终次由英飞凌 AURIX Flasher 3.1.0 完成擦除、编程和校验，HEX 仅含 PF0/S0，地址为 `0xA0000000–0xA0003FFF`。保留本车的启动头和新镜像末端之后原有的字节。写入前 100 次电池采样换算为 7.44–7.73 V。重新连接 DAP 后将全部 16,384 字节与写入镜像逐字节比对，完整 SHA-256 为 `e1f12a09b9a0122bade2e3f7f2284326d9d66e8350487ffe4eb0723bc6c9c358`。上次六段电机测试镜像单独读回一致，烧录后两核暂停，车轮和风扇引脚均为低。[烧录日志](flasher.xml) · [独立读回结果](verified.json)

```powershell
python -B hardware-diagnostics/live-ips/install_monitor.py docs/diagnostics/ips-monitor-flash-20261124
```

安装程序使用本次实测芯片、原扇区和软件包的校验，仅供复核本次操作。烧录命令使用 `-erase on -prog on -ver on -ucb off -start off`。启动时序与外设配置依据 [Infineon TC26x B-Step 用户手册](https://www.infineon.com/assets/row/public/documents/10/44/infineon-tc26x-b-step-usermanual-en.pdf)。[英飞凌对 Flasher 擦除范围的说明](https://community.infineon.com/t5/Knowledge-Base-Articles/AURIX-MCU-Capabilities-of-the-AURIX-Flasher-Software-Tool/ta-p/448038)

### 首次脱机验收与修复

第一次仅用电池开机，操作者看到主板 5V 灯亮、IPS 无可读文字。接回 USB 后热连接读取到 CPU0 正在执行，启动阶段标记为 `0x49505346`，STM 为 50 MHz。在连续 53 帧里，主控已生成两页图像，电压和编码器有效，IMU 状态寄存器始终为零。IMU 的身份仍为 `0x6B`，三个控制寄存器已回到上电默认值 `00 00 04`。具体复位原因未经测量。[首轮采样](first-cold-boot.csv) · [寄存器记录](first-cold-registers.json)

在同一次供电下，逐根切换 IPS 的五根主控信号脚，高低电平回读均与设定相符。重新初始化旧屏显程序后仍然没有文字；延长屏幕复位低电平、放慢写时钟并在每位后将时钟拉低，操作者确认红绿蓝三条色带持续可见。将相同时序用于文字页，并为 IMU 的片选增加稳定时间，在连续一秒没有就绪数据时检查身份和采样配置。修正版先在 RAM 中运行，操作者确认两页可读且数值刷新，连续 71 帧电压、编码器、IMU 均有效，本窗口自动恢复次数为零。[引脚和 IMU 对照](paused-peripherals.json) · [修正版 RAM 采样](revision-2/ram-trial.csv)

修正版带屏负载为 14,376 字节，无屏负载为 4,080 字节。使用 `install_monitor.py docs/diagnostics/ips-monitor-flash-20261124/revision-2 docs/diagnostics/ips-monitor-flash-20261124` 安装，写前核对了板上首版与原启动扇区备份。Flasher 与独立 DAP 读回均通过。完整扇区 SHA-256 为 `ba448e57e4dbcd78c4a7e4a9fbfbccfca43d5e8e9c8b517543a9e773a9a10cc8`。双驱保持关闭，写完时车轮和风扇引脚均为低。[修正版烧录日志](revision-2/flasher.xml) · [修正版读回](revision-2/verified.json)

### 修正版脱机验收通过

操作者关闭学习板、拔下下载器 USB，待主板电源灯熄灭后只用电池开机。USB 保持断开时，现场确认「行走」「惯性」两页自动轮换，惯性页 XYZ 有数值。此次验收覆盖从 Flash 上电启动、实体 IPS 显示和 IMU 数据显示。双驱保持关闭。
