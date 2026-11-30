# PC 端视觉循线回放

用 Windows 上的 C11 程序读取单张灰度图，测量赛道引导线两侧边界并输出近、中、远三个中心。打开[公开赛道逐帧结果](replay/public/index.html)可从原照片裁切位置查看二值图、中心线和数值。[本车原始帧结果](replay/real-export/index.html)和[已知几何的右弯](replay/synthetic-curve/index.html)也已保存。

## 直接运行

在 `D:\文杰杯` 的 PowerShell 中执行。第一条使用本机 MinGW-w64 GCC 16.1.0 重新构建程序，已编译时可从第二条开始。

```powershell
.\host\vision\build.ps1
.\host\build\vision-replay.exe .\docs\vision\replay\public\photo-oblique\input.png .\host\build\my-replay --method all --fixed 124 --frame-id 1
Start-Process .\host\build\my-replay\index.html
```

把输入路径替换成自己的灰度 PNG 即可。默认对比三种方案，也可用 `--method local` 单测局部阈值。可选 `--polarity auto|bright|dark`。固定阈值直接作用于原始灰度，本车已导出帧的有效值为 0–31，默认切分值为 15；本次公开 8 位图片对比统一用 124。局部阈值和 Otsu 根据本帧计算。

输出中的 `gray.png` 保存输入亮度，`contrast.png` 仅作拉伸预览。每种方法分别生成二值图和叠加图。绿色为选中线条的边界，青色为中心，白色十字为近中目标，黄色十字为前瞻目标，橙色为检测到的横向出口。在 `result.json` 可查逐扫描行左右边界和纯算法耗时。

## 用哪些图测过

| 数据 | 输入与标注 | 实测情况 |
|---|---|---|
| 本车 MT9V034 | 同一次室内采集的 3 个 188×120 帧；首帧与 COM8 原始载荷逐像素相同 | 三种方案均报告 `no_near_anchor`。首帧固定、Otsu、局部阈值的前景占比分别为 3.3%、16.6%、6.9%。 |
| 疯狂电路校赛实拍 | 一张外部视角蓝底白线照片制成 11 个输入，包含矩形裁切、四点透视、转向观察角度、降亮模糊和 5 位量化 | 6 个有中心标注的直段或其变体，局部法全部命中，三点最大偏差 1.02 px。实拍侧分支和直角弯均报告 `side_exit`，多根竞争线报告 `ambiguous`。 |
| 公开图纸 | 科目一、科目二和带尺寸的分赛区预赛、决赛图各取局部，共 6 个输入 | 白线和深色线均有命中；决赛图裁片旁的尺寸线也形成连续条带，局部法返回 `ambiguous`，计为漏检。元件断口只记录识别现象。 |
| 其他车辆的实际相机帧 | 3 个原生 188×120 的 TC264 公开灰度帧，另有 3 个 ESP32-CAM 实拍裁片 | 局部法在两张暗线弯道上分别得到 −21.0°、+19.1°，三点最大偏差均小于 0.4 px；交叉线触发 `side_exit`。另外 3 个外车原帧没有疯狂电路引导线真值，只作回放。 |
| 已知几何与异常输入 | 15 个合成输入、2 个在本车实拍背景中添加亮线的输入 | 校验直道、左右弯、短缺口、长断线、全黑、全白、低对比、噪声、渐变、多线竞争和亮物干扰。亮线接上原背景中的横向亮物时，固定和局部法报告侧出口；Otsu 在该例仍输出前向中心。 |

原照蓝底白线的极性经过取样。4 个未做亮度扰动的带标注裁片，在近、中、远位置，线中心的灰度中位数比两侧蓝布高约 100–114 级（8 位）。本车的室内图像没有可确认的蓝底白线。外部照片及其增强视图共享同一场地，透视变换只模拟观察方向，本车镜头的畸变和曝光仍需实拍验证。原图、作者、地址和 SHA-256 均已保存。[校赛原照](https://www.eet-china.com/mp/a494534.html) · [赛道制作图](https://www.eepw.com.cn/article/202608/482736.htm) · [分赛区图纸](https://www.eet-china.com/mp/a514389.html) · [公开 TC264 灰度帧](https://github.com/Start66613/tc264-smartcar-2026/tree/385ee662ce5a99549a3ab3faf323c11f4e521eed/data) · [pdDuduzin 的 ESP32-CAM 数据集，CC BY 4.0](https://huggingface.co/datasets/pdDuduzin/ESP32-CAM_Autonomous_Line-Following_Car_Dataset)

## 在公开输入上比较阈值

23 个输入中，11 个有独立中心标注，7 个按“应暂缓给出前向参考”计分，另有 5 个只记录输出。对正样本，近中远三点的最大横向误差 ≤4 px 计为命中。指标按裁片计数，含同一原照的变体。表中耗时为这台 Windows 电脑一次回放中 23 帧的中位数，计时区间仅覆盖 C 算法。

| 方法 | 有标注路径命中 | 漏检 | 命中帧的最大三点误差 | 应暂缓的场景给出错误路径 | 单帧耗时中位数 |
|---|---:|---:|---:|---:|---:|
| 固定阈值 | 4/11 | 7 | 1.90 px | 0/7 | 约 0.18 ms |
| Otsu | 9/11 | 2 | 1.79 px | 0/7 | 约 0.16 ms |
| 局部阈值 | 10/11 | 1 | 2.14 px | 0/7 | 约 0.25 ms |

此次样本中，局部阈值在降亮实拍和暗线右弯上仍能给出中心。公开样本参与了侧出口规则调试，这些数字描述当前回放集。比赛场地上的稳定性和 TC264 帧耗时尚未测量。[公开逐项记录](replay/public/scores.csv) · [裁切四角、变换矩阵、中心标注和亮度对比](replay/public/geometry.json) · [本车与受控样本记录](replay/validation.csv)

## 算法输出与接入

输入图像左上为原点，向右、向下为正。程序先平滑并二值化，在图像自下而上的最多 36 条扫描线上提取有两侧对比的候选条带，按位置、宽度和相邻行连续性选出一条路径。短缺口允许插值；长断线、近处缺乏起点、多线竞争分别返回异常。若选中的线接上明显的横向出口，则报告位置和可见侧，留给上层决定路线。[C 接口](../../src/core/vision/line.h) · [算法实现](../../src/core/vision/line.c)

| 字段 | 含义 |
|---|---|
| `image_valid`、`path_valid`、`status` | 图像对比度是否可用、能否输出单一路径、具体状态。消费控制参考前检查 `path_valid`。 |
| `near`、`mid`、`far` | 距图像上边分别约 86%、61%、37% 处的中心坐标，单位 px。 |
| `lateral_px`、`lookahead_px` | 近、远中心相对图像水平中心的偏差，右偏为正。 |
| `heading_deg`、`curvature_per_px` | 近端指向前瞻点的图像角度和三点有符号曲率，右向为正。车辆转角、地面曲率换算需要相机标定。 |
| `confidence`、`side_exit` | 前者是 0–1 的候选质量分，综合覆盖、连续性和对比度；后者在检测到横向出口时给出坐标与可见侧。 |
| `frame_id`、`timestamp_ms`、`timestamp_source` | 帧编号可用 `--frame-id` 指定。已知采集时间可传 `--timestamp-ms`（Unix 毫秒）。未提供时记录 PC 回放时间。本车原始流仅有采集会话开始时间。 |

无有效路径时，中心、偏差、方向和曲率在 C 结构中为 `NAN`，在 JSON 中为 `null`。`line_process` 使用调用者的灰度缓冲区、行步长和输出掩膜，支持带行填充的相机数据。核心只计算视觉量，PC 的图像读写、可视化和计时都在独立程序中。

## 复现

依赖本机 Windows、MinGW-w64 GCC、Python、NumPy 和 Pillow。公开原件已保存在工作目录，重跑回放可离线完成。本机已运行以下两个测试入口；第一个也直接用 C 验证 32×32、188×120、752×480、带行填充及无效参数。

```powershell
& 'D:\Download\anaconda\python.exe' -B .\tests\vision\validate.py
& 'D:\Download\anaconda\python.exe' -B .\tests\vision\public_replay.py
```

[公开原图清单](public-samples/sources.json) · [裁片和参考线定义](public-samples/views.json) · [本车采集帧出处](camera-samples/source.json)
