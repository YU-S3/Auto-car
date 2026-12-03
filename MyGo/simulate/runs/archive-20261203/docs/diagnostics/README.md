# 2026-12-03 实车记录

九趟按下载器读取时间排列。每趟保留原始缓冲区、解码后的 CSV、停车画面以及当时的分析。视频栏的时间为手机片内时间，板上日志以 S3 启动为零点。

| 读取时间 | 固件 | 实跑记录 | 手机录像 |
|---|---|---|---|
| 15:52 | `9ad4274` | [MyGo 9ad4274 红线 1–24 脱机首跑](ground-mygo-9ad4274-20261203-155242/result.md) | — |
| 16:18 | `f90e8f3` | [首弯出弯停车与降低镜头后的手推标定](ground-mygo-f90e8f3-20261203-161813/result.md) | — |
| 16:52 | `f7577ea` | [首弯后二极管处停车](ground-mygo-f7577ea-20261203-165240/result.md) | — |
| 17:34 | `3254a5c` | [第二弯候选被取消后直行出界](ground-mygo-3254a5c-20261203-173427/result.md) | — |
| 17:42 | `3254a5c` | [遮住墙上图案后，第二弯漏转](ground-mygo-3254a5c-20261203-174231/result.md) | — |
| 19:20 | `a16489d` | [第四次转向完成后，板端欠压停驱](ground-mygo-a16489d-20261203-192049/result.md) | — |
| 19:38 | `a16489d` | [第四个右弯已起转，出弯接线超程停车](ground-mygo-a16489d-20261203-193819/result.md) | — |
| 20:35 | `248c99b` | [248c99b 实跑失线停车，已恢复 a16489d](ground-mygo-248c99b-20261203-203559/result.md) | [原片](ground-mygo-248c99b-20261203-203559/14ab005f705654025ce4bec9780f53a9.mp4) · [关键帧](ground-mygo-248c99b-20261203-203559/video-keyframes.jpg) |
| 20:41 | `a16489d` | [a16489d 实车只读核对与第二左弯出弯停车](ground-mygo-a16489d-20261203-204151/result.md) | [原片](ground-mygo-a16489d-20261203-204151/152d2600067784beb5c4ee6731b0e0f1.mp4) · [关键帧](ground-mygo-a16489d-20261203-204151/video-keyframes.jpg) |

[降低镜头后的手推标定](ground-mygo-f90e8f3-20261203-161813/camera-push/axle-distance.csv) · [S1 关闭、35% 风扇单独运行 10 秒的实测记录](fan-only-a16489d-20261203-35pct/pulse.json) · [车主标注的四弯路线图](ground-mygo-a16489d-20261203-192049/field-route-feedback.png)

### 烧录与待命

按版本保留板上读回、供电和待命采样。

- [mygo-0217d55-low-camera-20261203](mygo-0217d55-low-camera-20261203/readback.json)

- [mygo-contour-junction-20261203](mygo-contour-junction-20261203/readback.json)

- [mygo-far-tee-20261203](mygo-far-tee-20261203/final/readback.json)

- [mygo-low-camera-wide-search-20261203](mygo-low-camera-wide-search-20261203/readback.json)

- [mygo-reference-9ad4274-install-20261203](mygo-reference-9ad4274-install-20261203/readback.json)

- [mygo-reference-exit-handoff-20261203](mygo-reference-exit-handoff-20261203/readback.json)

[20:36 恢复 a16489d 后的独立读回](ground-mygo-248c99b-20261203-203559/rollback-a16489d/readback.json) · [实车确认过的 a16489d 原始 HEX](mygo-contour-junction-20261203/tc264-seekfree.hex)
