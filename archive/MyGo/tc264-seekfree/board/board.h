/**
 * @file board.h
 * @brief TC264D 板级硬件抽象接口（将 iLLD 与逐飞底层驱动隔离在 board/ 目录内）。
 */
#ifndef MYGO_BOARD_H
#define MYGO_BOARD_H

#include <stdbool.h>
#include <stdint.h>

/* 相机解包输出分辨率（96×120 灰度图） */
enum { BOARD_FRAME_WIDTH = 96, BOARD_FRAME_HEIGHT = 120,
       BOARD_FRAME_BYTES = BOARD_FRAME_WIDTH * BOARD_FRAME_HEIGHT };

/* ==================== IO、编码器、电压与 IMU ==================== */

/* 初始化 STM0 计时基准、S3 按键、GPT120 正交编码器、VADC 电压采集与 QSPI0 IMU */
bool board_io_init(void);

/* 返回上电以来的单调毫秒计数 */
uint32_t board_now_ms(void);

/* 读取 S3 按键状态（低电平有效，按下返回 true） */
bool board_key_pressed(void);

/* 读取电池电压（单位：cV，如 810 表示 8.10 V；采样未就绪返回 0） */
int board_battery_cv(void);

/* 读取自上次调用以来的左右轮编码器增量（前进方向均为正值） */
void board_encoder_delta(int delta[2]);

/* 读取 IMU660RB 三轴加速度 (mg) 与角速度 (cdps)；仅当有新数据就绪时返回 true */
bool board_imu_sample(int accel_mg[3], int gyro_cdps[3]);

/* 调试器可读的上电累计统计，轴序为 X/Y/Z，单位为原始 ADC 计数。 */
typedef struct {
    uint32_t rail_samples;  /* 原始值等于 -32768 或 32767 的次数，饱和于 UINT32_MAX。 */
    uint16_t peak_abs;      /* 已接收样本的绝对值峰值，最高 32768。 */
} BoardImuRawAxisStats;

typedef struct {
    BoardImuRawAxisStats accel[3];
    BoardImuRawAxisStats gyro[3];
} BoardImuRawStats;

/* CPU0 在每次成功采样时更新，调试器可在停驱后读取。 */
extern volatile BoardImuRawStats board_imu_raw_stats;

/* ==================== 相机采集 ==================== */

/* TC264 目标构建 (__TASKING__) 默认开启连续环形 DMA 采图（可用 -DMYGO_CAMERA_CONTINUOUS=0 切回批采）；
 * 主机侧默认 0 以兼容历史外部 Track Lab 虚拟板接口，主机回归测试通过 -DMYGO_CAMERA_CONTINUOUS=1 显式验证。 */
#ifndef MYGO_CAMERA_CONTINUOUS
#ifdef __TASKING__
#define MYGO_CAMERA_CONTINUOUS 1
#else
#define MYGO_CAMERA_CONTINUOUS 0
#endif
#endif

typedef struct {
    uint32_t sequence;
    uint32_t start_ms;
    uint32_t end_ms;
} BoardCameraField;

/* 通过软件 SCCB 校验并配置裸 MT9V034 为含行消隐模式，并配置 ERU/DMA4/5 链路 */
bool board_camera_init(void);

/* 场边界为 STM 毫秒时钟下观察到的 FRAME_VALID 上升沿。
 * 按采集顺序输出：单场用 fields[0]，成对时 fields[1] 对应较新场。 */
bool board_camera_take_fields(uint8_t frame[BOARD_FRAME_BYTES],
                              uint8_t next_frame[BOARD_FRAME_BYTES], bool *has_next,
                              BoardCameraField fields[2]);

/* 旧接口返回最后一个输出场的序号与结束时刻。 */
bool board_camera_take(uint8_t frame[BOARD_FRAME_BYTES],
                       uint8_t next_frame[BOARD_FRAME_BYTES], bool *has_next,
                       uint32_t *sequence, uint32_t *completed_ms);

/* ==================== 电机/风机驱动与 STM0 超时保护 ==================== */

/* CPU0 启动专用，在双核同步前将轮驱和风机控制脚配置为 GPIO 低电平，仅访问 GPIO。 */
void board_drive_safe_pins_init(void);

/* 初始化 GTM TOM0 PWM，校验隔离在引脚内侧的 TOM 波形并自检 STM0 CMP1 中断。 */
bool board_drive_init(void);

/* 关闭左右轮与风机输出并解除 STM0 CMP1 驱动超时保护。 */
void board_drive_cut(void);

/* 仅关闭左右轮 PWM 输出并拉低控制脚（保留风机运行） */
void board_wheels_off(void);

/* 下发左右轮与负压风机占空比（单位：‰，0..1000）并刷新 110 ms 超时保护。 */
bool board_drive_apply(int left_permille, int right_permille, int fan_permille);

/* 验证风机 TOM 比较值、引脚复用及 P21.2 电气高低电平翻转是否正常 */
bool board_fan_signal_ok(void);

/* 在控制节拍间隙由主循环调用，采样并刷新负压风机脉冲监测窗口 */
void board_fan_service(void);

/* 查询 STM0 CMP1 驱动超时是否已锁存。 */
bool board_drive_expired(void);

/* 超时切断由 STM0 CMP1 中断触发，依赖 CPU0 执行此处理函数。 */
void board_drive_guard_isr(void);

/* ==================== IPS 调试显示 ==================== */

/* 两页脱机调试监控快照（对应“行走／惯性”两页，严禁在 2/5 ms 闭环期间调用） */
typedef struct {
    const char *status;
    unsigned fault;
    int phase;
    int corners;
    int left_mrps;
    int right_mrps;
    int left_duty;
    int right_duty;
    int fan_duty;
    int battery_cv;
    int heading_mdeg;
    int yaw_cdps;
    int gyro_bias_cdps;
    int accel_z_mg;
    uint32_t frames;
    uint32_t max_gap_ms;
    uint32_t missed_slots;
    bool imu_ready;
} BoardDisplayTelemetry;

/* 初始化 IPS114 屏幕（仅在 MYGO_ENABLE_IPS=1 时生效，跳过 P15.4 背光操作） */
void board_display_init(void);

/* 在驱动关闭或待机状态下显示状态文本与故障码 */
void board_display_status(const char *status, unsigned fault);

/* 显示“行走”(page=0) 或“惯性”(page=1) 调试监控页（无风扇测速线，仅显示占空比） */
void board_display_monitor(const BoardDisplayTelemetry *telemetry, uint8_t page);

#endif
