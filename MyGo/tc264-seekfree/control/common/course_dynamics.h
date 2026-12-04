/**
 * @file course_dynamics.h
 * @brief 照片路线（route_plan）车辆动力学标定常量与运行期全局速度缩放配置。
 *
 * 参数来源：2026-11-30 实车 1.70 m 手推标定、顶拍轨迹拟合及单弯台账模型（ground-model.json）。
 * 更换轮胎、电池或场地后，统一在本文件调整动力学参数并同步记录到 docs/calibration.md。
 */
#ifndef MYGO_COURSE_DYNAMICS_H
#define MYGO_COURSE_DYNAMICS_H

/* Opt in only for the surveyed dimensions-v2 track and calibrated high-speed build. */
#ifndef MYGO_ENABLE_SURVEY_SPRINT
#define MYGO_ENABLE_SURVEY_SPRINT 0
#endif

/* ==================== 运行期安全速度缩放开关 ==================== */
/* 全局速度缩放倍率（千分比，200..1000）：
 *   - 1000 = 100% 原速执行（默认值，对应 40 圈/秒规划表）；
 *   - 实车首次试跑可传 -DMYGO_SPEED_SCALE_PERMILLE=400 / 600 / 800 逐级阶梯提速。 */
#ifndef MYGO_SPEED_SCALE_PERMILLE
#define MYGO_SPEED_SCALE_PERMILLE 1000
#endif

_Static_assert(MYGO_SPEED_SCALE_PERMILLE >= 200 && MYGO_SPEED_SCALE_PERMILLE <= 1000,
               "MYGO_SPEED_SCALE_PERMILLE must be in 200..1000");

/* ==================== 视觉纵向重定位、动态负压 (DRS) 与偏航 ESO 开关 ==================== */
/* 视觉弯角纵向重定位限幅与门限 (mm)：防止实车打滑/起步偏移累积导致 DISTANCE 停机 */
#define COURSE_RELOC_GATE_MM          120.f
#define COURSE_RELOC_MAX_MM           30.f

/* 阶段 4.1：长直道动态负压 (DRS) 开关（默认 0 保持恒定负压；置 1 在长直道适度降风阻） */
#ifndef MYGO_ENABLE_DRS
#define MYGO_ENABLE_DRS 0
#endif
#define FAN_DRS_PERMILLE              240
#define COURSE_DRS_LEAD_MM            450
#define COURSE_DRS_EXIT_MM            200

/* 阶段 4.2：偏航通道轻量线性扩张状态观测器 (LESO) 开关（默认 0；置 1 在线补偿摩擦/热衰减扰动） */
#ifndef MYGO_ENABLE_YAW_ESO
#define MYGO_ENABLE_YAW_ESO 0
#endif
#define COURSE_YAW_ESO_BW             28.f
#define COURSE_YAW_ESO_CLAMP          4.0f

/* ==================== 车体几何与实测滚动响应标定 ==================== */
#define COURSE_WHEEL_DIAMETER_M       0.023f
#define COURSE_HALF_TRACK_M           0.071f
#define COURSE_LEFT_M_PER_COUNT       0.0000186383f
#define COURSE_RIGHT_M_PER_COUNT      0.0000186040f
#define COURSE_ROLLING_TRAVEL_SCALE   1.0540771f

/* 一阶速度滞后时间常数 tau(v) 模型 (s) */
#define COURSE_VEL_TAU_BASE_S         0.005f
#define COURSE_VEL_TAU_SPAN_S         0.06443f
#define COURSE_VEL_TAU_UNPOWERED_S    0.015f

/* ==================== 前馈分配器与非对称动力补偿常量 ==================== */
/* 均速前馈增益与等效电机时间常数 */
#define COURSE_MEAN_GAIN_PIVOT        134.f
#define COURSE_MEAN_GAIN_STRAIGHT     124.f
#define COURSE_MOTOR_TAU_PIVOT_S      0.050f
#define COURSE_MOTOR_TAU_STRAIGHT_S   0.100f
#define COURSE_PIVOT_FEED_OFFSET      0.023f

/* 电压补偿基准与占空比包络限幅（cV 与归一化占空比 0..1） */
#define COURSE_NOMINAL_VOLTAGE_CV     830.f
#define COURSE_MIN_VOLTAGE_COMP_CV    720.f
#define COURSE_MAX_MEAN_DUTY          0.70f
#define COURSE_MAX_WHEEL_DUTY         0.75f

/* 偏航力矩通道随车速插值标定（blend = clamp((mean_rps - 8) / 32, 0, 1)） */
#define COURSE_YAW_GAIN_PIVOT_BASE    79.45f
#define COURSE_YAW_GAIN_PIVOT_SLOPE   1.72f
#define COURSE_YAW_GAIN_STRAIGHT      1.f
#define COURSE_YAW_TAU_PIVOT_BASE_S   0.0625f
#define COURSE_YAW_TAU_PIVOT_SLOPE_S  0.1691f
#define COURSE_YAW_TAU_STRAIGHT_S     0.012f
#define COURSE_OFFSET_PIVOT           0.16753f
#define COURSE_OFFSET_STRAIGHT        (-0.19390f)
#define COURSE_STRAIGHT_DIFF_SPAN     0.115f

/* ==================== 弯尾预测收角与出弯走廊接管标定 ==================== */
/* 累计航向与陀螺仪采样在调用前均统一换算为弧度 (rad) 与弧度/秒 (rad/s) */
#define COURSE_EXIT_PREDICTION_S      0.050f
#define COURSE_EXIT_YAW_KP            8.f
#define COURSE_TURN_MIX_S             0.080f
#define COURSE_EXIT_SEARCH_MM         300.f
#define COURSE_EXIT_FRAME_MS          120u
#define COURSE_EXIT_HEADING_RAD        0.140f
#define COURSE_EXIT_YAW_RAD_S          1.047f
#define COURSE_EXIT_EARLY_ACCEL_MPS2   1.50f
#define COURSE_EXIT_ACCEL_MPS2         4.f
#define COURSE_LINK_BRAKE_MPS2         6.f

/* ==================== 照片路线视觉标定与视距门限 ==================== */
/* 与相机安装高度及地面投影表配合使用的弯口前瞻、强确认行及最小观测限速常量 */
#if MYGO_ENABLE_SURVEY_SPRINT
#define PHOTO_PREVIEW_ROW               3    /* calibrated ground range: approximately 514 mm */
#else
#define PHOTO_PREVIEW_ROW              16    /* calibrated ground range: approximately 376 mm */
#endif
#define PHOTO_CONFIRM_ROW              24    /* 拐角强确认最小行号（y=24 对应地面约 311 mm） */
#define PHOTO_RANGE_ERROR_MM           25    /* 地面投影测距单边保守误差裕量 (mm) */
#define PHOTO_CONFIRM_BAND_MM          150   /* 连续两帧确认弯口所需的物理确认带宽 (mm) */
#define PHOTO_FALLBACK_MM_S            280   /* 无有效视觉流时退化为纯盲走兜底限速 (mm/s) */

#endif
