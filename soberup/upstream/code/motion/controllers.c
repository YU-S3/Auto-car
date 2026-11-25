#include "tool.h"
#include "motor.h"
#include "motion_api.h"
extern float GZ;
float dt = 0.006f;
float steering_pd_control(SteeringPID *pid, float setpoint, float actual)
{
    // 计算当前误差
    float current_error = setpoint - actual;
    float gyro_z = -GZ;  // NED坐标系取反, GZ已在Mahony中低通滤波

    // 1. 计算原始微分项 (变化率)
    float raw_derivative = (current_error - pid->last_error) / dt;

    // 2. 低通滤波平滑微分噪声，防止微分项突变抖动
    // 专为 5ms 降频设计的低通系数，防止车头/车身抖动导致的猛打角
    static float filtered_derivative = 0.0f;
    // 0.3偏响应，0.7偏平滑；增大滤波系数则响应更慢，减小(如0.15)则更灵敏
    filtered_derivative = 0.6f * raw_derivative + 0.4f * filtered_derivative;

    // 更新历史误差
    pid->last_error = current_error;
    pid->error = current_error;

    // 3. PD输出计算 (注意这里使用滤波后的 filtered_derivative)
    float output = pid->Kp * current_error + pid->Kd * filtered_derivative + pid->GKD * gyro_z;

    return output;
}

/**************************************************************
 * 函数: 位置式PID计算（用于速度控制）
 * 参数: pid           - 位置式PID控制器结构体指针
 *       current_speed - 当前实际速度（编码器读数）
 *       feedforward   - 本轮速度前馈PWM
 *       output_min/max- 电机最终PWM上下限
 * 返回: 不含前馈的PID修正量
 * 说明:
 *   1. 按本轮目标速度动态计算 E_full/E_off，并线性改变积分速度；
 *   2. 大误差时停止新增积分：同向积分保持，反向积分缓慢泄放；
 *   3. 直接限制积分能够贡献的PWM，避免Ki改变后积分权限失控；
 *   4. 根据“前馈 + PID”的最终候选输出进行条件积分，防止执行器饱和。
 *
 * 原实现备忘: 固定阈值500以内直接累加误差，累加值限幅±2000；
 *              阈值外立即清零积分，且积分计算时不知道最终PWM是否饱和。
 **************************************************************/
int PosPID_Calculate(PosPID *pid,
                     int current_speed,
                     float feedforward,
                     float output_min,
                     float output_max)
{
    if (pid == NULL) return 0;

    int error = pid->target - current_speed;
    float p_term = pid->Kp * error;
    float d_term = pid->Kd * (error - pid->last_error);
    float i_term = 0.0f;

    if (pid->Ki > 0.0f && abs(pid->target) >= PID_LOW_SPEED_THRESHOLD) {
        float abs_target = (float)abs(pid->target);
        float abs_error = (float)abs(error);
        float e_full = constrain(abs_target * PID_E_FULL_RATIO,
                                 PID_E_FULL_MIN,
                                 PID_E_FULL_MAX);
        float e_off = constrain(abs_target * PID_E_OFF_RATIO,
                                PID_E_OFF_MIN,
                                PID_E_OFF_MAX);
        float integral_scale;
        float current_i_term;
        float candidate_i_term;
        float candidate_output;
        uint8_t accept_candidate = 1U;

        if (abs_error <= e_full) {
            integral_scale = 1.0f;
        } else if (abs_error < e_off) {
            integral_scale = (e_off - abs_error) / (e_off - e_full);
        } else {
            integral_scale = 0.0f;
        }

        current_i_term = constrain(pid->Ki * pid->integral,
                                   -PID_I_OUTPUT_MAX,
                                   PID_I_OUTPUT_MAX);

        if (integral_scale > 0.0f) {
            candidate_i_term = current_i_term + pid->Ki * (float)error * integral_scale;
        } else if ((float)error * current_i_term > 0.0f) {
            // 大误差时保留方向正确的负载补偿，避免弯中欠速把已有积分持续泄掉。
            candidate_i_term = current_i_term;
        } else {
            // 积分方向与当前误差相反时缓慢退场，避免目标突变后旧积分继续推动车轮。
            candidate_i_term = current_i_term * PID_I_LEAK_FACTOR;
        }
        candidate_i_term = constrain(candidate_i_term,
                                     -PID_I_OUTPUT_MAX,
                                     PID_I_OUTPUT_MAX);

        candidate_output = feedforward + p_term + d_term + candidate_i_term;
        if (candidate_output > output_max && candidate_i_term > current_i_term) {
            accept_candidate = 0U;
        } else if (candidate_output < output_min && candidate_i_term < current_i_term) {
            accept_candidate = 0U;
        }

        i_term = accept_candidate ? candidate_i_term : current_i_term;
        pid->integral = i_term / pid->Ki;
    } else {
        // 停车、极低速或关闭Ki时不保留旧积分补偿。
        pid->integral = 0.0f;
    }

    int output = (int)(p_term + i_term + d_term);

    pid->prev_error = pid->last_error;
    pid->last_error = error;
    pid->error = error;

    return output;
}


float td_freq   = 15.0f;   // TD自然频率(Hz): 5~25, 越大跟踪越快
float td_damp   = 1.0f;    // TD阻尼比: 1.0临界阻尼, 0.7轻微超调
float dead_zone = 5.0f;    // 死区(像素): 平滑偏差在此范围内不输出转向
float steer_Kp2 = 0.00f;   // 平方非线性系数: 大弯额外加力, 通常0即可

// ─── 线性跟踪微分器核心 ──────────────────────────────────────
// 二阶低通滤波器形式, 同时输出:
//   *y  → 平滑后的信号 (替代原 td_v1)
//   *dy → 信号的微分   (替代原 td_v2)
// 物理意义: omega = 2π*freq, 两个参数独立
//   d(y)/dt  = dy
//   d(dy)/dt = ω²*(u - y) - 2*ζ*ω*dy
// ────────────────────────────────────────────────────────────
static void linear_td_update(float *y, float *dy, float u,
                              float freq, float damp, float h)
{
    float omega   = 2.0f * 3.14159265f * freq;   // ω = 2πf
    float omega2  = omega * omega;
    // 二阶状态空间更新: 加速度 = 弹性恢复力 - 阻尼力
    float ddy     = omega2 * (u - *y) - 2.0f * damp * omega * (*dy);
    *dy          += h * ddy;
    *y           += h * (*dy);
}

float steering_fuzzy_pd_control(SteeringPID *pid, float setpoint, float actual)
{
    float current_error = setpoint - actual;
    float abs_e = fabsf(current_error);
    float gyro_z = -GZ;  // NED坐标系取反, GZ已在Mahony中低通滤波
    float gyro_damping_scale = motion_turn_damping_scale();

    // ── 1. 线性跟踪微分器 ─────────────────────────────────
    static float td_v1 = 0.0f, td_v2 = 0.0f;
    static uint8_t td_inited = 0;
    float h = 0.004f;  // 实际控制周期 4ms
    if (!td_inited) {
        td_v1 = actual;
        td_v2 = 0.0f;
        td_inited = 1;
    }
    linear_td_update(&td_v1, &td_v2, actual, td_freq, td_damp, h);

    // ── 2. 死区: 平滑偏差在死区内 → 只留陀螺仪阻尼 ─────────
    //     这是防止直道画龙最关键的一环, 利用TD的滞后特性
    //     提供自然的迟滞, 避免在死区边界来回跳动
    if (fabsf(td_v1) <= dead_zone) {
        pid->last_error = current_error;
        pid->last_actual = actual;
        pid->error = current_error;
        return pid->GKD * gyro_damping_scale * gyro_z;
    }

    // 更新历史状态
    pid->last_error = current_error;
    pid->last_actual = actual;
    pid->error = current_error;

    // ── 3. PD + 非线性 + 陀螺仪 ────────────────────────────
    float p_linear = pid->Kp * current_error;
    float p_square = steer_Kp2 * current_error * abs_e;
    float d_term   = pid->Kd * (-td_v2);   // 平滑微分阻尼, 负号产生恢复力
    float g_term   = pid->GKD * gyro_damping_scale * gyro_z;

    return p_linear + p_square + d_term + g_term;
}
//-------------------------------------------------------------------------------------------------------------------
//  函数名称      整数转字符串 (完整实现)
//  返回值       const char* 静态缓冲区地址
//  参数说明      value 要转换的整数值
//  使用示例      const char* str = int_to_str(-12345);
//  注意：       返回静态缓冲区地址，每次调用会覆盖之前的内容
//              支持最多10位数字 (含负号)
//-------------------------------------------------------------------------------------------------------------------
