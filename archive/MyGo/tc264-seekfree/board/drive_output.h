#ifndef MYGO_DRIVE_OUTPUT_H
#define MYGO_DRIVE_OUTPUT_H

#include <stdint.h>
#include "../control/common/vehicle_model.h"

/* 在写入 GPIO/TOM 前调用：换向或归零先断 PWM，过零后保留 2 ms 死区再输出反向占空比。 */
typedef struct {
    int sign;
    int off;
    uint32_t since;
} WheelDirection;

static inline int wheel_commutate_ex(WheelDirection *w, int pwm, uint32_t now, int *blanked)
{
    if (blanked) *blanked = 0;
    int sign = (pwm > 0) - (pwm < 0);
    if (!sign || (w->sign && sign != w->sign)) {
        if (!w->off) {
            w->off = 1;
            w->since = now;
        }
        if (!sign || now - w->since < 2u) {
            if (sign && blanked) *blanked = 1;
            return 0;
        }
    }
    w->off = 0;
    w->sign = sign;
    return pwm;
}

static inline int wheel_commutate(WheelDirection *w, int pwm, uint32_t now)
{
    return wheel_commutate_ex(w, pwm, now, 0);
}

#endif
