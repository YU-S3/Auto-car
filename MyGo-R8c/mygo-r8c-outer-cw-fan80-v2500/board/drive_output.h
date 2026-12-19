#ifndef MYGO_DRIVE_OUTPUT_H
#define MYGO_DRIVE_OUTPUT_H
#include <stdint.h>
#include "../control/vehicle_model.h"

/* Called immediately before GPIO/TOM output. Zero time is measured from
 * disconnecting PWM, including zero requests made during a reversal. */
typedef struct { int sign, off; uint32_t since; } WheelDirection;
static inline int wheel_commutate(WheelDirection *w, int pwm, uint32_t now)
{
    int sign = (pwm > 0) - (pwm < 0);
    if (!sign || (w->sign && sign != w->sign)) {
        if (!w->off) { w->off = 1; w->since = now; }
        if (!sign || now-w->since < 2u) return 0;
    }
    w->off = 0;
    w->sign = sign;
    return pwm;
}
#endif
