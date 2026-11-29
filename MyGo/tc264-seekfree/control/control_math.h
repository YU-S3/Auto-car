#ifndef MYGO_CONTROL_MATH_H
#define MYGO_CONTROL_MATH_H

static inline int bound(int x, int lo, int hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

static inline int magnitude_i(int x)
{
    return x < 0 ? -x : x;
}

#endif
