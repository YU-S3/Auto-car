/**
 * @file control_math.h
 * @brief 控制与视觉算法共用的基础定点数学辅助函数。
 *
 * 所有计算均采用整数定点运算，便于在无浮点依赖的主机回归测试和 TC264 目标机间保持逐比特一致。
 */
#ifndef MYGO_CONTROL_MATH_H
#define MYGO_CONTROL_MATH_H

/* 将整数 x 限幅到闭区间 [lo, hi] 内 */
static inline int bound(int x, int lo, int hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

/* 返回整数 x 的绝对值（用于避免标准库 abs 的平台头文件依赖） */
static inline int magnitude_i(int x)
{
    return x < 0 ? -x : x;
}

#endif
