/**
 * @file math_util.h
 * @brief 常用数学工具函数
 *
 * 内联函数，避免各模块重复定义。
 */

#ifndef PACER_MATH_UTIL_H
#define PACER_MATH_UTIL_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 浮点数限幅
 * @param v  输入值
 * @param lo 下限
 * @param hi 上限
 * @return   限幅后的值
 */
static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

#ifdef __cplusplus
}
#endif

#endif /* PACER_MATH_UTIL_H */
