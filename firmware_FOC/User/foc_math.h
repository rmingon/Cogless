/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * foc_math.h - fixed-point helpers for the FOC loop.
 *
 * The core is RV32EmC: hardware multiply, no divide, 16 registers. Every
 * function here is divide-free. Angles are uint16_t, 65536 = one electrical
 * turn. Trigonometry is Q15 (32767 = 1.0).
 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <stdint.h>

#define FOC_SIN_N        1024
#define FOC_SIN_SHIFT    6                      /* 16-bit angle -> table index */
#define FOC_ANGLE_90     0x4000U
#define FOC_ANGLE_180    0x8000U
#define FOC_ANGLE_270    0xC000U

extern const int16_t foc_sin_tab[FOC_SIN_N];

static inline int32_t foc_sin(uint16_t angle)
{
    return foc_sin_tab[angle >> FOC_SIN_SHIFT];
}

static inline int32_t foc_cos(uint16_t angle)
{
    return foc_sin_tab[(uint16_t)(angle + FOC_ANGLE_90) >> FOC_SIN_SHIFT];
}

static inline int32_t foc_clamp(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static inline int32_t foc_abs(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* Q15 fixed-point multiply with rounding */
static inline int32_t foc_mul_q15(int32_t a, int32_t b)
{
    return (a * b + (1L << 14)) >> 15;
}

/* integer square root (16 iterations, no divide) */
uint32_t foc_isqrt(uint32_t x);

/* 1 / sqrt(3) and sqrt(3) / 2 in Q15 */
#define FOC_INV_SQRT3_Q15   18919
#define FOC_SQRT3_2_Q15     28378
#define FOC_SQRT3_Q14       28378                /* sqrt(3) in Q14 */

#endif /* FOC_MATH_H */
