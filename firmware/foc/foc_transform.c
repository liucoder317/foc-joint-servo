#include "foc_transform.h"
#include <math.h>
#include <stdint.h>

#define FOC_INV_SQRT3 (0.577350269f) /* 1 / sqrt(3)，用于等幅值 Clarke 乘法化简 */
#define FOC_INV_HALF_PI (0.63661977236758134308f)
#define FOC_HALF_PI_HI (1.57079637050628662109f)
#define FOC_HALF_PI_LO (-4.37113900018624283e-8f)
#define FOC_SINCOS_FAST_LIMIT (64.0f)

#if defined(__ARMCC_VERSION)
#define FOC_TRANS_SLOW_FUNC __attribute__((noinline, section(".text.foc_slow")))
#else
#define FOC_TRANS_SLOW_FUNC
#endif

/* 电角度超出快速归约范围或非有限时，回退至标准库 sinf/cosf 并留置 Flash 执行 */
FOC_TRANS_SLOW_FUNC static FocSinCos_t foc_sincos_fallback(float theta_rad)
{
    FocSinCos_t sc;
    sc.sin_val = sinf(theta_rad);
    sc.cos_val = cosf(theta_rad);
    return sc;
}

/* 与散装加载文件中的快环段一致，避免链接优化把同一多项式复制到多个调用点。 */
#if defined(__ARMCC_VERSION)
__attribute__((noinline, section(".text.FOC_SinCos")))
#endif
FocSinCos_t FOC_SinCos(float theta_rad)
{
    if (!isfinite(theta_rad) || (theta_rad > FOC_SINCOS_FAST_LIMIT) || (theta_rad < -FOC_SINCOS_FAST_LIMIT))
    {
        return foc_sincos_fallback(theta_rad);
    }

    /* 单次 Cody-Waite 归约到 [-pi/4, pi/4]，同拍一次多项式求 sin/cos（误差 < 2e-7，满 float32 精度） */
    const float scaled = theta_rad * FOC_INV_HALF_PI;
    const int32_t quad = (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
    const float qf = (float)quad;
    const float x = (theta_rad - (qf * FOC_HALF_PI_HI)) - (qf * FOC_HALF_PI_LO);
    const float x2 = x * x;

    const float s = x * (1.0f + (x2 * (-0.1666666716f + (x2 * (0.00833333377f +
                                        (x2 * (-0.000198412701f + (x2 * 2.75573192e-6f))))))));
    const float c = 1.0f + (x2 * (-0.5f + (x2 * (0.0416666679f +
                                   (x2 * (-0.00138888892f + (x2 * 2.48015876e-5f)))))));

    FocSinCos_t sc;
    switch ((uint32_t)quad & 3U)
    {
    case 0U:
        sc.sin_val = s;
        sc.cos_val = c;
        break;
    case 1U:
        sc.sin_val = c;
        sc.cos_val = -s;
        break;
    case 2U:
        sc.sin_val = -s;
        sc.cos_val = -c;
        break;
    default:
        sc.sin_val = -c;
        sc.cos_val = s;
        break;
    }
    return sc;
}

FocAlphaBeta_t FOC_Clarke(float ia, float ib)
{
    /* 等幅值系数 2/3 并代入 ic = -ia - ib 化简：
     * i_alpha = ia
     * i_beta  = (ia + 2 * ib) / sqrt(3) */
    FocAlphaBeta_t ab;
    ab.alpha = ia;
    ab.beta = (ia + 2.0f * ib) * FOC_INV_SQRT3;
    return ab;
}

FocDQ_t FOC_Park(FocAlphaBeta_t ab, FocSinCos_t sc)
{
    /* 静止坐标逆时针旋转电角度 theta 投影到 d-q 轴：
     * d =  alpha * cos(theta) + beta * sin(theta)
     * q = -alpha * sin(theta) + beta * cos(theta) */
    FocDQ_t dq;
    dq.d = ab.alpha * sc.cos_val + ab.beta * sc.sin_val;
    dq.q = ab.beta * sc.cos_val - ab.alpha * sc.sin_val;
    return dq;
}

FocAlphaBeta_t FOC_InvPark(FocDQ_t dq, FocSinCos_t sc)
{
    /* 旋转坐标反向旋转 -theta 还原至 alpha-beta 静止轴：
     * alpha = d * cos(theta) - q * sin(theta)
     * beta  = d * sin(theta) + q * cos(theta) */
    FocAlphaBeta_t ab;
    ab.alpha = dq.d * sc.cos_val - dq.q * sc.sin_val;
    ab.beta = dq.q * sc.cos_val + dq.d * sc.sin_val;
    return ab;
}
