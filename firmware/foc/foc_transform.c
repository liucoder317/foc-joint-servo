#include "foc_transform.h"
#include <math.h>

#define FOC_INV_SQRT3 (0.577350269f) /* 1 / sqrt(3)，用于等幅值 Clarke 乘法化简 */

FocSinCos_t FOC_SinCos(float theta_rad)
{
    FocSinCos_t sc;
    sc.sin_val = sinf(theta_rad);
    sc.cos_val = cosf(theta_rad);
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
