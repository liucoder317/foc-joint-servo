#include "foc_svpwm.h"
#include <math.h>

#define FOC_SQRT3_DIV2 (0.866025404f) /* sqrt(3) / 2 */
#define FOC_INV_SQRT3 (0.577350269f)  /* 1 / sqrt(3)，线性调制圆半径系数 */
#define FOC_VBUS_MIN_V (1.0f)         /* 母线电压下限保护，防除零 */

static float clamp01(float x)
{
    if (!isfinite(x))
    {
        return 0.5f;
    }
    if (x < 0.0f)
    {
        return 0.0f;
    }
    if (x > 1.0f)
    {
        return 1.0f;
    }
    return x;
}

FocDuty_t FOC_Svpwm(FocAlphaBeta_t v_ab, float vbus_v)
{
    FocDuty_t out = {0.5f, 0.5f, 0.5f};

    /* 1. 入口保护：非有限值或母线异常时返回 0.5 零矢量 */
    if (!isfinite(v_ab.alpha) || !isfinite(v_ab.beta) ||
        !isfinite(vbus_v) || (vbus_v < FOC_VBUS_MIN_V))
    {
        return out;
    }

    /* 2. 线性调制圆等比限幅（半径 Vbus / sqrt(3)，保持电压方向不变） */
    float v_max_lin = vbus_v * FOC_INV_SQRT3;
    float v_mag_sq = v_ab.alpha * v_ab.alpha + v_ab.beta * v_ab.beta;
    if (v_mag_sq > (v_max_lin * v_max_lin))
    {
        float scale = v_max_lin / sqrtf(v_mag_sq);
        v_ab.alpha *= scale;
        v_ab.beta *= scale;
    }

    /* 3. 反 Clarke 还原三相理想正弦相电压 */
    float va = v_ab.alpha;
    float vb = -0.5f * v_ab.alpha + FOC_SQRT3_DIV2 * v_ab.beta;
    float vc = -0.5f * v_ab.alpha - FOC_SQRT3_DIV2 * v_ab.beta;

    /* 4. 求最大/最小值与中点偏移量 v_mid（零序注入） */
    float v_max = va;
    if (vb > v_max)
    {
        v_max = vb;
    }
    if (vc > v_max)
    {
        v_max = vc;
    }

    float v_min = va;
    if (vb < v_min)
    {
        v_min = vb;
    }
    if (vc < v_min)
    {
        v_min = vc;
    }

    float v_mid = 0.5f * (v_max + v_min);

    /* 5. 三相同步平移居中，并归一化到 0.0 ~ 1.0 占空比 */
    float inv_vbus = 1.0f / vbus_v;
    out.du = clamp01(0.5f + (va - v_mid) * inv_vbus);
    out.dv = clamp01(0.5f + (vb - v_mid) * inv_vbus);
    out.dw = clamp01(0.5f + (vc - v_mid) * inv_vbus);
    return out;
}

float FOC_Svpwm_MaxVoltage(float vbus_v, float d_max)
{
    if (!isfinite(vbus_v) || !isfinite(d_max) ||
        (vbus_v < FOC_VBUS_MIN_V) ||
        (d_max <= 0.5f) || (d_max > 1.0f))
    {
        return 0.0f;
    }

    return vbus_v * FOC_INV_SQRT3 * ((2.0f * d_max) - 1.0f);
}
