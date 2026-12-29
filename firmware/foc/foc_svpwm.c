#include "foc_svpwm.h"
#include <math.h>

#define FOC_SQRT3_DIV2 (0.866025404f) /* sqrt(3) / 2 */
#define FOC_INV_SQRT3 (0.577350269f)  /* 1 / sqrt(3)，线性调制圆半径系数 */
#define FOC_VBUS_MIN_V (1.0f)         /* 母线电压下限保护，防除零 */

/* 将单相占空比钳位到 [0.0, 1.0]，非有限输入回退到 0.5 零矢量 */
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

/**
 * @brief  计算死区补偿用的带过零线性斜坡平滑符号函数，输出范围 [-1.0, +1.0]
 * @param  current_a   单相实测电流，单位：A（非有限值返回 0）
 * @param  inv_thresh  过零斜坡阈值的倒数，单位：1/A（<= 0 时退化为阶跃符号函数）
 * @return 平滑符号系数，无量纲（范围 [-1.0, +1.0]）
 */
static float deadtime_smooth_sign(float current_a, float inv_thresh)
{
    if (!isfinite(current_a))
    {
        return 0.0f;
    }
    if (inv_thresh > 0.0f)
    {
        float ratio = current_a * inv_thresh;
        if (ratio > 1.0f)
        {
            return 1.0f;
        }
        if (ratio < -1.0f)
        {
            return -1.0f;
        }
        return ratio;
    }
    if (current_a > 0.0f)
    {
        return 1.0f;
    }
    if (current_a < 0.0f)
    {
        return -1.0f;
    }
    return 0.0f;
}

FocDuty_t FOC_Svpwm_ApplyDeadtimeComp(FocDuty_t duty,
                                      float ia,
                                      float ib,
                                      float ic,
                                      float v_leg_comp,
                                      float i_thresh_a,
                                      float vbus_v)
{
    if (!isfinite(v_leg_comp) || (v_leg_comp <= 0.0f) ||
        !isfinite(i_thresh_a) || (i_thresh_a < 0.0f) ||
        !isfinite(vbus_v) || (vbus_v < FOC_VBUS_MIN_V))
    {
        return duty;
    }

    /* 单相死区占空比前馈幅值：电流流出桥臂(i > 0)体二极管钳位至 GND 失压，须叠加 +delta_d */
    float delta_d = v_leg_comp / vbus_v;
    float inv_thresh = (i_thresh_a > 0.0f) ? (1.0f / i_thresh_a) : 0.0f;

    FocDuty_t out;
    out.du = clamp01(duty.du + (delta_d * deadtime_smooth_sign(ia, inv_thresh)));
    out.dv = clamp01(duty.dv + (delta_d * deadtime_smooth_sign(ib, inv_thresh)));
    out.dw = clamp01(duty.dw + (delta_d * deadtime_smooth_sign(ic, inv_thresh)));
    return out;
}
