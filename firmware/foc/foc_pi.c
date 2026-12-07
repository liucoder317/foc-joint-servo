#include "foc_pi.h"
#include <math.h>
#include <stddef.h>

/* 检查单轴 PI 状态参数是否全部为有限数 */
static bool pi_static_is_finite(const FocPi_t *pi)
{
    return (pi != NULL) &&
           isfinite(pi->integral) &&
           isfinite(pi->ki) &&
           isfinite(pi->kp);
}

/* 判断是否需要冻结积分：顶死方向（v_requested - v_effective）与本拍增量同号才冻结 */
static bool pi_should_freeze(float v_excess, float delta_i)
{
    return ((v_excess > 0.0f) && (delta_i > 0.0f)) ||
           ((v_excess < 0.0f) && (delta_i < 0.0f));
}
void FOC_Pi_Init(FocPi_t *pi, float kp, float ki)
{
    if (pi == NULL)
    {
        return;
    }
    pi->ki = ki;
    pi->kp = kp;
    pi->integral = 0.0f;
}
void FOC_Pi_Reset(FocPi_t *pi)
{
    if (pi == NULL)
    {
        return;
    }
    pi->integral = 0.0f;
}

FocPiDqOut_t FOC_Pi_StepDQ(FocPi_t *pi_d, FocPi_t *pi_q,
                           FocDQ_t i_reference, FocDQ_t i_measured,
                           float dt_s, float v_limit)
{
    FocPiDqOut_t out = {{0.0f, 0.0f}, {0.0f, 0.0f}, false, false};
    /* 1. 入口守门：先查完两轴状态与全部输入，不合法绝不动积分 */
    if (!pi_static_is_finite(pi_d) || !pi_static_is_finite(pi_q) ||
        !isfinite(i_reference.d) || !isfinite(i_reference.q) ||
        !isfinite(i_measured.d) || !isfinite(i_measured.q) ||
        !isfinite(dt_s) || !isfinite(v_limit) ||
        (dt_s < 0.0f) || (v_limit <= 0.0f))
    {
        return out;
    }

    /* 2a. d 轴 PI 试算：误差 -> P比例 -> I增量 -> 试算新积分（暂不改 pi_d->integral） */
    const float err_d = i_reference.d - i_measured.d;
    const float p_d = pi_d->kp * err_d;
    const float delta_id = pi_d->ki * err_d * dt_s;
    const float integral_d_next = pi_d->integral + delta_id;

    /* 2b. q 轴 PI 试算：误差 -> P比例 -> I增量 -> 试算新积分（暂不改 pi_q->integral） */
    const float err_q = i_reference.q - i_measured.q;
    const float p_q = pi_q->kp * err_q;
    const float delta_iq = pi_q->ki * err_q * dt_s;
    const float integral_q_next = pi_q->integral + delta_iq;

    /* 2c. 合并双轴期望输出电压 = P + 新积分 (V) */
    const FocDQ_t v_requested = {p_d + integral_d_next, p_q + integral_q_next};

    if (!isfinite(integral_d_next) || !isfinite(integral_q_next) ||
        !isfinite(v_requested.d) || !isfinite(v_requested.q))
    {
        return out;
    }

    /* 3. 电压圆等比限幅（先归一化防溢出） */
    FocDQ_t v_effective = v_requested;
    const float abs_d = fabsf(v_requested.d);
    const float abs_q = fabsf(v_requested.q);
    const float max_abs = (abs_d > abs_q) ? abs_d : abs_q;

    if (max_abs > 0.0f)
    {
        const float nd = v_requested.d / max_abs;
        const float nq = v_requested.q / max_abs;
        const float n_mag = sqrtf((nd * nd) + (nq * nq));

        /* 超出电压圆 v_limit：沿原方向等比缩回圆周 */
        if (max_abs > (v_limit / n_mag))
        {
            const float unit_scale = v_limit / n_mag;
            v_effective.d = nd * unit_scale;
            v_effective.q = nq * unit_scale;
            out.saturated = true;
        }
    }

    /* 4. 抗积分饱和：同向顶死才冻结，否则更新积分 */
    if (!pi_should_freeze(v_requested.d - v_effective.d, delta_id))
    {
        pi_d->integral = integral_d_next;
    }
    if (!pi_should_freeze(v_requested.q - v_effective.q, delta_iq))
    {
        pi_q->integral = integral_q_next;
    }
    out.v_requested = v_requested;
    out.v_effective = v_effective;
    out.valid = true;
    return out;
}
