#include "foc_pi.h"
#include <math.h>
#include <stddef.h>

// 检查单轴 PI 状态参数是否全部为有线数
static bool pi_static_is_finite(const FocPi_t *pi)
{
    return (pi != NULL) &&
           isfinite(pi->integ) &&
           isfinite(pi->ki) &&
           isfinite(pi->kp);
}

// 判断是否需要冻结积分：顶死方向（v_req - v_eff） 与本拍增量同号才冻结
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
    pi->integ = 0.0f;
}
void FOC_Pi_Reset(FocPi_t *pi)
{
    if (pi == NULL)
    {
        return;
    }
    pi->integ = 0.0f;
}

FocPiDqOut_t FOC_Pi_StepDQ(FocPi_t *pi_d, FocPi_t *pi_q,
                           FocDQ_t i_ref, FocDQ_t i_meas,
                           float dt_s, float v_lim)
{
    FocPiDqOut_t out = {{0.0f, 0.0f}, {0.0f, 0.0f}, false, false};
    // 1. 入口守门：先查完两轴状态与全部输入，不合法绝不动积分
    if (!pi_static_is_finite(pi_d) || !pi_static_is_finite(pi_q) ||
        !isfinite(i_ref.d) || !isfinite(i_ref.q) ||
        !isfinite(i_meas.d) || !isfinite(i_meas.q) ||
        !isfinite(dt_s) || !isfinite(v_lim) ||
        (dt_s < 0.0f) || (v_lim <= 0.0f))
    {
        return out;
    }

    // 1.试算 d/q 两轴期望电压（暂不覆盖 pi-> integ）
    const float err_d = i_ref.d - i_meas.d;
    const float err_q = i_ref.q - i_meas.q;

    const float p_d = pi_d->kp * err_d;
    const float p_q = pi_q->kp * err_q;

    const float delta_id = pi_d->ki * err_d * dt_s;
    const float delta_iq = pi_q->ki * err_q * dt_s;

    const float integ_d_next = pi_d->integ + delta_id;
    const float integ_q_next = pi_q->integ + delta_iq;

    const FocDQ_t v_req = {p_d + integ_d_next, p_q + integ_q_next};
    
    if (!isfinite(integ_d_next) || !isfinite(integ_q_next) ||
        !isfinite(v_req.d) || !isfinite(v_req.q))
    {
        return out;
    }

    // 2.电压圆等比限幅（先按较大轴归一化，防止极大数平方溢出）
    FocDQ_t v_eff = v_req;
    const float abs_d = fabsf(v_req.d);
    const float abs_q = fabsf(v_req.q);
    const float max_abs = (abs_d > abs_q) ? abs_d : abs_q;

    if (max_abs > 0.0f)
    {
        const float nd = v_req.d / max_abs;
        const float nq = v_req.q / max_abs;
        const float n_mag = sqrtf((nd * nd) + (nq * nq));

        if (max_abs > (v_lim / n_mag))
        {
            const float unit_scale = v_lim / n_mag;
            v_eff.d = nd * unit_scale;
            v_eff.q = nq * unit_scale;
            out.saturated = true;
        }
    }

    // 3.两轴分别做抗积分饱和：同向顶死才冻结，没定死或反向拉回则更新存钱罐
    if (!pi_should_freeze(v_req.d - v_eff.d, delta_id))
    {
        pi_d->integ = integ_d_next;
    }
    if (!pi_should_freeze(v_req.q - v_eff.q, delta_iq))
    {
        pi_q->integ = integ_q_next;
    }
    out.v_req = v_req;
    out.v_eff = v_eff;
    out.valid = true;
    return out;
}
