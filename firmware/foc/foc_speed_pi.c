#include "foc_speed_pi.h"
#include <math.h>
#include <stddef.h>

/* 检查速度环 PI 状态参数是否全部为有限数 */
static bool speed_pi_state_is_finite(const FocSpeedPi_t *pi)
{
    return (pi != NULL) &&
           isfinite(pi->kp) &&
           isfinite(pi->ki) &&
           isfinite(pi->integral);
}

/* 判断是否冻结积分：限幅超出量（iq_requested - iq_effective）与本拍积分增量同号才冻结 */
static bool speed_pi_should_freeze(float iq_excess, float delta_i)
{
    return ((iq_excess > 0.0f) && (delta_i > 0.0f)) ||
           ((iq_excess < 0.0f) && (delta_i < 0.0f));
}

void FOC_SpeedPi_Init(FocSpeedPi_t *pi, float kp, float ki)
{
    if (pi == NULL)
    {
        return;
    }
    pi->kp = kp;
    pi->ki = ki;
    pi->integral = 0.0f;
}

void FOC_SpeedPi_Reset(FocSpeedPi_t *pi)
{
    if (pi == NULL)
    {
        return;
    }
    pi->integral = 0.0f;
}

FocSpeedPiOut_t FOC_SpeedPi_Step(FocSpeedPi_t *pi,
                                 float speed_reference,
                                 float speed_measured,
                                 float dt_s,
                                 float iq_limit)
{
    FocSpeedPiOut_t out = {0.0f, 0.0f, false, false};

    /* 1. 入口守门：任何参数或内部状态异常时返回无效，且绝不修改积分 */
    if (!speed_pi_state_is_finite(pi) ||
        !isfinite(speed_reference) || !isfinite(speed_measured) ||
        !isfinite(dt_s) || !isfinite(iq_limit) ||
        (dt_s < 0.0f) || (iq_limit <= 0.0f))
    {
        return out;
    }

    /* 2. 试算比例项、积分增量与限幅前总期望电流（暂不改 pi->integral） */
    const float err = speed_reference - speed_measured;
    const float p_term = pi->kp * err;
    const float delta_i = pi->ki * err * dt_s;
    const float integral_next = pi->integral + delta_i;
    const float iq_requested = p_term + integral_next;

    if (!isfinite(integral_next) || !isfinite(iq_requested))
    {
        return out;
    }

    /* 3. 一维标量对称限幅到 [-iq_limit, +iq_limit] */
    float iq_effective = iq_requested;
    if (iq_requested > iq_limit)
    {
        iq_effective = iq_limit;
        out.saturated = true;
    }
    else if (iq_requested < -iq_limit)
    {
        iq_effective = -iq_limit;
        out.saturated = true;
    }

    /* 4. 条件积分抗饱和：仅在同向顶死时冻结，反向退饱和立即放行 */
    if (!speed_pi_should_freeze(iq_requested - iq_effective, delta_i))
    {
        pi->integral = integral_next;
    }

    out.iq_requested = iq_requested;
    out.iq_effective = iq_effective;
    out.valid = true;
    return out;
}
