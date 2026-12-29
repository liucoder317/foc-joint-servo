#include "foc_speed_pi.h"
#include <math.h>
#include <stddef.h>

/* 1 kHz 慢环速度 PI 与斜坡留置 Flash 并禁止 LTO 内联回 CCMRAM 中的 20 kHz ISR（防挤占 10 KB CCMRAM） */
#if defined(__ARMCC_VERSION)
#define FOC_SPEED_SLOW_FUNC __attribute__((noinline, section(".text.foc_slow")))
#define SPEED_INLINE __attribute__((always_inline)) inline
#else
#define SPEED_INLINE inline
#define FOC_SPEED_SLOW_FUNC
#endif
#include <string.h>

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

FOC_SPEED_SLOW_FUNC FocSpeedPiOut_t FOC_SpeedPi_Step(FocSpeedPi_t *pi,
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

FOC_SPEED_SLOW_FUNC bool FOC_SpeedRamp_Step(float *current_ref_rad_s,
                                            float target_ref_rad_s,
                                            float max_accel_rad_s2,
                                            float dt_s)
{
    /* 1. 入口守门：任何指针或参数非法均直接拒收，绝不改动 *current_ref_rad_s */
    if ((current_ref_rad_s == NULL) ||
        !isfinite(*current_ref_rad_s) || !isfinite(target_ref_rad_s) ||
        !isfinite(max_accel_rad_s2) || !isfinite(dt_s) ||
        (max_accel_rad_s2 <= 0.0f) || (dt_s < 0.0f))
    {
        return false;
    }

    /* 2. dt_s == 0.0f 合法保值：先返回，避免极端输入算 target - current 时溢出 */
    if (dt_s == 0.0f)
    {
        return true;
    }

    /* 3. 计算单拍最大步长与剩余距离，检验中间量无溢出 */
    const float max_step = max_accel_rad_s2 * dt_s;
    const float diff = target_ref_rad_s - *current_ref_rad_s;
    if (!isfinite(max_step) || !isfinite(diff))
    {
        return false;
    }

    /* 4. 三分支推进：距离超步长走一步，否则精确落到目标值无过冲 */
    if (diff > max_step)
    {
        *current_ref_rad_s += max_step;
    }
    else if (diff < -max_step)
    {
        *current_ref_rad_s -= max_step;
    }
    else
    {
        *current_ref_rad_s = target_ref_rad_s;
    }
    return true;
}

/* 一维标量围栏限幅（把 val 卡在 [lo, hi] 内） */
static float speed_pi_clamp(float val, float lo, float hi)
{
    if (val > hi)
    {
        return hi;
    }
    if (val < lo)
    {
        return lo;
    }
    return val;
}

FOC_SPEED_SLOW_FUNC FocSpeedPiOut_t FOC_SpeedPi_StepAsym(FocSpeedPi_t *pi,
                                     float speed_reference,
                                     float speed_measured,
                                     float dt_s,
                                     float iq_min,
                                     float iq_max)
{
    FocSpeedPiOut_t out = {0.0f, 0.0f, false, false};

    /* 1. 入口守门：强制 iq_min <= 0 <= iq_max 且 kp/ki/dt_s 非负，失败绝不修改 pi->integral */
    if (!speed_pi_state_is_finite(pi) ||
        (pi->kp < 0.0f) || (pi->ki < 0.0f) ||
        !isfinite(speed_reference) || !isfinite(speed_measured) ||
        !isfinite(dt_s) || !isfinite(iq_min) || !isfinite(iq_max) ||
        (dt_s < 0.0f) || (iq_min > 0.0f) || (iq_max < 0.0f))
    {
        return out;
    }

    /* 2. 在局部变量先将旧积分投影到当前 [iq_min, iq_max]，全部中间量验有限后再提交 */
    const float integral_base = speed_pi_clamp(pi->integral, iq_min, iq_max);
    const float err = speed_reference - speed_measured;
    const float p_term = pi->kp * err;
    const float delta_i = pi->ki * err * dt_s;
    const float integral_next = integral_base + delta_i;
    const float iq_requested = p_term + integral_next;

    if (!isfinite(err) || !isfinite(p_term) || !isfinite(delta_i) ||
        !isfinite(integral_next) || !isfinite(iq_requested))
    {
        return out;
    }

    /* 3. 非对称围栏限幅到 [iq_min, iq_max] */
    float iq_effective = iq_requested;
    if (iq_requested > iq_max)
    {
        iq_effective = iq_max;
        out.saturated = true;
    }
    else if (iq_requested < iq_min)
    {
        iq_effective = iq_min;
        out.saturated = true;
    }

    /* 4. 条件积分抗饱和：同向顶死保留投影基线 integral_base，否则提交并保持在围栏内 */
    if (speed_pi_should_freeze(iq_requested - iq_effective, delta_i))
    {
        pi->integral = integral_base;
    }
    else
    {
        pi->integral = speed_pi_clamp(integral_next, iq_min, iq_max);
    }

    out.iq_requested = iq_requested;
    out.iq_effective = iq_effective;
    out.valid = true;
    return out;
}

/* 共享输入校验、积分投影和冻结判据。普通速度环维持原乘法顺序。 */
static SPEED_INLINE FocSpeedPiOut_t speed_pi_step(FocSpeedPi_t *pi,
    float speed_reference, float speed_measured, float dt_s, float iq_min, float iq_max,
    float iq_ff, bool quick_stop, bool displacement, float error_rad)
{
    FocSpeedPiOut_t out = {0.0f, 0.0f, false, false};
    if (!speed_pi_state_is_finite(pi) || (pi->kp < 0.0f) || (pi->ki < 0.0f) ||
        !isfinite(speed_reference) || !isfinite(speed_measured) || !isfinite(dt_s) ||
        !isfinite(iq_min) || !isfinite(iq_max) || !isfinite(iq_ff) ||
        (dt_s < 0.0f) || (iq_min > 0.0f) || (iq_max < 0.0f))
    {
        return out;
    }

    if ((iq_min == 0.0f) && (iq_max == 0.0f))
    {
        pi->integral = 0.0f;
        out.valid = true;
        return out;
    }

    const float err = speed_reference - speed_measured;
    const float p_term = pi->kp * err;
    if (!isfinite(err) || !isfinite(p_term))
    {
        return out;
    }
    if (quick_stop)
    {
        /* 快停保留受限的比例制动，禁止旧积分或前馈参与制动。 */
        pi->integral = 0.0f;
        out.iq_requested = p_term;
        out.iq_effective = speed_pi_clamp(p_term, iq_min, iq_max);
        out.saturated = out.iq_requested != out.iq_effective;
        out.valid = true;
        return out;
    }

    const float integral_base = speed_pi_clamp(pi->integral, iq_min, iq_max);
    const float delta_i = displacement ? pi->ki * error_rad : pi->ki * err * dt_s;
    const float integral_next = integral_base + delta_i;
    const float iq_requested = p_term + integral_next + iq_ff;

    if (!isfinite(delta_i) || !isfinite(integral_next) || !isfinite(iq_requested))
    {
        return out;
    }

    const float iq_effective = speed_pi_clamp(iq_requested, iq_min, iq_max);
    out.saturated = iq_requested != iq_effective;

    if (speed_pi_should_freeze(iq_requested - iq_effective, delta_i))
    {
        pi->integral = integral_base;
    }
    else
    {
        pi->integral = speed_pi_clamp(integral_next, iq_min, iq_max);
    }
    out.iq_requested = iq_requested;
    out.iq_effective = iq_effective;
    out.valid = true;

    return out;
}

FOC_SPEED_SLOW_FUNC FocSpeedPiOut_t FOC_SpeedPi_StepAsymWithFf(FocSpeedPi_t *pi,
    float speed_reference, float speed_measured, float dt_s,
    float iq_min, float iq_max, float iq_ff, bool quick_stop)
{
    return speed_pi_step(pi, speed_reference, speed_measured, dt_s, iq_min, iq_max,
                         iq_ff, quick_stop, false, 0.0f);
}

/* 同一创新量更新两项，先校验后提交；跨窗不把长窗平均速度当作 1 ms 样本。 */
#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
bool FOC_SwingObserver_Step(FocSwingObserver_t *observer, float displacement_speed, bool regular)
{
    if (observer == NULL) return false;
    if (regular)
    {
        const float nu = displacement_speed + observer->residual - observer->speed;
        const float speed = observer->speed + 0.22f * nu;
        if (isfinite(nu) && isfinite(speed))
        {
            observer->residual = 0.48f * nu; /* 1 - α，α = 0.52 */
            observer->speed = speed;
            return true;
        }
    }
    *observer = (FocSwingObserver_t){0};
    return !regular && isfinite(displacement_speed);
}

#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
float FOC_SwingGainScale(float planned)
{
    const float magnitude = fabsf(planned);
    if (!isfinite(magnitude)) return NAN;
    if (magnitude >= 0.5f) return 1.0f;
    const float s = 2.0f * magnitude;
    return 0.75f + 0.25f * s * s * (3.0f - 2.0f * s);
}

/* AC6 LTO 在 Flash 慢环调用点展开，折叠固定时基或增益。 */
#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
FocSpeedPiOut_t FOC_SpeedPi_StepDisplacement(FocSpeedPi_t *pi, float reference, float measured,
                                            float error_rad, float iq_min, float iq_max)
{
    if (!isfinite(error_rad)) return (FocSpeedPiOut_t){0};
    return speed_pi_step(pi, reference, measured, 0.0f, iq_min, iq_max, 0.0f, false, true, error_rad);
}

bool FOC_RegenLimiter_Init(FocRegenLimiter_t *limiter,
                           float vbus_enter_v,
                           float vbus_exit_v,
                           float speed_deadband_rad_s)
{
    if (limiter == NULL)
    {
        return false;
    }
    memset(limiter, 0, sizeof(*limiter));

    /* 要求 0 < vbus_exit_v < vbus_enter_v 且死区 >= 0 */
    if (!isfinite(vbus_enter_v) || !isfinite(vbus_exit_v) || !isfinite(speed_deadband_rad_s) ||
        (vbus_exit_v <= 0.0f) || (vbus_enter_v <= vbus_exit_v) ||
        (speed_deadband_rad_s < 0.0f))
    {
        return false;
    }

    limiter->vbus_enter_v = vbus_enter_v;
    limiter->vbus_exit_v = vbus_exit_v;
    limiter->speed_deadband_rad_s = speed_deadband_rad_s;
    limiter->active = false;
    limiter->initialized = true;
    return true;
}

void FOC_RegenLimiter_Reset(FocRegenLimiter_t *limiter)
{
    if ((limiter == NULL) || (!limiter->initialized))
    {
        return;
    }
    limiter->active = false;
}

/* 检查再生限流器内部配置与初始化状态是否有效 */
static bool regen_limiter_state_is_valid(const FocRegenLimiter_t *limiter)
{
    return (limiter != NULL) &&
           limiter->initialized &&
           isfinite(limiter->vbus_enter_v) &&
           isfinite(limiter->vbus_exit_v) &&
           isfinite(limiter->speed_deadband_rad_s) &&
           (limiter->vbus_exit_v > 0.0f) &&
           (limiter->vbus_enter_v > limiter->vbus_exit_v) &&
           (limiter->speed_deadband_rad_s >= 0.0f);
}

bool FOC_RegenLimiter_GetLimits(const FocRegenLimiter_t *limiter,
                                float speed_rad_s,
                                float iq_limit,
                                float *out_iq_min,
                                float *out_iq_max)
{
    if (!regen_limiter_state_is_valid(limiter) ||
        (out_iq_min == NULL) || (out_iq_max == NULL) ||
        !isfinite(speed_rad_s) || !isfinite(iq_limit) || (iq_limit < 0.0f))
    {
        return false;
    }

    float iq_min = -iq_limit;
    float iq_max = iq_limit;

    /* 仅在滞回激活且转速超出零速死区时，把倒灌发电侧收紧到 0 */
    if (limiter->active)
    {
        if (speed_rad_s > limiter->speed_deadband_rad_s)
        {
            iq_min = 0.0f;
        }
        else if (speed_rad_s < -limiter->speed_deadband_rad_s)
        {
            iq_max = 0.0f;
        }
    }

    *out_iq_min = iq_min;
    *out_iq_max = iq_max;
    return true;
}

FocRegenLimiterOut_t FOC_RegenLimiter_Step(FocRegenLimiter_t *limiter,
                                           float vbus_v,
                                           float speed_rad_s,
                                           float iq_cmd,
                                           float iq_limit)
{
    FocRegenLimiterOut_t out = {0.0f, 0.0f, 0.0f, false, false, false};

    /* 1. 入口守门：非法入参或内部配置异常返回全 0 且绝不修改 limiter->active */
    if (!regen_limiter_state_is_valid(limiter) ||
        !isfinite(vbus_v) || (vbus_v < 0.0f) ||
        !isfinite(speed_rad_s) || !isfinite(iq_cmd) ||
        !isfinite(iq_limit) || (iq_limit < 0.0f))
    {
        return out;
    }

    /* 2. 母线滞回更新：高进低出，中间保持原状态 */
    if (vbus_v >= limiter->vbus_enter_v)
    {
        limiter->active = true;
    }
    else if (vbus_v <= limiter->vbus_exit_v)
    {
        limiter->active = false;
    }

    /* 3. 复用 GetLimits 算围栏并限幅 iq_cmd */
    float iq_min = 0.0f;
    float iq_max = 0.0f;
    if (!FOC_RegenLimiter_GetLimits(limiter, speed_rad_s, iq_limit, &iq_min, &iq_max))
    {
        return out;
    }

    out.iq_min = iq_min;
    out.iq_max = iq_max;
    out.iq_effective = speed_pi_clamp(iq_cmd, iq_min, iq_max);
    out.bus_high = limiter->active;

    /* 4. 仅当滞回激活、基础限幅 > 0 且指令落在被禁发电象限时，才置 regen_clamped */
    if (limiter->active && (iq_limit > 0.0f))
    {
        const bool fwd_regen = (speed_rad_s > limiter->speed_deadband_rad_s) && (iq_cmd < 0.0f);
        const bool rev_regen = (speed_rad_s < -limiter->speed_deadband_rad_s) && (iq_cmd > 0.0f);
        out.regen_clamped = fwd_regen || rev_regen;
    }

    out.valid = true;
    return out;
}
