#include "foc_pos.h"
#include "foc_encoder.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

/* 与速度慢环一样留在 Flash，避免链接时内联进快环。 */
#if defined(__ARMCC_VERSION)
#define FOC_POS_SLOW_FUNC __attribute__((noinline, section(".text.foc_slow")))
#else
#define FOC_POS_SLOW_FUNC
#endif

static bool config_valid(const FocPosCfg_t *cfg)
{
    return (cfg != NULL) && (cfg->cpr > 0U) && (cfg->cpr <= FOC_ENCODER_MAX_CPR) &&
           isfinite(cfg->kp) && (cfg->kp > 0.0f) &&
           isfinite(cfg->default_speed_rad_s) && (cfg->default_speed_rad_s > 0.0f) &&
           isfinite(cfg->max_speed_rad_s) && (cfg->max_speed_rad_s >= cfg->default_speed_rad_s) &&
           isfinite(cfg->accel_rad_s2) && (cfg->accel_rad_s2 > 0.0f);
}

bool FOC_Pos_Init(FocPos_t *pos, const FocPosCfg_t *cfg, int64_t measured_counts)
{
    if (pos == NULL)
    {
        return false;
    }
    if (!config_valid(cfg))
    {
        *pos = (FocPos_t){0};
        return false;
    }
    *pos = (FocPos_t){.cfg = *cfg, .ref_counts = measured_counts,
                      .rad_per_count = 6.2831853071795864769f / (float)cfg->cpr,
                      .initialized = true};
    return true;
}

/* 先按大小在无符号域取差值幅度（格），跨 int64_t 两端也不发生有符号溢出。 */
static float count_difference(int64_t lhs, int64_t rhs)
{
    return (lhs >= rhs) ? (float)((uint64_t)lhs - (uint64_t)rhs)
                        : -(float)((uint64_t)rhs - (uint64_t)lhs);
}

/* 反解离散刹车距离。先扣掉本拍起速贡献 v*dt/2，再按每拍最多降 dv 积分至零。
 * 若拍末速度 w 在 [n*dv, (n+1)*dv]，剩余面积 / dt = (n+1)*(w - n*dv/2)。
 * 三角数边界给出 n，包含最后不足 dv 的一拍，避免直接用连续刹车距离晚刹一拍。 */
static float braking_speed(float distance_rad, float speed_rad_s, float dt_s, float dv)
{
    const float available = distance_rad / dt_s - 0.5f * speed_rad_s; /* rad/s */
    if (available <= 0.0f)
    {
        return 0.0f;
    }
    const float n = floorf(sqrtf(0.25f + 2.0f * available / dv) - 0.5f);
    return available / (n + 1.0f) + 0.5f * n * dv;
}

/* 按平均速度积分一拍，仅把局部增量转成整数，保留不足一格的位移。 */
static bool advance_reference(FocPos_t *next, const FocPosInput_t *in, float limit_rad_s)
{
    const float remaining = count_difference(in->target_counts, next->ref_counts) - next->fraction_counts;
    const float direction = (remaining < 0.0f) ? -1.0f : 1.0f;
    const float speed = direction * next->velocity_rad_s; /* 朝目标为正，rad/s */
    const float dv = next->cfg.accel_rad_s2 * in->dt_s;   /* 单拍速度增量上限，rad/s */
    if (!isfinite(dv) || (dv <= 0.0f))
    {
        return false;
    }

    /* 两侧转矩都被封住时，即使处于匀速段也暂停参考，避免空走。 */
    if (in->forbid_negative_accel && in->forbid_positive_accel)
    {
        return true;
    }

    /* 若本拍能够刹停，在一格的浮点舍入误差内直接落点，消除末拍残速。 */
    const bool landing = (speed >= 0.0f) && (speed <= dv) &&
                         (fabsf(remaining) <= 0.5f * speed * in->dt_s / next->rad_per_count + 1e-6f);
    float end_speed;
    if (landing)
    {
        end_speed = 0.0f;
    }
    else if (speed < 0.0f) /* 先减至零，下一拍再反向起步。 */
    {
        end_speed = fminf(0.0f, speed + dv);
    }
    else
    {
        /* 逐拍减速可能因舍入少降一个浮点间距，按保守减速度预留刹车余量。 */
        const float brake_dv = dv - FLT_EPSILON * speed;
        if (brake_dv <= 0.0f)
        {
            return false;
        }
        const float brake = braking_speed(fabsf(remaining) * next->rad_per_count, speed, in->dt_s, brake_dv);
        if (!isfinite(brake))
        {
            return false;
        }
        const float desired = fminf(limit_rad_s, brake);
        end_speed = fmaxf(speed - dv, fminf(speed + dv, desired));
    }
    const float velocity = direction * end_speed; /* 拍末机械角速度，rad/s */
    if ((in->forbid_negative_accel && (velocity < next->velocity_rad_s)) ||
        (in->forbid_positive_accel && (velocity > next->velocity_rad_s)))
    {
        return true;
    }

    const float step = 0.5f * (next->velocity_rad_s + velocity) * in->dt_s / next->rad_per_count;
    const float offset = next->fraction_counts + step; /* 相对当前整数参考的位移，格 */
    if (!isfinite(offset) || (fabsf(offset) >= 0x1p31f))
    {
        return false;
    }
    next->velocity_rad_s = velocity;
    if (landing)
    {
        next->ref_counts = in->target_counts;
        next->fraction_counts = 0.0f;
        return true;
    }
    const int32_t whole = (int32_t)offset; /* 本拍跨过的整数格数 */
    if (((whole > 0) && (next->ref_counts > INT64_MAX - whole)) ||
        ((whole < 0) && (next->ref_counts < INT64_MIN - whole)))
    {
        return false;
    }
    next->ref_counts += whole;
    next->fraction_counts = offset - (float)whole;
    return true;
}

FOC_POS_SLOW_FUNC FocPosOut_t FOC_Pos_Step(FocPos_t *pos, const FocPosInput_t *in)
{
    FocPosOut_t out = {0};
    if ((pos == NULL) || (in == NULL) || !pos->initialized || !config_valid(&pos->cfg) ||
        !isfinite(pos->rad_per_count) || (pos->rad_per_count <= 0.0f) ||
        !isfinite(pos->velocity_rad_s) || !isfinite(pos->fraction_counts) ||
        (fabsf(pos->fraction_counts) >= 1.0f) || !isfinite(in->dt_s) || (in->dt_s <= 0.0f) ||
        !isfinite(in->max_speed_rad_s) || (in->max_speed_rad_s < 0.0f) ||
        (pos->tracking && !in->has_target))
    {
        return out;
    }
    const float limit = (in->has_target && (in->max_speed_rad_s > 0.0f))
                            ? fminf(in->max_speed_rad_s, pos->cfg.max_speed_rad_s)
                            : pos->cfg.default_speed_rad_s;
    FocPos_t next = *pos;
    if (in->has_target && !advance_reference(&next, in, limit))
    {
        return out;
    }
    const float error_counts = count_difference(next.ref_counts, in->measured_counts) + next.fraction_counts;
    const float requested = next.cfg.kp * (error_counts * next.rad_per_count); /* rad/s */
    if (!isfinite(requested))
    {
        return out;
    }
    next.tracking = in->has_target;
    *pos = next;
    out.speed_reference_rad_s = fmaxf(-limit, fminf(requested, limit));
    out.valid = true;
    return out;
}
