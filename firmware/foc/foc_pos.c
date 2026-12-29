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

/* 校验位置环静态配置参数是否全部有限且满足上下界，合法返回 true */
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

/**
 * @brief  按离散梯形积分反解当前剩余距离允许的拍末刹车速度上限
 * @note   先扣除本拍起速贡献 v*dt/2，再按每拍最多降 dv 累加至零，用三角数边界给出整拍数 n，
 *         包含末拍不足 dv 的尾段，避免套用连续刹车公式导致晚刹一拍。
 * @param  distance_rad  距目标的剩余机械角幅值，单位：rad（须 >= 0）
 * @param  speed_rad_s   本拍起点沿目标方向的角速度，单位：rad/s
 * @param  dt_s          本慢环窗时长，单位：s（须 > 0）
 * @param  dv            考虑浮点舍入余量后的单拍保守减速量，单位：rad/s（须 > 0）
 * @return 本拍末尾允许的最大朝目标方向角速度，单位：rad/s（余量不足返回 0）
 */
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

/**
 * @brief  在临时副本上按梯形加减速与再生禁止约束推进一拍位置参考轨迹
 * @note   仅把单拍局部增量折算为整数格并保留小数余量 fraction_counts，防止大圈数浮点丢精。
 * @param  next         待更新的位置环状态临时副本指针
 * @param  in           本拍只读输入快照（含目标格数、dt_s 与再生禁止标志）
 * @param  limit_rad_s  本拍生效的速度上限，单位：rad/s（须 > 0）
 * @return true 表示轨迹推进或按再生约束安全暂停成功；false 表示数值溢出或步长非法
 */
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
