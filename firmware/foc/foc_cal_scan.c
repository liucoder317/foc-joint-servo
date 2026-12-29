#include "foc_cal_scan.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#if defined(__ARMCC_VERSION)
#define CAL_SLOW __attribute__((noinline, section(".text.foc_slow")))
#define CAL_INLINE __attribute__((always_inline)) inline
#else
#define CAL_INLINE inline
#define CAL_SLOW
#endif

#define CAL_TAU (6.2831853071795864769f)
#define CAL_COUNTS_PER_RAD (4096.0f / CAL_TAU)
#define CAL_STOP_MS 100U

/* 当前时刻的解析轨迹。位置只相对使能原点换算，不丢失大圈数下的单格精度。 */
typedef struct
{
    float position_rad; /* 机械位置，rad */
    float speed_rad_s;  /* 带方向轨迹速度，rad/s */
    bool survey;        /* 整圈预热后或摆臂往返段，排除进场、回零和停稳 */
    bool cruise;        /* 当前处于恒速段 */
    bool at_end;        /* 已走完减速段 */
} CalReference_t;

/**
 * @brief  校验本次标定轨迹在总时限与摆臂两端过渡区内是否物理可达
 * @param  scan  已完成时长与斜坡预计算的扫描状态指针
 * @return true 表示满足 >=25% 时间裕量及摆臂加减速行程余量；false 表示不可达
 */
static CAL_SLOW bool scan_reachable(const FocCalScan_t *scan)
{
    /* 两种模式都要为预计耗时（含停稳）预留至少 25% 的时间裕量。 */
    if ((scan->estimated_ms * 1.25f) > (scan->cfg.total_max_ms))
    {
        return false;
    }
    if (scan->cfg.kind == FOC_CAL_SCAN_SWING)
    {
        /* 从静止匀加速的角位移（rad）等于平均角速度乘以加速时间。
         * 对称减速需要相同的角度，两端各自的过渡区都要容得下这段行程。 */
        const float accel_angle_rad = 0.5f * scan->cfg.speed_rad_s * scan->ramp_s;
        /* 进场和回零只走一个半幅，必须同时容纳加速段和减速段。 */
        if ((accel_angle_rad > scan->cfg.settle_margin_rad) ||
            (2.0f * accel_angle_rad > scan->cfg.half_span_rad))
        {
            return false;
        }
    }

    return true;
}

/**
 * @brief  判断本拍实测样本是否落入稳速拟合采样窗
 * @param  scan      标定扫描运行态指针
 * @param  ref       当前时刻解析轨迹参考指针
 * @param  measured  相对开波原点的实测位移，单位：格
 * @return true 表示处于有效巡航段且满足模式位置窗，允许分箱记录；false 表示剔除
 */
static inline bool in_fit_window(const FocCalScan_t *scan, const CalReference_t *ref, int32_t measured)
{
    /* 只在正式扫描的恒速段分箱，排除预热、进场、回零及换向加减速。
     * cruise 描述参考轨迹，实测速度偏差需另行检查。 */
    if (!ref->survey || !ref->cruise)
    {
        return false;
    }
    /* 整圈扫描由 survey 限定采集圈数，正反转均覆盖全部机械角。 */
    if (scan->cfg.kind == FOC_CAL_SCAN_FULL_360)
    {
        return true;
    }
    if (scan->cfg.kind == FOC_CAL_SCAN_SWING)
    {
        /* 按相对开波原点的实测格数判断，含两端边界，避免跟踪误差让窗外样本混入。 */
        return (measured >= -scan->fit_limit_counts) &&
               (measured <= scan->fit_limit_counts);
    }
    /* 未知模式禁止采样。 */
    return false;
}

/**
 * @brief  按优先级执行六重低速标定保护并返回本拍首个触发原因
 * @note   仅返回首因编码并维护持续计时器，首因锁存与输出清零由外层 FOC_CalScan_Step 负责。
 * @param  scan      标定扫描运行态指针（更新跟踪超差/堵转/高流计时状态）
 * @param  in        本慢环窗只读测量快照
 * @param  ref       当前时刻解析轨迹参考指针
 * @param  measured  相对开波原点的实测位移，单位：格
 * @param  error     轨迹跟踪误差（参考减实测），单位：格
 * @return 首个命中的保护原因；无异常时返回 FOC_CAL_GUARD_NONE
 */
static CAL_INLINE FocCalGuardReason_t check_guards(FocCalScan_t *scan, const FocCalScanInput_t *in,
                                                 const CalReference_t *ref, int32_t measured, float error)
{
    /* 第一重保护：摆臂全程按实测位置检查硬限，恰好在边界时放行。 */
    if (scan->cfg.kind == FOC_CAL_SCAN_SWING)
    {
        if ((measured > scan->guard_limit_counts) ||
            (measured < -scan->guard_limit_counts))
        {
            return FOC_CAL_GUARD_ANGLE_LIMIT;
        }
    }

    /* 第二重保护：再生限流或夹零立断
     * 本慢窗内一旦发生再生限制，立即终止标定扫描，
     * 防止失去制动力矩后继续推进轨迹，解除限流时产生追迹冲击。
     */
    if (in->regen_active || in->regen_zero_forced)
    {
        return FOC_CAL_GUARD_REGEN_CLAMP;
    }

    /* 第三重保护：跟踪误差绝对值超过 80 格时，从首个超差样本开始计时。
     * 持续超过 50 ms 才报错，允许短时扰动。时间差以快环拍数为单位。 */
    if (fabsf(error) > 80.0f)
    {
        if (scan->track_since == 0U)
        {
            scan->track_since = in->elapsed_ticks;
        }
        else if ((in->elapsed_ticks - scan->track_since) > 50U * FOC_CAL_TICKS_PER_MS)
        {
            return FOC_CAL_GUARD_TRACK_ERR;
        }
    }
    else
    {
        /* 回到 ±80 格以内（含边界），下次超差重新计时。 */
        scan->track_since = 0U;
    }

    /* 第四重保护：恒速段电流幅值达到限流值的 70% 时，按 300 ms 固定窗检查进展。
     * 最低扫描速度也参与检测，换向时从当前位置重新开窗。 */
    const bool stall_enabled = ref->cruise && (fabsf(ref->speed_rad_s) >= 0.2f) &&
                               (fabsf(in->iq_meas_a) >= scan->stall_limit_a);

    if (stall_enabled)
    {
        const int32_t dir = (ref->speed_rad_s >= 0.0f) ? 1 : -1;

        if ((scan->stall_since == 0U) || (scan->stall_dir != dir))
        {
            scan->stall_since = in->elapsed_ticks;
            scan->stall_origin = measured;
            scan->stall_dir = dir;
        }
        else if ((in->elapsed_ticks - scan->stall_since) >=
                 300U * FOC_CAL_TICKS_PER_MS)
        {
            /* 沿命令方向计算净位移，反拖记为负值，恰好前进 15 格时放行。 */
            const int32_t progress = scan->stall_dir * (measured - scan->stall_origin);

            if (progress < 15)
            {
                return FOC_CAL_GUARD_STALL;
            }

            /* 同步更新起点，避免前一窗的位移掩盖本窗停滞。 */
            scan->stall_since = in->elapsed_ticks;
            scan->stall_origin = measured;
        }
    }
    else
    {
        scan->stall_since = 0U;
        scan->stall_origin = 0;
        scan->stall_dir = 0;
    }

    /* 第五重保护：正反向共用电流幅值门限，取本次限流值的 92%，上限为 1.85 A。
     * 降低扫描限流值时同步降低门限，仍能识别长时间接近限流的工况。 */
    const float high_limit = scan->high_limit_a;

    if (fabsf(in->iq_meas_a) > high_limit)
    {
        if (scan->high_since == 0U)
        {
            /* 独立记录本段高流的起点，位置误差恢复不影响高流计时。 */
            scan->high_since = in->elapsed_ticks;
        }
        else if ((in->elapsed_ticks - scan->high_since) >
                 2000U * FOC_CAL_TICKS_PER_MS)
        {
            return FOC_CAL_GUARD_HIGH_CURR_TIME;
        }
    }
    else
    {
        /* 电流幅值降至门限或以下，结束本段计时。 */
        scan->high_since = 0U;
    }

    /* 第六重保护：从本次开波起累计快环拍数，换向、回零和停稳等待均计入。
     * 局部异常恢复不延长总时限，恰好到达时限仍放行。 */
    if (in->elapsed_ticks > scan->cfg.total_max_ms * FOC_CAL_TICKS_PER_MS)
    {
        return FOC_CAL_GUARD_TOTAL_TIMEOUT;
    }
    return FOC_CAL_GUARD_NONE;
}
/**
 * @brief  校验标定扫描静态配置各字段的有限性与安全上下界
 * @param  cfg  待校验的标定扫描配置指针（仅只读，NULL 返回 false）
 * @return true 表示通用参数及对应模式（整圈/摆臂）的行程与余量约束全部合法；false 表示越界或非法
 */
static CAL_SLOW bool ranges_valid(const FocCalScanCfg_t *cfg)
{
    if ((cfg == NULL) || (cfg->cpr != 4096U) || (cfg->cycles < 1U) || (cfg->cycles > 6U) ||
        (cfg->total_max_ms == 0U) || (cfg->total_max_ms > 90000U) ||
        !isfinite(cfg->speed_rad_s) || (fabsf(cfg->speed_rad_s) < 0.2f) || (fabsf(cfg->speed_rad_s) > 5.0f) ||
        !isfinite(cfg->accel_rad_s2) || (cfg->accel_rad_s2 < 0.5f) || (cfg->accel_rad_s2 > 10.0f) ||
        !isfinite(cfg->iq_limit_a) || (cfg->iq_limit_a <= 0.0f) || (cfg->iq_limit_a > 2.0f) ||
        !isfinite(cfg->half_span_rad) || !isfinite(cfg->settle_margin_rad) || !isfinite(cfg->guard_margin_rad))
    {
        return false;
    }
    if (cfg->kind == FOC_CAL_SCAN_FULL_360)
    {
        return true;
    }
    return (cfg->kind == FOC_CAL_SCAN_SWING) && (cfg->speed_rad_s > 0.0f) &&
           (cfg->half_span_rad >= 0.26f) && (cfg->half_span_rad <= 1.361f) &&
           (cfg->settle_margin_rad >= 0.05f) && (cfg->settle_margin_rad <= 0.26f) &&
           (cfg->half_span_rad - cfg->settle_margin_rad >= 0.17f) && (cfg->guard_margin_rad > 0.0f) &&
           (cfg->half_span_rad + cfg->guard_margin_rad <= 1.4835f);
}

CAL_SLOW bool FOC_CalScan_Init(FocCalScan_t *scan, const FocCalScanCfg_t *cfg, int64_t zero_counts)
{
    if (scan == NULL)
    {
        return false;
    }
    if (!ranges_valid(cfg))
    {
        *scan = (FocCalScan_t){0};
        return false;
    }
    const float speed = fabsf(cfg->speed_rad_s);
    *scan = (FocCalScan_t){.cfg = *cfg, .zero_counts = zero_counts, .ramp_s = speed / cfg->accel_rad_s2};
    scan->half_ramp_s = 0.5f * scan->ramp_s;
    scan->stall_limit_a = 0.70f * cfg->iq_limit_a;
    scan->high_limit_a = fminf(1.85f, 0.92f * cfg->iq_limit_a);
    if (scan->cfg.kind == FOC_CAL_SCAN_SWING)
    {
        const float span = scan->cfg.half_span_rad;
        scan->guard_limit_counts = (int32_t)((span + scan->cfg.guard_margin_rad) * CAL_COUNTS_PER_RAD);
        scan->fit_limit_counts = (int32_t)((span - scan->cfg.settle_margin_rad) * CAL_COUNTS_PER_RAD);
        /* 对称梯形每段耗时为匀速走完全段的用时加一次加速时间。 */
        scan->entry_s = span / speed + scan->ramp_s;
        scan->pass_s = 2.0f * span / speed + scan->ramp_s;
        scan->motion_s = 2.0f * (scan->entry_s + (float)scan->cfg.cycles * scan->pass_s);
        scan->return_s = scan->motion_s - scan->entry_s;
    }
    else
    {
        /* 至少走过半圈且已加速完毕，再连续采足指定圈数。 */
        scan->entry_s = fmaxf(scan->ramp_s, 0.5f * (CAL_TAU / speed + scan->ramp_s));
        scan->pass_s = (float)scan->cfg.cycles * CAL_TAU / speed;
        scan->motion_s = scan->entry_s + scan->pass_s + scan->ramp_s;
    }
    scan->estimated_ms = (uint32_t)ceilf(scan->motion_s * 1000.0f) + CAL_STOP_MS;
    scan->initialized = scan_reachable(scan);
    return scan->initialized;
}

/**
 * @brief  按绝对时间解析计算当前时刻的梯形轨迹位置、速度与阶段标志
 * @note   由开波绝对时间直接闭式求解，避免逐拍数值积分产生漂移。
 * @param  scan  标定扫描运行态指针
 * @param  t     距本次开波起点的累计时间，单位：s
 * @return 包含机械位置(rad)、切向速度(rad/s)以及正式扫描/巡航/结束标志的参考结构体
 */
static CAL_INLINE CalReference_t reference_at(const FocCalScan_t *scan, float t)
{
    const FocCalScanCfg_t *cfg = &scan->cfg;
    const bool swing = (cfg->kind == FOC_CAL_SCAN_SWING);
    float duration = scan->motion_s; /* 当前梯形段时长，s */
    float start = 0.0f;              /* 段起点，rad */
    float speed = cfg->speed_rad_s;  /* 本段有符号巡航速度，rad/s */
    bool survey = false;
    if (t >= duration)
    {
        const float end = swing ? 0.0f : speed * (duration - scan->ramp_s);
        return (CalReference_t){.position_rad = end, .at_end = true};
    }
    if (swing)
    {
        if (t < scan->entry_s) /* 0 → 负端 */
        {
            duration = scan->entry_s;
            speed = -speed;
        }
        else if (t >= scan->return_s) /* 负端 → 0 */
        {
            start = -cfg->half_span_rad;
            t -= scan->return_s;
            duration = scan->entry_s;
        }
        else
        {
            t -= scan->entry_s;
            duration = scan->pass_s;
            /* 一趟的前两程分别减 0 和 duration，保留原单精度比较边界。 */
            bool reverse = false;
            if (t >= duration)
            {
                if (t < 2.0f * duration)
                {
                    t -= duration;
                    reverse = true;
                }
                else
                {
                    /* 只在第三程起读动态分母，阻止 AC6 提前除法和跨调用保存浮点寄存器。 */
                    const volatile float pass_s = duration;
                    const uint32_t pass = (uint32_t)(t / pass_s);
                    t -= (float)pass * duration;
                    reverse = (pass & 1U) != 0U;
                }
            }
            start = reverse ? cfg->half_span_rad : -cfg->half_span_rad;
            speed = reverse ? -speed : speed;
            survey = true;
        }
    }
    else
    {
        survey = (t >= scan->entry_s) && (t < scan->entry_s + scan->pass_s);
    }
    const float ramp = scan->ramp_s;
    const float left = duration - t;
    CalReference_t ref = {.survey = survey};
    if (t < ramp)
    {
        ref.speed_rad_s = swing ? copysignf(cfg->accel_rad_s2, speed) * t : speed * (t / ramp);
        ref.position_rad = start + 0.5f * ref.speed_rad_s * t;
    }
    else if (left < ramp)
    {
        ref.speed_rad_s = swing ? copysignf(cfg->accel_rad_s2, speed) * left : speed * (left / ramp);
        ref.position_rad = start + speed * (duration - ramp) - 0.5f * ref.speed_rad_s * left;
    }
    else
    {
        ref.cruise = true;
        ref.speed_rad_s = speed;
        ref.position_rad = start + speed * (t - scan->half_ramp_s);
    }
    return ref;
}

/* 唯一生产调用点在 Flash 慢环。允许 AC6 LTO 消除跨层结构体搬运。 */
#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
FocCalScanOut_t FOC_CalScan_Step(FocCalScan_t *scan, const FocCalScanInput_t *in)
{
    if ((scan == NULL) || !scan->initialized)
    {
        return (FocCalScanOut_t){.reason = FOC_CAL_GUARD_INVALID_INPUT};
    }
    if ((scan->reason != FOC_CAL_GUARD_NONE) || scan->finished)
    {
        return (FocCalScanOut_t){.reason = scan->reason, .finished = scan->finished};
    }
    if ((in == NULL) || !isfinite(in->speed_meas_rad_s) || !isfinite(in->iq_meas_a) ||
        (in->elapsed_ticks <= scan->last_ticks))
    {
        scan->reason = FOC_CAL_GUARD_INVALID_INPUT;
        return (FocCalScanOut_t){.reason = scan->reason};
    }
    /* 先作无符号差。按最大速度和 90 s 限时，合法行程远小于 2^30 格。 */
    const bool negative = in->total_counts < scan->zero_counts;
    const uint64_t distance = negative ? (uint64_t)scan->zero_counts - (uint64_t)in->total_counts
                                       : (uint64_t)in->total_counts - (uint64_t)scan->zero_counts;
    if (distance > (uint64_t)(INT32_MAX / 2))
    {
        scan->reason = FOC_CAL_GUARD_INVALID_INPUT;
        return (FocCalScanOut_t){.reason = scan->reason};
    }
    const int32_t measured = negative ? -(int32_t)distance : (int32_t)distance;
    scan->measured_counts = measured;
    const CalReference_t ref = reference_at(scan, (float)in->elapsed_ticks / 20000.0f);
    const float counts = ref.position_rad * CAL_COUNTS_PER_RAD;
    const float error = counts - (float)measured;
    scan->reason = check_guards(scan, in, &ref, measured, error);
    /* 跨过完整慢窗就无法证明连续停稳，不能用缺测时长补足 100 ms。 */
    if (in->elapsed_ticks - scan->last_ticks >= 2U * FOC_CAL_TICKS_PER_MS)
    {
        scan->stopped_since = 0U;
    }
    scan->last_ticks = in->elapsed_ticks;
    if (scan->reason != FOC_CAL_GUARD_NONE)
    {
        return (FocCalScanOut_t){.reason = scan->reason};
    }
    if (ref.at_end && (fabsf(in->speed_meas_rad_s) < 0.25f) &&
        (fabsf(error) <= 20.0f))
    {
        if (scan->stopped_since == 0U)
        {
            scan->stopped_since = in->elapsed_ticks;
        }
        scan->finished = (in->elapsed_ticks - scan->stopped_since >= CAL_STOP_MS * FOC_CAL_TICKS_PER_MS);
        if (scan->finished)
        {
            return (FocCalScanOut_t){.at_end = true, .finished = true};
        }
    }
    else
    {
        scan->stopped_since = 0U;
    }
    return (FocCalScanOut_t){.ref_counts = counts, .speed_rad_s = ref.speed_rad_s, .error_counts = error, .capture = in_fit_window(scan, &ref, measured), .at_end = ref.at_end};
}
