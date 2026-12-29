#include "servo_scope.h"
#include "servo_fault.h"
#include "board_cfg.h"
#include "servo_slow_prof.h"
#if BOARD_SWING_GAP_DIAG
#include "servo_swing_diag.h"
#endif
#include "bsp_power.h"
#include "bsp_uart.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

#define SERVO_SCOPE_UART_TIMEOUT_MS (20U)
#define SERVO_SCOPE_LINE_BUF_SIZE (128U)

#if defined(__ARMCC_VERSION)
#define SERVO_SCOPE_SLOW_FUNC __attribute__((noinline, section(".text.servo_slow")))
#define SCOPE_INLINE __attribute__((always_inline)) inline
#else
#define SCOPE_INLINE inline
#define SERVO_SCOPE_SLOW_FUNC
#endif
#define SERVO_SCOPE_WIN_OR_MASK                             \
    (SERVO_SCOPE_FLAG_FAULT_ANY | SERVO_SCOPE_FLAG_PI_SAT | \
     SERVO_SCOPE_FLAG_REGEN_CLAMP | SERVO_SCOPE_FLAG_GAP |  \
     SERVO_SCOPE_FLAG_STEP_APPLIED)

// 编译器强校验：确保单帧严格等于 32 字节（兼容C99/C11）
typedef char servo_scope_frame_size_check[sizeof(ServoScopeFrame_t) == 32 ? 1 : -1];

typedef union
{
    ServoScopeFrame_t frames[BOARD_SCOPE_FRAMES];
    ServoCalBin_t bins[BOARD_SCOPE_FRAMES];
} ServoScopeBuffer_t;

typedef char servo_scope_bin_size_check[sizeof(ServoCalBin_t) == 32U ? 1 : -1];
typedef char servo_scope_buffer_size_check[sizeof(ServoScopeBuffer_t) == 8192U ? 1 : -1];

static ServoScopeBuffer_t s_buffer;
static volatile ServoScopeOwner_t s_owner = SCOPE_OWNER_NONE;
static volatile ServoScopeState_t s_state = SCOPE_IDLE;
static volatile uint32_t s_write_idx = 0U;
static volatile uint16_t s_decim = 1U;
static volatile bool s_speed_mode = false;
static uint32_t s_export_idx = 0U;
static char s_line_buf[SERVO_SCOPE_LINE_BUF_SIZE];

#if BOARD_CAL_SCAN_ENABLED
/* 采集阶段仅慢环更新，冻结后主循环只读，直到导出成功。 */
static ServoCalScopeCfg_t s_cal_cfg;
static uint32_t s_cal_valid_samples;

#if BOARD_SLOW_PROF
uint32_t Servo_Scope_ProfValidSamples(void)
{
    return s_cal_valid_samples;
}
#endif

static uint32_t s_cal_finish_reason;
static uint32_t s_cal_fault_mask;
static uint16_t s_cal_flags;
static bool s_cal_export_ok;
/* 定长采集的速度 PI 反馈分量，逐慢拍累计，单位 A、A²。 */
static float s_feedback_min, s_feedback_max, s_feedback_mean, s_feedback_m2;
#endif

/* 降采样 (上一帧, 本帧] 窗内聚合状态（仅 20 kHz ISR 独占写入，Arm 时在临界区清零） */
static uint16_t s_win_ticks = 0U;
static bool s_win_has_valid = false;
static bool s_win_has_vbus = false;
static bool s_win_has_timing = false;
static bool s_win_timing_bad = false;
static bool s_win_moe_dropped = false;
static float s_win_max_vbus = 0.0f;
static uint16_t s_win_max_timing = 0U;
static uint16_t s_win_or_flags = 0U;
static ServoScopeFrame_t s_win_last_valid;

/* 校验波形录波降采样因子是否属于允许集合 {1, 20, 40, 80, 200} */
static bool scope_is_valid_decim(uint16_t decim)
{
    return (decim == 1U) || (decim == 20U) || (decim == 40U) || (decim == 80U) || (decim == 200U);
}

/* 清零波形降采样窗内聚合状态，仅在临界区 Arm 或单窗提交后调用 */
static void scope_reset_win(void)
{
    s_win_ticks = 0U;
    s_win_has_valid = false;
    s_win_has_vbus = false;
    s_win_has_timing = false;
    s_win_timing_bad = false;
    s_win_moe_dropped = false;
    s_win_max_vbus = 0.0f;
    s_win_max_timing = 0U;
    s_win_or_flags = 0U;
    memset(&s_win_last_valid, 0, sizeof(s_win_last_valid));
}

ServoScopeOwner_t Servo_Scope_GetOwner(void)
{
    return s_owner;
}

/* 两种格式共享 RECORDING，先核对归属再放行写入。 */
bool Servo_Scope_CanCapture(ServoScopeOwner_t writer)
{
    if (writer != s_owner)
    {
        return false;
    }
    const ServoScopeState_t state = s_state;
    switch (writer)
    {
    case SCOPE_OWNER_WAVEFORM:
        return (state == SCOPE_ARMED) || (state == SCOPE_RECORDING);
    case SCOPE_OWNER_CAL_BINS:
#if BOARD_CAL_SCAN_ENABLED
        return state == SCOPE_RECORDING;
#else
        return false;
#endif
    default:
        return false;
    }
}

void Servo_Scope_Init(void)
{
    uint32_t basepri = BSP_Power_EnterCritical();
    s_state = SCOPE_IDLE;
    s_owner = SCOPE_OWNER_NONE;
    s_write_idx = 0U;
    s_decim = 1U;
    s_speed_mode = false;
    s_export_idx = 0U;
#if BOARD_CAL_SCAN_ENABLED
    s_cal_export_ok = false;
#endif
    scope_reset_win();
    /* 波形完整覆盖后才允许导出。分箱在每次独占缓存后单独清零。 */
    BSP_Power_MemoryBarrier();
    BSP_Power_ExitCritical(basepri);
}

bool Servo_Scope_ArmWithDecim(uint16_t decim, bool speed_mode)
{
    if (!scope_is_valid_decim(decim))
    {
        return false;
    }

    bool ok = false;
    uint32_t basepri = BSP_Power_EnterCritical();
    if ((s_state == SCOPE_IDLE) && (s_owner == SCOPE_OWNER_NONE))
    {
        s_owner = SCOPE_OWNER_WAVEFORM;
        s_write_idx = 0U;
        s_export_idx = 0U;
        s_decim = decim;
        s_speed_mode = speed_mode;
        scope_reset_win();
        BSP_Power_MemoryBarrier();
        s_state = SCOPE_ARMED;
        ok = true;
    }
    BSP_Power_ExitCritical(basepri);
    return ok;
}

#if BOARD_CAL_SCAN_ENABLED
/* 校验标定分箱静态配置各物理量有限性、方向符号与映射边界，合法返回 true */
static bool scope_cal_cfg_valid(const ServoCalScopeCfg_t *cfg)
{
    if ((cfg == NULL) || (cfg->zero_mech_abz >= BOARD_ENC_CPR) ||
        !isfinite(cfg->speed_rad_s) || !isfinite(cfg->iq_limit_a) || (cfg->iq_limit_a <= 0.0f) ||
        !isfinite(cfg->deadtime_v) || (cfg->deadtime_v < 0.0f))
    {
        return false;
    }
    if (cfg->map_kind == CAL_BIN_MAP_FULL_360)
    {
        return ((cfg->dir_sign == 1) && (cfg->speed_rad_s > 0.0f)) ||
               ((cfg->dir_sign == -1) && (cfg->speed_rad_s < 0.0f));
    }
    return (cfg->map_kind == CAL_BIN_MAP_SWING_BIDIR) && (cfg->dir_sign == 0) &&
           (cfg->speed_rad_s > 0.0f) && (cfg->fit_limit_counts > 0) &&
           (cfg->fit_limit_counts < BOARD_ENC_CPR / 2) && (cfg->target_ticks == 0U);
}
bool Servo_Scope_ArmCalBins(const ServoCalScopeCfg_t *cfg)
{
    if (!scope_cal_cfg_valid(cfg))
    {
        return false;
    }
    const uint32_t basepri = BSP_Power_EnterCritical();
    if ((s_owner != SCOPE_OWNER_NONE) || (s_state != SCOPE_IDLE) || Servo_Fault_HasAny())
    {
        BSP_Power_ExitCritical(basepri);
        return false;
    }
    const uint32_t generation = Servo_Fault_GetGeneration();
    s_owner = SCOPE_OWNER_CAL_BINS;
    s_state = SCOPE_PREPARING;
    s_write_idx = 0U;
    s_export_idx = 0U;
    BSP_Power_MemoryBarrier();
    BSP_Power_ExitCritical(basepri);

    /* 允许 ADC、CAN 与 Break 在清零期间抢占。终检与发布之间禁止 Break 插入。 */
    s_cal_cfg = *cfg;
    s_cal_valid_samples = 0U;
    s_feedback_mean = s_feedback_m2 = 0.0f;
    s_feedback_min = s_feedback_max = 0.0f;
    s_cal_flags = 0U;
    s_cal_finish_reason = 0U;
    s_cal_fault_mask = 0U;
    s_cal_export_ok = false;
    memset(s_buffer.bins, 0, sizeof(s_buffer.bins));
    BSP_Power_MemoryBarrier();
    const uint32_t primask = BSP_Power_EnterFaultCritical();
    const bool ok = !Servo_Fault_HasAny() && (generation == Servo_Fault_GetGeneration()) &&
                    !BSP_Power_IsHwBreakPending();
    if (ok)
    {
        s_state = SCOPE_RECORDING;
    }
    else
    {
        s_state = SCOPE_IDLE;
        s_owner = SCOPE_OWNER_NONE;
    }
    BSP_Power_ExitFaultCritical(primask);
    return ok;
}

bool Servo_Scope_CancelCalArm(void)
{
    const uint32_t basepri = BSP_Power_EnterCritical();
    const bool cancel = (s_owner == SCOPE_OWNER_CAL_BINS) &&
                        (s_state == SCOPE_RECORDING) && (s_write_idx == 0U);
    if (cancel)
    {
        s_state = SCOPE_IDLE;
        s_owner = SCOPE_OWNER_NONE;
    }
    BSP_Power_ExitCritical(basepri);
    return cancel;
}

/**
 * @brief  将本拍标定样本的位置与方向映射到 0..255 分箱索引
 * @note   整圈模式按 16 格一箱划分 [0, 4096)；摆臂模式将 [-limit, +limit] 映射到正向 0..127 与反向 128..255。
 * @param  cfg     锁存的标定分箱配置只读指针
 * @param  sample  本拍样本只读指针（位置单位：格，方向 ±1）
 * @return 合法分箱索引 [0, 255]；位置越界、模式或方向无效时返回 -1
 */
static inline int32_t scope_cal_index(const ServoCalScopeCfg_t *cfg,
                                      const ServoCalSample_t *sample)
{
    const int32_t x = sample->position_counts;

    /* 1.整圈模式：4096个均分为 256箱 */
    if (cfg->map_kind == CAL_BIN_MAP_FULL_360)
    {
        if ((x < 0) || (x >= BOARD_ENC_CPR))
        {
            return -1;
        }
        return x >> 4;
    }

    /* 2.摆臂模式：获取拟合窗边界和参考运动方向 */
    const uint32_t limit = (uint32_t)cfg->fit_limit_counts;
    const int32_t dir = sample->dir_sign;

    /* 配置门禁保证 0 < limit < CPR/2。无符号平移后，左越界回绕到区间上方。 */
    const uint32_t shifted = (uint32_t)x + limit;
    if ((cfg->map_kind != CAL_BIN_MAP_SWING_BIDIR) ||
        (dir != 1 && dir != -1) || (shifted > 2U * limit))
    {
        return -1;
    }

    int32_t bin = (int32_t)(shifted * 64U / limit);

    /* 5.正端点保护，避免跨入反向分箱区 */
    if (bin == 128)
    {
        bin = 127;
    }

    /* 6. 正反向独立存储 */
    return (dir > 0) ? bin : bin + 128;
}

/**
 * @brief  使用 Welford 在线算法更新单箱样本计数、各通道均值与 q 轴电流二阶中心矩
 * @param  bin     目标分箱结构体指针
 * @param  sample  经有限性校验的本拍样本只读指针（电流 A、电压 V、转速 rad/s）
 */
static SCOPE_INLINE void scope_cal_update(ServoCalBin_t *bin, const ServoCalSample_t *sample)
{
    /* 单写者在本慢窗内完成更新，所有通道共享同一个 n 和倒数。 */
    const uint32_t n = bin->count + 1U;
    const float inv_count = 1.0f / (float)n;
    const float iq = sample->iq_a;
    const float delta = iq - bin->iq_mean_a;
    const float mean = bin->iq_mean_a + delta * inv_count;
    const float m2 = bin->iq_m2 + delta * (iq - mean);
    bin->count = n;
    bin->iq_mean_a = mean;
    bin->iq_m2 = m2 < 0.0f ? 0.0f : m2;
    bin->vq_mean_v += (sample->vq_v - bin->vq_mean_v) * inv_count;
    bin->speed_mean_rs += (sample->speed_rad_s - bin->speed_mean_rs) * inv_count;
    bin->vbus_mean_v += (sample->vbus_v - bin->vbus_mean_v) * inv_count;
    bin->id_mean_a += (sample->id_a - bin->id_mean_a) * inv_count;
}

SERVO_SCOPE_SLOW_FUNC void Servo_Scope_FlagCalWindowFromIsr(uint16_t flags)
{
    if (Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS))
    {
        s_cal_flags |= flags;
    }
}

uint32_t Servo_Scope_CalFinishReason(void)
{
    return s_cal_finish_reason;
}

bool Servo_Scope_FreezeCalBinsLocked(uint32_t finish_reason, uint32_t fault_mask)
{
    if (!Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS))
    {
        return false;
    }
    s_cal_finish_reason = finish_reason;
    s_cal_fault_mask = fault_mask;
    if (fault_mask != 0U)
    {
        s_cal_flags |= SERVO_SCOPE_FLAG_FAULT_ANY;
    }
    BSP_Power_MemoryBarrier();
    s_state = SCOPE_FULL;
    return true;
}

/* 定长 SPEED 专用的纹波统计和末拍冻结，避免 SWING 路径承担间接调用的寄存器保存。 */
static SERVO_SCOPE_SLOW_FUNC void update_feedback(float value)
{
    const float delta = value - s_feedback_mean;
    s_feedback_mean += delta / (float)s_cal_valid_samples;
    s_feedback_m2 += delta * (value - s_feedback_mean);
    s_feedback_min = s_cal_valid_samples == 1U ? value : fminf(s_feedback_min, value);
    s_feedback_max = s_cal_valid_samples == 1U ? value : fmaxf(s_feedback_max, value);
}

static SERVO_SCOPE_SLOW_FUNC void freeze_fixed_capture(void)
{
    const uint32_t primask = BSP_Power_EnterFaultCritical();
    const uint32_t mask = Servo_Fault_GetMask();
    const bool valid = (s_cal_cfg.speed_valid == NULL) || s_cal_cfg.speed_valid();
    const uint32_t reason = ((mask != 0U) || BSP_Power_IsHwBreakPending()) ? 2U : (valid ? 0U : 1U);
    (void)Servo_Scope_FreezeCalBinsLocked(reason, mask);
    BSP_Power_ExitFaultCritical(primask);
}

/* 唯一生产调用点在 Flash 慢环。允许 AC6 LTO 消除跨层结构体搬运。 */
#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
void Servo_Scope_AccumCalBinFromIsr(const ServoCalSample_t *sample)
{
    if (!Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS))
    {
        return;
    }
    /* 非法位置无法归箱；保留整趟异常，不把坏样本塞进边界箱。 */
    const int32_t index = (sample != NULL) ? scope_cal_index(&s_cal_cfg, sample) : -1;
    uint16_t flags = (sample != NULL) ? sample->flags : SERVO_SCOPE_FLAG_GAP;
    if ((index < 0) || ((uint32_t)index >= BOARD_SCOPE_FRAMES))
    {
#if BOARD_SWING_GAP_DIAG
        if ((s_cal_cfg.map_kind == CAL_BIN_MAP_SWING_BIDIR) &&
            ((sample == NULL) || !(flags & SERVO_SCOPE_FLAG_GAP))) g_swing_diag.scope_index++;
#endif
        flags |= SERVO_SCOPE_FLAG_GAP;
    }
    else
    {
        ServoCalBin_t *bin = &s_buffer.bins[index];
        if (((flags & SERVO_SCOPE_FLAG_GAP) != 0U) || !isfinite(sample->iq_a) ||
            !isfinite(sample->vq_v) || !isfinite(sample->speed_rad_s) ||
            !isfinite(sample->vbus_v) || !isfinite(sample->id_a) ||
            !isfinite(sample->pi_feedback_a))
        {
#if BOARD_SWING_GAP_DIAG
            /* 仅统计上游尚未置 GAP 的拒收，避免同一拍重复扣减。 */
            if ((s_cal_cfg.map_kind == CAL_BIN_MAP_SWING_BIDIR) &&
                !(flags & SERVO_SCOPE_FLAG_GAP)) g_swing_diag.scope_nonfinite++;
#endif
            flags |= SERVO_SCOPE_FLAG_GAP;
        }
        else
        {
            scope_cal_update(bin, sample);
            s_cal_valid_samples++;
            if (s_cal_cfg.target_ticks != 0U)
            {
                update_feedback(sample->pi_feedback_a);
            }
        }
        if (flags != 0U) bin->flags |= flags;
    }
    if (flags != 0U) s_cal_flags |= flags;
    /* 以经过的慢窗数决定何时冻结，缺样不能延长定长实验。 */
    BSP_Power_MemoryBarrier(); /* 完整分箱先于观测拍数发布 */
    s_write_idx++;
    if ((s_cal_cfg.target_ticks != 0U) && (s_write_idx >= s_cal_cfg.target_ticks))
    {
        freeze_fixed_capture();
    }
}
#else
bool Servo_Scope_ArmCalBins(const ServoCalScopeCfg_t *cfg)
{
    (void)cfg;
    return false;
}

bool Servo_Scope_CancelCalArm(void)
{
    return false;
}

void Servo_Scope_FlagCalWindowFromIsr(uint16_t flags)
{
    (void)flags;
}

uint32_t Servo_Scope_CalFinishReason(void)
{
    return 0U;
}

bool Servo_Scope_FreezeCalBinsLocked(uint32_t finish_reason, uint32_t fault_mask)
{
    (void)finish_reason;
    (void)fault_mask;
    return false;
}

void Servo_Scope_AccumCalBinFromIsr(const ServoCalSample_t *sample)
{
    (void)sample;
}
#endif

bool Servo_Scope_Arm(void)
{
    return Servo_Scope_ArmWithDecim(1U, false);
}

uint16_t Servo_Scope_GetDecim(void)
{
    return (s_owner == SCOPE_OWNER_WAVEFORM) ? s_decim : 1U;
}

bool Servo_Scope_IsSpeedMode(void)
{
    return (s_owner == SCOPE_OWNER_WAVEFORM) && s_speed_mode;
}

void Servo_Scope_CaptureFromIsr(const ServoScopeFrame_t *frame)
{
    Servo_Scope_CaptureSampleFromIsr(frame, true);
}

SERVO_SCOPE_SLOW_FUNC void Servo_Scope_CaptureSampleFromIsr(const ServoScopeFrame_t *sample, bool sample_valid)
{
    if ((sample == NULL) || !Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM))
    {
        return;
    }
    const ServoScopeState_t st = s_state;

    const uint16_t decim = s_decim;
    const uint16_t mode_flag = s_speed_mode ? SERVO_SCOPE_FLAG_SPEED_MODE : 0U;
    uint32_t idx = s_write_idx;

    /* decim == 1 或第 0 帧（SCOPE_ARMED 首拍）：单点直接落盘，零延迟锁定起始时刻 */
    if ((decim <= 1U) || (st == SCOPE_ARMED))
    {
        ServoScopeFrame_t out = *sample;
        if (!sample_valid)
        {
            out.id_ref = 0.0f;
            out.id_meas = 0.0f;
            out.iq_meas = 0.0f;
            out.vd_req = 0.0f;
            out.vd_eff = 0.0f;
            out.vbus = NAN;
            out.timing_ticks = 0U;
            out.flags = (uint16_t)((out.flags & (uint16_t)(~SERVO_SCOPE_FLAG_TIMING_VALID)) |
                                   SERVO_SCOPE_FLAG_GAP | mode_flag);
        }
        else
        {
            out.flags = (uint16_t)(out.flags | mode_flag);
        }

        if (st == SCOPE_ARMED)
        {
            s_state = SCOPE_RECORDING;
        }
        if (idx < BOARD_SCOPE_FRAMES)
        {
            s_buffer.frames[idx] = out;
            idx++;
            s_write_idx = idx;
        }
        scope_reset_win();
        if (idx >= BOARD_SCOPE_FRAMES)
        {
            BSP_Power_MemoryBarrier();
            s_state = SCOPE_FULL;
        }
        return;
    }

    /* decim > 1 且处于 RECORDING：严格按 (上一帧, 本帧] 窗内聚合，不丢单拍母线尖峰或事件标志 */
    s_win_ticks++;
    /* MOE 按全窗逻辑与聚合，缺样拍也不得掩盖短暂封波。 */
    if ((sample->flags & SERVO_SCOPE_FLAG_MOE_ENABLED) == 0U)
    {
        s_win_moe_dropped = true;
    }
    if (!sample_valid)
    {
        s_win_or_flags = (uint16_t)(s_win_or_flags | SERVO_SCOPE_FLAG_GAP |
                                    (sample->flags & SERVO_SCOPE_WIN_OR_MASK));
    }
    else
    {
        s_win_last_valid = *sample;
        s_win_has_valid = true;
        if (isfinite(sample->vbus) && (!s_win_has_vbus || (sample->vbus > s_win_max_vbus)))
        {
            s_win_max_vbus = sample->vbus;
            s_win_has_vbus = true;
        }
        if ((sample->flags & SERVO_SCOPE_FLAG_TIMING_VALID) != 0U)
        {
            if (!s_win_has_timing || (sample->timing_ticks > s_win_max_timing))
            {
                s_win_max_timing = sample->timing_ticks;
                s_win_has_timing = true;
            }
        }
        else if ((sample->flags & SERVO_SCOPE_FLAG_MOE_ENABLED) != 0U)
        {
            /* 开波态窗内只要有任意 1 拍测时失效/超时，整窗禁止标 TIMING_VALID 以防被其余正常拍掩盖 */
            s_win_timing_bad = true;
        }
        s_win_or_flags = (uint16_t)(s_win_or_flags | (sample->flags & SERVO_SCOPE_WIN_OR_MASK));
    }

    if (s_win_ticks < decim)
    {
        return;
    }

    ServoScopeFrame_t out;
    memset(&out, 0, sizeof(out));
    out.seq = sample->seq;
    if (s_win_has_valid)
    {
        out.id_ref = s_win_last_valid.id_ref;
        out.id_meas = s_win_last_valid.id_meas;
        out.iq_meas = s_win_last_valid.iq_meas;
        out.vd_req = s_win_last_valid.vd_req;
        out.vd_eff = s_win_last_valid.vd_eff;
        out.vbus = s_win_has_vbus ? s_win_max_vbus : NAN;
        out.timing_ticks = s_win_has_timing ? s_win_max_timing : 0U;
        const bool moe_continuous = !s_win_moe_dropped &&
                                    ((s_win_last_valid.flags & SERVO_SCOPE_FLAG_MOE_ENABLED) != 0U);
        out.flags = (uint16_t)((moe_continuous ? SERVO_SCOPE_FLAG_MOE_ENABLED : 0U) |
                               ((s_win_has_timing && !s_win_timing_bad) ? SERVO_SCOPE_FLAG_TIMING_VALID : 0U) |
                               s_win_or_flags | mode_flag);
    }
    else
    {
        /* 整窗无有效样本：绝不伪造 0 V，显式填 NAN 并置 GAP */
        out.vbus = NAN;
        out.timing_ticks = 0U;
        out.flags = (uint16_t)(s_win_or_flags | SERVO_SCOPE_FLAG_GAP | mode_flag);
    }

    if (idx < BOARD_SCOPE_FRAMES)
    {
        s_buffer.frames[idx] = out;
        idx++;
        s_write_idx = idx;
    }
    scope_reset_win();

    if (idx >= BOARD_SCOPE_FRAMES)
    {
        // 先落盘全部帧数据，再向主循环发布 SCOPE_FULL
        BSP_Power_MemoryBarrier();
        s_state = SCOPE_FULL;
    }
}
bool Servo_Scope_StartExport(void)
{
    /* 安全硬门禁：仅在录满且 MOE = 0 封波安全态下允许启动导出 */
    if ((s_owner != SCOPE_OWNER_WAVEFORM) || (s_state != SCOPE_FULL) || BSP_Power_IsMoeEnabled())
    {
        return false;
    }

    /* 配对 ISR 发布的 DMB，保证读取到完整的 256 帧数据 */
    BSP_Power_MemoryBarrier();
    s_export_idx = 0U;
    s_state = SCOPE_EXPORTING;

    static const char header[] = "seq,id_ref,id_meas,iq_meas,vd_req,vd_eff,vbus,timing_ticks,flags\r\n";
    if (!BSP_Uart_WriteBlocking((const uint8_t *)header,
                                (uint32_t)(sizeof(header) - 1U),
                                SERVO_SCOPE_UART_TIMEOUT_MS))
    {
        s_state = SCOPE_FULL;
        return false;
    }
    return true;
}

bool Servo_Scope_PollExport(bool *out_finished)
{
    if ((s_owner != SCOPE_OWNER_WAVEFORM) || (s_state != SCOPE_EXPORTING))
    {
        if (out_finished != NULL)
        {
            *out_finished = false;
        }
        return false;
    }

    /* 每行发送前复核 MOE = 0，若异常开波立即中止导出 */
    if (BSP_Power_IsMoeEnabled())
    {
        s_state = SCOPE_FULL;
        if (out_finished != NULL)
        {
            *out_finished = true;
        }
        return false;
    }

    if (s_export_idx < BOARD_SCOPE_FRAMES)
    {
        const ServoScopeFrame_t *f = &s_buffer.frames[s_export_idx];
        int n = snprintf(s_line_buf,
                         sizeof(s_line_buf),
                         "%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%u,%u\r\n",
                         (unsigned long)f->seq,
                         (double)f->id_ref,
                         (double)f->id_meas,
                         (double)f->iq_meas,
                         (double)f->vd_req,
                         (double)f->vd_eff,
                         (double)f->vbus,
                         (unsigned int)f->timing_ticks,
                         (unsigned int)f->flags);
        if ((n <= 0) || ((size_t)n >= sizeof(s_line_buf)) ||
            !BSP_Uart_WriteBlocking((const uint8_t *)s_line_buf,
                                    (uint32_t)n,
                                    SERVO_SCOPE_UART_TIMEOUT_MS))
        {
            s_state = SCOPE_FULL;
            if (out_finished != NULL)
            {
                *out_finished = true;
            }
            return false;
        }
        s_export_idx++;
    }

    if (s_export_idx >= BOARD_SCOPE_FRAMES)
    {
        /* 仅完整导出后释放共享区。失败时保留原数据以便重试。 */
        const uint32_t basepri = BSP_Power_EnterCritical();
        s_state = SCOPE_IDLE;
        s_owner = SCOPE_OWNER_NONE;
        BSP_Power_ExitCritical(basepri);
        if (out_finished != NULL)
        {
            *out_finished = true;
        }
        return true;
    }

    if (out_finished != NULL)
    {
        *out_finished = false;
    }
    return true;
}

#if BOARD_CAL_SCAN_ENABLED
/* 每次 Poll 只组装并发送一行。元数据也分行，避免在栈上另开大缓冲。 */
#define SERVO_SCOPE_CAL_HEADER_LINES 5U

/**
 * @brief  按行号将标定分箱元数据、CSV 表头或单箱统计值格式化到 s_line_buf
 * @param  line  待导出行号（0..4 为元数据与表头，5..260 对应分箱 0..255）
 * @return 写入字节数（>0 表示成功，<0 表示行号越界或格式化失败）
 */
static int scope_format_cal_line(uint32_t line)
{
    const ServoCalScopeCfg_t *cfg = &s_cal_cfg;
    switch (line)
    {
    case 0U:
        return snprintf(s_line_buf, sizeof(s_line_buf),
                        "# run_id=%lu,map_kind=%u,zero_counts=%lld,zero_mech_abz=%u,pi_pp_a=%.9g\r\n",
                        (unsigned long)cfg->run_id, (unsigned)cfg->map_kind,
                        (long long)cfg->zero_counts, (unsigned)cfg->zero_mech_abz,
                        (double)(s_feedback_max - s_feedback_min));
    case 1U:
        return snprintf(s_line_buf, sizeof(s_line_buf),
                        "# dir_sign=%d,speed_rad_s=%.9g,cycles=%lu,fit_limit_counts=%ld,pi_rms_a=%.9g\r\n",
                        (int)cfg->dir_sign, (double)cfg->speed_rad_s, (unsigned long)cfg->cycles,
                        (long)cfg->fit_limit_counts,
                        (double)(s_cal_valid_samples ? sqrtf(fmaxf(0.0f, s_feedback_m2) /
                                                          (float)s_cal_valid_samples) : 0.0f));
    case 2U:
        return snprintf(s_line_buf, sizeof(s_line_buf),
                        "# iq_limit_a=%.9g,deadtime_v=%.9g,ff_enabled=%u,sample_ticks=%lu\r\n",
                        (double)cfg->iq_limit_a, (double)cfg->deadtime_v,
                        (unsigned)cfg->ff_enabled, (unsigned long)s_write_idx);
    case 3U:
        return snprintf(s_line_buf, sizeof(s_line_buf),
                        "# finish_reason=%lu,valid_samples=%lu,fault_mask=%lu,flags_summary=%u\r\n",
                        (unsigned long)s_cal_finish_reason, (unsigned long)s_cal_valid_samples,
                        (unsigned long)s_cal_fault_mask, (unsigned)s_cal_flags);
    case 4U:
        return snprintf(s_line_buf, sizeof(s_line_buf),
                        "bin,count,iq_mean_a,iq_std_a,vq_mean_v,speed_mean_rs,vbus_mean_v,id_mean_a,flags\r\n");
    default:
        break;
    }
    const uint32_t index = line - SERVO_SCOPE_CAL_HEADER_LINES;
    if (index >= BOARD_SCOPE_FRAMES)
    {
        return -1;
    }
    const ServoCalBin_t *bin = &s_buffer.bins[index];
    /* 空箱无均值，单样本无标准差，用 NaN 标识，覆盖率由各分析模式分别核验。 */
    const bool valid = bin->count != 0U;
    float iq_std = NAN;
    if ((bin->count >= 2U) && isfinite(bin->iq_m2))
    {
        iq_std = sqrtf(fmaxf(0.0f, bin->iq_m2) / (float)(bin->count - 1U));
    }
    return snprintf(s_line_buf, sizeof(s_line_buf),
                    "%lu,%lu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%u\r\n",
                    (unsigned long)index, (unsigned long)bin->count,
                    (double)(valid ? bin->iq_mean_a : NAN), (double)iq_std,
                    (double)(valid ? bin->vq_mean_v : NAN), (double)(valid ? bin->speed_mean_rs : NAN),
                    (double)(valid ? bin->vbus_mean_v : NAN), (double)(valid ? bin->id_mean_a : NAN),
                    (unsigned)bin->flags);
}

/* 检查标定分箱导出安全前提：MOE=0、无软件故障且无硬件 Break 挂起 */
static bool scope_cal_export_safe(void)
{
    return !BSP_Power_IsMoeEnabled() && !Servo_Fault_HasAny() && !BSP_Power_IsHwBreakPending();
}

bool Servo_Scope_CalExportOk(void)
{
    return s_cal_export_ok;
}

bool Servo_Scope_StartCalExport(void)
{
    if ((s_owner != SCOPE_OWNER_CAL_BINS) || (s_state != SCOPE_FULL) || !scope_cal_export_safe())
    {
        return false;
    }
    BSP_Power_MemoryBarrier();
    s_export_idx = 0U;
    s_cal_export_ok = false;
    s_state = SCOPE_EXPORTING;
    return true;
}

bool Servo_Scope_PollCalExport(bool *out_finished)
{
    if (out_finished != NULL)
    {
        *out_finished = false;
    }
    if ((s_owner != SCOPE_OWNER_CAL_BINS) || (s_state != SCOPE_EXPORTING))
    {
        return false;
    }
    const int n = scope_format_cal_line(s_export_idx);
    bool ok = (n > 0) && ((size_t)n < sizeof(s_line_buf)) && scope_cal_export_safe() &&
              BSP_Uart_WriteBlocking((const uint8_t *)s_line_buf, (uint32_t)n, SERVO_SCOPE_UART_TIMEOUT_MS);
    if (ok && (++s_export_idx < SERVO_SCOPE_CAL_HEADER_LINES + BOARD_SCOPE_FRAMES) &&
        scope_cal_export_safe())
    {
        return true;
    }

    /* 最后一行发送期间仍可能触发 Break。只在终检通过后释放，失败从表头重试。 */
    const uint32_t primask = BSP_Power_EnterFaultCritical();
    ok = ok && (s_export_idx == SERVO_SCOPE_CAL_HEADER_LINES + BOARD_SCOPE_FRAMES) &&
         scope_cal_export_safe();
    s_cal_export_ok = ok;
    if (s_cal_cfg.export_ok != NULL)
    {
        *s_cal_cfg.export_ok = ok ? 1U : 0U;
    }
    s_state = ok ? SCOPE_IDLE : SCOPE_FULL;
    if (ok)
    {
        s_owner = SCOPE_OWNER_NONE;
    }
    BSP_Power_ExitFaultCritical(primask);
    if (out_finished != NULL)
    {
        *out_finished = true;
    }
    return ok;
}
#else
bool Servo_Scope_CalExportOk(void)
{
    return false;
}

bool Servo_Scope_StartCalExport(void)
{
    return false;
}

bool Servo_Scope_PollCalExport(bool *out_finished)
{
    if (out_finished != NULL)
    {
        *out_finished = false;
    }
    return false;
}
#endif

ServoScopeState_t Servo_Scope_GetState(void)
{
    return s_state;
}

void Servo_Scope_GetSnapshot(ServoScopeState_t *out_state, uint32_t *out_count)
{
    uint32_t basepri = BSP_Power_EnterCritical();
    ServoScopeState_t st = s_state;
    uint32_t cnt = s_write_idx;
    BSP_Power_ExitCritical(basepri);

    if (out_state != NULL)
    {
        *out_state = st;
    }
    if (out_count != NULL)
    {
        *out_count = cnt;
    }
}
