#include "foc_encoder.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(__ARMCC_VERSION)
#define FOC_ENC_SLOW_FUNC __attribute__((noinline, section(".text.foc_slow")))
#else
#define FOC_ENC_SLOW_FUNC
#endif

static const float FOC_ENCODER_TWO_PI = 6.2831853071795864769f;

/* 32 位无符号饱和加法：先判余量，杜绝溢出回绕 */
static uint32_t encoder_sat_add_u32(uint32_t a, uint32_t b)
{
    if (b > (UINT32_MAX - a))
    {
        return UINT32_MAX;
    }
    return a + b;
}

/* 仅清零软 M/T 运行期计数与标志（保留 mt_configured 与配置阈值） */
static void encoder_clear_mt_runtime(FocEncoder_t *enc)
{
    enc->mt_anchor_valid = false;
    enc->mt_edge_seen = false;
    enc->mt_timed_out = false;
    enc->mt_anchor_counts = 0;
    enc->mt_last_edge_counts = 0;
    enc->mt_ticks_since_anchor = 0U;
    enc->mt_edge_interval_ticks = 0U;
    enc->mt_ticks_since_last_edge = 0U;
}

/* 非 2 的幂通用回退：留置 Flash 避免把 64 位软除法带入 20 kHz CCMRAM 热路径 */
FOC_ENC_SLOW_FUNC static void encoder_update_angles_non_pow2(FocEncoder_t *enc)
{
    /* 先分别取余再扣偏置避免 int64 减法溢出，保持原除法舍入行为 */
    const int64_t cpr = (int64_t)enc->cfg.cpr;
    int64_t total_mod = enc->total_counts % cpr;
    if (total_mod < 0)
    {
        total_mod += cpr;
    }
    int64_t offset_mod = (int64_t)enc->zero_offset_counts % cpr;
    if (offset_mod < 0)
    {
        offset_mod += cpr;
    }
    int64_t wrapped = total_mod - offset_mod;
    if (wrapped < 0)
    {
        wrapped += cpr;
    }
    const uint32_t wrapped_u32 = (uint32_t)wrapped;
    enc->mech_angle_rad = ((float)wrapped_u32 / (float)enc->cfg.cpr) * FOC_ENCODER_TWO_PI;

    const uint32_t elec_u32 = (uint32_t)(((int64_t)wrapped_u32 * (int64_t)enc->cfg.pole_pairs) % cpr);
    enc->elec_angle_rad = ((float)elec_u32 / (float)enc->cfg.cpr) * FOC_ENCODER_TWO_PI;
}

/* 根据累计格数与零点偏移，更新 [0, 2π) 机械角度和电角度 */
static void encoder_update_angles(FocEncoder_t *enc)
{
    if (enc->cpr_is_pow2)
    {
        /* 减法前先分别转无符号截断，规避 int64 有符号溢出 UB；对 2^k 模数，
         * 二补码低 32 位差值按位与 (cpr - 1) 数学上恒等于非负欧几里得余数 [0, cpr - 1] */
        const uint32_t total_u32 = (uint32_t)(uint64_t)enc->total_counts;
        const uint32_t zero_u32 = (uint32_t)(uint64_t)(int64_t)enc->zero_offset_counts;
        const uint32_t wrapped_u32 = (total_u32 - zero_u32) & enc->cpr_mask;
        /* 无符号 32 位乘积模 2^32 回绕后再与 (2^k - 1) 相与，恒等于模 2^k */
        const uint32_t elec_u32 = (wrapped_u32 * (uint32_t)enc->cfg.pole_pairs) & enc->cpr_mask;

        enc->mech_angle_rad = (float)wrapped_u32 * enc->inv_cpr_two_pi;
        enc->elec_angle_rad = (float)elec_u32 * enc->inv_cpr_two_pi;
        return;
    }

    encoder_update_angles_non_pow2(enc);
}

bool FOC_Encoder_Init(FocEncoder_t *enc, const FocEncoderCfg_t *cfg, uint16_t init_raw_cnt)
{
    if (enc == NULL)
    {
        return false;
    }
    memset(enc, 0, sizeof(*enc));

    if (cfg == NULL || cfg->cpr == 0U || cfg->cpr > FOC_ENCODER_MAX_CPR || cfg->pole_pairs == 0U ||
        ((cfg->dir != 1) && (cfg->dir != -1)) || !isfinite(cfg->speed_lpf_alpha) ||
        (cfg->speed_lpf_alpha <= 0.0f) || (cfg->speed_lpf_alpha > 1.0f))
    {
        return false;
    }

    enc->cfg = *cfg;
    enc->cpr_is_pow2 = ((cfg->cpr & (cfg->cpr - 1U)) == 0U);
    enc->cpr_mask = enc->cpr_is_pow2 ? (cfg->cpr - 1U) : 0U;
    enc->inv_cpr_two_pi = FOC_ENCODER_TWO_PI / (float)cfg->cpr;
    enc->last_raw_cnt = init_raw_cnt;
    enc->total_counts = (int64_t)init_raw_cnt * (int64_t)cfg->dir; // 保留上电绝对初始位置
    enc->last_speed_counts = enc->total_counts;                    // 让上电第一拍测速增量为 0，不跳变
    enc->initialized = true;
    encoder_update_angles(enc);
    return true;
}

void FOC_Encoder_Reset(FocEncoder_t *enc, uint16_t raw_cnt)
{
    if ((enc == NULL) || (!enc->initialized))
    {
        return;
    }
    enc->last_raw_cnt = raw_cnt;

    enc->total_counts = (int64_t)raw_cnt * (int64_t)enc->cfg.dir;

    enc->last_speed_counts = enc->total_counts;

    enc->speed_raw_rad_s = 0.0f;

    enc->speed_rad_s = 0.0f;

    encoder_clear_mt_runtime(enc);

    encoder_update_angles(enc);
}

FOC_ENC_SLOW_FUNC uint16_t FOC_Encoder_GetMechCounts(const FocEncoder_t *enc)
{
    if ((enc == NULL) || !enc->initialized || (enc->cfg.cpr != 4096U))
    {
        return 0U;
    }
    /* 先截取低位再做无符号减法，避免 INT64_MIN 扣正偏移时溢出。 */
    return (uint16_t)(((uint32_t)enc->total_counts - (uint32_t)enc->zero_offset_counts) & 0x0FFFU);
}

void FOC_Encoder_SetZero(FocEncoder_t *enc)
{
    if ((enc == NULL) || (!enc->initialized))
    {
        return;
    }

    if (enc->cpr_is_pow2)
    {
        enc->zero_offset_counts = (int32_t)(((uint32_t)(uint64_t)enc->total_counts) & enc->cpr_mask);
    }
    else
    {
        const int64_t cpr = (int64_t)enc->cfg.cpr;
        int64_t offset = enc->total_counts % cpr;
        if (offset < 0)
        {
            offset += cpr;
        }
        enc->zero_offset_counts = (int32_t)offset;
    }
    encoder_update_angles(enc);
}

bool FOC_Encoder_UpdateAngle(FocEncoder_t *enc, uint16_t raw_cnt)
{
    if ((enc == NULL) || (!enc->initialized))
    {
        return false;
    }
    /* 16 位无符号差分后强转有符号，自动处理 65535<->0 回绕并规避整型提升 */
    const int16_t delta_raw = (int16_t)(uint16_t)(raw_cnt - enc->last_raw_cnt);
    enc->last_raw_cnt = raw_cnt;
    enc->total_counts += (int64_t)delta_raw * (int64_t)enc->cfg.dir;
    encoder_update_angles(enc);
    return true;
}

bool FOC_Encoder_UpdateSpeed(FocEncoder_t *enc, float dt_s)
{
    if ((enc == NULL) || (!enc->initialized) || !isfinite(dt_s) || (dt_s <= 0.0f))
    {
        return false;
    }
    const int64_t delta_counts = enc->total_counts - enc->last_speed_counts;

    const float speed_raw = ((float)delta_counts / (float)enc->cfg.cpr) * (FOC_ENCODER_TWO_PI / dt_s);
    if (!isfinite(speed_raw))
    {
        return false;
    }
    const float alpha = enc->cfg.speed_lpf_alpha;
    enc->last_speed_counts = enc->total_counts;
    enc->speed_raw_rad_s = speed_raw;
    /* （数学上等价于 alpha * speed_raw + (1 - alpha) * speed_rad_s;
     但少做 1 次乘法，且 alpha = 1.0f 时精确无误差） */
    enc->speed_rad_s += alpha * (speed_raw - enc->speed_rad_s);
    return true;
}

/* 注入已标定的零点偏移（冷启动种子后调用，避免再次动轴找零） */
bool FOC_Encoder_SetZeroOffset(FocEncoder_t *enc, int32_t offset_counts)
{
    /* 校验指针、初始化状态与合法范围 [0, cpr) */
    if (enc == NULL || !enc->initialized ||
        offset_counts < 0 || (uint32_t)offset_counts >= enc->cfg.cpr)
    {
        return false;
    }
    enc->zero_offset_counts = offset_counts;
    encoder_update_angles(enc);
    return true;
}

/* 带单拍跳变拒收的角度更新（|delta_raw| > max_delta 时保持原状态不污染 total_counts） */
bool FOC_Encoder_UpdateAngleChecked(FocEncoder_t *enc, uint16_t raw_cnt, uint16_t max_delta)
{
    if (enc == NULL || !enc->initialized || max_delta == 0U || max_delta > 32767U)
    {
        return false;
    }
    const int16_t delta_raw = (int16_t)(uint16_t)(raw_cnt - enc->last_raw_cnt);
    /* 先拓宽至 int32_t 再取绝对值，规避 delta_raw == -32768 取负溢出 */
    const int32_t abs_delta = (delta_raw >= 0) ? (int32_t)delta_raw : -(int32_t)delta_raw;

    if (abs_delta > (int32_t)max_delta)
    {
        /* 异常单拍直接拒收，不改 last_raw_cnt / total_counts 与输出角度 */
        return false;
    }
    enc->last_raw_cnt = raw_cnt;
    enc->total_counts += (int64_t)delta_raw * (int64_t)enc->cfg.dir;
    encoder_update_angles(enc);
    return true;
}

/* 以首帧为基准展开求跨零环形均值与极差，避免 0/modulus 交界处算术平均翻车 */
bool FOC_Encoder_CircularMean(const uint16_t *samples,
                              uint32_t count,
                              uint32_t modulus,
                              uint16_t *out_mean,
                              uint32_t *out_span)
{
    if ((samples == NULL || out_mean == NULL || count == 0U) ||
        modulus < 2U || modulus > 65536U || ((modulus & 1U) != 0U) ||
        ((uint32_t)samples[0] >= modulus))
    {
        return false;
    }

    const int64_t mod = (int64_t)modulus;
    const int64_t half = mod / 2;
    const int64_t x0 = (int64_t)samples[0];
    int64_t sum_d = 0;
    int64_t min_d = 0;
    int64_t max_d = 0;

    for (uint32_t k = 0U; k < count; k++)
    {
        if ((uint32_t)samples[k] >= modulus)
        {
            return false;
        }
        /* 将每帧相对首帧 x0 的差展开到最短有符号区间 [-half, half - 1] */
        int64_t d = ((int64_t)samples[k] - x0) % mod;
        if (d < 0)
        {
            d += mod;
        }
        if (d >= half)
        {
            d -= mod;
        }
        sum_d += d;
        if (d < min_d)
        {
            min_d = d;
        }
        if (d > max_d)
        {
            max_d = d;
        }
    }

    /* 对称四舍五入求平均偏移，再加回基准 x0 并归一化到 [0, mod - 1] */
    const int64_t n = (int64_t)count;
    const int64_t avg_d = (sum_d >= 0) ? ((sum_d + (n / 2)) / n) : ((sum_d - (n / 2)) / n);
    int64_t mean = (x0 + avg_d) % mod;
    if (mean < 0)
    {
        mean += mod;
    }

    *out_mean = (uint16_t)mean;
    if (out_span != NULL)
    {
        *out_span = (uint32_t)(max_d - min_d);
    }
    return true;
}

/* 将 val 低 bits 位二进制左右反转，供 KTH7823 CRC-4/ITU 输入/输出反转使用 */
static uint32_t reverse_bits(uint32_t val, uint8_t bits)
{
    uint32_t rev = 0U;
    for (uint8_t i = 0U; i < bits; i++)
    {
        if (((val >> i) & 1U) != 0U)
        {
            rev |= (1UL << (uint32_t)(bits - 1U - i));
        }
    }
    return rev;
}

/* 按 KTH7823 规格书 §3.6：补齐 16 位后逐字节反转，除 x^4 + x + 1 (0x13)，再反转 4 位余数 */
uint8_t FOC_Encoder_Crc4Itu(uint16_t angle_12bit)
{
    const uint16_t masked = (uint16_t)(angle_12bit & 0x0FFFU);
    const uint32_t hi = reverse_bits((uint32_t)((masked >> 8U) & 0xFFU), 8U);
    const uint32_t lo = reverse_bits((uint32_t)(masked & 0xFFU), 8U);
    uint32_t data = (hi << 12U) | (lo << 4U);

    for (int i = 19; i >= 4; i--)
    {
        if (((data >> (uint32_t)i) & 1U) != 0U)
        {
            data ^= (0x13UL << (uint32_t)(i - 4));
        }
    }
    return (uint8_t)reverse_bits(data & 0x0FUL, 4U);
}

bool FOC_Encoder_ConfigMt(FocEncoder_t *enc, uint32_t timeout_ticks, uint32_t max_dt_ticks)
{
    if ((enc == NULL) || (!enc->initialized) ||
        (timeout_ticks == 0U) || (max_dt_ticks == 0U) || (max_dt_ticks > timeout_ticks))
    {
        return false;
    }

    enc->mt_timeout_ticks = timeout_ticks;
    enc->mt_max_dt_ticks = max_dt_ticks;
    enc->mt_configured = true;
    FOC_Encoder_ResetSpeedState(enc);
    return true;
}

void FOC_Encoder_ResetSpeedState(FocEncoder_t *enc)
{
    if ((enc == NULL) || (!enc->initialized))
    {
        return;
    }

    enc->last_speed_counts = enc->total_counts;
    enc->speed_raw_rad_s = 0.0f;
    enc->speed_rad_s = 0.0f;
    encoder_clear_mt_runtime(enc);
}

bool FOC_Encoder_UpdateAngleCheckedMt(FocEncoder_t *enc,
                                      uint16_t raw_cnt,
                                      uint16_t max_delta,
                                      uint32_t dt_ticks)
{
    if ((enc == NULL) || (!enc->initialized) || (!enc->mt_configured) ||
        (max_delta == 0U) || (max_delta > 32767U) ||
        (dt_ticks == 0U) || (dt_ticks > enc->mt_max_dt_ticks))
    {
        return false;
    }

    const int16_t delta_raw = (int16_t)(uint16_t)(raw_cnt - enc->last_raw_cnt);
    const int32_t abs_delta = (delta_raw >= 0) ? (int32_t)delta_raw : -(int32_t)delta_raw;
    if (abs_delta > (int32_t)max_delta)
    {
        return false;
    }

    const int64_t delta_counts = (int64_t)delta_raw * (int64_t)enc->cfg.dir;
    enc->last_raw_cnt = raw_cnt;
    enc->total_counts += delta_counts;
    encoder_update_angles(enc);

    /* 软 M/T 边沿记账（纯整数零浮点）：覆盖旧静默前先判整数拍超时断档 */
    if (!enc->mt_anchor_valid)
    {
        if (delta_counts != 0)
        {
            enc->mt_anchor_counts = enc->total_counts;
            enc->mt_last_edge_counts = enc->total_counts;
            enc->mt_ticks_since_anchor = 0U;
            enc->mt_edge_interval_ticks = 0U;
            enc->mt_ticks_since_last_edge = 0U;
            enc->mt_anchor_valid = true;
            enc->mt_edge_seen = false;
        }
    }
    else
    {
        const uint32_t next_idle = encoder_sat_add_u32(enc->mt_ticks_since_last_edge, dt_ticks);
        if (next_idle >= enc->mt_timeout_ticks)
        {
            enc->mt_timed_out = true;
            if (delta_counts != 0)
            {
                /* 超时同拍恰好来新边沿：仅以该边沿重锚，不拿停机前旧锚点估速 */
                enc->mt_anchor_counts = enc->total_counts;
                enc->mt_last_edge_counts = enc->total_counts;
                enc->mt_ticks_since_anchor = 0U;
                enc->mt_edge_interval_ticks = 0U;
                enc->mt_ticks_since_last_edge = 0U;
                enc->mt_anchor_valid = true;
                enc->mt_edge_seen = false;
            }
            else
            {
                enc->mt_anchor_valid = false;
                enc->mt_edge_seen = false;
                enc->mt_ticks_since_anchor = 0U;
                enc->mt_edge_interval_ticks = 0U;
                enc->mt_ticks_since_last_edge = 0U;
            }
        }
        else
        {
            enc->mt_ticks_since_anchor = encoder_sat_add_u32(enc->mt_ticks_since_anchor, dt_ticks);
            if (delta_counts != 0)
            {
                enc->mt_last_edge_counts = enc->total_counts;
                enc->mt_edge_interval_ticks = enc->mt_ticks_since_anchor;
                enc->mt_ticks_since_last_edge = 0U;
                enc->mt_edge_seen = true;
            }
            else
            {
                enc->mt_ticks_since_last_edge = next_idle;
            }
        }
    }

    return true;
}

/* 超过常规范围时保留全宽幅值，含 INT64_MIN 到 INT64_MAX 的跨端点差。 */
static FOC_ENC_SLOW_FUNC float wide_delta_counts(uint64_t magnitude, bool negative)
{
    const float value = (float)magnitude;
    return negative ? -value : value;
}

/* AC6 LTO 在 Flash 慢环调用点展开，折叠固定时基。 */
#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
bool FOC_Encoder_UpdateSpeedMt(FocEncoder_t *enc, float fast_ts_s)
{
    if ((enc == NULL) || (!enc->initialized) || (!enc->mt_configured) ||
        !isfinite(fast_ts_s) || (fast_ts_s <= 0.0f) ||
        !isfinite(enc->speed_raw_rad_s) || !isfinite(enc->speed_rad_s))
    {
        return false;
    }

    const float cpr_f = (float)enc->cfg.cpr;
    const float alpha = enc->cfg.speed_lpf_alpha;
    const bool timed_out = enc->mt_timed_out;

    const bool advance = enc->mt_anchor_valid && enc->mt_edge_seen;
    uint32_t idle_ticks = 0U;
    float speed_raw = timed_out ? 0.0f : enc->speed_raw_rad_s;
    const float lpf_base = timed_out ? 0.0f : enc->speed_rad_s;
    bool clear_lpf_direct = false;

    if (advance)
    {
        if (enc->mt_edge_interval_ticks == 0U)
        {
            return false;
        }
        if (enc->mt_edge_interval_ticks == UINT32_MAX)
        {
            /* 拍数已饱和：清零速度与 LPF，并以末次边沿重锚 */
            speed_raw = 0.0f;
            clear_lpf_direct = true;
        }
        else
        {
            const int64_t last = enc->mt_last_edge_counts;
            const int64_t anchor = enc->mt_anchor_counts;
            const uint32_t edge = enc->mt_edge_interval_ticks;
            const uint32_t idle = enc->mt_ticks_since_last_edge;
            uint32_t interval = edge;
            float counts;
            const bool regular = ((idle | edge) <= UINT16_MAX) &&
                                 (fast_ts_s >= 1e-9f) && (fast_ts_s <= 1.0f);
            /* 仅高 33 位相同时，低 32 位模差 ±1 才可直接认作有符号单格。
             * 跨零、跨高字和极端点均由下方全宽路径处理。 */
            const uint32_t step = (uint32_t)last - (uint32_t)anchor;
            if (regular && (((uint64_t)last ^ (uint64_t)anchor) <= INT32_MAX) &&
                ((step == 1U) || (step == UINT32_MAX)))
            {
                /* 单格时两式分子等幅，较长间隔限速。等值沿用原双算。 */
                interval = idle > edge ? idle : edge;
                if (idle == edge) idle_ticks = idle;
                counts = (step == 1U) ? 1.0f : -1.0f;
            }
            else
            {
                const bool negative = last < anchor;
                const uint64_t magnitude = negative ? (uint64_t)anchor - (uint64_t)last
                                                    : (uint64_t)last - (uint64_t)anchor;
                /* 常规时基下分母、速度有限。65535² 可用 uint32_t 精确表示；
                 * 不等时至少相差 1/65535，远大于浮点舍入。等值仍按原两式取小。 */
                if (regular && (magnitude <= UINT16_MAX))
                {
                    uint32_t steps = (uint32_t)magnitude;
                    const uint32_t product = steps * idle;
                    if (product > edge)
                    {
                        interval = idle;
                        steps = 1U;
                    }
                    else if (product == edge)
                    {
                        idle_ticks = idle;
                    }
                    counts = (float)(negative ? -(int32_t)steps : (int32_t)steps);
                }
                else
                {
                    counts = wide_delta_counts(magnitude, negative);
                    idle_ticks = idle;
                }
            }
            const float dt_edge = (float)interval * fast_ts_s;
            const float denom = cpr_f * dt_edge;
            if (!isfinite(dt_edge) || (dt_edge <= 0.0f) || !isfinite(denom) || (denom <= 0.0f))
            {
                return false;
            }
            speed_raw = (counts * FOC_ENCODER_TWO_PI) / denom;
            if (!isfinite(speed_raw)) return false;
        }
    }
    else if (enc->mt_anchor_valid && !timed_out)
    {
        idle_ticks = enc->mt_ticks_since_anchor;
    }
    else
    {
        speed_raw = 0.0f;
        clear_lpf_direct = timed_out;
    }

    /* 新边沿后的余拍与无新边沿窗共用静默限速。 */
    if (idle_ticks > 0U)
    {
        const float dt_idle = (float)idle_ticks * fast_ts_s;
        const float denom_idle = cpr_f * dt_idle;
        if (!isfinite(dt_idle) || (dt_idle <= 0.0f) ||
            !isfinite(denom_idle) || (denom_idle <= 0.0f))
        {
            return false;
        }
        const float w_max = FOC_ENCODER_TWO_PI / denom_idle;
        if (!isfinite(w_max))
        {
            return false;
        }
        if (fabsf(speed_raw) > w_max)
        {
            speed_raw = (speed_raw >= 0.0f) ? w_max : -w_max;
        }
    }

    const float speed_filt = clear_lpf_direct
                                 ? 0.0f
                                 : (lpf_base + (alpha * (speed_raw - lpf_base)));
    if (!isfinite(speed_raw) || !isfinite(speed_filt))
    {
        return false;
    }

    /* 全部中间量校验通过后统一提交，失败不留半更新 */
    if (advance)
    {
        enc->mt_edge_seen = false;
        enc->mt_anchor_counts = enc->mt_last_edge_counts;
        enc->mt_ticks_since_anchor = enc->mt_ticks_since_last_edge;
        enc->mt_edge_interval_ticks = 0U;
    }
    enc->mt_timed_out = false;
    enc->last_speed_counts = enc->total_counts;
    enc->speed_raw_rad_s = speed_raw;
    enc->speed_rad_s = speed_filt;
    return true;
}
