#include "foc_encoder.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static const float FOC_ENCODER_TWO_PI = 6.2831853071795864769f;

/* 根据累计格数与零点偏移，更新 [0, 2π) 机械角度和电角度 */
static void encoder_update_angles(FocEncoder_t *enc)
{
    const int64_t cpr = (int64_t)enc->cfg.cpr;
    const int64_t rel_counts = enc->total_counts - (int64_t)enc->zero_offset_counts;
    int64_t wrapped = rel_counts % cpr;
    if (wrapped < 0)
    {
        /* 修正 C 语言负数取余结果为负值的问题 */
        wrapped += cpr;
    }
    enc->mech_angle_rad = ((float)wrapped / (float)enc->cfg.cpr) * FOC_ENCODER_TWO_PI;

    const int64_t elec_counts = (wrapped * (int64_t)enc->cfg.pole_pairs) % cpr;
    enc->elec_angle_rad = ((float)elec_counts / (float)enc->cfg.cpr) * FOC_ENCODER_TWO_PI;
}

bool FOC_Encoder_Init(FocEncoder_t *enc, const FocEncoderCfg_t *cfg, uint16_t init_raw_cnt)
{
    if (enc == NULL)
    {
        return false;
    }
    memset(enc, 0, sizeof(*enc));

    if (cfg == NULL || cfg->cpr == 0U || cfg->pole_pairs == 0U ||
        ((cfg->dir != 1) && (cfg->dir != -1)) || !isfinite(cfg->speed_lpf_alpha) ||
        (cfg->speed_lpf_alpha <= 0.0f) || (cfg->speed_lpf_alpha > 1.0f))
    {
        return false;
    }

    enc->cfg = *cfg;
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

    encoder_update_angles(enc);
}

void FOC_Encoder_SetZero(FocEncoder_t *enc)
{
    if ((enc == NULL) || (!enc->initialized))
    {
        return;
    }

    const int64_t cpr = (int64_t)enc->cfg.cpr;
    int64_t offset = enc->total_counts % cpr;
    if (offset < 0)
    {
        offset += cpr;
    }
    enc->zero_offset_counts = (int32_t)offset;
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
