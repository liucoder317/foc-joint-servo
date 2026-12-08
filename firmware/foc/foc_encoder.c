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
