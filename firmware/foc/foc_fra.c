#include "foc_fra.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define FOC_FRA_TWO_PI (6.283185307f)       /* 2 * pi */
#define FOC_FRA_MIN_FS_HZ (1000.0f)         /* 最低采样率保护 (Hz) */
#define FOC_FRA_NYQUIST_RATIO (0.45f)       /* 扫频上限不超过 0.45 * fs */
#define FOC_FRA_MAX_SAMPLES (16777216.0f)   /* 2^24：单精度浮点精确整数上限且严格小于 UINT32_MAX */

void FOC_Fra_Init(FocFra_t *fra)
{
    if (fra == NULL)
    {
        return;
    }
    memset(fra, 0, sizeof(*fra));
    fra->state = FOC_FRA_IDLE;
}

void FOC_Fra_Abort(FocFra_t *fra)
{
    if (fra == NULL)
    {
        return;
    }
    fra->state = FOC_FRA_IDLE;
    fra->cur_idx = 0U;
    fra->in_measure = 0U;
    fra->step_cnt = 0U;
    fra->osc_cos = 1.0f;
    fra->osc_sin = 0.0f;
    fra->acc_ref_sin = 0.0f;
    fra->acc_ref_cos = 0.0f;
    fra->acc_meas_sin = 0.0f;
    fra->acc_meas_cos = 0.0f;
}

/**
 * @brief  将目标时长圆整为最接近的整数个正弦周期对应的采样拍数
 * @param  fs_hz        控制环采样率，单位：Hz
 * @param  freq_hz      当前频点频率，单位：Hz
 * @param  target_s     期望持续时长，单位：s
 * @param  allow_zero   是否允许 target_s <= 0 时返回 0 拍（预热阶段为 true，测量阶段为 false）
 * @param  out_samples  输出整数周期总拍数指针（非零时至少 4 拍，上限 FOC_FRA_MAX_SAMPLES）
 * @return true 表示换算合法且未溢出；false 表示指针非法或拍数超限
 */
static bool calc_integer_period_samples(float fs_hz,
                                        float freq_hz,
                                        float target_s,
                                        bool allow_zero,
                                        uint32_t *out_samples)
{
    if (out_samples == NULL)
    {
        return false;
    }
    if (allow_zero && (target_s <= 0.0f))
    {
        *out_samples = 0U;
        return true;
    }

    float cycles_f = floorf((target_s * freq_hz) + 0.5f);
    if (!isfinite(cycles_f))
    {
        return false;
    }
    if (cycles_f < 1.0f)
    {
        cycles_f = 1.0f;
    }

    float samples_f = floorf(((cycles_f * fs_hz) / freq_hz) + 0.5f);
    if (!isfinite(samples_f) || (samples_f > FOC_FRA_MAX_SAMPLES))
    {
        return false;
    }
    if (samples_f < 4.0f)
    {
        samples_f = 4.0f;
    }
    *out_samples = (uint32_t)samples_f;
    return true;
}

bool FOC_Fra_Start(FocFra_t *fra,
                   float fs_hz,
                   float bias_a,
                   float amp_a,
                   const float *freqs_hz,
                   uint8_t num_points,
                   float settle_s,
                   float meas_s)
{
    if ((fra == NULL) || (freqs_hz == NULL) ||
        (num_points == 0U) || (num_points > FOC_FRA_MAX_POINTS) ||
        !isfinite(fs_hz) || (fs_hz < FOC_FRA_MIN_FS_HZ) ||
        !isfinite(bias_a) || !isfinite(amp_a) || (amp_a <= 0.0f) ||
        !isfinite(settle_s) || (settle_s < 0.0f) ||
        !isfinite(meas_s) || (meas_s <= 0.0f))
    {
        return false;
    }

    const float max_freq = fs_hz * FOC_FRA_NYQUIST_RATIO;
    for (uint8_t i = 0U; i < num_points; i++)
    {
        float f = freqs_hz[i];
        uint32_t settle_chk = 0U;
        uint32_t meas_chk = 0U;
        if (!isfinite(f) || (f <= 0.0f) || (f > max_freq) ||
            !calc_integer_period_samples(fs_hz, f, settle_s, true, &settle_chk) ||
            !calc_integer_period_samples(fs_hz, f, meas_s, false, &meas_chk))
        {
            return false;
        }
    }

    FOC_Fra_Init(fra);
    fra->fs_hz = fs_hz;
    fra->bias_a = bias_a;
    fra->amp_a = amp_a;
    fra->num_points = num_points;

    for (uint8_t i = 0U; i < num_points; i++)
    {
        float f = freqs_hz[i];
        float dphi = (FOC_FRA_TWO_PI * f) / fs_hz;
        fra->freqs_hz[i] = f;
        fra->step_cos[i] = cosf(dphi);
        fra->step_sin[i] = sinf(dphi);
        (void)calc_integer_period_samples(fs_hz, f, settle_s, true, &fra->settle_samples[i]);
        (void)calc_integer_period_samples(fs_hz, f, meas_s, false, &fra->meas_samples[i]);
    }

    fra->cur_idx = 0U;
    fra->in_measure = (fra->settle_samples[0] == 0U) ? 1U : 0U;
    fra->step_cnt = 0U;
    fra->osc_cos = 1.0f;
    fra->osc_sin = 0.0f;
    fra->state = FOC_FRA_RUNNING;
    return true;
}

bool FOC_Fra_Step(FocFra_t *fra, float meas_a, float *out_ref_a)
{
    if (out_ref_a != NULL)
    {
        *out_ref_a = 0.0f;
    }
    if ((fra == NULL) || (fra->state != FOC_FRA_RUNNING))
    {
        return false;
    }

    const uint8_t idx = fra->cur_idx;
    const float c = fra->osc_cos;
    const float s = fra->osc_sin;
    const float ref_a = fra->bias_a + (fra->amp_a * s);

    if (out_ref_a != NULL)
    {
        *out_ref_a = ref_a;
    }

    /* 整周期测量阶段：同步累加参考与实测的正交相关分量（直流偏置整周期自然抵消） */
    if (fra->in_measure != 0U)
    {
        const float y = isfinite(meas_a) ? meas_a : 0.0f;
        fra->acc_ref_sin += ref_a * s;
        fra->acc_ref_cos += ref_a * c;
        fra->acc_meas_sin += y * s;
        fra->acc_meas_cos += y * c;
    }

    /* 2D 旋转递推下一拍正余弦（4 乘 2 加，快环零三角函数开销） */
    const float sc = fra->step_cos[idx];
    const float ss = fra->step_sin[idx];
    fra->osc_cos = (c * sc) - (s * ss);
    fra->osc_sin = (s * sc) + (c * ss);

    fra->step_cnt++;
    if (fra->in_measure == 0U)
    {
        if (fra->step_cnt >= fra->settle_samples[idx])
        {
            /* 预热结束，无缝切入测量阶段（保持相位连续，不引入二次瞬态） */
            fra->in_measure = 1U;
            fra->step_cnt = 0U;
            fra->acc_ref_sin = 0.0f;
            fra->acc_ref_cos = 0.0f;
            fra->acc_meas_sin = 0.0f;
            fra->acc_meas_cos = 0.0f;
        }
    }
    else
    {
        if (fra->step_cnt >= fra->meas_samples[idx])
        {
            FocFraPoint_t *pt = &fra->results[idx];
            pt->freq_hz = fra->freqs_hz[idx];
            pt->sample_cnt = fra->meas_samples[idx];
            pt->ref_sin_sum = fra->acc_ref_sin;
            pt->ref_cos_sum = fra->acc_ref_cos;
            pt->meas_sin_sum = fra->acc_meas_sin;
            pt->meas_cos_sum = fra->acc_meas_cos;

            fra->cur_idx++;
            if (fra->cur_idx >= fra->num_points)
            {
                fra->state = FOC_FRA_DONE;
            }
            else
            {
                uint8_t next_idx = fra->cur_idx;
                fra->in_measure = (fra->settle_samples[next_idx] == 0U) ? 1U : 0U;
                fra->step_cnt = 0U;
                fra->osc_cos = 1.0f;
                fra->osc_sin = 0.0f;
                fra->acc_ref_sin = 0.0f;
                fra->acc_ref_cos = 0.0f;
                fra->acc_meas_sin = 0.0f;
                fra->acc_meas_cos = 0.0f;
            }
        }
    }

    return true;
}
