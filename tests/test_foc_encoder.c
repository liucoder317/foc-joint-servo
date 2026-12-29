#include "test_mini.h"
#include "foc_transform.h"
#include "foc_svpwm.h"
#include "foc_pi.h"
#include "foc_encoder.h"
#include "foc_cal_scan.h"
#include "foc_speed_pi.h"
#include "foc_pos.h"
#include "foc_fra.h"
#include "servo_openloop.h"

#include <float.h>
#include <math.h>
#include <stdint.h>

#define TEST_PI (3.14159265358979323846f)
#define TEST_TWO_PI (6.28318530717958647692f)
#define TEST_RAD_S_TO_RPM (9.5492965855137201f)
#define TEST_RPM_TO_RAD_S (0.10471975511965977f)
#define TEST_SQRT3_DIV2 (0.86602540378443864676f)
#define TEST_INV_SQRT3 (0.57735026918962576451f)

static void test_encoder_wraparound_dir_and_zero_align(void)
{
    FocEncoder_t enc;
    const FocEncoderCfg_t cfg = {
        .cpr = 4000U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 1.0f
    };

    /* 1. 上电初始化在 65530，正转跨越 65535 -> 0 到 10（净增 +16 格） */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 65530U));
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 10U));
    ASSERT_TRUE(enc.total_counts == (int64_t)(65530 + 16));

    /* 2. 反转跨越 0 -> 65535 回到 65520（净减 -26 格） */
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 65520U));
    ASSERT_TRUE(enc.total_counts == (int64_t)(65530 + 16 - 26));

    /* 3. 在任意多圈非零位置执行零点标定：标定瞬间机械角与电角度归零 */
    FOC_Encoder_SetZero(&enc);
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, 0.0f, 1e-6f);

    /* 4. 正转 250 格（4000 格/圈 -> 1/16 机械圈 -> 4 对极下 1/4 电周期 = pi/2） */
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, (uint16_t)(65520U + 250U)));
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, TEST_TWO_PI * (250.0f / 4000.0f), 1e-5f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, 0.5f * TEST_PI, 1e-5f);

    /* 5. 从零点反转 1 格（验证负数取余修正后仍严格落在 [0, 2*pi)） */
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, (uint16_t)(65520U - 1U)));
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, TEST_TWO_PI * (3999.0f / 4000.0f), 1e-5f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, TEST_TWO_PI * (3996.0f / 4000.0f), 1e-5f);

    /* 6. 方向取反 dir = -1：原始计数值增加 100 格，累计总格数应减少 100 格 */
    FocEncoder_t enc_rev;
    const FocEncoderCfg_t cfg_rev = {
        .cpr = 65536U,
        .pole_pairs = 4U,
        .dir = -1,
        .speed_lpf_alpha = 1.0f
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc_rev, &cfg_rev, 0U));
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc_rev, 100U));
    ASSERT_TRUE(enc_rev.total_counts == -100);
    ASSERT_TRUE((enc_rev.mech_angle_rad >= 0.0f) && (enc_rev.mech_angle_rad < TEST_TWO_PI));
    ASSERT_TRUE((enc_rev.elec_angle_rad >= 0.0f) && (enc_rev.elec_angle_rad < TEST_TWO_PI));

    /* 7. Reset 保留配置与零点偏移，并清空转速 */
    enc.speed_raw_rad_s = 12.3f;
    enc.speed_rad_s = 9.8f;
    const int32_t saved_offset = enc.zero_offset_counts;
    FOC_Encoder_Reset(&enc, 65520U);
    ASSERT_TRUE(enc.zero_offset_counts == saved_offset);
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.0f, 0.0f);
}

static void test_encoder_speed_m_method_and_lpf(void)
{
    FocEncoder_t enc;
    const FocEncoderCfg_t cfg_no_lpf = {
        .cpr = 4000U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 1.0f
    };
    const float dt_s = 1e-3f;

    /* 1. 无滤波（alpha = 1.0f）：1 ms 走 40 格（含 65535->0 回绕）= 10 rps = 20*pi rad/s */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_no_lpf, 65520U));
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, (uint16_t)(65520U + 40U)));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeed(&enc, dt_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 10.0f * TEST_TWO_PI, 1e-3f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 10.0f * TEST_TWO_PI, 1e-3f);

    /* 2. 反转 1 ms 走 -20 格 = -5 rps = -10*pi rad/s */
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, (uint16_t)(65520U + 20U)));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeed(&enc, dt_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, -5.0f * TEST_TWO_PI, 1e-3f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, -5.0f * TEST_TWO_PI, 1e-3f);

    /* 3. 一阶低通滤波（alpha = 0.25f）：逐步逼近阶跃速度 */
    const FocEncoderCfg_t cfg_lpf = {
        .cpr = 4000U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 0.25f
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_lpf, 0U));
    const float target_rad_s = 10.0f * TEST_TWO_PI;

    uint16_t raw = 0U;
    raw = (uint16_t)(raw + 40U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, raw));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeed(&enc, dt_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, target_rad_s, 1e-3f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.25f * target_rad_s, 1e-3f);

    raw = (uint16_t)(raw + 40U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, raw));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeed(&enc, dt_s));
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.4375f * target_rad_s, 1e-3f);

    for (int i = 0; i < 40; i++)
    {
        raw = (uint16_t)(raw + 40U);
        ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, raw));
        ASSERT_TRUE(FOC_Encoder_UpdateSpeed(&enc, dt_s));
    }
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, target_rad_s, 1e-2f);
}

static void test_encoder_invalid_inputs_preserve_state(void)
{
    FocEncoder_t enc;
    const FocEncoderCfg_t ok_cfg = {4000U, 4U, 1, 0.5f};

    /* 1. 非法初始化全部返回 false 且 initialized 保持 false */
    ASSERT_TRUE(!FOC_Encoder_Init(NULL, &ok_cfg, 0U));
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, NULL, 0U));
    ASSERT_TRUE(!enc.initialized);

    FocEncoderCfg_t bad_cfg = ok_cfg;
    bad_cfg.cpr = 0U;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &bad_cfg, 0U));

    bad_cfg = ok_cfg;
    bad_cfg.pole_pairs = 0U;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &bad_cfg, 0U));

    bad_cfg = ok_cfg;
    bad_cfg.dir = 0;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &bad_cfg, 0U));

    bad_cfg = ok_cfg;
    bad_cfg.dir = 2;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &bad_cfg, 0U));

    bad_cfg = ok_cfg;
    bad_cfg.speed_lpf_alpha = 0.0f;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &bad_cfg, 0U));

    bad_cfg = ok_cfg;
    bad_cfg.speed_lpf_alpha = 1.01f;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &bad_cfg, 0U));

    bad_cfg = ok_cfg;
    bad_cfg.speed_lpf_alpha = NAN;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &bad_cfg, 0U));

    /* 2. 未初始化对象调接口安全拦截 */
    ASSERT_TRUE(!FOC_Encoder_UpdateAngle(&enc, 10U));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeed(&enc, 1e-3f));
    FOC_Encoder_Reset(&enc, 10U);
    FOC_Encoder_SetZero(&enc);
    FOC_Encoder_Reset(NULL, 0U);
    FOC_Encoder_SetZero(NULL);
    ASSERT_TRUE(!FOC_Encoder_UpdateAngle(NULL, 0U));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeed(NULL, 1e-3f));

    /* 3. 合法初始化后，异常 dt_s / 溢出不得破坏测速基线与速度状态 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &ok_cfg, 0U));
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 40U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeed(&enc, 1e-3f));
    const int64_t saved_counts = enc.last_speed_counts;
    const float saved_raw = enc.speed_raw_rad_s;
    const float saved_filt = enc.speed_rad_s;

    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 80U));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeed(&enc, 0.0f));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeed(&enc, -1e-3f));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeed(&enc, NAN));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeed(&enc, INFINITY));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeed(&enc, 1e-38f));

    ASSERT_TRUE(enc.last_speed_counts == saved_counts);
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, saved_raw, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, saved_filt, 0.0f);
}

static void test_encoder_set_zero_offset_dir_contract_and_guards(void)
{
    /* 1. dir = +1：seed = 256, offset = 256 -> 机械角与电角度严格归零，多圈回绕无漂移 */
    FocEncoder_t enc_pos;
    const FocEncoderCfg_t cfg_pos = {
        .cpr = 4096U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 0.20f
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc_pos, &cfg_pos, 256U));
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc_pos, 256));
    ASSERT_FLOAT_NEAR(enc_pos.mech_angle_rad, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(enc_pos.elec_angle_rad, 0.0f, 1e-6f);

    /* 连续正转 16 圈 + 256 格（跨越 65535->0 回绕），电角度应精准回到 pi/2 */
    uint16_t raw = 256U;
    for (uint32_t i = 0U; i < 1024U; i++)
    {
        raw = (uint16_t)(raw + 64U);
        ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc_pos, raw));
    }
    ASSERT_FLOAT_NEAR(enc_pos.mech_angle_rad, 0.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(enc_pos.elec_angle_rad, 0.0f, 1e-5f);
    raw = (uint16_t)(raw + 256U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc_pos, raw));
    ASSERT_FLOAT_NEAR(enc_pos.elec_angle_rad, 0.5f * TEST_PI, 1e-5f);

    /* 2. dir = -1 坐标契约反例：seed = 256, offset = mod(-256, 4096) = 3840 -> 严格 0 rad */
    FocEncoder_t enc_neg;
    const FocEncoderCfg_t cfg_neg = {
        .cpr = 4096U,
        .pole_pairs = 4U,
        .dir = -1,
        .speed_lpf_alpha = 0.20f
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc_neg, &cfg_neg, 256U));
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc_neg, 3840));
    ASSERT_FLOAT_NEAR(enc_neg.mech_angle_rad, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(enc_neg.elec_angle_rad, 0.0f, 1e-6f);

    /* 3. 非法入参拒绝且保留原偏移与角度 */
    FocEncoder_t uninit_enc = {0};
    ASSERT_TRUE(!FOC_Encoder_SetZeroOffset(NULL, 0));
    ASSERT_TRUE(!FOC_Encoder_SetZeroOffset(&uninit_enc, 0));
    ASSERT_TRUE(!FOC_Encoder_SetZeroOffset(&enc_neg, -1));
    ASSERT_TRUE(!FOC_Encoder_SetZeroOffset(&enc_neg, 4096));
    ASSERT_TRUE(enc_neg.zero_offset_counts == 3840);
    ASSERT_FLOAT_NEAR(enc_neg.elec_angle_rad, 0.0f, 1e-6f);
}

static void test_encoder_update_angle_checked_rejects_jump_without_corrupting(void)
{
    FocEncoder_t enc;
    const FocEncoderCfg_t cfg = {
        .cpr = 4096U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 0.20f
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 65530U));
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 0));

    /* 1. 合法跨零与恰好等于阈值 +-64 均正常落账 */
    ASSERT_TRUE(FOC_Encoder_UpdateAngleChecked(&enc, 10U, 64U)); /* +16 跨 65535->0 */
    ASSERT_TRUE(enc.last_raw_cnt == 10U);
    ASSERT_TRUE(enc.total_counts == (int64_t)(65530 + 16));

    ASSERT_TRUE(FOC_Encoder_UpdateAngleChecked(&enc, 74U, 64U)); /* +64 */
    ASSERT_TRUE(enc.total_counts == (int64_t)(65530 + 80));

    ASSERT_TRUE(FOC_Encoder_UpdateAngleChecked(&enc, 10U, 64U)); /* -64 */
    ASSERT_TRUE(enc.total_counts == (int64_t)(65530 + 16));

    /* 2. 单拍 +65 / -65 / -32768 均拒收且不污染状态 */
    const uint16_t saved_raw = enc.last_raw_cnt;
    const int64_t saved_total = enc.total_counts;
    const float saved_mech = enc.mech_angle_rad;
    const float saved_elec = enc.elec_angle_rad;

    ASSERT_TRUE(!FOC_Encoder_UpdateAngleChecked(&enc, 75U, 64U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleChecked(&enc, (uint16_t)(10U - 65U), 64U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleChecked(&enc, (uint16_t)(10U ^ 0x8000U), 64U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleChecked(&enc, 12U, 0U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleChecked(&enc, 12U, 32768U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleChecked(NULL, 12U, 64U));

    ASSERT_TRUE(enc.last_raw_cnt == saved_raw);
    ASSERT_TRUE(enc.total_counts == saved_total);
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, saved_mech, 0.0f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, saved_elec, 0.0f);
}

static void test_encoder_circular_mean_wraparound_and_guards(void)
{
    /* 1. 方案必测反例：1*65520 + 15*16 -> mean = 14（拒绝算术平均 4110），span = 32 */
    uint16_t samples_a[16];
    samples_a[0] = 65520U;
    for (uint32_t i = 1U; i < 16U; i++)
    {
        samples_a[i] = 16U;
    }
    uint16_t mean = 0U;
    uint32_t span = 0U;
    ASSERT_TRUE(FOC_Encoder_CircularMean(samples_a, 16U, 65536U, &mean, &span));
    ASSERT_TRUE(mean == 14U);
    ASSERT_TRUE(span == 32U);

    /* 2. 首帧换到 16（测试负数平均偏移对称四舍五入），结果仍为 mean = 14, span = 32 */
    uint16_t samples_b[16];
    for (uint32_t i = 0U; i < 15U; i++)
    {
        samples_b[i] = 16U;
    }
    samples_b[15] = 65520U;
    ASSERT_TRUE(FOC_Encoder_CircularMean(samples_b, 16U, 65536U, &mean, &span));
    ASSERT_TRUE(mean == 14U);
    ASSERT_TRUE(span == 32U);

    /* 3. 正反双向跨零中点合并（65536 与 4096 模数，含 out_span = NULL） */
    const uint16_t bi_spi[2] = {65500U, 36U};
    ASSERT_TRUE(FOC_Encoder_CircularMean(bi_spi, 2U, 65536U, &mean, &span));
    ASSERT_TRUE(mean == 0U);
    ASSERT_TRUE(span == 72U);

    const uint16_t bi_abz[2] = {4080U, 16U};
    ASSERT_TRUE(FOC_Encoder_CircularMean(bi_abz, 2U, 4096U, &mean, NULL));
    ASSERT_TRUE(mean == 0U);

    /* 4. 非法入参与样本越界守卫 */
    const uint16_t bad_abz[2] = {10U, 4096U};
    ASSERT_TRUE(!FOC_Encoder_CircularMean(NULL, 2U, 65536U, &mean, &span));
    ASSERT_TRUE(!FOC_Encoder_CircularMean(bi_spi, 0U, 65536U, &mean, &span));
    ASSERT_TRUE(!FOC_Encoder_CircularMean(bi_spi, 2U, 65536U, NULL, &span));
    ASSERT_TRUE(!FOC_Encoder_CircularMean(bi_spi, 2U, 4095U, &mean, &span));
    ASSERT_TRUE(!FOC_Encoder_CircularMean(bi_spi, 2U, 65538U, &mean, &span));
    ASSERT_TRUE(!FOC_Encoder_CircularMean(bad_abz, 2U, 4096U, &mean, &span));
}

static void test_encoder_crc4_itu_and_rotating_deadtime_signs(void)
{
    /* 1. KTH7823 规格书 §3.6 原厂校验向量 + 高 4 位掩码 + M4.1 实板排除校验 */
    ASSERT_TRUE(FOC_Encoder_Crc4Itu(0x0FFU) == 0x2U);
    ASSERT_TRUE(FOC_Encoder_Crc4Itu(0x3EBU) == 0x7U);
    ASSERT_TRUE(FOC_Encoder_Crc4Itu(0xF3EBU) == 0x7U);
    ASSERT_TRUE(FOC_Encoder_Crc4Itu(0x3C8U) == 0xDU);
    ASSERT_TRUE(FOC_Encoder_Crc4Itu(0x774U) == 0x2U);

    /* 2. 旋转态死区前馈参考电流三相符号（Iq = +1.0 A, Id = 0 于 theta_e = 0 / pi/2 / pi） */
    const FocDQ_t iq_ref = {0.0f, 1.0f};
    const float angles[3] = {0.0f, 0.5f * TEST_PI, TEST_PI};
    const float exp_a[3] = {0.0f, -1.0f, 0.0f};
    const float exp_b[3] = {TEST_SQRT3_DIV2, 0.5f, -TEST_SQRT3_DIV2};
    const float exp_c[3] = {-TEST_SQRT3_DIV2, 0.5f, TEST_SQRT3_DIV2};

    for (uint32_t i = 0U; i < 3U; i++)
    {
        const FocAlphaBeta_t i_ab = FOC_InvPark(iq_ref, FOC_SinCos(angles[i]));
        const float ia = i_ab.alpha;
        const float ib = (-0.5f * i_ab.alpha) + (TEST_SQRT3_DIV2 * i_ab.beta);
        const float ic = (-0.5f * i_ab.alpha) - (TEST_SQRT3_DIV2 * i_ab.beta);
        ASSERT_FLOAT_NEAR(ia, exp_a[i], 1e-4f);
        ASSERT_FLOAT_NEAR(ib, exp_b[i], 1e-4f);
        ASSERT_FLOAT_NEAR(ic, exp_c[i], 1e-4f);
    }
}

static void test_encoder_mt_low_high_speed_missed_tick_and_reset(void)
{
    FocEncoder_t enc;
    FocEncoder_t uninit_enc = {0};
    const FocEncoderCfg_t cfg = {
        .cpr = 4096U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 1.0f
    };
    const float fast_ts_s = 50e-6f;
    const float rpm_per_cnt_tick = 60.0f / (4096.0f * fast_ts_s); /* 292.96875 rpm */

    /* 1. 配置守卫与未配置调用拦截 */
    ASSERT_TRUE(!FOC_Encoder_ConfigMt(NULL, 1000U, 4U));
    ASSERT_TRUE(!FOC_Encoder_ConfigMt(&uninit_enc, 1000U, 4U));
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 100U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleCheckedMt(&enc, 101U, 64U, 1U));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_TRUE(!FOC_Encoder_ConfigMt(&enc, 0U, 1U));
    ASSERT_TRUE(!FOC_Encoder_ConfigMt(&enc, 1000U, 0U));
    ASSERT_TRUE(!FOC_Encoder_ConfigMt(&enc, 10U, 11U));
    ASSERT_TRUE(!enc.mt_configured);
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    ASSERT_TRUE(enc.mt_configured);

    /* 2. 低速 5 rpm（边沿间隔 58/59 拍）：静默 1 ms 窗内保持估速不掉零 */
    uint16_t raw = 100U;
    /* 首边建锚（第 1 拍 +1 格） */
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 1e-6f);

    /* 经过 59 拍后到达第 2 边（4.96557 rpm），随后 40 拍（2 个 1 ms 窗）无脉冲仍不掉零 */
    for (uint32_t k = 1U; k <= 58U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 59.0f, 1e-3f);

    for (uint32_t win = 0U; win < 2U; win++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
        }
        ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
        ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 59.0f, 1e-3f);
    }

    /* 再经 18 拍（总间隔 58 拍）到达第 3 边 -> 5.05118 rpm */
    for (uint32_t k = 1U; k <= 17U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 58.0f, 1e-3f);

    /* 3. 中速 100 rpm 跨窗余拍衔接：第 18 拍末边留 2 拍余量，下一窗第 39 拍精确凑 21 拍 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 0U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 1U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U)); /* 建立第 0 拍锚点 */
    for (uint32_t t = 1U; t <= 20U; t++)
    {
        if ((t % 3U) == 0U)
        {
            raw = (uint16_t)(raw + 1U); /* 边沿落在 3,6,9,12,15,18 共 6 格 */
        }
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, (6.0f / 18.0f) * rpm_per_cnt_tick, 1e-3f);
    ASSERT_TRUE(enc.mt_ticks_since_anchor == 2U);

    for (uint32_t t = 21U; t <= 40U; t++)
    {
        if ((t % 3U) == 0U)
        {
            raw = (uint16_t)(raw + 1U); /* 边沿落在 21..39 共 7 格，间隔 21 拍 */
        }
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, (7.0f / 21.0f) * rpm_per_cnt_tick, 1e-3f);
    ASSERT_TRUE(enc.mt_ticks_since_anchor == 1U);

    /* 4. 高速 3000 rpm（含 16 位回绕）与第 20 拍漏采（第 21 拍传 dt_ticks=2） */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 65450U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 65460U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U)); /* 锚点 */
    for (uint32_t t = 1U; t <= 19U; t++)
    {
        raw = (uint16_t)(raw + 10U);
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 15U); /* 20 拍共 205 格 -> 3002.93 rpm */
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, (205.0f / 20.0f) * rpm_per_cnt_tick, 1e-2f);

    /* 下一窗第 20 拍漏采，第 21 拍补进 dt_ticks=2（21 拍共 210 格 -> 精确 2929.69 rpm） */
    for (uint32_t t = 1U; t <= 19U; t++)
    {
        raw = (uint16_t)(raw + 10U);
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 20U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 2U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, (210.0f / 21.0f) * rpm_per_cnt_tick, 1e-2f);

    /* 5. 非法 dt_ticks（0 或超 max_dt_ticks=4）与单拍跳变拒收且不改任何状态 */
    const uint16_t saved_raw = enc.last_raw_cnt;
    const int64_t saved_total = enc.total_counts;
    const uint32_t saved_anchor_ticks = enc.mt_ticks_since_anchor;
    const uint32_t saved_idle_ticks = enc.mt_ticks_since_last_edge;
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleCheckedMt(&enc, (uint16_t)(raw + 1U), 64U, 0U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleCheckedMt(&enc, (uint16_t)(raw + 1U), 64U, 5U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleCheckedMt(&enc, (uint16_t)(raw + 65U), 64U, 1U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleCheckedMt(&enc, (uint16_t)(raw + 1U), 0U, 1U));
    ASSERT_TRUE(!FOC_Encoder_UpdateAngleCheckedMt(&enc, (uint16_t)(raw + 1U), 32768U, 1U));
    ASSERT_TRUE(enc.last_raw_cnt == saved_raw);
    ASSERT_TRUE(enc.total_counts == saved_total);
    ASSERT_TRUE(enc.mt_ticks_since_anchor == saved_anchor_ticks);
    ASSERT_TRUE(enc.mt_ticks_since_last_edge == saved_idle_ticks);

    /* 6. ResetSpeedState 仅清测速运行态，保留位置、角度、零偏与 M/T 配置 */
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 512));
    const float saved_mech = enc.mech_angle_rad;
    const float saved_elec = enc.elec_angle_rad;
    FOC_Encoder_ResetSpeedState(&enc);
    ASSERT_TRUE(enc.total_counts == saved_total);
    ASSERT_TRUE(enc.last_raw_cnt == saved_raw);
    ASSERT_TRUE(enc.zero_offset_counts == 512);
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, saved_mech, 0.0f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, saved_elec, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.0f, 0.0f);
    ASSERT_TRUE(enc.mt_configured);
    ASSERT_TRUE(enc.mt_timeout_ticks == 1000U);
    ASSERT_TRUE(enc.mt_max_dt_ticks == 4U);
    ASSERT_TRUE(!enc.mt_anchor_valid);
    ASSERT_TRUE(!enc.mt_edge_seen);
    ASSERT_TRUE(!enc.mt_timed_out);

    /* Reset 同样清空 M/T 运行态并保留零偏与 M/T 配置 */
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(enc.mt_anchor_valid);
    FOC_Encoder_Reset(&enc, 200U);
    ASSERT_TRUE(enc.zero_offset_counts == 512);
    ASSERT_TRUE(enc.mt_configured);
    ASSERT_TRUE(!enc.mt_anchor_valid);
    ASSERT_TRUE(!enc.mt_edge_seen);
    ASSERT_TRUE(!enc.mt_timed_out);
}

static void test_encoder_mt_timeout_reanchor_envelope_reversal_and_sat(void)
{
    FocEncoder_t enc;
    const FocEncoderCfg_t cfg_lpf = {
        .cpr = 4096U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 0.25f
    };
    const FocEncoderCfg_t cfg_raw = {
        .cpr = 4096U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 1.0f
    };
    const float fast_ts_s = 50e-6f;
    const float rpm_per_cnt_tick = 60.0f / (4096.0f * fast_ts_s); /* 292.96875 rpm */

    /* 1. 精确整数拍超时边界 999 / 1000 / 1001（避开 1000*50e-6f < 0.05f 浮点误差） */
    /* 1a. 第 999 拍来边：未超时，正常算出 292.96875 / 999 = 0.29326 rpm */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_lpf, 0U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    uint16_t raw = 1U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    for (uint32_t k = 1U; k <= 998U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(!enc.mt_timed_out);
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 999.0f, 1e-4f);
    ASSERT_TRUE(enc.speed_rad_s > 0.0f);

    /* 1b. 第 1000 拍刚好来新边沿：必须先判超时断档并仅以本拍重锚，raw 与 LPF 同时清零 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_lpf, 0U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 1U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    raw = (uint16_t)(raw + 10U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_TRUE(enc.speed_rad_s > 10.0f);

    for (uint32_t k = 1U; k <= 999U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
        if (k == 980U)
        {
            ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
            ASSERT_TRUE(enc.mt_anchor_valid);
        }
    }
    /* 第 1000 拍来 1 格：不得报 0.293 rpm，应清 raw/LPF 为 0 且仅重锚 */
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(enc.mt_timed_out);
    ASSERT_TRUE(enc.mt_anchor_valid);
    ASSERT_TRUE(!enc.mt_edge_seen);
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.0f, 0.0f);
    ASSERT_TRUE(!enc.mt_timed_out);

    /* 重锚后再过 10 拍来第 2 边，立即恢复准确测速 */
    for (uint32_t k = 1U; k <= 9U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 10.0f, 1e-3f);

    /* 1c. 第 1000/1001 拍无脉冲彻底超时，且同窗内先超时重锚再收第 2 边时 LPF 从 0 起步 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_lpf, 0U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 1U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    raw = (uint16_t)(raw + 10U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    for (uint32_t k = 1U; k <= 1001U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    ASSERT_TRUE(!enc.mt_anchor_valid);
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.0f, 0.0f);

    /* 同窗内第 1000 拍超时重锚 + 第 1010 拍第 2 边 -> LPF 必须按 0.0f 初值算（0.25 * raw） */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_lpf, 0U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 1U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    raw = (uint16_t)(raw + 20U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    for (uint32_t k = 1U; k <= 999U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U)); /* 第 1000 拍重锚 */
    for (uint32_t k = 1U; k <= 9U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U)); /* 第 1010 拍第 2 边 */
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    const float exp_raw_10 = (rpm_per_cnt_tick / 10.0f) * TEST_RPM_TO_RAD_S;
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, exp_raw_10, 1e-3f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.25f * exp_raw_10, 1e-3f);

    /* 2. 正/反转突发急停 1/T 上界包络衰减（保留原符号）与窗内早边静默截断 */
    const int16_t dirs[2] = {1, -1};
    for (int d = 0; d < 2; d++)
    {
        const float sign = (float)dirs[d];
        ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_raw, 1000U));
        ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
        raw = (uint16_t)(1000 + (dirs[d] * 3));
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)((int32_t)raw + (dirs[d] * 3));
            ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
        }
        ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
        ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, sign * 3.0f * rpm_per_cnt_tick, 1e-2f);

        /* 急停静默 20 拍 (1 ms) -> 同号压至 ±14.6484 rpm；静默 40 拍 (2 ms) -> ±7.3242 rpm */
        for (uint32_t k = 0U; k < 20U; k++)
        {
            ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
        }
        ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
        ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, sign * (rpm_per_cnt_tick / 20.0f), 1e-3f);

        for (uint32_t k = 0U; k < 20U; k++)
        {
            ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
        }
        ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
        ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, sign * (rpm_per_cnt_tick / 40.0f), 1e-3f);
    }

    /* 窗内第 2 拍有 +6 格高速边沿，随后 18 拍静默 -> 必须按 18 拍上界截断至 16.276 rpm */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_raw, 0U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 1U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    raw = (uint16_t)(raw + 3U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    raw = (uint16_t)(raw + 3U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    for (uint32_t k = 0U; k < 18U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 18.0f, 1e-3f);

    /* 3. 窗内正反抵消归零、双向换向与 ±1 格持续抖动边界 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_raw, 500U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 501U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U)); /* 锚点 501 */
    for (uint32_t t = 1U; t <= 20U; t++)
    {
        if (t == 5U) { raw = 502U; }
        if (t == 15U) { raw = 501U; }
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 1e-6f);

    /* 持续 ±1 格抖动（第 19 拍 +1、第 20 拍结算、第 26 拍 -1、第 40 拍结算 -> -20.926 rpm） */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_raw, 500U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    raw = 501U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    for (uint32_t t = 1U; t <= 20U; t++)
    {
        if (t == 19U) { raw = 502U; }
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 19.0f, 1e-3f);
    for (uint32_t t = 21U; t <= 40U; t++)
    {
        if (t == 26U) { raw = 501U; }
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, -(rpm_per_cnt_tick / 14.0f), 1e-3f);

    /* 4. UINT32_MAX 饱和加法恢复（先造非零 LPF，验证饱和时清零旧 LPF）与非法 fast_ts_s 保留完整状态 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_lpf, 10U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, UINT32_MAX, 4U));
    raw = 11U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U)); /* 首边仅建锚 */
    for (uint32_t k = 1U; k <= 9U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = 12U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U)); /* 第 2 边间隔 10 拍产生非零转速 */
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_TRUE(enc.speed_rad_s > 0.1f); /* 确保进入饱和前 LPF 严格非零 */

    enc.mt_ticks_since_anchor = UINT32_MAX - 1U;
    raw = 13U;
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 2U));
    ASSERT_TRUE(enc.mt_ticks_since_anchor == UINT32_MAX);
    ASSERT_TRUE(enc.mt_edge_interval_ticks == UINT32_MAX);
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.0f, 0.0f);

    /* 饱和恢复后下一次正常边沿应立刻恢复测速 */
    for (uint32_t k = 1U; k <= 9U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    }
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick / 10.0f, 1e-3f);

    /* 失败结算须完整保留所有 M/T 状态且不丢待消费边沿，随后正常重试应正确结算 */
    raw = (uint16_t)(raw + 1U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, raw, 64U, 1U));
    const float saved_raw_s = enc.speed_raw_rad_s;
    const float saved_filt_s = enc.speed_rad_s;
    const int64_t saved_anchor_c = enc.mt_anchor_counts;
    const int64_t saved_edge_c = enc.mt_last_edge_counts;
    const bool saved_edge_seen = enc.mt_edge_seen;
    const uint32_t saved_t_anchor = enc.mt_ticks_since_anchor;
    const uint32_t saved_t_interval = enc.mt_edge_interval_ticks;
    const uint32_t saved_t_idle = enc.mt_ticks_since_last_edge;
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeedMt(&enc, 0.0f));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeedMt(&enc, -50e-6f));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeedMt(&enc, NAN));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeedMt(&enc, INFINITY));
    ASSERT_TRUE(!FOC_Encoder_UpdateSpeedMt(&enc, 1e-42f));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, saved_raw_s, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, saved_filt_s, 0.0f);
    ASSERT_TRUE(enc.mt_anchor_counts == saved_anchor_c);
    ASSERT_TRUE(enc.mt_last_edge_counts == saved_edge_c);
    ASSERT_TRUE(enc.mt_edge_seen == saved_edge_seen);
    ASSERT_TRUE(enc.mt_ticks_since_anchor == saved_t_anchor);
    ASSERT_TRUE(enc.mt_edge_interval_ticks == saved_t_interval);
    ASSERT_TRUE(enc.mt_ticks_since_last_edge == saved_t_idle);
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s * TEST_RAD_S_TO_RPM, rpm_per_cnt_tick, 1e-2f);

    /* 5. timeout == max_dt == 1 退化配置契约：每拍均触发重锚，持续旋转始终输出 0 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_lpf, 100U));
    ASSERT_TRUE(FOC_Encoder_ConfigMt(&enc, 1U, 1U));
    for (uint32_t k = 1U; k <= 5U; k++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, (uint16_t)(100U + k), 64U, 1U));
    }
    ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, fast_ts_s));
    ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(enc.speed_rad_s, 0.0f, 0.0f);
}

/* M4.2 提速 Step 1：2 的幂位掩码快路径、非幂回退、超 32 位正负累计值与大 CPR 半开端点反例 */
static void test_encoder_pow2_fastpath_and_general_bounds(void)
{
    const float two_pi = 6.2831853071795864769f;

    /* 1. 4096 CPR 全圈逐格对照（带非零偏置 617 与 4 极对数），严守半开区间 [0, 2π) */
    const FocEncoderCfg_t cfg_4096 = {
        .cpr = 4096U,
        .pole_pairs = 4U,
        .dir = 1,
        .speed_lpf_alpha = 0.2f,
    };
    FocEncoder_t enc;
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_4096, 0U));
    ASSERT_TRUE(enc.cpr_is_pow2);
    ASSERT_TRUE(enc.cpr_mask == 4095U);
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 617));

    for (uint32_t raw = 0U; raw < 4096U; raw++)
    {
        ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, (uint16_t)raw));
        const uint32_t expected_w = (raw + 4096U - 617U) % 4096U;
        const uint32_t expected_e = (expected_w * 4U) % 4096U;
        const float expected_mech = ((float)expected_w / 4096.0f) * two_pi;
        const float expected_elec = ((float)expected_e / 4096.0f) * two_pi;
        ASSERT_FLOAT_NEAR(enc.mech_angle_rad, expected_mech, 1e-6f);
        ASSERT_FLOAT_NEAR(enc.elec_angle_rad, expected_elec, 1e-6f);
        ASSERT_TRUE((enc.mech_angle_rad >= 0.0f) && (enc.mech_angle_rad < two_pi));
        ASSERT_TRUE((enc.elec_angle_rad >= 0.0f) && (enc.elec_angle_rad < two_pi));
    }
    /* 末格 4095（相对零偏 617 即 raw = 616）严格小于 2πf */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_4096, 616U));
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 617));
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (4095.0f / 4096.0f) * two_pi, 1e-6f);
    ASSERT_TRUE(enc.mech_angle_rad < two_pi);

    /* 2. 负数跨零反例：total = -1, zero_offset = 1, cpr = 4096, pp = 4 => w = 4094, e = 4088 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_4096, 0U));
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 1));
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 65535U)); /* delta_raw = -1 => total_counts = -1 */
    ASSERT_TRUE(enc.total_counts == -1);
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (4094.0f / 4096.0f) * two_pi, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, (4088.0f / 4096.0f) * two_pi, 1e-6f);

    /* 3. 超 32 位正/负累计值及 INT64_MIN / INT64_MAX 极值减法不溢出且与欧几里得余数一致 */
    enc.total_counts = 5000000000LL;
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 617));
    /* (5000000000 - 617) mod 4096 = 3991 */
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (3991.0f / 4096.0f) * two_pi, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, ((float)((3991U * 4U) % 4096U) / 4096.0f) * two_pi, 1e-6f);

    enc.total_counts = -5000000000LL;
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 617));
    /* (-5000000000 - 617) mod 4096 = 2967 */
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (2967.0f / 4096.0f) * two_pi, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, ((float)((2967U * 4U) % 4096U) / 4096.0f) * two_pi, 1e-6f);

    /* 2 的幂快路径 INT64_MIN / INT64_MAX 极值 */
    enc.total_counts = INT64_MIN;
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 617));
    /* (-2^63 - 617) mod 4096 = 3479 */
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (3479.0f / 4096.0f) * two_pi, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, ((float)((3479U * 4U) % 4096U) / 4096.0f) * two_pi, 1e-6f);

    enc.total_counts = INT64_MAX;
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 617));
    /* (2^63 - 1 - 617) mod 4096 = 3478 */
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (3478.0f / 4096.0f) * two_pi, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, ((float)((3478U * 4U) % 4096U) / 4096.0f) * two_pi, 1e-6f);

    /* 4. 非 2 的幂（4000 CPR）回退路径：-1 mod 4000 须为 3999（绝非 UINT64_MAX % 4000 = 3615） */
    const FocEncoderCfg_t cfg_4000 = {
        .cpr = 4000U,
        .pole_pairs = 5U,
        .dir = 1,
        .speed_lpf_alpha = 0.2f,
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_4000, 0U));
    ASSERT_TRUE(!enc.cpr_is_pow2);
    ASSERT_TRUE(enc.cpr_mask == 0U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 65535U)); /* total_counts = -1 */
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (3999.0f / 4000.0f) * two_pi, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, (3995.0f / 4000.0f) * two_pi, 1e-6f);

    /* 非 2 的幂在 INT64_MIN 边界扣正偏置不发生有符号减法溢出 */
    enc.total_counts = INT64_MIN;
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 1234));
    /* INT64_MIN % 4000 = -3808 => total_mod = 192; (192 - 1234) mod 4000 = 2958 */
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, (2958.0f / 4000.0f) * two_pi, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, ((float)((2958U * 5U) % 4000U) / 4000.0f) * two_pi, 1e-6f);

    /* 5. 大 CPR 边界：1 极对 2^24（幂）与 2^24 - 1（非幂）末格精确值严格 < 2πf；超 2^24 拒收 */
    const FocEncoderCfg_t cfg_max_1pp = {
        .cpr = FOC_ENCODER_MAX_CPR,
        .pole_pairs = 1U,
        .dir = 1,
        .speed_lpf_alpha = 0.2f,
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_max_1pp, 0U));
    ASSERT_TRUE(enc.cpr_is_pow2);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 65535U)); /* wrapped = elec = 2^24 - 1 */
    const float expected_max_pow2 = (float)(FOC_ENCODER_MAX_CPR - 1U) * (two_pi / (float)FOC_ENCODER_MAX_CPR);
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, expected_max_pow2, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, expected_max_pow2, 1e-6f);
    ASSERT_TRUE(enc.mech_angle_rad < two_pi);
    ASSERT_TRUE(enc.elec_angle_rad < two_pi);

    const FocEncoderCfg_t cfg_max_nonpow2 = {
        .cpr = FOC_ENCODER_MAX_CPR - 1U,
        .pole_pairs = 1U,
        .dir = 1,
        .speed_lpf_alpha = 0.2f,
    };
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_max_nonpow2, 0U));
    ASSERT_TRUE(!enc.cpr_is_pow2);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 65535U)); /* wrapped = elec = 2^24 - 2 */
    const float expected_max_nonpow2 = ((float)(FOC_ENCODER_MAX_CPR - 2U) / (float)(FOC_ENCODER_MAX_CPR - 1U)) * two_pi;
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, expected_max_nonpow2, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, expected_max_nonpow2, 1e-6f);
    ASSERT_TRUE(enc.mech_angle_rad < two_pi);
    ASSERT_TRUE(enc.elec_angle_rad < two_pi);

    FocEncoderCfg_t cfg_too_big = cfg_max_1pp;
    cfg_too_big.cpr = FOC_ENCODER_MAX_CPR + 1U;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &cfg_too_big, 0U));
    cfg_too_big.cpr = 0x80000000U;
    ASSERT_TRUE(!FOC_Encoder_Init(&enc, &cfg_too_big, 0U));

    /* 6. Reset 与 SetZero 重标定保留快路径缓存，并以非零首拍直接锁住比例缓存 */
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg_4096, 1000U));
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 617));
    FOC_Encoder_Reset(&enc, 617U);
    ASSERT_TRUE(enc.cpr_is_pow2);
    ASSERT_TRUE(enc.cpr_mask == 4095U);
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, 0.0f, 1e-6f);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 616U));
    FOC_Encoder_SetZero(&enc);
    ASSERT_TRUE(enc.zero_offset_counts == 616);
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, 0.0f, 1e-6f);
    /* 重标后走 +256 格：机械角 = π/8，电角（4 对极）= π/2 */
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, (uint16_t)(616U + 256U)));
    ASSERT_FLOAT_NEAR(enc.mech_angle_rad, two_pi / 16.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(enc.elec_angle_rad, two_pi / 4.0f, 1e-6f);
}

static void test_encoder_integer_mechanical_counts(void)
{
    const FocEncoderCfg_t cfg = {.cpr = 4096U, .pole_pairs = 4, .dir = -1, .speed_lpf_alpha = 1.0f};
    FocEncoder_t enc;
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 2U));
    ASSERT_TRUE(FOC_Encoder_SetZeroOffset(&enc, 4095));
    ASSERT_TRUE(FOC_Encoder_GetMechCounts(&enc) == 4095U);
    ASSERT_TRUE(FOC_Encoder_UpdateAngle(&enc, 1U));
    ASSERT_TRUE(FOC_Encoder_GetMechCounts(&enc) == 0U);
    enc.total_counts = INT64_MIN;
    ASSERT_TRUE(FOC_Encoder_GetMechCounts(&enc) == 1U);
    enc.total_counts = INT64_MAX;
    ASSERT_TRUE(FOC_Encoder_GetMechCounts(&enc) == 0U);
}

/* 软转换回退、正常硬件转换和静默上界须与原两次除法结果逐位一致。 */
static void test_mt_edge_conversion(void)
{
    const int64_t steps[] = {0, -1, 1, 2, -64, INT32_MIN, INT32_MAX,
                             (int64_t)INT32_MAX + 1, (int64_t)INT32_MIN - 1};
    const uint32_t intervals[] = {1U, 17U, 59U, 141U};
    const FocEncoderCfg_t cfg = {4096U, 4U, 1, 0.20f};
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); ++i)
    {
        for (unsigned j = 0; j < sizeof(intervals) / sizeof(intervals[0]); ++j)
        {
            for (unsigned idle = 0; idle < 160U; ++idle)
            {
                FocEncoder_t enc;
                ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 0) && FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
                enc.mt_anchor_valid = true;
                enc.mt_edge_seen = true;
                enc.mt_anchor_counts = 7000000000LL;
                enc.mt_last_edge_counts = enc.mt_anchor_counts + steps[i];
                enc.mt_ticks_since_last_edge = idle;
                enc.mt_edge_interval_ticks = intervals[j];
                const float dt = 0.00005f;
                float raw = (float)steps[i] * TEST_TWO_PI / (4096.0f * ((float)intervals[j] * dt));
                if (idle != 0U)
                {
                    const float cap = TEST_TWO_PI / (4096.0f * ((float)idle * dt));
                    if (fabsf(raw) > cap) raw = copysignf(cap, raw);
                }
                ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, dt));
                ASSERT_FLOAT_NEAR(enc.speed_raw_rad_s, raw, 0.0f);
                ASSERT_FLOAT_NEAR(enc.speed_rad_s, raw * 0.20f, 0.0f);
                ASSERT_TRUE(!enc.mt_edge_seen && enc.mt_ticks_since_anchor == idle);
            }
        }
    }
}

/* 低字看似 ±1 不一定是单格。覆盖跨零、低字最高位翻转及 32 位进位。 */
static void test_mt_unit_step_aliases(void)
{
    const int64_t pairs[][2] = {{0, 1}, {-1, 0}, {INT32_MAX, (int64_t)INT32_MAX + 1},
                                 {UINT32_MAX, (int64_t)UINT32_MAX + 1}, {0, UINT32_MAX},
                                 {-1, (int64_t)UINT32_MAX + 1}, {INT64_MIN, INT64_MAX}};
    const FocEncoderCfg_t cfg = {4096U, 4U, 1, 0.20f};
    const float dt = 0.00005f;
    for (unsigned i = 0; i < sizeof(pairs) / sizeof(pairs[0]); ++i)
    for (unsigned rev = 0; rev < 2U; ++rev)
    {
        const uint64_t distance = (uint64_t)pairs[i][1] - (uint64_t)pairs[i][0];
        const float sign = rev ? -1.0f : 1.0f;
        const float raw = sign * (float)distance * TEST_TWO_PI / (4096.0f * (17.0f * dt));
        FocEncoder_t enc;
        ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 0) && FOC_Encoder_ConfigMt(&enc, UINT32_MAX, 4U));
        enc.mt_anchor_valid = enc.mt_edge_seen = true;
        enc.mt_anchor_counts = pairs[i][rev];
        enc.mt_last_edge_counts = pairs[i][1U - rev];
        enc.mt_edge_interval_ticks = 17U;
        enc.mt_ticks_since_last_edge = 0U;
        ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, dt));
        ASSERT_TRUE(enc.speed_raw_rad_s == raw && enc.mt_anchor_counts == enc.mt_last_edge_counts);
    }
}

/* 输入与乘积边界、理论等值但舍入方向相反、跨有符号端点。 */
static void test_mt_cross_product(void)
{
    const uint32_t steps[] = {1, 2, 3, 5, 7, 11, 65535, 65536, 65537};
    const uint32_t ages[] = {0, 1, 3, 7, 13, 23, 57, 65535, 65536, 65537};
    const FocEncoderCfg_t cfg = {4096U, 4U, 1, 0.20f};
    const float dt = 0.00005f;
    unsigned higher = 0, lower = 0;
    for (int dir = -1; dir <= 1; dir += 2)
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); ++i)
    for (unsigned j = 0; j < sizeof(ages) / sizeof(ages[0]); ++j)
    {
        uint32_t idle = ages[j];
        uint64_t product = (uint64_t)steps[i] * idle;
        uint32_t eq = product < UINT32_MAX ? (uint32_t)product : 1U;
        const uint32_t intervals[] = {1, 65535, 65536, 65537, eq - 1U, eq, eq + 1U};
        for (unsigned k = 0; k < sizeof(intervals) / sizeof(intervals[0]); ++k)
        {
            uint32_t edge = intervals[k];
            if (!edge || edge == UINT32_MAX) continue;
            FocEncoder_t enc;
            ASSERT_TRUE(FOC_Encoder_Init(&enc, &cfg, 0) && FOC_Encoder_ConfigMt(&enc, UINT32_MAX, 4U));
            enc.mt_anchor_valid = enc.mt_edge_seen = true;
            enc.mt_anchor_counts = dir > 0 ? INT64_MIN : INT64_MAX;
            enc.mt_last_edge_counts = enc.mt_anchor_counts + (int64_t)dir * steps[i];
            enc.mt_ticks_since_last_edge = idle;
            enc.mt_edge_interval_ticks = edge;
            float raw = (float)steps[i] * TEST_TWO_PI / (4096.0f * ((float)edge * dt));
            if (idle)
            {
                float cap = TEST_TWO_PI / (4096.0f * ((float)idle * dt));
                if (product == edge && edge <= 65535U)
                {
                    higher += raw > cap;
                    lower += raw < cap;
                }
                raw = fminf(raw, cap);
            }
            ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, dt));
            ASSERT_TRUE(enc.speed_raw_rad_s == raw * (float)dir);
            ASSERT_TRUE(enc.mt_anchor_counts == enc.mt_last_edge_counts && enc.mt_ticks_since_anchor == idle);
            enc.mt_edge_seen = true;
            enc.mt_edge_interval_ticks = 1U;
            enc.mt_ticks_since_last_edge = 0U;
            enc.mt_anchor_counts = dir > 0 ? INT64_MIN : INT64_MAX;
            enc.mt_last_edge_counts = dir > 0 ? INT64_MAX : INT64_MIN;
            ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, dt));
            ASSERT_TRUE(enc.speed_raw_rad_s == (float)dir * (float)UINT64_MAX * TEST_TWO_PI / (4096.0f * dt));
        }
    }
    ASSERT_TRUE(higher && lower);
}

int main(void)
{
    RUN_TEST(test_mt_edge_conversion);
    RUN_TEST(test_mt_cross_product);
    RUN_TEST(test_mt_unit_step_aliases);
    RUN_TEST(test_encoder_wraparound_dir_and_zero_align);
    RUN_TEST(test_encoder_speed_m_method_and_lpf);
    RUN_TEST(test_encoder_invalid_inputs_preserve_state);
    RUN_TEST(test_encoder_set_zero_offset_dir_contract_and_guards);
    RUN_TEST(test_encoder_update_angle_checked_rejects_jump_without_corrupting);
    RUN_TEST(test_encoder_circular_mean_wraparound_and_guards);
    RUN_TEST(test_encoder_crc4_itu_and_rotating_deadtime_signs);
    RUN_TEST(test_encoder_mt_low_high_speed_missed_tick_and_reset);
    RUN_TEST(test_encoder_mt_timeout_reanchor_envelope_reversal_and_sat);
    RUN_TEST(test_encoder_pow2_fastpath_and_general_bounds);
    RUN_TEST(test_encoder_integer_mechanical_counts);

    TEST_SUMMARY();
}
