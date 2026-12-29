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

static const FocCalScanCfg_t cal_swing = {
    .kind = FOC_CAL_SCAN_SWING, .cpr = 4096U, .cycles = 1U, .total_max_ms = 30000U,
    .speed_rad_s = 0.5f, .accel_rad_s2 = 2.0f, .half_span_rad = 1.308997f,
    .settle_margin_rad = 0.0872665f, .guard_margin_rad = 0.1745f, .iq_limit_a = 1.95f};

static const FocCalScanCfg_t cal_full = {
    .kind = FOC_CAL_SCAN_FULL_360, .cpr = 4096U, .cycles = 3U, .total_max_ms = 30000U,
    .speed_rad_s = 2.0f, .accel_rad_s2 = 2.0f, .iq_limit_a = 1.0f};

static void test_cal_init_and_invalid_samples(void)
{
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, 0));
    ASSERT_TRUE(scan.estimated_ms == 16808U);
    ASSERT_TRUE(scan.guard_limit_counts == 967 && scan.fit_limit_counts == 796);
    FocCalScanCfg_t bad[] = {cal_swing, cal_swing, cal_swing, cal_swing, cal_swing, cal_full,
                             cal_full, cal_full, cal_full, cal_full, cal_swing, cal_swing};
    bad[0].guard_margin_rad = 0.175f;
    bad[1].settle_margin_rad = 0.04f;
    bad[2].half_span_rad = 0.25f;
    bad[3].speed_rad_s = -0.5f;
    bad[4].iq_limit_a = 2.001f;
    bad[5].cpr = 4095U;
    bad[6].cycles = 7U;
    bad[7].total_max_ms = 90001U;
    bad[8].accel_rad_s2 = NAN;
    bad[9].speed_rad_s = INFINITY;
    bad[10].half_span_rad = 0.26f;
    bad[10].settle_margin_rad = 0.1f;
    bad[11].kind = FOC_CAL_SCAN_NONE;
    for (size_t k = 0; k < sizeof(bad) / sizeof(bad[0]); ++k)
    {
        ASSERT_TRUE(!FOC_CalScan_Init(&scan, &bad[k], 0) && !scan.initialized);
    }
    FocCalScanInput_t in = {.elapsed_ticks = 1U, .iq_meas_a = NAN};
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, 0));
    ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_INVALID_INPUT);
    in.iq_meas_a = 0.0f;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, 0));
    ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_NONE);
    ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_INVALID_INPUT);
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, INT64_MIN));
    in.total_counts = INT64_MAX;
    ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_INVALID_INPUT);
}

static void test_cal_reachability(void)
{
    FocCalScan_t scan;
    FocCalScanCfg_t cfg = cal_full;
    cfg.speed_rad_s = -0.2f;
    cfg.cycles = 6U;
    cfg.total_max_ms = 90000U;
    ASSERT_TRUE(!FOC_CalScan_Init(&scan, &cfg, 0));
    cfg = cal_swing;
    cfg.total_max_ms = 21010U;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, 0));
    cfg.total_max_ms--;
    ASSERT_TRUE(!FOC_CalScan_Init(&scan, &cfg, 0));
}

static void test_cal_swing_insufficient_ramp_margin(void)
{
    FocCalScan_t scan;
    FocCalScanCfg_t cfg = cal_swing;
    cfg.accel_rad_s2 = 1.0f; /* 巡航段无法覆盖两侧拟合窗 */
    ASSERT_TRUE(!FOC_CalScan_Init(&scan, &cfg, 0));

    /* 0.5 rad/s、1 rad/s² 需要 0.125 rad。边界可用，少一个浮点间隔就拒绝。 */
    cfg.settle_margin_rad = 0.125f;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, 0) && scan.initialized);
    /* 短进场段也必须放得下完整加减速。 */
    FocCalScanCfg_t short_entry = cal_swing;
    short_entry.half_span_rad = 0.4375f;
    short_entry.settle_margin_rad = 0.25f;
    short_entry.accel_rad_s2 = 0.5f;
    ASSERT_TRUE(!FOC_CalScan_Init(&scan, &short_entry, 0));
    short_entry.half_span_rad = 0.5f;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &short_entry, 0));
    cfg.settle_margin_rad = nextafterf(0.125f, 0.0f);
    ASSERT_TRUE(!FOC_CalScan_Init(&scan, &cfg, 0) && !scan.initialized);
}

/* 前两程和后续通用趟次必须在同一时间基准上换向。逐拍跟随上一拍参考，
 * 检查进入每个采集窗的方向、位置连续性以及最终回到开波点。 */
static void test_swing_multiple_passes(void)
{
    FocCalScanCfg_t cfg = cal_swing;
    cfg.accel_rad_s2 = 2.90f;
    cfg.cycles = 6U;
    cfg.total_max_ms = 90000U;
    FocCalScan_t scan;
    const int64_t zero = INT64_MIN + 4096;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, zero));
    FocCalScanOut_t prev = {0};
    unsigned passes = 0U;
    for (uint32_t ms = 1; ms <= scan.estimated_ms + 1U; ++ms)
    {
        const FocCalScanInput_t in = {.elapsed_ticks = ms * FOC_CAL_TICKS_PER_MS,
                                      .total_counts = zero + (int32_t)roundf(prev.ref_counts),
                                      .speed_meas_rad_s = prev.speed_rad_s};
        FocCalScanOut_t out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && fabsf(out.error_counts) < 1.0f);
        ASSERT_TRUE(fabsf(out.speed_rad_s - prev.speed_rad_s) < 0.003f);
        if (out.capture && !prev.capture) ++passes;
        if (out.capture) ASSERT_TRUE(out.speed_rad_s == ((passes & 1U) ? 0.5f : -0.5f));
        prev = out;
        if (out.finished) break;
    }
    ASSERT_TRUE(passes == 2U * cfg.cycles && prev.finished && prev.at_end && scan.measured_counts == 0);
}

/* 让测量值落后参考一拍，覆盖多圈大基准、两次换向和终点实测停稳。 */
static void test_cal_swing_path_and_real_stop(void)
{
    FocCalScan_t scan;
    const int64_t zero = INT64_MAX - 4096;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, zero));
    FocCalScanInput_t in = {.total_counts = zero};
    FocCalScanOut_t out = {0};
    float low = 0.0f, high = 0.0f, velocity = 0.0f;
    for (uint32_t ms = 1; ms <= 16708U; ++ms)
    {
        in.elapsed_ticks = ms * 20U;
        in.total_counts = zero + (int32_t)roundf(out.ref_counts);
        in.speed_meas_rad_s = out.speed_rad_s;
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && !out.finished);
        ASSERT_TRUE(fabsf(out.speed_rad_s - velocity) <= 0.00201f && fabsf(out.speed_rad_s) <= 0.5f);
        velocity = out.speed_rad_s;
        low = fminf(low, out.ref_counts);
        high = fmaxf(high, out.ref_counts);
        ASSERT_TRUE(fabsf(out.error_counts) < 1.0f);
    }
    ASSERT_FLOAT_NEAR(low, -853.3333f, 0.01f);
    ASSERT_FLOAT_NEAR(high, 853.3333f, 0.01f);
    ASSERT_TRUE(out.ref_counts == 0.0f && out.speed_rad_s == 0.0f);
    for (uint32_t ms = 1; ms <= 300U; ++ms)
    {
        in.elapsed_ticks += 20U;
        in.total_counts = zero + ((ms == 100U) ? 21 : 20);
        in.speed_meas_rad_s = (ms == 199U) ? -0.25f : 0.0f;
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && !out.capture);
        ASSERT_TRUE(out.finished == (ms == 300U));
    }
}

static void test_cal_full_stop_requires_continuous_samples(void)
{
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, 0));
    FocCalScanInput_t in = {0};
    FocCalScanOut_t out = {0};
    for (unsigned ms = 1; ms <= 12550U; ++ms)
    {
        in.elapsed_ticks += 20U;
        in.total_counts = (int32_t)roundf(out.ref_counts);
        in.speed_meas_rad_s = out.speed_rad_s;
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(!out.finished && out.reason == FOC_CAL_GUARD_NONE);
    }
    ASSERT_TRUE(out.speed_rad_s == 0.0f);
    in.elapsed_ticks += 1000U; /* 缺 50 ms 反馈，不计入停稳时间 */
    for (unsigned ms = 0; ms <= 100U; ++ms)
    {
        in.elapsed_ticks += 20U;
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && !out.capture);
        ASSERT_TRUE(out.finished == (ms == 100U));
    }
}

static void test_cal_swing_fit_window(void)
{
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, 0));
    FocCalScanInput_t in = {0};
    FocCalScanOut_t out = {0};
    unsigned forward = 0U, reverse = 0U;
    for (uint32_t ms = 1; ms <= 16708U; ++ms)
    {
        in.elapsed_ticks += 20U;
        in.total_counts = (int32_t)roundf(out.ref_counts);
        in.speed_meas_rad_s = out.speed_rad_s;
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE);
        const bool inside = (ms > 2868U && ms < 13840U && in.total_counts >= -796 && in.total_counts <= 796);
        ASSERT_TRUE(out.capture == inside);
        if (out.capture)
        {
            ASSERT_TRUE(fabsf(out.speed_rad_s) == 0.5f);
            if (out.speed_rad_s > 0.0f) { ++forward; } else { ++reverse; }
        }
    }
    ASSERT_TRUE(forward > 4800U && reverse > 4800U);
}

static void test_cal_full_warmup_and_both_directions(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        FocCalScan_t scan;
        FocCalScanCfg_t cfg = cal_full;
        cfg.speed_rad_s *= (float)sign;
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, -10000));
        FocCalScanInput_t in = {0};
        FocCalScanOut_t out = {0};
        unsigned samples = 0U;
        for (uint32_t ms = 1; ms <= 12700U; ++ms)
        {
            in.elapsed_ticks += 20U;
            in.total_counts = -10000 + (int32_t)roundf(out.ref_counts);
            in.speed_meas_rad_s = out.speed_rad_s;
            out = FOC_CalScan_Step(&scan, &in);
            ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && out.speed_rad_s * (float)sign >= 0.0f);
            if (out.capture)
            {
                ASSERT_TRUE(out.speed_rad_s == cfg.speed_rad_s);
                ASSERT_TRUE(fabsf(out.ref_counts) >= 2048.0f && fabsf(out.ref_counts) < 14336.0f);
                ++samples;
            }
            if (out.finished) { break; }
        }
        ASSERT_TRUE(out.finished && !out.capture);
        ASSERT_TRUE(samples == 9425U);
    }
}

static void test_cal_regen_descent_no_restart(void)
{
    for (unsigned k = 0; k < 2U; ++k)
    {
        FocCalScan_t scan;
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, 0));
        FocCalScanInput_t in = {0};
        FocCalScanOut_t out = {0};
        for (uint32_t ms = 1; ms <= 9500U; ++ms)
        {
            in.elapsed_ticks += 20U;
            in.total_counts = (int32_t)roundf(out.ref_counts);
            in.speed_meas_rad_s = out.speed_rad_s;
            out = FOC_CalScan_Step(&scan, &in);
            ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE);
        }
        ASSERT_TRUE(in.total_counts > 0 && out.speed_rad_s < 0.0f);
        in.elapsed_ticks += 20U;
        in.regen_active = (k == 0U);
        in.regen_zero_forced = (k == 1U);
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_REGEN_CLAMP);
        ASSERT_TRUE(!out.finished && !out.capture && out.speed_rad_s == 0.0f && out.error_counts == 0.0f);
        /* 解除夹零时摆臂已下垂，禁止追赶旧轨迹或覆写首因。 */
        in.regen_active = false;
        in.regen_zero_forced = false;
        in.total_counts = 0;
        for (unsigned i = 0; i < 100U; ++i)
        {
            in.elapsed_ticks += 20U;
            out = FOC_CalScan_Step(&scan, &in);
            ASSERT_TRUE(out.reason == FOC_CAL_GUARD_REGEN_CLAMP && out.speed_rad_s == 0.0f && !out.capture);
        }
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, 0));
        in.elapsed_ticks = 1U;
        ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_NONE);
    }
}

/* 整圈预热期间同样要保护，覆盖限流、夹零以及两者同时发生。 */
static void test_cal_full_regen_during_warmup(void)
{
    for (unsigned flags = 1U; flags <= 3U; ++flags)
    {
        FocCalScan_t scan;
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, 0));
        FocCalScanInput_t in = {.elapsed_ticks = 20U,
                                .regen_active = (flags & 1U) != 0U,
                                .regen_zero_forced = (flags & 2U) != 0U};
        FocCalScanOut_t out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_REGEN_CLAMP);
        ASSERT_TRUE(!out.capture && !out.finished && out.speed_rad_s == 0.0f);
        in = (FocCalScanInput_t){.elapsed_ticks = 40U};
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_REGEN_CLAMP && out.speed_rad_s == 0.0f && !out.capture);
    }
}

static void test_cal_angle_first_window(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        FocCalScan_t scan;
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, -30000));
        FocCalScanInput_t in = {.elapsed_ticks = 1U, .total_counts = -30000 + sign * 967};
        ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_NONE);
        in.elapsed_ticks += 20U;
        in.total_counts += sign;
        ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_ANGLE_LIMIT);
    }
}

static void test_cal_tracking_continuous_time(void)
{
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, 0));
    FocCalScanInput_t in = {0};
    for (unsigned ms = 1; ms <= 102U; ++ms)
    {
        in.elapsed_ticks += 20U;
        in.total_counts = (ms == 50U) ? 0 : 100;
        const FocCalScanOut_t out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == ((ms == 102U) ? FOC_CAL_GUARD_TRACK_ERR : FOC_CAL_GUARD_NONE));
    }
}

/* 回零后参考固定为 0，便于精确构造正负 80 格和 81 格的误差。 */
static void test_cal_track_error_boundary(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        FocCalScan_t scan;
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_swing, 0));
        FocCalScanInput_t in = {.speed_meas_rad_s = 0.25f};
        FocCalScanOut_t out = {0};
        for (uint32_t ms = 1U; ms <= 17000U; ++ms)
        {
            in.elapsed_ticks += FOC_CAL_TICKS_PER_MS;
            in.total_counts = (int32_t)roundf(out.ref_counts);
            out = FOC_CalScan_Step(&scan, &in);
            ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && !out.finished);
        }
        ASSERT_TRUE(out.ref_counts == 0.0f);
        for (uint32_t ms = 0U; ms <= 102U; ++ms)
        {
            in.elapsed_ticks += FOC_CAL_TICKS_PER_MS;
            in.total_counts = sign * ((ms < 52U) ? 80 : 81);
            out = FOC_CalScan_Step(&scan, &in);
            ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && !out.finished);
        }
        /* 恰好连续 50 ms 仍放行，下一次结算超过阈值。 */
        in.elapsed_ticks += FOC_CAL_TICKS_PER_MS;
        ASSERT_TRUE(FOC_CalScan_Step(&scan, &in).reason == FOC_CAL_GUARD_TRACK_ERR);
    }
}

static void test_cal_stall_direction_and_progress(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        FocCalScanCfg_t cfg = cal_full;
        cfg.speed_rad_s = (float)sign * 0.2f;
        cfg.cycles = 1U;
        cfg.total_max_ms = 90000U;
        FocCalScan_t scan;
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, 0));
        FocCalScanInput_t in = {0};
        /* 先跟随至 1 s。第一个固定窗刚好走 15 格，第二窗倒退 16 格。 */
        for (int ms = 1; ms <= 1600; ++ms)
        {
            in.elapsed_ticks += 20U;
            if (ms < 1000)
            {
                in.total_counts = sign * (int32_t)((float)ms * 0.13f);
            }
            else
            {
                in.iq_meas_a = -0.70f;
                in.total_counts = sign * (125 + ((ms <= 1300) ? (ms - 1000) / 20 : 15 - (ms - 1300) * 16 / 300));
            }
            const FocCalScanOut_t out = FOC_CalScan_Step(&scan, &in);
            ASSERT_TRUE(out.reason == ((ms == 1600) ? FOC_CAL_GUARD_STALL : FOC_CAL_GUARD_NONE));
        }
    }
}

/* 首窗走 40 格、次窗完全停住。若换窗只更新时间，首窗位移会掩盖停滞。 */
static void test_cal_stall_after_valid_window(void)
{
    FocCalScanCfg_t cfg = cal_full;
    cfg.speed_rad_s = 0.2f;
    cfg.cycles = 1U;
    cfg.total_max_ms = 90000U;
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, 0));
    FocCalScanInput_t in = {0};
    for (int ms = 1; ms <= 1600; ++ms)
    {
        in.elapsed_ticks += FOC_CAL_TICKS_PER_MS;
        if (ms < 1000)
        {
            in.total_counts = ms / 10;
        }
        else
        {
            in.iq_meas_a = 0.80f;
            in.total_counts = (ms < 1300) ? 100 + (ms - 1000) * 40 / 300 : 140;
        }
        const FocCalScanOut_t out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == ((ms == 1600) ? FOC_CAL_GUARD_STALL : FOC_CAL_GUARD_NONE));
    }
}

static void test_cal_high_current_resets_and_scales(void)
{
    FocCalScanCfg_t cfg = cal_full;
    for (unsigned k = 0; k < 2U; ++k)
    {
        cfg.iq_limit_a = (k == 0U) ? 1.0f : 1.95f;
        FocCalScan_t scan;
        ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, 0));
        FocCalScanInput_t in = {0};
        FocCalScanOut_t out = {0};
        for (unsigned ms = 1; ms <= 4002U; ++ms)
        {
            in.elapsed_ticks += 20U;
            in.total_counts = (int32_t)roundf(out.ref_counts);
            in.iq_meas_a = ((ms == 2000U) ? -0.91f : -0.93f) * cfg.iq_limit_a;
            out = FOC_CalScan_Step(&scan, &in);
            ASSERT_TRUE(out.reason == ((ms == 4002U) ? FOC_CAL_GUARD_HIGH_CURR_TIME : FOC_CAL_GUARD_NONE));
        }
    }
}

/* 整圈扫描保持同向进展，单独验证高流门限和持续时间的等号边界。 */
static void test_cal_high_current_boundary(void)
{
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, 0));
    FocCalScanInput_t in = {0};
    FocCalScanOut_t out = {0};
    for (unsigned ms = 1U; ms <= 4004U; ++ms)
    {
        in.elapsed_ticks += FOC_CAL_TICKS_PER_MS;
        in.total_counts = (int32_t)roundf(out.ref_counts);
        /* 此配置限流 1 A。先保持在门限 2001 ms，再升高一个浮点间隔。 */
        in.iq_meas_a = (ms <= 2002U) ? 0.92f : nextafterf(0.92f, 1.0f);
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == ((ms == 4004U) ? FOC_CAL_GUARD_HIGH_CURR_TIME : FOC_CAL_GUARD_NONE));
    }
}

static void test_cal_timeout_across_enable_edge(void)
{
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, 0));
    FocCalScanInput_t in = {.elapsed_ticks = 1U, .speed_meas_rad_s = 0.25f};
    FocCalScanOut_t out = FOC_CalScan_Step(&scan, &in);
    ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && !out.finished);
    ASSERT_FLOAT_NEAR(out.speed_rad_s, 0.0001f, 1e-7f);
    for (unsigned ms = 1; ms <= 30000U; ++ms)
    {
        in.elapsed_ticks += 20U;
        in.total_counts = (int32_t)roundf(out.ref_counts);
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(!out.finished);
        ASSERT_TRUE(out.reason == ((ms == 30000U) ? FOC_CAL_GUARD_TOTAL_TIMEOUT : FOC_CAL_GUARD_NONE));
    }
}

/* 与首窗仅 1 拍的用例配对，验证完整首窗恰好落在总时限时不会提前报错。 */
static void test_cal_timeout_exact_deadline(void)
{
    FocCalScan_t scan;
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cal_full, 0));
    FocCalScanInput_t in = {.speed_meas_rad_s = 0.25f};
    FocCalScanOut_t out = {0};
    for (uint32_t ms = 1U; ms <= cal_full.total_max_ms; ++ms)
    {
        in.elapsed_ticks += FOC_CAL_TICKS_PER_MS;
        in.total_counts = (int32_t)roundf(out.ref_counts);
        out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE && !out.finished);
    }
}

int main(void)
{
    RUN_TEST(test_cal_init_and_invalid_samples);
    RUN_TEST(test_cal_reachability);
    RUN_TEST(test_cal_swing_insufficient_ramp_margin);
    RUN_TEST(test_cal_swing_path_and_real_stop);
    RUN_TEST(test_swing_multiple_passes);
    RUN_TEST(test_cal_full_stop_requires_continuous_samples);
    RUN_TEST(test_cal_swing_fit_window);
    RUN_TEST(test_cal_full_warmup_and_both_directions);
    RUN_TEST(test_cal_regen_descent_no_restart);
    RUN_TEST(test_cal_full_regen_during_warmup);
    RUN_TEST(test_cal_angle_first_window);
    RUN_TEST(test_cal_tracking_continuous_time);
    RUN_TEST(test_cal_track_error_boundary);
    RUN_TEST(test_cal_stall_direction_and_progress);
    RUN_TEST(test_cal_stall_after_valid_window);
    RUN_TEST(test_cal_high_current_resets_and_scales);
    RUN_TEST(test_cal_high_current_boundary);
    RUN_TEST(test_cal_timeout_across_enable_edge);
    RUN_TEST(test_cal_timeout_exact_deadline);

    TEST_SUMMARY();
}
