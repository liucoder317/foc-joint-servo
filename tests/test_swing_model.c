/* M3 固定双销机械回归。固定种子，模型用于否证，实板放行另看同趟 AB、PB9 和 CSV。 */
#include "test_servo_fixture.h"
#include "foc_cogging.h"
#include "foc_encoder.h"
#include "foc_speed_pi.h"

#define RAD_PER_COUNT (6.283185307179586 / 4096.0)
#define DT (0.00005)
#define KT (0.028368)

typedef struct
{
    double pos, velocity, iq, disturbance;
    uint32_t seed;
    int count;
} Plant;

static double uniform(Plant *p)
{
    p->seed = p->seed * 1664525U + 1013904223U;
    return (double)(p->seed >> 8) / 16777216.0;
}

/* 0.030 A RMS 采样噪声、0.04 格边沿偏差、低速摩擦曲线与 44e-6 空臂惯量是模型假设。 */
static double advance(Plant *p, unsigned tick, double mass, double arm, double vq, double pulse)
{
    const double inertia = 44e-6 + mass * arm * arm;
    const double gravity = (0.202 + 9.788 * mass * arm / KT) * sin(p->pos);
    /* 同一张实测表只加在被控对象侧。 */
    const double cog = FOC_Cogging_Lookup(&g_foc_cogging_table, (uint16_t)(2402 + p->count));
    if ((tick % 20U) == 1U) p->disturbance = 0.015 * (2.0 * uniform(p) - 1.0);
    const double friction = 0.13 + 0.032 * (exp(-4.0 * p->velocity * p->velocity) - exp(-1.0));
    p->iq += DT * (vq - 0.3171 * p->iq - KT * p->velocity) / 0.00035;
    const double dv = DT * KT / inertia;
    const double v = p->velocity + dv * (p->iq - gravity - cog + p->disturbance + pulse);
    p->velocity = copysign(fmax(0.0, fabs(v) - dv * friction), v);
    p->pos += DT * p->velocity;
    const double x = p->pos / RAD_PER_COUNT;
    p->count = (int)lround(x + 0.04 * sin(x * 1.57079632679));
    return p->iq + 0.030 * 3.464101615 * (uniform(p) - 0.5);
}

/* 10 ms 真实位移均速去直流后搜索 10..45 Hz 主峰，避免验收 LPF 掩盖振荡。 */
static double dominant(const double *speed, int n, double *amplitude)
{
    double best = 0.0, hz = 0.0;
    for (int k = n / 100; k <= 45 * n / 1000; ++k)
    {
        double re = 0.0, im = 0.0;
        for (int i = 0; i < n; ++i)
        {
            const double phase = 6.283185307179586 * k * i / n;
            re += speed[i] * cos(phase);
            im += speed[i] * sin(phase);
        }
        const double power = re * re + im * im;
        if (power > best)
        {
            best = power;
            hz = 1000.0 * k / n;
        }
    }
    *amplitude = 2.0 * sqrt(best) / n;
    return hz;
}

/* 新旧对照使用同一简化 q 轴电流 PI、真实 M/T、扫描核与速度 PI。与下方完整 ISR 独立。 */
static void compare_control(bool legacy, bool pulse, double *amplitude)
{
    Plant p = {.seed = 42U};
    FocEncoder_t enc;
    const FocEncoderCfg_t ec = {4096U, 4U, 1, 0.20f};
    ASSERT_TRUE(FOC_Encoder_Init(&enc, &ec, 0U) && FOC_Encoder_ConfigMt(&enc, 1000U, 4U));
    FocCalScan_t scan;
    const FocCalScanCfg_t cfg = {FOC_CAL_SCAN_SWING, 4096U, 1U, 30000U, 0.5f, legacy ? 2.0f : BOARD_SWING_ACCEL_RAD_S2,
                                 1.308997f, 0.0872665f, 0.1745f, 2.0f};
    ASSERT_TRUE(FOC_CalScan_Init(&scan, &cfg, 0));
    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, legacy ? 0.20f : BOARD_SWING_SPEED_KP, legacy ? 8.0f : BOARD_SWING_SPEED_KI);
    double history[10] = {0}, speeds[5000], vq = 0.0, integral = 0.0, early = 0.0, late = 0.0;
    int prev = 0, samples = 0, gaps = 0;
    FocSwingObserver_t obs = {0};
    float held = 0.0f, fit = 0.0f;
    for (unsigned t = 1; t <= 160000U; ++t)
    {
        const double kick = (pulse && t > 110000U && t <= 110080U) ? 0.12 : 0.0;
        const double measured = advance(&p, t, 0.0, 0.0, vq, kick);
        const double e = (double)held - measured;
        integral += 996.0 * DT * e;
        vq = 1.15 * e + integral;
        ASSERT_TRUE(FOC_Encoder_UpdateAngleCheckedMt(&enc, (uint16_t)p.count, 64U, 1U));
        if (t % 20U) continue;
        ASSERT_TRUE(FOC_Encoder_UpdateSpeedMt(&enc, BOARD_PWM_TS_S));
        const FocCalScanInput_t in = {.elapsed_ticks = t, .total_counts = p.count,
            .speed_meas_rad_s = enc.speed_rad_s, .iq_meas_a = (float)measured};
        const FocCalScanOut_t out = FOC_CalScan_Step(&scan, &in);
        ASSERT_TRUE(out.reason == FOC_CAL_GUARD_NONE);
        const float ref = out.speed_rad_s + (legacy ? 18.0f : BOARD_SWING_POS_KP) * out.error_counts * (float)RAD_PER_COUNT;
        const float delta = (float)(p.count - prev) * (float)RAD_PER_COUNT;
        prev = p.count;
        if (!legacy)
        {
            ASSERT_TRUE(FOC_SwingObserver_Step(&obs, delta * 1000.0f, t != 20U));
            pi.kp = BOARD_SWING_SPEED_KP * FOC_SwingGainScale(out.speed_rad_s);
        }
        const FocSpeedPiOut_t u = legacy
            ? FOC_SpeedPi_StepAsymWithFf(&pi, ref, enc.speed_rad_s, 0.001f, -2.0f, 2.0f, 0.0f, false)
            : FOC_SpeedPi_StepDisplacement(&pi, ref, obs.speed,
                t == 20U ? 0.0f : ref * 0.001f - delta, -2.0f, 2.0f);
        ASSERT_TRUE(u.valid && !u.saturated);
        held = u.iq_effective;
        fit += 0.025f * (delta * 1000.0f - fit);
        const unsigned index = t / 20U % 10U;
        const double speed = (p.pos - history[index]) * 100.0;
        history[index] = p.pos;
        if (out.capture)
        {
            ASSERT_TRUE(samples < 5000);
            speeds[samples++] = speed - 0.5;
            if (fabsf(fit - 0.5f) > 0.075f) ++gaps;
        }
        if (t > 110000U && t <= 111000U) early = fmax(early, fabs(speed - 0.5));
        if (t > 114000U && t <= 116000U) late = fmax(late, fabs(speed - 0.5));
    }
    ASSERT_TRUE(samples > 4500);
    const double hz = dominant(speeds, samples, amplitude);
    printf("swing legacy=%d pulse=%d peak=%.2f Hz amplitude=%.4f gap=%d/%d early=%.4f late=%.4f\n",
           legacy, pulse, hz, *amplitude, gaps, samples, early, late);
    if (legacy) ASSERT_TRUE(hz > 17 && hz < 23 && gaps > 0);
    else if (pulse) ASSERT_TRUE(early > 0.12 && late < early * 0.6);
    else ASSERT_TRUE(gaps == 0);
}

static void test_legacy_resonance(void)
{
    double old = 0, current = 0;
    compare_control(true, false, &old);
    compare_control(false, false, &current);
    ASSERT_TRUE(current < old * 0.4);
}

static void test_pulse_decay(void)
{
    double amplitude;
    compare_control(false, true, &amplitude);
}

/* 完整 ADC ISR + 三相量化 + 实际分箱与导出，故意保留旧 Watch 增益。 */
/* 不调用扫描核或分箱函数。按单趟解析时段、实际 AB 格数独立统计应采拍。 */
static void count_expected(unsigned bins[256], unsigned elapsed, int count)
{
    const double ramp = 0.5 / 2.90;
    const double entry = 1.308997 / 0.5 + ramp;
    const double pass = 2.0 * 1.308997 / 0.5 + ramp;
    const double time = elapsed * DT - entry;
    if (count < -796 || count > 796 || time < 0.0 || time >= 2.0 * pass) return;
    const bool reverse = time >= pass;
    const double local = reverse ? time - pass : time;
    if (local < ramp || local > pass - ramp) return;
    const unsigned bin = count == 796 ? 127U : (unsigned)(count + 796) * 128U / 1592U;
    ++bins[bin + (reverse ? 128U : 0U)];
}

static bool complete_bins(const unsigned expected[256], const unsigned actual[256], unsigned total)
{
    unsigned sum = 0;
    for (unsigned i = 0; i < 256U; ++i)
    {
        if (!expected[i] || expected[i] != actual[i]) return false;
        sum += actual[i];
    }
    return sum == total;
}

static void fixed_pin_run(double mass, double arm)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = (2402U + BOARD_ENC_ZERO_ABZ) * BOARD_ENC_SPI_TO_ABZ_DIV;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.auto_adc_on_tick = false;
    for (int k = 0; k < 65; ++k) speed_test_tick(0);
    g_servo.drive_mode = SERVO_MODE_CAL_SCAN;
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
    g_servo.cal_cfg.iq_limit_a = 2.0f;
    g_servo.speed_kp_cmd = 0.20f;
    g_servo.speed_ki_cmd = 8.0f;
    g_servo.cogging_ff_enable = 1U;
    g_servo.pwm_enable_cmd = 1U;
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ACTIVE && Servo_Enc_GetMechCounts() == 2402U);
    Plant p = {.seed = 42U};
    unsigned expected[256] = {0}, actual[256] = {0};
    unsigned first = 0;
    float peak = 0.0f;
    for (unsigned t = 1; t <= 400000U && g_servo.cal_state == CAL_RUN_ACTIVE; ++t)
    {
        const int prev = p.count;
        const float iq = (float)advance(&p, t, mass, arm, (double)g_servo.vq_eff, 0.0);
        const float theta = Servo_Enc_GetElecAngle();
        for (unsigned i = 0; i < 3; ++i)
        {
            const float current = -iq * sinf(theta - (float)i * 2.094395102f);
            g_mock_bsp.adc_raw[i] = (uint16_t)lroundf(g_servo.adc_offset[i] + current / (BOARD_I_PER_LSB * BOARD_I_SIGN));
        }
        speed_test_tick((uint16_t)(p.count - prev));
        if (!first && g_servo.cal_elapsed_ticks)
        {
            first = t;
            ASSERT_TRUE(first <= 20U);
        }
        if (first && (t - first) % 20U == 0U && g_servo.cal_state == CAL_RUN_ACTIVE)
        {
            ASSERT_TRUE(g_servo.cal_elapsed_ticks == t);
            count_expected(expected, t, p.count);
        }
        peak = fmaxf(peak, fabsf(g_servo.iq_meas));
        ASSERT_TRUE(!g_servo.ff_active && g_servo.iq_ff == 0.0f && !Servo_Fault_HasAny());
    }
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_DONE && !g_mock_bsp.moe_enabled && peak < 1.96f);
    g_servo.cal_cmd = 2U;
    for (int i = 0; i < 261; ++i) Servo_App_Poll();
    const char *ticks = strstr(g_mock_bsp.uart_buf, "sample_ticks=");
    const char *finish = strstr(g_mock_bsp.uart_buf, "# finish_reason=");
    unsigned n, valid, flags;
    ASSERT_TRUE(g_servo.cal_export_ok && ticks && finish && sscanf(ticks, "sample_ticks=%u", &n) == 1);
    ASSERT_TRUE(sscanf(finish, "# finish_reason=0,valid_samples=%u,fault_mask=0,flags_summary=%u", &valid, &flags) == 2);
    printf("fixed pins %.1f g @ %.1f mm peak=%.3f A valid=%u/%u flags=%u\n",
           mass * 1000.0, arm * 1000.0, (double)peak, valid, n, flags);
    ASSERT_TRUE(n > 9500U && n == valid && flags == 0U);
    const char *row = strstr(finish, "bin,count,");
    for (unsigned i = 0; i < 256U; ++i)
    {
        unsigned index;
        ASSERT_TRUE(row && (row = strchr(row, '\n')) != NULL);
        ++row;
        ASSERT_TRUE(sscanf(row, "%u,%u,", &index, &actual[i]) == 2 && index == i);
    }
    ASSERT_TRUE(complete_bins(expected, actual, n));
    /* 模拟漏一拍且总数同步少一，再模拟整个反向箱漏采。 */
    --actual[0];
    ASSERT_TRUE(!complete_bins(expected, actual, n - 1U));
    ++actual[0];
    actual[128] = 0;
    ASSERT_TRUE(!complete_bins(expected, actual, n - expected[128]));
}

static void test_fixed_pins(void)
{
    ASSERT_TRUE(FOC_Cogging_CanEnable(&g_foc_cogging_table, BOARD_ENC_ZERO_ABZ));
    fixed_pin_run(0.0, 0.0);
    fixed_pin_run(0.010, 0.0845);
    fixed_pin_run(0.020, 0.0845);
    fixed_pin_run(0.0501, 0.0342);
    fixed_pin_run(0.100, 0.0342);
}

int main(void)
{
    RUN_TEST(test_legacy_resonance);
    RUN_TEST(test_pulse_decay);
    RUN_TEST(test_fixed_pins);
    TEST_SUMMARY();
}
