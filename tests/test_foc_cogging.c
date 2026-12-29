#include "test_mini.h"
#include "foc_cogging.h"
#include "foc_encoder.h"
#include "foc_speed_pi.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define IQ_TOL_A 1.0e-6f

/* 四个非零箱中心，覆盖跨符号插值与一圈首尾连接。 */
static const FocCoggingTable_t fixture = {
    .iq_0p1ma = {[0] = 600, [1] = -200, [2] = 3, [255] = -1000},
    .cal_zero_offset_counts = 1032,
    .coulomb_a = 0.2f,
    .valid = 2U
};

static void test_lookup_input_guards(void)
{
    FocCoggingTable_t invalid = fixture;
    invalid.valid = 0U;
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(NULL, 8U), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&invalid, 8U), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, 4104U), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, 4096U), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, UINT16_MAX), 0.0f, 0.0f);
}

static void test_lookup_all_centers_and_scale(void)
{
    FocCoggingTable_t table = fixture;
    for (int k = 0; k < 256; ++k)
    {
        table.iq_0p1ma[k] = (int16_t)(11 * k - 1300);
    }
    for (int k = 0; k < 256; ++k)
    {
        const float expected = (float)table.iq_0p1ma[k] / 10000.0f;
        ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&table, (uint16_t)(16 * k + 8)), expected, IQ_TOL_A);
    }
}

static void test_lookup_signed_and_sub_quantum(void)
{
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, 12U), 0.040f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, 16U), 0.020f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, 20U), 0.0f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, 23U), -0.015f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, 32U), -0.00985f, IQ_TOL_A);
}

static void test_lookup_wrap_and_negative_turns(void)
{
    FocEncoder_t enc = {.initialized = true, .cfg = {.cpr = 4096U}, .zero_offset_counts = 1032};
    const int64_t origin = -4096LL * 1000000000LL + 1032LL;
    const float expected[] = {-0.030f, -0.020f, -0.010f, 0.0f, 0.010f, 0.020f};
    for (int k = 0; k < 6; ++k)
    {
        enc.total_counts = origin - 1 + k;
        const uint16_t x = FOC_Encoder_GetMechCounts(&enc);
        ASSERT_TRUE(x == (uint16_t)((k == 0) ? 4095 : k - 1));
        ASSERT_FLOAT_NEAR(FOC_Cogging_Lookup(&fixture, x), expected[k], IQ_TOL_A);
    }
}

/* 对整个机械周期投影，同时检查幅值，避免零输出通过相位测试。 */
static void test_lookup_order48_phase(void)
{
    FocCoggingTable_t table = fixture;
    const double radians_per_count = 48.0 * 2.0 * acos(-1.0) / 4096.0;
    for (int k = 0; k < 256; ++k)
    {
        table.iq_0p1ma[k] = (int16_t)lround(1000.0 * sin(radians_per_count * (16 * k + 8)));
    }
    double in_phase = 0.0;
    double quadrature = 0.0;
    for (uint16_t x = 0U; x < 4096U; ++x)
    {
        const double current = (double)FOC_Cogging_Lookup(&table, x);
        in_phase += current * sin(radians_per_count * x);
        quadrature += current * cos(radians_per_count * x);
    }
    const double amplitude = hypot(in_phase, quadrature) / 2048.0;
    ASSERT_TRUE(amplitude > 0.088 && amplitude < 0.090);
    ASSERT_TRUE(fabs(atan2(quadrature, in_phase)) < acos(-1.0) / 180.0);
}

static void test_zero_binding_and_recalibration(void)
{
    FocCoggingTable_t table = fixture;
    ASSERT_TRUE(!FOC_Cogging_CanEnable(NULL, 0));
    ASSERT_TRUE(!FOC_Cogging_CanEnable(&g_foc_cogging_table, 0));
    ASSERT_TRUE(FOC_Cogging_CanEnable(&table, 1032));
    ASSERT_TRUE(!FOC_Cogging_CanEnable(&table, 1024));
    ASSERT_TRUE(!FOC_Cogging_CanEnable(&table, 1032 + 4096));
    table.valid = 0U;
    ASSERT_TRUE(!FOC_Cogging_CanEnable(&table, 1032));
}

static void test_friction_reference_ramp(void)
{
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(-2.0f, 0.2f), -0.2f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(-0.5f, 0.2f), -0.2f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(-0.25f, 0.2f), -0.1f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(0.0f, 0.2f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(0.125f, 0.2f), 0.05f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(0.5f, 0.2f), 0.2f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(2.0f, 0.2f), 0.2f, IQ_TOL_A);
}

static void test_friction_limit_both_directions(void)
{
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(1.0f, 0.8f), 0.35f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(-1.0f, 0.8f), -0.35f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(1.0f, 0.0f), 0.0f, 0.0f);
}

static void test_feedforward_invalid_inputs(void)
{
    FocCoggingTable_t bad = fixture;
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(NAN, 0.2f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(0.5f, INFINITY), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Friction_Step(0.5f, -0.1f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(NULL, 1032, 8U, 1.0f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(&fixture, 1032, 4096U, 1.0f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(&fixture, 1032, 8U, NAN), 0.0f, 0.0f);
    bad.coulomb_a = NAN;
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(&bad, 1032, 8U, 1.0f), 0.0f, 0.0f);
}

static void test_feedforward_rechecks_zero_and_limits_sum(void)
{
    FocCoggingTable_t table = fixture;
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(&table, 1032, 8U, -0.25f), -0.04f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(&table, 1033, 8U, -0.25f), 0.0f, 0.0f);
    table.iq_0p1ma[0] = 4000;
    table.iq_0p1ma[1] = -4000;
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(&table, 1032, 8U, 2.0f), 0.5f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(FOC_Cogging_Step(&table, 1032, 24U, -2.0f), -0.5f, IQ_TOL_A);
}

static void test_pi_ff_invalid_input_preserves_state(void)
{
    FocSpeedPi_t pi = {.kp = 0.1f, .ki = 1.0f, .integral = 0.6f};
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(NULL, 0, 0, 0, -1, 1, 0, false).valid);
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, 1, 0, 0, 0.1f, 1, 0, false).valid);
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, 1, 0, 0, -1, -0.1f, 0, false).valid);
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, 1, 0, -1, -1, 1, 0, false).valid);
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, 1, 0, 0, 0, 0, NAN, false).valid);
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, INFINITY, 0, 0, -1, 1, 0, true).valid);
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, FLT_MAX, -FLT_MAX, 1, -1, 0, 0, false).valid);
    pi.ki = FLT_MAX;
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, 2, 0, 1, -1, 0, 0, false).valid);
    pi.ki = -1.0f;
    ASSERT_TRUE(!FOC_SpeedPi_StepAsymWithFf(&pi, 0, 0, 0, -1, 1, 0, false).valid);
    ASSERT_FLOAT_NEAR(pi.integral, 0.6f, 0.0f);
}

static void test_pi_ff_zero_fence(void)
{
    FocSpeedPi_t pi = {.kp = 0.5f, .ki = 1.0f, .integral = -0.4f};
    const FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, 2, 0, 0.001f, 0, 0, 0.3f, false);
    ASSERT_TRUE(out.valid);
    ASSERT_FLOAT_NEAR(out.iq_requested, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(out.iq_effective, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);
}

static void test_pi_ff_quick_stop_brakes_without_bias(void)
{
    FocSpeedPi_t pi = {.kp = 0.25f, .ki = 20.0f, .integral = 0.45f};
    FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, 0, 2, 0.001f, -1, 0, 0.4f, true);
    ASSERT_TRUE(out.valid && !out.saturated);
    ASSERT_FLOAT_NEAR(out.iq_requested, -0.5f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(out.iq_effective, -0.5f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);
    out = FOC_SpeedPi_StepAsymWithFf(&pi, 0, -2, 0.001f, 0, 0.3f, -0.4f, true);
    ASSERT_TRUE(out.valid && out.saturated);
    ASSERT_FLOAT_NEAR(out.iq_effective, 0.3f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);
}

static void test_pi_ff_zero_matches_legacy(void)
{
    FocSpeedPi_t ref = {.kp = 0.3f, .ki = 2.0f, .integral = 0.25f};
    FocSpeedPi_t pi = ref;
    const float commands[] = {1.0f, 8.0f, -1.0f, -8.0f, 0.0f};
    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); ++i)
    {
        const FocSpeedPiOut_t expected = FOC_SpeedPi_StepAsym(&ref, commands[i], 0.5f, 0.001f, -0.8f, 1.2f);
        const FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, commands[i], 0.5f, 0.001f,
                                                               -0.8f, 1.2f, 0.0f, false);
        ASSERT_TRUE(out.valid && expected.valid && out.saturated == expected.saturated);
        ASSERT_FLOAT_NEAR(out.iq_requested, expected.iq_requested, IQ_TOL_A);
        ASSERT_FLOAT_NEAR(out.iq_effective, expected.iq_effective, IQ_TOL_A);
        ASSERT_FLOAT_NEAR(pi.integral, ref.integral, IQ_TOL_A);
    }
}

static void test_pi_ff_both_signs_freeze_on_total(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float dir = (float)sign;
        FocSpeedPi_t pi = {.kp = 0.25f, .ki = 4.0f, .integral = 0.25f * dir};
        const FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, dir, 0, 0.0625f,
                                                               -1, 1, 0.5f * dir, false);
        ASSERT_TRUE(out.valid && out.saturated);
        ASSERT_FLOAT_NEAR(out.iq_requested, 1.25f * dir, IQ_TOL_A);
        ASSERT_FLOAT_NEAR(out.iq_effective, dir, IQ_TOL_A);
        ASSERT_FLOAT_NEAR(pi.integral, 0.25f * dir, IQ_TOL_A);
    }
}

static void test_pi_ff_unwind_while_still_saturated(void)
{
    FocSpeedPi_t pi = {.kp = 0.0f, .ki = 1.0f, .integral = 1.0f};
    const FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, -1, 0, 0.125f, -1, 1, 0.5f, false);
    ASSERT_TRUE(out.valid && out.saturated);
    ASSERT_FLOAT_NEAR(out.iq_requested, 1.375f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(out.iq_effective, 1.0f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(pi.integral, 0.875f, IQ_TOL_A);
}

static void test_pi_ff_offsets_saturation_and_bounds_integral(void)
{
    FocSpeedPi_t pi = {.kp = 0.0f, .ki = 1.0f, .integral = 0.875f};
    const FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, 1, 0, 0.25f, -1, 1, -0.25f, false);
    ASSERT_TRUE(out.valid && !out.saturated);
    ASSERT_FLOAT_NEAR(out.iq_requested, 0.875f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(out.iq_effective, 0.875f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(pi.integral, 1.0f, IQ_TOL_A);
}

static void test_pi_ff_one_sided_projection_and_release(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float dir = (float)sign;
        FocSpeedPi_t pi = {.kp = 0.25f, .ki = 1.0f, .integral = 0.75f * dir};
        const float lo = (sign < 0) ? 0.0f : -1.0f;
        const float hi = (sign < 0) ? 1.0f : 0.0f;
        FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, dir, 0, 0.125f, lo, hi, 0.125f * dir, false);
        ASSERT_TRUE(out.valid && out.saturated);
        ASSERT_FLOAT_NEAR(out.iq_requested, 0.5f * dir, IQ_TOL_A);
        ASSERT_FLOAT_NEAR(out.iq_effective, 0.0f, 0.0f);
        ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);
        out = FOC_SpeedPi_StepAsymWithFf(&pi, 0, 0, 0.001f, -1, 1, 0, false);
        ASSERT_TRUE(out.valid && !out.saturated);
        ASSERT_FLOAT_NEAR(out.iq_effective, 0.0f, 0.0f);
    }
}

static void test_pi_ff_exact_limit_and_zero_dt(void)
{
    FocSpeedPi_t pi = {.kp = 0.25f, .ki = 1.0f, .integral = 0.25f};
    FocSpeedPiOut_t out = FOC_SpeedPi_StepAsymWithFf(&pi, 1, 0, 0.25f, -1, 1, 0.25f, false);
    ASSERT_TRUE(out.valid && !out.saturated);
    ASSERT_FLOAT_NEAR(out.iq_effective, 1.0f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(pi.integral, 0.5f, IQ_TOL_A);
    out = FOC_SpeedPi_StepAsymWithFf(&pi, 0, 1, 0, -1, 1, -0.5f, false);
    ASSERT_TRUE(out.valid && !out.saturated);
    ASSERT_FLOAT_NEAR(out.iq_effective, -0.25f, IQ_TOL_A);
    ASSERT_FLOAT_NEAR(pi.integral, 0.5f, IQ_TOL_A);
}

int main(void)
{
    RUN_TEST(test_lookup_input_guards);
    RUN_TEST(test_lookup_all_centers_and_scale);
    RUN_TEST(test_lookup_signed_and_sub_quantum);
    RUN_TEST(test_lookup_wrap_and_negative_turns);
    RUN_TEST(test_lookup_order48_phase);
    RUN_TEST(test_zero_binding_and_recalibration);
    RUN_TEST(test_friction_reference_ramp);
    RUN_TEST(test_friction_limit_both_directions);
    RUN_TEST(test_feedforward_invalid_inputs);
    RUN_TEST(test_feedforward_rechecks_zero_and_limits_sum);
    RUN_TEST(test_pi_ff_invalid_input_preserves_state);
    RUN_TEST(test_pi_ff_zero_fence);
    RUN_TEST(test_pi_ff_quick_stop_brakes_without_bias);
    RUN_TEST(test_pi_ff_zero_matches_legacy);
    RUN_TEST(test_pi_ff_both_signs_freeze_on_total);
    RUN_TEST(test_pi_ff_unwind_while_still_saturated);
    RUN_TEST(test_pi_ff_offsets_saturation_and_bounds_integral);
    RUN_TEST(test_pi_ff_one_sided_projection_and_release);
    RUN_TEST(test_pi_ff_exact_limit_and_zero_dt);
    TEST_SUMMARY();
}
