#include "test_mini.h"
#include "foc_transform.h"
#include "foc_svpwm.h"
#include "foc_pi.h"
#include "foc_encoder.h"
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

static void test_clarke_known_points(void)
{
    /* 0 deg: ia = 1, ib = -0.5, ic = -0.5 -> alpha = 1, beta = 0 */
    FocAlphaBeta_t ab0 = FOC_Clarke(1.0f, -0.5f);
    ASSERT_FLOAT_NEAR(ab0.alpha, 1.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(ab0.beta, 0.0f, 1e-5f);

    /* 90 deg: ia = 0, ib = +sqrt(3)/2, ic = -sqrt(3)/2 -> alpha = 0, beta = 1 */
    FocAlphaBeta_t ab90 = FOC_Clarke(0.0f, TEST_SQRT3_DIV2);
    ASSERT_FLOAT_NEAR(ab90.alpha, 0.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(ab90.beta, 1.0f, 1e-5f);

    /* 120 deg: ia = -0.5, ib = 1.0, ic = -0.5 -> alpha = -0.5, beta = +sqrt(3)/2 */
    FocAlphaBeta_t ab120 = FOC_Clarke(-0.5f, 1.0f);
    ASSERT_FLOAT_NEAR(ab120.alpha, -0.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(ab120.beta, TEST_SQRT3_DIV2, 1e-5f);
}

static void test_park_cardinal_angles(void)
{
    const FocAlphaBeta_t ab = {3.0f, 4.0f};

    /* theta = 0: d = 3, q = 4 */
    FocDQ_t dq0 = FOC_Park(ab, FOC_SinCos(0.0f));
    ASSERT_FLOAT_NEAR(dq0.d, 3.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(dq0.q, 4.0f, 1e-5f);

    /* theta = pi/2: d = 4, q = -3 */
    FocDQ_t dq90 = FOC_Park(ab, FOC_SinCos(0.5f * TEST_PI));
    ASSERT_FLOAT_NEAR(dq90.d, 4.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(dq90.q, -3.0f, 1e-5f);

    /* theta = pi: d = -3, q = -4 */
    FocDQ_t dq180 = FOC_Park(ab, FOC_SinCos(TEST_PI));
    ASSERT_FLOAT_NEAR(dq180.d, -3.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(dq180.q, -4.0f, 1e-5f);

    /* theta = 3*pi/2: d = -4, q = 3 */
    FocDQ_t dq270 = FOC_Park(ab, FOC_SinCos(1.5f * TEST_PI));
    ASSERT_FLOAT_NEAR(dq270.d, -4.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(dq270.q, 3.0f, 1e-5f);
}

static void test_balanced_three_phase_to_dc(void)
{
    const float phase_120 = TEST_TWO_PI / 3.0f;

    for (int deg = 0; deg < 360; deg += 5)
    {
        const float theta = ((float)deg) * (TEST_PI / 180.0f);
        const FocSinCos_t sc = FOC_SinCos(theta);

        /* 纯 d 轴旋转电流（幅值 1 A）：应变换为恒定直流 id = 1, iq = 0 */
        const float ia_d = cosf(theta);
        const float ib_d = cosf(theta - phase_120);
        const FocDQ_t dq_d = FOC_Park(FOC_Clarke(ia_d, ib_d), sc);
        ASSERT_FLOAT_NEAR(dq_d.d, 1.0f, 1e-4f);
        ASSERT_FLOAT_NEAR(dq_d.q, 0.0f, 1e-4f);

        /* 纯 q 轴旋转电流（幅值 1 A）：应变换为恒定直流 id = 0, iq = 1 */
        const float ia_q = -sinf(theta);
        const float ib_q = -sinf(theta - phase_120);
        const FocDQ_t dq_q = FOC_Park(FOC_Clarke(ia_q, ib_q), sc);
        ASSERT_FLOAT_NEAR(dq_q.d, 0.0f, 1e-4f);
        ASSERT_FLOAT_NEAR(dq_q.q, 1.0f, 1e-4f);
    }
}

static void test_park_invpark_roundtrip(void)
{
    const FocAlphaBeta_t src = {2.3f, -4.7f};

    for (int deg = 0; deg < 360; deg += 7)
    {
        const float theta = ((float)deg) * (TEST_PI / 180.0f);
        const FocSinCos_t sc = FOC_SinCos(theta);

        const FocDQ_t dq = FOC_Park(src, sc);
        const FocAlphaBeta_t back = FOC_InvPark(dq, sc);
        ASSERT_FLOAT_NEAR(back.alpha, src.alpha, 1e-5f);
        ASSERT_FLOAT_NEAR(back.beta, src.beta, 1e-5f);
    }
}

static void test_svpwm_zero_vector(void)
{
    const FocAlphaBeta_t zero = {0.0f, 0.0f};
    const FocDuty_t d = FOC_Svpwm(zero, 24.0f);

    ASSERT_FLOAT_NEAR(d.du, 0.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(d.dv, 0.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(d.dw, 0.5f, 1e-5f);
}

static void test_svpwm_full_circle_and_line_voltage(void)
{
    const float vbus = 24.0f;
    const float v_max_lin = vbus * TEST_INV_SQRT3;
    float min_du = 1.0f;
    float max_du = 0.0f;

    for (int deg = 0; deg < 360; deg++)
    {
        const float theta = ((float)deg) * (TEST_PI / 180.0f);
        const FocAlphaBeta_t v_ab = {
            v_max_lin * cosf(theta),
            v_max_lin * sinf(theta)
        };
        const FocDuty_t d = FOC_Svpwm(v_ab, vbus);

        ASSERT_TRUE((d.du >= 0.0f) && (d.du <= 1.0f));
        ASSERT_TRUE((d.dv >= 0.0f) && (d.dv <= 1.0f));
        ASSERT_TRUE((d.dw >= 0.0f) && (d.dw <= 1.0f));

        /* 中点对称性：七段式马鞍波每一点均满足 max(d) + min(d) == 1.0 */
        float d_max = d.du;
        if (d.dv > d_max) { d_max = d.dv; }
        if (d.dw > d_max) { d_max = d.dw; }
        float d_min = d.du;
        if (d.dv < d_min) { d_min = d.dv; }
        if (d.dw < d_min) { d_min = d.dw; }
        ASSERT_FLOAT_NEAR(d_max + d_min, 1.0f, 1e-4f);

        /* 线电压还原验证：零序注入不改变任何一对相间电压 */
        const float va = v_ab.alpha;
        const float vb = -0.5f * v_ab.alpha + TEST_SQRT3_DIV2 * v_ab.beta;
        const float vc = -0.5f * v_ab.alpha - TEST_SQRT3_DIV2 * v_ab.beta;
        ASSERT_FLOAT_NEAR((d.du - d.dv) * vbus, va - vb, 1e-3f);
        ASSERT_FLOAT_NEAR((d.dv - d.dw) * vbus, vb - vc, 1e-3f);
        ASSERT_FLOAT_NEAR((d.dw - d.du) * vbus, vc - va, 1e-3f);

        if (d.du < min_du) { min_du = d.du; }
        if (d.du > max_du) { max_du = d.du; }
    }

    /* 满线性圆幅值时占空比应完整扫满 [0, 1] 区间 */
    ASSERT_TRUE(min_du <= 0.002f);
    ASSERT_TRUE(max_du >= 0.998f);
}

static void test_svpwm_overmodulation_clamping(void)
{
    const float vbus = 24.0f;
    const float v_max_lin = vbus * TEST_INV_SQRT3;

    /* 经典超调点：alpha = 12 V, beta = 16 V（幅值 20 V > 13.856 V） */
    const FocAlphaBeta_t over = {12.0f, 16.0f};
    const float scale = v_max_lin / 20.0f;
    const FocAlphaBeta_t expected_scaled = {12.0f * scale, 16.0f * scale};
    const FocDuty_t d_over = FOC_Svpwm(over, vbus);
    const FocDuty_t d_ref = FOC_Svpwm(expected_scaled, vbus);

    ASSERT_FLOAT_NEAR(d_over.du, d_ref.du, 1e-4f);
    ASSERT_FLOAT_NEAR(d_over.dv, d_ref.dv, 1e-4f);
    ASSERT_FLOAT_NEAR(d_over.dw, d_ref.dw, 1e-4f);

    for (int deg = 0; deg < 360; deg += 30)
    {
        const float theta = ((float)deg) * (TEST_PI / 180.0f);
        const FocAlphaBeta_t v_over = {
            2.0f * v_max_lin * cosf(theta),
            2.0f * v_max_lin * sinf(theta)
        };
        const FocAlphaBeta_t v_lin = {
            v_max_lin * cosf(theta),
            v_max_lin * sinf(theta)
        };
        const FocDuty_t d1 = FOC_Svpwm(v_over, vbus);
        const FocDuty_t d2 = FOC_Svpwm(v_lin, vbus);

        ASSERT_TRUE((d1.du >= 0.0f) && (d1.du <= 1.0f));
        ASSERT_TRUE((d1.dv >= 0.0f) && (d1.dv <= 1.0f));
        ASSERT_TRUE((d1.dw >= 0.0f) && (d1.dw <= 1.0f));
        ASSERT_FLOAT_NEAR(d1.du, d2.du, 1e-4f);
        ASSERT_FLOAT_NEAR(d1.dv, d2.dv, 1e-4f);
        ASSERT_FLOAT_NEAR(d1.dw, d2.dw, 1e-4f);
    }
}

static void test_svpwm_invalid_inputs(void)
{
    const FocAlphaBeta_t normal = {3.0f, 4.0f};
    const FocAlphaBeta_t bad_alpha = {NAN, 1.0f};
    const FocAlphaBeta_t bad_beta = {1.0f, -INFINITY};

    const FocDuty_t cases[7] = {
        FOC_Svpwm(normal, 0.0f),
        FOC_Svpwm(normal, -24.0f),
        FOC_Svpwm(normal, 0.5f),
        FOC_Svpwm(normal, NAN),
        FOC_Svpwm(normal, INFINITY),
        FOC_Svpwm(bad_alpha, 24.0f),
        FOC_Svpwm(bad_beta, 24.0f)
    };

    for (int i = 0; i < 7; i++)
    {
        ASSERT_FLOAT_NEAR(cases[i].du, 0.5f, 1e-5f);
        ASSERT_FLOAT_NEAR(cases[i].dv, 0.5f, 1e-5f);
        ASSERT_FLOAT_NEAR(cases[i].dw, 0.5f, 1e-5f);
    }
}

static void test_openloop_angle_wrap_and_reverse(void)
{
    ServoOpenLoop_t ctx;
    Servo_OpenLoop_Init(&ctx, 0.4f, 2.0f, 1.0f);
    ctx.theta_e = TEST_TWO_PI - 0.25f;

    Servo_OpenLoop_Step(&ctx, 0.25f, 24.0f);
    ASSERT_TRUE((ctx.theta_e >= 0.0f) && (ctx.theta_e < TEST_TWO_PI));
    ASSERT_FLOAT_NEAR(ctx.theta_e, 0.25f, 1e-5f);

    Servo_OpenLoop_SetTarget(&ctx, 0.4f, -2.0f);
    const FocDuty_t d = Servo_OpenLoop_Step(&ctx, 0.25f, 24.0f);
    ASSERT_TRUE((ctx.theta_e >= 0.0f) && (ctx.theta_e < TEST_TWO_PI));
    ASSERT_FLOAT_NEAR(ctx.theta_e, TEST_TWO_PI - 0.25f, 1e-5f);
    ASSERT_TRUE((d.dv > 0.5f) && (d.dw < 0.5f));

    ctx.theta_e = 0.0f;
    Servo_OpenLoop_Step(&ctx, 1e-8f, 24.0f);
    ASSERT_FLOAT_NEAR(ctx.theta_e, 0.0f, 0.0f);
}

static void test_openloop_voltage_clamp_and_zero_vq(void)
{
    ServoOpenLoop_t ctx;
    Servo_OpenLoop_Init(&ctx, 5.0f, 2.0f, 1.0f);
    ASSERT_FLOAT_NEAR(ctx.vq_v, 1.0f, 0.0f);
    ctx.vq_v = 5.0f;
    const FocDuty_t d = Servo_OpenLoop_Step(&ctx, 0.25f, 24.0f);
    const FocDQ_t v_dq = {0.0f, 1.0f};
    const FocDuty_t expected = FOC_Svpwm(FOC_InvPark(v_dq, FOC_SinCos(0.5f)), 24.0f);
    ASSERT_FLOAT_NEAR(d.du, expected.du, 1e-5f);
    ASSERT_FLOAT_NEAR(d.dv, expected.dv, 1e-5f);
    ASSERT_FLOAT_NEAR(d.dw, expected.dw, 1e-5f);

    const float commands[] = {0.0f, -1.0f};
    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++)
    {
        Servo_OpenLoop_SetTarget(&ctx, commands[i], 2.0f);
        ASSERT_FLOAT_NEAR(ctx.vq_v, 0.0f, 0.0f);
        const FocDuty_t zero = Servo_OpenLoop_Step(&ctx, 0.25f, 24.0f);
        ASSERT_TRUE((zero.du == 0.5f) && (zero.dv == 0.5f) && (zero.dw == 0.5f));
    }
}

static void test_openloop_invalid_inputs(void)
{
    Servo_OpenLoop_Init(NULL, 0.4f, 2.0f, 1.0f);
    Servo_OpenLoop_SetTarget(NULL, 0.4f, 2.0f);

    ServoOpenLoop_t ctx;
    Servo_OpenLoop_Init(&ctx, 0.4f, 2.0f, 1.0f);
    ctx.theta_e = 0.25f;
    const FocDuty_t cases[] = {
        Servo_OpenLoop_Step(NULL, 0.25f, 24.0f),
        Servo_OpenLoop_Step(&ctx, NAN, 24.0f),
        Servo_OpenLoop_Step(&ctx, INFINITY, 24.0f),
        Servo_OpenLoop_Step(&ctx, -0.25f, 24.0f),
        Servo_OpenLoop_Step(&ctx, 0.25f, NAN),
        Servo_OpenLoop_Step(&ctx, 0.25f, INFINITY)
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        const FocDuty_t d = cases[i];
        ASSERT_TRUE((d.du == 0.5f) && (d.dv == 0.5f) && (d.dw == 0.5f));
    }
    ASSERT_FLOAT_NEAR(ctx.theta_e, 0.25f, 0.0f);

    const float invalid[] = {NAN, INFINITY};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++)
    {
        Servo_OpenLoop_SetTarget(&ctx, 0.4f, invalid[i]);
        ASSERT_FLOAT_NEAR(ctx.omega_e_rad_s, 0.0f, 0.0f);
        const FocDuty_t fixed = Servo_OpenLoop_Step(&ctx, 0.25f, 24.0f);
        ASSERT_FLOAT_NEAR(ctx.theta_e, 0.25f, 0.0f);
        ASSERT_TRUE((fixed.dv > 0.5f) && (fixed.dw < 0.5f));

        Servo_OpenLoop_SetTarget(&ctx, invalid[i], invalid[i]);
        ASSERT_FLOAT_NEAR(ctx.vq_v, 0.0f, 0.0f);
        const FocDuty_t command_zero = Servo_OpenLoop_Step(&ctx, 0.25f, 24.0f);
        ASSERT_TRUE((command_zero.du == 0.5f) && (command_zero.dv == 0.5f) &&
                    (command_zero.dw == 0.5f));

        ctx.theta_e = invalid[i];
        ctx.omega_e_rad_s = invalid[i];
        ctx.vq_v = invalid[i];
        const FocDuty_t state_zero = Servo_OpenLoop_Step(&ctx, 0.25f, 24.0f);
        ASSERT_TRUE((state_zero.du == 0.5f) && (state_zero.dv == 0.5f) && (state_zero.dw == 0.5f));
        ASSERT_FLOAT_NEAR(ctx.theta_e, 0.0f, 0.0f);
        ctx.theta_e = 0.25f;
    }
}

static void test_pi_linear_integral_and_axis_independence(void)
{
    FocPi_t pi_d;
    FocPi_t pi_q;
    FOC_Pi_Init(&pi_d, 0.25f, 100.0f);
    FOC_Pi_Init(&pi_q, 0.50f, 200.0f);

    const float dt_s = 50e-6f;
    const FocDQ_t i_ref = {1.0f, -2.0f};
    const FocDQ_t i_meas = {0.0f, 0.0f};
    FocPiDqOut_t out = {{0.0f, 0.0f}, {0.0f, 0.0f}, false, false};

    /* 连续 10 拍：d 轴每拍 +0.005 V -> 0.05 V；q 轴每拍 -0.02 V -> -0.20 V */
    for (int k = 0; k < 10; k++)
    {
        out = FOC_Pi_StepDQ(&pi_d, &pi_q, i_ref, i_meas, dt_s, 10.0f);
        ASSERT_TRUE(out.valid);
        ASSERT_TRUE(!out.saturated);
    }

    ASSERT_FLOAT_NEAR(pi_d.integral, 0.05f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.20f, 1e-6f);
    ASSERT_FLOAT_NEAR(out.v_effective.d, 0.30f, 1e-5f);
    ASSERT_FLOAT_NEAR(out.v_effective.q, -1.20f, 1e-5f);
    ASSERT_FLOAT_NEAR(out.v_requested.d, out.v_effective.d, 1e-6f);
    ASSERT_FLOAT_NEAR(out.v_requested.q, out.v_effective.q, 1e-6f);

    /* Reset 只清指定轴积分，不影响另一轴 */
    FOC_Pi_Reset(&pi_d);
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.20f, 1e-6f);
}

static void test_pi_voltage_circle_scaling_and_huge_vector(void)
{
    FocPi_t pi_d;
    FocPi_t pi_q;
    FOC_Pi_Init(&pi_d, 1.0f, 0.0f);
    FOC_Pi_Init(&pi_q, 1.0f, 0.0f);

    /* 经典 3-4-5 电压圆缩放至半径 2.5 V -> (1.5, 2.0) V */
    const FocDQ_t ref34 = {3.0f, 4.0f};
    const FocDQ_t zero = {0.0f, 0.0f};
    const FocPiDqOut_t out = FOC_Pi_StepDQ(&pi_d, &pi_q, ref34, zero, 50e-6f, 2.5f);

    ASSERT_TRUE(out.valid);
    ASSERT_TRUE(out.saturated);
    ASSERT_FLOAT_NEAR(out.v_requested.d, 3.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(out.v_requested.q, 4.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(out.v_effective.d, 1.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(out.v_effective.q, 2.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(hypotf(out.v_effective.d, out.v_effective.q), 2.5f, 1e-5f);

    /* 极大有限矢量 (2.1e38, 2.8e38)：单轴有限但合成模长 3.5e38 > FLT_MAX，验证归一化不溢出 */
    FOC_Pi_Init(&pi_d, 0.7e38f, 0.0f);
    FOC_Pi_Init(&pi_q, 0.7e38f, 0.0f);
    const FocPiDqOut_t huge = FOC_Pi_StepDQ(&pi_d, &pi_q, ref34, zero, 50e-6f, 2.5f);

    ASSERT_TRUE(huge.valid);
    ASSERT_TRUE(huge.saturated);
    ASSERT_FLOAT_NEAR(huge.v_effective.d, 1.5f, 1e-4f);
    ASSERT_FLOAT_NEAR(huge.v_effective.q, 2.0f, 1e-4f);
}

static void test_pi_anti_windup_freeze_and_unwind(void)
{
    FocPi_t pi_d;
    FocPi_t pi_q;
    FOC_Pi_Init(&pi_d, 0.5f, 400.0f);
    FOC_Pi_Init(&pi_q, 0.5f, 400.0f);

    const float dt_s = 50e-6f;
    const float v_lim = 1.0f;

    /* 1. 正方向顶死 5 拍：积分应死死冻在 0.80 V 不继续累加 */
    pi_d.integral = 0.80f;
    for (int k = 0; k < 5; k++)
    {
        const FocDQ_t ref = {2.0f, 0.0f};
        const FocDQ_t meas = {0.0f, 0.0f};
        const FocPiDqOut_t sat = FOC_Pi_StepDQ(&pi_d, &pi_q, ref, meas, dt_s, v_lim);
        ASSERT_TRUE(sat.valid);
        ASSERT_TRUE(sat.saturated);
        ASSERT_FLOAT_NEAR(sat.v_effective.d, 1.0f, 1e-5f);
        ASSERT_FLOAT_NEAR(pi_d.integral, 0.80f, 1e-6f);
    }

    /* 2. 仍处于正饱和（例如母线跌压后 integ=1.30 > v_lim=1.0），一旦误差转负须在首拍立刻退饱和 */
    pi_d.integral = 1.30f;
    const FocDQ_t rev_ref = {-0.2f, 0.0f};
    const FocDQ_t zero = {0.0f, 0.0f};
    const FocPiDqOut_t unwind = FOC_Pi_StepDQ(&pi_d, &pi_q, rev_ref, zero, dt_s, v_lim);
    ASSERT_TRUE(unwind.valid);
    ASSERT_TRUE(unwind.saturated);
    ASSERT_FLOAT_NEAR(unwind.v_effective.d, 1.0f, 1e-5f);
    /* delta_id = 400 * (-0.2) * 50e-6 = -0.004 V -> 1.296 V */
    ASSERT_FLOAT_NEAR(pi_d.integral, 1.296f, 1e-6f);

    /* 3. 退出饱和后，输出应与更新后的 integ + p 一致 */
    const FocPiDqOut_t linear = FOC_Pi_StepDQ(&pi_d, &pi_q, rev_ref, zero, dt_s, 2.0f);
    ASSERT_TRUE(linear.valid);
    ASSERT_TRUE(!linear.saturated);
    ASSERT_FLOAT_NEAR(pi_d.integral, 1.292f, 1e-6f);
    ASSERT_FLOAT_NEAR(linear.v_effective.d, -0.10f + 1.292f, 1e-5f);

    /* 4. d 轴负方向顶死 5 拍：积分应冻在 -0.80 V */
    FOC_Pi_Reset(&pi_q);
    pi_d.integral = -0.80f;
    for (int k = 0; k < 5; k++)
    {
        const FocDQ_t neg_ref = {-2.0f, 0.0f};
        const FocPiDqOut_t neg_sat = FOC_Pi_StepDQ(&pi_d, &pi_q, neg_ref, zero, dt_s, v_lim);
        ASSERT_TRUE(neg_sat.valid);
        ASSERT_TRUE(neg_sat.saturated);
        ASSERT_FLOAT_NEAR(neg_sat.v_effective.d, -1.0f, 1e-5f);
        ASSERT_FLOAT_NEAR(pi_d.integral, -0.80f, 1e-6f);
    }

    /* 5. d 轴负饱和后，误差转正须在首拍立刻回退 */
    pi_d.integral = -1.30f;
    const FocDQ_t pos_rev_ref = {0.2f, 0.0f};
    const FocPiDqOut_t neg_unwind = FOC_Pi_StepDQ(&pi_d, &pi_q, pos_rev_ref, zero, dt_s, v_lim);
    ASSERT_TRUE(neg_unwind.valid);
    ASSERT_TRUE(neg_unwind.saturated);
    ASSERT_FLOAT_NEAR(neg_unwind.v_effective.d, -1.0f, 1e-5f);
    ASSERT_FLOAT_NEAR(pi_d.integral, -1.296f, 1e-6f);

    /* 6. q 轴正饱和冻结 5 拍 */
    FOC_Pi_Reset(&pi_d);
    pi_q.integral = 0.80f;
    for (int k = 0; k < 5; k++)
    {
        const FocDQ_t q_ref = {0.0f, 2.0f};
        const FocPiDqOut_t q_sat = FOC_Pi_StepDQ(&pi_d, &pi_q, q_ref, zero, dt_s, v_lim);
        ASSERT_TRUE(q_sat.valid);
        ASSERT_TRUE(q_sat.saturated);
        ASSERT_FLOAT_NEAR(q_sat.v_effective.q, 1.0f, 1e-5f);
        ASSERT_FLOAT_NEAR(pi_q.integral, 0.80f, 1e-6f);
    }

    /* 7. 双轴同时饱和：d 轴继续同向推进（冻结），q 轴反向拉回（首拍退饱和） */
    pi_d.integral = 0.80f;
    pi_q.integral = 1.30f;
    const FocDQ_t mixed_ref = {2.0f, -0.2f};
    const FocPiDqOut_t mixed = FOC_Pi_StepDQ(&pi_d, &pi_q, mixed_ref, zero, dt_s, v_lim);
    ASSERT_TRUE(mixed.valid);
    ASSERT_TRUE(mixed.saturated);
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.80f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi_q.integral, 1.296f, 1e-6f);
}

static void assert_pi_invalid_zero_out(FocPiDqOut_t r)
{
    ASSERT_TRUE(!r.valid);
    ASSERT_TRUE(!r.saturated);
    ASSERT_FLOAT_NEAR(r.v_requested.d, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.v_requested.q, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.v_effective.d, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.v_effective.q, 0.0f, 0.0f);
}

static void test_pi_invalid_inputs_preserve_state(void)
{
    FOC_Pi_Init(NULL, 1.0f, 1.0f);
    FOC_Pi_Reset(NULL);

    FocPi_t pi_d;
    FocPi_t pi_q;
    FOC_Pi_Init(&pi_d, 0.5f, 100.0f);
    FOC_Pi_Init(&pi_q, 0.5f, 100.0f);
    pi_d.integral = 0.42f;
    pi_q.integral = -0.37f;

    const FocDQ_t ok_ref = {1.0f, 1.0f};
    const FocDQ_t ok_meas = {0.0f, 0.0f};
    const FocDQ_t nan_q = {1.0f, NAN};
    const FocDQ_t inf_d = {INFINITY, 0.0f};

    /* 1. 非法参数：每次调用后立即校验全零输出且两轴积分完全未变 */
    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(NULL, &pi_q, ok_ref, ok_meas, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, NULL, ok_ref, ok_meas, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, nan_q, ok_meas, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, inf_d, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, -1e-5f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, NAN, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, 50e-6f, 0.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, 50e-6f, -1.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, 50e-6f, INFINITY));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);

    /* 2. 有限输入在运算中溢出（q 轴比例项 2 * FLT_MAX -> Inf）：返回全零并保留两轴积分 */
    pi_q.kp = FLT_MAX;
    const FocDQ_t ovf_ref = {1.0f, 2.0f};
    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ovf_ref, ok_meas, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);
    pi_q.kp = 0.5f;

    /* 3. PI 内部参数/状态为 NaN/Inf：返回全零并保护另一轴状态 */
    pi_d.kp = NAN;
    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);
    pi_d.kp = 0.5f;

    pi_q.ki = INFINITY;
    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);
    pi_q.ki = 100.0f;

    pi_q.integral = NAN;
    assert_pi_invalid_zero_out(FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, 50e-6f, 2.0f));
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    pi_q.integral = -0.37f;

    /* 4. dt_s == 0.0f 为合法边界：比例项照常工作，积分不变化 */
    const FocPiDqOut_t dt0 = FOC_Pi_StepDQ(&pi_d, &pi_q, ok_ref, ok_meas, 0.0f, 5.0f);
    ASSERT_TRUE(dt0.valid);
    ASSERT_TRUE(!dt0.saturated);
    ASSERT_FLOAT_NEAR(pi_d.integral, 0.42f, 0.0f);
    ASSERT_FLOAT_NEAR(pi_q.integral, -0.37f, 0.0f);
    ASSERT_FLOAT_NEAR(dt0.v_effective.d, 0.5f + 0.42f, 1e-5f);
    ASSERT_FLOAT_NEAR(dt0.v_effective.q, 0.5f - 0.37f, 1e-5f);
}

static void test_svpwm_max_voltage_and_pi_chain(void)
{
    const float vbus = 24.0f;
    const float d_max = 0.90f;
    const float v_mod_max = FOC_Svpwm_MaxVoltage(vbus, d_max);

    /* 24 / sqrt(3) * (2 * 0.9 - 1) = 11.085125 V */
    ASSERT_FLOAT_NEAR(v_mod_max, vbus * TEST_INV_SQRT3 * 0.8f, 1e-4f);
    ASSERT_FLOAT_NEAR(FOC_Svpwm_MaxVoltage(vbus, 1.0f), vbus * TEST_INV_SQRT3, 1e-4f);

    /* 非法边界一律返回 0.0f */
    ASSERT_FLOAT_NEAR(FOC_Svpwm_MaxVoltage(0.5f, 0.90f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Svpwm_MaxVoltage(vbus, 0.50f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Svpwm_MaxVoltage(vbus, 1.01f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Svpwm_MaxVoltage(NAN, 0.90f), 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Svpwm_MaxVoltage(vbus, INFINITY), 0.0f, 0.0f);

    /* 串联验证：FOC_Pi_StepDQ（过饱和）-> FOC_InvPark -> FOC_Svpwm
       360° 内所有占空比严格落在 [0.10, 0.90]，且线电压 (du - dv) * vbus 与 v_ab 精确一致 */
    FocPi_t pi_d;
    FocPi_t pi_q;
    FOC_Pi_Init(&pi_d, 10.0f, 0.0f);
    FOC_Pi_Init(&pi_q, 10.0f, 0.0f);

    float min_duty = 1.0f;
    float max_duty = 0.0f;
    for (int deg = 0; deg < 360; deg += 3)
    {
        const float theta = ((float)deg) * (TEST_PI / 180.0f);
        const FocDQ_t ref = {3.0f, 4.0f}; /* v_req = (30, 40) V，必然顶到 v_mod_max */
        const FocDQ_t zero = {0.0f, 0.0f};

        const FocPiDqOut_t pi_out = FOC_Pi_StepDQ(&pi_d, &pi_q, ref, zero, 50e-6f, v_mod_max);
        ASSERT_TRUE(pi_out.valid);
        ASSERT_TRUE(pi_out.saturated);
        ASSERT_FLOAT_NEAR(hypotf(pi_out.v_effective.d, pi_out.v_effective.q), v_mod_max, 1e-4f);

        const FocAlphaBeta_t v_ab = FOC_InvPark(pi_out.v_effective, FOC_SinCos(theta));
        const FocDuty_t duty = FOC_Svpwm(v_ab, vbus);

        ASSERT_TRUE((duty.du >= 0.10f - 1e-4f) && (duty.du <= 0.90f + 1e-4f));
        ASSERT_TRUE((duty.dv >= 0.10f - 1e-4f) && (duty.dv <= 0.90f + 1e-4f));
        ASSERT_TRUE((duty.dw >= 0.10f - 1e-4f) && (duty.dw <= 0.90f + 1e-4f));

        if (duty.du < min_duty) { min_duty = duty.du; }
        if (duty.du > max_duty) { max_duty = duty.du; }

        /* 线电压还原校验：va - vb = 1.5 * v_alpha - (sqrt(3)/2) * v_beta */
        const float v_uv_expected = 1.5f * v_ab.alpha - TEST_SQRT3_DIV2 * v_ab.beta;
        const float v_uv_actual = (duty.du - duty.dv) * vbus;
        ASSERT_FLOAT_NEAR(v_uv_actual, v_uv_expected, 1e-3f);
    }

    ASSERT_FLOAT_NEAR(min_duty, 0.10f, 1e-3f);
    ASSERT_FLOAT_NEAR(max_duty, 0.90f, 1e-3f);
}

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

static void assert_speed_pi_invalid_zero_out(FocSpeedPiOut_t r)
{
    ASSERT_TRUE(!r.valid);
    ASSERT_TRUE(!r.saturated);
    ASSERT_FLOAT_NEAR(r.iq_requested, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.iq_effective, 0.0f, 0.0f);
}

static void test_speed_pi_linear_and_reset(void)
{
    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, 0.05f, 2.0f);
    const float dt_s = 1e-3f;
    const float iq_lim = 3.0f;

    /* 第 1 拍：err = 10 rad/s -> P = 0.5 A, delta_i = 0.02 A, total = 0.52 A */
    const FocSpeedPiOut_t s1 = FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, dt_s, iq_lim);
    ASSERT_TRUE(s1.valid);
    ASSERT_TRUE(!s1.saturated);
    ASSERT_FLOAT_NEAR(s1.iq_requested, 0.52f, 1e-6f);
    ASSERT_FLOAT_NEAR(s1.iq_effective, 0.52f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.02f, 1e-6f);

    /* 第 2 拍：err = -5 rad/s -> P = -0.25 A, integral = 0.01 A, total = -0.24 A */
    const FocSpeedPiOut_t s2 = FOC_SpeedPi_Step(&pi, 5.0f, 10.0f, dt_s, iq_lim);
    ASSERT_TRUE(s2.valid);
    ASSERT_TRUE(!s2.saturated);
    ASSERT_FLOAT_NEAR(s2.iq_requested, -0.24f, 1e-6f);
    ASSERT_FLOAT_NEAR(s2.iq_effective, -0.24f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.01f, 1e-6f);

    /* Reset 清零积分且保留 kp/ki */
    FOC_SpeedPi_Reset(&pi);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(pi.kp, 0.05f, 0.0f);
    ASSERT_FLOAT_NEAR(pi.ki, 2.0f, 0.0f);
}

static void test_speed_pi_clamp_and_anti_windup(void)
{
    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, 0.1f, 10.0f);
    const float dt_s = 1e-3f;
    const float iq_lim = 2.0f;

    /* 1. 正向顶死 +2.0 A：同向正误差时积分严格冻结 */
    pi.integral = 1.90f;
    const FocSpeedPiOut_t pos_sat = FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, dt_s, iq_lim);
    ASSERT_TRUE(pos_sat.valid);
    ASSERT_TRUE(pos_sat.saturated);
    ASSERT_FLOAT_NEAR(pos_sat.iq_effective, iq_lim, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 1.90f, 1e-6f);

    /* 2. 仍处于正饱和边缘，但误差反转（err = -1 -> delta_i = -0.01），首拍立即退饱和 */
    pi.integral = 2.50f;
    const FocSpeedPiOut_t pos_unwind = FOC_SpeedPi_Step(&pi, 9.0f, 10.0f, dt_s, iq_lim);
    ASSERT_TRUE(pos_unwind.valid);
    ASSERT_TRUE(pos_unwind.saturated);
    ASSERT_FLOAT_NEAR(pos_unwind.iq_effective, iq_lim, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 2.49f, 1e-6f);

    /* 3. 负向顶死 -2.0 A：同向负误差冻结，反向正误差首拍退饱和 */
    pi.integral = -1.90f;
    const FocSpeedPiOut_t neg_sat = FOC_SpeedPi_Step(&pi, -10.0f, 0.0f, dt_s, iq_lim);
    ASSERT_TRUE(neg_sat.valid);
    ASSERT_TRUE(neg_sat.saturated);
    ASSERT_FLOAT_NEAR(neg_sat.iq_effective, -iq_lim, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, -1.90f, 1e-6f);

    pi.integral = -2.50f;
    const FocSpeedPiOut_t neg_unwind = FOC_SpeedPi_Step(&pi, 1.0f, 0.0f, dt_s, iq_lim);
    ASSERT_TRUE(neg_unwind.valid);
    ASSERT_TRUE(neg_unwind.saturated);
    ASSERT_FLOAT_NEAR(neg_unwind.iq_effective, -iq_lim, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, -2.49f, 1e-6f);
}

static void test_speed_pi_invalid_inputs_preserve_state(void)
{
    FOC_SpeedPi_Init(NULL, 0.1f, 1.0f);
    FOC_SpeedPi_Reset(NULL);

    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, 0.1f, 10.0f);
    pi.integral = 0.35f;

    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(NULL, 10.0f, 0.0f, 1e-3f, 2.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, NAN, 0.0f, 1e-3f, 2.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 10.0f, INFINITY, 1e-3f, 2.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, -1e-3f, 2.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, NAN, 2.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, 1e-3f, 0.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, 1e-3f, -1.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, 1e-3f, INFINITY));
    ASSERT_FLOAT_NEAR(pi.integral, 0.35f, 0.0f);

    /* 中间结果溢出保护 */
    pi.kp = FLT_MAX;
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 2.0f, 0.0f, 1e-3f, 2.0f));
    ASSERT_FLOAT_NEAR(pi.integral, 0.35f, 0.0f);
    pi.kp = 0.1f;

    /* 内部状态为 NaN 时拒绝计算 */
    pi.ki = NAN;
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, 1e-3f, 2.0f));
    ASSERT_FLOAT_NEAR(pi.integral, 0.35f, 0.0f);
    pi.ki = 10.0f;

    /* dt_s == 0.0f 为合法边界：比例正常，积分不变 */
    const FocSpeedPiOut_t dt0 = FOC_SpeedPi_Step(&pi, 10.0f, 0.0f, 0.0f, 2.0f);
    ASSERT_TRUE(dt0.valid);
    ASSERT_TRUE(!dt0.saturated);
    ASSERT_FLOAT_NEAR(dt0.iq_effective, 1.35f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.35f, 0.0f);
}

static void dump_svpwm_csv(const char *path)
{
    FILE *fp = fopen(path, "w");
    if (fp == NULL)
    {
        return;
    }

    const float vbus = 24.0f;
    const float v_max_lin = vbus * TEST_INV_SQRT3;
    fprintf(fp, "deg,du,dv,dw,v_uv,v_vw,v_wu\n");
    for (int deg = 0; deg <= 360; deg++)
    {
        const float theta = ((float)deg) * (TEST_PI / 180.0f);
        const FocAlphaBeta_t v_ab = {
            v_max_lin * cosf(theta),
            v_max_lin * sinf(theta)
        };
        const FocDuty_t d = FOC_Svpwm(v_ab, vbus);
        fprintf(fp, "%d,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f\n",
                deg,
                (double)d.du, (double)d.dv, (double)d.dw,
                (double)((d.du - d.dv) * vbus),
                (double)((d.dv - d.dw) * vbus),
                (double)((d.dw - d.du) * vbus));
    }
    fclose(fp);
}

static void test_svpwm_deadtime_comp_polarity_ramp_and_guards(void)
{
    const FocDuty_t base = {0.5f, 0.5f, 0.5f};

    /* 1. 满幅正电流（锁轴 theta_e=0: Ia=+1.0, Ib=-0.5, Ic=-0.5），V_leg=0.24 V @ 24 V => delta_d = 0.01 */
    const FocDuty_t d_pos = FOC_Svpwm_ApplyDeadtimeComp(base, 1.0f, -0.5f, -0.5f, 0.24f, 0.08f, 24.0f);
    ASSERT_FLOAT_NEAR(d_pos.du, 0.51f, 1e-6f);
    ASSERT_FLOAT_NEAR(d_pos.dv, 0.49f, 1e-6f);
    ASSERT_FLOAT_NEAR(d_pos.dw, 0.49f, 1e-6f);
    /* 验证幅值不变 Clarke 合成 d 轴补偿电压严格等于 (4/3) * V_leg = 0.32 V */
    const float dva = (d_pos.du - base.du) * 24.0f;
    const float dvb = (d_pos.dv - base.dv) * 24.0f;
    const float dvc = (d_pos.dw - base.dw) * 24.0f;
    const float dvd = (2.0f / 3.0f) * (dva - 0.5f * dvb - 0.5f * dvc);
    ASSERT_FLOAT_NEAR(dvd, 0.32f, 1e-5f);

    /* 2. 过零线性斜坡：半阈值电流 (+0.04 A / 0.08 A) => 半幅偏移 +0.005，零电流 => 0 偏移 */
    const FocDuty_t d_ramp = FOC_Svpwm_ApplyDeadtimeComp(base, 0.04f, 0.0f, -0.04f, 0.24f, 0.08f, 24.0f);
    ASSERT_FLOAT_NEAR(d_ramp.du, 0.505f, 1e-6f);
    ASSERT_FLOAT_NEAR(d_ramp.dv, 0.500f, 1e-6f);
    ASSERT_FLOAT_NEAR(d_ramp.dw, 0.495f, 1e-6f);

    /* 3. 异常参数保护：关闭(0)、负值、母线过低、NaN 电流、占空比越界钳位 */
    const FocDuty_t d_off = FOC_Svpwm_ApplyDeadtimeComp(base, 1.0f, -0.5f, -0.5f, 0.0f, 0.08f, 24.0f);
    ASSERT_FLOAT_NEAR(d_off.du, 0.5f, 1e-6f);
    const FocDuty_t d_lowv = FOC_Svpwm_ApplyDeadtimeComp(base, 1.0f, -0.5f, -0.5f, 0.24f, 0.08f, 0.5f);
    ASSERT_FLOAT_NEAR(d_lowv.du, 0.5f, 1e-6f);
    const FocDuty_t d_nan = FOC_Svpwm_ApplyDeadtimeComp(base, NAN, 1.0f, -1.0f, 0.24f, 0.08f, 24.0f);
    ASSERT_FLOAT_NEAR(d_nan.du, 0.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(d_nan.dv, 0.51f, 1e-6f);
    ASSERT_FLOAT_NEAR(d_nan.dw, 0.49f, 1e-6f);

    const FocDuty_t edge = {0.995f, 0.005f, 0.5f};
    const FocDuty_t d_clamp = FOC_Svpwm_ApplyDeadtimeComp(edge, 1.0f, -1.0f, 0.0f, 0.48f, 0.08f, 24.0f);
    ASSERT_FLOAT_NEAR(d_clamp.du, 1.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(d_clamp.dv, 0.0f, 1e-6f);
}

static void test_fra_pure_delay_and_invalid_guards(void)
{
    FocFra_t fra;
    const float freqs[2] = {500.0f, 1000.0f};

    /* 1. 非法参数拦截 */
    ASSERT_TRUE(!FOC_Fra_Start(NULL, 20000.0f, 0.6f, 0.35f, freqs, 2U, 0.01f, 0.02f));
    ASSERT_TRUE(!FOC_Fra_Start(&fra, 20000.0f, 0.6f, 0.0f, freqs, 2U, 0.01f, 0.02f));
    ASSERT_TRUE(!FOC_Fra_Start(&fra, 20000.0f, 0.6f, 0.35f, freqs, 0U, 0.01f, 0.02f));
    const float bad_f[1] = {10000.0f}; /* 超 0.45 * fs 奈奎斯特安全上限 */
    ASSERT_TRUE(!FOC_Fra_Start(&fra, 20000.0f, 0.6f, 0.35f, bad_f, 1U, 0.01f, 0.02f));
    /* 超大预热/测量时间导致拍数超单精度整数上限 (2^24) / uint32_t 溢出：必须被拦截 */
    ASSERT_TRUE(!FOC_Fra_Start(&fra, 20000.0f, 0.6f, 0.35f, freqs, 2U, 0.01f, 1000000.0f));
    ASSERT_TRUE(!FOC_Fra_Start(&fra, 20000.0f, 0.6f, 0.35f, freqs, 2U, 1000000.0f, 0.02f));

    /* 2. 精确 1 拍纯延迟对象 y[k] = 0.8 * r[k-1] + 0.12（带直流偏置）：验证直流自动抵消、幅值=0.8、相位=-9°/-18° */
    ASSERT_TRUE(FOC_Fra_Start(&fra, 20000.0f, 0.60f, 0.35f, freqs, 2U, 0.010f, 0.020f));
    ASSERT_TRUE(fra.state == FOC_FRA_RUNNING);

    float prev_ref = 0.60f;
    uint32_t guard = 0U;
    while ((fra.state == FOC_FRA_RUNNING) && (guard < 5000U))
    {
        float ref_now = 0.0f;
        float meas_now = (0.8f * prev_ref) + 0.12f;
        ASSERT_TRUE(FOC_Fra_Step(&fra, meas_now, &ref_now));
        prev_ref = ref_now;
        guard++;
    }
    ASSERT_TRUE(fra.state == FOC_FRA_DONE);

    const float expected_phase_deg[2] = {-9.0f, -18.0f};
    for (uint8_t i = 0U; i < 2U; i++)
    {
        const FocFraPoint_t *pt = &fra.results[i];
        const float r_mag = sqrtf((pt->ref_sin_sum * pt->ref_sin_sum) + (pt->ref_cos_sum * pt->ref_cos_sum));
        const float y_mag = sqrtf((pt->meas_sin_sum * pt->meas_sin_sum) + (pt->meas_cos_sum * pt->meas_cos_sum));
        const float mag_ratio = y_mag / r_mag;
        const float r_ph = atan2f(pt->ref_cos_sum, pt->ref_sin_sum);
        const float y_ph = atan2f(pt->meas_cos_sum, pt->meas_sin_sum);
        const float phase_deg = (y_ph - r_ph) * (180.0f / TEST_PI);

        ASSERT_FLOAT_NEAR(mag_ratio, 0.8f, 2e-3f);
        ASSERT_FLOAT_NEAR(phase_deg, expected_phase_deg[i], 0.25f);
    }

    /* 3. 完成后再步进返回 false 且输出安全 0 A */
    float after_ref = 1.0f;
    ASSERT_TRUE(!FOC_Fra_Step(&fra, 0.0f, &after_ref));
    ASSERT_FLOAT_NEAR(after_ref, 0.0f, 0.0f);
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

static void assert_regen_invalid_zero_out(FocRegenLimiterOut_t r)
{
    ASSERT_TRUE(!r.valid);
    ASSERT_TRUE(!r.bus_high);
    ASSERT_TRUE(!r.regen_clamped);
    ASSERT_FLOAT_NEAR(r.iq_min, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.iq_max, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.iq_effective, 0.0f, 0.0f);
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

static void test_speed_pi_asym_projection_freeze_zero_lock_and_guards(void)
{
    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, 0.05f, 1.0f);
    const float dt_s = 1e-3f;

    /* 1. 正转限流 [0, 1.5]：越界旧刹车积分 -1.0 A 入口清到 0，驱动积分 +0.4 A 保留 */
    pi.integral = -1.0f;
    const FocSpeedPiOut_t fwd_brake = FOC_SpeedPi_StepAsym(&pi, 0.0f, 10.0f, dt_s, 0.0f, 1.5f);
    ASSERT_TRUE(fwd_brake.valid);
    ASSERT_TRUE(fwd_brake.saturated);
    /* P = -0.50, delta_i = -0.01, base = 0.0 -> req = -0.51 -> eff = 0.0, 冻结保持 base = 0.0 */
    ASSERT_FLOAT_NEAR(fwd_brake.iq_requested, -0.51f, 1e-6f);
    ASSERT_FLOAT_NEAR(fwd_brake.iq_effective, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 1e-6f);

    pi.integral = 0.40f;
    const FocSpeedPiOut_t fwd_drive = FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, 0.0f, 1.5f);
    ASSERT_TRUE(fwd_drive.valid);
    ASSERT_TRUE(!fwd_drive.saturated);
    ASSERT_FLOAT_NEAR(fwd_drive.iq_effective, 0.91f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.41f, 1e-6f);

    /* 2. 跨象限硬投影契约验证：P=+0.50, 旧 I=-0.40, dI=+0.01, [0, 1.5] -> req=+0.51, eff=+0.51, I=+0.01 */
    pi.integral = -0.40f;
    const FocSpeedPiOut_t cross = FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, 0.0f, 1.5f);
    ASSERT_TRUE(cross.valid);
    ASSERT_TRUE(!cross.saturated);
    ASSERT_FLOAT_NEAR(cross.iq_requested, 0.51f, 1e-6f);
    ASSERT_FLOAT_NEAR(cross.iq_effective, 0.51f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.01f, 1e-6f);

    /* 3. 反转限流 [-1.5, 0]：旧正积分 +0.8 A 投影至 0，同向硬顶冻结保持 0 */
    pi.integral = 0.80f;
    const FocSpeedPiOut_t rev_brake = FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, -1.5f, 0.0f);
    ASSERT_TRUE(rev_brake.valid);
    ASSERT_TRUE(rev_brake.saturated);
    ASSERT_FLOAT_NEAR(rev_brake.iq_requested, 0.51f, 1e-6f);
    ASSERT_FLOAT_NEAR(rev_brake.iq_effective, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 1e-6f);

    /* 4. 围栏内总输出顶死条件冻结（I=1.40, P=+0.50, dI=+0.01, [-1.5, 1.5] -> 冻结在 1.40 不涨到 1.41） */
    pi.integral = 1.40f;
    const FocSpeedPiOut_t sat_in = FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, -1.5f, 1.5f);
    ASSERT_TRUE(sat_in.valid);
    ASSERT_TRUE(sat_in.saturated);
    ASSERT_FLOAT_NEAR(sat_in.iq_effective, 1.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 1.40f, 1e-6f);

    /* 5. [0, 0] 为合法关断区间：输出和积分均归 0 */
    pi.integral = 0.75f;
    const FocSpeedPiOut_t shut = FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, 0.0f, 0.0f);
    ASSERT_TRUE(shut.valid);
    ASSERT_TRUE(shut.saturated);
    ASSERT_FLOAT_NEAR(shut.iq_effective, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);

    /* 6. 非法边界与不含 0 区间全部拒收且不修改 pi.integral */
    pi.integral = 0.55f;
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(NULL, 10.0f, 0.0f, dt_s, -1.5f, 1.5f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, 1.0f, -1.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, 1.0f, 2.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, -2.0f, -1.0f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, -dt_s, -1.5f, 1.5f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, NAN, 0.0f, dt_s, -1.5f, 1.5f));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, -INFINITY, 1.5f));
    ASSERT_FLOAT_NEAR(pi.integral, 0.55f, 0.0f);

    pi.kp = -0.05f;
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, -1.5f, 1.5f));
    ASSERT_FLOAT_NEAR(pi.integral, 0.55f, 0.0f);
    pi.kp = 0.05f;

    pi.ki = -1.0f;
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 10.0f, 0.0f, dt_s, -1.5f, 1.5f));
    ASSERT_FLOAT_NEAR(pi.integral, 0.55f, 0.0f);
    pi.ki = 1.0f;

    /* 中间溢出不得提前提交入口投影（pi.integral 须保持原值 2.50f 不变） */
    pi.integral = 2.50f;
    pi.kp = FLT_MAX;
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepAsym(&pi, 2.0f, 0.0f, dt_s, 0.0f, 1.5f));
    ASSERT_FLOAT_NEAR(pi.integral, 2.50f, 0.0f);
    pi.kp = 0.05f;
}

static void test_speed_ramp_directions_zero_dt_overflow_and_guards(void)
{
    /* 1. 正向、负向跨零、等步长直达与尾拍精确落点 */
    float cur = 2.0f;
    ASSERT_TRUE(FOC_SpeedRamp_Step(&cur, -6.0f, 5000.0f, 1e-3f)); /* max_step = 5 -> -3 */
    ASSERT_FLOAT_NEAR(cur, -3.0f, 1e-6f);
    ASSERT_TRUE(FOC_SpeedRamp_Step(&cur, -6.0f, 5000.0f, 1e-3f)); /* |diff|=3 <= 5 -> -6 */
    ASSERT_FLOAT_NEAR(cur, -6.0f, 1e-6f);

    cur = -3.0f;
    ASSERT_TRUE(FOC_SpeedRamp_Step(&cur, 2.0f, 5000.0f, 1e-3f)); /* diff == +max_step -> +2 */
    ASSERT_FLOAT_NEAR(cur, 2.0f, 1e-6f);

    /* 2. 实际工程量级：2000 rpm/s * 1.05 ms = 2.1 rpm */
    float cur_rad = 0.0f;
    const float ramp_2000_rpm_s = 2000.0f * TEST_RPM_TO_RAD_S;
    ASSERT_TRUE(FOC_SpeedRamp_Step(&cur_rad, 1000.0f * TEST_RPM_TO_RAD_S, ramp_2000_rpm_s, 1.05e-3f));
    ASSERT_FLOAT_NEAR(cur_rad * TEST_RAD_S_TO_RPM, 2.1f, 1e-4f);

    /* 3. dt_s == 0.0f 须在算差值前直接保值返回 true（即使 target - cur 会溢出 FLT_MAX） */
    float extreme = -FLT_MAX;
    ASSERT_TRUE(FOC_SpeedRamp_Step(&extreme, FLT_MAX, 100.0f, 0.0f));
    ASSERT_TRUE(extreme == -FLT_MAX);

    /* 4. 步长小于半 ULP：不报错且保持有限值 */
    float big = 1e6f;
    ASSERT_TRUE(FOC_SpeedRamp_Step(&big, 1e7f, 1.0f, 1e-3f));
    ASSERT_TRUE(isfinite(big));
    ASSERT_FLOAT_NEAR(big, 1e6f, 0.0f);

    /* 5. 乘积/差值溢出与非法入参全部返回 false 且原样保留 *current_ref */
    cur = 12.5f;
    ASSERT_TRUE(!FOC_SpeedRamp_Step(NULL, 10.0f, 100.0f, 1e-3f));
    ASSERT_TRUE(!FOC_SpeedRamp_Step(&cur, 10.0f, 0.0f, 1e-3f));
    ASSERT_TRUE(!FOC_SpeedRamp_Step(&cur, 10.0f, -10.0f, 1e-3f));
    ASSERT_TRUE(!FOC_SpeedRamp_Step(&cur, 10.0f, 100.0f, -1e-3f));
    ASSERT_TRUE(!FOC_SpeedRamp_Step(&cur, NAN, 100.0f, 1e-3f));
    ASSERT_TRUE(!FOC_SpeedRamp_Step(&cur, 10.0f, INFINITY, 1e-3f));
    ASSERT_TRUE(!FOC_SpeedRamp_Step(&cur, 10.0f, FLT_MAX, 2.0f)); /* max_step 溢出 */
    ASSERT_FLOAT_NEAR(cur, 12.5f, 0.0f);

    extreme = -FLT_MAX;
    ASSERT_TRUE(!FOC_SpeedRamp_Step(&extreme, FLT_MAX, 100.0f, 1e-3f)); /* diff 溢出 */
    ASSERT_TRUE(extreme == -FLT_MAX);
}

static void test_regen_limiter_hysteresis_bidirectional_deadband_and_guards(void)
{
    FocRegenLimiter_t lim;
    FocRegenLimiter_t uninit_lim = {0};

    /* 1. 初始化守卫与未初始化调用拦截 */
    ASSERT_TRUE(!FOC_RegenLimiter_Init(NULL, 29.0f, 28.0f, 5.0f));
    ASSERT_TRUE(!FOC_RegenLimiter_Init(&lim, 28.0f, 28.0f, 5.0f));
    ASSERT_TRUE(!FOC_RegenLimiter_Init(&lim, 27.0f, 28.0f, 5.0f));
    ASSERT_TRUE(!FOC_RegenLimiter_Init(&lim, 29.0f, 0.0f, 5.0f));
    ASSERT_TRUE(!FOC_RegenLimiter_Init(&lim, 29.0f, 28.0f, -0.1f));
    ASSERT_TRUE(!FOC_RegenLimiter_Init(&lim, NAN, 28.0f, 5.0f));
    assert_regen_invalid_zero_out(FOC_RegenLimiter_Step(&uninit_lim, 24.0f, 50.0f, -1.0f, 1.5f));
    ASSERT_TRUE(FOC_RegenLimiter_Init(&lim, 29.0f, 28.0f, 5.0f));

    /* 2. 滞回精确边界：28.5 上升保持关 -> 29.0 踩线开 -> 28.5 下降保持开 -> 28.0 踩线关 */
    FocRegenLimiterOut_t out = FOC_RegenLimiter_Step(&lim, 28.5f, 50.0f, -1.0f, 1.5f);
    ASSERT_TRUE(out.valid && !out.bus_high && !out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_effective, -1.0f, 1e-6f);

    out = FOC_RegenLimiter_Step(&lim, 29.0f, 50.0f, -1.0f, 1.5f);
    ASSERT_TRUE(out.valid && out.bus_high && out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_min, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(out.iq_max, 1.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(out.iq_effective, 0.0f, 1e-6f);

    /* 滞回带 28.5 V 保持开：正转驱动侧超限不误报 regen_clamped */
    out = FOC_RegenLimiter_Step(&lim, 28.5f, 50.0f, 2.5f, 1.5f);
    ASSERT_TRUE(out.valid && out.bus_high && !out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_effective, 1.5f, 1e-6f);

    /* 反转象限拦截正刹车，放行负驱动 */
    out = FOC_RegenLimiter_Step(&lim, 28.5f, -50.0f, 0.8f, 1.5f);
    ASSERT_TRUE(out.valid && out.bus_high && out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_min, -1.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(out.iq_max, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(out.iq_effective, 0.0f, 1e-6f);

    out = FOC_RegenLimiter_Step(&lim, 28.5f, -50.0f, -2.5f, 1.5f);
    ASSERT_TRUE(out.valid && out.bus_high && !out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_effective, -1.5f, 1e-6f);

    /* 3. ±deadband 等号均属死区内（放开完整 [-1.5, +1.5]） */
    out = FOC_RegenLimiter_Step(&lim, 28.5f, 5.0f, -1.0f, 1.5f);
    ASSERT_TRUE(out.valid && out.bus_high && !out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_min, -1.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(out.iq_max, 1.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(out.iq_effective, -1.0f, 1e-6f);

    out = FOC_RegenLimiter_Step(&lim, 28.5f, -5.0f, 1.0f, 1.5f);
    ASSERT_TRUE(out.valid && out.bus_high && !out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_effective, 1.0f, 1e-6f);

    /* 4. iq_limit == 0.0f 时已无制动余量，regen_clamped 不误报为 true */
    out = FOC_RegenLimiter_Step(&lim, 29.5f, 50.0f, -1.0f, 0.0f);
    ASSERT_TRUE(out.valid && out.bus_high && !out.regen_clamped);
    ASSERT_FLOAT_NEAR(out.iq_min, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(out.iq_max, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(out.iq_effective, 0.0f, 0.0f);

    /* 5. 非法输入不得清除或篡改 active 锁存状态 */
    ASSERT_TRUE(lim.active);
    assert_regen_invalid_zero_out(FOC_RegenLimiter_Step(&lim, -1.0f, 50.0f, -1.0f, 1.5f));
    assert_regen_invalid_zero_out(FOC_RegenLimiter_Step(&lim, NAN, 50.0f, -1.0f, 1.5f));
    assert_regen_invalid_zero_out(FOC_RegenLimiter_Step(&lim, 24.0f, INFINITY, -1.0f, 1.5f));
    assert_regen_invalid_zero_out(FOC_RegenLimiter_Step(&lim, 24.0f, 50.0f, NAN, 1.5f));
    assert_regen_invalid_zero_out(FOC_RegenLimiter_Step(&lim, 24.0f, 50.0f, -1.0f, -0.5f));
    ASSERT_TRUE(lim.active);

    /* 6. GetLimits 只读查询（非法调用保哨兵不变）+ 配置损坏保 active + 踩线 28.0 V 退出 + StepAsym 串联 */
    float lo = -9.0f;
    float hi = 9.0f;
    ASSERT_TRUE(!FOC_RegenLimiter_GetLimits(&lim, 50.0f, -1.0f, &lo, &hi));
    ASSERT_FLOAT_NEAR(lo, -9.0f, 0.0f);
    ASSERT_FLOAT_NEAR(hi, 9.0f, 0.0f);
    ASSERT_TRUE(!FOC_RegenLimiter_GetLimits(&lim, 50.0f, 1.5f, NULL, &hi));
    ASSERT_FLOAT_NEAR(hi, 9.0f, 0.0f);

    /* 内部配置被破坏时 Step 返回 valid=false 且原样保留 active 锁存 */
    FocRegenLimiter_t broken_lim = lim;
    broken_lim.vbus_enter_v = 20.0f;
    ASSERT_TRUE(broken_lim.active);
    assert_regen_invalid_zero_out(FOC_RegenLimiter_Step(&broken_lim, 24.0f, 50.0f, -1.0f, 1.5f));
    ASSERT_TRUE(broken_lim.active);

    ASSERT_TRUE(FOC_RegenLimiter_GetLimits(&lim, 50.0f, 1.5f, &lo, &hi));
    ASSERT_FLOAT_NEAR(lo, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(hi, 1.5f, 1e-6f);

    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, 0.05f, 2.0f);
    pi.integral = -1.0f;
    const FocSpeedPiOut_t clamped_pi = FOC_SpeedPi_StepAsym(&pi, 50.0f, 60.0f, 1e-3f, lo, hi);
    ASSERT_TRUE(clamped_pi.valid && clamped_pi.saturated);
    ASSERT_FLOAT_NEAR(clamped_pi.iq_effective, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 1e-6f);

    /* 母线回落到 28.0 V 解除限流，速度已到达目标（err=0）时输出严格为 0 A，无二次反向冲击 */
    out = FOC_RegenLimiter_Step(&lim, 28.0f, 50.0f, 0.0f, 1.5f);
    ASSERT_TRUE(out.valid && !out.bus_high && !out.regen_clamped);
    ASSERT_TRUE(FOC_RegenLimiter_GetLimits(&lim, 50.0f, 1.5f, &lo, &hi));
    ASSERT_FLOAT_NEAR(lo, -1.5f, 1e-6f);
    ASSERT_FLOAT_NEAR(hi, 1.5f, 1e-6f);
    const FocSpeedPiOut_t released_pi = FOC_SpeedPi_StepAsym(&pi, 50.0f, 50.0f, 1e-3f, lo, hi);
    ASSERT_TRUE(released_pi.valid && !released_pi.saturated);
    ASSERT_FLOAT_NEAR(released_pi.iq_effective, 0.0f, 1e-6f);

    out = FOC_RegenLimiter_Step(&lim, 29.5f, 50.0f, -1.0f, 1.5f);
    ASSERT_TRUE(lim.active);
    FOC_RegenLimiter_Reset(&lim);
    ASSERT_TRUE(!lim.active);
    ASSERT_TRUE(lim.initialized);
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

static void test_sincos_fast_precision_and_fallback(void)
{
    /* 1. FOC 主工作区间 [-2*pi, +2*pi] 误差 <= 1e-6，多圈扩展区间 [-20*pi, +20*pi] 误差 <= 3e-6 */
    for (int i = -630; i <= 630; i++)
    {
        const float theta = (float)i * 0.01f;
        const FocSinCos_t sc = FOC_SinCos(theta);
        ASSERT_FLOAT_NEAR(sc.sin_val, sinf(theta), 1e-6f);
        ASSERT_FLOAT_NEAR(sc.cos_val, cosf(theta), 1e-6f);
        ASSERT_FLOAT_NEAR((sc.sin_val * sc.sin_val) + (sc.cos_val * sc.cos_val), 1.0f, 1e-5f);
    }
    for (int i = -6300; i <= 6300; i += 7)
    {
        const float theta = (float)i * 0.01f;
        const FocSinCos_t sc = FOC_SinCos(theta);
        ASSERT_FLOAT_NEAR(sc.sin_val, sinf(theta), 3e-6f);
        ASSERT_FLOAT_NEAR(sc.cos_val, cosf(theta), 3e-6f);
        ASSERT_FLOAT_NEAR((sc.sin_val * sc.sin_val) + (sc.cos_val * sc.cos_val), 1.0f, 1e-5f);
    }

    /* 2. 象限边界与快速/回退分界点（±64 rad、±2500 rad） */
    const float edge_angles[] = {
        -2500.0f, -64.001f, -64.0f, -TEST_PI, -0.5f * TEST_PI,
        0.0f, 0.25f * TEST_PI, 0.5f * TEST_PI, TEST_PI, 1.5f * TEST_PI,
        TEST_TWO_PI, 64.0f, 64.001f, 2500.0f
    };
    for (size_t i = 0U; i < (sizeof(edge_angles) / sizeof(edge_angles[0])); i++)
    {
        const FocSinCos_t sc = FOC_SinCos(edge_angles[i]);
        ASSERT_FLOAT_NEAR(sc.sin_val, sinf(edge_angles[i]), 1e-5f);
        ASSERT_FLOAT_NEAR(sc.cos_val, cosf(edge_angles[i]), 1e-5f);
    }

    /* 3. NaN / Inf 回退标准库返回 NaN，绝不输出伪有限数 */
    const FocSinCos_t sc_nan = FOC_SinCos(NAN);
    ASSERT_TRUE(isnan(sc_nan.sin_val));
    ASSERT_TRUE(isnan(sc_nan.cos_val));
    const FocSinCos_t sc_inf = FOC_SinCos(INFINITY);
    ASSERT_TRUE(isnan(sc_inf.sin_val));
    ASSERT_TRUE(isnan(sc_inf.cos_val));
}

static const FocPosCfg_t test_pos_cfg = {
    .cpr = 4096U,
    .kp = 10.0f,
    .default_speed_rad_s = 600.0f * TEST_RPM_TO_RAD_S,
    .max_speed_rad_s = 2000.0f * TEST_RPM_TO_RAD_S,
    .accel_rad_s2 = 2000.0f * TEST_RPM_TO_RAD_S,
};

static void test_pos_anchor_multiturn_p_and_reentry(void)
{
    FocPos_t pos;
    const int64_t anchor = (INT64_C(1) << 48) + 65535;
    FocPosInput_t in = {.measured_counts = anchor, .target_counts = -12345, .dt_s = 0.001f};
    ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, anchor));
    FocPosOut_t out = FOC_Pos_Step(&pos, &in);
    ASSERT_TRUE(out.valid && pos.ref_counts == anchor);
    ASSERT_FLOAT_NEAR(out.speed_reference_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(pos.velocity_rad_s, 0.0f, 0.0f);

    /* 等待新目标时保持进入点，跨 16 位边界的一格偏差不能被浮点舍入吞掉。 */
    in.measured_counts++;
    for (int i = 0; i < 50; ++i)
    {
        out = FOC_Pos_Step(&pos, &in);
        ASSERT_TRUE(out.valid && pos.ref_counts == anchor);
        ASSERT_FLOAT_NEAR(out.speed_reference_rad_s, -10.0f * TEST_TWO_PI / 4096.0f, 1e-7f);
    }
    in.has_target = true;
    in.target_counts = anchor + 4096;
    in.measured_counts = anchor;
    out = FOC_Pos_Step(&pos, &in);
    ASSERT_TRUE(out.valid && pos.velocity_rad_s > 0.0f);
    ASSERT_FLOAT_NEAR(out.speed_reference_rad_s, 0.5f * test_pos_cfg.accel_rad_s2 * 1e-6f * 10.0f, 1e-7f);

    ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, -anchor));
    in.has_target = false;
    in.measured_counts = -anchor;
    out = FOC_Pos_Step(&pos, &in);
    ASSERT_TRUE(out.valid && pos.ref_counts == -anchor);
    ASSERT_FLOAT_NEAR(pos.fraction_counts, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(pos.velocity_rad_s, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(out.speed_reference_rad_s, 0.0f, 0.0f);
}

static void test_pos_trapezoid_braking_and_short_moves(void)
{
    const int64_t base = -(INT64_C(1) << 50);
    const int32_t moves[] = {1, -1, 8192, -8192, 40960, -40960};
    const float scale = TEST_TWO_PI / 4096.0f; /* rad/格 */
    for (size_t j = 0; j < sizeof(moves) / sizeof(moves[0]); ++j)
    {
        FocPos_t pos;
        ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, base));
        FocPosInput_t in = {.measured_counts = base, .dt_s = 0.001f, .has_target = true,
                            .target_counts = base + moves[j]};
        const float sign = (moves[j] > 0) ? 1.0f : -1.0f;
        float peak = 0.0f;
        float distance = 0.0f;
        float speed = 0.0f;
        for (int i = 0; i < 1500; ++i)
        {
            const FocPosOut_t out = FOC_Pos_Step(&pos, &in);
            const float next = sign * pos.velocity_rad_s;
            const float travelled = sign * ((float)(pos.ref_counts - base) + pos.fraction_counts) * scale;
            ASSERT_TRUE(out.valid && next >= 0.0f && next <= test_pos_cfg.default_speed_rad_s);
            ASSERT_TRUE(fabsf(next - speed) <= test_pos_cfg.accel_rad_s2 * in.dt_s + 1e-5f);
            ASSERT_TRUE(travelled >= distance && travelled <= fabsf((float)moves[j]) * scale);
            ASSERT_TRUE(fabsf(out.speed_reference_rad_s) <= test_pos_cfg.default_speed_rad_s);
            if ((speed == test_pos_cfg.default_speed_rad_s) && (next < speed))
            {
                /* 开始减速时，余程应落在理论刹车距离前一拍内。 */
                const float remaining = fabsf((float)moves[j]) * scale - distance;
                const float braking = speed * speed / (2.0f * test_pos_cfg.accel_rad_s2);
                ASSERT_TRUE(remaining >= braking - 1e-5f && remaining <= braking + speed * in.dt_s + 1e-5f);
            }
            peak = fmaxf(peak, next);
            speed = next;
            distance = travelled;
        }
        ASSERT_TRUE(pos.ref_counts == in.target_counts && pos.fraction_counts == 0.0f && speed == 0.0f);
        const float expected = sqrtf(fabsf((float)moves[j]) * scale * test_pos_cfg.accel_rad_s2);
        ASSERT_FLOAT_NEAR(peak, fminf(expected, test_pos_cfg.default_speed_rad_s), test_pos_cfg.accel_rad_s2 * in.dt_s);
    }
}

static void test_pos_reversal_and_dynamic_speed_cap(void)
{
    FocPos_t pos;
    FocPosInput_t in = {.has_target = true, .target_counts = 400000, .dt_s = 0.001f,
                        .max_speed_rad_s = 209.44f};
    ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, 0));
    for (int i = 0; i < 1100; ++i)
    {
        ASSERT_TRUE(FOC_Pos_Step(&pos, &in).valid);
    }
    ASSERT_FLOAT_NEAR(pos.velocity_rad_s, test_pos_cfg.max_speed_rad_s, 0.0f);
    /* 命令降限立即约束 P 输出，轨迹本身按加速度上限退坡。 */
    in.max_speed_rad_s = 20.0f;
    in.target_counts = -4096;
    bool stopped = false;
    bool reversed = false;
    for (int i = 0; i < 14000; ++i)
    {
        const float before = pos.velocity_rad_s;
        const FocPosOut_t out = FOC_Pos_Step(&pos, &in);
        ASSERT_TRUE(out.valid && fabsf(out.speed_reference_rad_s) <= 20.0f);
        ASSERT_TRUE(fabsf(pos.velocity_rad_s - before) <= test_pos_cfg.accel_rad_s2 * in.dt_s + 2e-5f);
        if (i == 0)
        {
            ASSERT_FLOAT_NEAR(out.speed_reference_rad_s, 20.0f, 0.0f);
            ASSERT_TRUE(pos.velocity_rad_s < before);
        }
        stopped |= (pos.velocity_rad_s == 0.0f);
        if (pos.velocity_rad_s < 0.0f)
        {
            ASSERT_TRUE(stopped && pos.velocity_rad_s >= -20.0f);
            reversed = true;
        }
    }
    ASSERT_TRUE(reversed && pos.ref_counts == -4096 && pos.velocity_rad_s == 0.0f);
    ASSERT_FLOAT_NEAR(FOC_Pos_Step(&pos, &in).speed_reference_rad_s, -20.0f, 0.0f);
}

static void test_pos_regen_hysteresis_and_pi_recovery(void)
{
    for (int dir = -1; dir <= 1; dir += 2)
    {
        FocPos_t pos;
        FocSpeedPi_t pi;
        FocRegenLimiter_t limiter;
        ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, 0));
        ASSERT_TRUE(FOC_RegenLimiter_Init(&limiter, 27.0f, 26.0f, 50.0f * TEST_RPM_TO_RAD_S));
        FOC_SpeedPi_Init(&pi, 0.01f, 0.15f);
        FocPosInput_t in = {.has_target = true, .target_counts = dir * 8192, .dt_s = 0.001f};
        for (int i = 0; i < 100; ++i)
        {
            ASSERT_TRUE(FOC_Pos_Step(&pos, &in).valid);
        }
        const FocPos_t before = pos;
        in.target_counts = -dir * 8192;
        in.measured_counts = pos.ref_counts;
        pi.integral = -(float)dir * 0.5f;
        for (int i = 0; i <= 20; ++i)
        {
            const float bus_v = (i == 0) ? 27.0f : ((i == 20) ? 26.0f : 26.5f);
            const FocRegenLimiterOut_t fence = FOC_RegenLimiter_Step(&limiter, bus_v, before.velocity_rad_s,
                                                                      -(float)dir, 1.5f);
            ASSERT_TRUE(fence.valid && fence.regen_clamped == (i < 20));
            in.forbid_negative_accel = (fence.iq_min == 0.0f);
            in.forbid_positive_accel = (fence.iq_max == 0.0f);
            const FocPosOut_t out = FOC_Pos_Step(&pos, &in);
            ASSERT_TRUE(out.valid);
            const FocSpeedPiOut_t current = FOC_SpeedPi_StepAsym(&pi, out.speed_reference_rad_s,
                                        before.velocity_rad_s, in.dt_s, fence.iq_min, fence.iq_max);
            ASSERT_TRUE(current.valid);
            if (i < 20)
            {
                ASSERT_TRUE(pos.ref_counts == before.ref_counts && pos.fraction_counts == before.fraction_counts);
                ASSERT_FLOAT_NEAR(pos.velocity_rad_s, before.velocity_rad_s, 0.0f);
                ASSERT_TRUE(current.saturated && current.iq_effective == 0.0f && pi.integral == 0.0f);
            }
            else
            {
                ASSERT_FLOAT_NEAR(pos.velocity_rad_s, before.velocity_rad_s - (float)dir * test_pos_cfg.accel_rad_s2 * in.dt_s, 1e-5f);
                ASSERT_TRUE(current.iq_effective * (float)dir < 0.0f && fabsf(current.iq_effective) < 0.3f);
            }
        }
    }
}

static void test_pos_low_speed_window_limits_and_target_loss(void)
{
    FocPos_t pos;
    const int64_t start = INT64_MAX - 16;
    FocPosInput_t in = {.measured_counts = start, .target_counts = INT64_MAX, .has_target = true,
                        .max_speed_rad_s = 0.1f, .dt_s = 0.00105f, .forbid_negative_accel = true};
    ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, start));
    /* 正向驱动仍可用，按实际 21 拍快环窗口积分。 */
    ASSERT_TRUE(FOC_Pos_Step(&pos, &in).valid);
    ASSERT_FLOAT_NEAR(pos.velocity_rad_s, 0.1f, 0.0f);
    ASSERT_FLOAT_NEAR(pos.fraction_counts, 0.05f * in.dt_s * 4096.0f / TEST_TWO_PI, 1e-7f);
    const float fraction = pos.fraction_counts;
    in.has_target = false;
    ASSERT_TRUE(!FOC_Pos_Step(&pos, &in).valid);
    ASSERT_FLOAT_NEAR(pos.fraction_counts, fraction, 0.0f);

    /* 同一窗口两侧都禁止时，匀速段也不能继续走轨迹，实测反馈仍须生效。 */
    in.has_target = true;
    in.forbid_positive_accel = true;
    in.measured_counts++;
    const FocPosOut_t hold = FOC_Pos_Step(&pos, &in);
    ASSERT_TRUE(hold.valid && hold.speed_reference_rad_s < 0.0f);
    ASSERT_FLOAT_NEAR(pos.fraction_counts, fraction, 0.0f);
    in.forbid_positive_accel = false;
    in.forbid_negative_accel = false;
    for (int i = 0; i < 260; ++i)
    {
        in.dt_s = ((i % 7) == 0) ? 0.00105f : 0.001f;
        const FocPosOut_t out = FOC_Pos_Step(&pos, &in);
        ASSERT_TRUE(out.valid && fabsf(out.speed_reference_rad_s) <= 0.1f);
        ASSERT_TRUE(pos.velocity_rad_s >= 0.0f && pos.velocity_rad_s <= 0.1f);
    }
    ASSERT_TRUE(pos.ref_counts == INT64_MAX && pos.fraction_counts == 0.0f && pos.velocity_rad_s == 0.0f);
}

static void test_pos_invalid_inputs_preserve_state(void)
{
    FocPos_t pos = {0};
    FocPosInput_t in = {.has_target = true, .target_counts = INT64_MAX, .dt_s = 0.001f};
    ASSERT_TRUE(!FOC_Pos_Step(&pos, &in).valid);
    ASSERT_TRUE(!FOC_Pos_Init(NULL, &test_pos_cfg, 0));
    ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, INT64_MIN));
    in.measured_counts = INT64_MAX;
    FocPosOut_t out = FOC_Pos_Step(&pos, &in);
    ASSERT_TRUE(out.valid && pos.velocity_rad_s > 0.0f);
    ASSERT_FLOAT_NEAR(out.speed_reference_rad_s, -test_pos_cfg.default_speed_rad_s, 0.0f);
    const FocPos_t before = pos;
    ASSERT_TRUE(!FOC_Pos_Step(NULL, &in).valid);
    ASSERT_TRUE(!FOC_Pos_Step(&pos, NULL).valid);
    in.dt_s = FLT_MAX;
    ASSERT_TRUE(!FOC_Pos_Step(&pos, &in).valid);
    in.dt_s = 0.0f;
    ASSERT_TRUE(!FOC_Pos_Step(&pos, &in).valid);
    in.dt_s = NAN;
    ASSERT_TRUE(!FOC_Pos_Step(&pos, &in).valid);
    in.dt_s = 0.001f;
    in.max_speed_rad_s = -1.0f;
    ASSERT_TRUE(!FOC_Pos_Step(&pos, &in).valid);
    in.max_speed_rad_s = INFINITY;
    out = FOC_Pos_Step(&pos, &in);
    ASSERT_TRUE(!out.valid && out.speed_reference_rad_s == 0.0f);
    ASSERT_TRUE(pos.ref_counts == before.ref_counts && pos.fraction_counts == before.fraction_counts &&
                pos.velocity_rad_s == before.velocity_rad_s);
    /* 在整数边界反向时若惯性会使参考越界，则拒绝整拍，不能截断或回绕。 */
    ASSERT_TRUE(FOC_Pos_Init(&pos, &test_pos_cfg, INT64_MAX - 1));
    pos.velocity_rad_s = 10.0f;
    in.max_speed_rad_s = 0.0f;
    in.target_counts = INT64_MIN;
    ASSERT_TRUE(!FOC_Pos_Step(&pos, &in).valid);
    ASSERT_TRUE(pos.ref_counts == INT64_MAX - 1 && pos.velocity_rad_s == 10.0f);
    FocPosCfg_t cfg = test_pos_cfg;
    cfg.cpr = 0U;
    ASSERT_TRUE(!FOC_Pos_Init(&pos, &cfg, 0) && !pos.initialized);
    cfg = test_pos_cfg;
    cfg.kp = NAN;
    ASSERT_TRUE(!FOC_Pos_Init(&pos, &cfg, 0));
    cfg = test_pos_cfg;
    cfg.accel_rad_s2 = 0.0f;
    ASSERT_TRUE(!FOC_Pos_Init(&pos, &cfg, 0));
}

int main(int argc, char **argv)
{
    RUN_TEST(test_clarke_known_points);
    RUN_TEST(test_park_cardinal_angles);
    RUN_TEST(test_balanced_three_phase_to_dc);
    RUN_TEST(test_park_invpark_roundtrip);
    RUN_TEST(test_svpwm_zero_vector);
    RUN_TEST(test_svpwm_full_circle_and_line_voltage);
    RUN_TEST(test_svpwm_overmodulation_clamping);
    RUN_TEST(test_svpwm_invalid_inputs);
    RUN_TEST(test_openloop_angle_wrap_and_reverse);
    RUN_TEST(test_openloop_voltage_clamp_and_zero_vq);
    RUN_TEST(test_openloop_invalid_inputs);
    RUN_TEST(test_pi_linear_integral_and_axis_independence);
    RUN_TEST(test_pi_voltage_circle_scaling_and_huge_vector);
    RUN_TEST(test_pi_anti_windup_freeze_and_unwind);
    RUN_TEST(test_pi_invalid_inputs_preserve_state);
    RUN_TEST(test_svpwm_max_voltage_and_pi_chain);
    RUN_TEST(test_svpwm_deadtime_comp_polarity_ramp_and_guards);
    RUN_TEST(test_fra_pure_delay_and_invalid_guards);
    RUN_TEST(test_encoder_wraparound_dir_and_zero_align);
    RUN_TEST(test_encoder_speed_m_method_and_lpf);
    RUN_TEST(test_encoder_invalid_inputs_preserve_state);
    RUN_TEST(test_encoder_set_zero_offset_dir_contract_and_guards);
    RUN_TEST(test_encoder_update_angle_checked_rejects_jump_without_corrupting);
    RUN_TEST(test_encoder_circular_mean_wraparound_and_guards);
    RUN_TEST(test_encoder_crc4_itu_and_rotating_deadtime_signs);
    RUN_TEST(test_speed_pi_linear_and_reset);
    RUN_TEST(test_speed_pi_clamp_and_anti_windup);
    RUN_TEST(test_speed_pi_invalid_inputs_preserve_state);
    RUN_TEST(test_encoder_mt_low_high_speed_missed_tick_and_reset);
    RUN_TEST(test_encoder_mt_timeout_reanchor_envelope_reversal_and_sat);
    RUN_TEST(test_speed_pi_asym_projection_freeze_zero_lock_and_guards);
    RUN_TEST(test_speed_ramp_directions_zero_dt_overflow_and_guards);
    RUN_TEST(test_regen_limiter_hysteresis_bidirectional_deadband_and_guards);
    RUN_TEST(test_pos_anchor_multiturn_p_and_reentry);
    RUN_TEST(test_pos_trapezoid_braking_and_short_moves);
    RUN_TEST(test_pos_reversal_and_dynamic_speed_cap);
    RUN_TEST(test_pos_regen_hysteresis_and_pi_recovery);
    RUN_TEST(test_pos_low_speed_window_limits_and_target_loss);
    RUN_TEST(test_pos_invalid_inputs_preserve_state);
    RUN_TEST(test_encoder_pow2_fastpath_and_general_bounds);
    RUN_TEST(test_sincos_fast_precision_and_fallback);

    if ((argc >= 2) && (g_test_failed == 0))
    {
        dump_svpwm_csv(argv[1]);
    }

    TEST_SUMMARY();
}
