#include "test_mini.h"
#include "foc_transform.h"
#include "foc_svpwm.h"
#include "foc_pi.h"
#include "servo_openloop.h"

#include <float.h>
#include <math.h>

#define TEST_PI (3.14159265358979323846f)
#define TEST_TWO_PI (6.28318530717958647692f)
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

    if ((argc >= 2) && (g_test_failed == 0))
    {
        dump_svpwm_csv(argv[1]);
    }

    TEST_SUMMARY();
}
