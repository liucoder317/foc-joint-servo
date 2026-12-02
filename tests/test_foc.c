#include "test_mini.h"
#include "foc_transform.h"
#include "foc_svpwm.h"
#include "servo_openloop.h"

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

    if ((argc >= 2) && (g_test_failed == 0))
    {
        dump_svpwm_csv(argv[1]);
    }

    TEST_SUMMARY();
}
