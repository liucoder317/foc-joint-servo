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

static void assert_regen_invalid_zero_out(FocRegenLimiterOut_t r)
{
    ASSERT_TRUE(!r.valid);
    ASSERT_TRUE(!r.bus_high);
    ASSERT_TRUE(!r.regen_clamped);
    ASSERT_FLOAT_NEAR(r.iq_min, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.iq_max, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(r.iq_effective, 0.0f, 0.0f);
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

/* 计数反向、有缺拍和无边沿时，积分只取净位移，P 的瞬态不进入 I。 */
static void test_displacement_conservation(void)
{
    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, 0.32f, 16.0f);
    const int delta[] = {0, 1, 0, 2, -1, -1, -2, 1};
    const int ticks[] = {20, 20, 21, 40, 20, 23, 20, 20};
    double sum = 0.0;
    int counts = 0;
    for (unsigned i = 0; i < sizeof(delta) / sizeof(delta[0]); ++i)
    {
        const float ref = i < 4 ? 0.5f : -0.5f;
        const float target = ref * (float)ticks[i] * 0.00005f;
        const float error = target - (float)delta[i] * (TEST_TWO_PI / 4096.0f);
        const FocSpeedPiOut_t out = FOC_SpeedPi_StepDisplacement(&pi, ref, 0.3f, error, -2.0f, 2.0f);
        sum += (double)target;
        counts += delta[i];
        ASSERT_TRUE(out.valid && !out.saturated);
        ASSERT_FLOAT_NEAR(pi.integral, (float)(16.0 * (sum - counts * 6.283185307179586 / 4096.0)), 1e-7f);
    }
}

static void test_displacement_fence_and_observation(void)
{
    FocSpeedPi_t pi;
    FOC_SpeedPi_Init(&pi, 0.32f, 16.0f);
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float dir = (float)sign;
        pi.integral = 0.0f;
        FocSpeedPiOut_t out = FOC_SpeedPi_StepDisplacement(&pi, 0.5f, 0.5f + dir * 0.2f, 0.0f, -1.0f, 1.0f);
        ASSERT_TRUE(out.valid && !out.saturated);
        ASSERT_FLOAT_NEAR(out.iq_requested, -dir * 0.064f, 1e-7f);
        /* P 继续推向饱和时，反向位移增量仍应解饱和，同向才冻结。 */
        pi.integral = dir * 0.4f;
        out = FOC_SpeedPi_StepDisplacement(&pi, dir, 0, -dir * 0.01f, -0.5f, 0.5f);
        ASSERT_TRUE(out.saturated && out.valid);
        ASSERT_FLOAT_NEAR(pi.integral, dir * 0.24f, 1e-6f);
        out = FOC_SpeedPi_StepDisplacement(&pi, dir, 0, dir * 0.01f, -0.5f, 0.5f);
        ASSERT_TRUE(out.saturated && out.valid);
        ASSERT_FLOAT_NEAR(pi.integral, dir * 0.24f, 1e-6f);
    }
    pi.integral = 0.8f;
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepDisplacement(&pi, 1, NAN, 0, -1, 1));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepDisplacement(&pi, 1, 0, 0, 1, 1));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepDisplacement(&pi, 1, 0, INFINITY, -1, 1));
    assert_speed_pi_invalid_zero_out(FOC_SpeedPi_StepDisplacement(&pi, 1, 0, FLT_MAX, -1, 1));
    ASSERT_FLOAT_NEAR(pi.integral, 0.8f, 0.0f);
    ASSERT_TRUE(FOC_SpeedPi_StepDisplacement(&pi, 0, 0, 0, -1, 0).valid);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);
    ASSERT_TRUE(FOC_SpeedPi_StepDisplacement(&pi, 1, 0, 1, 0, 0).valid);
    ASSERT_FLOAT_NEAR(pi.integral, 0.0f, 0.0f);
}

/* 用独立递推检查反向连续、跨窗重锚和异常清零。 */
static void test_swing_observer(void)
{
    FocSwingObserver_t obs = {0};
    ASSERT_TRUE(FOC_SwingObserver_Step(&obs, 1.0f, true));
    ASSERT_FLOAT_NEAR(obs.residual, 0.48f, 1e-7f);
    ASSERT_FLOAT_NEAR(obs.speed, 0.22f, 1e-7f);
    ASSERT_TRUE(FOC_SwingObserver_Step(&obs, -1.0f, true));
    ASSERT_FLOAT_NEAR(obs.residual, -0.3552f, 1e-7f);
    ASSERT_FLOAT_NEAR(obs.speed, 0.0572f, 1e-7f);
    ASSERT_TRUE(FOC_SwingObserver_Step(&obs, -1.0f, false));
    ASSERT_TRUE(!obs.residual && !obs.speed);
    ASSERT_TRUE(FOC_SwingObserver_Step(&obs, -1.0f, true));
    ASSERT_FLOAT_NEAR(obs.speed, -0.22f, 1e-7f);
    ASSERT_TRUE(!FOC_SwingObserver_Step(&obs, NAN, true));
    ASSERT_TRUE(!obs.residual && !obs.speed);
    obs.residual = FLT_MAX;
    ASSERT_TRUE(!FOC_SwingObserver_Step(&obs, FLT_MAX, true));
    ASSERT_TRUE(!obs.residual && !obs.speed);
    obs.speed = INFINITY;
    ASSERT_TRUE(!FOC_SwingObserver_Step(&obs, 0, true));
    ASSERT_TRUE(!obs.residual && !obs.speed);
    ASSERT_TRUE(!FOC_SwingObserver_Step(NULL, 0, true));
    obs.residual = 0.5f;
    obs.speed = 0.3f;
    ASSERT_TRUE(!FOC_SwingObserver_Step(&obs, NAN, false));
    ASSERT_TRUE(!obs.residual && !obs.speed);
}

static void test_swing_gain_curve(void)
{
    ASSERT_TRUE(isnan(FOC_SwingGainScale(NAN)) && isnan(FOC_SwingGainScale(INFINITY)));
    float previous = 0.0f;
    for (int i = 0; i <= 1000; ++i)
    {
        float w = (float)i * 0.001f;
        float gain = FOC_SwingGainScale(w);
        ASSERT_TRUE(gain == FOC_SwingGainScale(-w) && gain >= previous && gain <= 1.0f);
        if (i >= 500) ASSERT_TRUE(gain == 1.0f);
        previous = gain;
    }
    ASSERT_FLOAT_NEAR(FOC_SwingGainScale(0), 0.75f, 0.0f);
    ASSERT_FLOAT_NEAR(FOC_SwingGainScale(0.125f), 0.7890625f, 1e-7f);
    ASSERT_FLOAT_NEAR(FOC_SwingGainScale(0.25f), 0.875f, 1e-7f);
}

int main(void)
{
    RUN_TEST(test_displacement_conservation);
    RUN_TEST(test_displacement_fence_and_observation);
    RUN_TEST(test_swing_observer);
    RUN_TEST(test_swing_gain_curve);
    RUN_TEST(test_speed_pi_linear_and_reset);
    RUN_TEST(test_speed_pi_clamp_and_anti_windup);
    RUN_TEST(test_speed_pi_invalid_inputs_preserve_state);
    RUN_TEST(test_speed_pi_asym_projection_freeze_zero_lock_and_guards);
    RUN_TEST(test_speed_ramp_directions_zero_dt_overflow_and_guards);
    RUN_TEST(test_regen_limiter_hysteresis_bidirectional_deadband_and_guards);
    RUN_TEST(test_pos_anchor_multiturn_p_and_reentry);
    RUN_TEST(test_pos_trapezoid_braking_and_short_moves);
    RUN_TEST(test_pos_reversal_and_dynamic_speed_cap);
    RUN_TEST(test_pos_regen_hysteresis_and_pi_recovery);
    RUN_TEST(test_pos_low_speed_window_limits_and_target_loss);
    RUN_TEST(test_pos_invalid_inputs_preserve_state);

    TEST_SUMMARY();
}
