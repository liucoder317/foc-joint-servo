#include "test_servo_fixture.h"
#include "foc_cal_scan.h"
#include "foc_cogging.h"
#include "servo_swing_diag.h"
#include "servo_slow_prof.h"

/* 只有本套主机集成测试提供有效标定表，目标工程仍使用无效默认表。 */
const FocCoggingTable_t g_foc_cogging_table = {
    .valid = 1U, .cal_zero_offset_counts = BOARD_ENC_ZERO_ABZ, .coulomb_a = 0.2f
};

#if BOARD_CAL_SCAN_ENABLED
/* 先让空闲编码器测速收敛；开波预检读取真实的新 ADC 拍。 */
static void prepare_scan(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.auto_adc_on_tick = false;
    for (unsigned i = 0; i < 65; ++i) speed_test_tick(0);
    g_servo.drive_mode = SERVO_MODE_CAL_SCAN;
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_FULL_360;
    g_servo.cal_cfg.speed_rad_s = 2.0f;
    g_servo.cogging_ff_enable = 1U;
    g_servo.pwm_enable_cmd = 1U;
    g_mock_bsp.auto_adc_on_tick = true;
}

static void start_scan(void)
{
    prepare_scan();
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING && g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ACTIVE && !g_servo.ff_active);
    ASSERT_TRUE(Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
}

static void test_guard_bit_and_first_fault(void)
{
    ASSERT_TRUE(SERVO_FAULT_CAL_GUARD == (1UL << 14));
    ASSERT_TRUE(SERVO_FAULT_CAN_RF0L == (1UL << 13));
    for (int order = 0; order < 2; ++order)
    {
        MockBsp_Reset();
        Servo_Fault_Init();
        uint32_t first = order ? SERVO_FAULT_CAN_RF0L : SERVO_FAULT_CAL_GUARD;
        uint32_t next = order ? SERVO_FAULT_CAL_GUARD : SERVO_FAULT_CAN_RF0L;
        Servo_Fault_Latch(first);
        ASSERT_TRUE(Servo_Fault_GetMask() == first);
        ASSERT_TRUE(!Servo_Fault_TryClearLocked(first, Servo_Fault_GetGeneration()));
        Servo_Fault_Latch(next);
        Servo_Fault_Latch(next);
        ASSERT_TRUE(Servo_Fault_GetFirst() == first && Servo_Fault_GetMask() == (first | next));
        ASSERT_TRUE(!Servo_Fault_TryClearLocked(first | next, Servo_Fault_GetGeneration()));
    }
}

static void test_cal_first_window_and_stop(void)
{
    start_scan();
    for (unsigned i = 1; i <= 20; ++i)
    {
        speed_test_tick(0);
        if (g_servo.cal_elapsed_ticks != 0U)
        {
            ASSERT_TRUE(g_servo.cal_elapsed_ticks == i);
            break;
        }
    }
    ASSERT_TRUE(g_servo.cal_elapsed_ticks > 0U && g_servo.iq_ff == 0.0f);
    Servo_App_QuickStop();
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && !g_servo.pwm_enable_cmd);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ABORTED && Servo_Scope_GetState() == SCOPE_FULL);
}

static void test_cal_refuse_and_rollback(void)
{
    prepare_scan();
    MockBsp_SetVbusVolts(26.2f);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && !g_servo.pwm_enable_cmd);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    prepare_scan();
    g_mock_bsp.inject_break_on_wait_moe_ready = true;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Fault_HasAny() && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_IDLE && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

static void test_cal_regen_latches(void)
{
    start_scan();
    MockBsp_SetVbusVolts(27.5f);
    speed_test_tick(0);
    MockBsp_SetVbusVolts(24.0f);
    for (int k = 0; k < 20; ++k) speed_test_tick(0);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_CAL_GUARD && !g_mock_bsp.moe_enabled);
    Servo_App_OnBreakIrq();
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_guard_reason == FOC_CAL_GUARD_REGEN_CLAMP);
    ASSERT_TRUE(g_servo.cal_finish_reason == CAL_FINISH_FAULT && !g_servo.pwm_enable_cmd);
}

static void test_local_conflict_no_replay(void)
{
    prepare_scan();
    g_servo.zero_cal_cmd = g_servo.cal_cmd = g_servo.scope_cmd = g_servo.fra_cmd = 1U;
    g_servo.step_trigger_cmd = g_servo.speed_step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_servo.zero_cal_cmd && !g_servo.cal_cmd && !g_servo.scope_cmd);
    ASSERT_TRUE(!g_servo.fra_cmd && !g_servo.step_trigger_cmd && !g_servo.speed_step_trigger_cmd);
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE && !g_mock_bsp.moe_enabled);
    start_scan();
    g_servo.scope_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_servo.scope_cmd && Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
}

/* 用独立的理想梯形速度轨迹驱动编码器，保留真实的 20 kHz 中断与 1 kHz 测速。 */
static bool s_post_unlock_done;
static unsigned s_pi_inject_tick;
/* 扫描完成后封波已提交、旧分箱尚未冻结时，模拟一次 ADC 抢占。 */
static void adc_after_finish_disable(void)
{
    if (s_post_unlock_done || g_servo.state != SERVO_STATE_IDLE || g_mock_bsp.moe_enabled ||
        g_servo.cal_state != CAL_RUN_FINISH_PENDING || Servo_Scope_GetState() != SCOPE_RECORDING) return;
    s_post_unlock_done = true;
    g_mock_bsp.fault_unlock_hook = NULL;
    speed_test_tick(0);
}

static void inject_pi_saturation(void)
{
    g_servo.pi_sat = 1U;
}

static unsigned s_last_bin_tick, s_finish_tick, s_break_tick, s_break_count;

/* 在真实末次分箱计数发布前、或完成状态发布前的屏障抢占。 */
static void break_on_scan_publish(void)
{
    if (g_servo.cal_elapsed_ticks != s_break_tick) return;
    g_mock_bsp.barrier_hook = NULL;
    Servo_Scope_GetSnapshot(NULL, &s_break_count);
    Servo_App_OnBreakIrq();
}

static void full_turn_with_break(unsigned trigger)
{
    start_scan();
    s_break_tick = trigger;
    unsigned previous_count = 0;
    if (trigger) g_mock_bsp.barrier_hook = break_on_scan_publish;
    int prev = 0;
    for (unsigned k = 1; k <= 136000U; ++k)
    {
        const float t = (float)k / 20000.0f;
        const float end = 1.5f * 3.14159265f + 1.5f;
        const float left = fmaxf(0.0f, end - t);
        const float pos = (t < 1.0f) ? t * t :
            ((left > 1.0f) ? 2.0f * t - 1.0f : 2.0f * (end - 1.0f) - left * left);
        const int counts = (int)lroundf(pos * 651.8986469f);
        speed_test_tick((uint16_t)(counts - prev));
        prev = counts;
        if (!trigger && k == g_servo.cal_elapsed_ticks)
        {
            uint32_t n = 0;
            Servo_Scope_GetSnapshot(NULL, &n);
            if (n > previous_count) s_last_bin_tick = k;
            previous_count = n;
            if (g_servo.cal_state == CAL_RUN_FINISH_PENDING) s_finish_tick = k;
        }
        if (trigger && Servo_Fault_HasAny())
        {
            ASSERT_TRUE(k == trigger && !g_mock_bsp.barrier_hook && !g_mock_bsp.moe_enabled);
            ASSERT_TRUE(g_servo.cal_state != CAL_RUN_FINISH_PENDING);
            ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_HW);
            speed_test_tick(0);
            Servo_App_Poll();
            ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ABORTED && g_servo.cal_finish_reason == CAL_FINISH_FAULT);
            ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_mock_bsp.moe_enabled && !g_servo.iq_ref_applied);
            ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && Servo_Scope_CalFinishReason() == CAL_FINISH_FAULT);
            return;
        }
    }
    ASSERT_TRUE(!trigger && !Servo_Fault_HasAny() && g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.iq_ref_applied == 0.0f && g_servo.speed_iq_eff == 0.0f);
    ASSERT_TRUE(g_servo.cal_elapsed_ticks < 135000U && g_servo.cal_elapsed_ticks > 126000U);
}

/* 快照发布时写入两个请求，模拟最后一次仲裁之后的异步写入。 */
static void inject_scan_collision(void)
{
    g_mock_bsp.barrier_hook = NULL;
    g_servo.cal_cmd = 1U;
    g_servo.pwm_enable_cmd = 1U;
}

static void test_scan_late_collision(void)
{
    prepare_scan();
    g_servo.pwm_enable_cmd = 0U;
    g_mock_bsp.barrier_hook = inject_scan_collision;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.barrier_hook);
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_mock_bsp.moe_ever_enabled);
    ASSERT_TRUE(!g_servo.cal_cmd && !g_servo.pwm_enable_cmd);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE && g_servo.cal_state == CAL_RUN_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

static void inject_enable_only(void)
{
    g_mock_bsp.barrier_hook = NULL;
    g_servo.pwm_enable_cmd = 1U;
}

static void test_scan_late_single_request(void)
{
    prepare_scan();
    g_servo.pwm_enable_cmd = 0U;
    g_mock_bsp.barrier_hook = inject_enable_only;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.barrier_hook && !g_mock_bsp.request_moe_cnt);
    ASSERT_TRUE(g_servo.pwm_enable_cmd && g_servo.state == SERVO_STATE_IDLE);
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 1U && g_servo.cal_state == CAL_RUN_ACTIVE);
}

static void inject_during_bin_prepare(void)
{
    if (Servo_Scope_GetState() != SCOPE_PREPARING) return;
    g_mock_bsp.barrier_hook = NULL;
    g_servo.fra_cmd = 1U;
}

static void test_scan_prepare_collision(void)
{
    prepare_scan();
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
    g_servo.cal_cfg.speed_rad_s = 0.5f;
    g_mock_bsp.barrier_hook = inject_during_bin_prepare;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.barrier_hook && !g_mock_bsp.request_moe_cnt);
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_servo.fra_cmd && !Servo_Fault_HasAny());
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE && g_servo.cal_state == CAL_RUN_IDLE);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled);
}

static void inject_step_before_reset(void)
{
    g_servo.speed_step_trigger_cmd = 1U;
}

static void inject_after_moe_request(void)
{
    if (!g_mock_bsp.moe_enabled) return;
    g_mock_bsp.fault_unlock_hook = NULL;
    g_servo.scope_cmd = 1U;
}

static void test_scan_commit_collision(void)
{
    prepare_scan();
    g_mock_bsp.set_duty_hook = inject_step_before_reset;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.set_duty_hook && !g_mock_bsp.request_moe_cnt);
    ASSERT_TRUE(!g_servo.speed_step_trigger_cmd && !g_servo.pwm_enable_cmd);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE && !Servo_Fault_HasAny());

    prepare_scan();
    g_mock_bsp.fault_unlock_hook = inject_after_moe_request;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.fault_unlock_hook && g_mock_bsp.request_moe_cnt == 1U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && !g_servo.scope_cmd && !g_servo.pwm_enable_cmd);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE && g_servo.cal_state == CAL_RUN_IDLE);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE && !Servo_Fault_HasAny());
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && g_mock_bsp.request_moe_cnt == 1U);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.moe_enabled && g_servo.cal_state == CAL_RUN_ACTIVE);
}

static void inject_export_on_stop(void)
{
    if (g_mock_bsp.moe_enabled) return;
    g_mock_bsp.fault_unlock_hook = NULL;
    g_servo.cal_cmd = 2U;
}

static void test_export_during_auto_stop(void)
{
    full_turn_with_break(0);
    g_mock_bsp.fault_unlock_hook = inject_export_on_stop;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.fault_unlock_hook && !g_servo.cal_cmd && !g_mock_bsp.uart_lines);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && Servo_Scope_GetState() == SCOPE_FULL);
    g_servo.pwm_enable_cmd = 1U;
    g_servo.cal_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_servo.cal_cmd && !g_mock_bsp.uart_lines);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.uart_lines && Servo_Scope_GetState() == SCOPE_FULL);
}

static void test_export_before_auto_stop(void)
{
    full_turn_with_break(0);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING && g_servo.pwm_enable_cmd);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_FINISH_PENDING && g_mock_bsp.moe_enabled);
    g_servo.cal_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_servo.cal_cmd && g_servo.state == SERVO_STATE_IDLE && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!g_mock_bsp.uart_lines && Servo_Scope_GetState() == SCOPE_FULL);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.uart_lines && Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS);
    g_servo.cal_cmd = 2U;
    for (unsigned k = 0; k < 261U; ++k) Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_export_ok && g_mock_bsp.uart_lines == 261U);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

static void test_cal_delayed_poll_and_break(void)
{
    full_turn_with_break(0);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_DONE && g_servo.cal_finish_reason == CAL_FINISH_OK);
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_mock_bsp.moe_enabled && Servo_Scope_GetState() == SCOPE_FULL);
    for (int k = 0; k < 5; ++k) Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 1U && !g_mock_bsp.moe_enabled);
    full_turn_with_break(0);
    g_mock_bsp.inject_break_before_fault_critical = true;
    Servo_App_Poll();
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_mock_bsp.moe_enabled && Servo_Fault_HasAny());
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ABORTED && g_servo.cal_finish_reason == CAL_FINISH_FAULT);
}

static void test_break_at_last_bin_and_finish_publication(void)
{
    full_turn_with_break(0);
    uint32_t total = 0;
    Servo_Scope_GetSnapshot(NULL, &total);
    ASSERT_TRUE(total > 3000U && s_last_bin_tick && s_finish_tick > s_last_bin_tick);
    full_turn_with_break(s_last_bin_tick);
    ASSERT_TRUE(s_break_count + 1U == total);
    full_turn_with_break(s_finish_tick);
    ASSERT_TRUE(s_break_count == total);
}

static void test_speed_bins_window_and_export(void)
{
    for (unsigned slot = 1; slot <= 20; slot += (slot == 1U) ? 18U : 1U)
    {
        ASSERT_TRUE(speed_test_start());
        for (int k = 0; k < 60; ++k) speed_test_tick(0);
        g_servo.speed_ref_rpm_cmd = 19.1f;
        g_servo.cal_speed_ticks = 3U;
        g_servo.cal_cmd = 1U;
        Servo_App_Poll();
        ASSERT_TRUE(Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
        ServoScopeState_t st;
        uint32_t count = 0U;
        for (int k = 0; k < 50 && !count; ++k)
        {
            speed_test_tick(0);
            Servo_Scope_GetSnapshot(&st, &count);
        }
        ASSERT_TRUE(count == 1U);
        for (unsigned k = 1; k <= 40; ++k)
        {
            g_mock_bsp.timing_valid = k != slot;
            speed_test_tick(0);
        }
        ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && g_mock_bsp.moe_enabled);
        g_servo.cal_cmd = 2U;
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.uart_lines && !g_servo.cal_cmd);
        g_servo.pwm_enable_cmd = 0U;
        Servo_App_Poll();
        g_servo.cal_cmd = 2U;
        for (int k = 0; k < 261; ++k) Servo_App_Poll();
        ASSERT_TRUE(g_servo.cal_export_ok && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
        ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "sample_ticks=3") != NULL);
        ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "valid_samples=2,fault_mask=0,flags_summary=64") != NULL);
    }
}

static void test_cal_overspeed_and_ccr_break(void)
{
    start_scan();
    for (int k = 0; k < 200; ++k) speed_test_tick(1);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OVERSPEED && !g_mock_bsp.moe_enabled);
    start_scan();
    g_mock_bsp.set_duty_hook = Servo_App_OnBreakIrq;
    speed_test_tick(0);
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_HW && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ABORTED && !g_servo.pwm_enable_cmd);
}

static void test_ff_latch_zero_and_quick_stop(void)
{
    prepare_scan();
    g_servo.drive_mode = SERVO_MODE_SPEED;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.ff_active && g_mock_bsp.moe_enabled);
    g_servo.cogging_ff_enable = 0U;
    g_servo.speed_ref_rpm_cmd = 20.0f;
    Servo_App_Poll();
    for (int k = 0; k < 80; ++k) speed_test_tick(0);
    ASSERT_TRUE(g_servo.ff_active && g_servo.iq_ff > 0.0f);
    Servo_App_QuickStop();
    ASSERT_TRUE(!g_servo.ff_active && g_servo.iq_ff == 0.0f);
    Servo_App_Disable();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, BOARD_ENC_ZERO_ABZ + 1));
    g_servo.cogging_ff_enable = 1U;
    g_servo.pwm_enable_cmd = 1U;
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.moe_enabled && !g_servo.ff_active);
}

static void test_cal_can_and_idle_gap(void)
{
    ASSERT_TRUE(position_start());
    g_servo.cal_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_servo.cal_cmd && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    prepare_scan();
    g_mock_bsp.enc_cycles += 10 * BOARD_PWM_PERIOD_CYCLES;
    speed_test_tick(0);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    prepare_scan();
    g_mock_bsp.can_events.safe_disable.pending = true;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && !g_servo.pwm_enable_cmd);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

/* 将理想 q 轴电流按上一拍电角度投影至三相 ADC，保留硬件量化。 */
static void plant_current(float iq)
{
    const float angle = Servo_Enc_GetElecAngle();
    for (unsigned i = 0; i < 3; ++i)
    {
        const float current = -iq * sinf(angle - (float)i * 2.094395102f);
        g_mock_bsp.adc_raw[i] = (uint16_t)lroundf(g_servo.adc_offset[i] + current / (BOARD_I_PER_LSB * BOARD_I_SIGN));
    }
}

/* 20 kHz 刚体和 q 轴 RL 模型，采用上一拍电压及反电动势，编码器只反馈量化轴位移。 */
/* 独立计算锁存计划，不依赖生产宏，确认 FULL_360 仍采用原加速度。 */
static FocCalScanCfg_t expected_plan(void)
{
    FocCalScanCfg_t plan = g_servo.cal_cfg;
    if (plan.kind == FOC_CAL_SCAN_SWING) plan.accel_rad_s2 = 2.90f;
    return plan;
}

/* 采用展开式复核生产平滑曲线。 */
static float expected_kp(float w)
{
    float s = fminf(1.0f, 2.0f * fabsf(w));
    return 0.2175f + 0.0725f * (3.0f * s * s - 2.0f * s * s * s);
}

static void run_scan_plant_with(bool swing, bool loaded, bool interrupt, unsigned pi_tick, bool long_arm)
{
    prepare_scan();
    if (swing)
    {
        g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
        g_servo.cal_cfg.speed_rad_s = 0.5f;
        g_servo.cal_cfg.iq_limit_a = 1.95f;
        g_servo.speed_kp_cmd = 0.20f;
        g_servo.speed_ki_cmd = 8.0f;
    }
    else
    {
        g_servo.cal_cfg.cycles = 3U;
    }
    const FocCalScanCfg_t plan = expected_plan();
    FocCalScan_t observer;
    ASSERT_TRUE(FOC_CalScan_Init(&observer, &plan, 0));
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ACTIVE);
    s_post_unlock_done = false;
    s_pi_inject_tick = pi_tick;
    if (interrupt) g_mock_bsp.fault_unlock_hook = adc_after_finish_disable;
    const double dt = 0.00005;
    /* 原 50.1 g × 100 mm、1.5 A 正弦负载保留作超惯量拒收反例。
     * 正常带载和末拍抢占使用 34.2 mm 挂点，独立五档模型另测实际 Kt 与空臂。 */
    const double arm = long_arm ? 0.100 : 0.0342;
    const double inertia = 0.000025 + (swing ? 0.00005 : 0.0) + (loaded ? 0.0501 * arm * arm : 0.0);
    int prior_count = 0;
    float expected_i = 0.0f, fit = 0.0f;
    float residual = 0.0f, observed = 0.0f;
    unsigned bad = 0, first_bad = 0, ticks = 0, holds = 0;
    double pos = 0.0, vel = 0.0, iq = 0.0;
    int prev = 0;
    float peak = 0.0f;
    unsigned last = 0U;
#if BOARD_SLOW_PROF
    unsigned expected_hits[4] = {0};
    bool edge_seen = false;
    g_mock_bsp.enc_cycles_step_on_read = 7U;
    if (!swing) g_slow_prof[0].hits = 123U; /* 整圈模式不覆盖摆臂快照 */
#endif
    for (unsigned k = 1; k <= 600000U && g_servo.cal_state == CAL_RUN_ACTIVE; ++k)
    {
        const double load = loaded ? 1.5 * (arm / 0.100) * sin(pos) : 0.0;
        const double dv = dt * 0.042 / inertia;
        iq += dt * ((double)g_servo.vq_eff - 0.3171 * iq - 0.028 * vel) / 0.00035;
        const double free_vel = vel + dv * (iq - load);
        vel = copysign(fmax(0.0, fabs(free_vel) - dv * 0.16), free_vel);
        pos += dt * vel;
        const int count = (int)lround(pos * 651.8986469);
        plant_current((float)iq);
        /* 在电流 PI 已计算、快环异常聚合之前注入，且远离两次拟合采样。 */
        if (k == s_pi_inject_tick) g_mock_bsp.set_duty_hook = inject_pi_saturation;
#if BOARD_SLOW_PROF
        edge_seen |= count != prev;
#endif
        speed_test_tick((uint16_t)(count - prev));
        prev = count;
        if (last == g_servo.cal_elapsed_ticks) continue;
        last = g_servo.cal_elapsed_ticks;
        const FocCalScanInput_t in = {.elapsed_ticks = last, .total_counts = count,
                                      .speed_meas_rad_s = Servo_Enc_GetSpeedRadS()};
        const FocCalScanOut_t ref = FOC_CalScan_Step(&observer, &in);
        peak = fmaxf(peak, fabsf(ref.error_counts));
        if (Servo_Fault_HasAny()) break;
        if (ref.finished) continue;
        const float rad = 6.28318530718f / 4096.0f;
        const float dt_s = 20.0f * BOARD_PWM_TS_S;
        if (!swing)
        {
            const float full_ref = ref.speed_rad_s + 18.0f * (ref.error_counts * rad);
            const float err = full_ref - Servo_Enc_GetSpeedRadS();
            expected_i += g_servo.speed_ki_cmd * err * dt_s;
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, g_servo.speed_kp_cmd * err + expected_i, 2e-5f);
            continue;
        }
        const float target = ref.speed_rad_s + (ref.at_end ? 6.0f : 26.0f) * (ref.error_counts * rad);
        const float filtered = Servo_Enc_GetSpeedRadS();
        const float delta = (float)(count - prior_count);
        if (ref.at_end)
        {
            expected_i += (target - filtered) * dt_s;
            ++holds;
        }
        else if (ticks)
        {
            expected_i += 15.0f * (target * dt_s - delta * rad);
            const float u = delta * (rad / dt_s);
            const float nu = u + residual - observed;
            residual = 0.48f * nu;
            observed += 0.22f * nu;
            fit += 0.025f * (u - fit);
        }
        ++ticks;
        prior_count = count;
        if (ref.capture && fabsf(fit - ref.speed_rad_s) > 0.15f * fabsf(ref.speed_rad_s))
        {
            if (!bad) first_bad = last;
            ++bad;
        }
#if BOARD_SLOW_PROF
        if (ref.capture && fabsf(fit - ref.speed_rad_s) <= 0.15f * fabsf(ref.speed_rad_s))
        {
            const unsigned group = (ref.speed_rad_s < 0.0f ? 2U : 0U) + (unsigned)edge_seen;
            ++expected_hits[group];
        }
        edge_seen = false;
#endif
        const float feedback = ref.at_end ? filtered : observed;
        const float kp = ref.at_end ? 0.08f : expected_kp(ref.speed_rad_s);
        ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, kp * (target - feedback) + expected_i, 2e-5f);
    }
    printf("plant swing=%d peak=%.2f ticks=%u count=%d speed=%.3f mask=%lu guard=%d\n",
           swing, (double)peak, last, prev, vel, (unsigned long)Servo_Fault_GetMask(), g_servo.cal_guard_reason);
    ASSERT_TRUE(!Servo_Fault_HasAny() && g_servo.cal_guard_reason == FOC_CAL_GUARD_NONE);
    ASSERT_TRUE(peak < 55.0f && fabs(vel) < 0.25 && observer.finished);
    ASSERT_TRUE(!swing || (prev >= -20 && prev <= 20));
    Servo_App_Poll();
    ASSERT_TRUE(!interrupt || s_post_unlock_done);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_DONE && !g_mock_bsp.moe_enabled);
    g_servo.cal_cmd = 2U;
    for (unsigned i = 0; i < 261; ++i) Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_export_ok);
    const char *summary = strstr(g_mock_bsp.uart_buf, "# finish_reason");
    ASSERT_TRUE(summary != NULL);
    printf("plant %.*s\n", (int)strcspn(summary, "\r\n"), summary);
    unsigned flags = 0;
    ASSERT_TRUE(sscanf(strstr(summary, "flags_summary="), "flags_summary=%u", &flags) == 1);
#if BOARD_SLOW_PROF
    if (swing)
    {
        unsigned valid, hits = 0U;
        ASSERT_TRUE(sscanf(summary, "# finish_reason=0,valid_samples=%u", &valid) == 1);
        for (unsigned i = 0; i < 4U; ++i)
        {
            ASSERT_TRUE(expected_hits[i] && g_slow_prof[i].hits == expected_hits[i]);
            hits += g_slow_prof[i].hits;
            ASSERT_TRUE(g_slow_prof[i].total == 35U);
            for (unsigned j = 0; j < 5U; ++j) ASSERT_TRUE(g_slow_prof[i].stage[j] == 7U);
        }
        ASSERT_TRUE(hits == valid);
    }
    else ASSERT_TRUE(g_slow_prof[0].hits == 123U);
#endif
    if (swing) ASSERT_TRUE(holds >= 100U);
    if (long_arm)
    {
        const char *total = strstr(g_mock_bsp.uart_buf, "sample_ticks=");
        unsigned sampled, valid;
        ASSERT_TRUE(total && sscanf(total, "sample_ticks=%u", &sampled) == 1);
        ASSERT_TRUE(sscanf(summary, "# finish_reason=0,valid_samples=%u", &valid) == 1);
        printf("long arm rejected: first=%u gaps=%u/%u\n", first_bad, bad, sampled);
        ASSERT_TRUE(flags == SERVO_SCOPE_FLAG_GAP && bad > 0U && sampled == valid + bad);
        return;
    }
    ASSERT_TRUE(bad == 0U);
    ASSERT_TRUE(pi_tick ? (flags & SERVO_SCOPE_FLAG_VOLT_SAT) != 0U : flags == 0U);
#if BOARD_SWING_GAP_DIAG
    if (swing && !pi_tick)
    {
        /* 正反两程都须按规划方向归一，干净扫描不应触发中段快照。 */
        ASSERT_TRUE(g_swing_diag.fit_samples > 9000U && !g_swing_diag.trace_count);
        ASSERT_TRUE(g_swing_diag.fit_speed_min >= 0.425f && g_swing_diag.fit_speed_max <= 0.575f);
        ASSERT_TRUE(!g_swing_diag.fit_bad_pre && !g_swing_diag.fit_speed_low && !g_swing_diag.fit_speed_high);
    }
#endif
}

/* 稳速拟合内部完整窗逐拍注入，除该拍外，电流环跟随模型电流。 */
static void test_swing_fast_limit(void)
{
    for (unsigned slot = 1; slot <= 20; ++slot)
    {
        prepare_scan();
        g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
        g_servo.cal_cfg.speed_rad_s = 0.5f;
        g_servo.cal_cfg.iq_limit_a = 1.95f;
        Servo_App_Poll();
        g_mock_bsp.auto_adc_on_tick = false;
        int prev = 0;
        unsigned inject = 0;
        FocCalScan_t trajectory;
        const FocCalScanCfg_t plan = expected_plan();
        ASSERT_TRUE(FOC_CalScan_Init(&trajectory, &plan, 0));
        for (unsigned k = 1; k < 85000; ++k)
        {
            const FocCalScanInput_t in = {.elapsed_ticks = k, .total_counts = prev};
            const FocCalScanOut_t ref = FOC_CalScan_Step(&trajectory, &in);
            const int pos = (int)lroundf(ref.ref_counts);
            plant_current((inject == k) ? ((slot & 1U) ? 1.93f : -1.93f) : g_servo.iq_ref_applied);
            speed_test_tick((uint16_t)(pos - prev));
            prev = pos;
            if (inject == k) ASSERT_TRUE(fabsf(g_servo.iq_meas) >= 0.98f * 1.95f);
            if (!inject && k > 76000U && g_servo.cal_elapsed_ticks == k) inject = k + slot;
            if (inject && k > inject + 20U) break;
        }
        ASSERT_TRUE(inject && !Servo_Fault_HasAny());
        g_servo.pwm_enable_cmd = 0U;
        Servo_App_Poll();
        g_servo.cal_cmd = 2U;
        for (unsigned i = 0; i < 261; ++i) Servo_App_Poll();
        const char *flags = strstr(g_mock_bsp.uart_buf, "flags_summary=");
        unsigned mask = 0;
        ASSERT_TRUE(flags && sscanf(flags, "flags_summary=%u", &mask) == 1);
        ASSERT_TRUE((mask & SERVO_SCOPE_FLAG_IQ_LIMIT) != 0U);
    }
}

/* 第 19 拍位于拟合端点，末拍刚好离开窗口，异常仍须进入整趟标志。 */
static void run_exit_limit(bool reenter, unsigned kind)
{
    for (int dir = 1; dir >= -1; dir -= 2)
    {
        prepare_scan();
        g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
        g_servo.cal_cfg.speed_rad_s = 0.5f;
        g_servo.cal_cfg.iq_limit_a = 1.95f;
        Servo_App_Poll();
        g_mock_bsp.auto_adc_on_tick = false;
        FocCalScan_t trajectory;
        const FocCalScanCfg_t cfg = expected_plan();
        ASSERT_TRUE(FOC_CalScan_Init(&trajectory, &cfg, 0));
        int prev = 0;
        unsigned trigger = 0;
        for (unsigned k = 1; k < 300000; ++k)
        {
            const FocCalScanInput_t in = {.elapsed_ticks = k, .total_counts = prev};
            const FocCalScanOut_t ref = FOC_CalScan_Step(&trajectory, &in);
            int pos = (int)lroundf(ref.ref_counts);
            if (!trigger && k > 76000U && (ref.speed_rad_s * (float)dir > 0.0f) &&
                (pos == (reenter ? 799 : 796) * dir) && (k == g_servo.cal_elapsed_ticks + 19U)) trigger = k;
            if (k == trigger) pos = 796 * dir;
            if (trigger && k > trigger) pos = 797 * dir;
            plant_current((k == trigger && kind == 0U) ? 1.93f : g_servo.iq_ref_applied);
            g_mock_bsp.timing_valid = !(k == trigger && kind == 2U);
            speed_test_tick((uint16_t)(pos - prev));
            prev = pos;
            if (k == trigger && kind == 0U) ASSERT_TRUE(g_servo.iq_meas >= 0.98f * 1.95f);
            if (k == trigger && kind != 0U) ASSERT_TRUE(fabsf(g_servo.iq_meas) < 0.98f * 1.95f);
            if (trigger && k > trigger) break;
        }
        ASSERT_TRUE(trigger && !Servo_Fault_HasAny());
        g_servo.pwm_enable_cmd = 0U;
        Servo_App_Poll();
        g_servo.cal_cmd = 2U;
        for (unsigned i = 0; i < 261; ++i) Servo_App_Poll();
        const char *flags = strstr(g_mock_bsp.uart_buf, "flags_summary=");
        unsigned mask = 0;
        ASSERT_TRUE(flags && sscanf(flags, "flags_summary=%u", &mask) == 1);
        const unsigned expected[] = {SERVO_SCOPE_FLAG_IQ_LIMIT, 0U, SERVO_SCOPE_FLAG_GAP, 0U};
        ASSERT_TRUE(kind == 3U ? (mask & (SERVO_SCOPE_FLAG_GAP | SERVO_SCOPE_FLAG_IQ_LIMIT)) == 0U :
                    (mask & expected[kind]) != 0U);
    }
}

static void test_swing_exit_limit(void) { run_exit_limit(false, 0U); }
static void test_swing_reentry_limit(void)
{
    for (unsigned kind = 0; kind < 4U; kind += (kind == 0U) ? 2U : 1U) run_exit_limit(true, kind);
}

/* 对齐第一个完整慢窗，第二窗只差最后一拍。 */
static void start_last_window(void)
{
    ASSERT_TRUE(speed_test_start());
    for (int k = 0; k < 60; ++k) speed_test_tick(0);
    g_servo.speed_ref_rpm_cmd = 19.1f;
    g_servo.cal_speed_ticks = 2U;
    g_servo.cal_cmd = 1U;
    Servo_App_Poll();
    ServoScopeState_t state;
    uint32_t count = 0;
    for (unsigned k = 0; !count && k < 50; ++k)
    {
        speed_test_tick(0);
        Servo_Scope_GetSnapshot(&state, &count);
    }
    ASSERT_TRUE(count == 1U && state == SCOPE_RECORDING);
    for (int k = 0; k < 19; ++k) speed_test_tick(0);
}

static void test_scan_collision(void)
{
    for (unsigned ms = 0; ms < 2; ++ms)
    {
        prepare_scan();
        g_servo.zero_cal_cmd = 1U;
        MockBsp_AdvanceMs(ms);
        Servo_App_Poll();
        ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_servo.zero_cal_cmd && !g_mock_bsp.moe_enabled);
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.moe_enabled && Servo_Enc_IsZeroValid() && !Servo_ZeroCal_IsActive());
    }
}

static void test_disable_on_missed_pair(void)
{
    start_last_window();
    g_servo.pwm_enable_cmd = 0U;
    g_mock_bsp.read_injected_ok = false;
    speed_test_tick(0);
    g_servo.pwm_enable_cmd = 1U;
    g_mock_bsp.read_injected_ok = true;
    for (unsigned k = 0; k < 20; ++k) speed_test_tick(0);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && g_servo.cal_finish_reason == CAL_FINISH_STOPPED);
}

static void test_fault_beats_stop(void)
{
    start_last_window();
    g_mock_bsp.read_injected_ok = false;
    for (unsigned k = 0; k < 3; ++k) speed_test_tick(0);
    g_servo.pwm_enable_cmd = 0U;
    speed_test_tick(0);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ENC_ERR && g_servo.cal_finish_reason == CAL_FINISH_FAULT);
    ASSERT_TRUE(Servo_Scope_CalFinishReason() == CAL_FINISH_FAULT && !g_mock_bsp.moe_enabled);
    g_mock_bsp.read_injected_ok = true;
    start_last_window();
    g_mock_bsp.hw_break_pending = true;
    g_mock_bsp.inject_break_on_exit_fault_critical = true;
    Servo_App_QuickStop();
    ASSERT_TRUE(Servo_Fault_HasAny() && g_servo.cal_finish_reason == CAL_FINISH_FAULT);
    ASSERT_TRUE(Servo_Scope_CalFinishReason() == CAL_FINISH_FAULT);
}

static void test_overspeed_beats_stop(void)
{
    ASSERT_TRUE(speed_test_start());
    for (int k = 0; k < 60; ++k) speed_test_tick(0);
    g_servo.speed_ref_rpm_cmd = 19.1f;
    g_servo.cal_speed_ticks = 4U;
    g_servo.cal_cmd = 1U;
    Servo_App_Poll();
    uint32_t count = 0;
    for (unsigned k = 0; !count && k < 50; ++k)
    {
        speed_test_tick(0);
        Servo_Scope_GetSnapshot(NULL, &count);
    }
    ASSERT_TRUE(count == 1U);
    for (unsigned k = 1; k <= 60; ++k)
    {
        if (k == 60U) g_servo.pwm_enable_cmd = 0U;
        speed_test_tick(60U);
    }
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OVERSPEED);
    ASSERT_TRUE(g_servo.cal_finish_reason == CAL_FINISH_FAULT && Servo_Scope_CalFinishReason() == CAL_FINISH_FAULT);
}

static void test_disable_pulse_cannot_extend_window(void)
{
    start_last_window();
    g_servo.pwm_enable_cmd = 0U;
    speed_test_tick(0);
    g_servo.pwm_enable_cmd = 1U;
    for (unsigned k = 0; k < 20; ++k) speed_test_tick(0);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && g_servo.cal_finish_reason == CAL_FINISH_STOPPED);
}

static void test_zero_abort_with_pending_can(void)
{
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (unsigned ms = 0; ms < 100; ++ms)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == ZCAL_ST_PREPOS_NEG);
    g_mock_bsp.can_rx_fifo_pending = true;
    g_servo.zero_cal_cmd = 2U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == ZCAL_ERR_ABORTED && g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
}

static void test_speed_last_quick_stop(void)
{
    start_last_window();
    Servo_App_QuickStop();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
    speed_test_tick(0);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_finish_reason == CAL_FINISH_STOPPED);
    Servo_App_Disable();
    g_servo.cal_cmd = 2U;
    for (unsigned i = 0; i < 261; ++i) Servo_App_Poll();
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "sample_ticks=1\r\n"));
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "finish_reason=1,"));
}

static void test_can_rearbitration(void)
{
    ASSERT_TRUE(speed_test_start());
    g_servo.scope_cmd = 1U;
    const BspCan_Frame_t stop = {.id = MOTION_CAN_ID_CTRL_FOC, .dlc = 8U,
                                 .data = {MOTION_CAN_CTRL_QUICK_STOP, 0U}};
    ASSERT_TRUE(MockBsp_CanRx(stop) && !BSP_Can_HasPendingSafety());
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP && !g_servo.scope_cmd);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    ASSERT_TRUE(rotation_test_start(SERVO_MODE_CURR_LOCK));
    g_servo.scope_cmd = 1U;
    ASSERT_TRUE(MockBsp_CanRx(stop));
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE && !g_servo.scope_cmd);
    start_scan();
    g_mock_bsp.can_rx_fifo_pending = true;
    ASSERT_TRUE(BSP_Can_HasPendingSafety());
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.moe_enabled && g_servo.pwm_enable_cmd);
    prepare_scan();
    g_mock_bsp.can_rx_irq_pending = true;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && !g_servo.pwm_enable_cmd);
}

static void test_export_tail_enable(void)
{
    full_turn_with_break(0);
    Servo_App_Poll();
    const uint32_t requests = g_mock_bsp.request_moe_cnt;
    g_servo.cal_cmd = 2U;
    for (unsigned i = 0; i < 260U; ++i) Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.uart_lines == 260U && Servo_Scope_GetState() == SCOPE_EXPORTING);
    g_mock_bsp.barrier_hook = inject_enable_only;
    g_mock_bsp.uart_write_hook = inject_enable_only;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.uart_write_hook && !g_mock_bsp.barrier_hook);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 261U && g_servo.cal_export_ok);
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && g_mock_bsp.request_moe_cnt == requests);
}

static void inject_zero_pair(void)
{
    g_servo.zero_cal_cmd = 1U;
    g_servo.cal_cmd = 1U;
}

static void test_zero_late_pair(void)
{
    zero_cal_fixture();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_mock_bsp.tick_ms++;
    g_mock_bsp.exit_critical_hook = inject_zero_pair;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.exit_critical_hook && !g_servo.zero_cal_cmd && !g_servo.cal_cmd);
    ASSERT_TRUE(Servo_Enc_IsZeroValid() && !g_mock_bsp.request_moe_cnt);
    g_mock_bsp.tick_ms++;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_mock_bsp.moe_enabled);
}

static void inject_step_pair(void)
{
    g_mock_bsp.barrier_hook = NULL;
    g_servo.speed_step_trigger_cmd = 1U;
    g_servo.scope_cmd = 1U;
}

static void test_speed_late_pair(void)
{
    ASSERT_TRUE(speed_test_start());
    g_mock_bsp.barrier_hook = inject_step_pair;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.barrier_hook && !g_servo.speed_step_trigger_cmd && !g_servo.scope_cmd);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    for (unsigned i = 0; i < 800U; ++i) speed_test_tick(0);
    ASSERT_TRUE(g_servo.speed_step_consume_seq == 0U && g_mock_bsp.moe_enabled && !Servo_Fault_HasAny());
}

static void inject_idle_loss(void)
{
    g_mock_bsp.can_events.rf0l = true;
}

static void test_scan_late_idle_loss(void)
{
    prepare_scan();
    const BspCan_Frame_t heartbeat = {.id = 0x700U, .dlc = 2U, .data = {3U, 1U}};
    ASSERT_TRUE(MockBsp_CanRx(heartbeat));
    g_mock_bsp.can_pop_hook = inject_idle_loss;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.can_pop_hook && !g_mock_bsp.can_events.rf0l && !Servo_Fault_HasAny());
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_servo.pwm_enable_cmd);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.moe_enabled && g_servo.cal_state == CAL_RUN_ACTIVE);
}

static void test_export_after_speed_stop(void)
{
    start_last_window();
    speed_test_tick(0);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && g_mock_bsp.moe_enabled);
    g_servo.pwm_enable_cmd = 0U;
    g_mock_bsp.fault_unlock_hook = inject_export_on_stop;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.fault_unlock_hook && !g_mock_bsp.moe_enabled && g_servo.state == SERVO_STATE_IDLE);
    for (unsigned i = 0; i < 261U; ++i) Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.uart_lines == 261U && g_servo.cal_export_ok && !g_servo.cal_cmd);
}

/* 停机发布 IDLE 后的新一组请求，不得由控制器复位拆开。 */
static void inject_export_pair_on_stop(void)
{
    if (g_mock_bsp.moe_enabled) return;
    inject_export_on_stop();
    g_servo.speed_step_trigger_cmd = 1U;
}

static void test_stop_export_pair(void)
{
    start_last_window();
    speed_test_tick(0);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && g_mock_bsp.moe_enabled);
    g_servo.pwm_enable_cmd = 0U;
    g_mock_bsp.fault_unlock_hook = inject_export_pair_on_stop;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.fault_unlock_hook && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!g_servo.cal_cmd && !g_servo.speed_step_trigger_cmd && !g_mock_bsp.uart_lines);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.uart_lines && Servo_Scope_GetState() == SCOPE_FULL);
    g_servo.cal_cmd = 2U;
    for (unsigned i = 0; i < 261U; ++i) Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.uart_lines == 261U && g_servo.cal_export_ok);
}

static void inject_scan_pair_on_stop(void)
{
    if (g_mock_bsp.moe_enabled) return;
    g_mock_bsp.fault_unlock_hook = NULL;
    g_servo.drive_mode = SERVO_MODE_CAL_SCAN;
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
    g_servo.cal_cfg.speed_rad_s = 0.5f;
    g_servo.pwm_enable_cmd = 1U;
    g_servo.speed_step_trigger_cmd = 1U;
}

static void test_step_before_enable(void)
{
    prepare_scan();
    g_servo.drive_mode = SERVO_MODE_SPEED;
    g_mock_bsp.set_duty_hook = inject_step_before_reset;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.set_duty_hook && g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!g_servo.speed_step_trigger_cmd && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

static void test_stop_scan_pair(void)
{
    ASSERT_TRUE(speed_test_start());
    for (unsigned i = 0; i < 65U; ++i) speed_test_tick(0);
    g_servo.pwm_enable_cmd = 0U;
    g_mock_bsp.fault_unlock_hook = inject_scan_pair_on_stop;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.fault_unlock_hook && !g_mock_bsp.moe_enabled);
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 1U && !g_servo.pwm_enable_cmd && !g_servo.speed_step_trigger_cmd);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.moe_enabled && g_servo.cal_state == CAL_RUN_ACTIVE);
}

static bool s_hw_loss;
static void inject_loss_while_running(void)
{
    if (!g_mock_bsp.moe_enabled || g_servo.state != SERVO_STATE_RUNNING) return;
    g_mock_bsp.barrier_hook = NULL;
    if (s_hw_loss) g_mock_bsp.can_rf0l_pending = true;
    else g_mock_bsp.can_events.rf0l = true;
    g_servo.pwm_enable_cmd = 0U;
}

static void test_loss_before_stop(void)
{
    for (unsigned hw = 0; hw < 2U; ++hw)
    {
        ASSERT_TRUE(speed_test_start());
        s_hw_loss = hw != 0U;
        g_mock_bsp.barrier_hook = inject_loss_while_running;
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.barrier_hook && !g_mock_bsp.moe_enabled);
        ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_CAN_RF0L && g_servo.state == SERVO_STATE_FAULT);
        const uint32_t generation = Servo_Fault_GetGeneration();
        if (hw)
        {
            g_mock_bsp.can_rf0l_pending = false;
            g_mock_bsp.can_events.rf0l = true;
        }
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.can_events.rf0l && Servo_Fault_GetGeneration() == generation);
    }
}

static void inject_zero_abort_pair(void)
{
    g_servo.zero_cal_cmd = 2U;
    g_servo.cal_cmd = 1U;
}

static void inject_zero_abort_after_request(void)
{
    if (!g_mock_bsp.moe_enabled) return;
    g_mock_bsp.fault_unlock_hook = NULL;
    inject_zero_abort_pair();
}

static void withdraw_zero_permit(void)
{
    g_servo.pwm_enable_cmd = 0U;
}

static void test_zero_withdraw_before_enable(void)
{
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    const BspCan_Frame_t heartbeat = {.id = 0x700U, .dlc = 2U, .data = {3U, 1U}};
    ASSERT_TRUE(MockBsp_CanRx(heartbeat));
    g_mock_bsp.can_pop_hook = withdraw_zero_permit;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.can_pop_hook && !g_mock_bsp.request_moe_cnt && !g_servo.pwm_enable_cmd);
    ASSERT_TRUE(Servo_ZeroCal_IsActive());
    const uint32_t tick = BSP_Power_GetTickMs();
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_servo.pwm_enable_cmd && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(BSP_Power_GetTickMs() == tick);
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == ZCAL_ERR_ABORTED && !Servo_ZeroCal_IsActive());
}

/* 首次拒收先紧急封波，随后 stop_pwm_safe 再封波。按动作定位回滚，
 * 避免把中间的故障镜像解锁误认为回滚结束。 */
static uint32_t s_rollback_disable_count;
static void restore_enable_after_disable(void)
{
    if (g_mock_bsp.emergency_disable_cnt < s_rollback_disable_count) return;
    g_mock_bsp.fault_unlock_hook = NULL;
    g_servo.pwm_enable_cmd = 1U;
}

static void withdraw_at_commit(void)
{
    if (!g_mock_bsp.primask_depth || !g_servo.pwm_enable_cmd) return;
    g_mock_bsp.can_pending_hook = NULL;
    s_rollback_disable_count = g_mock_bsp.emergency_disable_cnt + 2U;
    g_servo.pwm_enable_cmd = 0U;
    g_mock_bsp.fault_unlock_hook = restore_enable_after_disable;
}

static void overwrite_abort(void)
{
    g_mock_bsp.barrier_hook = NULL;
    g_servo.zero_cal_cmd = 1U;
    g_servo.pwm_enable_cmd = 1U;
}

static void abort_after_snapshot(void)
{
    if (!g_servo.pwm_enable_cmd || !Servo_ZeroCal_IsActive()) return;
    g_mock_bsp.can_pending_hook = NULL;
    g_servo.zero_cal_cmd = 2U;
    g_mock_bsp.barrier_hook = overwrite_abort;
}

static void check_zero_stop_latched(void (*hook)(void))
{
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    g_mock_bsp.can_pending_hook = hook;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.can_pending_hook && !g_mock_bsp.barrier_hook && !g_mock_bsp.fault_unlock_hook);
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_mock_bsp.moe_ever_enabled);
    const uint32_t tick = BSP_Power_GetTickMs();
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_mock_bsp.moe_ever_enabled);
    ASSERT_TRUE(BSP_Power_GetTickMs() == tick && !g_servo.pwm_enable_cmd);
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == ZCAL_ERR_ABORTED && !Servo_ZeroCal_IsActive());
}

/* 仅由 CAN 待处理否决开波；无显式中止，失败出口必须自行撤销许可。 */
static void pending_at_zero_commit(void)
{
    if (!g_mock_bsp.primask_depth || !g_servo.pwm_enable_cmd) return;
    g_mock_bsp.can_pending_hook = NULL;
    g_mock_bsp.can_rx_fifo_pending = true;
}

static void test_zero_rejected_attempt(void)
{
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    g_mock_bsp.can_pending_hook = pending_at_zero_commit;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.can_pending_hook && !g_mock_bsp.request_moe_cnt);
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && !Servo_Fault_HasAny());
    g_mock_bsp.can_rx_fifo_pending = false;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_servo.pwm_enable_cmd);
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(!Servo_ZeroCal_IsActive() && g_servo.zero_cal_err == ZCAL_ERR_ABORTED);
}

static bool s_enable_on_zero_exit;
static void inject_on_zero_exit(void)
{
    s_enable_on_zero_exit = !Servo_ZeroCal_IsActive() &&
                            (g_servo.drive_mode == SERVO_MODE_CURR_LOCK);
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 1U;
}

static void arm_zero_exit_injection(void)
{
    g_servo.zero_cal_cmd = 2U;
    g_mock_bsp.auto_adc_on_tick = false;
    g_mock_bsp.exit_critical_hook = inject_on_zero_exit;
}

static void check_zero_quick_stop_exit(bool reject_first)
{
    zero_cal_fixture();
    g_servo.drive_mode = SERVO_MODE_CURR_LOCK;
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    const uint32_t tick = BSP_Power_GetTickMs();
    if (reject_first)
    {
        g_mock_bsp.can_pending_hook = pending_at_zero_commit;
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.can_pending_hook && Servo_ZeroCal_IsActive());
        g_mock_bsp.can_rx_fifo_pending = false;
    }
    const BspCan_Frame_t stop = {.id = MOTION_CAN_ID_CTRL_FOC, .dlc = 8U,
                                 .data = {MOTION_CAN_CTRL_QUICK_STOP, 0U}};
    s_enable_on_zero_exit = false;
    ASSERT_TRUE(MockBsp_CanRx(stop));
    g_mock_bsp.can_pop_hook = arm_zero_exit_injection;
    Servo_App_Poll();
    ASSERT_TRUE(s_enable_on_zero_exit && !g_mock_bsp.exit_critical_hook && !g_mock_bsp.can_pop_hook);
    ASSERT_TRUE(g_servo.zero_cal_err == ZCAL_ERR_ABORTED && !Servo_ZeroCal_IsActive());
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_mock_bsp.moe_ever_enabled);
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && g_servo.state == SERVO_STATE_IDLE);
    Servo_App_Poll();
    ASSERT_TRUE(BSP_Power_GetTickMs() == tick && !g_mock_bsp.request_moe_cnt);
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.request_moe_cnt && !g_mock_bsp.moe_ever_enabled);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 1U && g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING && g_servo.accepted_drive_mode == SERVO_MODE_CURR_LOCK);
}

static void test_zero_quick_stop_exit(void)
{
    check_zero_quick_stop_exit(false);
}

static void test_zero_reject_then_quick_stop(void)
{
    check_zero_quick_stop_exit(true);
}

static void test_zero_stop_during_commit(void)
{
    check_zero_stop_latched(withdraw_at_commit);
}

static void test_zero_stop_during_discard(void)
{
    check_zero_stop_latched(abort_after_snapshot);
}

static void test_zero_abort_at_enable(void)
{
    for (unsigned phase = 0; phase < 3U; ++phase)
    {
        zero_cal_fixture();
        g_servo.zero_cal_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        if (phase == 0U)
        {
            const BspCan_Frame_t heartbeat = {.id = 0x700U, .dlc = 2U, .data = {3U, 1U}};
            ASSERT_TRUE(MockBsp_CanRx(heartbeat));
            g_mock_bsp.can_pop_hook = inject_zero_abort_pair;
        }
        else if (phase == 1U) g_mock_bsp.set_duty_hook = inject_zero_abort_pair;
        else g_mock_bsp.fault_unlock_hook = inject_zero_abort_after_request;
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.can_pop_hook && !g_mock_bsp.set_duty_hook && !g_mock_bsp.fault_unlock_hook);
        ASSERT_TRUE(g_mock_bsp.request_moe_cnt == (phase == 2U ? 1U : 0U));
        ASSERT_TRUE(!g_mock_bsp.moe_enabled && g_servo.state == SERVO_STATE_IDLE && !g_servo.cal_cmd);
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.zero_cal_err == ZCAL_ERR_ABORTED && !g_servo.pwm_enable_cmd);
        ASSERT_TRUE(!Servo_Fault_HasAny() && !g_mock_bsp.moe_enabled);
    }
}

static void inject_uart_enable(void)
{
    g_servo.pwm_enable_cmd = 1U;
}

static void check_failed_header(bool fra)
{
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && g_servo.state == SERVO_STATE_IDLE);
    g_servo.drive_mode = fra ? SERVO_MODE_CAL_SCAN : SERVO_MODE_CURR_LOCK;
    if (fra) g_servo.fra_cmd = 2U;
    else g_servo.scope_cmd = 2U;
    g_mock_bsp.uart_ok = false;
    g_mock_bsp.uart_write_hook = inject_uart_enable;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.uart_write_hook && !g_mock_bsp.uart_lines);
    g_mock_bsp.uart_ok = true;
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    ASSERT_TRUE(!g_servo.pwm_enable_cmd && !g_mock_bsp.moe_enabled && g_mock_bsp.request_moe_cnt == 1U);
    ASSERT_TRUE(!Servo_Fault_HasAny());
    if (fra) g_servo.fra_cmd = 2U;
    else g_servo.scope_cmd = 2U;
    for (unsigned i = 0; i < BOARD_SCOPE_FRAMES + 2U; ++i) Servo_App_Poll();
    ASSERT_TRUE(fra ? g_servo.fra_export_ok : g_servo.scope_export_ok);
}

static void test_fra_header_failure(void)
{
    prepare_scan();
    g_servo.drive_mode = SERVO_MODE_CURR_LOCK;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (unsigned i = 0; i < 25000U && g_servo.fra_state != 2U; ++i)
    {
        speed_test_tick(0);
        if ((i % 20U) == 19U)
        {
            MockBsp_AdvanceMs(1U);
            Servo_App_Poll();
        }
    }
    ASSERT_TRUE(g_servo.fra_state == 2U && Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    check_failed_header(true);
}

static void test_scope_header_failure(void)
{
    prepare_scan();
    g_servo.drive_mode = SERVO_MODE_CURR_LOCK;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.scope_cmd = 1U;
    Servo_App_Poll();
    for (unsigned i = 0; i < BOARD_SCOPE_FRAMES; ++i) speed_test_tick(0);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    check_failed_header(false);
}

static bool s_atomic_export;

/* 只在末行提交后的首次解锁采样，随即注入 Break。 */
static void observe_export_unlock(void)
{
    if (g_mock_bsp.uart_lines != 261U) return;
    g_mock_bsp.fault_unlock_hook = NULL;
    s_atomic_export = g_servo.cal_export_ok && Servo_Scope_CalExportOk() &&
                      (Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    Servo_App_OnBreakIrq();
}

static void test_atomic_export(void)
{
    start_last_window();
    speed_test_tick(0);
    ASSERT_TRUE(g_servo.cal_finish_reason == CAL_FINISH_OK);
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    g_servo.cal_cmd = 2U;
    s_atomic_export = false;
    g_mock_bsp.fault_unlock_hook = observe_export_unlock;
    for (unsigned i = 0; i < 261; ++i) Servo_App_Poll();
    ASSERT_TRUE(s_atomic_export && Servo_Fault_HasAny());
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "pi_pp_a=") && strstr(g_mock_bsp.uart_buf, "pi_rms_a="));
}

/* 非法配置不能被固定加速度覆盖；锁存不污染切回整圈后的配置。 */
static void test_swing_acceleration_scope(void)
{
    const float bad[] = {NAN, INFINITY, 0.49f, 10.01f};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
    {
        prepare_scan();
        g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
        g_servo.cal_cfg.speed_rad_s = 0.5f;
        g_servo.cal_cfg.accel_rad_s2 = bad[i];
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.moe_enabled && g_servo.cal_state == CAL_RUN_IDLE);
        ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
    }
    for (unsigned swing = 0; swing <= 1; ++swing)
    {
        prepare_scan();
        g_servo.cal_cfg.kind = swing ? FOC_CAL_SCAN_SWING : FOC_CAL_SCAN_FULL_360;
        g_servo.cal_cfg.speed_rad_s = 0.5f;
        g_servo.cal_cfg.accel_rad_s2 = 3.75f;
        Servo_App_Poll();
        g_mock_bsp.auto_adc_on_tick = false;
        ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ACTIVE && g_servo.cal_cfg.accel_rad_s2 == 3.75f);
        for (unsigned i = 0; i < 20U && !g_servo.cal_elapsed_ticks; ++i) speed_test_tick(0);
        ASSERT_TRUE(g_servo.cal_elapsed_ticks);
        const float t = (float)g_servo.cal_elapsed_ticks / 20000.0f;
        const float w = (swing ? -2.90f : 3.75f) * t;
        const float expected = w + (swing ? 26.0f : 18.0f) * 0.5f * w * t;
        ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm * 0.104719755f, expected, 1e-7f);
    }
}

/* 同一上电代际内撤销、导出、再使能。不复位 App，旧窗位移不能进入新积分。 */
/* 理想正向巡航中，仅最后一个慢窗叠加四格位移，独立 M 法必定超上限。 */
static void test_swing_speed_gap_only(void)
{
    prepare_scan();
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
    g_servo.cal_cfg.speed_rad_s = 0.5f;
    g_servo.cal_cfg.iq_limit_a = 2.0f;
    const FocCalScanCfg_t cfg = expected_plan();
    FocCalScan_t trajectory;
    ASSERT_TRUE(FOC_CalScan_Init(&trajectory, &cfg, 0));
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    int prev = 0;
    unsigned end = 0;
    double iq = 0.0;
    for (unsigned k = 1; k <= 100040U; ++k)
    {
        const FocCalScanInput_t in = {.elapsed_ticks = k, .total_counts = prev};
        const FocCalScanOut_t ref = FOC_CalScan_Step(&trajectory, &in);
        if (k >= 100000U && !end && g_servo.cal_elapsed_ticks == k - 1U) end = k + 19U;
        const int pos = (int)lroundf(ref.ref_counts) + (end ? 4 : 0);
        iq += 0.00005 * ((double)g_servo.vq_eff - 0.3171 * iq - 0.028 * (double)ref.speed_rad_s) / 0.00035;
        plant_current((float)iq);
        speed_test_tick((uint16_t)(pos - prev));
        prev = pos;
        if (k == end) break;
    }
    ASSERT_TRUE(end && g_servo.cal_elapsed_ticks == end && !Servo_Fault_HasAny());
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    g_servo.cal_cmd = 2U;
    for (unsigned i = 0; i < 261U; ++i) Servo_App_Poll();
    const char *total = strstr(g_mock_bsp.uart_buf, "sample_ticks=");
    const char *summary = strstr(g_mock_bsp.uart_buf, "valid_samples=");
    unsigned n, valid, flags;
    ASSERT_TRUE(g_servo.cal_export_ok && total && sscanf(total, "sample_ticks=%u", &n) == 1);
    ASSERT_TRUE(summary && sscanf(summary, "valid_samples=%u,fault_mask=0,flags_summary=%u", &valid, &flags) == 2);
    printf("speed excursion: end=%u flags=%u valid=%u/%u\n", end, flags, valid, n);
    ASSERT_TRUE(flags == SERVO_SCOPE_FLAG_GAP && valid > 1000U && n == valid + 1U);
}

static void test_swing_restart_gap_and_break(void)
{
    prepare_scan();
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
    g_servo.cal_cfg.speed_rad_s = 0.5f;
    g_servo.cal_cfg.iq_limit_a = 2.0f;
    g_servo.speed_kp_cmd = 0.2f;
    g_servo.speed_ki_cmd = 8.0f;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ACTIVE);
    for (unsigned i = 0; i < 20U && !g_servo.cal_elapsed_ticks; ++i) speed_test_tick(0);
    const unsigned start = g_servo.cal_elapsed_ticks;
    ASSERT_TRUE(start);
    /* 先用一格建立非零残差和速度，随后 21 拍跨窗再走一格。 */
    const float rad = 6.28318530718f / 4096.0f;
    for (unsigned i = 0; i < 20U; ++i) speed_test_tick(i == 19U ? 1U : 0U);
    const float normal_ref = g_servo.speed_ramp_rpm * 0.104719755f;
    float integral = 15.0f * (normal_ref * (20.0f * BOARD_PWM_TS_S) - rad);
    for (unsigned i = 0; i < 19U; ++i) speed_test_tick(0);
    g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
    speed_test_tick(1U);
    ASSERT_TRUE(g_servo.cal_elapsed_ticks == start + 41U);
    const float ref = g_servo.speed_ramp_rpm * 0.104719755f;
    const float plan = -2.90f * ((float)(start + 41U) / 20000.0f);
    integral += 15.0f * (ref * (21.0f * BOARD_PWM_TS_S) - rad);
    ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, expected_kp(plan) * ref + integral, 1e-6f);
    /* 下一完整窗仅使用重锚后的位移，随后带非零状态中止。 */
    for (unsigned i = 0; i < 20U; ++i) speed_test_tick(i == 19U ? 1U : 0U);
    const float next_ref = g_servo.speed_ramp_rpm * 0.104719755f;
    const float next = -2.90f * ((float)(start + 61U) / 20000.0f);
    integral += 15.0f * (next_ref * (20.0f * BOARD_PWM_TS_S) - rad);
    ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, expected_kp(next) * (next_ref - 0.22f * rad * 1000.0f) + integral, 1e-6f);
#if BOARD_SLOW_PROF
    /* 进场尚未分箱。填满四组，覆盖重启时每个半字和完整的 32 位计数。 */
    for (unsigned i = 0; i < 4U; ++i)
    {
        ASSERT_TRUE(!g_slow_prof[i].hits);
        for (unsigned j = 0; j < 5U; ++j) g_slow_prof[i].stage[j] = UINT16_MAX;
        g_slow_prof[i].total = UINT16_MAX;
        g_slow_prof[i].hits = UINT32_MAX;
    }
#endif
    Servo_App_QuickStop();
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ABORTED && !g_mock_bsp.moe_enabled);
    g_servo.cal_cmd = 2U;
    for (unsigned i = 0; i < 261U; ++i) Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_export_ok && g_servo.cal_state == CAL_RUN_IDLE);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "flags_summary=64\r\n"));
#if BOARD_SLOW_PROF
    for (unsigned i = 0; i < 4U; ++i)
    {
        ASSERT_TRUE(g_slow_prof[i].hits == UINT32_MAX && g_slow_prof[i].total == UINT16_MAX);
        for (unsigned j = 0; j < 5U; ++j) ASSERT_TRUE(g_slow_prof[i].stage[j] == UINT16_MAX);
    }
#endif
    for (unsigned i = 0; i < 1100U; ++i) speed_test_tick(i == 1U ? 3U : 0U);
    g_servo.pwm_enable_cmd = 1U;
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ACTIVE && !g_servo.cal_elapsed_ticks);
#if BOARD_SLOW_PROF
    for (unsigned i = 0; i < 4U; ++i)
    {
        ASSERT_TRUE(!g_slow_prof[i].hits && !g_slow_prof[i].total);
        for (unsigned j = 0; j < 5U; ++j) ASSERT_TRUE(!g_slow_prof[i].stage[j]);
    }
#endif
    for (unsigned i = 0; i < 20U && !g_servo.cal_elapsed_ticks; ++i) speed_test_tick(0);
    ASSERT_TRUE(g_servo.cal_elapsed_ticks && !g_servo.ff_active);
    const float first = -2.90f * ((float)g_servo.cal_elapsed_ticks / 20000.0f);
    ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, expected_kp(first) * g_servo.speed_ramp_rpm * 0.104719755f, 1e-7f);
    for (unsigned i = 0; i < 19U; ++i) speed_test_tick(0);
    g_mock_bsp.set_duty_hook = Servo_App_OnBreakIrq;
    speed_test_tick(0);
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_HW && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ABORTED && g_servo.cal_finish_reason == CAL_FINISH_FAULT);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL && g_servo.iq_ref_applied == 0.0f);
}

static void run_scan_plant(bool swing, bool loaded) { run_scan_plant_with(swing, loaded, false, 0U, false); }
static void test_finish_preemption(void) { run_scan_plant_with(true, true, true, 0U, false); }
static void test_pi_saturation_outside_fit(void) { run_scan_plant_with(true, true, false, 40000U, false); }
static void test_long_arm_rejected(void)
{
    run_scan_plant_with(true, true, false, 0U, true);
    run_scan_plant_with(true, true, true, 0U, true);
}

static void test_full_plant(void) { run_scan_plant(false, false); }
static void test_empty_plant(void) { run_scan_plant(true, false); }
static void test_swing_plant(void) { run_scan_plant(true, true); }

#if BOARD_SWING_GAP_DIAG
/* 正向中段暂停 30 ms 后以双倍速度追平，同时注入整窗测时失败，检查拒收去重。 */
static void test_swing_diag_accounting(void)
{
    prepare_scan();
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
    g_servo.cal_cfg.speed_rad_s = 0.5f;
    g_servo.cal_cfg.iq_limit_a = 2.0f;
    g_servo.speed_kp_cmd = 0.2f;
    g_servo.speed_ki_cmd = 8.0f;
    FocCalScan_t trajectory;
    const FocCalScanCfg_t plan = expected_plan();
    ASSERT_TRUE(FOC_CalScan_Init(&trajectory, &plan, 0));
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    int prev = 0;
    int hold = 0;
    for (unsigned k = 1; k <= 110000U; ++k)
    {
        if (k == 204U)
        {
            g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
            ++k;
        }
        const FocCalScanInput_t in = {.elapsed_ticks = k, .total_counts = prev};
        const FocCalScanOut_t ref = FOC_CalScan_Step(&trajectory, &in);
        int pos = (int)lroundf(ref.ref_counts);
        if (k == 100000U) hold = pos;
        if (k > 100000U && k <= 100600U) pos = hold;
        if (k > 100600U && k < 101200U)
        {
            pos = hold + (int)lroundf((float)(k - 100600U) * (4096.0f / (20000.0f * 6.2831853f)));
        }
        g_mock_bsp.read_injected_ok = k != 404U;
        g_mock_bsp.timing_valid = !(k > 100000U && k <= 100600U);
        plant_current(g_servo.iq_ref_applied);
        speed_test_tick((uint16_t)(pos - prev));
        prev = pos;
    }
    ASSERT_TRUE(!Servo_Fault_HasAny() && g_servo.cal_state == CAL_RUN_ACTIVE);
    const volatile ServoSwingDiag_t *d = &g_swing_diag;
    ASSERT_TRUE(d->gap_short_irq == 1U && d->gap_adc_pair == 1U && d->gap_outside_fit == 2U);
    ASSERT_TRUE(d->gap_timing == d->fit_bad_pre && d->fit_bad_pre >= 30U && d->fit_bad_pre <= 31U);
    ASSERT_TRUE(d->fit_speed_low && d->fit_speed_high && d->fit_bad_both && d->fit_bad_both < d->fit_bad_pre);
    ASSERT_TRUE(d->fit_speed_min < 0.425f && d->fit_speed_max > 0.575f);
    ASSERT_TRUE(d->trace_count == 9U && d->pre_next < 8U);
    const uint32_t trigger = g_swing_trace[8].elapsed_ticks;
    ASSERT_TRUE(trigger > 100000U && trigger < 100600U && g_swing_trace[8].fit_speed < 0.425f);
    const unsigned bits = SWING_DIAG_SPEED | SWING_DIAG_PRE | SWING_DIAG_TIMING;
    ASSERT_TRUE((g_swing_trace[8].causes & bits) == bits);
    for (unsigned i = 0; i < 8U; ++i)
    {
        ASSERT_TRUE(g_swing_trace[(d->pre_next + i) & 7U].elapsed_ticks == trigger - (8U - i) * 20U);
        ASSERT_TRUE(g_swing_trace[9U + i].elapsed_ticks == trigger + (1U + i) * 20U);
    }
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    g_servo.cal_cmd = 2U;
    for (unsigned i = 0; i < 261; ++i) Servo_App_Poll();
    const char *total = strstr(g_mock_bsp.uart_buf, "sample_ticks=");
    const char *valid = strstr(g_mock_bsp.uart_buf, "valid_samples=");
    unsigned n = 0, good = 0;
    ASSERT_TRUE(g_servo.cal_export_ok && total && valid);
    ASSERT_TRUE(sscanf(total, "sample_ticks=%u", &n) == 1 && sscanf(valid, "valid_samples=%u", &good) == 1);
    ASSERT_TRUE(n == d->fit_samples && d->scope_index == 0U && d->scope_nonfinite == 0U);
    ASSERT_TRUE(n - good == d->fit_bad_pre + d->fit_speed_low + d->fit_speed_high - d->fit_bad_both);
    ASSERT_TRUE(g_swing_trace[8].elapsed_ticks == trigger);
}

/* 再次准备清除上一趟数据；上游已有 GAP 时分箱层不重复计数。 */
static void test_swing_diag_scope(void)
{
    prepare_scan();
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_SWING;
    g_servo.cal_cfg.speed_rad_s = 0.5f;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_ACTIVE && g_swing_diag.fit_samples == 0U);
    ASSERT_TRUE(!g_swing_diag.trace_count && !g_swing_trace[8].elapsed_ticks);
    ServoCalSample_t sample = {.dir_sign = 1, .iq_a = NAN};
    Servo_Scope_AccumCalBinFromIsr(&sample);
    sample.flags = SERVO_SCOPE_FLAG_GAP;
    Servo_Scope_AccumCalBinFromIsr(&sample);
    sample.position_counts = 797;
    Servo_Scope_AccumCalBinFromIsr(&sample);
    sample.flags = 0U;
    Servo_Scope_AccumCalBinFromIsr(&sample);
    ASSERT_TRUE(g_swing_diag.scope_nonfinite == 1U && g_swing_diag.scope_index == 1U);
}
#endif

#if BOARD_SLOW_PROF
/* 同拍峰值跨 DWT 回绕仍可求差；单段新高、同总时长均不能拼接旧拍。 */
static void test_slow_prof_wrap_and_peak(void)
{
    volatile ServoSlowProf_t slot = {0};
    const uint32_t wrap[] = {UINT32_MAX - 2U, 0U, 4U, 9U, 15U, 22U};
    const uint32_t shorter[] = {1U, 11U, 12U, 13U, 14U, 15U};
    const uint32_t longer[] = {0U, 5U, 10U, 15U, 20U, 26U};
    Servo_SlowProf_Record(&slot, wrap);
    Servo_SlowProf_Record(&slot, shorter);
    ASSERT_TRUE(slot.total == 25U && slot.hits == 2U);
    for (unsigned i = 0; i < 5U; ++i) ASSERT_TRUE(slot.stage[i] == 3U + i);
    Servo_SlowProf_Record(&slot, longer);
    ASSERT_TRUE(slot.total == 26U && slot.hits == 3U);
    ASSERT_TRUE(slot.stage[0] == 5U && slot.stage[4] == 6U);
}

/* 单段或总计饱和，保留首次越界拍；命中数独立饱和。 */
static void test_slow_prof_saturation(void)
{
    volatile ServoSlowProf_t slot = {.hits = UINT32_MAX - 1U};
    const uint32_t wide[] = {0U, 1U, 70000U, 70010U, 70011U, 70012U};
    const uint32_t sum[] = {0U, 10000U, 20000U, 30000U, 50000U, 66000U};
    Servo_SlowProf_Record(&slot, wide);
    Servo_SlowProf_Record(&slot, sum);
    ASSERT_TRUE(slot.hits == UINT32_MAX && slot.total == UINT16_MAX);
    ASSERT_TRUE(slot.stage[1] == UINT16_MAX && slot.stage[2] == 10U);
    slot = (ServoSlowProf_t){0};
    Servo_SlowProf_Record(&slot, sum);
    ASSERT_TRUE(slot.total == UINT16_MAX && slot.stage[4] == 16000U);
}
#endif

int main(void)
{
#if BOARD_SLOW_PROF
    RUN_TEST(test_slow_prof_wrap_and_peak);
    RUN_TEST(test_slow_prof_saturation);
#endif
#if BOARD_SWING_GAP_DIAG
    RUN_TEST(test_swing_diag_accounting);
    RUN_TEST(test_swing_diag_scope);
#endif
    RUN_TEST(test_break_at_last_bin_and_finish_publication);
    RUN_TEST(test_scan_collision);
    RUN_TEST(test_disable_on_missed_pair);
    RUN_TEST(test_fault_beats_stop);
    RUN_TEST(test_overspeed_beats_stop);
    RUN_TEST(test_finish_preemption);
    RUN_TEST(test_pi_saturation_outside_fit);
    RUN_TEST(test_swing_reentry_limit);
    RUN_TEST(test_swing_acceleration_scope);
    RUN_TEST(test_swing_speed_gap_only);
    RUN_TEST(test_swing_restart_gap_and_break);
    RUN_TEST(test_swing_exit_limit);
    RUN_TEST(test_zero_abort_with_pending_can);
    RUN_TEST(test_disable_pulse_cannot_extend_window);
    RUN_TEST(test_swing_fast_limit);
    RUN_TEST(test_speed_last_quick_stop);
    RUN_TEST(test_can_rearbitration);
    RUN_TEST(test_atomic_export);
    RUN_TEST(test_export_tail_enable);
    RUN_TEST(test_zero_late_pair);
    RUN_TEST(test_speed_late_pair);
    RUN_TEST(test_scan_late_idle_loss);
    RUN_TEST(test_export_after_speed_stop);
    RUN_TEST(test_stop_export_pair);
    RUN_TEST(test_stop_scan_pair);
    RUN_TEST(test_step_before_enable);
    RUN_TEST(test_loss_before_stop);
    RUN_TEST(test_zero_abort_at_enable);
    RUN_TEST(test_zero_withdraw_before_enable);
    RUN_TEST(test_zero_rejected_attempt);
    RUN_TEST(test_zero_quick_stop_exit);
    RUN_TEST(test_zero_reject_then_quick_stop);
    RUN_TEST(test_zero_stop_during_commit);
    RUN_TEST(test_zero_stop_during_discard);
    RUN_TEST(test_fra_header_failure);
    RUN_TEST(test_scope_header_failure);
    RUN_TEST(test_full_plant);
    RUN_TEST(test_empty_plant);
    RUN_TEST(test_swing_plant);
    RUN_TEST(test_long_arm_rejected);
    RUN_TEST(test_guard_bit_and_first_fault);
    RUN_TEST(test_cal_first_window_and_stop);
    RUN_TEST(test_cal_refuse_and_rollback);
    RUN_TEST(test_cal_regen_latches);
    RUN_TEST(test_local_conflict_no_replay);
    RUN_TEST(test_scan_late_collision);
    RUN_TEST(test_scan_late_single_request);
    RUN_TEST(test_scan_prepare_collision);
    RUN_TEST(test_scan_commit_collision);
    RUN_TEST(test_export_during_auto_stop);
    RUN_TEST(test_export_before_auto_stop);
    RUN_TEST(test_cal_delayed_poll_and_break);
    RUN_TEST(test_speed_bins_window_and_export);
    RUN_TEST(test_cal_overspeed_and_ccr_break);
    RUN_TEST(test_ff_latch_zero_and_quick_stop);
    RUN_TEST(test_cal_can_and_idle_gap);
    TEST_SUMMARY();
}
#else
static void test_runtime_rejects_cal_scan_enable(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_servo.drive_mode = SERVO_MODE_CAL_SCAN;
    g_servo.cal_cfg.kind = FOC_CAL_SCAN_FULL_360;
    g_servo.cal_cfg.speed_rad_s = 2.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_TRUE(g_servo.cal_state == CAL_RUN_IDLE);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);
}

static void test_runtime_rejects_cal_cmd_and_scope_apis(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_servo.drive_mode = SERVO_MODE_SPEED;
    g_servo.speed_ref_rpm_cmd = 120.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING && g_mock_bsp.moe_enabled);

    g_servo.cal_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_cmd == 0U);
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_NONE);

    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE && !g_mock_bsp.moe_enabled);

    g_servo.cal_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.cal_cmd == 0U);
    ASSERT_TRUE(!Servo_Scope_CalExportOk());

    const ServoCalScopeCfg_t cfg = {
        .map_kind = CAL_BIN_MAP_FULL_360, .dir_sign = 1, .speed_rad_s = 2.0f,
        .iq_limit_a = 1.0f, .deadtime_v = 0.22f, .zero_mech_abz = 0U
    };
    bool done = true;
    ASSERT_TRUE(!Servo_Scope_ArmCalBins(&cfg));
    ASSERT_TRUE(!Servo_Scope_CancelCalArm());
    ASSERT_TRUE(!Servo_Scope_FreezeCalBinsLocked(0U, 0U));
    ASSERT_TRUE(!Servo_Scope_StartCalExport());
    ASSERT_TRUE(!Servo_Scope_PollCalExport(&done) && !done);
    ASSERT_TRUE(!Servo_Scope_CanCapture(SCOPE_OWNER_CAL_BINS));
}

static void test_runtime_keeps_cogging_ff_and_waveform_scope(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.auto_adc_on_tick = false;
    for (unsigned i = 0; i < 65; ++i) speed_test_tick(0);

    g_servo.drive_mode = SERVO_MODE_SPEED;
    g_servo.cogging_ff_enable = 1U;
    g_servo.pwm_enable_cmd = 1U;
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING && g_servo.ff_active == 1U);

    g_servo.speed_ref_rpm_cmd = 60.0f;
    Servo_App_Poll();
    for (unsigned i = 0; i < 80; ++i) speed_test_tick(1);
    ASSERT_TRUE(g_servo.iq_ff > 0.1f);

    ASSERT_TRUE(Servo_Scope_Arm());
    ASSERT_TRUE(Servo_Scope_GetOwner() == SCOPE_OWNER_WAVEFORM);
    for (unsigned i = 0; i < BOARD_SCOPE_FRAMES + 4U; ++i) speed_test_tick(1);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
}

int main(void)
{
    RUN_TEST(test_runtime_rejects_cal_scan_enable);
    RUN_TEST(test_runtime_rejects_cal_cmd_and_scope_apis);
    RUN_TEST(test_runtime_keeps_cogging_ff_and_waveform_scope);
    TEST_SUMMARY();
}
#endif
