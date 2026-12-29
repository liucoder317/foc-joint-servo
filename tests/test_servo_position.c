#include "test_servo_fixture.h"

static void test_position_anchor_sequence_and_reentry(void)
{
    ASSERT_TRUE(position_start());
    position_ms(2U, 0U);
    ASSERT_TRUE(!g_servo.has_valid_seq && (g_servo.pos_ref_counts == 100));
    ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, 0.0f, 0.0f);
    ASSERT_TRUE(Servo_App_SetPositionTarget(255U, 5000, 0.0f));
    ASSERT_TRUE(!Servo_App_SetPositionTarget(255U, -5000, 0.0f));
    ASSERT_TRUE(!Servo_App_SetPositionTarget(127U, -5000, 0.0f));
    ASSERT_TRUE(Servo_App_SetPositionTarget(0U, 5000, 0.0f));
    position_ms(12U, 0U);
    ASSERT_TRUE(g_servo.has_valid_seq && (g_servo.pos_ref_counts > 100));
    ASSERT_TRUE((g_servo.speed_ramp_rpm > 0.0f) && (g_servo.iq_ref_applied > 0.0f));
    Servo_App_Disable();
    ASSERT_TRUE(!g_servo.can_session_active && !g_servo.has_valid_seq && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!Servo_App_SetPositionTarget(1U, 2000, 0.0f));
    position_ms(10U, 1U);
    position_ms(310U, 0U);
    ASSERT_TRUE(!Servo_Fault_HasAny());
    g_mock_bsp.auto_adc_on_tick = true;
    ASSERT_TRUE(Servo_App_EnablePosition());
    g_mock_bsp.auto_adc_on_tick = false;
    position_ms(3U, 0U);
    ASSERT_TRUE(!g_servo.has_valid_seq && (g_servo.pos_ref_counts == 300));
    ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, 0.0f, 0.0f);
    ASSERT_TRUE(Servo_App_SetPositionTarget(0U, -5000, 0.0f));
    Servo_App_OnBreakIrq();
    ASSERT_TRUE(!g_servo.has_valid_seq && !g_servo.can_session_active);
}

static void test_position_watchdogs_and_stop_deadline(void)
{
    ASSERT_TRUE(position_start());
    position_ms(50U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    position_ms(1U, 0U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_QUICK_STOP) && g_mock_bsp.moe_enabled);
    position_ms(50U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
    position_ms(1U, 0U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled && g_servo.can_session_active);
    position_ms(198U, 0U);
    ASSERT_TRUE(!Servo_Fault_HasAny());
    position_ms(1U, 0U);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_CAN_WDG) && !g_servo.can_session_active);
    Servo_App_OnBusRx();
    ASSERT_TRUE(!Servo_App_EnablePosition() && !g_mock_bsp.moe_enabled);

    ASSERT_TRUE(position_start());
    position_ms(40U, 0U);
    ASSERT_TRUE(Servo_App_SetPositionTarget(42U, 100, 0.0f));
    position_ms(50U, 0U);
    ASSERT_TRUE(!Servo_App_SetPositionTarget(42U, 200, 0.0f));
    position_ms(1U, 0U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_QUICK_STOP) && !g_servo.has_valid_seq);
    for (uint32_t beat = 0U; beat < 6U; beat++)
    {
        Servo_App_OnBusRx();
        position_ms(100U, 0U);
    }
    ASSERT_TRUE(g_servo.can_session_active && (g_servo.state == SERVO_STATE_IDLE));
    Servo_App_Disable();
    position_ms(301U, 0U);
    ASSERT_TRUE(!Servo_Fault_HasAny() && !g_servo.can_session_active);

    ASSERT_TRUE(position_start());
    position_ms(51U, 1U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
    for (uint32_t beat = 0U; beat < 5U; beat++)
    {
        Servo_App_OnBusRx();
        position_ms(100U, 1U);
    }
    ASSERT_TRUE((g_servo.state == SERVO_STATE_QUICK_STOP) && g_mock_bsp.moe_enabled);
    position_ms(1U, 1U);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_QUICK_STOP_TIMEOUT) && !g_mock_bsp.moe_enabled);
    /* 内部超时未列入可验证复位表，不能仅凭当前静止自动获得复位权限。 */
    position_ms(60U, 0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
}

static void test_position_coast_and_reset(void)
{
    ASSERT_TRUE(position_start());
    ASSERT_TRUE(Servo_App_SetPositionTarget(1U, 50000, 0.0f));
    position_ms(15U, 16U);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_OVERSPEED) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!g_servo.has_valid_seq && !g_servo.can_session_active);
    position_ms(210U, 16U);
    ASSERT_TRUE(g_servo.enc_total_counts == 72100);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    position_ms(60U, 0U);
    ASSERT_TRUE(g_servo.feedback_fresh && (fabsf(g_servo.enc_speed_rpm) < 20.0f));
    ASSERT_TRUE(!Servo_App_ResetFault(true, false) && !Servo_App_ResetFault(false, true));
    MockBsp_SetPhaseCurrentRaw(2048U, 2048U, 2072U);
    speed_test_tick(0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    MockBsp_SetPhaseCurrentRaw(2048U, 2048U, 2048U);
    position_ms(1U, 0U);
    g_mock_bsp.break_checked_under_primask = false;
    ASSERT_TRUE(Servo_App_ResetFault(false, false));
    ASSERT_TRUE(g_mock_bsp.break_checked_under_primask && (g_mock_bsp.primask_depth == 0U));
    position_ms(1U, 0U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled && !g_mock_bsp.fault_led);
    ASSERT_TRUE(!Servo_Fault_HasAny() && (g_servo.first_fault == 0U) && !g_servo.has_valid_seq);
    g_mock_bsp.auto_adc_on_tick = true;
    ASSERT_TRUE(Servo_App_EnablePosition());
    g_mock_bsp.auto_adc_on_tick = false;
    position_ms(2U, 0U);
    ASSERT_TRUE((g_servo.pos_ref_counts == 72100) && !g_servo.has_valid_seq);
}

static void test_position_idle_gap_and_fault_gap(void)
{
    for (uint32_t fault = 0U; fault <= 1U; fault++)
    {
        ASSERT_TRUE(position_start());
        position_ms(3U, 0U);
        if (fault != 0U)
        {
            Servo_App_LatchFault(SERVO_FAULT_ESTOP);
        }
        else
        {
            Servo_App_Disable();
        }
        position_ms(210U, 16U);
        g_mock_bsp.enc_cycles += 10U * BOARD_PWM_PERIOD_CYCLES;
        position_ms(10U, 0U);
        ASSERT_TRUE(g_servo.pos_continuity_lost && (g_servo.enc_total_counts == 67300));
        ASSERT_TRUE(!Servo_App_ResetFault(false, false));
        ASSERT_TRUE(!Servo_App_EnablePosition() && !g_mock_bsp.moe_enabled);
    }
}

static void test_position_reset_hysteresis_and_races(void)
{
    ASSERT_TRUE(position_start());
    MockBsp_SetVbusVolts(17.0f);
    position_ms(6U, 0U);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_UVP);
    MockBsp_SetVbusVolts(18.5f);
    position_ms(7U, 0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    MockBsp_SetVbusVolts(24.0f);
    position_ms(4U, 0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    position_ms(1U, 0U);
    g_mock_bsp.hw_break_pending = true;
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    g_mock_bsp.hw_break_pending = false;
    g_mock_bsp.inject_fault_before_primask = SERVO_FAULT_UVP;
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    ASSERT_TRUE(g_mock_bsp.inject_fault_before_primask == 0U);
    position_ms(6U, 0U);
    g_mock_bsp.inject_fault_before_primask = SERVO_FAULT_ESTOP;
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    ASSERT_TRUE(Servo_Fault_GetMask() == (SERVO_FAULT_UVP | SERVO_FAULT_ESTOP));
    position_ms(6U, 0U);
    g_mock_bsp.inject_break_before_fault_critical = true;
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    ASSERT_TRUE((Servo_Fault_GetMask() & SERVO_FAULT_OCP_HW) && (Servo_Fault_GetFirst() == SERVO_FAULT_UVP));
    position_ms(6U, 0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));

    ASSERT_TRUE(position_start());
    Servo_App_LatchFault(SERVO_FAULT_CAN_BUS_OFF);
    position_ms(7U, 0U);
    g_mock_bsp.enc_cycles += BOARD_IRQ_MAX_GAP_CYCLES;
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    ASSERT_TRUE(position_start());
    Servo_App_LatchFault(SERVO_FAULT_ESTOP);
    position_ms(7U, 0U);
    g_mock_bsp.inject_break_on_exit_fault_critical = true;
    (void)Servo_App_ResetFault(false, false);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_FAULT) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_HW);
}

static void test_position_debug_mutex_and_regen(void)
{
    MockBsp_Reset();
    g_mock_bsp.enc_spi_raw = 1600U;
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
    ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_POSITION));
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    ASSERT_TRUE(Servo_App_SetMode(SERVO_MODE_POSITION));
    g_servo.pwm_enable_cmd = 1U;
    ASSERT_TRUE(!Servo_App_EnablePosition());
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && !g_servo.pwm_enable_cmd);
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(!Servo_App_EnablePosition());
    g_servo.zero_cal_cmd = 0U;
    g_servo.fra_cmd = 1U;
    ASSERT_TRUE(!Servo_App_EnablePosition());
    g_servo.fra_cmd = 0U;
    g_servo.scope_cmd = 2U;
    ASSERT_TRUE(!Servo_App_EnablePosition());
    g_servo.scope_cmd = 0U;
    ASSERT_TRUE(Servo_App_EnablePosition());
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_SPEED));
    g_servo.drive_mode = SERVO_MODE_CURR_LOCK;
    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.accepted_drive_mode == SERVO_MODE_POSITION) && !g_servo.fra_state);
    ASSERT_TRUE(Servo_App_SetPositionTarget(1U, 9000, 0.0f));
    MockBsp_SetVbusVolts(27.5f);
    position_ms(10U, 0U);
    ASSERT_TRUE(g_servo.regen_active && (g_servo.pos_ref_counts == 100));
    MockBsp_SetVbusVolts(25.5f);
    position_ms(10U, 0U);
    ASSERT_TRUE(!g_servo.regen_active && (g_servo.pos_ref_counts > 100));
}

static void test_position_regen_direction_and_speed_cap(void)
{
    for (int32_t sign = -1; sign <= 1; sign += 2)
    {
        ASSERT_TRUE(position_start());
        position_ms(8U, (uint16_t)sign);
        ASSERT_TRUE(g_servo.regen_dir_state == sign);
        MockBsp_SetVbusVolts(27.4f);
        ASSERT_TRUE(Servo_App_SetPositionTarget(1U, -sign * 2000, 0.5f));
        position_ms(12U, (uint16_t)sign);
        ASSERT_TRUE((g_servo.pos_ref_counts == 100) && (fabsf(g_servo.speed_ramp_rpm) < 4.78f));
        ASSERT_TRUE(Servo_App_SetPositionTarget(2U, sign * 2000, 0.5f));
        position_ms(12U, (uint16_t)sign);
        ASSERT_TRUE(sign * (g_servo.pos_ref_counts - 100) > 0);
        ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 0.0f);
    }
}

static void test_position_quick_stop_braking(void)
{
    for (int32_t sign = -1; sign <= 1; sign += 2)
    {
        ASSERT_TRUE(position_start());
        position_ms(51U, (uint16_t)(sign * 2));
        ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
        ASSERT_TRUE(!Servo_App_SetPositionTarget(2U, 100, 0.0f));
        ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_SPEED));
        position_ms(3U, (uint16_t)(sign * 2));
        ASSERT_TRUE((float)sign * g_servo.iq_ref_applied < 0.0f);
        const float ramp = g_servo.speed_ramp_rpm;
        MockBsp_SetVbusVolts(27.4f);
        position_ms(4U, (uint16_t)(sign * 2));
        ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, ramp, 0.01f);
        ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 0.0f);
        /* 自然滑行快于参考斜坡，禁止为追赶旧速而重新驱动。 */
        position_ms(12U, (uint16_t)sign);
        ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 0.0f);
        MockBsp_SetVbusVolts(25.0f);
        position_ms(10U, (uint16_t)sign);
        ASSERT_TRUE((float)sign * g_servo.iq_ref_applied <= 0.0f);
        position_ms(70U, 0U);
        ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
        position_ms(1U, (uint16_t)(sign * 2));
        position_ms(50U, 0U);
        ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
        position_ms(55U, 0U);
        ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled);
    }
}

static void test_position_unconnected_wrap_and_late_frames(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;
    position_ms(350U, 0U);
    ASSERT_TRUE(!Servo_Fault_HasAny() && !g_servo.can_session_active);
    g_mock_bsp.auto_adc_on_tick = true;
    ASSERT_TRUE(Servo_App_SetMode(SERVO_MODE_POSITION));
    MockBsp_SetTickMs(UINT32_MAX - 30U);
    ASSERT_TRUE(Servo_App_EnablePosition());
    g_mock_bsp.auto_adc_on_tick = false;
    position_ms(50U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    MockBsp_AdvanceMs(1U);
    ASSERT_TRUE(!Servo_App_SetPositionTarget(1U, 800, 0.0f));
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
    position_ms(249U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    MockBsp_AdvanceMs(1U);
    Servo_App_OnBusRx();
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_CAN_WDG);
}

static void test_position_fault_classes_and_freshness(void)
{
    static const uint32_t hard[] = {SERVO_FAULT_OCP_HW, SERVO_FAULT_ADC_ERR, SERVO_FAULT_INIT_FAIL,
                                    SERVO_FAULT_ENC_ERR, SERVO_FAULT_CALIB_FAIL};
    for (size_t k = 0U; k < sizeof(hard) / sizeof(hard[0]); k++)
    {
        ASSERT_TRUE(position_start());
        Servo_App_LatchFault(SERVO_FAULT_OVP);
        position_ms(6U, 0U);
        Servo_App_LatchFault(hard[k]);
        position_ms(7U, 1U);
        ASSERT_TRUE(!Servo_App_ResetFault(false, false));
        ASSERT_TRUE((g_servo.enc_total_counts == 100) && !g_servo.feedback_fresh);
        ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_OVP) && (g_servo.fault_mask & hard[k]));
    }
    ASSERT_TRUE(position_start());
    Servo_App_LatchFault(SERVO_FAULT_OCP_SW);
    MockBsp_SetVbusVolts(31.5f);
    position_ms(6U, 0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    MockBsp_SetVbusVolts(24.0f);
    position_ms(5U, 0U);
    g_mock_bsp.read_injected_ok = false;
    speed_test_tick(0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false));
    g_mock_bsp.read_injected_ok = true;
    speed_test_tick(0U);
    ASSERT_TRUE(!Servo_App_ResetFault(false, false)); /* 尚未完成新测速窗 */
    position_ms(2U, 0U);
    ASSERT_TRUE(Servo_App_ResetFault(false, false));
}

int main(void)
{
    RUN_TEST(test_position_anchor_sequence_and_reentry);
    RUN_TEST(test_position_watchdogs_and_stop_deadline);
    RUN_TEST(test_position_coast_and_reset);
    RUN_TEST(test_position_idle_gap_and_fault_gap);
    RUN_TEST(test_position_reset_hysteresis_and_races);
    RUN_TEST(test_position_debug_mutex_and_regen);
    RUN_TEST(test_position_regen_direction_and_speed_cap);
    RUN_TEST(test_position_quick_stop_braking);
    RUN_TEST(test_position_unconnected_wrap_and_late_frames);
    RUN_TEST(test_position_fault_classes_and_freshness);

    TEST_SUMMARY();
}
