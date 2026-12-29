#include "test_servo_fixture.h"

static BspCan_Frame_t can_ctrl(uint8_t cmd)
{
    return (BspCan_Frame_t){.id = 0x301U, .dlc = 8U, .data = {cmd, 0U}};
}

static BspCan_Frame_t can_mode(void)
{
    BspCan_Frame_t frame = can_ctrl(MOTION_CAN_CTRL_SET_MODE);
    frame.data[1] = MOTION_CAN_FOC_MODE_POSITION;
    return frame;
}

static BspCan_Frame_t can_position(uint8_t seq, int32_t mrad)
{
    BspCan_Frame_t frame = {.id = 0x401U};
    const MotionCan_PosCmdFrame_t cmd = {.seq = seq, .target_pos_mrad = mrad};
    (void)MotionCan_EncodePosCmd(&cmd, frame.data, &frame.dlc);
    return frame;
}

static const BspCan_Frame_t can_safe = {.id = 0U, .dlc = 2U, .data = {2U, 0U}};

static const BspCan_Frame_t can_estop = {.id = 0U, .dlc = 2U, .data = {1U, 2U}};

static const BspCan_Frame_t can_heartbeat = {.id = 0x700U, .dlc = 2U, .data = {3U, 1U}};

static bool can_inject_poll(BspCan_Frame_t frame)
{
    if (!MockBsp_CanRx(frame))
    {
        return false;
    }
    Servo_App_Poll();
    return true;
}

static bool can_fixture(bool enable)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    const bool ok = can_inject_poll(can_mode()) && (g_servo.drive_mode == SERVO_MODE_POSITION) &&
                    (!enable || can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    g_mock_bsp.auto_adc_on_tick = false;
    return ok && (g_mock_bsp.moe_enabled == enable) && (g_servo.can_session_active == enable);
}

static void test_can_startup_and_disconnected_idle(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.can_init_ok = false;
    Servo_App_Init();
    ASSERT_TRUE(g_mock_bsp.can_init_count == 1U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_FAULT) && (g_servo.first_fault == SERVO_FAULT_INIT_FAIL));
    ASSERT_TRUE(!MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled && !Servo_App_ResetFault(false, false));
    ASSERT_TRUE((g_mock_bsp.can_emcy_count == 0U) && (g_mock_bsp.can_init_count == 1U));

    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE((g_mock_bsp.can_init_count == 1U) && (g_servo.state == SERVO_STATE_IDLE));
    g_mock_bsp.can_tx_busy = true; /* 无其他节点应答，发送邮箱持续忙 */
    position_ms(602U, 0U);
    ASSERT_TRUE(!g_servo.can_session_active && !Servo_Fault_HasAny() && !g_mock_bsp.moe_ever_enabled);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && (g_mock_bsp.can_feedback_count == 0U));
    g_mock_bsp.can_tx_busy = false;
    ASSERT_TRUE(can_inject_poll(can_heartbeat));
    ASSERT_TRUE((g_mock_bsp.can_count == 0U) && (g_mock_bsp.can_feedback_count == 1U));
    ASSERT_TRUE(!g_servo.can_session_active && (g_mock_bsp.can_feedback.id == MOTION_CAN_ID_TPDO1_FOC));
}

static void test_can_management_and_state_mapping(void)
{
    ASSERT_TRUE(can_fixture(false));
    ASSERT_TRUE(Servo_Can_GetState() == MOTION_CAN_STATE_IDLE);
    g_servo.state = SERVO_STATE_CALIBRATING;
    ASSERT_TRUE(Servo_Can_GetState() == MOTION_CAN_STATE_INIT);
    g_servo.state = SERVO_STATE_INIT;
    ASSERT_TRUE(Servo_Can_GetState() == MOTION_CAN_STATE_INIT);
    g_servo.state = SERVO_STATE_IDLE;
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Can_GetState() == MOTION_CAN_STATE_HOMING);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(!g_servo.can_session_active);

    ASSERT_TRUE(can_fixture(true));
    ASSERT_TRUE(Servo_Can_GetState() == MOTION_CAN_STATE_OP_ENABLED);
    position_ms(3U, 0U);
    ASSERT_TRUE(can_inject_poll(can_position(44U, 5000)) && g_servo.has_valid_seq);
    BspCan_Frame_t change = can_mode();
    change.data[1] = SERVO_MODE_SPEED;
    ASSERT_TRUE(can_inject_poll(change));
    ASSERT_TRUE(g_servo.accepted_drive_mode == SERVO_MODE_POSITION);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_QUICK_STOP)));
    ASSERT_TRUE((Servo_Can_GetState() == MOTION_CAN_STATE_QUICK_STOP) && !g_servo.has_valid_seq);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
    position_ms(51U, 0U);
    ASSERT_TRUE((Servo_Can_GetState() == MOTION_CAN_STATE_IDLE) && g_servo.can_session_active);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_DISABLE)) && !g_servo.can_session_active);
    g_mock_bsp.auto_adc_on_tick = true;
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)) && g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!g_servo.has_valid_seq);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_DISABLE)) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!g_servo.can_session_active);
}

static void can_queue_enable_and_position(void)
{
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(MockBsp_CanRx(can_position(7U, 5000)));
}

static void test_can_position_backlog_before_enable(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(!Servo_Enc_IsReady());
    /* 选模式帧出队后积压使能与旧目标，模拟 15 ms 种子窗口，首个新目标顺序戳回绕至 0。 */
    g_mock_bsp.can_order = UINT32_MAX - 3U;
    g_mock_bsp.can_pop_hook = can_queue_enable_and_position;
    ASSERT_TRUE(can_inject_poll(can_mode()));
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(Servo_Enc_IsReady() && g_mock_bsp.moe_enabled && (g_mock_bsp.can_count == 0U));
    position_ms(12U, 0U);
    ASSERT_TRUE(!g_servo.has_valid_seq && (g_servo.pos_ref_counts == 100));
    ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, 0.0f, 0.0f);
    ASSERT_TRUE(can_inject_poll(can_position(7U, 5000)) && g_servo.has_valid_seq);
    position_ms(12U, 0U);
    ASSERT_TRUE((g_servo.pos_ref_counts > 100) && (g_servo.speed_ramp_rpm > 0.0f));

    /* 同批管理帧必须照常受理。 */
    ASSERT_TRUE(can_fixture(false));
    g_mock_bsp.auto_adc_on_tick = true;
    can_queue_enable_and_position();
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_QUICK_STOP)));
    ASSERT_TRUE((g_servo.state == SERVO_STATE_QUICK_STOP) && g_mock_bsp.moe_enabled);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_DISABLE)));
    can_queue_enable_and_position();
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_DISABLE)));
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled && !g_servo.can_session_active);
}

static void test_can_fault_reset_before_first_mode(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !Servo_Enc_IsReady());
    ASSERT_TRUE(can_inject_poll(can_estop) && (g_servo.first_fault == SERVO_FAULT_ESTOP));
    position_ms(BOARD_RESET_VBUS_TICKS, 0U);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)) && Servo_Fault_HasAny());
    ASSERT_TRUE(can_inject_poll(can_safe));
    MockBsp_AdvanceMs(1U); /* 无新 ADC 样本，必须从头累计母线合格窗口。 */
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)) && Servo_Fault_HasAny());
    position_ms(BOARD_RESET_VBUS_TICKS - 1U, 0U);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)) && Servo_Fault_HasAny());
    position_ms(1U, 0U);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)));
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !Servo_Fault_HasAny() && !g_mock_bsp.moe_ever_enabled);
    ASSERT_TRUE(!Servo_Enc_IsReady() && !g_servo.can_session_active);
    g_mock_bsp.auto_adc_on_tick = true;
    ASSERT_TRUE(can_inject_poll(can_mode()) && Servo_Enc_IsReady());
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE((g_servo.state == SERVO_STATE_RUNNING) && g_mock_bsp.moe_enabled);

    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;
    Servo_App_LatchFault(SERVO_FAULT_OVERSPEED);
    position_ms(BOARD_RESET_VBUS_TICKS, 0U);
    ASSERT_TRUE(!Servo_Enc_IsReady() && !Servo_App_ResetFault(false, false));
}

static void test_can_local_speed_quick_stop(void)
{
    ASSERT_TRUE(speed_test_start());
    position_ms(3U, 0U);
    ASSERT_TRUE(!g_servo.can_session_active && g_servo.pwm_enable_cmd);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_QUICK_STOP)));
    ASSERT_TRUE((g_servo.state == SERVO_STATE_QUICK_STOP) && !g_servo.pwm_enable_cmd && g_mock_bsp.moe_enabled);
    position_ms(50U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
    g_servo.pwm_enable_cmd = 1U; /* 停稳同拍也不能积压重启。 */
    position_ms(1U, 0U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled && !g_servo.pwm_enable_cmd);
    ASSERT_TRUE(!g_servo.can_session_active && !Servo_Fault_HasAny());

    ASSERT_TRUE(speed_test_start());
    position_ms(10U, 1U);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_QUICK_STOP)));
    position_ms(3U, 1U);
    ASSERT_TRUE(g_servo.iq_ref_applied < 0.0f);
    position_ms(497U, 1U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_QUICK_STOP) && g_mock_bsp.moe_enabled);
    position_ms(1U, 1U);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_QUICK_STOP_TIMEOUT) && !g_mock_bsp.moe_enabled);
    Servo_App_QuickStop();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
}

static void test_can_quick_stop_homing_and_local_excitation(void)
{
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE((Servo_Can_GetState() == MOTION_CAN_STATE_HOMING) && g_mock_bsp.moe_enabled);
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_QUICK_STOP)));
    ASSERT_TRUE((Servo_Can_GetState() == MOTION_CAN_STATE_IDLE) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!Servo_ZeroCal_IsActive() && (g_servo.zero_cal_err == ZCAL_ERR_ABORTED) && !g_servo.pwm_enable_cmd);
    position_ms(2U, 0U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && !Servo_Fault_HasAny());

    for (uint8_t mode = SERVO_MODE_VF; mode <= SERVO_MODE_CURR_ROT; mode++)
    {
        ASSERT_TRUE(rotation_test_start(mode));
        ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_QUICK_STOP)));
        ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled && !g_servo.pwm_enable_cmd);
    }
}

static void test_can_position_sequence_and_timeouts(void)
{
    ASSERT_TRUE(can_fixture(true));
    ASSERT_TRUE(can_inject_poll(can_position(255U, 5000)) && g_servo.has_valid_seq);
    position_ms(10U, 0U);
    ASSERT_TRUE(g_servo.pos_ref_counts > 100);
    ASSERT_TRUE(can_inject_poll(can_position(0U, -5000)));
    position_ms(32U, 0U);
    ASSERT_TRUE(g_servo.pos_ref_counts < 100);
    ASSERT_TRUE(can_inject_poll(can_position(127U, -5000)));
    position_ms(50U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(MockBsp_CanRx(can_position(127U, 8000))); /* 重复 */
    ASSERT_TRUE(MockBsp_CanRx(can_position(255U, 8000))); /* 差值 128 */
    ASSERT_TRUE(MockBsp_CanRx(can_position(126U, 8000))); /* 过期 */
    BspCan_Frame_t bad = can_position(128U, 1000000);
    bad.dlc = 7U;
    ASSERT_TRUE(MockBsp_CanRx(bad));
    bad.dlc = 8U;
    bad.data[1] = 0x11U;
    ASSERT_TRUE(MockBsp_CanRx(bad));
    bad.data[1] = 0x10U;
    bad.data[2]++;
    ASSERT_TRUE(MockBsp_CanRx(bad));
    bad.data[2]--;
    bad.data[6] = 9U;
    ASSERT_TRUE(MockBsp_CanRx(bad));
    bad.data[6] = 0U;
    bad.id = 0x201U;
    ASSERT_TRUE(can_inject_poll(bad));
    position_ms(1U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_QUICK_STOP);
    position_ms(249U, 0U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && g_servo.can_session_active);
    position_ms(1U, 0U);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_CAN_WDG) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.can_emcy.data[0] == 0x0CU);
    position_ms(8U, 0U);
    /* 复位只能退到 IDLE，同批积压的使能与目标不得重启。 */
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)));
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(can_inject_poll(can_position(1U, 8000)));
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled && !g_servo.has_valid_seq);

    ASSERT_TRUE(can_fixture(true));
    for (uint8_t i = 0U; i < 5U; i++)
    {
        position_ms(100U, 0U);
        ASSERT_TRUE(can_inject_poll(can_heartbeat));
    }
    ASSERT_TRUE(g_servo.can_session_active && (g_servo.state == SERVO_STATE_IDLE));
}

static void test_can_safety_order_and_full_queue(void)
{
    ASSERT_TRUE(can_fixture(false));
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.can_order = UINT32_MAX - 1U;
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(can_inject_poll(can_safe)); /* 顺序戳从 UINT32_MAX 回绕到零 */
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_ever_enabled);
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(MockBsp_CanRx(can_position(1U, 4000)));
    ASSERT_TRUE(MockBsp_CanRx(can_safe));
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(g_mock_bsp.moe_enabled && !g_servo.has_valid_seq && (g_mock_bsp.request_moe_cnt == 1U));
    g_mock_bsp.auto_adc_on_tick = false;
    for (uint32_t i = 0U; i < BSP_CAN_RX_CAPACITY; i++)
    {
        ASSERT_TRUE(MockBsp_CanRx(can_heartbeat));
    }
    ASSERT_TRUE(!MockBsp_CanRx(can_heartbeat));
    ASSERT_TRUE(MockBsp_CanRx(can_estop));
    ASSERT_TRUE(BSP_Can_IsEstopActive());
    ASSERT_TRUE(can_inject_poll(can_safe));
    ASSERT_TRUE(!BSP_Can_IsEstopActive());
    ASSERT_TRUE((Servo_Can_GetState() == MOTION_CAN_STATE_FAULT_LATCHED) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ESTOP);
    ASSERT_TRUE((g_mock_bsp.can_emcy.data[0] == 0x0DU) && (g_mock_bsp.can_emcy.data[2] == 2U));
    ASSERT_TRUE(can_inject_poll(can_estop));
    position_ms(6U, 0U); /* 重复急停也会重建故障代次和复位稳定窗口 */
    ASSERT_TRUE(BSP_Can_IsEstopActive()); /* 读取安全槽不能解除急停请求 */
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)) && Servo_Fault_HasAny());
    ASSERT_TRUE(can_inject_poll(can_safe) && Servo_Fault_HasAny() && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)) && !Servo_Fault_HasAny());
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && (g_servo.state == SERVO_STATE_IDLE));
}

static void can_inject_safe_disable(void)
{
    (void)MockBsp_CanRx(can_safe);
}

static void test_can_safety_during_dispatch_and_precheck(void)
{
    ASSERT_TRUE(can_fixture(false));
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.can_pop_hook = can_inject_safe_disable;
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled && (g_servo.state == SERVO_STATE_IDLE));
    g_mock_bsp.set_duty_hook = can_inject_safe_disable;
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled && (g_servo.state == SERVO_STATE_IDLE));
    ASSERT_TRUE((g_mock_bsp.set_duty_hook == NULL) && (g_mock_bsp.request_moe_cnt == 0U));
    /* 安全事件到达前已积压的本地标定也不能在同一拍开波。 */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    ASSERT_TRUE(can_inject_poll(can_safe));
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled && (g_servo.state == SERVO_STATE_IDLE));
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)) && g_mock_bsp.moe_enabled);
    g_mock_bsp.can_events.rf0l = true;
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled && (g_servo.first_fault == SERVO_FAULT_CAN_RF0L));
}

static void test_can_invalid_frame_preserves_sequence_and_limits(void)
{
    ASSERT_TRUE(can_fixture(true));
    ASSERT_TRUE(can_inject_poll(can_position(10U, 153)));
    BspCan_Frame_t bad = can_position(11U, -2000);
    bad.data[1] = 0x20U;
    ASSERT_TRUE(can_inject_poll(bad));
    BspCan_Frame_t good = can_position(11U, 5000);
    good.data[6] = 10U; /* 0.10 rad/s */
    ASSERT_TRUE(can_inject_poll(good));
    position_ms(48U, 0U);
    ASSERT_TRUE((g_servo.pos_ref_counts > 100) && (g_servo.pos_ref_counts <= 104));
    ASSERT_TRUE((g_servo.speed_ramp_rpm > 0.0f) && (g_servo.speed_ramp_rpm < 0.96f));
    BspCan_Frame_t malformed = can_ctrl(MOTION_CAN_CTRL_DISABLE);
    malformed.data[7] = 1U;
    ASSERT_TRUE(can_inject_poll(malformed));
    ASSERT_TRUE(g_mock_bsp.moe_enabled);
    position_ms(252U, 0U);
    malformed = can_heartbeat;
    malformed.data[0] = 6U;
    ASSERT_TRUE(can_inject_poll(malformed));
    MockBsp_AdvanceMs(1U);
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)));
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(can_inject_poll(can_heartbeat));
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_CAN_WDG) && !g_mock_bsp.moe_enabled);
}

static void second_ocp_sample(void)
{
    speed_test_tick(0U);
    MockBsp_SetPhaseCurrentRaw(2048U, 2048U, 2048U);
}

static void test_rf0l_at_fault_exit(void)
{
    /* 对照组仅有软件过流；其余分别在软件锁存、硬件待处理、事件出队后抢占。 */
    for (unsigned phase = 0U; phase < 4U; ++phase)
    {
        ASSERT_TRUE(can_fixture(true));
        const uint16_t offset = (uint16_t)((BOARD_OCP_SW_A + 0.2f) / BOARD_I_PER_LSB);
        MockBsp_SetPhaseCurrentRaw(2048U + offset, 2048U - offset, 2048U);
        speed_test_tick(0U);
        ASSERT_TRUE(g_mock_bsp.moe_enabled && !Servo_Fault_HasAny());
        g_mock_bsp.can_events.rf0l = (phase == 1U || phase == 3U);
        g_mock_bsp.can_rf0l_pending = (phase == 2U);
        if (phase == 3U) g_mock_bsp.can_take_hook = second_ocp_sample;
        else second_ocp_sample();
        if (phase == 2U)
        {
            g_mock_bsp.can_rf0l_pending = false;
            g_mock_bsp.can_events.rf0l = true;
        }
        Servo_App_Poll();
        ASSERT_TRUE(!g_mock_bsp.can_take_hook && !g_mock_bsp.moe_enabled && !g_servo.can_session_active);
        ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_SW && g_servo.state == SERVO_STATE_FAULT);
        const uint32_t expected = SERVO_FAULT_OCP_SW | (phase ? SERVO_FAULT_CAN_RF0L : 0U);
        ASSERT_TRUE(g_servo.fault_mask == expected && Servo_Fault_GetMask() == expected);
        ASSERT_TRUE(Servo_Fault_GetGeneration() == (phase ? 2U : 1U));
        position_ms(BOARD_RESET_VBUS_TICKS + 3U, 0U);
        ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)));
        ASSERT_TRUE(!g_mock_bsp.moe_enabled && g_servo.fault_mask == (phase ? expected : 0U));
    }
}

static void test_rf0l_at_session_release(void)
{
    ASSERT_TRUE(can_fixture(true));
    position_ms(103U, 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE && g_servo.can_session_active);
    g_mock_bsp.can_rf0l_pending = true;
    Servo_App_Disable();
    ASSERT_TRUE(!g_servo.can_session_active && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_CAN_RF0L && g_servo.state == SERVO_STATE_FAULT);
}

static void test_can_rf0l_and_bus_off_recovery(void)
{
    ASSERT_TRUE(can_fixture(false));
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.can_events.rf0l = true;
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE(!Servo_Fault_HasAny() && !g_mock_bsp.moe_ever_enabled && (g_servo.state == SERVO_STATE_IDLE));
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)) && g_mock_bsp.moe_enabled);
    ASSERT_TRUE(can_fixture(true));
    position_ms(103U, 0U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && g_servo.can_session_active);
    g_mock_bsp.can_events.rf0l = true;
    ASSERT_TRUE(can_inject_poll(can_safe));
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_CAN_RF0L) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE((g_mock_bsp.can_emcy.data[0] == 0xFFU) && (g_mock_bsp.can_emcy.data[3] != 0U));
    ASSERT_TRUE(can_fixture(true));
    g_mock_bsp.can_bus_off = true;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_CAN_BUS_OFF) && !g_mock_bsp.moe_enabled);
    position_ms(200U, 0U);
    ASSERT_TRUE(g_mock_bsp.can_recoveries == 0U);
    position_ms(1U, 0U);
    ASSERT_TRUE(g_mock_bsp.can_recoveries == 1U);
    position_ms(200U, 0U);
    ASSERT_TRUE(g_mock_bsp.can_recoveries == 1U);
    position_ms(1U, 0U);
    ASSERT_TRUE(g_mock_bsp.can_recoveries == 2U);
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)));
    ASSERT_TRUE(MockBsp_CanRx(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    g_mock_bsp.can_bus_off = false;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.state == SERVO_STATE_FAULT) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE((g_mock_bsp.can_emcy.data[0] == 0x0EU) && (g_mock_bsp.can_emcy_count == 1U));
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)));
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled);
}

static void test_can_feedback_emcy_and_hard_fault(void)
{
    ASSERT_TRUE(can_fixture(true));
    position_ms(5U, 0U);
    const uint32_t sent = g_mock_bsp.can_feedback_count;
    position_ms(4U, 0U);
    ASSERT_TRUE(g_mock_bsp.can_feedback_count == sent);
    position_ms(1U, 0U);
    ASSERT_TRUE(g_mock_bsp.can_feedback_count == sent + 1U);
    MotionCan_FocFeedbackFrame_t fb;
    ASSERT_TRUE(MotionCan_DecodeFocFeedback(g_mock_bsp.can_feedback.data, g_mock_bsp.can_feedback.dlc, &fb) == MOTION_CAN_OK);
    ASSERT_TRUE((fb.pos_mrad == 153) && (fb.state == MOTION_CAN_STATE_OP_ENABLED));
    g_mock_bsp.can_tx_busy = true;
    position_ms(80U, 16U);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_OVERSPEED) && (g_mock_bsp.can_emcy_count == 0U));
    g_mock_bsp.can_tx_busy = false;
    position_ms(5U, 16U);
    ASSERT_TRUE((g_mock_bsp.can_emcy_count == 1U) && (g_mock_bsp.can_emcy.data[0] == 0x0FU));
    ASSERT_TRUE(MotionCan_DecodeFocFeedback(g_mock_bsp.can_feedback.data, g_mock_bsp.can_feedback.dlc, &fb) == MOTION_CAN_OK);
    ASSERT_TRUE((fb.pos_mrad == INT16_MAX) && (fb.vel_crad_s == INT16_MAX) && (fb.fault_code == 0x0FU));
    position_ms(180U, (uint16_t)-16);
    ASSERT_TRUE(MotionCan_DecodeFocFeedback(g_mock_bsp.can_feedback.data, g_mock_bsp.can_feedback.dlc, &fb) == MOTION_CAN_OK);
    ASSERT_TRUE((fb.pos_mrad == INT16_MIN) && (fb.vel_crad_s == INT16_MIN));
    Servo_App_OnBreakIrq();
    position_ms(60U, 0U);
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_FAULT_RESET)));
    ASSERT_TRUE(can_inject_poll(can_ctrl(MOTION_CAN_CTRL_ENABLE)));
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_OVERSPEED) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE((g_mock_bsp.can_emcy_count == 2U) && (g_mock_bsp.can_emcy.data[0] == 1U));
    /* 新硬件故障活动码与本机首故障分开保留。 */
    ASSERT_TRUE(g_mock_bsp.can_feedback.data[1] == MOTION_CAN_FAULT_OCP_HW);
}

int main(void)
{
    RUN_TEST(test_can_startup_and_disconnected_idle);
    RUN_TEST(test_can_management_and_state_mapping);
    RUN_TEST(test_can_position_backlog_before_enable);
    RUN_TEST(test_can_fault_reset_before_first_mode);
    RUN_TEST(test_can_local_speed_quick_stop);
    RUN_TEST(test_can_quick_stop_homing_and_local_excitation);
    RUN_TEST(test_can_position_sequence_and_timeouts);
    RUN_TEST(test_can_safety_order_and_full_queue);
    RUN_TEST(test_can_safety_during_dispatch_and_precheck);
    RUN_TEST(test_can_invalid_frame_preserves_sequence_and_limits);
    RUN_TEST(test_can_rf0l_and_bus_off_recovery);
    RUN_TEST(test_rf0l_at_session_release);
    RUN_TEST(test_rf0l_at_fault_exit);
    RUN_TEST(test_can_feedback_emcy_and_hard_fault);

    TEST_SUMMARY();
}
