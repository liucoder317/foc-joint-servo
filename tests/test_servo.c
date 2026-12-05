#include "test_mini.h"
#include "mock_bsp.h"
#include "board_cfg.h"
#include "servo_app.h"
#include "servo_fault.h"
#include "servo_scope.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(ServoScopeFrame_t) == 32, "ServoScopeFrame_t must be 32 bytes");
_Static_assert(BOARD_SCOPE_FRAMES == 256U, "Scope buffer must hold 256 frames");

static void test_board_cfg_static_invariants(void)
{
    ASSERT_TRUE(BOARD_VBUS_UVP_V < BOARD_VBUS_OVP_V);
    ASSERT_TRUE(BOARD_I_CMD_MAX_A < BOARD_OCP_SW_A);
    ASSERT_TRUE(BOARD_OCP_SW_A < BOARD_OCP_HW_A);
    ASSERT_TRUE(BOARD_STATIC_MAX_V <= BOARD_VF_MAX_VQ_V);
    ASSERT_TRUE((BOARD_PWM_D_MAX > 0.5f) && (BOARD_PWM_D_MAX < 1.0f));
    ASSERT_TRUE(BOARD_CALIB_MIN_LSB < BOARD_CALIB_MAX_LSB);
    ASSERT_FLOAT_NEAR(BOARD_I_SIGN, -1.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(BOARD_VBUS_DIV_RATIO, 26.0f, 1e-6f);
}

static void test_fault_first_fault_preservation_and_latch(void)
{
    MockBsp_Reset();
    Servo_Fault_Init();

    ASSERT_TRUE(!Servo_Fault_HasAny());
    ASSERT_TRUE(Servo_Fault_GetMask() == SERVO_FAULT_NONE);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_NONE);

    /* 忽略 NONE */
    Servo_Fault_Latch(SERVO_FAULT_NONE);
    ASSERT_TRUE(!Servo_Fault_HasAny());

    /* 先锁存软件过流，再叠加欠压与过压，首故障必须保持 OCP_SW */
    g_mock_bsp.moe_enabled = true;
    Servo_Fault_Latch(SERVO_FAULT_OCP_SW);
    ASSERT_TRUE(Servo_Fault_HasAny());
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.fault_led);
    ASSERT_TRUE(g_mock_bsp.emergency_disable_cnt == 1U);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_SW);
    ASSERT_TRUE(Servo_Fault_GetMask() == SERVO_FAULT_OCP_SW);

    Servo_Fault_Latch(SERVO_FAULT_UVP);
    Servo_Fault_Latch(SERVO_FAULT_OVP);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_SW);
    ASSERT_TRUE(Servo_Fault_GetMask() == (SERVO_FAULT_OCP_SW | SERVO_FAULT_UVP | SERVO_FAULT_OVP));
}

static void test_fault_sw_ocp_debounce_and_nan(void)
{
    MockBsp_Reset();
    Servo_Fault_Init();

    const float ok_i[3] = {0.5f, -0.5f, 0.0f};
    const float over_i[3] = {0.0f, -(BOARD_OCP_SW_A + 0.1f), 0.1f};
    const float nan_i[3] = {0.0f, NAN, 0.0f};

    /* 单帧越限后恢复：不应触发 */
    Servo_Fault_CheckSwOcp(over_i);
    ASSERT_TRUE(!Servo_Fault_HasAny());
    Servo_Fault_CheckSwOcp(ok_i);
    ASSERT_TRUE(!Servo_Fault_HasAny());

    /* 连续 2 帧越限：触发 OCP_SW */
    Servo_Fault_CheckSwOcp(over_i);
    ASSERT_TRUE(!Servo_Fault_HasAny());
    Servo_Fault_CheckSwOcp(over_i);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_SW);

    /* NaN 输入按故障安全计数并在连续 2 帧后锁存 */
    Servo_Fault_Init();
    Servo_Fault_CheckSwOcp(nan_i);
    ASSERT_TRUE(!Servo_Fault_HasAny());
    Servo_Fault_CheckSwOcp(nan_i);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OCP_SW);
}

static void test_fault_vbus_ovp_uvp_debounce_and_nan(void)
{
    MockBsp_Reset();
    Servo_Fault_Init();

    /* 4 次 OVP 后回到 24 V：消抖计数清零，不锁存 */
    for (uint32_t i = 0U; i < (BOARD_VBUS_FAULT_CNT - 1U); i++)
    {
        Servo_Fault_CheckVbus(BOARD_VBUS_OVP_V + 0.5f);
    }
    ASSERT_TRUE(!Servo_Fault_HasAny());
    Servo_Fault_CheckVbus(24.0f);
    ASSERT_TRUE(!Servo_Fault_HasAny());

    /* 连续 5 次 OVP：锁存 SERVO_FAULT_OVP */
    for (uint32_t i = 0U; i < BOARD_VBUS_FAULT_CNT; i++)
    {
        Servo_Fault_CheckVbus(BOARD_VBUS_OVP_V + 0.2f);
    }
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OVP);

    /* 连续 5 次 UVP：锁存 SERVO_FAULT_UVP */
    Servo_Fault_Init();
    for (uint32_t i = 0U; i < BOARD_VBUS_FAULT_CNT; i++)
    {
        Servo_Fault_CheckVbus(BOARD_VBUS_UVP_V - 0.2f);
    }
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_UVP);

    /* 非有限值立即锁存 SERVO_FAULT_ADC_ERR */
    Servo_Fault_Init();
    Servo_Fault_CheckVbus(NAN);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ADC_ERR);
}

static void test_scope_lifecycle_and_moe_export_gate(void)
{
    MockBsp_Reset();
    Servo_Scope_Init();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);

    /* 未录满不能导出 */
    ASSERT_TRUE(!Servo_Scope_StartExport());
    ASSERT_TRUE(Servo_Scope_Arm());
    ASSERT_TRUE(!Servo_Scope_Arm());
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);

    ServoScopeFrame_t frame;
    memset(&frame, 0, sizeof(frame));
    for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
    {
        frame.seq = i + 10U;
        frame.ia = 0.25f;
        frame.vbus = 24.0f;
        frame.du = 0.5f;
        frame.timing_ticks = 2500U;
        frame.flags = SERVO_SCOPE_FLAG_TIMING_VALID;
        Servo_Scope_CaptureFromIsr(&frame);
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    /* MOE == 1 时禁止启动导出 */
    g_mock_bsp.moe_enabled = true;
    ASSERT_TRUE(!Servo_Scope_StartExport());
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    /* MOE == 0 允许启动导出；若导出中突发 MOE == 1 必须立即中止并退回 SCOPE_FULL */
    g_mock_bsp.moe_enabled = false;
    ASSERT_TRUE(Servo_Scope_StartExport());
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_EXPORTING);

    bool finished = false;
    ASSERT_TRUE(Servo_Scope_PollExport(&finished));
    ASSERT_TRUE(!finished);

    g_mock_bsp.moe_enabled = true;
    ASSERT_TRUE(!Servo_Scope_PollExport(&finished));
    ASSERT_TRUE(finished);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    /* 恢复 MOE == 0 完成全量 256 行导出 */
    g_mock_bsp.moe_enabled = false;
    g_mock_bsp.uart_len = 0U;
    g_mock_bsp.uart_lines = 0U;
    memset(g_mock_bsp.uart_buf, 0, sizeof(g_mock_bsp.uart_buf));

    ASSERT_TRUE(Servo_Scope_StartExport());
    uint32_t guard = 0U;
    finished = false;
    while (!finished && (guard < 300U))
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&finished));
        guard++;
    }
    ASSERT_TRUE(finished);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);
    /* 1 行 CSV 表头 + 256 行数据 */
    ASSERT_TRUE(g_mock_bsp.uart_lines == (BOARD_SCOPE_FRAMES + 1U));
    ASSERT_TRUE(strncmp(g_mock_bsp.uart_buf, "seq,ia,ib,ic,vbus,theta_e,du,timing_ticks,flags\r\n", 49) == 0);
}

static void test_app_safe_powerup_enters_idle_moe_off(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;

    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_NONE);
    ASSERT_TRUE(g_servo.adc_irq_cnt >= BOARD_CALIB_SAMPLES);
    ASSERT_FLOAT_NEAR(g_servo.adc_offset[0], 2048.0f, 1e-3f);
}

static void test_app_calib_out_of_range_and_timeout(void)
{
    /* 1. 零偏越界 [1800, 2300] */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    MockBsp_SetPhaseCurrentRaw(1700U, 2048U, 2048U);
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_CALIB_FAIL);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 2. ADC 停摆导致校准超时 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = false;
    g_mock_bsp.tick_step_on_get = 50U;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_CALIB_FAIL);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
}

static void test_app_powerup_uvp_ovp_refuses_enable(void)
{
    /* 16 V 上电欠压拒开波 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    MockBsp_SetVbusVolts(16.0f);
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_UVP);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);

    /* 34 V 上电过压拒开波 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    MockBsp_SetVbusVolts(34.0f);
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OVP);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
}

static void test_app_idle_to_running_sequence_and_duty_clamp(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    /* 开波前预留非零电压指令，使能过程中必须先清零 */
    g_servo.vf_vq_cmd = 0.6f;
    g_servo.static_vd_cmd = 0.4f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();

    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.wait_uev_cnt >= 1U);
    ASSERT_TRUE(g_mock_bsp.prepare_pwm_cnt >= 1U);
    ASSERT_TRUE(g_mock_bsp.try_enable_moe_cnt >= 1U);
    ASSERT_FLOAT_NEAR(g_servo.vf_vq_cmd, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(g_servo.static_vd_cmd, 0.0f, 1e-6f);

    /* 关闭自动 ADC，验证极性反号 BOARD_I_SIGN 与 D_max 调制上限钳位 */
    g_mock_bsp.auto_adc_on_tick = false;
    MockBsp_SetPhaseCurrentRaw(2048U + 50U, 2048U, 2048U);
    g_servo.vf_vq_cmd = 1.0f;
    g_servo.vbus_v = 1.5f;
    Servo_App_OnAdcIrq();

    ASSERT_FLOAT_NEAR(g_servo.i_abc[0], -50.0f * BOARD_I_PER_LSB, 1e-4f);
    ASSERT_TRUE(g_servo.duty[0] <= (BOARD_PWM_D_MAX + 1e-6f));
    ASSERT_TRUE(g_servo.duty[1] <= (BOARD_PWM_D_MAX + 1e-6f));
    ASSERT_TRUE(g_servo.duty[2] <= (BOARD_PWM_D_MAX + 1e-6f));
    ASSERT_TRUE((g_servo.duty[0] >= BOARD_PWM_D_MAX - 1e-5f) ||
                (g_servo.duty[1] >= BOARD_PWM_D_MAX - 1e-5f) ||
                (g_servo.duty[2] >= BOARD_PWM_D_MAX - 1e-5f));
}

static void test_app_refuses_enable_during_scope_export(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;

    ASSERT_TRUE(Servo_Scope_Arm());
    for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(Servo_Scope_StartExport());
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_EXPORTING);

    /* 导出途中置位 pwm_enable_cmd 必须拒绝开波 */
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
}

static void test_app_break_irq_latches_ocp_hw_and_keeps_sampling(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();

    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.moe_enabled);

    g_mock_bsp.auto_adc_on_tick = false;
    Servo_App_OnBreakIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_servo.brk_irq_cnt == 1U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.disable_break_it_cnt == 1U);

    /* 断波不断采样：故障锁存下仍继续刷新 vbus_raw 与 adc_irq_cnt */
    uint32_t cnt_before = g_servo.adc_irq_cnt;
    MockBsp_SetVbusVolts(22.0f);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.adc_irq_cnt == (cnt_before + 1U));
    ASSERT_TRUE(g_servo.vbus_raw == g_mock_bsp.vbus_raw);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);

    /* 1 ms 慢环清掉 pwm_enable_cmd 且保持锁存 */
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
}

static void test_app_adc_stall_watchdog_5ms(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();

    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.moe_enabled);

    /* 停止 ADC 中断：先同步一次 1 ms 节拍快照，再推进 5 次 1 ms 慢环，触发 ADC_ERR 并断波 */
    g_mock_bsp.auto_adc_on_tick = false;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    for (uint32_t i = 0U; i < BOARD_VBUS_FAULT_CNT; i++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
}

int main(void)
{
    RUN_TEST(test_board_cfg_static_invariants);
    RUN_TEST(test_fault_first_fault_preservation_and_latch);
    RUN_TEST(test_fault_sw_ocp_debounce_and_nan);
    RUN_TEST(test_fault_vbus_ovp_uvp_debounce_and_nan);
    RUN_TEST(test_scope_lifecycle_and_moe_export_gate);
    RUN_TEST(test_app_safe_powerup_enters_idle_moe_off);
    RUN_TEST(test_app_calib_out_of_range_and_timeout);
    RUN_TEST(test_app_powerup_uvp_ovp_refuses_enable);
    RUN_TEST(test_app_idle_to_running_sequence_and_duty_clamp);
    RUN_TEST(test_app_refuses_enable_during_scope_export);
    RUN_TEST(test_app_break_irq_latches_ocp_hw_and_keeps_sampling);
    RUN_TEST(test_app_adc_stall_watchdog_5ms);

    TEST_SUMMARY();
}
