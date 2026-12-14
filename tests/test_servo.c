#include "test_mini.h"
#include "mock_bsp.h"
#include "board_cfg.h"
#include "servo_app.h"
#include "servo_enc.h"
#include "servo_fault.h"
#include "servo_scope.h"
#include "servo_zero_cal.h"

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
        frame.id_meas = 0.25f;
        frame.vbus = 24.0f;
        frame.vd_eff = 0.5f;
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
    ASSERT_TRUE(strncmp(g_mock_bsp.uart_buf,
                        "seq,id_ref,id_meas,iq_meas,vd_req,vd_eff,vbus,timing_ticks,flags\r\n",
                        65) == 0);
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
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt >= 1U);
    ASSERT_TRUE(g_mock_bsp.request_moe_under_primask);
    ASSERT_TRUE(g_mock_bsp.wait_moe_ready_cnt >= 1U);
    ASSERT_FLOAT_NEAR(g_servo.vf_vq_cmd, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(g_servo.static_vd_cmd, 0.0f, 1e-6f);

    /* 关闭自动 ADC，验证极性反号 BOARD_I_SIGN 与 D_max 调制上限钳位（改指令后经 Poll 发布双缓冲快照） */
    g_mock_bsp.auto_adc_on_tick = false;
    MockBsp_SetPhaseCurrentRaw(2048U + 50U, 2048U, 2048U);
    g_servo.vf_vq_cmd = 1.0f;
    g_servo.vbus_v = 1.5f;
    Servo_App_Poll();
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

static void test_app_curr_lock_debug_vlim_and_sat(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 第一拍先完成模式同步，再刻意压低独立调试电压上限至 0.35 V（经 Poll 发布双缓冲快照）测试饱和 */
    g_mock_bsp.auto_adc_on_tick = false;
    Servo_App_OnAdcIrq();
    g_servo.curr_v_debug_max = 0.35f;
    g_servo.id_ref_cmd = 2.0f;
    g_servo.iq_ref_cmd = 0.0f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();

    /* kp=0.251 * 2.0 + ki=723 * 2.0 * 50us ≈ 0.574 V > 0.35 V，必须被压到 0.35 V 并置位 pi_sat */
    ASSERT_TRUE(g_servo.pi_sat == 1U);
    ASSERT_TRUE(g_servo.vd_req > 0.50f);
    ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.35f, 1e-4f);
    ASSERT_TRUE(g_servo.duty[0] <= (BOARD_PWM_D_MAX + 1e-6f));

    /* 非零正电流反馈、零参考 -> 控制器必须输出负电压（防反馈极性反转回归） */
    g_servo.curr_v_debug_max = 2.0f;
    g_servo.id_ref_cmd = 0.0f;
    g_servo.iq_ref_cmd = 0.0f;
    Servo_App_Poll();
    /* BOARD_I_SIGN = -1.0f，所以 raw < 2048 对应正电流（2048 - 46 ≈ +1.01 A） */
    MockBsp_SetPhaseCurrentRaw(2002U, 2071U, 2071U);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.id_meas > 0.8f);
    ASSERT_TRUE(g_servo.vd_eff < -0.1f);

    /* 同拍瞬时母线跌压（仅改 vbus_raw 不跑 1 ms 滤波）：v_lim 必须受瞬时 vbus_now 约束 */
    MockBsp_SetPhaseCurrentRaw(2048U, 2048U, 2048U);
    g_servo.curr_v_debug_max = 11.0f;
    g_servo.id_ref_cmd = 3.0f; /* 超 2.2 A，应被限幅到 2.2 A */
    g_servo.curr_kp_cmd = 5.0f;
    Servo_App_Poll();
    MockBsp_SetVbusVolts(10.0f); /* 10 / sqrt(3) * 0.8 ≈ 4.619 V，远低于滤波后的 24 V */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.pi_sat == 1U);
    ASSERT_FLOAT_NEAR(g_servo.vd_eff, 10.0f * 0.577350269f * 0.8f, 0.05f);
}

static void test_app_curr_lock_step_trigger_and_reset_on_stop(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 先运行一拍并给非零 q 轴电流积累 q 轴积分，再触发确定性阶跃（目标 +1.0 A） */
    g_mock_bsp.auto_adc_on_tick = false;
    Servo_App_OnAdcIrq();
    g_servo.iq_ref_cmd = 0.5f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    g_servo.iq_ref_cmd = 0.0f;

    g_servo.step_id_target = 1.0f;
    g_servo.step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.step_trigger_cmd == 0U);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);

    /* 严格验证完整 32 帧前导（索引 0..31）期间输出保持 0 V，且 ISR 不篡改 g_servo.id_ref_cmd */
    for (uint32_t i = 0U; i < BOARD_STEP_PRE_FRAMES; i++)
    {
        Servo_App_OnAdcIrq();
        ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 1e-6f);
        ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 1e-6f);
    }

    /* 第 33 拍（索引 32）精准打阶跃至 +1.0 A（ISR 私有覆写，不违反单写者修改 g_servo.id_ref_cmd） */
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 1e-6f);
    ASSERT_TRUE(g_servo.vd_eff > 0.20f);

    /* 补齐剩余帧录满 256 帧（32 前导 + 224 阶跃） */
    for (uint32_t i = BOARD_STEP_PRE_FRAMES + 1U; i < BOARD_SCOPE_FRAMES; i++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    /* 停机回 IDLE 必须清零电流指令、电压遥测和 d/q 两轴积分 */
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_cmd, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 0.0f);
    ASSERT_TRUE(g_servo.pi_sat == 0U);

    /* 重新开波后第一拍给 0 A 指令，若 d/q 两轴旧积分均已清空则三相占空比必须严格为 0.5 */
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 1e-6f);
    ASSERT_FLOAT_NEAR(g_servo.duty[0], 0.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(g_servo.duty[1], 0.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(g_servo.duty[2], 0.5f, 1e-5f);
}

static void test_app_curr_lock_fault_clears_state_and_scope_tracks_fresh_current(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();

    /* 积累两轴积分并启动阶跃倒计时，随后注入 Break 故障 */
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.id_ref_cmd = 1.0f;
    g_servo.iq_ref_cmd = 0.5f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    g_servo.step_id_target = 1.0f;
    g_servo.step_trigger_cmd = 1U;
    Servo_App_Poll();

    g_mock_bsp.moe_enabled = false;
    Servo_App_OnBreakIrq();

    /* 严格单写者边界：Break ISR 只封波、锁故障并置 s_cmd_reset_req（绝不触碰 g_servo.*_cmd）；
       随后 20 kHz ISR 立即清零输出遥测且不消费旧指令，主循环 Poll 完成最终目标清零与安全零快照发布 */
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 1.0f, 0.0f);
    MockBsp_SetPhaseCurrentRaw(2020U, 2062U, 2062U); /* +0.615 A 左右 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.id_meas > 0.5f);
    ASSERT_FLOAT_NEAR(g_servo.vd_req, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 0.0f);
    ASSERT_TRUE(g_servo.pi_sat == 0U);

    Servo_App_Poll();
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_cmd, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.vd_req, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 0.0f);
    ASSERT_TRUE(g_servo.pi_sat == 0U);

    /* 场景 2：ADC 停摆故障（纯慢环 1ms Poll 触发，不再有后续 ADC ISR）同样必须完整清零闭环状态 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    Servo_App_OnAdcIrq();

    g_servo.id_ref_cmd = 1.0f;
    g_servo.iq_ref_cmd = 0.5f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    g_servo.step_id_target = 1.0f;
    g_servo.step_trigger_cmd = 1U;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.vd_eff > 0.1f);

    /* 停止 ADC 中断，仅推进 1 ms Poll 直至 5 ms ADC_ERR 看门狗触发 */
    g_mock_bsp.auto_adc_on_tick = false;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    for (uint32_t ms = 0U; ms < BOARD_VBUS_FAULT_CNT; ++ms)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_cmd, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.vd_req, 0.0f, 0.0f);
    ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 0.0f);
    ASSERT_TRUE(g_servo.pi_sat == 0U);
}

static void test_app_break_preempts_try_enable_moe_preserves_fault(void)
{
    /* 场景 1：Break 抢占发生在进入 BASEPRI 后、进入 PRIMASK 置 MOE 前，必须零次置位 MOE */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    g_mock_bsp.inject_break_on_enter_critical = true;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();

    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 0U);
    ASSERT_TRUE(!g_mock_bsp.moe_ever_enabled);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.critical_enter_cnt == g_mock_bsp.critical_exit_cnt);
    ASSERT_TRUE(g_mock_bsp.fault_critical_enter_cnt == g_mock_bsp.fault_critical_exit_cnt);

    /* 场景 2：RequestMoe 须在 PRIMASK 内执行；WaitMoeReady 期间被 Break 抢占，绝不覆写 FAULT 且不混入 INIT_FAIL */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    g_mock_bsp.inject_break_on_wait_moe_ready = true;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();

    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 1U);
    ASSERT_TRUE(g_mock_bsp.request_moe_under_primask);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.critical_enter_cnt == g_mock_bsp.critical_exit_cnt);
    ASSERT_TRUE(g_mock_bsp.fault_critical_enter_cnt == g_mock_bsp.fault_critical_exit_cnt);

    /* 场景 3：RequestMoe 在 PRIMASK 内预检或写后即时复检命中 BIF/COMP 返回 TRIPPED，须跳过 WaitMoeReady 并立即锁存 OCP_HW */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    g_mock_bsp.moe_status = BSP_MOE_TRIPPED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();

    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 1U);
    ASSERT_TRUE(g_mock_bsp.request_moe_under_primask);
    ASSERT_TRUE(g_mock_bsp.wait_moe_ready_cnt == 0U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_mock_bsp.critical_enter_cnt == g_mock_bsp.critical_exit_cnt);
    ASSERT_TRUE(g_mock_bsp.fault_critical_enter_cnt == g_mock_bsp.fault_critical_exit_cnt);
}

static void test_app_stack_watermark_telemetry_monotonic(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.stack_size_bytes = 2048U;
    g_mock_bsp.stack_used_peak_bytes = 640U;
    Servo_App_Init();

    ASSERT_TRUE(g_servo.stack_size_bytes == 2048U);
    ASSERT_TRUE(g_servo.stack_peak_bytes == 640U);
    ASSERT_FLOAT_NEAR(g_servo.stack_peak_pct, 31.25f, 1e-3f);

    /* 1 ms 慢环刷新到更高峰值 */
    g_mock_bsp.stack_used_peak_bytes = 1024U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.stack_peak_bytes == 1024U);
    ASSERT_FLOAT_NEAR(g_servo.stack_peak_pct, 50.0f, 1e-3f);

    /* 若扫描返回更小值，历史峰值仍保持单调不回落 */
    g_mock_bsp.stack_used_peak_bytes = 400U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.stack_peak_bytes == 1024U);
    ASSERT_FLOAT_NEAR(g_servo.stack_peak_pct, 50.0f, 1e-3f);
}

static void test_app_curr_lock_deadtime_comp_duty_shift_and_clamp(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    /* 用 auto_adc_on_tick=true 走完开波预检，再关掉手动逐拍步进 */
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 注入三相稳态电流：BOARD_I_SIGN = -1，raw 低于零偏 2048 表示正相电流 */
    /* Ia ≈ +0.5 A, Ib ≈ -0.25 A, Ic ≈ -0.25 A（全部远高于 BOARD_DEADTIME_I_THRESH_A=0.08 A） */
    const uint16_t delta_u = (uint16_t)(0.5f / BOARD_I_PER_LSB + 0.5f);
    const uint16_t delta_vw = (uint16_t)(0.25f / BOARD_I_PER_LSB + 0.5f);
    MockBsp_SetPhaseCurrentRaw((uint16_t)(2048U - delta_u),
                               (uint16_t)(2048U + delta_vw),
                               (uint16_t)(2048U + delta_vw));
    MockBsp_SetVbusVolts(24.0f);

    /* 令 Kp=Ki=0 消除 PI 输出，纯净检验死区前馈对占空比的影响（每次改指令经 Poll 发布快照） */
    g_servo.curr_kp_cmd = 0.0f;
    g_servo.curr_ki_cmd = 0.0f;
    g_servo.id_ref_cmd = 0.0f;
    g_servo.iq_ref_cmd = 0.0f;
    g_servo.deadtime_v_cmd = 0.24f;
    Servo_App_Poll();
    /* 即使实测电流存在非零噪声，指令电流为 0 时前馈输出须严格为 0（防零点负阻正反馈自激） */
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[0], 0.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[1], 0.5f, 1e-5f);
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[2], 0.5f, 1e-5f);

    /* 设定指令电流 id_ref = +0.5 A（ia_ref=+0.5, ib_ref=ic_ref=-0.25，均高于 0.08 A 阈值） */
    g_servo.id_ref_cmd = 0.5f;
    g_servo.deadtime_v_cmd = 0.0f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    const float base_du = g_mock_bsp.last_duty[0];
    const float base_dv = g_mock_bsp.last_duty[1];
    const float base_dw = g_mock_bsp.last_duty[2];
    ASSERT_FLOAT_NEAR(base_du, 0.5f, 1e-4f);

    /* 开启单相死区补偿 0.24 V @ 24 V => U 相 +0.01，V/W 相 -0.01 */
    g_servo.deadtime_v_cmd = 0.24f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[0] - base_du, 0.01f, 5e-4f);
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[1] - base_dv, -0.01f, 5e-4f);
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[2] - base_dw, -0.01f, 5e-4f);

    /* 超限输入 10.0 V 须被硬限幅在 BOARD_DEADTIME_V_MAX (0.50 V => 0.50/24 = 0.020833) */
    g_servo.deadtime_v_cmd = 10.0f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[0] - base_du, BOARD_DEADTIME_V_MAX / 24.0f, 5e-4f);

    /* NaN / 负值输入回退为关闭补偿 */
    g_servo.deadtime_v_cmd = NAN;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_mock_bsp.last_duty[0], base_du, 1e-5f);
}

static void test_app_fra_sweep_lifecycle_and_safe_export_gate(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 1. 触发 fra_cmd = 1 启动 14 频点全自动扫频（设纯比例 Kp=1, Ki=0，便于验证完成末拍立即归零） */
    g_servo.curr_kp_cmd = 1.0f;
    g_servo.curr_ki_cmd = 0.0f;
    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_cmd == 0U);

    /* 驱动 20 kHz 快环直至全部 14 频点扫频完成（精确 16791 拍），同时核查完成当拍 vd_req 立即归零 */
    uint32_t guard = 0U;
    bool saw_done_tick_zero = false;
    while ((g_servo.fra_state != 2U) && (guard < 25000U))
    {
        Servo_App_OnAdcIrq();
        guard++;
        if (guard == 16791U)
        {
            saw_done_tick_zero = (fabsf(g_servo.vd_req) < 1e-6f);
        }
        if ((guard % 200U) == 0U)
        {
            MockBsp_AdvanceMs(1U);
            Servo_App_Poll();
        }
    }
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_state == 2U);
    ASSERT_TRUE(g_servo.fra_progress == 14U);
    ASSERT_TRUE(saw_done_tick_zero);
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 0.0f);

    /* 同步录满 256 帧 Scope，用于验证 FRA 导出期间对 scope_cmd=2 的反向互斥 */
    g_servo.scope_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < BOARD_SCOPE_FRAMES; k++)
    {
        Servo_App_OnAdcIrq();
    }
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.scope_state == SCOPE_FULL);

    /* 2. MOE=1 开波态严禁导出 FRA CSV */
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_export_ok == 0U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 0U);

    /* 3. 安全封波回 IDLE 后启动 FRA 导出；导出中途发 scope_cmd=2 必须被拒绝且不交错 CSV */
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    g_servo.fra_cmd = 2U;
    Servo_App_Poll(); /* 发 FRA 表头，进入 s_fra_exporting */
    g_servo.scope_cmd = 2U;
    Servo_App_Poll(); /* 反向互斥应拒绝录波导出 */
    ASSERT_TRUE(g_servo.scope_export_ok == 0U);
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    for (uint32_t i = 0U; i < 20U; i++)
    {
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.fra_export_ok == 1U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 15U);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "freq_hz,samples,ref_sin,ref_cos,meas_sin,meas_cos") != NULL);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "seq,id_ref,id_meas") == NULL);
}

static void test_app_fra_aborts_on_adc_miss_and_timing_overrun(void)
{
    /* 场景 1：扫频中途发生 1 次 ADC 配对丢失，立即中止 FRA 并拒绝导出 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t i = 0U; i < 50U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    g_mock_bsp.read_injected_ok = false;
    Servo_App_OnAdcIrq();
    g_mock_bsp.read_injected_ok = true;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.adc_pair_miss_cnt == 1U);
    ASSERT_TRUE(g_servo.fra_state == 0U); /* FOC_FRA_IDLE (aborted) */
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 0.0f);

    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_export_ok == 0U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 0U);

    /* 场景 2：扫频中途发生 1 次快环耗时超时，立即中止 FRA 并拒绝导出 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t i = 0U; i < 50U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    g_mock_bsp.timing_valid = false;
    Servo_App_OnAdcIrq();
    g_mock_bsp.timing_valid = true;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.timing_overrun_cnt == 1U);
    ASSERT_TRUE(g_servo.fra_state == 0U); /* FOC_FRA_IDLE (aborted) */
    ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 0.0f);

    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_export_ok == 0U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 0U);
}

static void test_app_fra_break_preempt_on_last_tick_cannot_export_done(void)
{
    /* 场景 1：末拍 FOC_Fra_Step 刚写入 DONE、进入 PRIMASK 交接前瞬间被 Break(优先级 0) 抢占，
       Break 中止不得被 DONE 覆写，且后续严禁导出 FRA CSV */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_servo.fra_cmd = 1U;
    Servo_App_Poll();

    /* 推进 16790 拍到达 14 频点扫频的最后一拍之前，再武装 Break 抢占钩子执行第 16791 拍 */
    for (uint32_t i = 0U; i < 16790U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_mock_bsp.inject_break_before_fault_critical = true;
    Servo_App_OnAdcIrq();

    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_servo.fra_state == 0U); /* 必须保持 FOC_FRA_IDLE，不得被 DONE 覆写 */
    ASSERT_TRUE(g_servo.fra_progress == 0U);

    g_mock_bsp.moe_enabled = false;
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_export_ok == 0U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 0U);

    /* 场景 2：扫频已正常 DONE 后发生 Break 硬件过流故障，同样必须作废结果并拒绝导出 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t i = 0U; i < 16791U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_state == 2U); /* 正常 DONE */

    Servo_App_OnBreakIrq();
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.fra_state == 0U); /* 故障作废为 IDLE */

    g_mock_bsp.moe_enabled = false;
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_export_ok == 0U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 0U);

    /* 场景 3：FRA 正常完成后开始分片导出，发送表头和首行后中途注入 Break 故障，
       必须立即中止续传、不得发满剩余行，且 fra_export_ok 必须为 0 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t i = 0U; i < 16791U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    g_servo.pwm_enable_cmd = 0U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.fra_state == 2U);

    g_servo.fra_cmd = 2U;
    Servo_App_Poll(); /* 发送表头 + 第 1 行 */
    ASSERT_TRUE(g_mock_bsp.uart_lines == 2U);

    Servo_App_OnBreakIrq();
    MockBsp_AdvanceMs(1U);
    for (uint32_t i = 0U; i < 20U; i++)
    {
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.fra_state == 0U);
    ASSERT_TRUE(g_servo.fra_export_ok == 0U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 2U); /* 故障后绝不继续发剩余 13 行 */

    /* 场景 4：在最后一行（第 15 行）BSP_Uart_WriteBlocking 阻塞发送内部注入 Break 故障，
       发送返回后必须原子复核并置 fra_export_ok == 0，绝不得报告导出成功 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t i = 0U; i < 16791U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    g_servo.pwm_enable_cmd = 0U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.fra_state == 2U);

    g_mock_bsp.inject_break_on_uart_line = 15U;
    g_servo.fra_cmd = 2U;
    for (uint32_t i = 0U; i < 20U; i++)
    {
        Servo_App_Poll();
    }
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_TRUE(g_servo.fra_state == 0U);
    ASSERT_TRUE(g_servo.fra_export_ok == 0U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == 15U);
}

static void test_app_m41_encoder_telemetry_and_moe_spi_gate(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_abz_cnt = 1024U;
    g_mock_bsp.enc_z_pin = true;
    g_mock_bsp.enc_spi_raw = 0x4321U;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.enc_init_ok == 1U);
    ASSERT_TRUE(g_servo.enc_abz_cnt == 1024U);
    ASSERT_TRUE(g_servo.enc_z_pin == 1U);

    /* IDLE (MOE=0) 下每 10 ms 采一次 SPI，同步更新 ABZ 与 Z */
    g_mock_bsp.enc_abz_cnt = 4096U;
    g_mock_bsp.enc_z_pin = false;
    g_mock_bsp.enc_spi_raw = 0xABCDU;
    for (uint32_t ms = 0U; ms < 10U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.enc_abz_cnt == 4096U);
    ASSERT_TRUE(g_servo.enc_z_pin == 0U);
    ASSERT_TRUE(g_servo.enc_spi_ok == 1U);
    ASSERT_TRUE(g_servo.enc_spi_raw == 0xABCDU);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == 1U);
    ASSERT_TRUE(!g_mock_bsp.enc_spi_called_while_moe);

    /* 开波进入 RUNNING (MOE=1) 后：ABZ 仍刷新，但严禁调用 SPI 读帧 */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_VF;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.moe_enabled);

    g_mock_bsp.enc_abz_cnt = 8192U;
    for (uint32_t ms = 0U; ms < 25U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.enc_abz_cnt == 8192U);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == 1U);
    ASSERT_TRUE(!g_mock_bsp.enc_spi_called_while_moe);
}

static void test_app_m41_encoder_failure_paths_and_fault_spi_gate(void)
{
    /* 1. 编码器初始化失败不得阻断 VF / CURR_LOCK 启动（P0-1 + M4.1 P2 #4） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_init_ok = false;
    Servo_App_Init();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.enc_init_ok == 0U);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == 0U);

    /* 2. IDLE 下 SPI 读帧失败累计错误计数；进入 FAULT 后（即使 MOE=0）严禁再读 SPI（M4.1 P2 #3 & #4） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_ok = false;
    Servo_App_Init();
    for (uint32_t ms = 0U; ms < 10U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.enc_spi_ok == 0U);
    ASSERT_TRUE(g_servo.enc_spi_err_cnt == 1U);
    const uint32_t reads_before_fault = g_mock_bsp.enc_spi_read_cnt;

    Servo_App_OnBreakIrq();
    g_mock_bsp.enc_spi_ok = true;
    for (uint32_t ms = 0U; ms < 25U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_mock_bsp.enc_spi_read_cnt == reads_before_fault);
}

static void test_app_m42_zero_valid_and_cold_start_seed_gates(void)
{
    /* 1. 零位无效时拒绝 CURR_ROT 开波，但保持 IDLE 允许切回 CURR_LOCK 标定 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x1234U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_IsZeroValid() == (BOARD_ENC_ZERO_VALID != 0U));
    ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 2. 全 0x0000 与全 0xFFFF 保守拒开闸门均锁存 SERVO_FAULT_ENC_ERR */
    const uint16_t bad_endpoints[2] = {0x0000U, 0xFFFFU};
    for (uint32_t c = 0U; c < 2U; c++)
    {
        MockBsp_Reset();
        g_mock_bsp.auto_adc_on_tick = true;
        g_mock_bsp.enc_spi_raw = bad_endpoints[c];
        Servo_App_Init();
        ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
        g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
        g_servo.pwm_enable_cmd = 1U;
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
        ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
        ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    }

    /* 3. 15 ms 静止窗超差（span > 128 SPI 计数）拒开并锁 SERVO_FAULT_ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    uint16_t moving_seq[17];
    for (uint32_t i = 0U; i < 17U; i++)
    {
        moving_seq[i] = (uint16_t)(1000U + (i * 20U)); /* span = 300 > 128 */
    }
    g_mock_bsp.enc_spi_seq = moving_seq;
    g_mock_bsp.enc_spi_seq_len = 17U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 4. 最终基准帧偏离均值 > 64 SPI 计数拒开并锁 SERVO_FAULT_ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    uint16_t final_drift_seq[17];
    for (uint32_t i = 0U; i < 16U; i++)
    {
        final_drift_seq[i] = 4000U;
    }
    final_drift_seq[16] = 4065U; /* 偏差 65 > 64 */
    g_mock_bsp.enc_spi_seq = final_drift_seq;
    g_mock_bsp.enc_spi_seq_len = 17U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);

    /* 5. 合法跨零 15 ms 序列（1*65520 + 15*16 -> mean=14, span=32, x_final=16 -> seed_abz=1）成功开波 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    uint16_t good_seq[17];
    good_seq[0] = 65520U;
    for (uint32_t i = 1U; i < 17U; i++)
    {
        good_seq[i] = 16U;
    }
    g_mock_bsp.enc_spi_seq = good_seq;
    g_mock_bsp.enc_spi_seq_len = 17U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 1));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.enc_ready == 1U);
    ASSERT_TRUE(g_servo.enc_seed_abz == 1U);
    ASSERT_TRUE(g_servo.enc_seed_span_spi == 32U);
    ASSERT_TRUE(g_mock_bsp.enc_abz_cnt == 1U);
    ASSERT_FLOAT_NEAR(g_servo.enc_elec_angle_rad, 0.0f, 1e-5f);
}

static void test_app_m42_curr_rot_park_iq_and_hot_mode_switch_blocked(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    /* 16*256 = 4096 -> seed_abz = 256；zero_offset = 0 -> 电角度 = 256*4/4096 * 2*pi = pi/2 */
    g_mock_bsp.enc_spi_raw = (uint16_t)(256U * 16U);
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);

    /* 运行中热改 drive_mode 必须被忽略，仍锁死在 SERVO_MODE_CURR_ROT */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_VF;
    g_servo.curr_kp_cmd = 1.0f;
    g_servo.curr_ki_cmd = 0.0f;
    g_servo.iq_limit_cmd = 0.8f;
    g_servo.iq_ref_cmd = 1.5f; /* 超 0.8 A 限幅 -> 钳位至 +0.8 A */
    g_servo.deadtime_v_cmd = 0.0f;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);

    /* 在 theta_e = pi/2 下注入 Ia = +1.0 A, Ib = Ic = -0.5 A（i_alpha = +1.0, i_beta = 0）：
       Park(pi/2) -> id = +i_beta = 0, iq = -i_alpha = -1.0 A（区别于静止系 iq = 0！） */
    const uint16_t du = (uint16_t)(1.0f / BOARD_I_PER_LSB + 0.5f);
    const uint16_t dvw = (uint16_t)(0.5f / BOARD_I_PER_LSB + 0.5f);
    MockBsp_SetPhaseCurrentRaw((uint16_t)(2048U - du),
                               (uint16_t)(2048U + dvw),
                               (uint16_t)(2048U + dvw));
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.vf_theta_e, 1.5707963f, 1e-4f);
    ASSERT_FLOAT_NEAR(g_servo.id_meas, 0.0f, 0.05f);
    ASSERT_TRUE(g_servo.iq_meas < -0.90f); /* 证实经过 Park，绝非静止系 beta=0 */
    /* iq_ref=0.8, iq_meas≈-1.0 -> vq_req = 1.0*(0.8 - (-1.0)) ≈ +1.8 V */
    ASSERT_TRUE(g_servo.vd_eff > 1.5f);

    /* 严禁运行中修改电零位 */
    ASSERT_TRUE(!Servo_Enc_SetZeroValid(true, 100));
}

static void test_app_m42_jump_overspeed_freeze_and_dt_comp(void)
{
    /* 1. 单拍跳变：+64 接受，+65 拒收并立即封波锁 SERVO_FAULT_ENC_ERR（不污染角度） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    g_mock_bsp.enc_abz_cnt = 164U; /* +64 合法 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    const float valid_elec = Servo_Enc_GetElecAngle();

    g_mock_bsp.enc_abz_cnt = 229U; /* +65 异常跳变 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_FLOAT_NEAR(Servo_Enc_GetElecAngle(), valid_elec, 1e-6f);

    /* 2. 超速连续 3 拍触发 + 停机再启动必须清零旧计数 + 漏采 dt_s 精确补偿 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    /* 以每拍 +30 格 = 600 格/ms ≈ 8789 rpm 快速拉高滤波转速，连续 2 拍超 1500 rpm 后立即停机 */
    uint16_t cnt = 100U;
    uint32_t overspeed_ms = 0U;
    for (uint32_t ms = 0U; ms < 20U; ms++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            cnt = (uint16_t)(cnt + 30U);
            g_mock_bsp.enc_abz_cnt = cnt;
            Servo_App_OnAdcIrq();
        }
        ServoEncTelemetry_t t;
        Servo_Enc_GetTelemetry(&t);
        if (fabsf(t.speed_rpm) > BOARD_M42_OVERSPEED_RPM)
        {
            overspeed_ms++;
            if (overspeed_ms == 2U)
            {
                break;
            }
        }
    }
    ASSERT_TRUE(overspeed_ms == 2U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING); /* 仅 2 拍尚未触发 */

    /* 停机回 IDLE 再重开波：超速计数必须已清零（再超 2 拍仍不触发，第 3 拍才触发） */
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    uint32_t post_restart_over = 0U;
    for (uint32_t ms = 0U; ms < 25U; ms++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            cnt = (uint16_t)(cnt + 30U);
            g_mock_bsp.enc_abz_cnt = cnt;
            Servo_App_OnAdcIrq();
        }
        if (g_servo.state == SERVO_STATE_FAULT)
        {
            post_restart_over++;
            break;
        }
        ServoEncTelemetry_t t;
        Servo_Enc_GetTelemetry(&t);
        if (fabsf(t.speed_rpm) > BOARD_M42_OVERSPEED_RPM)
        {
            post_restart_over++;
        }
    }
    ASSERT_TRUE(post_restart_over == 3U);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OVERSPEED);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 3. 高转矩-零速冻结保护：低需求不误报、中断后清零重计、持续 >= 200 ms 封波锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100，zero = 100 -> theta_e = 0 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    /* 注入旋转系 iq_meas ≈ +0.7 A（theta_e = 0 时 i_beta = (ia + 2*ib)/sqrt(3) = +0.7 A -> ia=0, ib=+0.606 A） */
    const uint16_t dv_iq = (uint16_t)(0.606f / BOARD_I_PER_LSB + 0.5f);
    MockBsp_SetPhaseCurrentRaw(2048U, (uint16_t)(2048U - dv_iq), (uint16_t)(2048U + dv_iq));

    /* 3a. 需求 iq_ref = 0.2 A (< 0.48 A 门槛) 持续 250 ms 不得误报 */
    g_servo.iq_limit_cmd = 0.8f;
    g_servo.iq_ref_cmd = 0.2f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 5000U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 3b. 需求 iq_ref = 0.6 A (> 0.48 A) 持续 190 ms -> 尚未触发；清需求 1 ms 必须清零计时 */
    g_servo.iq_ref_cmd = 0.6f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 3800U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_servo.iq_ref_cmd = 0.0f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 20U; k++)
    {
        Servo_App_OnAdcIrq();
    }

    /* 3c. 重新拉高需求 0.6 A 跑 190 ms 仍不得触发，再跑 15 ms (>= 200 ms) 必须封波锁 ENC_ERR */
    g_servo.iq_ref_cmd = 0.6f;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 3800U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    for (uint32_t k = 0U; k < 300U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 4. 漏采 dt_s 补偿：第 20 拍漏采后第 21 拍以 dt_s = 1.05 ms 算速（零 5% 比例误差） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    uint16_t raw = 100U;
    for (uint32_t k = 1U; k <= 21U; k++)
    {
        raw = (uint16_t)(raw + 2U); /* 恒定每拍 +2 格 = 40000 格/s = 585.9375 rpm */
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.read_injected_ok = (k != 20U);
        Servo_App_OnAdcIrq();
    }
    g_mock_bsp.read_injected_ok = true;
    ServoEncTelemetry_t t_dt;
    Servo_Enc_GetTelemetry(&t_dt);
    /* 21 拍总增量 42 格 / (4096 * 0.00105 s) * 60 = 585.9375 rpm（若按错 1 ms 会算成 615.23 rpm） */
    ASSERT_FLOAT_NEAR(t_dt.speed_raw_rpm, 585.9375f, 1.0f);
}

static void test_app_m42_p1_cold_start_highres_window_and_non_burst_spacing(void)
{
    /* 1. 验证首帧在毫秒末尾启动、且第 5 帧出现 3 ms 延迟时：
          每相邻两帧真实间隔仍严格 >= 1.000 ms（绝不连续补读），且首末真实跨度 >= 15.000 ms */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x2000U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));

    g_mock_bsp.enc_spi_read_cnt = 0U;
    g_mock_bsp.enc_spi_ts_cnt = 0U;
    g_mock_bsp.enc_cycles = 168300U; /* 模拟 0.99 ms 处于毫秒区间末尾 */
    g_mock_bsp.enc_spi_delay_after_idx = 5U;
    g_mock_bsp.enc_spi_delay_cycles = 3U * BOARD_ENC_CYCLES_PER_MS; /* 第 5 帧后模拟 3 ms 延迟 */

    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_mock_bsp.enc_spi_ts_cnt == 17U);

    for (uint32_t i = 1U; i < 16U; i++)
    {
        const uint32_t dt_cyc = (uint32_t)(g_mock_bsp.enc_spi_timestamps[i] -
                                           g_mock_bsp.enc_spi_timestamps[i - 1U]);
        ASSERT_TRUE(dt_cyc >= BOARD_ENC_CYCLES_PER_MS);
    }
    const uint32_t total_cyc = (uint32_t)(g_mock_bsp.enc_spi_timestamps[15] -
                                          g_mock_bsp.enc_spi_timestamps[0]);
    ASSERT_TRUE(total_cyc >= (15U * BOARD_ENC_CYCLES_PER_MS));

    /* 2a. 验证冷启动开始前 DWT 已停摆：BSP_Encoder_ReadSpiRaw 必须立刻有界退出失败并锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x2000U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_mock_bsp.enc_cycles_frozen = true;
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(g_servo.enc_spi_err_cnt >= 1U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 2b. 验证首帧读完后、帧间等待期间 DWT 停摆：外层 tick 超时兜底安全退出并锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 0x2000U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 0));
    g_mock_bsp.enc_freeze_after_spi_reads = 1U;
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
}

static void test_app_m42_p1_moving_idle_to_running_first_speed_accurate(void)
{
    /* 带速切换回归：IDLE 运动 19 拍后切入 RUNNING 继续以 +1 格/拍 (292.97 rpm) 运动，
       首个 1 kHz 测速结果必须精确等于 292.97 rpm，绝不能翻倍为 571.29 rpm */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));

    /* 首次切入 CURR_ROT 完成冷启动种子，随后立刻停回 IDLE */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_mock_bsp.auto_adc_on_tick = false;

    /* 在 IDLE 下以恒定 +1 格/拍 (292.96875 rpm) 连续转动 39 拍（超过 1 个完整窗口 + 19 拍余量），
       然后带速重新开波进入 RUNNING（含 precheck 期间持续按 +1 格/拍转动），
       直接断言开波后每一拍（含首个 1 kHz 窗口）实测转速均精确为 292.96875 rpm，绝不翻倍为 571.29 rpm */
    uint16_t cnt = 100U;
    g_mock_bsp.enc_abz_cnt = cnt;
    for (uint32_t k = 0U; k < 39U; k++)
    {
        cnt = (uint16_t)(cnt + 1U);
        g_mock_bsp.enc_abz_cnt = cnt;
        Servo_App_OnAdcIrq();
    }
    ServoEncTelemetry_t t_check;
    Servo_Enc_GetTelemetry(&t_check);
    ASSERT_FLOAT_NEAR(t_check.speed_raw_rpm, 292.96875f, 0.5f);

    /* 带速重新使能进入 RUNNING：开启 enc_abz_step_per_adc = +1 保证 precheck 期间转轴匀速不顿挫 */
    g_mock_bsp.enc_abz_step_per_adc = 1;
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_mock_bsp.enc_abz_step_per_adc = 0;
    cnt = g_mock_bsp.enc_abz_cnt;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 在 RUNNING 下继续以恒定 +1 格/拍推进 40 拍：首个与后续每个 1 kHz 更新窗口必须严格保持 292.96875 rpm */
    for (uint32_t k = 0U; k < 40U; k++)
    {
        cnt = (uint16_t)(cnt + 1U);
        g_mock_bsp.enc_abz_cnt = cnt;
        Servo_App_OnAdcIrq();
        Servo_Enc_GetTelemetry(&t_check);
        ASSERT_FLOAT_NEAR(t_check.speed_raw_rpm, 292.96875f, 0.5f);
    }
}

static void test_app_m42_p1_step_rejected_during_fra_stays_zero_after_done(void)
{
    /* 激励互斥回归：FRA 运行期间触发阶跃必须被互斥拒绝，FRA 完成后后续多拍保持严格 0 参考 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_servo.curr_kp_cmd = 1.0f;
    g_servo.curr_ki_cmd = 0.0f;
    g_servo.fra_cmd = 1U;
    Servo_App_Poll();

    /* FRA 运行中尝试触发 +1.0 A 阶跃：必须被拒绝，不得激活阶跃覆写 */
    for (uint32_t i = 0U; i < 10U; i++)
    {
        Servo_App_OnAdcIrq();
    }
    g_servo.step_id_target = 1.0f;
    g_servo.step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.step_trigger_cmd == 0U);

    /* 跑完剩余全部 FRA 拍直至 DONE */
    uint32_t guard = 0U;
    while ((g_servo.fra_state != 2U) && (guard < 25000U))
    {
        Servo_App_OnAdcIrq();
        guard++;
        if ((guard % 200U) == 0U)
        {
            MockBsp_AdvanceMs(1U);
            Servo_App_Poll();
        }
    }
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.fra_state == 2U);

    /* FRA 完成后继续运行 50 拍：严禁复活旧阶跃 +1.0 A，必须保持 0 V / 0 A */
    for (uint32_t i = 0U; i < 50U; i++)
    {
        Servo_App_OnAdcIrq();
        ASSERT_FLOAT_NEAR(g_servo.vd_req, 0.0f, 1e-6f);
        ASSERT_FLOAT_NEAR(g_servo.vd_eff, 0.0f, 1e-6f);
        ASSERT_FLOAT_NEAR(g_servo.id_ref_cmd, 0.0f, 1e-6f);
    }
}

static void test_zero_cal_calc_offset_pure(void)
{
    uint16_t spi[BOARD_ZCAL_SAMPLES];
    uint16_t abz[BOARD_ZCAL_SAMPLES];
    uint16_t spi_lock = 0U;
    int32_t offset = -1;
    uint32_t span = 99U;

    /* 1. 封波后转子回弹 +3 格：8005 - 3*16 = 7957 -> 7957/16 = 497 */
    for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
    {
        spi[i] = 8005U;
        abz[i] = 1003U;
    }
    ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(spi_lock == 7957U);
    ASSERT_TRUE(offset == 497);
    ASSERT_TRUE(span == 0U);

    /* 2. ABZ 16 位回绕 + SPI 跨零：lock=65535、abz=2 -> dABZ=-3 -> 16-48 = -32 -> 65504 -> 4094 */
    for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
    {
        spi[i] = 16U;
        abz[i] = 2U;
    }
    ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES, 65535U, &spi_lock, &offset, &span));
    ASSERT_TRUE(spi_lock == 65504U);
    ASSERT_TRUE(offset == 4094);

    /* 3. 快照不一致时如实给出极差，由调用方按门槛拒收 */
    for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
    {
        spi[i] = ((i & 1U) != 0U) ? 8105U : 8005U;
        abz[i] = 1000U;
    }
    ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(span == 100U);
    ASSERT_TRUE(span > BOARD_ZCAL_MAX_SAMPLE_SPAN_SPI);

    /* 4. 非法入参 */
    ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi, abz, 0U, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi, abz, BOARD_ZCAL_SAMPLES + 1U, 1000U, &spi_lock, &offset, &span));
    ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(NULL, abz, 1U, 1000U, &spi_lock, &offset, &span));
}

/* 驱动标定：每进入一个新阶段按表设置模拟转子 ABZ 位置（0 表示保持不变），返回终态 */
static uint8_t run_zero_cal(const uint16_t abz_by_state[ZCAL_ST_FAIL + 1], uint32_t max_ms)
{
    uint8_t last = 0xFFU;
    for (uint32_t ms = 0U; ms < max_ms; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st != last)
        {
            if ((st <= (uint8_t)ZCAL_ST_FAIL) && (abz_by_state[st] != 0U))
            {
                g_mock_bsp.enc_abz_cnt = abz_by_state[st];
            }
            last = st;
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            return st;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    return g_servo.zero_cal_state;
}

static void zero_cal_fixture(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 8005U;
    g_mock_bsp.enc_abz_cnt = 1000U;
    Servo_App_Init();
}

static void test_app_zero_cal_two_sided_success_enables_curr_rot(void)
{
    zero_cal_fixture();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;

    /* 负侧 915 -> 998（+83），正侧 1085 -> 1002（-83），两侧差 4，中点 1000；封波后回弹到 1003 */
    uint16_t abz_tab[ZCAL_ST_FAIL + 1];
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 915U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 998U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 1085U;
    abz_tab[ZCAL_ST_HOLD_POS] = 1002U;
    abz_tab[ZCAL_ST_RELEASE] = 1003U;

    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_STATIC_VEC);
    ASSERT_FLOAT_NEAR(g_servo.static_theta_cmd, -BOARD_ZCAL_SIDE_RAD, 1e-6f);

    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NONE);
    ASSERT_TRUE(g_servo.zero_cal_travel_neg == 83);
    ASSERT_TRUE(g_servo.zero_cal_travel_pos == -83);
    ASSERT_TRUE(g_servo.zero_cal_spread_abz == 4);
    ASSERT_TRUE(g_servo.zero_cal_spi_raw == 7957U);
    ASSERT_TRUE(g_servo.zero_cal_offset == 497U);
    ASSERT_TRUE(g_servo.zero_cal_span_spi == 0U);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());
    ASSERT_TRUE(g_servo.enc_zero_valid == 1U);

    /* 结束后封波 IDLE、恢复原模式、SPI 从未在 MOE=1 时读取 */
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_TRUE(g_servo.drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK);
    ASSERT_FLOAT_NEAR(g_servo.static_vd_cmd, 0.0f, 1e-6f);
    ASSERT_TRUE(!g_mock_bsp.enc_spi_called_while_moe);

    /* 运行期零位立即生效：SPI 8005 -> 种子 500，偏移 497 -> 机械 3 格 -> 电角 3*4/4096*2pi */
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.enc_seed_abz == 500U);
    ASSERT_FLOAT_NEAR(g_servo.enc_elec_angle_rad, 3.0f * 4.0f / 4096.0f * 6.2831853f, 1e-4f);

    /* 运行中再次请求标定被拒，CURR_ROT 不受影响 */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_START_GATE);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);
}

static void test_app_zero_cal_rejects_bad_motion_and_interrupts(void)
{
    uint16_t abz_tab[ZCAL_ST_FAIL + 1];

    /* 1. 两侧位移都反向 -> ERR_DIR，零位保持无效 */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 1085U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 1002U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 915U;
    abz_tab[ZCAL_ST_HOLD_POS] = 998U;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_DIR);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);

    /* 2. 转子卡死（位移 0）-> ERR_TRAVEL */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_TRAVEL);

    /* 3. 两侧锁定差 40 格 > 32 -> ERR_SPREAD */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 900U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 980U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 1100U;
    abz_tab[ZCAL_ST_HOLD_POS] = 1020U;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_SPREAD);
    ASSERT_TRUE(g_servo.zero_cal_spread_abz == 40);

    /* 3b. 实板 0.6 V 摩擦滞后形态（+70 / -49 / 差 28）在新门槛下通过，中点 1000 */
    zero_cal_fixture();
    memset(abz_tab, 0, sizeof(abz_tab));
    abz_tab[ZCAL_ST_PREPOS_NEG] = 916U;
    abz_tab[ZCAL_ST_HOLD_NEG] = 986U;
    abz_tab[ZCAL_ST_PREPOS_POS] = 1063U;
    abz_tab[ZCAL_ST_HOLD_POS] = 1014U;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(abz_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.zero_cal_travel_neg == 70);
    ASSERT_TRUE(g_servo.zero_cal_travel_pos == -49);
    ASSERT_TRUE(g_servo.zero_cal_spread_abz == 28);

    /* 4. 已置 pwm_enable_cmd 时拒绝启动 */
    zero_cal_fixture();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_START_GATE);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK);

    /* 5. 预置段写 zero_cal_cmd = 2 中止 -> 当拍封波 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 100U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_PREPOS_NEG);
    g_servo.zero_cal_cmd = 2U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_ABORTED);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 6. 斜坡段用户手动写 pwm_enable_cmd = 0 -> ERR_NOT_RUNNING，不会被标定重新开波 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 500U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_RAMP_NEG);
    g_servo.pwm_enable_cmd = 0U;
    for (uint32_t ms = 0U; ms < 3U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_RUNNING);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 7. 标定中故障锁存 -> ERR_FAULT */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 100U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    Servo_Fault_Latch(SERVO_FAULT_OCP_SW);
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
}

static void test_app_zero_cal_p0_settle_range_and_wraparound(void)
{
    /* 1. 负侧 100 ms 静止窗内 0 -> +10 -> 0（首尾差 0、全窗极差 10 > 2）必须判 NOT_SETTLED */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t hold_neg_ms = 0U;
    for (uint32_t ms = 0U; ms < 2500U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 915U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            hold_neg_ms++;
            if (hold_neg_ms == 450U)
            {
                g_mock_bsp.enc_abz_cnt = 1008U; /* 静止窗中段晃出 +10 格 */
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 998U; /* 起点与终点均回到 998 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_SETTLED);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());

    /* 2. 正侧静止窗跨 16 位回绕 65535 -> 0 -> 1（全窗极差恰好 2 <= 2）通过并标定成功 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t hold_pos_ms = 0U;
    for (uint32_t ms = 0U; ms < 4000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65450U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65533U; /* +83 格 */
        }
        else if (st == (uint8_t)ZCAL_ST_PREPOS_POS)
        {
            g_mock_bsp.enc_abz_cnt = 82U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_POS)
        {
            hold_pos_ms++;
            if (hold_pos_ms < 420U)
            {
                g_mock_bsp.enc_abz_cnt = 65535U; /* -83 格，跨 0 回绕 */
            }
            else if (hold_pos_ms < 460U)
            {
                g_mock_bsp.enc_abz_cnt = 0U; /* +1 格 */
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 1U; /* +2 格，全窗极差 = 2 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NONE);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());

    /* 3. 正侧静止窗跨 16 位回绕 65535 -> 0 -> 2（全窗极差 3 > 2）必须判 NOT_SETTLED（且不沿用旧零位） */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    hold_pos_ms = 0U;
    for (uint32_t ms = 0U; ms < 4000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65450U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 65533U;
        }
        else if (st == (uint8_t)ZCAL_ST_PREPOS_POS)
        {
            g_mock_bsp.enc_abz_cnt = 82U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_POS)
        {
            hold_pos_ms++;
            if (hold_pos_ms < 420U)
            {
                g_mock_bsp.enc_abz_cnt = 65535U;
            }
            else if (hold_pos_ms < 460U)
            {
                g_mock_bsp.enc_abz_cnt = 0U;
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 2U; /* 全窗极差 = 3 > 2 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_SETTLED);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(g_servo.enc_zero_valid == 0U);
}

static void test_app_zero_cal_p0_recal_revoke_ownership_and_last_frame_break(void)
{
    uint16_t ok_tab[ZCAL_ST_FAIL + 1];
    memset(ok_tab, 0, sizeof(ok_tab));
    ok_tab[ZCAL_ST_PREPOS_NEG] = 915U;
    ok_tab[ZCAL_ST_HOLD_NEG] = 998U;
    ok_tab[ZCAL_ST_PREPOS_POS] = 1085U;
    ok_tab[ZCAL_ST_HOLD_POS] = 1002U;
    ok_tab[ZCAL_ST_RELEASE] = 1000U;

    /* 1. 首次标定成功 -> 重标定失败/中止后旧零位必须失效，拒开 CURR_ROT */
    zero_cal_fixture();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.zero_cal_cmd = 1U;
    ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();

    /* 重标定卡死失败：旧零位不得回退生效 */
    uint16_t stall_tab[ZCAL_ST_FAIL + 1];
    memset(stall_tab, 0, sizeof(stall_tab));
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(!Servo_Enc_IsZeroValid()); /* 启动即撤销旧零位 */
    ASSERT_TRUE(run_zero_cal(stall_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_TRAVEL);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 再次标定成功后重标定中途写 2 中止：同样不沿用旧零位 */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
    ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(Servo_Enc_IsZeroValid());
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 50U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    g_servo.zero_cal_cmd = 2U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_ABORTED);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());

    /* 2. 独占 Vd/角度/模式（子毫秒篡改无效）+ 释放/采样期排他开波 + 退出同轮吞掉残留开波请求 */
    zero_cal_fixture();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.zero_cal_cmd = 1U;
    bool checked_subms_tamper = false;
    bool checked_release_block = false;
    bool injected_exit_enable = false;
    uint32_t sample_ms = 0U;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }

        if ((st == (uint8_t)ZCAL_ST_PREPOS_NEG) && !checked_subms_tamper)
        {
            /* 两次 1 ms 之间外部篡改 Live Watch Vd=0、theta=3.0、mode=CURR_ROT */
            g_servo.static_vd_cmd = 0.0f;
            g_servo.static_theta_cmd = 3.0f;
            g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
            Servo_App_Poll();      /* 子毫秒轮询：不走 zero_cal_step_1ms，直接 publish_cmd_snapshot */
            Servo_App_OnAdcIrq();  /* ISR 消费快照：仍应是标定自身的 -30° 与非零 Vd */
            ASSERT_FLOAT_NEAR(g_servo.vf_theta_e, -BOARD_ZCAL_SIDE_RAD, 1e-5f);
            ASSERT_TRUE(fabsf(g_servo.duty[0] - 0.5f) > 0.005f);
            checked_subms_tamper = true;
        }

        if ((st == (uint8_t)ZCAL_ST_RELEASE) && !checked_release_block)
        {
            g_servo.pwm_enable_cmd = 1U;
            Servo_App_Poll(); /* 子毫秒外部开波请求应被立即压回 0 */
            ASSERT_TRUE(!g_mock_bsp.moe_enabled);
            ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
            ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);
            checked_release_block = true;
        }

        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                /* 末帧进入标定退出同轮前写入外部开波请求，退出同轮必须吞掉该旧请求 */
                g_servo.pwm_enable_cmd = 1U;
                injected_exit_enable = true;
            }
        }

        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();

        if ((g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE) ||
            (g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
    }
    ASSERT_TRUE(checked_subms_tamper);
    ASSERT_TRUE(checked_release_block);
    ASSERT_TRUE(injected_exit_enable);
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE);
    ASSERT_TRUE(g_servo.drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE); /* 退出同轮绝不自动开波 */
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.pwm_enable_cmd == 0U);

    /* 退出后需要新的外部使能请求才能进入 CURR_ROT */
    g_servo.pwm_enable_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);
    ASSERT_TRUE(g_mock_bsp.moe_enabled);

    /* 3. 末帧 SPI 读帧期间触发 Break：严禁提交新零位或报 DONE */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    sample_ms = 0U;
    bool armed_last_break = false;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }
        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                g_mock_bsp.inject_break_on_next_spi_read = true;
                armed_last_break = true;
            }
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        if ((g_servo.zero_cal_state == (uint8_t)ZCAL_ST_DONE) ||
            (g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
    }
    ASSERT_TRUE(armed_last_break);
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(g_servo.enc_zero_valid == 0U);

    /* 4. 提交点 PRIMASK 前触发 Break：Servo_Enc_SetZeroValid 必须拒收并不写 s_zero_valid */
    zero_cal_fixture();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
    g_mock_bsp.inject_break_before_fault_critical = true;
    ASSERT_TRUE(!Servo_Enc_SetZeroValid(true, 497));
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(Servo_Fault_HasAny());
}

static void test_app_zero_cal_gate2_counterexamples(void)
{
    uint16_t ok_tab[ZCAL_ST_FAIL + 1];
    memset(ok_tab, 0, sizeof(ok_tab));
    ok_tab[ZCAL_ST_PREPOS_NEG] = 915U;
    ok_tab[ZCAL_ST_HOLD_NEG] = 998U;
    ok_tab[ZCAL_ST_PREPOS_POS] = 1085U;
    ok_tab[ZCAL_ST_HOLD_POS] = 1002U;
    ok_tab[ZCAL_ST_RELEASE] = 1000U;

    /* 1. 显式非法标定电压（0 / 负值 / NaN）必须直接拒开，绝不回退为最大 0.90 V 请求开波 */
    const float bad_vds[3] = {0.0f, -0.5f, NAN};
    for (uint32_t i = 0U; i < 3U; i++)
    {
        zero_cal_fixture();
        g_servo.zero_cal_vd_cmd = bad_vds[i];
        g_servo.zero_cal_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
        ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_START_GATE);
        ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
        ASSERT_TRUE(!g_mock_bsp.moe_enabled);
        ASSERT_TRUE(g_mock_bsp.request_moe_cnt == 0U);
    }

    /* 2. 静止窗 0 -> -1 -> +2 -> 0：相对起点最大绝对偏差仅 2，但全窗极差 = 3 > 2 必须拒收 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t hold_neg_ms = 0U;
    for (uint32_t ms = 0U; ms < 2500U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if (st == (uint8_t)ZCAL_ST_PREPOS_NEG)
        {
            g_mock_bsp.enc_abz_cnt = 915U;
        }
        else if (st == (uint8_t)ZCAL_ST_HOLD_NEG)
        {
            hold_neg_ms++;
            if (hold_neg_ms < 420U)
            {
                g_mock_bsp.enc_abz_cnt = 1000U;
            }
            else if (hold_neg_ms < 450U)
            {
                g_mock_bsp.enc_abz_cnt = 999U; /* -1 */
            }
            else if (hold_neg_ms < 480U)
            {
                g_mock_bsp.enc_abz_cnt = 1002U; /* +2，全窗极差 = 3 > 2 */
            }
            else
            {
                g_mock_bsp.enc_abz_cnt = 1000U; /* 回到 0 */
            }
        }
        if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
        {
            break;
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_SETTLED);

    /* 3. 同 tick 手动封波后再写 1：绝不重开同一轮标定，断言 request_moe_cnt 不增加 */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    for (uint32_t ms = 0U; ms < 500U; ms++)
    {
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_RAMP_NEG);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    const uint32_t moe_req_before = g_mock_bsp.request_moe_cnt;
    const uint32_t tick_locked = BSP_Power_GetTickMs();
    /* 固定同一个 tick：写 0 -> Poll -> 写 1 -> Poll */
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(BSP_Power_GetTickMs() == tick_locked);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(BSP_Power_GetTickMs() == tick_locked);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == moe_req_before);
    /* 下一毫秒状态机必然以 NOT_RUNNING 终止 */
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_NOT_RUNNING);
    ASSERT_TRUE(g_mock_bsp.request_moe_cnt == moe_req_before);

    /* 4. SPI 整窗全 0x0000 / 全 0xFFFF 坏轨拒收（纯函数 + 首次标定 + 已 ready 重标），同时保留合法单帧 0 跨零 */
    {
        uint16_t spi_zero[BOARD_ZCAL_SAMPLES];
        uint16_t spi_ffff[BOARD_ZCAL_SAMPLES];
        uint16_t spi_cross[BOARD_ZCAL_SAMPLES];
        uint16_t abz_flat[BOARD_ZCAL_SAMPLES];
        uint16_t spi_lock = 0U;
        int32_t offset = 0;
        uint32_t span = 0U;
        for (uint32_t i = 0U; i < BOARD_ZCAL_SAMPLES; i++)
        {
            spi_zero[i] = 0x0000U;
            spi_ffff[i] = 0xFFFFU;
            spi_cross[i] = ((i & 1U) == 0U) ? 0x0000U : 0xFFFFU; /* 跨零合法单帧 0/FFFF */
            abz_flat[i] = 1003U;
        }
        ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi_zero, abz_flat, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
        ASSERT_TRUE(!Servo_ZeroCal_CalcOffset(spi_ffff, abz_flat, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));
        ASSERT_TRUE(Servo_ZeroCal_CalcOffset(spi_cross, abz_flat, BOARD_ZCAL_SAMPLES, 1000U, &spi_lock, &offset, &span));

        /* 4a. 首次标定：SPI 卡死全 0 必须报 ZCAL_ERR_SPI 且不置零位有效 */
        zero_cal_fixture();
        g_mock_bsp.enc_spi_raw = 0x0000U;
        g_servo.zero_cal_cmd = 1U;
        ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_FAIL);
        ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_SPI);
        ASSERT_TRUE(!Servo_Enc_IsZeroValid());

        /* 4b. 已 enc_ready 后重标定：先正常标定并跑过冷启动种子，再以全 0xFFFF 重标定 -> 拒收且旧零位不沿用 */
        zero_cal_fixture();
        g_mock_bsp.enc_spi_raw = 8005U;
        g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
        g_servo.zero_cal_cmd = 1U;
        ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
        ASSERT_TRUE(Servo_Enc_IsZeroValid());
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        g_servo.pwm_enable_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
        ASSERT_TRUE(Servo_Enc_IsReady());
        g_servo.pwm_enable_cmd = 0U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

        /* 已 ready 态回滚检验：提交前 Break 抢占必须回滚 s_enc 电角度且 s_zero_valid 保持无效 */
        const float elec_before = Servo_Enc_GetElecAngle();
        ASSERT_TRUE(Servo_Enc_SetZeroValid(false, 0));
        g_mock_bsp.inject_break_before_fault_critical = true;
        ASSERT_TRUE(!Servo_Enc_SetZeroValid(true, 1234));
        ASSERT_TRUE(!Servo_Enc_IsZeroValid());
        ASSERT_FLOAT_NEAR(Servo_Enc_GetElecAngle(), elec_before, 1e-6f);

        /* 重新初始化到已 ready 态（seed_abz = 8005/16 = 500），再以平滑运动 + 全 0xFFFF 坏轨重标定 */
        zero_cal_fixture();
        g_mock_bsp.enc_spi_raw = 8005U;
        g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
        g_servo.zero_cal_cmd = 1U;
        ASSERT_TRUE(run_zero_cal(ok_tab, 6000U) == (uint8_t)ZCAL_ST_DONE);
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        g_servo.pwm_enable_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(Servo_Enc_IsReady());
        g_servo.pwm_enable_cmd = 0U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();

        uint16_t smooth_tab[ZCAL_ST_FAIL + 1];
        memset(smooth_tab, 0, sizeof(smooth_tab));
        smooth_tab[ZCAL_ST_PREPOS_NEG] = 415U;
        smooth_tab[ZCAL_ST_RAMP_NEG] = 498U;
        smooth_tab[ZCAL_ST_HOLD_NEG] = 498U;
        smooth_tab[ZCAL_ST_PREPOS_POS] = 585U;
        smooth_tab[ZCAL_ST_RAMP_POS] = 502U;
        smooth_tab[ZCAL_ST_HOLD_POS] = 502U;
        smooth_tab[ZCAL_ST_RELEASE] = 500U;

        g_mock_bsp.enc_spi_raw = 0xFFFFU;
        g_servo.zero_cal_cmd = 1U;
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_START);
        for (uint32_t ms = 0U; ms < 6000U; ms++)
        {
            const uint8_t st = g_servo.zero_cal_state;
            if ((st == (uint8_t)ZCAL_ST_DONE) || (st == (uint8_t)ZCAL_ST_FAIL))
            {
                break;
            }
            if ((st <= (uint8_t)ZCAL_ST_FAIL) && (smooth_tab[st] != 0U))
            {
                const int16_t diff = (int16_t)(uint16_t)(smooth_tab[st] - g_mock_bsp.enc_abz_cnt);
                if (diff > 0)
                {
                    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + 1U);
                }
                else if (diff < 0)
                {
                    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt - 1U);
                }
            }
            MockBsp_AdvanceMs(1U);
            Servo_App_Poll();
        }
        ASSERT_TRUE(g_servo.zero_cal_state == (uint8_t)ZCAL_ST_FAIL);
        ASSERT_TRUE(g_servo.zero_cal_err == (uint8_t)ZCAL_ERR_SPI);
        ASSERT_TRUE(!Servo_Enc_IsZeroValid());
        ASSERT_TRUE(!Servo_Fault_HasAny());
    }

    /* 5. 置 valid 解锁 IRQ -> 写 DONE 之间触发挂起 Break：撤销 valid 并报 FAIL/FAULT，绝不同时呈 FAULT+DONE */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    uint32_t sample_ms = 0U;
    bool reached_last_sample = false;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }
        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                /* 已完成 15 帧采样，第 32 ms 步进将读第 16 帧并走提交点；在 SetZeroValid 解锁 PRIMASK 瞬间注入 Break */
                g_mock_bsp.inject_break_on_exit_fault_critical = true;
                const ServoZeroCalIn_t zin = {false, false};
                ServoZeroCalOut_t zout;
                Servo_ZeroCal_Step1ms(&zin, &zout);
                reached_last_sample = true;
                break;
            }
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(reached_last_sample);
    ServoZeroCalResult_t zres;
    Servo_ZeroCal_GetResult(&zres);
    ASSERT_TRUE(zres.state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(zres.err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
    ASSERT_TRUE(Servo_Fault_HasAny());

    /* 6. 第二段 PRIMASK 提交边界前硬件 BIF 已置位但软件 Break ISR 尚未执行：必须撤销 valid 并报 FAIL/FAULT */
    zero_cal_fixture();
    g_servo.zero_cal_cmd = 1U;
    sample_ms = 0U;
    reached_last_sample = false;
    for (uint32_t ms = 0U; ms < 6000U; ms++)
    {
        const uint8_t st = g_servo.zero_cal_state;
        if ((st <= (uint8_t)ZCAL_ST_FAIL) && (ok_tab[st] != 0U))
        {
            g_mock_bsp.enc_abz_cnt = ok_tab[st];
        }
        if (st == (uint8_t)ZCAL_ST_SAMPLE)
        {
            sample_ms++;
            if (sample_ms == (BOARD_ZCAL_SAMPLES * BOARD_ZCAL_SAMPLE_GAP_MS))
            {
                /* 第一次置 valid 解锁后仅置位硬件 BIF 挂起，不运行软件 Break ISR */
                g_mock_bsp.inject_hw_break_pending_on_exit_fault_critical = true;
                const ServoZeroCalIn_t zin = {false, false};
                ServoZeroCalOut_t zout;
                Servo_ZeroCal_Step1ms(&zin, &zout);
                reached_last_sample = true;
                break;
            }
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
    ASSERT_TRUE(reached_last_sample);
    ASSERT_TRUE(!Servo_Fault_HasAny()); /* 证明此时软件故障掩码仍未锁存 */
    ASSERT_TRUE(BSP_Power_IsHwBreakPending());
    Servo_ZeroCal_GetResult(&zres);
    ASSERT_TRUE(zres.state == (uint8_t)ZCAL_ST_FAIL);
    ASSERT_TRUE(zres.err == (uint8_t)ZCAL_ERR_FAULT);
    ASSERT_TRUE(!Servo_Enc_IsZeroValid());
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
    RUN_TEST(test_app_curr_lock_debug_vlim_and_sat);
    RUN_TEST(test_app_curr_lock_step_trigger_and_reset_on_stop);
    RUN_TEST(test_app_curr_lock_fault_clears_state_and_scope_tracks_fresh_current);
    RUN_TEST(test_app_break_preempts_try_enable_moe_preserves_fault);
    RUN_TEST(test_app_stack_watermark_telemetry_monotonic);
    RUN_TEST(test_app_curr_lock_deadtime_comp_duty_shift_and_clamp);
    RUN_TEST(test_app_fra_sweep_lifecycle_and_safe_export_gate);
    RUN_TEST(test_app_fra_aborts_on_adc_miss_and_timing_overrun);
    RUN_TEST(test_app_fra_break_preempt_on_last_tick_cannot_export_done);
    RUN_TEST(test_app_m41_encoder_telemetry_and_moe_spi_gate);
    RUN_TEST(test_app_m41_encoder_failure_paths_and_fault_spi_gate);
    RUN_TEST(test_app_m42_zero_valid_and_cold_start_seed_gates);
    RUN_TEST(test_app_m42_curr_rot_park_iq_and_hot_mode_switch_blocked);
    RUN_TEST(test_app_m42_jump_overspeed_freeze_and_dt_comp);
    RUN_TEST(test_app_m42_p1_cold_start_highres_window_and_non_burst_spacing);
    RUN_TEST(test_app_m42_p1_moving_idle_to_running_first_speed_accurate);
    RUN_TEST(test_app_m42_p1_step_rejected_during_fra_stays_zero_after_done);
    RUN_TEST(test_zero_cal_calc_offset_pure);
    RUN_TEST(test_app_zero_cal_two_sided_success_enables_curr_rot);
    RUN_TEST(test_app_zero_cal_rejects_bad_motion_and_interrupts);
    RUN_TEST(test_app_zero_cal_p0_settle_range_and_wraparound);
    RUN_TEST(test_app_zero_cal_p0_recal_revoke_ownership_and_last_frame_break);
    RUN_TEST(test_app_zero_cal_gate2_counterexamples);

    TEST_SUMMARY();
}
