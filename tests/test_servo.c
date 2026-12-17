#include "test_mini.h"
#include "mock_bsp.h"
#include "board_cfg.h"
#include "bsp_can.h"
#include "motion_can_proto.h"
#include "servo_can.h"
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

    /* 导出途中拒绝远程模式切换与本地开波。 */
    ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_POSITION));
    ASSERT_TRUE(!Servo_App_EnablePosition());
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

    ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_POSITION) && !Servo_App_EnablePosition());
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
    ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_POSITION) && !Servo_App_EnablePosition());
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

    ASSERT_TRUE(!Servo_App_SetMode(SERVO_MODE_POSITION) && !Servo_App_EnablePosition());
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

/* M4.3 Stage C T2 反例 1（S2）：方向 6 拍过期撤信、第 7 拍不借旧速复活、窗内末拍反转冲突与干净窗重获 */
static void test_enc_m43_direction_clean_window_and_stale_revoke(void)
{
    MockBsp_Reset();
    g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_Fault_Init();
    ASSERT_TRUE(Servo_Enc_Init());
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.enc_cycles_step_on_read = 0U;
    Servo_Enc_SyncSpeedBaseline();
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0); /* 刚就绪无速度，方向不可信 */

    /* 1. 稳定正转 ~146.5 rpm（每 2 拍 +1 格 => 每 20 拍 +10 格）：跑 15 个干净 1 kHz 窗让 LPF 越过 50 rpm */
    uint16_t raw = 100U;
    for (uint32_t w = 0U; w < 15U; w++)
    {
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            if ((k % 2U) == 0U)
            {
                raw = (uint16_t)(raw + 1U);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);

    /* 2. 静默 5 拍仍有效，第 6 拍 1/T 上界 48.83 rpm < 50 rpm 立即在 20 kHz 撤信 */
    for (uint32_t k = 1U; k <= 5U; k++)
    {
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);
    }
    g_mock_bsp.enc_abz_cnt = raw;
    ASSERT_TRUE(Servo_Enc_StepFastDt(1U)); /* 第 6 拍静默：立即撤信并标脏 */
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);

    /* 3. 第 7 拍来 +1 格（间隔 7 拍仅 41.85 rpm < 50 rpm）：绝不能借旧窗速度复活为 +1 */
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    for (uint32_t k = 8U; k <= 20U; k++)
    {
        if ((k % 2U) == 0U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    /* 脏窗结算仍不得恢复方向可信 */
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);

    /* 下一个完整干净窗持续同向 > 50 rpm，结算后应恢复为 +1 */
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        if ((k % 2U) == 0U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);

    /* 4. 窗内先 +8 格、末拍 -1 格反向冲突：当拍立刻撤信，且窗尾绝不能凭净 +7 格恢复 */
    for (uint32_t k = 1U; k <= 19U; k++)
    {
        if (k <= 8U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        else if ((k % 4U) == 0U)
        {
            raw = (uint16_t)(raw + 1U);
        }
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    raw = (uint16_t)(raw - 1U); /* 第 20 拍反向 -1 格 */
    g_mock_bsp.enc_abz_cnt = raw;
    ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);

    /* 5. MarkDirectionDirty 与 dt_ticks > 4 拒收封波 */
    for (uint32_t w = 0U; w < 2U; w++)
    {
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            if ((k % 2U) == 0U)
            {
                raw = (uint16_t)(raw + 1U);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 1);
    Servo_Enc_MarkDirectionDirty();
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    ASSERT_TRUE(!Servo_Enc_StepFastDt(BOARD_ENC_MT_MAX_DT_TICKS + 1U));
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ENC_ERR);
}

/* M4.3 Stage C T2 反例 2（S1）：固定 4000 拍净位移堵转免疫 ±1 抖动与 0<->273 往返、漏桶去抖与再生撤窗 */
static void test_enc_m43_freeze_4000ticks_oscillation_and_overspeed(void)
{
    /* 1. ±1 格抖动（第 19 拍 +1、第 26 拍 -1 报 20.93 rpm）：满 4000 拍（立锚 + 200 慢窗）必须锁 ENC_ERR */
    MockBsp_Reset();
    g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_Fault_Init();
    ASSERT_TRUE(Servo_Enc_Init());
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.enc_cycles_step_on_read = 0U;
    Servo_Enc_SyncSpeedBaseline();

    uint16_t raw = 100U;
    uint32_t tick_idx = 0U;
    bool faulted = false;
    for (uint32_t w = 0U; w < 210U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            const uint32_t phase = tick_idx % 40U;
            if (phase == 19U)
            {
                raw = (uint16_t)(raw + 1U);
            }
            else if (phase == 26U)
            {
                raw = (uint16_t)(raw - 1U);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
            tick_idx++;
        }
        /* SPEED 限幅 1.5 A -> 堵转阈值 0.9 A，给 1.1 A 高转矩 */
        if (!Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false))
        {
            faulted = true;
            ASSERT_TRUE(w == 200U); /* 第 0 窗立锚不计时，第 200 窗满 4000 拍精准触发 */
            break;
        }
    }
    ASSERT_TRUE(faulted);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ENC_ERR);

    /* 2. 0 <-> 273 每 100 ms 往返摆动：不能因中途越过 273 格而提前重锚，满 4000 拍净位移 0 须锁故障 */
    MockBsp_Reset();
    g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_Fault_Init();
    ASSERT_TRUE(Servo_Enc_Init());
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.enc_cycles_step_on_read = 0U;
    Servo_Enc_SyncSpeedBaseline();

    raw = 100U;
    faulted = false;
    /* 第 0 窗立锚在 100 */
    for (uint32_t k = 0U; k < 20U; k++)
    {
        g_mock_bsp.enc_abz_cnt = raw;
        ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
    }
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false));

    /* 前 100 窗走 +280 格（到达 380），后 100 窗走 -280 格（回到 100），第 200 窗满 4000 拍净位移 = 0 */
    for (uint32_t w = 1U; w <= 200U; w++)
    {
        int16_t step_sum = (w <= 100U) ? ((w <= 70U) ? 4 : 0) : ((w <= 170U) ? -4 : 0);
        for (uint32_t k = 0U; k < 20U; k++)
        {
            if (k == 0U)
            {
                raw = (uint16_t)((int32_t)raw + (int32_t)step_sum);
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        if (!Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false))
        {
            faulted = true;
            ASSERT_TRUE(w == 200U);
            break;
        }
    }
    ASSERT_TRUE(faulted);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_ENC_ERR);

    /* 3. 再生强制零立即撤窗 + 实测电流“9 低 1 高”超 10 窗漏桶撤窗（不误报）+ 正常 30 rpm 持续跑不误报 */
    MockBsp_Reset();
    g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_Fault_Init();
    ASSERT_TRUE(Servo_Enc_Init());
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    ASSERT_TRUE(Servo_Enc_ColdStartSeed());
    g_mock_bsp.enc_cycles_step_on_read = 0U;
    Servo_Enc_SyncSpeedBaseline();

    raw = 100U;
    for (uint32_t w = 0U; w < 191U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.0f, 1.1f, 1.5f, true));
    for (uint32_t w = 0U; w < 190U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false));
    }

    /* “9 低 1 高”循环不得被误判为持续高转矩 */
    Servo_Enc_ResetProtections();
    for (uint32_t w = 0U; w < 250U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        const float iq_m = ((w % 10U) == 0U) ? 1.1f : 0.2f;
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, iq_m, 1.5f, false));
    }

    /* 4. SPEED 模式超速门槛 3000 rpm（1800 rpm 不触发，3100+ rpm 连续 3 滤波窗触发） */
    Servo_Enc_ResetProtections();
    for (uint32_t w = 0U; w < 30U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 6U);
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false));
    }
    ASSERT_TRUE(Servo_Enc_GetSpeedRadS() > 150.0f);

    bool overspeed_hit = false;
    for (uint32_t w = 0U; w < 30U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 15U);
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
        }
        if (!Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 0.2f, 0.2f, 1.5f, false))
        {
            overspeed_hit = true;
            break;
        }
    }
    ASSERT_TRUE(overspeed_hit);
    ASSERT_TRUE(Servo_Fault_GetFirst() == SERVO_FAULT_OVERSPEED);
}

/* M4.3 Stage C T3 反例（S5/P1-3）：降采样合法值、帧间单拍 30.5 V 尖峰、D=200 STEP_APPLIED 跨窗锁存与全空窗 NAN */
static void test_scope_m43_decimation_aggregation_gap_and_step_event(void)
{
    MockBsp_Reset();
    Servo_Scope_Init();

    /* 1. 非法 decim 必须拒收 */
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(0U, true));
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(10U, true));
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(100U, true));
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);

    /* 2. D=200：第 0 帧单点直录，第 1 窗（200 拍）第 15 拍注入 30.5 V + STEP_APPLIED + REGEN_CLAMP，
          第 2 窗全空（200 拍均 sample_valid=false），其余填满 256 帧后导出核验 CSV */
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(200U, true));
    ASSERT_TRUE(Servo_Scope_GetDecim() == 200U);
    ASSERT_TRUE(Servo_Scope_IsSpeedMode());
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(20U, true)); /* 录波期间禁止重臂 */

    uint32_t seq = 1000U;
    ServoScopeFrame_t s;
    memset(&s, 0, sizeof(s));
    s.seq = seq++;
    s.id_ref = 300.0f;
    s.id_meas = 299.5f;
    s.vbus = 24.0f;
    s.timing_ticks = 1900U;
    s.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
    Servo_Scope_CaptureSampleFromIsr(&s, true); /* 第 0 帧 */
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_RECORDING);

    /* 第 1 窗（200 拍）：第 15 拍尖峰 30.5 V + STEP_APPLIED + REGEN_CLAMP + timing=2350，其余恢复 24.0 V */
    for (uint32_t k = 1U; k <= 200U; k++)
    {
        memset(&s, 0, sizeof(s));
        s.seq = seq++;
        s.id_ref = 400.0f;
        s.id_meas = 380.0f;
        s.iq_meas = 0.5f;
        s.vd_req = 0.6f;
        s.vd_eff = 0.5f;
        s.vbus = (k == 15U) ? 30.5f : 24.0f;
        s.timing_ticks = (k == 15U) ? 2350U : 1950U;
        s.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
        if (k == 15U)
        {
            s.flags |= SERVO_SCOPE_FLAG_STEP_APPLIED | SERVO_SCOPE_FLAG_REGEN_CLAMP;
        }
        Servo_Scope_CaptureSampleFromIsr(&s, true);
    }

    /* 第 2 窗（200 拍全无效）：不得伪造 0 V，必须标 GAP 且 vbus = nan */
    for (uint32_t k = 1U; k <= 200U; k++)
    {
        memset(&s, 0, sizeof(s));
        s.seq = seq++;
        Servo_Scope_CaptureSampleFromIsr(&s, false);
    }

    /* 补齐剩余 253 帧至 256 帧满 */
    for (uint32_t f = 3U; f < BOARD_SCOPE_FRAMES; f++)
    {
        for (uint32_t k = 1U; k <= 200U; k++)
        {
            memset(&s, 0, sizeof(s));
            s.seq = seq++;
            s.id_ref = 400.0f;
            s.id_meas = 400.0f;
            s.vbus = 24.1f;
            s.timing_ticks = 2000U;
            s.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
            Servo_Scope_CaptureSampleFromIsr(&s, true);
        }
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    /* 安全态（MOE=0）导出 CSV，核对第 1 帧包含 30.50、2350 与 STEP_APPLIED/REGEN_CLAMP/SPEED_MODE，第 2 帧含 GAP */
    g_mock_bsp.moe_enabled = false;
    ASSERT_TRUE(Servo_Scope_StartExport());
    ASSERT_TRUE(!Servo_Scope_ArmWithDecim(1U, false)); /* 导出期间禁止重臂 */
    bool finished = false;
    while (!finished)
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&finished));
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "1200,400.0000,380.0000,0.5000,0.6000,0.5000,30.50,2350,") != NULL);
    /* 验证第 1 帧 flags = TIMING_VALID(1) | MOE(2) | SPEED_MODE(16) | REGEN_CLAMP(32) | STEP_APPLIED(128) = 179 */
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, ",30.50,2350,179\r\n") != NULL);
    /* 验证第 2 帧 seq=1400 为空窗（flags = SPEED_MODE(16) | GAP(64) = 80，不含 0.00 V 伪造值） */
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "1400,0.0000,0.0000,0.0000,0.0000,0.0000,") != NULL);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, ",0,80\r\n") != NULL);
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "1400,0.0000,0.0000,0.0000,0.0000,0.0000,0.00,") == NULL);
}

/* M4.3 Stage C T4 反例 1（P0-1/S3/S4/P1-1）：热复位滞回带首样锁存、跨使能保持、CURR_ROT 再生双封、末拍解限防回弹与 vbus_peak 清零 */
static void test_app_m43_regen_cross_enable_thermal_reset_and_window_lock(void)
{
    /* 1. 热复位首样 26.5 V（滞回带 26~27 V 内）自动锁存 regen_active=1，降至 26.0 V 自动退出 */
    MockBsp_Reset();
    MockBsp_SetVbusVolts(26.5f);
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_mock_bsp.auto_adc_on_tick = false;
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.regen_active == 1U);
    ASSERT_TRUE(g_servo.vbus_peak_v >= 26.4f);

    MockBsp_SetVbusVolts(26.0f);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.regen_active == 0U);

    /* 2. CURR_ROT 同样受 27/26 V 再生限流保护，且停机回 IDLE 后在 26.5 V 重使能绝不清零 regen_active */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U; /* seed_abz = 100 */
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.iq_limit_cmd = 1.2f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    /* 先在 24 V 冲高到 27.2 V 触发锁存 */
    MockBsp_SetVbusVolts(27.2f);
    g_servo.iq_ref_cmd = -0.5f;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.regen_active == 1U);
    /* 静止方向不可信（dir == 0）+ 高压 => 显式双封 [0, 0] */
    ASSERT_TRUE(g_servo.regen_dir_state == 0);
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 1e-6f);
    ASSERT_TRUE(g_servo.regen_clamped == 1U);

    /* 停机回 IDLE，母线落至 26.5 V（滞回带内），重新使能进入 RUNNING：regen_active 必须保持为 1 */
    MockBsp_SetVbusVolts(26.5f);
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.regen_active == 1U);

    /* vbus_peak_v 单写者锁存最高值 27.2 V；清零指令由 ISR 消费后重锁 26.5 V */
    ASSERT_TRUE(g_servo.vbus_peak_v >= 27.1f);
    g_servo.vbus_peak_clear_cmd = 1U;
    Servo_App_Poll();
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.vbus_peak_v, 26.5f, 0.1f);

    /* 3. SERVO_MODE_SPEED 慢窗末拍解除滞回防旧制动回弹（P1-1 核心反例） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.iq_limit_cmd = 2.0f; /* SPEED 模式须被硬上限 1.5 A 钳位 */
    g_servo.speed_kp_cmd = 0.02f;
    g_servo.speed_ki_cmd = 0.50f;
    g_servo.speed_accel_cmd = 5000.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.accepted_drive_mode == (uint8_t)SERVO_MODE_SPEED);

    /* 先在 24 V 下稳定正转 ~293 rpm（每拍 +1 格）并建立负制动积分（给较低目标 100 rpm 减速） */
    uint16_t raw = g_mock_bsp.enc_abz_cnt;
    g_servo.speed_ref_rpm_cmd = 300.0f;
    Servo_App_Poll();
    for (uint32_t w = 0U; w < 20U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.regen_dir_state == 1);

    /* 切低目标 100 rpm 跑 5 窗产生负制动输出（speed_iq_eff < 0） */
    g_servo.speed_ref_rpm_cmd = 100.0f;
    Servo_App_Poll();
    for (uint32_t w = 0U; w < 5U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.speed_iq_eff < -0.05f);

    /* 新一慢窗：前 19 拍母线飙至 27.3 V（压紧交集 [0, 1.5]），第 20 拍骤降回 25.0 V 退出滞回 */
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        MockBsp_SetVbusVolts((k < 20U) ? 27.3f : 25.0f);
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
        /* 包含第 20 拍在内：写 CCR 时绝不能因末拍退出滞回而突然回弹负制动指令 */
        ASSERT_TRUE(g_servo.iq_ref_applied >= 0.0f);
    }
    /* 第 20 拍 1 kHz 速度 PI 用本窗最严交集 [0, 1.5] 结算后，发布的 held eff 须 >= 0（旧负积分已泄放） */
    ASSERT_TRUE(g_servo.speed_iq_eff >= 0.0f);
}

/* M4.3 Stage C T4 反例 2（P0-3/P1-1/P1-3）：连续 4 次 miss 当场封波、DWT 整 IRQ 缺失、Break 抢占发布、速度阶跃与双向互斥 */
static void test_app_m43_miss_4th_fault_dwt_irq_gap_break_gen_and_speed_step(void)
{
    /* 1. 连续第 4 次配对 miss 在 miss 分支当场封波锁 ENC_ERR（不等下次成功采样），且 miss 期间不污染 vbus_peak_v */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    const float peak_before_miss = g_servo.vbus_peak_v;
    MockBsp_SetVbusVolts(31.0f);
    g_mock_bsp.read_injected_ok = false;
    for (uint32_t m = 1U; m <= 3U; m++)
    {
        Servo_App_OnAdcIrq();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
        ASSERT_FLOAT_NEAR(g_servo.vbus_peak_v, peak_before_miss, 1e-4f);
    }
    Servo_App_OnAdcIrq(); /* 第 4 次连续 miss：当场封波 */
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ENC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 2. 整 IRQ 缺失硬件 DWT 独立检测（两拍间隔 > 225 us = 38250 cycles 当场封波锁 ADC_ERR） */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    g_mock_bsp.enc_cycles += 8500U; /* 50 us 正常 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_mock_bsp.enc_cycles += 40000U; /* 235 us > 225 us 整 IRQ 缺失 */
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 3. Break 抢占 1 kHz 速度 PI 发布临界区：拒绝旧代发布且清零 speed_iq_eff */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.speed_ref_rpm_cmd = 400.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.speed_ref_rpm_cmd = 400.0f;
    Servo_App_Poll();

    for (uint32_t k = 1U; k <= 19U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    /* 在第 20 拍 1 kHz 速度 PI 算完准备进入 PRIMASK 发布前注入优先级 0 Break */
    g_mock_bsp.inject_break_before_fault_critical = true;
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_OCP_HW);
    ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, 0.0f, 0.0f);

    /* 4. 速度阶跃同步触发 + D=20 降采样 CSV + 同轮双命令互斥 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.scope_decim_cmd = 20U;
    g_servo.speed_step_target_rpm = 400.0f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;

    /* 同次 Poll 同时写 speed_step_trigger_cmd 与 scope_cmd 须双向互斥拒收 */
    g_servo.speed_step_trigger_cmd = 1U;
    g_servo.scope_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);

    /* 单独触发速度阶跃（D=20），跑满 256 帧（第 0 帧 + 255*20 = 5101 拍）并验证事件拍号与 CSV */
    g_servo.speed_step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);
    for (uint32_t k = 0U; k < 5120U; k++)
    {
        Servo_App_OnAdcIrq();
        if (Servo_Scope_GetState() == SCOPE_FULL)
        {
            break;
        }
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(g_servo.speed_step_consume_seq > 0U);
    ASSERT_TRUE(g_servo.speed_step_ccr_seq > g_servo.speed_step_consume_seq);

    /* 封波安全态导出 CSV，核对含 STEP_APPLIED 位（128）且共导出 1 头 + 256 行 */
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_servo.scope_cmd = 2U;
    Servo_App_Poll();
    for (uint32_t i = 0U; i < 300U; i++)
    {
        if (Servo_Scope_GetState() != SCOPE_EXPORTING)
        {
            break;
        }
        Servo_App_Poll();
    }
    ASSERT_TRUE(g_servo.scope_export_ok == 1U);
    ASSERT_TRUE(g_mock_bsp.uart_lines == (BOARD_SCOPE_FRAMES + 1U));
}

/* M4.3 Stage C 自查补强反例：IDLE 长断档重同步、总 IRQ 完全停摆 Poll 级 225 us 封波、CURR_ROT 解限平滑恢复、导出失败重试 */
static void test_app_m43_idle_gap_curr_rot_slew_total_irq_hang_and_export_retry(void)
{
    /* 1. 总 IRQ 完全停摆（不再进入 Servo_App_OnAdcIrq，仅硬件 DWT 走过 235 us）：Servo_App_Poll 须当场封波锁 ADC_ERR */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    g_mock_bsp.enc_cycles += 40000U; /* 235 us 无任何 ADC ISR 进入 */
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_FAULT);
    ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
    ASSERT_TRUE(!g_mock_bsp.moe_enabled);

    /* 2. IDLE 态连续 10 拍 pair miss 断档后恢复有效采样再开波：不得误报 ENC_ERR 或虚高 11x 转速 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    g_mock_bsp.read_injected_ok = false;
    for (uint32_t m = 0U; m < 10U; m++)
    {
        g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + 1U);
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);

    g_mock_bsp.read_injected_ok = true;
    Servo_App_OnAdcIrq(); /* IDLE 恢复首拍：自动重同步测速基准 */
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);
    g_mock_bsp.auto_adc_on_tick = true;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);

    /* 3. CURR_ROT 再生压紧后 1 kHz 解限：不得一步回跳满额 -1.0 A，须按 20 A/s (1 mA/拍) 平滑恢复 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.iq_limit_cmd = 1.2f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    uint16_t raw = g_mock_bsp.enc_abz_cnt;
    for (uint32_t w = 0U; w < 10U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.regen_dir_state == 1);

    /* 施加 -1.0 A 制动指令 + 27.3 V 高压，窗内被压死在 0.0 A */
    g_servo.iq_ref_cmd = -1.0f;
    Servo_App_Poll();
    MockBsp_SetVbusVolts(27.3f);
    for (uint32_t k = 0U; k < 19U; k++)
    {
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
        ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 1e-6f);
    }
    /* 第 20 拍电压降至 25.0 V 退出滞回：当拍写 CCR 仍锁 0.0 A，1 kHz 结算后下一拍仅斜坡迈出 -0.001 A */
    MockBsp_SetVbusVolts(25.0f);
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 1e-6f);

    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, -0.001f, 1e-4f);

    /* 4. 录波导出失败重试：UART 失败保留 SCOPE_FULL 与锁定 decim/mode，恢复 UART 后重试导出成功回 IDLE */
    MockBsp_Reset();
    Servo_Scope_Init();
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    uint32_t seq = 1U;
    ServoScopeFrame_t sf;
    memset(&sf, 0, sizeof(sf));
    sf.vbus = 24.0f;
    sf.timing_ticks = 2000U;
    sf.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
    for (uint32_t i = 0U; i < (1U + (BOARD_SCOPE_FRAMES - 1U) * 20U); i++)
    {
        sf.seq = seq++;
        Servo_Scope_CaptureSampleFromIsr(&sf, true);
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);

    g_mock_bsp.moe_enabled = false;
    g_mock_bsp.uart_ok = false;
    ASSERT_TRUE(!Servo_Scope_StartExport());
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(Servo_Scope_GetDecim() == 20U);
    ASSERT_TRUE(Servo_Scope_IsSpeedMode());

    g_mock_bsp.uart_ok = true;
    g_mock_bsp.uart_len = 0U;
    g_mock_bsp.uart_lines = 0U;
    ASSERT_TRUE(Servo_Scope_StartExport());
    bool done = false;
    while (!done)
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&done));
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_IDLE);
    ASSERT_TRUE(g_mock_bsp.uart_lines == (BOARD_SCOPE_FRAMES + 1U));
}

/* M4.3 Stage C Gate 2 修复回归：短缺拍测速/GAP、窗内斜坡冻结、CURR_ROT 立即撤扭、IDLE 滑行>64格、4001拍/199ms抖动、跨Poll互斥与超时掩盖 */
static void test_app_m43_gate2_fixes_short_gap_freeze_slew_mutex_and_timing_mask(void)
{
    /* 1. 短缺拍（100 us = 17000 cycles = 2 拍）：1000 rpm 走 7 格不得误算成 2000 rpm，且撤方向信任并标录波 GAP */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_SPEED;
    g_servo.scope_decim_cmd = 20U;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);

    uint16_t raw = g_mock_bsp.enc_abz_cnt;
    /* 先以约 1025 rpm（每拍约 3.5 格：交替 +3/+4 格）稳定跑 15 窗 */
    for (uint32_t w = 0U; w < 15U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
            g_mock_bsp.enc_abz_cnt = raw;
            g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
            Servo_App_OnAdcIrq();
        }
    }
    ASSERT_TRUE(g_servo.regen_dir_state == 1);
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    /* 首拍落第 0 帧 */
    raw = (uint16_t)(raw + 3U);
    g_mock_bsp.enc_abz_cnt = raw;
    g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
    Servo_App_OnAdcIrq();

    /* 注入 1 次 100 us (2 拍) 短缺拍 + 7 格位移（仍为 ~1025 rpm，而非 2050 rpm） */
    raw = (uint16_t)(raw + 7U);
    g_mock_bsp.enc_abz_cnt = raw;
    g_mock_bsp.enc_cycles += (2U * BOARD_PWM_PERIOD_CYCLES);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
    ASSERT_TRUE(g_servo.regen_dir_state == 0); /* 短缺拍必须立即撤方向信任 */
    /* 补齐本 1 kHz 窗，验证测速接近 1025 rpm 而非翻倍到 2000 rpm */
    for (uint32_t k = 0U; k < 20U; k++)
    {
        raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
    }
    const float rpm_after_gap = Servo_Enc_GetSpeedRadS() * 9.5492966f;
    ASSERT_TRUE((rpm_after_gap > 850.0f) && (rpm_after_gap < 1250.0f));

    /* 2. 末拍退出滞回时速度斜坡仍按窗内约束冻结（不偷跑） */
    g_servo.speed_ref_rpm_cmd = 1000.0f;
    g_servo.speed_accel_cmd = 5000.0f;
    Servo_App_Poll();
    /* 直接以斜坡首次更新对齐慢环，不能假定前面的缺拍恰好停在窗末。 */
    for (uint32_t k = 0U; (k < 20U) && (g_servo.speed_ramp_rpm == 0.0f); k++)
    {
        raw = (uint16_t)(raw + 3U);
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
    }
    ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, 5.0f, 1e-3f);
    for (uint32_t w = 0U; w < 4U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
            g_mock_bsp.enc_abz_cnt = raw;
            g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
            Servo_App_OnAdcIrq();
        }
    }
    const float ramp_before = g_servo.speed_ramp_rpm;
    ASSERT_TRUE(ramp_before > 10.0f);
    g_servo.speed_ref_rpm_cmd = 0.0f; /* 目标低于当前斜坡：请求减速（需要负转矩，被正向再生围栏禁止） */
    Servo_App_Poll();
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        MockBsp_SetVbusVolts((k < 20U) ? 27.3f : 25.0f);
        raw = (uint16_t)(raw + ((k & 1U) ? 4U : 3U));
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(g_servo.regen_active == 0U);
    ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, ramp_before, 1e-3f);
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        raw = (uint16_t)(raw + 3U);
        g_mock_bsp.enc_abz_cnt = raw;
        g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
        Servo_App_OnAdcIrq();
        ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, (k < 20U) ? ramp_before : ramp_before - 5.0f, 1e-3f);
    }

    /* 3. CURR_ROT 再生解限恢复中途主动撤扭/反向：立即放行不拖尾 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_ROT;
    g_servo.iq_limit_cmd = 1.2f;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    raw = g_mock_bsp.enc_abz_cnt;
    for (uint32_t w = 0U; w < 10U; w++)
    {
        for (uint32_t k = 0U; k < 20U; k++)
        {
            raw = (uint16_t)(raw + 1U);
            g_mock_bsp.enc_abz_cnt = raw;
            Servo_App_OnAdcIrq();
        }
    }
    g_servo.iq_ref_cmd = -1.0f;
    Servo_App_Poll();
    MockBsp_SetVbusVolts(27.3f);
    for (uint32_t k = 0U; k < 19U; k++)
    {
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
    }
    MockBsp_SetVbusVolts(25.0f);
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq(); /* 1 kHz 解限 */
    for (uint32_t k = 0U; k < 50U; k++)
    {
        raw = (uint16_t)(raw + 1U);
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
    }
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, -0.050f, 2e-3f);
    /* 中途直接撤扭到 +0.3 A：下一拍立刻放行 +0.3 A，绝不拖着 -0.049 A */
    g_servo.iq_ref_cmd = 0.3f;
    Servo_App_Poll();
    raw = (uint16_t)(raw + 1U);
    g_mock_bsp.enc_abz_cnt = raw;
    Servo_App_OnAdcIrq();
    ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.3f, 1e-5f);

    /* 4. IDLE 态滑行超 64 格 + 11 次 pair miss 断档后恢复：重锚位置不误锁 ENC_ERR */
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    g_mock_bsp.read_injected_ok = false;
    for (uint32_t m = 0U; m < 11U; m++)
    {
        raw = (uint16_t)(raw + 8U); /* 累计滑行 88 格 > 64 格 */
        g_mock_bsp.enc_abz_cnt = raw;
        Servo_App_OnAdcIrq();
    }
    g_mock_bsp.read_injected_ok = true;
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.fault_mask == SERVO_FAULT_NONE);
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);

    /* 5. 堵转窗 4001 拍缺样按比例抬高门限(274 格) + 199 ms 命令抖动到 0.89 A 不清锚 */
    for (uint32_t counts = 273U; counts <= 274U; counts++)
    {
        MockBsp_Reset();
        g_mock_bsp.enc_cycles_step_on_read = BOARD_ENC_CYCLES_PER_MS;
        g_mock_bsp.enc_spi_raw = 1600U;
        Servo_Fault_Init();
        ASSERT_TRUE(Servo_Enc_Init());
        ASSERT_TRUE(Servo_Enc_SetZeroValid(true, 100));
        ASSERT_TRUE(Servo_Enc_ColdStartSeed());
        g_mock_bsp.enc_cycles_step_on_read = 0U;
        Servo_Enc_SyncSpeedBaseline();
        raw = 100U;
        ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, 1.1f, 1.1f, 1.5f, false)); /* 立锚 */
        for (uint32_t w = 1U; w <= 199U; w++)
        {
            if (w <= 136U)
            {
                raw = (uint16_t)(raw + 2U); /* 累计走 272 格 */
            }
            g_mock_bsp.enc_abz_cnt = raw;
            ASSERT_TRUE(Servo_Enc_StepFastDt(1U));
            /* 第 199 窗命令短跌到 0.89 A（< 0.90 A 但非撤扭），不得清锚 */
            const float cmd_iq = (w == 199U) ? 0.89f : 1.1f;
            ASSERT_TRUE(Servo_Enc_Step1kHzMt(20U, true, true, BOARD_M43_OVERSPEED_RPM, cmd_iq, 1.1f, 1.5f, false));
        }
        /* 第 200 窗跨 21 拍：累计 4001 拍，273 格须拒绝，274 格恰好通过。 */
        g_mock_bsp.enc_abz_cnt = (uint16_t)(100U + counts);
        ASSERT_TRUE(Servo_Enc_StepFastDt(2U));
        const bool ok = Servo_Enc_Step1kHzMt(21U, true, true, BOARD_M43_OVERSPEED_RPM,
                                               1.1f, 1.1f, 1.5f, false);
        ASSERT_TRUE(ok == (counts == 274U));
        ASSERT_TRUE(Servo_Fault_GetFirst() == ((counts == 274U) ? SERVO_FAULT_NONE : SERVO_FAULT_ENC_ERR));
    }

    /* 6. 跨 Poll 互斥（已激活阶跃不被下一轮 FRA 抢走）+ 窗内 19 正常 + 1 超时不掩盖 TIMING_VALID 失效 */
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.step_id_target = 0.5f;
    g_servo.step_trigger_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);
    g_servo.fra_cmd = 1U;
    Servo_App_Poll(); /* 下一轮 Poll 尝试启动 FRA 必须被拒绝 */
    ASSERT_TRUE(g_servo.fra_state == 0U);

    MockBsp_Reset();
    Servo_Scope_Init();
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    ServoScopeFrame_t tf;
    memset(&tf, 0, sizeof(tf));
    tf.vbus = 24.0f;
    tf.timing_ticks = 2000U;
    tf.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
    tf.seq = 1U;
    Servo_Scope_CaptureSampleFromIsr(&tf, true); /* 第 0 帧 */
    for (uint32_t k = 1U; k <= 20U; k++)
    {
        tf.seq = 1U + k;
        tf.flags = (k == 10U) ? SERVO_SCOPE_FLAG_MOE_ENABLED
                              : (SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED);
        tf.timing_ticks = (k == 10U) ? 0U : 2000U;
        Servo_Scope_CaptureSampleFromIsr(&tf, true);
    }
    for (uint32_t f = 2U; f < BOARD_SCOPE_FRAMES; f++)
    {
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            tf.seq++;
            tf.flags = SERVO_SCOPE_FLAG_TIMING_VALID | SERVO_SCOPE_FLAG_MOE_ENABLED;
            tf.timing_ticks = 2000U;
            Servo_Scope_CaptureSampleFromIsr(&tf, true);
        }
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    g_mock_bsp.moe_enabled = false;
    ASSERT_TRUE(Servo_Scope_StartExport());
    bool ex_done = false;
    while (!ex_done)
    {
        ASSERT_TRUE(Servo_Scope_PollExport(&ex_done));
    }
    /* 第 1 帧 seq=21 的 flags 只能有 MOE(2) | SPEED_MODE(16) = 18，不能含 TIMING_VALID(1) */
    ASSERT_TRUE(strstr(g_mock_bsp.uart_buf, "21,0.0000,0.0000,0.0000,0.0000,0.0000,24.00,2000,18\r\n") != NULL);
}

static bool rotation_test_start(uint8_t mode)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    if (!Servo_Enc_SetZeroValid(true, 100))
    {
        return false;
    }
    g_servo.drive_mode = mode;
    g_servo.scope_decim_cmd = 20U;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    return (g_servo.state == SERVO_STATE_RUNNING) && g_mock_bsp.moe_enabled;
}

static bool speed_test_start(void)
{
    return rotation_test_start(SERVO_MODE_SPEED);
}

static void speed_test_tick(uint16_t delta)
{
    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + delta);
    g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
    Servo_App_OnAdcIrq();
}

static void test_app_idle_irq_gap_and_running_deadline(void)
{
    ASSERT_TRUE(speed_test_start());
    /* 6.144 格/拍约 1800 rpm；停机到恢复之间不进 ISR，也没有配对漏采。 */
    for (uint32_t k = 0U; k < 400U; k++)
    {
        speed_test_tick((k % 7U == 0U) ? 7U : 6U);
    }
    ASSERT_TRUE(Servo_Enc_GetSpeedRadS() > 175.0f);
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE(g_servo.state == SERVO_STATE_IDLE);
    const uint32_t misses = g_servo.adc_pair_miss_cnt;
    g_mock_bsp.enc_cycles += 12U * BOARD_PWM_PERIOD_CYCLES;
    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + 74U);
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(g_servo.adc_pair_miss_cnt == misses);
    ASSERT_TRUE(Servo_Enc_GetAbzCnt() == g_mock_bsp.enc_abz_cnt);
    ASSERT_FLOAT_NEAR(Servo_Enc_GetSpeedRadS(), 0.0f, 0.0f);
    ASSERT_TRUE(Servo_Enc_GetRegenDirection() == 0);
    speed_test_tick(6U);
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !Servo_Fault_HasAny());

    ASSERT_TRUE(BOARD_IRQ_MAX_GAP_CYCLES == 38250U);
    for (uint32_t poll = 0U; poll <= 1U; poll++)
    {
        ASSERT_TRUE(speed_test_start());
        speed_test_tick(0U);
        g_mock_bsp.enc_cycles += BOARD_IRQ_MAX_GAP_CYCLES - 1U;
        Servo_App_Poll();
        ASSERT_TRUE(g_servo.state == SERVO_STATE_RUNNING);
        g_mock_bsp.enc_cycles++;
        if (poll != 0U)
        {
            Servo_App_Poll();
        }
        else
        {
            Servo_App_OnAdcIrq();
        }
        ASSERT_TRUE(g_servo.first_fault == SERVO_FAULT_ADC_ERR);
        ASSERT_TRUE((g_servo.state == SERVO_STATE_FAULT) && !g_mock_bsp.moe_enabled);
    }
}

static void test_app_speed_step_break_during_duty_write(void)
{
    ASSERT_TRUE(speed_test_start());
    g_servo.speed_step_target_rpm = 400.0f;
    g_servo.speed_step_trigger_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t k = 0U; (k < 800U) && (g_servo.speed_step_consume_seq == 0U); k++)
    {
        speed_test_tick(0U);
    }
    const uint32_t consumed = g_servo.speed_step_consume_seq;
    ASSERT_TRUE((consumed != 0U) && (g_servo.speed_step_ccr_seq == 0U));
    g_mock_bsp.set_duty_hook = Servo_App_OnBreakIrq;
    speed_test_tick(0U);
    ASSERT_TRUE(g_mock_bsp.set_duty_hook == NULL);
    ASSERT_TRUE((g_servo.first_fault == SERVO_FAULT_OCP_HW) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(g_servo.speed_step_consume_seq == consumed);
    ASSERT_TRUE(g_servo.speed_step_ccr_seq == 0U);
}

static void test_app_fra_export_reverse_gates(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    Servo_App_Init();
    g_servo.drive_mode = (uint8_t)SERVO_MODE_CURR_LOCK;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    g_servo.fra_cmd = 1U;
    Servo_App_Poll();
    for (uint32_t k = 0U; k < 16791U; k++)
    {
        Servo_App_OnAdcIrq();
    }
    g_servo.pwm_enable_cmd = 0U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.fra_state == 2U) && (g_servo.state == SERVO_STATE_IDLE));

    /* 在同一毫秒内手动封波，排除 RUNNING 和 MOE 两个门禁的干扰，只剩标定持权。 */
    g_mock_bsp.auto_adc_on_tick = true; /* 开波预检等待一帧新鲜 ADC */
    g_servo.zero_cal_cmd = 1U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    ASSERT_TRUE(Servo_ZeroCal_IsActive() && (g_servo.state == SERVO_STATE_RUNNING));
    const uint32_t locked_tick = BSP_Power_GetTickMs();
    g_servo.pwm_enable_cmd = 0U;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.state == SERVO_STATE_IDLE) && !g_mock_bsp.moe_enabled);
    ASSERT_TRUE(Servo_ZeroCal_IsActive() && (g_servo.fra_state == 2U));
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(BSP_Power_GetTickMs() == locked_tick);
    ASSERT_TRUE((g_servo.fra_cmd == 0U) && (g_mock_bsp.uart_lines == 0U));
    g_servo.zero_cal_cmd = 2U;
    MockBsp_AdvanceMs(1U);
    Servo_App_Poll();
    ASSERT_TRUE(!Servo_ZeroCal_IsActive() && !Servo_Fault_HasAny());

    g_servo.scope_cmd = 1U;
    Servo_App_Poll();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_ARMED);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.fra_cmd == 0U) && (g_mock_bsp.uart_lines == 0U));
    Servo_App_OnAdcIrq();
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_RECORDING);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE((g_servo.fra_cmd == 0U) && (g_mock_bsp.uart_lines == 0U));
    for (uint32_t k = 1U; k < BOARD_SCOPE_FRAMES; k++)
    {
        Servo_App_OnAdcIrq();
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.uart_lines == 2U);
    g_servo.fra_cmd = 2U;
    Servo_App_Poll();
    ASSERT_TRUE(g_mock_bsp.uart_lines == 3U);
    const char *first = strchr(g_mock_bsp.uart_buf, '\n');
    ASSERT_TRUE(first != NULL);
    const char *second = strchr(first + 1, '\n');
    ASSERT_TRUE(second != NULL);
    float f1 = 0.0f;
    float f2 = 0.0f;
    ASSERT_TRUE((sscanf(first + 1, "%f", &f1) == 1) && (sscanf(second + 1, "%f", &f2) == 1));
    ASSERT_TRUE(f2 > f1);
    for (uint32_t k = 0U; k < 12U; k++)
    {
        Servo_App_Poll();
    }
    ASSERT_TRUE((g_mock_bsp.uart_lines == 15U) && (g_servo.fra_export_ok == 1U));
    ASSERT_TRUE(strstr(first, "freq_hz") == NULL);
}

static void test_app_regen_last_tick_scope_flags(void)
{
    for (uint32_t motor = 0U; motor <= 1U; motor++)
    {
        ASSERT_TRUE(speed_test_start());
        const float target = (motor != 0U) ? 500.0f : 5.0f;
        const float req = (motor != 0U) ? 2.0f : -0.2f;
        g_servo.iq_limit_cmd = 1.5f;
        g_servo.speed_kp_cmd = 0.0f;
        g_servo.speed_ki_cmd = 0.0f;
        g_servo.speed_accel_cmd = 5000.0f;
        g_servo.speed_ref_rpm_cmd = target;
        Servo_App_Poll();
        /* 以首次更新同步慢窗。每拍 +1 格 = 292.96875 rpm，等滤波及斜坡收敛。 */
        for (uint32_t k = 0U; (k < 20U) && (g_servo.speed_ramp_rpm == 0.0f); k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(g_servo.speed_ramp_rpm > 0.0f);
        for (uint32_t k = 1U; k < 120U * 20U; k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
        speed_test_tick(1U); /* 第 0 帧与慢窗末拍对齐 */
        ASSERT_FLOAT_NEAR(g_servo.speed_ramp_rpm, target, 1e-3f);
        ASSERT_TRUE(g_servo.regen_dir_state == 1);
        g_servo.speed_kp_cmd = req / ((target - 292.96875f) * 0.104719755f);
        Servo_App_Poll();
        MockBsp_SetVbusVolts(27.3f);
        for (uint32_t k = 1U; k < 20U; k++)
        {
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_active == 1U) && (g_servo.regen_clamped == 0U));
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, 0.0f, 0.0f);
        }
        MockBsp_SetVbusVolts(25.0f);
        speed_test_tick(1U); /* 旧请求 0，只有慢环刚发布的制动限流能触发第 1 帧事件 */
        ASSERT_TRUE(g_servo.regen_active == 0U);
        ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, req, 1e-4f);
        ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, (motor != 0U) ? 1.5f : 0.0f, 1e-5f);

        /* 再让快环看到上窗试算值，正向普通饱和也不能误记再生事件。 */
        MockBsp_SetVbusVolts(27.3f);
        for (uint32_t k = 0U; k < 20U; k++)
        {
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_clamped != 0U) == (motor == 0U));
        }
        g_servo.pwm_enable_cmd = 0U;
        Servo_App_Poll();
        for (uint32_t k = 3U * 20U; k <= (BOARD_SCOPE_FRAMES * 20U); k++)
        {
            if (Servo_Scope_GetState() == SCOPE_FULL)
            {
                break;
            }
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
        ASSERT_TRUE(Servo_Scope_StartExport());
        bool done = false;
        for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
        {
            const uint32_t pos = g_mock_bsp.uart_len;
            ASSERT_TRUE(Servo_Scope_PollExport(&done));
            if (i <= 2U)
            {
                unsigned int flags = 0U;
                ASSERT_TRUE(sscanf(&g_mock_bsp.uart_buf[pos], "%*u,%*f,%*f,%*f,%*f,%*f,%*f,%*u,%u", &flags) == 1);
                ASSERT_TRUE((flags & SERVO_SCOPE_FLAG_SPEED_MODE) != 0U);
                ASSERT_TRUE(((flags & SERVO_SCOPE_FLAG_REGEN_CLAMP) != 0U) == ((i != 0U) && (motor == 0U)));
            }
        }
        ASSERT_TRUE(done);
    }
}

/* 正转再生只禁负半轴；调大普通限幅不能把旧窗正向上限误算成再生。 */
static void test_app_regen_limit_raise_within_window(void)
{
    for (uint32_t mode = 0U; mode < 2U; mode++)
    {
        const bool speed = (mode != 0U);
        ASSERT_TRUE(rotation_test_start(speed ? SERVO_MODE_SPEED : SERVO_MODE_CURR_ROT));
        g_servo.iq_limit_cmd = 1.5f;
        g_servo.speed_kp_cmd = 0.0f;
        g_servo.speed_ki_cmd = 0.0f;
        g_servo.speed_accel_cmd = 5000.0f;
        g_servo.speed_ref_rpm_cmd = 500.0f;
        Servo_App_Poll();
        /* 每拍 +1 格，对齐首次非零测速的慢窗末拍，再等斜坡与滤波收敛。 */
        for (uint32_t k = 0U; (k < 60U) && (Servo_Enc_GetSpeedRadS() == 0.0f); k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Enc_GetSpeedRadS() > 0.0f);
        for (uint32_t k = 0U; k < 120U * 20U; k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(g_servo.regen_dir_state == 1);
        g_servo.speed_kp_cmd = 1.0f / ((500.0f - 292.96875f) * 0.104719755f);
        Servo_App_Poll();
        for (uint32_t k = 1U; k < 20U; k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_ArmWithDecim(speed ? 20U : 1U, speed));
        speed_test_tick(1U); /* 第 0 帧：速度环预先发布 +1 A，验证快环硬围栏。 */
        if (speed)
        {
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, 1.0f, 1e-4f);
        }
        g_servo.iq_limit_cmd = 0.5f;
        g_servo.iq_ref_cmd = 0.5f;
        Servo_App_Poll();
        MockBsp_SetVbusVolts(27.3f);
        for (uint32_t k = 1U; k <= 20U; k++)
        {
            if (k == 10U)
            {
                g_servo.iq_limit_cmd = 1.5f;
                g_servo.iq_ref_cmd = 1.0f;
                Servo_App_Poll();
            }
            if (k == 20U)
            {
                MockBsp_SetVbusVolts(25.0f);
            }
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_active != 0U) == (k < 20U));
            ASSERT_TRUE(g_servo.regen_clamped == 0U);
            ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.5f, 1e-5f);
        }
        if (speed)
        {
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_req, 1.0f, 1e-4f);
            ASSERT_FLOAT_NEAR(g_servo.speed_iq_eff, 0.5f, 1e-5f);
        }
        speed_test_tick(1U);
        /* CURR_ROT 不应按 20 A/s 慢爬；SPEED 仍持有上窗 PI 的有效值。 */
        ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, speed ? 0.5f : 1.0f, 1e-5f);
        ASSERT_TRUE(g_servo.regen_clamped == 0U);
        if (!speed)
        {
            /* 同一新窗先复现普通调限，再于末拍降压时请求负转矩，禁负掩码仍须有效。 */
            MockBsp_SetVbusVolts(27.3f);
            g_servo.iq_limit_cmd = 0.5f;
            Servo_App_Poll();
            speed_test_tick(1U);
            g_servo.iq_limit_cmd = 1.5f;
            Servo_App_Poll();
            for (uint32_t k = 3U; k < 20U; k++)
            {
                speed_test_tick(1U);
                ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.5f, 1e-5f);
                ASSERT_TRUE(g_servo.regen_clamped == 0U);
            }
            MockBsp_SetVbusVolts(25.0f);
            g_servo.iq_ref_cmd = -0.2f;
            Servo_App_Poll();
            speed_test_tick(1U);
            ASSERT_TRUE((g_servo.regen_active == 0U) && (g_servo.regen_clamped == 1U));
            ASSERT_FLOAT_NEAR(g_servo.iq_ref_applied, 0.0f, 0.0f);
        }
        g_servo.pwm_enable_cmd = 0U;
        Servo_App_Poll();
        for (uint32_t k = 0U; (k < 20U * BOARD_SCOPE_FRAMES) && (Servo_Scope_GetState() != SCOPE_FULL); k++)
        {
            speed_test_tick(1U);
        }
        ASSERT_TRUE(Servo_Scope_StartExport());
        bool done = false;
        for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
        {
            const uint32_t pos = g_mock_bsp.uart_len;
            ASSERT_TRUE(Servo_Scope_PollExport(&done));
            if (i <= (speed ? 1U : 40U))
            {
                unsigned int flags = 0U;
                ASSERT_TRUE(sscanf(&g_mock_bsp.uart_buf[pos], "%*u,%*f,%*f,%*f,%*f,%*f,%*f,%*u,%u", &flags) == 1);
                ASSERT_TRUE((flags & SERVO_SCOPE_FLAG_MOE_ENABLED) != 0U);
                ASSERT_TRUE(((flags & SERVO_SCOPE_FLAG_REGEN_CLAMP) != 0U) == (i == 40U));
            }
        }
        ASSERT_TRUE(done);
    }
}

static void test_scope_moe_drop_inside_decimated_window(void)
{
    MockBsp_Reset();
    Servo_Scope_Init();
    ASSERT_TRUE(Servo_Scope_ArmWithDecim(20U, true));
    ServoScopeFrame_t sample = {0};
    sample.vbus = 24.0f;
    sample.timing_ticks = 2000U;
    for (uint32_t k = 0U; k <= (BOARD_SCOPE_FRAMES - 1U) * 20U; k++)
    {
        sample.seq = k;
        sample.flags = SERVO_SCOPE_FLAG_TIMING_VALID;
        if (k != 10U)
        {
            sample.flags |= SERVO_SCOPE_FLAG_MOE_ENABLED;
        }
        Servo_Scope_CaptureSampleFromIsr(&sample, true);
    }
    ASSERT_TRUE(Servo_Scope_GetState() == SCOPE_FULL);
    ASSERT_TRUE(Servo_Scope_StartExport());
    bool done = false;
    for (uint32_t i = 0U; i < BOARD_SCOPE_FRAMES; i++)
    {
        const uint32_t pos = g_mock_bsp.uart_len;
        ASSERT_TRUE(Servo_Scope_PollExport(&done));
        unsigned int seq = 0U;
        unsigned int flags = 0U;
        ASSERT_TRUE(sscanf(&g_mock_bsp.uart_buf[pos], "%u,%*f,%*f,%*f,%*f,%*f,%*f,%*u,%u", &seq, &flags) == 2);
        ASSERT_TRUE(seq == i * 20U);
        /* 仅第 1 窗丢失 MOE；测时仍有效，无 GAP/FAULT，下一窗恢复。 */
        ASSERT_TRUE(flags == (SERVO_SCOPE_FLAG_SPEED_MODE | SERVO_SCOPE_FLAG_TIMING_VALID |
                              ((i == 1U) ? 0U : SERVO_SCOPE_FLAG_MOE_ENABLED)));
    }
    ASSERT_TRUE(done);
}

/* 主循环只传已解码目标。独立推进快环与毫秒时基，避免读 tick 时暗中补样。 */
static bool position_start(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    const bool ok = Servo_App_SetMode(SERVO_MODE_POSITION) && Servo_App_EnablePosition();
    g_mock_bsp.auto_adc_on_tick = false;
    return ok && g_mock_bsp.moe_enabled && g_servo.can_session_active;
}

static void position_ms(uint32_t ms, uint16_t delta)
{
    for (uint32_t k = 0U; k < ms; k++)
    {
        for (uint32_t tick = 0U; tick < 20U; tick++)
        {
            speed_test_tick(delta);
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
}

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
    RUN_TEST(test_can_feedback_emcy_and_hard_fault);
    RUN_TEST(test_position_regen_direction_and_speed_cap);
    RUN_TEST(test_position_quick_stop_braking);
    RUN_TEST(test_position_unconnected_wrap_and_late_frames);
    RUN_TEST(test_position_fault_classes_and_freshness);
    RUN_TEST(test_position_anchor_sequence_and_reentry);
    RUN_TEST(test_position_watchdogs_and_stop_deadline);
    RUN_TEST(test_position_coast_and_reset);
    RUN_TEST(test_position_idle_gap_and_fault_gap);
    RUN_TEST(test_position_reset_hysteresis_and_races);
    RUN_TEST(test_position_debug_mutex_and_regen);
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
    RUN_TEST(test_enc_m43_direction_clean_window_and_stale_revoke);
    RUN_TEST(test_enc_m43_freeze_4000ticks_oscillation_and_overspeed);
    RUN_TEST(test_scope_m43_decimation_aggregation_gap_and_step_event);
    RUN_TEST(test_app_m43_regen_cross_enable_thermal_reset_and_window_lock);
    RUN_TEST(test_app_m43_miss_4th_fault_dwt_irq_gap_break_gen_and_speed_step);
    RUN_TEST(test_app_m43_idle_gap_curr_rot_slew_total_irq_hang_and_export_retry);
    RUN_TEST(test_app_m43_gate2_fixes_short_gap_freeze_slew_mutex_and_timing_mask);

    RUN_TEST(test_app_idle_irq_gap_and_running_deadline);
    RUN_TEST(test_app_speed_step_break_during_duty_write);
    RUN_TEST(test_app_fra_export_reverse_gates);
    RUN_TEST(test_app_regen_last_tick_scope_flags);
    RUN_TEST(test_app_regen_limit_raise_within_window);
    RUN_TEST(test_scope_moe_drop_inside_decimated_window);

    TEST_SUMMARY();
}
