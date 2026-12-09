#include "servo_app.h"
#include "board_cfg.h"
#include "bsp_power.h"
#include "foc_svpwm.h"
#include "foc_transform.h"
#include "servo_fault.h"
#include "servo_openloop.h"
#include "servo_scope.h"
#include "foc_pi.h"

#include <math.h>
#include <stdbool.h>

#define SERVO_VBUS_LPF_ALPHA (0.1f)

ServoTelemetry_t g_servo;

static ServoOpenLoop_t s_openloop;
static volatile bool s_calib_done = false;
static bool s_vbus_inited = false;
static uint32_t s_tick_led = 0U;
static uint32_t s_tick_1ms = 0U;
static uint32_t s_last_adc_irq_cnt = 0U;
static uint8_t s_adc_stall_cnt = 0U;

static FocPi_t s_pi_d;                  /* d 轴电流环 PI（内部含 d 轴积分存钱罐 s_pi_d.integral） */
static FocPi_t s_pi_q;                  /* q 轴电流环 PI（内部含 q 轴积分存钱罐 s_pi_q.integral） */
static uint8_t s_prev_drive_mode;       /* 上一拍的驱动模式，用于检测模式切换 */
static volatile bool s_step_active;     /* 阶跃状态：true 表示正在倒计时等待第 32 帧打阶跃 */
static volatile uint32_t s_step_frames; /* 阶跃状态：已录前导稳态帧计数（到 32 帧触发阶跃） */

static void sync_fault_telemetry(void)
{
    /* 与优先级 0 TIM1 Break 共享故障镜像，用极短全中断原子区防止旧值覆写 Break 新锁存的故障 */
    uint32_t primask = BSP_Power_EnterFaultCritical();
    uint32_t mask = Servo_Fault_GetMask();
    uint32_t first = Servo_Fault_GetFirst();
    g_servo.fault_mask = mask;
    g_servo.first_fault = first;
    if (mask != SERVO_FAULT_NONE)
    {
        g_servo.state = SERVO_STATE_FAULT;
    }
    BSP_Power_ExitFaultCritical(primask);
}

static void update_stack_watermark(void)
{
    uint32_t size_bytes = BSP_Power_GetStackSizeBytes();
    uint32_t used_peak_bytes = BSP_Power_GetStackUsedPeakBytes();
    g_servo.stack_size_bytes = size_bytes;
    if (used_peak_bytes > g_servo.stack_peak_bytes)
    {
        g_servo.stack_peak_bytes = used_peak_bytes;
    }
    g_servo.stack_peak_pct = (size_bytes > 0U)
                                 ? ((100.0f * (float)g_servo.stack_peak_bytes) / (float)size_bytes)
                                 : 0.0f;
}

static float clamp_duty_max(float d)
{
    if (!isfinite(d) || (d < 0.0f))
    {
        return 0.0f;
    }
    if (d > BOARD_PWM_D_MAX)
    {
        return BOARD_PWM_D_MAX;
    }
    return d;
}

static FocDuty_t compute_static_vector_duty(float vd_cmd, float theta_rad, float vbus_v)
{
    float vd = vd_cmd;
    if (!isfinite(vd) || (vd < 0.0f))
    {
        vd = 0.0f;
    }
    else if (vd > BOARD_STATIC_MAX_V)
    {
        vd = BOARD_STATIC_MAX_V;
    }

    float theta = isfinite(theta_rad) ? theta_rad : 0.0f;
    FocDQ_t v_dq = {vd, 0.0f};
    FocSinCos_t sc = FOC_SinCos(theta);
    FocAlphaBeta_t v_ab = FOC_InvPark(v_dq, sc);
    return FOC_Svpwm(v_ab, vbus_v);
}

static void clear_voltage_cmds(void)
{
    g_servo.vf_vq_cmd = 0.0f;
    g_servo.static_vd_cmd = 0.0f;
    Servo_OpenLoop_SetTarget(&s_openloop, 0.0f, g_servo.vf_omega_cmd);
    FOC_Pi_Reset(&s_pi_d); /* 清 d 轴积分（s_pi_d.integral = 0） */
    FOC_Pi_Reset(&s_pi_q); /* 清 q 轴积分（s_pi_q.integral = 0） */
    g_servo.id_ref_cmd = 0.0f;
    g_servo.iq_ref_cmd = 0.0f;
    g_servo.vd_req = 0.0f;
    g_servo.vd_eff = 0.0f;
    g_servo.pi_sat = 0U;
    g_servo.step_trigger_cmd = 0U; /* 清阶跃触发命令 */
    s_step_active = false;         /* 清阶跃状态：停止倒计时 */
    s_step_frames = 0U;            /* 清阶跃状态：前导帧计数归零 */
}

static bool precheck_adc_and_vbus(void)
{
    uint32_t last = g_servo.adc_irq_cnt;
    uint32_t t0 = BSP_Power_GetTickMs();

    while (g_servo.adc_irq_cnt == last)
    {
        if (Servo_Fault_HasAny())
        {
            return false;
        }
        if ((BSP_Power_GetTickMs() - t0) > BOARD_VBUS_FAULT_CNT)
        {
            Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
            sync_fault_telemetry();
            return false;
        }
    }

    uint32_t basepri = BSP_Power_EnterCritical();
    uint16_t vbus_raw_snap = g_servo.vbus_raw;
    BSP_Power_ExitCritical(basepri);

    float v_pre = (float)vbus_raw_snap * BOARD_VBUS_PER_LSB;
    g_servo.vbus_v = v_pre;
    s_vbus_inited = true;

    if (!isfinite(v_pre))
    {
        Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
    }
    else if (v_pre > BOARD_VBUS_OVP_V)
    {
        Servo_Fault_Latch(SERVO_FAULT_OVP);
    }
    else if (v_pre < BOARD_VBUS_UVP_V)
    {
        Servo_Fault_Latch(SERVO_FAULT_UVP);
    }

    if (Servo_Fault_HasAny())
    {
        sync_fault_telemetry();
        return false;
    }
    return true;
}

static void stop_pwm_safe(void)
{
    /* 极短全中断原子区：防止判定无故障后被 Break 抢占，返回时把 SERVO_STATE_FAULT 覆写为 IDLE */
    uint32_t primask = BSP_Power_EnterFaultCritical();
    BSP_Power_EmergencyDisablePwm();
    clear_voltage_cmds();
    g_servo.state = Servo_Fault_HasAny() ? SERVO_STATE_FAULT : SERVO_STATE_IDLE;
    BSP_Power_ExitFaultCritical(primask);
}

/* 统一安全开波序列：校准/命令/导出态门禁 -> 新鲜帧+母线预检 -> 50% UEV 等待 -> 临界区复核并置 MOE=1 */
static bool try_enable_pwm_stage(void)
{
    if (Servo_Fault_HasAny() || !s_calib_done || (g_servo.pwm_enable_cmd == 0U) ||
        (Servo_Scope_GetState() == SCOPE_EXPORTING))
    {
        return false;
    }

    if (!precheck_adc_and_vbus())
    {
        return false;
    }

    BSP_Power_SetDuty(0.5f, 0.5f, 0.5f);
    g_servo.duty[0] = 0.5f;
    g_servo.duty[1] = 0.5f;
    g_servo.duty[2] = 0.5f;

    BspWaitUevStatus_t uev_st = BSP_Power_WaitUpdateEvent(2U);
    if (uev_st != BSP_WAIT_UEV_OK)
    {
        Servo_Fault_Latch((uev_st == BSP_WAIT_UEV_BREAK) ? SERVO_FAULT_OCP_HW : SERVO_FAULT_INIT_FAIL);
        sync_fault_telemetry();
        return false;
    }

    BSP_Power_PreparePwm();

    bool enabled = false;
    /* 外层用 BASEPRI 屏蔽快环(优先级 >= 1)，TryEnableMoe 轮询期间全程放行优先级 0 TIM1 Break */
    uint32_t basepri = BSP_Power_EnterCritical();
    if (Servo_Fault_HasAny())
    {
        stop_pwm_safe();
    }
    else if (g_servo.pwm_enable_cmd == 0U)
    {
        stop_pwm_safe();
    }
    else
    {
        clear_voltage_cmds();
        BspEnableMoeStatus_t moe_st = BSP_Power_TryEnableMoe();
        if (moe_st == BSP_MOE_OK)
        {
            /* 极短全中断终检提交：防止 TryEnableMoe 返回瞬间被 Break 抢占后把 FAULT 覆写回 RUNNING */
            uint32_t primask = BSP_Power_EnterFaultCritical();
            if (Servo_Fault_HasAny())
            {
                BSP_Power_EmergencyDisablePwm();
                clear_voltage_cmds();
                g_servo.state = SERVO_STATE_FAULT;
            }
            else
            {
                g_servo.state = SERVO_STATE_RUNNING;
                enabled = true;
            }
            BSP_Power_ExitFaultCritical(primask);
        }
        else if (moe_st == BSP_MOE_TRIPPED)
        {
            Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
        }
        else
        {
            Servo_Fault_Latch(SERVO_FAULT_INIT_FAIL);
        }
    }
    sync_fault_telemetry();
    BSP_Power_ExitCritical(basepri);
    return enabled;
}

void Servo_App_Init(void)
{
    Servo_Fault_Init();
    Servo_Scope_Init();

    g_servo.state = SERVO_STATE_INIT;
    for (uint8_t k = 0U; k < 3U; k++)
    {
        g_servo.adc_raw[k] = 0U;
        g_servo.adc_offset[k] = 2048.0f;
        g_servo.i_abc[k] = 0.0f;
        g_servo.duty[k] = 0.5f;
    }
    g_servo.vbus_raw = 0U;
    g_servo.vbus_v = 0.0f;
    g_servo.adc_irq_cnt = 0U;
    g_servo.brk_irq_cnt = 0U;
    g_servo.ocp_dac_code = 0U;
    g_servo.fault_mask = SERVO_FAULT_NONE;
    g_servo.first_fault = SERVO_FAULT_NONE;
    g_servo.vf_vq_cmd = BOARD_VF_DEFAULT_VQ_V;
    g_servo.vf_omega_cmd = BOARD_VF_DEFAULT_OMEGA_E;
    g_servo.vf_theta_e = 0.0f;
    Servo_OpenLoop_Init(&s_openloop, BOARD_VF_DEFAULT_VQ_V, BOARD_VF_DEFAULT_OMEGA_E, BOARD_VF_MAX_VQ_V);

    g_servo.pwm_enable_cmd = 0U;
    g_servo.scope_cmd = 0U;
    g_servo.drive_mode = (uint8_t)SERVO_MODE_VF;
    g_servo.static_vd_cmd = 0.0f;
    g_servo.static_theta_cmd = 0.0f;
    g_servo.scope_state = SCOPE_IDLE;
    g_servo.scope_count = 0U;
    g_servo.scope_export_ok = 0U;
    g_servo.timing_ticks_last = 0U;
    g_servo.timing_ticks_max = 0U;
    g_servo.timing_overrun_cnt = 0U;
    g_servo.adc_pair_miss_cnt = 0U;
    g_servo.timing_max_us = 0.0f;
    g_servo.stack_size_bytes = 0U;
    g_servo.stack_peak_bytes = 0U;
    g_servo.stack_peak_pct = 0.0f;

    g_servo.curr_kp_cmd = BOARD_CURR_KP_DEFAULT;
    g_servo.curr_ki_cmd = BOARD_CURR_KI_DEFAULT;
    g_servo.curr_v_debug_max = BOARD_CURR_V_DEBUG_DEFAULT_V;
    g_servo.deadtime_v_cmd = BOARD_DEADTIME_V_DEFAULT;
    g_servo.id_ref_cmd = 0.0f;
    g_servo.iq_ref_cmd = 0.0f;
    g_servo.step_id_target = 0.0f;
    g_servo.step_trigger_cmd = 0U;
    g_servo.id_meas = 0.0f;
    g_servo.iq_meas = 0.0f;
    g_servo.vd_req = 0.0f;
    g_servo.vd_eff = 0.0f;
    g_servo.pi_sat = 0U;
    FOC_Pi_Init(&s_pi_d, g_servo.curr_kp_cmd, g_servo.curr_ki_cmd);
    FOC_Pi_Init(&s_pi_q, g_servo.curr_kp_cmd, g_servo.curr_ki_cmd);
    s_prev_drive_mode = (uint8_t)SERVO_MODE_VF;
    s_step_active = false;
    s_step_frames = 0U;

    s_calib_done = false;
    s_vbus_inited = false;
    s_adc_stall_cnt = 0U;

    /* 1. 启动运放、双 ADC 校准与 20 kHz 注入触发（此时保持 MOE=0） */
    if (!BSP_Power_InitAnalog())
    {
        Servo_Fault_Latch(SERVO_FAULT_INIT_FAIL);
    }

    /* 2. 1024 帧上电零偏校准（短临界区取同帧快照） */
    if (!Servo_Fault_HasAny())
    {
        g_servo.state = SERVO_STATE_CALIBRATING;
        uint32_t sum[3] = {0U, 0U, 0U};
        uint32_t t0 = BSP_Power_GetTickMs();

        for (uint16_t i = 0U; i < BOARD_CALIB_SAMPLES; i++)
        {
            uint32_t last = g_servo.adc_irq_cnt;
            while (g_servo.adc_irq_cnt == last)
            {
                if ((BSP_Power_GetTickMs() - t0) > BOARD_CALIB_TIMEOUT_MS)
                {
                    Servo_Fault_Latch(SERVO_FAULT_CALIB_FAIL);
                    break;
                }
            }
            if (Servo_Fault_HasAny())
            {
                break;
            }

            uint16_t sample[3];
            uint32_t basepri = BSP_Power_EnterCritical();
            sample[0] = g_servo.adc_raw[0];
            sample[1] = g_servo.adc_raw[1];
            sample[2] = g_servo.adc_raw[2];
            BSP_Power_ExitCritical(basepri);

            sum[0] += sample[0];
            sum[1] += sample[1];
            sum[2] += sample[2];
        }

        if (!Servo_Fault_HasAny())
        {
            for (uint8_t k = 0U; k < 3U; k++)
            {
                g_servo.adc_offset[k] = (float)sum[k] / (float)BOARD_CALIB_SAMPLES;
                if ((g_servo.adc_offset[k] < BOARD_CALIB_MIN_LSB) ||
                    (g_servo.adc_offset[k] > BOARD_CALIB_MAX_LSB))
                {
                    Servo_Fault_Latch(SERVO_FAULT_CALIB_FAIL);
                }
            }
        }
    }

    /* 3. 校准通过后使能软过流与硬件过流（区分外设启动失败与静态过流触发） */
    if (!Servo_Fault_HasAny())
    {
        s_calib_done = true;

        uint16_t dac_code = 0U;
        BspHwOcpStatus_t ocp_status = BSP_Power_EnableHwOcp(g_servo.adc_offset[2], BOARD_OCP_HW_A, &dac_code);
        g_servo.ocp_dac_code = dac_code;
        if (ocp_status == BSP_HW_OCP_INIT_ERR)
        {
            Servo_Fault_Latch(SERVO_FAULT_INIT_FAIL);
        }
        else if (ocp_status == BSP_HW_OCP_TRIPPED)
        {
            Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
        }
    }

    /* 4. 确认有新鲜有效采样且母线电压在安全范围内；上电默认进入封波 IDLE，待命令显式开波 */
    if (!Servo_Fault_HasAny() && precheck_adc_and_vbus())
    {
        stop_pwm_safe();
    }
    else
    {
        stop_pwm_safe();
        sync_fault_telemetry();
    }

    s_tick_led = BSP_Power_GetTickMs();
    s_tick_1ms = s_tick_led;
    s_last_adc_irq_cnt = g_servo.adc_irq_cnt;
    update_stack_watermark();
}

void Servo_App_OnAdcIrq(void)
{
    uint16_t raw[3];
    uint16_t vbus_raw = 0U;
    float i_now[3];

    BSP_Power_SetDebugPin(true);

    if (!BSP_Power_ReadInjectedRaw(raw, &vbus_raw))
    {
        g_servo.adc_pair_miss_cnt++;
        BSP_Power_SetDebugPin(false);
        return;
    }

    g_servo.adc_raw[0] = raw[0];
    g_servo.adc_raw[1] = raw[1];
    g_servo.adc_raw[2] = raw[2];
    g_servo.vbus_raw = vbus_raw;
    float vbus_now = (float)vbus_raw * BOARD_VBUS_PER_LSB;

    i_now[0] = ((float)raw[0] - g_servo.adc_offset[0]) * BOARD_I_PER_LSB * BOARD_I_SIGN;
    i_now[1] = ((float)raw[1] - g_servo.adc_offset[1]) * BOARD_I_PER_LSB * BOARD_I_SIGN;
    i_now[2] = ((float)raw[2] - g_servo.adc_offset[2]) * BOARD_I_PER_LSB * BOARD_I_SIGN;
    g_servo.i_abc[0] = i_now[0];
    g_servo.i_abc[1] = i_now[1];
    g_servo.i_abc[2] = i_now[2];

    /* 每拍持续更新静止系测量值（theta_e = 0），确保 IDLE/FAULT 下录波帧仍反映最新电流 */
    FocAlphaBeta_t i_ab_now = FOC_Clarke(i_now[0], i_now[1]);
    g_servo.id_meas = i_ab_now.alpha;
    g_servo.iq_meas = i_ab_now.beta;

    if (s_calib_done)
    {
        Servo_Fault_CheckSwOcp(i_now);
    }

    uint32_t timing_ticks = 0U;
    bool timing_valid = false;
    float id_ref_used = 0.0f;

    if (Servo_Fault_HasAny())
    {
        clear_voltage_cmds();
        sync_fault_telemetry();
    }
    else if (s_calib_done && (g_servo.state == SERVO_STATE_RUNNING))
    {
        FocDuty_t d;
        if (g_servo.drive_mode != s_prev_drive_mode)
        {
            FOC_Pi_Reset(&s_pi_d);
            FOC_Pi_Reset(&s_pi_q);
            g_servo.id_ref_cmd = 0.0f;
            g_servo.iq_ref_cmd = 0.0f;
            s_step_active = false;
            s_step_frames = 0U;
            g_servo.vd_req = 0.0f;
            g_servo.vd_eff = 0.0f;
            g_servo.pi_sat = 0U;
            s_prev_drive_mode = g_servo.drive_mode;
        }

        if (g_servo.drive_mode == (uint8_t)SERVO_MODE_STATIC_VEC)
        {
            float theta_cmd = isfinite(g_servo.static_theta_cmd) ? g_servo.static_theta_cmd : 0.0f;
            d = compute_static_vector_duty(g_servo.static_vd_cmd, theta_cmd, g_servo.vbus_v);
            g_servo.vf_theta_e = theta_cmd;
            g_servo.vd_req = 0.0f;
            g_servo.vd_eff = 0.0f;
            g_servo.pi_sat = 0U;
        }
        else if (g_servo.drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK)
        {
            /* 1. 确定性阶跃触发：先完整录满 32 帧稳态（索引 0..31），索引 32 精准打阶跃 */
            if (s_step_active)
            {
                if (s_step_frames >= BOARD_STEP_PRE_FRAMES)
                {
                    g_servo.id_ref_cmd = g_servo.step_id_target;
                    g_servo.iq_ref_cmd = 0.0f;
                    s_step_active = false;
                }
                else
                {
                    s_step_frames++;
                }
            }

            /* 2. 三相电流 -> 静止系实测电流（measured，锁轴 theta_e = 0） */
            FocDQ_t i_measured = {i_ab_now.alpha, i_ab_now.beta};

            /* 3. 电流指令矢量限幅 <= BOARD_I_CMD_MAX_A (2.2 A)：平方比较，仅超限时调用单指令 sqrtf */
            float id_ref = isfinite(g_servo.id_ref_cmd) ? g_servo.id_ref_cmd : 0.0f;
            float iq_ref = isfinite(g_servo.iq_ref_cmd) ? g_servo.iq_ref_cmd : 0.0f;
            const float i_max_sq = BOARD_I_CMD_MAX_A * BOARD_I_CMD_MAX_A;
            const float i_sq = (id_ref * id_ref) + (iq_ref * iq_ref);
            if (!isfinite(i_sq))
            {
                id_ref = 0.0f;
                iq_ref = 0.0f;
            }
            else if (i_sq > i_max_sq)
            {
                float scale = BOARD_I_CMD_MAX_A / sqrtf(i_sq);
                id_ref *= scale;
                iq_ref *= scale;
            }
            FocDQ_t i_reference = {id_ref, iq_ref};
            id_ref_used = id_ref;

            /* 4. 同步合法增益，并用同拍瞬时 vbus_now 计算单一电压圆上限 */
            if (isfinite(g_servo.curr_kp_cmd) && (g_servo.curr_kp_cmd >= 0.0f))
            {
                s_pi_d.kp = g_servo.curr_kp_cmd;
                s_pi_q.kp = g_servo.curr_kp_cmd;
            }
            if (isfinite(g_servo.curr_ki_cmd) && (g_servo.curr_ki_cmd >= 0.0f))
            {
                s_pi_d.ki = g_servo.curr_ki_cmd;
                s_pi_q.ki = g_servo.curr_ki_cmd;
            }

            float v_mod_max = FOC_Svpwm_MaxVoltage(vbus_now, BOARD_PWM_D_MAX);
            float v_dbg = g_servo.curr_v_debug_max;
            if (!isfinite(v_dbg) || (v_dbg < 0.0f))
            {
                v_dbg = 0.0f;
            }
            else if (v_dbg > BOARD_CURR_V_DEBUG_MAX_V)
            {
                v_dbg = BOARD_CURR_V_DEBUG_MAX_V;
            }

            float v_limit = (v_dbg < v_mod_max) ? v_dbg : v_mod_max;

            /* 5. 双轴 PI + 同拍 SVPWM 调制 + 可选三相死区电压前馈补偿 */
            FocPiDqOut_t pi_out = FOC_Pi_StepDQ(&s_pi_d, &s_pi_q, i_reference, i_measured, BOARD_PWM_TS_S, v_limit);
            if (pi_out.valid)
            {
                FocAlphaBeta_t v_ab = {pi_out.v_effective.d, pi_out.v_effective.q};
                d = FOC_Svpwm(v_ab, vbus_now);

                float v_dt = g_servo.deadtime_v_cmd;
                if (!isfinite(v_dt) || (v_dt < 0.0f))
                {
                    v_dt = 0.0f;
                }
                else if (v_dt > BOARD_DEADTIME_V_MAX)
                {
                    v_dt = BOARD_DEADTIME_V_MAX;
                }
                if (v_dt > 0.0f)
                {
                    /* 用指令电流反 Clarke 极性驱动死区前馈（纯前馈无零点负阻正反馈，且阶跃首拍即时补偿） */
                    const float ia_ref = i_reference.d;
                    const float ib_ref = (-0.5f * i_reference.d) + (0.866025404f * i_reference.q);
                    const float ic_ref = (-0.5f * i_reference.d) - (0.866025404f * i_reference.q);
                    d = FOC_Svpwm_ApplyDeadtimeComp(d,
                                                    ia_ref,
                                                    ib_ref,
                                                    ic_ref,
                                                    v_dt,
                                                    BOARD_DEADTIME_I_THRESH_A,
                                                    vbus_now);
                }

                g_servo.vd_req = pi_out.v_requested.d;
                g_servo.vd_eff = pi_out.v_effective.d;
                g_servo.pi_sat = pi_out.saturated ? 1U : 0U;
            }
            else
            {
                d.du = 0.5f;
                d.dv = 0.5f;
                d.dw = 0.5f;
                g_servo.vd_req = 0.0f;
                g_servo.vd_eff = 0.0f;
                g_servo.pi_sat = 0U;
            }
            g_servo.vf_theta_e = 0.0f;
        }

        else
        {
            Servo_OpenLoop_SetTarget(&s_openloop, g_servo.vf_vq_cmd, g_servo.vf_omega_cmd);
            d = Servo_OpenLoop_Step(&s_openloop, BOARD_PWM_TS_S, g_servo.vbus_v);
            g_servo.vf_theta_e = s_openloop.theta_e;
        }

        /* 写 CCR 前复核一次故障标志：防止更高优先级 TIM1_BRK 中途抢占锁存后被旧占空比覆盖 */
        if (Servo_Fault_HasAny())
        {
            clear_voltage_cmds();
            sync_fault_telemetry();
        }
        else
        {
            d.du = clamp_duty_max(d.du);
            d.dv = clamp_duty_max(d.dv);
            d.dw = clamp_duty_max(d.dw);
            BSP_Power_SetDuty(d.du, d.dv, d.dw);

            /* 紧贴写完第 3 路 CCR 第一时间读取 TRGO2->写CCR 耗时拍数 */
            timing_valid = BSP_Power_ReadTimingFromTrigger(&timing_ticks);
            if (timing_valid)
            {
                g_servo.timing_ticks_last = timing_ticks;
                if (timing_ticks > g_servo.timing_ticks_max)
                {
                    g_servo.timing_ticks_max = timing_ticks;
                }
            }
            else
            {
                g_servo.timing_overrun_cnt++;
            }

            g_servo.duty[0] = d.du;
            g_servo.duty[1] = d.dv;
            g_servo.duty[2] = d.dw;
        }
    }

    /* 仅在 ARMED/RECORDING 态组装 32 B 帧并入队，平时零额外开销 */
    ServoScopeState_t scope_st = Servo_Scope_GetState();
    if ((scope_st == SCOPE_ARMED) || (scope_st == SCOPE_RECORDING))
    {
        uint16_t flags = 0U;
        if (timing_valid)
        {
            flags |= SERVO_SCOPE_FLAG_TIMING_VALID;
        }
        if (BSP_Power_IsMoeEnabled())
        {
            flags |= SERVO_SCOPE_FLAG_MOE_ENABLED;
        }
        if (Servo_Fault_HasAny())
        {
            flags |= SERVO_SCOPE_FLAG_FAULT_ANY;
        }

        if (g_servo.pi_sat != 0U)
        {
            flags |= SERVO_SCOPE_FLAG_PI_SAT;
        }

        ServoScopeFrame_t frame;
        frame.seq = g_servo.adc_irq_cnt;
        frame.id_ref = id_ref_used;
        frame.id_meas = g_servo.id_meas;
        frame.iq_meas = g_servo.iq_meas;
        frame.vd_req = g_servo.vd_req;
        frame.vd_eff = g_servo.vd_eff;
        frame.vbus = vbus_now;
        frame.timing_ticks = (timing_valid && (timing_ticks <= 65535U)) ? (uint16_t)timing_ticks : 0U;
        frame.flags = flags;
        Servo_Scope_CaptureFromIsr(&frame);
    }

    g_servo.adc_irq_cnt++;
    BSP_Power_SetDebugPin(false);
}

void Servo_App_OnBreakIrq(void)
{
    BSP_Power_DisableBreakIT();
    g_servo.brk_irq_cnt++;
    Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
    clear_voltage_cmds();
    sync_fault_telemetry();
}

static void servo_step_1ms(void)
{
    /* 1. 20 kHz ADC 注入中断活检（连续 5 ms 无有效帧增量判停摆） */
    uint32_t irq_now = g_servo.adc_irq_cnt;
    if (irq_now == s_last_adc_irq_cnt)
    {
        if (s_adc_stall_cnt < BOARD_VBUS_FAULT_CNT)
        {
            s_adc_stall_cnt++;
        }
        if (s_adc_stall_cnt >= BOARD_VBUS_FAULT_CNT)
        {
            Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
        }
    }
    else
    {
        s_adc_stall_cnt = 0U;
        s_last_adc_irq_cnt = irq_now;
    }

    /* 2. 母线电压换算、1 ms 一阶滤波与过欠压判定（判据使用未滤波瞬时值 v_now） */
    float v_now = (float)g_servo.vbus_raw * BOARD_VBUS_PER_LSB;
    if (!s_vbus_inited)
    {
        g_servo.vbus_v = v_now;
        s_vbus_inited = true;
    }
    else
    {
        g_servo.vbus_v += SERVO_VBUS_LPF_ALPHA * (v_now - g_servo.vbus_v);
    }
    Servo_Fault_CheckVbus(v_now);

    /* 3. 同步故障遥测与 M3.0 状态镜像 */
    sync_fault_telemetry();
    ServoScopeState_t sc_st = SCOPE_IDLE;
    uint32_t sc_cnt = 0U;
    Servo_Scope_GetSnapshot(&sc_st, &sc_cnt);
    g_servo.scope_state = sc_st;
    g_servo.scope_count = sc_cnt;
    g_servo.timing_max_us = ((float)g_servo.timing_ticks_max * 1000000.0f) / BOARD_TIM1_CLK_HZ;
    update_stack_watermark();
    if (Servo_Fault_HasAny())
    {
        uint32_t basepri = BSP_Power_EnterCritical();
        g_servo.pwm_enable_cmd = 0U;
        clear_voltage_cmds();
        BSP_Power_ExitCritical(basepri);
    }
}

void Servo_App_Poll(void)
{
    uint32_t now = BSP_Power_GetTickMs();

    if ((now - s_tick_led) >= BOARD_LED_BLINK_MS)
    {
        s_tick_led = now;
        BSP_Power_ToggleHeartbeatLed();
    }

    if ((now - s_tick_1ms) >= 1U)
    {
        s_tick_1ms = now;
        servo_step_1ms();
    }

    /* 无故障时响应 Live Watch 安全开/封波命令 */
    if (!Servo_Fault_HasAny())
    {
        if ((g_servo.state == SERVO_STATE_RUNNING) && (g_servo.pwm_enable_cmd == 0U))
        {
            stop_pwm_safe();
        }
        else if ((g_servo.state == SERVO_STATE_IDLE) && (g_servo.pwm_enable_cmd != 0U) &&
                 (Servo_Scope_GetState() != SCOPE_EXPORTING))
        {
            (void)try_enable_pwm_stage();
        }
    }

    /* 响应 Live Watch 确定性阶跃命令：在同一临界区内原子发布录波 Arm 与阶跃倒计时 */
    uint8_t step_cmd = g_servo.step_trigger_cmd;
    if (step_cmd != 0U)
    {
        g_servo.step_trigger_cmd = 0U;
        uint32_t basepri = BSP_Power_EnterCritical();
        if (!Servo_Fault_HasAny() &&
            (g_servo.state == SERVO_STATE_RUNNING) &&
            (g_servo.drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK) &&
            Servo_Scope_Arm())
        {
            s_step_frames = 0U;
            s_step_active = true;
        }
        BSP_Power_ExitCritical(basepri);
    }

    /* 响应 Live Watch 录波命令：1=Arm，2=安全态启动分片 CSV 导出（MOE=1 时自动被底层拒绝） */
    uint8_t scmd = g_servo.scope_cmd;
    if (scmd != 0U)
    {
        g_servo.scope_cmd = 0U;
        if (scmd == 1U)
        {
            (void)Servo_Scope_Arm();
        }
        else if (scmd == 2U)
        {
            if (!Servo_Scope_StartExport())
            {
                g_servo.scope_export_ok = 0U;
            }
        }
    }

    /* 每次 Poll 仅发送 1 行 CSV，确保导出期间 1 ms 慢环故障保护不断档 */
    if (Servo_Scope_GetState() == SCOPE_EXPORTING)
    {
        bool done = false;
        bool ok = Servo_Scope_PollExport(&done);
        if (done)
        {
            g_servo.scope_export_ok = ok ? 1U : 0U;
        }
    }
}
