#include "servo_app.h"
#include "board_cfg.h"
#include "bsp_power.h"
#include "bsp_uart.h"
#include "foc_fra.h"
#include "foc_pi.h"
#include "foc_svpwm.h"
#include "foc_transform.h"
#include "servo_enc.h"
#include "servo_fault.h"
#include "servo_openloop.h"
#include "servo_scope.h"
#include "servo_zero_cal.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define SERVO_VBUS_LPF_ALPHA (0.1f)
#define SERVO_FRA_UART_TIMEOUT_MS (20U)
#define SERVO_FRA_LINE_BUF_SIZE (128U)
#define SERVO_FRA_NUM_POINTS (14U)
#define SERVO_SPEED_DIV_TICKS (20U) /* 20 kHz / 20 = 1 kHz 测速与保护节拍 */

/* 14 个对数分布扫频点（50~2000 Hz，在 20 kHz 采样下均具备精确整周期采样拍数，零频谱泄漏） */
static const float k_fra_freqs_hz[SERVO_FRA_NUM_POINTS] = {
    50.0f, 80.0f, 100.0f, 160.0f, 200.0f, 250.0f, 400.0f,
    500.0f, 625.0f, 800.0f, 1000.0f, 1250.0f, 1600.0f, 2000.0f
};

/* 单写者双缓冲控制快照：仅主循环写后台槽并翻牌，20 kHz ISR 每拍只读一次活动槽 */
typedef struct
{
    uint8_t drive_mode;
    float vf_vq_cmd;
    float vf_omega_cmd;
    float static_vd_cmd;
    float static_theta_cmd;
    float id_ref_cmd;
    float iq_ref_cmd;
    float iq_limit_a;
    float curr_kp;
    float curr_ki;
    float v_debug_max;
    float deadtime_v;
} ServoCmdSnapshot_t;

ServoTelemetry_t g_servo;

static ServoOpenLoop_t s_openloop;
static volatile bool s_calib_done = false;
static bool s_vbus_inited = false;
static uint32_t s_tick_led = 0U;
static uint32_t s_tick_1ms = 0U;
static uint32_t s_last_adc_irq_cnt = 0U;
static uint8_t s_adc_stall_cnt = 0U;

static FocPi_t s_pi_d; /* d 轴电流环 PI（内部含 d 轴积分 s_pi_d.integral） */
static FocPi_t s_pi_q; /* q 轴电流环 PI（内部含 q 轴积分 s_pi_q.integral） */

/* 单写者双缓冲槽、故障复位请求标志与锁存生效模式（运行中禁止热切模式） */
static ServoCmdSnapshot_t s_cmd_buf[2];
static volatile uint8_t s_cmd_active_idx = 0U;
static volatile uint8_t s_cmd_reset_req = 0U;
static volatile uint8_t s_accepted_drive_mode = (uint8_t)SERVO_MODE_VF;

/* 锁轴阶跃内部状态（仅在 CURR_LOCK 下使用，ISR 绝不回写 g_servo.id_ref_cmd） */
static volatile bool s_step_active = false;
static volatile bool s_step_override_active = false;
static volatile uint32_t s_step_frames = 0U;
static volatile float s_step_target_latched = 0.0f;

/* 片内正交锁相扫频状态（s_fra 仅由主循环启停/中止，ISR 仅在 s_fra_active==true 时步进） */
static FocFra_t s_fra;
static volatile bool s_fra_active = false;
static volatile bool s_fra_abort_req = false;
static volatile bool s_fra_done_clear_req = false;
static bool s_fra_exporting = false;
static uint8_t s_fra_export_idx = 0U;
static char s_fra_line_buf[SERVO_FRA_LINE_BUF_SIZE];

/* 1 kHz 测速分频计数：严格由 20 kHz ADC ISR 独占读写，主循环与 Break ISR 绝不触碰 */
static uint32_t s_speed_ticks = 0U;
static bool s_isr_enc_was_ready = false;

/* 电零位标定接管 Live Watch 指令期间的主循环私有状态（ISR 不触碰） */
static bool s_zcal_owns_cmd = false;       /* 1=标定正在接管 drive_mode / static_* / pwm_enable_cmd */
static bool s_zcal_allow_enable = false;   /* 仅 ZCAL_ST_START 首次开波许可，消费或手动停机后立即撤销 */
static bool s_zcal_force_off = false;      /* RELEASE/SAMPLE/手动停机锁存：强制封波，不依赖共享 pwm_enable_cmd */
static bool s_zcal_manual_stopped = false; /* 运行段受理手动封波当轮立即锁存，禁止同 tick 重开本代标定 */
static uint8_t s_zcal_pwm_req = 0U;        /* 标定上一次输出的开波请求（0=封波，1=已下发首次开波） */
static uint8_t s_zcal_saved_mode = 0U;     /* 标定前的 drive_mode，结束后恢复 */
static float s_zcal_vd_out = 0.0f;         /* 标定内部发布的 Vd (V)，不受两次 1 ms 间外部 Live Watch 篡改 */
static float s_zcal_theta_out = 0.0f;      /* 标定内部发布的电角度 (rad)，不受两次 1 ms 间外部篡改 */

static float clamp_finite_range(float val, float min_v, float max_v, float fallback_v)
{
    if (!isfinite(val))
    {
        return fallback_v;
    }
    if (val < min_v)
    {
        return min_v;
    }
    if (val > max_v)
    {
        return max_v;
    }
    return val;
}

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

static void sync_enc_telemetry(void)
{
    ServoEncTelemetry_t t;
    Servo_Enc_GetTelemetry(&t);
    g_servo.enc_init_ok = t.init_ok;
    g_servo.enc_ready = t.ready;
    g_servo.enc_abz_cnt = t.abz_cnt;
    g_servo.enc_z_pin = t.z_pin;
    g_servo.enc_spi_raw = t.spi_raw;
    g_servo.enc_spi_ok = t.spi_ok;
    g_servo.enc_spi_err_cnt = t.spi_err_cnt;
    g_servo.enc_seed_abz = t.seed_abz;
    g_servo.enc_seed_span_spi = t.seed_span_spi;
    g_servo.enc_mech_angle_rad = t.mech_angle_rad;
    g_servo.enc_elec_angle_rad = t.elec_angle_rad;
    g_servo.enc_speed_raw_rpm = t.speed_raw_rpm;
    g_servo.enc_speed_rpm = t.speed_rpm;
    g_servo.enc_zero_valid = t.zero_valid;
}

static void sync_zero_cal_telemetry(void)
{
    ServoZeroCalResult_t r;
    Servo_ZeroCal_GetResult(&r);
    g_servo.zero_cal_state = r.state;
    g_servo.zero_cal_err = r.err;
    g_servo.zero_cal_offset = r.offset_abz;
    g_servo.zero_cal_spi_raw = r.spi_at_lock;
    g_servo.zero_cal_span_spi = r.span_spi;
    g_servo.zero_cal_travel_neg = r.travel_neg;
    g_servo.zero_cal_travel_pos = r.travel_pos;
    g_servo.zero_cal_spread_abz = r.spread_abz;
}

/* 唯一写者（仅主循环调用）：校验限幅后写入后台快照槽，经内存屏障原子翻牌 */
static void publish_cmd_snapshot(bool force_zero)
{
    ServoCmdSnapshot_t snap;
    memset(&snap, 0, sizeof(snap));

    const uint8_t cur_idx = s_cmd_active_idx;
    const ServoCmdSnapshot_t *prev = &s_cmd_buf[cur_idx];

    snap.drive_mode = s_zcal_owns_cmd ? (uint8_t)SERVO_MODE_STATIC_VEC : g_servo.drive_mode;
    snap.curr_kp = (isfinite(g_servo.curr_kp_cmd) && (g_servo.curr_kp_cmd >= 0.0f))
                       ? g_servo.curr_kp_cmd
                       : prev->curr_kp;
    snap.curr_ki = (isfinite(g_servo.curr_ki_cmd) && (g_servo.curr_ki_cmd >= 0.0f))
                       ? g_servo.curr_ki_cmd
                       : prev->curr_ki;
    snap.v_debug_max = clamp_finite_range(g_servo.curr_v_debug_max, 0.0f, BOARD_CURR_V_DEBUG_MAX_V, 0.0f);
    snap.deadtime_v = clamp_finite_range(g_servo.deadtime_v_cmd, 0.0f, BOARD_DEADTIME_V_MAX, 0.0f);
    snap.iq_limit_a = clamp_finite_range(g_servo.iq_limit_cmd, 0.0f, BOARD_I_CMD_MAX_A, BOARD_M42_IQ_LIMIT_A);
    snap.vf_omega_cmd = isfinite(g_servo.vf_omega_cmd) ? g_servo.vf_omega_cmd : 0.0f;
    snap.static_theta_cmd = s_zcal_owns_cmd
                                ? (isfinite(s_zcal_theta_out) ? s_zcal_theta_out : 0.0f)
                                : (isfinite(g_servo.static_theta_cmd) ? g_servo.static_theta_cmd : 0.0f);

    if (force_zero)
    {
        snap.vf_vq_cmd = 0.0f;
        snap.static_vd_cmd = 0.0f;
        snap.id_ref_cmd = 0.0f;
        snap.iq_ref_cmd = 0.0f;
    }
    else
    {
        snap.vf_vq_cmd = clamp_finite_range(g_servo.vf_vq_cmd, 0.0f, BOARD_VF_MAX_VQ_V, 0.0f);
        snap.static_vd_cmd = s_zcal_owns_cmd
                                 ? clamp_finite_range(s_zcal_vd_out, 0.0f, BOARD_STATIC_MAX_V, 0.0f)
                                 : clamp_finite_range(g_servo.static_vd_cmd, 0.0f, BOARD_STATIC_MAX_V, 0.0f);
        snap.id_ref_cmd = isfinite(g_servo.id_ref_cmd) ? g_servo.id_ref_cmd : 0.0f;
        snap.iq_ref_cmd = isfinite(g_servo.iq_ref_cmd) ? g_servo.iq_ref_cmd : 0.0f;
    }

    const uint8_t next_idx = (uint8_t)(cur_idx ^ 1U);
    s_cmd_buf[next_idx] = snap;
    BSP_Power_MemoryBarrier();
    s_cmd_active_idx = next_idx;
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
    float vd = clamp_finite_range(vd_cmd, 0.0f, BOARD_STATIC_MAX_V, 0.0f);
    float theta = isfinite(theta_rad) ? theta_rad : 0.0f;
    FocDQ_t v_dq = {vd, 0.0f};
    FocSinCos_t sc = FOC_SinCos(theta);
    FocAlphaBeta_t v_ab = FOC_InvPark(v_dq, sc);
    return FOC_Svpwm(v_ab, vbus_v);
}

/* 仅主循环调用：清零控制目标、复位 PI/阶跃/FRA、发布安全零快照，并在无新 Break 抢占时清 s_cmd_reset_req */
static void reset_control_state_main_only(bool allow_clear_reset_req)
{
    uint32_t brk_before = g_servo.brk_irq_cnt;
    uint32_t basepri = BSP_Power_EnterCritical();

    g_servo.vf_vq_cmd = 0.0f;
    g_servo.static_vd_cmd = 0.0f;
    g_servo.id_ref_cmd = 0.0f;
    g_servo.iq_ref_cmd = 0.0f;
    g_servo.vd_req = 0.0f;
    g_servo.vd_eff = 0.0f;
    g_servo.pi_sat = 0U;
    g_servo.step_trigger_cmd = 0U;
    if (Servo_Fault_HasAny())
    {
        g_servo.pwm_enable_cmd = 0U;
    }

    Servo_OpenLoop_SetTarget(&s_openloop, 0.0f, g_servo.vf_omega_cmd);
    FOC_Pi_Reset(&s_pi_d);
    FOC_Pi_Reset(&s_pi_q);
    s_step_active = false;
    s_step_override_active = false;
    s_step_frames = 0U;
    s_step_target_latched = 0.0f;
    Servo_Enc_ResetProtections();

    if (s_fra_active || s_fra_abort_req || Servo_Fault_HasAny())
    {
        /* 运行中中止或任意故障均在主循环唯一安全作废 s_fra；正常无故障停机保留 DONE 供导出 */
        s_fra_active = false;
        s_fra_abort_req = false;
        s_fra_done_clear_req = false;
        FOC_Fra_Abort(&s_fra);
        g_servo.fra_export_ok = 0U;
    }

    publish_cmd_snapshot(true);

    if (allow_clear_reset_req)
    {
        uint32_t primask = BSP_Power_EnterFaultCritical();
        if (g_servo.brk_irq_cnt == brk_before)
        {
            BSP_Power_MemoryBarrier();
            s_cmd_reset_req = 0U;
        }
        BSP_Power_ExitFaultCritical(primask);
    }

    BSP_Power_ExitCritical(basepri);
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
            s_cmd_reset_req = 1U;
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
        s_cmd_reset_req = 1U;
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
    g_servo.state = Servo_Fault_HasAny() ? SERVO_STATE_FAULT : SERVO_STATE_IDLE;
    BSP_Power_ExitFaultCritical(primask);

    reset_control_state_main_only(true);
}

/* 统一安全开波序列：校准/命令/复位请求/零位与按需冷启动门禁 -> 预检 -> 50% UEV -> 临界区复核并置 MOE=1 */
static bool try_enable_pwm_stage(void)
{
    if (Servo_Fault_HasAny() || !s_calib_done || (g_servo.pwm_enable_cmd == 0U) ||
        (s_cmd_reset_req != 0U) || (Servo_Scope_GetState() == SCOPE_EXPORTING) || s_fra_exporting ||
        (s_zcal_owns_cmd && (!s_zcal_allow_enable || s_zcal_force_off || s_zcal_manual_stopped)))
    {
        if (s_zcal_owns_cmd && (!s_zcal_allow_enable || s_zcal_force_off || s_zcal_manual_stopped))
        {
            g_servo.pwm_enable_cmd = 0U;
        }
        return false;
    }

    const uint8_t req_mode = s_zcal_owns_cmd ? (uint8_t)SERVO_MODE_STATIC_VEC : g_servo.drive_mode;
    if (req_mode > (uint8_t)SERVO_MODE_CURR_ROT)
    {
        g_servo.pwm_enable_cmd = 0U;
        return false;
    }

    /* 按需编码器门禁（仅 CURR_ROT 校验零位有效与执行 15 ms 冷启动种子，绝不误伤 VF/STATIC_VEC/CURR_LOCK） */
    if (req_mode == (uint8_t)SERVO_MODE_CURR_ROT)
    {
        if (!Servo_Enc_IsZeroValid())
        {
            /* 零位尚未标定：拒绝 CURR_ROT 开波，但保持 IDLE 方便切回 CURR_LOCK 做离线标定 */
            g_servo.pwm_enable_cmd = 0U;
            return false;
        }
        if (!Servo_Enc_IsReady())
        {
            if (!Servo_Enc_ColdStartSeed())
            {
                sync_enc_telemetry();
                Servo_Fault_Latch(SERVO_FAULT_ENC_ERR);
                s_cmd_reset_req = 1U;
                sync_fault_telemetry();
                reset_control_state_main_only(true);
                return false;
            }
            sync_enc_telemetry();
        }
    }

    if (!precheck_adc_and_vbus())
    {
        reset_control_state_main_only(true);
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
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
        reset_control_state_main_only(true);
        return false;
    }

    BSP_Power_PreparePwm();

    /* 置 MOE 前由主循环唯一写者先清零目标并发布安全零快照，杜绝开波首拍吃到旧指令 */
    reset_control_state_main_only(false);

    bool enabled = false;
    bool cancelled = false;
    BspEnableMoeStatus_t moe_st = BSP_MOE_TRIPPED;

    /* 外层用 BASEPRI 屏蔽快环(优先级 >= 1)，仅写 MOE 瞬间与终检提交用极短 PRIMASK */
    uint32_t basepri = BSP_Power_EnterCritical();
    uint32_t primask = BSP_Power_EnterFaultCritical();
    if (Servo_Fault_HasAny() || (s_cmd_reset_req != 0U))
    {
        BSP_Power_EmergencyDisablePwm();
        if (Servo_Fault_HasAny())
        {
            g_servo.state = SERVO_STATE_FAULT;
        }
        cancelled = true;
    }
    else if (g_servo.pwm_enable_cmd == 0U)
    {
        BSP_Power_EmergencyDisablePwm();
        cancelled = true;
    }
    else
    {
        moe_st = BSP_Power_RequestMoe();
    }
    BSP_Power_ExitFaultCritical(primask);

    if (!cancelled)
    {
        if (moe_st == BSP_MOE_OK)
        {
            /* 轮询 MOE 回读期间放行优先级 0 TIM1 Break；一旦 Break 抢占清 MOE，WaitMoeReady 绝不二次置位 */
            moe_st = BSP_Power_WaitMoeReady();
        }

        if (moe_st == BSP_MOE_OK)
        {
            /* 第 2 段极短 PRIMASK 终检提交：锁存 accepted_drive_mode，杜绝运行期热切模式 */
            primask = BSP_Power_EnterFaultCritical();
            if (Servo_Fault_HasAny() || (s_cmd_reset_req != 0U))
            {
                BSP_Power_EmergencyDisablePwm();
                if (Servo_Fault_HasAny())
                {
                    g_servo.state = SERVO_STATE_FAULT;
                }
            }
            else
            {
                s_accepted_drive_mode = req_mode;
                g_servo.accepted_drive_mode = req_mode;
                Servo_Enc_ResetProtections();
                g_servo.state = SERVO_STATE_RUNNING;
                enabled = true;
            }
            BSP_Power_ExitFaultCritical(primask);
        }
        else if (moe_st == BSP_MOE_TRIPPED)
        {
            Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
            s_cmd_reset_req = 1U;
        }
        else if (!Servo_Fault_HasAny())
        {
            Servo_Fault_Latch(SERVO_FAULT_INIT_FAIL);
            s_cmd_reset_req = 1U;
        }
        else
        {
            BSP_Power_EmergencyDisablePwm();
            s_cmd_reset_req = 1U;
            g_servo.state = SERVO_STATE_FAULT;
        }
    }
    sync_fault_telemetry();
    BSP_Power_ExitCritical(basepri);

    if (!enabled)
    {
        stop_pwm_safe();
    }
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
    g_servo.fra_cmd = 0U;
    g_servo.fra_state = (uint8_t)FOC_FRA_IDLE;
    g_servo.fra_progress = 0U;
    g_servo.fra_export_ok = 0U;
    g_servo.enc_init_ok = 0U;
    g_servo.enc_abz_cnt = 0U;
    g_servo.enc_z_pin = 0U;
    g_servo.enc_spi_raw = 0U;
    g_servo.enc_spi_ok = 0U;
    g_servo.enc_spi_err_cnt = 0U;
    g_servo.enc_ready = 0U;
    g_servo.enc_seed_abz = 0U;
    g_servo.enc_seed_span_spi = 0U;
    g_servo.enc_mech_angle_rad = 0.0f;
    g_servo.enc_elec_angle_rad = 0.0f;
    g_servo.enc_speed_raw_rpm = 0.0f;
    g_servo.enc_speed_rpm = 0.0f;
    g_servo.iq_limit_cmd = BOARD_M42_IQ_LIMIT_A;
    g_servo.accepted_drive_mode = (uint8_t)SERVO_MODE_VF;
    g_servo.enc_zero_valid = 0U;
    g_servo.zero_cal_cmd = 0U;
    g_servo.zero_cal_vd_cmd = BOARD_ZCAL_VD_DEFAULT_V;
    Servo_ZeroCal_Init();
    s_zcal_owns_cmd = false;
    s_zcal_allow_enable = false;
    s_zcal_force_off = false;
    s_zcal_manual_stopped = false;
    s_zcal_pwm_req = 0U;
    s_zcal_saved_mode = (uint8_t)SERVO_MODE_VF;
    s_zcal_vd_out = 0.0f;
    s_zcal_theta_out = 0.0f;
    sync_zero_cal_telemetry();

    FOC_Fra_Init(&s_fra);
    s_fra_active = false;
    s_fra_abort_req = false;
    s_fra_done_clear_req = false;
    s_fra_exporting = false;
    s_fra_export_idx = 0U;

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

    memset(s_cmd_buf, 0, sizeof(s_cmd_buf));
    s_cmd_active_idx = 0U;
    s_cmd_reset_req = 0U;
    s_accepted_drive_mode = (uint8_t)SERVO_MODE_VF;
    s_step_active = false;
    s_step_override_active = false;
    s_step_frames = 0U;
    s_step_target_latched = 0.0f;
    s_speed_ticks = 0U;
    s_isr_enc_was_ready = false;
    publish_cmd_snapshot(true);

    s_calib_done = false;
    s_vbus_inited = false;
    s_adc_stall_cnt = 0U;

    /* 1. 启动运放、双 ADC 校准与 20 kHz 注入触发（此时保持 MOE=0），并初始化编码器外设 */
    if (!BSP_Power_InitAnalog())
    {
        Servo_Fault_Latch(SERVO_FAULT_INIT_FAIL);
    }
    (void)Servo_Enc_Init();
    sync_enc_telemetry();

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

    /* s_speed_ticks 严格由 20 kHz ADC ISR 独占，在 adc_pair_miss 前无条件计数；
     * 绝不在 IDLE->RUNNING 边沿单方面清零 s_speed_ticks，确保 dt_s 与 last_speed_counts 始终覆盖同一窗口 */
    if (!Servo_Enc_IsReady())
    {
        s_isr_enc_was_ready = false;
        s_speed_ticks = 0U;
    }
    else if (s_isr_enc_was_ready)
    {
        s_speed_ticks++;
    }

    if (!BSP_Power_ReadInjectedRaw(raw, &vbus_raw))
    {
        g_servo.adc_pair_miss_cnt++;
        if (s_fra_active)
        {
            /* 扫频期间任何一次 ADC 配对丢失都会偏移激励实际频率：ISR 只停步进并请求主循环作废 */
            s_fra_active = false;
            s_fra_abort_req = true;
            BSP_Power_MemoryBarrier();
        }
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

    /* 默认刷新静止系电流（CURR_ROT 模式下随后会被真实 Park 旋转系 id/iq 覆写） */
    FocAlphaBeta_t i_ab_now = FOC_Clarke(i_now[0], i_now[1]);
    g_servo.id_meas = i_ab_now.alpha;
    g_servo.iq_meas = i_ab_now.beta;

    if (s_calib_done)
    {
        Servo_Fault_CheckSwOcp(i_now);
    }

    /* 编码器已就绪时每拍在 20 kHz 做单拍跳变校验与角度更新（超 64 格立即拒收并硬件封波） */
    if (!Servo_Fault_HasAny())
    {
        if (!Servo_Enc_StepFast())
        {
            s_fra_active = false;
            s_fra_abort_req = true;
            BSP_Power_MemoryBarrier();
            s_cmd_reset_req = 1U;
            sync_fault_telemetry();
        }
        else if (Servo_Enc_IsReady() && !s_isr_enc_was_ready)
        {
            /* 冷启动就绪首拍同步时间基准与位置基准，确保首个 1 kHz 测速窗口零偏差 */
            Servo_Enc_SyncSpeedBaseline();
            s_speed_ticks = 0U;
            s_isr_enc_was_ready = true;
        }
    }

    uint32_t timing_ticks = 0U;
    bool timing_valid = false;
    bool fra_ran_this_tick = false;
    float id_ref_used = 0.0f;
    float iq_ref_for_prot = 0.0f;
    float iq_meas_for_prot = 0.0f;
    float iq_lim_for_prot = BOARD_M42_IQ_LIMIT_A;

    if (Servo_Fault_HasAny() || (s_cmd_reset_req != 0U))
    {
        /* 严格单写者：故障/待复位态 ISR 绝不写双缓冲槽、g_servo.*_cmd、PI 或 s_fra，仅封波并清输出遥测 */
        if (Servo_Fault_HasAny())
        {
            BSP_Power_EmergencyDisablePwm();
            s_cmd_reset_req = 1U;
            sync_fault_telemetry();
        }
        if (s_fra_active)
        {
            s_fra_active = false;
            s_fra_abort_req = true;
        }
        g_servo.vd_req = 0.0f;
        g_servo.vd_eff = 0.0f;
        g_servo.pi_sat = 0U;
    }
    else if (s_calib_done && (g_servo.state == SERVO_STATE_RUNNING))
    {
        /* 每拍只读一次活动双缓冲快照到局部变量，且全程只认 IDLE->RUNNING 锁存的 s_accepted_drive_mode */
        const uint8_t cmd_idx = s_cmd_active_idx;
        BSP_Power_MemoryBarrier();
        const ServoCmdSnapshot_t cmd = s_cmd_buf[cmd_idx];
        const uint8_t mode = s_accepted_drive_mode;
        FocDuty_t d;

        if (mode == (uint8_t)SERVO_MODE_STATIC_VEC)
        {
            d = compute_static_vector_duty(cmd.static_vd_cmd, cmd.static_theta_cmd, g_servo.vbus_v);
            g_servo.vf_theta_e = cmd.static_theta_cmd;
            g_servo.vd_req = 0.0f;
            g_servo.vd_eff = 0.0f;
            g_servo.pi_sat = 0U;
        }
        else if (mode == (uint8_t)SERVO_MODE_CURR_LOCK)
        {
            /* 1. 确定性阶跃触发：与 FRA 严格互斥；前 32 帧稳态走快照，第 33 拍起切换至 ISR 私有锁存目标 */
            if (s_step_active && !s_fra_active && !s_fra_abort_req && !s_fra_done_clear_req)
            {
                if (s_step_frames >= BOARD_STEP_PRE_FRAMES)
                {
                    s_step_override_active = true;
                    s_step_active = false;
                }
                else
                {
                    s_step_frames++;
                }
            }

            /* 2. 三相电流 -> 静止系实测电流（锁轴 theta_e = 0） */
            FocDQ_t i_measured = {i_ab_now.alpha, i_ab_now.beta};

            /* 2.5 片内正交锁相扫频步进（完成当拍归零激励并置标志由主循环清零目标） */
            bool fra_step_on = false;
            float fra_id_ref = 0.0f;
            if (s_fra_active)
            {
                fra_ran_this_tick = true;
                fra_step_on = FOC_Fra_Step(&s_fra, i_measured.d, &fra_id_ref);
                if (!fra_step_on || (s_fra.state == FOC_FRA_DONE) ||
                    !s_fra_active || Servo_Fault_HasAny())
                {
                    uint32_t primask = BSP_Power_EnterFaultCritical();
                    if (!s_fra_active || Servo_Fault_HasAny() || s_fra_abort_req)
                    {
                        s_fra_active = false;
                        s_fra_abort_req = true;
                    }
                    else
                    {
                        BSP_Power_MemoryBarrier();
                        s_fra_active = false;
                        s_fra_done_clear_req = true;
                    }
                    fra_step_on = false;
                    BSP_Power_ExitFaultCritical(primask);
                }
            }

            /* 3. 电流指令矢量限幅 <= BOARD_I_CMD_MAX_A (2.2 A) */
            float id_ref_in = cmd.id_ref_cmd;
            float iq_ref_in = cmd.iq_ref_cmd;
            if (fra_step_on)
            {
                id_ref_in = fra_id_ref;
                iq_ref_in = 0.0f;
            }
            else if (fra_ran_this_tick || s_fra_abort_req || s_fra_done_clear_req)
            {
                id_ref_in = 0.0f;
                iq_ref_in = 0.0f;
            }
            else if (s_step_override_active)
            {
                id_ref_in = s_step_target_latched;
                iq_ref_in = 0.0f;
            }

            float id_ref = isfinite(id_ref_in) ? id_ref_in : 0.0f;
            float iq_ref = isfinite(iq_ref_in) ? iq_ref_in : 0.0f;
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

            /* 4. 同步快照增益与同拍瞬时母线电压圆上限 */
            s_pi_d.kp = cmd.curr_kp;
            s_pi_q.kp = cmd.curr_kp;
            s_pi_d.ki = cmd.curr_ki;
            s_pi_q.ki = cmd.curr_ki;

            float v_mod_max = FOC_Svpwm_MaxVoltage(vbus_now, BOARD_PWM_D_MAX);
            float v_limit = (cmd.v_debug_max < v_mod_max) ? cmd.v_debug_max : v_mod_max;

            /* 5. 双轴 PI + SVPWM + 基于指令电流符号的死区前馈补偿 */
            FocPiDqOut_t pi_out = FOC_Pi_StepDQ(&s_pi_d, &s_pi_q, i_reference, i_measured, BOARD_PWM_TS_S, v_limit);
            if (pi_out.valid)
            {
                FocAlphaBeta_t v_ab = {pi_out.v_effective.d, pi_out.v_effective.q};
                d = FOC_Svpwm(v_ab, vbus_now);

                if (cmd.deadtime_v > 0.0f)
                {
                    const float ia_ref = i_reference.d;
                    const float ib_ref = (-0.5f * i_reference.d) + (0.866025404f * i_reference.q);
                    const float ic_ref = (-0.5f * i_reference.d) - (0.866025404f * i_reference.q);
                    d = FOC_Svpwm_ApplyDeadtimeComp(d,
                                                    ia_ref,
                                                    ib_ref,
                                                    ic_ref,
                                                    cmd.deadtime_v,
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
        else if (mode == (uint8_t)SERVO_MODE_CURR_ROT)
        {
            /* M4.2 有感低速旋转电流闭环：本拍仅调用一次 FOC_SinCos(theta_e)，同时服务 Park/反 Park/旋转死区补偿 */
            const float theta_e = Servo_Enc_GetElecAngle();
            const FocSinCos_t sc = FOC_SinCos(theta_e);

            /* 1. 旋转坐标系实测电流（供电流环 PI、遥测与 1 kHz 冻结保护统一使用） */
            const FocDQ_t i_measured = FOC_Park(i_ab_now, sc);
            g_servo.id_meas = i_measured.d;
            g_servo.iq_meas = i_measured.q;

            /* 2. Id_ref = 0，Iq_ref 受快照 iq_limit_a (<= BOARD_I_CMD_MAX_A) 限幅 */
            const float iq_lim = clamp_finite_range(cmd.iq_limit_a, 0.0f, BOARD_I_CMD_MAX_A, BOARD_M42_IQ_LIMIT_A);
            const float iq_ref = clamp_finite_range(cmd.iq_ref_cmd, -iq_lim, iq_lim, 0.0f);
            const FocDQ_t i_reference = {0.0f, iq_ref};
            id_ref_used = iq_ref;
            iq_ref_for_prot = iq_ref;
            iq_meas_for_prot = i_measured.q;
            iq_lim_for_prot = iq_lim;

            /* 3. 同步快照增益与同拍瞬时母线电压圆上限 */
            s_pi_d.kp = cmd.curr_kp;
            s_pi_q.kp = cmd.curr_kp;
            s_pi_d.ki = cmd.curr_ki;
            s_pi_q.ki = cmd.curr_ki;

            float v_mod_max = FOC_Svpwm_MaxVoltage(vbus_now, BOARD_PWM_D_MAX);
            float v_limit = (cmd.v_debug_max < v_mod_max) ? cmd.v_debug_max : v_mod_max;

            /* 4. 双轴 PI -> 反 Park -> SVPWM -> 旋转态参考电流死区前馈补偿 */
            FocPiDqOut_t pi_out = FOC_Pi_StepDQ(&s_pi_d, &s_pi_q, i_reference, i_measured, BOARD_PWM_TS_S, v_limit);
            if (pi_out.valid)
            {
                const FocAlphaBeta_t v_ab = FOC_InvPark(pi_out.v_effective, sc);
                d = FOC_Svpwm(v_ab, vbus_now);

                if (cmd.deadtime_v > 0.0f)
                {
                    const FocAlphaBeta_t i_ab_ref = FOC_InvPark(i_reference, sc);
                    const float ia_ref = i_ab_ref.alpha;
                    const float ib_ref = (-0.5f * i_ab_ref.alpha) + (0.866025404f * i_ab_ref.beta);
                    const float ic_ref = (-0.5f * i_ab_ref.alpha) - (0.866025404f * i_ab_ref.beta);
                    d = FOC_Svpwm_ApplyDeadtimeComp(d,
                                                    ia_ref,
                                                    ib_ref,
                                                    ic_ref,
                                                    cmd.deadtime_v,
                                                    BOARD_DEADTIME_I_THRESH_A,
                                                    vbus_now);
                }

                g_servo.vd_req = pi_out.v_requested.q;
                g_servo.vd_eff = pi_out.v_effective.q;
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
            g_servo.vf_theta_e = theta_e;
        }
        else
        {
            Servo_OpenLoop_SetTarget(&s_openloop, cmd.vf_vq_cmd, cmd.vf_omega_cmd);
            d = Servo_OpenLoop_Step(&s_openloop, BOARD_PWM_TS_S, g_servo.vbus_v);
            g_servo.vf_theta_e = s_openloop.theta_e;
        }

        /* 写 CCR 前复核一次故障与待复位标志：防止优先级 0 Break 抢占后被旧占空比覆盖 */
        if (Servo_Fault_HasAny() || (s_cmd_reset_req != 0U))
        {
            if (Servo_Fault_HasAny())
            {
                BSP_Power_EmergencyDisablePwm();
                s_cmd_reset_req = 1U;
                sync_fault_telemetry();
            }
            g_servo.vd_req = 0.0f;
            g_servo.vd_eff = 0.0f;
            g_servo.pi_sat = 0U;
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
                if (s_fra_active || fra_ran_this_tick)
                {
                    /* 扫频期间快环超时：ISR 停步进并交主循环安全作废 */
                    s_fra_active = false;
                    s_fra_abort_req = true;
                    BSP_Power_MemoryBarrier();
                }
            }

            g_servo.duty[0] = d.du;
            g_servo.duty[1] = d.dv;
            g_servo.duty[2] = d.dw;
        }
    }

    /* 1 kHz 测速与编码器保护：放在写 CCR 与测时之后，不增加 TRGO2->CCR 延迟，按真实 dt_s 补偿漏采 */
    if (s_speed_ticks >= SERVO_SPEED_DIV_TICKS)
    {
        const float dt_s = (float)s_speed_ticks * BOARD_PWM_TS_S;
        s_speed_ticks = 0U;
        const bool running_ok = (g_servo.state == SERVO_STATE_RUNNING) &&
                                !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U);
        const bool curr_rot_on = running_ok &&
                                 (s_accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_ROT);
        if (!Servo_Enc_Step1kHz(dt_s,
                                running_ok,
                                curr_rot_on,
                                iq_ref_for_prot,
                                iq_meas_for_prot,
                                iq_lim_for_prot))
        {
            s_fra_active = false;
            s_fra_abort_req = true;
            BSP_Power_MemoryBarrier();
            s_cmd_reset_req = 1U;
            sync_fault_telemetry();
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
    /* 严格单写者边界（优先级 0）：只做硬件封波、锁故障、停 FRA 步进与置位 s_cmd_reset_req，绝不触碰双缓冲槽/PI/s_fra */
    BSP_Power_DisableBreakIT();
    BSP_Power_EmergencyDisablePwm();
    g_servo.brk_irq_cnt++;
    Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
    s_fra_active = false;
    s_fra_abort_req = true;
    BSP_Power_MemoryBarrier();
    s_cmd_reset_req = 1U;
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
            s_cmd_reset_req = 1U;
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
    if (Servo_Fault_HasAny())
    {
        s_cmd_reset_req = 1U;
    }

    /* 3. 同步故障、录波、编码器与栈水位遥测 */
    sync_fault_telemetry();
    ServoScopeState_t sc_st = SCOPE_IDLE;
    uint32_t sc_cnt = 0U;
    Servo_Scope_GetSnapshot(&sc_st, &sc_cnt);
    g_servo.scope_state = sc_st;
    g_servo.scope_count = sc_cnt;
    g_servo.timing_max_us = ((float)g_servo.timing_ticks_max * 1000000.0f) / BOARD_TIM1_CLK_HZ;
    g_servo.fra_state = (uint8_t)s_fra.state;
    g_servo.fra_progress = s_fra.cur_idx;
    /* 标定期间由 Servo_ZeroCal 独占 SPI1 采样，避免慢环 10 ms 轮询穿插干扰 */
    Servo_Enc_PollSlow((g_servo.state == SERVO_STATE_IDLE) && !s_zcal_owns_cmd);
    sync_enc_telemetry();
    update_stack_watermark();
}

/* 1 ms 电零位标定：响应 zero_cal_cmd，并在标定期间代写 STATIC_VEC 指令（由后续快照发布与开封波流程执行） */
static void zero_cal_step_1ms(bool *out_exited_this_poll)
{
    if (out_exited_this_poll != NULL)
    {
        *out_exited_this_poll = false;
    }

    const uint8_t zcmd = g_servo.zero_cal_cmd;
    if (zcmd != 0U)
    {
        g_servo.zero_cal_cmd = 0U;
        if (zcmd == 1U)
        {
            if (s_zcal_owns_cmd)
            {
                /* 已在标定中：忽略重复启动 */
            }
            else if ((g_servo.state == SERVO_STATE_IDLE) && !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
                     (g_servo.pwm_enable_cmd == 0U) && (g_servo.enc_init_ok != 0U) &&
                     (Servo_Scope_GetState() != SCOPE_EXPORTING) && !s_fra_exporting)
            {
                if (Servo_ZeroCal_Start(g_servo.zero_cal_vd_cmd))
                {
                    s_zcal_saved_mode = g_servo.drive_mode;
                    s_zcal_allow_enable = false;
                    s_zcal_force_off = false;
                    s_zcal_manual_stopped = false;
                    s_zcal_pwm_req = 0U;
                    s_zcal_vd_out = 0.0f;
                    s_zcal_theta_out = 0.0f;
                    s_zcal_owns_cmd = true;
                    sync_enc_telemetry();
                }
            }
            else
            {
                Servo_ZeroCal_RejectStart();
            }
        }
        else if (zcmd == 2U)
        {
            Servo_ZeroCal_Abort();
        }
    }

    if (s_zcal_owns_cmd)
    {
        const ServoZeroCalIn_t in = {
            .running = (g_servo.state == SERVO_STATE_RUNNING) &&
                       (s_accepted_drive_mode == (uint8_t)SERVO_MODE_STATIC_VEC) &&
                       !s_zcal_manual_stopped,
            .fault = Servo_Fault_HasAny() || (s_cmd_reset_req != 0U)
        };
        ServoZeroCalOut_t out;
        Servo_ZeroCal_Step1ms(&in, &out);

        s_zcal_vd_out = out.vd_v;
        s_zcal_theta_out = out.theta_rad;
        g_servo.drive_mode = (uint8_t)SERVO_MODE_STATIC_VEC;
        g_servo.static_vd_cmd = out.vd_v;
        g_servo.static_theta_cmd = out.theta_rad;

        if (!Servo_ZeroCal_IsActive())
        {
            /* 终态强制封波并标记本轮退出：本轮 Poll 不受理任何普通使能请求 */
            if ((g_servo.state == SERVO_STATE_RUNNING) || BSP_Power_IsMoeEnabled())
            {
                stop_pwm_safe();
            }
            g_servo.pwm_enable_cmd = 0U;
            s_zcal_pwm_req = 0U;
            s_zcal_allow_enable = false;
            s_zcal_force_off = false;
            s_zcal_manual_stopped = false;
            s_zcal_vd_out = 0.0f;
            s_zcal_theta_out = 0.0f;
            g_servo.drive_mode = s_zcal_saved_mode;
            g_servo.static_vd_cmd = 0.0f;
            g_servo.static_theta_cmd = 0.0f;
            s_zcal_owns_cmd = false;
            if (out_exited_this_poll != NULL)
            {
                *out_exited_this_poll = true;
            }
            sync_enc_telemetry();
        }
        else if (out.pwm_enable == 0U)
        {
            /* RELEASE / SAMPLE 阶段：由内部条件强制封波并压制外部使能 */
            s_zcal_allow_enable = false;
            s_zcal_force_off = true;
            s_zcal_pwm_req = 0U;
            g_servo.pwm_enable_cmd = 0U;
        }
        else
        {
            /* 仅 ZCAL_ST_START 允许申请本代唯一一次首次开波；一旦进入运行段或手动停机不再授予开波许可 */
            ServoZeroCalResult_t zr;
            Servo_ZeroCal_GetResult(&zr);
            if ((zr.state == (uint8_t)ZCAL_ST_START) && (s_zcal_pwm_req == 0U) && !s_zcal_manual_stopped)
            {
                s_zcal_pwm_req = 1U;
                s_zcal_allow_enable = true;
                s_zcal_force_off = false;
                g_servo.pwm_enable_cmd = 1U;
            }
            else if (zr.state != (uint8_t)ZCAL_ST_START)
            {
                s_zcal_allow_enable = false;
            }
        }
    }
    sync_zero_cal_telemetry();
}

static bool start_fra_export(void)
{
    /* 安全硬门禁：仅在无故障、扫频完成、无中止请求、未运行且 MOE = 0 封波安全态下允许启动导出 */
    if (s_fra_active || s_fra_abort_req || (s_fra.state != FOC_FRA_DONE) || Servo_Fault_HasAny() ||
        BSP_Power_IsMoeEnabled() || (Servo_Scope_GetState() == SCOPE_EXPORTING))
    {
        return false;
    }

    BSP_Power_MemoryBarrier();
    static const char header[] = "freq_hz,samples,ref_sin,ref_cos,meas_sin,meas_cos\r\n";
    if (!BSP_Uart_WriteBlocking((const uint8_t *)header,
                                (uint32_t)(sizeof(header) - 1U),
                                SERVO_FRA_UART_TIMEOUT_MS))
    {
        return false;
    }
    s_fra_export_idx = 0U;
    s_fra_exporting = true;
    return true;
}

static bool poll_fra_export(bool *out_finished)
{
    if (!s_fra_exporting)
    {
        if (out_finished != NULL)
        {
            *out_finished = false;
        }
        return false;
    }

    if (BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() ||
        s_fra_active || s_fra_abort_req || (s_fra.state != FOC_FRA_DONE))
    {
        s_fra_exporting = false;
        if (out_finished != NULL)
        {
            *out_finished = true;
        }
        return false;
    }

    if (s_fra_export_idx < s_fra.num_points)
    {
        const FocFraPoint_t *pt = &s_fra.results[s_fra_export_idx];
        int n = snprintf(s_fra_line_buf,
                         sizeof(s_fra_line_buf),
                         "%.1f,%lu,%.6f,%.6f,%.6f,%.6f\r\n",
                         (double)pt->freq_hz,
                         (unsigned long)pt->sample_cnt,
                         (double)pt->ref_sin_sum,
                         (double)pt->ref_cos_sum,
                         (double)pt->meas_sin_sum,
                         (double)pt->meas_cos_sum);
        if ((n <= 0) || ((size_t)n >= sizeof(s_fra_line_buf)) ||
            !BSP_Uart_WriteBlocking((const uint8_t *)s_fra_line_buf,
                                    (uint32_t)n,
                                    SERVO_FRA_UART_TIMEOUT_MS))
        {
            s_fra_exporting = false;
            if (out_finished != NULL)
            {
                *out_finished = true;
            }
            return false;
        }
        if (BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() ||
            s_fra_active || s_fra_abort_req || (s_fra.state != FOC_FRA_DONE))
        {
            s_fra_exporting = false;
            if (out_finished != NULL)
            {
                *out_finished = true;
            }
            return false;
        }
        s_fra_export_idx++;
    }

    if (s_fra_export_idx >= s_fra.num_points)
    {
        s_fra_exporting = false;
        if (out_finished != NULL)
        {
            *out_finished = true;
        }
        return true;
    }

    if (out_finished != NULL)
    {
        *out_finished = false;
    }
    return true;
}

void Servo_App_Poll(void)
{
    uint32_t now = BSP_Power_GetTickMs();

    if ((now - s_tick_led) >= BOARD_LED_BLINK_MS)
    {
        s_tick_led = now;
        BSP_Power_ToggleHeartbeatLed();
    }

    bool zcal_exited_this_poll = false;
    if ((now - s_tick_1ms) >= 1U)
    {
        s_tick_1ms = now;
        servo_step_1ms();
        zero_cal_step_1ms(&zcal_exited_this_poll);
    }

    /* 1. 单写者交接：优先处理故障/复位请求与 FRA 异步中止/完成清零，未清完前禁止重新开波 */
    if ((s_cmd_reset_req != 0U) || Servo_Fault_HasAny())
    {
        reset_control_state_main_only(true);
        sync_fault_telemetry();
        g_servo.fra_state = (uint8_t)s_fra.state;
        g_servo.fra_progress = s_fra.cur_idx;
    }
    else if (s_fra_abort_req)
    {
        uint32_t basepri = BSP_Power_EnterCritical();
        s_fra_active = false;
        s_fra_abort_req = false;
        s_fra_done_clear_req = false;
        s_step_active = false;
        s_step_override_active = false;
        s_step_frames = 0U;
        s_step_target_latched = 0.0f;
        FOC_Fra_Abort(&s_fra);
        g_servo.id_ref_cmd = 0.0f;
        g_servo.iq_ref_cmd = 0.0f;
        g_servo.fra_export_ok = 0U;
        publish_cmd_snapshot(true);
        BSP_Power_ExitCritical(basepri);
        g_servo.fra_state = (uint8_t)s_fra.state;
        g_servo.fra_progress = s_fra.cur_idx;
    }
    else if (s_fra_done_clear_req)
    {
        uint32_t basepri = BSP_Power_EnterCritical();
        s_fra_done_clear_req = false;
        s_step_active = false;
        s_step_override_active = false;
        s_step_frames = 0U;
        s_step_target_latched = 0.0f;
        g_servo.id_ref_cmd = 0.0f;
        g_servo.iq_ref_cmd = 0.0f;
        publish_cmd_snapshot(true);
        BSP_Power_ExitCritical(basepri);
        g_servo.fra_state = (uint8_t)s_fra.state;
        g_servo.fra_progress = s_fra.cur_idx;
    }
    else
    {
        /* 无故障且无待复位请求：唯一写者将最新 Live Watch / 上层指令发布到双缓冲活动槽 */
        publish_cmd_snapshot(false);
    }

    /* 2. 无故障且复位交接完成时响应安全开/封波命令 */
    if (s_zcal_owns_cmd)
    {
        if (s_zcal_force_off || s_zcal_manual_stopped)
        {
            /* 释放/采样期或已受理手动停机：由内部条件直接强制封波，绝不依赖重读共享命令 */
            if ((g_servo.state == SERVO_STATE_RUNNING) || BSP_Power_IsMoeEnabled())
            {
                stop_pwm_safe();
            }
            g_servo.pwm_enable_cmd = 0U;
        }
        else if (!Servo_Fault_HasAny() && (s_cmd_reset_req == 0U))
        {
            if ((g_servo.state == SERVO_STATE_RUNNING) && (g_servo.pwm_enable_cmd == 0U))
            {
                /* 受理手动封波当轮立即锁存本代终止，禁止同 tick 再写 1 重开同一轮标定 */
                s_zcal_manual_stopped = true;
                s_zcal_allow_enable = false;
                s_zcal_force_off = true;
                s_zcal_pwm_req = 0U;
                stop_pwm_safe();
            }
            else if ((g_servo.state == SERVO_STATE_IDLE) && s_zcal_allow_enable &&
                     (g_servo.pwm_enable_cmd != 0U) &&
                     (Servo_Scope_GetState() != SCOPE_EXPORTING) && !s_fra_exporting)
            {
                (void)try_enable_pwm_stage();
                if (g_servo.state == SERVO_STATE_RUNNING)
                {
                    /* 本代唯一首次开波许可已消费 */
                    s_zcal_allow_enable = false;
                }
            }
            else if (g_servo.state == SERVO_STATE_IDLE)
            {
                g_servo.pwm_enable_cmd = 0U;
            }
        }
    }
    else if (zcal_exited_this_poll)
    {
        /* 标定卸权当轮跳过普通使能路径并清零旧请求，防范退出同轮异步写 1 绕过 */
        g_servo.pwm_enable_cmd = 0U;
    }
    else if (!Servo_Fault_HasAny() && (s_cmd_reset_req == 0U))
    {
        if ((g_servo.state == SERVO_STATE_RUNNING) && (g_servo.pwm_enable_cmd == 0U))
        {
            stop_pwm_safe();
        }
        else if ((g_servo.state == SERVO_STATE_IDLE) && (g_servo.pwm_enable_cmd != 0U) &&
                 (Servo_Scope_GetState() != SCOPE_EXPORTING) && !s_fra_exporting)
        {
            (void)try_enable_pwm_stage();
        }
    }

    /* 3. 响应确定性阶跃命令（仅在锁存生效模式为 CURR_LOCK 且未运行 FRA 时放行） */
    uint8_t step_cmd = g_servo.step_trigger_cmd;
    if (step_cmd != 0U)
    {
        g_servo.step_trigger_cmd = 0U;
        uint32_t basepri = BSP_Power_EnterCritical();
        if (!Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
            !s_fra_active && !s_fra_abort_req && !s_fra_done_clear_req &&
            (g_servo.state == SERVO_STATE_RUNNING) &&
            (s_accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK) &&
            Servo_Scope_Arm())
        {
            s_step_target_latched = isfinite(g_servo.step_id_target) ? g_servo.step_id_target : 0.0f;
            s_step_override_active = false;
            s_step_frames = 0U;
            s_step_active = true;
        }
        BSP_Power_ExitCritical(basepri);
    }

    /* 4. 响应录波命令：1=Arm，2=安全态启动分片 CSV 导出（MOE=1 时由底层拒绝） */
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
            if (s_fra_exporting || !Servo_Scope_StartExport())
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

    /* 5. 响应扫频命令：1=仅在锁存生效模式为 CURR_LOCK 时预计算并启动扫频，2=安全态导出 FRA CSV */
    uint8_t fcmd = g_servo.fra_cmd;
    if (fcmd != 0U)
    {
        g_servo.fra_cmd = 0U;
        if (fcmd == 1U)
        {
            if (!s_fra_active && !s_fra_exporting && !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
                (g_servo.state == SERVO_STATE_RUNNING) &&
                (s_accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK))
            {
                /* 在临界区外预计算 14 频点正余弦步进，避免临界区内执行三角函数 */
                if (FOC_Fra_Start(&s_fra,
                                  BOARD_PWM_FREQ_HZ,
                                  BOARD_FRA_BIAS_A,
                                  BOARD_FRA_AMP_A,
                                  k_fra_freqs_hz,
                                  SERVO_FRA_NUM_POINTS,
                                  BOARD_FRA_SETTLE_S,
                                  BOARD_FRA_MEAS_S))
                {
                    uint32_t basepri = BSP_Power_EnterCritical();
                    if (!Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
                        (g_servo.state == SERVO_STATE_RUNNING) &&
                        (s_accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK))
                    {
                        s_step_active = false;
                        s_step_override_active = false;
                        s_step_frames = 0U;
                        s_step_target_latched = 0.0f;
                        s_fra_abort_req = false;
                        s_fra_done_clear_req = false;
                        g_servo.fra_export_ok = 0U;
                        BSP_Power_MemoryBarrier();
                        s_fra_active = true;
                    }
                    else
                    {
                        FOC_Fra_Abort(&s_fra);
                    }
                    BSP_Power_ExitCritical(basepri);
                }
            }
        }
        else if (fcmd == 2U)
        {
            if (!start_fra_export())
            {
                g_servo.fra_export_ok = 0U;
            }
        }
    }

    if (s_fra_exporting)
    {
        bool done = false;
        bool ok = poll_fra_export(&done);
        if (done)
        {
            /* 短 PRIMASK 原子提交：防止末行发送返回后到提交前瞬间发生 Break 仍把 fra_export_ok 置 1 */
            uint32_t primask = BSP_Power_EnterFaultCritical();
            bool valid_ok = ok && !Servo_Fault_HasAny() && !s_fra_abort_req &&
                            !BSP_Power_IsMoeEnabled() &&
                            !s_fra_active && (s_fra.state == FOC_FRA_DONE);
            g_servo.fra_export_ok = valid_ok ? 1U : 0U;
            BSP_Power_ExitFaultCritical(primask);
        }
    }
}
