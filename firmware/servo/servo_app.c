#include "servo_app.h"
#include "board_cfg.h"
#include "bsp_encoder.h"
#include "bsp_power.h"
#include "bsp_uart.h"
#include "foc_fra.h"
#include "foc_pi.h"
#include "foc_pos.h"
#include "foc_speed_pi.h"
#include "foc_svpwm.h"
#include "foc_transform.h"
#include "servo_enc.h"
#include "servo_fault.h"
#include "servo_openloop.h"
#include "servo_scope.h"
#include "servo_zero_cal.h"
#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
#include "bsp_can.h"
#include "servo_can.h"
#endif

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define SERVO_VBUS_LPF_ALPHA (0.1f)
#define SERVO_REGEN_FORBID_NEG (0x01U)
#define SERVO_REGEN_FORBID_POS (0x02U)
#define SERVO_FRA_UART_TIMEOUT_MS (20U)
#define SERVO_FRA_LINE_BUF_SIZE (128U)
#define SERVO_FRA_NUM_POINTS (14U)
#define SERVO_SPEED_DIV_TICKS (20U) /* 20 kHz / 20 = 1 kHz 测速、速度环与保护节拍 */
#define SERVO_RPM_TO_RAD_S (0.10471975511965977f) /* 2*pi / 60 */
#define SERVO_RAD_S_TO_RPM (9.5492965855137201f)  /* 60 / (2*pi) */

#if defined(__ARMCC_VERSION)
#define SERVO_APP_SLOW_FUNC __attribute__((noinline, section(".text.servo_slow")))
#define SERVO_APP_NOINLINE __attribute__((noinline))
#define SERVO_APP_ALWAYS_INLINE __attribute__((always_inline)) inline
#else
#define SERVO_APP_SLOW_FUNC
#define SERVO_APP_NOINLINE
#define SERVO_APP_ALWAYS_INLINE inline
#endif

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
    float speed_ref_rpm;
    float speed_kp;
    float speed_ki;
    float speed_accel_rpm_s;
} ServoCmdSnapshot_t;

/* 位置目标单独双缓冲，只有写完 CCR 后的慢环需要搬运 64 位目标。 */
typedef struct
{
    int64_t target_counts;   /* 多圈目标，格 */
    float max_speed_rad_s;   /* 指令限速，rad/s */
    uint32_t enable_gen;     /* 所属使能代次 */
    uint32_t fault_gen;      /* 发布时故障代次 */
    uint8_t seq;             /* 本代最后接收的滚码 */
} ServoPosTarget_t;

static ServoPosTarget_t s_pos_targets[2];
static volatile uint8_t s_pos_active_idx; /* 主循环翻牌，慢环只读 */
static FocPos_t s_pos;                    /* 使能时锚定，运行中由慢环独占 */
static uint32_t s_last_pos_cmd_ms;        /* 合法运动指令时间，ms */
static uint32_t s_last_bus_rx_ms;         /* 联机会话最后通信时间，ms */
static uint32_t s_qstop_enter_ms;         /* 快停起点，ms */
static uint32_t s_still_since_ms;         /* 连续停稳起点，ms */
static volatile bool s_still_pending;     /* 慢环任一超限窗立即撤销停稳计时 */
static uint8_t s_reset_vbus_ticks;        /* 故障后连续安全慢环拍数 */
static uint32_t s_reset_generation;       /* 安全窗口对应的锁存代次 */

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

/* 1 kHz 测速分频与 M4.3 速度环/再生限流/整 IRQ 缺失状态（严格由 20 kHz ADC ISR 独占写） */
static uint32_t s_speed_ticks = 0U;
static bool s_isr_enc_was_ready = false;
/* 编码器有效采样时基独立于运行看门狗，停机滑行期间仍连续跟踪。 */
static volatile uint32_t s_enc_last_dwt = 0U;
static volatile bool s_enc_dwt_valid = false;
static volatile uint32_t s_enc_gap_ticks = 0U;  /* 编码器就绪后距上次成功 StepFastDt 的累计缺拍（含 IDLE 与 RUNNING） */
static uint32_t s_rot_miss_ticks = 0U; /* 旋转运行态连续配对 miss 拍数，第 4 拍当场封波锁 ENC_ERR */
static uint32_t s_isr_tick_seq = 0U;
static volatile bool s_irq_dwt_valid = false;
static volatile uint32_t s_last_irq_dwt = 0U;

static FocSpeedPi_t s_speed_pi;
static FocRegenLimiter_t s_regen;
static bool s_regen_first_sample_seen = false;
static float s_speed_ramp_rad_s = 0.0f;
static float s_speed_iq_held = 0.0f;      /* 严格锁存 1 kHz PI 围栏输出 eff（绝不存试算 req） */
static float s_speed_iq_req_last = 0.0f;  /* 最近一次 1 kHz PI 试算值（供录波与遥测区分） */
static float s_curr_rot_iq_eff = 0.0f;    /* CURR_ROT 再生解限平滑斜率状态（正常未限流时直通零延迟） */
static bool s_curr_rot_regen_recovering = false;
static bool s_win_fence_valid = false;
static bool s_win_regen_restricted = false; /* 本慢窗内是否实际受再生围栏压紧（跨拍锁存至 1 kHz 结算） */
static uint8_t s_win_regen_forbid_mask = 0U; /* 独立记录再生禁用半轴，不从窗内普通限幅反推 */
static float s_win_iq_min = -BOARD_M43_IQ_LIMIT_A;
static float s_win_iq_max = BOARD_M43_IQ_LIMIT_A;
static ServoCmdSnapshot_t s_isr_cmd_snap;   /* 20 kHz ISR 私有单写者快照缓存（移出 ISR 栈省 128 B） */
static ServoScopeFrame_t s_isr_scope_frame; /* 20 kHz ISR 私有单写者录波帧缓存（移出 ISR 栈省 64 B） */
static float s_isr_prot_iq_ref = 0.0f;      /* 20 kHz -> 1 kHz 同 ISR 私有传递（免跨调用压浮点栈） */
static float s_isr_prot_iq_meas = 0.0f;
static float s_isr_prot_iq_lim = BOARD_M42_IQ_LIMIT_A;
static volatile uint32_t s_enable_gen = 0U; /* 使能代际：进入 RUNNING 递增，Break/故障只增 s_fault_gen 作废 */
static volatile uint32_t s_fault_gen = 0U;
static uint32_t s_running_gen = 0U;
static uint32_t s_running_fault_gen = 0U;
static volatile bool s_vbus_peak_clear_req = false;

/* M4.3 速度阶跃同步触发状态（与电流阶跃/FRA/零位标定严格互斥） */
static volatile bool s_speed_step_armed = false;
static volatile bool s_speed_step_override = false;
static volatile float s_speed_step_target_rpm = 0.0f;
static bool s_speed_step_wait_ccr = false;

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

/* 先排除普通对称限流，仅标记再生围栏在受限方向上的额外削减（强制内联消除写 CCR 前 Flash 跳转）。 */
static SERVO_APP_ALWAYS_INLINE bool regen_fence_clamps(float iq_request, float iq_lim)
{
    if (s_win_regen_forbid_mask == 0U)
    {
        return false;
    }
    const float iq_sym = clamp_finite_range(iq_request, -iq_lim, iq_lim, 0.0f);
    return (((s_win_regen_forbid_mask & SERVO_REGEN_FORBID_NEG) != 0U) && (iq_sym < 0.0f)) ||
           (((s_win_regen_forbid_mask & SERVO_REGEN_FORBID_POS) != 0U) && (iq_sym > 0.0f));
}

static SERVO_APP_ALWAYS_INLINE bool speed_loop_mode(uint8_t mode)
{
    return (mode == SERVO_MODE_SPEED) || (mode == SERVO_MODE_POSITION);
}

static SERVO_APP_ALWAYS_INLINE bool drive_active(void)
{
    const ServoState_t state = g_servo.state;
    return (state == SERVO_STATE_RUNNING) || (state == SERVO_STATE_QUICK_STOP);
}

/* 调用者屏蔽快环。有效测速窗之外，还要求最后一次成功配对采样未过期。 */
static bool feedback_fresh_locked(void)
{
    return Servo_Enc_IsReady() && Servo_Enc_IsSpeedValid() && s_enc_dwt_valid &&
           (s_enc_gap_ticks == 0U) &&
           ((BSP_Encoder_GetCycles() - s_enc_last_dwt) < BOARD_ENC_MT_MAX_DT_TICKS * BOARD_PWM_PERIOD_CYCLES);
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
        if ((mask & SERVO_FAULT_HARD_MASK) != 0U)
        {
            g_servo.feedback_fresh = false;
        }
        g_servo.has_valid_seq = false;
        g_servo.can_session_active = false;
        s_still_pending = false;
        g_servo.state = SERVO_STATE_FAULT;
    }
    BSP_Power_ExitFaultCritical(primask);
}

static void sync_enc_telemetry(void)
{
    static ServoEncTelemetry_t s_enc_tel_tmp;
    Servo_Enc_GetTelemetry(&s_enc_tel_tmp);
    g_servo.enc_init_ok = s_enc_tel_tmp.init_ok;
    g_servo.enc_total_counts = s_enc_tel_tmp.total_counts;
    g_servo.pos_continuity_lost = s_enc_tel_tmp.pos_continuity_lost;
    const uint32_t basepri = BSP_Power_EnterCritical();
    g_servo.feedback_fresh = feedback_fresh_locked();
    BSP_Power_ExitCritical(basepri);
    g_servo.enc_ready = s_enc_tel_tmp.ready;
    g_servo.enc_abz_cnt = s_enc_tel_tmp.abz_cnt;
    g_servo.enc_z_pin = s_enc_tel_tmp.z_pin;
    g_servo.enc_spi_raw = s_enc_tel_tmp.spi_raw;
    g_servo.enc_spi_ok = s_enc_tel_tmp.spi_ok;
    g_servo.enc_spi_err_cnt = s_enc_tel_tmp.spi_err_cnt;
    g_servo.enc_seed_abz = s_enc_tel_tmp.seed_abz;
    g_servo.enc_seed_span_spi = s_enc_tel_tmp.seed_span_spi;
    g_servo.enc_mech_angle_rad = s_enc_tel_tmp.mech_angle_rad;
    g_servo.enc_elec_angle_rad = s_enc_tel_tmp.elec_angle_rad;
    g_servo.enc_speed_raw_rpm = s_enc_tel_tmp.speed_raw_rpm;
    g_servo.enc_speed_rpm = s_enc_tel_tmp.speed_rpm;
    g_servo.enc_zero_valid = s_enc_tel_tmp.zero_valid;
}

static void sync_zero_cal_telemetry(void)
{
    static ServoZeroCalResult_t s_zcal_res_tmp;
    Servo_ZeroCal_GetResult(&s_zcal_res_tmp);
    g_servo.zero_cal_state = s_zcal_res_tmp.state;
    g_servo.zero_cal_err = s_zcal_res_tmp.err;
    g_servo.zero_cal_offset = s_zcal_res_tmp.offset_abz;
    g_servo.zero_cal_spi_raw = s_zcal_res_tmp.spi_at_lock;
    g_servo.zero_cal_span_spi = s_zcal_res_tmp.span_spi;
    g_servo.zero_cal_travel_neg = s_zcal_res_tmp.travel_neg;
    g_servo.zero_cal_travel_pos = s_zcal_res_tmp.travel_pos;
    g_servo.zero_cal_spread_abz = s_zcal_res_tmp.spread_abz;
}

/* 唯一写者（仅主循环调用）：校验限幅后直接写入后台非活动快照槽（省 64 B 主栈），经内存屏障原子翻牌 */
static void publish_cmd_snapshot(bool force_zero)
{
    const uint8_t cur_idx = s_cmd_active_idx;
    const uint8_t next_idx = (uint8_t)(cur_idx ^ 1U);
    const ServoCmdSnapshot_t *prev = &s_cmd_buf[cur_idx];
    ServoCmdSnapshot_t *snap = &s_cmd_buf[next_idx];
    memset(snap, 0, sizeof(*snap));

    snap->drive_mode = s_zcal_owns_cmd ? (uint8_t)SERVO_MODE_STATIC_VEC : g_servo.drive_mode;
    snap->curr_kp = (isfinite(g_servo.curr_kp_cmd) && (g_servo.curr_kp_cmd >= 0.0f))
                        ? g_servo.curr_kp_cmd
                        : prev->curr_kp;
    snap->curr_ki = (isfinite(g_servo.curr_ki_cmd) && (g_servo.curr_ki_cmd >= 0.0f))
                        ? g_servo.curr_ki_cmd
                        : prev->curr_ki;
    snap->v_debug_max = clamp_finite_range(g_servo.curr_v_debug_max, 0.0f, BOARD_CURR_V_DEBUG_MAX_V, 0.0f);
    snap->deadtime_v = clamp_finite_range(g_servo.deadtime_v_cmd, 0.0f, BOARD_DEADTIME_V_MAX, 0.0f);
    snap->iq_limit_a = clamp_finite_range(g_servo.iq_limit_cmd, 0.0f, BOARD_I_CMD_MAX_A, BOARD_M42_IQ_LIMIT_A);
    snap->speed_kp = (isfinite(g_servo.speed_kp_cmd) && (g_servo.speed_kp_cmd >= 0.0f))
                         ? g_servo.speed_kp_cmd
                         : prev->speed_kp;
    snap->speed_ki = (isfinite(g_servo.speed_ki_cmd) && (g_servo.speed_ki_cmd >= 0.0f))
                         ? g_servo.speed_ki_cmd
                         : prev->speed_ki;
    snap->speed_accel_rpm_s = clamp_finite_range(g_servo.speed_accel_cmd,
                                                 1.0f,
                                                 BOARD_M43_ACCEL_MAX_RPM_S,
                                                 BOARD_M43_ACCEL_DEFAULT_RPM_S);
    snap->vf_omega_cmd = isfinite(g_servo.vf_omega_cmd) ? g_servo.vf_omega_cmd : 0.0f;
    snap->static_theta_cmd = s_zcal_owns_cmd
                                 ? (isfinite(s_zcal_theta_out) ? s_zcal_theta_out : 0.0f)
                                 : (isfinite(g_servo.static_theta_cmd) ? g_servo.static_theta_cmd : 0.0f);

    if (force_zero)
    {
        snap->vf_vq_cmd = 0.0f;
        snap->static_vd_cmd = 0.0f;
        snap->id_ref_cmd = 0.0f;
        snap->iq_ref_cmd = 0.0f;
        snap->speed_ref_rpm = 0.0f;
    }
    else
    {
        snap->vf_vq_cmd = clamp_finite_range(g_servo.vf_vq_cmd, 0.0f, BOARD_VF_MAX_VQ_V, 0.0f);
        snap->static_vd_cmd = s_zcal_owns_cmd
                                  ? clamp_finite_range(s_zcal_vd_out, 0.0f, BOARD_STATIC_MAX_V, 0.0f)
                                  : clamp_finite_range(g_servo.static_vd_cmd, 0.0f, BOARD_STATIC_MAX_V, 0.0f);
        snap->id_ref_cmd = isfinite(g_servo.id_ref_cmd) ? g_servo.id_ref_cmd : 0.0f;
        snap->iq_ref_cmd = isfinite(g_servo.iq_ref_cmd) ? g_servo.iq_ref_cmd : 0.0f;
        snap->speed_ref_rpm = clamp_finite_range(g_servo.speed_ref_rpm_cmd,
                                                 -BOARD_M43_SPEED_MAX_RPM,
                                                 BOARD_M43_SPEED_MAX_RPM,
                                                 0.0f);
    }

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

/* 20 kHz / 1 kHz 共用再生安全围栏：高压且方向不可信 (dir == 0) 时显式双封 [0, 0] */
static uint8_t compute_regen_fence(bool bus_high, int8_t dir, float iq_lim, float *out_lo, float *out_hi)
{
    if (!bus_high)
    {
        *out_lo = -iq_lim;
        *out_hi = iq_lim;
        return 0U;
    }
    else if (dir == 0)
    {
        *out_lo = 0.0f;
        *out_hi = 0.0f;
        return SERVO_REGEN_FORBID_NEG | SERVO_REGEN_FORBID_POS;
    }
    else if (dir > 0)
    {
        *out_lo = 0.0f;
        *out_hi = iq_lim;
        return SERVO_REGEN_FORBID_NEG;
    }
    else
    {
        *out_lo = -iq_lim;
        *out_hi = 0.0f;
        return SERVO_REGEN_FORBID_POS;
    }
}

static bool is_valid_speed_decim(uint16_t d)
{
    return (d == 20U) || (d == 40U) || (d == 80U) || (d == 200U);
}

/* 写 CCR 后的录波帧组装冷路径（留置 Flash 防 LTO 挤占 CCMRAM，不影响 TRGO2->CCR 热路径） */
static SERVO_APP_SLOW_FUNC void capture_scope_post_ccr(bool timing_valid,
                                                       uint32_t timing_ticks,
                                                       bool regen_clamped_this_tick,
                                                       bool step_consumed_this_tick,
                                                       float vbus_now)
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
    if (regen_clamped_this_tick)
    {
        flags |= SERVO_SCOPE_FLAG_REGEN_CLAMP;
    }
    if (step_consumed_this_tick)
    {
        flags |= SERVO_SCOPE_FLAG_STEP_APPLIED;
    }

    if (Servo_Scope_IsSpeedMode())
    {
        s_isr_scope_frame.seq = s_isr_tick_seq;
        /* id_ref / vd_req / vd_eff 已在调用 1 kHz 前定格于 s_isr_scope_frame */
        s_isr_scope_frame.id_meas = Servo_Enc_GetSpeedRadS() * SERVO_RAD_S_TO_RPM;
        s_isr_scope_frame.iq_meas = g_servo.iq_meas;
        s_isr_scope_frame.vbus = vbus_now;
        s_isr_scope_frame.timing_ticks = (timing_valid && (timing_ticks <= 65535U)) ? (uint16_t)timing_ticks : 0U;
        s_isr_scope_frame.flags = (uint16_t)(flags | SERVO_SCOPE_FLAG_SPEED_MODE);
        Servo_Scope_CaptureSampleFromIsr(&s_isr_scope_frame, true);
    }
    else
    {
        s_isr_scope_frame.seq = g_servo.adc_irq_cnt;
        s_isr_scope_frame.id_meas = g_servo.id_meas;
        s_isr_scope_frame.iq_meas = g_servo.iq_meas;
        s_isr_scope_frame.vd_req = g_servo.vd_req;
        s_isr_scope_frame.vd_eff = g_servo.vd_eff;
        s_isr_scope_frame.vbus = vbus_now;
        s_isr_scope_frame.timing_ticks = (timing_valid && (timing_ticks <= 65535U)) ? (uint16_t)timing_ticks : 0U;
        s_isr_scope_frame.flags = flags;
        Servo_Scope_CaptureFromIsr(&s_isr_scope_frame);
    }
}

/* 20 kHz 异常/缺拍冷路径：处理短整 IRQ 缺失补记 GAP 与 ADC 配对漏采封波（留置 Flash） */
static SERVO_APP_SLOW_FUNC void handle_short_irq_gap_cold(uint32_t missed_irqs)
{
    if (Servo_Enc_IsReady())
    {
        Servo_Enc_MarkDirectionDirty();
        if (s_isr_enc_was_ready)
        {
            s_speed_ticks += missed_irqs;
            if (s_enc_gap_ticks <= (UINT32_MAX - missed_irqs))
            {
                s_enc_gap_ticks += missed_irqs;
            }
            else
            {
                s_enc_gap_ticks = UINT32_MAX;
            }
        }
    }
    if (s_rot_miss_ticks <= (UINT32_MAX - missed_irqs))
    {
        s_rot_miss_ticks += missed_irqs;
    }
    else
    {
        s_rot_miss_ticks = UINT32_MAX;
    }
    for (uint32_t m = 0U; m < missed_irqs; m++)
    {
        s_isr_tick_seq++;
        ServoScopeState_t gap_sc_st = Servo_Scope_GetState();
        if (Servo_Scope_IsSpeedMode() &&
            ((gap_sc_st == SCOPE_ARMED) || (gap_sc_st == SCOPE_RECORDING)))
        {
            memset(&s_isr_scope_frame, 0, sizeof(s_isr_scope_frame));
            s_isr_scope_frame.seq = s_isr_tick_seq;
            s_isr_scope_frame.flags = (uint16_t)((Servo_Fault_HasAny() ? SERVO_SCOPE_FLAG_FAULT_ANY : 0U) |
                                                 (BSP_Power_IsMoeEnabled() ? SERVO_SCOPE_FLAG_MOE_ENABLED : 0U));
            Servo_Scope_CaptureSampleFromIsr(&s_isr_scope_frame, false);
        }
    }
}

static SERVO_APP_SLOW_FUNC void handle_pair_miss_cold(bool rot_running_pre)
{
    g_servo.adc_pair_miss_cnt++;
    if (Servo_Enc_IsReady())
    {
        Servo_Enc_MarkDirectionDirty();
        if (s_isr_enc_was_ready && (s_enc_gap_ticks < UINT32_MAX))
        {
            s_enc_gap_ticks++;
        }
    }
    if (s_fra_active)
    {
        /* 扫频期间任何一次 ADC 配对丢失都会偏移激励实际频率：ISR 只停步进并请求主循环作废 */
        s_fra_active = false;
        s_fra_abort_req = true;
        BSP_Power_MemoryBarrier();
    }
    if (rot_running_pre && !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U))
    {
        /* 连续第 4 次配对/短缺拍累计 miss 时（含就绪首拍前），下次最短 dt=5 注定越过 max_dt=4，当场封波锁 ENC_ERR */
        s_rot_miss_ticks++;
        if (s_rot_miss_ticks >= BOARD_ENC_MT_MAX_DT_TICKS)
        {
            BSP_Power_EmergencyDisablePwm();
            Servo_Fault_Latch(SERVO_FAULT_ENC_ERR);
            s_fault_gen++;
            s_cmd_reset_req = 1U;
            s_speed_iq_held = 0.0f;
            s_curr_rot_iq_eff = 0.0f;
            s_curr_rot_regen_recovering = false;
            sync_fault_telemetry();
        }
    }
    ServoScopeState_t miss_sc_st = Servo_Scope_GetState();
    if (Servo_Scope_IsSpeedMode() &&
        ((miss_sc_st == SCOPE_ARMED) || (miss_sc_st == SCOPE_RECORDING)))
    {
        memset(&s_isr_scope_frame, 0, sizeof(s_isr_scope_frame));
        s_isr_scope_frame.seq = s_isr_tick_seq;
        s_isr_scope_frame.flags = (uint16_t)((Servo_Fault_HasAny() ? SERVO_SCOPE_FLAG_FAULT_ANY : 0U) |
                                             (BSP_Power_IsMoeEnabled() ? SERVO_SCOPE_FLAG_MOE_ENABLED : 0U));
        Servo_Scope_CaptureSampleFromIsr(&s_isr_scope_frame, false);
    }
}

/* 1 kHz 慢环前半段：软 M/T 测速与保护（与后半段速度 PI 串行分帧，避免同时叠压栈帧，留置 Flash） */
static SERVO_APP_SLOW_FUNC bool run_1khz_enc_prot_slow(uint32_t win_ticks)
{
    const bool running_ok = drive_active() &&
                            !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U);
    const uint8_t mode_1k = s_accepted_drive_mode;
    const bool rot_on = running_ok &&
                        ((mode_1k == (uint8_t)SERVO_MODE_CURR_ROT) ||
                         speed_loop_mode(mode_1k));
    const float os_rpm = speed_loop_mode(mode_1k)
                             ? BOARD_M43_OVERSPEED_RPM
                             : BOARD_M42_OVERSPEED_RPM;
    const bool regen_zero_forced = s_win_fence_valid &&
                                   (s_win_iq_min == 0.0f) &&
                                   (s_win_iq_max == 0.0f);

    if (!Servo_Enc_Step1kHzMt(win_ticks,
                              running_ok,
                              rot_on,
                              os_rpm,
                              s_isr_prot_iq_ref,
                              s_isr_prot_iq_meas,
                              s_isr_prot_iq_lim,
                              regen_zero_forced))
    {
        s_fra_active = false;
        s_fra_abort_req = true;
        s_fault_gen++;
        s_speed_iq_held = 0.0f;
        BSP_Power_MemoryBarrier();
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
        return false;
    }
    if ((g_servo.state == SERVO_STATE_QUICK_STOP) &&
        !(fabsf(Servo_Enc_GetSpeedRadS()) < BOARD_QSTOP_STILL_RPM * SERVO_RPM_TO_RAD_S))
    {
        s_still_pending = false;
    }
    return rot_on;
}

/* 写完三路 CCR 后读取本代快照，位置 P 输出直接进入速度 PI，不再叠加速度斜坡。 */
static SERVO_APP_SLOW_FUNC bool run_position_slow(float dt_s)
{
    const uint8_t idx = s_pos_active_idx;
    BSP_Power_MemoryBarrier();
    const ServoPosTarget_t *target = &s_pos_targets[idx];
    const bool valid = g_servo.has_valid_seq && (target->enable_gen == s_enable_gen) &&
                       (target->fault_gen == s_fault_gen);
    /* 仅 ADC 慢环使用，静态缓存避免与位置规划器的临时状态叠压主栈。 */
    static FocPosInput_t in;
    in = (FocPosInput_t){
        .measured_counts = Servo_Enc_GetTotalCounts(),
        .target_counts = valid ? target->target_counts : 0,
        .max_speed_rad_s = valid ? target->max_speed_rad_s : 0.0f,
        .dt_s = dt_s,
        .has_target = valid,
        .forbid_negative_accel = (s_win_regen_forbid_mask & SERVO_REGEN_FORBID_NEG) != 0U,
        .forbid_positive_accel = (s_win_regen_forbid_mask & SERVO_REGEN_FORBID_POS) != 0U
    };
    const FocPosOut_t out = FOC_Pos_Step(&s_pos, &in);
    if (!out.valid)
    {
        if (!Servo_Fault_HasAny())
        {
            Servo_Fault_Latch(SERVO_FAULT_INIT_FAIL);
        }
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
        return false;
    }
    g_servo.pos_ref_counts = s_pos.ref_counts;
    s_speed_ramp_rad_s = out.speed_reference_rad_s;
    return true;
}

/* 1 kHz 慢环后半段：速度斜坡、非对称速度 PI 与下一窗安全围栏重置（留置 Flash） */
static SERVO_APP_SLOW_FUNC bool run_1khz_speed_ctrl_slow(uint32_t win_ticks,
                                                          bool cmd_loaded,
                                                          bool *out_regen_clamped)
{
    *out_regen_clamped = false;
    const float dt_s = (float)win_ticks * BOARD_PWM_TS_S;
    const uint8_t mode_1k = s_accepted_drive_mode;
    const int8_t fresh_dir = Servo_Enc_GetRegenDirection();
    bool step_consumed = false;

    g_servo.regen_dir_state = fresh_dir;

    if (speed_loop_mode(mode_1k) && cmd_loaded)
    {
        bool step_triggered_now = false;
        if (s_speed_step_armed)
        {
            ServoScopeState_t sc_now = SCOPE_IDLE;
            uint32_t sc_cnt = 0U;
            Servo_Scope_GetSnapshot(&sc_now, &sc_cnt);
            if ((sc_now == SCOPE_RECORDING) && (sc_cnt > BOARD_STEP_PRE_FRAMES))
            {
                s_speed_step_override = true;
                s_speed_step_armed = false;
                step_triggered_now = true;
            }
        }

        const bool stopping = g_servo.state == SERVO_STATE_QUICK_STOP;
        if (stopping || (mode_1k == SERVO_MODE_SPEED))
        {
            const float speed_rpm = s_speed_step_override ? s_speed_step_target_rpm : s_isr_cmd_snap.speed_ref_rpm;
            const float target_rad_s = stopping ? 0.0f : SERVO_RPM_TO_RAD_S *
                clamp_finite_range(speed_rpm, -BOARD_M43_SPEED_MAX_RPM, BOARD_M43_SPEED_MAX_RPM, 0.0f);
            const float accel_rpm_s = stopping ? BOARD_QSTOP_DECEL_RPM_S : s_isr_cmd_snap.speed_accel_rpm_s;
            /* 再生限制取整个慢窗的交集，末拍退出滞回也不能提前放行。 */
            const bool ramp_freeze = s_win_regen_restricted &&
                                     (((s_win_iq_min >= 0.0f) && (target_rad_s < s_speed_ramp_rad_s)) ||
                                      ((s_win_iq_max <= 0.0f) && (target_rad_s > s_speed_ramp_rad_s)));
            if (!ramp_freeze)
            {
                (void)FOC_SpeedRamp_Step(&s_speed_ramp_rad_s, target_rad_s, accel_rpm_s * SERVO_RPM_TO_RAD_S, dt_s);
            }
        }

        s_speed_pi.kp = s_isr_cmd_snap.speed_kp;
        s_speed_pi.ki = s_isr_cmd_snap.speed_ki;
        const float speed_meas_rad_s = Servo_Enc_GetSpeedRadS();
        /* 快停期间仅允许与实测速率相反的转矩，自然滑行快于斜坡时不可反向追速。 */
        const float iq_min = (stopping && (speed_meas_rad_s <= 0.0f)) ? 0.0f : s_win_iq_min;
        const float iq_max = (stopping && (speed_meas_rad_s >= 0.0f)) ? 0.0f : s_win_iq_max;
        const FocSpeedPiOut_t sp_out = FOC_SpeedPi_StepAsym(&s_speed_pi,
                                                            s_speed_ramp_rad_s,
                                                            speed_meas_rad_s,
                                                            dt_s, iq_min, iq_max);

        uint32_t primask = BSP_Power_EnterFaultCritical();
        const bool published = !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
                               (s_running_gen == s_enable_gen) && (s_running_fault_gen == s_fault_gen) &&
                               sp_out.valid;
        if (published)
        {
            s_speed_iq_held = sp_out.iq_effective;
            s_speed_iq_req_last = sp_out.iq_requested;
            g_servo.speed_ramp_rpm = s_speed_ramp_rad_s * SERVO_RAD_S_TO_RPM;
            g_servo.speed_iq_req = sp_out.iq_requested;
            g_servo.speed_iq_eff = sp_out.iq_effective;
            g_servo.speed_pi_sat = sp_out.saturated ? 1U : 0U;
            if (step_triggered_now)
            {
                /* 仅在同代原子发布成功后确认速度阶跃消费拍号，Break 抢占后绝不虚报 */
                g_servo.speed_step_consume_seq = s_isr_tick_seq;
                s_speed_step_wait_ccr = true;
                step_consumed = true;
            }
        }
        else
        {
            s_speed_iq_held = 0.0f;
            s_speed_iq_req_last = 0.0f;
            g_servo.speed_iq_req = 0.0f;
            g_servo.speed_iq_eff = 0.0f;
            g_servo.speed_pi_sat = 0U;
            if (step_triggered_now)
            {
                s_speed_step_override = false;
                s_speed_step_wait_ccr = false;
                step_consumed = false;
            }
        }
        BSP_Power_ExitFaultCritical(primask);
        /* 旧窗围栏仍然有效：末拍退出滞回也不能漏记本次 PI 试算受限。 */
        if (published)
        {
            *out_regen_clamped = regen_fence_clamps(sp_out.iq_requested, s_isr_prot_iq_lim);
        }
    }

    float next_lo = -s_isr_prot_iq_lim;
    float next_hi = s_isr_prot_iq_lim;
    s_win_regen_forbid_mask = compute_regen_fence(s_regen.active, fresh_dir, s_isr_prot_iq_lim,
                                                 &next_lo, &next_hi);
    s_win_iq_min = next_lo;
    s_win_iq_max = next_hi;
    s_win_fence_valid = true;
    s_win_regen_restricted = s_regen.active;

    return step_consumed;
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

    g_servo.has_valid_seq = false;
    g_servo.pos_ref_counts = 0;
    s_still_pending = false;
    g_servo.vf_vq_cmd = 0.0f;
    g_servo.static_vd_cmd = 0.0f;
    g_servo.id_ref_cmd = 0.0f;
    g_servo.iq_ref_cmd = 0.0f;
    g_servo.speed_ref_rpm_cmd = 0.0f;
    g_servo.vd_req = 0.0f;
    g_servo.vd_eff = 0.0f;
    g_servo.pi_sat = 0U;
    g_servo.step_trigger_cmd = 0U;
    g_servo.speed_step_trigger_cmd = 0U;
    g_servo.speed_iq_req = 0.0f;
    g_servo.speed_iq_eff = 0.0f;
    g_servo.iq_ref_applied = 0.0f;
    g_servo.speed_pi_sat = 0U;
    g_servo.regen_clamped = 0U;
    if (Servo_Fault_HasAny())
    {
        g_servo.pwm_enable_cmd = 0U;
    }

    Servo_OpenLoop_SetTarget(&s_openloop, 0.0f, g_servo.vf_omega_cmd);
    FOC_Pi_Reset(&s_pi_d);
    FOC_Pi_Reset(&s_pi_q);
    /* 注意：严禁在此调用 FOC_RegenLimiter_Reset(&s_regen)！母线高压滞回必须跨停机/重使能保持 */
    FOC_SpeedPi_Reset(&s_speed_pi);
    s_speed_iq_held = 0.0f;
    s_speed_iq_req_last = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    s_speed_ramp_rad_s = 0.0f;
    g_servo.speed_ramp_rpm = 0.0f;
    s_win_fence_valid = false;
    s_win_regen_restricted = false;
    s_win_regen_forbid_mask = 0U;
    s_irq_dwt_valid = false;
    s_rot_miss_ticks = 0U;
    s_step_active = false;
    s_step_override_active = false;
    s_step_frames = 0U;
    s_step_target_latched = 0.0f;
    s_speed_step_armed = false;
    s_speed_step_override = false;
    s_speed_step_target_rpm = 0.0f;
    s_speed_step_wait_ccr = false;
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

/* 主循环出队后仍可能收到急停，开波与复位原子提交前再查一次。 */
static bool can_safety_pending(void)
{
#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    return BSP_Can_HasPendingSafety();
#else
    return false;
#endif
}

/* 统一安全开波序列：校准/命令/复位请求/零位与按需冷启动门禁 -> 预检 -> 50% UEV -> 临界区复核并置 MOE=1 */
static bool try_enable_pwm_stage(bool remote)
{
    if (Servo_Fault_HasAny() || !s_calib_done || (!remote && (g_servo.pwm_enable_cmd == 0U)) ||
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
    if (remote ? (req_mode != SERVO_MODE_POSITION) : (req_mode > SERVO_MODE_SPEED))
    {
        g_servo.pwm_enable_cmd = 0U;
        return false;
    }

    /* 远程位置模式已在切换时完成种子，禁止失去连续性后再播种。 */
    if (remote && (!Servo_Enc_IsReady() || Servo_Enc_IsContinuityLost()))
    {
        return false;
    }
    if ((req_mode == SERVO_MODE_CURR_ROT) || speed_loop_mode(req_mode))
    {
        if (!Servo_Enc_IsZeroValid())
        {
            /* 零位尚未标定：拒绝有感旋转开波，但保持 IDLE 方便切回标定 */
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
    if (remote)
    {
        static const FocPosCfg_t cfg = {
            .cpr = BOARD_ENC_CPR, .kp = BOARD_POS_KP,
            .default_speed_rad_s = BOARD_POS_DEFAULT_RPM * SERVO_RPM_TO_RAD_S,
            .max_speed_rad_s = BOARD_M43_SPEED_MAX_RPM * SERVO_RPM_TO_RAD_S,
            .accel_rad_s2 = ((BOARD_POS_ACCEL_RPM_S < BOARD_M43_ACCEL_MAX_RPM_S)
                                 ? BOARD_POS_ACCEL_RPM_S : BOARD_M43_ACCEL_MAX_RPM_S) * SERVO_RPM_TO_RAD_S
        };
        cancelled = !Servo_Enc_IsReady() || !Servo_Enc_IsZeroValid() || Servo_Enc_IsContinuityLost() ||
                    !FOC_Pos_Init(&s_pos, &cfg, Servo_Enc_GetTotalCounts());
    }
    uint32_t primask = BSP_Power_EnterFaultCritical();
    if (cancelled || Servo_Fault_HasAny() || (s_cmd_reset_req != 0U) || can_safety_pending())
    {
        BSP_Power_EmergencyDisablePwm();
        if (Servo_Fault_HasAny())
        {
            g_servo.state = SERVO_STATE_FAULT;
        }
        cancelled = true;
    }
    else if (remote ? (g_servo.pwm_enable_cmd != 0U) : (g_servo.pwm_enable_cmd == 0U))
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
            if (Servo_Fault_HasAny() || (s_cmd_reset_req != 0U) || can_safety_pending())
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
                /* 新使能代际提交：清零速度 PI/held 并对齐当前实测转速，绝不清零再生滞回 s_regen.active */
                s_enable_gen++;
                s_running_gen = s_enable_gen;
                s_running_fault_gen = s_fault_gen;
                FOC_SpeedPi_Reset(&s_speed_pi);
                s_speed_iq_held = 0.0f;
                s_speed_iq_req_last = 0.0f;
                s_curr_rot_iq_eff = 0.0f;
                s_curr_rot_regen_recovering = false;
                s_speed_ramp_rad_s = (req_mode == (uint8_t)SERVO_MODE_SPEED) ? Servo_Enc_GetSpeedRadS() : 0.0f;
                g_servo.speed_ramp_rpm = s_speed_ramp_rad_s * SERVO_RAD_S_TO_RPM;
                s_win_fence_valid = false;
                s_win_regen_restricted = false;
                s_win_regen_forbid_mask = 0U;
                if (remote)
                {
                    s_last_pos_cmd_ms = BSP_Power_GetTickMs();
                    s_last_bus_rx_ms = s_last_pos_cmd_ms;
                    g_servo.can_session_active = true;
                    g_servo.pos_ref_counts = s_pos.ref_counts;
                }
                if ((req_mode == SERVO_MODE_CURR_ROT) || speed_loop_mode(req_mode))
                {
                    s_last_irq_dwt = BSP_Encoder_GetCycles();
                    s_irq_dwt_valid = true;
                }
                else
                {
                    s_irq_dwt_valid = false;
                }
                s_rot_miss_ticks = 0U;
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

SERVO_APP_NOINLINE void Servo_App_Init(void)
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

    g_servo.speed_ref_rpm_cmd = 0.0f;
    g_servo.speed_kp_cmd = BOARD_M43_SPEED_KP_DEFAULT;
    g_servo.speed_ki_cmd = BOARD_M43_SPEED_KI_DEFAULT;
    g_servo.speed_accel_cmd = BOARD_M43_ACCEL_DEFAULT_RPM_S;
    g_servo.speed_step_target_rpm = 0.0f;
    g_servo.speed_step_trigger_cmd = 0U;
    g_servo.scope_decim_cmd = 20U;
    g_servo.vbus_peak_clear_cmd = 0U;
    g_servo.speed_ramp_rpm = 0.0f;
    g_servo.speed_iq_req = 0.0f;
    g_servo.speed_iq_eff = 0.0f;
    g_servo.iq_ref_applied = 0.0f;
    g_servo.speed_pi_sat = 0U;
    g_servo.regen_active = 0U;
    g_servo.regen_clamped = 0U;
    g_servo.regen_dir_state = 0;
    g_servo.vbus_peak_v = 0.0f;
    g_servo.speed_step_consume_seq = 0U;
    g_servo.speed_step_ccr_seq = 0U;
    FOC_SpeedPi_Init(&s_speed_pi, BOARD_M43_SPEED_KP_DEFAULT, BOARD_M43_SPEED_KI_DEFAULT);
    (void)FOC_RegenLimiter_Init(&s_regen,
                                BOARD_M43_REGEN_ENTER_V,
                                BOARD_M43_REGEN_EXIT_V,
                                BOARD_M43_REGEN_DEADBAND_RPM * SERVO_RPM_TO_RAD_S);
    s_regen_first_sample_seen = false;
    s_speed_ramp_rad_s = 0.0f;
    s_speed_iq_held = 0.0f;
    s_speed_iq_req_last = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    s_win_fence_valid = false;
    s_win_regen_restricted = false;
    s_win_regen_forbid_mask = 0U;
    s_reset_vbus_ticks = 0U;
    s_reset_generation = 0U;
    g_servo.can_session_active = false;
    g_servo.has_valid_seq = false;
    g_servo.feedback_fresh = false;
    g_servo.pos_continuity_lost = false;
    g_servo.enc_total_counts = 0;
    g_servo.pos_ref_counts = 0;
    s_pos_active_idx = 0U;
    s_still_pending = false;
    s_enable_gen = 0U;
    s_fault_gen = 0U;
    s_running_gen = 0U;
    s_running_fault_gen = 0U;
    s_enc_gap_ticks = 0U;
    s_rot_miss_ticks = 0U;
    s_isr_tick_seq = 0U;
    s_irq_dwt_valid = false;
    s_last_irq_dwt = 0U;
    s_vbus_peak_clear_req = false;
    s_speed_step_armed = false;
    s_speed_step_override = false;
    s_speed_step_target_rpm = 0.0f;
    s_speed_step_wait_ccr = false;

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
    s_enc_last_dwt = 0U;
    s_enc_dwt_valid = false;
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

#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    /* 封波期间启动总线，控制器失败沿用不可远程复位的初始化故障。 */
    if (!BSP_Can_Init())
    {
        Servo_Fault_Latch(SERVO_FAULT_INIT_FAIL);
    }
#endif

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
#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    Servo_Can_Init(s_tick_1ms);
#endif
    s_last_adc_irq_cnt = g_servo.adc_irq_cnt;
    update_stack_watermark();
}

SERVO_APP_SLOW_FUNC static void handle_dwt_gap_fault_cold(void)
{
    BSP_Power_EmergencyDisablePwm();
    Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
    s_fault_gen++;
    s_cmd_reset_req = 1U;
    s_speed_iq_held = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    if (Servo_Enc_IsReady())
    {
        Servo_Enc_MarkDirectionDirty();
    }
    sync_fault_telemetry();
}

SERVO_APP_SLOW_FUNC static void handle_fault_or_reset_cold(void)
{
    /* 严格单写者：故障/待复位态 ISR 绝不写双缓冲槽、g_servo.*_cmd、PI 或 s_fra，仅封波并清输出遥测 */
    if (Servo_Fault_HasAny())
    {
        BSP_Power_EmergencyDisablePwm();
        s_fault_gen++;
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
    }
    if (s_fra_active)
    {
        s_fra_active = false;
        s_fra_abort_req = true;
    }
    s_speed_iq_held = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    g_servo.vd_req = 0.0f;
    g_servo.vd_eff = 0.0f;
    g_servo.iq_ref_applied = 0.0f;
    g_servo.pi_sat = 0U;
    g_servo.regen_clamped = 0U;
}

void Servo_App_OnAdcIrq(void)
{
    static uint16_t raw[3];
    static float i_now[3];
    uint16_t vbus_raw = 0U;

    BSP_Power_SetDebugPin(true);

    const uint8_t active_mode = s_accepted_drive_mode;
    const bool is_rot_mode = (active_mode == (uint8_t)SERVO_MODE_CURR_ROT) ||
                             speed_loop_mode(active_mode);
    const bool rot_running_pre = s_calib_done && drive_active() &&
                                 !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) && is_rot_mode;

    /* 整 IRQ 缺失与短缺拍（1~3 拍）独立硬件 DWT 时间证据：>=225 us 立即封波，[75,225) us 补记真实缺拍并撤方向信任 */
    uint32_t missed_irqs = 0U;
    uint32_t rot_dwt_now = 0U;
    if (!rot_running_pre)
    {
        s_irq_dwt_valid = false;
        s_rot_miss_ticks = 0U;
    }
    else
    {
        rot_dwt_now = BSP_Encoder_GetCycles();
        if (s_irq_dwt_valid)
        {
            const uint32_t dwt_delta = (uint32_t)(rot_dwt_now - s_last_irq_dwt);
            if (dwt_delta >= BOARD_IRQ_MAX_GAP_CYCLES)
            {
                handle_dwt_gap_fault_cold();
            }
            else if (dwt_delta >= BOARD_IRQ_SHORT_GAP_MIN_CYCLES)
            {
                const uint32_t step_ticks =
                    (dwt_delta + (BOARD_PWM_PERIOD_CYCLES / 2U)) / BOARD_PWM_PERIOD_CYCLES;
                if (step_ticks > BOARD_ENC_MT_MAX_DT_TICKS)
                {
                    handle_dwt_gap_fault_cold();
                }
                else if (step_ticks > 1U)
                {
                    missed_irqs = step_ticks - 1U;
                }
            }
        }
        s_last_irq_dwt = rot_dwt_now;
        s_irq_dwt_valid = true;
    }

    /* 若本拍前发生 1~3 拍短整 IRQ 缺失：按真实物理拍补齐时基/缺拍计数/方向撤信与录波 GAP，禁止将 2 拍位移误算成 1 拍 */
    if (missed_irqs > 0U)
    {
        handle_short_irq_gap_cold(missed_irqs);
    }

    s_isr_tick_seq++;

    /* s_speed_ticks 严格由 20 kHz ADC ISR 独占，在 adc_pair_miss 前无条件计数；
     * 绝不在 IDLE->RUNNING 边沿单方面清零 s_speed_ticks，确保 dt_s 与 last_speed_counts 始终覆盖同一窗口 */
    if (!Servo_Enc_IsReady())
    {
        s_isr_enc_was_ready = false;
        s_enc_last_dwt = 0U;
        s_enc_dwt_valid = false;
        s_speed_ticks = 0U;
        s_enc_gap_ticks = 0U;
    }
    else if (s_isr_enc_was_ready)
    {
        s_speed_ticks++;
    }

    if (!BSP_Power_ReadInjectedRaw(raw, &vbus_raw))
    {
        handle_pair_miss_cold(rot_running_pre);
        BSP_Power_SetDebugPin(false);
        return;
    }

    const uint32_t enc_gap_before = s_enc_gap_ticks;
    s_enc_gap_ticks = 0U;
    s_rot_miss_ticks = 0U;

    g_servo.adc_raw[0] = raw[0];
    g_servo.adc_raw[1] = raw[1];
    g_servo.adc_raw[2] = raw[2];
    g_servo.vbus_raw = vbus_raw;
    float vbus_now = (float)vbus_raw * BOARD_VBUS_PER_LSB;

    /* 20 kHz 单写者母线峰值锁存 + 再生滞回推进（含热复位首样 > 26 V 自动锁存，IDLE/RUNNING 均推进） */
    if (s_vbus_peak_clear_req)
    {
        g_servo.vbus_peak_v = 0.0f;
        s_vbus_peak_clear_req = false;
    }
    if (isfinite(vbus_now))
    {
        if (vbus_now > g_servo.vbus_peak_v)
        {
            g_servo.vbus_peak_v = vbus_now;
        }
        if (!s_regen_first_sample_seen)
        {
            s_regen_first_sample_seen = true;
            if (vbus_now > BOARD_M43_REGEN_EXIT_V)
            {
                (void)FOC_RegenLimiter_Step(&s_regen, BOARD_M43_REGEN_ENTER_V, 0.0f, 0.0f, 0.0f);
            }
        }
        (void)FOC_RegenLimiter_Step(&s_regen, vbus_now, 0.0f, 0.0f, 0.0f);
    }
    g_servo.regen_active = s_regen.active ? 1U : 0U;

    i_now[0] = ((float)raw[0] - g_servo.adc_offset[0]) * BOARD_I_PER_LSB * BOARD_I_SIGN;
    i_now[1] = ((float)raw[1] - g_servo.adc_offset[1]) * BOARD_I_PER_LSB * BOARD_I_SIGN;
    i_now[2] = ((float)raw[2] - g_servo.adc_offset[2]) * BOARD_I_PER_LSB * BOARD_I_SIGN;
    g_servo.i_abc[0] = i_now[0];
    g_servo.i_abc[1] = i_now[1];
    g_servo.i_abc[2] = i_now[2];

    /* 默认刷新静止系电流（CURR_ROT / SPEED 模式下随后会被真实 Park 旋转系 id/iq 覆写） */
    FocAlphaBeta_t i_ab_now = FOC_Clarke(i_now[0], i_now[1]);
    g_servo.id_meas = i_ab_now.alpha;
    g_servo.iq_meas = i_ab_now.beta;

    if (s_calib_done)
    {
        Servo_Fault_CheckSwOcp(i_now);
    }

    /* 编码器已就绪时每拍在 20 kHz 做单拍跳变校验、软 M/T 边沿记账与方向过期/冲突撤信 */
    if ((Servo_Fault_GetMask() & SERVO_FAULT_HARD_MASK) == 0U)
    {
        uint32_t enc_dt_ticks = s_isr_enc_was_ready ? (enc_gap_before + 1U) : 1U;
        bool idle_large_gap = false;
        if (Servo_Enc_IsReady())
        {
            const uint32_t dwt_now = rot_running_pre ? rot_dwt_now : BSP_Encoder_GetCycles();
            if (!rot_running_pre && s_isr_enc_was_ready)
            {
                idle_large_gap = (enc_gap_before >= BOARD_ENC_MT_MAX_DT_TICKS);
                if (s_enc_dwt_valid && !idle_large_gap)
                {
                    const uint32_t dwt_delta = (uint32_t)(dwt_now - s_enc_last_dwt);
                    if (dwt_delta >= (BOARD_ENC_MT_MAX_DT_TICKS * BOARD_PWM_PERIOD_CYCLES))
                    {
                        idle_large_gap = true;
                    }
                    else if (dwt_delta >= BOARD_IRQ_SHORT_GAP_MIN_CYCLES)
                    {
                        /* DWT 已包含配对漏采，只补超出已记拍数的差额。 */
                        const uint32_t enc_dwt_ticks =
                            (dwt_delta + (BOARD_PWM_PERIOD_CYCLES / 2U)) / BOARD_PWM_PERIOD_CYCLES;
                        if (enc_dwt_ticks > BOARD_ENC_MT_MAX_DT_TICKS)
                        {
                            idle_large_gap = true;
                        }
                        else if (enc_dwt_ticks > enc_dt_ticks)
                        {
                            s_speed_ticks += enc_dwt_ticks - enc_dt_ticks;
                            enc_dt_ticks = enc_dwt_ticks;
                        }
                    }
                }
            }
            s_enc_last_dwt = dwt_now;
            s_enc_dwt_valid = true;
        }
        if (idle_large_gap)
        {
            /* IDLE/非旋转态出现长断档后，重锚当前 ABZ 位置与测速基准，避免滑行超 64 格误锁 ENC_ERR */
            Servo_Enc_ResyncAfterIdleGap();
            s_speed_ticks = 0U;
        }
        else
        {
            if (!Servo_Enc_StepFastDt(enc_dt_ticks))
            {
                s_fra_active = false;
                s_fra_abort_req = true;
                BSP_Power_MemoryBarrier();
                s_fault_gen++;
                s_cmd_reset_req = 1U;
                s_speed_iq_held = 0.0f;
                s_curr_rot_iq_eff = 0.0f;
                s_curr_rot_regen_recovering = false;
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
    }
    g_servo.regen_dir_state = Servo_Enc_GetRegenDirection();

    uint32_t timing_ticks = 0U;
    bool timing_valid = false;
    bool fra_ran_this_tick = false;
    bool regen_clamped_this_tick = false;
    bool step_consumed_this_tick = false;
    float id_ref_used = 0.0f;
    s_isr_prot_iq_ref = 0.0f;
    s_isr_prot_iq_meas = 0.0f;
    s_isr_prot_iq_lim = BOARD_M42_IQ_LIMIT_A;
    float scope_iq_req_snap = 0.0f;
    float scope_iq_eff_snap = 0.0f;
    float scope_speed_ramp_snap = g_servo.speed_ramp_rpm;
    bool cmd_loaded = false;
    bool speed_ccr_pending_confirm = false;

    if (Servo_Fault_HasAny() || (s_cmd_reset_req != 0U))
    {
        handle_fault_or_reset_cold();
    }
    else if (s_calib_done && drive_active())
    {
        /* 每拍只读一次活动双缓冲快照到 ISR 私有静存（省 128 B 栈），全程只认 IDLE->RUNNING 锁存模式 */
        const uint8_t cmd_idx = s_cmd_active_idx;
        BSP_Power_MemoryBarrier();
        s_isr_cmd_snap = s_cmd_buf[cmd_idx];
        cmd_loaded = true;
        const ServoCmdSnapshot_t *const cmd = &s_isr_cmd_snap;
        const uint8_t mode = s_accepted_drive_mode;
        FocDuty_t d;

        if (mode == (uint8_t)SERVO_MODE_STATIC_VEC)
        {
            d = compute_static_vector_duty(cmd->static_vd_cmd, cmd->static_theta_cmd, g_servo.vbus_v);
            g_servo.vf_theta_e = cmd->static_theta_cmd;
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
            float id_ref_in = cmd->id_ref_cmd;
            float iq_ref_in = cmd->iq_ref_cmd;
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
            s_pi_d.kp = cmd->curr_kp;
            s_pi_q.kp = cmd->curr_kp;
            s_pi_d.ki = cmd->curr_ki;
            s_pi_q.ki = cmd->curr_ki;

            float v_mod_max = FOC_Svpwm_MaxVoltage(vbus_now, BOARD_PWM_D_MAX);
            float v_limit = (cmd->v_debug_max < v_mod_max) ? cmd->v_debug_max : v_mod_max;

            /* 5. 双轴 PI + SVPWM + 基于指令电流符号的死区前馈补偿 */
            FocPiDqOut_t pi_out = FOC_Pi_StepDQ(&s_pi_d, &s_pi_q, i_reference, i_measured, BOARD_PWM_TS_S, v_limit);
            if (pi_out.valid)
            {
                FocAlphaBeta_t v_ab = {pi_out.v_effective.d, pi_out.v_effective.q};
                d = FOC_Svpwm(v_ab, vbus_now);

                if (cmd->deadtime_v > 0.0f)
                {
                    const float ia_ref = i_reference.d;
                    const float ib_ref = (-0.5f * i_reference.d) + (0.866025404f * i_reference.q);
                    const float ic_ref = (-0.5f * i_reference.d) - (0.866025404f * i_reference.q);
                    d = FOC_Svpwm_ApplyDeadtimeComp(d,
                                                    ia_ref,
                                                    ib_ref,
                                                    ic_ref,
                                                    cmd->deadtime_v,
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
        else if ((mode == SERVO_MODE_CURR_ROT) || speed_loop_mode(mode))
        {
            /* M4.2/M4.3 有感旋转电流/速度闭环：本拍仅调用一次 FOC_SinCos(theta_e)，同时服务 Park/反 Park/旋转死区补偿 */
            const float theta_e = Servo_Enc_GetElecAngle();
            const FocSinCos_t sc = FOC_SinCos(theta_e);

            /* 1. 旋转坐标系实测电流（供电流环 PI、遥测与 1 kHz 堵转保护统一使用） */
            const FocDQ_t i_measured = FOC_Park(i_ab_now, sc);
            g_servo.id_meas = i_measured.d;
            g_servo.iq_meas = i_measured.q;

            /* 2. 计算基础电流幅值限幅与本拍再生安全围栏（20 kHz 只收窄不放宽，1 kHz 干净结算后才放宽） */
            const float iq_lim = speed_loop_mode(mode)
                                     ? clamp_finite_range(cmd->iq_limit_a,
                                                          0.0f,
                                                          (BOARD_M43_IQ_LIMIT_A < BOARD_I_CMD_MAX_A)
                                                              ? BOARD_M43_IQ_LIMIT_A
                                                              : BOARD_I_CMD_MAX_A,
                                                          BOARD_M43_IQ_LIMIT_A)
                                     : clamp_finite_range(cmd->iq_limit_a, 0.0f, BOARD_I_CMD_MAX_A, BOARD_M42_IQ_LIMIT_A);

            float fresh_lo = -iq_lim;
            float fresh_hi = iq_lim;
            const uint8_t fresh_forbid_mask = compute_regen_fence(s_regen.active, g_servo.regen_dir_state,
                                                                   iq_lim, &fresh_lo, &fresh_hi);
            if (!s_win_fence_valid)
            {
                s_win_iq_min = fresh_lo;
                s_win_iq_max = fresh_hi;
                s_win_fence_valid = true;
                s_win_regen_restricted = s_regen.active;
                s_win_regen_forbid_mask = fresh_forbid_mask;
            }
            else
            {
                s_win_regen_forbid_mask |= fresh_forbid_mask;
                if (s_regen.active)
                {
                    s_win_regen_restricted = true;
                }
                if (fresh_lo > s_win_iq_min)
                {
                    s_win_iq_min = fresh_lo;
                }
                if (fresh_hi < s_win_iq_max)
                {
                    s_win_iq_max = fresh_hi;
                }
                if (s_win_iq_min < -iq_lim)
                {
                    s_win_iq_min = -iq_lim;
                }
                if (s_win_iq_max > iq_lim)
                {
                    s_win_iq_max = iq_lim;
                }
                if (s_win_iq_min > 0.0f)
                {
                    s_win_iq_min = 0.0f;
                }
                if (s_win_iq_max < 0.0f)
                {
                    s_win_iq_max = 0.0f;
                }
            }

            float iq_ref = 0.0f;
            if (speed_loop_mode(mode))
            {
                /* 核对使能代际：Break 或故障作废后绝不消费旧代 held 指令 */
                const bool gen_ok = (s_running_gen == s_enable_gen) && (s_running_fault_gen == s_fault_gen);
                const float iq_raw_in = gen_ok ? s_speed_iq_held : 0.0f;
                scope_iq_req_snap = gen_ok ? s_speed_iq_req_last : 0.0f;
                iq_ref = clamp_finite_range(iq_raw_in, s_win_iq_min, s_win_iq_max, 0.0f);
                /* 只要本窗再生收窄且 1 kHz 试算 req 或本拍 held 越过围栏，均保留 REGEN_CLAMP 标记 */
                regen_clamped_this_tick = regen_fence_clamps(iq_raw_in, iq_lim) ||
                                          regen_fence_clamps(scope_iq_req_snap, iq_lim);
            }
            else
            {
                const float iq_raw_in = clamp_finite_range(cmd->iq_ref_cmd, -iq_lim, iq_lim, 0.0f);
                const float iq_fenced = clamp_finite_range(iq_raw_in, s_win_iq_min, s_win_iq_max, 0.0f);
                const bool restricted = regen_fence_clamps(iq_raw_in, iq_lim);
                scope_iq_req_snap = iq_raw_in;
                if (restricted)
                {
                    /* 再生收窄必须同拍即时夹紧，并置位平滑恢复标志防范解限首拍一步回跳 */
                    iq_ref = iq_fenced;
                    s_curr_rot_iq_eff = iq_ref;
                    s_curr_rot_regen_recovering = true;
                    regen_clamped_this_tick = true;
                }
                else if (s_curr_rot_regen_recovering)
                {
                    /* 解限后仅对增大同号幅值限速（20 A/s = 1 mA/拍）；主动撤扭归零、减幅或反向立即放行不拖尾 */
                    float cur = clamp_finite_range(s_curr_rot_iq_eff, s_win_iq_min, s_win_iq_max, 0.0f);
                    const bool same_sign_growing = ((cur == 0.0f) && (iq_fenced != 0.0f)) ||
                                                   ((cur > 0.0f) && (iq_fenced > cur)) ||
                                                   ((cur < 0.0f) && (iq_fenced < cur));
                    if (!same_sign_growing)
                    {
                        iq_ref = iq_fenced;
                        s_curr_rot_iq_eff = iq_ref;
                        s_curr_rot_regen_recovering = false;
                    }
                    else
                    {
                        const float max_step = BOARD_M43_CURR_ROT_RECOVER_A_S * BOARD_PWM_TS_S;
                        const float diff = iq_fenced - cur;
                        if (fabsf(diff) <= max_step)
                        {
                            cur = iq_fenced;
                            s_curr_rot_regen_recovering = false;
                        }
                        else
                        {
                            cur += (diff > 0.0f) ? max_step : -max_step;
                        }
                        iq_ref = clamp_finite_range(cur, s_win_iq_min, s_win_iq_max, 0.0f);
                        s_curr_rot_iq_eff = iq_ref;
                    }
                    regen_clamped_this_tick = false;
                }
                else
                {
                    iq_ref = iq_fenced;
                    s_curr_rot_iq_eff = iq_ref;
                    regen_clamped_this_tick = false;
                }
            }
            g_servo.iq_ref_applied = iq_ref;
            g_servo.regen_clamped = regen_clamped_this_tick ? 1U : 0U;
            scope_iq_eff_snap = iq_ref;

            if ((mode == (uint8_t)SERVO_MODE_SPEED) && s_speed_step_wait_ccr)
            {
                /* 仅做待确认标记，待真正写完 CCR 且无 Break 抢占后再落 speed_step_ccr_seq */
                speed_ccr_pending_confirm = true;
            }

            const FocDQ_t i_reference = {0.0f, iq_ref};
            id_ref_used = iq_ref;
            s_isr_prot_iq_ref = iq_ref;
            s_isr_prot_iq_meas = i_measured.q;
            s_isr_prot_iq_lim = iq_lim;

            /* 3. 同步快照增益与同拍瞬时母线电压圆上限 */
            s_pi_d.kp = cmd->curr_kp;
            s_pi_q.kp = cmd->curr_kp;
            s_pi_d.ki = cmd->curr_ki;
            s_pi_q.ki = cmd->curr_ki;

            float v_mod_max = FOC_Svpwm_MaxVoltage(vbus_now, BOARD_PWM_D_MAX);
            float v_limit = (cmd->v_debug_max < v_mod_max) ? cmd->v_debug_max : v_mod_max;

            /* 4. 双轴 PI -> 反 Park -> SVPWM -> 旋转态参考电流死区前馈补偿 */
            FocPiDqOut_t pi_out = FOC_Pi_StepDQ(&s_pi_d, &s_pi_q, i_reference, i_measured, BOARD_PWM_TS_S, v_limit);
            if (pi_out.valid)
            {
                const FocAlphaBeta_t v_ab = FOC_InvPark(pi_out.v_effective, sc);
                d = FOC_Svpwm(v_ab, vbus_now);

                if (cmd->deadtime_v > 0.0f)
                {
                    const FocAlphaBeta_t i_ab_ref = FOC_InvPark(i_reference, sc);
                    const float ia_ref = i_ab_ref.alpha;
                    const float ib_ref = (-0.5f * i_ab_ref.alpha) + (0.866025404f * i_ab_ref.beta);
                    const float ic_ref = (-0.5f * i_ab_ref.alpha) - (0.866025404f * i_ab_ref.beta);
                    d = FOC_Svpwm_ApplyDeadtimeComp(d,
                                                    ia_ref,
                                                    ib_ref,
                                                    ic_ref,
                                                    cmd->deadtime_v,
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
            Servo_OpenLoop_SetTarget(&s_openloop, cmd->vf_vq_cmd, cmd->vf_omega_cmd);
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
            if (speed_ccr_pending_confirm)
            {
                s_speed_step_wait_ccr = false;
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

            /* 写完第 3 路 CCR 立即采集耗时，避免把后续代际复核计入。 */
            timing_valid = BSP_Power_ReadTimingFromTrigger(&timing_ticks);
            if (speed_ccr_pending_confirm)
            {
                /* 写 CCR 期间若发生 Break，只保留已消费拍号，不虚报生效。 */
                const uint32_t primask = BSP_Power_EnterFaultCritical();
                if (!Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
                    (s_running_gen == s_enable_gen) && (s_running_fault_gen == s_fault_gen) &&
                    BSP_Power_IsMoeEnabled() && !BSP_Power_IsHwBreakPending())
                {
                    g_servo.speed_step_ccr_seq = s_isr_tick_seq;
                }
                s_speed_step_wait_ccr = false;
                BSP_Power_ExitFaultCritical(primask);
            }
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

    /* 在进入 1 kHz 慢环前先将本拍写 CCR 的参考/限流快照定格进 s_isr_scope_frame，免跨调用压浮点栈 */
    if (Servo_Scope_IsSpeedMode())
    {
        s_isr_scope_frame.id_ref = scope_speed_ramp_snap;
        s_isr_scope_frame.vd_req = scope_iq_req_snap;
        s_isr_scope_frame.vd_eff = scope_iq_eff_snap;
    }
    else
    {
        s_isr_scope_frame.id_ref = id_ref_used;
    }

    /* 1 kHz 测速与保护、位置外环、速度 PI 依次执行，避免栈帧嵌套。 */
    if (s_speed_ticks >= SERVO_SPEED_DIV_TICKS)
    {
        const uint32_t win_ticks = s_speed_ticks;
        s_speed_ticks = 0U;
        bool control_ok = ((Servo_Fault_GetMask() & SERVO_FAULT_HARD_MASK) == 0U) &&
                          run_1khz_enc_prot_slow(win_ticks);
        if (control_ok && (s_accepted_drive_mode == SERVO_MODE_POSITION) &&
            (g_servo.state == SERVO_STATE_RUNNING))
        {
            control_ok = cmd_loaded && run_position_slow((float)win_ticks * BOARD_PWM_TS_S);
        }
        if (control_ok && !Servo_Fault_HasAny())
        {
            bool slow_regen_clamped = false;
            step_consumed_this_tick = run_1khz_speed_ctrl_slow(win_ticks, cmd_loaded, &slow_regen_clamped);
            regen_clamped_this_tick |= slow_regen_clamped;
            if (slow_regen_clamped)
            {
                g_servo.regen_clamped = 1U;
            }
        }
    }

    /* 仅在 ARMED/RECORDING 态组装 32 B 帧并入队，平时零额外开销 */
    ServoScopeState_t scope_st = Servo_Scope_GetState();
    if ((scope_st == SCOPE_ARMED) || (scope_st == SCOPE_RECORDING))
    {
        capture_scope_post_ccr(timing_valid,
                               timing_ticks,
                               regen_clamped_this_tick,
                               step_consumed_this_tick,
                               vbus_now);
    }

    g_servo.adc_irq_cnt++;
    BSP_Power_SetDebugPin(false);
}

void Servo_App_OnBreakIrq(void)
{
    /* 严格单写者边界（优先级 0）：只做硬件封波、锁故障、递增 s_fault_gen 作废代际与置位 s_cmd_reset_req，绝不抢写 PI/held/s_fra */
    BSP_Power_DisableBreakIT();
    BSP_Power_EmergencyDisablePwm();
    g_servo.brk_irq_cnt++;
    s_fault_gen++;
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

    /* 仅计故障后连续、不同的有效慢环样本，不能重复计入停摆前的母线值。 */
    const uint32_t generation = Servo_Fault_GetGeneration();
    if (generation != s_reset_generation)
    {
        s_reset_generation = generation;
        s_reset_vbus_ticks = 0U;
    }
    if (!Servo_Fault_HasAny() || (s_adc_stall_cnt != 0U) ||
        !(v_now >= BOARD_RESET_VBUS_MIN_V && v_now <= BOARD_RESET_VBUS_MAX_V))
    {
        s_reset_vbus_ticks = 0U;
    }
    else if (s_reset_vbus_ticks < BOARD_RESET_VBUS_TICKS)
    {
        s_reset_vbus_ticks++;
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
                     !s_fra_active && !s_fra_abort_req && !s_fra_done_clear_req && !s_fra_exporting &&
                     !s_step_active && !s_speed_step_armed &&
                     (Servo_Scope_GetState() == SCOPE_IDLE))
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
    /* 已开始的导出不得重复发表头；标定及录波占用期间不得抢占串口。 */
    const ServoScopeState_t scope_state = Servo_Scope_GetState();
    if (s_fra_exporting || s_fra_active || s_fra_abort_req || (s_fra.state != FOC_FRA_DONE) ||
        (g_servo.state != SERVO_STATE_IDLE) || Servo_Fault_HasAny() || BSP_Power_IsMoeEnabled() ||
        s_zcal_owns_cmd || Servo_ZeroCal_IsActive() ||
        ((scope_state != SCOPE_IDLE) && (scope_state != SCOPE_FULL)))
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

static bool remote_idle_available(void)
{
    const ServoScopeState_t scope = Servo_Scope_GetState();
    return (g_servo.state == SERVO_STATE_IDLE) && !BSP_Power_IsMoeEnabled() &&
           !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) && !s_zcal_owns_cmd &&
           !s_fra_active && !s_fra_exporting && !s_fra_abort_req && !s_fra_done_clear_req &&
           (scope != SCOPE_EXPORTING) && (scope != SCOPE_ARMED) && (scope != SCOPE_RECORDING) &&
           (g_servo.pwm_enable_cmd == 0U) && (g_servo.zero_cal_cmd == 0U) &&
           (g_servo.fra_cmd == 0U) && (g_servo.scope_cmd == 0U) &&
           (g_servo.step_trigger_cmd == 0U) && (g_servo.speed_step_trigger_cmd == 0U);
}

bool Servo_App_SetMode(ServoDriveMode_t mode)
{
    if (!remote_idle_available() || ((unsigned)mode > SERVO_MODE_POSITION))
    {
        return false;
    }
    if (mode == SERVO_MODE_POSITION)
    {
        if (!Servo_Enc_IsZeroValid() || Servo_Enc_IsContinuityLost())
        {
            return false;
        }
        if (!Servo_Enc_IsReady() && !Servo_Enc_ColdStartSeed())
        {
            Servo_App_LatchFault(SERVO_FAULT_ENC_ERR);
            return false;
        }
        sync_enc_telemetry();
    }
    const uint32_t primask = BSP_Power_EnterFaultCritical();
    const bool ok = (g_servo.state == SERVO_STATE_IDLE) && !Servo_Fault_HasAny() &&
                    ((mode != SERVO_MODE_POSITION) || !Servo_Enc_IsContinuityLost());
    if (ok)
    {
        g_servo.drive_mode = (uint8_t)mode;
    }
    BSP_Power_ExitFaultCritical(primask);
    return ok;
}

void Servo_App_LatchFault(uint32_t fault_bit)
{
    if (fault_bit != SERVO_FAULT_NONE)
    {
        Servo_Fault_Latch(fault_bit);
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
    }
}

void Servo_App_Disable(void)
{
    g_servo.can_session_active = false;
    g_servo.pwm_enable_cmd = 0U;
    /* 安全封波优先于同轮尚未执行的本地标定开波请求。 */
    g_servo.zero_cal_cmd = 0U;
    if (s_zcal_owns_cmd)
    {
        s_zcal_allow_enable = false;
        s_zcal_force_off = true;
        s_zcal_manual_stopped = true;
        Servo_ZeroCal_Abort();
    }
    if (drive_active() || BSP_Power_IsMoeEnabled())
    {
        stop_pwm_safe();
    }
}

/* 显式快停和位置指令超时共用速度环制动，停稳与兜底计时不依赖 CAN 会话。 */
static void update_quick_stop(uint32_t now_ms)
{
    if (g_servo.state == SERVO_STATE_RUNNING)
    {
        /* 作废位置目标，快停从实测速率开始，防止旧位置误差继续加速。 */
        const uint32_t basepri = BSP_Power_EnterCritical();
        g_servo.pwm_enable_cmd = 0U;
        s_speed_ramp_rad_s = Servo_Enc_GetSpeedRadS();
        FOC_SpeedPi_Reset(&s_speed_pi);
        s_speed_iq_held = 0.0f;
        s_speed_iq_req_last = 0.0f;
        s_qstop_enter_ms = now_ms;
        g_servo.speed_ramp_rpm = s_speed_ramp_rad_s * SERVO_RAD_S_TO_RPM;
        g_servo.speed_iq_req = 0.0f;
        g_servo.speed_iq_eff = 0.0f;
        s_still_pending = false;
        const uint32_t primask = BSP_Power_EnterFaultCritical();
        if (!Servo_Fault_HasAny())
        {
            g_servo.has_valid_seq = false;
            g_servo.state = SERVO_STATE_QUICK_STOP;
        }
        BSP_Power_ExitFaultCritical(primask);
        BSP_Power_ExitCritical(basepri);
    }
    if (g_servo.state != SERVO_STATE_QUICK_STOP)
    {
        return;
    }

    const uint32_t basepri = BSP_Power_EnterCritical();
    if (!feedback_fresh_locked() || !(fabsf(Servo_Enc_GetSpeedRadS()) < BOARD_QSTOP_STILL_RPM * SERVO_RPM_TO_RAD_S))
    {
        s_still_pending = false;
    }
    else if (!s_still_pending)
    {
        s_still_since_ms = now_ms;
        s_still_pending = true;
    }
    const bool stopped = s_still_pending && ((now_ms - s_still_since_ms) >= BOARD_QSTOP_STILL_MS);
    if (stopped)
    {
        /* 封波不改变会话时基，静止拔线仍由通信看门狗锁存。 */
        stop_pwm_safe();
    }
    BSP_Power_ExitCritical(basepri);
    if (!stopped && ((now_ms - s_qstop_enter_ms) >= BOARD_QSTOP_TIMEOUT_MS))
    {
        Servo_App_LatchFault(SERVO_FAULT_QUICK_STOP_TIMEOUT);
    }
}

/* 先核对旧时间戳再接收新命令，迟到的帧不能追溯续期。 */
static void check_timeouts(uint32_t now_ms)
{
    if (Servo_Fault_HasAny())
    {
        return;
    }
    if (g_servo.can_session_active && ((now_ms - s_last_bus_rx_ms) >= BOARD_POS_BUS_TIMEOUT_MS))
    {
        Servo_App_LatchFault(SERVO_FAULT_CAN_WDG);
        return;
    }
    if ((g_servo.state == SERVO_STATE_QUICK_STOP) ||
        (g_servo.can_session_active && (g_servo.state == SERVO_STATE_RUNNING) &&
         ((now_ms - s_last_pos_cmd_ms) >= BOARD_POS_CMD_TIMEOUT_MS)))
    {
        update_quick_stop(now_ms);
    }
}

void Servo_App_QuickStop(void)
{
    if ((g_servo.state == SERVO_STATE_FAULT) || Servo_Fault_HasAny())
    {
        return;
    }
    if (s_zcal_owns_cmd || ((g_servo.state == SERVO_STATE_RUNNING) && !speed_loop_mode(s_accepted_drive_mode)))
    {
        Servo_App_Disable();
        if (s_zcal_owns_cmd)
        {
            /* 封波后当拍消费中止请求并归还标定控制权，不等下一毫秒。 */
            zero_cal_step_1ms(NULL);
        }
    }
    else if (g_servo.state == SERVO_STATE_RUNNING)
    {
        update_quick_stop(BSP_Power_GetTickMs());
    }
}

bool Servo_App_EnablePosition(void)
{
    if (g_servo.can_session_active)
    {
        check_timeouts(BSP_Power_GetTickMs());
    }
    return remote_idle_available() && (g_servo.drive_mode == SERVO_MODE_POSITION) &&
           try_enable_pwm_stage(true) && !Servo_Fault_HasAny();
}

void Servo_App_OnBusRx(void)
{
    const uint32_t now_ms = BSP_Power_GetTickMs();
    check_timeouts(now_ms);
    if (g_servo.can_session_active)
    {
        s_last_bus_rx_ms = now_ms;
    }
}

bool Servo_App_SetPositionTarget(uint8_t seq, int64_t target_counts, float max_speed_rad_s)
{
    const uint32_t now_ms = BSP_Power_GetTickMs();
    check_timeouts(now_ms);
    if (!g_servo.can_session_active || (g_servo.state != SERVO_STATE_RUNNING) ||
        (s_accepted_drive_mode != SERVO_MODE_POSITION) || !isfinite(max_speed_rad_s) ||
        (max_speed_rad_s < 0.0f))
    {
        return false;
    }
    const uint8_t cur = s_pos_active_idx;
    if (g_servo.has_valid_seq)
    {
        const uint8_t diff = (uint8_t)(seq - s_pos_targets[cur].seq);
        if ((diff == 0U) || (diff >= 128U))
        {
            return false;
        }
    }
    const uint8_t next = cur ^ 1U;
    s_pos_targets[next] = (ServoPosTarget_t){
        .target_counts = target_counts, .max_speed_rad_s = max_speed_rad_s,
        .enable_gen = s_enable_gen, .fault_gen = s_fault_gen, .seq = seq
    };
    BSP_Power_MemoryBarrier();
    const uint32_t primask = BSP_Power_EnterFaultCritical();
    const bool accepted = !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
                          (g_servo.state == SERVO_STATE_RUNNING) && !BSP_Power_IsHwBreakPending();
    if (accepted)
    {
        s_pos_active_idx = next;
        g_servo.has_valid_seq = true;
        s_last_pos_cmd_ms = now_ms;
        s_last_bus_rx_ms = now_ms;
    }
    BSP_Power_ExitFaultCritical(primask);
    return accepted;
}

bool Servo_App_ResetFault(bool bus_off, bool estop_active)
{
    const uint32_t generation = Servo_Fault_GetGeneration();
    const uint32_t mask = Servo_Fault_GetMask();
    if (bus_off || estop_active || (g_servo.state != SERVO_STATE_FAULT) || !s_calib_done ||
        (mask == SERVO_FAULT_NONE) || ((mask & SERVO_FAULT_HARD_MASK) != 0U) ||
        ((mask & ~SERVO_FAULT_RESETTABLE_MASK) != 0U) ||
        (s_reset_generation != generation) || (s_reset_vbus_ticks < BOARD_RESET_VBUS_TICKS))
    {
        return false;
    }
    /* BASEPRI 保证电流、母线、速度配套，浮点校验期间仍放行 Break。 */
    const uint32_t basepri = BSP_Power_EnterCritical();
    const float vbus_v = (float)g_servo.vbus_raw * BOARD_VBUS_PER_LSB;
    /* 首次按需播种前没有测速窗，超速故障仍须有有效测速证据。 */
    const bool require_speed = Servo_Enc_IsReady() || ((mask & SERVO_FAULT_OVERSPEED) != 0U);
    const bool speed_ok = !require_speed || (feedback_fresh_locked() && !Servo_Enc_IsContinuityLost() &&
                          (fabsf(Servo_Enc_GetSpeedRadS()) < BOARD_RESET_SPEED_RPM * SERVO_RPM_TO_RAD_S));
    bool cleared = false;
    if (speed_ok && (s_adc_stall_cnt == 0U) &&
        (vbus_v >= BOARD_RESET_VBUS_MIN_V) && (vbus_v <= BOARD_RESET_VBUS_MAX_V) &&
        (fabsf(g_servo.i_abc[0]) < BOARD_RESET_CURRENT_A) &&
        (fabsf(g_servo.i_abc[1]) < BOARD_RESET_CURRENT_A) &&
        (fabsf(g_servo.i_abc[2]) < BOARD_RESET_CURRENT_A))
    {
        const uint32_t primask = BSP_Power_EnterFaultCritical();
        if (!can_safety_pending() && Servo_Fault_TryClearLocked(mask, generation))
        {
            g_servo.fault_mask = SERVO_FAULT_NONE;
            g_servo.first_fault = SERVO_FAULT_NONE;
            g_servo.pwm_enable_cmd = 0U;
            g_servo.state = SERVO_STATE_IDLE;
            s_reset_vbus_ticks = 0U;
            cleared = true;
        }
        BSP_Power_ExitFaultCritical(primask);
    }
    BSP_Power_ExitCritical(basepri);
    if (cleared)
    {
        reset_control_state_main_only(true);
    }
    return cleared && !Servo_Fault_HasAny();
}

void Servo_App_Poll(void)
{
    /* 0. 整 IRQ 完全停摆独立硬件 DWT 监控（>=225 us 封波）：同临界区内原子成对取 (last_dwt, dwt_now)，防止解锁瞬间被 ADC 刷新后误算超限 */
    if (drive_active() &&
        ((s_accepted_drive_mode == SERVO_MODE_CURR_ROT) || speed_loop_mode(s_accepted_drive_mode)) &&
        !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U))
    {
        uint32_t basepri = BSP_Power_EnterCritical();
        const bool dwt_ok = s_irq_dwt_valid;
        const uint32_t last_dwt = s_last_irq_dwt;
        const uint32_t now_dwt = BSP_Encoder_GetCycles();
        BSP_Power_ExitCritical(basepri);
        if (dwt_ok && ((uint32_t)(now_dwt - last_dwt) >= BOARD_IRQ_MAX_GAP_CYCLES))
        {
            BSP_Power_EmergencyDisablePwm();
            Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
            s_fault_gen++;
            s_cmd_reset_req = 1U;
            sync_fault_telemetry();
        }
    }

#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    Servo_Can_PollSafety();
#endif
    uint32_t now = BSP_Power_GetTickMs();
    if (g_servo.can_session_active || (g_servo.state == SERVO_STATE_QUICK_STOP))
    {
        /* 包括本地快停与运动超时后的监视期，禁止积压本地激励或使能请求。 */
        g_servo.pwm_enable_cmd = 0U;
        g_servo.zero_cal_cmd = 0U;
        g_servo.fra_cmd = 0U;
        g_servo.scope_cmd = 0U;
        g_servo.step_trigger_cmd = 0U;
        g_servo.speed_step_trigger_cmd = 0U;
        if (drive_active())
        {
            g_servo.drive_mode = s_accepted_drive_mode;
        }
    }
    check_timeouts(now);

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

#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    Servo_Can_Poll(now);
#endif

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
                (void)try_enable_pwm_stage(false);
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
    else if (!g_servo.can_session_active && !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U))
    {
        if ((g_servo.state == SERVO_STATE_RUNNING) && (g_servo.pwm_enable_cmd == 0U))
        {
            stop_pwm_safe();
        }
        else if ((g_servo.state == SERVO_STATE_IDLE) && (g_servo.pwm_enable_cmd != 0U) &&
                 (Servo_Scope_GetState() != SCOPE_EXPORTING) && !s_fra_exporting)
        {
            (void)try_enable_pwm_stage(false);
        }
    }

    /* 2.5 响应母线峰值清零请求（交 20 kHz ISR 单写者消费） */
    if (g_servo.vbus_peak_clear_cmd != 0U)
    {
        g_servo.vbus_peak_clear_cmd = 0U;
        s_vbus_peak_clear_req = true;
    }

    /* 3. 响应激励与录波命令（双向互斥：同一次 Poll 写入多项命令直接全部清零拒收） */
    uint8_t step_cmd = g_servo.step_trigger_cmd;
    uint8_t speed_step_cmd = g_servo.speed_step_trigger_cmd;
    uint8_t scmd = g_servo.scope_cmd;
    uint8_t fcmd = g_servo.fra_cmd;
    const uint8_t multi_cmd_cnt = (uint8_t)((step_cmd != 0U) ? 1U : 0U) +
                                  (uint8_t)((speed_step_cmd != 0U) ? 1U : 0U) +
                                  (uint8_t)((scmd != 0U) ? 1U : 0U) +
                                  (uint8_t)((fcmd != 0U) ? 1U : 0U);
    if (multi_cmd_cnt > 1U)
    {
        g_servo.step_trigger_cmd = 0U;
        g_servo.speed_step_trigger_cmd = 0U;
        g_servo.scope_cmd = 0U;
        g_servo.fra_cmd = 0U;
        step_cmd = 0U;
        speed_step_cmd = 0U;
        scmd = 0U;
        fcmd = 0U;
    }

    if (step_cmd != 0U)
    {
        g_servo.step_trigger_cmd = 0U;
        uint32_t basepri = BSP_Power_EnterCritical();
        if (!Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) && !s_zcal_owns_cmd &&
            !s_step_active && !s_speed_step_armed &&
            !s_fra_active && !s_fra_abort_req && !s_fra_done_clear_req && !s_fra_exporting &&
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

    if (speed_step_cmd != 0U)
    {
        g_servo.speed_step_trigger_cmd = 0U;
        const uint16_t decim = is_valid_speed_decim(g_servo.scope_decim_cmd) ? g_servo.scope_decim_cmd : 20U;
        uint32_t basepri = BSP_Power_EnterCritical();
        if (!Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) && !s_zcal_owns_cmd &&
            !s_speed_step_armed && !s_step_active &&
            !s_fra_active && !s_fra_abort_req && !s_fra_done_clear_req && !s_fra_exporting &&
            (g_servo.state == SERVO_STATE_RUNNING) &&
            (s_accepted_drive_mode == (uint8_t)SERVO_MODE_SPEED) &&
            Servo_Scope_ArmWithDecim(decim, true))
        {
            s_speed_step_target_rpm = clamp_finite_range(g_servo.speed_step_target_rpm,
                                                         -BOARD_M43_SPEED_MAX_RPM,
                                                         BOARD_M43_SPEED_MAX_RPM,
                                                         0.0f);
            s_speed_step_override = false;
            s_speed_step_wait_ccr = false;
            g_servo.speed_step_consume_seq = 0U;
            g_servo.speed_step_ccr_seq = 0U;
            s_speed_step_armed = true;
        }
        BSP_Power_ExitCritical(basepri);
    }

    /* 4. 响应录波命令：1=Arm（跨 Poll 双向互斥，速度模式按 scope_decim_cmd），2=安全态启动分片 CSV 导出 */
    if (scmd != 0U)
    {
        g_servo.scope_cmd = 0U;
        if (scmd == 1U)
        {
            if (!s_zcal_owns_cmd && !s_fra_active && !s_fra_abort_req && !s_fra_done_clear_req &&
                !s_fra_exporting && !s_step_active && !s_speed_step_armed)
            {
                const bool use_speed_scope = ((g_servo.state == SERVO_STATE_RUNNING) &&
                                              (s_accepted_drive_mode == (uint8_t)SERVO_MODE_SPEED)) ||
                                             ((g_servo.state == SERVO_STATE_IDLE) &&
                                              (g_servo.drive_mode == (uint8_t)SERVO_MODE_SPEED));
                if (use_speed_scope)
                {
                    const uint16_t decim = is_valid_speed_decim(g_servo.scope_decim_cmd) ? g_servo.scope_decim_cmd : 20U;
                    (void)Servo_Scope_ArmWithDecim(decim, true);
                }
                else
                {
                    (void)Servo_Scope_Arm();
                }
            }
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

    /* 5. 响应扫频命令：1=仅在锁存生效模式为 CURR_LOCK 且无活跃阶跃/录波会话时预计算并启动扫频，2=安全态导出 FRA CSV */
    if (fcmd != 0U)
    {
        g_servo.fra_cmd = 0U;
        if (fcmd == 1U)
        {
            if (!s_fra_active && !s_fra_abort_req && !s_fra_done_clear_req && !s_fra_exporting &&
                !s_zcal_owns_cmd && !s_step_active && !s_speed_step_armed &&
                (Servo_Scope_GetState() == SCOPE_IDLE) &&
                !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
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
                        !s_step_active && !s_speed_step_armed &&
                        (Servo_Scope_GetState() == SCOPE_IDLE) &&
                        (g_servo.state == SERVO_STATE_RUNNING) &&
                        (s_accepted_drive_mode == (uint8_t)SERVO_MODE_CURR_LOCK))
                    {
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
