#include "servo_app.h"
#include "board_cfg.h"
#include "bsp_encoder.h"
#include "bsp_power.h"
#include "bsp_uart.h"
#include "foc_cal_scan.h"
#include "foc_cogging.h"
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
#include "servo_slow_prof.h"
#if BOARD_SWING_GAP_DIAG
#include "servo_swing_diag.h"
#endif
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
#define SERVO_APP_KEEP_GROUP __attribute__((used)) /* 阻止 LTO 将同拍字段拆成独立基址 */
#define SERVO_APP_ALWAYS_INLINE __attribute__((always_inline)) inline
#define SERVO_APP_CAL_CCM_FUNC __attribute__((noinline, section(".text.Servo_App_OnAdcIrq.cal")))
#else
#define SERVO_APP_SLOW_FUNC
#define SERVO_APP_NOINLINE
#define SERVO_APP_KEEP_GROUP
#define SERVO_APP_ALWAYS_INLINE inline
#define SERVO_APP_CAL_CCM_FUNC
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

static FocRegenLimiter_t s_regen;
static bool s_regen_first_sample_seen = false;
static struct
{
    FocSpeedPi_t pi;
    float ramp_rad_s;
    float iq_held;     /* 快环只读代际有效的围栏输出 */
    float iq_req_last; /* 最近一次 PI 试算值，供录波与遥测区分 */
} s_speed SERVO_APP_KEEP_GROUP;
static float s_curr_rot_iq_eff = 0.0f;    /* CURR_ROT 再生解限平滑斜率状态（正常未限流时直通零延迟） */
static bool s_curr_rot_regen_recovering = false;
/* 同一基址访问慢窗围栏。20 kHz 只收窄，1 kHz 结算后重建。 */
static struct
{
    float iq_min;
    float iq_max;
    float protection_limit; /* 末快拍实际使用的保护限幅，A */
    bool valid;
    bool regen_restricted; /* 窗内任一拍实际受限即锁存 */
    uint8_t forbid_mask; /* 再生禁用半轴，独立于普通幅值限制 */
} s_win SERVO_APP_KEEP_GROUP = {
    .iq_min = -BOARD_M43_IQ_LIMIT_A, .iq_max = BOARD_M43_IQ_LIMIT_A, .protection_limit = BOARD_M42_IQ_LIMIT_A
};
static ServoCmdSnapshot_t s_isr_cmd_snap;   /* 20 kHz ISR 私有单写者快照缓存（移出 ISR 栈省 128 B） */
static ServoScopeFrame_t s_isr_scope_frame; /* 20 kHz ISR 私有单写者录波帧缓存（移出 ISR 栈省 64 B） */
static float s_isr_prot_iq_ref = 0.0f;      /* 20 kHz -> 1 kHz 同 ISR 私有传递（免跨调用压浮点栈） */
static float s_isr_prot_iq_meas = 0.0f;
/* Break/故障只推进 fault。各快照仍逐字段核验，不合并异步读写。 */
static struct
{
    volatile uint32_t enable;
    volatile uint32_t fault;
    uint32_t running;
    uint32_t running_fault;
    uint32_t cal_enable;
    uint32_t cal_fault;
} s_gen;
static volatile bool s_vbus_peak_clear_req = false;
static volatile bool s_accepted_ff_enable;

#if BOARD_CAL_SCAN_ENABLED
/* 主循环准备及冻结，活动期只允许 ADC 慢环提交轨迹。 */
static FocCalScan_t s_cal_scan;
static volatile ServoCalRunState_t s_cal_run_state;
static volatile bool s_cal_collect;
static bool s_cal_wait_boundary;
static uint32_t s_cal_run_id;
static uint32_t s_cal_start_seq;
static uint16_t s_cal_win_flags;
static SERVO_APP_SLOW_FUNC void abort_speed_capture(void);
static bool s_cal_prev_capture; /* 上一慢拍仍在拟合区，退出窗的异常也要保留 */
static ServoCalScopeCfg_t s_cal_capture_cfg; /* 录波期间只读，检测实际参数漂移 */
static struct
{
    FocSwingObserver_t observer; /* 普通 SRAM，活动期仅 ADC 慢环写 */
    int32_t prev_counts;         /* 位移差分的上一慢拍锚点，格 */
    float error_rad;             /* 本窗目标位移减实测位移，仅供扫描积分 */
    float fit_speed;             /* 独立 M 法验收测速，rad/s */
    float planned_speed;         /* 轨迹速度，不含纠偏量，rad/s */
    float iq_trip;               /* 开波锁存的逐拍触限阈值，A */
    float fit_band;              /* 恒速段绝对容差，rad/s */
    bool seeded;
    bool at_end;                 /* 终点停稳段切柔和增益 */
} s_scan_fb;

/* 封波后或 ADC 扫描终止时清除整组位移基准；Break 仅作废代际，不抢写。 */
static SERVO_APP_SLOW_FUNC void reset_scan_feedback(void)
{
    s_scan_fb.observer = (FocSwingObserver_t){0};
    s_scan_fb.seeded = false;
    s_scan_fb.prev_counts = 0;
    s_scan_fb.fit_speed = 0.0f;
    s_scan_fb.error_rad = 0.0f;
    s_scan_fb.at_end = false;
}
#if BOARD_SWING_GAP_DIAG
volatile ServoSwingDiag_t g_swing_diag;
volatile ServoSwingFrame_t g_swing_trace[17];
static uint16_t s_swing_marks; /* 仅 ADC 路径写，和原录波窗同步清零。 */
#endif

/* 快环仅在使能及故障代际均匹配时使用保持电流。 */
static SERVO_APP_ALWAYS_INLINE bool cal_active(void)
{
    return (s_cal_run_state == CAL_RUN_ACTIVE) && (s_gen.cal_enable == s_gen.enable) &&
           (s_gen.cal_fault == s_gen.fault);
}

static SERVO_APP_ALWAYS_INLINE bool cal_is_swing_mode(uint8_t mode_1k)
{
    return (mode_1k == SERVO_MODE_CAL_SCAN) && (s_cal_scan.cfg.kind == FOC_CAL_SCAN_SWING);
}

static SERVO_APP_ALWAYS_INLINE bool cal_is_swing_at_end(void)
{
    return s_scan_fb.at_end;
}

static SERVO_APP_ALWAYS_INLINE float cal_mode_iq_limit(void)
{
    return s_cal_scan.cfg.iq_limit_a;
}

static SERVO_APP_ALWAYS_INLINE bool cal_run_is_idle(void)
{
    return s_cal_run_state == CAL_RUN_IDLE;
}

static SERVO_APP_ALWAYS_INLINE void cal_mark_gap_from_isr(void)
{
    s_cal_win_flags |= SERVO_SCOPE_FLAG_GAP;
}

static SERVO_APP_ALWAYS_INLINE void cal_on_pair_miss_abort(void)
{
    if (s_cal_collect && (s_accepted_drive_mode == SERVO_MODE_SPEED) && (g_servo.pwm_enable_cmd == 0U))
    {
        abort_speed_capture();
    }
}
#else
static SERVO_APP_ALWAYS_INLINE bool cal_active(void) { return false; }
static SERVO_APP_ALWAYS_INLINE bool cal_is_swing_mode(uint8_t mode_1k) { (void)mode_1k; return false; }
static SERVO_APP_ALWAYS_INLINE bool cal_is_swing_at_end(void) { return false; }
static SERVO_APP_ALWAYS_INLINE float cal_mode_iq_limit(void) { return 0.0f; }
static SERVO_APP_ALWAYS_INLINE bool cal_run_is_idle(void) { return true; }
static SERVO_APP_ALWAYS_INLINE void cal_mark_gap_from_isr(void) {}
static SERVO_APP_ALWAYS_INLINE void cal_on_pair_miss_abort(void) {}
#endif

/* M4.3 速度阶跃同步触发状态（与电流阶跃/FRA/零位标定严格互斥） */
static volatile bool s_speed_step_armed = false;
static volatile bool s_speed_step_override = false;
static volatile float s_speed_step_target_rpm = 0.0f;
static bool s_speed_step_wait_ccr = false;

/* 电零位标定接管 Live Watch 指令期间的主循环私有状态（ISR 不触碰） */
static bool s_zcal_owns_cmd = false;       /* 1=标定正在接管 drive_mode / static_* / pwm_enable_cmd */
static bool s_zcal_exit_pending = false;  /* 卸权后保持至本轮 Poll 结束，含 CAN 快停内提前结算 */
static bool s_zcal_allow_enable = false;   /* 仅 ZCAL_ST_START 首次开波许可，消费或手动停机后立即撤销 */
static bool s_zcal_force_off = false;      /* RELEASE/SAMPLE/手动停机锁存：强制封波，不依赖共享 pwm_enable_cmd */
static bool s_zcal_manual_stopped = false; /* 运行段受理手动封波当轮立即锁存，禁止同 tick 重开本代标定 */
static uint8_t s_zcal_pwm_req = 0U;        /* 标定上一次输出的开波请求（0=封波，1=已下发首次开波） */
static uint8_t s_zcal_saved_mode = 0U;     /* 标定前的 drive_mode，结束后恢复 */
static float s_zcal_vd_out = 0.0f;         /* 标定内部发布的 Vd (V)，不受两次 1 ms 间外部 Live Watch 篡改 */
static float s_zcal_theta_out = 0.0f;      /* 标定内部发布的电角度 (rad)，不受两次 1 ms 间外部篡改 */

/* 将浮点值钳位到 [min_v, max_v]，非有限输入回退为 fallback_v */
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
    if (s_win.forbid_mask == 0U)
    {
        return false;
    }
    const float iq_sym = clamp_finite_range(iq_request, -iq_lim, iq_lim, 0.0f);
    return (((s_win.forbid_mask & SERVO_REGEN_FORBID_NEG) != 0U) && (iq_sym < 0.0f)) ||
           (((s_win.forbid_mask & SERVO_REGEN_FORBID_POS) != 0U) && (iq_sym > 0.0f));
}

/* 判断指定驱动模式是否走 1 kHz 速度闭环外环（速度、位置或标定） */
static SERVO_APP_ALWAYS_INLINE bool speed_loop_mode(uint8_t mode)
{
#if BOARD_CAL_SCAN_ENABLED
    return (mode == SERVO_MODE_SPEED) || (mode == SERVO_MODE_POSITION) || (mode == SERVO_MODE_CAL_SCAN);
#else
    return (mode == SERVO_MODE_SPEED) || (mode == SERVO_MODE_POSITION);
#endif
}

/* 判断伺服当前是否处于开波主动控制态（RUNNING 或 QUICK_STOP） */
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

/* 在全中断原子区内将底层故障掩码与首因同步到 g_servo，存在故障时切入 SERVO_STATE_FAULT */
static void sync_fault_telemetry(void)
{
    /* 与优先级 0 TIM1 Break 共享故障镜像，用极短全中断原子区防止旧值覆写 Break 新锁存的故障 */
    uint32_t primask = BSP_Power_EnterFaultCritical();
    uint32_t mask = Servo_Fault_GetMask();
#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    /* 故障抢占主循环时也要在退出监视前补锁丢帧；保留已锁存首因，不递归发布。 */
    if ((mask != SERVO_FAULT_NONE) && ((mask & SERVO_FAULT_CAN_RF0L) == 0U) &&
        (drive_active() || g_servo.can_session_active) && BSP_Can_RxLossPendingLocked())
    {
        Servo_Fault_Latch(SERVO_FAULT_CAN_RF0L);
        mask |= SERVO_FAULT_CAN_RF0L;
    }
#endif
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

/* 从编码器模块读取遥测快照并刷新 g_servo 中的编码器字段与反馈新鲜度标志 */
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

/* 从电零位标定模块读取最新结果并刷新 g_servo 中的标定状态与过程量 */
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

/**
 * @brief  校验限幅后写入后台双缓冲控制快照槽并原子翻牌（仅主循环唯一写者调用）
 * @param  force_zero  true 时强制将全部运动电压/电流/转速参考清零（用于停机、故障或开波前防残留）
 */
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

/* 刷新主栈历史高水位与占用率百分比遥测（1 ms 慢环调用） */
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

/* 将单相 PWM 占空比钳位到 [0.0, BOARD_PWM_D_MAX]，非有限输入按 0 处理 */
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

/**
 * @brief  根据母线高压滞回态与转向可信度计算本拍非对称 q 轴电流安全围栏（20 kHz/1 kHz 共用）
 * @note   高压且方向不可信（dir == 0）时显式双封 [0, 0]，防止误判象限导致能量倒灌。
 * @param  bus_high  母线再生滞回是否处于激活态
 * @param  dir       转向可信度（+1 正转，-1 反转，0 不可信）
 * @param  iq_lim    基础对称电流幅值上限，单位：A
 * @param  out_lo    输出允许的 q 轴电流下限指针，单位：A
 * @param  out_hi    输出允许的 q 轴电流上限指针，单位：A
 * @return 再生禁行方向位掩码（SERVO_REGEN_FORBID_NEG / SERVO_REGEN_FORBID_POS 组合，未受限时为 0）
 */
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

/* 校验速度模式录波降采样因子是否属于允许集合 {20, 40, 80, 200} */
static bool is_valid_speed_decim(uint16_t d)
{
    return (d == 20U) || (d == 40U) || (d == 80U) || (d == 200U);
}

/**
 * @brief  在写完三路 CCR 后组装并提交一拍录波帧（留置 Flash 的后置冷路径）
 * @param  timing_valid             本拍 TRGO2 -> 写 CCR 测时是否有效
 * @param  timing_ticks             本拍测得的 TIM1 170 MHz 拍数，单位：拍
 * @param  regen_clamped_this_tick  本拍是否因再生安全围栏实际削减指令
 * @param  step_consumed_this_tick  本拍速度阶跃是否首次被 1 kHz 慢环消费
 * @param  vbus_now                 本拍瞬时母线电压，单位：V
 */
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
#if BOARD_SWING_GAP_DIAG
    s_swing_marks |= SWING_DIAG_IRQ;
#endif
    cal_mark_gap_from_isr();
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
        if (Servo_Scope_IsSpeedMode() && Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM))
        {
            memset(&s_isr_scope_frame, 0, sizeof(s_isr_scope_frame));
            s_isr_scope_frame.seq = s_isr_tick_seq;
            s_isr_scope_frame.flags = (uint16_t)((Servo_Fault_HasAny() ? SERVO_SCOPE_FLAG_FAULT_ANY : 0U) |
                                                 (BSP_Power_IsMoeEnabled() ? SERVO_SCOPE_FLAG_MOE_ENABLED : 0U));
            Servo_Scope_CaptureSampleFromIsr(&s_isr_scope_frame, false);
        }
    }
}

/**
 * @brief  处理 20 kHz ADC 配对漏采冷路径：撤除方向信任、累计旋转漏采封波锁故障并补记录波 GAP
 * @param  rot_running_pre  进入本拍中断前是否处于无故障有感旋转运行态
 */
static SERVO_APP_SLOW_FUNC void handle_pair_miss_cold(bool rot_running_pre)
{
#if BOARD_SWING_GAP_DIAG
    s_swing_marks |= SWING_DIAG_PAIR;
#endif
    cal_mark_gap_from_isr();
    g_servo.adc_pair_miss_cnt++;
    /* 配对失败会跳过 CCR 后的采集检查，同拍撤使能也必须中止。 */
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
            s_gen.fault++;
            s_cmd_reset_req = 1U;
            s_speed.iq_held = 0.0f;
            s_curr_rot_iq_eff = 0.0f;
            s_curr_rot_regen_recovering = false;
            sync_fault_telemetry();
        }
    }
    /* 漏采故障先锁存，再冻结撤使能采集，避免故障被记为手动停止。 */
    cal_on_pair_miss_abort();
    if (Servo_Scope_IsSpeedMode() && Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM))
    {
        memset(&s_isr_scope_frame, 0, sizeof(s_isr_scope_frame));
        s_isr_scope_frame.seq = s_isr_tick_seq;
        s_isr_scope_frame.flags = (uint16_t)((Servo_Fault_HasAny() ? SERVO_SCOPE_FLAG_FAULT_ANY : 0U) |
                                             (BSP_Power_IsMoeEnabled() ? SERVO_SCOPE_FLAG_MOE_ENABLED : 0U));
        Servo_Scope_CaptureSampleFromIsr(&s_isr_scope_frame, false);
    }
}

/**
 * @brief  1 kHz 慢环前半段：执行软 M/T 测速、超速与堵转保护，并在快停超速时撤回停稳计时
 * @param  win_ticks  本慢环窗累计经过的 20 kHz 快环拍数，单位：拍
 * @param  mode_1k  本次使能锁存的驱动模式
 * @return true 表示无保护触发且处于有感旋转闭环运行态；false 表示非旋转运行或已触发故障封波
 */
static SERVO_APP_ALWAYS_INLINE bool run_1khz_enc_prot_slow(uint32_t win_ticks, uint8_t mode_1k)
{
    const bool running_ok = drive_active() &&
                            !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U);
    const bool rot_on = running_ok &&
                        ((mode_1k == (uint8_t)SERVO_MODE_CURR_ROT) ||
                         speed_loop_mode(mode_1k));
    const float os_rpm = speed_loop_mode(mode_1k)
                             ? BOARD_M43_OVERSPEED_RPM
                             : BOARD_M42_OVERSPEED_RPM;
    const bool regen_zero_forced = s_win.valid &&
                                   (s_win.iq_min == 0.0f) &&
                                   (s_win.iq_max == 0.0f);

#if BOARD_CAL_SCAN_ENABLED
    const bool enc_ok = (rot_on && (mode_1k == SERVO_MODE_CAL_SCAN))
        ? Servo_Enc_StepCal1kHz(win_ticks)
        : Servo_Enc_Step1kHzMt(win_ticks, running_ok, rot_on, os_rpm, s_isr_prot_iq_ref,
                               s_isr_prot_iq_meas, s_win.protection_limit, regen_zero_forced);
#else
    const bool enc_ok = Servo_Enc_Step1kHzMt(win_ticks, running_ok, rot_on, os_rpm, s_isr_prot_iq_ref,
                                             s_isr_prot_iq_meas, s_win.protection_limit, regen_zero_forced);
#endif
    if (!enc_ok)
    {
        s_fra_active = false;
        s_fra_abort_req = true;
        s_gen.fault++;
        s_speed.iq_held = 0.0f;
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

/**
 * @brief  1 kHz 慢环位置外环：读取本代目标快照推进位置轨迹并将 P 环输出写入速度参考
 * @param  dt_s  本慢环窗实际时长，单位：s
 * @return true 表示位置环输出有效；false 表示非法输入/数值异常并已锁存 SERVO_FAULT_INIT_FAIL
 */
static SERVO_APP_SLOW_FUNC bool run_position_slow(float dt_s)
{
    const uint8_t idx = s_pos_active_idx;
    BSP_Power_MemoryBarrier();
    const ServoPosTarget_t *target = &s_pos_targets[idx];
    const bool valid = g_servo.has_valid_seq && (target->enable_gen == s_gen.enable) &&
                       (target->fault_gen == s_gen.fault);
    /* 仅 ADC 慢环使用，静态缓存避免与位置规划器的临时状态叠压主栈。 */
    static FocPosInput_t in;
    in = (FocPosInput_t){
        .measured_counts = Servo_Enc_GetTotalCounts(),
        .target_counts = valid ? target->target_counts : 0,
        .max_speed_rad_s = valid ? target->max_speed_rad_s : 0.0f,
        .dt_s = dt_s,
        .has_target = valid,
        .forbid_negative_accel = (s_win.forbid_mask & SERVO_REGEN_FORBID_NEG) != 0U,
        .forbid_positive_accel = (s_win.forbid_mask & SERVO_REGEN_FORBID_POS) != 0U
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
    s_speed.ramp_rad_s = out.speed_reference_rad_s;
    return true;
}

/* 常规速度、位置、整圈、终点保持与快停共用原有斜坡及非对称 PI。
 * 摆臂运动段不读取测速值来计算快停限幅，也不经过前馈分支。 */
static SERVO_APP_NOINLINE FocSpeedPiOut_t step_standard_speed(float dt_s, uint8_t mode_1k,
                                                             bool stopping, bool swing,
                                                             bool *ff_out, float *iq_ff_out)
{
    if (stopping || (mode_1k == SERVO_MODE_SPEED))
    {
        const float speed_rpm = s_speed_step_override ? s_speed_step_target_rpm : s_isr_cmd_snap.speed_ref_rpm;
        const float target_rad_s = stopping ? 0.0f : SERVO_RPM_TO_RAD_S *
            clamp_finite_range(speed_rpm, -BOARD_M43_SPEED_MAX_RPM, BOARD_M43_SPEED_MAX_RPM, 0.0f);
        const float accel_rpm_s = stopping ? BOARD_QSTOP_DECEL_RPM_S : s_isr_cmd_snap.speed_accel_rpm_s;
        /* 再生限制取整个慢窗的交集，末拍退出滞回也不能提前放行。 */
        const bool ramp_freeze = s_win.regen_restricted &&
                                 (((s_win.iq_min >= 0.0f) && (target_rad_s < s_speed.ramp_rad_s)) ||
                                  ((s_win.iq_max <= 0.0f) && (target_rad_s > s_speed.ramp_rad_s)));
        if (!ramp_freeze)
        {
            (void)FOC_SpeedRamp_Step(&s_speed.ramp_rad_s, target_rad_s, accel_rpm_s * SERVO_RPM_TO_RAD_S, dt_s);
        }
    }
    const float speed_meas_rad_s = Servo_Enc_GetSpeedRadS();
    /* 快停期间仅允许与实测速率相反的转矩，自然滑行快于斜坡时不可反向追速。 */
    const float iq_min = (stopping && (speed_meas_rad_s <= 0.0f)) ? 0.0f : s_win.iq_min;
    const float iq_max = (stopping && (speed_meas_rad_s >= 0.0f)) ? 0.0f : s_win.iq_max;
    const bool hold = swing && cal_is_swing_at_end();
    s_speed.pi.kp = hold ? BOARD_SWING_HOLD_SPEED_KP : (swing ? BOARD_SWING_SPEED_KP : s_isr_cmd_snap.speed_kp);
    s_speed.pi.ki = hold ? BOARD_SWING_HOLD_SPEED_KI : (swing ? BOARD_SWING_SPEED_KI : s_isr_cmd_snap.speed_ki);
    const bool ff = (mode_1k != SERVO_MODE_CAL_SCAN) && !stopping && s_accepted_ff_enable &&
                    Servo_Enc_IsZeroValid() &&
                    FOC_Cogging_CanEnable(&g_foc_cogging_table, Servo_Enc_GetZeroOffsetCounts());
    float iq_ff = 0.0f;
    if (ff)
    {
        iq_ff = FOC_Cogging_Step(&g_foc_cogging_table, Servo_Enc_GetZeroOffsetCounts(),
                                 Servo_Enc_GetMechCounts(), s_speed.ramp_rad_s);
    }
    *ff_out = ff;
    *iq_ff_out = ((iq_min == 0.0f) && (iq_max == 0.0f)) ? 0.0f : iq_ff;
    return FOC_SpeedPi_StepAsymWithFf(&s_speed.pi, s_speed.ramp_rad_s, speed_meas_rad_s,
                                      dt_s, iq_min, iq_max, iq_ff, stopping);
}

/**
 * @brief  1 kHz 慢环后半段：执行速度斜坡、非对称速度 PI 原子发布，并重置下一慢窗再生安全围栏
 * @param  dt_s               实际慢窗时长，s
 * @param  mode_1k            使能时锁存的驱动模式
 * @param  cmd_loaded         本拍是否已成功加载主循环控制快照
 * @param  out_regen_clamped  输出本拍速度 PI 试算值是否被旧窗再生围栏实际削减的标志指针
 * @return true 表示本拍速度阶跃首次被消费并成功发布；false 表示未发生阶跃消费
 */
static SERVO_APP_SLOW_FUNC bool run_1khz_speed_ctrl_slow(float dt_s, uint8_t mode_1k,
                                                          bool cmd_loaded,
                                                          bool *out_regen_clamped)
{
    *out_regen_clamped = false;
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
            if ((Servo_Scope_GetOwner() == SCOPE_OWNER_WAVEFORM) &&
                (sc_now == SCOPE_RECORDING) && (sc_cnt > BOARD_STEP_PRE_FRAMES))
            {
                s_speed_step_override = true;
                s_speed_step_armed = false;
                step_triggered_now = true;
            }
        }

        const bool stopping = g_servo.state == SERVO_STATE_QUICK_STOP;
        const bool swing = cal_is_swing_mode(mode_1k);
        bool ff = false;
        float iq_ff = 0.0f;
        FocSpeedPiOut_t sp_out;
#if BOARD_CAL_SCAN_ENABLED
        if (swing && !cal_is_swing_at_end() && !stopping)
        {
            /* 按规划速度降增益，位置纠偏与 Watch 均不参与调度。 */
            s_speed.pi.kp = BOARD_SWING_SPEED_KP * FOC_SwingGainScale(s_scan_fb.planned_speed);
            s_speed.pi.ki = BOARD_SWING_SPEED_KI;
            sp_out = FOC_SpeedPi_StepDisplacement(&s_speed.pi, s_speed.ramp_rad_s, s_scan_fb.observer.speed,
                                                  s_scan_fb.error_rad, s_win.iq_min, s_win.iq_max);
        }
        else
#endif
        {
            sp_out = step_standard_speed(dt_s, mode_1k, stopping, swing, &ff, &iq_ff);
        }

        uint32_t primask = BSP_Power_EnterFaultCritical();
        const bool published = !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) &&
                               ((mode_1k != SERVO_MODE_CAL_SCAN) || cal_active()) &&
                               (s_gen.running == s_gen.enable) && (s_gen.running_fault == s_gen.fault) &&
                               sp_out.valid;
        if (!sp_out.valid)
        {
            cal_mark_gap_from_isr();
#if BOARD_SWING_GAP_DIAG
            s_swing_marks |= SWING_DIAG_SPEED_PI;
#endif
        }
        /* 正常与拒绝共用一次原子发布；失败撤销保持量，保留原前馈遥测语义。 */
        const float request = published ? sp_out.iq_requested : 0.0f;
        const float effective = published ? sp_out.iq_effective : 0.0f;
        s_speed.iq_held = effective;
        s_speed.iq_req_last = request;
        g_servo.speed_iq_req = request;
        g_servo.speed_iq_eff = effective;
        g_servo.speed_pi_sat = (published && sp_out.saturated) ? 1U : 0U;
        if (published)
        {
            g_servo.ff_active = ff ? 1U : 0U;
            g_servo.iq_ff = iq_ff;
            g_servo.speed_ramp_rpm = s_speed.ramp_rad_s * SERVO_RAD_S_TO_RPM;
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
            /* 未发布的阶跃不能消耗触发。 */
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
            *out_regen_clamped = regen_fence_clamps(sp_out.iq_requested, s_win.protection_limit);
        }
    }

    float next_lo = -s_win.protection_limit;
    float next_hi = s_win.protection_limit;
    s_win.forbid_mask = compute_regen_fence(s_regen.active, fresh_dir, s_win.protection_limit,
                                                 &next_lo, &next_hi);
    s_win.iq_min = next_lo;
    s_win.iq_max = next_hi;
    s_win.valid = true;
    s_win.regen_restricted = s_regen.active;

    return step_consumed;
}

#if BOARD_CAL_SCAN_ENABLED
/* 仅在 CCR 提交后汇总故障；漏采由对应早退路径补置 GAP。 */
static SERVO_APP_CAL_CCM_FUNC void collect_fast_flags(bool timing_valid, bool clamped)
{
    /* ADC 单写者逐拍归并，保留首次触限通知和窗外异常传播。 */
    const bool swing = s_cal_capture_cfg.map_kind == CAL_BIN_MAP_SWING_BIDIR;
    uint16_t flags = s_cal_win_flags;
    if (swing &&
        (fabsf(g_servo.iq_meas) >= s_scan_fb.iq_trip))
    {
        flags |= SERVO_SCOPE_FLAG_GAP | SERVO_SCOPE_FLAG_IQ_LIMIT;
#if BOARD_SWING_GAP_DIAG
        s_swing_marks |= SWING_DIAG_IQ_LIMIT;
#endif
        /* 逐拍锁存触限，不能依靠相邻两个慢拍推断窗口内是否曾进入拟合区。 */
        Servo_Scope_FlagCalWindowFromIsr(SERVO_SCOPE_FLAG_IQ_LIMIT);
    }
    if (!timing_valid || (s_isr_cmd_snap.deadtime_v != s_cal_capture_cfg.deadtime_v) ||
        (s_win.protection_limit != s_cal_capture_cfg.iq_limit_a) ||
        ((s_accepted_drive_mode == SERVO_MODE_SPEED) &&
         (s_isr_cmd_snap.speed_ref_rpm * SERVO_RPM_TO_RAD_S != s_cal_capture_cfg.speed_rad_s)))
    {
        flags |= SERVO_SCOPE_FLAG_GAP;
#if BOARD_SWING_GAP_DIAG
        if (!timing_valid) s_swing_marks |= SWING_DIAG_TIMING;
        if (s_isr_cmd_snap.deadtime_v != s_cal_capture_cfg.deadtime_v) s_swing_marks |= SWING_DIAG_DEADTIME;
        if (s_win.protection_limit != s_cal_capture_cfg.iq_limit_a) s_swing_marks |= SWING_DIAG_IQ_CFG;
#endif
    }
    if (Servo_Fault_HasAny()) flags |= SERVO_SCOPE_FLAG_FAULT_ANY;
    if (g_servo.pi_sat) flags |= SERVO_SCOPE_FLAG_PI_SAT | SERVO_SCOPE_FLAG_VOLT_SAT;
    if (g_servo.speed_pi_sat) flags |= SERVO_SCOPE_FLAG_PI_SAT;
    if (clamped || s_regen.active) flags |= SERVO_SCOPE_FLAG_REGEN_CLAMP;
    if (!BSP_Power_IsMoeEnabled() || BSP_Power_IsHwBreakPending()) flags |= SERVO_SCOPE_FLAG_MOE_DROP;
    if ((g_servo.duty[0] >= BOARD_PWM_D_MAX) || (g_servo.duty[1] >= BOARD_PWM_D_MAX) ||
        (g_servo.duty[2] >= BOARD_PWM_D_MAX))
    {
        flags |= SERVO_SCOPE_FLAG_DUTY_SAT;
    }
    s_cal_win_flags = flags;
    /* 摆臂按快环逐拍保守判废，避免慢拍位置抽样漏掉短暂进入拟合区的异常。 */
    if (swing && (flags != 0U))
    {
        Servo_Scope_FlagCalWindowFromIsr(flags);
    }
}

/* 标定终止后立即撤销保持量；终态与导出权限留给封波后的主循环。 */
static SERVO_APP_SLOW_FUNC void stop_scan_from_isr(FocCalGuardReason_t reason)
{
    reset_scan_feedback();
    s_speed.iq_held = 0.0f;
    s_speed.iq_req_last = 0.0f;
    g_servo.speed_iq_eff = 0.0f;
    g_servo.speed_iq_req = 0.0f;
    if (reason != FOC_CAL_GUARD_NONE)
    {
        if (g_servo.cal_guard_reason == FOC_CAL_GUARD_NONE)
        {
            g_servo.cal_guard_reason = reason;
        }
        Servo_Fault_Latch(SERVO_FAULT_CAL_GUARD);
        s_gen.fault++;
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
        return;
    }
    BSP_Power_MemoryBarrier();
    const uint32_t key = BSP_Power_EnterFaultCritical();
    if (cal_active() && !Servo_Fault_HasAny() && !BSP_Power_IsHwBreakPending() && BSP_Power_IsMoeEnabled())
    {
        s_cal_run_state = CAL_RUN_FINISH_PENDING;
        g_servo.cal_state = CAL_RUN_FINISH_PENDING;
    }
    BSP_Power_ExitFaultCritical(key);
}

/**
 * @brief 结算一个慢环窗，在速度 PI 前更新扫描参考与采集许可。
 * @param capture 返回本窗是否在稳速采集段。
 * @param dt_s    本慢环窗真实时长，单位：s。
 * @return 允许继续执行本拍速度 PI 时为真。
 */
static SERVO_APP_SLOW_FUNC bool step_scan_from_isr(bool *capture, float dt_s)
{
    if (!cal_active())
    {
        return false;
    }
    const FocCalScanInput_t in = {
        .total_counts = Servo_Enc_GetTotalCounts(), .elapsed_ticks = s_isr_tick_seq - s_cal_start_seq,
        .speed_meas_rad_s = Servo_Enc_GetSpeedRadS(), .iq_meas_a = g_servo.iq_meas,
        .regen_active = s_win.regen_restricted || s_regen.active,
        .regen_zero_forced = (s_win.iq_min == 0.0f) && (s_win.iq_max == 0.0f)
    };
    g_servo.cal_elapsed_ticks = in.elapsed_ticks;
    if ((s_cal_win_flags & SERVO_SCOPE_FLAG_GAP) != 0U)
    {
        s_cal_scan.stopped_since = 0U;
    }
    const FocCalScanOut_t out = FOC_CalScan_Step(&s_cal_scan, &in);
    if (out.finished || (out.reason != FOC_CAL_GUARD_NONE))
    {
        stop_scan_from_isr(out.reason);
        return false;
    }
    /* 末段仍追踪终点，实测停稳由扫描核判定。限速 100 rpm，留出超速保护余量。 */
    s_scan_fb.at_end = out.at_end;
    const float err_rad = out.error_counts * (6.28318530718f / (float)BOARD_ENC_CPR);
    const float limit = 100.0f * SERVO_RPM_TO_RAD_S;
    const bool swing = s_cal_scan.cfg.kind == FOC_CAL_SCAN_SWING;
    const float pos_kp = swing ? (out.at_end ? BOARD_SWING_HOLD_POS_KP : BOARD_SWING_POS_KP)
                               : BOARD_POS_KP;
    s_speed.ramp_rad_s = clamp_finite_range(out.speed_rad_s + pos_kp * err_rad, -limit, limit, 0.0f);
    if (swing && !out.at_end)
    {
        /* 扫描核已限制相对位置绝对值 <= INT32_MAX/2，跨窗有符号差也不会溢出。
         * 首拍仅建锚。反向不清积分，缺拍按实际窗长结算，GAP 仍独立判废。 */
        const int32_t measured = s_cal_scan.measured_counts;
        if (s_scan_fb.seeded)
        {
            const float delta = (float)(measured - s_scan_fb.prev_counts);
            const float delta_rad = delta * (6.28318530718f / (float)BOARD_ENC_CPR);
            s_scan_fb.error_rad = s_speed.ramp_rad_s * dt_s - delta_rad;
            /* 独立 M 法验收保持原运算顺序，正常 20 拍窗的比例因子为编译期常量。 */
            const bool regular = dt_s == SERVO_SPEED_DIV_TICKS * BOARD_PWM_TS_S;
            float scale = 6.28318530718f / (BOARD_ENC_CPR * (SERVO_SPEED_DIV_TICKS * BOARD_PWM_TS_S));
            if (!regular)
            {
                /* 仅缺拍时物化分母，防止 AC6 先执行除法再用常量覆盖。 */
                const volatile float window_s = dt_s;
                scale = 6.28318530718f / (BOARD_ENC_CPR * window_s);
            }
            const float displacement_speed = delta * scale;
            s_scan_fb.fit_speed += 0.025f * (displacement_speed - s_scan_fb.fit_speed);
            if (!FOC_SwingObserver_Step(&s_scan_fb.observer, displacement_speed, regular) ||
                !isfinite(s_scan_fb.fit_speed) || !isfinite(s_scan_fb.error_rad))
            {
                stop_scan_from_isr(FOC_CAL_GUARD_INVALID_INPUT);
                return false;
            }
        }
        else
        {
            s_scan_fb.observer = (FocSwingObserver_t){0};
            s_scan_fb.seeded = true;
            s_scan_fb.error_rad = 0.0f;
        }
        s_scan_fb.prev_counts = measured;
    }
    else if (swing && s_scan_fb.seeded)
    {
        /* 首个 HOLD 窗改回 M/T PI，保留负载积分。 */
        s_scan_fb.observer = (FocSwingObserver_t){0};
        s_scan_fb.seeded = false;
        s_scan_fb.error_rad = 0.0f;
    }
    s_scan_fb.planned_speed = out.speed_rad_s;
    *capture = out.capture;
    return true;
}

/* 末拍在故障临界区复核启动采集时的代际及运行条件。 */
static SERVO_APP_SLOW_FUNC bool speed_capture_valid(void)
{
    return s_cal_collect && (g_servo.state == SERVO_STATE_RUNNING) &&
           (s_accepted_drive_mode == SERVO_MODE_SPEED) && (g_servo.pwm_enable_cmd != 0U) &&
           (s_gen.cal_enable == s_gen.enable) && (s_gen.cal_fault == s_gen.fault) &&
           !Servo_Fault_HasAny() && !BSP_Power_IsHwBreakPending() && BSP_Power_IsMoeEnabled();
}

/* 失去运行许可的定长采集不得跳窗后续接；故障优先于手动中止。 */
static SERVO_APP_SLOW_FUNC void abort_speed_capture(void)
{
    const uint32_t key = BSP_Power_EnterFaultCritical();
    const uint32_t mask = Servo_Fault_GetMask();
    const ServoCalFinish_t reason = ((mask != 0U) || BSP_Power_IsHwBreakPending()) ?
                                    CAL_FINISH_FAULT : CAL_FINISH_STOPPED;
    s_cal_collect = false;
    if (Servo_Scope_FreezeCalBinsLocked(reason, mask)) g_servo.cal_finish_reason = reason;
    BSP_Power_ExitFaultCritical(key);
}

/* 使用控制拍实测位置与电流；摆臂只在已通过扫描护栏的拟合区取相对格数。 */
static SERVO_APP_SLOW_FUNC void capture_cal_slow(float vbus)
{
    uint16_t flags = s_cal_win_flags;
    const bool swing = s_cal_capture_cfg.map_kind == CAL_BIN_MAP_SWING_BIDIR;
    const float speed = swing ? s_scan_fb.fit_speed : Servo_Enc_GetSpeedRadS();
    if (g_servo.speed_pi_sat) flags |= SERVO_SCOPE_FLAG_PI_SAT;
    if (g_servo.regen_clamped) flags |= SERVO_SCOPE_FLAG_REGEN_CLAMP;
    if ((g_servo.ff_active != 0U) != s_cal_capture_cfg.ff_enabled)
    {
        flags |= SERVO_SCOPE_FLAG_GAP;
#if BOARD_SWING_GAP_DIAG
        s_swing_marks |= SWING_DIAG_FF;
#endif
    }
    /* 采集方向和验收窗按规划速度，不能随纠偏量漂移。 */
    const float planned = s_scan_fb.planned_speed;
#if BOARD_SWING_GAP_DIAG
    if (swing)
    {
        s_swing_marks |= SWING_DIAG_FIT;
        if (flags & SERVO_SCOPE_FLAG_GAP) s_swing_marks |= SWING_DIAG_PRE;
    }
#endif
    if (swing && (fabsf(speed - planned) > s_scan_fb.fit_band))
    {
        flags |= SERVO_SCOPE_FLAG_GAP;
#if BOARD_SWING_GAP_DIAG
        s_swing_marks |= SWING_DIAG_SPEED;
#endif
    }
    s_cal_win_flags = flags;
    /* 定长采集在构造样本前复核运行许可，不让整组浮点样本跨越冷调用。 */
    if ((s_accepted_drive_mode == SERVO_MODE_SPEED) && !speed_capture_valid())
    {
        abort_speed_capture();
        return;
    }
    const ServoCalSample_t sample = {
        .position_counts = swing ? s_cal_scan.measured_counts
                                 : (int32_t)Servo_Enc_GetMechCounts(),
        .iq_a = g_servo.iq_meas, .vq_v = g_servo.vq_eff, .id_a = g_servo.id_meas,
        .speed_rad_s = speed, .vbus_v = vbus, .flags = flags,
        .pi_feedback_a = s_speed.iq_req_last - g_servo.iq_ff,
        .dir_sign = ((swing ? planned : s_speed.ramp_rad_s) < 0.0f) ? -1 : 1
    };
    /* 本拍完成全部有效性检查与分箱，不跨慢窗暂存。 */
    Servo_Scope_AccumCalBinFromIsr(&sample);
    if ((s_cal_run_state == CAL_RUN_IDLE) && (Servo_Scope_GetState() == SCOPE_FULL))
    {
        s_cal_collect = false;
        g_servo.cal_finish_reason = (ServoCalFinish_t)Servo_Scope_CalFinishReason();
    }
}

/* 20 kHz 快环写 CCR 后的标定异常归并入口（关闭宏时编译为空操作）。 */
static SERVO_APP_ALWAYS_INLINE void cal_on_fast_tick(bool timing_valid, bool clamped)
{
    if (s_cal_collect && (s_cal_run_state != CAL_RUN_FINISH_PENDING))
    {
        collect_fast_flags(timing_valid, clamped);
        if ((s_accepted_drive_mode == SERVO_MODE_SPEED) && (g_servo.pwm_enable_cmd == 0U) &&
            (s_speed_ticks < SERVO_SPEED_DIV_TICKS))
        {
            abort_speed_capture();
        }
    }
}
#else
static SERVO_APP_ALWAYS_INLINE bool step_scan_from_isr(bool *capture, float dt_s)
{
    (void)capture;
    (void)dt_s;
    return false;
}

static SERVO_APP_ALWAYS_INLINE void capture_cal_slow(float vbus) { (void)vbus; }
static SERVO_APP_ALWAYS_INLINE void cal_on_fast_tick(bool timing_valid, bool clamped)
{
    (void)timing_valid;
    (void)clamped;
}
#endif

#if BOARD_SWING_GAP_DIAG
/* 主循环准备阶段按字节清零，保留 volatile 语义，避免展开整组快照赋值。 */
static SERVO_APP_SLOW_FUNC void swing_diag_clear(volatile void *object, size_t size)
{
    volatile unsigned char *bytes = object;
    while (size-- != 0U) *bytes++ = 0U;
}

/* 在原有分箱结算之后旁路观察，不回写控制量和采样标志。ticks 为真实快拍数。 */
static SERVO_APP_SLOW_FUNC void swing_diag_window(uint32_t ticks)
{
    volatile ServoSwingDiag_t *const d = &g_swing_diag;
    const uint16_t marks = s_swing_marks;
    if (marks & SWING_DIAG_IRQ) d->gap_short_irq++;
    if (marks & SWING_DIAG_PAIR) d->gap_adc_pair++;
    if (marks & SWING_DIAG_TIMING) d->gap_timing++;
    if (marks & SWING_DIAG_DEADTIME) d->gap_deadtime++;
    if (marks & SWING_DIAG_IQ_CFG) d->gap_iq_cfg++;
    if (marks & SWING_DIAG_CURRENT_PI) d->gap_current_pi++;
    if (marks & SWING_DIAG_SPEED_PI) d->gap_speed_pi++;
    if (marks & SWING_DIAG_FF) d->gap_ff++;
    if (marks & SWING_DIAG_IQ_LIMIT) d->gap_iq_limit++;
    if (!(marks & SWING_DIAG_FIT))
    {
        if (s_cal_win_flags & SERVO_SCOPE_FLAG_GAP) d->gap_outside_fit++;
        return;
    }

    const float speed = s_scan_fb.planned_speed < 0.0f ? -s_scan_fb.fit_speed : s_scan_fb.fit_speed;
    if (!d->fit_samples || speed < d->fit_speed_min) d->fit_speed_min = speed;
    if (!d->fit_samples || speed > d->fit_speed_max) d->fit_speed_max = speed;
    d->fit_samples++;
    if (marks & SWING_DIAG_PRE) d->fit_bad_pre++;
    if (marks & SWING_DIAG_SPEED)
    {
        if (speed < fabsf(s_scan_fb.planned_speed)) d->fit_speed_low++;
        else d->fit_speed_high++;
        if (marks & SWING_DIAG_PRE) d->fit_bad_both++;
    }

    /* 首次在拟合半幅的内侧 50% 越窗时锁存；前环按 elapsed_ticks 排序。 */
    const uint32_t saved = d->trace_count;
    if (saved >= 9U) return;
    const int32_t x = s_scan_fb.prev_counts;
    const int32_t mid = s_cal_scan.fit_limit_counts / 2;
    const bool trigger = (marks & SWING_DIAG_SPEED) && (x >= -mid) && (x <= mid);
    const uint32_t index = (saved || trigger) ? 8U + saved : (d->pre_next & 7U);
    volatile ServoSwingFrame_t *const frame = &g_swing_trace[index];
    frame->elapsed_ticks = g_servo.cal_elapsed_ticks;
    frame->position = x;
    frame->ticks = (uint16_t)ticks;
    frame->causes = marks;
    frame->planned = s_scan_fb.planned_speed;
    frame->reference = s_speed.ramp_rad_s;
    frame->mt_speed = Servo_Enc_GetSpeedRadS();
    frame->fit_speed = s_scan_fb.fit_speed;
    frame->iq_meas = g_servo.iq_meas;
    frame->iq_eff = g_servo.speed_iq_eff;
    if (saved || trigger) d->trace_count = saved + 1U;
    else d->pre_next = (index + 1U) & 7U;
}
#endif

#if BOARD_SLOW_PROF
volatile ServoSlowProf_t g_slow_prof[4];
static uint32_t s_slow_prof_start; /* ADC 独占，仅结算拍跨函数传递 T0 */
_Static_assert(sizeof(g_slow_prof) == 64U, "Unexpected slow profile size");

/* 保留独立函数供目标机反汇编检查。整组赋零曾在偏移 2 处生成未对齐的 STRD。 */
static SERVO_APP_NOINLINE void clear_slow_prof(void)
{
    for (unsigned i = 0; i < 4U; ++i)
    {
        volatile ServoSlowProf_t *const slot = &g_slow_prof[i];
        for (unsigned j = 0; j < 5U; ++j) slot->stage[j] = 0U;
        slot->total = 0U;
        slot->hits = 0U;
    }
}
#endif

/* 仅把波形采样需要的两项结果带回快环，避免测时和录波参数跨越慢环调用链。 */
typedef struct
{
    bool consumed;
    bool clamped;
} SlowResult_t;

/**
 * @brief 仅在分频到期时执行编码器保护、慢环和同窗分箱。
 * @param cmd_loaded 快环指令快照有效。
 * @param vbus 本拍母线电压 (V)。
 * @return 本拍阶跃消费和慢环再生压紧标记。
 */
static SERVO_APP_SLOW_FUNC SlowResult_t post_ccr_slow(bool cmd_loaded, float vbus)
{
#if BOARD_SLOW_PROF
    uint32_t stamp[6];
    stamp[0] = s_slow_prof_start;
#endif
    SlowResult_t result = {false, false};
    const uint32_t ticks = s_speed_ticks;
#if BOARD_SWING_GAP_DIAG
    /* 只结算进入慢环时仍在采集的窗，保留最后一拍，排除等待主循环封波的后续拍。 */
    const bool diag_swing = (s_cal_run_state == CAL_RUN_ACTIVE) &&
                            (s_cal_capture_cfg.map_kind == CAL_BIN_MAP_SWING_BIDIR);
#endif
    /* 模式仅在主循环开波时锁存，Break 不改模式，故障与代际在发布点另行复核。 */
    const uint8_t mode_1k = s_accepted_drive_mode;
    const float dt_s = (float)ticks * BOARD_PWM_TS_S;
    s_speed_ticks = 0U;
#if BOARD_CAL_SCAN_ENABLED
    const bool fixed = s_cal_collect && (mode_1k == SERVO_MODE_SPEED); /* 结算拍先跑编码器保护 */
    bool capture = fixed && !s_cal_wait_boundary;
    s_cal_wait_boundary = false;
#else
    bool capture = false;
#endif
#if BOARD_SLOW_PROF
    const bool edge_seen = Servo_Enc_ProfEdgeSeen(); /* 编码器结算会清窗 */
    stamp[1] = BSP_Encoder_GetCycles(); /* S1：测速与保护 */
#endif
    bool ok = ((Servo_Fault_GetMask() & SERVO_FAULT_HARD_MASK) == 0U) && run_1khz_enc_prot_slow(ticks, mode_1k);
#if BOARD_SLOW_PROF
    stamp[2] = BSP_Encoder_GetCycles(); /* S2：轨迹、护栏与观测器 */
#endif
    if (ok && (mode_1k == SERVO_MODE_POSITION) && (g_servo.state == SERVO_STATE_RUNNING))
    {
        ok = cmd_loaded && run_position_slow(dt_s);
    }
    if (ok && (mode_1k == SERVO_MODE_CAL_SCAN))
    {
        ok = cmd_loaded && step_scan_from_isr(&capture, dt_s);
    }
#if BOARD_CAL_SCAN_ENABLED
    if (fixed && (!ok || !cmd_loaded || !speed_capture_valid()))
    {
        abort_speed_capture();
        capture = false;
    }
#endif
#if BOARD_SLOW_PROF
    stamp[3] = BSP_Encoder_GetCycles(); /* S3：速度控制与发布 */
#endif
    if (ok && !Servo_Fault_HasAny())
    {
        result.consumed = run_1khz_speed_ctrl_slow(dt_s, mode_1k, cmd_loaded, &result.clamped);
        if (result.clamped) g_servo.regen_clamped = 1U;
#if BOARD_SLOW_PROF
        const uint32_t valid_before = Servo_Scope_ProfValidSamples();
        stamp[4] = BSP_Encoder_GetCycles(); /* S4：采集检查至分箱返回 */
#endif
        if (capture && !Servo_Fault_HasAny()) capture_cal_slow(vbus);
#if BOARD_SLOW_PROF
        stamp[5] = BSP_Encoder_GetCycles();
        /* 只记实际提交的摆臂样本；分组、快照维护不计入五段。 */
        if (capture && (mode_1k == SERVO_MODE_CAL_SCAN) &&
            (s_cal_capture_cfg.map_kind == CAL_BIN_MAP_SWING_BIDIR) &&
            (Servo_Scope_ProfValidSamples() != valid_before))
        {
            const unsigned group = ((s_scan_fb.planned_speed < 0.0f) ? 2U : 0U) + (unsigned)edge_seen;
            Servo_SlowProf_Record(&g_slow_prof[group], stamp);
        }
#endif
    }
#if BOARD_CAL_SCAN_ENABLED
    if (mode_1k == SERVO_MODE_CAL_SCAN)
    {
        if (s_cal_prev_capture && !capture && (s_cal_win_flags != 0U))
        {
            Servo_Scope_FlagCalWindowFromIsr(s_cal_win_flags);
        }
        s_cal_prev_capture = capture;
#if BOARD_SWING_GAP_DIAG
        if (diag_swing)
        {
            swing_diag_window(ticks);
        }
#endif
    }
#if BOARD_SWING_GAP_DIAG
    s_swing_marks = 0U;
#endif
    s_cal_win_flags = 0U;
#endif
    return result;
}

/**
 * @brief  计算静态固定电压矢量（Vd @ theta_rad, Vq = 0）对应的三相 SVPWM 占空比
 * @param  vd_cmd     期望 d 轴静态电压幅值，单位：V（限幅至 [0, BOARD_STATIC_MAX_V]）
 * @param  theta_rad  固定矢量电角度，单位：rad（非有限按 0 处理）
 * @param  vbus_v     母线电压，单位：V
 * @return 三相归一化占空比（范围 [0, 1]）
 */
static FocDuty_t compute_static_vector_duty(float vd_cmd, float theta_rad, float vbus_v)
{
    float vd = clamp_finite_range(vd_cmd, 0.0f, BOARD_STATIC_MAX_V, 0.0f);
    float theta = isfinite(theta_rad) ? theta_rad : 0.0f;
    FocDQ_t v_dq = {vd, 0.0f};
    FocSinCos_t sc = FOC_SinCos(theta);
    FocAlphaBeta_t v_ab = FOC_InvPark(v_dq, sc);
    return FOC_Svpwm(v_ab, vbus_v);
}

static SERVO_APP_NOINLINE void discard_local_requests(void);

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
    /* 仅复位控制器内部状态。外部请求必须参与整组仲裁，不能单独擦除阶跃。 */
    s_accepted_ff_enable = false;
    g_servo.ff_active = 0U;
    g_servo.iq_ff = 0.0f;
    g_servo.vq_eff = 0.0f;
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
    FOC_SpeedPi_Reset(&s_speed.pi);
    s_speed.iq_held = 0.0f;
    s_speed.iq_req_last = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    s_speed.ramp_rad_s = 0.0f;
    g_servo.speed_ramp_rpm = 0.0f;
    s_win.valid = false;
    s_win.regen_restricted = false;
    s_win.forbid_mask = 0U;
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

/**
 * @brief  等待一帧新鲜 20 kHz ADC 采样并检查母线电压是否处于欠压/过压安全带内（开波前预检）
 * @return true 表示采样活跃且母线电压正常；false 表示停摆超时或母线越限（已锁存对应故障）
 */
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

/* 在退出监视前采样软件锁存与硬件丢帧位；不取走同批急停、封波等事件。 */
static void check_rx_loss_locked(void)
{
#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    if ((drive_active() || g_servo.can_session_active) && BSP_Can_RxLossPendingLocked() &&
        ((Servo_Fault_GetMask() & SERVO_FAULT_CAN_RF0L) == 0U))
    {
        Servo_App_LatchFault(SERVO_FAULT_CAN_RF0L);
    }
#endif
}

/* 原子紧急封波、按故障态更新 g_servo.state 为 IDLE/FAULT，并清零控制目标与快照 */
static void stop_pwm_safe(void)
{
    /* 极短全中断原子区：防止判定无故障后被 Break 抢占，返回时把 SERVO_STATE_FAULT 覆写为 IDLE */
    uint32_t primask = BSP_Power_EnterFaultCritical();
    BSP_Power_EmergencyDisablePwm();
    /* 发布 IDLE 前整组作废。解锁后的新请求由后续仲裁独立裁决。 */
    g_servo.pwm_enable_cmd = 0U;
    discard_local_requests();
    check_rx_loss_locked();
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

/* 中止一旦采到就撤销本代首次开波许可，下一毫秒由零位状态机结算。 */
static SERVO_APP_NOINLINE void abort_zero_owner(void)
{
    s_zcal_allow_enable = false;
    s_zcal_force_off = true;
    s_zcal_manual_stopped = true;
    g_servo.pwm_enable_cmd = 0U;
    Servo_ZeroCal_Abort();
}

static bool zero_enable_cancelled(void)
{
    if (!s_zcal_owns_cmd) return false;
    if (g_servo.zero_cal_cmd == 2U || g_servo.pwm_enable_cmd == 0U) abort_zero_owner();
    /* 首次许可在进入预检时已消费，提交阶段只允许否决，不再申请。 */
    return s_zcal_force_off || s_zcal_manual_stopped;
}

#if BOARD_CAL_SCAN_ENABLED
/* 调试器写入不受 PRIMASK 约束。每个提交点都重新读取，迟到请求只可否决扫描。 */
static bool local_pulses_pending(void)
{
    return (g_servo.zero_cal_cmd != 0U) || (g_servo.cal_cmd != 0U) ||
           (g_servo.scope_cmd != 0U) || (g_servo.fra_cmd != 0U) ||
           (g_servo.step_trigger_cmd != 0U) || (g_servo.speed_step_trigger_cmd != 0U);
}

/* 仅在屏蔽 ADC 的短快照或开波提交点调用。 */
static bool scan_ready_locked(void)
{
    return !s_regen.active && ((float)g_servo.vbus_raw * BOARD_VBUS_PER_LSB < BOARD_M43_REGEN_EXIT_V) &&
           !g_servo.can_session_active && !can_safety_pending() && feedback_fresh_locked() &&
           !Servo_Enc_IsContinuityLost() && Servo_Enc_IsZeroValid() && !BSP_Power_IsHwBreakPending() &&
           (g_servo.drive_mode == SERVO_MODE_CAL_SCAN) && !local_pulses_pending();
}

/* 开波失败时尚无 ISR 写者，只释放未采样的缓冲。 */
static void rollback_cal_arm(void)
{
    s_cal_collect = false;
    (void)Servo_Scope_CancelCalArm();
    reset_scan_feedback();
    s_cal_scan.initialized = false;
    s_cal_run_state = CAL_RUN_IDLE;
}

/**
 * @brief 锁存采集配置，开中断清零分箱，最后开放写者。
 * @param scan 为真时由扫描开波提交点开放写者，否则是已运行的定长采集。
 * @return 配置、所有权与安全终检全部通过时为真。
 */
static SERVO_APP_NOINLINE bool prepare_cal_bins(bool scan)
{
    ServoCalScopeCfg_t *const cfg = &s_cal_capture_cfg;
    if ((Servo_Scope_GetOwner() != SCOPE_OWNER_NONE) || (s_cal_run_state != CAL_RUN_IDLE))
    {
        return false;
    }
    const uint32_t basepri = BSP_Power_EnterCritical();
    const bool ready = scan ? (scan_ready_locked() && !BSP_Power_IsMoeEnabled()) :
                              (feedback_fresh_locked() && BSP_Power_IsMoeEnabled());
    cfg->zero_counts = Servo_Enc_GetTotalCounts();
    cfg->zero_mech_abz = Servo_Enc_GetMechCounts();
    BSP_Power_ExitCritical(basepri);
    if (!ready || Servo_Fault_HasAny())
    {
        return false;
    }
    const ServoCmdSnapshot_t *cmd = &s_cmd_buf[s_cmd_active_idx];
    cfg->deadtime_v = cmd->deadtime_v;
    cfg->ff_enabled = !scan && s_accepted_ff_enable;
    cfg->run_id = ++s_cal_run_id;
    cfg->speed_valid = scan ? NULL : speed_capture_valid;
    cfg->export_ok = &g_servo.cal_export_ok;
    cfg->map_kind = CAL_BIN_MAP_FULL_360;
    cfg->fit_limit_counts = 0;
    if (scan)
    {
        s_cal_run_state = CAL_RUN_PREPARING;
        FocCalScanCfg_t plan = g_servo.cal_cfg;
        /* 仅覆盖合法的摆臂加速度，非法配置仍由扫描核拒绝；不回写整圈配置。 */
        if ((plan.kind == FOC_CAL_SCAN_SWING) && (plan.accel_rad_s2 >= 0.5f) && (plan.accel_rad_s2 <= 10.0f))
        {
            plan.accel_rad_s2 = BOARD_SWING_ACCEL_RAD_S2;
        }
        if (!FOC_CalScan_Init(&s_cal_scan, &plan, cfg->zero_counts))
        {
            s_cal_run_state = CAL_RUN_IDLE;
            return false;
        }
        if (plan.kind == FOC_CAL_SCAN_SWING)
        {
            cfg->map_kind = CAL_BIN_MAP_SWING_BIDIR;
            s_scan_fb.iq_trip = 0.98f * plan.iq_limit_a;
            s_scan_fb.fit_band = 0.15f * plan.speed_rad_s;
            cfg->fit_limit_counts = s_cal_scan.fit_limit_counts;
#if BOARD_SLOW_PROF
            /* PREPARING 尚未发布采集；停扫、故障和导出均保留本趟快照。 */
            clear_slow_prof();
#endif
#if BOARD_SWING_GAP_DIAG
            /* PREPARING：尚未发布采集，开中断清 SRAM，避免大对象占用 ISR 栈。 */
            swing_diag_clear(&g_swing_diag, sizeof(g_swing_diag));
            swing_diag_clear(g_swing_trace, sizeof(g_swing_trace));
#endif
        }
        cfg->speed_rad_s = plan.speed_rad_s;
        cfg->iq_limit_a = plan.iq_limit_a;
        cfg->cycles = plan.cycles;
        cfg->target_ticks = 0U;
    }
    else
    {
        cfg->speed_rad_s = cmd->speed_ref_rpm * SERVO_RPM_TO_RAD_S;
        cfg->iq_limit_a = fminf(cmd->iq_limit_a, BOARD_M43_IQ_LIMIT_A);
        cfg->cycles = 0U;
        cfg->target_ticks = g_servo.cal_speed_ticks;
        if ((cfg->target_ticks == 0U) || (cfg->target_ticks > 90000U))
        {
            return false;
        }
    }
    cfg->dir_sign = (cfg->map_kind == CAL_BIN_MAP_SWING_BIDIR) ? 0 : (cfg->speed_rad_s > 0.0f ? 1 : -1);
    if (!Servo_Scope_ArmCalBins(cfg))
    {
        s_cal_scan.initialized = false;
        s_cal_run_state = CAL_RUN_IDLE;
        return false;
    }
    g_servo.cal_export_ok = 0U;
    g_servo.cal_finish_reason = CAL_FINISH_STOPPED;
    if (!scan)
    {
        const uint32_t key = BSP_Power_EnterFaultCritical();
        s_gen.cal_enable = s_gen.running;
        s_gen.cal_fault = s_gen.running_fault;
        const bool ok = (g_servo.state == SERVO_STATE_RUNNING) && !Servo_Fault_HasAny() &&
                        !BSP_Power_IsHwBreakPending() && !can_safety_pending() &&
                        BSP_Power_IsMoeEnabled() && (g_servo.pwm_enable_cmd != 0U) &&
                        (s_gen.running == s_gen.enable) && (s_gen.running_fault == s_gen.fault);
        s_cal_win_flags = 0U;
        s_cal_wait_boundary = s_speed_ticks != 0U;
        s_cal_collect = ok;
        BSP_Power_ExitFaultCritical(key);
        if (!ok)
        {
            rollback_cal_arm();
            return false;
        }
    }
    return true;
}

/* 先停 PWM，再以故障和开波代际裁决扫描结果。 */
static void finish_cal_if_needed(void)
{
    const bool scan = (s_cal_run_state == CAL_RUN_ACTIVE) || (s_cal_run_state == CAL_RUN_FINISH_PENDING);
    if (!scan && !s_cal_collect)
    {
        return;
    }
    const bool pending = s_cal_run_state == CAL_RUN_FINISH_PENDING;
    const bool stop = (g_servo.pwm_enable_cmd == 0U) || (g_servo.state != SERVO_STATE_RUNNING) ||
                      Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending() || !BSP_Power_IsMoeEnabled();
    if (!pending && !stop)
    {
        return;
    }
    if (scan)
    {
        g_servo.pwm_enable_cmd = 0U;
        stop_pwm_safe();
    }
    const uint32_t key = BSP_Power_EnterFaultCritical();
    s_cal_collect = false;
    const bool fault = Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending() ||
                       (scan && ((s_gen.cal_enable != s_gen.enable) || (s_gen.cal_fault != s_gen.fault)));
    const bool done = pending && !fault && !stop;
    const ServoCalFinish_t reason = fault ? CAL_FINISH_FAULT : (done ? CAL_FINISH_OK : CAL_FINISH_STOPPED);
    /* 扫描封波与数据冻结分两步提交，间隙内的导出仍属提前请求。 */
    g_servo.cal_cmd = 0U;
    if (Servo_Scope_FreezeCalBinsLocked(reason, Servo_Fault_GetMask()))
    {
        g_servo.cal_finish_reason = reason;
    }
    if (scan)
    {
        reset_scan_feedback();
        s_cal_run_state = done ? CAL_RUN_DONE : CAL_RUN_ABORTED;
    }
    BSP_Power_ExitFaultCritical(key);
}

static SERVO_APP_ALWAYS_INLINE void cal_begin_active_locked(void)
{
    s_gen.cal_enable = s_gen.enable;
    s_gen.cal_fault = s_gen.fault;
    reset_scan_feedback();
    s_cal_prev_capture = false;
    s_cal_start_seq = s_isr_tick_seq;
    s_cal_win_flags = 0U;
#if BOARD_SWING_GAP_DIAG
    s_swing_marks = 0U;
#endif
    g_servo.cal_elapsed_ticks = 0U;
    g_servo.cal_guard_reason = FOC_CAL_GUARD_NONE;
    s_cal_run_state = CAL_RUN_ACTIVE;
    s_cal_collect = true;
}

static SERVO_APP_ALWAYS_INLINE void cal_init_private_state(void)
{
    s_cal_run_state = CAL_RUN_IDLE;
    s_cal_run_id = 0U;
    s_cal_collect = false;
    reset_scan_feedback();
    s_cal_win_flags = 0U;
}

static SERVO_APP_ALWAYS_INLINE void cal_freeze_on_qstop_locked(void)
{
    if (s_cal_collect && (s_accepted_drive_mode == SERVO_MODE_SPEED))
    {
        const uint32_t mask = Servo_Fault_GetMask();
        const ServoCalFinish_t reason = ((mask != 0U) || BSP_Power_IsHwBreakPending()) ?
                                        CAL_FINISH_FAULT : CAL_FINISH_STOPPED;
        s_cal_collect = false;
        if (Servo_Scope_FreezeCalBinsLocked(reason, mask)) g_servo.cal_finish_reason = reason;
    }
}
#else
static SERVO_APP_ALWAYS_INLINE bool local_pulses_pending(void) { return false; }
static SERVO_APP_ALWAYS_INLINE bool scan_ready_locked(void) { return false; }
static SERVO_APP_ALWAYS_INLINE void rollback_cal_arm(void) {}
static SERVO_APP_ALWAYS_INLINE bool prepare_cal_bins(bool scan) { (void)scan; return false; }
static SERVO_APP_ALWAYS_INLINE void finish_cal_if_needed(void) {}
static SERVO_APP_ALWAYS_INLINE void cal_begin_active_locked(void) {}
static SERVO_APP_ALWAYS_INLINE void cal_init_private_state(void) {}
static SERVO_APP_ALWAYS_INLINE void cal_freeze_on_qstop_locked(void) {}
#endif

/**
 * @brief  执行统一安全开波流程（前置门禁、按需冷启动播种、母线预检、50% 占空比 UEV 对齐与临界区置 MOE=1）
 * @param  remote  true 表示来自 CAN 远程位置使能入口；false 表示来自本地调试使能入口
 * @param  scan_permitted 本轮本地仲裁是否已受理独占扫描使能
 * @return true 表示成功开启 PWM 并锁存运行模式进入 RUNNING；false 表示门禁拒绝或开波失败（已回退封波）
 */
static bool try_enable_pwm_stage(bool remote, bool scan_permitted)
{
    if (s_zcal_owns_cmd)
    {
        /* 独占许可只准尝试一次。任何早退、撤能或回滚都不能再次使用该许可。 */
        if (remote || !s_zcal_allow_enable || zero_enable_cancelled()) return false;
        s_zcal_allow_enable = false;
    }
    const uint8_t req_mode = s_zcal_owns_cmd ? (uint8_t)SERVO_MODE_STATIC_VEC : g_servo.drive_mode;
#if BOARD_CAL_SCAN_ENABLED
    const bool scan = !remote && (req_mode == SERVO_MODE_CAL_SCAN);
#else
    const bool scan = false;
#endif
    if ((scan && local_pulses_pending()) || (!scan && scan_permitted))
    {
        g_servo.pwm_enable_cmd = 0U;
        discard_local_requests();
        return false;
    }
    if (scan && !scan_permitted)
    {
        /* 单独迟到的使能尚未受理，留给下轮完整仲裁，不在本轮直接开波。 */
        return false;
    }
    if (!cal_run_is_idle() || (Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS) ||
        Servo_Fault_HasAny() || !s_calib_done || (!remote && (g_servo.pwm_enable_cmd == 0U)) ||
        (s_cmd_reset_req != 0U) || (Servo_Scope_GetState() == SCOPE_EXPORTING) || s_fra_exporting)
    {
        return false;
    }

    if (remote ? (req_mode != SERVO_MODE_POSITION) : (!scan && (req_mode > SERVO_MODE_SPEED)))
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

    if (scan && !prepare_cal_bins(true))
    {
        discard_local_requests();
        g_servo.pwm_enable_cmd = 0U;
        stop_pwm_safe();
        return false;
    }
    const bool ff = ((req_mode == SERVO_MODE_SPEED) || (req_mode == SERVO_MODE_POSITION)) &&
                    (g_servo.cogging_ff_enable != 0U) &&
                    FOC_Cogging_CanEnable(&g_foc_cogging_table, Servo_Enc_GetZeroOffsetCounts());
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
    if (cancelled || Servo_Fault_HasAny() || (s_cmd_reset_req != 0U) || can_safety_pending() ||
        zero_enable_cancelled() || (scan && !scan_ready_locked()))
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
            if (Servo_Fault_HasAny() || (s_cmd_reset_req != 0U) || can_safety_pending() ||
                zero_enable_cancelled() ||
                (scan && (!scan_ready_locked() || (g_servo.pwm_enable_cmd == 0U) || !BSP_Power_IsMoeEnabled())))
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
                s_gen.enable++;
                s_gen.running = s_gen.enable;
                s_gen.running_fault = s_gen.fault;
                s_accepted_ff_enable = ff;
                g_servo.ff_active = ff ? 1U : 0U;
                if (scan)
                {
                    cal_begin_active_locked();
                }
                FOC_SpeedPi_Reset(&s_speed.pi);
                s_speed.iq_held = 0.0f;
                s_speed.iq_req_last = 0.0f;
                s_curr_rot_iq_eff = 0.0f;
                s_curr_rot_regen_recovering = false;
                s_speed.ramp_rad_s = (req_mode == (uint8_t)SERVO_MODE_SPEED) ? Servo_Enc_GetSpeedRadS() : 0.0f;
                g_servo.speed_ramp_rpm = s_speed.ramp_rad_s * SERVO_RAD_S_TO_RPM;
                s_win.valid = false;
                s_win.regen_restricted = false;
                s_win.forbid_mask = 0U;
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
                /* 仅运行期合法的激励不得借开波跨代。保留独立的预录波请求。 */
                if (!scan && ((g_servo.step_trigger_cmd != 0U) || (g_servo.speed_step_trigger_cmd != 0U) ||
                              (g_servo.cal_cmd != 0U) || (g_servo.fra_cmd != 0U)))
                {
                    discard_local_requests();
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
        if (scan)
        {
            rollback_cal_arm();
            discard_local_requests();
            g_servo.pwm_enable_cmd = 0U;
        }
        stop_pwm_safe();
    }
    return enabled;
}

SERVO_APP_NOINLINE void Servo_App_Init(void)
{
    Servo_Fault_Init();
    Servo_Scope_Init();
    cal_init_private_state();
    s_accepted_ff_enable = false;
    g_servo.cal_cmd = 0U;
    g_servo.cal_state = CAL_RUN_IDLE;
    g_servo.cal_guard_reason = FOC_CAL_GUARD_NONE;
    g_servo.cal_finish_reason = CAL_FINISH_STOPPED;
    g_servo.cal_elapsed_ticks = 0U;
    g_servo.cal_export_ok = 0U;
    g_servo.cal_speed_ticks = SERVO_SCOPE_CAL_SPEED_TICKS;
    g_servo.cal_cfg = (FocCalScanCfg_t){.kind = FOC_CAL_SCAN_NONE, .cpr = BOARD_ENC_CPR,
        .cycles = 1U, .total_max_ms = 30000U, .speed_rad_s = 0.5f, .accel_rad_s2 = 2.0f,
        .half_span_rad = 1.308997f, .settle_margin_rad = 0.0872665f,
        .guard_margin_rad = 0.1745f, .iq_limit_a = BOARD_M42_IQ_LIMIT_A};
    g_servo.cogging_ff_enable = 0U;
    g_servo.ff_active = 0U;
    g_servo.iq_ff = 0.0f;
    g_servo.vq_eff = 0.0f;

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
    s_zcal_exit_pending = false;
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
    FOC_SpeedPi_Init(&s_speed.pi, BOARD_M43_SPEED_KP_DEFAULT, BOARD_M43_SPEED_KI_DEFAULT);
    (void)FOC_RegenLimiter_Init(&s_regen,
                                BOARD_M43_REGEN_ENTER_V,
                                BOARD_M43_REGEN_EXIT_V,
                                BOARD_M43_REGEN_DEADBAND_RPM * SERVO_RPM_TO_RAD_S);
    s_regen_first_sample_seen = false;
    s_speed.ramp_rad_s = 0.0f;
    s_speed.iq_held = 0.0f;
    s_speed.iq_req_last = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    s_win.valid = false;
    s_win.regen_restricted = false;
    s_win.forbid_mask = 0U;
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
    s_gen.enable = 0U;
    s_gen.fault = 0U;
    s_gen.running = 0U;
    s_gen.running_fault = 0U;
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

/* 20 kHz 旋转运行态 DWT 检测到整 IRQ 超时停摆时紧急封波并锁存 SERVO_FAULT_ADC_ERR */
SERVO_APP_SLOW_FUNC static void handle_dwt_gap_fault_cold(void)
{
    BSP_Power_EmergencyDisablePwm();
    Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
    s_gen.fault++;
    s_cmd_reset_req = 1U;
    s_speed.iq_held = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    if (Servo_Enc_IsReady())
    {
        Servo_Enc_MarkDirectionDirty();
    }
    sync_fault_telemetry();
}

/* 故障或待复位态下在 20 kHz ISR 内只做封波与输出遥测清零，遵守主循环单写者边界 */
SERVO_APP_SLOW_FUNC static void handle_fault_or_reset_cold(void)
{
    /* 严格单写者：故障/待复位态 ISR 绝不写双缓冲槽、g_servo.*_cmd、PI 或 s_fra，仅封波并清输出遥测 */
    if (Servo_Fault_HasAny())
    {
        BSP_Power_EmergencyDisablePwm();
        s_gen.fault++;
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
    }
    if (s_fra_active)
    {
        s_fra_active = false;
        s_fra_abort_req = true;
    }
    s_speed.iq_held = 0.0f;
    s_curr_rot_iq_eff = 0.0f;
    s_curr_rot_regen_recovering = false;
    g_servo.vd_req = 0.0f;
    g_servo.vd_eff = 0.0f;
    g_servo.iq_ref_applied = 0.0f;
    g_servo.pi_sat = 0U;
    g_servo.regen_clamped = 0U;
}

/* 旋转电流 PI 无效的原有回退路径，诊断开启时留在 Flash，避免增加 CCM 占用。 */
#if BOARD_SWING_GAP_DIAG
static SERVO_APP_SLOW_FUNC void current_pi_invalid(void)
#else
static SERVO_APP_ALWAYS_INLINE void current_pi_invalid(void)
#endif
{
    cal_mark_gap_from_isr();
#if BOARD_SWING_GAP_DIAG
    s_swing_marks |= SWING_DIAG_CURRENT_PI;
#endif
    g_servo.vd_req = 0.0f;
    g_servo.vd_eff = 0.0f;
    g_servo.pi_sat = 0U;
}

/* 仅锁轴会用到的阶跃、扫频与指令整形放在 Flash。电流 PI、调制及 CCR 提交仍在 CCM。 */
static SERVO_APP_NOINLINE FocDQ_t lock_current_reference(float id_meas, bool *fra_ran)
{
    const ServoCmdSnapshot_t *const cmd = &s_isr_cmd_snap;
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

    /* 2. 片内正交锁相扫频步进（完成当拍归零激励并置标志由主循环清零目标） */
    bool fra_step_on = false;
    float fra_id_ref = 0.0f;
    if (s_fra_active)
    {
        *fra_ran = true;
        fra_step_on = FOC_Fra_Step(&s_fra, id_meas, &fra_id_ref);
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
    else if (*fra_ran || s_fra_abort_req || s_fra_done_clear_req)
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
    return (FocDQ_t){id_ref, iq_ref};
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
                s_gen.fault++;
                s_cmd_reset_req = 1U;
                s_speed.iq_held = 0.0f;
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
    g_servo.vq_eff = 0.0f;
    float id_ref_used = 0.0f;
    s_isr_prot_iq_ref = 0.0f;
    s_isr_prot_iq_meas = 0.0f;
    s_win.protection_limit = BOARD_M42_IQ_LIMIT_A;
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
            const FocDQ_t i_measured = {i_ab_now.alpha, i_ab_now.beta};
            const FocDQ_t i_reference = lock_current_reference(i_measured.d, &fra_ran_this_tick);
            id_ref_used = i_reference.d;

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
            const float iq_lim = (mode == SERVO_MODE_CAL_SCAN) ? cal_mode_iq_limit() :
                                 speed_loop_mode(mode)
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
            if (!s_win.valid)
            {
                s_win.iq_min = fresh_lo;
                s_win.iq_max = fresh_hi;
                s_win.valid = true;
                s_win.regen_restricted = s_regen.active;
                s_win.forbid_mask = fresh_forbid_mask;
            }
            else
            {
                s_win.forbid_mask |= fresh_forbid_mask;
                if (s_regen.active)
                {
                    s_win.regen_restricted = true;
                }
                if (fresh_lo > s_win.iq_min)
                {
                    s_win.iq_min = fresh_lo;
                }
                if (fresh_hi < s_win.iq_max)
                {
                    s_win.iq_max = fresh_hi;
                }
                if (s_win.iq_min < -iq_lim)
                {
                    s_win.iq_min = -iq_lim;
                }
                if (s_win.iq_max > iq_lim)
                {
                    s_win.iq_max = iq_lim;
                }
                if (s_win.iq_min > 0.0f)
                {
                    s_win.iq_min = 0.0f;
                }
                if (s_win.iq_max < 0.0f)
                {
                    s_win.iq_max = 0.0f;
                }
            }

            float iq_ref = 0.0f;
            if (speed_loop_mode(mode))
            {
                /* 核对使能代际：Break 或故障作废后绝不消费旧代 held 指令 */
                const bool gen_ok = (s_gen.running == s_gen.enable) && (s_gen.running_fault == s_gen.fault) &&
                                    ((mode != SERVO_MODE_CAL_SCAN) || cal_active());
                const float iq_raw_in = gen_ok ? s_speed.iq_held : 0.0f;
                scope_iq_req_snap = gen_ok ? s_speed.iq_req_last : 0.0f;
                iq_ref = clamp_finite_range(iq_raw_in, s_win.iq_min, s_win.iq_max, 0.0f);
                /* 只要本窗再生收窄且 1 kHz 试算 req 或本拍 held 越过围栏，均保留 REGEN_CLAMP 标记 */
                regen_clamped_this_tick = regen_fence_clamps(iq_raw_in, iq_lim) ||
                                          regen_fence_clamps(scope_iq_req_snap, iq_lim);
            }
            else
            {
                const float iq_raw_in = clamp_finite_range(cmd->iq_ref_cmd, -iq_lim, iq_lim, 0.0f);
                const float iq_fenced = clamp_finite_range(iq_raw_in, s_win.iq_min, s_win.iq_max, 0.0f);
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
                    float cur = clamp_finite_range(s_curr_rot_iq_eff, s_win.iq_min, s_win.iq_max, 0.0f);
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
                        iq_ref = clamp_finite_range(cur, s_win.iq_min, s_win.iq_max, 0.0f);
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
            s_win.protection_limit = iq_lim;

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
                g_servo.vq_eff = pi_out.v_effective.q;
                g_servo.pi_sat = pi_out.saturated ? 1U : 0U;
            }
            else
            {
                current_pi_invalid();
                d.du = 0.5f;
                d.dv = 0.5f;
                d.dw = 0.5f;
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
                    (s_gen.running == s_gen.enable) && (s_gen.running_fault == s_gen.fault) &&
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

    const bool waveform = Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM);
    if (waveform)
    {
        s_isr_scope_frame.id_ref = Servo_Scope_IsSpeedMode() ? scope_speed_ramp_snap : id_ref_used;
        s_isr_scope_frame.vd_req = scope_iq_req_snap;
        s_isr_scope_frame.vd_eff = scope_iq_eff_snap;
    }
#if BOARD_SLOW_PROF
    if (s_speed_ticks >= SERVO_SPEED_DIV_TICKS) s_slow_prof_start = BSP_Encoder_GetCycles();
#endif
    /* 完成待提交后不再采集封波过程，故障和 Break 由主循环冻结前复核。 */
    cal_on_fast_tick(timing_valid, regen_clamped_this_tick);
    /* 每个快拍仍汇总异常和撤销请求。波形写入保留慢环后的所有权复核。 */
    SlowResult_t slow = {false, false};
    if (s_speed_ticks >= SERVO_SPEED_DIV_TICKS)
    {
        slow = post_ccr_slow(cmd_loaded, vbus_now);
    }
    if (Servo_Scope_CanCapture(SCOPE_OWNER_WAVEFORM))
    {
        capture_scope_post_ccr(timing_valid, timing_ticks, regen_clamped_this_tick || slow.clamped,
                               slow.consumed, vbus_now);
    }

    g_servo.adc_irq_cnt++;
    BSP_Power_SetDebugPin(false);
}

void Servo_App_OnBreakIrq(void)
{
    /* 严格单写者边界（优先级 0）：只做硬件封波、锁故障、递增 s_gen.fault 作废代际与置位 s_cmd_reset_req，绝不抢写 PI/held/s_fra */
    BSP_Power_DisableBreakIT();
    BSP_Power_EmergencyDisablePwm();
    g_servo.brk_irq_cnt++;
    s_gen.fault++;
    Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
    s_fra_active = false;
    s_fra_abort_req = true;
    BSP_Power_MemoryBarrier();
    s_cmd_reset_req = 1U;
    sync_fault_telemetry();
}

/* 主循环 1 ms 慢环步进：ADC 活检、母线滤波与过欠压监测、故障复位安全窗计数与全量遥测同步 */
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

/* 所有消费者只使用参与本次互斥计数的值。后到的写入不能直接取得执行权。 */
typedef struct
{
    uint8_t zero, cal, scope, fra;
    uint8_t step, speed_step;
    bool scan;
} LocalAdmission_t;

static LocalAdmission_t arbitrate_local_commands(void);

#if BOARD_CAL_SCAN_ENABLED
static SERVO_APP_NOINLINE bool local_scan_requested(void)
{
    return (g_servo.state == SERVO_STATE_IDLE) && !s_zcal_owns_cmd &&
           (g_servo.drive_mode == SERVO_MODE_CAL_SCAN) && (g_servo.pwm_enable_cmd != 0U);
}
#else
static SERVO_APP_ALWAYS_INLINE bool local_scan_requested(void)
{
    return false;
}
#endif

/* 1 ms 电零位标定：响应 zero_cal_cmd，并在标定期间代写 STATIC_VEC 指令（由后续快照发布与开封波流程执行） */
static void zero_cal_step_1ms(void)
{
    const uint8_t zcmd = arbitrate_local_commands().zero;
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
            /* 定时推进和 CAN 快停共用同一卸权点，在发布退出遥测前封住两种使能入口。 */
            s_zcal_exit_pending = true;
            s_zcal_owns_cmd = false;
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

static SERVO_APP_NOINLINE void discard_export_requests(void);

/* 在安全封波空闲态校验互斥条件并发送 FRA 扫频 CSV 表头，成功返回 true */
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
    const bool sent = BSP_Uart_WriteBlocking((const uint8_t *)header, (uint32_t)(sizeof(header) - 1U),
                                             SERVO_FRA_UART_TIMEOUT_MS);
    discard_export_requests();
    if (!sent)
    {
        return false;
    }
    s_fra_export_idx = 0U;
    s_fra_exporting = true;
    return true;
}

/**
 * @brief  每次主循环轮询发送一行 FRA 扫频 CSV 结果，每行前后均复核安全封波态
 * @param  out_finished  可选输出导出是否已结束（成功或异常中止均置 true；可传 NULL）
 * @return true 表示本行发送成功；false 表示非导出态、状态失效或串口发送失败
 */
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

/* 检查当前是否处于无故障、无本地调试/录波/标定占用的纯空闲态，可供远程选模或使能 */
static bool remote_idle_available(void)
{
    const ServoScopeState_t scope = Servo_Scope_GetState();
    return (g_servo.state == SERVO_STATE_IDLE) && !BSP_Power_IsMoeEnabled() &&
           !Servo_Fault_HasAny() && (s_cmd_reset_req == 0U) && !s_zcal_owns_cmd && !s_zcal_exit_pending &&
           !s_fra_active && !s_fra_exporting && !s_fra_abort_req && !s_fra_done_clear_req &&
           cal_run_is_idle() && (g_servo.cal_cmd == 0U) &&
           (Servo_Scope_GetOwner() != SCOPE_OWNER_CAL_BINS) &&
           (scope != SCOPE_PREPARING) && (scope != SCOPE_EXPORTING) &&
           (scope != SCOPE_ARMED) && (scope != SCOPE_RECORDING) &&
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

/* 仅主循环调用，复用封波与故障发布路径，避免各个监视边界内联展开。 */
SERVO_APP_NOINLINE void Servo_App_LatchFault(uint32_t fault_bit)
{
    if (fault_bit != SERVO_FAULT_NONE)
    {
        Servo_Fault_Latch(fault_bit);
        s_cmd_reset_req = 1U;
        sync_fault_telemetry();
    }
}

/* 回到 IDLE 也要消费同轮命令，电零位所有者的中止脉冲始终优先。 */
static SERVO_APP_NOINLINE void discard_local_requests(void)
{
    /* 快照后才到达的中止也必须锁存，不能依赖调试器下一次仍保留 2。 */
    if (s_zcal_owns_cmd && (g_servo.zero_cal_cmd == 2U)) abort_zero_owner();
    g_servo.zero_cal_cmd = 0U;
    g_servo.cal_cmd = 0U;
    g_servo.fra_cmd = 0U;
    g_servo.scope_cmd = 0U;
    g_servo.step_trigger_cmd = 0U;
    g_servo.speed_step_trigger_cmd = 0U;
}

void Servo_App_Disable(void)
{
    /* 快停已封波的会话也受监视；运行态由 stop_pwm_safe 在封波后终检。 */
    const uint32_t key = BSP_Power_EnterFaultCritical();
    if (!drive_active() && g_servo.can_session_active) check_rx_loss_locked();
    g_servo.can_session_active = false;
    BSP_Power_ExitFaultCritical(key);
    g_servo.pwm_enable_cmd = 0U;
    discard_local_requests();
    if (s_zcal_owns_cmd)
    {
        abort_zero_owner();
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
        s_speed.ramp_rad_s = Servo_Enc_GetSpeedRadS();
        FOC_SpeedPi_Reset(&s_speed.pi);
        s_speed.iq_held = 0.0f;
        s_speed.iq_req_last = 0.0f;
        s_accepted_ff_enable = false;
        g_servo.iq_ff = 0.0f;
        g_servo.ff_active = 0U;
        s_qstop_enter_ms = now_ms;
        g_servo.speed_ramp_rpm = s_speed.ramp_rad_s * SERVO_RAD_S_TO_RPM;
        g_servo.speed_iq_req = 0.0f;
        g_servo.speed_iq_eff = 0.0f;
        s_still_pending = false;
        const uint32_t primask = BSP_Power_EnterFaultCritical();
        cal_freeze_on_qstop_locked();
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
    if (s_zcal_owns_cmd || (s_accepted_drive_mode == SERVO_MODE_CAL_SCAN) ||
        ((g_servo.state == SERVO_STATE_RUNNING) && !speed_loop_mode(s_accepted_drive_mode)))
    {
        Servo_App_Disable();
        if (s_zcal_owns_cmd)
        {
            /* 封波后当拍消费中止请求并归还标定控制权，不等下一毫秒。 */
            zero_cal_step_1ms();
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
           try_enable_pwm_stage(true, false) && !Servo_Fault_HasAny();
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
        .enable_gen = s_gen.enable, .fault_gen = s_gen.fault, .seq = seq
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
            discard_local_requests();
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

#if BOARD_CAL_SCAN_ENABLED
/* 只有封波后已冻结的数据才能受理导出，不能借同轮停机补齐前提。 */
static SERVO_APP_NOINLINE bool cal_export_ready(void)
{
    return (g_servo.state == SERVO_STATE_IDLE) && (g_servo.pwm_enable_cmd == 0U) &&
           (Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS) && (Servo_Scope_GetState() == SCOPE_FULL) &&
           !BSP_Power_IsMoeEnabled() && !Servo_Fault_HasAny() && !BSP_Power_IsHwBreakPending();
}
#else
static SERVO_APP_ALWAYS_INLINE bool cal_export_ready(void)
{
    return false;
}
#endif

/* 只放行当前所有者的停止或导出命令，拒收的脉冲不得跨轮复活。 */
static LocalAdmission_t arbitrate_local_commands(void)
{
    const ServoScopeOwner_t owner = Servo_Scope_GetOwner();
    const LocalAdmission_t cmd = {
        .zero = g_servo.zero_cal_cmd, .cal = g_servo.cal_cmd,
        .scope = g_servo.scope_cmd, .fra = g_servo.fra_cmd,
        .step = g_servo.step_trigger_cmd, .speed_step = g_servo.speed_step_trigger_cmd,
        .scan = local_scan_requested()
    };
    /* START 已获首次许可但尚未开波时，手动撤能与显式中止等效。 */
    if (s_zcal_owns_cmd && ((cmd.zero == 2U) || (s_zcal_allow_enable && !g_servo.pwm_enable_cmd)))
    {
        abort_zero_owner();
    }
    const uint8_t cal = cmd.cal;
    const unsigned count = (cmd.zero != 0U) + (cal != 0U) + (cmd.scope != 0U) +
                           (cmd.fra != 0U) + (cmd.step != 0U) + (cmd.speed_step != 0U);
    const bool remote = g_servo.can_session_active ||
                        (g_servo.state == SERVO_STATE_QUICK_STOP);
    /* 未分类硬件 FIFO 仅拦新命令，不撤销运行中的保持力矩。 */
    const bool pending = can_safety_pending();
    /* 本地扫描使能本身也是独占请求，不能只清使能后让另一命令单独通过。 */
    const bool conflict = remote || pending || (count > 1U) ||
        (cmd.scan && ((count != 0U) || (owner != SCOPE_OWNER_NONE))) ||
        (s_zcal_owns_cmd && (cmd.zero != 2U)) || s_fra_active || s_fra_exporting ||
        ((owner == SCOPE_OWNER_WAVEFORM) && (cmd.scope != 2U) &&
         !((Servo_Scope_GetState() == SCOPE_FULL) && (cmd.fra == 2U))) ||
        (((owner == SCOPE_OWNER_CAL_BINS) || !cal_run_is_idle()) &&
         (cal != 2U)) ||
        ((cal != 0U) && !BOARD_CAL_SCAN_ENABLED) ||
        ((cal == 2U) && !cal_export_ready()) ||
        ((cal == 1U) && ((g_servo.state != SERVO_STATE_RUNNING) ||
                         (s_accepted_drive_mode != SERVO_MODE_SPEED) || (g_servo.pwm_enable_cmd == 0U)));
    if ((cmd.scan && conflict) || remote ||
        ((g_servo.state == SERVO_STATE_IDLE) && (pending || (owner == SCOPE_OWNER_CAL_BINS) ||
          s_fra_exporting || (Servo_Scope_GetState() == SCOPE_EXPORTING))))
    {
        g_servo.pwm_enable_cmd = 0U;
    }
    if (conflict)
    {
        discard_local_requests();
        if (s_zcal_owns_cmd && (cmd.zero == 2U)) return (LocalAdmission_t){.zero = 2U};
        return (LocalAdmission_t){0};
    }
    return cmd;
}

/* 阻塞发送期间仍可能有调试器写入。末行释放所有权时也要消费旧请求。 */
static SERVO_APP_NOINLINE void discard_export_requests(void)
{
    g_servo.pwm_enable_cmd = 0U;
    discard_local_requests();
}

/* 停机和冻结边界已清除提前请求，仅消费最近仲裁的脉冲。 */
#if BOARD_CAL_SCAN_ENABLED
static void poll_cal_bins(uint8_t cmd)
{
    if (cmd != 0U) g_servo.cal_cmd = 0U;
    if ((cmd == 1U) && (g_servo.state == SERVO_STATE_RUNNING) &&
        (s_accepted_drive_mode == SERVO_MODE_SPEED) && !s_speed_step_override &&
        (g_servo.pwm_enable_cmd != 0U) && !g_servo.can_session_active && !can_safety_pending())
    {
        (void)prepare_cal_bins(false);
    }
    if ((cmd == 2U) && cal_export_ready() && !g_servo.can_session_active && !can_safety_pending())
    {
        g_servo.cal_export_ok = 0U;
        (void)Servo_Scope_StartCalExport();
    }
    if ((Servo_Scope_GetOwner() == SCOPE_OWNER_CAL_BINS) && (Servo_Scope_GetState() == SCOPE_EXPORTING))
    {
        bool done = false;
        if (Servo_Scope_PollCalExport(&done) && done)
        {
            s_cal_run_state = CAL_RUN_IDLE;
            /* 成功回执已与 owner 一起发布。 */
        }
        discard_export_requests();
    }
    g_servo.cal_state = s_cal_run_state;
}
#else
static SERVO_APP_ALWAYS_INLINE void poll_cal_bins(uint8_t cmd)
{
    if (cmd != 0U) g_servo.cal_cmd = 0U;
    g_servo.cal_state = CAL_RUN_IDLE;
}
#endif

/* AC6 LTO 将唯一调用点合入 main，避免浮点导出时同时保留两层大栈帧。 */
#if defined(__ARMCC_VERSION)
__attribute__((always_inline))
#endif
void Servo_App_Poll(void)
{
    arbitrate_local_commands();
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
            s_gen.fault++;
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
        discard_local_requests();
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

    if ((now - s_tick_1ms) >= 1U)
    {
        s_tick_1ms = now;
        servo_step_1ms();
        zero_cal_step_1ms();
    }

#if defined(SERVO_CAN_ENABLED) && SERVO_CAN_ENABLED
    Servo_Can_Poll(now);
#endif
    const LocalAdmission_t admitted = arbitrate_local_commands();
    finish_cal_if_needed();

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
                if (!try_enable_pwm_stage(false, false) && !Servo_Fault_HasAny())
                {
                    /* 含预检早退与提交被否决。故障优先由标定状态机报告。 */
                    abort_zero_owner();
                }
            }
            else if (g_servo.state == SERVO_STATE_IDLE)
            {
                if (s_zcal_allow_enable) abort_zero_owner();
                g_servo.pwm_enable_cmd = 0U;
            }
        }
    }
    else if (s_zcal_exit_pending)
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
            /* 快照发布期间可能有新写入；只按本轮受理的扫描许可开波。 */
            (void)try_enable_pwm_stage(false, admitted.scan);
        }
    }

    /* 2.5 响应母线峰值清零请求（交 20 kHz ISR 单写者消费） */
    if (g_servo.vbus_peak_clear_cmd != 0U)
    {
        g_servo.vbus_peak_clear_cmd = 0U;
        s_vbus_peak_clear_req = true;
    }

    const LocalAdmission_t pulses = arbitrate_local_commands();
    poll_cal_bins(pulses.cal);
    const uint8_t step_cmd = pulses.step;
    const uint8_t speed_step_cmd = pulses.speed_step;
    const uint8_t scmd = pulses.scope;
    const uint8_t fcmd = pulses.fra;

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
            /* 即使表头超时也要清掉阻塞期间的请求，不能撤销运行中的保持使能。 */
            const bool can_send = !s_fra_exporting && !BSP_Power_IsMoeEnabled() &&
                                  (Servo_Scope_GetState() == SCOPE_FULL);
            const bool sent = can_send && Servo_Scope_StartExport();
            if (can_send) discard_export_requests();
            if (!sent)
            {
                g_servo.scope_export_ok = 0U;
            }
        }
    }

    /* 每次 Poll 仅发送 1 行 CSV，确保导出期间 1 ms 慢环故障保护不断档 */
    if ((Servo_Scope_GetOwner() == SCOPE_OWNER_WAVEFORM) && (Servo_Scope_GetState() == SCOPE_EXPORTING))
    {
        bool done = false;
        bool ok = Servo_Scope_PollExport(&done);
        discard_export_requests();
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
        discard_export_requests();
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

    if (s_zcal_exit_pending)
    {
        /* 卸权期间的使能和重复启动不得滞留到下次 Poll。 */
        g_servo.pwm_enable_cmd = 0U;
        g_servo.zero_cal_cmd = 0U;
        s_zcal_exit_pending = false;
    }
}
