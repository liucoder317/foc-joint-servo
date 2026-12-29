#include "servo_enc.h"
#include "board_cfg.h"
#include "bsp_encoder.h"
#include "bsp_power.h"
#include "foc_encoder.h"
#include "servo_fault.h"
#include "servo_slow_prof.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define SERVO_ENC_SPI_POLL_MS (10U)
#define SERVO_ENC_SPI_TIMEOUT_US (200U)
#define SERVO_ENC_RAD_S_TO_RPM (9.5492965855137201f) /* 60 / (2 * pi) */

#if defined(__ARMCC_VERSION)
#define SERVO_ENC_SLOW_FUNC __attribute__((noinline, section(".text.servo_slow")))
#define SERVO_ENC_FLASH_FUNC __attribute__((section(".text.servo_slow")))
#define SERVO_ENC_KEEP_GROUP __attribute__((used)) /* 保持方向窗字段共用基址 */
#else
#define SERVO_ENC_SLOW_FUNC
#define SERVO_ENC_FLASH_FUNC
#define SERVO_ENC_KEEP_GROUP
#endif

static FocEncoder_t s_enc;
static volatile bool s_pos_continuity_lost; /* 长断档永久作废本次上电的位置基准 */
static volatile bool s_speed_valid;         /* 同步基准后至少完成一次有效测速 */
static volatile uint8_t s_enc_init_ok = 0U;
static volatile uint8_t s_enc_ready = 0U;
static volatile uint8_t s_zero_valid = 0U;
static int32_t s_zero_offset_counts = 0;
static volatile uint16_t s_abz_cnt = 0U;
static volatile uint8_t s_z_pin = 0U;
static volatile uint16_t s_spi_raw = 0U;
static volatile uint8_t s_spi_ok = 0U;
static volatile uint32_t s_spi_err_cnt = 0U;
static volatile uint16_t s_seed_abz = 0U;
static volatile uint32_t s_seed_span_spi = 0U;

static uint8_t s_spi_div_cnt = 0U;
static uint8_t s_overspeed_ticks = 0U;

/* M4.3 方向有效性（20 kHz 仅撤信/标脏，1 kHz 干净窗重获）与固定 4000 拍净位移堵转状态 */
static struct
{
    uint32_t age_ticks;
    bool valid; /* 撤信与标脏常被合并为半字写，成对放在偶数偏移 */
    bool dirty;
    int8_t last;
    bool edge_seen;
} s_dir SERVO_ENC_KEEP_GROUP;

#if BOARD_SLOW_PROF
bool Servo_Enc_ProfEdgeSeen(void)
{
    return s_dir.edge_seen;
}
#endif


static bool s_freeze_active = false;
static int64_t s_freeze_anchor_counts = 0;
static uint32_t s_freeze_ticks = 0U;
static uint32_t s_freeze_low_wins = 0U;
static uint16_t s_seed_samples[BOARD_ENC_SEED_SAMPLES]; /* 主循环冷启动 16 帧缓存（移出主栈省 32 B） */

/* 32 位无符号饱和加法，防止拍数累计回绕 */
static uint32_t enc_sat_add_u32(uint32_t a, uint32_t b)
{
    if (b > (UINT32_MAX - a))
    {
        return UINT32_MAX;
    }
    return a + b;
}

/* 在无符号域计算两个 int64_t 位置计数的绝对差值，避免有符号减法溢出 */
static uint64_t enc_abs_diff_i64(int64_t a, int64_t b)
{
    if (a >= b)
    {
        return (uint64_t)a - (uint64_t)b;
    }
    return (uint64_t)b - (uint64_t)a;
}

/* 清零转向可信度、边沿年龄与当前 1 kHz 窗脏标志 */
static void enc_reset_dir_state(void)
{
    s_dir.last = 0;
    s_dir.age_ticks = 0U;
    s_dir.valid = false;
    s_dir.dirty = false;
    s_dir.edge_seen = false;
}

/* 复位固定 4000 拍净位移堵转保护窗口与锚点状态 */
static void enc_reset_freeze_window(void)
{
    s_freeze_active = false;
    s_freeze_anchor_counts = 0;
    s_freeze_ticks = 0U;
    s_freeze_low_wins = 0U;
}

bool Servo_Enc_Init(void)
{
    memset(&s_enc, 0, sizeof(s_enc));
    s_pos_continuity_lost = false;
    s_speed_valid = false;
    s_enc_init_ok = 0U;
    s_enc_ready = 0U;
    s_abz_cnt = 0U;
    s_z_pin = 0U;
    s_spi_raw = 0U;
    s_spi_ok = 0U;
    s_spi_err_cnt = 0U;
    s_seed_abz = 0U;
    s_seed_span_spi = 0U;
    s_spi_div_cnt = 0U;
    s_overspeed_ticks = 0U;
    enc_reset_dir_state();
    enc_reset_freeze_window();

    s_zero_valid = (BOARD_ENC_ZERO_VALID != 0U) ? 1U : 0U;
    s_zero_offset_counts = BOARD_ENC_ZERO_ABZ;

    s_enc_init_ok = BSP_Encoder_Init() ? 1U : 0U;
    if (s_enc_init_ok != 0U)
    {
        s_abz_cnt = BSP_Encoder_ReadAbzCnt();
        s_z_pin = BSP_Encoder_ReadZPin() ? 1U : 0U;
    }
    return (s_enc_init_ok != 0U);
}

bool Servo_Enc_SetZeroValid(bool valid, int32_t zero_offset_counts)
{
    /* 严禁在开波运行期热改电零位偏移 */
    if (BSP_Power_IsMoeEnabled())
    {
        return false;
    }
    if (!valid)
    {
        uint32_t basepri = BSP_Power_EnterCritical();
        s_zero_valid = 0U;
        BSP_Power_MemoryBarrier();
        BSP_Power_ExitCritical(basepri);
        return true;
    }
    if (Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending() ||
        (zero_offset_counts < 0) || (zero_offset_counts >= BOARD_ENC_CPR))
    {
        return false;
    }

    uint32_t basepri = BSP_Power_EnterCritical();
    bool ok = true;
    if (BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending())
    {
        ok = false;
    }
    else
    {
        const int32_t prev_offset = s_zero_offset_counts;
        if (s_enc_ready != 0U)
        {
            ok = FOC_Encoder_SetZeroOffset(&s_enc, zero_offset_counts);
        }
        if (ok)
        {
            /* 极短全中断提交点：联合复核软件故障与硬件 BIF/COMP 挂起，防范 Break ISR 尚未执行 */
            uint32_t primask = BSP_Power_EnterFaultCritical();
            if (!BSP_Power_IsMoeEnabled() && !Servo_Fault_HasAny() && !BSP_Power_IsHwBreakPending())
            {
                s_zero_offset_counts = zero_offset_counts;
                BSP_Power_MemoryBarrier();
                s_zero_valid = 1U;
            }
            else
            {
                ok = false;
            }
            BSP_Power_ExitFaultCritical(primask);

            if (!ok && (s_enc_ready != 0U))
            {
                (void)FOC_Encoder_SetZeroOffset(&s_enc, prev_offset);
            }
        }
    }
    BSP_Power_ExitCritical(basepri);
    return ok;
}

bool Servo_Enc_IsZeroValid(void)
{
    return (s_zero_valid != 0U);
}

bool Servo_Enc_IsReady(void)
{
    return (s_enc_ready != 0U);
}

bool Servo_Enc_ColdStartSeed(void)
{
    /* 仅允许在编码器已初始化、安全封波(MOE==0)且无故障时执行冷启动种子 */
    if ((s_enc_init_ok == 0U) || BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny())
    {
        return false;
    }

    /* 先在 BASEPRI 临界区内撤销就绪屏障，防止 20 kHz ISR 读取半初始化 s_enc */
    uint32_t basepri = BSP_Power_EnterCritical();
    s_enc_ready = 0U;
    s_speed_valid = false;
    BSP_Power_MemoryBarrier();
    BSP_Power_ExitCritical(basepri);

    uint16_t *const samples = s_seed_samples;
    bool all_zero = true;
    bool all_ffff = true;
    const uint32_t cycles_per_ms = BOARD_ENC_CYCLES_PER_MS;
    const uint32_t min_window_cyc = (BOARD_ENC_SEED_SAMPLES - 1U) * cycles_per_ms;
    const uint32_t max_window_cyc = BOARD_ENC_SEED_TIMEOUT_MS * cycles_per_ms;
    const uint32_t t_start_ms = BSP_Power_GetTickMs();
    uint32_t t_first_cyc = 0U;
    uint32_t t_prev_cyc = 0U;
    uint32_t t_last_cyc = 0U;

    /* 1. 基于 170 MHz DWT 高分辨率时基采 16 帧：相邻帧真实间隔 >= 1.000 ms（逾期绝不连续补读），
     *    首末真实跨度严格 >= 15.000 ms 且 <= 40.000 ms（并保留 tick 超时兜底防 DWT 停摆死等） */
    for (uint32_t i = 0U; i < BOARD_ENC_SEED_SAMPLES; i++)
    {
        if (i > 0U)
        {
            while ((uint32_t)(BSP_Encoder_GetCycles() - t_prev_cyc) < cycles_per_ms)
            {
                if (BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() ||
                    ((uint32_t)(BSP_Encoder_GetCycles() - t_first_cyc) > max_window_cyc) ||
                    ((BSP_Power_GetTickMs() - t_start_ms) > BOARD_ENC_SEED_TIMEOUT_MS))
                {
                    return false;
                }
            }
        }
        if (BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() ||
            ((BSP_Power_GetTickMs() - t_start_ms) > BOARD_ENC_SEED_TIMEOUT_MS))
        {
            return false;
        }

        if (!BSP_Encoder_ReadSpiRaw(&samples[i], SERVO_ENC_SPI_TIMEOUT_US))
        {
            s_spi_ok = 0U;
            s_spi_err_cnt++;
            return false;
        }
        const uint32_t t_now_cyc = BSP_Encoder_GetCycles();
        if (i == 0U)
        {
            t_first_cyc = t_now_cyc;
        }
        else if (((uint32_t)(t_now_cyc - t_prev_cyc) < cycles_per_ms) ||
                 ((uint32_t)(t_now_cyc - t_first_cyc) > max_window_cyc))
        {
            return false;
        }
        t_prev_cyc = t_now_cyc;
        t_last_cyc = t_now_cyc;

        s_spi_raw = samples[i];
        s_spi_ok = 1U;
        if (samples[i] != 0x0000U)
        {
            all_zero = false;
        }
        if (samples[i] != 0xFFFFU)
        {
            all_ffff = false;
        }
    }

    /* 校验首末真实高精度时间跨度（>= 15.000 ms 且 <= 40.000 ms）与保守全 0x0000 / 全 0xFFFF 拒开闸门 */
    const uint32_t span_cyc = (uint32_t)(t_last_cyc - t_first_cyc);
    if (all_zero || all_ffff ||
        (span_cyc < min_window_cyc) ||
        (span_cyc > max_window_cyc))
    {
        return false;
    }

    /* 2. 跨零环形均值与 15 ms 静止窗展开跨度校验（<= 8 ABZ = 128 SPI 计数） */
    uint16_t mean_spi = 0U;
    uint32_t span_spi = 0U;
    if (!FOC_Encoder_CircularMean(samples,
                                  BOARD_ENC_SEED_SAMPLES,
                                  BOARD_ENC_SPI_MODULUS,
                                  &mean_spi,
                                  &span_spi))
    {
        return false;
    }
    s_seed_span_spi = span_spi;
    const uint32_t max_span_spi =
        (uint32_t)BOARD_ENC_SEED_MAX_SPAN_ABZ * (uint32_t)BOARD_ENC_SPI_TO_ABZ_DIV;
    if (span_spi > max_span_spi)
    {
        return false;
    }

    /* 3. 紧贴补读 1 帧最终基准角 x_final，校验相对 16 帧均值的圆周偏差 <= 4 ABZ (64 SPI) */
    uint16_t x_final = 0U;
    if (!BSP_Encoder_ReadSpiRaw(&x_final, SERVO_ENC_SPI_TIMEOUT_US))
    {
        s_spi_ok = 0U;
        s_spi_err_cnt++;
        return false;
    }
    s_spi_raw = x_final;
    s_spi_ok = 1U;

    const int16_t final_diff = (int16_t)(uint16_t)(x_final - mean_spi);
    const int32_t abs_final_diff = (final_diff >= 0) ? (int32_t)final_diff : -(int32_t)final_diff;
    const int32_t max_final_err =
        (int32_t)BOARD_ENC_SEED_FINAL_ERR_ABZ * (int32_t)BOARD_ENC_SPI_TO_ABZ_DIV;
    if (abs_final_diff > max_final_err)
    {
        return false;
    }

    /* 4. 将 x_final 换算至原始 ABZ 坐标 [0, 4095]，短临界区内写入 TIM4->CNT 并发布就绪屏障 */
    const int32_t abz_signed =
        (int32_t)(x_final / BOARD_ENC_SPI_TO_ABZ_DIV) * (int32_t)BOARD_ENC_SPI_TO_ABZ_SIGN;
    int32_t seed_mod = abz_signed % BOARD_ENC_CPR;
    if (seed_mod < 0)
    {
        seed_mod += BOARD_ENC_CPR;
    }
    const uint16_t seed_abz = (uint16_t)seed_mod;

    const FocEncoderCfg_t cfg = {
        .cpr = (uint32_t)BOARD_ENC_CPR,
        .pole_pairs = BOARD_ENC_POLE_PAIRS,
        .dir = BOARD_ENC_ABZ_DIR,
        .speed_lpf_alpha = BOARD_ENC_SPEED_LPF_ALPHA
    };

    basepri = BSP_Power_EnterCritical();
    if (BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny())
    {
        BSP_Power_ExitCritical(basepri);
        return false;
    }
    BSP_Encoder_WriteAbzCnt(seed_abz);
    bool ok = FOC_Encoder_Init(&s_enc, &cfg, seed_abz);
    if (ok)
    {
        ok = FOC_Encoder_SetZeroOffset(&s_enc, s_zero_offset_counts);
    }
    if (ok)
    {
        ok = FOC_Encoder_ConfigMt(&s_enc, BOARD_ENC_MT_TIMEOUT_TICKS, BOARD_ENC_MT_MAX_DT_TICKS);
    }
    if (ok)
    {
        s_seed_abz = seed_abz;
        s_abz_cnt = seed_abz;
        s_overspeed_ticks = 0U;
        enc_reset_dir_state();
        enc_reset_freeze_window();
        BSP_Power_MemoryBarrier();
        s_enc_ready = 1U;
    }
    BSP_Power_ExitCritical(basepri);
    return ok;
}

void Servo_Enc_PollSlow(bool allow_spi_poll)
{
    if (s_enc_init_ok == 0U)
    {
        return;
    }
    s_abz_cnt = BSP_Encoder_ReadAbzCnt();
    s_z_pin = BSP_Encoder_ReadZPin() ? 1U : 0U;

    /* 仅在 IDLE 安全封波且无故障态允许每 10 ms 采样 SPI（FAULT 与 RUNNING 态严格停采） */
    if (allow_spi_poll && !BSP_Power_IsMoeEnabled() && !Servo_Fault_HasAny())
    {
        s_spi_div_cnt++;
        if (s_spi_div_cnt >= SERVO_ENC_SPI_POLL_MS)
        {
            s_spi_div_cnt = 0U;
            uint16_t spi_raw = 0U;
            if (BSP_Encoder_ReadSpiRaw(&spi_raw, SERVO_ENC_SPI_TIMEOUT_US))
            {
                s_spi_raw = spi_raw;
                s_spi_ok = 1U;
            }
            else
            {
                s_spi_ok = 0U;
                s_spi_err_cnt++;
            }
        }
    }
    else
    {
        s_spi_div_cnt = 0U;
    }
}

void Servo_Enc_ResetProtections(void)
{
    s_overspeed_ticks = 0U;
    enc_reset_freeze_window();
}

void Servo_Enc_SyncSpeedBaseline(void)
{
    if (s_enc_ready != 0U)
    {
        s_speed_valid = false;
        FOC_Encoder_ResetSpeedState(&s_enc);
        enc_reset_dir_state();
    }
}

uint16_t Servo_Enc_GetMechCounts(void)
{
    return FOC_Encoder_GetMechCounts(&s_enc);
}

int32_t Servo_Enc_GetZeroOffsetCounts(void)
{
    return s_zero_offset_counts;
}

int64_t Servo_Enc_GetTotalCounts(void)
{
    return s_enc.total_counts;
}

bool Servo_Enc_IsSpeedValid(void)
{
    return s_speed_valid && ((Servo_Fault_GetMask() & SERVO_FAULT_HARD_MASK) == 0U);
}

bool Servo_Enc_IsContinuityLost(void)
{
    return s_pos_continuity_lost;
}

SERVO_ENC_SLOW_FUNC void Servo_Enc_ResyncAfterIdleGap(void)
{
    if (s_enc_ready != 0U)
    {
        const uint16_t raw_cnt = BSP_Encoder_ReadAbzCnt();
        s_abz_cnt = raw_cnt;
        s_pos_continuity_lost = true;
        /* 仅补模计数差以恢复正确电角度，不把原始 16 位数当作多圈绝对位置。 */
        (void)FOC_Encoder_UpdateAngle(&s_enc, raw_cnt);
        Servo_Enc_SyncSpeedBaseline();
        s_overspeed_ticks = 0U;
        enc_reset_dir_state();
        enc_reset_freeze_window();
    }
}

bool Servo_Enc_StepFastDt(uint32_t dt_ticks)
{
    if (s_enc_ready == 0U)
    {
        return true;
    }

    const int64_t prev_total = s_enc.total_counts;
    const uint16_t raw_cnt = BSP_Encoder_ReadAbzCnt();
    s_abz_cnt = raw_cnt;

    if (!FOC_Encoder_UpdateAngleCheckedMt(&s_enc, raw_cnt, BOARD_ENC_MAX_STEP_RAW, dt_ticks))
    {
        s_dir.valid = false;
        s_dir.dirty = true;
        BSP_Power_EmergencyDisablePwm();
        Servo_Fault_Latch(SERVO_FAULT_ENC_ERR);
        return false;
    }

    /* 先判旧边沿静默年龄再接受本拍新边沿，杜绝静默 6 拍撤信后第 7 拍 1 格借旧速复活 */
    s_dir.age_ticks = enc_sat_add_u32(s_dir.age_ticks, dt_ticks);
    if ((s_dir.age_ticks >= BOARD_M43_REGEN_DIR_STALE_TICKS) || s_enc.mt_timed_out)
    {
        s_dir.valid = false;
        s_dir.dirty = true;
    }

    const int64_t delta_c = s_enc.total_counts - prev_total;
    if (delta_c != 0)
    {
        const int8_t edge_dir = (delta_c > 0) ? 1 : -1;
        if ((s_dir.last != 0) && (edge_dir != s_dir.last))
        {
            s_dir.valid = false;
            s_dir.dirty = true;
        }
        s_dir.last = edge_dir;
        s_dir.age_ticks = 0U;
        s_dir.edge_seen = true;
    }
    return true;
}

/* 测速、方向和超速保护共用；避免普通堵转参数跨越 M/T 换算长时间占用寄存器。 */
static SERVO_ENC_SLOW_FUNC bool enc_step_motion(uint32_t win_ticks, bool rotating, float overspeed_rpm)
{
    if (s_enc_ready == 0U)
    {
        s_overspeed_ticks = 0U;
        enc_reset_dir_state();
        enc_reset_freeze_window();
        return true;
    }
    if (win_ticks == 0U)
    {
        return true;
    }

    s_speed_valid = FOC_Encoder_UpdateSpeedMt(&s_enc, BOARD_PWM_TS_S);
    if (!s_speed_valid)
    {
        s_overspeed_ticks = 0U;
        s_dir.valid = false;
        s_dir.dirty = true;
        enc_reset_freeze_window();
        if (rotating)
        {
            BSP_Power_EmergencyDisablePwm();
            Servo_Fault_Latch(SERVO_FAULT_ENC_ERR);
            return false;
        }
        return true;
    }

    /* 1. 干净窗方向重获：脏窗/无新边沿/窗尾过期/raw与lpf不同号或未越 50 rpm 均不恢复 */
    const float raw_rpm = s_enc.speed_raw_rad_s * SERVO_ENC_RAD_S_TO_RPM;
    const float lpf_rpm = s_enc.speed_rad_s * SERVO_ENC_RAD_S_TO_RPM;
    bool dir_ok = false;
    if (!s_dir.dirty && s_dir.edge_seen && (s_dir.last != 0) &&
        (s_dir.age_ticks < BOARD_M43_REGEN_DIR_STALE_TICKS) && !s_enc.mt_timed_out &&
        isfinite(raw_rpm) && isfinite(lpf_rpm))
    {
        if ((s_dir.last > 0) &&
            (raw_rpm > BOARD_M43_REGEN_DEADBAND_RPM) &&
            (lpf_rpm > BOARD_M43_REGEN_DEADBAND_RPM))
        {
            dir_ok = true;
        }
        else if ((s_dir.last < 0) &&
                 (raw_rpm < -BOARD_M43_REGEN_DEADBAND_RPM) &&
                 (lpf_rpm < -BOARD_M43_REGEN_DEADBAND_RPM))
        {
            dir_ok = true;
        }
    }
    s_dir.valid = dir_ok;
    s_dir.dirty = false;
    s_dir.edge_seen = false;

    if (!rotating)
    {
        s_overspeed_ticks = 0U;
        enc_reset_freeze_window();
        return true;
    }

    /* 2. 超速保护（按 1 kHz 滤波转速连续 3 个结算窗判定，区分 CURR_ROT 1500 / SPEED 3000） */
    float os_limit = overspeed_rpm;
    if (!isfinite(os_limit) || (os_limit <= 0.0f))
    {
        os_limit = BOARD_M42_OVERSPEED_RPM;
    }
    const float speed_abs_rpm = fabsf(lpf_rpm);
    if (!isfinite(speed_abs_rpm) || (speed_abs_rpm > os_limit))
    {
        if (s_overspeed_ticks < BOARD_ENC_OVERSPEED_TICKS)
        {
            s_overspeed_ticks++;
        }
        if (s_overspeed_ticks >= BOARD_ENC_OVERSPEED_TICKS)
        {
            BSP_Power_EmergencyDisablePwm();
            Servo_Fault_Latch(SERVO_FAULT_OVERSPEED);
            return false;
        }
    }
    else
    {
        s_overspeed_ticks = 0U;
    }

    return true;
}

SERVO_ENC_FLASH_FUNC bool Servo_Enc_StepCal1kHz(uint32_t win_ticks)
{
    if (!enc_step_motion(win_ticks, true, 120.0f)) return false;
    if ((win_ticks != 0U) && s_freeze_active) enc_reset_freeze_window();
    return true;
}

/* 阻止 LTO 把普通堵转分支与整组电流参数带回公共调度栈。 */
SERVO_ENC_SLOW_FUNC bool Servo_Enc_Step1kHzMt(uint32_t win_ticks,
                          bool is_running,
                          bool rot_mode_active,
                          float overspeed_rpm,
                          float iq_ref_applied,
                          float iq_meas,
                          float iq_limit_a,
                          bool regen_zero_forced)
{
    const bool rotating = is_running && rot_mode_active;
    if (!enc_step_motion(win_ticks, rotating, overspeed_rpm)) return false;
    if (!rotating || (win_ticks == 0U) || (s_enc_ready == 0U)) return true;

    /* 普通旋转模式按 4000 拍固定窗检查净位移；扫描使用独立的进展保护。 */
    if (regen_zero_forced || !isfinite(iq_ref_applied) || (fabsf(iq_ref_applied) < 0.1f))
    {
        enc_reset_freeze_window();
        return true;
    }
    float i_stall_th = BOARD_ENC_STALL_RATIO * iq_limit_a;
    if (!isfinite(i_stall_th) || (i_stall_th < BOARD_ENC_STALL_MIN_I_A))
    {
        i_stall_th = BOARD_ENC_STALL_MIN_I_A;
    }
    const bool demand_high = fabsf(iq_ref_applied) > i_stall_th;
    const bool meas_high = isfinite(iq_meas) && (fabsf(iq_meas) > i_stall_th);

    if (!s_freeze_active)
    {
        /* 立锚拍不提前计时，须同时满足高转矩指令与高实测电流 */
        if (demand_high && meas_high)
        {
            s_freeze_active = true;
            s_freeze_anchor_counts = s_enc.total_counts;
            s_freeze_ticks = 0U;
            s_freeze_low_wins = 0U;
        }
        return true;
    }

    if (!demand_high || !meas_high)
    {
        s_freeze_low_wins++;
        if (s_freeze_low_wins > BOARD_ENC_FREEZE_MAX_LOW_WINS)
        {
            enc_reset_freeze_window();
            return true;
        }
    }

    s_freeze_ticks = enc_sat_add_u32(s_freeze_ticks, win_ticks);
    if (s_freeze_ticks >= BOARD_ENC_FREEZE_TICKS)
    {
        /* 若第 4000 拍漏采导致落在 >4000 拍，按实际拍数向上等比例抬高最小净位移门限，杜绝借余拍多走 1 格蒙混过关 */
        const uint64_t min_req_counts =
            (((uint64_t)BOARD_ENC_FREEZE_MIN_COUNTS * (uint64_t)s_freeze_ticks) +
             (uint64_t)(BOARD_ENC_FREEZE_TICKS - 1U)) /
            (uint64_t)BOARD_ENC_FREEZE_TICKS;
        const uint64_t net_counts = enc_abs_diff_i64(s_enc.total_counts, s_freeze_anchor_counts);
        if (net_counts < min_req_counts)
        {
            BSP_Power_EmergencyDisablePwm();
            Servo_Fault_Latch(SERVO_FAULT_ENC_ERR);
            return false;
        }
        /* 满窗达标，重锚开启下一 4000 拍固定窗 */
        s_freeze_anchor_counts = s_enc.total_counts;
        s_freeze_ticks = 0U;
        s_freeze_low_wins = 0U;
    }

    return true;
}

int8_t Servo_Enc_GetRegenDirection(void)
{
    if ((s_enc_ready == 0U) || !s_dir.valid)
    {
        return 0;
    }
    return s_dir.last;
}

void Servo_Enc_MarkDirectionDirty(void)
{
    s_speed_valid = false;
    s_dir.valid = false;
    s_dir.dirty = true;
}

float Servo_Enc_GetSpeedRadS(void)
{
    return (s_enc_ready != 0U) ? s_enc.speed_rad_s : 0.0f;
}

float Servo_Enc_GetRawSpeedRadS(void)
{
    return ((s_enc_ready != 0U) && s_speed_valid) ? s_enc.speed_raw_rad_s : NAN;
}

uint16_t Servo_Enc_GetAbzCnt(void)
{
    return s_abz_cnt;
}

bool Servo_Enc_ReadAbsSnapshot(uint16_t *out_spi_raw, uint16_t *out_abz_cnt)
{
    /* SPI 与 PWM 共地噪声隔离：开波、故障或硬件 Break 挂起一律拒读 */
    if ((out_spi_raw == NULL) || (out_abz_cnt == NULL) || (s_enc_init_ok == 0U) ||
        BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending())
    {
        return false;
    }

    uint16_t spi_raw = 0U;
    if (!BSP_Encoder_ReadSpiRaw(&spi_raw, SERVO_ENC_SPI_TIMEOUT_US))
    {
        s_spi_ok = 0U;
        s_spi_err_cnt++;
        return false;
    }
    const uint16_t abz_cnt = BSP_Encoder_ReadAbzCnt();
    /* 读帧后复核：若 SPI 阻塞期间触发 Break/故障、硬件挂起或意外开波，立即判该帧无效 */
    if (BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending())
    {
        return false;
    }

    s_spi_raw = spi_raw;
    s_spi_ok = 1U;
    s_abz_cnt = abz_cnt;
    *out_spi_raw = spi_raw;
    *out_abz_cnt = abz_cnt;
    return true;
}

float Servo_Enc_GetElecAngle(void)
{
    return (s_enc_ready != 0U) ? s_enc.elec_angle_rad : 0.0f;
}

void Servo_Enc_GetTelemetry(ServoEncTelemetry_t *out)
{
    if (out == NULL)
    {
        return;
    }

    uint32_t basepri = BSP_Power_EnterCritical();
    out->init_ok = s_enc_init_ok;
    out->total_counts = s_enc.total_counts;
    out->pos_continuity_lost = s_pos_continuity_lost;
    out->ready = s_enc_ready;
    out->zero_valid = s_zero_valid;
    out->abz_cnt = s_abz_cnt;
    out->z_pin = s_z_pin;
    out->spi_raw = s_spi_raw;
    out->spi_ok = s_spi_ok;
    out->spi_err_cnt = s_spi_err_cnt;
    out->seed_abz = s_seed_abz;
    out->seed_span_spi = s_seed_span_spi;
    if (s_enc_ready != 0U)
    {
        out->mech_angle_rad = s_enc.mech_angle_rad;
        out->elec_angle_rad = s_enc.elec_angle_rad;
        out->speed_raw_rpm = s_enc.speed_raw_rad_s * SERVO_ENC_RAD_S_TO_RPM;
        out->speed_rpm = s_enc.speed_rad_s * SERVO_ENC_RAD_S_TO_RPM;
    }
    else
    {
        out->mech_angle_rad = 0.0f;
        out->elec_angle_rad = 0.0f;
        out->speed_raw_rpm = 0.0f;
        out->speed_rpm = 0.0f;
    }
    BSP_Power_ExitCritical(basepri);
}
