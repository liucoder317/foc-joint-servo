#include "servo_zero_cal.h"
#include "board_cfg.h"
#include "bsp_power.h"
#include "foc_encoder.h"
#include "servo_enc.h"
#include "servo_fault.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

_Static_assert(BOARD_ZCAL_SETTLE_WIN_MS > 0U, "settle window must be > 0");
_Static_assert(BOARD_ZCAL_SETTLE_WIN_MS < BOARD_ZCAL_HOLD_MS, "settle window must fit in hold time");
_Static_assert(BOARD_ZCAL_RAMP_MS > 0U, "ramp time must be > 0");
_Static_assert(BOARD_ZCAL_SAMPLES >= 2U, "need >= 2 samples for stuck-rail check");
_Static_assert(BOARD_ZCAL_SAMPLE_GAP_MS >= 1U, "sample gap must be >= 1 ms");
_Static_assert(BOARD_ZCAL_TRAVEL_MIN_ABZ < BOARD_ZCAL_TRAVEL_MAX_ABZ, "travel window inverted");

static ServoZeroCalResult_t s_res;
static uint32_t s_cal_epoch = 0U;     /* 标定代际号：每次启动递增 */
static uint32_t s_t_ms = 0U;          /* 当前阶段已运行时间 (ms) */
static uint32_t s_off_ms = 0U;        /* RELEASE 阶段确认封波后的静置时间 (ms) */
static float s_vd_v = 0.0f;           /* 本次标定矢量电压 (V) */
static volatile bool s_abort_req = false;
static uint16_t s_abz_mark = 0U;      /* 预置段末尾 ABZ（用于斜坡位移） */
static uint16_t s_abz_settle = 0U;    /* 保持段静止窗起点 ABZ */
static bool s_settle_init = false;    /* 静止窗全窗极差统计是否已建基点 */
static int16_t s_settle_min_d = 0;    /* 静止窗相对基点最小位移（回绕安全） */
static int16_t s_settle_max_d = 0;    /* 静止窗相对基点最大位移（回绕安全） */
static uint16_t s_lock_neg = 0U;      /* 负侧锁定位置原始 ABZ */
static uint16_t s_spi_buf[BOARD_ZCAL_SAMPLES];
static uint16_t s_abz_buf[BOARD_ZCAL_SAMPLES];
static uint32_t s_sample_cnt = 0U;

/* 计算 16 位 ABZ 原始计数的回绕安全有符号差值 (a - b)，单位：格 */
static int16_t abz_diff(uint16_t a, uint16_t b)
{
    /* 16 位回绕差分：TIM4 ARR = 0xFFFF，单段位移远小于 32768 格 */
    return (int16_t)(uint16_t)(a - b);
}

/* 切换标定子状态并清零本阶段计时与静止窗极差统计 */
static void enter_state(ServoZeroCalState_t st)
{
    s_res.state = (uint8_t)st;
    s_t_ms = 0U;
    /* 两侧保持段独立复位静止窗统计，防止旧窗极值跨段残留 */
    s_settle_init = false;
    s_settle_min_d = 0;
    s_settle_max_d = 0;
}

/* 记录标定错误码并切入 ZCAL_ST_FAIL 终态 */
static void fail_with(ServoZeroCalErr_t err)
{
    s_res.err = (uint8_t)err;
    enter_state(ZCAL_ST_FAIL);
}

/* 按当前标定阶段与斜坡进度生成 STATIC_VEC 开波请求、电压(V)与电角度(rad) */
static void fill_output(ServoZeroCalOut_t *out)
{
    const float ramp_k = (float)s_t_ms / (float)BOARD_ZCAL_RAMP_MS;

    out->pwm_enable = 1U;
    out->vd_v = s_vd_v;
    switch ((ServoZeroCalState_t)s_res.state)
    {
    case ZCAL_ST_START:
    case ZCAL_ST_PREPOS_NEG:
        out->theta_rad = -BOARD_ZCAL_SIDE_RAD;
        break;
    case ZCAL_ST_RAMP_NEG:
        out->theta_rad = -BOARD_ZCAL_SIDE_RAD * (1.0f - ramp_k);
        break;
    case ZCAL_ST_PREPOS_POS:
        out->theta_rad = BOARD_ZCAL_SIDE_RAD;
        break;
    case ZCAL_ST_RAMP_POS:
        out->theta_rad = BOARD_ZCAL_SIDE_RAD * (1.0f - ramp_k);
        break;
    case ZCAL_ST_HOLD_NEG:
    case ZCAL_ST_HOLD_POS:
        out->theta_rad = 0.0f;
        break;
    default:
        out->pwm_enable = 0U;
        out->vd_v = 0.0f;
        out->theta_rad = 0.0f;
        break;
    }
}

/* 0° 保持段：100 ms 末尾静止窗按 1 ms 采样含首尾 101 点计算全窗极差，超限立即失败；仅声称采样点静止 */
static bool hold_finished(uint16_t abz)
{
    const uint32_t win_start = BOARD_ZCAL_HOLD_MS - BOARD_ZCAL_SETTLE_WIN_MS;
    if (s_t_ms >= win_start)
    {
        if (!s_settle_init)
        {
            s_abz_settle = abz;
            s_settle_min_d = 0;
            s_settle_max_d = 0;
            s_settle_init = true;
        }
        else
        {
            const int16_t d = abz_diff(abz, s_abz_settle);
            if (d < s_settle_min_d)
            {
                s_settle_min_d = d;
            }
            if (d > s_settle_max_d)
            {
                s_settle_max_d = d;
            }
            const int32_t range = (int32_t)s_settle_max_d - (int32_t)s_settle_min_d;
            if (range > (int32_t)BOARD_ZCAL_SETTLE_ABZ)
            {
                fail_with(ZCAL_ERR_NOT_SETTLED);
                return false;
            }
        }
    }
    return (s_t_ms >= BOARD_ZCAL_HOLD_MS);
}

/* 正侧保持结束：方向、位移量、两侧差三道校验后求锁定中点 */
static bool finish_two_sides(uint16_t lock_pos)
{
    const int16_t spread = abz_diff(lock_pos, s_lock_neg);
    s_res.spread_abz = spread;

    /* 负侧斜坡电角递增，乘 DIR 后位移应为正；正侧斜坡电角递减，应为负 */
    /* 两侧都明显反向才判方向错；转子卡死（位移约 0）归入位移量超限 */
    if ((s_res.travel_neg <= -BOARD_ZCAL_TRAVEL_MIN_ABZ) && (s_res.travel_pos >= BOARD_ZCAL_TRAVEL_MIN_ABZ))
    {
        fail_with(ZCAL_ERR_DIR);
        return false;
    }
    if ((s_res.travel_neg < BOARD_ZCAL_TRAVEL_MIN_ABZ) || (s_res.travel_neg > BOARD_ZCAL_TRAVEL_MAX_ABZ) ||
        (s_res.travel_pos > -BOARD_ZCAL_TRAVEL_MIN_ABZ) || (s_res.travel_pos < -BOARD_ZCAL_TRAVEL_MAX_ABZ))
    {
        fail_with(ZCAL_ERR_TRAVEL);
        return false;
    }
    if ((spread > BOARD_ZCAL_MAX_SPREAD_ABZ) || (spread < -BOARD_ZCAL_MAX_SPREAD_ABZ))
    {
        fail_with(ZCAL_ERR_SPREAD);
        return false;
    }

    s_res.abz_lock = (uint16_t)(s_lock_neg + (uint16_t)(int16_t)(spread / 2));
    return true;
}

/* 检测多帧 SPI 原始读数是否整窗卡死在全 0x0000 或全 0xFFFF 坏轨，是则返回 true */
static bool spi_window_is_stuck_rail(const uint16_t *spi_raw, uint32_t n)
{
    if ((spi_raw == NULL) || (n < 2U))
    {
        return false;
    }
    bool all_zero = true;
    bool all_ffff = true;
    for (uint32_t i = 0U; i < n; i++)
    {
        if (spi_raw[i] != 0x0000U)
        {
            all_zero = false;
        }
        if (spi_raw[i] != 0xFFFFU)
        {
            all_ffff = false;
        }
    }
    return all_zero || all_ffff;
}

/**
 * @brief  校验全部封波态 SPI+ABZ 快照并原子提交新的运行期电零位偏移
 * @note   环形均值计算放在临界区外；最终在 PRIMASK 内复核软件故障、硬件 Break、MOE 与代际号。
 * @param  expected_epoch  采集阶段锁定的标定代际号（防跨轮提交）
 */
static void finish_samples(uint32_t expected_epoch)
{
    uint16_t spi_lock = 0U;
    int32_t offset = 0;
    uint32_t span = 0U;

    /* 整窗全 0x0000 或全 0xFFFF 判为 SPI 卡死坏轨（保留单帧 0 与跨零合法性） */
    if (spi_window_is_stuck_rail(s_spi_buf, s_sample_cnt))
    {
        fail_with(ZCAL_ERR_SPI);
        return;
    }

    /* 环形均值计算留在临界区外 */
    if (!Servo_ZeroCal_CalcOffset(s_spi_buf, s_abz_buf, s_sample_cnt, s_res.abz_lock,
                                  &spi_lock, &offset, &span))
    {
        fail_with(ZCAL_ERR_SAMPLE_SPAN);
        return;
    }
    s_res.spi_at_lock = spi_lock;
    s_res.span_spi = span;
    if (span > BOARD_ZCAL_MAX_SAMPLE_SPAN_SPI)
    {
        fail_with(ZCAL_ERR_SAMPLE_SPAN);
        return;
    }

    /* 提交前检查中止、故障、MOE 与代际（注：zero_cal_cmd=2 在 1 ms 入口消费，不中断单帧 SPI） */
    if (s_abort_req)
    {
        s_abort_req = false;
        fail_with(ZCAL_ERR_ABORTED);
        return;
    }
    if (Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending())
    {
        fail_with(ZCAL_ERR_FAULT);
        return;
    }
    if (BSP_Power_IsMoeEnabled())
    {
        fail_with(ZCAL_ERR_NOT_RUNNING);
        return;
    }
    if ((s_cal_epoch != expected_epoch) || (s_res.epoch != expected_epoch) ||
        (s_res.state != (uint8_t)ZCAL_ST_SAMPLE))
    {
        fail_with(ZCAL_ERR_APPLY);
        return;
    }
    if (!Servo_Enc_SetZeroValid(true, offset))
    {
        fail_with((Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending()) ? ZCAL_ERR_FAULT : ZCAL_ERR_APPLY);
        return;
    }

    /* 最终原子提交边界：在 PRIMASK 内联合复核软件故障与硬件 BIF/COMP 挂起；
     * 边界前（含硬件已置 BIF 但 ISR 尚未执行）一律撤销 valid 并报 FAIL；边界后新到的 Break 属独立新故障 */
    bool committed = false;
    bool hw_break_pending = false;
    uint32_t primask = BSP_Power_EnterFaultCritical();
    hw_break_pending = BSP_Power_IsHwBreakPending();
    if (!Servo_Fault_HasAny() && !hw_break_pending && !BSP_Power_IsMoeEnabled() && !s_abort_req &&
        (s_cal_epoch == expected_epoch) && (s_res.epoch == expected_epoch) &&
        (s_res.state == (uint8_t)ZCAL_ST_SAMPLE))
    {
        s_res.offset_abz = (uint16_t)offset;
        s_res.err = (uint8_t)ZCAL_ERR_NONE;
        enter_state(ZCAL_ST_DONE);
        committed = true;
    }
    BSP_Power_ExitFaultCritical(primask);

    if (!committed)
    {
        (void)Servo_Enc_SetZeroValid(false, 0);
        if (s_abort_req)
        {
            s_abort_req = false;
            fail_with(ZCAL_ERR_ABORTED);
        }
        else if (Servo_Fault_HasAny() || hw_break_pending)
        {
            fail_with(ZCAL_ERR_FAULT);
        }
        else
        {
            fail_with(ZCAL_ERR_APPLY);
        }
    }
}

void Servo_ZeroCal_Init(void)
{
    memset(&s_res, 0, sizeof(s_res));
    s_cal_epoch = 0U;
    s_t_ms = 0U;
    s_off_ms = 0U;
    s_vd_v = 0.0f;
    s_abort_req = false;
    s_settle_init = false;
    s_settle_min_d = 0;
    s_settle_max_d = 0;
    s_sample_cnt = 0U;
}

bool Servo_ZeroCal_Start(float vd_v)
{
    /* 显式非法电压（0 / 负值 / NaN）直接拒开，绝不回退为最大 0.90 V；默认值仅在 Init 阶段填入 */
    if (!isfinite(vd_v) || (vd_v <= 0.0f) ||
        BSP_Power_IsMoeEnabled() || Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending() ||
        !Servo_Enc_SetZeroValid(false, 0))
    {
        Servo_ZeroCal_RejectStart();
        return false;
    }

    s_cal_epoch++;
    memset(&s_res, 0, sizeof(s_res));
    s_res.epoch = s_cal_epoch;
    s_vd_v = (vd_v > BOARD_STATIC_MAX_V) ? BOARD_STATIC_MAX_V : vd_v;
    s_abort_req = false;
    s_off_ms = 0U;
    s_sample_cnt = 0U;
    enter_state(ZCAL_ST_START);
    return true;
}

void Servo_ZeroCal_RejectStart(void)
{
    const uint32_t ep = s_cal_epoch;
    memset(&s_res, 0, sizeof(s_res));
    s_res.epoch = ep;
    fail_with(ZCAL_ERR_START_GATE);
}

void Servo_ZeroCal_Abort(void)
{
    if (Servo_ZeroCal_IsActive())
    {
        s_abort_req = true;
    }
}

bool Servo_ZeroCal_IsActive(void)
{
    return (s_res.state >= (uint8_t)ZCAL_ST_START) && (s_res.state <= (uint8_t)ZCAL_ST_SAMPLE);
}

void Servo_ZeroCal_Step1ms(const ServoZeroCalIn_t *in, ServoZeroCalOut_t *out)
{
    if (out == NULL)
    {
        return;
    }
    out->pwm_enable = 0U;
    out->vd_v = 0.0f;
    out->theta_rad = 0.0f;
    if ((in == NULL) || !Servo_ZeroCal_IsActive())
    {
        return;
    }

    /* 中止与故障优先：当拍即输出封波 */
    if (s_abort_req)
    {
        s_abort_req = false;
        fail_with(ZCAL_ERR_ABORTED);
        return;
    }
    if (in->fault)
    {
        fail_with(ZCAL_ERR_FAULT);
        return;
    }

    const ServoZeroCalState_t st = (ServoZeroCalState_t)s_res.state;
    if ((st >= ZCAL_ST_PREPOS_NEG) && (st <= ZCAL_ST_HOLD_POS) && !in->running)
    {
        fail_with(ZCAL_ERR_NOT_RUNNING);
        return;
    }

    s_t_ms++;
    const uint16_t abz = Servo_Enc_GetAbzCnt();

    switch (st)
    {
    case ZCAL_ST_START:
        if (in->running)
        {
            enter_state(ZCAL_ST_PREPOS_NEG);
        }
        else if (s_t_ms >= BOARD_ZCAL_START_TIMEOUT_MS)
        {
            fail_with(ZCAL_ERR_NOT_RUNNING);
        }
        break;

    case ZCAL_ST_PREPOS_NEG:
        if (s_t_ms >= BOARD_ZCAL_PREPOS_MS)
        {
            s_abz_mark = abz;
            enter_state(ZCAL_ST_RAMP_NEG);
        }
        break;

    case ZCAL_ST_RAMP_NEG:
        if (s_t_ms >= BOARD_ZCAL_RAMP_MS)
        {
            enter_state(ZCAL_ST_HOLD_NEG);
        }
        break;

    case ZCAL_ST_HOLD_NEG:
        if (hold_finished(abz))
        {
            s_lock_neg = abz;
            s_res.travel_neg = (int16_t)(abz_diff(abz, s_abz_mark) * BOARD_ENC_ABZ_DIR);
            enter_state(ZCAL_ST_PREPOS_POS);
        }
        break;

    case ZCAL_ST_PREPOS_POS:
        if (s_t_ms >= BOARD_ZCAL_PREPOS_MS)
        {
            s_abz_mark = abz;
            enter_state(ZCAL_ST_RAMP_POS);
        }
        break;

    case ZCAL_ST_RAMP_POS:
        if (s_t_ms >= BOARD_ZCAL_RAMP_MS)
        {
            enter_state(ZCAL_ST_HOLD_POS);
        }
        break;

    case ZCAL_ST_HOLD_POS:
        if (hold_finished(abz))
        {
            s_res.travel_pos = (int16_t)(abz_diff(abz, s_abz_mark) * BOARD_ENC_ABZ_DIR);
            if (finish_two_sides(abz))
            {
                s_off_ms = 0U;
                enter_state(ZCAL_ST_RELEASE);
            }
        }
        break;

    case ZCAL_ST_RELEASE:
        if (in->running)
        {
            s_off_ms = 0U;
            if (s_t_ms >= BOARD_ZCAL_START_TIMEOUT_MS)
            {
                fail_with(ZCAL_ERR_NOT_RUNNING);
            }
        }
        else
        {
            s_off_ms++;
            if (s_off_ms >= BOARD_ZCAL_RELEASE_MS)
            {
                s_sample_cnt = 0U;
                enter_state(ZCAL_ST_SAMPLE);
            }
        }
        break;

    case ZCAL_ST_SAMPLE:
        if (in->running)
        {
            /* 采样期间被外部重新开波：SPI 读数不可信 */
            fail_with(ZCAL_ERR_NOT_RUNNING);
        }
        else if ((s_t_ms % BOARD_ZCAL_SAMPLE_GAP_MS) == 0U)
        {
            uint16_t spi = 0U;
            uint16_t abz_now = 0U;
            const uint32_t snap_epoch = s_cal_epoch;
            if (!Servo_Enc_ReadAbsSnapshot(&spi, &abz_now))
            {
                if (Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending())
                {
                    fail_with(ZCAL_ERR_FAULT);
                }
                else if (BSP_Power_IsMoeEnabled())
                {
                    fail_with(ZCAL_ERR_NOT_RUNNING);
                }
                else
                {
                    fail_with(ZCAL_ERR_SPI);
                }
            }
            else if (Servo_Fault_HasAny() || BSP_Power_IsHwBreakPending())
            {
                fail_with(ZCAL_ERR_FAULT);
            }
            else
            {
                s_spi_buf[s_sample_cnt] = spi;
                s_abz_buf[s_sample_cnt] = abz_now;
                s_sample_cnt++;
                if (s_sample_cnt >= BOARD_ZCAL_SAMPLES)
                {
                    finish_samples(snap_epoch);
                }
            }
        }
        break;

    default:
        break;
    }

    fill_output(out);
}

void Servo_ZeroCal_GetResult(ServoZeroCalResult_t *out)
{
    if (out != NULL)
    {
        *out = s_res;
    }
}

bool Servo_ZeroCal_CalcOffset(const uint16_t *spi_raw,
                              const uint16_t *abz_cnt,
                              uint32_t n,
                              uint16_t abz_lock,
                              uint16_t *out_spi_lock,
                              int32_t *out_offset,
                              uint32_t *out_span)
{
    if ((spi_raw == NULL) || (abz_cnt == NULL) || (out_spi_lock == NULL) || (out_offset == NULL) ||
        (n == 0U) || (n > BOARD_ZCAL_SAMPLES) || spi_window_is_stuck_rail(spi_raw, n))
    {
        return false;
    }

    /* 1. 每帧 SPI 用同时刻 ABZ 增量折算回锁定点：dSPI = dABZ * 16 * SIGN（模 65536） */
    uint16_t comp[BOARD_ZCAL_SAMPLES];
    for (uint32_t i = 0U; i < n; i++)
    {
        const int32_t d_abz = (int32_t)abz_diff(abz_lock, abz_cnt[i]);
        const int32_t d_spi = d_abz * (int32_t)BOARD_ENC_SPI_TO_ABZ_DIV * (int32_t)BOARD_ENC_SPI_TO_ABZ_SIGN;
        comp[i] = (uint16_t)((int32_t)spi_raw[i] + d_spi);
    }

    /* 2. 跨零环形均值 */
    uint16_t mean = 0U;
    uint32_t span = 0U;
    if (!FOC_Encoder_CircularMean(comp, n, BOARD_ENC_SPI_MODULUS, &mean, &span))
    {
        return false;
    }

    /* 3. 与冷启动种子同一换算：raw_abz = (spi / 16) * SIGN mod CPR，再乘 DIR 得 total_counts 坐标下的偏移 */
    int32_t raw_abz = ((int32_t)(mean / BOARD_ENC_SPI_TO_ABZ_DIV) * (int32_t)BOARD_ENC_SPI_TO_ABZ_SIGN) % BOARD_ENC_CPR;
    if (raw_abz < 0)
    {
        raw_abz += BOARD_ENC_CPR;
    }
    int32_t offset = (raw_abz * (int32_t)BOARD_ENC_ABZ_DIR) % BOARD_ENC_CPR;
    if (offset < 0)
    {
        offset += BOARD_ENC_CPR;
    }

    *out_spi_lock = mean;
    *out_offset = offset;
    if (out_span != NULL)
    {
        *out_span = span;
    }
    return true;
}
