#include "servo_scope.h"
#include "board_cfg.h"
#include "bsp_power.h"
#include "bsp_uart.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

#define SERVO_SCOPE_UART_TIMEOUT_MS (20U)
#define SERVO_SCOPE_LINE_BUF_SIZE (128U)

#if defined(__ARMCC_VERSION)
#define SERVO_SCOPE_SLOW_FUNC __attribute__((noinline, section(".text.servo_slow")))
#else
#define SERVO_SCOPE_SLOW_FUNC
#endif
#define SERVO_SCOPE_WIN_OR_MASK                                                     \
    (SERVO_SCOPE_FLAG_FAULT_ANY | SERVO_SCOPE_FLAG_PI_SAT |                         \
     SERVO_SCOPE_FLAG_REGEN_CLAMP | SERVO_SCOPE_FLAG_GAP |                          \
     SERVO_SCOPE_FLAG_STEP_APPLIED)

// 编译器强校验：确保单帧严格等于 32 字节（兼容C99/C11）
typedef char servo_scope_frame_size_check[sizeof(ServoScopeFrame_t) == 32 ? 1 : -1];

static ServoScopeFrame_t s_frames[BOARD_SCOPE_FRAMES];
static volatile ServoScopeState_t s_state = SCOPE_IDLE;
static volatile uint32_t s_write_idx = 0U;
static volatile uint16_t s_decim = 1U;
static volatile bool s_speed_mode = false;
static uint32_t s_export_idx = 0U;
static char s_line_buf[SERVO_SCOPE_LINE_BUF_SIZE];

/* 降采样 (上一帧, 本帧] 窗内聚合状态（仅 20 kHz ISR 独占写入，Arm 时在临界区清零） */
static uint16_t s_win_ticks = 0U;
static bool s_win_has_valid = false;
static bool s_win_has_vbus = false;
static bool s_win_has_timing = false;
static bool s_win_timing_bad = false;
static bool s_win_moe_dropped = false;
static float s_win_max_vbus = 0.0f;
static uint16_t s_win_max_timing = 0U;
static uint16_t s_win_or_flags = 0U;
static ServoScopeFrame_t s_win_last_valid;

static bool scope_is_valid_decim(uint16_t decim)
{
    return (decim == 1U) || (decim == 20U) || (decim == 40U) || (decim == 80U) || (decim == 200U);
}

static void scope_reset_win(void)
{
    s_win_ticks = 0U;
    s_win_has_valid = false;
    s_win_has_vbus = false;
    s_win_has_timing = false;
    s_win_timing_bad = false;
    s_win_moe_dropped = false;
    s_win_max_vbus = 0.0f;
    s_win_max_timing = 0U;
    s_win_or_flags = 0U;
    memset(&s_win_last_valid, 0, sizeof(s_win_last_valid));
}

void Servo_Scope_Init(void)
{
    uint32_t basepri = BSP_Power_EnterCritical();
    s_state = SCOPE_IDLE;
    s_write_idx = 0U;
    s_decim = 1U;
    s_speed_mode = false;
    s_export_idx = 0U;
    scope_reset_win();
    memset(s_frames, 0, sizeof(s_frames));
    BSP_Power_MemoryBarrier();
    BSP_Power_ExitCritical(basepri);
}

bool Servo_Scope_ArmWithDecim(uint16_t decim, bool speed_mode)
{
    if (!scope_is_valid_decim(decim))
    {
        return false;
    }

    bool ok = false;
    uint32_t basepri = BSP_Power_EnterCritical();
    if (s_state == SCOPE_IDLE)
    {
        s_write_idx = 0U;
        s_export_idx = 0U;
        s_decim = decim;
        s_speed_mode = speed_mode;
        scope_reset_win();
        BSP_Power_MemoryBarrier();
        s_state = SCOPE_ARMED;
        ok = true;
    }
    BSP_Power_ExitCritical(basepri);
    return ok;
}

bool Servo_Scope_Arm(void)
{
    return Servo_Scope_ArmWithDecim(1U, false);
}

uint16_t Servo_Scope_GetDecim(void)
{
    return s_decim;
}

bool Servo_Scope_IsSpeedMode(void)
{
    return s_speed_mode;
}

void Servo_Scope_CaptureFromIsr(const ServoScopeFrame_t *frame)
{
    Servo_Scope_CaptureSampleFromIsr(frame, true);
}

SERVO_SCOPE_SLOW_FUNC void Servo_Scope_CaptureSampleFromIsr(const ServoScopeFrame_t *sample, bool sample_valid)
{
    if (sample == NULL)
    {
        return;
    }
    ServoScopeState_t st = s_state;
    if ((st != SCOPE_ARMED) && (st != SCOPE_RECORDING))
    {
        return;
    }

    const uint16_t decim = s_decim;
    const uint16_t mode_flag = s_speed_mode ? SERVO_SCOPE_FLAG_SPEED_MODE : 0U;
    uint32_t idx = s_write_idx;

    /* decim == 1 或第 0 帧（SCOPE_ARMED 首拍）：单点直接落盘，零延迟锁定起始时刻 */
    if ((decim <= 1U) || (st == SCOPE_ARMED))
    {
        ServoScopeFrame_t out = *sample;
        if (!sample_valid)
        {
            out.id_ref = 0.0f;
            out.id_meas = 0.0f;
            out.iq_meas = 0.0f;
            out.vd_req = 0.0f;
            out.vd_eff = 0.0f;
            out.vbus = NAN;
            out.timing_ticks = 0U;
            out.flags = (uint16_t)((out.flags & (uint16_t)(~SERVO_SCOPE_FLAG_TIMING_VALID)) |
                                   SERVO_SCOPE_FLAG_GAP | mode_flag);
        }
        else
        {
            out.flags = (uint16_t)(out.flags | mode_flag);
        }

        if (st == SCOPE_ARMED)
        {
            s_state = SCOPE_RECORDING;
        }
        if (idx < BOARD_SCOPE_FRAMES)
        {
            s_frames[idx] = out;
            idx++;
            s_write_idx = idx;
        }
        scope_reset_win();
        if (idx >= BOARD_SCOPE_FRAMES)
        {
            BSP_Power_MemoryBarrier();
            s_state = SCOPE_FULL;
        }
        return;
    }

    /* decim > 1 且处于 RECORDING：严格按 (上一帧, 本帧] 窗内聚合，不丢单拍母线尖峰或事件标志 */
    s_win_ticks++;
    /* MOE 按全窗逻辑与聚合，缺样拍也不得掩盖短暂封波。 */
    if ((sample->flags & SERVO_SCOPE_FLAG_MOE_ENABLED) == 0U)
    {
        s_win_moe_dropped = true;
    }
    if (!sample_valid)
    {
        s_win_or_flags = (uint16_t)(s_win_or_flags | SERVO_SCOPE_FLAG_GAP |
                                    (sample->flags & SERVO_SCOPE_WIN_OR_MASK));
    }
    else
    {
        s_win_last_valid = *sample;
        s_win_has_valid = true;
        if (isfinite(sample->vbus) && (!s_win_has_vbus || (sample->vbus > s_win_max_vbus)))
        {
            s_win_max_vbus = sample->vbus;
            s_win_has_vbus = true;
        }
        if ((sample->flags & SERVO_SCOPE_FLAG_TIMING_VALID) != 0U)
        {
            if (!s_win_has_timing || (sample->timing_ticks > s_win_max_timing))
            {
                s_win_max_timing = sample->timing_ticks;
                s_win_has_timing = true;
            }
        }
        else if ((sample->flags & SERVO_SCOPE_FLAG_MOE_ENABLED) != 0U)
        {
            /* 开波态窗内只要有任意 1 拍测时失效/超时，整窗禁止标 TIMING_VALID 以防被其余正常拍掩盖 */
            s_win_timing_bad = true;
        }
        s_win_or_flags = (uint16_t)(s_win_or_flags | (sample->flags & SERVO_SCOPE_WIN_OR_MASK));
    }

    if (s_win_ticks < decim)
    {
        return;
    }

    ServoScopeFrame_t out;
    memset(&out, 0, sizeof(out));
    out.seq = sample->seq;
    if (s_win_has_valid)
    {
        out.id_ref = s_win_last_valid.id_ref;
        out.id_meas = s_win_last_valid.id_meas;
        out.iq_meas = s_win_last_valid.iq_meas;
        out.vd_req = s_win_last_valid.vd_req;
        out.vd_eff = s_win_last_valid.vd_eff;
        out.vbus = s_win_has_vbus ? s_win_max_vbus : NAN;
        out.timing_ticks = s_win_has_timing ? s_win_max_timing : 0U;
        const bool moe_continuous = !s_win_moe_dropped &&
                                    ((s_win_last_valid.flags & SERVO_SCOPE_FLAG_MOE_ENABLED) != 0U);
        out.flags = (uint16_t)((moe_continuous ? SERVO_SCOPE_FLAG_MOE_ENABLED : 0U) |
                               ((s_win_has_timing && !s_win_timing_bad) ? SERVO_SCOPE_FLAG_TIMING_VALID : 0U) |
                               s_win_or_flags | mode_flag);
    }
    else
    {
        /* 整窗无有效样本：绝不伪造 0 V，显式填 NAN 并置 GAP */
        out.vbus = NAN;
        out.timing_ticks = 0U;
        out.flags = (uint16_t)(s_win_or_flags | SERVO_SCOPE_FLAG_GAP | mode_flag);
    }

    if (idx < BOARD_SCOPE_FRAMES)
    {
        s_frames[idx] = out;
        idx++;
        s_write_idx = idx;
    }
    scope_reset_win();

    if (idx >= BOARD_SCOPE_FRAMES)
    {
        // 先落盘全部帧数据，再向主循环发布 SCOPE_FULL
        BSP_Power_MemoryBarrier();
        s_state = SCOPE_FULL;
    }
}
bool Servo_Scope_StartExport(void)
{
    /* 安全硬门禁：仅在录满且 MOE = 0 封波安全态下允许启动导出 */
    if ((s_state != SCOPE_FULL) || BSP_Power_IsMoeEnabled())
    {
        return false;
    }

    /* 配对 ISR 发布的 DMB，保证读取到完整的 256 帧数据 */
    BSP_Power_MemoryBarrier();
    s_export_idx = 0U;
    s_state = SCOPE_EXPORTING;

    static const char header[] = "seq,id_ref,id_meas,iq_meas,vd_req,vd_eff,vbus,timing_ticks,flags\r\n";
    if (!BSP_Uart_WriteBlocking((const uint8_t *)header,
                                (uint32_t)(sizeof(header) - 1U),
                                SERVO_SCOPE_UART_TIMEOUT_MS))
    {
        s_state = SCOPE_FULL;
        return false;
    }
    return true;
}

bool Servo_Scope_PollExport(bool *out_finished)
{
    if (s_state != SCOPE_EXPORTING)
    {
        if (out_finished != NULL)
        {
            *out_finished = false;
        }
        return false;
    }

    /* 每行发送前复核 MOE = 0，若异常开波立即中止导出 */
    if (BSP_Power_IsMoeEnabled())
    {
        s_state = SCOPE_FULL;
        if (out_finished != NULL)
        {
            *out_finished = true;
        }
        return false;
    }

    if (s_export_idx < BOARD_SCOPE_FRAMES)
    {
        const ServoScopeFrame_t *f = &s_frames[s_export_idx];
        int n = snprintf(s_line_buf,
                         sizeof(s_line_buf),
                         "%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%u,%u\r\n",
                         (unsigned long)f->seq,
                         (double)f->id_ref,
                         (double)f->id_meas,
                         (double)f->iq_meas,
                         (double)f->vd_req,
                         (double)f->vd_eff,
                         (double)f->vbus,
                         (unsigned int)f->timing_ticks,
                         (unsigned int)f->flags);
        if ((n <= 0) || ((size_t)n >= sizeof(s_line_buf)) ||
            !BSP_Uart_WriteBlocking((const uint8_t *)s_line_buf,
                                    (uint32_t)n,
                                    SERVO_SCOPE_UART_TIMEOUT_MS))
        {
            s_state = SCOPE_FULL;
            if (out_finished != NULL)
            {
                *out_finished = true;
            }
            return false;
        }
        s_export_idx++;
    }

    if (s_export_idx >= BOARD_SCOPE_FRAMES)
    {
        /* 导出完成回 IDLE 等待下次 Arm */
        s_state = SCOPE_IDLE;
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

ServoScopeState_t Servo_Scope_GetState(void)
{
    return s_state;
}

void Servo_Scope_GetSnapshot(ServoScopeState_t *out_state, uint32_t *out_count)
{
    uint32_t basepri = BSP_Power_EnterCritical();
    ServoScopeState_t st = s_state;
    uint32_t cnt = s_write_idx;
    BSP_Power_ExitCritical(basepri);

    if (out_state != NULL)
    {
        *out_state = st;
    }
    if (out_count != NULL)
    {
        *out_count = cnt;
    }
}
