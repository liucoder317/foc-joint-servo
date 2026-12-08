#include "servo_scope.h"
#include "board_cfg.h"
#include "bsp_power.h"
#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>
#include <stdio.h>

#define SERVO_SCOPE_UART_TIMEOUT_MS (20U)
#define SERVO_SCOPE_LINE_BUF_SIZE (128U)

// 编译器强校验：确保单帧严格等于 32 字节（兼容C99/C11）
typedef char servo_scope_frame_size_check[sizeof(ServoScopeFrame_t) == 32 ? 1 : -1];

static ServoScopeFrame_t s_frames[BOARD_SCOPE_FRAMES];
static volatile ServoScopeState_t s_state = SCOPE_IDLE;
static volatile uint32_t s_write_idx = 0U;
static uint32_t s_export_idx = 0U;
static char s_line_buf[SERVO_SCOPE_LINE_BUF_SIZE];

void Servo_Scope_Init(void)
{
    uint32_t basepri = BSP_Power_EnterCritical();
    s_state = SCOPE_IDLE;
    s_write_idx = 0U;
    s_export_idx = 0U;
    memset(s_frames, 0, sizeof(s_frames));
    BSP_Power_MemoryBarrier();
    BSP_Power_ExitCritical(basepri);
}

bool Servo_Scope_Arm(void)
{
    bool ok = false;
    uint32_t basepri = BSP_Power_EnterCritical();
    if (s_state == SCOPE_IDLE)
    {
        s_write_idx = 0U;
        s_export_idx = 0U;
        BSP_Power_MemoryBarrier();
        s_state = SCOPE_ARMED;
        ok = true;
    }
    BSP_Power_ExitCritical(basepri);
    return ok;
}

void Servo_Scope_CaptureFromIsr(const ServoScopeFrame_t *frame)
{
    if (frame == NULL)
    {
        return;
    }
    ServoScopeState_t st = s_state;
    if ((st != SCOPE_ARMED) && (st != SCOPE_RECORDING))
    {
        return;
    }

    if (st == SCOPE_ARMED)
    {
        s_state = SCOPE_RECORDING;
    }
    uint32_t idx = s_write_idx;
    if (idx < BOARD_SCOPE_FRAMES)
    {
        s_frames[idx] = *frame;
        idx++;

        s_write_idx = idx;
    }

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
