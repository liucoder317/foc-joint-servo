#include "mock_bsp.h"
#include "board_cfg.h"
#include "bsp_can.h"
#include "motion_can_proto.h"
#include "servo_app.h"
#include "servo_fault.h"

#include <math.h>
#include <string.h>

MockBspState_t g_mock_bsp;

static uint32_t s_auto_adc_subtick = 0U;
static uint32_t s_get_tick_spin_cnt = 0U;
static uint32_t s_last_polled_tick = 0U;
static bool s_in_get_tick = false;
static uint32_t s_basepri_depth = 0U;

void MockBsp_Reset(void)
{
    memset(&g_mock_bsp, 0, sizeof(g_mock_bsp));
    g_mock_bsp.init_analog_ok = true;
    g_mock_bsp.can_init_ok = true;
    g_mock_bsp.hw_ocp_status = BSP_HW_OCP_OK;
    g_mock_bsp.uev_status = BSP_WAIT_UEV_OK;
    g_mock_bsp.moe_status = BSP_MOE_OK;
    g_mock_bsp.read_injected_ok = true;
    g_mock_bsp.timing_valid = true;
    g_mock_bsp.timing_ticks = 2800U;
    g_mock_bsp.uart_ok = true;
    g_mock_bsp.stack_size_bytes = 2048U;
    g_mock_bsp.stack_used_peak_bytes = 512U;
    g_mock_bsp.enc_init_ok = true;
    g_mock_bsp.enc_spi_ok = true;

    g_mock_bsp.adc_raw[0] = 2048U;
    g_mock_bsp.adc_raw[1] = 2048U;
    g_mock_bsp.adc_raw[2] = 2048U;
    MockBsp_SetVbusVolts(24.0f);

    g_mock_bsp.last_duty[0] = 0.5f;
    g_mock_bsp.last_duty[1] = 0.5f;
    g_mock_bsp.last_duty[2] = 0.5f;

    s_auto_adc_subtick = 0U;
    s_get_tick_spin_cnt = 0U;
    s_last_polled_tick = 0U;
    s_in_get_tick = false;
    s_basepri_depth = 0U;
}

bool BSP_Can_Init(void)
{
    g_mock_bsp.can_init_count++;
    g_mock_bsp.can_count = 0U;
    g_mock_bsp.can_head = 0U;
    g_mock_bsp.can_order = 0U;
    g_mock_bsp.can_drops = 0U;
    g_mock_bsp.can_events = (BspCan_Events_t){0};
    return g_mock_bsp.can_init_ok;
}

bool MockBsp_CanRx(BspCan_Frame_t frame)
{
    if (!g_mock_bsp.can_init_ok || (g_mock_bsp.can_init_count == 0U))
    {
        return false;
    }
    frame.rx_order_seq = ++g_mock_bsp.can_order;
    if (frame.id == MOTION_CAN_ID_ESTOP)
    {
        MotionCan_EstopFrame_t cmd;
        if (MotionCan_DecodeEstop(frame.data, frame.dlc, &cmd) != MOTION_CAN_OK)
        {
            return false;
        }
        g_mock_bsp.can_estop_active = (cmd.cmd == MOTION_CAN_ESTOP_LATCH);
        BspCan_SafetyEvent_t *slot = g_mock_bsp.can_estop_active
                                         ? &g_mock_bsp.can_events.estop : &g_mock_bsp.can_events.safe_disable;
        *slot = (BspCan_SafetyEvent_t){.pending = true, .src_node = cmd.src_node, .rx_order_seq = frame.rx_order_seq};
        return true;
    }
    if (g_mock_bsp.can_count == BSP_CAN_RX_CAPACITY)
    {
        g_mock_bsp.can_drops++;
        return false;
    }
    const uint32_t idx = (g_mock_bsp.can_head + g_mock_bsp.can_count) % BSP_CAN_RX_CAPACITY;
    g_mock_bsp.can_rx[idx] = frame;
    g_mock_bsp.can_count++;
    return true;
}

BspCan_Events_t BSP_Can_TakeEvents(void)
{
    const BspCan_Events_t events = g_mock_bsp.can_events;
    g_mock_bsp.can_events = (BspCan_Events_t){0};
    if (g_mock_bsp.can_take_hook != NULL)
    {
        void (*hook)(void) = g_mock_bsp.can_take_hook;
        g_mock_bsp.can_take_hook = NULL;
        hook();
    }
    return events;
}

bool BSP_Can_RxLossPendingLocked(void)
{
    return g_mock_bsp.can_events.rf0l || g_mock_bsp.can_rf0l_pending;
}

bool BSP_Can_HasPendingSafety(void)
{
    if (g_mock_bsp.can_pending_hook != NULL) g_mock_bsp.can_pending_hook();
    const BspCan_Events_t *events = &g_mock_bsp.can_events;
    return !g_mock_bsp.can_init_ok || (g_mock_bsp.can_init_count == 0U) ||
           g_mock_bsp.can_rx_fifo_pending || g_mock_bsp.can_rx_irq_pending || g_mock_bsp.can_rf0l_pending ||
           events->rf0l || events->estop.pending || events->safe_disable.pending || events->bus_off ||
           g_mock_bsp.can_bus_off || g_mock_bsp.can_estop_active;
}

bool BSP_Can_IsEstopActive(void)
{
    return g_mock_bsp.can_estop_active;
}

bool BSP_Can_IsBusOff(void)
{
    return g_mock_bsp.can_bus_off;
}

void BSP_Can_RequestRecovery(void)
{
    g_mock_bsp.can_recoveries++;
}

uint32_t BSP_Can_GetRxOrder(void)
{
    return g_mock_bsp.can_order;
}

bool BSP_Can_TryPopRx(BspCan_Frame_t *out)
{
    if (g_mock_bsp.can_count == 0U)
    {
        return false;
    }
    *out = g_mock_bsp.can_rx[g_mock_bsp.can_head];
    g_mock_bsp.can_head = (g_mock_bsp.can_head + 1U) % BSP_CAN_RX_CAPACITY;
    g_mock_bsp.can_count--;
    if (g_mock_bsp.can_pop_hook != NULL)
    {
        void (*hook)(void) = g_mock_bsp.can_pop_hook;
        g_mock_bsp.can_pop_hook = NULL;
        hook();
    }
    return true;
}

bool BSP_Can_TrySend(const BspCan_Frame_t *frame)
{
    if (!g_mock_bsp.can_init_ok || (g_mock_bsp.can_init_count == 0U) ||
        g_mock_bsp.can_tx_busy || g_mock_bsp.can_bus_off)
    {
        return false;
    }
    if (frame->id == MOTION_CAN_ID_EMCY_FOC)
    {
        g_mock_bsp.can_emcy = *frame;
        g_mock_bsp.can_emcy_count++;
        return true;
    }
    if (frame->id == MOTION_CAN_ID_TPDO1_FOC)
    {
        g_mock_bsp.can_feedback = *frame;
        g_mock_bsp.can_feedback_count++;
        return true;
    }
    return false;
}

void MockBsp_SetVbusVolts(float vbus_v)
{
    float raw_f = vbus_v / BOARD_VBUS_PER_LSB;
    if (!isfinite(raw_f) || (raw_f < 0.0f))
    {
        g_mock_bsp.vbus_raw = 0U;
        return;
    }
    if (raw_f > 4095.0f)
    {
        g_mock_bsp.vbus_raw = 4095U;
        return;
    }
    g_mock_bsp.vbus_raw = (uint16_t)(raw_f + 0.5f);
}

void MockBsp_SetPhaseCurrentRaw(uint16_t u_raw, uint16_t v_raw, uint16_t w_raw)
{
    g_mock_bsp.adc_raw[0] = u_raw;
    g_mock_bsp.adc_raw[1] = v_raw;
    g_mock_bsp.adc_raw[2] = w_raw;
}

void MockBsp_SetTickMs(uint32_t tick_ms)
{
    g_mock_bsp.tick_ms = tick_ms;
    s_get_tick_spin_cnt = 0U;
}

void MockBsp_AdvanceMs(uint32_t delta_ms)
{
    g_mock_bsp.tick_ms += delta_ms;
    s_get_tick_spin_cnt = 0U;
}

bool BSP_Power_InitAnalog(void)
{
    return g_mock_bsp.init_analog_ok;
}

BspHwOcpStatus_t BSP_Power_EnableHwOcp(float w_offset_lsb, float ocp_a, uint16_t *out_dac_code)
{
    float code_f = w_offset_lsb + (ocp_a / BOARD_I_PER_LSB);
    if (code_f < 0.0f)
    {
        code_f = 0.0f;
    }
    else if (code_f > 4095.0f)
    {
        code_f = 4095.0f;
    }
    if (out_dac_code != NULL)
    {
        *out_dac_code = (uint16_t)(code_f + 0.5f);
    }
    return g_mock_bsp.hw_ocp_status;
}

void BSP_Power_DisableBreakIT(void)
{
    g_mock_bsp.disable_break_it_cnt++;
}

void BSP_Power_SetDuty(float du, float dv, float dw)
{
    g_mock_bsp.last_duty[0] = du;
    g_mock_bsp.last_duty[1] = dv;
    g_mock_bsp.last_duty[2] = dw;
    g_mock_bsp.set_duty_cnt++;
    if (g_mock_bsp.set_duty_hook != NULL)
    {
        void (*hook)(void) = g_mock_bsp.set_duty_hook;
        g_mock_bsp.set_duty_hook = NULL;
        hook();
    }
}

void BSP_Power_PreparePwm(void)
{
    g_mock_bsp.prepare_pwm_cnt++;
}

BspEnableMoeStatus_t BSP_Power_RequestMoe(void)
{
    g_mock_bsp.request_moe_cnt++;
    g_mock_bsp.request_moe_under_primask = (g_mock_bsp.primask_depth > 0U);
    if (g_mock_bsp.moe_status == BSP_MOE_TRIPPED)
    {
        g_mock_bsp.moe_enabled = false;
        return BSP_MOE_TRIPPED;
    }
    g_mock_bsp.moe_enabled = true;
    g_mock_bsp.moe_ever_enabled = true;
    return BSP_MOE_OK;
}

BspEnableMoeStatus_t BSP_Power_WaitMoeReady(void)
{
    g_mock_bsp.wait_moe_ready_cnt++;
    if (g_mock_bsp.inject_break_on_wait_moe_ready)
    {
        /* 模拟 BASEPRI 临界区放行优先级 0 Break：WaitMoeReady 轮询期间被 Break 抢占并清 MOE */
        g_mock_bsp.inject_break_on_wait_moe_ready = false;
        Servo_App_OnBreakIrq();
        return BSP_MOE_TIMEOUT;
    }
    if (g_mock_bsp.moe_status != BSP_MOE_OK)
    {
        g_mock_bsp.moe_enabled = false;
    }
    return g_mock_bsp.moe_status;
}

void BSP_Power_EmergencyDisablePwm(void)
{
    g_mock_bsp.moe_enabled = false;
    g_mock_bsp.emergency_disable_cnt++;
}

bool BSP_Power_ReadInjectedRaw(uint16_t i_raw[3], uint16_t *vbus_raw)
{
    if (!g_mock_bsp.read_injected_ok)
    {
        return false;
    }
    if (i_raw != NULL)
    {
        i_raw[0] = g_mock_bsp.adc_raw[0];
        i_raw[1] = g_mock_bsp.adc_raw[1];
        i_raw[2] = g_mock_bsp.adc_raw[2];
    }
    if (vbus_raw != NULL)
    {
        *vbus_raw = g_mock_bsp.vbus_raw;
    }
    return true;
}

void BSP_Power_SetFaultLed(bool on)
{
    g_mock_bsp.fault_led = on;
}

void BSP_Power_ToggleHeartbeatLed(void)
{
    g_mock_bsp.heartbeat_toggle_cnt++;
}

void BSP_Power_SetDebugPin(bool high)
{
    g_mock_bsp.debug_pin = high;
}

uint32_t BSP_Power_GetTickMs(void)
{
    if (!s_in_get_tick && (s_basepri_depth == 0U) && (g_mock_bsp.primask_depth == 0U))
    {
        s_in_get_tick = true;
        if (g_mock_bsp.auto_adc_on_tick)
        {
            if (g_mock_bsp.enc_abz_step_per_adc != 0)
            {
                g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + (uint16_t)g_mock_bsp.enc_abz_step_per_adc);
            }
            Servo_App_OnAdcIrq();
            if (!g_mock_bsp.enc_cycles_frozen)
            {
                g_mock_bsp.enc_cycles += (BOARD_ENC_CYCLES_PER_MS / 20U);
            }
            s_auto_adc_subtick++;
            if ((s_auto_adc_subtick % 20U) == 0U)
            {
                g_mock_bsp.tick_ms++;
            }
        }
        else if (g_mock_bsp.tick_step_on_get > 0U)
        {
            g_mock_bsp.tick_ms += g_mock_bsp.tick_step_on_get;
            s_get_tick_spin_cnt = 0U;
        }
        else
        {
            /* 防止主机单测在 auto_adc_on_tick=false 时死等 adc_irq_cnt 造成进程卡死 */
            if (g_mock_bsp.tick_ms == s_last_polled_tick)
            {
                s_get_tick_spin_cnt++;
                if (s_get_tick_spin_cnt >= 10000U)
                {
                    g_mock_bsp.tick_ms += 1U;
                    s_get_tick_spin_cnt = 0U;
                }
            }
            else
            {
                s_last_polled_tick = g_mock_bsp.tick_ms;
                s_get_tick_spin_cnt = 0U;
            }
        }
        s_in_get_tick = false;
    }
    return g_mock_bsp.tick_ms;
}

uint32_t BSP_Power_EnterCritical(void)
{
    g_mock_bsp.critical_enter_cnt++;
    s_basepri_depth++;
    if (g_mock_bsp.inject_break_on_enter_critical)
    {
        /* 模拟进 BASEPRI 临界区后、进入 PRIMASK 置 MOE 之前瞬间被优先级 0 Break 抢占 */
        g_mock_bsp.inject_break_on_enter_critical = false;
        Servo_App_OnBreakIrq();
    }
    return 0U;
}

void BSP_Power_ExitCritical(uint32_t saved_basepri)
{
    (void)saved_basepri;
    if (s_basepri_depth > 0U)
    {
        s_basepri_depth--;
    }
    g_mock_bsp.critical_exit_cnt++;
    if ((s_basepri_depth == 0U) && (g_mock_bsp.primask_depth == 0U) &&
        (g_mock_bsp.exit_critical_hook != NULL))
    {
        void (*hook)(void) = g_mock_bsp.exit_critical_hook;
        g_mock_bsp.exit_critical_hook = NULL;
        hook();
    }
}

uint32_t BSP_Power_EnterFaultCritical(void)
{
    if (g_mock_bsp.inject_fault_before_primask != 0U)
    {
        const uint32_t fault = g_mock_bsp.inject_fault_before_primask;
        g_mock_bsp.inject_fault_before_primask = 0U;
        Servo_Fault_Latch(fault);
    }
    if (g_mock_bsp.inject_break_before_fault_critical)
    {
        /* 模拟进入 PRIMASK 原子交接前的最后窗口被优先级 0 Break 抢占 */
        g_mock_bsp.inject_break_before_fault_critical = false;
        Servo_App_OnBreakIrq();
    }
    g_mock_bsp.fault_critical_enter_cnt++;
    g_mock_bsp.primask_depth++;
    return 0U;
}

void BSP_Power_ExitFaultCritical(uint32_t saved_primask)
{
    (void)saved_primask;
    if (g_mock_bsp.primask_depth > 0U)
    {
        g_mock_bsp.primask_depth--;
    }
    g_mock_bsp.fault_critical_exit_cnt++;
    if ((g_mock_bsp.primask_depth == 0U) && (g_mock_bsp.fault_unlock_hook != NULL))
    {
        g_mock_bsp.fault_unlock_hook();
    }
    if (g_mock_bsp.inject_hw_break_pending_on_exit_fault_critical)
    {
        /* 模拟硬件 BIF/COMP 已置位但 Break ISR 尚未执行（软件故障位仍为 0） */
        g_mock_bsp.inject_hw_break_pending_on_exit_fault_critical = false;
        g_mock_bsp.hw_break_pending = true;
    }
    if (g_mock_bsp.inject_break_on_exit_fault_critical)
    {
        /* 模拟 PRIMASK 解锁瞬间立即响应已挂起的优先级 0 Break 中断 */
        g_mock_bsp.inject_break_on_exit_fault_critical = false;
        Servo_App_OnBreakIrq();
    }
}

BspWaitUevStatus_t BSP_Power_WaitUpdateEvent(uint32_t timeout_ms)
{
    (void)timeout_ms;
    g_mock_bsp.wait_uev_cnt++;
    return g_mock_bsp.uev_status;
}

bool BSP_Power_IsMoeEnabled(void)
{
    return g_mock_bsp.moe_enabled;
}

bool BSP_Power_IsHwBreakPending(void)
{
    g_mock_bsp.break_checked_under_primask |= (g_mock_bsp.primask_depth != 0U);
    return g_mock_bsp.hw_break_pending;
}

bool BSP_Power_ReadTimingFromTrigger(uint32_t *out_ticks)
{
    if (!g_mock_bsp.timing_valid)
    {
        return false;
    }
    if (out_ticks != NULL)
    {
        *out_ticks = g_mock_bsp.timing_ticks;
    }
    return true;
}

void BSP_Power_MemoryBarrier(void)
{
    g_mock_bsp.barrier_cnt++;
    if (g_mock_bsp.barrier_hook != NULL && g_mock_bsp.primask_depth == 0U)
    {
        g_mock_bsp.barrier_hook();
    }
}

uint32_t BSP_Power_GetStackSizeBytes(void)
{
    return g_mock_bsp.stack_size_bytes;
}

uint32_t BSP_Power_GetStackUsedPeakBytes(void)
{
    return g_mock_bsp.stack_used_peak_bytes;
}

bool BSP_Uart_WriteBlocking(const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    (void)timeout_ms;
    if (g_mock_bsp.uart_write_hook != NULL)
    {
        void (*hook)(void) = g_mock_bsp.uart_write_hook;
        g_mock_bsp.uart_write_hook = NULL;
        hook();
    }
    if (!g_mock_bsp.uart_ok)
    {
        return false;
    }
    if ((data == NULL) && (len > 0U))
    {
        return false;
    }
    if ((g_mock_bsp.inject_break_on_uart_line > 0U) &&
        ((g_mock_bsp.uart_lines + 1U) == g_mock_bsp.inject_break_on_uart_line))
    {
        /* 模拟阻塞发送该行串口数据期间被优先级 0 Break 抢占 */
        g_mock_bsp.inject_break_on_uart_line = 0U;
        Servo_App_OnBreakIrq();
    }
    for (uint32_t i = 0U; i < len; i++)
    {
        char ch = (char)data[i];
        if (g_mock_bsp.uart_len < (MOCK_UART_BUF_SIZE - 1U))
        {
            g_mock_bsp.uart_buf[g_mock_bsp.uart_len++] = ch;
            g_mock_bsp.uart_buf[g_mock_bsp.uart_len] = '\0';
        }
        if (ch == '\n')
        {
            g_mock_bsp.uart_lines++;
        }
    }
    return true;
}

bool BSP_Encoder_Init(void)
{
    return g_mock_bsp.enc_init_ok;
}

uint16_t BSP_Encoder_ReadAbzCnt(void)
{
    return g_mock_bsp.enc_abz_cnt;
}

void BSP_Encoder_WriteAbzCnt(uint16_t cnt)
{
    g_mock_bsp.enc_abz_cnt = cnt;
}

bool BSP_Encoder_ReadZPin(void)
{
    return g_mock_bsp.enc_z_pin;
}

bool BSP_Encoder_ReadSpiRaw(uint16_t *out_raw, uint32_t timeout_us)
{
    (void)timeout_us;
    g_mock_bsp.enc_spi_read_cnt++;
    if (g_mock_bsp.moe_enabled)
    {
        g_mock_bsp.enc_spi_called_while_moe = true;
    }
    if (!g_mock_bsp.enc_spi_ok || g_mock_bsp.enc_cycles_frozen || (out_raw == NULL))
    {
        return false;
    }
    if ((g_mock_bsp.enc_spi_seq != NULL) && (g_mock_bsp.enc_spi_seq_idx < g_mock_bsp.enc_spi_seq_len))
    {
        *out_raw = g_mock_bsp.enc_spi_seq[g_mock_bsp.enc_spi_seq_idx++];
    }
    else
    {
        *out_raw = g_mock_bsp.enc_spi_raw;
    }
    if (g_mock_bsp.enc_spi_ts_cnt < 32U)
    {
        g_mock_bsp.enc_spi_timestamps[g_mock_bsp.enc_spi_ts_cnt++] = g_mock_bsp.enc_cycles;
    }
    if ((g_mock_bsp.enc_spi_delay_cycles > 0U) &&
        (g_mock_bsp.enc_spi_read_cnt == g_mock_bsp.enc_spi_delay_after_idx))
    {
        g_mock_bsp.enc_cycles += g_mock_bsp.enc_spi_delay_cycles;
    }
    if ((g_mock_bsp.enc_freeze_after_spi_reads > 0U) &&
        (g_mock_bsp.enc_spi_read_cnt >= g_mock_bsp.enc_freeze_after_spi_reads))
    {
        g_mock_bsp.enc_cycles_frozen = true;
    }
    if (g_mock_bsp.inject_break_on_next_spi_read)
    {
        g_mock_bsp.inject_break_on_next_spi_read = false;
        Servo_App_OnBreakIrq();
    }
    return true;
}

uint32_t BSP_Encoder_GetCycles(void)
{
    if (!g_mock_bsp.enc_cycles_frozen)
    {
        if (g_mock_bsp.enc_cycles_step_on_read > 0U)
        {
            g_mock_bsp.enc_cycles += g_mock_bsp.enc_cycles_step_on_read;
        }
        /* PB9 为高表示已在 ADC ISR 内，读取 DWT 不能重入同一中断。 */
        else if (g_mock_bsp.auto_adc_on_tick && !g_mock_bsp.debug_pin &&
                 (g_mock_bsp.primask_depth == 0U) && (s_basepri_depth == 0U))
        {
            (void)BSP_Power_GetTickMs();
        }
    }
    return g_mock_bsp.enc_cycles;
}
