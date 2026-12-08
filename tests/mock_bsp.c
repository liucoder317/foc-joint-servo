#include "mock_bsp.h"
#include "board_cfg.h"
#include "servo_app.h"

#include <math.h>
#include <string.h>

MockBspState_t g_mock_bsp;

static uint32_t s_auto_adc_subtick = 0U;
static uint32_t s_get_tick_spin_cnt = 0U;
static uint32_t s_last_polled_tick = 0U;
static bool s_in_get_tick = false;

void MockBsp_Reset(void)
{
    memset(&g_mock_bsp, 0, sizeof(g_mock_bsp));
    g_mock_bsp.init_analog_ok = true;
    g_mock_bsp.hw_ocp_status = BSP_HW_OCP_OK;
    g_mock_bsp.uev_status = BSP_WAIT_UEV_OK;
    g_mock_bsp.moe_status = BSP_MOE_OK;
    g_mock_bsp.read_injected_ok = true;
    g_mock_bsp.timing_valid = true;
    g_mock_bsp.timing_ticks = 2800U;
    g_mock_bsp.uart_ok = true;
    g_mock_bsp.stack_size_bytes = 2048U;
    g_mock_bsp.stack_used_peak_bytes = 512U;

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
}

void BSP_Power_PreparePwm(void)
{
    g_mock_bsp.prepare_pwm_cnt++;
}

BspEnableMoeStatus_t BSP_Power_TryEnableMoe(void)
{
    g_mock_bsp.try_enable_moe_cnt++;
    if (g_mock_bsp.moe_status == BSP_MOE_OK)
    {
        g_mock_bsp.moe_enabled = true;
    }
    else
    {
        g_mock_bsp.moe_enabled = false;
    }
    if (g_mock_bsp.inject_break_on_try_enable_moe)
    {
        /* 模拟 BASEPRI 临界区放行优先级 0 Break：TryEnableMoe 返回瞬间被 Break 抢占 */
        g_mock_bsp.inject_break_on_try_enable_moe = false;
        Servo_App_OnBreakIrq();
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
    if (!s_in_get_tick)
    {
        s_in_get_tick = true;
        if (g_mock_bsp.auto_adc_on_tick)
        {
            Servo_App_OnAdcIrq();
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
    return 0U;
}

void BSP_Power_ExitCritical(uint32_t saved_basepri)
{
    (void)saved_basepri;
    g_mock_bsp.critical_exit_cnt++;
}

uint32_t BSP_Power_EnterFaultCritical(void)
{
    g_mock_bsp.fault_critical_enter_cnt++;
    return 0U;
}

void BSP_Power_ExitFaultCritical(uint32_t saved_primask)
{
    (void)saved_primask;
    g_mock_bsp.fault_critical_exit_cnt++;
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
    if (!g_mock_bsp.uart_ok)
    {
        return false;
    }
    if ((data == NULL) && (len > 0U))
    {
        return false;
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
