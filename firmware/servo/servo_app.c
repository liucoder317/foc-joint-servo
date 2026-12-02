#include "servo_app.h"
#include "board_cfg.h"
#include "bsp_power.h"
#include "servo_fault.h"
#include "servo_openloop.h"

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

static void sync_fault_telemetry(void)
{
    uint32_t primask = BSP_Power_EnterCritical();
    uint32_t mask = Servo_Fault_GetMask();
    uint32_t first = Servo_Fault_GetFirst();
    g_servo.fault_mask = mask;
    g_servo.first_fault = first;
    if (mask != SERVO_FAULT_NONE)
    {
        g_servo.state = SERVO_STATE_FAULT;
    }
    BSP_Power_ExitCritical(primask);
}

void Servo_App_Init(void)
{
    Servo_Fault_Init();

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
            uint32_t primask = BSP_Power_EnterCritical();
            sample[0] = g_servo.adc_raw[0];
            sample[1] = g_servo.adc_raw[1];
            sample[2] = g_servo.adc_raw[2];
            BSP_Power_ExitCritical(primask);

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

    /* 4. 首次开波前确认有新鲜有效采样且母线电压在安全范围内 */
    if (!Servo_Fault_HasAny())
    {
        uint32_t last = g_servo.adc_irq_cnt;
        uint32_t t0 = BSP_Power_GetTickMs();
        while (g_servo.adc_irq_cnt == last)
        {
            if ((BSP_Power_GetTickMs() - t0) > BOARD_VBUS_FAULT_CNT)
            {
                Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
                break;
            }
        }
    }

    if (!Servo_Fault_HasAny())
    {
        float v_init = (float)g_servo.vbus_raw * BOARD_VBUS_PER_LSB;
        g_servo.vbus_v = v_init;
        s_vbus_inited = true;

        if (v_init > BOARD_VBUS_OVP_V)
        {
            Servo_Fault_Latch(SERVO_FAULT_OVP);
        }
        else if (v_init < BOARD_VBUS_UVP_V)
        {
            Servo_Fault_Latch(SERVO_FAULT_UVP);
        }
    }

    /* 5. 在 MOE=0 下准备占空比与 6 路输出通道，再于单次短临界区内原子校验并唯一一次置 MOE=1 */
    if (!Servo_Fault_HasAny())
    {
        BSP_Power_SetDuty(0.5f, 0.5f, 0.5f);
        BSP_Power_PreparePwm();
    }

    uint32_t primask = BSP_Power_EnterCritical();
    if (!Servo_Fault_HasAny())
    {
        if (!BSP_Power_TryEnableMoe())
        {
            Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
        }
    }
    else
    {
        BSP_Power_EmergencyDisablePwm();
    }
    g_servo.state = Servo_Fault_HasAny() ? SERVO_STATE_FAULT : SERVO_STATE_RUNNING;
    g_servo.fault_mask = Servo_Fault_GetMask();
    g_servo.first_fault = Servo_Fault_GetFirst();
    BSP_Power_ExitCritical(primask);

    s_tick_led = BSP_Power_GetTickMs();
    s_tick_1ms = s_tick_led;
    s_last_adc_irq_cnt = g_servo.adc_irq_cnt;
}

void Servo_App_OnAdcIrq(void)
{
    uint16_t raw[3];
    uint16_t vbus_raw = 0U;
    float i_now[3];

    BSP_Power_SetDebugPin(true);

    if (!BSP_Power_ReadInjectedRaw(raw, &vbus_raw))
    {
        BSP_Power_SetDebugPin(false);
        return;
    }

    g_servo.adc_raw[0] = raw[0];
    g_servo.adc_raw[1] = raw[1];
    g_servo.adc_raw[2] = raw[2];
    g_servo.vbus_raw = vbus_raw;

    i_now[0] = ((float)raw[0] - g_servo.adc_offset[0]) * BOARD_I_PER_LSB;
    i_now[1] = ((float)raw[1] - g_servo.adc_offset[1]) * BOARD_I_PER_LSB;
    i_now[2] = ((float)raw[2] - g_servo.adc_offset[2]) * BOARD_I_PER_LSB;
    g_servo.i_abc[0] = i_now[0];
    g_servo.i_abc[1] = i_now[1];
    g_servo.i_abc[2] = i_now[2];

    if (s_calib_done)
    {
        Servo_Fault_CheckSwOcp(i_now);
    }

    if (Servo_Fault_HasAny())
    {
        sync_fault_telemetry();
    }
    else if (s_calib_done && (g_servo.state == SERVO_STATE_RUNNING))
    {
        Servo_OpenLoop_SetTarget(&s_openloop, g_servo.vf_vq_cmd, g_servo.vf_omega_cmd);
        const FocDuty_t d = Servo_OpenLoop_Step(&s_openloop, BOARD_PWM_TS_S, g_servo.vbus_v);
        BSP_Power_SetDuty(d.du, d.dv, d.dw);
        g_servo.vf_theta_e = s_openloop.theta_e;
        g_servo.duty[0] = d.du;
        g_servo.duty[1] = d.dv;
        g_servo.duty[2] = d.dw;
    }

    g_servo.adc_irq_cnt++;
    BSP_Power_SetDebugPin(false);
}

void Servo_App_OnBreakIrq(void)
{
    BSP_Power_DisableBreakIT();
    g_servo.brk_irq_cnt++;
    Servo_Fault_Latch(SERVO_FAULT_OCP_HW);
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

    /* 3. 同步故障遥测 */
    sync_fault_telemetry();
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
}
