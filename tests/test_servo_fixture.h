#ifndef TEST_SERVO_FIXTURE_H
#define TEST_SERVO_FIXTURE_H

#include "test_mini.h"
#include "mock_bsp.h"
#include "board_cfg.h"
#include "bsp_can.h"
#include "motion_can_proto.h"
#include "servo_can.h"
#include "servo_app.h"
#include "servo_enc.h"
#include "servo_fault.h"
#include "servo_scope.h"
#include "servo_zero_cal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static inline void zero_cal_fixture(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 8005U;
    g_mock_bsp.enc_abz_cnt = 1000U;
    Servo_App_Init();
}

static inline bool rotation_test_start(uint8_t mode)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    if (!Servo_Enc_SetZeroValid(true, 100))
    {
        return false;
    }
    g_servo.drive_mode = mode;
    g_servo.scope_decim_cmd = 20U;
    g_servo.pwm_enable_cmd = 1U;
    Servo_App_Poll();
    g_mock_bsp.auto_adc_on_tick = false;
    return (g_servo.state == SERVO_STATE_RUNNING) && g_mock_bsp.moe_enabled;
}

static inline bool speed_test_start(void)
{
    return rotation_test_start(SERVO_MODE_SPEED);
}

static inline void speed_test_tick(uint16_t delta)
{
    g_mock_bsp.enc_abz_cnt = (uint16_t)(g_mock_bsp.enc_abz_cnt + delta);
    g_mock_bsp.enc_cycles += BOARD_PWM_PERIOD_CYCLES;
    Servo_App_OnAdcIrq();
}

/* 主循环只传已解码目标。独立推进快环与毫秒时基，避免读 tick 时暗中补样。 */
static inline bool position_start(void)
{
    MockBsp_Reset();
    g_mock_bsp.auto_adc_on_tick = true;
    g_mock_bsp.enc_spi_raw = 1600U;
    Servo_App_Init();
    const bool ok = Servo_App_SetMode(SERVO_MODE_POSITION) && Servo_App_EnablePosition();
    g_mock_bsp.auto_adc_on_tick = false;
    return ok && g_mock_bsp.moe_enabled && g_servo.can_session_active;
}

static inline void position_ms(uint32_t ms, uint16_t delta)
{
    for (uint32_t k = 0U; k < ms; k++)
    {
        for (uint32_t tick = 0U; tick < 20U; tick++)
        {
            speed_test_tick(delta);
        }
        MockBsp_AdvanceMs(1U);
        Servo_App_Poll();
    }
}

#endif /* TEST_SERVO_FIXTURE_H */
