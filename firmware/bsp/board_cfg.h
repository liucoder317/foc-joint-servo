#ifndef BOARD_CFG_H
#define BOARD_CFG_H

/* ADC 与板级模拟前端参数 */
#define BOARD_ADC_VREF_V (3.3f)
#define BOARD_ADC_FULL_SCALE (4096.0f) /* 统一使用标准 12-bit 满量程 4096 */
#define BOARD_SHUNT_OHM (0.005f)
#define BOARD_OPAMP_GAIN (11.0f / 1.5f)
#define BOARD_I_PER_LSB (BOARD_ADC_VREF_V / (BOARD_ADC_FULL_SCALE * BOARD_SHUNT_OHM * BOARD_OPAMP_GAIN))

#define BOARD_VBUS_DIV_RATIO (26.0f) /* (75 kOhm + 3 kOhm) / 3 kOhm，已结合原理图与万用表核实 */
#define BOARD_VBUS_PER_LSB ((BOARD_ADC_VREF_V / BOARD_ADC_FULL_SCALE) * BOARD_VBUS_DIV_RATIO)

/* PWM 参数（20 kHz Center-Aligned 1 @ 170 MHz） */
#define BOARD_PWM_ARR (4250U)

/* 上电零偏校准参数 */
#define BOARD_CALIB_SAMPLES (1024U)
#define BOARD_CALIB_TIMEOUT_MS (200U)
#define BOARD_CALIB_MIN_LSB (1800.0f)
#define BOARD_CALIB_MAX_LSB (2300.0f)

/* 保护阈值与消抖 */
#define BOARD_VBUS_OVP_V (32.0f)
#define BOARD_VBUS_UVP_V (18.0f)
#define BOARD_VBUS_FAULT_CNT (5U)
#define BOARD_OCP_HW_A (6.0f) /* W 相 COMP1 + DAC3 硬件过流阈值 */
#define BOARD_OCP_SW_A (5.0f) /* 三相双向 20 kHz 软件过流阈值 */
#define BOARD_OCP_SW_CNT (2U) /* 连续 2 帧 = 100 us */

/* 心跳灯周期 */
#define BOARD_LED_BLINK_MS (500U)

#endif /* BOARD_CFG_H */
