#ifndef SERVO_APP_H
#define SERVO_APP_H

#include <stdint.h>

typedef enum
{
    SERVO_STATE_INIT = 0,
    SERVO_STATE_CALIBRATING,
    SERVO_STATE_RUNNING,
    SERVO_STATE_FAULT
} ServoState_t;

typedef struct
{
    volatile ServoState_t state;
    volatile uint16_t adc_raw[3];   /* [0]=U, [1]=V, [2]=W */
    volatile uint16_t vbus_raw;     /* ADC2_IN1 注入 Rank 2 */
    float adc_offset[3];            /* 上电 1024 帧零偏 */
    volatile float i_abc[3];        /* 三相电流 (A) */
    volatile float vbus_v;          /* 滤波后母线电压 (V) */
    volatile uint32_t adc_irq_cnt;  /* 20 kHz 注入中断计数 */
    volatile uint32_t brk_irq_cnt;  /* TIM1 Break 中断计数 */
    volatile uint16_t ocp_dac_code; /* 写入 DAC3 的硬件过流阈值码 */
    volatile uint32_t fault_mask;   /* 故障位掩码镜像 */
    volatile uint32_t first_fault;  /* 首故障镜像 */
    volatile float vf_vq_cmd;       /* 实时调试可调：VF 开环电压幅值 (V)，限幅 [0, 1.0 V] */
    volatile float vf_omega_cmd;    /* 实时调试可调：VF 电角速度 (rad/s)，取负即反转 */
    volatile float vf_theta_e;      /* 当前开环电角度 [0, 2*pi) (rad) */
    volatile float duty[3];         /* 当前三相占空比 [0]=U, [1]=V, [2]=W */
} ServoTelemetry_t;

extern ServoTelemetry_t g_servo;

void Servo_App_Init(void);
void Servo_App_Poll(void);
void Servo_App_OnAdcIrq(void);
void Servo_App_OnBreakIrq(void);

#endif /* SERVO_APP_H */
