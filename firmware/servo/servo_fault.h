#ifndef SERVO_FAULT_H
#define SERVO_FAULT_H
#include <stdbool.h>
#include <stdint.h>

#define SERVO_FAULT_NONE (0UL)
#define SERVO_FAULT_CALIB_FAIL (1UL << 0) /* 零偏校准超时或越界 */
#define SERVO_FAULT_OVP (1UL << 1)        /* 母线过压 */
#define SERVO_FAULT_UVP (1UL << 2)        /* 母线欠压 */
#define SERVO_FAULT_ADC_ERR (1UL << 3)    /* 20 kHz ADC 注入中断停摆 */
#define SERVO_FAULT_OCP_HW (1UL << 4)     /* W 相硬件过流 (COMP1 -> TIM1 Break) */
#define SERVO_FAULT_OCP_SW (1UL << 5)     /* 三相 20 kHz 软件过流 */
#define SERVO_FAULT_INIT_FAIL (1UL << 6)  /* 模拟前端或 PWM 启动失败 */

#define SERVO_FAULT_ENC_ERR (1UL << 7)   /* 编码器冷启动种子失败、单拍跳变或高转矩零速冻结 */
#define SERVO_FAULT_OVERSPEED (1UL << 8) /* 转速连续超限（M4.2: 1500 rpm, M4.3: 3000 rpm） */

void Servo_Fault_Init(void);

void Servo_Fault_Latch(uint32_t fault_bit);

bool Servo_Fault_HasAny(void);

uint32_t Servo_Fault_GetMask(void);

uint32_t Servo_Fault_GetFirst(void);

void Servo_Fault_CheckSwOcp(const float i_abc[3]); // （20 kHz ISR 调用）

void Servo_Fault_CheckVbus(float vbus_v); // （1 ms 慢环调用）

#endif /* SERVO_FAULT_H */
