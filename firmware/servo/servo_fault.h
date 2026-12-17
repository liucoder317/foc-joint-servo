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

#define SERVO_FAULT_CAN_WDG (1UL << 9)             /* 联机会话失联 */
#define SERVO_FAULT_ESTOP (1UL << 10)              /* 急停广播 */
#define SERVO_FAULT_CAN_BUS_OFF (1UL << 11)        /* 总线离线 */
#define SERVO_FAULT_QUICK_STOP_TIMEOUT (1UL << 12) /* 快停未按期停稳 */
#define SERVO_FAULT_HARD_MASK (SERVO_FAULT_OCP_HW | SERVO_FAULT_ADC_ERR | SERVO_FAULT_CALIB_FAIL | \
                               SERVO_FAULT_INIT_FAIL | SERVO_FAULT_ENC_ERR)

/* 只放行已定义复位条件的故障，快停超时等内部故障仍需人工排查。 */
#define SERVO_FAULT_RESETTABLE_MASK (SERVO_FAULT_OVP | SERVO_FAULT_UVP | SERVO_FAULT_OCP_SW | \
                                     SERVO_FAULT_OVERSPEED | SERVO_FAULT_CAN_WDG | SERVO_FAULT_ESTOP | \
                                     SERVO_FAULT_CAN_BUS_OFF)

/* 每次锁存都更新代次，同一故障位重复触发也作废旧复位请求。 */
uint32_t Servo_Fault_GetGeneration(void);
/* 调用者须已持有 PRIMASK，保持至封波 IDLE 状态与镜像一并提交。 */
bool Servo_Fault_TryClearLocked(uint32_t expected_mask, uint32_t expected_generation);

void Servo_Fault_Init(void);

void Servo_Fault_Latch(uint32_t fault_bit);

bool Servo_Fault_HasAny(void);

uint32_t Servo_Fault_GetMask(void);

uint32_t Servo_Fault_GetFirst(void);

void Servo_Fault_CheckSwOcp(const float i_abc[3]); // （20 kHz ISR 调用）

void Servo_Fault_CheckVbus(float vbus_v); // （1 ms 慢环调用）

#endif /* SERVO_FAULT_H */
