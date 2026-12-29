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
#define SERVO_FAULT_CAL_GUARD (1UL << 14)          /* 标定扫描保护，须本机排查后重启 */
#define SERVO_FAULT_HARD_MASK (SERVO_FAULT_OCP_HW | SERVO_FAULT_ADC_ERR | SERVO_FAULT_CALIB_FAIL | \
                               SERVO_FAULT_INIT_FAIL | SERVO_FAULT_ENC_ERR)

/* 只放行已定义复位条件的故障，快停超时等内部故障仍需人工排查。 */
#define SERVO_FAULT_RESETTABLE_MASK (SERVO_FAULT_OVP | SERVO_FAULT_UVP | SERVO_FAULT_OCP_SW | \
                                     SERVO_FAULT_OVERSPEED | SERVO_FAULT_CAN_WDG | SERVO_FAULT_ESTOP | \
                                     SERVO_FAULT_CAN_BUS_OFF)

/**
 * @brief  读取故障锁存事件代次号（每次成功锁存均递增，用于校验复位请求是否跨故障过时）
 * @return 当前单调递增的锁存代次号
 */
uint32_t Servo_Fault_GetGeneration(void);

/**
 * @brief  在临界区内校验可复位掩码、代次与封波/硬件 Break 状态并原子清除故障
 * @note   调用者须已持有 PRIMASK 临界区，并保持至封波 IDLE 状态与遥测镜像一并提交。
 * @param  expected_mask        调用方核对通过的期望故障掩码（须全部属于 SERVO_FAULT_RESETTABLE_MASK）
 * @param  expected_generation  调用方核对通过的锁存代次号
 * @return true 表示核验一致且已清除全部故障与消抖计数；false 表示条件不符或发生新故障
 */
bool Servo_Fault_TryClearLocked(uint32_t expected_mask, uint32_t expected_generation);

/**
 * @brief  初始化故障管理模块，在全中断临界区内清空故障掩码、代次、消抖计数并灭故障灯
 */
void Servo_Fault_Init(void);

/**
 * @brief  原子锁存指定故障位、立即硬件紧急封波并点亮故障指示灯（主循环与任意 ISR 均可调用）
 * @note   内部使用极短 PRIMASK 全中断原子区，可被优先级 0 的 TIM1 Break 安全调用。
 * @param  fault_bit  要锁存的 SERVO_FAULT_* 故障位（SERVO_FAULT_NONE 直接忽略）
 */
void Servo_Fault_Latch(uint32_t fault_bit);

/**
 * @brief  查询当前是否存在任意已锁存故障
 * @return true 表示至少存在一个活动故障位；false 表示无故障
 */
bool Servo_Fault_HasAny(void);

/**
 * @brief  读取当前全部已锁存的故障位掩码
 * @return SERVO_FAULT_* 位掩码组合（无故障时为 SERVO_FAULT_NONE）
 */
uint32_t Servo_Fault_GetMask(void);

/**
 * @brief  读取首次触发锁存的根因故障位
 * @return 首个锁存的 SERVO_FAULT_* 位（无故障时为 SERVO_FAULT_NONE）
 */
uint32_t Servo_Fault_GetFirst(void);

/**
 * @brief  三相软件过流消抖监测，连续越限或出现非有限电流时锁存 SERVO_FAULT_OCP_SW（20 kHz ISR 调用）
 * @param  i_abc  三相实测电流数组 [U, V, W]，单位：A（越出 ±BOARD_OCP_SW_A 或 NaN 计入越限）
 */
void Servo_Fault_CheckSwOcp(const float i_abc[3]);

/**
 * @brief  母线过压/欠压消抖监测，非有限电压立即锁存 SERVO_FAULT_ADC_ERR（1 ms 慢环调用）
 * @param  vbus_v  未滤波瞬时母线电压，单位：V（超 BOARD_VBUS_OVP_V 或低于 BOARD_VBUS_UVP_V 连续消抖触发）
 */
void Servo_Fault_CheckVbus(float vbus_v);

#endif /* SERVO_FAULT_H */
