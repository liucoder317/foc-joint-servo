#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

/* 初始化 TIM4 (PB6/PB7 4 倍频正交编码器, ARR=0xFFFF, ICFilter=6)、
 * SPI1 (PB3/PB4/PB5 Mode 3 16-bit 1.328 MHz)、PA4 软件 CS (默认拉高) 与 PB8 Z 相输入，
 * 并校验 PWR->CR3.UCPD_DBDIS == 1。 */
bool BSP_Encoder_Init(void);

/* 20 kHz 快环/慢环直读 TIM4 16 位原始计数 (0..65535)，零 HAL 开销 */
uint16_t BSP_Encoder_ReadAbzCnt(void);

/* 仅在初始化/冷启动种子态 (MOE == 0) 写入 TIM4->CNT 初始值 */
void BSP_Encoder_WriteAbzCnt(uint16_t cnt);

/* 读取 PB8 Z 相实时电平 (true=高电平, false=低电平)，仅诊断观测 */
bool BSP_Encoder_ReadZPin(void);

/* 仅在 INIT/IDLE (MOE == 0) 态调用：按 KTH7823 SPI Mode 3 发 0x0000 读 16 位原始帧，
 * 含 DWT 精确 CS 建立/保持/帧间隔延时与有界微秒超时；绝不在 20 kHz ISR 中调用。 */
bool BSP_Encoder_ReadSpiRaw(uint16_t *out_raw, uint32_t timeout_us);

/* 读取 170 MHz DWT 32 位自由运行周期计数（供冷启动精确 15 ms 静止窗调度与核验） */
uint32_t BSP_Encoder_GetCycles(void);

#endif /* BSP_ENCODER_H */
