#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief  初始化编码器相关外设（TIM4 正交编码器、SPI1 Mode 3 16 位、PA4 软件 CS、PB8 Z 相与 DWT）
 * @note   同时强校验并关闭 UCPD 死电池下拉（PWR->CR3.UCPD_DBDIS == 1），防拉偏 PB4/PB6。
 * @return true 表示全部外设初始化成功；false 表示无法关闭 UCPD 死电池下拉
 */
bool BSP_Encoder_Init(void);

/**
 * @brief  直接读取硬件 TIM4 16 位正交编码器原始计数值（20 kHz 快环与慢环调用，零 HAL 开销）
 * @return 当前 16 位原始 ABZ 计数，范围 [0, 65535]，单位：格
 */
uint16_t BSP_Encoder_ReadAbzCnt(void);

/**
 * @brief  向硬件 TIM4->CNT 写入初始 ABZ 计数值（仅在初始化或 MOE=0 冷启动种子态调用）
 * @param  cnt  待写入的 16 位初始计数值，单位：格
 */
void BSP_Encoder_WriteAbzCnt(uint16_t cnt);

/**
 * @brief  读取 PB8 编码器 Z 相脉冲引脚的实时电平（仅诊断观测使用）
 * @return true 表示高电平；false 表示低电平
 */
bool BSP_Encoder_ReadZPin(void);

/**
 * @brief  按 KTH7823 SPI Mode 3 协议发送 0x0000 并阻塞读取 16 位绝对角原始帧（含 CS 时序与有界超时）
 * @note   仅允许在 INIT/IDLE（MOE=0）安全封波态调用，严禁在 20 kHz ISR 中调用。
 * @param  out_raw     输出 16 位 SPI 原始角度帧指针，单位：SPI 计数
 * @param  timeout_us  单次读帧超时上限，单位：us（须 > 0，内部上限钳位至 100000 us）
 * @return true 表示在时限内完成单帧读取；false 表示未初始化、指针/超时非法或硬件/DWT 超时
 */
bool BSP_Encoder_ReadSpiRaw(uint16_t *out_raw, uint32_t timeout_us);

/**
 * @brief  读取 170 MHz DWT 32 位自由运行周期计数器（用于高精度静止窗调度与快环断档检测）
 * @return 当前 DWT->CYCCNT 计数值，单位：CPU 时钟周期（170 周期 = 1 us）
 */
uint32_t BSP_Encoder_GetCycles(void);

#endif /* BSP_ENCODER_H */
